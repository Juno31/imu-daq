"""Board simulator: a fake Teensy + ESP32 bridge on 127.0.0.1:3333, speaking the real link protocol.

    python sim_board.py                 then connect the GUI to 127.0.0.1 (WiFi)
    python sim_board.py --drop 0.02     lose 2 % of the frames on the "WiFi" (the SD copy keeps them all)
    python server.py --sim              starts this inside the server and connects to it
    python sim_board.py --fault imu:T7,busB   faults for the connection check (also server.py --sim-fault ...):
        imu:<name>    no IMU behind that mux channel        nostart:<name>  IMU answers but sends no data
        stall:<name>  IMU sends only about half the frames  busA / busB     mux does not answer (bus down)
        tx            Teensy TX2 -> XIAO RX wire broken     rx              XIAO TX -> Teensy RX2 wire broken

Six IMUs (T1 T7 T12 L3 L5 S2): 8 s standing still, then 8 s bending forward (with a little side bend and twist). Commands as the firmware:
i s h r S E D n x. The SD card is kept in memory (TRIAL001.CSV, ...).
"""
import argparse
import math
import random
import socket
import struct
import threading
import time

from link import packet

NAMES = ["T1", "T7", "T12", "L3", "L5", "S2"]
SHARE = [1.0, 0.85, 0.6, 0.35, 0.2, 0.1]          # how much of the trunk motion each level carries
FRAME_US = 10000                                    # 100 Hz, as teensy_imu_wifi 2.0
DUMP_ACK, DUMP_WIN, DUMP_CHUNK = 4096, 16384, 240


def qmul(a, b):
    return [a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
            a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
            a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
            a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]]


def qaxis(ax, deg):
    h = math.radians(deg) / 2
    s = math.sin(h)
    return [math.cos(h), ax[0] * s, ax[1] * s, ax[2] * s]


class Sim:
    def __init__(self, drop=0.0, port=3333, faults=()):
        self.drop, self.port = drop, port
        self.faults = set(faults)
        self.state = []                                    # per IMU: ok / noimu / nostart / nomux
        for i, n in enumerate(NAMES):
            bus = "A" if i < 3 else "B"
            self.state.append("nomux" if f"bus{bus}" in self.faults else "noimu" if f"imu:{n}" in self.faults
                              else "nostart" if f"nostart:{n}" in self.faults else "ok")
        self.link_rx = 0
        self.good_pkts = 0
        rnd = random.Random(7)
        # each IMU sits on the back with its own heading and a small tilt (mounting does not matter after calibration)
        self.mount = [qmul(qaxis([0, 0, 1], rnd.uniform(-180, 180)), qaxis([1, 0, 0], rnd.uniform(-8, 8))) for _ in NAMES]
        self.heading = rnd.uniform(-180, 180)              # game rotation vector: arbitrary world heading
        self.frame = 0
        self.t0 = time.perf_counter()
        self.recording = False
        self.start_pending = False
        self.files = {}                                    # name -> bytearray (the SD card)
        self.trial = None
        self.last_trial = ""
        self.rec_frames = 0
        self.dump = None
        self.conn = None
        self.lock = threading.Lock()
        self.ok = [1 if st == "ok" else 0 for st in self.state]
        self.stall = [f"stall:{n}" in self.faults for n in NAMES]

    # ---------------- output ----------------
    def send(self, ptype, payload):
        c = self.conn
        if c is None:
            return
        if "tx" in self.faults and ptype != "B":       # the Teensy -> XIAO wire is broken: only the bridge talks
            return
        if ptype != "B":
            self.good_pkts += 1
        try:
            c.sendall(packet(ord(ptype), payload))
        except OSError:
            self.conn = None

    def say(self, text):
        self.send("T", text.encode())

    def info(self):
        pods = ",".join(f"{n}:{'A' if i < 3 else 'B'}{i % 3}:{'4A' if self.state[i] in ('ok', 'nostart') else '00'}:{self.ok[i]}"
                        for i, n in enumerate(NAMES))
        self.say(f"@info fw=sim_board ver=2.0 frame_us={FRAME_US} report_us=9000 npods={len(NAMES)} pods={pods} sd=1 link_baud=1000000")

    def header(self):
        h = "F,frame,t_us" + "".join(f",{n}_ok,{n}_fresh,{n}_w,{n}_x,{n}_y,{n}_z" for n in NAMES) + "".join(f",{n}_age_us" for n in NAMES)
        return h

    # ---------------- motion ----------------
    def quats(self, t):
        ph = t % 16.0                                               # 16 s cycle: stand still 8 s, then bend for 8 s
        act = 0.0 if ph < 8 else math.sin(math.pi * (ph - 8) / 8.0)
        flex = 50 * act ** 2                                        # 0..50 deg forward bend
        lat = 12 * act * math.sin(2 * math.pi * (ph - 8) / 8.0)    # some side bend
        rot = 8 * act * math.sin(2 * math.pi * (ph - 8) / 4.0)     # and axial rotation
        world = qaxis([0, 0, 1], self.heading)
        out = []
        for i, s in enumerate(SHARE):
            body = qmul(qmul(qaxis([1, 0, 0], flex * s), qaxis([0, 1, 0], lat * s)), qaxis([0, 0, 1], rot * s))
            q = qmul(qmul(world, body), self.mount[i])
            q = [v + random.gauss(0, 0.0007) for v in q]
            n = math.sqrt(sum(v * v for v in q))
            out.append([v / n for v in q])
        return out

    def tick(self):
        t_us = int((time.perf_counter() - self.t0) * 1e6) & 0xFFFFFFFF
        if self.start_pending:
            self.start_pending = False
            self.frame, self.recording, self.rec_frames = 0, True, 0
            for n in range(1, 1000):
                nm = f"TRIAL{n:03d}.CSV"
                if nm not in self.files:
                    break
            self.trial = nm
            self.files[nm] = bytearray((self.header() + "\n").encode())
            self.say(f"@rec start file={nm} sd=ok")
        q = self.quats(t_us / 1e6)
        ages = [random.randint(300, 7000) for _ in NAMES]
        okb = sum(b << i for i, b in enumerate(self.ok))
        frb = sum(1 << i for i in range(len(NAMES)) if self.ok[i] and not (self.stall[i] and random.random() < 0.5))
        p = struct.pack("<IIBBB", self.frame, t_us, okb, frb, len(NAMES))
        p += struct.pack(f"<{4 * len(NAMES)}h", *[max(-32768, min(32767, round(v * 16384))) for qq in q for v in qq])
        p += struct.pack(f"<{len(NAMES)}i", *ages)
        if not (self.drop and random.random() < self.drop):
            self.send("F", p)
        if self.recording:
            line = f"F,{self.frame},{t_us}" + "".join(f",{self.ok[i]},1,{a[0]:.5f},{a[1]:.5f},{a[2]:.5f},{a[3]:.5f}" for i, a in enumerate(q))
            line += "".join(f",{a}" for a in ages) + "\n"
            self.files[self.trial] += line.encode()
            self.rec_frames += 1
        self.frame += 1

    def stat(self):
        rec = 1 if self.recording else 0
        hz = ",".join(f"{n}:{(55.0 if self.stall[i] else 111.1) + random.uniform(-0.4, 0.4):.1f}" if self.ok[i] else f"{n}:0.0"
                      for i, n in enumerate(NAMES))
        errA = 3 * int(time.perf_counter() - self.t0) if any(self.stall[:3]) else 0
        errB = 3 * int(time.perf_counter() - self.t0) if any(self.stall[3:]) else 0
        self.say(f"@stat frame={self.frame} rec={rec} recframes={self.rec_frames} sd=ok file={self.trial or self.last_trial or '-'} "
                 f"ovr=0 dump={1 if self.dump else 0} free_mb=29000 hz={hz} ok={''.join(map(str, self.ok))} "
                 f"i2c_err={errA},{errB} missed=0 link_drop=0 link_bad=0 link_rx={self.link_rx} maxloop=900 up_s={int(time.perf_counter() - self.t0)}")
        self.send("B", f"@bridge name=IMU-WIFI-SIM ver=1.0 mode=sim ssid=localhost ip=127.0.0.1 rssi=-48 ch=6 port={self.port} "
                       f"rx={self.good_pkts} bad=0 to_teensy={self.link_rx * 7} drops=0 up_s={int(time.perf_counter() - self.t0)} client=1".encode())

    # ---------------- commands ----------------
    def cmd(self, c):
        if c == "i":
            self.info()
        elif c == "h":
            self.say("# columns: " + self.header())
        elif c == "s":
            for n in NAMES:
                self.say(f"# {n} ok=1 addr=0x4A updates={self.frame} empty_reads=0 fresh_frames=100.0%")
        elif c == "p":
            self.say(f"@pong rx={self.link_rx}")
        elif c == "r":
            self.say("# restarting pods")
            for i, n in enumerate(NAMES):
                bus, ch, st = "A" if i < 3 else "B", i % 3, self.state[i]
                text = {"ok": f"OK (mux {bus} ch{ch}, addr 0x4A, report every 7 ms)",
                        "nomux": f"mux {bus} did not answer at 0x70 (ch{ch})",
                        "noimu": f"no BNO08x on mux {bus} ch{ch} (tried 0x4A, 0x4B)",
                        "nostart": f"answered but sent no quaternion after the start command (mux {bus} ch{ch}, addr 0x4A)"}[st]
                self.say(f"# {n}: {text}")
                self.say(f"@pod {n} bus={bus} ch={ch} addr={'4A' if st in ('ok', 'nostart') else '-'} state={st}")
            self.info()
        elif c == "S":
            if self.recording:
                self.say(f"@rec already file={self.trial}")
            else:
                self.start_pending = True
        elif c == "E":
            self.start_pending = False
            if not self.recording:
                self.say("@rec idle")
            else:
                self.recording = False
                self.last_trial = self.trial
                self.say(f"# SD: {self.trial} closed: {self.rec_frames} frames, 0 buffer overruns")
                self.say(f"@rec stop file={self.trial} frames={self.rec_frames} missed=0")
                self.trial = None
        elif c == "D":
            if not self.last_trial:
                self.say("@dump none reason=no-file")
            else:
                data = bytes(self.files[self.last_trial])
                self.dump = {"name": self.last_trial, "data": data, "sent": 0, "acked": 0, "t": time.time()}
                self.say(f"@dump begin file={self.last_trial} bytes={len(data)} ack={DUMP_ACK}")
        elif c == "n" and self.dump:
            self.dump["acked"] = min(len(self.dump["data"]), self.dump["acked"] + DUMP_ACK)
            self.dump["t"] = time.time()
        elif c == "x" and self.dump:
            self.say(f"@dump aborted file={self.dump['name']} bytes={self.dump['sent']}")
            self.dump = None

    def dump_service(self):
        d = self.dump
        if not d:
            return
        if d["acked"] >= len(d["data"]):
            self.say(f"@dump end file={d['name']} bytes={d['sent']}")
            self.dump = None
            return
        if time.time() - d["t"] > 5:
            self.say(f"@dump timeout file={d['name']} bytes={d['sent']}")
            self.dump = None
            return
        for _ in range(12):                                 # ~ 12 x 240 B per 8 ms = 360 kB/s at most
            if d["sent"] >= len(d["data"]) or d["sent"] - d["acked"] >= DUMP_WIN:
                break
            chunk = d["data"][d["sent"]: d["sent"] + DUMP_CHUNK]
            self.send("D", struct.pack("<I", d["sent"]) + chunk)
            d["sent"] += len(chunk)

    # ---------------- server ----------------
    def reader(self, c):
        buf = bytearray()
        while self.conn is c:
            try:
                data = c.recv(4096)
            except OSError:
                break
            if not data:
                break
            buf += data
            while True:                                     # 'C' packets: A5 'C' len payload s1 s2
                j = buf.find(0xA5)
                if j < 0:
                    buf.clear()
                    break
                if len(buf) - j < 4:
                    break
                n = buf[j + 2] | buf[j + 3] << 8
                if len(buf) - j < 6 + n:
                    break
                if buf[j + 1] == ord("C") and "rx" not in self.faults:
                    self.link_rx += 1
                    with self.lock:
                        for ch in buf[j + 4: j + 4 + n].decode(errors="replace"):
                            self.cmd(ch)
                del buf[: j + 6 + n]
        if self.conn is c:
            self.conn = None

    def run(self):
        srv = socket.socket()
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("127.0.0.1", self.port))
        srv.listen(1)
        srv.settimeout(0.0)
        udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        print(f"board simulator on 127.0.0.1:{self.port}" + (f", dropping {self.drop:.1%} of frames" if self.drop else ""), flush=True)
        nxt = time.perf_counter()
        last_s = 0.0
        while True:
            try:
                c, addr = srv.accept()
                c.setblocking(True)                    # Windows: accepted sockets inherit non-blocking
                c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                old, self.conn = self.conn, c
                if old:
                    old.close()
                threading.Thread(target=self.reader, args=(c,), daemon=True).start()
                print(f"PC connected from {addr[0]}", flush=True)
            except (BlockingIOError, OSError):
                pass
            now = time.perf_counter()
            with self.lock:
                while now >= nxt:
                    self.tick()
                    nxt += FRAME_US / 1e6
                if now - last_s >= 1.0:
                    last_s = now
                    self.stat()
                    try:
                        udp.sendto(f"IMUWIFI name=IMU-WIFI-SIM ver=1.0 mode=sim ssid=localhost ip=127.0.0.1 rssi=-48 "
                                   f"port={self.port} client={1 if self.conn else 0}".encode(), ("127.0.0.1", 3334))
                    except OSError:
                        pass
                self.dump_service()
            time.sleep(0.002)


def start_background(drop=0.0, port=3333, faults=()):
    s = Sim(drop, port, faults)
    threading.Thread(target=s.run, daemon=True, name="sim").start()
    time.sleep(0.2)
    return s


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--drop", type=float, default=0.0, help="fraction of frames lost on the link")
    ap.add_argument("--port", type=int, default=3333)
    ap.add_argument("--fault", default="", help="comma list, see the top of this file")
    a = ap.parse_args()
    Sim(a.drop, a.port, [f for f in a.fault.split(",") if f]).run()
