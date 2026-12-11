"""Board simulator: a fake Teensy + ESP32 bridge on 127.0.0.1:3333, speaking the real link protocol.

    python sim_board.py                 then connect the GUI to 127.0.0.1 (WiFi)
    python sim_board.py --drop 0.02     lose 2 % of the frames on the "WiFi" (the SD copy keeps them all)
    python server.py --sim              starts this inside the server and connects to it
    python sim_board.py --jig              the six IMUs sit in a jig; with extras on ('a', jig recordings) the jig rests
                                        on each of its 6 faces for 17 s in turn (for the six-face calibration)
    python sim_board.py --fault imu:T7,busB   faults for the connection check (also server.py --sim-fault ...):
        imu:<name>    no IMU behind that mux channel        nostart:<name>  IMU answers but sends no data
        stall:<name>  IMU sends only about half the frames  busA / busB     mux does not answer (bus down)
        tx            Teensy TX2 -> XIAO RX wire broken     rx              XIAO TX -> Teensy RX2 wire broken
        stuck:<name>  IMU hangs until its RST pulse (#Ln) or a power cycle    stuckbus:A / B  bus hangs until #Pa / #Pb
        sdalow:A / B  a device holds SDA low: freed by the SCL-clock bus recovery (#Ra / #Rb)
        flaky:<name>  that IMU drops out for 0.3 s every 8 s, the mux answering and the IMU not (a loose IMU cable; for the
                      wiggle test of the hardware diagnose)       nopwr:A / B   the bus power switch does not cut the supply
        oldfw         firmware before 2.3: no "#Fnnn" (fetch an SD file by number), only 'D' (the last closed file)

Six IMUs (T1 T7 T12 L3 L5 S2): 8 s standing still, then 8 s bending forward (with a little side bend and twist). Commands as the firmware:
i s h r S E D n x, #Fnnn (send TRIALnnn.CSV), the resets #L #M #P #T #A and the bridge's 'Z' restart. The SD card is kept in memory (TRIAL001.CSV, ...).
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
EXTRAS_US = 20000                                   # accelerometer + gyroscope at 50 Hz, as teensy_imu_wifi 2.2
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
    def __init__(self, drop=0.0, port=3333, faults=(), jig=False, dongle=False):
        self.drop, self.port, self.jig = drop, port, jig
        # dongle=True: behave like the USB dongle (esp32_espnow_dongle) in front of the board: "@dongle" / "@seen"
        # status packets, 'Y' commands, and radio_down = no radio link (nothing passes either way). The GUI connects
        # with kind "dongle", address "tcp:127.0.0.1:<port>".
        self.dongle, self.radio_down = dongle, False
        # out_of_order=True: what the radio hop can do to the order of frames and text (seen on the lab PC): one frame
        # with the old numbering arrives after "@rec start", and the last 3 frames arrive after "@rec stop"
        self.out_of_order, self.tail_left = False, 0
        self.head_lost = 0                                 # the first n frames of a recording do not reach the PC
        self.pair, self.rate, self.radio_lost, self.radio_rx, self.radio_links = "any", 0, 0, 0, 1
        self.extras = False
        self.extras_t0 = 0.0
        self.xs_hold = None                                # newest accelerometer / gyroscope samples (held between them)
        # magnetometer comparison ("#V", firmware 2.5): rotation vector + magnetic field every mag_us (0 = off).
        # The simulated lab bends the field: each IMU's magnetic heading is off by a constant (mag_off) plus a part that
        # grows with the forward bend (mag_bend, largest at the pelvis: it comes closest to the "steel" in the floor)
        self.mag_us = 0
        self.ms_hold = None
        self.mag_off = [0.5, -0.8, 1.0, -1.5, 2.0, 3.0]
        self.mag_bend = [0.0, 0.5, 1.0, 3.0, 6.0, 10.0]
        self.bend = 0.0                                    # 0..1, how far the simulated person bends forward right now
        self.moving = False
        rj = random.Random(11)
        # per IMU errors for the six-face calibration: accelerometer bias (m/s^2) and scale, gyroscope bias (rad/s)
        self.acc_bias = [[rj.uniform(-0.08, 0.08) for _ in range(3)] for _ in NAMES]
        self.acc_scale = [[1 + rj.uniform(-0.01, 0.01) for _ in range(3)] for _ in NAMES]
        self.gyr_bias = [[rj.uniform(-0.004, 0.004) for _ in range(3)] for _ in NAMES]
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
        if jig:                                            # all boards square in the jig, within half a degree
            self.mount = [qmul(qaxis([1, 0, 0], rnd.uniform(-0.5, 0.5)), qaxis([0, 1, 0], rnd.uniform(-0.5, 0.5))) for _ in NAMES]
            self.heads = [rnd.uniform(-180, 180) for _ in NAMES]   # game rotation vector: each IMU has its own heading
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
        # reset faults: "stuck:T7" = this IMU hangs (needs its RST pulse or a power cycle), "stuckbus:A" = the whole
        # bus hangs (needs a power cycle). Both start working after the right reset.
        for i, n in enumerate(NAMES):
            bus = "A" if i < 3 else "B"
            if f"stuck:{n}" in self.faults or f"stuckbus:{bus}" in self.faults or f"sdalow:{bus}" in self.faults:
                self.state[i], self.ok[i] = "lost", 0
        self.timers = []                                   # (perf_counter time, function)
        self.auto = True
        self.dead_t = [None, None]
        self.auto_step = [0, 0]
        self.blocked_until = 0.0                           # Teensy rebooting / bridge restarting: no connection
        self.rparse = None

    # ---------------- output ----------------
    def send(self, ptype, payload):
        c = self.conn
        if c is None:
            return
        if "tx" in self.faults and ptype != "B":       # the Teensy -> XIAO wire is broken: only the bridge talks
            return
        if self.dongle and self.radio_down and not (ptype == "B" and payload.startswith((b"@dongle", b"@seen"))):
            return                                     # no radio link: only the dongle itself talks to the PC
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
        old = "oldfw" in self.faults
        fw23 = "fw23" in self.faults                       # firmware 2.3: resets a lost IMU, gives no cause
        self.say(f"@info fw=sim_board ver={'2.2' if old else '2.3' if fw23 else '2.4' if 'fw24' in self.faults else '2.5'} frame_us={FRAME_US} report_us=10000 extras_us={EXTRAS_US} extras={int(self.extras)} npods={len(NAMES)} pods={pods} sd=1 link_baud=1000000"
                 f" i2c={getattr(self, 'khz', 400)}000 imu_rst=111111 mux_rst=11 bus_pwr=11 auto_reset={int(self.auto)}" + ("" if old else " fetch=1")
                 + ("" if old or fw23 else f" srsr={getattr(self, 'srsr', 1):X} resume=1")
                 + ("" if old or fw23 or "fw24" in self.faults else f" mag_us={self.mag_us}"))

    # ---------------- resets ----------------
    def later(self, dt, fn):
        self.timers.append((time.perf_counter() + dt, fn))

    def pod(self, i, st):
        n = NAMES[i]
        self.state[i], self.ok[i] = st, 1 if st == "ok" else 0
        self.say(f"@pod {n} bus={'A' if i < 3 else 'B'} ch={i % 3} addr={'4A' if st in ('ok', 'nostart', 'lost') else '-'} state={st}")

    def lose(self, i, why="i2c", kept=True, reset_by=None, down_ms=60, extra=""):
        """Test hook: IMU i is lost while running and comes back, as firmware 2.4 reports it. kept=True: it was found
        again without a reset (same heading). Else reset_by self / host / unknown. Firmware 2.3 ("fw23"): plain
        'state=lost', then 'state=ok', and the IMU was reset."""
        with self.lock:
            n, bus, ch = NAMES[i], "A" if i < 3 else "B", i % 3
            self.state[i], self.ok[i] = "lost", 0
            if "fw23" in self.faults or "oldfw" in self.faults:
                self.say(f"@pod {n} bus={bus} ch={ch} addr=4A state=lost")
                back = f"@pod {n} bus={bus} ch={ch} addr=4A state=ok"
            else:
                self.say(f"@pod {n} bus={bus} ch={ch} addr=4A state=lost why={why}")
                rb = "none" if kept else (reset_by or ("self" if why == "selfreset" else "host"))
                back = f"@pod {n} bus={bus} ch={ch} addr=4A state=ok kept={int(kept)} reset={rb} down_ms={down_ms}" + extra

            def ok():
                self.state[i], self.ok[i] = "ok", 1
                self.say(back)
            self.later(down_ms / 1000.0, ok)

    def native(self, i):                                   # the state an IMU comes back in after a good reset
        n, bus = NAMES[i], "A" if i < 3 else "B"
        return ("nomux" if f"bus{bus}" in self.faults else "noimu" if f"imu:{n}" in self.faults
                else "nostart" if f"nostart:{n}" in self.faults else "ok")

    def reset_line(self, what, target, event, by, why=None):
        self.say(f"@reset what={what} target={target} event={event} by={by}" + (f" why={why}" if why else ""))

    def imu_reset(self, i, by):
        self.reset_line("imu", NAMES[i], "pulse", by)
        bus = "A" if i < 3 else "B"
        if f"stuckbus:{bus}" in self.faults:               # the bus hangs: an IMU reset does not help
            return
        self.faults.discard(f"stuck:{NAMES[i]}")
        self.ok[i] = 0
        self.later(0.6, lambda: self.pod(i, self.native(i)))

    def bus_recover(self, k, by):
        bus = "AB"[k]
        if f"sdalow:{bus}" in self.faults:
            self.faults.discard(f"sdalow:{bus}")
            self.reset_line("bus", bus, "recovered", by, "clocks:6,sda-free")
            for i in range(3 * k, 3 * k + 3):
                if f"stuck:{NAMES[i]}" not in self.faults and f"stuckbus:{bus}" not in self.faults:
                    self.later(0.4 + 0.02 * i, lambda i=i: self.pod(i, self.native(i)))
        elif f"stuckbus:{bus}" in self.faults:
            self.reset_line("bus", bus, "stuck", by, "clocks:9,sda-stuck")
        else:
            self.reset_line("bus", bus, "recovered", by, "clocks:0,sda-free")

    def power_cycle(self, k, by):
        bus = "AB"[k]
        self.reset_line("pwr", bus, "off", by)
        self.faults.discard(f"sdalow:{bus}")
        for i in range(3 * k, 3 * k + 3):
            self.pod(i, "reset")

        def on():
            self.faults.discard(f"stuckbus:{bus}")
            for i in range(3 * k, 3 * k + 3):
                self.faults.discard(f"stuck:{NAMES[i]}")
            self.reset_line("pwr", bus, "on", "-", "1")
            for i in range(3 * k, 3 * k + 3):
                self.later(0.5 + 0.02 * i, lambda i=i: self.pod(i, self.native(i)))
                # firmware 2.7: the BNO085's own reset cause after a start that cost the heading (1 = power-on reset;
                # "nopwr": the switch did not cut the supply, the IMU only saw the reset command = 2)
                if self.native(i) == "ok":
                    self.later(0.6 + 0.02 * i, lambda i=i: self.say(
                        f"@imuid {NAMES[i]} cause={2 if f'nopwr:{bus}' in self.faults else 1} sw=3.2.7"))
        self.later(0.32, on)

    def reboot(self, by, bridge=False):
        if bridge:
            self.say("@bridge restarting")
        else:
            if self.recording:
                self.cmd("E")
            self.reset_line("teensy", "-", "reboot", by)
        c, self.conn = self.conn, None
        self.blocked_until = time.perf_counter() + (4.0 if bridge else 1.5)
        time.sleep(0.05)
        if c:
            try:
                c.close()
            except OSError:
                pass
        if not bridge:                                     # a fresh Teensy: frame 0, up_s 0, IMUs start again
            self.frame = 0
            self.mag_us, self.ms_hold = 0, None            # ... and the magnetometer comparison is off, as at power-up
            self.t0 = time.perf_counter()
            self.srsr = 2                                  # (not a power-up: a reset request)
            self.khz = 400
            def took_over(i):                              # firmware 2.6: this IMU ran on and is taken over as it is
                self.state[i], self.ok[i] = "ok", 1
                self.say(f"@pod {NAMES[i]} bus={'A' if i < 3 else 'B'} ch={i % 3} addr=4A state=ok kept=1 reset=none down_ms=0 boot=1")
            for i in range(len(NAMES)):
                self.ok[i] = 0
                if i in getattr(self, "boot_keep", ()):    # test hook: indices of IMUs that keep running through a reboot
                    self.later(1.8 + 0.05 * i, lambda i=i: took_over(i))
                    continue
                self.later(1.8 + 0.05 * i, lambda i=i: self.pod(i, self.native(i) if self.state[i] != "lost" else "lost"))

    def reset_cmd(self, kind, arg, force):
        busy = self.recording or self.start_pending or bool(self.dump)
        if kind == "?":
            return self.info()
        if kind == "A":
            self.auto = arg == "1"
            self.auto_step = [0, 0]
            return self.say(f"@reset what=auto target=- event={'on' if self.auto else 'off'} by=user")
        what = {"L": "imu", "M": "mux", "P": "pwr", "R": "bus", "T": "teensy", "S": "i2c", "V": "mag"}.get(kind, "?")
        if kind == "V" and (self.recording or self.start_pending) and arg in "0159":
            return self.reset_line("mag", arg, "refused", "user", "recording")
        if busy and not force:
            return self.reset_line(what, arg or "-", "refused", "user", "recording" if self.recording or self.start_pending else "dumping")
        k = {"a": 0, "A": 0, "0": 0, "b": 1, "B": 1, "1": 1}.get(arg, -1)
        if kind == "L" and arg == "a":
            for i in range(len(NAMES)):
                self.imu_reset(i, "user")
        elif kind == "L" and arg.isdigit() and int(arg) < len(NAMES):
            self.imu_reset(int(arg), "user")
        elif kind == "R" and k >= 0:
            self.bus_recover(k, "user")
        elif kind == "M" and k >= 0:
            self.reset_line("mux", "AB"[k], "pulse", "user")
        elif kind == "P" and k >= 0:
            self.auto_step[k] = 0
            self.power_cycle(k, "user")
        elif kind == "T":
            self.reboot("user")
        elif kind == "V" and arg in ("0", "1", "5", "9") and not ({"oldfw", "fw23", "fw24"} & self.faults):
            self.mag_us = {"0": 0, "1": 100000, "5": 20000, "9": 10000}[arg]
            self.ms_hold = None
            self.say(f"@mag us={self.mag_us}")
            self.info()
        elif kind == "S" and arg in "124" and "fw23" not in self.faults:
            self.khz = int(arg) * 100
            self.reset_line("i2c", f"{arg}00", "set", "user")
            self.info()
        else:
            self.reset_line("?", arg or "-", "refused", "user", "unknown")

    def reset_parse(self, c):                              # "#L3", "#!Pa", "#T"
        r = self.rparse
        if r is None:
            if c != "#":
                return False
            self.rparse = {"st": 1, "force": False}
            return True
        if r["st"] == 1:
            if c == "!":
                r["force"] = True
            elif c in "T?":
                self.rparse = None
                self.reset_cmd(c, "", r["force"])
            elif c in "LMPARSV":
                r["kind"], r["st"] = c, 2
            elif c == "F" and "oldfw" not in self.faults:   # old firmware: '#F' is dropped, the digits are ignored
                r["st"], r["num"] = 3, ""
            else:
                self.rparse = None
            return True
        if r["st"] == 3:                                   # #F + exactly 3 digits
            if not c.isdigit():
                self.rparse = None
                self.say("@dump none reason=bad-name file=-")
                return True
            r["num"] += c
            if len(r["num"]) == 3:
                self.rparse = None
                self.dump_start(f"TRIAL{r['num']}.CSV")
            return True
        self.rparse = None
        self.reset_cmd(r["kind"], c, r["force"])
        return True

    def service_auto(self):                                # once a second, like the firmware
        for k in (0, 1):
            if any(self.ok[3 * k: 3 * k + 3]):
                self.dead_t[k], self.auto_step[k] = None, 0
                continue
            if any(self.state[i] == "reset" for i in range(3 * k, 3 * k + 3)):
                continue
            now = time.perf_counter()
            if self.dead_t[k] is None:
                self.dead_t[k] = now
                continue
            if not self.auto or self.recording or self.auto_step[k] >= 6:
                continue
            if now - self.dead_t[k] < (2, 5, 10, 40, 100, 220)[self.auto_step[k]]:
                continue
            self.auto_step[k] += 1
            if self.auto_step[k] == 1:
                self.bus_recover(k, "auto")
            elif self.auto_step[k] == 2:
                self.reset_line("mux", "AB"[k], "pulse", "auto")
            else:
                self.power_cycle(k, "auto")

    def header(self):
        h = "F,frame,t_us" + "".join(f",{n}_ok,{n}_fresh,{n}_w,{n}_x,{n}_y,{n}_z" for n in NAMES) + "".join(f",{n}_age_us" for n in NAMES)
        if self.extras:
            h += "".join(f",{n}_ax,{n}_ay,{n}_az,{n}_gx,{n}_gy,{n}_gz,{n}_acc_new,{n}_gyr_new" for n in NAMES)
        if self.mag_us:
            h += "".join(f",{n}_mw,{n}_mx,{n}_my,{n}_mz,{n}_rv_err,{n}_bx,{n}_by,{n}_bz,{n}_rv_acc,{n}_mag_acc,{n}_rv_new,{n}_mag_new"
                         for n in NAMES)
        return h

    def mag_sample(self, i, q):
        """Rotation vector (with magnetometer), its accuracy estimate (rad), magnetic field in sensor axes (uT), statuses
        for IMU i whose game rotation vector is q. Game frame -> magnetic frame is a turn about the vertical: the
        frame's own offset (-self.heading or -heads[i]: the rotation vector's heading does not depend on the start-up)
        plus the field distortion at this sensor."""
        base = -(self.heads[i] if self.jig else self.heading)
        dist = self.mag_off[i] + self.mag_bend[i] * self.bend
        if "magclean" in self.faults:
            dist = 0.0
        qm = qmul(qaxis([0, 0, 1], base + dist), q)
        qm = [v + random.gauss(0, 0.0003) for v in qm]
        n = math.sqrt(sum(v * v for v in qm))
        qm = [v / n for v in qm]
        if qm[0] < 0:
            qm = [-v for v in qm]
        # the field the rotation vector believes points north (+y), dipping 53 deg (Seoul), 50 uT; stronger where distorted
        b = 50.0 * (1 + 0.02 * abs(dist))
        bw = [0.0, 0.0, b * math.cos(math.radians(53)), -b * math.sin(math.radians(53))]
        bs = qmul(qmul([qm[0], -qm[1], -qm[2], -qm[3]], bw), qm)[1:]
        poor = "magpoor" in self.faults and i == 5
        return qm, (0.35 if poor else 0.05), [v + random.gauss(0, 0.3) for v in bs], (1 if poor else 3), (1 if poor else 3)

    # ---------------- motion ----------------
    def jig_face(self, t):
        """Jig orientation (world) at time t: flat (+z up); with extras on each face 17 s, then a 3 s turn."""
        faces = [qaxis([1, 0, 0], 0), qaxis([1, 0, 0], 180), qaxis([0, 1, 0], -90), qaxis([0, 1, 0], 90),
                 qaxis([1, 0, 0], 90), qaxis([1, 0, 0], -90)]
        if not self.extras:
            return faces[0], False
        k, r = divmod(t - self.extras_t0, 20.0)
        a, b = faces[int(k) % 6], faces[int(k + 1) % 6]
        if r < 17:
            return a, False
        f = (r - 17) / 3
        d = 1 if sum(x * y for x, y in zip(a, b)) >= 0 else -1
        q = [(1 - f) * x + f * d * y for x, y in zip(a, b)]
        n = math.sqrt(sum(v * v for v in q))
        return [v / n for v in q], True

    def quats(self, t):
        if self.jig:
            face, self.moving = self.jig_face(t)
            out = []
            for i in range(len(NAMES)):
                q = qmul(qmul(qaxis([0, 0, 1], self.heads[i]), face), self.mount[i])
                q = [v + random.gauss(0, 0.0003) for v in q]
                n = math.sqrt(sum(v * v for v in q))
                out.append([v / n for v in q])
            return out
        self.moving = False
        ph = t % 16.0                                               # 16 s cycle: stand still 8 s, then bend for 8 s
        act = 0.0 if ph < 8 else math.sin(math.pi * (ph - 8) / 8.0)
        flex = 50 * act ** 2                                        # 0..50 deg forward bend
        self.bend = act ** 2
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
            old_frame = self.frame
            self.frame, self.recording, self.rec_frames = 0, True, 0
            for n in range(1, 1000):
                nm = f"TRIAL{n:03d}.CSV"
                if nm not in self.files:
                    break
            self.trial = nm
            self.files[nm] = bytearray((self.header() + "\n").encode())
            self.say(f"@rec start file={nm} sd=ok")
            if self.out_of_order:
                self.send("F", struct.pack("<IIBBB", old_frame, t_us, 0x3F, 0x3F, len(NAMES))
                          + struct.pack(f"<{4 * len(NAMES)}h", *([16384, 0, 0, 0] * len(NAMES)))
                          + struct.pack(f"<{len(NAMES)}i", *([1000] * len(NAMES))))
        q = self.quats(t_us / 1e6)
        ages = [random.randint(300, 7000) for _ in NAMES]
        okb = sum(b << i for i, b in enumerate(self.ok))
        frb = sum(1 << i for i in range(len(NAMES)) if self.ok[i] and not (self.stall[i] and random.random() < 0.5))
        p = struct.pack("<IIBBB", self.frame, t_us, okb, frb, len(NAMES))
        p += struct.pack(f"<{4 * len(NAMES)}h", *[max(-32768, min(32767, round(v * 16384))) for qq in q for v in qq])
        p += struct.pack(f"<{len(NAMES)}i", *ages)
        xs = None
        xnew = 0
        if self.extras and (self.xs_hold is None or self.frame % (EXTRAS_US // FRAME_US) == 0):
            xs = []
            for i, qq in enumerate(q):
                c = [qq[0], -qq[1], -qq[2], -qq[3]]          # gravity in sensor axes: conj(q) (0, 0, g) q
                gs = qmul(qmul(c, [0, 0, 0, 9.80]), qq)[1:]
                acc = [gs[k] * self.acc_scale[i][k] + self.acc_bias[i][k] + random.gauss(0, 0.02) for k in range(3)]
                gyr = [self.gyr_bias[i][k] + random.gauss(0, 0.002) + (random.gauss(0, 0.6) if self.moving else 0) for k in range(3)]
                xs.append((acc, gyr))
            self.xs_hold, xnew = xs, okb
        if self.extras:
            xs = self.xs_hold
            xp = struct.pack("<IBBB", self.frame, len(NAMES), xnew, xnew)
            xp += struct.pack(f"<{6 * len(NAMES)}h", *[max(-32768, min(32767, round(v * (256 if k < 3 else 512))))
                                                       for a, g in xs for k, v in enumerate(a + g)])
            if not self._lost():
                self.send("X", xp)
        ms, mnew = None, 0
        if self.mag_us:
            if self.ms_hold is None or self.frame % max(1, self.mag_us // FRAME_US) == 0:
                self.ms_hold, mnew = [self.mag_sample(i, qq) for i, qq in enumerate(q)], okb
            ms = self.ms_hold
            mp = struct.pack("<IBBB", self.frame, len(NAMES), mnew, mnew)
            c16 = lambda v: max(-32768, min(32767, round(v)))
            for qm, err, bs, racc, macc in ms:
                mp += struct.pack("<4hh3hB", *[c16(v * 16384) for v in qm], c16(err * 4096), *[c16(v * 16) for v in bs], racc | macc << 2)
            if mnew and not self._lost():                  # only with a frame that has a new sample, as the firmware
                self.send("M", mp)
        if not self._lost() and not (self.recording and self.rec_frames < self.head_lost):
            self.send("F", p)
        if self.recording:
            line = f"F,{self.frame},{t_us}" + "".join(f",{self.ok[i]},1,{a[0]:.5f},{a[1]:.5f},{a[2]:.5f},{a[3]:.5f}" for i, a in enumerate(q))
            line += "".join(f",{a}" for a in ages)
            if xs:
                line += "".join(f",{a[0]:.4f},{a[1]:.4f},{a[2]:.4f},{g[0]:.5f},{g[1]:.5f},{g[2]:.5f},{(xnew >> i) & 1},{(xnew >> i) & 1}"
                                for i, (a, g) in enumerate(xs))
            if ms:
                line += "".join(f",{m[0][0]:.5f},{m[0][1]:.5f},{m[0][2]:.5f},{m[0][3]:.5f},{m[1]:.4f},{m[2][0]:.2f},{m[2][1]:.2f},{m[2][2]:.2f},"
                                f"{m[3]},{m[4]},{(mnew >> i) & 1},{(mnew >> i) & 1}" for i, m in enumerate(ms))
            line += "\n"
            self.files[self.trial] += line.encode()
            self.rec_frames += 1
            if self.tail_left:
                self.tail_left -= 1
                if not self.tail_left:
                    self.recording, self.trial = False, None
        self.frame += 1

    def _lost(self):
        lost = bool(self.drop) and random.random() < self.drop
        if not self.radio_down:
            self.radio_lost += lost
            self.radio_rx += not lost
        return lost

    def dongle_status(self):
        up = int(time.perf_counter() - self.t0)
        self.send("B", (f"@dongle name=IMU-DONGLE-SIM ver=1.0 mac=AABBCC000001 link={0 if self.radio_down else 1} "
                        f"peer={'-' if self.radio_down else 'IMU-WIFI-SIM'} peer_mac={'-' if self.radio_down else 'AABBCC0000B1'} ch=6 "
                        f"rssi={0 if self.radio_down else -52} rate={self.rate} pair={self.pair} rx_s={self.radio_rx} "
                        f"lost={self.radio_lost} late=0 rx_r={self.good_pkts} dup=0 tx_r={self.link_rx} retx=0 fail=0 usb_drop=0 "
                        f"rx_over=0 links={self.radio_links} up_s={up}").encode())
        self.send("B", f"@seen name=IMU-WIFI-SIM mac=AABBCC0000B1 rssi=-52 ch=6 linked={0 if self.radio_down else 1} age_ms=40".encode())
        self.send("B", b"@seen name=IMU-WIFI-0002 mac=AABBCC0000B2 rssi=-71 ch=6 linked=0 age_ms=90")

    def set_radio(self, up):
        """Test hook: the radio link between the dongle and the board goes down / comes back."""
        with self.lock:
            self.radio_down = not up
            self.radio_links += 1 if up else 0
            self.dongle_status()

    def stat(self):
        rec = 1 if self.recording else 0
        hz = ",".join(f"{n}:{(55.0 if self.stall[i] else 111.1) + random.uniform(-0.4, 0.4):.1f}" if self.ok[i] else f"{n}:0.0"
                      for i, n in enumerate(NAMES))
        errA = 3 * int(time.perf_counter() - self.t0) if any(self.stall[:3]) else 0
        errB = 3 * int(time.perf_counter() - self.t0) if any(self.stall[3:]) else 0
        self.say(f"@stat frame={self.frame} rec={rec} recframes={self.rec_frames} sd=ok file={self.trial or self.last_trial or '-'} "
                 f"ovr=0 dump={1 if self.dump else 0} free_mb=29000 hz={hz} ok={''.join(map(str, self.ok))} "
                 f"i2c_err={errA},{errB} missed=0 link_drop=0 link_bad=0 link_rx={self.link_rx} maxloop=900 up_s={int(time.perf_counter() - self.t0)}"
                 + (f" mhz={','.join(f'{n}:{1e6 / self.mag_us:.1f}' for n in NAMES)} racc={''.join(str(m[3]) for m in self.ms_hold)} "
                    f"macc={''.join(str(m[4]) for m in self.ms_hold)}" if self.mag_us and self.ms_hold else ""))
        self.send("B", (f"@bridge name=IMU-WIFI-SIM ver=1.0 mode=sim ssid=localhost ip=127.0.0.1 rssi=-48 ch=6 port={self.port} "
                       f"rx={self.good_pkts} bad=0 to_teensy={self.link_rx * 7} drops=0 up_s={int(time.perf_counter() - self.t0)} client=1"
                       + (f" now=1 via=now now_peer=AABBCC000001 now_rssi=-50 now_rate={self.rate} now_s={self.radio_rx + self.radio_lost} "
                          f"now_r={self.good_pkts} now_retx=0 now_fail=0 now_sdrop=0 now_rdrop=0 now_links={self.radio_links}"
                          if self.dongle else "")).encode())
        if self.dongle:
            self.dongle_status()
        for i, n in enumerate(NAMES):                      # "flaky:<name>": a loose IMU cable (see the top of this file)
            if f"flaky:{n}" in self.faults and self.ok[i] and int(time.perf_counter() - self.t0) % 8 == 5:
                threading.Thread(target=self.lose, args=(i, "i2c"), daemon=True,      # lose() takes the lock held here
                                 kwargs={"kept": True, "down_ms": 300, "extra": " nomux=0 noimu=3 errs=3"}).start()

    # ---------------- commands ----------------
    def cmd(self, c):
        if self.reset_parse(c):
            return
        if c == "i":
            self.info()
        elif c == "h":
            h = self.header()                              # as the firmware: in pieces of at most 900 characters
            i, part = 0, 0
            while i < len(h):
                e = len(h) if len(h) - i <= 900 else h.rfind(",", i, i + 900)
                self.say(("# columns+ " if part else "# columns: ") + h[i:e])
                i, part = e, part + 1
        elif c == "s":
            for n in NAMES:
                self.say(f"# {n} ok=1 addr=0x4A updates={self.frame} empty_reads=0 fresh_frames=100.0%")
        elif c in "aA":
            if self.recording or self.start_pending:
                self.say("# extras: not while recording")
            else:
                self.extras = c == "a"
                self.extras_t0 = time.perf_counter() - self.t0
                self.xs_hold = None
                self.say(f"@extras {'on' if self.extras else 'off'}")
                self.info()
        elif c == "p":
            self.say(f"@pong rx={self.link_rx}")
        elif c == "r":
            self.say("# restarting pods")
            for i, n in enumerate(NAMES):
                bus, ch, st = "A" if i < 3 else "B", i % 3, self.state[i]
                text = {"ok": f"OK (mux {bus} ch{ch}, addr 0x4A, report every 7 ms)",
                        "nomux": f"mux {bus} did not answer at 0x70 (ch{ch})",
                        "noimu": f"no BNO08x on mux {bus} ch{ch} (tried 0x4A, 0x4B)",
                        "nostart": f"answered but sent no quaternion after the start command (mux {bus} ch{ch}, addr 0x4A)",
                        "lost": f"stopped reporting (mux {bus} ch{ch}); setting it up again",
                        "reset": f"its bus is being power-cycled"}[st]
                self.say(f"# {n}: {text}")
                self.say(f"@pod {n} bus={bus} ch={ch} addr={'4A' if st in ('ok', 'nostart', 'lost') else '-'} state={st}")
            self.info()
        elif c == "k":                                     # as scanMuxes(): what answers on every mux channel, then the IMUs start again
            if self.recording:
                return self.say("# scan: not while recording")
            for k, bus in enumerate("AB"):
                if f"bus{bus}" in self.faults:
                    self.say(f"@scan bus={bus} mux=none")
                    continue
                chs = " ".join(f"ch{c}={'4A' if c < 3 and f'imu:{NAMES[3 * k + c]}' not in self.faults else '-'}" for c in range(4))
                self.say(f"@scan bus={bus} mux=ok {chs}")
            for i in range(len(NAMES)):
                self.state[i], self.ok[i] = "starting", 0
                self.later(0.4 + 0.05 * i, lambda i=i: self.pod(i, self.native(i)))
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
                tail = 3 if self.out_of_order else 0
                self.last_trial = self.trial
                self.say(f"# SD: {self.trial} closed: {self.rec_frames + tail} frames, 0 buffer overruns")
                self.say(f"@rec stop file={self.trial} frames={self.rec_frames + tail} missed=0")
                if tail:
                    self.tail_left = tail
                else:
                    self.recording, self.trial = False, None
        elif c == "D":
            if not self.last_trial:
                self.say("@dump none reason=no-file")
            else:
                self.dump_start(self.last_trial)
        elif c == "n" and self.dump:
            self.dump["acked"] = min(len(self.dump["data"]), self.dump["acked"] + DUMP_ACK)
            self.dump["t"] = time.time()
        elif c == "x" and self.dump:
            self.say(f"@dump aborted file={self.dump['name']} bytes={self.dump['sent']}")
            self.dump = None

    def dump_start(self, name):                            # as dumpStart() / fetchTrial() in the firmware
        if self.dump:
            return self.say(f"@dump busy file={self.dump['name']}")
        if name not in self.files or name == "TRIAL000.CSV":
            return self.say(f"@dump none reason=no-such-file file={name}")
        if self.recording and name == self.trial:
            return self.say("@dump none reason=recording")
        data = bytes(self.files[name])
        self.dump = {"name": name, "data": data, "sent": 0, "acked": 0, "t": time.time()}
        self.say(f"@dump begin file={name} bytes={len(data)} ack={DUMP_ACK}")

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
                if buf[j + 1] == ord("Z") and bytes(buf[j + 4: j + 4 + n]) == b"restart":   # for the bridge itself
                    del buf[: j + 6 + n]
                    with self.lock:
                        self.reboot("user", bridge=True)
                    break
                if buf[j + 1] == ord("Y") and self.dongle:                    # for the dongle itself
                    y = bytes(buf[j + 4: j + 4 + n]).decode(errors="replace")
                    with self.lock:
                        if y.startswith("pair "):
                            self.pair = y[5:]
                        elif y.startswith("rate "):
                            self.rate = int(y[5:])
                        self.dongle_status()
                elif self.dongle and self.radio_down:
                    pass                                            # no radio link: the command is lost
                elif buf[j + 1] == ord("C") and "rx" not in self.faults:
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
                if time.perf_counter() < self.blocked_until:   # rebooting: refuse
                    c.close()
                    raise BlockingIOError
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
                due = [t for t in self.timers if t[0] <= now]
                if due:
                    self.timers = [t for t in self.timers if t[0] > now]
                    for _, fn in due:
                        fn()
                if now - last_s >= 1.0:
                    last_s = now
                    self.stat()
                    self.service_auto()
                    try:
                        udp.sendto(f"IMUWIFI name=IMU-WIFI-SIM ver=1.0 mode=sim ssid=localhost ip=127.0.0.1 rssi=-48 "
                                   f"port={self.port} client={1 if self.conn else 0}".encode(), ("127.0.0.1", 3334))
                    except OSError:
                        pass
                self.dump_service()
            time.sleep(0.002)


def start_background(drop=0.0, port=3333, faults=(), jig=False, dongle=False):
    s = Sim(drop, port, faults, jig, dongle)
    threading.Thread(target=s.run, daemon=True, name="sim").start()
    time.sleep(0.2)
    return s


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--drop", type=float, default=0.0, help="fraction of frames lost on the link")
    ap.add_argument("--port", type=int, default=3333)
    ap.add_argument("--fault", default="", help="comma list, see the top of this file")
    ap.add_argument("--jig", action="store_true", help="IMUs in a jig; with extras on it rests on its 6 faces in turn")
    ap.add_argument("--dongle", action="store_true", help="look like the USB dongle (connect with kind dongle, tcp:127.0.0.1:port)")
    a = ap.parse_args()
    Sim(a.drop, a.port, [f for f in a.fault.split(",") if f], a.jig, a.dongle).run()
