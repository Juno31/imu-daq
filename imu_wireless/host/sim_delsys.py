"""A fake Trigno SDK server (Trigno Control Utility) for tests and for trying the GUI without a base station.

    python server.py --sim --sim-delsys          (GUI with the board simulator and this)

Speaks the subset of MAN-025-3-5 that delsys.py uses: command port (replies end with <CR><LF><CR><LF>), EMG port
(16 x float32 LE per sample) and AUX port (144 x float32 LE per sample), 13.5 ms frames of 27 EMG + 2 AUX samples
(2000 / 148.148 Hz). The greeting text is made up: the guide only says the server returns its version.

pattern=True: EMG channel c (1..16) of sample k = (k % 65536) + c / 16, AUX index j of sample k = (k % 65536) + j / 256
(exact in float32), so a test can check every value. Reply framing, the 3.5.9 greeting, the
answer delay of START / STOP (start_delay_s) and MAX SAMPLES = 0 without sensors copy a real TCU 3.5.9 (2026-12-04). Otherwise: EMG-like noise bursts and a 1 g accelerometer.
t_sample0 is the PC time the first sample was "taken"; latency_s delays every frame on the wire.
"""
import math
import random
import socket
import struct
import threading
import time

FRAME_S, EMG_PER_FRAME, AUX_PER_FRAME = 0.0135, 27, 2
# Avanti (type O) modes as read back from the lab's sensor (TCU 3.5.9, 2026-12-04) and guide MAN-025-3-5 table 7.1:
# mode -> (EMG samples per 13.5 ms frame = native rate, AUX channels, AUX samples per frame)
MODES = {m: (26, 3, 2) for m in range(8)}              # EMG 1925.9 Hz + accelerometer / gyroscope 148.1 Hz
MODES.update({40: (29, 0, 2), 66: (24, 4, 1), 67: (20, 4, 1)})   # EMG only 2148.1 Hz; EMG + orientation


class SimTrigno:
    def __init__(self, base_port=0, paired=(1, 2, 3, 4), pattern=False, latency_s=0.0, start_delay_s=0.0):
        self.paired = set(paired)
        self.inactive = set()                            # paired but switched off / out of range
        self.cmd_conns = []
        self.modes = {}                                  # slot -> mode (default 0)
        self.bc = True                                   # BACKWARDS COMPATIBILITY ON: port 50043 at 2000 Hz
        self.master = None                               # the command connection that may START (first one, or MASTER)
        self.setmode_delay_s = 0.05                      # TCU 3.5.9: SETMODE answered after 0.62-0.64 s
        self.pattern, self.latency_s = pattern, latency_s
        self.start_delay_s = start_delay_s                # as TCU 3.5.9: START / STOP answered 1.5-2.7 s later
        self.running = False
        self.t_sample0 = None
        self.k_emg = self.k_aux = 0
        self.commands = []                               # (PC time, command) as received
        self.data_conns = {"emg": [], "aux": []}
        self.refuse_start = False                        # answer START with CANNOT COMPLETE
        self.slow = {}                                   # command -> seconds its answer is held back (once)
        self.mute = False                                # hung utility: accepts connections, sends nothing
        self.silent = False                              # START is OK but no data comes
        self.shape = None                                # shape(k, c, t) -> EMG value in V (t = PC time sample k was taken)
        self.socks = []
        ports = []
        for i, off in enumerate((0, 3, 4)):
            s = socket.socket()
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            s.bind(("127.0.0.1", base_port + off if base_port else 0))
            s.listen(4)
            self.socks.append(s)
            ports.append(s.getsockname()[1])
        self.ports = tuple(ports)
        threading.Thread(target=self._accept_cmd, daemon=True).start()
        for name, s in (("emg", self.socks[1]), ("aux", self.socks[2])):
            threading.Thread(target=self._accept_data, args=(name, s), daemon=True).start()
        threading.Thread(target=self._stream, daemon=True).start()

    def _accept_cmd(self):
        while True:
            try:
                c, _ = self.socks[0].accept()
            except OSError:
                return
            self.cmd_conns.append(c)
            threading.Thread(target=self._serve_cmd, args=(c,), daemon=True).start()

    def _accept_data(self, name, s):
        while True:
            try:
                c, _ = s.accept()
            except OSError:
                return
            self.data_conns[name].append(c)

    def native(self):
        """EMG samples per frame on the port: 27 (2000 Hz) with backwards compatibility, else the fastest sensor."""
        if self.bc:
            return EMG_PER_FRAME
        return max([MODES.get(self.modes.get(n, 0), MODES[0])[0] for n in self.paired] or [EMG_PER_FRAME])

    def reply(self, cmd, conn=None):
        u = cmd.upper()
        if conn is not None and self.master is None:
            self.master = conn
        if u == "MASTER":
            self.master = conn
            return "NEW MASTER"                          # as TCU 3.5.9 (2026-12-04)
        if u == "START" and conn is not None and self.master is not conn:
            return "CONNECTION NOT MASTER"
        if u == "START":
            if self.refuse_start or self.running:
                return "CANNOT COMPLETE"
            time.sleep(self.start_delay_s)
            self.k_emg = self.k_aux = 0
            self.t_sample0 = time.time()
            self.running = True
            return "OK"
        if u == "STOP":
            self.running = False
            time.sleep(self.start_delay_s)
            return "OK"
        if u in ("ENDIAN LITTLE", "BACKWARDS COMPATIBILITY ON", "BACKWARDS COMPATIBILITY OFF", "UPSAMPLE ON"):
            if self.running:
                return "CANNOT COMPLETE"
            if u.startswith("BACKWARDS"):
                self.bc = u.endswith(" ON")
            return "OK"
        none = not self.paired                           # TCU 3.5.9 answers 0 with no sensor paired
        if u in ("BASE SERIAL?", "BASE FIRMWARE?"):        # TCU 3.5.9 ends these two with three <CR><LF>
            return {"BASE SERIAL?": "BID: 0001", "BASE FIRMWARE?": "Firmware: SIMULATED"}[u] + "\r\n"
        nat = max([MODES.get(self.modes.get(n, 0), MODES[0])[0] for n in self.paired] or [0])
        fixed = {"FRAME INTERVAL?": "0.0135", "MAX SAMPLES EMG?": str(nat),   # native rate (TCU 3.5.9), port is 27/frame
                 "MAX SAMPLES AUX?": "0" if none else str(AUX_PER_FRAME),
                 "BACKWARDS COMPATIBILITY?": "YES" if self.bc else "NO", "UPSAMPLING?": "UPSAMPLING ON", "ENDIANNESS?": "LITTLE",
                 "BASE SERIAL?": "BID: 0001", "BASE FIRMWARE?": "Firmware: SIMULATED", "TRIGGER?": "START OFF STOP OFF"}
        if u in fixed:
            return fixed[u]
        p = u.split()
        if len(p) >= 3 and p[0] == "SENSOR" and p[1].isdigit():
            n, q = int(p[1]), " ".join(p[2:])
            on = n in self.paired
            m = self.modes.get(n, 0)
            e, a, ap = MODES.get(m, MODES[0])
            ans = {"PAIRED?": "YES" if on else "NO", "ACTIVE?": "YES" if on and n not in self.inactive else "NO",
                   "TYPE?": "O", "MODE?": str(m), "STARTINDEX?": str(n), "EMGCHANNELCOUNT?": "1",
                   "AUXCHANNELCOUNT?": str(a), "CHANNELCOUNT?": str(1 + a)}
            if q in ans:
                return ans[q]
            if p[2] == "SETMODE" and len(p) == 4 and p[3].isdigit():
                if self.running:
                    return "CANNOT COMPLETE"
                if not on:
                    return "CANNOT COMPLETE"
                time.sleep(self.setmode_delay_s)
                self.modes[n] = int(p[3])
                return f"SENSOR {n} SET TO MODE {int(p[3])}"
            if p[2] == "CHANNEL" and len(p) == 5 and p[3].isdigit() and on:
                k = int(p[3])
                if not 1 <= k <= 1 + a:
                    return "CANNOT COMPLETE"
                if p[4] == "RATE?":
                    return repr((e if k == 1 else ap) / FRAME_S)
                if p[4] == "UNITS?":
                    return "V" if k == 1 else "g"
        return "INVALID COMMAND"

    def _serve_cmd(self, c):
        if self.mute:
            return
        c.sendall(b"Delsys Trigno System Digital Protocol Version 3.5.9 \r\n\r\n")   # as TCU 3.5.9 (simulated)
        buf = b""
        while True:
            try:
                d = c.recv(4096)
            except OSError:
                return
            if not d:
                return
            buf += d
            while b"\r\n\r\n" in buf:
                msg, buf = buf.split(b"\r\n\r\n", 1)
                cmd = msg.decode("ascii", "replace").strip()
                if not cmd:
                    continue
                self.commands.append((time.time(), cmd))
                time.sleep(self.slow.pop(cmd.upper(), 0))            # a late answer (the base busy with a sensor)
                try:
                    c.sendall(self.reply(cmd, c).encode() + b"\r\n\r\n")
                except OSError:
                    return

    def _emg(self, k, c):
        if self.pattern:
            return (k % 65536) + c / 16
        if self.shape is not None:
            return self.shape(k, c, self.t_sample0 + k / 2000.0)
        burst = 1.0 if (k // 2000) % 2 else 0.1
        return random.gauss(0, 50e-6 * burst)

    def _aux(self, k, j):
        if self.pattern:
            return (k % 65536) + j / 256
        return (1.0 if j % 9 == 2 else 0.0) + 0.01 * math.sin(k / 30 + j)

    def _send(self, name, payload):
        for c in list(self.data_conns[name]):
            try:
                c.sendall(payload)
            except OSError:
                self.data_conns[name].remove(c)

    def _stream(self):
        nxt = None
        while True:
            if not self.running or self.silent:
                nxt = None
                time.sleep(0.002)
                continue
            if nxt is None:
                nxt = self.t_sample0 + FRAME_S + self.latency_s
            d = nxt - time.time()
            if d > 0:
                time.sleep(min(d, 0.005))
                continue
            k0, a0, ne = self.k_emg, self.k_aux, self.native()
            emg = struct.pack(f"<{ne * 16}f", *[self._emg(k0 + i, c) for i in range(ne) for c in range(1, 17)])
            aux = struct.pack(f"<{AUX_PER_FRAME * 144}f", *[self._aux(a0 + i, j) for i in range(AUX_PER_FRAME) for j in range(144)])
            self.k_emg += ne
            self.k_aux += AUX_PER_FRAME
            # split each block at an odd byte so the client has to put samples back together
            for name, blob in (("emg", emg), ("aux", aux)):
                cut = 4 * 16 * 3 + 7 if name == "emg" else 4 * 144 + 13
                self._send(name, blob[:cut])
                self._send(name, blob[cut:])
            nxt += FRAME_S

    def close(self):
        self.running = False
        for s in self.socks:
            try:
                s.shutdown(socket.SHUT_RDWR)             # wakes a thread blocked in accept(): the port really closes
            except OSError:
                pass
            try:
                s.close()
            except OSError:
                pass
        for c in self.cmd_conns:                         # the utility closed: its connections end too
            try:
                c.shutdown(socket.SHUT_RDWR)
                c.close()
            except OSError:
                pass
        for cs in self.data_conns.values():
            for c in cs:
                try:
                    c.close()
                except OSError:
                    pass


def start_background(**kw):
    return SimTrigno(**kw)
