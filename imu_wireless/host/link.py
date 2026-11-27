"""Link to the wireless IMU logger: over WiFi (TCP to the ESP32 bridge) or USB (the Teensy's serial port).

Both carry the same packets (see firmware/teensy_imu_wifi/teensy_imu_wifi.ino):
    A5 | type u8 | len u16 | payload | Fletcher-16 over type, len and payload
    'F' frame, 'T' text line, 'D' SD file chunk, 'B' bridge status (WiFi only)
Commands to the Teensy: over WiFi as 'C' packets, over USB as plain characters (after 'b' = packets on USB).

Link(on_frame, on_text, on_dump, on_bridge) runs one reader thread. Beacons() listens for the bridges'
UDP broadcasts so the GUI can list them.
"""
import socket
import struct
import threading
import time

try:
    import serial                      # pyserial, only for USB
    import serial.tools.list_ports
except ImportError:                     # WiFi works without it
    serial = None

TCP_PORT, BEACON_PORT = 3333, 3334
MAX_PAYLOAD = 1024
Q14 = 1.0 / 16384.0


def fletcher(data):
    s1 = s2 = 0
    for b in data:
        s1 = (s1 + b) & 0xFF
        s2 = (s2 + s1) & 0xFF
    return s1, s2


def packet(ptype, payload=b""):
    body = bytes([ptype]) + struct.pack("<H", len(payload)) + payload
    s1, s2 = fletcher(body)
    return b"\xA5" + body + bytes([s1, s2])


def parse_kv(text):
    """'@stat frame=12 rec=0 hz=T1:120.0,T7:119.8' -> ('stat', {'frame': '12', ...})"""
    parts = text.split()
    head = parts[0].lstrip("@") if parts else ""
    kv = {}
    for p in parts[1:]:
        if "=" in p:
            k, v = p.split("=", 1)
            kv[k] = v
        else:
            kv.setdefault("_", []).append(p)
    return head, kv


def decode_frame(p):
    """'F' payload -> dict(frame, t_us, ok[], fresh[], q[[w,x,y,z]...], age_us[])"""
    if len(p) < 11:
        return None
    frame, t_us, okb, frb, n = struct.unpack_from("<IIBBB", p, 0)
    if len(p) < 11 + 12 * n:
        return None
    q = struct.unpack_from(f"<{4 * n}h", p, 11)
    ages = struct.unpack_from(f"<{n}i", p, 11 + 8 * n)
    return {"frame": frame, "t_us": t_us,
            "ok": [(okb >> i) & 1 for i in range(n)], "fresh": [(frb >> i) & 1 for i in range(n)],
            "q": [[q[4 * i + k] * Q14 for k in range(4)] for i in range(n)], "age_us": list(ages)}


class Parser:
    """Byte stream -> (type, payload) packets; anything that does not check out is counted and skipped."""

    def __init__(self):
        self.buf = bytearray()
        self.bad = 0
        self.text_bytes = 0          # bytes outside packets (USB text mode, ESP32 boot messages)

    def feed(self, data):
        self.buf += data
        out = []
        b = self.buf
        i = 0
        while True:
            j = b.find(0xA5, i)
            if j < 0:
                self.text_bytes += len(b) - i
                i = len(b)
                break
            self.text_bytes += j - i
            if len(b) - j < 4:
                i = j
                break
            n = b[j + 2] | (b[j + 3] << 8)
            if n > MAX_PAYLOAD:
                self.bad += 1
                i = j + 1
                continue
            if len(b) - j < 6 + n:
                i = j
                break
            s1, s2 = fletcher(b[j + 1: j + 4 + n])
            if b[j + 4 + n] != s1 or b[j + 5 + n] != s2:
                self.bad += 1
                i = j + 1
                continue
            out.append((chr(b[j + 1]), bytes(b[j + 4: j + 4 + n])))
            i = j + 6 + n
        del self.buf[:i]
        return out


class Link:
    def __init__(self, on_frame, on_text, on_dump=None, on_bridge=None, on_state=None):
        self.on_frame, self.on_text, self.on_dump, self.on_bridge = on_frame, on_text, on_dump, on_bridge
        self.on_state = on_state or (lambda *a: None)
        self.kind = None            # "wifi" / "usb"
        self.addr = None
        self.sock = None
        self.ser = None
        self.thread = None
        self.stop_evt = threading.Event()
        self.wlock = threading.Lock()
        self.parser = Parser()
        self.connected = False
        self.error = None
        self.rx_bytes = 0
        self.last_rx = 0.0
        self.want = None            # (kind, addr) to keep reconnecting to

    # ---------------- connect ----------------
    def connect(self, kind, addr):
        self.close()
        self.want = (kind, addr)
        self.stop_evt.clear()
        self.thread = threading.Thread(target=self._run, daemon=True, name="link")
        self.thread.start()

    def close(self):
        self.want = None
        self.stop_evt.set()
        self._drop()
        if self.thread and self.thread is not threading.current_thread():
            self.thread.join(timeout=2)
        self.thread = None

    def _open(self, kind, addr):
        self.parser = Parser()
        if kind == "wifi":
            host, _, port = addr.partition(":")
            s = socket.create_connection((host, int(port or TCP_PORT)), timeout=4)
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
            s.settimeout(0.2)
            self.sock = s
        elif kind == "usb":
            if serial is None:
                raise RuntimeError("pyserial is not installed (pip install pyserial)")
            self.ser = serial.Serial(addr, 115200, timeout=0.05)
            self.ser.dtr = True
            time.sleep(0.1)
            self.ser.reset_input_buffer()
            self.ser.write(b"qb")             # USB: no text frame lines, packets instead
        else:
            raise ValueError(f"unknown link kind {kind}")
        self.kind, self.addr = kind, addr
        self.connected, self.error = True, None
        self.last_rx = time.time()

    def _drop(self):
        self.connected = False
        for o in (self.sock, self.ser):
            try:
                if o:
                    o.close()
            except Exception:
                pass
        self.sock = self.ser = None

    def _read(self):                     # USB (the TCP socket is read in _run)
        if self.ser:
            n = self.ser.in_waiting
            return self.ser.read(n or 1)
        return b""

    def _run(self):
        backoff = 0.5
        while not self.stop_evt.is_set() and self.want:
            kind, addr = self.want
            try:
                self._open(kind, addr)
                self.on_state("connected", f"{kind} {addr}")
                self.send("i")
                self.send("h")
                backoff = 0.5
                while not self.stop_evt.is_set():
                    if self.sock:
                        try:
                            data = self.sock.recv(65536)
                            if not data:
                                raise ConnectionError("the bridge closed the connection")
                        except socket.timeout:
                            data = b""
                    else:
                        data = self._read()
                    now = time.time()
                    if data:
                        self.rx_bytes += len(data)
                        self.last_rx = now
                        for t, p in self.parser.feed(data):
                            self._dispatch(t, p)
                    elif now - self.last_rx > 4.0:
                        raise ConnectionError("no data for 4 s")
            except Exception as e:  # noqa: BLE001 - any link failure: report, wait, retry
                was = self.connected
                self._drop()
                self.error = str(e)
                if self.stop_evt.is_set() or not self.want:
                    break
                self.on_state("lost" if was else "failed", str(e))
                self.stop_evt.wait(backoff)
                backoff = min(backoff * 2, 3.0)
        self._drop()
        self.on_state("disconnected", "")

    def _dispatch(self, t, p):
        if t == "F":
            f = decode_frame(p)
            if f:
                self.on_frame(f)
        elif t == "T":
            self.on_text(p.decode("utf-8", "replace"))
        elif t == "D" and self.on_dump and len(p) >= 4:
            self.on_dump(struct.unpack_from("<I", p)[0], p[4:])
        elif t == "B" and self.on_bridge:
            self.on_bridge(p.decode("utf-8", "replace"))

    # ---------------- commands ----------------
    def send(self, chars):
        data = chars.encode()
        with self.wlock:
            try:
                if self.sock:
                    self.sock.sendall(packet(ord("C"), data))
                    return True
                if self.ser:
                    self.ser.write(data)
                    return True
            except Exception as e:  # noqa: BLE001
                self.error = str(e)
        return False


def list_ports():
    if serial is None:
        return []
    out = []
    for p in serial.tools.list_ports.comports():
        teensy = (p.vid == 0x16C0) or "teensy" in (p.description or "").lower()
        out.append({"port": p.device, "desc": p.description or "", "teensy": teensy})
    out.sort(key=lambda d: (not d["teensy"], d["port"]))
    return out


class Beacons:
    """Bridges heard on UDP 3334 in the last 10 s: {name: {ip, port, rssi, mode, ssid, client, seen}}."""

    def __init__(self):
        self.found = {}
        self.error = None
        self.lock = threading.Lock()
        threading.Thread(target=self._run, daemon=True, name="beacons").start()

    def _run(self):
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            s.bind(("", BEACON_PORT))
        except OSError as e:
            self.error = f"cannot listen on UDP {BEACON_PORT}: {e}"
            return
        while True:
            try:
                data, src = s.recvfrom(2048)
            except OSError:
                time.sleep(0.5)
                continue
            text = data.decode("utf-8", "replace")
            if not text.startswith("IMUWIFI "):
                continue
            _, kv = parse_kv("@" + text)
            name = kv.get("name", src[0])
            with self.lock:
                self.found[name] = {"name": name, "ip": kv.get("ip", src[0]), "port": int(kv.get("port", TCP_PORT)),
                                    "rssi": int(kv.get("rssi", 0) or 0), "mode": kv.get("mode", ""),
                                    "ssid": kv.get("ssid", ""), "client": kv.get("client") == "1", "seen": time.time()}

    def list(self):
        now = time.time()
        with self.lock:
            return [dict(v, age_s=round(now - v["seen"], 1)) for v in self.found.values() if now - v["seen"] < 10]
