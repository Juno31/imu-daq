"""Link to the wireless IMU logger: over WiFi (TCP to the ESP32 bridge), over the USB dongle (XIAO ESP32-C3 on a COM
port, ESP-NOW to the bridge; firmware/esp32_espnow_dongle) or over USB (the Teensy's serial port).

Both carry the same packets (see firmware/teensy_imu_wifi/teensy_imu_wifi.ino):
    A5 | type u8 | len u16 | payload | Fletcher-16 over type, len and payload
    'F' frame, 'X' accelerometer + gyroscope of the next frame (extras on), 'M' rotation vector (with magnetometer) +
    magnetic field of the next frame (magnetometer comparison on, firmware 2.5), 'T' text line, 'D' SD file chunk,
    'B' status of the bridge ("@bridge ...", WiFi and dongle) and of the dongle ("@dongle ...", "@seen ...")
Commands to the Teensy: over WiFi and the dongle as 'C' packets, over USB as plain characters (after 'b' = packets
on USB). 'Z' packets are for the bridge, 'Y' packets for the dongle.
A dongle address "tcp:host:port" opens a TCP connection instead of a COM port (the simulated dongle in the tests).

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


def decode_extras(p):
    """'X' payload -> dict(frame, acc [[m/s^2]*3 per IMU], gyr [[rad/s]*3], acc_new[], gyr_new[])"""
    if len(p) < 7:
        return None
    frame, n, ab, gb = struct.unpack_from("<IBBB", p, 0)
    if len(p) < 7 + 12 * n:
        return None
    v = struct.unpack_from(f"<{6 * n}h", p, 7)
    return {"frame": frame, "acc": [[v[6 * i + k] / 256.0 for k in range(3)] for i in range(n)],
            "gyr": [[v[6 * i + 3 + k] / 512.0 for k in range(3)] for i in range(n)],
            "acc_new": [(ab >> i) & 1 for i in range(n)], "gyr_new": [(gb >> i) & 1 for i in range(n)]}


def decode_mag(p):
    """'M' payload -> dict(frame, qm [[w,x,y,z] per IMU] rotation vector (with magnetometer), rv_err [rad] its accuracy
    estimate, mag [[uT]*3] calibrated field in sensor axes, rv_acc / mag_acc [0 unreliable .. 3 high], rv_new[], mag_new[])"""
    if len(p) < 7:
        return None
    frame, n, rb, mb = struct.unpack_from("<IBBB", p, 0)
    if len(p) < 7 + 17 * n:
        return None
    out = {"frame": frame, "qm": [], "rv_err": [], "mag": [], "rv_acc": [], "mag_acc": [],
           "rv_new": [(rb >> i) & 1 for i in range(n)], "mag_new": [(mb >> i) & 1 for i in range(n)]}
    for i in range(n):
        v = struct.unpack_from("<4hh3hB", p, 7 + 17 * i)
        out["qm"].append([v[k] * Q14 for k in range(4)])
        out["rv_err"].append(v[4] / 4096.0)
        out["mag"].append([v[5 + k] / 16.0 for k in range(3)])
        out["rv_acc"].append(v[8] & 3)
        out["mag_acc"].append((v[8] >> 2) & 3)
    return out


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
    def __init__(self, on_frame, on_text, on_dump=None, on_bridge=None, on_state=None, on_extras=None, on_mag=None):
        self.on_frame, self.on_text, self.on_dump, self.on_bridge = on_frame, on_text, on_dump, on_bridge
        self.on_extras = on_extras
        self.on_mag = on_mag
        self.on_state = on_state or (lambda *a: None)
        self.kind = None            # "wifi" / "usb" / "dongle"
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
    # Each connection thread has its own stop event and its own socket / serial port, and only ever closes what it
    # opened itself. A thread left over from an earlier connect (e.g. still in a 4 s WiFi connect attempt) must never
    # close or reopen the port of the next one: two threads on one COM port fail with "access denied", and closing a
    # serial port while another thread reads it can crash Python.
    def connect(self, kind, addr):
        self.close()
        self.want = (kind, addr)
        self.stop_evt = threading.Event()
        self.thread = threading.Thread(target=self._run, args=(self.stop_evt, (kind, addr)), daemon=True, name="link")
        self.thread.start()

    def close(self):
        self.want = None
        self.stop_evt.set()
        sock = self.sock
        if sock:                                  # unblock a recv(); the thread closes the socket itself
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except Exception:
                pass
        if self.thread and self.thread is not threading.current_thread():
            self.thread.join(timeout=5)
        self.connected = False
        self.thread = None

    def _open(self, kind, addr, stop):
        """Open the link; returns the socket or serial port, owned by the calling thread."""
        parser = Parser()
        if kind == "wifi" or (kind == "dongle" and addr.startswith("tcp:")):
            host, _, port = addr[4:].partition(":") if kind == "dongle" else addr.partition(":")
            o = socket.create_connection((host, int(port or TCP_PORT)), timeout=4)
            o.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            o.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
            o.settimeout(0.2)
        elif kind == "usb":
            if serial is None:
                raise RuntimeError("pyserial is not installed (pip install pyserial)")
            o = serial.Serial(addr, 115200, timeout=0.05)
            o.dtr = True
            time.sleep(0.1)
            o.reset_input_buffer()
            o.write(b"qb")                    # USB: no text frame lines, packets instead
        elif kind == "dongle":
            if serial is None:
                raise RuntimeError("pyserial is not installed (pip install pyserial)")
            o = serial.Serial(addr, 115200, timeout=0.05, write_timeout=1.0)
            o.dtr = True
            time.sleep(0.1)
            o.reset_input_buffer()
        else:
            raise ValueError(f"unknown link kind {kind}")
        with self.wlock:
            if stop.is_set():                 # closed or replaced meanwhile: not ours to publish
                o.close()
                raise ConnectionError("link closed")
            self.parser = parser
            self.sock, self.ser = (o, None) if isinstance(o, socket.socket) else (None, o)
            self.kind, self.addr = kind, addr
            self.connected, self.error = True, None
            self.last_rx = time.time()
        return o

    def _drop(self, o):
        """Close this thread's own socket / port; clear the shared fields only if they still point at it."""
        with self.wlock:
            if o is not None and (self.sock is o or self.ser is o):
                self.sock = self.ser = None
                self.connected = False
        try:
            if o is not None:
                o.close()
        except Exception:
            pass

    def _run(self, stop, want):
        backoff = 0.5
        kind, addr = want
        while not stop.is_set():
            o = None
            try:
                o = self._open(kind, addr, stop)
                self.on_state("connected", f"{kind} {addr}")
                self.send("i")
                self.send("h")
                backoff = 0.5
                while not stop.is_set():
                    if isinstance(o, socket.socket):
                        try:
                            data = o.recv(65536)
                            if not data:
                                if stop.is_set():
                                    break
                                raise ConnectionError("the bridge closed the connection" if kind == "wifi"
                                                      else "the dongle closed the connection")
                        except socket.timeout:
                            data = b""
                    else:
                        n = o.in_waiting
                        data = o.read(n or 1)
                    now = time.time()
                    if data:
                        self.rx_bytes += len(data)
                        self.last_rx = now
                        for t, p in self.parser.feed(data):
                            self._dispatch(t, p)
                    elif now - self.last_rx > 4.0:
                        raise ConnectionError("no data for 4 s")
            except Exception as e:  # noqa: BLE001 - any link failure: report, wait, retry
                was = o is not None
                self._drop(o)
                o = None
                if stop.is_set():
                    break
                self.error = str(e)
                self.on_state("lost" if was else "failed", str(e))
                stop.wait(backoff)
                backoff = min(backoff * 2, 3.0)
            finally:
                if o is not None and stop.is_set():
                    self._drop(o)
        if self.stop_evt is stop:                 # not replaced by a newer connection
            self.on_state("disconnected", "")

    def _dispatch(self, t, p):
        if t == "F":
            f = decode_frame(p)
            if f:
                self.on_frame(f)
        elif t == "X" and self.on_extras:
            x = decode_extras(p)
            if x:
                self.on_extras(x)
        elif t == "M" and self.on_mag:
            m = decode_mag(p)
            if m:
                self.on_mag(m)
        elif t == "T":
            self.on_text(p.decode("utf-8", "replace"))
        elif t == "D" and self.on_dump and len(p) >= 4:
            self.on_dump(struct.unpack_from("<I", p)[0], p[4:])
        elif t == "B" and self.on_bridge:
            self.on_bridge(p.decode("utf-8", "replace"))

    # ---------------- commands ----------------
    def _write(self, data):
        with self.wlock:
            try:
                if self.sock:
                    self.sock.sendall(data)
                    return True
                if self.ser:
                    self.ser.write(data)
                    return True
            except Exception as e:  # noqa: BLE001
                self.error = str(e)
        return False

    def send_bridge(self, text):
        """A 'Z' packet for the bridge itself (e.g. "restart"); WiFi and dongle."""
        return self.kind in ("wifi", "dongle") and self._write(packet(ord("Z"), text.encode()))

    def send_dongle(self, text):
        """A 'Y' packet for the USB dongle itself ("pair any", "pair <mac>", "rate N", "status", "restart")."""
        return self.kind == "dongle" and self._write(packet(ord("Y"), text.encode()))

    def send(self, chars):
        data = chars.encode()
        return self._write(data if self.kind == "usb" else packet(ord("C"), data))


def list_ports():
    if serial is None:
        return []
    out = []
    for p in serial.tools.list_ports.comports():
        teensy = (p.vid == 0x16C0) or "teensy" in (p.description or "").lower()
        # Espressif's own USB id: the dongle (XIAO ESP32-C3), but also a bridge (XIAO ESP32-S3) plugged in by USB
        out.append({"port": p.device, "desc": p.description or "", "teensy": teensy, "esp": p.vid == 0x303A})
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
