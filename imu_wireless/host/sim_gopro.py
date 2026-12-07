"""A fake GoPro for tests and for trying the GUI without a camera: the Open GoPro HTTP endpoints that gopro.py uses.

    python server.py --sim --sim-gopro 2          (GUI with the board simulator and two of these cameras)

Behaviour is set with attributes (tests change them on the fly):
    ack_s        delay of the shutter answers
    encode_s     time from the start answer until state shows encoding = 1
    chapter_bytes, chapters   size / number of files a recording leaves (chapters = how many 4 GB parts)
    cre_offset   camera clock - PC clock in s (file creation times are camera local time)
    mp4          path of a real MP4 that every new recording serves instead of the random bytes
    fault        "" | "hang_start" (start never answers) | "no_encode" (answers, never records) |
                 "cut_download" (closes a download half way) | "sd_full" |
                 "usb_stale" (every start answers HTTP 500 until wired USB control is switched off and on again)
The video bytes are deterministic (seeded by the file name), so a test can check a copy byte for byte.
"""
import hashlib
import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse


def video_bytes(name, size):
    out = bytearray()
    seed = name.encode()
    k = 0
    while len(out) < size:
        out += hashlib.sha256(seed + k.to_bytes(4, "little")).digest()
        k += 1
    return bytes(out[:size])


class FakeCamera:
    def __init__(self):
        self.ack_s = 0.02
        self.encode_s = 0.25
        self.chapter_bytes = 300_000
        self.chapters = 1
        self.fault = ""
        self.dl_bps = 0
        self.cre_offset = 0                             # camera clock - PC unix time (s), e.g. a UTC offset
        self.mp4 = None                                 # path of a real MP4: every recording serves its bytes (GUI / player tests)
        self.encoding = 0
        self.enc_at = None
        self.busy = 0
        self.group = 1001                               # photo group: gopro.py must switch to video (1000)
        self.settings = {"2": 9, "3": 5, "121": 0, "135": 0}   # 1080, 60 fps, Wide, HyperSmooth off
        self.files = {"100GOPRO/GX010001.MP4": {"s": 1000, "cre": "1700000000", "mod": "1700000000"}}
        self.next_id = 2
        self.calls = []                                 # (time, path) of every request
        FakeCamera.n = getattr(FakeCamera, "n", 0) + 1
        self.serial = f"C35013245{FakeCamera.n:05d}"
        self.clock = None
        self.lock = threading.Lock()

    def state(self):
        if self.enc_at and time.time() >= self.enc_at:
            self.encoding, self.enc_at = 1, None
        return {"status": {"8": self.busy, "10": self.encoding, "13": 0, "33": 1 if self.fault == "sd_full" else 0,
                           "35": 0 if self.fault == "sd_full" else 3600, "54": 0 if self.fault == "sd_full" else 50_000_000,
                           "70": 87, "96": self.group, "115": 1},
                "settings": dict(self.settings)}

    def start(self):
        if self.fault == "hang_start":
            time.sleep(30)
        time.sleep(self.ack_s)
        if self.fault != "no_encode":
            self.enc_at = time.time() + self.encode_s
            self.t_start = time.time()

    def stop(self):
        time.sleep(self.ack_s)
        was = self.encoding or self.enc_at
        self.encoding, self.enc_at = 0, None
        if was:
            vid = self.next_id
            self.next_id += 1
            for c in range(self.chapters):
                name = f"100GOPRO/GX{c + 1:02d}{vid:04d}.MP4"
                cre = int(getattr(self, "t_start", time.time())) + self.cre_offset   # creation time = start (camera clock)
                size = os.path.getsize(self.mp4) if self.mp4 else self.chapter_bytes
                self.files[name] = {"s": size, "cre": str(cre), "mod": str(int(time.time()))}


class Handler(BaseHTTPRequestHandler):
    cam = None

    def log_message(self, *a):
        pass

    def _json(self, obj, code=200):
        b = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(b)))
        self.end_headers()
        self.wfile.write(b)

    def do_GET(self):  # noqa: C901
        cam = self.cam
        u = urlparse(self.path)
        q = {k: v[0] for k, v in parse_qs(u.query).items()}
        p = u.path
        cam.calls.append((time.time(), p))
        if p == "/gopro/camera/control/wired_usb":
            if cam.fault == "usb_stale":
                if q.get("p") == "0":
                    cam.usb_off = True
                elif getattr(cam, "usb_off", False):
                    cam.fault = ""
            return self._json({})
        if p == "/gopro/camera/keep_alive" or p == "/gopro/media/turbo_transfer":
            return self._json({})
        if p == "/gopro/camera/info":
            return self._json({"model_number": 65, "model_name": "HERO13 Black (simulated)", "firmware_version": "H24.01.02.02.00",
                               "serial_number": cam.serial, "ap_mac_addr": "0", "ap_ssid": "GP-sim"})
        if p == "/gopro/camera/state":
            return self._json(cam.state())
        if p == "/gopro/camera/set_date_time":
            cam.clock = q
            return self._json({})
        if p == "/gopro/camera/setting":
            cam.settings[q.get("setting", "")] = int(q.get("option", 0))
            return self._json({})
        if p == "/gopro/camera/presets/set_group":
            cam.group = int(q.get("id", 0))
            return self._json({})
        if p == "/gopro/camera/shutter/start":
            if cam.fault == "usb_stale":
                return self._json({}, 500)
            cam.start()
            return self._json({})
        if p == "/gopro/camera/shutter/stop":
            cam.stop()
            return self._json({})
        if p == "/gopro/media/list":
            dirs = {}
            for path, m in cam.files.items():
                d, n = path.split("/")
                dirs.setdefault(d, []).append(dict(m, n=n))
            return self._json({"id": "1", "media": [{"d": d, "fs": fs} for d, fs in dirs.items()]})
        if p == "/gopro/media/info":
            if q.get("path") not in cam.files:
                return self._json({"error": "no such file"}, 404)
            return self._json({"dur": "3", "fps": "60000", "fps_denom": "1001", "w": "3840", "h": "2160"})
        if p.startswith("/videos/DCIM/"):
            path = p[len("/videos/DCIM/"):]
            m = cam.files.get(path)
            if not m:
                return self._json({"error": "no such file"}, 404)
            if cam.mp4 and m["s"] == os.path.getsize(cam.mp4):
                with open(cam.mp4, "rb") as f:
                    data = f.read()
            else:
                data = video_bytes(path, m["s"])
            self.send_response(200)
            self.send_header("Content-Type", "video/mp4")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            if cam.fault == "cut_download":
                self.wfile.write(data[:len(data) // 2])
                self.wfile.flush()
                self.close_connection = True
                return
            step = 65536
            for k in range(0, len(data), step):
                self.wfile.write(data[k:k + step])
                if cam.dl_bps:
                    time.sleep(step / cam.dl_bps)
            return
        self._json({"error": "not found"}, 404)


class _Quiet(ThreadingHTTPServer):
    def handle_error(self, request, client_address):     # a client that timed out / a test that unplugged the camera
        pass


def start_background(port=0):
    """Returns (camera, "127.0.0.1:port", server)."""
    cam = FakeCamera()
    h = type("H", (Handler,), {"cam": cam})
    srv = _Quiet(("127.0.0.1", port), h)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True, name="sim-gopro").start()
    return cam, f"127.0.0.1:{srv.server_address[1]}", srv
