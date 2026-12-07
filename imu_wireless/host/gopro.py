"""GoPro control over USB (Open GoPro HTTP API), for HERO9 and newer, tested target: HERO13 Black.

Copied from the IMU DAQ GUI (host/gopro.py) so both GUIs drive the cameras the same way; IMU Wireless keeps to the
USB cable (no Bluetooth). Endpoints and status ids: Open GoPro HTTP API (https://gopro.github.io/OpenGoPro/http) /
GoPro's open_gopro SDK. A camera address may carry a port ("127.0.0.1:8081"), which the simulated camera
(sim_gopro.py) uses.

Each camera plugged in by USB-C shows up as its own network adapter. The camera is at
172.2X.1YZ.51:8080 (X, Y, Z = last three digits of its serial number) and the PC gets an
address in the same /24, which is how cameras are found without any setup.

On each camera: Preferences > Connections > USB Connection > GoPro Connect (not MTP).

The rig is used by server.py:
    rig.start_all(unix)   - start recording on every enabled camera at once (host times logged)
    rig.stop_all(unix)    - stop them, then find the new files and download them in the background
    rig.snapshot()        - status for the GUI (battery, SD card, encoding, download progress)
"""
import json
import os
import re
import socket
import threading
import time
import urllib.error
import urllib.request
from concurrent.futures import ThreadPoolExecutor

PORT = 8080
USB_NET = re.compile(r"^172\.2\d\.1\d\d\.\d+$")

# Open GoPro status ids (GET /gopro/camera/state -> "status")
ST_BUSY = "8"
ST_ENCODING = "10"
ST_VIDEO_SECS = "13"
ST_SD_STATUS = "33"
ST_SD_FREE_KB = "54"
ST_BATTERY_PCT = "70"


# Video settings shown in the GUI (Open GoPro setting ids; unknown values show as "#n").
# Order matters when applying: resolution first, since it limits the frame rates.
VIDEO_SETTINGS = [
    (2, "Resolution", {1: "4K", 4: "2.7K", 6: "2.7K 4:3", 7: "1440", 9: "1080", 12: "720", 18: "4K 4:3",
                       24: "5K", 25: "5K 4:3", 26: "5.3K 8:7", 27: "5.3K 4:3", 28: "4K 8:7", 100: "5.3K",
                       107: "5.3K", 108: "4K", 109: "4K", 110: "1080", 111: "2.7K"}),
    (3, "Frame rate", {0: "240", 1: "120", 2: "100", 5: "60", 6: "50", 8: "30", 9: "25", 10: "24",
                       13: "200", 15: "400", 16: "360", 17: "300"}),
    (121, "Lens", {0: "Wide", 2: "Narrow", 3: "SuperView", 4: "Linear", 7: "Max SuperView",
                   8: "Linear + Horizon Leveling", 9: "HyperView", 10: "Linear + Horizon Lock",
                   11: "Max HyperView", 12: "Ultra SuperView", 13: "Ultra Wide", 14: "Ultra Linear",
                   104: "Ultra HyperView"}),
    (135, "HyperSmooth", {0: "Off", 1: "Low", 2: "High", 3: "Boost", 4: "Auto Boost", 100: "Standard"}),
]
VIDEO_IDS = [s[0] for s in VIDEO_SETTINGS]


def video_label(sid, val):
    for i, _name, labels in VIDEO_SETTINGS:
        if i == int(sid):
            return labels.get(val, f"#{val}") if val is not None else "?"
    return str(val)


def local_usb_ips():
    """PC-side addresses on GoPro USB networks (172.2X.1YZ.n)."""
    ips = set()
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = info[4][0]
            if USB_NET.match(ip):
                ips.add(ip)
    except OSError:
        pass
    return sorted(ips)


def camera_ip_from_serial(serial):
    s = str(serial).strip()[-3:]
    if len(s) != 3 or not s.isdigit():
        raise ValueError(f"bad serial number {serial!r}")
    return f"172.2{s[0]}.1{s[1]}{s[2]}.51"


class GoPro:
    def __init__(self, ip):
        self.ip = ip
        self.base = f"http://{ip}" if ":" in ip else f"http://{ip}:{PORT}"
        self.info = {}          # model, serial, firmware (from /gopro/camera/info)
        self.state = {}         # last status dict
        self.online = False
        self.error = ""
        self.last_seen = 0.0
        self.usb_ok = False     # wired USB control enabled
        self.seen = False       # answered at least once (IMU Wireless: Hyper-V / WSL adapters also use 172.2X.1YZ.n)

    def _get(self, path, timeout=3.0, raw=False):
        with urllib.request.urlopen(self.base + path, timeout=timeout) as r:
            data = r.read()
        if raw:
            return data
        try:
            return json.loads(data or b"{}")
        except ValueError:
            return {}

    # ---- control ----
    def enable_usb(self):
        self._get("/gopro/camera/control/wired_usb?p=1")
        self.usb_ok = True

    def reset_usb(self):
        """Wired control off and on again. A HERO13 that has been on USB for a while can answer every shutter start
        with HTTP 500 although its state says idle, ready and USB-controlled (seen 2026-12-07 on three cameras;
        enabling again without disabling first does not help, this does)."""
        self._get("/gopro/camera/control/wired_usb?p=0")
        time.sleep(0.3)
        self.enable_usb()
        time.sleep(0.3)

    def keep_alive(self):
        self._get("/gopro/camera/keep_alive", timeout=2.0)

    def shutter(self, on):
        self._get("/gopro/camera/shutter/" + ("start" if on else "stop"), timeout=3.0)

    # ---- video settings (USB: no capability query, the camera refuses what it cannot do) ----
    def get_settings(self, ids):
        st = self._get("/gopro/camera/state", timeout=3.0).get("settings", {})
        return {str(k): st.get(str(k)) for k in ids}

    def get_caps(self, ids):
        return None

    def set_setting(self, sid, value):
        self._get(f"/gopro/camera/setting?setting={sid}&option={value}")

    def video_mode(self):
        self._get("/gopro/camera/presets/set_group?id=1000")

    def set_clock(self, t=None):
        """Camera clock = PC local time, so the file times on the SD card match the trials."""
        lt = time.localtime(t or time.time())
        self._get(f"/gopro/camera/set_date_time?date={lt.tm_year}_{lt.tm_mon}_{lt.tm_mday}"
                  f"&time={lt.tm_hour}_{lt.tm_min}_{lt.tm_sec}")

    def poll(self):
        st = self._get("/gopro/camera/state", timeout=2.0).get("status", {})
        self.state = {k: st.get(k) for k in (ST_BUSY, ST_ENCODING, ST_VIDEO_SECS, ST_SD_STATUS,
                                              ST_SD_FREE_KB, ST_BATTERY_PCT)}
        self.online, self.error, self.last_seen, self.seen = True, "", time.time(), True
        return self.state

    def load_info(self):
        try:
            self.info = self._get("/gopro/camera/info", timeout=2.0) or {}
        except Exception:
            self.info = {}

    @property
    def encoding(self):
        return bool(self.state.get(ST_ENCODING))

    @property
    def busy(self):
        return bool(self.state.get(ST_BUSY))

    @property
    def serial(self):
        return str(self.info.get("serial_number") or "")

    # ---- media ----
    def media_list(self):
        """{'DIR/FILE': {"cre": creation time (camera clock, s), "s": bytes}} of every file on the SD card."""
        out = {}
        for d in self._get("/gopro/media/list", timeout=5.0).get("media", []):
            for f in d.get("fs", []):
                try:
                    out[f"{d.get('d')}/{f.get('n')}"] = {"cre": int(f.get("cre") or 0), "s": int(f.get("s") or 0)}
                except (TypeError, ValueError):
                    pass
        return out

    def media_files(self):
        """Set of 'DIR/FILE' on the SD card."""
        out = set()
        for d in self._get("/gopro/media/list", timeout=5.0).get("media", []):
            for f in d.get("fs", []):
                out.add(f"{d.get('d')}/{f.get('n')}")
        return out

    def download(self, rel, dest, progress=None):
        """Download one file; progress(bytes_done, bytes_total). Writes to dest.part, then renames."""
        tmp = dest + ".part"
        try:
            with urllib.request.urlopen(f"{self.base}/videos/DCIM/{rel}", timeout=30) as r:
                total = int(r.headers.get("Content-Length") or 0)
                done = 0
                with open(tmp, "wb") as fh:
                    while True:
                        chunk = r.read(1 << 20)
                        if not chunk:
                            break
                        fh.write(chunk)
                        done += len(chunk)
                        if progress:
                            progress(done, total)
            if total and done != total:
                raise OSError(f"{rel}: {done} of {total} bytes")
        except Exception:
            try:                            # no half file next to the trial
                os.remove(tmp)
            except OSError:
                pass
            raise
        os.replace(tmp, dest)
        return done


class GoProRig:
    """All GoPros (USB or Bluetooth): discovery, keep-alive/status polling, start/stop, download (USB only)."""

    def __init__(self, log, cfg=None):
        self.log = log                      # log(level, text, source)
        self.cfg = {"enabled": False, "transport": "usb", "download": True, "require": False,
                    "names": {}, "manual_ips": []}
        self.cfg.update(cfg or {})
        self.cfg["transport"] = "usb"           # IMU Wireless: USB cable only
        self.ble_names = {}                 # BLE address -> advertised name
        self.cams = {}                      # ip -> GoPro
        self.lock = threading.RLock()
        self.busy = threading.Event()       # start/stop in progress: the poller stays quiet
        self.rec = None                     # current take: {"t_start", "cams": {name: {...}}, "before": {...}}
        self.last_take = None               # last finished take summary (for the GUI)
        self.downloads = {}                 # name -> {"file", "done", "total", "state", "error"}
        self.pool = ThreadPoolExecutor(max_workers=6, thread_name_prefix="gopro")
        self._stop = False
        self._reset = False                 # transport changed: the poller drops all cameras
        self.action = ""                    # "rescan" / "pair" / "settings" / "apply" requested from the GUI
        self.apply_values = {}              # {"2": 9, ...} for "apply"
        self.cam_cfg = {}                   # name -> {"current": {...}, "caps": {...} or None, "error": ""}
        self.cfg.setdefault("video", {})    # wanted video settings, applied to every camera that connects
        self.scan_s = 4.0                   # Bluetooth scan length
        self.want = False                   # connect only after the GUI's Connect (or Pair) button
        self.on_copied = None               # called (trial folder, file name) after each file copied into video/
        threading.Thread(target=self._poller, name="gopro-poll", daemon=True).start()

    # ---------------- discovery / polling ----------------
    def name_of(self, cam):
        names = self.cfg.get("names") or {}
        if cam.serial and cam.serial in names:
            return names[cam.serial]
        with self.lock:
            order = sorted(ip for ip, c in self.cams.items() if c.seen)
        return f"cam{order.index(cam.ip) + 1}" if cam.ip in order else cam.ip

    @property
    def ble(self):
        return self.cfg.get("transport") == "ble"

    def _candidate_ips(self):
        if self.ble:
            import gopro_ble
            try:
                for addr, name in gopro_ble.scan(self.scan_s):
                    self.ble_names[addr] = name
            except Exception as e:
                if not getattr(self, "_scan_warned", False):
                    self.log("warn", f"Bluetooth scan failed: {_err(e)}", "gopro")
                    self._scan_warned = True
            return set(self.ble_names)       # once seen, keep trying (connected cameras stop advertising)
        ips = {ip.rsplit(".", 1)[0] + ".51" for ip in local_usb_ips()}
        for x in self.cfg.get("manual_ips") or []:
            ips.add(str(x).strip())
        return {ip for ip in ips if ip}

    def _new_cam(self, key):
        if self.ble:
            import gopro_ble
            return gopro_ble.BleGoPro(key, self.ble_names.get(key, ""))
        return GoPro(key)

    def discover(self):
        found = self._candidate_ips()
        with self.lock:
            for ip in found - set(self.cams):
                self.cams[ip] = self._new_cam(ip)
            for ip in set(self.cams) - found:
                if not self.cams[ip].online:
                    del self.cams[ip]
        return found

    def _drop_all(self):
        with self.lock:
            cams, self.cams = list(self.cams.values()), {}
        for c in cams:
            if hasattr(c, "close"):
                c.close()

    def _connect_one(self, cam):
        was = cam.online
        try:
            if not cam.usb_ok:
                cam.enable_usb()
                cam.load_info()
            cam.keep_alive()
            cam.poll()
            if not was and not cam.encoding:
                try:                          # video presets, or the shutter would take photos (IMU Wireless addition)
                    cam.video_mode()
                except Exception as e:
                    self.log("warn", f"{self.name_of(cam)}: could not switch to video: {_err(e)}", "gopro")
                try:
                    cam.set_clock()
                except Exception as e:
                    self.log("warn", f"{self.name_of(cam)}: could not set the camera clock: {_err(e)}", "gopro")
                if self.cfg.get("video"):     # same video settings on every camera
                    err = self._apply_one(cam, self.cfg["video"])
                    if err:
                        self.log("warn", f"camera settings not applied - {err}", "gopro")
                else:
                    self._read_one(cam)
            if not was:
                model = cam.info.get("model_name", "GoPro")
                label = cam.serial if cam.serial.startswith("GoPro") else f"serial {cam.serial}"
                self.log("info", f"{self.name_of(cam)}: {model} at {cam.ip}"
                                 + (f" ({label})" if cam.serial else ""), "gopro")
        except Exception as e:
            cam.online, cam.usb_ok = False, False
            cam.error = _err(e)
            if was:
                self.log("warn", f"{self.name_of(cam)} at {cam.ip} lost: {cam.error}", "gopro")
            elif self.ble and not getattr(cam, "warned", False) and cam.error != "waiting to retry":
                cam.warned = True             # first failure only: the camera may be off or not paired
                hint = ("" if "pairing mode" in cam.error else
                        " - is the camera on? It is retried automatically, or press Connect")
                self.log("warn", f"{cam.serial or cam.ip}: Bluetooth connect failed ({cam.error}){hint}", "gopro")

    def _poller(self):
        last_disc = 0.0
        while not self._stop:
            if self._reset:
                self._reset = False
                self._drop_all()
                self.ble_names, self.cam_cfg, last_disc = {}, {}, 0.0
                if self.action == "disconnect":
                    self.log("info", "GoPro: cameras disconnected", "gopro")
                    self.action = ""
            if self.cfg.get("enabled") and not self.busy.is_set() and self.action in ("settings", "apply"):
                act, cams = self.action, self.online()
                if act == "apply":
                    vals = dict(self.apply_values)
                    errs = [e for e in self.pool.map(lambda c: self._apply_one(c, vals), cams) if e]
                    want = ", ".join(f"{n} {video_label(i, vals[str(i)])}" for i, n, _l in VIDEO_SETTINGS
                                     if str(i) in vals)
                    self.log("warn" if errs else "info", f"camera settings {want}: "
                             + ("; ".join(errs) if errs else f"applied to {len(cams)} camera(s)"), "gopro")
                else:
                    list(self.pool.map(self._read_one, cams))
                self.action = ""
            if self.cfg.get("enabled") and self.want and not self.busy.is_set():
                act = self.action
                now = time.time()
                if act or now - last_disc > (15.0 if self.ble else 5.0):
                    before = {self.name_of(c) for c in self.online()}
                    self.scan_s = 8.0 if act == "pair" else 4.0
                    self.discover()
                    last_disc = now
                    if act:                   # retry every camera now, with fresh warnings
                        with self.lock:
                            for c in self.cams.values():
                                c.last_try, c.warned = 0.0, False
                with self.lock:
                    cams = list(self.cams.values())
                list(self.pool.map(self._connect_one, cams))
                if act:
                    now_on = [self.name_of(c) for c in self.online()]
                    new = [n for n in now_on if n not in before]
                    off = [self.name_of(c) for c in cams if not c.online and c.seen]
                    self.log("info", f"GoPro {act}: {len(now_on)} connected"
                                     + (f" (new: {', '.join(new)})" if new else "")
                                     + (f"; not connected: {', '.join(off)}" if off else "")
                                     + ("" if any(c.seen for c in cams) else "; no camera found - is it on"
                                        + (" and in pairing mode?" if act == "pair" else "?")), "gopro")
                    self.action = ""
            time.sleep(2.0)

    # ---------------- video settings ----------------
    def _read_one(self, cam):
        n = self.name_of(cam)
        try:
            cur = cam.get_settings(VIDEO_IDS)
            try:
                caps = cam.get_caps(VIDEO_IDS)
            except Exception:
                caps = None
            self.cam_cfg[n] = {"current": cur, "caps": caps, "error": ""}
        except Exception as e:
            self.cam_cfg.setdefault(n, {"current": {}, "caps": None})["error"] = _err(e)

    def _apply_one(self, cam, values):
        """Video mode, then each setting in order (resolution first). Returns an error text or ''."""
        n, errs = self.name_of(cam), []
        try:
            cam.video_mode()
        except Exception as e:
            errs.append(f"video mode: {_err(e)}")
        for sid, name, _labels in VIDEO_SETTINGS:
            v = values.get(str(sid))
            if v is None:
                continue
            try:
                cam.set_setting(sid, int(v))
            except Exception as e:
                errs.append(f"{name} {video_label(sid, int(v))}: {_err(e)}")
        time.sleep(1.5)                     # the camera reports a new value ~1 s after accepting it
        self._read_one(cam)
        return f"{n}: " + ", ".join(errs) if errs else ""

    def set_video(self, values):
        """Remember the wanted settings and apply them to all connected cameras (in the poller)."""
        if not self.cfg.get("enabled"):
            raise RuntimeError("turn on Record video first")
        vals = {str(k): int(v) for k, v in (values or {}).items() if str(k) in map(str, VIDEO_IDS) and v not in ("", None)}
        if not vals:
            raise RuntimeError("no setting given")
        self.cfg["video"] = {**self.cfg.get("video", {}), **vals}
        self.apply_values = dict(self.cfg["video"])
        self.action = "apply"
        return self.cfg

    def video_view(self):
        """For the GUI: settings, per-camera current values, and the options all cameras accept now."""
        names = [c["name"] for c in self.snapshot_cams()]
        out = []
        for sid, label, labels in VIDEO_SETTINGS:
            k = str(sid)
            cur = {n: self.cam_cfg.get(n, {}).get("current", {}).get(k) for n in names}
            caps = [self.cam_cfg.get(n, {}).get("caps") for n in names if self.cam_cfg.get(n)]
            if caps and all(c is not None for c in caps):
                allowed = set(caps[0].get(k) or [])
                for c in caps[1:]:
                    allowed &= set(c.get(k) or [])
                opts = [v for v in labels if v in allowed] + sorted(v for v in allowed if v not in labels)
            else:
                opts = list(labels)
            out.append({"id": sid, "name": label, "current": cur,
                        "options": [{"v": v, "label": video_label(sid, v)} for v in opts],
                        "wanted": self.cfg.get("video", {}).get(k)})
        errs = {n: c["error"] for n, c in self.cam_cfg.items() if c.get("error")}
        return {"settings": out, "errors": errs}

    def request(self, act):
        """'connect': look for cameras and connect (nothing connects until this is pressed).
        'pair': longer Bluetooth scan, then pair any camera in pairing mode.
        'disconnect': drop every camera. 'settings': read the video settings of every camera."""
        if act == "rescan":
            act = "connect"
        if act not in ("connect", "pair", "disconnect", "settings"):
            raise ValueError(act)
        if act == "disconnect":
            self.want, self.action, self._reset = False, "disconnect", True
            return
        if not self.cfg.get("enabled"):
            raise RuntimeError("turn on Record video first")
        if act == "pair" and not self.ble:
            raise RuntimeError("pairing is for Bluetooth; USB cameras need no pairing")
        if act in ("connect", "pair"):
            self.want = True
        self.action = act

    def online(self):
        with self.lock:
            return [c for c in self.cams.values() if c.online]

    # ---------------- recording ----------------
    def start_all(self, unix, session_dir):
        """Start every online camera at once. Returns the per-camera timing; raises if 'require' and any fail."""
        if not self.cfg.get("enabled"):
            return None
        self.busy.set()
        try:
            cams = self.online()
            if not cams:
                msg = ("no GoPro connected (Settings > GoPro cameras > Connect)" if not self.want
                       else "no GoPro connected")
                if self.cfg.get("require"):
                    raise RuntimeError(msg)
                self.log("warn", msg + "; recording without video", "gopro")
                return None
            for c in cams:
                if c.encoding:
                    try:
                        c.shutter(False)        # stray recording from the remote: stop it first
                        time.sleep(1.0)
                    except Exception:
                        pass
            before = dict(zip([self.name_of(c) for c in cams],
                              self.pool.map(_safe_media, cams)))

            def go(c):
                cur = self.cam_cfg.get(self.name_of(c), {}).get("current", {})
                r = {"ip": c.ip, "serial": c.serial, "model": c.info.get("model_name", ""),
                     "settings": {name: video_label(sid, cur.get(str(sid))) for sid, name, _l in VIDEO_SETTINGS
                                  if cur.get(str(sid)) is not None}}
                r["t_send_unix"] = unix()
                try:
                    try:
                        c.shutter(True)
                    except urllib.error.HTTPError as e:
                        if e.code != 500 or not hasattr(c, "reset_usb"):
                            raise
                        c.reset_usb()               # the camera refused: wired control off / on, then once more
                        r["retried"] = "HTTP 500, wired USB control reset"
                        r["t_send_unix"] = unix()
                        c.shutter(True)
                    r["t_ack_unix"] = unix()
                    r["ok"] = True
                except Exception as e:
                    r["t_ack_unix"], r["ok"], r["error"] = unix(), False, _err(e)
                return r

            res = dict(zip([self.name_of(c) for c in cams], self.pool.map(go, cams)))
            # confirm each camera is really encoding (status 10), up to 3 s
            end = time.time() + 3.0
            pending = {n for n, r in res.items() if r["ok"]}
            byname = {self.name_of(c): c for c in cams}
            while pending and time.time() < end:
                for n in list(pending):
                    try:
                        if byname[n].poll() and byname[n].encoding:
                            res[n]["t_encoding_unix"] = unix()
                            pending.discard(n)
                    except Exception:
                        pass
                time.sleep(0.05)
            for n in pending:
                res[n]["ok"], res[n]["error"] = False, "camera did not start encoding"
            again = [n for n, r in res.items() if r.get("retried") and r["ok"]]
            if again:
                self.log("info", f"{', '.join(again)}: refused the start (HTTP 500); started after a reset of the wired "
                                 "USB control", "gopro")
            bad = [f"{n}: {r.get('error')}" for n, r in res.items() if not r["ok"]]
            if bad:
                msg = "GoPro start failed - " + "; ".join(bad)
                if self.cfg.get("require"):
                    self._stop_cams([byname[n] for n, r in res.items() if r["ok"]])
                    raise RuntimeError(msg)
                self.log("warn", msg, "gopro")
            okn = [n for n, r in res.items() if r["ok"]]
            if okn:
                spread = max(res[n]["t_ack_unix"] for n in okn) - min(res[n]["t_send_unix"] for n in okn)
                self.log("info", f"GoPro recording: {', '.join(okn)} (commands within {spread * 1e3:.0f} ms)", "gopro")
            self.rec = {"dir": session_dir, "cams": res, "before": before}
            self._write(session_dir, {"start": res})
            return res
        finally:
            self.busy.clear()

    def _stop_cams(self, cams):
        for c in cams:
            try:
                c.shutter(False)
            except Exception:
                pass

    def stop_all(self, unix):
        """Stop the cameras of the current take; downloads start in the background."""
        take, self.rec = self.rec, None
        if not take:
            return None
        self.busy.set()
        try:
            with self.lock:
                byname = {self.name_of(c): c for c in self.cams.values()}
            names = [n for n, r in take["cams"].items() if r.get("ok") and n in byname]

            def halt(n):
                c = byname[n]
                r = {"t_send_unix": unix()}
                try:
                    c.shutter(False)
                    r["t_ack_unix"], r["ok"] = unix(), True
                except Exception as e:
                    r["t_ack_unix"], r["ok"], r["error"] = unix(), False, _err(e)
                return r

            res = dict(zip(names, self.pool.map(halt, names)))
            for n, r in res.items():
                if not r["ok"]:
                    self.log("warn", f"{n}: stop failed: {r.get('error')}", "gopro")
            self.log("info", "GoPro stopped: " + ", ".join(n for n, r in res.items() if r["ok"]), "gopro")
            self._write(take["dir"], {"stop": res})
            self.last_take = {"dir": take["dir"], "cams": names}
        finally:
            self.busy.clear()
        if self.ble:
            self._write(take["dir"], {"files": {n: {"note": "Bluetooth: copy the video from the SD card"}
                                                for n in names}})
        else:                               # find the trial's files now; copy them now or later (Fetch video)
            for n in names:
                self.pool.submit(self._fetch, n, byname[n], take, bool(self.cfg.get("download")))
        return res

    def _fetch(self, name, cam, take, download=True):
        dl = self.downloads[name] = {"file": "", "done": 0, "total": 0, "state": "waiting", "error": "",
                                     "dir": take["dir"]}
        try:
            end = time.time() + 20.0             # the camera closes the file after stop
            while time.time() < end:
                try:
                    cam.poll()
                    if not cam.encoding and not cam.busy:
                        break
                except Exception:
                    pass
                time.sleep(0.5)
            new = sorted(cam.media_files() - take["before"].get(name, set()))
            new = [f for f in new if f.upper().endswith(".MP4")]
            if not new:
                raise RuntimeError("no new video found on the SD card")
            if not download:                    # only remember where the video is (Review: Fetch video)
                trial = os.path.basename(os.path.normpath(take["dir"]))
                files = [{"file": _vname(trial, name, i, len(new)), "sd_path": rel, "state": "on card"}
                         for i, rel in enumerate(new, 1)]
                self._write(take["dir"], {"files": {name: files}})
                dl["state"] = "on card"
                return
            self._copy(name, cam, take["dir"], new, dl)
        except Exception as e:
            dl.update(state="error", error=_err(e))
            self._write(take["dir"], {"files": {name: {"error": dl["error"]}}})
            self.log("warn", f"{name}: download failed: {dl['error']} - the video stays on the SD card", "gopro")

    def _copy(self, name, cam, session_dir, paths, dl):
        """Copy the SD-card files `paths` (one video, its chapters in order) into <trial>/video/."""
        vdir = os.path.join(session_dir, "video")
        os.makedirs(vdir, exist_ok=True)
        files = []
        trial = os.path.basename(os.path.normpath(session_dir))
        for i, rel in enumerate(paths, 1):      # long takes are split into several chapters
            # same names as video_import: <trial>_<cam>.mp4, or _chNN.mp4 per chapter
            fname = _vname(trial, name, i, len(paths))
            dl.update(file=fname, done=0, total=0, state="downloading")
            n = cam.download(rel, os.path.join(vdir, fname), lambda d, t: dl.update(done=d, total=t))
            files.append({"file": fname, "sd_path": rel, "bytes": n, "state": "copied"})
            if self.on_copied:
                try:
                    self.on_copied(session_dir, fname)
                except Exception as e:
                    self.log("warn", f"{fname}: {_err(e)}", "gopro")
        dl["state"] = "done"
        self._write(session_dir, {"files": {name: files}})
        mb = sum(f["bytes"] for f in files) / 1e6
        self.log("info", f"{name}: downloaded {len(files)} file(s), {mb:.0f} MB", "gopro")

    # ---------------- later: fetch a trial's video from the SD card (Review page) ----------------
    def fetch_trial(self, session_dir):
        """Copy a finished trial's videos from the cameras' SD cards into <trial>/video/, in the background.
        Which files: the SD paths noted at Stop (video.json "files"); for trials without them, the video whose
        creation time on the card matches the camera's start time. Returns the cameras queued."""
        p = os.path.join(session_dir, "video", "video.json")
        try:
            with open(p, encoding="utf-8") as f:
                vj = json.load(f)
        except (OSError, ValueError):
            raise RuntimeError("this trial has no GoPro record (video/video.json)") from None
        start = {n: r for n, r in (vj.get("start") or {}).items() if r.get("ok")}
        if not start:
            raise RuntimeError("no camera recorded this trial")
        online = self.online()
        queued, missing = [], []
        for name, r in start.items():
            cam = next((c for c in online if r.get("serial") and c.serial == r["serial"]), None)
            if cam is None:
                cam = next((c for c in online if self.name_of(c) == name and not r.get("serial")), None)
            if cam is None:
                missing.append(f"{name} ({r.get('model') or 'GoPro'} {r.get('serial') or ''})".strip())
                continue
            if (self.downloads.get(name) or {}).get("state") in ("waiting", "downloading"):
                raise RuntimeError(f"{name} is copying a video; try again when it is done")
            stop = ((vj.get("stop") or {}).get(name) or {}).get("t_send_unix")
            known = vj.get("files", {}).get(name)
            paths = [f["sd_path"] for f in known if f.get("sd_path")] if isinstance(known, list) else []
            queued.append(name)
            self.pool.submit(self._fetch_later, name, cam, session_dir, paths, r.get("t_send_unix"), stop)
        if not queued:
            raise RuntimeError("camera not connected: " + ", ".join(missing) + " (Settings → GoPro cameras → Connect)")
        if missing:
            self.log("warn", "not connected, not fetched: " + ", ".join(missing), "gopro")
        return queued

    def _fetch_later(self, name, cam, session_dir, paths, t0, t1):
        dl = self.downloads[name] = {"file": "", "done": 0, "total": 0, "state": "waiting", "error": "", "dir": session_dir}
        try:
            media = cam.media_list()
            paths = [x for x in paths if x in media]
            if not paths:
                paths = match_video(media, t0, t1)
            if not paths:
                raise RuntimeError("the video of this trial is not on the camera's SD card (deleted, or another card)")
            self._copy(name, cam, session_dir, paths, dl)
        except Exception as e:
            dl.update(state="error", error=_err(e))
            self.log("warn", f"{name}: fetch failed: {dl['error']}", "gopro")

    def _write(self, session_dir, update):
        """Merge into <session>/video/video.json."""
        with self.lock:
            vdir = os.path.join(session_dir, "video")
            os.makedirs(vdir, exist_ok=True)
            p = os.path.join(vdir, "video.json")
            try:
                with open(p, encoding="utf-8") as f:
                    cur = json.load(f)
            except (OSError, ValueError):
                cur = {"note": "host times are PC unix seconds (same clock as imu.csv pc_time_s); events.csv has the "
                               "same times with the board time t_us; the frame-accurate offset comes from a sync tap "
                               "(tools/gopro_sync.py)"}
            for k, v in update.items():
                if isinstance(v, dict) and isinstance(cur.get(k), dict):
                    cur[k].update(v)
                else:
                    cur[k] = v
            with open(p, "w", encoding="utf-8") as f:
                json.dump(cur, f, indent=2)

    # ---------------- settings / view ----------------
    def set_cfg(self, cfg):
        for k in ("enabled", "download", "require"):
            if k in cfg:
                self.cfg[k] = bool(cfg[k])
        if cfg.get("transport") not in (None, "usb"):
            raise RuntimeError("IMU Wireless drives the GoPros over the USB cable only")
        if "names" in cfg and isinstance(cfg["names"], dict):
            self.cfg["names"] = {str(k): str(v).strip()[:20] for k, v in cfg["names"].items() if str(v).strip()}
        if "manual_ips" in cfg:
            self.cfg["manual_ips"] = [str(x).strip() for x in cfg["manual_ips"] if str(x).strip()]
        return self.cfg

    def snapshot(self):
        return {"cfg": self.cfg, "cams": self.snapshot_cams(), "recording": bool(self.rec), "action": self.action,
                "connected": self.want,
                "video": self.video_view()}

    def snapshot_cams(self):
        with self.lock:                     # addresses that never answered are not cameras (virtual adapters)
            cams = sorted((c for c in self.cams.values() if c.seen), key=lambda c: c.ip)
        out = []
        for c in cams:
            s = c.state
            n = self.name_of(c)
            out.append({"name": n, "ip": c.ip, "serial": c.serial, "model": c.info.get("model_name", ""),
                        "online": c.online, "error": c.error, "encoding": c.encoding,
                        "battery": s.get(ST_BATTERY_PCT), "sd_free_gb": round(s[ST_SD_FREE_KB] / 1e6, 1)
                        if isinstance(s.get(ST_SD_FREE_KB), (int, float)) else None,
                        "sd_status": s.get(ST_SD_STATUS), "video_s": s.get(ST_VIDEO_SECS),
                        "download": self.downloads.get(n)})
        return out

    def shutdown(self):
        self._stop = True
        self._drop_all()


def _vname(trial, cam, i, n):
    return f"{trial}_{cam}.mp4" if n == 1 else f"{trial}_{cam}_ch{i:02d}.mp4"


def match_video(media, t0, t1=None, tol=30.0):
    """SD paths (chapters in order) of the video that started at PC time t0 (unix s), from the media list's
    creation times. The PC sets the camera clock to its local time; whether the camera reports it as local or as
    UTC epoch is not documented, so both readings are tried and the closer one wins. A HERO video's chapters share
    its 4-digit number: GX01nnnn.MP4, GX02nnnn.MP4, ..."""
    if not t0:
        return []
    lt = time.localtime(t0)
    offs = [0, lt.tm_gmtoff or 0]
    best = None
    for p, m in media.items():
        name = p.rsplit("/", 1)[-1]
        if not name.upper().endswith(".MP4") or not m.get("cre"):
            continue
        for off in offs:
            d = abs(m["cre"] - off - t0)
            if d <= tol and (best is None or d < best[0]):
                best = (d, p)
    if best is None:
        return []
    num = best[1].rsplit("/", 1)[-1][4:8]
    return sorted((p for p in media if p.upper().endswith(".MP4") and p.rsplit("/", 1)[-1][4:8] == num),
                  key=lambda p: p.rsplit("/", 1)[-1][2:4])


def _safe_media(cam):
    try:
        return cam.media_files()
    except Exception:
        return set()


def _err(e):
    if isinstance(e, urllib.error.HTTPError):
        return f"HTTP {e.code}"
    if isinstance(e, urllib.error.URLError):
        return str(e.reason)
    return str(e) or type(e).__name__


if __name__ == "__main__":
    # quick probe: python gopro.py  -> lists cameras found over USB and their status
    rig = GoProRig(lambda lvl, t, src: print(f"{lvl:5s} {src}: {t}"))
    print("PC addresses on GoPro USB networks:", local_usb_ips() or "none")
    time.sleep(6)
    print(json.dumps(rig.snapshot(), indent=2))
