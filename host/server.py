"""IMU DAQ — acquisition server + browser GUI.

    conda activate daq
    python server.py              (opens http://127.0.0.1:8765 in the browser)
    python server.py --no-browser --port 8765 --data D:\\recordings

The server owns the serial link, the recordings and the NI-DAQ; the browser page is only a view
with buttons. Closing the browser does not stop a recording; closing this window does (cleanly).
"""
import argparse
import collections
import json
import os
import shutil
import socket
import sys
import threading
import time
import traceback
import urllib.error
import urllib.request
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import numpy as np                        # noqa: E402
import daq as daqmod                      # noqa: E402
import sidlab_link                        # noqa: E402
from clocksync import ClockSync           # noqa: E402
from syncmon import SyncMonitor           # noqa: E402
import channels                           # noqa: E402
import calibration as calmod              # noqa: E402
from device import Device, guess_port, list_serial_ports   # noqa: E402
from gopro import GoProRig                # noqa: E402
from session import Session               # noqa: E402
import expinfo                            # noqa: E402

APP_VERSION = "1.1.0"
STATIC = os.path.join(HERE, "static")
DEFAULT_DATA = os.path.join(os.path.dirname(HERE), "data")
SETTINGS_FILE = os.path.join(HERE, "host_settings.json")
QUAT_MODES = {"game": "game rotation vector (accel + gyro, relative heading)",
              "rv": "rotation vector (accel + gyro + magnetometer, absolute heading)"}


def load_host_settings():
    try:
        with open(SETTINGS_FILE, encoding="utf-8") as f:
            return json.load(f)
    except Exception:
        return {}


def save_host_settings(update):
    cur = load_host_settings()
    cur.update(update)
    try:
        with open(SETTINGS_FILE, "w", encoding="utf-8") as f:
            json.dump(cur, f, indent=2)
    except OSError:
        pass


class App:
    def __init__(self, data_dir):
        self.data_dir = data_dir
        os.makedirs(data_dir, exist_ok=True)
        # spine calibration (neutral quaternions, body axes, sensor map, height): the server copy is the
        # master; pages load it from GET /api/spine_cal and re-load when spine_cal_rev changes
        self.spine_cal, self.spine_cal_rev = None, 1
        try:
            with open(os.path.join(data_dir, "spine_cal_last.json"), encoding="utf-8") as f:
                self.spine_cal = json.load(f)
        except (OSError, ValueError):
            pass
        self.lock = threading.RLock()
        self.perf0, self.unix0 = time.perf_counter(), time.time()
        self.dev = Device(self._on_frame, self._on_msg, self._on_pong, self._on_disconnect)
        self.dev.on_sample = self._on_sample
        self.clock = ClockSync()
        self.frames = collections.deque(maxlen=120 * 200)   # (seq, row) row=[t_us, kind, num, *vals]
        self.fseq = 0
        self.logbuf = collections.deque(maxlen=600)          # (seq, dict)
        self.lseq = 0
        self.state = "disconnected"       # disconnected, connecting, idle, starting, recording, stopping
        self.want_port = None             # None = auto-detect
        self.auto_connect = True
        self.connect_at = 0.0
        self.hello_at = None
        self.last_connect_try = 0.0
        self.last_ping = self.last_status = 0.0
        self.ping_n = 0
        self.pending = {}
        self.fw_status, self.fw_pods = {}, {}
        self.pod_live = {}
        self.recent_t = collections.deque(maxlen=101)
        self.session = None
        self.daq = None
        self.syncmon = None               # live SYNC matching view (kept after Stop)
        # static calibration: current = last good one (copied into every recording), attempt = latest try
        self.calib = {"running": False, "until": 0.0, "seconds": 0.0, "session": "", "error": "",
                      "current": calmod.load_last(data_dir), "attempt": None}
        self.preview = None               # DAQ running while idle (nothing saved): live levels
        self.preview_err = ""
        self.preview_retry = 0.0
        self.preview_lock = threading.RLock()
        self.preview_on = True            # GUI "Preview" toggle
        # IMU orientation output: "game" (game rotation vector, no magnetometer) or "rv" (rotation
        # vector, with magnetometer). Kept in host_settings.json and re-sent if the board resets.
        self.quat_mode = load_host_settings().get("quat_mode", "game")
        if self.quat_mode not in QUAT_MODES:
            self.quat_mode = "game"
        # frame clock on the board: "pit" (its own timer) or "ext" (DAQ counter output on Teensy pin 4).
        # Set "board_clock" in host_settings.json; re-sent if the board resets.
        self.board_clock = load_host_settings().get("board_clock", "pit")
        if self.board_clock not in ("pit", "ext"):
            self.board_clock = "pit"
        # magnetometer reports on the IMUs ("imu_mag": false frees I2C time; the game rotation vector
        # does not use them). Re-sent if the board resets. Needs imu_daq_teensy 2.1.3 or later.
        self.imu_mag = bool(load_host_settings().get("imu_mag", False))
        self.daq_cfg = {"enabled": True, "device": "", "sync_chan": channels.SYNC_CHAN,
                        "extra_chans": channels.DEFAULT_EXTRA, "rate": 20000, "range": 5.0,
                        "terminal": channels.TERMINAL, "data_line": channels.DATA_LINE, "require": False}
        self.daq_devices = daqmod.list_devices()
        if self.daq_devices["devices"]:
            self.daq_cfg["device"] = self.daq_devices["devices"][0]["name"]
        self.rec = {}
        self.last_summary = None
        self.start_evt, self.stop_evt = threading.Event(), threading.Event()
        self.stop_info = {}
        self.busy = threading.Lock()      # one start/stop at a time
        self.stray_noted = False
        # Board on a power bank (no USB): its frames come as packets on the DAQ data line (P0.0)
        self.pkt = {"names": [], "t": 0.0, "off": 0, "last": None}
        # GoPros over USB: started/stopped with each recording (settings kept in host_settings.json)
        self.gopro = GoProRig(self.log, load_host_settings().get("gopro"))
        threading.Thread(target=self._maintain, name="maintain", daemon=True).start()

    # ---------------- helpers ----------------
    def unix(self, perf=None):
        return self.unix0 + ((time.perf_counter() if perf is None else perf) - self.perf0)

    def log(self, level, text, source="host"):
        with self.lock:
            self.lseq += 1
            self.logbuf.append((self.lseq, {"t": round(time.time(), 3), "level": level,
                                            "src": source, "text": text}))
        print(f"[{time.strftime('%H:%M:%S')}] {level.upper():5s} {source}: {text}", flush=True)

    @property
    def sidlab(self):
        """The board runs the SID Lab spine-brace firmware (teensy_spine_imu): see device.py."""
        return self.dev.proto == "sidlab"

    @property
    def daq_link(self):
        """No USB, but the board's packets arrive on the DAQ data line (it runs on a power bank)."""
        return not self.dev.connected and time.time() - self.pkt["t"] < 1.5

    @property
    def pod_names(self):
        return self.dev.pod_names if self.dev.connected else self.pkt["names"]

    def _on_packets(self, rows):
        """DAQ data-line packets (reader thread). Used as the board's frames only while there is no USB."""
        if self.dev.connected or not rows:
            return
        n = len(rows[0]["q"])
        if len(self.pkt["names"]) != n:
            saved = load_host_settings().get("pod_names") or []
            self.pkt["names"] = list(saved) if len(saved) == n else \
                list(sidlab_link.KNOWN_PODS.get(n) or [f"P{k + 1}" for k in range(n)])
            self.log("info", f"board seen on the DAQ data line (no USB): {n} IMUs, "
                             f"named {' '.join(self.pkt['names'])}", "board")
        self.pkt["t"] = time.time()
        perf = time.perf_counter()
        for p in rows:
            t = p["t_us"] + self.pkt["off"]                  # board micros() wraps every 71.6 min
            if self.pkt["last"] is not None and t < self.pkt["last"] - (1 << 31):
                self.pkt["off"] += 1 << 32
                t += 1 << 32
            self.pkt["last"] = t
            self._on_frame("F", p["frame"], t, sidlab_link.packet_vals(p), perf)

    def _pod(self, name):
        if name not in self.pod_live:
            self.pod_live[name] = {"fresh": collections.deque(maxlen=100), "last_fresh": 0.0,
                                   "stalls": 0, "restarts": 0, "q": [1, 0, 0, 0], "ok": 0,
                                   "rec_frames": 0, "rec_fresh": 0}
        return self.pod_live[name]

    # ---------------- device callbacks (reader thread) ----------------
    def _on_sample(self, pod, rid, seq, t_us, status, vals):
        sess = self.session
        if sess is not None and not sess.closed:
            sess.sample(pod, rid, seq, t_us, status, vals)

    def _on_frame(self, kind, num, t_us, vals, perf):
        with self.lock:
            self.fseq += 1
            self.frames.append((self.fseq, [t_us, kind, num] + vals))
            self.recent_t.append(t_us)
            rec = kind == "F" and self.session is not None and not self.session.closed
            for k, name in enumerate(self.pod_names):
                p = self._pod(name)
                ok, fresh = int(vals[6 * k]), int(vals[6 * k + 1])
                p["ok"] = ok
                p["fresh"].append(fresh)
                p["q"] = vals[6 * k + 2: 6 * k + 6]
                if fresh:
                    p["last_fresh"] = perf
                if rec:
                    p["rec_frames"] += 1
                    p["rec_fresh"] += fresh
            if rec and self.state == "starting" and (self.sidlab or self.rec.get("daq_only")):
                self.rec["board_start_t_us"] = t_us        # SID Lab firmware: the first frame after 'g' = start
                self.state = "recording"
                self.session.event(self.unix(perf), "start", f"first frame {num}", t_us, num)
                self.start_evt.set()
            if rec:
                self.session.frame(num, t_us, vals)
                if self.syncmon is not None:
                    self.syncmon.add_frame(num, t_us)
                self.rec["last_frame"] = num
                self.rec["last_t_us"] = t_us
            elif kind == "F" and self.session is None and not self.stray_noted and self.dev.connected:
                self.stray_noted = True
                threading.Thread(target=self._stop_stray, daemon=True).start()

    def _stop_stray(self):
        self.log("warn", "board was recording without a session (left over from before); stopping it")
        try:
            self.dev.send("stop")
        except Exception:
            pass

    def _on_msg(self, tag, text, fields, perf):
        unix = self.unix(perf)
        sess = self.session if (self.session and not self.session.closed) else None
        if tag == "HELLO":
            with self.lock:
                self.hello_at = time.time()
                if self.state in ("connecting", "disconnected"):
                    self.state = "idle"
            self.log("info", f"{fields.get('fw', '?')} {fields.get('ver', '?')} on {fields.get('board', '?')}, "
                             f"{1e6 / max(1, int(fields.get('frame_us') or 1000 * int(fields.get('report_ms', 10)))):.0f} Hz, pods {fields.get('pods', '')}",
                     "board")
            if fields.get("proto") == "sidlab":
                self.dev.recording = False
                self.dev.send("verbose")             # frame lines on (another tool may have sent 'q')
                self.dev.send("clock_go")            # frame clock running (it stays stopped after a 'p')
                return
            if fields.get("rec") == "1" and self.session is None:
                threading.Thread(target=self._stop_stray, daemon=True).start()
            have = fields.get("quat")
            if have is None:
                self.log("warn", "this firmware has no orientation-mode switch (game rotation vector only); "
                                 "upload imu_daq v1.3 to use the rotation vector", "board")
            elif have != self.quat_mode and fields.get("rec") != "1":
                self.dev.send(f"mode {self.quat_mode}")
            clk = fields.get("clock")
            if self.board_clock == "ext" and "clk_pin" not in fields:
                self.log("warn", "this firmware has no DAQ clock input; upload imu_daq 2.1", "board")
            elif clk in ("pit", "ext") and clk != self.board_clock and fields.get("rec") != "1":
                self.dev.send(f"clock {self.board_clock}")
            mag_ms = fields.get("mag_ms")
            if mag_ms is not None and (mag_ms != "0") != self.imu_mag and fields.get("rec") != "1":
                self.dev.send(f"mag {'on' if self.imu_mag else 'off'}")
        elif tag == "STATUS":
            self.fw_status = fields
        elif tag == "POD":
            self.fw_pods[fields.get("name", "?")] = fields
        elif tag == "START":
            with self.lock:
                self.rec["board_start_t_us"] = int(fields.get("t_us", 0))
                self.state = "recording"
            if sess:
                sess.event(unix, "start", text, fields.get("t_us", ""), 0)
            self.start_evt.set()
        elif tag == "STOP":
            self.stop_info = fields
            if sess:
                sess.event(unix, "stop", text, fields.get("t_us", ""), fields.get("frames", ""))
            self.stop_evt.set()
        elif tag == "EVENT":
            name, typ = fields.get("pod", "-"), fields.get("type", "?")
            with self.lock:
                if name in self.pod_live:
                    if typ == "stall":
                        self.pod_live[name]["stalls"] += 1
                    elif typ == "restarted":
                        self.pod_live[name]["restarts"] += 1
            level = "info" if typ in ("restarted", "found") else "warn"
            self.log(level, f"{name} {typ}: {text}", "board")
            if sess:
                sess.event(unix, f"board_{typ}", text, "", fields.get("frame", ""))
        elif tag in ("ERR",):
            self.log("error", text, "board")
            if sess:
                sess.event(unix, "board_error", text)
        elif tag == "RATE":
            self.dev.hello.update(fields)
            self.log("info", f"rate set: {text}", "board")
        elif tag == "MODE":
            self.dev.hello["quat"] = fields.get("quat", "")
            for f in self.fw_pods.values():
                f.pop("head_acc_deg", None)
                f.pop("q_status", None)
            self.log("info", f"orientation: {QUAT_MODES.get(fields.get('quat'), fields.get('quat'))}", "board")
        elif tag == "ACK":
            pass
        elif tag == "SIDSTATUS":                     # SID Lab firmware, every 2 s: rates, I2C errors, bus load
            if text.startswith("Hz:"):
                self.fw_status = {"status": text}
                for name, hz in self.dev.hz.items():
                    self.fw_pods[name] = {"name": name, "hz": hz, "live": "1" if hz > 0 else "0"}
        elif tag == "#":
            if not text.startswith("columns:"):
                self.log("info", text, "board")
        else:
            self.log("info", f"@{tag} {text}", "board")

    def _on_pong(self, tok, t_us, perf):
        send = self.pending.pop(tok, None)
        if send is None:
            return
        su, ru = self.unix(send), self.unix(perf)
        last = getattr(self, "_last_pong_us", None)
        if last is not None and t_us < last - 1_000_000:
            # the board clock went backwards: it rebooted (or a different board). Old ping samples
            # belong to the previous clock, so start the PC<->board fit again.
            self.clock = ClockSync()
            self.dev.unwrap.reset()
            t_us = self.dev.unwrap(t_us % (1 << 32))
            self.log("warn", "board clock restarted (board reset?) - clock sync restarted", "host")
        self._last_pong_us = t_us
        self.clock.add(t_us, su, ru)
        sess = self.session
        if sess and not sess.closed:
            sess.ping(tok, su, ru, t_us)

    def _on_disconnect(self, reason):
        self.log("error", f"board disconnected ({reason})")
        with self.lock:
            was_rec = self.state in ("recording", "starting")
            self.state = "disconnected"
            self.hello_at = None
        if was_rec:
            threading.Thread(target=self._finish, args=("board disconnected during recording",),
                             daemon=True).start()

    # ---------------- maintenance thread ----------------
    def _maintain(self):
        while True:
            try:
                now = time.time()
                if not self.dev.connected:
                    if self.auto_connect and now - self.last_connect_try > 2.0:
                        self.last_connect_try = now
                        port = self.want_port or guess_port()
                        if port:
                            try:
                                self.state = "connecting"
                                self.connect_at = now
                                self.pending.clear()
                                self.dev.connect(port)
                                self.log("info", f"opened {port}")
                            except Exception as e:
                                self.state = "disconnected"
                                msg = str(e)
                                if "PermissionError" in msg or "Access" in msg or "액세스" in msg:
                                    msg = f"{port} is in use by another program (Arduino Serial Monitor?)"
                                if getattr(self, "_last_conn_err", None) != msg:
                                    self.log("warn", f"cannot open {port}: {msg}")
                                    self._last_conn_err = msg
                else:
                    self._last_conn_err = None
                    if self.hello_at is None and now - self.connect_at > 4.0:
                        self.connect_at = now
                        self.log("warn", "no @HELLO from the board: is the imu_daq firmware uploaded? (retrying)")
                        self.dev.send("hello")
                    if now - self.last_ping >= 1.0:
                        self.last_ping = now
                        self.ping_n += 1
                        tok = str(self.ping_n)
                        self.pending[tok] = time.perf_counter()
                        for k in [k for k, v in self.pending.items() if time.perf_counter() - v > 3]:
                            self.pending.pop(k, None)
                        self.dev.send(f"ping {tok}")
                    if now - self.last_status >= 2.0:
                        self.last_status = now
                        self.dev.send("status")
                if not self.dev.connected:
                    # no USB: the board counts as present while its packets arrive on the DAQ data line
                    if self.state in ("disconnected", "connecting") and self.daq_link:
                        self.state = "idle"
                    elif self.state == "idle" and not self.daq_link:
                        self.state = "disconnected"
                elif self.dev.pod_names and self.dev.pod_names != getattr(self, "_saved_names", None):
                    self._saved_names = list(self.dev.pod_names)     # names for the no-USB packets
                    if load_host_settings().get("pod_names") != self._saved_names:
                        save_host_settings({"pod_names": self._saved_names})
                self._manage_preview(now)
                d = self.daq
                if d is not None and d.error and not getattr(d, "_error_logged", False):
                    d._error_logged = True
                    self.log("error", d.error, "daq")
                    if self.session:
                        self.session.event(self.unix(), "daq_error", d.error)
            except Exception as e:
                self.log("error", f"maintenance: {e}")
            time.sleep(0.2)

    # ---------------- commands ----------------
    def connect(self, port):
        if self.state in ("recording", "starting", "stopping"):
            raise RuntimeError("stop the recording first")
        self.dev.disconnect()
        self.state = "disconnected"
        self.want_port = port or None
        self.auto_connect = True
        self.last_connect_try = 0.0

    def disconnect(self):
        if self.state in ("recording", "starting", "stopping"):
            raise RuntimeError("stop the recording first")
        self.auto_connect = False
        self.dev.disconnect()
        self.state = "disconnected"
        self.hello_at = None
        self.log("info", "disconnected")

    def set_quat_mode(self, mode):
        if mode not in QUAT_MODES:
            raise RuntimeError("mode must be game or rv")
        if self.state in ("recording", "starting", "stopping"):
            raise RuntimeError("stop the recording first")
        self.quat_mode = mode
        save_host_settings({"quat_mode": mode})
        if self.dev.connected:
            self.dev.send(f"mode {mode}")

    def send_simple(self, cmd):
        if self.state != "idle":
            raise RuntimeError("only possible while idle")
        self.dev.send(cmd)

    # ---------------- DAQ preview (idle) ----------------
    def _stop_preview(self):
        with self.preview_lock:
            p, self.preview = self.preview, None
        if p is not None:
            p.stop()

    def _manage_preview(self, now):
        with self.preview_lock:
            cfg = self.daq_cfg
            want = (self.preview_on and self.state in ("idle", "disconnected", "connecting") and cfg["enabled"]
                    and cfg["device"] and daqmod.HAVE_NIDAQMX)
            p = self.preview
            if p is not None:
                if p.error:
                    err = p.error.splitlines()[0][:200]
                    if err != self.preview_err:
                        self.log("warn", f"DAQ preview stopped: {err}", "daq")
                    self.preview_err, self.preview_retry = err, now + 3.0
                    self._stop_preview()
                elif not want:
                    self._stop_preview()
                return
            if not want or now < self.preview_retry:
                return
            try:
                r = daqmod.DaqRecorder(None, cfg["device"], cfg["sync_chan"],
                                       [c.strip() for c in str(cfg["extra_chans"]).split(",") if c.strip()],
                                       cfg["rate"], cfg["range"], cfg["terminal"], cfg.get("data_line", ""),
                                       on_packets=self._on_packets)
                r.start(self.unix)
                self.preview, self.preview_err = r, ""
            except Exception as e:
                try:
                    r.stop()
                except Exception:
                    pass
                err = str(e).splitlines()[0][:200] if str(e) else repr(e)
                if err != self.preview_err:
                    self.log("warn", f"DAQ preview failed: {err}", "daq")
                self.preview_err, self.preview_retry = err, now + 5.0

    def set_preview(self, on):
        self.preview_on = bool(on)
        self.preview_err, self.preview_retry = "", 0.0
        if not self.preview_on:
            self._stop_preview()
        self.log("info", "DAQ preview " + ("on" if self.preview_on else "off"), "user")

    def set_daq(self, cfg):
        if self.state in ("recording", "starting", "stopping"):
            raise RuntimeError("stop the recording first")
        for k in self.daq_cfg:
            if k in cfg:
                self.daq_cfg[k] = cfg[k]
        self.daq_cfg["rate"] = float(self.daq_cfg["rate"])
        self.daq_cfg["range"] = float(self.daq_cfg["range"])
        self._stop_preview()                 # restart the preview with the new settings
        self.preview_err, self.preview_retry = "", 0.0

    def refresh_daq(self):
        self._stop_preview()
        self.preview_err, self.preview_retry = "", 0.0
        self.daq_devices = daqmod.list_devices()
        names = [d["name"] for d in self.daq_devices["devices"]]
        if names and self.daq_cfg["device"] not in names:
            self.daq_cfg["device"] = names[0]
        return self.daq_devices

    def marker(self, text):
        sess = self.session
        frame = self.rec.get("last_frame", "")
        self.log("info", f"marker: {text or '(no text)'}" + (f" at frame {frame}" if sess else " (not recording)"),
                 "user")
        if sess and not sess.closed:
            sess.event(self.unix(), "marker", text or "", self.rec.get("last_t_us", ""), frame)

    def start(self, meta):
        if not self.busy.acquire(blocking=False):
            raise RuntimeError("busy")
        try:
            if self.state != "idle":
                raise RuntimeError(f"cannot start while {self.state}")
            daq_only = not self.dev.connected     # board on a power bank: everything comes through the DAQ
            if not self.pod_names:
                raise RuntimeError("board has not reported its IMUs yet")
            if daq_only and not (self.daq_cfg["enabled"] and self.daq_cfg["device"] and self.daq_cfg.get("data_line")):
                raise RuntimeError("no USB to the board: recording needs the DAQ with its data line (P0.0)")
            names = list(self.pod_names)
            with self.preview_lock:
                self.state = "starting"
            self._stop_preview()                 # the recording task needs the DAQ
            if daq_only:
                hello = {"fw": "teensy_spine_imu", "proto": "sidlab", "link": "DAQ data line (no USB)",
                         "frame_us": round(1e6 / 120), "quat": "game", "pods": ",".join(names)}
            else:
                hello = dict(self.dev.hello)
            frame_us = int(hello.get("frame_us", 10000))
            meta = dict(meta)
            meta.update({"app_version": APP_VERSION, "firmware": hello, "port": self.dev.port if not daq_only else None,
                         "board_link": "daq" if daq_only else "usb",
                         "pc_start_unix_s": time.time(), "daq_config": dict(self.daq_cfg),
                         "orientation_mode": hello.get("quat", "game"),
                         "orientation_mode_name": QUAT_MODES.get(hello.get("quat", "game"), "")})
            sensors = "acc" in str(hello.get("sensors", ""))
            sess = Session(self.data_dir, meta, names, sensors=sensors, ages=self.sidlab or daq_only)
            save_spine_cal(sess.dir, getattr(self, "spine_cal", None))
            if not str(meta.get("task", "")).startswith("emg_"):   # the EMG normalization this trial relies on
                norm = os.path.join(os.path.dirname(sess.dir), "emg_norm.json")
                if os.path.isfile(norm):
                    try:
                        shutil.copy2(norm, os.path.join(sess.dir, "emg_norm.json"))
                    except OSError:
                        pass
            expinfo.copy_into(sess.dir)                         # session / participant / jig / checklist info
            cur = self.calib.get("current")
            if cur and meta.get("kind") != "static_calibration":
                calmod.save(sess.dir, cur)                      # the calibration this trial relies on
                sess.write_meta({"calibration_session": cur.get("session"), "calibration_when": cur.get("when")})
            with self.lock:
                for p in self.pod_live.values():
                    p["rec_frames"] = p["rec_fresh"] = 0
                self.rec = {"t0": time.time(), "frame_us": frame_us, "daq_only": daq_only}
                self.session = sess
            self.log("info", f"session {sess.name}")
            # GoPros first: they take ~1 s to start encoding, so the video covers frame 0
            if meta.get("kind") != "static_calibration":
                gp = self.gopro.start_all(self.unix, sess.dir)
                if gp:
                    ok = [n for n, r in gp.items() if r.get("ok")]
                    sess.event(self.unix(), "gopro_start", ", ".join(ok) or "none started")
                    sess.write_meta({"gopro": {n: {k: r.get(k) for k in ("serial", "model", "ok", "settings")}
                                               for n, r in gp.items()}})
            if self.sidlab and not daq_only:
                # SID Lab firmware: stop its frame clock; after 0.5 s without frames it closes the SD file, and
                # the next 'g' starts a new SD file at frame 0 (with the 4 ms SYNC marker)
                self.dev.send("clock_stop")
                time.sleep(0.7)
            # DAQ next, so it sees the frame-0 pulse
            self.daq = None
            self.start_evt.clear()           # (no USB: the first data-line packet is the start)
            cfg = self.daq_cfg
            if cfg["enabled"]:
                if not cfg["device"]:
                    msg = "DAQ enabled but no NI-DAQmx device found; recording IMU only"
                    if cfg.get("require"):
                        raise RuntimeError(msg)
                    self.log("warn", msg, "daq")
                    sess.event(self.unix(), "daq_missing", msg)
                else:
                    try:
                        d = daqmod.DaqRecorder(sess.dir, cfg["device"], cfg["sync_chan"],
                                               [c.strip() for c in str(cfg["extra_chans"]).split(",") if c.strip()],
                                               cfg["rate"], cfg["range"], cfg["terminal"],
                                               cfg.get("data_line", ""), on_packets=self._on_packets)
                        d.start(self.unix)
                        self.daq = d
                        self.log("info", f"DAQ {cfg['device']} recording {', '.join(d.channels)} at "
                                         f"{cfg['rate']:.0f} Hz", "daq")
                        time.sleep(0.3)
                    except Exception as e:
                        msg = f"DAQ start failed: {e}"
                        sess.event(self.unix(), "daq_error", msg)
                        if cfg.get("require") or daq_only:
                            raise RuntimeError(msg)
                        self.log("error", msg + " — recording IMU only", "daq")
            self.syncmon = SyncMonitor(frame_us, self.daq.rate if self.daq else None)
            if daq_only:
                if not self.start_evt.wait(3.0):
                    raise RuntimeError("no packets from the board on the DAQ data line (P0.0): is it powered?")
                self.log("info", "recording through the DAQ (board on its power bank, no USB): the trial starts at "
                                 f"frame {self.rec.get('last_frame')}, no SD-card copy")
            elif self.sidlab:
                self.dev.sd = {}
                self.dev.recording = True
                self.dev.send("clock_go")
                if not self.start_evt.wait(3.0):
                    raise RuntimeError("no frames from the board after starting its frame clock ('g')")
            else:
                self.dev.send("start")
                if not self.start_evt.wait(3.0):
                    raise RuntimeError("board did not confirm start (@START)")
            self.log("info", "recording")
            return {"session": sess.name, "dir": sess.dir}
        except Exception as e:
            self.log("error", f"start failed: {e}")
            if self.session and not self.session.closed:
                try:
                    self._finish(f"start failed: {e}", locked=True)
                except Exception:
                    pass                         # already logged; report the start error below
            elif self.state == "starting":
                self.state = "idle"
            raise
        finally:
            self.busy.release()

    # ---------------- static calibration ----------------
    def calibrate(self, seconds, meta):
        """Record a short 'static_cal' trial while the participant holds still, then analyze it."""
        seconds = max(2.0, min(30.0, float(seconds or 5)))
        if self.calib.get("running"):
            raise RuntimeError("a calibration is already running")
        if self.state != "idle":
            raise RuntimeError(f"cannot calibrate while {self.state}")
        m = dict(meta or {})
        m.update(label="static_cal", task="static_cal", kind="static_calibration", calibration_seconds=seconds)
        r = self.start(m)
        sess = self.session
        self.calib.update(running=True, until=time.time() + seconds, seconds=seconds, session=sess.name, error="")
        self.log("info", f"static calibration: hold still for {seconds:.0f} s", "user")
        threading.Thread(target=self._calib_run, args=(sess, seconds, m.get("subject", "")),
                         name="calibration", daemon=True).start()
        return r

    def _calib_run(self, sess, seconds, subject):
        try:
            end = time.time() + seconds
            while time.time() < end and self.session is sess and not sess.closed:
                time.sleep(0.05)
            if self.session is not sess or sess.closed:
                self.calib.update(error="stopped before the hold finished: calibration not saved")
                self.log("warn", "static calibration stopped early: not saved")
                return
            self.stop()
            res = calmod.analyze(sess.dir, sess.pod_names, subject, seconds)
            calmod.save(sess.dir, res)
            self.calib["attempt"] = res
            if res.get("ok"):
                self.calib["current"] = res
                calmod.save(self.data_dir, res, "calibration_last.json")
                parts = [f"{p} moved {v.get('moved_max_deg', 0):.1f}°" for p, v in res["imus"].items()]
                self.log("info", "static calibration OK: " + ", ".join(parts))
            else:
                self.calib["error"] = "; ".join(res.get("problems", [])) or "calibration failed"
                self.log("warn", "static calibration not accepted: " + self.calib["error"])
        except Exception as e:
            self.calib["error"] = f"calibration failed: {e}"
            self.log("error", self.calib["error"])
        finally:
            self.calib["running"] = False

    def stop(self):
        if not self.busy.acquire(timeout=5):
            raise RuntimeError("busy")
        try:
            if self.state != "recording":
                raise RuntimeError(f"not recording ({self.state})")
            return self._finish(None, locked=True)
        finally:
            self.busy.release()

    def _fetch_sd(self, sess):
        """Firmware >= 2.5 records each trial to the Teensy SD card too. Copy that file into the trial folder
        (imu_sd.csv) and rebuild imu.csv / imu_samples.csv from it; the USB copies stay as *_live.csv.
        Returns a dict for summary.json, or None when there is no SD file."""
        name = self.stop_info.get("sd_file", "-")
        if name in ("", "-") or not self.dev.connected:
            return None
        note = {"file": name, "lines_on_card": int(self.stop_info.get("sd_lines", 0) or 0),
                "overruns": int(self.stop_info.get("sd_overruns", 0) or 0),
                "usb_skipped_frames": int(self.stop_info.get("usb_skip_f", 0) or 0),
                "usb_skipped_samples": int(self.stop_info.get("usb_skip_s", 0) or 0)}
        path = os.path.join(sess.dir, "imu_sd.csv")
        t0 = time.time()
        try:
            self.log("info", f"downloading {name} from the Teensy SD card", "board")
            n = self.dev.fetch_file(name, path, progress=lambda k: self.log("info", f"SD download: {k} lines", "board"))
            nf, ns = sess.rebuild_from_sd(path)
            note.update(downloaded_lines=n, frames=nf, samples=ns, seconds=round(time.time() - t0, 1), used=True)
            self.log("info", f"{name}: {nf} frames, {ns} samples from the SD card ({note['seconds']} s)", "board")
        except Exception as e:
            note.update(used=False, error=str(e))
            self.log("warn", f"SD card copy not used ({e}); keeping the live USB data", "board")
        return note

    def _finish(self, reason, locked=False):
        """Stop the board and DAQ, write the session files. Returns the summary."""
        sess = self.session
        if sess is None or sess.closed:
            return None
        self.state = "stopping"
        self.stop_evt.clear()
        self.stop_info = {}
        if self.dev.connected and self.sidlab:
            try:
                self.dev.send("clock_stop")          # frames stop; 0.5 s later the board closes the SD file
                end = time.time() + 2.0
                while time.time() < end and "closed" not in self.dev.sd:
                    time.sleep(0.05)
                sd = dict(self.dev.sd)
                self.stop_info = {"frames": sd.get("frames", sess.frames), "sd_file": sd.get("closed", "-"),
                                  "sd_lines": sd.get("frames", 0),
                                  "sd_missed_edges": sd.get("missed_edges", ""), "sd_overruns": sd.get("overruns", "")}
                sess.event(self.unix(), "stop", "frame clock stopped ('p')", "", sess.last_frame)
            except Exception as e:
                self.log("warn", f"stop command failed: {e}")
            self.dev.recording = False
        elif self.dev.connected:
            try:
                self.dev.send("stop")
                if not self.stop_evt.wait(3.0):
                    self.log("warn", "board did not confirm stop (@STOP)")
            except Exception as e:
                self.log("warn", f"stop command failed: {e}")
        time.sleep(0.4)                     # let the last pulses and lines arrive
        try:                                # GoPros last, so the video covers the final frame
            gp = self.gopro.stop_all(self.unix)
            if gp is not None:
                sess.event(self.unix(), "gopro_stop", ", ".join(n for n, r in gp.items() if r.get("ok")))
        except Exception as e:
            self.log("warn", f"GoPro stop failed: {e}", "gopro")
        if reason:
            sess.event(self.unix(), "abort", reason)
        daq_meta = pulses = align = summary = None
        # Whatever fails while saving, the DAQ is released and the app returns to idle,
        # so the next trial can still start (the raw files stay in the trial folder).
        try:
            if self.daq is not None:
                d, self.daq = self.daq, None
                daq_meta = d.stop()
                if self.syncmon is not None:
                    self.syncmon.update(d, final=True)
                pulses = list(d.edges.pulses)
                frames_sent = int(self.stop_info.get("frames", sess.frames))
                if self.sidlab or self.rec.get("daq_only"):
                    align = self._align_sidlab(sess, d, pulses)
                else:
                    align = daqmod.align(pulses, d.rate, frames_sent, self.rec.get("frame_us", 10000))
            if self.syncmon is not None and self.syncmon.active:
                self.syncmon.update(None, final=True)
            sd_note = self._fetch_sd(sess)
            summary = sess.finalize(lambda s: ClockSync().fit_samples(s), self.rec.get("frame_us", 10000),
                                    self.stop_info, daq_meta, pulses, align)
            summary["dir"] = sess.dir
            if sd_note:
                summary["sd_card"] = sd_note
            if getattr(self, "_data_line_note", None):
                summary["daq_data_line"] = self._data_line_note
                self._data_line_note = None
            if reason:
                summary["aborted"] = reason
        except Exception as e:
            self.log("error", f"saving {sess.name} failed: {e} - raw files kept in {sess.dir}")
            raise
        finally:
            sess.close()
            if self.sidlab and self.dev.connected:
                try:
                    self.dev.send("clock_go")        # frames again for the live view
                except Exception:
                    pass
            with self.lock:
                if summary is not None:
                    self.last_summary = summary
                self.session = None
                self.stray_noted = False
                self.state = "idle" if (self.dev.connected and self.hello_at) or self.rec.get("daq_only") else "disconnected"
        pods = ", ".join(f"{k} {v['fresh_pct']:.1f}%" for k, v in summary.get("pods", {}).items())
        ds = summary.get("daq_sync")
        sync = "" if ds is None else (" | SYNC PASS" if ds.get("ok") else f" | SYNC FAIL: {ds.get('reason')}")
        self.log("info" if not reason else "warn",
                 f"saved {sess.name}: {summary.get('frames_received')} frames, "
                 f"{summary.get('missing_frames')} missing, {summary.get('duration_s', 0)} s, {pods}{sync}")
        return summary

    def _align_sidlab(self, sess, d, pulses):
        """SID Lab firmware: DAQ time of every frame. First choice: the frame-coded SYNC pulses (each pulse names
        its frame). The IMU packets on the DAQ data line (P0.0) are saved as imu_daq.csv; when SYNC cannot be
        read, their DAQ times are used instead."""
        frame_us = self.rec.get("frame_us", 8333)
        seen = list(range(sess.first_frame, sess.last_frame + 1)) if sess.first_frame is not None else []
        frame_times, rep = sidlab_link.align_coded(pulses, d.rate, seen, frame_us)
        self._data_line_note = None
        if not d.data_line:
            return frame_times, rep
        note = {"line": d.data_line, "bad_checksums": d.decoder.bad, "error": d.di_error}
        self._data_line_note = note
        if not d.packets:
            note["packets"] = 0
            self.log("warn", f"no IMU packets on the DAQ data line ({d.data_line}): check Teensy pin 1 -> "
                             "terminal 65 and GND -> 82", "daq")
            return frame_times, rep
        note.update(sidlab_link.write_packets(os.path.join(sess.dir, "imu_daq.csv"), d.packets, sess.pod_names))
        note["file"] = "imu_daq.csv"
        if frame_times is not None and rep.get("ok"):
            return frame_times, rep
        tab = sidlab_link.frame_time_table(d.packets)
        top = max([f for f in tab if f >= 0] + [sess.last_frame or 0])
        ft = np.full(top + 1, np.nan)
        for f, t in tab.items():
            if f >= 0:
                ft[f] = t
        if frame_times is not None:                   # SYNC times where SYNC could be read
            n = min(len(ft), len(frame_times))
            m = np.isfinite(frame_times[:n])
            ft[:n][m] = frame_times[:n][m]
        miss = int(np.isnan(ft[seen]).sum()) if seen else 0
        rep.update(method="data-line packets (P0.0)" + (" + SYNC" if frame_times is not None else ""),
                   sync_reason=rep.pop("reason", None), frames_without_time=miss, ok=miss == 0)
        if miss:
            rep["reason"] = f"{miss} received frames have neither a SYNC pulse nor a data packet"
        return ft, rep

    def shutdown(self):
        if self.session and not self.session.closed:
            self.log("warn", "closing: stopping the recording")
            self._finish("server closed during recording")
        self.auto_connect = False
        self._stop_preview()
        self.gopro.shutdown()
        self.dev.disconnect()

    def video_import(self, folder, dry_run):
        import video_import
        if not folder or not os.path.isdir(folder):
            raise RuntimeError(f"folder not found: {folder or '(empty)'}")
        if dry_run:
            return video_import.import_videos(folder, self.data_dir, True, log=lambda t: None)
        if getattr(self, "importing", False):
            raise RuntimeError("an import is already running")
        self.importing = True

        def run():
            try:
                r = video_import.import_videos(folder, self.data_dir, False,
                                               log=lambda t: self.log("info", t, "video"))
                self.log("info", f"video import done: {len(r['imported'])} copied, "
                                 f"{len(r['unmatched'])} not matched", "video")
            except Exception as e:
                self.log("error", f"video import failed: {e}", "video")
            finally:
                self.importing = False
        threading.Thread(target=run, name="video-import", daemon=True).start()
        return {"started": True}

    def set_gopro(self, cfg):
        if self.state in ("recording", "starting", "stopping"):
            raise RuntimeError("stop the recording first")
        c = self.gopro.set_cfg(cfg)
        save_host_settings({"gopro": c})
        self.log("info", "GoPro: " + ("on" if c["enabled"] else "off")
                 + (" over Bluetooth (videos stay on the SD cards)" if c["transport"] == "ble" else
                    " over USB" + (", download after stop" if c["download"] else ", keep on SD card"))
                 + (", required" if c["require"] else ""), "user")
        return c

    # ---------------- views ----------------
    def frames_since(self, cursor, limit=600):
        out = []
        with self.lock:
            for seq, row in reversed(self.frames):
                if seq <= cursor:
                    break
                out.append(row)
                if len(out) >= limit:
                    break
            last = self.fseq
        out.reverse()
        return last, out

    def log_since(self, cursor):
        with self.lock:
            items = [d for s, d in self.logbuf if s > cursor]
            return self.lseq, items

    def status(self):
        with self.lock:
            t = list(self.recent_t)
            rate = (len(t) - 1) / ((t[-1] - t[0]) / 1e6) if len(t) > 10 and t[-1] > t[0] else 0.0
            now_perf = time.perf_counter()
            pods = []
            for k, name in enumerate(self.pod_names):
                p = self._pod(name)
                fr = p["fresh"]
                fw = self.fw_pods.get(name, {})
                pods.append({
                    "name": name, "ok": p["ok"],
                    "addr": next((x.split(":")[1] for x in self.dev.hello.get("pods", "").split(",")
                                  if x.startswith(name + ":")), ""),
                    "fresh_recent": round(100.0 * sum(fr) / len(fr), 1) if fr else 0.0,
                    "silent_s": round(now_perf - p["last_fresh"], 2) if p["last_fresh"] else None,
                    "live": fw.get("live", "1") == "1",
                    "quat": fw.get("quat"),
                    "q_status": int(fw["q_status"]) if fw.get("q_status") not in (None, "") else None,
                    "head_acc_deg": float(fw["head_acc_deg"]) if fw.get("head_acc_deg") not in (None, "", "-1.0") else None,
                    "stalls": p["stalls"], "restarts": p["restarts"],
                    "rec_fresh": round(100.0 * p["rec_fresh"] / p["rec_frames"], 1) if p["rec_frames"] else None,
                    "where": self.dev.pod_where.get(name, ""),
                    "i2c": self.dev.pod_addr.get(name, ""),
                    "hz": self.dev.hz.get(name),
                    "diag": self.dev.pod_diag.get(name),
                    "age_us": self.dev.ages[k] if k < len(self.dev.ages) else None,
                })
            sess = self.session
            rec = None
            if sess and not sess.closed:
                rec = {"name": sess.name, "dir": sess.dir, "elapsed": round(time.time() - self.rec.get("t0", time.time()), 1),
                       "frames": sess.frames, "missing": sess.missing, "markers": sess.markers,
                       "last_frame": self.rec.get("last_frame")}
            d = self.daq
            sm = self.syncmon
            out = {
                "app_version": APP_VERSION, "state": self.state, "port": self.dev.port if self.dev.connected else None,
                "want_port": self.want_port, "hello": self.dev.hello,
                "link": "usb" if self.dev.connected else ("daq" if self.daq_link else None), "rate_hz": round(rate, 2),
                "quat_mode": self.quat_mode,
                "board": self.fw_status, "pods": pods, "rec": rec, "clock": self.clock.snapshot(),
                "daq": {"cfg": self.daq_cfg, "devices": self.daq_devices, "live": d.live() if d else None,
                        "preview": self.preview.live() if self.preview else None,
                        "preview_error": self.preview_err, "preview_on": self.preview_on},
                "last_summary": self.last_summary, "data_dir": self.data_dir,
                "bad_lines": self.dev.bad_lines,
                "spine_cal_rev": self.spine_cal_rev,
                # Connections view: firmware facts about the I2C buses / muxes and the last pod scan
                "links": {"proto": self.dev.proto, "bus": self.dev.bus, "scan_t": self.dev.scan_t,
                          "status_line": self.dev.status_line, "now": time.time(),
                          "status_age_s": round(time.time() - self.dev.bus["A"]["t"], 1)
                          if self.dev.bus.get("A", {}).get("t") else None},
            }
        # sync monitor + clock plot (outside the main lock: the frame reader must not wait on it)
        if sm is not None:
            if sm.active and d is not None:
                sm.update(d)
            elif sm.active and self.state == "recording":
                sm.update(None)
            out["sync"] = sm.snapshot()
        else:
            out["sync"] = None
        out["clockplot"] = self.clock.plot_data()
        out["gopro"] = self.gopro.snapshot()
        c = self.calib
        out["calib"] = {"running": c["running"], "seconds": c["seconds"], "session": c["session"], "error": c["error"],
                        "remaining_s": round(max(0.0, c["until"] - time.time()), 1) if c["running"] else 0.0,
                        "current": c["current"], "attempt": c["attempt"]}
        src = d if d is not None else self.preview
        try:
            out["emg"] = src.emg_view() if src is not None else None
        except Exception:
            out["emg"] = None
        return out

    def set_spine_cal(self, body):
        """Store a spine calibration sent by a page. A page that sends no body axes (B) for the same
        neutral pose (q0) is out of date: keep the forward-bend axis instead of clearing it."""
        old = self.spine_cal or {}
        kept = False
        if body.get("B") is None and old.get("B") is not None and same_q0(body.get("q0"), old.get("q0")):
            body = dict(body, B=old["B"])
            kept = True
            self.log("warn", "spine calibration: a page sent no forward-bend axis for the same neutral pose; "
                             "kept the existing axis", "spine")
        self.spine_cal = body
        self.spine_cal_rev += 1
        save_spine_cal(self.data_dir, body, "spine_cal_last.json")
        sess = self.session
        if sess and not sess.closed:
            save_spine_cal(sess.dir, body)
            sess.event(self.unix(), "spine_cal", json.dumps(body.get("map")), "", "")
        return body, kept

    def sessions(self, limit=300):
        # recordings live in <date>/<subject>/<trial>/ (or, older ones, directly in the data folder)
        found = []
        root = self.data_dir
        for dirpath, dirnames, filenames in os.walk(root):
            depth = os.path.relpath(dirpath, root).count(os.sep) + (dirpath != root)
            if "summary.json" in filenames:
                try:
                    found.append((os.path.getmtime(os.path.join(dirpath, "session.json")
                                                   if "session.json" in filenames else dirpath), dirpath))
                except OSError:
                    pass
                dirnames[:] = []
            elif depth >= 3:
                dirnames[:] = []
        found.sort(reverse=True)
        out = []
        for _, folder in found[:limit]:
            n = os.path.basename(folder)
            p = os.path.join(folder, "summary.json")
            try:
                with open(p) as f:
                    s = json.load(f)
                ds = s.get("daq_sync")
                files = []
                for e in sorted(os.scandir(folder), key=lambda e: e.name):
                    if e.is_file():
                        files.append({"name": e.name, "bytes": e.stat().st_size})
                meta = {}
                try:
                    with open(os.path.join(folder, "session.json"), encoding="utf-8") as f:
                        meta = json.load(f)
                except Exception:
                    pass
                out.append({"name": n, "dir": folder, "files": files,
                            "bytes": sum(f["bytes"] for f in files), "started": s.get("started"),
                            "subject": meta.get("subject", ""), "trial": meta.get("label", ""),
                            "rel": os.path.relpath(folder, root), "date": meta.get("date", ""),
                            "subject_id": meta.get("subject_id", ""), "task": meta.get("task", ""), "task_name": meta.get("task_name", ""),
                            "trial_n": meta.get("trial", ""),
                            "notes": meta.get("notes", ""),
                            "frames": s.get("frames_received"), "missing": s.get("missing_frames"),
                            "duration_s": s.get("duration_s"),
                            "pods": {k: v.get("fresh_pct") for k, v in s.get("pods", {}).items()},
                            "sync": None if ds is None else bool(ds.get("ok")),
                            "aborted": s.get("aborted")})
            except Exception:
                pass
        return out


# ---------------- HTTP ----------------
APP = None
def same_q0(a, b, tol=1e-5):
    """True when two {imu: [w, x, y, z]} neutral sets are the same calibration."""
    if not isinstance(a, dict) or not isinstance(b, dict) or not a or set(a) != set(b):
        return False
    try:
        return all(len(a[k]) == 4 and max(abs(float(x) - float(y)) for x, y in zip(a[k], b[k])) < tol for k in a)
    except (TypeError, ValueError):
        return False


def save_spine_cal(folder, cal, name="spine_cal.json"):
    """Store the Spine view calibration (neutral quaternions, body axes) next to a recording."""
    if not cal or not folder:
        return
    try:
        with open(os.path.join(folder, name), "w", encoding="utf-8") as f:
            json.dump(cal, f, indent=1)
    except OSError:
        pass


MIME = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8",
        ".css": "text/css; charset=utf-8", ".svg": "image/svg+xml", ".png": "image/png"}


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt, *args):
        pass

    def _json(self, obj, code=200):
        body = json.dumps(obj, default=float).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path = urlparse(self.path).path
        try:
            if path in ("/", "/index.html"):
                return self._file("index.html")
            if path in ("/spine", "/spine.html"):
                return self._file("spine.html")
            if path in ("/review", "/review.html"):
                return self._file("review.html")
            if path in ("/emg", "/emg.html"):
                return self._file("emg.html")
            if path in ("/api/emgcal/trials", "/api/emgcal/load"):   # EMG normalization page (read-only)
                from urllib.parse import parse_qs
                import emgnorm
                q = {k: v[0] for k, v in parse_qs(urlparse(self.path).query).items()}
                if not q.get("subject"):
                    return self._json({"ok": False, "error": "no subject"}, 400)
                if path.endswith("/load"):
                    return self._json({"ok": True, "norm": emgnorm.load(APP.data_dir, q.get("date"), q["subject"])})
                kw = {"win_s": min(2.0, max(0.05, float(q.get("win", 0.5)))), "hold": min(0.95, max(0.1, float(q.get("hold", 0.6)))),
                      "use_filter": q.get("filter", "1") != "0"}
                sd, tr = emgnorm.trials(APP.data_dir, q.get("date"), q["subject"], **kw)
                return self._json({"ok": True, "dir": sd, "rel": os.path.relpath(sd, APP.data_dir), "trials": tr,
                                   "norm": emgnorm.load(APP.data_dir, q.get("date"), q["subject"])})
            if path.startswith("/static/"):
                return self._file(path[len("/static/"):])
            if path == "/api/state":
                return self._json(APP.status())
            if path == "/api/ports":
                return self._json({"ports": list_serial_ports(), "guess": guess_port()})
            if path == "/api/daq/devices":
                return self._json(APP.refresh_daq())
            if path == "/api/next_trial":
                from urllib.parse import parse_qs
                from session import next_trial, subject_id, date_id
                q = {k: v[0] for k, v in parse_qs(urlparse(self.path).query).items()}
                return self._json({"ok": True, "trial": next_trial(APP.data_dir, q.get("date"), q.get("subject"), q.get("task", "")),
                                   "subject_id": subject_id(q.get("subject")), "date": date_id(q.get("date"))})
            if path == "/api/sessions":
                return self._json({"sessions": APP.sessions()})
            if path == "/api/review":            # one finished recording, for the Review page (read-only)
                from urllib.parse import parse_qs
                import review
                rel = (parse_qs(urlparse(self.path).query).get("rel") or [""])[0]
                root = os.path.abspath(APP.data_dir)
                full = os.path.abspath(os.path.join(root, rel))
                if not rel or not full.startswith(root + os.sep) or not os.path.isfile(os.path.join(full, "summary.json")):
                    return self._json({"ok": False, "error": "recording not found"}, 404)
                return self._json({"ok": True, **review.load(full, root)})
            if path == "/api/spine_cal":
                return self._json({"ok": True, "cal": APP.spine_cal, "rev": APP.spine_cal_rev})
            if path == "/api/expinfo":           # session / participant / jig / checklist info of one date + subject
                from urllib.parse import parse_qs
                q = {k: v[0] for k, v in parse_qs(urlparse(self.path).query).items()}
                return self._json({"ok": True, **expinfo.load(APP.data_dir, q.get("date"), q.get("subject"))})
            if path == "/api/stream":
                return self._stream()
            self._json({"error": "not found"}, 404)
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            pass

    def _file(self, rel):
        full = os.path.normpath(os.path.join(STATIC, rel))
        if not full.startswith(STATIC) or not os.path.isfile(full):
            return self._json({"error": "not found"}, 404)
        with open(full, "rb") as f:
            body = f.read()
        self.send_response(200)
        self.send_header("Content-Type", MIME.get(os.path.splitext(full)[1], "application/octet-stream"))
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _stream(self):
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "keep-alive")
        self.end_headers()
        fcur = max(0, APP.fseq - 1000)     # start with the last ~10 s
        lcur = max(0, APP.lseq - 200)
        last_status = 0.0
        while True:
            fcur, rows = APP.frames_since(fcur)
            lcur, logs = APP.log_since(lcur)
            msg = {"f": rows}
            if logs:
                msg["log"] = logs
            now = time.time()
            if now - last_status > 0.25:
                msg["s"] = APP.status()
                last_status = now
            if rows or logs or "s" in msg:
                data = json.dumps(msg, separators=(",", ":"), default=float)
                self.wfile.write(f"data: {data}\n\n".encode())
                self.wfile.flush()
            time.sleep(0.04)

    def do_POST(self):
        path = urlparse(self.path).path
        n = int(self.headers.get("Content-Length") or 0)
        try:
            body = json.loads(self.rfile.read(n) or b"{}")
        except json.JSONDecodeError:
            body = {}
        try:
            if path == "/api/start":
                return self._json({"ok": True, **APP.start(body)})
            if path == "/api/stop":
                if APP.state == "recording":
                    APP.log("info", "stop requested (Stop button / API)", "user")
                return self._json({"ok": True, "summary": APP.stop()})
            if path == "/api/marker":
                APP.marker(str(body.get("text", ""))[:200])
                return self._json({"ok": True})
            if path == "/api/connect":
                APP.connect(body.get("port"))
                return self._json({"ok": True})
            if path == "/api/disconnect":
                APP.disconnect()
                return self._json({"ok": True})
            if path == "/api/restart":
                APP.send_simple("restart")
                return self._json({"ok": True})
            if path == "/api/podstatus":          # SID Lab 's': one line per pod (ok, updates, fresh frames)
                if not APP.dev.connected:
                    raise RuntimeError("board not connected")
                APP.dev.send("status_full")
                return self._json({"ok": True})
            if path == "/api/quatmode":
                APP.set_quat_mode(str(body.get("mode", "")))
                return self._json({"ok": True, "mode": APP.quat_mode})
            if path == "/api/rate":
                ms = int(body.get("ms", 10))
                APP.send_simple(f"rate {ms}")
                return self._json({"ok": True})
            if path == "/api/calibrate":
                r = APP.calibrate(body.get("seconds", 5), {k: body.get(k, "") for k in ("subject", "notes")})
                return self._json({"ok": True, **r})
            if path == "/api/preview":
                APP.set_preview(body.get("on", True))
                return self._json({"ok": True, "on": APP.preview_on})
            if path == "/api/daq":
                APP.set_daq(body)
                return self._json({"ok": True, "cfg": APP.daq_cfg})
            if path == "/api/gopro":
                return self._json({"ok": True, "cfg": APP.set_gopro(body)})
            if path == "/api/gopro/action":       # "connect" / "pair" / "disconnect" (Settings buttons)
                if APP.state in ("recording", "starting", "stopping"):
                    raise RuntimeError("stop the recording first")
                APP.gopro.request(str(body.get("action", "")))
                return self._json({"ok": True})
            if path == "/api/gopro/video":        # resolution / frame rate / lens / HyperSmooth for all cameras
                if APP.state in ("recording", "starting", "stopping"):
                    raise RuntimeError("stop the recording first")
                c = APP.gopro.set_video(body.get("values") or {})
                save_host_settings({"gopro": c})
                return self._json({"ok": True})
            if path == "/api/video_import":       # SD-card copies -> trial folders (dry run first)
                return self._json({"ok": True, **APP.video_import(str(body.get("folder", "")).strip().strip('"'),
                                                                bool(body.get("dry_run", True)))})
            if path == "/api/spine_cal":          # calibration from the main page or the Spine view
                cal, kept = APP.set_spine_cal(body if isinstance(body, dict) else {})
                return self._json({"ok": True, "cal": cal, "rev": APP.spine_cal_rev, "kept_axis": kept})
            if path == "/api/expinfo":
                if not str(body.get("subject", "")).strip():
                    return self._json({"ok": False, "error": "enter the subject first (Session page)"}, 400)
                p, saved = expinfo.save(APP.data_dir, body.get("date"), body["subject"], str(body.get("kind", "")),
                                        body.get("data"))
                APP.log("info", f"{body.get('kind')} saved: {os.path.relpath(p, APP.data_dir)}", "user")
                return self._json({"ok": True, "path": os.path.relpath(p, APP.data_dir).replace(os.sep, "/"), "data": saved})
            if path == "/api/jigcal":            # six-face jig calibration of the newest 'jigcal' recording
                import jig_calibration as jc
                if APP.state != "idle":
                    raise RuntimeError(f"wait until the recorder is idle ({APP.state})")
                rec = expinfo.latest_trial(APP.data_dir, body.get("date"), body.get("subject", ""), "jigcal")
                if not rec:
                    return self._json({"ok": False, "error": "no finished jig recording for this date / subject"}, 404)
                out = jc.analyze(rec, jc.local_gravity())
                jc.write(out, rec)
                APP.log("info" if out.get("ok") else "warn", f"jig calibration {os.path.basename(rec)}: " +
                        ("OK" if out.get("ok") else "; ".join(out.get("problems", [])) or "not complete"), "user")
                return self._json({"ok": True, "result": out, "rel": os.path.relpath(rec, APP.data_dir)})
            if path == "/api/emgcal/save":
                import emgnorm
                if not body.get("subject") or not body.get("channels"):
                    return self._json({"ok": False, "error": "subject and channels are required"}, 400)
                p, saved = emgnorm.save(APP.data_dir, body.get("date"), body["subject"], body)
                APP.log("info", f"EMG normalization saved: {os.path.relpath(p, APP.data_dir)}", "emg")
                return self._json({"ok": True, "path": os.path.relpath(p, APP.data_dir), "norm": saved})
            if path == "/api/open":
                # open a recording folder, or one file in it, with the Windows default program
                d = body.get("file") or body.get("dir") or APP.data_dir
                full = os.path.abspath(d)
                root = os.path.abspath(APP.data_dir)
                if not (full == root or full.startswith(root + os.sep)):
                    return self._json({"ok": False, "error": "only files in the data folder can be opened"}, 400)
                if body.get("file") and body.get("reveal") and os.path.isfile(full):
                    import subprocess
                    subprocess.Popen(["explorer", "/select,", full])
                elif os.path.exists(full):
                    os.startfile(full)
                else:
                    return self._json({"ok": False, "error": "not found"}, 404)
                return self._json({"ok": True})
            self._json({"ok": False, "error": "not found"}, 404)
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            pass
        except Exception as e:
            self._json({"ok": False, "error": str(e)}, 400)


class ExclusiveHTTPServer(ThreadingHTTPServer):
    """On Windows, SO_REUSEADDR (Python's default for HTTPServer) lets several processes bind the
    same port. Use an exclusive bind so a second server cannot start silently."""
    allow_reuse_address = False

    def server_bind(self):
        if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        super().server_bind()


def main():
    global APP
    for stream in (sys.stdout, sys.stderr):      # Korean Windows consoles are cp949
        try:
            stream.reconfigure(errors="replace")
        except Exception:
            pass
    ap = argparse.ArgumentParser(description="IMU DAQ acquisition server + browser GUI")
    ap.add_argument("--port", type=int, default=8765, help="web port (default 8765)")
    ap.add_argument("--data", default=DEFAULT_DATA, help="folder for recordings")
    ap.add_argument("--serial", default=None, help="serial port (default: auto-detect the Teensy or XIAO)")
    ap.add_argument("--no-browser", action="store_true")
    args = ap.parse_args()
    # Only one server may own the board: a second copy would fight over the COM port and reset
    # the XIAO mid-recording. If one is already running, just show its page and exit.
    url = f"http://127.0.0.1:{args.port}/"
    try:
        with urllib.request.urlopen(url + "api/state", timeout=1.5) as r:
            if r.status == 200:
                print(f"IMU DAQ is already running at {url} - opening it in the browser.")
                print("(Only one server can use the board. Close the other server window to restart it.)")
                if not args.no_browser:
                    webbrowser.open(url)
                sys.exit(0)
    except (urllib.error.URLError, OSError, ValueError):
        pass
    try:
        srv = ExclusiveHTTPServer(("127.0.0.1", args.port), Handler)
    except OSError as e:
        print(f"web port {args.port} is in use by another program ({e}); try --port {args.port + 1}")
        sys.exit(1)
    APP = App(os.path.abspath(args.data))
    APP.want_port = args.serial
    srv.daemon_threads = True
    url = f"http://127.0.0.1:{srv.server_address[1]}/"
    APP.log("info", f"IMU DAQ {APP_VERSION} at {url} - recordings in {APP.data_dir}")
    if not args.no_browser:
        threading.Timer(0.8, lambda: webbrowser.open(url)).start()
    try:
        srv.serve_forever(poll_interval=0.3)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            APP.shutdown()
        except Exception:
            traceback.print_exc()
        srv.server_close()
        print("closed")


if __name__ == "__main__":
    main()
