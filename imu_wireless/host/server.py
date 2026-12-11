"""IMU Wireless — server + browser GUI for the WiFi IMU logger (Teensy 4.1 + XIAO ESP32-S3 bridge, 6 IMUs).

    python server.py                 (opens http://127.0.0.1:8766 in the browser)
    python server.py --no-browser --port 8766 --data D:\\recordings
    python server.py --sim           (also starts the board simulator, sim_board.py, and connects to it)

The server owns the link and the recordings; the browser pages are views with buttons. Closing the browser does
not stop a recording; closing this window does (the PC files are closed, the board is told to stop).
"""
import argparse
import collections
import csv
import datetime
import glob
import json
import math
import os
import re
import socket
import sys
import threading
import time
import traceback
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import link as linkmod                    # noqa: E402
import mag_compare                        # noqa: E402
import linktest                           # noqa: E402
import hwdiag                             # noqa: E402
from gopro import GoProRig                # noqa: E402
from delsys import Trigno                  # noqa: E402
import mvc                                # noqa: E402
import participants                       # noqa: E402
import recorder                           # noqa: E402
import video_h264                         # noqa: E402

APP_VERSION = "1.0.0"
STATIC = os.path.join(HERE, "static")
DEFAULT_DATA = os.path.join(os.path.dirname(HERE), "data")
SETTINGS_FILE = os.path.join(HERE, "settings.json")
MIME = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8", ".css": "text/css; charset=utf-8",
        ".json": "application/json", ".ico": "image/x-icon", ".png": "image/png", ".svg": "image/svg+xml",
        ".woff2": "font/woff2"}
PAGES = {"/": "index.html", "/spine": "spine.html", "/review": "review.html"}


EMG_TAIL_S = 0.3                                     # EMG keeps recording this long after the IMUs stopped


def load_settings():
    return recorder.read_json(SETTINGS_FILE) or {}


def save_settings(update):
    cur = load_settings()
    cur.update(update)
    try:
        recorder.write_json(SETTINGS_FILE, cur)
    except OSError:
        pass


def same_q0(a, b, tol=1e-4):
    if not a or not b or set(a) != set(b):
        return False
    return all(max(abs(x - y) for x, y in zip(a[k], b[k])) < tol for k in a)


# IMU calibration recordings (step 3 a-c and the heading re-zero): IMU data only. They never START the Trigno base, so an
# EMG problem (sensors off, base busy: "Trigno SDK answered 'NO'") cannot warn during or block an IMU calibration
# (2026-12-04, user). EMG has its own calibration step (3d EMG offset, step 5 MVC / RVC).
IMU_CAL_TASKS = ("jigcal", "calstill", "calbend", "calrezero")
# magnetometer comparison: rate in Hz -> the board's "#V" digit and report interval (firmware 2.5)
MAG_RATES = {0: ("0", 0), 10: ("1", 100000), 50: ("5", 20000), 100: ("9", 10000)}
# data/imu_restart_log.csv columns. 2.7 added incident .. cal_phase; a file with other columns is kept as
# imu_restart_log_until_<time>.csv and a new one started (tools/restart_report.py reads both).
RESTART_COLS = ["time", "pc_time_s", "kind", "target", "cause", "heading_kept", "reset_by", "down_ms", "note",
                "recording", "i2c_err_a", "i2c_err_b", "link", "fw", "i2c_khz",
                "incident", "nomux", "noimu", "i2c_errs_down", "imu_reset_cause", "vmin_a_mv", "vmin_b_mv",
                "dip_min_mv", "dip_ms", "teensy_up_s", "radio_rssi", "cal_phase"]
RESTART_INCIDENT_S = 3.0     # rows closer than this to the one before belong to the same incident (lab choice)


class App:
    def __init__(self, data_dir):
        self.data_dir = data_dir
        os.makedirs(data_dir, exist_ok=True)
        self.lock = threading.RLock()
        self.link = linkmod.Link(self._on_frame, self._on_text, self._on_dump, self._on_bridge, self._on_link_state,
                                 self._on_extras, self._on_mag)
        # magnetometer comparison (firmware 2.5, "#V"): the board also streams each BNO085's rotation vector (fusion
        # WITH the magnetometer) and magnetic field; mag_us = their interval as the board reports it (None = firmware
        # too old to say, 0 = off). last_m = newest values per IMU for the GUI; last_q = newest game rotation vectors
        self.mag_us = None
        self.mag_evt = threading.Event()
        self.mag_sent = 0.0
        self.last_m = None
        self.last_q = {}
        self.extras_on = False                            # the board also streams accelerometer + gyroscope ('a')
        self.extras_evt = threading.Event()
        self.pending_x = None                             # 'X' packet of the frame that comes next
        self.last_x = None
        self.beacons = linkmod.Beacons()
        self.state = "disconnected"          # disconnected / connecting / idle / starting / recording / stopping
        self.link_note = ""
        self.frames = collections.deque(maxlen=1500)      # (seq, row) for the live view, ~12 s
        self.fseq = 0
        self.logbuf = collections.deque(maxlen=400)
        self.lseq = 0
        self.info, self.stat, self.bridge = {}, {}, {}
        # USB dongle (ESP-NOW): its own status ("@dongle ..."), the bridges it hears ("@seen ...", by address), and
        # whether its radio link to the bridge is up (None = not a dongle link)
        self.dongle, self.dongle_seen, self.radio_up = {}, {}, None
        self.radio_hist = collections.deque(maxlen=7)     # (t, stream packets received, lost) from the dongle, ~6 s
        self.linktest = linktest.LinkTest(self, os.path.join(data_dir, "link_tests"))
        # hardware diagnose over the Teensy's USB cable (hwdiag.py): guided bench check, saved in data/hw_diag
        self.hwdiag = hwdiag.HwDiag(self, os.path.join(data_dir, "hw_diag"))
        self.names = []
        self.recent_t = collections.deque(maxlen=240)
        self.last_frame_pc = 0.0
        self.t_off, self.t_last = 0, None                 # board micros() wraps every 71.6 min
        self.rec = None                                   # recorder.Recording
        self.rec_evt = threading.Event()
        self.rec_reply = None
        self.stop_pending = False                         # Stop pressed while the link was down
        self.last_summary = None
        self.dump = None
        self.sd_batch = None                          # fetch_sd_all: the running / last whole-session SD fetch
        self.link_drops = 0
        s = load_settings()
        self.settings = {"auto_fill": s.get("auto_fill", True), "last_kind": s.get("last_kind"),
                         "last_addr": s.get("last_addr"), "auto_connect": s.get("auto_connect", True),
                         "record_extras": s.get("record_extras", True), "auto_rezero": s.get("auto_rezero", True),
                         # heading check after an IMU restart: started with the bar's Start button (user, 2026-12-07:
                         # "make it a manual start"); True = it starts by itself as soon as an IMU is flagged
                         "rezero_auto_start": bool(s.get("rezero_auto_start", False)),
                         # Settings > IMU recording > Record IMU. Off: trials record EMG / video only; the board is
                         # not connected, checked, calibrated or recorded (2026-12-06, user: "occasions when IMU
                         # recording is unnecessary", the same kind of switch as Record EMG)
                         "record_imu": bool(s.get("record_imu", True)),
                         # Settings > IMU recording: the GUI plays a tone when a recording starts and when it is
                         # stopped (2026-12-06, user: "add beep sound for all recordings"); see _beep below
                         "beep": bool(s.get("beep", True)),
                         # IMUs the operator left out of this setup (Connection check): not shown as a fault, not in
                         # the live views, not recorded, not part of the calibration checks. Board names (T1, ...).
                         "excluded_imus": sorted({str(n) for n in (s.get("excluded_imus") or [])}),
                         # Settings > IMU recording > Magnetometer comparison: 0 = off, else the rate (10 / 50 / 100 Hz)
                         # at which the rotation vector (with magnetometer) and the magnetic field are streamed and
                         # recorded NEXT TO the game rotation vector (2026-12-07, user: "try recording orientation with
                         # the magnetometer"). The orientation used everywhere stays the game rotation vector.
                         "mag_hz": s.get("mag_hz", 0) if s.get("mag_hz", 0) in MAG_RATES else 0}
        # after an IMU restart, re-zero its heading by itself once the participant stands still in the still-hold
        # posture (live stream, _auto_rezero_loop); state for the GUI
        self.rezero_live = {"state": "off"}
        self.beep = {"n": 0, "kind": None, "t": None, "boot": round(time.time(), 3)}   # newest tone asked of the GUI
        self.beep_rec = None                              # [n, kind, Recording, played] of that tone
        self.imu_off_link = None                          # (kind, addr) of the link closed when Record IMU went off
        self.rezero_arm = None                 # PC time of the Start press: the still stand counts from there
        self.rezero_lock = threading.Lock()   # the live check (loop) and the "Re-zero heading now" button
        # GoPros on the USB cable (gopro.py, the IMU DAQ GUI's module): started before and stopped after every trial
        # (not six-face jig trials). Their settings live in settings.json "gopro" (Settings drawer).
        self.gopro = GoProRig(lambda level, text, src="gopro": self.log(level, text, src), s.get("gopro"))
        # H.264 copies of the videos for the Review player (video_h264.py). The player never gives the browser a HEVC
        # file (hardware HEVC decoding is the part of a browser's graphics process that fails first), so the copy is
        # made right after every download (settings.json "video_h264": false = only when a trial is opened in Review)
        # every download, so the copy is ready when the trial is opened.
        self.h264 = video_h264.Converter(lambda level, text, src="video": self.log(level, text, src))
        self.gopro.on_copied = self._video_copied
        # Delsys Trigno EMG through the Trigno SDK (delsys.py): started after the GoPros and before the IMUs, stopped
        # after the IMUs. Settings in settings.json "delsys" (Settings drawer).
        self.emg = Trigno(lambda level, text, src="emg": self.log(level, text, src), s.get("delsys"))
        # Step 5 MVC / RVC: EMG-only cued contractions for normalization (mvc.py); settings.json "mvc"
        self.mvc = mvc.MvcRunner(self.emg, self.data_dir, lambda level, text, src="mvc": self.log(level, text, src),
                                 s.get("mvc"), save=lambda c: save_settings({"mvc": c}), busy=self._mvc_busy)
        self.board_hist = collections.deque(maxlen=3000)  # (PC time, frame, board t_us) of the frames that arrived, ~30 s
        # Spine calibration per participant: data/<date>/<subject>/spine_cal.json. The GUI tells the server whose
        # calibration is active (its date / subject); new recordings get a copy of it.
        self.cal_who = s.get("cal_who") or {}
        self.spine_cal, self.spine_cal_rev = self._read_cal(self.cal_who), 1
        # When each IMU last started (its game rotation vector heading is set then): a calibration or jig
        # alignment made before that no longer fits. Kept across server restarts in data/imu_starts.json.
        self.imu_started = recorder.read_json(os.path.join(data_dir, "imu_starts.json")) or {}
        self.board_boot = None
        # connection check evidence
        self.pod_diag = {}                                # name -> {state, bus, ch, addr, t} from the firmware's @pod lines
        self.scan_t = None
        self.ping_t = self.pong_t = None                  # 'p' sent / '@pong' back: the XIAO -> Teensy wire
        self.ping_unanswered = 0
        self.resets = collections.deque(maxlen=20)        # the firmware's @reset lines (newest last)
        # Restart log: every time an IMU was lost / came back / was reset, the Teensy started or a bus had to be
        # freed, with the cause the firmware gives (2.4). Shown in the connection check and appended to
        # data/imu_restart_log.csv, so a session's restarts can be counted afterwards.
        self.restart_log = collections.deque(maxlen=200)
        self.restart_since = time.time()
        # fault logging (2.7): rows within RESTART_INCIDENT_S of each other share an incident id (the pc time of its
        # first row); the last seconds of the board's mux supply minimum ("@stat .. vmin=A:mV,B:-")
        self._incident, self._incident_t = "", 0.0
        self._vmin_hist = collections.deque(maxlen=8)
        self.pod_pending = {}                             # name -> {t, why}: lost, the firmware looks for it without a reset
        # firmware 2.6: IMUs taken over still running after a Teensy restart (name -> time), and what that restart's
        # marking did to each IMU's start time (name -> (before, after)), so it can be undone for such an IMU
        self.boot_kept, self._boot_undo, self._boot_undo_evt = {}, {}, False
        self._last_up, self._boot_banners = 0.0, 0        # the Teensy's up-time in its last @stat; start-up banners since
        self.counters = collections.deque(maxlen=12)      # (t, i2c A, i2c B, bridge bad, teensy link_bad) every second
        threading.Thread(target=self._pinger, daemon=True, name="ping").start()
        if self.AUTO_REZERO_THREAD:
            threading.Thread(target=self._auto_rezero_loop, daemon=True, name="rezero").start()

    def _pinger(self):
        while True:
            time.sleep(2.0)
            if self.link.connected and not self.dump and not self.linktest.running:
                with self.lock:
                    if self.ping_t and (not self.pong_t or self.pong_t < self.ping_t):
                        self.ping_unanswered += 1
                    self.ping_t = time.time()
                self.link.send("p")

    def _counter_rates(self):
        """Increase of each error counter over the last ~4 s (None while not enough samples)."""
        c = list(self.counters)
        if len(c) < 2:
            return {}
        a = next((x for x in c if c[-1][0] - x[0] <= 4.5), c[0])
        b = c[-1]
        d = lambda i: (b[i] - a[i]) if b[i] is not None and a[i] is not None and b[i] >= a[i] else None
        out = {"i2c_A": d(1), "i2c_B": d(2), "bridge_bad": d(3), "link_bad": d(4), "span_s": round(b[0] - a[0], 1)}
        h = list(self.radio_hist)                        # dongle: share of stream (frame) packets lost on the radio
        if len(h) >= 2 and h[-1][1] >= h[0][1] and h[-1][2] >= h[0][2]:
            got, lost = h[-1][1] - h[0][1], h[-1][2] - h[0][2]
            out["radio_loss_pct"] = round(100.0 * lost / (got + lost), 2) if got + lost > 0 else None
        return out

    # ---------------- log ----------------
    def log(self, level, text, src="app"):
        with self.lock:
            self.lseq += 1
            self.logbuf.append((self.lseq, {"t": time.time(), "level": level, "text": text, "src": src}))
        if level in ("warn", "error"):
            print(f"[{level}] {text}", flush=True)

    # ---------------- link ----------------
    @property
    def imu_on(self):
        """Settings > IMU recording > Record IMU (default on)."""
        return bool(self.settings.get("record_imu", True))

    def set_record_imu(self, on):
        """Record IMU on / off. Off closes the link to the board (nothing of it is used, so nothing can warn about it);
        on opens it again: the link that was open when it went off, else the last board (as at server start)."""
        on = bool(on)
        if on == self.imu_on:
            return
        if self.state in ("recording", "starting", "stopping") or (self.rec is not None and not self.rec.closed):
            raise RuntimeError("stop the recording first")
        if self.dump or (self.sd_batch and self.sd_batch["running"]):
            raise RuntimeError("an SD download is running; wait for it to finish" +
                               (" or cancel it in Data review" if self.sd_batch and self.sd_batch["running"] else ""))
        if self.linktest.running:
            raise RuntimeError("a link test is running: wait for it to finish")
        if not on:
            self.imu_off_link = tuple(self.link.want) if self.link.want else None
            self.link.close()
            with self.lock:
                self.settings["record_imu"] = False
                self.state, self.link_note = "disconnected", ""
                self.frames.clear()
                self.recent_t.clear()
                self.board_hist.clear()
                self.pending_x = self.last_x = None
                self.stop_pending = False
            save_settings({"record_imu": False})
            self.log("info", "IMU recording off: trials record EMG / video only; the board is not connected", "user")
            return
        self.settings["record_imu"] = True
        save_settings({"record_imu": True})
        self.log("info", "IMU recording on", "user")
        try:
            if self.imu_off_link:
                kind, addr = self.imu_off_link
                self.imu_off_link = None
                self.connect(kind, addr, remember=False)
            else:
                self.auto_connect()
        except (RuntimeError, ValueError, OSError) as e:
            self.log("warn", f"IMU recording on, but the board was not connected: {e} (step 1)")

    def auto_connect(self):
        """Reconnect to the last board (setting "Reconnect to the last board when the server starts")."""
        st = self.settings
        if not (st.get("auto_connect") and st.get("last_addr")) or not self.imu_on:
            return
        last = st["last_addr"]
        if st.get("last_kind") == "wifi":
            if not last.startswith("127.0.0.1"):
                self.connect("wifi", last)
        elif st.get("last_kind") == "dongle":
            # dongle: the last COM port; if it is gone (Windows gave it another number), the first Espressif USB port
            ports = linkmod.list_ports()
            esps = [p["port"] for p in ports if p.get("esp")]
            port = last if any(p["port"] == last for p in ports) else (esps[0] if esps else last)
            self.connect("dongle", port, remember=(port != last))
        elif st.get("last_kind") == "usb":
            # USB: reconnect too. Prefer the last COM port; if it is gone (Windows renumbers a Teensy moved to another
            # USB socket), take the first Teensy found. If none is plugged in yet, the link keeps retrying the last port.
            ports = linkmod.list_ports()
            teensies = [p["port"] for p in ports if p["teensy"]]
            port = last if any(p["port"] == last for p in ports) else (teensies[0] if teensies else last)
            self.connect("usb", port, remember=(port != last))

    def connect(self, kind, addr, remember=True):
        addr = (addr or "").strip()
        if not addr:
            raise ValueError("no address / port given")
        if not self.imu_on:
            raise RuntimeError("IMU recording is off: turn on Record IMU first (Settings, IMU recording)")
        if self.rec and not self.rec.closed:
            raise RuntimeError("stop the recording first")
        with self.lock:
            self.state = "connecting"
            self.info, self.stat, self.bridge = {}, {}, {}
            self.dongle, self.dongle_seen, self.radio_up = {}, {}, None
            self.pod_diag, self.scan_t, self.ping_t, self.pong_t, self.ping_unanswered = {}, None, None, None, 0
            self.counters.clear()
            self.link_note = f"connecting to {kind} {addr}"
        if remember and "127.0.0.1" not in addr:                # never remember the simulator
            self.settings.update(last_kind=kind, last_addr=addr)
            save_settings({"last_kind": kind, "last_addr": addr})
        self.log("info", f"connecting: {kind} {addr}")
        self.link.connect(kind, addr)

    def disconnect(self):
        if self.rec and not self.rec.closed:
            raise RuntimeError("stop the recording first")
        self.link.close()
        with self.lock:
            self.state = "disconnected"
            self.link_note = ""

    def _on_link_state(self, what, note):
        with self.lock:
            self.link_note = note
            recording = self.rec is not None and not self.rec.closed
            if what == "connected":
                self.state = "recording" if recording else "idle"
                self.log("ok", f"link up: {note}")
                if self.stop_pending:
                    self.log("info", "link back: telling the board to stop the recording")
                    self.link.send("E")
                    self.stop_pending = False
            elif what in ("lost", "failed"):
                if what == "lost":
                    self.link_drops += 1
                    self.log("warn", f"link lost ({note}); retrying" + (" - the board keeps recording to SD" if recording else ""))
                    if recording:
                        self.rec.event("link", f"lost: {note}")
                if not recording:
                    self.state = "connecting"
            elif what == "disconnected":
                if not recording:
                    self.state = "disconnected"

    # ---------------- sensors left out of the setup ----------------
    @property
    def excluded(self):
        return set(self.settings.get("excluded_imus") or [])

    @property
    def used(self):
        """Names of the IMUs in use, in board order (self.names without the excluded ones)."""
        ex = self.excluded
        return [n for n in self.names if n not in ex]

    def _keep(self, n):
        """Indices (board order) of the IMUs in use among the first n, or None when all n are."""
        ex = self.excluded
        keep = [k for k in range(n) if k >= len(self.names) or self.names[k] not in ex]
        return None if len(keep) == n else keep

    def _bus_unused(self, bus):
        """True when every IMU on that mux / bus ('A' / 'B') is excluded (and the board named at least one there)."""
        on = [p.split(":")[0] for p in (self.info.get("pods") or "").split(",")
              if len(p.split(":")) > 1 and p.split(":")[1][:1].upper() == str(bus).upper()]
        return bool(on) and all(n in self.excluded for n in on)

    def set_excluded(self, body):
        """Connection check: leave an IMU out of the setup, or take it in again. {"kind": "imu", "name": "T7",
        "exclude": true}. Saved in settings.json "excluded_imus"."""
        if self.state in ("recording", "starting", "stopping") or (self.rec is not None and not self.rec.closed):
            raise RuntimeError("stop the recording first")
        if self.mvc.active:
            raise RuntimeError("an MVC / RVC trial is running (step 5): wait for it to finish")
        on = bool(body.get("exclude"))
        if body.get("kind", "imu") != "imu":             # Delsys EMG sensors: Settings > Delsys EMG (delsys.py)
            raise ValueError("only IMUs are excluded here")
        name = str(body.get("name") or "")
        known = self.names or ["T1", "T7", "T12", "L3", "L5", "S2"]
        if name not in known and not (not on and name in self.excluded):
            raise ValueError(f"no IMU named '{name}'")
        with self.lock:
            cur = self.excluded
            cur = (cur | {name}) if on else (cur - {name})
            self.settings["excluded_imus"] = sorted(cur, key=lambda n: known.index(n) if n in known else 99)
            self.frames.clear()                          # live rows change width: start the live view again
            self.pending_x = self.last_x = None
            self.last_m, self.last_q = None, {}
        save_settings({"excluded_imus": self.settings["excluded_imus"]})
        self.log("info", f"{name}: " + ("excluded from this setup (not checked, shown or recorded)" if on else "in use again"))
        return {"ok": True, "excluded_imus": self.settings["excluded_imus"]}

    @staticmethod
    def _pick(d, keys, keep):
        return dict(d, **{k: [d[k][i] for i in keep if i < len(d[k])] for k in keys if k in d})

    def _on_extras(self, x):
        with self.lock:
            keep = self._keep(len(x["acc"]))
            if keep is not None:
                x = self._pick(x, ("acc", "gyr", "acc_new", "gyr_new"), keep)
            self.pending_x = x
            self.last_x = dict(x, t=time.time())

    def _on_mag(self, m):
        pc = time.time()
        with self.lock:
            keep = self._keep(len(m["qm"]))
            if keep is not None:
                m = self._pick(m, ("qm", "rv_err", "mag", "rv_acc", "mag_acc", "rv_new", "mag_new"), keep)
            names = self.used
            live = {}
            for k, n in enumerate(names[:len(m["qm"])]):
                q = self.last_q.get(n)
                d = mag_compare.heading_diff(m["qm"][k], q) if q else (None, None)
                b = m["mag"][k]
                live[n] = {"rv_acc": m["rv_acc"][k], "mag_acc": m["mag_acc"][k],
                           "rv_err_deg": round(math.degrees(m["rv_err"][k]), 1),
                           "field_uT": round(math.sqrt(sum(v * v for v in b)), 1),
                           "delta_deg": None if d[0] is None else round(d[0], 1)}
            self.last_m = {"t": pc, "imus": live}
            r = self.rec
            if r is not None and not r.closed and r.started and r.imu and self._rec_takes_mag(r, m["frame"], pc):
                r.mag_row(m, pc)

    def _rec_takes_mag(self, r, num, pc):
        """As _rec_takes, for an 'M' packet: it can come before the first frame of the recording (it is sent just before
        its frame) and, over the dongle, after later frames."""
        end = getattr(r, "end_frame", None)
        if end is not None and num > end:
            return False
        sent = getattr(r, "s_sent", None)
        frame_s = int(self.info.get("frame_us") or 10000) / 1e6
        return not (sent is not None and num * frame_s > (pc - sent) + 0.5)

    def apply_mag(self, wait=0.0):
        """Make the board's magnetometer comparison match the setting (not while recording). Returns True when it does."""
        hz = self.settings.get("mag_hz", 0)
        digit, us = MAG_RATES.get(hz, MAG_RATES[0])
        with self.lock:
            if self.mag_us is None:                      # firmware older than 2.5 (or no board yet)
                return hz == 0
            if self.mag_us == us:
                return True
            if (self.rec is not None and not self.rec.closed) or not self.link.connected:
                return False
            self.mag_evt.clear()
            self.mag_sent = time.time()
        self.link.send("#V" + digit)
        return bool(wait) and self.mag_evt.wait(wait) and self.mag_us == us

    def set_mag_hz(self, hz):
        hz = int(hz or 0)
        if hz not in MAG_RATES:
            raise ValueError("mag_hz must be 0, 10, 50 or 100")
        if self.rec is not None and not self.rec.closed:
            raise RuntimeError("stop the recording first")
        self.settings["mag_hz"] = hz
        save_settings({"mag_hz": hz})
        ok = self.apply_mag(wait=2.5) if self.link.connected else True
        if self.link.connected and self.mag_us is None and hz:
            self.log("warn", "magnetometer comparison: the board's firmware is older than 2.5 and cannot stream the "
                             "rotation vector; flash teensy_imu_wifi 2.5", "board")
        elif not ok:
            self.log("warn", "the board did not switch the magnetometer comparison", "board")
        return ok

    def set_extras(self, on, wait=2.5):
        """Switch the board's accelerometer + gyroscope streaming on / off and wait for its answer."""
        if self.extras_on == on:
            return True
        self.extras_evt.clear()
        self.link.send("a" if on else "A")
        return self.extras_evt.wait(wait) and self.extras_on == on

    def _on_bridge(self, text):
        head, kv = linkmod.parse_kv(text)
        if head == "seen":                               # dongle: a bridge it hears
            with self.lock:
                self.dongle_seen[kv.get("mac", "?")] = dict(kv, t=time.time())
            return
        if head == "dongle":
            if "restarting" in (kv.get("_") or []):
                self.log("warn", "USB dongle restarting: the link comes back in a few seconds", "dongle")
                return
            up = kv.get("link") == "1"
            with self.lock:
                was, self.radio_up = self.radio_up, up
                self.dongle = dict(kv, t=time.time())
                if str(kv.get("rx_s", "")).isdigit() and str(kv.get("lost", "")).isdigit():
                    self.radio_hist.append((time.time(), int(kv["rx_s"]), int(kv["lost"])))
                recording = self.rec is not None and not self.rec.closed
            if up and not was:                           # radio link (back) up: ask the board who it is, as on connect
                self.log("ok", f"dongle: radio link to {kv.get('peer')} up (channel {kv.get('ch')}, {kv.get('rssi')} dBm)", "dongle")
                self.link.send("i")
                self.link.send("h")
                with self.lock:
                    self._restart_event("radio", "link", note="back")
                if recording:
                    self.rec.event("link", "radio link back")
                if self.stop_pending:
                    self.log("info", "radio link back: telling the board to stop the recording")
                    self.link.send("E")
                    self.stop_pending = False
            elif was and not up:
                with self.lock:
                    self.link_drops += 1
                    # the body module stopped sending: in the restart log too, so a Teensy power loss has its time
                    self._restart_event("radio", "link", note="lost")
                self.log("warn", "dongle: radio link to the body module lost; it reconnects by itself"
                         + (" - the board keeps recording to SD" if recording else ""), "dongle")
                if recording:
                    self.rec.event("link", "radio link lost")
            self.linktest.on_status()
            return
        with self.lock:
            self.bridge = dict(kv, t=time.time())
            self._push_counters()
        self.linktest.on_status()

    def board_reachable(self):
        """Commands can reach the board now: the link is up, and with the dongle its radio link too."""
        return self.link.connected and not (self.link.kind == "dongle" and not self.radio_up)

    def dongle_cmd(self, b):
        """POST /api/dongle {pair: "any" | "<12 hex digits>"} | {rate: 0..6} | {restart: true}."""
        if self.link.kind != "dongle" or not self.link.connected:
            raise RuntimeError("no USB dongle connected")
        if self.rec and not self.rec.closed:
            raise RuntimeError("stop the recording first")
        if b.get("restart"):
            cmd = "restart"
        elif "pair" in b:
            pair = str(b.get("pair") or "").strip()
            if pair != "any" and not re.fullmatch(r"[0-9A-Fa-f]{12}", pair):
                raise ValueError("pair must be 'any' or a bridge address (12 hex digits)")
            cmd = "pair any" if pair == "any" else f"pair {pair.upper()}"
        elif "rate" in b:
            rate = int(b.get("rate"))
            if not 0 <= rate <= 6:
                raise ValueError("rate must be 0..6")
            cmd = f"rate {rate}"
        else:
            raise ValueError("nothing to do")
        self.log("info", f"dongle: {cmd}", "dongle")
        return {"ok": self.link.send_dongle(cmd), "sent": cmd}

    def _push_counters(self):
        num = lambda v: int(v) if v not in (None, "") and str(v).lstrip("-").isdigit() else None
        i2c = (self.stat.get("i2c_err") or ",").split(",")
        row = (time.time(), num(i2c[0]) if len(i2c) > 1 else None, num(i2c[1]) if len(i2c) > 1 else None,
               num(self.bridge.get("bad")), num(self.stat.get("link_bad")))
        if self.counters and row[0] - self.counters[-1][0] < 0.5:
            self.counters[-1] = row
        else:
            self.counters.append(row)

    def _on_text(self, text):
        self.hwdiag.on_text(text)                             # hardware diagnose: reads the same lines while it runs
        if text.startswith("@"):
            head, kv = linkmod.parse_kv(text)
            with self.lock:
                if head == "extras":
                    self.extras_on = (kv.get("_") or [""])[0] == "on"
                    if self.info:                            # the @info that follows may come after a start's metadata
                        self.info["extras"] = "1" if self.extras_on else "0"
                    self.extras_evt.set()
                    self.log("info", f"accelerometer + gyroscope streaming {'on' if self.extras_on else 'off'}", "board")
                    return
                if head == "mag":                            # answer to "#V": rotation vector + field interval
                    us = str(kv.get("us", ""))
                    self.mag_us = int(us) if us.isdigit() else None
                    if not self.mag_us:
                        self.last_m = None
                    self.mag_evt.set()
                    self.log("info", "magnetometer comparison " + (f"on: rotation vector + magnetic field at "
                             f"{1e6 / self.mag_us:.0f} Hz next to the game rotation vector" if self.mag_us else "off"), "board")
                    return
                if head == "info":
                    self.info = kv
                    self.extras_on = kv.get("extras") == "1"
                    us = str(kv.get("mag_us", ""))
                    self.mag_us = int(us) if us.isdigit() else None
                    want = MAG_RATES.get(self.settings.get("mag_hz", 0), MAG_RATES[0])[1]
                    if self.mag_us is not None and self.mag_us != want and time.time() - self.mag_sent > 3:
                        # a board that (re)started has it off: switch it to the setting again (off the reader thread)
                        threading.Thread(target=self.apply_mag, daemon=True).start()
                    names = [p.split(":")[0] for p in kv.get("pods", "").split(",") if p]
                    if names and names != self.names:
                        self.names = names
                        self.log("info", f"board: {kv.get('fw')} {kv.get('ver')}, IMUs {' '.join(names)}", "board")
                    return
                if head == "pod":
                    name = (kv.get("_") or [""])[0]
                    if name:
                        self.pod_diag[name] = {"state": kv.get("state"), "bus": kv.get("bus"), "ch": kv.get("ch"),
                                               "addr": kv.get("addr"), "t": time.time()}
                        self.scan_t = time.time()
                        self._on_pod(name, kv)
                    return
                if head == "reset":
                    self._on_reset(kv)
                    return
                if head == "imuid":                          # firmware 2.7: an IMU's own reset cause
                    self._on_imuid((kv.get("_") or [""])[0], kv)
                    return
                if head == "vdip":                           # firmware 2.7: a dip of a mux's supply (optional wire)
                    self._on_vdip(kv)
                    return
                if head == "bridge" and "restarting" in (kv.get("_") or []):
                    self.log("warn", "WiFi bridge restarting: the link comes back in a few seconds", "bridge")
                    return
                if head == "pong":
                    self.pong_t = time.time()
                    self.ping_unanswered = 0
                    self.linktest.on_pong(self.pong_t)
                    return
                if head == "stat":
                    self.stat = dict(kv, t=time.time())
                    if "vmin" in kv:                              # firmware 2.7: lowest mux supply in this second, mV
                        v = dict(p.split(":", 1) for p in str(kv["vmin"]).split(",") if ":" in p)
                        self._vmin_hist.append((time.time(), tuple(int(v[b]) if str(v.get(b, "")).isdigit() else None
                                                                   for b in ("A", "B"))))
                    self._push_counters()
                    # magnetometer comparison not as set (the board restarted, or the first try was too early): again
                    if (self.mag_us is not None and time.time() - self.mag_sent > 3
                            and self.mag_us != MAG_RATES.get(self.settings.get("mag_hz", 0), MAG_RATES[0])[1]
                            and not (self.rec is not None and not self.rec.closed)):
                        self.mag_sent = time.time()
                        threading.Thread(target=self.apply_mag, daemon=True).start()
                    try:                                          # board (re)booted: every IMU started then
                        up = float(kv.get("up_s"))
                        boot = time.time() - up
                        first = self.board_boot is None
                        # started again: its up-time went back, its start-up banner came, or (link was down) the
                        # start time it implies moved
                        again = not first and (self._boot_banners > 0 or up < self._last_up or abs(boot - self.board_boot) > 5)
                        self._last_up = up
                        if first or again:
                            self.board_boot = boot
                            kept_boot = self._boot_mark(boot) if again else (self._mark_started(self.names, boot) or set())
                            self.pod_pending.clear()
                        if again:                                 # while this GUI was watching
                            n, self._boot_banners = self._boot_banners, 0
                            cause = self._srsr_text() or "cause not reported (firmware older than 2.4)"
                            if n > 1:
                                cause += f"; started {n} times in a row"
                            self._restart_event("teensy_boot", "Teensy", note=cause)
                            new = [x for x in self.names if x not in kept_boot]
                            self.log("warn", "the Teensy started again: " + ("every IMU has a new heading" if not kept_boot else
                                     f"{', '.join(sorted(kept_boot, key=self.names.index))} ran on and kept the heading"
                                     + (f"; new heading: {', '.join(new)}" if new else "")) + f". Cause: {cause}", "board")
                        self._boot_banners = 0
                    except (TypeError, ValueError):
                        pass
                    if kv.get("rec") == "1" and (self.rec is None or self.rec.closed) and self.state == "idle":
                        if not getattr(self, "_stray_noted", False):
                            self._stray_noted = True
                            self.log("warn", "the board is recording without this GUI (left from before): "
                                     "press Stop board in Record, or Start a new recording", "board")
                    elif kv.get("rec") == "0":
                        self._stray_noted = False
                    return
                if head == "rec":
                    sub = (kv.get("_") or [""])[0]
                    self.log("info", text, "board")
                    if sub in ("start", "already", "stop", "idle"):
                        self.rec_reply = (sub, kv)
                        self.rec_evt.set()
                        if sub in ("start", "already") and self.rec and not self.rec.closed and not self.rec.started:
                            self.rec.begin(kv.get("file"))
                            self.state = "recording"
                        elif sub == "stop" and self.rec and not self.rec.closed:
                            # Frames after the board's last one are not part of the recording. The board says how
                            # many it made: over the dongle the answer can overtake the last frames (frames and text
                            # travel separately on the radio), so those are still taken when they arrive.
                            n = str(kv.get("frames", ""))
                            if n.isdigit() and int(n) > 0:
                                self.rec.end_frame = int(n) - 1
                            else:
                                self.rec.started = False
                    return
                if head == "dump":
                    self._dump_text(kv)
                    return
        if text.startswith("# Teensy 4.1 IMU logger"):     # printed once in setup(): the Teensy just started
            with self.lock:
                if self.board_boot is not None:
                    self._boot_banners += 1
                self.boot_kept = {}                        # a new start: what earlier ones kept or marked is history
                if self._boot_undo_evt:                    # (unless this is the start a "#T" just announced)
                    self._boot_undo_evt = False
                else:
                    self._boot_undo = {}
        level = "warn" if any(w in text.lower() for w in ("no answer", "cannot", "missing", "did not", "no bno", "no card")) else "info"
        if level == "warn" and any(re.search(rf"\b{re.escape(n)}\b", text) for n in self.excluded):
            level = "info"                                # the scan's line about an excluded IMU
        self.log(level, text, "board")

    LOST_WHY = {"i2c": "I2C errors (wiring / contact)", "silent": "it answered but stopped reporting",
                "selfreset": "the IMU chip restarted by itself (a dip of its 3.3 V does that)"}
    RESET_BY = {"self": "the IMU chip restarted by itself", "host": "the board had to reset it",
                "unknown": "it had to be set up again, so it may have restarted", "none": "not reset"}

    def _on_pod(self, name, kv):
        """One '@pod NAME ... state=..' line (lock held). The game rotation vector's heading is set when the BNO085
        starts, so what matters is whether the IMU was reset. Firmware 2.4 says so: 'state=lost why=i2c|silent|selfreset',
        then 'state=ok kept=1|0 reset=none|self|host|unknown down_ms=N'. kept=1 = it was never reset (same heading):
        not a restart. Older firmware resets on every loss: any state but ok is a restart."""
        st, now, used = kv.get("state"), time.time(), name not in self.excluded
        where = f"mux {kv.get('bus')} ch{kv.get('ch')}"
        if st == "ok":
            pend = self.pod_pending.pop(name, None)
            if "kept" not in kv:                             # first start, or after a state that already counted
                if pend:
                    self._mark_started([name], now)
                return
            why, down = (pend or {}).get("why") or "", kv.get("down_ms") or "?"
            where_n = {k: kv.get(k, "") for k in ("nomux", "noimu", "errs")}   # firmware 2.7: where the fault was
            if kv.get("kept") == "1" and kv.get("boot") == "1":   # firmware 2.6: the Teensy restarted, this IMU ran on
                self.boot_kept[name] = now                       # and was taken over without a reset: same heading
                u = self._boot_undo.pop(name, None)
                if u and self.imu_started.get(name) == u[1] and u[0] != u[1]:   # the Teensy's start was already counted
                    if u[0] is None:                                            # as this IMU's restart: undo that
                        self.imu_started.pop(name, None)
                    else:
                        self.imu_started[name] = u[0]
                    try:
                        recorder.write_json(os.path.join(self.data_dir, "imu_starts.json"), self.imu_started)
                    except OSError:
                        pass
                self._restart_event("imu_back", name, "boot", kept=True, reset_by="none", down_ms=down, **where_n)
                if used:
                    self.log("info", f"{name}: still running after the Teensy restart - taken over without a reset, heading kept", "board")
                return
            if kv.get("kept") == "1":
                self._restart_event("imu_back", name, why, kept=True, reset_by="none", down_ms=down, **where_n)
                if used:
                    self.log("info", f"{name}: back after {down} ms without a reset - heading kept ({self.LOST_WHY.get(why, why or 'lost')})"
                             + self._where_text(where_n), "board")
                return
            by = kv.get("reset") or "unknown"
            self._mark_started([name], now)
            self._restart_event("imu_restart", name, why, kept=False, reset_by=by, down_ms=down, **where_n)
            if used:
                self.log("warn", f"{name}: restarted after {down} ms ({self.RESET_BY.get(by, by)}) - new heading"
                         + self._where_text(where_n), "board")
            return
        why = kv.get("why")
        if st == "lost" and why:                             # firmware 2.4
            self._restart_event("imu_lost", name, why)
            if why == "selfreset" or self.info.get("resume") != "1":
                self._mark_started([name], now)              # the chip restarted: its heading is new from now
                self.pod_pending.pop(name, None)
            else:
                self.pod_pending[name] = {"t": now, "why": why}   # not reset yet: wait for 'state=ok kept=..'
            if used:
                self.log("warn", f"{name}: lost ({where}): {self.LOST_WHY.get(why, why)}", "board")
            return
        if name not in self.pod_pending:                     # starting / reset / nomux / noimu / nostart (/ lost, old firmware)
            self._mark_started([name], now)
            if st == "lost":
                self._restart_event("imu_lost", name, "")
        if used:                                             # an excluded IMU may be unplugged: not a fault
            self.log("warn", f"{name}: {st} ({where})", "board")

    @staticmethod
    def _where_text(w):
        """' - mux did not answer 3x, IMU did not answer 0x' from a firmware 2.7 come-back line ('' before 2.7)."""
        if not str(w.get("nomux", "")).isdigit():
            return ""
        return f" - looks: mux did not answer {w['nomux']}x, IMU did not answer {w['noimu']}x, I2C errors {w.get('errs') or 0}"

    # SH-2 Product ID Response byte 1 (SH-2 Reference Manual 1000-3625 v1.2, 6.3.2)
    IMU_CAUSE = {0: "not applicable", 1: "power-on reset (its 3.3 V dropped out and came back)",
                 2: "internal reset (the reset command)", 3: "watchdog", 4: "external reset (RST pin)", 5: "other"}
    IMU_CAUSE_SHORT = {0: "na", 1: "power_on", 2: "internal", 3: "watchdog", 4: "rst_pin", 5: "other"}

    def _on_imuid(self, name, kv):
        """'@imuid T1 cause=N sw=a.b.c' (firmware 2.7, lock held): the BNO085's own reset cause after a start."""
        try:
            c = int(kv.get("cause"))
        except (TypeError, ValueError):
            return
        if c == 255:
            return
        for e in reversed(self.restart_log):             # also on its newest restart row (in memory: the card)
            if e["target"] == name and e["kind"] == "imu_restart" and time.time() - e["t"] < 10:
                e["imu_cause"] = c
                break
        self._restart_event("imu_cause", name, self.IMU_CAUSE_SHORT.get(c, str(c)), imu_cause=c,
                            note=f"{self.IMU_CAUSE.get(c, 'unknown')}; BNO085 software {kv.get('sw', '?')}")
        if c == 1 and name not in self.excluded:
            self.log("warn", f"{name}: the IMU says it restarted from a power-on reset: its supply dropped out "
                             "(power wire / GND / connector of its bus)", "board")

    def _on_vdip(self, kv):
        """'@vdip bus=A min_mv=N ms=N n=N' (firmware 2.7 with the optional supply wire, lock held)."""
        bus = kv.get("bus", "?")
        self._restart_event("vdip", bus, "supply", dip_min_mv=kv.get("min_mv", ""), dip_ms=kv.get("ms", ""),
                            note=f"mux {bus} supply fell to {kv.get('min_mv')} mV for {kv.get('ms')} ms (relative to the Teensy's 3.3 V)")
        self.log("warn", f"mux {bus} supply dipped to {kv.get('min_mv')} mV for {kv.get('ms')} ms", "board")

    def _cal_phase(self):
        """Where the calibration of the active participant stands (lock held): 'jig->still' = jig alignment saved, no
        still hold since (the pods are being moved from the jig to the body), 'calibrated', 'no_jig', or ''."""
        if self.rec is not None and not self.rec.closed:
            return "recording"
        if not self.cal_who or not self.cal_who.get("subject"):
            return ""
        try:
            d = recorder.subject_dir(self.data_dir, self.cal_who.get("date"), self.cal_who.get("subject"))
            jig = (recorder.read_json(os.path.join(d, "jig_alignment.json")) or {}).get("when") or ""
        except Exception:
            return ""
        still = (self.spine_cal or {}).get("when") or ""
        if not jig:
            return "no_jig"

        def ts(x):
            try:
                return datetime.datetime.fromisoformat(str(x).replace("Z", "+00:00")).timestamp()
            except ValueError:
                return 0.0
        return "calibrated" if still and ts(still) >= ts(jig) else "jig->still"

    def _vmin_recent(self, k, secs=3.0):
        """Lowest mux supply (mV) the board reported for bus k (0 A, 1 B) in the last secs; '' = no wire / old firmware."""
        now, vals = time.time(), []
        for t, v in self._vmin_hist:
            if now - t <= secs + 1.1 and v[k] is not None:
                vals.append(v[k])
        return min(vals) if vals else ""

    def _boot_mark(self, t, announced=False):
        """The Teensy (re)started at t (lock held): its IMUs started then too, except those firmware 2.6 took over still
        running ('@pod .. kept=1 .. boot=1', which can come before or after this). announced: by its own "#T" line,
        before the start. Returns the names taken over so far."""
        now = time.time()
        if announced:
            self._boot_undo, self._boot_undo_evt, self.boot_kept = {}, True, {}
        kept = {n for n, tk in self.boot_kept.items() if now - tk < 20}
        for n in self.names:
            if n in kept:
                continue
            cur, u = self.imu_started.get(n), self._boot_undo.get(n)
            before = u[0] if u and cur == u[1] else cur      # marked twice for one start ("#T", then its first @stat)
            self._mark_started([n], t)
            self._boot_undo[n] = (before, self.imu_started.get(n))
        return kept

    SRSR_BITS = {0: "power-up (the supply came up, the reset pin, or a firmware upload)", 1: "CPU lockup / software reset request",
                 4: "watchdog", 7: "watchdog: the firmware's loop had stopped", 8: "temperature sensor"}

    def _srsr_text(self):
        """Why the Teensy last started, from @info srsr (i.MX RT1060 SRC_SRSR, read at start-up; firmware 2.4)."""
        try:
            v = int(self.info.get("srsr"), 16)
        except (TypeError, ValueError):
            return ""
        bits = [t for b, t in self.SRSR_BITS.items() if v >> b & 1]
        return (", ".join(bits) if bits else "cause not decoded") + f" [SRC_SRSR 0x{v:X}]"

    def _restart_event(self, kind, target, cause="", **more):
        """One row of the restart log (lock held): kept in memory for the connection check, appended to
        data/imu_restart_log.csv, and to the running recording's events.csv."""
        i2c = (self.stat.get("i2c_err") or ",").split(",")
        rec = self.rec if self.rec is not None and not self.rec.closed else None
        now = time.time()
        if now - self._incident_t > RESTART_INCIDENT_S or not self._incident:
            self._incident = time.strftime("%H%M%S", time.localtime(now))
        self._incident_t = now
        try:
            phase = self._cal_phase()
        except Exception:
            phase = ""
        ev = {"t": now, "kind": kind, "target": target, "cause": cause or "",
              "kept": more.get("kept"), "reset_by": more.get("reset_by", ""), "down_ms": more.get("down_ms", ""),
              "note": more.get("note", ""), "recording": rec.rel if rec else "",
              "i2c_a": i2c[0] if len(i2c) > 1 else "", "i2c_b": i2c[1] if len(i2c) > 1 else "",
              "link": self.link.kind or "", "fw": self.info.get("ver", ""), "khz": str(self.info.get("i2c", ""))[:-3],
              # fault logging (2.7): incident, where the fault was, the IMU's own reset cause, supply, context
              "incident": self._incident, "nomux": more.get("nomux", ""), "noimu": more.get("noimu", ""),
              "errs": more.get("errs", ""), "imu_cause": more.get("imu_cause", ""),
              "vmin_a": self._vmin_recent(0), "vmin_b": self._vmin_recent(1),
              "dip_min_mv": more.get("dip_min_mv", ""), "dip_ms": more.get("dip_ms", ""),
              "up_s": self.stat.get("up_s", ""), "rssi": self.dongle.get("rssi", "") if self.link.kind == "dongle" else "",
              "phase": phase}
        self.restart_log.append(ev)
        try:
            path = os.path.join(self.data_dir, "imu_restart_log.csv")
            if os.path.exists(path):                     # an older column set: keep that file, start a new one
                with open(path, encoding="utf-8", newline="") as f:
                    head = f.readline().strip()
                if head and head != ",".join(RESTART_COLS):
                    os.replace(path, os.path.join(self.data_dir, time.strftime("imu_restart_log_until_%Y%m%d_%H%M%S.csv")))
            new = not os.path.exists(path)
            with open(path, "a", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                if new:
                    w.writerow(RESTART_COLS)
                w.writerow([time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(ev["t"])), f"{ev['t']:.3f}", kind, target, ev["cause"],
                            "" if ev["kept"] is None else int(ev["kept"]), ev["reset_by"], ev["down_ms"], ev["note"],
                            ev["recording"], ev["i2c_a"], ev["i2c_b"], ev["link"], ev["fw"], ev["khz"],
                            ev["incident"], ev["nomux"], ev["noimu"], ev["errs"], ev["imu_cause"], ev["vmin_a"], ev["vmin_b"],
                            ev["dip_min_mv"], ev["dip_ms"], ev["up_s"], ev["rssi"], ev["phase"]])
        except OSError:
            pass
        if rec and rec.started and kind != "imu_lost":
            text = {"imu_back": f"{target} back without a reset, heading kept ({cause}, {ev['down_ms']} ms)",
                    "imu_restart": f"{target} restarted, new heading ({cause}; reset: {ev['reset_by']}; {ev['down_ms']} ms)",
                    "teensy_boot": f"Teensy started: {ev['note']}", "bus": f"bus {target}: {ev['note']}",
                    "imu_cause": f"{target} reset cause: {ev['note']}", "vdip": ev["note"],
                    "radio": f"radio link {ev['note']}"}.get(kind, kind)
            try:
                rec.event("imu_restart" if kind != "imu_back" else "imu_glitch", text)
            except Exception:
                pass

    def restart_summary(self):
        """For the connection check: per IMU how often it was lost and why, how often its heading survived, the
        Teensy's starts, and the newest events."""
        per = {}
        boots = 0
        for e in self.restart_log:
            if e["kind"] == "teensy_boot":
                boots += 1
                continue
            if not e["kind"].startswith("imu_"):
                continue
            d = per.setdefault(e["target"], {"i2c": 0, "silent": 0, "selfreset": 0, "other": 0, "kept": 0, "restarted": 0})
            if e["kind"] == "imu_lost":
                d[e["cause"] if e["cause"] in d else "other"] += 1
            elif e["kind"] == "imu_back":
                d["kept"] += 1
            else:
                d["restarted"] += 1
        return {"since": self.restart_since, "per": per, "boots": boots, "boot_cause": self._srsr_text(),
                "events": list(self.restart_log)[-40:], "fw_reports": self.info.get("resume") == "1",
                "i2c_khz": (int(self.info["i2c"]) // 1000 if str(self.info.get("i2c", "")).isdigit() else None)}

    RESET_WORDS = {"pulse": "reset", "soft": "soft reset (no RST wire)", "off": "power off", "on": "power on",
                   "reboot": "rebooting", "refused": "reset refused", "recovered": "I2C bus recovered",
                   "stuck": "I2C bus still stuck"}

    def _on_reset(self, kv):
        """One '@reset what=.. target=.. event=.. by=.. [why=..]' line (lock held)."""
        ev = {k: kv.get(k, "") for k in ("what", "target", "event", "by", "why")}
        ev["t"] = time.time()
        self.resets.append(ev)
        what, tgt, e, by, why = ev["what"], ev["target"], ev["event"], ev["by"], ev["why"]
        # IMUs that start again (new heading): an IMU reset, a bus power-on (its IMUs), a Teensy reboot (all)
        if what == "imu" and e in ("pulse", "soft"):
            self._mark_started([tgt], ev["t"])
        elif what == "pwr" and e == "on":
            pods = [p.split(":") for p in (self.info.get("pods") or "").split(",") if p]
            self._mark_started([p[0] for p in pods if len(p) > 1 and p[1][:1].upper() == tgt.upper()], ev["t"])
        elif what == "teensy" and e == "reboot":
            self._boot_mark(ev["t"], announced=True)
        if what == "auto":
            self.info["auto_reset"] = "1" if e == "on" else "0"
            return self.log("info", f"automatic resets {e}", "board")
        if what == "i2c":                                  # '#S1|2|4': streaming I2C clock (the @info that follows has i2c=)
            return self.log("warn" if e == "refused" else "info", f"I2C clock while streaming: {tgt} kHz"
                            + (" refused: " + (why or "") if e == "refused" else " (until the Teensy's next power-up)"), "board")
        if what == "bus" and by in ("auto", "boot") and why and not why.startswith("clocks:0,sda-free"):
            self._restart_event("bus", tgt, note=f"SDA was held low, freed {by == 'boot' and 'at power-up' or 'automatically'} ({why})"
                                if "sda-free" in why else f"bus stuck ({why})")
        part = {"imu": tgt, "mux": f"Mux {tgt}", "pwr": f"bus {tgt}", "bus": f"bus {tgt}", "teensy": "Teensy"}.get(what, what)
        text = f"{part}: {self.RESET_WORDS.get(e, e)}"
        if what == "bus":                                  # why=clocks:N,sda-free|sda-stuck|scl-stuck
            n, _, how = why.partition(",")
            text += f" ({n.replace('clocks:', '')} SCL clocks" + {"sda-stuck": ", SDA still held low: reset or power-cycle",
                                                                    "scl-stuck": ", SCL held low by a device: reset or power-cycle"}.get(how, "") + ")"
        if e == "refused":
            text += {"recording": " while recording (confirm to force it)", "dumping": " while an SD file is being sent",
                     "nowire": ": that reset wire is not set in the firmware"}.get(why, f" ({why})")
        elif what == "pwr" and e == "on":
            text += ", IMUs starting again"
        if by == "boot":
            text += " at power-up"
        if by == "auto":
            text += " (automatic: no IMU on that bus was running)"
        if what == "teensy":
            self.pod_diag.clear()
            self.scan_t = None
        unused = ((what == "imu" and tgt in self.excluded) or (what in ("pwr", "bus", "mux") and by in ("auto", "boot")
                                                               and self._bus_unused(tgt)))
        self.log("warn" if not unused and (e in ("refused", "stuck") or by in ("auto", "boot") or what in ("teensy", "pwr"))
                 else "info", text, "board")

    def reset(self, b):
        """POST /api/reset {what: imu|mux|pwr|bus|teensy|bridge|auto|all, target, force, on}.
        target "all" with mux / pwr / bus = both buses; what "all" = every sensor device (see below)."""
        what, target, force = b.get("what"), str(b.get("target", "")), bool(b.get("force"))
        if not self.link.connected:
            raise RuntimeError("no board connected")
        busy = self.state not in ("idle",) or self.dump is not None or self.stat.get("rec") == "1"
        if what == "auto":
            return {"ok": self.link.send("#A1" if b.get("on") else "#A0")}
        cmds = []                                     # (letter, arg); the firmware runs '#' commands one after another
        if what == "bridge":
            if self.link.kind not in ("wifi", "dongle"):
                raise RuntimeError("the bridge can only be restarted over WiFi or the dongle (connected by USB now)")
        elif what == "imu":
            if target == "all":
                cmds = [("L", "a")]
            elif target in self.names:
                cmds = [("L", str(self.names.index(target)))]
            else:
                raise ValueError(f"unknown IMU {target!r}")
        elif what in ("mux", "pwr", "bus"):
            if target not in ("A", "B", "all"):
                raise ValueError("target must be A, B or all")
            letter = {"mux": "M", "pwr": "P", "bus": "R"}[what]
            cmds = [(letter, k) for k in (("a", "b") if target == "all" else (target.lower(),))]
        elif what == "all":
            # Every sensor device: free both I2C buses, then power-cycle each bus (its mux and IMUs start cold).
            # A bus without the power wire gets a mux reset and a reset of each of its IMUs instead.
            # The Teensy and the WiFi bridge are left running (restarting them drops the link).
            wires = {k: self.info.get(k, "") for k in ("bus_pwr", "mux_rst")}
            pods = [p.split(":") for p in (self.info.get("pods") or "").split(",") if p]
            cmds = [("R", "a"), ("R", "b")]
            for k, bus in enumerate("ab"):
                if wires["bus_pwr"][k:k + 1] == "1":
                    cmds.append(("P", bus))
                else:
                    if wires["mux_rst"][k:k + 1] == "1":
                        cmds.append(("M", bus))
                    cmds += [("L", str(i)) for i, p in enumerate(pods) if len(p) > 1 and p[1][:1].lower() == bus]
        elif what == "i2c":                           # streaming I2C clock: 100 / 200 / 400 kHz (firmware 2.4)
            if target not in ("100", "200", "400"):
                raise ValueError("target must be 100, 200 or 400 (kHz)")
            if self.info.get("resume") != "1":
                raise RuntimeError("this needs Teensy firmware 2.4 or newer")
            cmds = [("S", target[0])]
        elif what != "teensy":
            raise ValueError(f"unknown reset {what!r}")
        if busy and not force:
            why = "an SD file is being sent" if self.dump is not None else "a recording is running"
            return {"ok": True, "sent": False, "need_force": True, "msg": f"{why}: this reset interrupts it"}
        if what == "bridge":
            self.log("warn", "restarting the WiFi bridge (the link reconnects in a few seconds)")
            return {"ok": self.link.send_bridge("restart")}
        if what == "teensy":
            self.log("warn", "rebooting the Teensy (the link reconnects in a few seconds)")
            cmds = [("T", "")]
        f = "!" if force else ""
        line = "".join(f"#{f}{c}{a}" for c, a in cmds)
        if what == "all" or target == "all":
            self.log("warn", f"reset {'all devices' if what == 'all' else what + ' on both buses'}: {line}")
        return {"ok": self.link.send(line), "sent": line}

    def _rec_takes(self, r, num, pc):
        """Is frame number num part of recording r? 'S' restarts the board's frame numbers at 0. Over TCP and USB
        everything arrives in the board's order, but over the dongle frames and text travel separately on the radio:
        frames numbered before the start can arrive after "@rec start" (lab PC, 2026-12-06: the first row was frame
        264 of the old numbering, and frames 0-263 of the recording were then dropped as old), and the last frames
        can arrive after "@rec stop".
        - a frame of this recording cannot have a number further on than the time since 'S' was sent allows
          (0.5 s margin; checked until the first frame is in);
        - after "@rec stop frames=N", frames up to N - 1 are still taken."""
        end = getattr(r, "end_frame", None)
        if end is not None and num > end:
            return False
        if r.last_frame is None:
            sent = getattr(r, "s_sent", None)
            frame_s = int(self.info.get("frame_us") or 10000) / 1e6
            if sent is not None and num * frame_s > (pc - sent) + 0.5:
                return False
        return True

    def _on_frame(self, f):
        pc = time.time()
        with self.lock:
            t = f["t_us"] + self.t_off
            if self.t_last is not None and t < self.t_last - (1 << 31):
                self.t_off += 1 << 32
                t += 1 << 32
            self.t_last = t
            self.board_hist.append((pc, f["frame"], t))
            self.linktest.on_frame(pc, f["frame"], t)
            self.fseq += 1
            n = len(f["q"])
            if len(self.names) != n:
                self.names = self.names[:n] + [f"IMU{k + 1}" for k in range(len(self.names), n)]
            keep = self._keep(n)                          # excluded IMUs: dropped here, so the live rows, the status
            if keep is not None:                          # and the recording hold the IMUs in use only
                f = self._pick(f, ("q", "ok", "fresh", "age_us"), keep)
                n = len(keep)
            row = [t, "F", f["frame"]]
            for k in range(n):
                q = f["q"][k]
                row += [f["ok"][k], f["fresh"][k], round(q[0], 5), round(q[1], 5), round(q[2], 5), round(q[3], 5)]
            self.frames.append((self.fseq, row))
            if self.mag_us:
                for k, nm in enumerate(self.used[:n]):
                    if f["ok"][k]:
                        self.last_q[nm] = f["q"][k]
            self.recent_t.append(t)
            self.last_frame_pc = pc
            x = self.pending_x if self.pending_x and self.pending_x["frame"] == f["frame"] else None
            self.pending_x = None
            if x:                                        # extras on: per IMU ax ay az gx gy gz after the quaternions
                for k in range(n):
                    row += [round(v, 3) for v in x["acc"][k]] + [round(v, 4) for v in x["gyr"][k]]
            r = self.rec
            if r is not None and not r.closed and r.started and r.imu and self._rec_takes(r, f["frame"], pc):
                r.frame(f, t, pc, x)

    # ---------------- recording ----------------
    def start(self, body):
        imu = self.imu_on                              # Record IMU off: EMG / video only, the board is not used
        if not imu:
            if body.get("task") in IMU_CAL_TASKS:
                raise RuntimeError("IMU recording is off (Settings, IMU recording): this calibration needs the IMUs")
            if not ((self.gopro.cfg.get("enabled") and body.get("video", True))
                    or (self.emg.cfg.get("enabled") and body.get("emg", True))):
                raise RuntimeError("nothing to record: IMU, EMG and video are all off (Settings)")
        elif not self.link.connected:
            raise RuntimeError("no board connected")
        elif not self.board_reachable():
            raise RuntimeError("the dongle has no radio link to the body module (step 1: is it powered and in range?)")
        if self.linktest.running:
            raise RuntimeError("a link test is running: wait for it to finish")
        if self.rec is not None and not self.rec.closed:
            raise RuntimeError("already recording")
        if self.mvc.active:
            raise RuntimeError("an MVC / RVC trial is running (step 5): wait for it to finish")
        if self.dump or (self.sd_batch and self.sd_batch["running"]):
            raise RuntimeError("an SD download is running; wait for it to finish" +
                               (" or cancel it in Data review" if self.sd_batch and self.sd_batch["running"] else ""))
        extras = imu and (bool(body.get("extras")) or body.get("task") == "jigcal"   # jig recordings need accelerometer + gyroscope;
                          or bool(self.settings.get("record_extras", True)))       # option: every trial records them too
        if imu and not self.set_extras(extras):
            raise RuntimeError("the board did not switch the accelerometer / gyroscope streaming " + ("on" if extras else "off"))
        meta = {k: body.get(k) for k in ("date", "subject", "task", "task_name", "trial", "note", "operator")}
        meta["extras"] = extras
        meta["imu_recording"] = imu                    # False: no imu.csv in this trial (Record IMU was off)
        if extras:                                     # firmware >= 2.2 reports the accelerometer / gyroscope interval
            us = str(self.info.get("extras_us") or "")
            meta["extras_hz"] = round(1e6 / int(us), 2) if us.isdigit() and int(us) else None
            if meta["extras_hz"] is None:
                self.log("warn", "the board's firmware does not report extras_us (older than 2.2): accelerometer + "
                                 "gyroscope run at the quaternion rate and slow the quaternions down; reflash the Teensy")
        if imu and self.link.kind == "dongle":
            meta["dongle"] = {k: v for k, v in self.dongle.items() if k != "t"}
        if imu:
            meta.update(board=self.info, bridge={k: v for k, v in self.bridge.items() if k != "t"},
                        link=f"{self.link.kind} {self.link.addr}", frame_us=self.info.get("frame_us"))
        meta["app_version"] = APP_VERSION
        with self.lock:
            used, left_out = (self.used, [n for n in self.names if n in self.excluded]) if imu else ([], [])
        if imu and not used:
            raise RuntimeError("every IMU is excluded: take at least one in again (step 1, Connection check)")
        meta["excluded_imus"] = left_out                # on the board, left out of this recording (Connection check)
        mag = False
        if imu:                                        # magnetometer comparison: as set, or the trial says so
            if not self.apply_mag(wait=2.5) and self.settings.get("mag_hz"):
                self.log("warn", "magnetometer comparison is on in Settings but the board does not stream the rotation "
                                 "vector (firmware older than 2.5?): this trial is recorded without it", "board")
            mag = bool(self.mag_us)
        meta["magnetometer"] = ({"rate_hz": round(1e6 / self.mag_us, 1), "file": "mag.csv",
                                 "note": "rotation vector (with magnetometer) + magnetic field recorded next to the game "
                                         "rotation vector; imu.csv and every angle still use the game rotation vector"}
                                if mag else None)
        rec = recorder.Recording(self.data_dir, meta, used, extras=extras, imu=imu, mag=mag)
        if rec.jig_ref:                                # jig-relative columns: still valid? (no IMU restart since)
            from datetime import datetime
            try:
                t_jig = datetime.fromisoformat(str(rec.jig.get("when")).replace("Z", "+00:00")).timestamp()
            except ValueError:
                t_jig = None
            restarted = [n for n in rec.jig_ref if t_jig is None or self.imu_started.get(n, 0) > t_jig + 2]
            rec.meta["jig_zero"].update(valid=not restarted, restarted_since=restarted)
            recorder.write_json(os.path.join(rec.dir, "session.json"), rec.meta)
            if restarted:
                note = (f"jig-relative columns not valid for {', '.join(restarted)}: restarted after the jig alignment "
                        f"({rec.jig.get('when')}); capture the alignment again")
                rec.event("jig_zero", note)
                self.log("warn", note)
        if self.spine_cal and imu:
            recorder.write_json(os.path.join(rec.dir, "spine_cal.json"), self.spine_cal)
        rec.gopro = None
        if self.gopro.cfg.get("enabled") and body.get("video", True) and body.get("task") != "jigcal":
            with self.lock:
                self.state = "starting"
            try:                                       # GoPros first: start_all returns once they are encoding,
                rec.gopro = self.gopro.start_all(time.time, rec.dir)   # so the video covers the first IMU frame
            except RuntimeError:                       # "Require all cameras" and one did not start
                with self.lock:
                    self.state = self._idle_state()
                rec.close({"error": "GoPro did not start"})
                self._remove_empty(rec.dir)
                raise
            self._gopro_events(rec, rec.gopro, "start", ("t_send_unix", "t_ack_unix", "t_encoding_unix"))
            if rec.gopro:
                rec.meta["gopro"] = {n: {k: r.get(k) for k in ("serial", "model", "ok", "settings", "error")}
                                     for n, r in rec.gopro.items()}
                recorder.write_json(os.path.join(rec.dir, "session.json"), rec.meta)
        rec.emg = None
        if self.emg.cfg.get("enabled") and body.get("emg", True) and body.get("task") not in IMU_CAL_TASKS:
            with self.lock:
                self.state = "starting"
            try:                                       # EMG streaming before the IMU 'S': it covers the first frame
                m = rec.meta
                rec.emg = self.emg.start(rec.dir, {"trial": rec.name, "subject": m.get("subject"), "task": m.get("task"),
                                                   "date": m.get("date"), "trialno": f"{int(m.get('trial') or 0):02d}"})
            except RuntimeError as e:
                rec.event("emg_start_error", str(e))
                self.log("warn" if not self.emg.cfg.get("require") else "error", str(e), "emg")
                if self.emg.cfg.get("require"):
                    with self.lock:
                        self.state = self._idle_state()
                    self._gopro_abort(rec)
                    rec.close({"error": "EMG did not start"})
                    self._remove_empty(rec.dir)
                    raise
            if rec.emg:
                self._emg_events(rec, rec.emg, "start", ("t_start_sent", "t_start_ack", "t_first_emg"))
                if mvc.copy_into_trial(self.data_dir, rec.meta.get("date"), rec.meta.get("subject"), rec.dir):
                    rec.event("emg_normalization", "MVC / RVC references of this participant: emg_normalization.json")
                rec.meta["emg"] = {"source": "Trigno SDK", "host": self.emg.cfg.get("host"), "rates": self.emg.rates,
                                   "sensors": [x["slot"] for x in self.emg.sensors if x.get("paired") and x.get("active")]}
                recorder.write_json(os.path.join(rec.dir, "session.json"), rec.meta)
        if not imu:                                    # no board: the recording begins once EMG / video run
            ok = [n for n, r in (rec.gopro or {}).items() if r.get("ok")]
            if not rec.emg and not ok:                 # EMG failed (not required) and no camera started
                with self.lock:
                    self.state = self._idle_state()
                self._gopro_abort(rec)
                rec.close({"error": "neither EMG nor video started"})
                self._remove_empty(rec.dir)
                raise RuntimeError("nothing was started: neither the EMG nor a camera began recording (see the event log)")
            rec.radio0 = None
            with self.lock:
                rec.begin(None)
                self.rec = rec
                self.state = "recording"
            self._beep("start", rec)
            self.log("ok", f"recording {rec.rel} without IMU" + (f" + video ({', '.join(ok)})" if ok else "") + (" + EMG" if rec.emg else ""))
            return {"ok": True, "rel": rec.rel, "name": rec.name, "sd_file": None, "video": ok, "emg": bool(rec.emg), "imu": False}
        with self.lock:
            self.rec_evt.clear()
            self.rec_reply = None
            self.rec = rec
            self.state = "starting"
        rec.radio0 = dict(self.dongle) if self.link.kind == "dongle" else None
        rec.s_sent = time.time()
        self.link.send("S")
        if not self.rec_evt.wait(4.0):
            with self.lock:
                self.rec = None
                self.state = self._idle_state()
            self.link.send("E")
            self._emg_abort(rec)
            self._gopro_abort(rec)
            rec.close({"error": "the board did not confirm the start"})
            self._remove_empty(rec.dir)
            raise RuntimeError("the board did not confirm the start (check the link and try again)")
        sub, kv = self.rec_reply
        if sub not in ("start", "already"):
            with self.lock:
                self.rec = None
                self.state = "idle"
            self._emg_abort(rec)
            self._gopro_abort(rec)
            rec.close({"error": f"unexpected reply {sub}"})
            self._remove_empty(rec.dir)
            raise RuntimeError(f"the board answered '{sub}' instead of starting")
        self._beep("start", rec)                       # the board confirmed: the recording runs
        if sub == "already":
            self.log("warn", "the board was already recording; this recording continues its SD file")
        if kv.get("sd") in ("missing", "off"):
            self.log("warn", "no SD card in the Teensy: only the WiFi copy is saved")
        ok = [n for n, r in (rec.gopro or {}).items() if r.get("ok")]
        self.log("ok", f"recording {rec.rel}" + (f" + video ({', '.join(ok)})" if ok else "") + (" + EMG" if rec.emg else ""))
        return {"ok": True, "rel": rec.rel, "name": rec.name, "sd_file": kv.get("file"), "video": ok, "emg": bool(rec.emg)}

    # ---------------- start / stop tone ----------------
    # The server asks, the GUI plays: one open GUI page sounds a high tone (start) or a low tone (stop) on the PC's
    # speakers and reports when the tone began (POST /api/beep). That time goes into events.csv as beep_start /
    # beep_stop with the IMU frame / board time that had arrived by then, like the gopro_* rows, so the tone heard in
    # a video can be matched to the IMU data. Start: once the recording runs (board confirmed; cameras and EMG run
    # already). Stop: as soon as Stop arrives, before anything is stopped, so the tone is still in the video.
    def _beep(self, kind, rec):
        if not self.settings.get("beep", True):
            return
        with self.lock:
            if getattr(rec, "beep_asked", None) == kind:   # Stop from two GUI pages at once: one tone
                return
            rec.beep_asked = kind
            n = self.beep["n"] + 1
            self.beep = dict(self.beep, n=n, kind=kind, t=time.time())
            self.beep_rec = [n, kind, rec, False]
        t = threading.Timer(3.0, self._beep_missed, args=(n,))
        t.daemon = True
        t.start()

    def _beep_missed(self, n):
        br = self.beep_rec
        if br and br[0] == n and not br[3]:
            self.log("warn", f"the {br[1]} beep was not played: no open GUI page has sound yet (click once in the "
                             "IMU Wireless page; Settings, IMU recording, Test)")

    def beep_played(self, body):
        """POST /api/beep {n, age_ms, hz, ms, latency_ms}: the GUI page that played tone n says how long ago the tone
        began (age_ms, measured in the page; no clock comparison between browser and server is needed)."""
        now = time.time()
        with self.lock:
            br = self.beep_rec
            if not br or br[0] != int(body.get("n", -1)) or br[3]:
                return {"ok": True, "logged": False}       # an older tone, or a second page reporting the same one
            br[3] = True
            n, kind, rec, _ = br
            asked = self.beep["t"]
        t = now - min(10.0, max(0.0, float(body.get("age_ms") or 0.0) / 1e3))
        fr, tu = self.board_at(t)
        lat = body.get("latency_ms")
        note = (f"PC speakers {int(body.get('hz') or 0)} Hz {int(body.get('ms') or 0)} ms, began +{1000 * (t - asked):.0f} ms after "
                + ("the recording started" if kind == "start" else "Stop") +
                (f", audio output latency {float(lat):.0f} ms (browser estimate, included)" if lat is not None else ""))
        with self.lock:
            rec.event(f"beep_{kind}", note, pc=t, frame=fr, t_us=tu, after_close=True)
        return {"ok": True, "logged": True, "t": t}

    def _idle_state(self):
        """State when nothing records: by the link (no link wanted, as with Record IMU off: "disconnected")."""
        return "idle" if self.link.connected else ("connecting" if self.link.want else "disconnected")

    def _mvc_busy(self):
        """Why an MVC / RVC trial cannot start now (an IMU trial is starting / running / stopping), or None."""
        if self.state in ("recording", "starting", "stopping") or (self.rec is not None and not self.rec.closed):
            return "a task recording is running: stop it first"
        return None

    # ---------------- GoPro timing in events.csv ----------------
    def board_at(self, pc):
        """Newest (frame, board t_us) that had arrived at PC time pc, or (None, None)."""
        if not self.imu_on:
            return None, None
        with self.lock:
            for t, fr, tu in reversed(self.board_hist):
                if t <= pc:
                    return fr, tu
        return None, None

    def _gopro_events(self, rec, res, what, keys):
        """One events.csv row per camera and step (command sent, answered, encoding seen), at that PC time, with the
        IMU frame / board time that had arrived by then: kind gopro_<what>_sent / _ack / _encoding, text = camera."""
        for name, r in (res or {}).items():
            for k in keys:
                t = r.get(k)
                if t is None:
                    continue
                fr, tu = self.board_at(t)
                step = k.replace("t_", "").replace("_unix", "").replace("send", "sent")
                note = f"{name}" + (f" +{1000 * (t - r['t_send_unix']):.0f} ms" if k != "t_send_unix" else "")
                rec.event(f"gopro_{what}_{step}", note, pc=t, frame=fr, t_us=tu, after_close=True)
            if not r.get("ok"):
                rec.event(f"gopro_{what}_error", f"{name}: {r.get('error')}", after_close=True)

    def _emg_events(self, rec, res, what, keys):
        """events.csv rows emg_<what>_sent / _ack / _first_data at those PC times, with the IMU frame / board time that
        had arrived by then (as the GoPro rows); text = ms after the command was sent."""
        t_sent = res.get(keys[0])
        for k in keys:
            t = res.get(k)
            if t is None:
                continue
            fr, tu = self.board_at(t)
            step = {"t_first_emg": "first_data"}.get(k, k.split("_")[-1])
            note = "Trigno SDK" + (f" +{1000 * (t - t_sent):.1f} ms" if k != keys[0] and t_sent else "")
            rec.event(f"emg_{what}_{step}", note, pc=t, frame=fr, t_us=tu, after_close=True)
        if res.get("error"):
            rec.event(f"emg_{what}_error", str(res["error"]), after_close=True)

    def emg_autoconnect(self):
        """Record EMG is on: connect in the background (starts the Trigno Control Utility when needed)."""
        def run():
            try:
                self.emg.connect(if_needed=True)
            except RuntimeError as e:
                self.log("warn", f"EMG: {e}", "emg")
        if not self.emg.connected and not self.emg.busy:
            threading.Thread(target=run, daemon=True, name="emg-autoconnect").start()

    def _emg_abort(self, rec):
        """The IMU recording did not start: stop the EMG again (its files stay in the trial folder until removed)."""
        if getattr(rec, "emg", None):
            try:
                self.emg.stop()
            except Exception as e:  # noqa: BLE001
                self.log("warn", f"EMG stop failed: {e}", "emg")

    def _gopro_abort(self, rec):
        """The IMU recording did not start: stop the cameras again (their clips stay on the SD cards)."""
        if rec.gopro:
            try:
                self.gopro.stop_all(time.time)
            except Exception as e:  # noqa: BLE001
                self.log("warn", f"GoPro stop failed: {e}", "gopro")

    def _remove_empty(self, d):
        try:
            for fn in os.listdir(d):
                os.remove(os.path.join(d, fn))
            os.rmdir(d)
        except OSError:
            pass

    def stop(self):
        rec = self.rec
        if rec is None or rec.closed:
            if self.link.connected and self.stat.get("rec") == "1":
                self.link.send("E")                    # a recording left on the board from before
                return {"ok": True, "note": "told the board to stop"}
            raise RuntimeError("not recording")
        self._beep("stop", rec)                        # first: the tone comes with the press, cameras still filming
        extra = {}
        if getattr(rec, "radio0", None) and self.dongle:   # the dongle's counters over this recording
            extra["radio"] = dict(linktest._delta(rec.radio0, self.dongle, ("rx_s", "lost", "late", "retx", "fail", "dup",
                                                                             "usb_drop", "links")),
                                  rate=self.dongle.get("rate"), channel=self.dongle.get("ch"), rssi=self.dongle.get("rssi"))
        if not rec.imu:                                # Record IMU off: no board to stop
            with self.lock:
                self.state = "stopping"
        elif self.board_reachable():
            with self.lock:
                self.rec_evt.clear()
                self.state = "stopping"
            self.link.send("E")
            if self.rec_evt.wait(4.0) and self.rec_reply and self.rec_reply[0] == "stop":
                kv = self.rec_reply[1]
                extra.update(board_frames=int(kv.get("frames", 0) or 0), board_missed=int(kv.get("missed", 0) or 0))
                if kv.get("file") not in (None, "-"):
                    rec.sd_file = kv.get("file")
                # the board's last frames may still be on their way (dongle): wait for them a moment, then count
                # what did not come as missing, so it is filled from the SD copy like any other gap
                t_end = time.time() + 0.5
                while time.time() < t_end and (rec.last_frame if rec.last_frame is not None else -1) < extra["board_frames"] - 1:
                    time.sleep(0.01)
                with self.lock:
                    nxt = (rec.last_frame if rec.last_frame is not None else -1) + 1
                    if extra["board_frames"] > nxt:
                        rec.missing += extra["board_frames"] - nxt
                        rec.gaps.append([nxt, extra["board_frames"] - nxt])
            else:
                extra["stop_note"] = "the board did not confirm the stop"
                self.stop_pending = True
        else:
            self.stop_pending = True
            extra["stop_note"] = "stopped while the link was down; the board stops when it is back"
        with self.lock:
            extra["link_drops"] = self.link_drops
            summ = rec.close(extra)
            self.last_summary = dict(summ, rel=rec.rel)
            self.state = "idle" if self.link.connected else ("connecting" if self.link.want else "disconnected")
        if getattr(rec, "emg", None):                  # EMG after the IMUs, so it covers the last IMU frame
            try:
                # TCU 3.5.9 stops the stream as soon as STOP arrives (its answer comes ~2.7 s later): without this tail
                # the last EMG sample was ~5 ms before the last IMU frame arrived (lab test 2026-12-04)
                time.sleep(EMG_TAIL_S)
                r = self.emg.stop()
                if r:
                    self._emg_events(rec, r["res"], "stop", ("t_stop_sent", "t_stop_ack"))
                    self.last_summary["emg_samples"] = r["samples"]
                    self.last_summary["emg_t0_window_ms"] = r["sync"]["emg_t0_window_ms"]
                    self.last_summary["emg_files"] = [f for f in r["files"].values() if f]
                    if self.emg.stop_trigger:
                        rec.event("emg_stop_trigger", "the Trigno base stopped on its stop trigger", after_close=True)
            except Exception as e:  # noqa: BLE001
                self.log("warn", f"EMG stop failed: {e}", "emg")
        if rec.gopro:                                  # GoPros last, so the video covers the last IMU frame
            try:
                gp = self.gopro.stop_all(time.time)
                self._gopro_events(rec, gp, "stop", ("t_send_unix", "t_ack_unix"))
            except Exception as e:  # noqa: BLE001
                self.log("warn", f"GoPro stop failed: {e}", "gopro")
        if rec.extras and self.link.connected:
            threading.Thread(target=self.set_extras, args=(False,), daemon=True).start()   # back to the lighter stream
        msg = f"saved {rec.rel}: {summ['frames']} frames, {summ['missing']} missing"
        if not rec.imu:
            msg = (f"saved {rec.rel}: no IMU, {summ['duration_s']:.1f} s" +
                   (f", {(self.last_summary['emg_samples'] or {}).get('emg', 0)} EMG samples" if "emg_samples" in self.last_summary else ""))
        self.log("ok" if not summ["missing"] else "warn", msg)
        self._spine_export(rec.dir)                    # spine_kinematics.csv: relative orientations + joint angles
        if rec.mag:
            self._mag_compare(rec.dir)                 # mag_compare.json: rotation vector against game rotation vector
        if summ["missing"] and rec.sd_file and self.settings["auto_fill"] and self.board_reachable():
            threading.Thread(target=self._auto_fill, args=(rec.rel,), daemon=True).start()
        return {"ok": True, "summary": self.last_summary}

    def _mag_compare(self, folder, quiet=False):
        """Write mag_compare.json into a trial folder (mag_compare.py), off the caller's thread."""
        def run():
            try:
                r = mag_compare.export(folder)
                if not quiet:
                    worst = max(r["pairs"], key=lambda p: p["range_deg"], default=None)
                    self.log("info", "magnetometer comparison: " + (f"relative heading of the two methods differs by up to "
                             f"{worst['range_deg']:.1f} deg ({worst['pair']})" if worst else "one IMU only, no pair") +
                             f" - Review shows the table ({mag_compare.JSON_NAME})")
            except Exception as e:  # noqa: BLE001
                self.log("warn", f"magnetometer comparison failed: {e}")
        threading.Thread(target=run, daemon=True).start()

    def _spine_export(self, folder, wait=False, quiet=False):
        """Write spine_kinematics.csv / .json into a trial folder (spine_export.py), off the caller's thread. Runs when
        a recording stops, again when its gaps were filled from the SD copy or a heading re-zero changed its
        spine_cal.json. Never raises: a failure is a line in the log."""
        def run():
            try:
                import spine_export
                r = spine_export.export(folder)
                rel = os.path.relpath(folder, self.data_dir).replace(os.sep, "/")
                if r.get("ok"):
                    if not quiet:
                        self.log("ok", f"saved {rel}/{r['file']}: {r['frames']} frames from {r['source']}"
                                 + ("" if r["angles"] else " (sensor-to-sensor orientations only: no still hold / forward bend)"))
                elif r.get("skipped") != "calibration recording" and not quiet:
                    self.log("info", f"no spine_kinematics.csv for {rel}: {r.get('skipped')}")
            except Exception as e:  # noqa: BLE001
                self.log("warn", f"spine_kinematics.csv not written for {os.path.basename(folder)}: {e}")
        if wait:
            run()
        else:
            threading.Thread(target=run, daemon=True).start()

    def _auto_fill(self, rel):
        time.sleep(0.5)
        try:
            self.fetch_sd(rel)
        except Exception as e:  # noqa: BLE001
            self.log("warn", f"SD fetch: {e}")

    def marker(self, text):
        text = (text or "").strip() or "marker"
        if self.rec and not self.rec.closed:
            self.rec.event("marker", text)
            self.log("info", f"marker: {text}")
            return {"ok": True, "n": self.rec.markers}
        self.log("info", f"marker (not recording): {text}")
        return {"ok": True, "n": 0}

    # ---------------- SD copy over the link ----------------
    # Firmware 2.3 (@info fetch=1) sends any closed file by number: "#F007" -> TRIAL007.CSV. Older firmware only has
    # 'D' (the last closed file), so there only the newest recording can be fetched; the name check below catches it.
    def fetch_sd(self, rel):
        folder = self._folder(rel)
        summ = recorder.read_json(os.path.join(folder, "summary.json")) or {}
        name = summ.get("sd_file")
        if not name:
            raise RuntimeError("this recording has no SD file")
        m = re.fullmatch(r"TRIAL(\d{3})\.CSV", str(name), re.IGNORECASE)
        if not m:
            raise RuntimeError(f"unexpected SD file name in summary.json: {name}")
        if not self.link.connected:
            raise RuntimeError("no board connected")
        if not self.board_reachable():
            raise RuntimeError("the dongle has no radio link to the body module")
        if self.rec and not self.rec.closed:
            raise RuntimeError("not while recording")
        if self.linktest.running:
            raise RuntimeError("a link test is running")
        with self.lock:
            if self.dump:
                raise RuntimeError("an SD download is already running")
            by_name = str(self.info.get("fetch")) == "1"
            self.dump = {"rel": rel, "folder": folder, "want": name, "file": None, "size": None, "got": 0,
                         "buf": bytearray(), "acked": 0, "ack": 4096, "state": "asking", "t0": time.time(), "error": None,
                         "by_name": by_name}
        self.log("info", f"fetching {name} from the SD card")
        self.link.send(f"#F{m.group(1)}" if by_name else "D")
        threading.Thread(target=self._dump_watch, daemon=True).start()
        return {"ok": True}

    def _fill(self, folder):
        """Check the SD copy against imu.csv, fill the gaps, redo what was derived from the frames."""
        res = recorder.fill_from_sd(folder)
        self._spine_export(folder)                     # again, now with the frames from the SD copy
        if mag_compare.has_mag(folder):
            self._mag_compare(folder, quiet=True)
        c = res.get("check") or {}
        if c.get("q_mismatch") or c.get("sd_gaps"):
            self.log("warn", f"SD copy of {os.path.basename(folder)}: " + ", ".join(
                ([f"{c['q_mismatch']} of {c['overlap']} common frames differ from the link (largest difference {c['q_max_diff']})"]
                 if c.get("q_mismatch") else []) + ([f"{c['sd_gaps']} frames missing in the SD file itself"] if c.get("sd_gaps") else [])))
        return res

    # ---------------- every SD copy of one session (date + subject), one after the other ----------------
    def _sd_items(self, date, subject):
        """The session's board recordings, oldest first: {rel, name, sd_file, missing, state}. state "have" = the SD
        copy is in the folder and the gaps are filled, "fill" = copy there but not filled yet, "todo" = to fetch."""
        base = os.path.join(self.data_dir, str(date), str(subject))
        if (not re.fullmatch(r"[\w.-]+", str(date)) or not re.fullmatch(r"[\w .-]+", str(subject)) or ".." in str(subject)
                or not os.path.isdir(base)):
            raise FileNotFoundError(f"no session {date} / {subject}")
        out = []
        for sj in glob.glob(os.path.join(base, "*", "summary.json")):
            d = os.path.dirname(sj)
            summ = recorder.read_json(sj) or {}
            name = summ.get("sd_file")
            if not name:                                # recorded with IMU off, or the board had no SD card
                continue
            have = os.path.isfile(os.path.join(d, f"sd_{name}"))
            out.append({"rel": os.path.relpath(d, self.data_dir).replace(os.sep, "/"), "name": os.path.basename(d),
                        "sd_file": name, "missing": summ.get("missing") or 0, "mtime": os.path.getmtime(os.path.join(d, "session.json"))
                        if os.path.isfile(os.path.join(d, "session.json")) else os.path.getmtime(sj),
                        "state": ("have" if summ.get("filled") else "fill") if have else "todo"})
        out.sort(key=lambda r: (r["mtime"], r["name"]))
        for r in out:
            del r["mtime"]
        return out

    def fetch_sd_all(self, date, subject):
        items = self._sd_items(date, subject)
        todo = [r for r in items if r["state"] == "todo"]
        if todo:                                        # the same conditions as one fetch, said before anything starts
            if not self.link.connected:
                raise RuntimeError("no board connected")
            if not self.board_reachable():
                raise RuntimeError("the dongle has no radio link to the body module")
            if str(self.info.get("fetch")) != "1" and len(todo) > 1:
                raise RuntimeError("this firmware can only send its newest SD file: flash teensy_imu_wifi 2.3 or newer "
                                   "to fetch a whole session")
        if self.rec and not self.rec.closed:
            raise RuntimeError("not while recording")
        if self.linktest.running:
            raise RuntimeError("a link test is running")
        with self.lock:
            if self.sd_batch and self.sd_batch["running"]:
                raise RuntimeError("an SD fetch of a whole session is already running")
            if self.dump:
                raise RuntimeError("an SD download is already running")
            b = {"running": True, "cancel": False, "date": str(date), "subject": str(subject), "items": items,
                 "current": None, "t0": time.time(), "seconds": None, "stopped": None}
            self.sd_batch = b
        self.log("info", f"SD fetch for {date} / {subject}: {len(todo)} of {len(items)} recordings to fetch")
        threading.Thread(target=self._sd_batch_run, args=(b,), daemon=True, name="sd-batch").start()
        return {"ok": True, "total": len(items), "todo": len(todo)}

    def fetch_sd_all_cancel(self):
        b = self.sd_batch
        if not b or not b["running"]:
            return {"ok": True}
        b["cancel"] = True
        with self.lock:
            d = self.dump
        if d is not None and d["rel"] == b["current"]:
            self.link.send("x")
            self._dump_done("cancelled")
        return {"ok": True}

    def _sd_batch_run(self, b):
        def note(it, res):
            c = res.get("check") or {}
            it.update(from_sd=res.get("from_sd"), still_missing=res.get("still_missing"), sd_frames=res.get("sd_frames"),
                      verified=c.get("match"), overlap=c.get("overlap"), q_mismatch=c.get("q_mismatch"), sd_gaps=c.get("sd_gaps"))
        try:
            for it in b["items"]:
                if b["stopped"] or b["cancel"]:
                    if it["state"] in ("todo", "fill"):
                        it["state"] = "not_fetched"
                    continue
                if it["state"] == "have":
                    filled = (recorder.read_json(os.path.join(self.data_dir, it["rel"], "summary.json")) or {}).get("filled") or {}
                    note(it, filled)
                    continue
                b["current"] = it["rel"]
                if it["state"] == "fill":               # copy already in the folder: check it and fill the gaps only
                    try:
                        note(it, self._fill(self._folder(it["rel"])))
                        it["state"] = "filled"
                    except Exception as e:  # noqa: BLE001
                        it.update(state="failed", error=str(e))
                    continue
                if self.rec and not self.rec.closed:
                    b["stopped"] = "a recording was started"
                    it["state"] = "not_fetched"
                    continue
                if not self.link.connected or not self.board_reachable():
                    b["stopped"] = "the link to the board was lost"
                    it["state"] = "not_fetched"
                    continue
                it["state"] = "fetching"
                err = None
                for attempt in (1, 2):                  # one more try for a download that stalled or broke off
                    while self.dump is not None:        # a fetch started elsewhere (after Stop, one recording's button)
                        time.sleep(0.1)
                    self.last_dump = None
                    try:
                        self.fetch_sd(it["rel"])
                    except Exception as e:  # noqa: BLE001
                        err = str(e)
                        break
                    while self.dump is not None or (self.last_dump or {}).get("ok") is None:
                        time.sleep(0.1)
                    last = self.last_dump or {}
                    err = None if last.get("ok") else (last.get("error") or "failed")
                    if (not err or b["cancel"] or last.get("mismatch") or "not on the board" in err
                            or not self.link.connected or not self.board_reachable()):
                        break
                    time.sleep(1.0)
                if err and b["cancel"]:
                    it["state"] = "not_fetched"
                elif err:
                    it.update(state="failed", error=err)
                else:
                    fill = last.get("fill") or {}
                    it.update(state="fetched", bytes=last.get("bytes"))
                    if fill.get("error"):
                        it.update(state="failed", error=f"saved, but filling the gaps failed: {fill['error']}")
                    else:
                        note(it, fill)
                time.sleep(0.2)
        finally:
            b["current"] = None
            b["seconds"] = round(time.time() - b["t0"], 1)
            b["running"] = False
            n = lambda *st: sum(1 for it in b["items"] if it["state"] in st)
            self.log("ok" if not n("failed", "not_fetched") else "warn",
                     f"SD fetch for {b['date']} / {b['subject']}: {n('fetched')} fetched, {n('have', 'filled')} already on the PC, "
                     f"{n('failed')} failed, {n('not_fetched')} not fetched"
                     + (f" ({'cancelled' if b['cancel'] else b['stopped']})" if b["cancel"] or b["stopped"] else "")
                     + f"; {sum(it.get('from_sd') or 0 for it in b['items'])} frames filled from the SD copies, "
                     f"{sum(it.get('still_missing') or 0 for it in b['items'])} still missing")

    def _sd_batch_state(self):
        b = self.sd_batch
        if not b:
            return None
        return {k: (list(map(dict, v)) if k == "items" else v) for k, v in b.items()}

    def _dump_watch(self):
        last_got, last_t = -1, time.time()
        while True:
            time.sleep(0.3)
            with self.lock:
                d = self.dump
                if d is None:
                    return
                if d["got"] != last_got:
                    last_got, last_t = d["got"], time.time()
                elif time.time() - last_t > 8:
                    self.link.send("x")
                    self._dump_done(f"stalled at {d['got']} bytes")
                    return

    def _dump_text(self, kv):
        d = self.dump
        sub = (kv.get("_") or [""])[0]
        if d is None:
            return
        if sub == "begin":
            if str(kv.get("file", "")).upper() != d["want"].upper():   # safety net: never save another trial's file
                self.link.send("x")
                if d.get("by_name"):
                    self._dump_done(f"the board sent {kv.get('file')}, not {d['want']}")
                else:
                    self._dump_done(f"the board's last file is {kv.get('file')}, not {d['want']}: this firmware can only "
                                    "send the newest recording; flash teensy_imu_wifi 2.3 or newer to fetch older ones "
                                    "(or copy the file from the SD card)")
                return
            d.update(file=kv.get("file"), size=int(kv.get("bytes", 0)), ack=int(kv.get("ack", 4096)), state="receiving")
            if d["size"] == 0:
                self.link.send("n")
        elif sub == "end":
            self._dump_done(None if d["size"] is not None and d["got"] >= d["size"] else f"ended early at {d['got']} bytes")
        elif sub == "none" and kv.get("reason") == "no-such-file":
            self._dump_done(f"{d['want']} is not on the board's SD card (a different card, or the file was removed)")
        elif sub == "none" and kv.get("reason") == "recording":
            self._dump_done(f"{d['want']} is the file being recorded now")
        elif sub in ("none", "busy", "timeout", "error", "aborted"):
            self._dump_done(f"board says {sub} {kv.get('reason', '')}".strip())

    def _on_dump(self, off, data):
        with self.lock:
            d = self.dump
            if d is None or d["state"] != "receiving":
                return
            if off != d["got"]:
                self.link.send("x")
                self._dump_done(f"chunk out of order (at {off}, expected {d['got']})")
                return
            d["buf"] += data
            d["got"] += len(data)
            while d["got"] - d["acked"] >= d["ack"] or (d["got"] >= d["size"] and d["acked"] < d["size"]):
                self.link.send("n")
                d["acked"] += d["ack"]

    def _dump_done(self, error):
        with self.lock:
            d = self.dump
            self.dump = None
        if d is None:
            return
        if error:
            self.log("warn", f"SD fetch failed: {error}")
            self.last_dump = {"rel": d["rel"], "ok": False, "error": error}
            return
        self.last_dump = {"rel": d["rel"], "ok": None, "note": "saving"}
        threading.Thread(target=self._dump_save, args=(d,), daemon=True).start()   # not on the link's reader thread

    def _dump_save(self, d):
        path = os.path.join(d["folder"], f"sd_{d['file']}")
        with open(path, "wb") as f:
            f.write(d["buf"])
        secs = time.time() - d["t0"]
        try:
            res = self._fill(d["folder"])
            self.log("ok", f"SD copy {d['file']} ({d['got'] / 1e6:.2f} MB, {secs:.1f} s, {d['got'] / 1000.0 / max(secs, 1e-3):.0f} kB/s): "
                     f"{res['from_sd']} frames filled, {res['still_missing']} still missing")
        except recorder.SdMismatch as e:
            # kept under another name: the recording has no "sd_" file, so nothing reads it and Fetch SD stays offered
            wrong = os.path.join(d["folder"], f"wrong_sd_{d['file']}")
            os.replace(path, wrong)
            self.log("warn", f"SD fetch failed: {e} (kept as {os.path.basename(wrong)}, not used)")
            self.last_dump = {"rel": d["rel"], "ok": False, "error": str(e), "mismatch": True}
            return
        except Exception as e:  # noqa: BLE001
            res = {"error": str(e)}
            self.log("warn", f"SD copy saved, but filling the gaps failed: {e}")
        self.last_dump = {"rel": d["rel"], "ok": True, "fill": res, "bytes": d["got"], "seconds": round(secs, 1),
                          "kB_s": round(d["got"] / 1000.0 / secs, 1) if secs > 0 else None,
                          "link": self.link.kind}

    # ---------------- views ----------------
    def _video_copied(self, session_dir, fname):
        """A camera file arrived in <trial>/video/ (gopro.py): make its H.264 copy when this PC's browser needs one."""
        vdir = os.path.join(session_dir, "video")
        if self.settings.get("video_h264", True) and video_h264.codec(os.path.join(vdir, fname)) != "h264":
            self.h264.request(vdir, fname)

    def video_h264(self, rel, files):
        """Review: the browser cannot decode these files of a trial. Queue their H.264 copies; state of each."""
        vdir = os.path.join(self._folder(rel), "video")
        out = {}
        for f in files or []:
            f = os.path.basename(str(f))
            st = self.h264.request(vdir, f)
            if st["state"] == "done":
                st["url"] = video_h264.url(rel, f)
            out[f] = st
        return out

    def _folder(self, rel):
        full = os.path.normpath(os.path.join(self.data_dir, rel or ""))
        if not full.startswith(os.path.normpath(self.data_dir)) or not os.path.isdir(full):
            raise FileNotFoundError(f"no recording {rel}")
        return full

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
            return self.lseq, [d for s, d in self.logbuf if s > cursor]

    def status(self):
        with self.lock:
            t = list(self.recent_t)
            rate = (len(t) - 1) / ((t[-1] - t[0]) / 1e6) if len(t) > 10 and t[-1] > t[0] else 0.0
            if time.time() - self.last_frame_pc > 1.0:
                rate = 0.0
            hz = dict(p.split(":") for p in self.stat.get("hz", "").split(",") if ":" in p)
            pinfo = {p.split(":")[0]: p.split(":") for p in self.info.get("pods", "").split(",") if p}
            last = self.frames[-1][1] if self.frames else None
            pods = []
            okbits = self.stat.get("ok") or ""
            board_ok = bool(self.names) and len(okbits) >= len(self.names) and all(
                okbits[k] == "1" for k, n in enumerate(self.names) if n not in self.excluded)
            for k, n in enumerate(self.used):
                pi = pinfo.get(n, [])
                fr = [r[1][4 + 6 * k] for r in list(self.frames)[-120:] if len(r[1]) > 4 + 6 * k]
                pods.append({"name": n, "ok": int(last[3 + 6 * k]) if last and len(last) > 3 + 6 * k else 0,
                             "hz": float(hz[n]) if n in hz else None, "where": pi[1] if len(pi) > 1 else "",
                             "addr": pi[2] if len(pi) > 2 else "",
                             "fresh_pct": round(100.0 * sum(fr) / len(fr), 1) if fr else None})
            rec = None
            r = self.rec
            if r is not None and not r.closed:
                rec = {"name": r.name, "rel": r.rel, "dir": r.dir, "started": r.started, "imu": r.imu,
                       "elapsed": round(time.time() - r.t0, 1), "frames": r.frames, "missing": r.missing,
                       "markers": r.markers, "sd_file": r.sd_file, "last_frame": r.last_frame}
            d = self.dump
            dump = {"file": d["want"], "rel": d["rel"], "got": d["got"], "size": d["size"], "state": d["state"]} if d else None
            br = self.bridge
            return {
                "app_version": APP_VERSION, "state": self.state,
                "port": (f"WiFi {self.link.addr}" if self.link.kind == "wifi" else f"Dongle {self.link.addr}"
                         if self.link.kind == "dongle" else f"USB {self.link.addr}") if self.link.connected else None,
                "link": {"kind": self.link.kind, "addr": self.link.addr, "connected": self.link.connected,
                         "note": self.link_note, "error": self.link.error, "rx_bytes": self.link.rx_bytes,
                         "bad_packets": self.link.parser.bad, "drops": self.link_drops,
                         "want": list(self.link.want) if self.link.want else None},
                "hello": {"pods": ",".join(f"{n}:{pinfo.get(n, ['', '', ''])[2] if len(pinfo.get(n, [])) > 2 else ''}" for n in self.used)},
                # IMUs in use only in "pods" / "hello" / the live rows; the board's full list and the excluded ones here
                "board_pods": list(self.names), "excluded_imus": [n for n in self.names if n in self.excluded] +
                sorted(self.excluded - set(self.names)), "board_ok_used": board_ok,
                "info": self.info, "board": {k: v for k, v in self.stat.items() if k != "t"},
                "board_age_s": round(time.time() - self.stat["t"], 1) if self.stat.get("t") else None,
                "bridge": {k: v for k, v in br.items() if k != "t"} if br else None,
                "bridge_age_s": round(time.time() - br["t"], 1) if br.get("t") else None,
                "dongle": ({k: v for k, v in self.dongle.items() if k != "t"} if self.dongle else None)
                if self.link.kind == "dongle" else None,
                "dongle_age_s": round(time.time() - self.dongle["t"], 1) if self.dongle.get("t") else None,
                "dongle_seen": [dict({k: v for k, v in e.items() if k != "t"}, age_s=round(time.time() - e["t"], 1))
                                for e in self.dongle_seen.values() if time.time() - e["t"] < 6],
                "radio_up": self.radio_up if self.link.kind == "dongle" else None,
                "linktest": self.linktest.snapshot(),
                "rate_hz": round(rate, 2), "pods": pods,
                "expected_hz": round(1e6 / int(self.info.get("frame_us") or 10000), 1), "rec": rec, "dump": dump,
                "last_dump": getattr(self, "last_dump", None), "sd_batch": self._sd_batch_state(), "stop_pending": self.stop_pending,
                "last_summary": self.last_summary, "data_dir": self.data_dir, "settings": self.settings,
                "spine_cal_rev": self.spine_cal_rev, "spine_cal_stale": self.cal_stale(), "spine_cal_who": self.cal_who,
                "spine_cal_jig_lost": self.cal_jig_lost(),
                "rezero": self.rezero_live,
                "extras": self.extras_on, "gopro": self.gopro.snapshot(), "emg": self.emg.snapshot(),
                "mvc": self.mvc.snapshot(),
                # magnetometer comparison: supported (firmware 2.5 reports mag_us), the board's rate now, per IMU the
                # newest statuses / field strength / heading difference to the game rotation vector, rotation vector rates
                "mag": {"supported": self.mag_us is not None, "hz": round(1e6 / self.mag_us, 1) if self.mag_us else 0,
                        "want_hz": self.settings.get("mag_hz", 0),
                        "imus": (self.last_m["imus"] if self.mag_us and self.last_m and time.time() - self.last_m["t"] < 2 else None),
                        "rv_hz": (dict(p.split(":") for p in self.stat.get("mhz", "").split(",") if ":" in p)
                                  if self.mag_us else None)},
                "accel": ({"acc": self.last_x["acc"], "gyr": self.last_x["gyr"]}
                          if self.extras_on and self.last_x and time.time() - self.last_x["t"] < 1 else None),
                "conn": {"pod_diag": self.pod_diag, "scan_t": self.scan_t, "now": time.time(),
                         "ping_age_s": round(time.time() - self.ping_t, 1) if self.ping_t else None,
                         "pong_age_s": round(time.time() - self.pong_t, 1) if self.pong_t else None,
                         "ping_unanswered": self.ping_unanswered, "rates": self._counter_rates(),
                         "resets": list(self.resets)[-12:], "restarts": self.restart_summary(),
                         "wires": {"imu_rst": self.info.get("imu_rst"), "mux_rst": self.info.get("mux_rst"),
                                   "bus_pwr": self.info.get("bus_pwr"), "auto": self.info.get("auto_reset")}},
            }

    # ---------------- jig ----------------
    def _jig_recordings(self, date, subject):
        import glob
        d = recorder.subject_dir(self.data_dir, date, subject)
        found = [p for p in glob.glob(os.path.join(d, "*_jigcal_trial*")) if os.path.isfile(os.path.join(p, "summary.json"))]
        return sorted(found, key=os.path.getmtime)

    def latest_jigcal(self, date, subject):
        """The newest six-face result for these boards, whichever date / subject it was recorded under: the
        calibration belongs to the boards, not the participant. If this date / subject has a jig recording newer
        than that result and not analysed yet, that recording is returned instead (result None: "Analyse")."""
        import glob
        rel = lambda p: os.path.relpath(p, self.data_dir).replace(os.sep, "/")
        done = [os.path.dirname(p) for p in glob.glob(os.path.join(self.data_dir, "*", "*", "*_jigcal_trial*", "jig_calibration.json"))]
        best = max(done, key=lambda d: os.path.getmtime(os.path.join(d, "jig_calibration.json")), default=None)
        recs = self._jig_recordings(date, subject)
        if recs and not os.path.isfile(os.path.join(recs[-1], "jig_calibration.json")) and (
                best is None or os.path.getmtime(os.path.join(recs[-1], "summary.json")) >
                os.path.getmtime(os.path.join(best, "jig_calibration.json"))):
            return {"rel": rel(recs[-1]), "result": None}
        if best is None:
            return None
        here = os.path.normcase(recorder.subject_dir(self.data_dir, date, subject))
        return {"rel": rel(best), "result": recorder.read_json(os.path.join(best, "jig_calibration.json")),
                "other": os.path.normcase(os.path.dirname(best)) != here}

    def run_jigcal(self, date, subject, rel=None):
        import jig_calibration as jc
        if self.rec is not None and not self.rec.closed:
            raise RuntimeError("stop the recording first")
        recs = self._jig_recordings(date, subject)
        folder = self._folder(rel) if rel else (recs or [None])[-1]
        if not folder:
            raise FileNotFoundError("no finished jig recording for this date / subject: record one first")
        # Faces may be spread over several recordings of one jig session (e.g. the cable stops one face):
        # combine this recording with the earlier jig recordings of the last hour.
        t_end = os.path.getmtime(os.path.join(folder, "summary.json"))
        group = [r for r in recs if r != folder and t_end - 3600 <= os.path.getmtime(os.path.join(r, "summary.json")) <= t_end]
        try:
            out = jc.analyze(group + [folder], jc.local_gravity())
        except SystemExit as e:                       # the script's way of saying "no accelerometer columns"
            raise RuntimeError(str(e))
        jc.write(out, folder)
        self.log("ok" if out.get("ok") else "warn", f"jig calibration {os.path.basename(folder)}: " +
                 ("OK" if out.get("ok") else "; ".join(out.get("problems", [])) or "not complete"))
        return {"ok": True, "result": out, "rel": os.path.relpath(folder, self.data_dir).replace(os.sep, "/")}

    # ---------------- spine calibration (per participant) ----------------
    def _cal_path(self, who):
        if not who or not who.get("subject"):
            return None
        return os.path.join(recorder.subject_dir(self.data_dir, who.get("date"), who.get("subject")), "spine_cal.json")

    def _read_cal(self, who):
        p = self._cal_path(who)
        return recorder.read_json(p) if p else None

    def _mark_started(self, names, t):
        """IMUs (re)started at time t (lock held or not: a plain dict update)."""
        changed = False
        for n in names:
            if t > self.imu_started.get(n, 0) + 1:
                self.imu_started[n] = t
                changed = True
        if changed:
            try:
                recorder.write_json(os.path.join(self.data_dir, "imu_starts.json"), self.imu_started)
            except OSError:
                pass

    def select_cal(self, who):
        """The GUI switched date / subject: that participant's calibration becomes the active one."""
        who = {"date": recorder.date_id(who.get("date")), "subject": recorder.clean_id(who.get("subject"), "sub01")}
        with self.lock:
            if who != self.cal_who:
                self.cal_who = who
                self.spine_cal = self._read_cal(who)
                self.spine_cal_rev += 1
                save_settings({"cal_who": who})
        return self.cal_info()

    def cal_info(self):
        d = recorder.subject_dir(self.data_dir, self.cal_who.get("date"), self.cal_who.get("subject")) if self.cal_who else None
        return {"ok": True, "rev": self.spine_cal_rev, "cal": self.spine_cal, "who": self.cal_who,
                "jig_alignment": recorder.read_json(os.path.join(d, "jig_alignment.json")) if d else None,
                "stale": self.cal_stale(), "jig_lost": self.cal_jig_lost()}

    @staticmethod
    def _ts(s):
        """ISO time -> seconds, or None."""
        import datetime
        try:
            return datetime.datetime.fromisoformat(str(s).replace("Z", "+00:00")).timestamp()
        except (ValueError, TypeError):
            return None

    def cal_stale(self):
        """IMUs of the active calibration that started again after it and whose heading a still stand can restore
        (the still hold was taken before the restart). Those of cal_jig_lost are not in it."""
        c = self.spine_cal or {}
        if not c.get("q0"):
            return []
        ts = self._ts
        times = [t for t in (ts(c.get("when")), ts(c.get("align_when"))) if t]
        if not times:
            return []
        t0 = min(times)
        per = c.get("align_when_imu") or {}            # heading re-zeroed later for these IMUs (cal_from_recording "rezero")
        lost = set(c.get("jig_lost") or [])
        return [n for n in c["q0"] if n not in self.excluded and n not in lost
                and self.imu_started.get(n, 0) > max([t0] + [t for t in [ts(per.get(n))] if t]) + 2]

    def _jig_file(self):
        """The active participant's jig alignment (re-read when the file changes)."""
        if not self.cal_who or not self.cal_who.get("subject"):
            return None
        p = os.path.join(recorder.subject_dir(self.data_dir, self.cal_who.get("date"), self.cal_who.get("subject")), "jig_alignment.json")
        try:
            m = os.path.getmtime(p)
        except OSError:
            return None
        c = getattr(self, "_jig_cache", None)
        if not c or c[0] != (p, m):
            c = self._jig_cache = ((p, m), recorder.read_json(p))
        return c[1]

    def cal_jig_lost(self):
        """IMUs whose heading no still stand can restore: they restarted after the jig alignment and before the still
        hold that uses it, so there is no posture with a known heading to compare with. {"imus": [...], "stage"}:
        stage "before_still" = the jig alignment is newer than the still hold (or there is none yet): capture the jig
        alignment again before the IMUs go on the participant; "in_cal" = the still hold was already taken with it."""
        c = self.spine_cal or {}
        jig = self._jig_file()
        t_jig = self._ts((jig or {}).get("when"))
        if jig and t_jig and not (c.get("q0") and c.get("align") and c.get("align_when") == jig.get("when")):
            names = [n for n in (jig.get("imus") or {}) if n not in self.excluded and n in self.used]
            return {"imus": [n for n in names if self.imu_started.get(n, 0) > t_jig + 2], "stage": "before_still"}
        if jig and t_jig and c.get("q0") and "jig_lost" not in c:
            # a still hold taken by the GUI before 2026-12-07 (it did not check): IMUs that restarted between the jig
            # alignment and that still hold. Recording the still hold again takes their heading from the standing posture.
            t_old = self._ts(c.get("when"))
            if t_old:
                return {"imus": [n for n in c["q0"] if n not in self.excluded and t_jig + 2 < self.imu_started.get(n, 0) <= t_old + 2],
                        "stage": "before_still"}
        return {"imus": [n for n in (c.get("jig_lost") or []) if n not in self.excluded], "stage": "in_cal"}

    def set_spine_cal(self, body):
        old = self.spine_cal or {}
        if body.get("B") is None and old.get("B") is not None and same_q0(body.get("q0"), old.get("q0")):
            body = dict(body, B=old["B"])
        with self.lock:
            self.spine_cal = body
            self.spine_cal_rev += 1
        p = self._cal_path(self.cal_who)
        if p:
            os.makedirs(os.path.dirname(p), exist_ok=True)
            recorder.write_json(p, body)
        recorder.write_json(os.path.join(self.data_dir, "spine_cal_last.json"), body)
        return dict(self.cal_info(), cal=body)

    def cal_from_recording(self, kind, rel):
        """Still hold (kind "still", from a Static trial) or body axes ("bend", from a flexion trial) taken from a
        saved recording of the active participant, with the participant's jig alignment."""
        import spinecal
        if kind not in ("still", "bend", "rezero"):
            raise ValueError("kind must be still, bend or rezero")
        if kind == "rezero":
            return self.rezero_heading(rel)
        folder = self._folder(rel)
        cal = dict(self.spine_cal or {})
        names = [n for n in (cal.get("map") or {}).values() if n and n not in self.excluded] or self.used
        if kind == "still":
            d = recorder.subject_dir(self.data_dir, self.cal_who.get("date"), self.cal_who.get("subject"))
            jig = recorder.read_json(os.path.join(d, "jig_alignment.json"))
            align = {n: v["q_world_offset"] for n, v in ((jig or {}).get("imus") or {}).items()}
            # IMUs that restarted after this jig alignment: their jig offset no longer fits.
            #   keep = re-zeroed since (same jig, still hold older than the restart): that offset is kept
            #   todo = not re-zeroed yet, but there is a still hold from before the restart: this recording IS a still
            #          stand in the still-hold posture, so it re-zeroes them first (against the old still hold)
            #   lost = no still hold from before the restart: nothing to compare with -> jig alignment again
            # (Before 2026-12-07 a new still hold went back to the jig offsets for all of them and the automatic
            # re-zero then compared the stand with that same still hold: 0 deg, warning cleared, heading wrong.)
            t_jig, t_rec = self._ts((jig or {}).get("when")), self._trial_t0(folder)
            same_jig = bool(align and cal.get("q0") and cal.get("align") and cal.get("align_when") == (jig or {}).get("when"))
            per, t_old = (cal.get("align_when_imu") or {}) if same_jig else {}, self._ts(cal.get("when"))
            lost_old, legacy = set(cal.get("jig_lost") or []), "jig_lost" not in cal
            keep, todo, lost = [], [], []
            for n in (names if align and t_jig else []):
                st = self.imu_started.get(n, 0)
                if st <= t_jig + 2 or n not in align:
                    continue
                if t_rec is not None and st > t_rec:
                    raise RuntimeError(f"{n} restarted during this still hold: record it again")
                base = same_jig and n in cal["q0"] and n not in lost_old
                after_old = t_old is not None and st > t_old + 2      # restarted after the still hold in use
                rez = (self._ts(per.get(n)) or 0) > st                # re-zeroed since that restart
                if base and rez and (after_old or not legacy):
                    keep.append(n)
                elif base and after_old:
                    todo.append(n)
                else:
                    lost.append(n)
            rz = None
            if todo:
                rz = spinecal.rezero_from_recording(folder, dict(cal), todo)
                self._apply_rezero(rz, rel)
                cal = dict(self.spine_cal or {})
            for n in keep + todo:
                align[n] = cal["align"][n]
            res = spinecal.still_from_recording(folder, names, align)
            # lost: jig alignment first, standing posture second (user, 2026-12-07). Their heading is taken from this
            # still hold: yaw set equal to the other IMUs' (spinecal.standing_headings). What that cannot do stays lost.
            standing = {}
            if lost:
                sh = spinecal.standing_headings(res["q0"], align, lost)
                align, standing, lost = sh["align"], sh["imus"], sh["failed"]
                res["q0"] = sh["q0"]
                now_iso = spinecal.iso_utc(time.time())
                cal["align_when_imu"] = dict((cal.get("align_when_imu") or {}) if same_jig else {}, **{n: now_iso for n in standing})
            cal["heading_standing"] = sorted(set(cal.get("heading_standing") or [] if same_jig else []) - set(todo) | set(standing))
            meta = recorder.read_json(os.path.join(folder, "session.json")) or {}
            when = spinecal.iso_utc(os.path.getmtime(os.path.join(folder, "summary.json")))   # end of that recording
            cal.update(q0=res["q0"], B=None, align=align or None, align_when=(jig or {}).get("when"), jig_lost=lost,
                       when=when, source={"still": rel, "still_window_s": res["window_s"], "still_moved_deg": res["moved_deg"]},
                       map=cal.get("map") or {n: n for n in names})
            out = self.set_spine_cal(cal)
            res.update(rezeroed=({n: rz["imus"][n]["heading_deg"] for n in todo} if rz else {}), heading_kept=keep, jig_lost=lost,
                       standing={n: v["yaw_offset_deg"] for n, v in standing.items()})
            if standing:
                self.log("warn", "jig alignment lost for " + ", ".join(standing) + " (restarted before this still hold): heading taken "
                                 "from the standing posture, yaw offset " + ", ".join(f"{n} {v['yaw_offset_deg']:+.1f} deg" for n, v in standing.items()))
            self.log("ok", f"still hold from {rel}: largest movement {res['moved_deg']:.1f} deg ({meta.get('task_name') or ''})")
            if lost:
                self.log("warn", f"{', '.join(lost)} restarted between the jig alignment and this still hold and its x axis is not "
                                 "near horizontal, so the standing posture gives no heading: capture the jig alignment again")
        else:
            if not cal.get("q0"):
                raise RuntimeError("do the still hold first")
            res = spinecal.bend_from_recording(folder, cal["q0"], cal.get("align") or {})
            cal["B"] = res["B"]
            cal["source"] = dict(cal.get("source") or {}, bend=rel, bend_peak_deg=res["peak_deg"], bend_twist_deg=res["twist_deg"])
            out = self.set_spine_cal(cal)
            self.log("ok", f"body axes from {rel}: peak bend {res['peak_deg']:.0f} deg")
        return dict(out, result=res)

    def rezero_heading(self, rel):
        """After IMU restarts: new heading offsets for the restarted IMUs from a short still stand (saved recording rel),
        keeping the still hold, forward bend and mounting. Also puts the new offsets into the spine_cal.json of this
        participant's trials recorded since that restart with the same calibration, so Review shows them right."""
        import spinecal
        folder = self._folder(rel)
        restarted = self.cal_stale()
        if not restarted:
            raise RuntimeError("no IMU restarted since this calibration: nothing to re-zero")
        res = spinecal.rezero_from_recording(folder, dict(self.spine_cal or {}), restarted)
        return self._apply_rezero(res, rel)

    def _apply_rezero(self, res, source):
        import spinecal
        cal = dict(self.spine_cal or {})
        now = spinecal.iso_utc(time.time())
        done = [n for n, v in res["imus"].items() if v["role"] == "re-zeroed"]
        old_align = dict(cal.get("align") or {})
        cal["align"] = res["align"]
        cal["align_when_imu"] = dict(cal.get("align_when_imu") or {}, **{n: now for n in done})
        cal["rezero"] = list(cal.get("rezero") or []) + [{"when": now, "rel": source, "imus": res["imus"], "ok": res["ok"],
                                                           "tilt_mismatch_deg": res["tilt_mismatch_deg"]}]
        out = self.set_spine_cal(cal)
        fixed = self._rezero_trials(cal, old_align, done)
        res["trials_fixed"] = fixed
        self.log("ok" if res["ok"] else "warn",
                 f"heading re-zeroed for {', '.join(done)} from {source}: " + ", ".join(f"{n} {res['imus'][n]['heading_deg']:+.1f} deg" for n in done)
                 + f"; tilt mismatch {res['tilt_mismatch_deg']:.1f} deg; {len(fixed)} trial(s) updated")
        return dict(out, result=res)

    # ---------------- heading check: automatic re-zero from a still stand (live) ----------------
    # One path after an IMU restart (2026-12-07): the GUI shows "stand still" with a bar that fills while every IMU is
    # still; after REZERO_WIN_S the heading is restored and a tone sounds. The jig alignment, still hold and forward
    # bend are kept. rezero_live is the state the GUI draws:
    #   state  off | idle | waiting | paused | unavailable | done | error
    #   why    (waiting) starting | nodata | moving | hold | posture | spread
    #   still_s / need_s  how long everyone has been still / how long is needed (the bar)
    AUTO_REZERO_THREAD = True      # tests call _auto_rezero_step themselves
    REZERO_SETTLE_S = 2.0          # wait after a restart before using an IMU's quaternions
    REZERO_WIN_S = 3.0             # still stand used (same as the still hold's window)
    REZERO_POLL_S = 0.25           # how often the live stream is checked (the bar moves in these steps)
    REZERO_ARM_S = 20.0            # after Start: give up when nobody stood still for 3 s within this time

    def rezero_start(self):
        """The bar's Start button: the 3 s still stand begins now (frames from before the press are not used)."""
        if not self.cal_stale():
            raise RuntimeError("no IMU restarted since this calibration: nothing to restore")
        if not self.link.connected:
            raise RuntimeError("the board is not connected")
        self.rezero_arm = time.time()
        return {"ok": True, "t": self.rezero_arm}

    def _auto_rezero_loop(self):
        while True:
            time.sleep(self.REZERO_POLL_S)
            try:
                st = self._auto_rezero_step()
                out = st.pop("out", None)
                self.rezero_live = st
                if out is not None:
                    self._tone("rezero")
            except Exception as e:  # noqa: BLE001 - keep the loop alive
                self.rezero_live = {"state": "error", "msg": str(e)}

    def _tone(self, kind):
        """A tone that belongs to no recording (heading restored): asked of the GUI like the start / stop tones."""
        if not self.settings.get("beep", True):
            return
        with self.lock:
            self.beep = dict(self.beep, n=self.beep["n"] + 1, kind=kind, t=time.time())
            self.beep_rec = None

    def _auto_rezero_step(self, manual=False):
        """One check: when IMUs restarted after the calibration and nothing else runs, re-zero them from the last
        3 s of the live stream if every IMU was still and the posture is close to the still hold (tilt under
        spinecal.REZERO_TILT_WARN_DEG, the IMUs that did not restart agree in heading).
        manual (the "Use this posture" button, also while a trial records): same 3 s of the live stream, but a
        reason not to re-zero is raised as an error, and a posture outside the gate is applied with a warning."""
        with self.rezero_lock:
            st = self._rezero_check(manual)
        if manual and st.get("state") != "done":
            raise RuntimeError(st.get("msg") or "nothing to re-zero")
        return st

    def _rezero_check(self, manual):
        import numpy as np
        import spinecal
        W = self.REZERO_WIN_S
        if not self.imu_on:                            # Record IMU off: no live stream to re-zero from
            if manual:
                raise RuntimeError("IMU recording is off (Settings, IMU recording)")
            return {"state": "off"}
        stale = self.cal_stale()
        cal = self.spine_cal or {}
        if not stale:
            self.rezero_arm = None
            return {"state": "idle", "last": self.rezero_live.get("last"), "msg": "no IMU restarted since this calibration"}
        if not cal.get("align"):
            return {"state": "unavailable", "stale": stale, "msg": "this calibration has no jig alignment"}
        arm, auto = self.rezero_arm, bool(self.settings.get("rezero_auto_start", False))
        rec_on = self.rec is not None and not self.rec.closed
        if not manual and (not self.link.connected or self.mvc.active or self.dump):
            return {"state": "paused", "stale": stale, "recording": False, "msg": "waits until the board is connected and idle"}
        if not manual and arm is None and (not auto or rec_on):
            # waits for the Start press (while a trial records also with the automatic start: the participant is moving)
            return {"state": "ready", "stale": stale, "recording": rec_on, "expired": bool(getattr(self, "rezero_expired", False)),
                    "msg": "press Start when the participant stands still"}
        if not manual and arm is not None and time.time() - arm > self.REZERO_ARM_S:
            self.rezero_arm, self.rezero_expired = None, True
            return {"state": "ready", "stale": stale, "recording": rec_on, "expired": True,
                    "msg": "not still for 3 s: press Start again"}
        self.rezero_expired = False
        base = {"state": "waiting", "stale": stale, "need_s": W, "still_s": 0.0}
        if manual and not self.link.connected:
            return dict(base, why="nodata", msg="the board is not connected")
        with self.lock:
            used = self.used
        names = [n for n in cal["q0"] if n in used]
        settle = max(self.imu_started.get(n, 0) for n in stale) + self.REZERO_SETTLE_S
        if not manual and arm is not None:
            settle = max(settle, arm)                  # the stand counts from the Start press
        with self.lock:
            hist = list(self.board_hist)
            rows = [r for _, r in self.frames]
        now = time.time()
        if now < settle:
            return dict(base, why="starting", msg="IMU starting" + (f": try again in {settle + W - now:.0f} s" if manual else ""))
        if not rows or not hist or now - hist[-1][0] > 1.0:
            return dict(base, why="nodata", msg="no live data")
        # board time of the newest frame <-> PC time: keep frames of the last REZERO_WIN_S, all after the settle time
        pc_last, t_last = hist[-1][0], hist[-1][2]
        t_from = max(t_last - W * 1e6, t_last - (pc_last - settle) * 1e6)
        idx = {n: used.index(n) for n in names}
        T, Q = [], {n: [] for n in names}
        for r in rows:
            if r[0] < t_from:
                continue
            T.append(r[0])
            for n, k in idx.items():
                ok = r[3 + 6 * k]
                Q[n].append(r[5 + 6 * k:9 + 6 * k] if ok else [np.nan] * 4)
        if len(T) < 20:
            return dict(base, why="starting" if now < settle + W else "nodata", msg="IMU starting" if now < settle + W else "collecting")
        T = (t_last - np.asarray(T, float)) / 1e6      # age of each frame [s]
        al = cal["align"]
        Qa = {}
        for n, v in Q.items():
            q = np.asarray(v, float)
            if n in al:
                q = spinecal.qmul(spinecal.qconj(np.asarray(al[n], float)), q)
            Qa[n] = q

        def stand(age):
            """Frames of the last `age` s -> (means, largest movement [deg]) or the IMU that is not running."""
            sel = T <= age
            means, worst = {}, 0.0
            for n, q in Qa.items():
                q = q[sel]
                good = q[np.isfinite(q).all(axis=1)]
                if len(good) < 0.8 * len(q) or len(good) < 10:
                    return n, None
                m = spinecal.qmean(good)
                worst = max(worst, float(np.degrees(np.linalg.norm(spinecal.rotvec(spinecal.qmul(good, spinecal.qconj(m))), axis=1)).max()))
                means[n] = m
            return means, worst
        # how long has everyone been still? the longest stretch up to now (0.5 s steps) that stays inside the limit
        span = float(T.max())
        got, means, worst = 0.0, None, None
        for age in [a for a in np.arange(0.5, W + 0.01, 0.5) if a <= span + 0.26]:
            m, w = stand(age)
            if w is None:
                if age <= 0.5:
                    return dict(base, why="nodata", msg=f"{m} not running")
                break
            if w > spinecal.STILL_MAX_DEG:
                if got == 0.0:
                    worst = w
                break
            got, means, worst = float(min(age, W)), m, w
        if means is None:
            return dict(base, why="moving", moved_deg=round(worst or 0.0, 1),
                        msg=f"moving ({worst or 0.0:.1f}°): stand still, upright")
        res = spinecal.rezero_headings(means, cal["q0"], al, stale)
        info = dict(base, still_s=round(got, 2), posture_deg=res["tilt_mismatch_deg"], posture_imu=res["tilt_mismatch_imu"],
                    spread_deg=res["reference_spread_deg"])
        full = got >= W - 1e-6 and now >= settle + W
        if not res["ok"] and not manual:
            if res["tilt_mismatch_deg"] >= spinecal.REZERO_TILT_WARN_DEG:
                return dict(info, why="posture", msg=f"{res['tilt_mismatch_imu']} is tilted {res['tilt_mismatch_deg']:.0f}° away from the still hold "
                                                    f"(needs under {spinecal.REZERO_TILT_WARN_DEG:.0f}°): stand upright as in the still hold")
            return dict(info, why="spread", msg=f"the IMUs that did not restart differ by {res['reference_spread_deg']:.1f}° in heading "
                                                f"(needs under {spinecal.REZERO_SPREAD_WARN_DEG:.0f}°): stand without twisting, as in the still hold")
        if not full:
            if manual:
                return dict(info, why="hold", msg=f"still for {got:.1f} s of {W:.0f} s: keep standing still and try again")
            return dict(info, why="hold", msg=f"standing still: {max(0.0, W - got):.0f} s to go")
        res.update(moved_deg=round(worst, 2), window_s=[0, W])
        out = self._apply_rezero(res, "live (button)" if manual else "live")
        self.rezero_arm = None
        self.rezero_live = {"state": "done", "last": dict(out["result"], when=time.time())}
        return dict(self.rezero_live, out=out)

    def _rezero_trials(self, cal, old_align, done):
        """spine_cal.json of the active participant's trials that carry the same calibration (q0) with a re-zeroed
        IMU's old offset. Trials that started after that IMU's restart get the new offset (old kept as
        align_before_rezero). A trial that was running when the IMU restarted (also the one recording now) keeps
        the old offset for the frames before the restart and gets align_after_restart {imu: {pc_s, align}}:
        the new offset from that PC time on (Review applies it per frame)."""
        d = recorder.subject_dir(self.data_dir, self.cal_who.get("date"), self.cal_who.get("subject"))
        rec = self.rec if self.rec is not None and not self.rec.closed else None
        fixed = []
        for root, _dirs, files in os.walk(d):
            if "spine_cal.json" not in files or root == d:
                continue
            p = os.path.join(root, "spine_cal.json")
            sc = recorder.read_json(p) or {}
            if not same_q0(sc.get("q0"), cal.get("q0")):
                continue
            live = rec is not None and os.path.normpath(root) == os.path.normpath(rec.dir)
            t0 = self._trial_t0(root)
            if t0 is None and live:
                t0 = getattr(rec, "t0", None)
            if t0 is None:
                continue
            t1 = time.time() if live else self._trial_t_end(root)
            al = dict(sc.get("align") or {})
            ns = [n for n in done if al.get(n) is not None and old_align.get(n) is not None
                  and max(abs(a - b) for a, b in zip(al[n], old_align[n])) < 1e-6]
            after = [n for n in ns if t0 > self.imu_started.get(n, 0)]
            during = [n for n in ns if n not in after and t1 is not None and t1 > self.imu_started.get(n, 0)]
            if not after and not during:
                continue
            if after:
                sc["align_before_rezero"] = dict(sc.get("align_before_rezero") or {}, **{n: al[n] for n in after})
                al.update({n: cal["align"][n] for n in after})
                sc["align"] = al
            if during:
                sc["align_after_restart"] = dict(sc.get("align_after_restart") or {},
                                                 **{n: {"pc_s": self.imu_started[n], "align": cal["align"][n]} for n in during})
            sc["align_when_imu"] = dict(sc.get("align_when_imu") or {}, **{n: cal["align_when_imu"][n] for n in after + during})
            recorder.write_json(p, sc)
            fixed.append(os.path.relpath(root, self.data_dir).replace(os.sep, "/"))
            if not live:                               # the trial recording now gets its file when it stops
                self._spine_export(root, quiet=True)
        return sorted(fixed)

    @staticmethod
    def _trial_t_end(folder):
        """PC time of a trial's last frame (last complete imu.csv row with pc_time_s), or None."""
        try:
            with open(os.path.join(folder, "imu.csv"), "rb") as f:
                head = f.readline().decode().strip().split(",")
                f.seek(0, os.SEEK_END)
                f.seek(max(0, f.tell() - 65536))
                lines = f.read().decode(errors="replace").splitlines()
            ip = head.index("pc_time_s")
            for ln in reversed(lines[1:] if len(lines) > 1 else lines):
                r = ln.split(",")
                if len(r) >= len(head) and r[ip]:
                    try:
                        return float(r[ip])
                    except ValueError:
                        continue
        except (OSError, ValueError):
            pass
        return None

    @staticmethod
    def _trial_t0(folder):
        """PC time of a trial's first frame (imu.csv pc_time_s), or None."""
        try:
            with open(os.path.join(folder, "imu.csv"), newline="") as f:
                head = f.readline().strip().split(",")
                row = f.readline().strip().split(",")
            return float(row[head.index("pc_time_s")])
        except (OSError, ValueError, IndexError):
            return None

    def shutdown(self):
        if self.rec and not self.rec.closed:
            try:
                self.stop()
            except Exception:  # noqa: BLE001
                pass
        self.link.close()
        self.gopro.shutdown()
        self.h264.shutdown()
        if self.mvc.active:
            self.mvc.abort()
        self.emg.shutdown()


APP = None


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *a):
        pass

    def _json(self, obj, code=200):
        body = json.dumps(obj, default=float).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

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

    def _video(self, rel, name):
        d = os.path.join(APP._folder(rel), "video")
        name = (name or "").replace("\\", "/")
        if name.startswith(video_h264.SUBDIR + "/"):       # the H.264 copy for the player (video/h264/)
            d = os.path.join(d, video_h264.SUBDIR)
        full = os.path.normpath(os.path.join(d, os.path.basename(name)))
        if not full.startswith(d) or not full.lower().endswith(".mp4") or not os.path.isfile(full):
            return self._json({"error": "not found"}, 404)
        size = os.path.getsize(full)
        a, b = 0, size - 1
        rng = self.headers.get("Range") or ""
        m = re.match(r"bytes=(\d*)-(\d*)$", rng.strip())
        if m and (m.group(1) or m.group(2)):
            if m.group(1):
                a = int(m.group(1))
                b = min(int(m.group(2)), size - 1) if m.group(2) else size - 1
            else:                                    # last N bytes
                a = max(0, size - int(m.group(2)))
            if a > b or a >= size:
                self.send_response(416)
                self.send_header("Content-Range", f"bytes */{size}")
                self.send_header("Content-Length", "0")
                self.end_headers()
                return
            self.send_response(206)
            self.send_header("Content-Range", f"bytes {a}-{b}/{size}")
        else:
            self.send_response(200)
        self.send_header("Content-Type", "video/mp4")
        self.send_header("Accept-Ranges", "bytes")
        self.send_header("Content-Length", str(b - a + 1))
        self.end_headers()
        with open(full, "rb") as f:
            f.seek(a)
            left = b - a + 1
            while left > 0:
                chunk = f.read(min(1 << 20, left))
                if not chunk:
                    break
                self.wfile.write(chunk)
                left -= len(chunk)

    def _body(self):
        n = int(self.headers.get("Content-Length") or 0)
        if not n:
            return {}
        return json.loads(self.rfile.read(n) or b"{}")

    def do_GET(self):
        u = urlparse(self.path)
        path, q = u.path, {k: v[0] for k, v in parse_qs(u.query).items()}
        try:
            if path in PAGES:
                return self._file(PAGES[path])
            if path == "/favicon.ico":
                return self._file("favicon.ico")
            if path.startswith("/static/"):
                return self._file(path[len("/static/"):])
            if path == "/api/state":
                return self._json(APP.status())
            if path == "/api/boards":
                return self._json({"wifi": APP.beacons.list(), "beacon_error": APP.beacons.error, "usb": linkmod.list_ports()})
            if path == "/api/hwdiag":                  # hardware diagnose popup: steps, results, Teensy ports
                return self._json(APP.hwdiag.snapshot())
            if path == "/api/linktest/history":
                return self._json({"tests": APP.linktest.history()})
            if path == "/api/spine_cal":
                return self._json(APP.cal_info())
            if path == "/api/spine_cal/sources":        # the participant's calibration recordings (and old Static / flexion trials)
                import glob
                d = recorder.subject_dir(APP.data_dir, APP.cal_who.get("date"), APP.cal_who.get("subject")) if APP.cal_who else None
                out = {"still": [], "bend": []}
                for s in sorted(glob.glob(os.path.join(d, "*", "summary.json")) if d else [], key=os.path.getmtime, reverse=True):
                    f = os.path.dirname(s)
                    meta = recorder.read_json(os.path.join(f, "session.json")) or {}
                    task = meta.get("task") or ""
                    kind = "still" if task in ("calstill", "static") else "bend" if task == "calbend" or "flex" in task else None
                    if kind:
                        out[kind].append({"rel": os.path.relpath(f, APP.data_dir).replace(os.sep, "/"), "name": os.path.basename(f),
                                          "when": time.strftime("%H:%M", time.localtime(os.path.getmtime(s)))})
                return self._json(out)
            if path == "/api/info":
                d = recorder.subject_dir(APP.data_dir, q.get("date"), q.get("subject"))
                return self._json({"ok": True, "dir": d,
                                   "session_info": recorder.read_record(d)["session"],     # one record: session_record.json
                                   "participant": recorder.read_record(d)["participant"],
                                   "record_source": recorder.read_record(d)["source"],
                                   "jig_alignment": recorder.read_json(os.path.join(d, "jig_alignment.json")),
                                   "jig_calibration": APP.latest_jigcal(q.get("date"), q.get("subject")),
                                   "last_session_info": recorder.read_json(os.path.join(APP.data_dir, "session_info_last.json"))})
            if path == "/api/participants":            # step 2 list: participants.xlsx rows + their recordings
                out = participants.list_participants(APP.data_dir)
                out["next_id"] = participants.next_subject_id(out["items"])
                return self._json(out)
            if path == "/api/mvc":                     # step 5: protocol, this participant's trials, references
                return self._json(mvc.overview(APP.data_dir, q.get("date"), q.get("subject"), APP.mvc))
            if path == "/api/next_trial":
                return self._json({"trial": recorder.next_trial(APP.data_dir, q.get("date"), q.get("subject"), q.get("task"))})
            if path == "/api/recordings":
                return self._json({"items": recorder.list_recordings(APP.data_dir)})
            if path == "/api/sessions":                # Review page list (the IMU DAQ GUI's format)
                import review_data
                return self._json({"sessions": review_data.sessions(APP.data_dir)})
            if path == "/api/video":                   # a trial's GoPro video, with HTTP ranges (seeking)
                return self._video(q.get("rel", ""), q.get("f", ""))
            if path == "/api/review":
                import review_data
                import spine_export
                folder = APP._folder(q.get("rel"))
                if not os.path.isfile(os.path.join(folder, spine_export.CSV_NAME)) and not (APP.rec and not APP.rec.closed and APP.rec.dir == folder):
                    APP._spine_export(folder, quiet=True)      # a recording from before this file existed
                return self._json(review_data.load(folder, APP.data_dir))
            if path == "/api/mag_compare":             # Review: rotation vector against game rotation vector of a trial
                folder = APP._folder(q.get("rel"))
                if not mag_compare.has_mag(folder):
                    return self._json({"has": False})
                res = recorder.read_json(os.path.join(folder, mag_compare.JSON_NAME))
                if res is None and not (APP.rec and not APP.rec.closed and APP.rec.dir == folder):
                    try:
                        res = mag_compare.export(folder)
                    except Exception as e:  # noqa: BLE001
                        return self._json({"has": True, "error": str(e)})
                return self._json({"has": True, "result": res})
            if path == "/api/recording":
                return self._json(recorder.load_recording(APP._folder(q.get("rel"))))
            if path == "/api/stream":
                return self._stream()
            self._json({"error": "not found"}, 404)
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            pass
        except FileNotFoundError as e:
            self._json({"ok": False, "error": str(e)}, 404)
        except Exception as e:  # noqa: BLE001
            traceback.print_exc()
            self._json({"ok": False, "error": str(e)}, 500)

    def _stream(self):
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "keep-alive")
        self.end_headers()
        self.close_connection = True
        fcur = max(0, APP.fseq - 1200)     # start with the last ~10 s
        lcur = max(0, APP.lseq - 200)
        ecur = max(0, APP.emg.lv_seq - 2000)             # EMG live view: the last ~10 s of bins
        last_status = 0.0
        bcur = APP.beep["n"]                             # start / stop tones asked from now on, and one asked just
        if APP.beep["t"] and time.time() - APP.beep["t"] < 1.0:   # before this connection (the pages play a tone once)
            bcur -= 1
        while True:
            fcur, rows = APP.frames_since(fcur)
            lcur, logs = APP.log_since(lcur)
            ecur, bins = APP.emg.live_since(ecur)
            msg = {"f": rows}
            if logs:
                msg["log"] = logs
            if bins:
                msg["e"] = bins
            beep = APP.beep
            if beep["n"] != bcur:                        # play the start / stop tone (app.js onBeep)
                bcur = beep["n"]
                msg["b"] = beep
            now = time.time()
            if now - last_status > 0.25:
                msg["s"] = APP.status()
                last_status = now
            if rows or logs or bins or "s" in msg or "b" in msg:
                data = json.dumps(msg, separators=(",", ":"), default=float)
                self.wfile.write(f"data: {data}\n\n".encode())
                self.wfile.flush()
            time.sleep(0.04)

    def do_POST(self):
        path = urlparse(self.path).path
        try:
            b = self._body()
            if path == "/api/connect":
                APP.connect(b.get("kind", "wifi"), b.get("addr"))
                return self._json({"ok": True})
            if path == "/api/disconnect":
                APP.disconnect()
                return self._json({"ok": True})
            if path == "/api/start":
                return self._json(APP.start(b))
            if path == "/api/stop":
                return self._json(APP.stop())
            if path == "/api/beep":                    # a GUI page played the start / stop tone
                return self._json(APP.beep_played(b))
            if path == "/api/marker":
                return self._json(APP.marker(b.get("text")))
            if path == "/api/command":                 # restart pods / status lines
                c = b.get("cmd")
                if c not in ("r", "s", "i", "h"):
                    raise ValueError("unknown command")
                return self._json({"ok": APP.link.send(c)})
            if path == "/api/dongle":                  # USB dongle: pairing, tx rate, restart ('Y' packets)
                return self._json(APP.dongle_cmd(b))
            if path == "/api/linktest":                # measure the link for some seconds (linktest.py)
                return self._json(APP.linktest.start(b.get("seconds", 30), b.get("extras"), b.get("label", "")))
            if path == "/api/hwdiag":                  # {action: start (port) | wiggle | stop_wiggle | finish | cancel | restore | reset}
                return self._json(APP.hwdiag.action(b))
            if path == "/api/reset":                   # hardware resets (firmware 2.1 '#' commands, bridge 'Z')
                return self._json(APP.reset(b))
            if path == "/api/gopro":                   # Settings drawer: Record video / Download after stop / Require
                if APP.state in ("recording", "starting", "stopping"):
                    raise RuntimeError("stop the recording first")
                c = APP.gopro.set_cfg(b)
                if not getattr(APP, "sim_gopro", False):
                    save_settings({"gopro": c})
                APP.log("info", "GoPro: " + ("on" if c["enabled"] else "off") + (", download after stop" if c["download"]
                        else ", keep on SD card") + (", required" if c["require"] else ""), "user")
                return self._json({"ok": True, "cfg": c})
            if path == "/api/emg":                     # Settings drawer: Record EMG / Require / SDK host / sensor names
                if APP.state in ("recording", "starting", "stopping"):
                    raise RuntimeError("stop the recording first")
                if APP.mvc.active:
                    raise RuntimeError("wait for the MVC / RVC trial to finish")
                was = APP.emg.cfg.get("enabled")
                c = APP.emg.set_cfg(b)
                if not getattr(APP, "sim_delsys", False):
                    save_settings({"delsys": c})
                if c.get("enabled") and not was:
                    APP.emg_autoconnect()
                if "rate_mode" in b and APP.emg.connected and not APP.emg.streaming:
                    APP.emg.busy = True
                    try:                                    # BACKWARDS COMPATIBILITY ON / OFF now, rates read back
                        APP.emg.pausing_live(APP.emg.read_setup)
                    finally:
                        APP.emg.busy = False
                    APP.log("ok", f"EMG rate: {APP.emg.rates.get('emg_hz')} Hz EMG, {APP.emg.rates.get('aux_hz')} Hz AUX "
                            f"({'fixed, resampled' if c['rate_mode'] == 'fixed' else 'native'})", "emg")
                return self._json({"ok": True, "cfg": c})
            if path == "/api/mvc/start":               # step 5: one cued EMG-only repetition
                return self._json(APP.mvc.start(b))
            if path == "/api/mvc/stop":                # manual rep: stop and keep
                return self._json(APP.mvc.stop())
            if path == "/api/mvc/abort":
                return self._json(APP.mvc.abort())
            if path == "/api/mvc/cfg":                 # protocol table / analysis parameters
                return self._json({"ok": True, "cfg": APP.mvc.set_cfg(b)})
            if path == "/api/mvc/exclude":             # leave a rep out of the references (or back in)
                return self._json({"ok": True, "references": mvc.set_excluded(APP.data_dir, str(b.get("rel", "")),
                                                                             bool(b.get("excluded")), APP.mvc.params)})
            if path == "/api/emg/mode":                # Settings drawer: a sensor's mode (SENSOR n SETMODE m)
                if APP.state in ("recording", "starting", "stopping"):
                    raise RuntimeError("stop the recording first")
                if APP.mvc.active:
                    raise RuntimeError("wait for the MVC / RVC trial to finish")
                APP.emg.busy = True
                try:
                    snap = APP.emg.pausing_live(lambda: APP.emg.set_imu(b.get("slot"), bool(b.get("imu"))) if "imu" in b
                                                else APP.emg.set_mode(b.get("slot"), b.get("mode")))
                    snap = APP.emg.snapshot()
                finally:
                    APP.emg.busy = False
                if not getattr(APP, "sim_delsys", False):
                    save_settings({"delsys": APP.emg.cfg})
                return self._json({"ok": True, "emg": snap})
            if path == "/api/emg/exclude":             # a slot paired on the base that is not used: {slot, exclude}
                if APP.state in ("recording", "starting", "stopping"):
                    raise RuntimeError("stop the recording first")
                if APP.mvc.active:
                    raise RuntimeError("wait for the MVC / RVC trial to finish")
                APP.emg.busy = True
                try:
                    APP.emg.pausing_live(lambda: APP.emg.set_exclude(b.get("slot"), bool(b.get("exclude", True))))
                    snap = APP.emg.snapshot()
                finally:
                    APP.emg.busy = False
                if not getattr(APP, "sim_delsys", False):
                    save_settings({"delsys": APP.emg.cfg})
                return self._json({"ok": True, "emg": snap})
            if path == "/api/emg/live":                # live view between trials: keep the base streaming
                if APP.state in ("starting", "stopping"):
                    raise RuntimeError("wait for the recording to start / stop")
                if APP.mvc.active and not b.get("on"):
                    raise RuntimeError("wait for the MVC / RVC trial to finish")
                APP.emg.busy = True
                try:
                    return self._json({"ok": True, "live": APP.emg.preview(bool(b.get("on")))})
                finally:
                    APP.emg.busy = False
            if path == "/api/emg/action":              # "connect" (also re-reads the sensors) / "disconnect"
                if APP.state in ("recording", "starting", "stopping"):
                    raise RuntimeError("stop the recording first")
                if APP.mvc.active:
                    raise RuntimeError("wait for the MVC / RVC trial to finish")
                act = str(b.get("action", ""))
                if act == "connect":
                    return self._json({"ok": True, "emg": APP.emg.connect()})
                if act == "restart_tcu":               # the utility stopped answering: close it, start it, connect
                    return self._json({"ok": True, "emg": APP.emg.connect(restart=True)})
                if act == "disconnect":
                    if APP.emg.running:
                        APP.emg.preview(False)
                    APP.emg.disconnect()
                    return self._json({"ok": True})
                raise ValueError("unknown action")
            if path == "/api/gopro/action":            # "connect" / "disconnect" / "settings"
                if APP.state in ("recording", "starting", "stopping"):
                    raise RuntimeError("stop the recording first")
                APP.gopro.request(str(b.get("action", "")))
                return self._json({"ok": True})
            if path == "/api/gopro/fetch":             # Review: copy a trial's video from the camera's SD card
                if APP.state in ("recording", "starting", "stopping"):
                    raise RuntimeError("stop the recording first")
                return self._json({"ok": True, "cams": APP.gopro.fetch_trial(APP._folder(b.get("rel")))})
            if path == "/api/video/offset":            # Review: video <-> IMU offset set by hand (video/sync.json)
                d = os.path.join(APP._folder(b.get("rel")), "video")
                cam, off = str(b.get("cam") or ""), b.get("offset_s")
                if not cam or not os.path.isdir(d):
                    raise ValueError("no video in this recording")
                cur = recorder.read_json(os.path.join(d, "sync.json")) or {}
                if off is None:
                    cur.pop(cam, None)
                else:
                    cur[cam] = {"offset_s": round(float(off), 4), "source": "set in Review",
                                "when": time.strftime("%Y-%m-%d %H:%M:%S")}
                recorder.write_json(os.path.join(d, "sync.json"), cur)
                return self._json({"ok": True})
            if path == "/api/video/h264":              # Review: the browser cannot decode a video; make H.264 copies
                return self._json({"ok": True, "files": APP.video_h264(b.get("rel"), b.get("files"))})
            if path == "/api/gopro/video":             # resolution / frame rate / lens / HyperSmooth for all cameras
                if APP.state in ("recording", "starting", "stopping"):
                    raise RuntimeError("stop the recording first")
                c = APP.gopro.set_video(b.get("values") or {})
                if not getattr(APP, "sim_gopro", False):
                    save_settings({"gopro": c})
                return self._json({"ok": True})
            if path == "/api/fetch_sd_all":            # every SD copy of one session (date + subject)
                return self._json(APP.fetch_sd_all(b.get("date"), b.get("subject")))
            if path == "/api/fetch_sd_all/cancel":
                return self._json(APP.fetch_sd_all_cancel())
            if path == "/api/fetch_sd":
                return self._json(APP.fetch_sd(b.get("rel")))
            if path == "/api/sensors/exclude":         # Connection check: leave a sensor out / take it in again
                return self._json(APP.set_excluded(b))
            if path == "/api/settings":
                if "mag_hz" in b:                      # Settings drawer: Magnetometer comparison (off / 10 / 50 / 100 Hz)
                    APP.set_mag_hz(b["mag_hz"])
                if "record_imu" in b:                  # Settings drawer: Record IMU (off: EMG / video only)
                    APP.set_record_imu(b["record_imu"])
                for k in ("auto_fill", "auto_connect", "record_extras", "auto_rezero", "rezero_auto_start", "beep"):
                    if k in b:
                        APP.settings[k] = bool(b[k])
                save_settings({k: APP.settings[k] for k in ("auto_fill", "auto_connect", "record_extras", "auto_rezero", "rezero_auto_start", "beep")})
                return self._json({"ok": True, "settings": APP.settings})
            if path == "/api/spine_cal":
                return self._json(APP.set_spine_cal(b))
            if path == "/api/spine_cal/select":
                return self._json(APP.select_cal(b))
            if path == "/api/spine_cal/rezero_start":     # the heading bar's Start: the 3 s still stand begins now
                return self._json(APP.rezero_start())
            if path == "/api/spine_cal/rezero_now":       # "Re-zero heading now": last 3 s of the live stream
                st = APP._auto_rezero_step(manual=True)
                return self._json(dict(st["out"], when=st["last"]["when"]))
            if path == "/api/spine_cal/from_recording":
                return self._json(APP.cal_from_recording(b.get("kind"), b.get("rel")))
            if path == "/api/info":
                kind = b.get("kind")
                if kind not in ("record", "session_info", "participant", "jig_alignment"):
                    raise ValueError("unknown info kind")
                d = recorder.subject_dir(APP.data_dir, b.get("date"), b.get("subject"))
                os.makedirs(d, exist_ok=True)
                data = dict(b.get("data") or {}, saved=time.strftime("%Y-%m-%d %H:%M:%S"))
                if kind == "jig_alignment":
                    recorder.write_json(os.path.join(d, kind + ".json"), data)
                    APP.log("ok", f"saved {kind}.json for {os.path.relpath(d, APP.data_dir)}")
                    return self._json({"ok": True})
                # session + participant are one record (session_record.json). kind "record": data = {session, participant};
                # the older kinds save one part and keep the other.
                raw = b.get("data") or {}
                sess = raw.get("session") if kind == "record" else raw if kind == "session_info" else None
                part = raw.get("participant") if kind == "record" else raw if kind == "participant" else None
                rec = recorder.write_record(d, sess, part)
                if sess is not None:
                    recorder.write_json(os.path.join(APP.data_dir, "session_info_last.json"), rec["session"])
                APP.log("ok", f"saved {recorder.RECORD}.json for {os.path.relpath(d, APP.data_dir)}")
                data = rec["participant"] or {}
                if part is not None:                     # also the one sheet of all participants
                    subj = os.path.basename(d)
                    day = os.path.basename(os.path.dirname(d))
                    err = participants.upsert(APP.data_dir, subj, data, f"20{day[:2]}-{day[2:4]}-{day[4:]}")
                    if err:
                        APP.log("warn", f"participant {subj}: {recorder.RECORD}.json saved, but {err}")
                        return self._json({"ok": True, "warning": err})
                    APP.log("ok", f"{participants.FILE}: {subj} updated")
                return self._json({"ok": True})
            if path == "/api/open_participants":
                p = participants.path_of(APP.data_dir)
                if not os.path.isfile(p):
                    participants.list_participants(APP.data_dir)      # builds it from participant.json files
                if not os.path.isfile(p):
                    raise FileNotFoundError("no participants yet: save one in step 2 first")
                if hasattr(os, "startfile"):
                    os.startfile(p)  # noqa: S606 - opens the sheet in Excel
                return self._json({"ok": True, "file": p})
            if path == "/api/jigcal":                  # six-face analysis of the newest jig recording of this subject
                return self._json(APP.run_jigcal(b.get("date"), b.get("subject"), b.get("rel")))
            if path == "/api/open":
                full = APP._folder(b.get("rel")) if b.get("rel") else APP.data_dir
                if hasattr(os, "startfile"):
                    os.startfile(full)  # noqa: S606 - opens the folder in Explorer
                return self._json({"ok": True, "dir": full})
            self._json({"error": "not found"}, 404)
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            pass
        except Exception as e:  # noqa: BLE001
            if not isinstance(e, (RuntimeError, ValueError, FileNotFoundError)):
                traceback.print_exc()
            self._json({"ok": False, "error": str(e)}, 400)


def main():
    global APP
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8766)
    ap.add_argument("--data", default=DEFAULT_DATA)
    ap.add_argument("--no-browser", action="store_true")
    ap.add_argument("--sim", action="store_true", help="start the board simulator and connect to it")
    ap.add_argument("--sim-drop", type=float, default=0.0, help="simulator: fraction of frames lost on the link")
    ap.add_argument("--sim-port", type=int, default=3333, help="simulator: TCP port")
    ap.add_argument("--sim-jig", action="store_true", help="simulator: IMUs sit in a jig; with extras on it rests on its 6 faces")
    ap.add_argument("--sim-gopro", type=int, default=0, metavar="N",
                    help="also N simulated GoPros (sim_gopro.py) instead of cameras on USB")
    ap.add_argument("--sim-gopro-mp4", default="", metavar="FILE", help="simulated GoPros record this MP4 (player tests)")
    ap.add_argument("--sim-delsys", action="store_true", help="also a simulated Trigno SDK server (sim_delsys.py)")
    ap.add_argument("--sim-dongle", action="store_true", help="simulator: look like the USB dongle (ESP-NOW link)")
    ap.add_argument("--sim-fault", default="", help="simulator faults, e.g. imu:T7,busB,rx (see sim_board.py)")
    a = ap.parse_args()
    url = f"http://127.0.0.1:{a.port}/"
    with socket.socket() as s:                       # one server only: a second start just opens the browser
        if s.connect_ex(("127.0.0.1", a.port)) == 0:
            print(f"already running: {url}")
            if not a.no_browser:
                webbrowser.open(url)
            return
    APP = App(os.path.abspath(a.data))
    if a.sim_gopro:                                  # not saved: the real cameras' settings stay as they were
        import sim_gopro
        APP.sim_gopro = True
        addrs = []
        for _ in range(a.sim_gopro):
            cam, addr, _srv = sim_gopro.start_background()
            cam.mp4 = os.path.abspath(a.sim_gopro_mp4) if a.sim_gopro_mp4 else None
            addrs.append(addr)
        APP.gopro.cfg.update(enabled=True, manual_ips=addrs)
        APP.gopro.request("connect")
    if a.sim_delsys:                                 # not saved: the real SDK host setting stays as it was
        import sim_delsys
        APP.sim_delsys = True
        sim = sim_delsys.start_background()
        APP.emg.ports = sim.ports
        APP.emg.cfg.update(enabled=True, host="127.0.0.1")
        import random

        def mvc_demo(phase, cues):                   # MVC / RVC page demo: the simulated muscles contract on "go"
            if phase != "go":
                sim.shape = None if phase == "idle" else (lambda k, c, t: random.gauss(0, 8e-6))
                return
            kind = APP.mvc.run["kind"] if APP.mvc.run else ""
            if kind == "REST":                       # resting baseline: noise floor only
                sim.shape = lambda k, c, t: random.gauss(0, (3 + c) * 1e-6)
                return
            gain = 1.0 if kind == "MVC" else 0.4
            t_go = cues["go"] + (0.0 if APP.mvc.run and APP.mvc.run.get("manual") else 0.25)   # cued: 0.25 s reaction time
            sim.shape = lambda k, c, t: random.gauss(0, (0.12 + 0.05 * c) * 1e-3 * gain if t >= t_go else 8e-6)
        APP.mvc.on_phase = mvc_demo
        try:
            APP.emg.connect()
        except RuntimeError as e:
            print(e)
    elif APP.emg.cfg.get("enabled"):                 # Record EMG on: connect (and start the TCU) with the GUI
        APP.emg_autoconnect()
    srv = ThreadingHTTPServer(("127.0.0.1", a.port), Handler)
    srv.daemon_threads = True
    print(f"IMU Wireless {APP_VERSION}: {url}  (data: {APP.data_dir})")
    if a.sim:
        import sim_board
        sim_board.start_background(a.sim_drop, a.sim_port, faults=[f for f in a.sim_fault.split(",") if f], jig=a.sim_jig,
                                   dongle=a.sim_dongle)
        sim_link = ("dongle" if a.sim_dongle else "wifi", ("tcp:" if a.sim_dongle else "") + f"127.0.0.1:{a.sim_port}")
        APP.hwdiag.sim_link = sim_link               # the simulator stands in for the USB cable
        if APP.imu_on:
            APP.connect(*sim_link, remember=False)
        else:
            APP.imu_off_link = sim_link              # connected when Record IMU is turned on
    else:
        APP.auto_connect()                           # the last board (not when Record IMU is off)
    if not a.no_browser:
        threading.Timer(0.6, lambda: webbrowser.open(url)).start()
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        APP.shutdown()


if __name__ == "__main__":
    main()
