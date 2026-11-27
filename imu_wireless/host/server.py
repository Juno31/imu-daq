"""IMU Wireless — server + browser GUI for the WiFi IMU logger (Teensy 4.1 + XIAO ESP32-S3 bridge, 6 IMUs).

    python server.py                 (opens http://127.0.0.1:8766 in the browser)
    python server.py --no-browser --port 8766 --data D:\\recordings
    python server.py --sim           (also starts the board simulator, sim_board.py, and connects to it)

The server owns the link and the recordings; the browser pages are views with buttons. Closing the browser does
not stop a recording; closing this window does (the PC files are closed, the board is told to stop).
"""
import argparse
import collections
import json
import os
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
import recorder                           # noqa: E402

APP_VERSION = "1.0.0"
STATIC = os.path.join(HERE, "static")
DEFAULT_DATA = os.path.join(os.path.dirname(HERE), "data")
SETTINGS_FILE = os.path.join(HERE, "settings.json")
MIME = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8", ".css": "text/css; charset=utf-8",
        ".json": "application/json", ".ico": "image/x-icon", ".png": "image/png", ".svg": "image/svg+xml"}
PAGES = {"/": "index.html", "/spine": "spine.html", "/review": "review.html"}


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


class App:
    def __init__(self, data_dir):
        self.data_dir = data_dir
        os.makedirs(data_dir, exist_ok=True)
        self.lock = threading.RLock()
        self.link = linkmod.Link(self._on_frame, self._on_text, self._on_dump, self._on_bridge, self._on_link_state)
        self.beacons = linkmod.Beacons()
        self.state = "disconnected"          # disconnected / connecting / idle / starting / recording / stopping
        self.link_note = ""
        self.frames = collections.deque(maxlen=1500)      # (seq, row) for the live view, ~12 s
        self.fseq = 0
        self.logbuf = collections.deque(maxlen=400)
        self.lseq = 0
        self.info, self.stat, self.bridge = {}, {}, {}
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
        self.link_drops = 0
        s = load_settings()
        self.settings = {"auto_fill": s.get("auto_fill", True), "last_kind": s.get("last_kind"),
                         "last_addr": s.get("last_addr"), "auto_connect": s.get("auto_connect", True)}
        self.spine_cal, self.spine_cal_rev = recorder.read_json(os.path.join(data_dir, "spine_cal_last.json")), 1
        # connection check evidence
        self.pod_diag = {}                                # name -> {state, bus, ch, addr, t} from the firmware's @pod lines
        self.scan_t = None
        self.ping_t = self.pong_t = None                  # 'p' sent / '@pong' back: the XIAO -> Teensy wire
        self.ping_unanswered = 0
        self.counters = collections.deque(maxlen=12)      # (t, i2c A, i2c B, bridge bad, teensy link_bad) every second
        threading.Thread(target=self._pinger, daemon=True, name="ping").start()

    def _pinger(self):
        while True:
            time.sleep(2.0)
            if self.link.connected and not self.dump:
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
        return {"i2c_A": d(1), "i2c_B": d(2), "bridge_bad": d(3), "link_bad": d(4), "span_s": round(b[0] - a[0], 1)}

    # ---------------- log ----------------
    def log(self, level, text, src="app"):
        with self.lock:
            self.lseq += 1
            self.logbuf.append((self.lseq, {"t": time.time(), "level": level, "text": text, "src": src}))
        if level in ("warn", "error"):
            print(f"[{level}] {text}", flush=True)

    # ---------------- link ----------------
    def connect(self, kind, addr, remember=True):
        addr = (addr or "").strip()
        if not addr:
            raise ValueError("no address / port given")
        if self.rec and not self.rec.closed:
            raise RuntimeError("stop the recording first")
        with self.lock:
            self.state = "connecting"
            self.info, self.stat, self.bridge = {}, {}, {}
            self.pod_diag, self.scan_t, self.ping_t, self.pong_t, self.ping_unanswered = {}, None, None, None, 0
            self.counters.clear()
            self.link_note = f"connecting to {kind} {addr}"
        if remember and not addr.startswith("127.0.0.1"):       # never remember the simulator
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

    def _on_bridge(self, text):
        _, kv = linkmod.parse_kv(text)
        with self.lock:
            self.bridge = dict(kv, t=time.time())
            self._push_counters()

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
        if text.startswith("@"):
            head, kv = linkmod.parse_kv(text)
            with self.lock:
                if head == "info":
                    self.info = kv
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
                        if kv.get("state") != "ok":
                            self.log("warn", f"{name}: {kv.get('state')} (mux {kv.get('bus')} ch{kv.get('ch')})", "board")
                    return
                if head == "pong":
                    self.pong_t = time.time()
                    self.ping_unanswered = 0
                    return
                if head == "stat":
                    self.stat = dict(kv, t=time.time())
                    self._push_counters()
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
                            self.rec.started = False      # frames after this one are not part of the recording
                    return
                if head == "dump":
                    self._dump_text(kv)
                    return
        level = "warn" if any(w in text.lower() for w in ("no answer", "cannot", "missing", "did not", "no bno", "no card")) else "info"
        self.log(level, text, "board")

    def _on_frame(self, f):
        pc = time.time()
        with self.lock:
            t = f["t_us"] + self.t_off
            if self.t_last is not None and t < self.t_last - (1 << 31):
                self.t_off += 1 << 32
                t += 1 << 32
            self.t_last = t
            self.fseq += 1
            n = len(f["q"])
            if len(self.names) != n:
                self.names = self.names[:n] + [f"IMU{k + 1}" for k in range(len(self.names), n)]
            row = [t, "F", f["frame"]]
            for k in range(n):
                q = f["q"][k]
                row += [f["ok"][k], f["fresh"][k], round(q[0], 5), round(q[1], 5), round(q[2], 5), round(q[3], 5)]
            self.frames.append((self.fseq, row))
            self.recent_t.append(t)
            self.last_frame_pc = pc
            if self.rec is not None and not self.rec.closed and self.rec.started:
                self.rec.frame(f, t, pc)

    # ---------------- recording ----------------
    def start(self, body):
        if not self.link.connected:
            raise RuntimeError("no board connected")
        if self.rec is not None and not self.rec.closed:
            raise RuntimeError("already recording")
        if self.dump:
            raise RuntimeError("an SD download is running; wait for it to finish")
        meta = {k: body.get(k) for k in ("date", "subject", "task", "trial", "note", "operator")}
        meta.update(board=self.info, bridge={k: v for k, v in self.bridge.items() if k != "t"},
                    link=f"{self.link.kind} {self.link.addr}", app_version=APP_VERSION, frame_us=self.info.get("frame_us"))
        rec = recorder.Recording(self.data_dir, meta, self.names)
        if self.spine_cal:
            recorder.write_json(os.path.join(rec.dir, "spine_cal.json"), self.spine_cal)
        with self.lock:
            self.rec_evt.clear()
            self.rec_reply = None
            self.rec = rec
            self.state = "starting"
        self.link.send("S")
        if not self.rec_evt.wait(4.0):
            with self.lock:
                self.rec = None
                self.state = "idle" if self.link.connected else "connecting"
            self.link.send("E")
            rec.close({"error": "the board did not confirm the start"})
            self._remove_empty(rec.dir)
            raise RuntimeError("the board did not confirm the start (check the link and try again)")
        sub, kv = self.rec_reply
        if sub not in ("start", "already"):
            with self.lock:
                self.rec = None
                self.state = "idle"
            rec.close({"error": f"unexpected reply {sub}"})
            self._remove_empty(rec.dir)
            raise RuntimeError(f"the board answered '{sub}' instead of starting")
        if sub == "already":
            self.log("warn", "the board was already recording; this recording continues its SD file")
        if kv.get("sd") in ("missing", "off"):
            self.log("warn", "no SD card in the Teensy: only the WiFi copy is saved")
        self.log("ok", f"recording {rec.rel}")
        return {"ok": True, "rel": rec.rel, "name": rec.name, "sd_file": kv.get("file")}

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
        extra = {}
        if self.link.connected:
            with self.lock:
                self.rec_evt.clear()
                self.state = "stopping"
            self.link.send("E")
            if self.rec_evt.wait(4.0) and self.rec_reply and self.rec_reply[0] == "stop":
                kv = self.rec_reply[1]
                extra.update(board_frames=int(kv.get("frames", 0) or 0), board_missed=int(kv.get("missed", 0) or 0))
                if kv.get("file") not in (None, "-"):
                    rec.sd_file = kv.get("file")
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
        msg = f"saved {rec.rel}: {summ['frames']} frames, {summ['missing']} missing"
        self.log("ok" if not summ["missing"] else "warn", msg)
        if summ["missing"] and rec.sd_file and self.settings["auto_fill"] and self.link.connected:
            threading.Thread(target=self._auto_fill, args=(rec.rel,), daemon=True).start()
        return {"ok": True, "summary": self.last_summary}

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
    def fetch_sd(self, rel):
        folder = self._folder(rel)
        summ = recorder.read_json(os.path.join(folder, "summary.json")) or {}
        name = summ.get("sd_file")
        if not name:
            raise RuntimeError("this recording has no SD file")
        if not self.link.connected:
            raise RuntimeError("no board connected")
        if self.rec and not self.rec.closed:
            raise RuntimeError("not while recording")
        with self.lock:
            if self.dump:
                raise RuntimeError("an SD download is already running")
            self.dump = {"rel": rel, "folder": folder, "want": name, "file": None, "size": None, "got": 0,
                         "buf": bytearray(), "acked": 0, "ack": 4096, "state": "asking", "t0": time.time(), "error": None}
        self.log("info", f"fetching {name} from the SD card")
        self.link.send("D")
        threading.Thread(target=self._dump_watch, daemon=True).start()
        return {"ok": True}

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
            if kv.get("file") != d["want"]:
                self.link.send("x")
                self._dump_done(f"the board's last file is {kv.get('file')}, not {d['want']}: only the newest recording "
                                "can be fetched over the link (copy older ones from the SD card)")
                return
            d.update(file=kv.get("file"), size=int(kv.get("bytes", 0)), ack=int(kv.get("ack", 4096)), state="receiving")
            if d["size"] == 0:
                self.link.send("n")
        elif sub == "end":
            self._dump_done(None if d["size"] is not None and d["got"] >= d["size"] else f"ended early at {d['got']} bytes")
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
            res = recorder.fill_from_sd(d["folder"])
            self.log("ok", f"SD copy {d['file']} ({d['got'] / 1e6:.2f} MB, {secs:.1f} s): "
                     f"{res['from_sd']} frames filled, {res['still_missing']} still missing")
        except Exception as e:  # noqa: BLE001
            res = {"error": str(e)}
            self.log("warn", f"SD copy saved, but filling the gaps failed: {e}")
        self.last_dump = {"rel": d["rel"], "ok": True, "fill": res}

    # ---------------- views ----------------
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
            for k, n in enumerate(self.names):
                pi = pinfo.get(n, [])
                fr = [r[1][4 + 6 * k] for r in list(self.frames)[-120:] if len(r[1]) > 4 + 6 * k]
                pods.append({"name": n, "ok": int(last[3 + 6 * k]) if last and len(last) > 3 + 6 * k else 0,
                             "hz": float(hz[n]) if n in hz else None, "where": pi[1] if len(pi) > 1 else "",
                             "addr": pi[2] if len(pi) > 2 else "",
                             "fresh_pct": round(100.0 * sum(fr) / len(fr), 1) if fr else None})
            rec = None
            r = self.rec
            if r is not None and not r.closed:
                rec = {"name": r.name, "rel": r.rel, "dir": r.dir, "started": r.started,
                       "elapsed": round(time.time() - r.t0, 1), "frames": r.frames, "missing": r.missing,
                       "markers": r.markers, "sd_file": r.sd_file, "last_frame": r.last_frame}
            d = self.dump
            dump = {"file": d["want"], "rel": d["rel"], "got": d["got"], "size": d["size"], "state": d["state"]} if d else None
            br = self.bridge
            return {
                "app_version": APP_VERSION, "state": self.state,
                "port": (f"WiFi {self.link.addr}" if self.link.kind == "wifi" else f"USB {self.link.addr}") if self.link.connected else None,
                "link": {"kind": self.link.kind, "addr": self.link.addr, "connected": self.link.connected,
                         "note": self.link_note, "error": self.link.error, "rx_bytes": self.link.rx_bytes,
                         "bad_packets": self.link.parser.bad, "drops": self.link_drops,
                         "want": list(self.link.want) if self.link.want else None},
                "hello": {"pods": ",".join(f"{n}:{pinfo.get(n, ['', '', ''])[2] if len(pinfo.get(n, [])) > 2 else ''}" for n in self.names)},
                "info": self.info, "board": {k: v for k, v in self.stat.items() if k != "t"},
                "board_age_s": round(time.time() - self.stat["t"], 1) if self.stat.get("t") else None,
                "bridge": {k: v for k, v in br.items() if k != "t"} if br else None,
                "bridge_age_s": round(time.time() - br["t"], 1) if br.get("t") else None,
                "rate_hz": round(rate, 2), "pods": pods,
                "expected_hz": round(1e6 / int(self.info.get("frame_us") or 10000), 1), "rec": rec, "dump": dump,
                "last_dump": getattr(self, "last_dump", None), "stop_pending": self.stop_pending,
                "last_summary": self.last_summary, "data_dir": self.data_dir, "settings": self.settings,
                "spine_cal_rev": self.spine_cal_rev,
                "conn": {"pod_diag": self.pod_diag, "scan_t": self.scan_t, "now": time.time(),
                         "ping_age_s": round(time.time() - self.ping_t, 1) if self.ping_t else None,
                         "pong_age_s": round(time.time() - self.pong_t, 1) if self.pong_t else None,
                         "ping_unanswered": self.ping_unanswered, "rates": self._counter_rates()},
            }

    def set_spine_cal(self, body):
        old = self.spine_cal or {}
        if body.get("B") is None and old.get("B") is not None and same_q0(body.get("q0"), old.get("q0")):
            body = dict(body, B=old["B"])
        with self.lock:
            self.spine_cal = body
            self.spine_cal_rev += 1
        recorder.write_json(os.path.join(self.data_dir, "spine_cal_last.json"), body)
        return {"ok": True, "rev": self.spine_cal_rev, "cal": body}

    def shutdown(self):
        if self.rec and not self.rec.closed:
            try:
                self.stop()
            except Exception:  # noqa: BLE001
                pass
        self.link.close()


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
            if path == "/api/spine_cal":
                return self._json({"ok": True, "rev": APP.spine_cal_rev, "cal": APP.spine_cal})
            if path == "/api/info":
                d = recorder.subject_dir(APP.data_dir, q.get("date"), q.get("subject"))
                return self._json({"ok": True, "dir": d,
                                   "session_info": recorder.read_json(os.path.join(d, "session_info.json")),
                                   "participant": recorder.read_json(os.path.join(d, "participant.json")),
                                   "last_session_info": recorder.read_json(os.path.join(APP.data_dir, "session_info_last.json"))})
            if path == "/api/next_trial":
                return self._json({"trial": recorder.next_trial(APP.data_dir, q.get("date"), q.get("subject"), q.get("task"))})
            if path == "/api/recordings":
                return self._json({"items": recorder.list_recordings(APP.data_dir)})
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
            if path == "/api/marker":
                return self._json(APP.marker(b.get("text")))
            if path == "/api/command":                 # restart pods / status lines
                c = b.get("cmd")
                if c not in ("r", "s", "i", "h"):
                    raise ValueError("unknown command")
                return self._json({"ok": APP.link.send(c)})
            if path == "/api/fetch_sd":
                return self._json(APP.fetch_sd(b.get("rel")))
            if path == "/api/settings":
                for k in ("auto_fill", "auto_connect"):
                    if k in b:
                        APP.settings[k] = bool(b[k])
                save_settings({k: APP.settings[k] for k in ("auto_fill", "auto_connect")})
                return self._json({"ok": True, "settings": APP.settings})
            if path == "/api/spine_cal":
                return self._json(APP.set_spine_cal(b))
            if path == "/api/info":
                kind = b.get("kind")
                if kind not in ("session_info", "participant"):
                    raise ValueError("unknown info kind")
                d = recorder.subject_dir(APP.data_dir, b.get("date"), b.get("subject"))
                os.makedirs(d, exist_ok=True)
                data = dict(b.get("data") or {}, saved=time.strftime("%Y-%m-%d %H:%M:%S"))
                recorder.write_json(os.path.join(d, kind + ".json"), data)
                if kind == "session_info":
                    recorder.write_json(os.path.join(APP.data_dir, "session_info_last.json"), data)
                APP.log("ok", f"saved {kind}.json for {os.path.relpath(d, APP.data_dir)}")
                return self._json({"ok": True})
            if path == "/api/open":
                full = APP._folder(b.get("rel")) if b.get("rel") else APP.data_dir
                if hasattr(os, "startfile"):
                    os.startfile(full)  # noqa: S606 - opens the folder in Explorer
                return self._json({"ok": True})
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
    srv = ThreadingHTTPServer(("127.0.0.1", a.port), Handler)
    srv.daemon_threads = True
    print(f"IMU Wireless {APP_VERSION}: {url}  (data: {APP.data_dir})")
    if a.sim:
        import sim_board
        sim_board.start_background(a.sim_drop, a.sim_port, faults=[f for f in a.sim_fault.split(",") if f])
        APP.connect("wifi", f"127.0.0.1:{a.sim_port}", remember=False)
    elif (APP.settings.get("auto_connect") and APP.settings.get("last_kind") == "wifi" and APP.settings.get("last_addr")
          and not APP.settings["last_addr"].startswith("127.0.0.1")):
        APP.connect("wifi", APP.settings["last_addr"])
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
