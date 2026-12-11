"""Hardware diagnose over the Teensy's USB cable (2026-12-11).

Why: on 2026-12-07 .. 2026-12-10 the IMUs of bus A kept restarting and the cause was a contact fault somewhere between
the Teensy and mux A (README, Open hardware questions). Finding the part took the restart log, the wiring view and
several swaps by hand. This runs the same checks as one guided procedure on the bench: the Teensy is plugged into the
lab PC (no radio in between, so a radio problem cannot hide a wiring fault), the firmware's own commands are sent,
and every result names the part to look at.

Restarts (2026-12-11, asked for by the operator): where a restart can cure what a check found, the diagnose does it
itself, once, and repeats the check: the Teensy ("#!T") when it is silent on USB, does not answer the scan or its
IMUs do not start; the bridge ('Z' restart) when its serial wires fail; the dongle ('Y' restart) when nothing comes
through it. A check that passed only after a restart is a warning, and the restart is listed with it.

It uses only commands every firmware since 2.1 has ('i', 'k', '#Pa' / '#Pb', '#T', 'p'); the fault location of a loss
(nomux / noimu) and the BNO085's own reset cause ("@imuid") need firmware 2.7. Nothing is recorded and no file on the
SD card is written. The scan and the power-switch test restart the IMUs: their headings change, so the spine
calibration (step 3) has to be done again afterwards. It is refused while a recording runs.

Steps (App.hwdiag.start() opens the port and runs "usb"; every other step runs only when the operator presses its
button in the popup (static/hwdiag.js), and the run then waits for the next press: nothing goes on by itself. The
operator asked for this on 2026-12-11 ("don't move onto next automatically. wait for manual button click"). Steps that
were not run are "skip" in the report.
  usb       the Teensy answers on its USB port with "@info"
  firmware  its version against the sketch in this folder, why it last started, the buses at power-up
  sd        the SD card ("@stat sd=", free space)
  scan      'k': does each mux answer, and is a BNO085 (0x4A / 0x4B) behind every channel that should have one
  stream    5 s of "@stat": every IMU's report rate, I2C errors per bus, missed frame ticks
  power     "#Pa" / "#Pb": the bus power switches (only where the firmware has them set): do the IMUs come back
  bridge    the Teensy <-> XIAO serial wires, through the radio link the GUI used last (a second connection)
  wiggle    the operator bends every cable and plug for 30 s; every loss in that time is listed with its location

The thresholds are lab choices without a literature source: report rate at least RATE_MIN of the frame rate, no I2C
error and no missed frame tick in the 5 s window, SD_MIN_MB free on the card. The result is saved as
data/hw_diag/hwdiag_<time>.json.

Not verified on the real boards when this was written (2026-12-11): see the README section *Hardware diagnose*.
"""
import json
import os
import queue
import re
import threading
import time

import link as linkmod

HERE = os.path.dirname(os.path.abspath(__file__))
SKETCH = os.path.join(os.path.dirname(HERE), "firmware", "teensy_imu_wifi", "teensy_imu_wifi.ino")

RATE_MIN = 0.9          # an IMU's report rate / frame rate below this = fail (lab threshold)
STREAM_S = 5            # seconds of @stat lines measured
SD_MIN_MB = 500         # less free space than this on the SD card = warning (lab threshold)
WIGGLE_S = 30           # length of one wiggle window, s
IDLE_END_S = 900        # the popup was left open and nothing pressed: close the run after this

# Teensy pins of the two I2C buses (firmware teensy_imu_wifi.ino: bus A = Wire1, bus B = Wire)
BUS_PINS = {"A": "pins 16 (SCL1) and 17 (SDA1), 3.3 V and GND", "B": "pins 19 (SCL) and 18 (SDA), 3.3 V and GND"}
# BNO085 reset cause, SH-2 Product ID Response (the firmware prints it as "@imuid .. cause=N", 2.7)
CAUSES = {1: "power-on reset", 2: "internal reset (reset command)", 3: "watchdog", 4: "RST pin", 5: "other"}

STEPS = [("usb", "Teensy on USB"), ("firmware", "Firmware and start-up"), ("sd", "SD card"),
         ("scan", "Muxes and IMUs on the I2C buses"), ("stream", "IMU data rate and I2C errors"),
         ("power", "Bus power switches"), ("bridge", "Serial wires to the XIAO bridge"),
         ("wiggle", "Cable wiggle test")]


def repo_fw_version(path=SKETCH):
    """FW_VERSION of the sketch next to this host folder ("" when the file is not there)."""
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            m = re.search(r'#define\s+FW_VERSION\s+"([^"]+)"', f.read())
        return m.group(1) if m else ""
    except OSError:
        return ""


def ver_tuple(v):
    return tuple(int(x) for x in re.findall(r"\d+", str(v or ""))[:3])


def parse_pods(info):
    """@info pods=T1:A0:4A:1,... -> [{name, bus, ch}]"""
    out = []
    for p in str(info.get("pods", "")).split(","):
        f = p.split(":")
        if len(f) >= 2 and len(f[1]) >= 2:
            out.append({"name": f[0], "bus": f[1][0], "ch": f[1][1:]})
    return out


def parse_pairs(text):
    """"T1:99.8,T7:100.1" -> {"T1": "99.8", ...}"""
    return dict(p.split(":", 1) for p in str(text or "").split(",") if ":" in p)


def worst(statuses):
    order = ["fail", "warn", "pass", "skip"]
    got = [s for s in statuses if s in order]
    return min(got, key=order.index) if got else "skip"


class Cancelled(Exception):
    pass


class HwDiag:
    def __init__(self, app, folder, link_factory=None):
        self.app = app
        self.folder = folder
        self.lock = threading.Lock()
        self.q = queue.Queue()
        self.active = False                 # text lines are queued only while a run is on
        self.thread = None
        self.cancel = threading.Event()
        self.user = queue.Queue()           # the popup's buttons: ("run", step id), ("finish", None), ("stop", None)
        self.found = None                   # IMUs that answered the last scan (None = no scan run yet)
        self.sim_link = None                # (kind, addr) of the board simulator: stands in for the USB port
        self.link_factory = link_factory or linkmod.Link
        self.s = self._blank()

    def _blank(self):
        return {"phase": "idle", "steps": [{"id": i, "title": t, "status": "pending", "detail": "", "advice": "", "items": []}
                                           for i, t in STEPS],
                "events": [], "wiggle": {"left_s": 0, "total_s": WIGGLE_S, "runs": 0}, "verdict": None, "report": None,
                "prev": None, "port": None, "error": None, "started": None, "restored": False, "restarts": [],
                "next": None, "current": None}

    # ---------------- what the popup sees ----------------
    def ports(self):
        out = [p for p in linkmod.list_ports() if p.get("teensy")]
        if self.sim_link:
            out.insert(0, {"port": "sim", "desc": "board simulator (stands in for the USB cable)", "teensy": True})
        return out

    def snapshot(self):
        with self.lock:
            s = json.loads(json.dumps(self.s))
        s["ports"] = self.ports()
        s["busy"] = self._busy()
        lk = self.app.link
        s["link"] = {"kind": lk.kind, "addr": lk.addr, "connected": lk.connected} if lk.want else None
        return s

    def _busy(self):
        """Why a run cannot start now ("" = it can)."""
        a = self.app
        if a.rec is not None and not a.rec.closed:
            return "a recording is running: stop it first"
        if a.state not in ("idle", "disconnected", "connecting"):
            return f"the GUI is busy ({a.state}): wait until it is idle"
        if a.dump is not None:
            return "an SD file is being fetched: wait until it is done"
        if getattr(a.linktest, "running", False):
            return "a link test is running: wait until it is done"
        if not a.imu_on:
            return "IMU recording is off: turn on Record IMU first (Settings, IMU recording)"
        return ""

    # ---------------- text lines from the board (server._on_text) ----------------
    def on_text(self, text):
        if self.active:
            self.q.put((time.time(), text))

    def _lines(self, seconds):
        """Yield (head, kv, text) of the board's lines for `seconds`; (None, None, None) about every 0.1 s without one."""
        end = time.time() + seconds
        while True:
            if self.cancel.is_set():
                raise Cancelled()
            left = end - time.time()
            if left <= 0:
                return
            try:
                _, text = self.q.get(timeout=min(0.1, left))
            except queue.Empty:
                yield None, None, None
                continue
            if text.startswith("@"):
                head, kv = linkmod.parse_kv(text)
                yield head, kv, text
            else:
                yield "#", {}, text

    def _flush(self):
        while not self.q.empty():
            try:
                self.q.get_nowait()
            except queue.Empty:
                break

    # ---------------- steps bookkeeping ----------------
    def _step(self, sid):
        return next(st for st in self.s["steps"] if st["id"] == sid)

    def _set(self, sid, status=None, detail=None, advice=None, items=None):
        with self.lock:
            st = self._step(sid)
            if status is not None:
                st["status"] = status
            if detail is not None:
                st["detail"] = detail
            if advice is not None:
                st["advice"] = advice
            if items is not None:
                st["items"] = items

    def _phase(self, p):
        with self.lock:
            self.s["phase"] = p

    # ---------------- control (POST /api/hwdiag) ----------------
    def start(self, b):
        with self.lock:
            if self.thread and self.thread.is_alive():
                raise RuntimeError("the hardware diagnose is already running")
        why = self._busy()
        if why:
            raise RuntimeError(why)
        port = str(b.get("port") or "").strip()
        ports = self.ports()
        if not port and ports:
            port = ports[0]["port"]
        if not port:
            raise RuntimeError("no Teensy found on USB: plug the Teensy's micro-USB cable into this PC "
                               "(a charge-only cable has no data wires)")
        if port == "sim" and not self.sim_link:
            raise RuntimeError("the simulator is not running")
        a = self.app
        s = self._blank()
        s.update(phase="running", port=port, started=time.time())
        # the radio link to go back to afterwards (and to test the bridge wires with): the one in use now, else the
        # one remembered in the settings
        lk = a.link
        if lk.want and lk.kind in ("wifi", "dongle") and not (self.sim_link and (lk.kind, lk.addr) == tuple(self.sim_link)):
            s["prev"] = {"kind": lk.kind, "addr": lk.addr}
        elif a.settings.get("last_kind") in ("wifi", "dongle") and a.settings.get("last_addr"):
            s["prev"] = {"kind": a.settings["last_kind"], "addr": a.settings["last_addr"]}
        with self.lock:
            self.s = s
        self.cancel = threading.Event()
        self.user = queue.Queue()
        self._flush()
        self.active = True
        self.thread = threading.Thread(target=self._run, args=(port, b), daemon=True, name="hwdiag")
        self.thread.start()
        a.log("info", f"hardware diagnose started on {'the simulator' if port == 'sim' else 'USB ' + port}", "diag")
        return {"ok": True}

    def action(self, b):
        act = b.get("action")
        if act == "start":
            return self.start(b)
        if act in ("run", "wiggle", "finish"):
            ph = self.s["phase"]
            if ph != "ready":
                raise RuntimeError("wait: a check is still running" if ph in ("running", "wiggle") else "no diagnose run is open")
            if act == "finish":
                self.user.put(("finish", None))
                return {"ok": True}
            sid = "wiggle" if act == "wiggle" else str(b.get("step") or self.s.get("next") or "")
            if sid not in [i for i, _ in STEPS]:
                raise ValueError("unknown check")
            if sid != "usb" and self._step("usb")["status"] not in ("pass", "warn"):
                raise RuntimeError("the Teensy does not answer on USB yet: run that check first")
            self._phase("wiggle" if sid == "wiggle" else "running")   # at once, so a second press is refused
            self.user.put(("run", sid))
            return {"ok": True}
        if act == "stop_wiggle":
            self.user.put(("stop", None))
            return {"ok": True}
        if act == "cancel":
            self.cancel.set()
            return {"ok": True}
        if act == "restore":
            return self.restore()
        if act == "reset":                                  # popup closed after a finished run: forget the result
            with self.lock:
                if self.s["phase"] in ("done", "error", "cancelled"):
                    self.s = self._blank()
            return {"ok": True}
        raise ValueError("unknown action")

    def restore(self):
        """Back to the radio link used before (the operator has moved the USB cable back to the power bank)."""
        prev = self.s.get("prev")
        if not prev:
            raise RuntimeError("no radio link is remembered: connect on the Connect page")
        if self.thread and self.thread.is_alive():
            raise RuntimeError("the diagnose is still running")
        self.app.connect(prev["kind"], prev["addr"], remember=False)
        with self.lock:
            self.s["restored"] = True
        return {"ok": True}

    # ---------------- the run ----------------
    def _next_pending(self):
        return next((st["id"] for st in self.s["steps"] if st["status"] == "pending"), None)

    def _run_step(self, sid, port):
        with self.lock:
            self.s["current"] = sid
        if sid == "usb":
            self._usb(port)
        elif sid == "firmware":
            self._firmware()
        elif sid == "sd":
            self._sd()
        elif sid == "scan":
            self.found = self._scan()
        elif sid == "stream":
            self._stream(self._found())
        elif sid == "power":
            self._power(self._found())
        elif sid == "bridge":
            self._bridge()
        elif sid == "wiggle":
            self._wiggle()
        with self.lock:
            self.s["current"] = None
            self.s["next"] = self._next_pending()
            self.s["phase"] = "ready"

    def _found(self):
        """IMUs to measure: those that answered the scan, or (scan not run) those the board reports running."""
        if self.found is not None:
            return self.found
        names = [p["name"] for p in parse_pods(self.app.info)]
        ok = self.app.stat.get("ok", "")
        return [n for i, n in enumerate(names) if ok[i:i + 1] == "1"]

    def _run(self, port, b):
        a = self.app
        try:
            self._run_step("usb", port)                     # the press of "Open the port" on the Connect USB page
            end = time.time() + IDLE_END_S
            while time.time() < end:                        # then one check per press, nothing by itself
                if self.cancel.is_set():
                    raise Cancelled()
                try:
                    act, sid = self.user.get(timeout=0.2)
                except queue.Empty:
                    continue
                if act == "finish":
                    break
                if act == "run":
                    self._set(sid, "running", "", "", [])
                    self._run_step(sid, port)
                    end = time.time() + IDLE_END_S
            for st in self.s["steps"]:
                if st["status"] == "pending":
                    self._set(st["id"], "skip", "not run")
            self._finish("done")
        except Cancelled:
            for st in self.s["steps"]:
                if st["status"] in ("pending", "running"):
                    self._set(st["id"], "skip", "cancelled")
            self._finish("cancelled")
        except Exception as e:  # noqa: BLE001 - a bug here must not leave the popup hanging
            with self.lock:
                self.s["error"] = f"{type(e).__name__}: {e}"
            a.log("error", f"hardware diagnose stopped: {e}", "diag")
            self._finish("error")
        finally:
            self.active = False

    def _finish(self, phase):
        a = self.app
        with self.lock:
            s = self.s
            s["verdict"] = worst(st["status"] for st in s["steps"]) if phase == "done" else None
            s["phase"] = phase
            s["wiggle"]["left_s"] = 0
            rep = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "port": s["port"], "result": phase, "verdict": s["verdict"],
                   "info": dict(a.info), "last_stat": {k: v for k, v in a.stat.items() if k != "t"},
                   "steps": s["steps"], "restarts": s["restarts"], "events": s["events"], "wiggle_runs": s["wiggle"]["runs"], "error": s["error"],
                   "thresholds": {"rate_min": RATE_MIN, "stream_s": STREAM_S, "sd_min_mb": SD_MIN_MB, "wiggle_s": WIGGLE_S}}
        try:
            os.makedirs(self.folder, exist_ok=True)
            fn = time.strftime("hwdiag_%Y%m%d_%H%M%S.json")
            with open(os.path.join(self.folder, fn), "w", encoding="utf-8") as f:
                json.dump(rep, f, indent=1)
            with self.lock:
                self.s["report"] = "hw_diag/" + fn
        except OSError as e:
            a.log("warn", f"hardware diagnose: the report could not be saved ({e})", "diag")
        bad = [st["title"] for st in self.s["steps"] if st["status"] == "fail"]
        a.log("warn" if bad or phase != "done" else "info",
              "hardware diagnose " + ("cancelled" if phase == "cancelled" else "stopped by an error" if phase == "error" else
                                      ("failed: " + "; ".join(bad) if bad else f"finished: {self.s['verdict']}"))
              + (f" -> {self.s['report']}" if self.s["report"] else ""), "diag")

    # ---- restarts ----
    def _restarted(self, what, why, ok):
        """Note a restart the diagnose did itself; returns the item for the step's list."""
        text = f"{what} restarted by the diagnose ({why}): " + ("that cured it" if ok else "no change")
        with self.lock:
            self.s["restarts"].append({"what": what, "why": why, "cured": bool(ok), "t": round(time.time() - (self.s["started"] or time.time()), 1)})
        self.app.log("warn", "hardware diagnose: " + text, "diag")
        return {"name": f"{what} restart", "status": "warn", "text": text}

    def _reboot_teensy(self, seconds=30):
        """"#!T": restart the Teensy (the '!' also while it records by itself). True when its "@info" is back. On USB the
        port disappears for a moment; the link opens it again by itself."""
        a = self.app
        self._flush()
        a.link.send("#!T")
        went = False                                        # an "@info" counts only after the restart was seen
        for head, kv, text in self._lines(seconds):
            went |= (not a.link.connected or (head == "reset" and kv.get("what") == "teensy")
                     or (head == "#" and text.startswith("# Teensy 4.1 IMU logger")))
            if went and head == "info" and kv.get("ver"):
                for _h, _k, _t in self._lines(1.0):         # let the start-up lines pass
                    pass
                return True
        return False

    # ---- 1 usb ----
    def _usb(self, port):
        a = self.app
        self._set("usb", "running", "opening the port")
        kind, addr = self.sim_link if port == "sim" else ("usb", port)
        lk = a.link
        if not (lk.connected and lk.kind == kind and lk.addr == addr and a.info.get("ver")):
            try:
                a.connect(kind, addr, remember=False)
            except Exception as e:  # noqa: BLE001
                self._set("usb", "fail", str(e))
                return False
        end = time.time() + 10
        while time.time() < end and not (a.link.connected and a.info.get("ver")):
            if self.cancel.is_set():
                raise Cancelled()
            time.sleep(0.1)
        if a.link.connected and a.info.get("ver"):
            self._set("usb", "pass", f"{'simulator' if port == 'sim' else port}: {a.info.get('fw', '?')} {a.info.get('ver')} answers")
            self._flush()
            return True
        if a.link.connected:                                # the port is open but the sketch is silent: restart it once
            self._set("usb", "running", "no answer in 10 s: restarting the Teensy")
            ok = self._reboot_teensy() and a.info.get("ver")
            item = self._restarted("Teensy", "silent on USB", ok)
            if ok:
                self._set("usb", "warn", f"{port}: {a.info.get('fw', '?')} {a.info.get('ver')} answers, but only after a restart",
                          "The Teensy was running but did not answer until it was restarted. If this repeats, note what was "
                          "done before (the log of the Connect page).", [item])
                self._flush()
                return True
            self._set("usb", "fail", f"{port} opened, but the Teensy sent no \"@info\" in 10 s, also not after a restart command",
                      "Is this the Teensy's port? Is the sketch teensy_imu_wifi on it (USB Type \"Serial\")? "
                      "Unplug and replug the USB cable and run again.")
        else:
            self._set("usb", "fail", f"{port} could not be opened: {a.link.error or 'no answer'}",
                      "Close every other program that has the port open (Arduino Serial Monitor, Teensy Loader's "
                      "serial window). Use a USB cable with data wires. Then run again.")
        return False

    # ---- 2 firmware ----
    def _firmware(self):
        a, info = self.app, self.app.info
        self._set("firmware", "running")
        items, adv = [], []
        ver, repo = info.get("ver", ""), repo_fw_version()
        if info.get("fw") == "sim_board":
            items.append({"name": "version", "status": "pass", "text": f"simulator {ver} (not compared with the sketch)"})
        elif not repo:
            items.append({"name": "version", "status": "warn", "text": f"{ver}; the sketch in this folder was not found, so not compared"})
        elif ver_tuple(ver) < ver_tuple(repo):
            items.append({"name": "version", "status": "warn", "text": f"{ver} on the Teensy, {repo} in this folder"})
            adv.append(f"Upload firmware {repo} (firmware/teensy_imu_wifi) to the Teensy: the merged sketch changes nothing "
                       "until it is flashed." + (" Firmware 2.7 is needed for the fault location in the wiggle test."
                                                  if ver_tuple(ver) < (2, 7) else ""))
        else:
            items.append({"name": "version", "status": "pass", "text": f"{ver}" + (f" (this folder: {repo})" if ver != repo else "")})
        srsr = a._srsr_text()
        if srsr:
            wdog = False
            try:
                wdog = bool(int(info.get("srsr"), 16) >> 7 & 1)
            except (TypeError, ValueError):
                pass
            items.append({"name": "last start", "status": "warn" if wdog else "pass", "text": srsr})
            if wdog:
                adv.append("The Teensy was last restarted by its watchdog (the loop had stopped).")
        bb = parse_pairs(info.get("boot_bus"))
        for bus in ("A", "B"):
            v = bb.get(bus)
            if v is None:
                continue
            if v == "-":
                items.append({"name": f"bus {bus} at power-up", "status": "pass", "text": "idle (SDA high)"})
            elif v.endswith("+"):
                items.append({"name": f"bus {bus} at power-up", "status": "warn",
                              "text": f"SDA was held low, freed after {v[:-1]} SCL clocks"})
            else:
                items.append({"name": f"bus {bus} at power-up", "status": "fail", "text": f"SDA / SCL stuck low ({v})"})
                adv.append(f"Bus {bus} was stuck low at power-up: a short between SDA / SCL and GND, or a device holding the "
                           f"line ({BUS_PINS[bus]}).")
        wires = (f"reset wires set in the firmware: IMU RST {info.get('imu_rst', '?')}, mux RST {info.get('mux_rst', '?')}, "
                 f"bus power switches {info.get('bus_pwr', '?')} (1 = set; whether the wire is really there is tested "
                 "only for the power switches)")
        self._set("firmware", worst(i["status"] for i in items), wires, " ".join(adv), items)

    # ---- 3 sd ----
    def _sd(self):
        self._set("sd", "running", "waiting for the status line")
        st = None
        for head, kv, _ in self._lines(4):
            if head == "stat":
                st = kv
                break
        if st is None:
            return self._set("sd", "warn", "no \"@stat\" line in 4 s")
        sd = st.get("sd")
        if sd == "off":
            return self._set("sd", "skip", "the firmware was built without the SD card (USE_SD 0)")
        if sd != "ok":
            return self._set("sd", "fail", f"the Teensy reports sd={sd}",
                             "Push the microSD card in until it clicks; try another card (FAT32 or exFAT). The Teensy "
                             "looks for the card at power-up only: replug USB after changing it.")
        free = st.get("free_mb")
        low = str(free).isdigit() and int(free) < SD_MIN_MB
        self._set("sd", "warn" if low else "pass",
                  f"card found, {free} MB free, last file {st.get('file', '-')} (no test file is written)",
                  "Little space left on the card: copy the recordings off and delete them." if low else "")

    # ---- 4 scan ----
    def _scan(self):
        """Returns the names of the IMUs that answered."""
        a = self.app
        pods = parse_pods(a.info)
        self._set("scan", "running", "scanning both muxes (the IMUs stop for a moment)")

        def do_scan():
            self._flush()
            a.link.send("k")
            scans, rec = {}, False
            for head, kv, text in self._lines(8):
                if head == "scan" and kv.get("bus"):
                    scans[kv["bus"]] = kv
                    if len(scans) == 2:
                        break
                elif head == "#" and "scan: not while recording" in text:
                    rec = True
                    break
            return scans, rec
        scans, rec = do_scan()
        items = []
        if not scans and rec:                               # the board records by itself (left from before): end that
            a.link.send("E")
            for _ in self._lines(1.5):
                pass
            scans, rec = do_scan()
            items.append({"name": "board recording", "status": "warn", "text": "the board was recording without the GUI; ended ('E')"
                          + ("" if scans else ", still no scan")})
        if not scans:                                       # still nothing: restart the Teensy once and scan again
            self._set("scan", "running", "no answer to the scan: restarting the Teensy")
            if self._reboot_teensy():
                scans, rec = do_scan()
            items.append(self._restarted("Teensy", "no answer to the scan", bool(scans)))
        if not scans:
            self._set("scan", "warn", "the Teensy did not answer the scan command ('k'), also not after a restart",
                      "The firmware may be too old for the scan command; upload the sketch of this folder.", items)
            return [p["name"] for p in pods if a.stat.get("ok", "")[pods.index(p):pods.index(p) + 1] == "1"]
        adv, found = [], []
        for bus in ("A", "B"):
            kv = scans.get(bus)
            mine = [p for p in pods if p["bus"] == bus]
            unused = all(p["name"] in a.excluded for p in mine) if mine else True
            if kv is None:
                items.append({"name": f"mux {bus}", "status": "warn", "text": "no scan line"})
                continue
            if kv.get("mux") != "ok":
                items.append({"name": f"mux {bus}", "status": "skip" if unused else "fail", "text": "does not answer at 0x70"
                              + (" (all its IMUs are excluded)" if unused else "")})
                if not unused:
                    adv.append(f"Mux {bus} does not answer: the fault is between the Teensy and mux {bus}. Check the lead "
                               f"and its plug at the mux IN socket, and the solder joints at Teensy {BUS_PINS[bus]}"
                               + (f", and power switch {bus}" if self._has_pwr(bus) else "") + ".")
                for p in mine:
                    items.append({"name": p["name"], "status": "skip", "text": f"behind mux {bus}: not reachable"})
                continue
            items.append({"name": f"mux {bus}", "status": "pass", "text": "answers at 0x70"})
            for p in mine:
                v, ex = kv.get("ch" + p["ch"], "-"), p["name"] in a.excluded
                where = f"mux {bus} ch{p['ch']}"
                if v == "switch-failed":
                    items.append({"name": p["name"], "status": "skip" if ex else "fail", "text": f"{where}: the mux did not switch to this channel"})
                    if not ex:
                        adv.append(f"Mux {bus} did not switch to channel {p['ch']}: the mux board itself, or its supply.")
                elif any(x in v.split("+") for x in ("4A", "4B")):
                    found.append(p["name"])
                    items.append({"name": p["name"], "status": "pass", "text": f"{where}: BNO085 at 0x{v}"})
                else:
                    items.append({"name": p["name"], "status": "skip" if ex else "fail",
                                  "text": f"{where}: " + ("nothing answers" if v == "-" else f"no BNO085 (found 0x{v})")
                                  + (" (excluded)" if ex else "")})
                    if not ex:
                        adv.append(f"{p['name']} does not answer: check the cable {where} -> {p['name']} (both plugs fully "
                                   "in), or swap it with a neighbour's cable to see whether the fault follows the cable.")
            used = {p["ch"] for p in mine}
            extra = [f"ch{c}: 0x{kv['ch' + c]}" for c in "0123" if c not in used and kv.get("ch" + c, "-") not in ("-", "switch-failed")]
            if extra:
                items.append({"name": f"mux {bus} other channels", "status": "warn", "text": "a device answers on " + ", ".join(extra)})
                adv.append(f"A device answers on a channel of mux {bus} that the firmware does not use: an IMU cable is in the wrong socket.")
        self._set("scan", worst(i["status"] for i in items), "", " ".join(adv), items)
        return found

    def _has_pwr(self, bus):
        bp = str(self.app.info.get("bus_pwr", ""))
        k = "AB".index(bus)
        return len(bp) > k and bp[k] == "1"

    # ---- 5 stream ----
    def _stream(self, found):
        a = self.app
        pods = parse_pods(a.info)
        names = [p["name"] for p in pods]
        want = [n for n in found if n not in a.excluded]
        if not want:
            return self._set("stream", "skip", "no IMU answered the scan")
        self._set("stream", "running", "waiting for the IMUs to start again after the scan")

        def all_running(seconds):
            for head, kv, _ in self._lines(seconds):
                if head == "stat":
                    ok = kv.get("ok", "")
                    if all(ok[names.index(n):names.index(n) + 1] == "1" for n in want):
                        return kv
            return None
        base, pre = all_running(25), []
        if base is None:                                    # an IMU answers on I2C but does not start: restart the Teensy once
            self._set("stream", "running", "not every IMU started: restarting the Teensy")
            base = all_running(25) if self._reboot_teensy() else None
            pre.append(self._restarted("Teensy", "not every IMU started after the scan", base is not None))
        if base is None:
            ok = a.stat.get("ok", "")
            dead = [n for n in want if ok[names.index(n):names.index(n) + 1] != "1"]
            items = pre + [{"name": n, "status": "fail" if n in dead else "pass",
                            "text": "answers on I2C but does not start streaming" if n in dead else "streaming"} for n in want]
            return self._set("stream", "fail", "not every IMU started within 25 s of the scan, also not after a Teensy restart",
                             "An IMU that answers but does not stream: unplug and replug its cable (this power-cycles the "
                             "IMU) and run again.", items)
        self._set("stream", "running", f"measuring for {STREAM_S} s")
        stats = []
        for head, kv, _ in self._lines(STREAM_S + 3):
            if head == "stat":
                stats.append(kv)
                if len(stats) >= STREAM_S:
                    break
        if not stats:
            return self._set("stream", "warn", "no status lines during the measurement")
        expect = 1e6 / int(a.info.get("frame_us") or 10000)
        items, adv = list(pre), []
        for n in want:
            hz = [float(parse_pairs(s.get("hz")).get(n, 0) or 0) for s in stats]
            lo = min(hz)
            bad = lo < RATE_MIN * expect
            items.append({"name": n, "status": "fail" if bad else "pass", "text": f"{lo:.0f} Hz lowest of {len(hz)} s (frame rate {expect:.0f} Hz)"})
            if bad:
                adv.append(f"{n} reports too slowly: its cable or plug (errors make the bus retry), or the IMU itself.")

        def nums(s, key):
            return [int(x) if x.lstrip("-").isdigit() else 0 for x in str(s.get(key, "0")).split(",")]
        e0, e1 = nums(base, "i2c_err"), nums(stats[-1], "i2c_err")
        for k, bus in enumerate("AB"):
            if k < len(e0) and k < len(e1):
                d = e1[k] - e0[k]
                items.append({"name": f"bus {bus} I2C errors", "status": "warn" if d > 0 else "pass", "text": f"{d} in {len(stats)} s"})
                if d > 0:
                    adv.append(f"Bus {bus} had I2C errors while nothing was touched: a marginal contact or too long a cable "
                               f"on bus {bus}. The wiggle test shows which one.")
        m = nums(stats[-1], "missed")[0] - nums(base, "missed")[0]
        items.append({"name": "missed frame ticks", "status": "warn" if m > 0 else "pass", "text": str(m)})
        vmin = parse_pairs(stats[-1].get("vmin"))
        if any(v != "-" for v in vmin.values()):
            items.append({"name": "mux supply", "status": "pass", "text": ", ".join(f"{b}: {v} mV" for b, v in vmin.items() if v != "-")
                          + " lowest in the last second"})
        self._set("stream", worst(i["status"] for i in items), "", " ".join(adv), items)

    # ---- 6 power switches ----
    def _power(self, found):
        a = self.app
        pods = parse_pods(a.info)
        items, adv = [], []
        self._set("power", "running")
        for bus in ("A", "B"):
            mine = [p["name"] for p in pods if p["bus"] == bus and p["name"] in found and p["name"] not in a.excluded]
            if not self._has_pwr(bus):
                items.append({"name": f"switch {bus}", "status": "skip", "text": "no power switch set in the firmware"})
                continue
            if not mine:
                items.append({"name": f"switch {bus}", "status": "skip", "text": "no IMU answers on this bus, so nothing to see"})
                continue
            self._set("power", "running", f"power-cycling bus {bus}", items=list(items))
            self._flush()
            a.link.send("#P" + bus.lower())
            off = on = refused = False
            back, cause, done_t = set(), {}, None
            for head, kv, _ in self._lines(25):
                if head == "reset" and kv.get("what") == "pwr" and kv.get("target") == bus:
                    off |= kv.get("event") == "off"
                    on |= kv.get("event") == "on"
                    if kv.get("event") == "refused":
                        refused = kv.get("why", "refused")
                        break
                elif head == "pod" and on and kv.get("state") == "ok" and (kv.get("_") or [""])[0] in mine:
                    back.add(kv["_"][0])
                elif head == "imuid" and (kv.get("_") or [""])[0] in mine:
                    cause[kv["_"][0]] = int(kv.get("cause", 0) or 0)
                if on and len(back) == len(mine) and done_t is None:
                    done_t = time.time()
                if done_t and (len(cause) == len(mine) or time.time() - done_t > 2):   # "@imuid" follows the start
                    break
            name = f"switch {bus}"
            if refused:
                items.append({"name": name, "status": "skip", "text": f"the Teensy refused the power cycle ({refused})"})
            elif not (off and on):
                items.append({"name": name, "status": "fail", "text": "no answer to the power-cycle command"})
            elif len(back) < len(mine):
                gone = [n for n in mine if n not in back]
                items.append({"name": name, "status": "fail", "text": f"after the power cycle {', '.join(gone)} did not start again in 25 s"})
                adv.append(f"Bus {bus} did not come back after its power cycle: power switch {bus} (the MOSFET, its gate "
                           "resistor and solder joints) may not switch on again cleanly.")
            else:
                # The reset cause is shown, not judged: on 2026-12-11 the IMUs of the lab board reported "internal reset"
                # after the whole module had lost its 5 V, because the firmware sends each IMU a reset command when it
                # starts it. So the cause cannot tell a real power cut from a switch that did nothing.
                said = ", ".join(f"{n}: {CAUSES.get(c, c)}" for n, c in sorted(cause.items()))
                items.append({"name": name, "status": "pass", "text": f"cycled, {', '.join(mine)} started again"
                              + (f" (reset cause {said})" if said else "") + "; that the supply really dropped is not measured here"})
        self._set("power", worst(i["status"] for i in items), "", " ".join(adv), items)

    # ---- 7 bridge wires ----
    def _bridge(self):
        a = self.app
        prev = self.s.get("prev")
        if self.s["port"] == "sim":
            return self._set("bridge", "skip", "not tested on the simulator (it accepts one connection)")
        if not prev:
            return self._set("bridge", "skip", "no radio link is remembered: connect once over WiFi or the dongle, then run again")
        self._set("bridge", "running", f"second connection over {prev['kind']} {prev['addr']}")
        got = {"text": 0, "bridge": 0}
        lk = self.link_factory(on_frame=lambda f: None, on_text=lambda t: got.__setitem__("text", got["text"] + 1),
                               on_bridge=lambda t: got.__setitem__("bridge", got["bridge"] + 1))
        dongle = prev["kind"] == "dongle"

        def pong_rx(seconds):
            self._flush()
            a.link.send("p")
            for head, kv, _ in self._lines(seconds):
                if head == "pong" and str(kv.get("rx", "")).isdigit():
                    return int(kv["rx"])
            return None

        def wait_up(seconds):
            end = time.time() + seconds
            while time.time() < end and not lk.connected:
                if self.cancel.is_set():
                    raise Cancelled()
                time.sleep(0.1)
            return lk.connected

        def probe():
            """(anything arrives, the Teensy's lines arrive, packets the Teensy got from the bridge or None)"""
            got.update(text=0, bridge=0)
            rx0 = pong_rx(3)
            for _ in self._lines(3):                         # the Teensy sends "@stat" every second
                if got["text"] and got["bridge"]:
                    break
            lk.send("p")
            for _ in self._lines(1.0):
                pass
            rx1 = pong_rx(3)
            return got["bridge"] > 0 or got["text"] > 0, got["text"] > 0, (None if rx0 is None or rx1 is None else rx1 - rx0)
        pre = []
        try:
            lk.connect(prev["kind"], prev["addr"])
            if not wait_up(8):
                # WiFi: a bridge that is not reached cannot be told to restart. Dongle: its COM port did not open.
                return self._set("bridge", "warn", f"the bridge was not reached over {prev['kind']} {prev['addr']}: {lk.error or 'no connection'}",
                                 ("Is the dongle plugged in? " if dongle else "Is the XIAO powered (5 V from Teensy VIN) and on the lab "
                                  "network? It could not be restarted from here because it does not answer; unplugging the USB cable "
                                  "for a few seconds restarts the whole module. ") + "Without the radio link the two serial wires "
                                 "cannot be tested.")
            alive, tx, drx = probe()
            if dongle and not alive:                         # nothing through the dongle: restart the dongle, then look again
                self._set("bridge", "running", "nothing arrives through the dongle: restarting the dongle")
                lk.send_dongle("restart")
                for _ in self._lines(6):
                    pass
                wait_up(8)
                alive, tx, drx = probe()
                pre.append(self._restarted("dongle", "nothing arrived through it", alive))
            if alive and not (tx and drx):                   # the bridge answers but a serial wire seems dead: restart the bridge
                self._set("bridge", "running", "restarting the bridge")
                lk.send_bridge("restart")
                for _ in self._lines(5):
                    pass
                wait_up(15)
                for _ in self._lines(2):
                    pass
                alive, tx, drx = probe()
                pre.append(self._restarted("bridge", "its serial wires to the Teensy did not pass data", bool(alive and tx and drx)))
        finally:
            lk.close()
        items, adv = list(pre), []
        if not alive:
            return self._set("bridge", "warn", "connected, but neither the bridge nor the Teensy sent anything",
                             "Over the dongle: is the bridge paired and in range? Then run again.", items)
        items.append({"name": "Teensy TX2 (pin 8) -> XIAO", "status": "pass" if tx else "fail",
                      "text": "the Teensy's lines arrive through the bridge" if tx else "the bridge answers, the Teensy's lines do not arrive"})
        if not tx:
            adv.append("Check the wire Teensy pin 8 (TX2) -> XIAO RX (D7) and the common GND.")
        if drx is None:
            items.append({"name": "XIAO -> Teensy RX2 (pin 7)", "status": "warn", "text": "no \"@pong\" answer on USB, not tested"})
        else:
            items.append({"name": "XIAO -> Teensy RX2 (pin 7)", "status": "pass" if drx > 0 else "fail",
                          "text": f"commands sent through the bridge reach the Teensy ({drx} packets)" if drx > 0
                          else "commands sent through the bridge do not reach the Teensy"})
            if drx <= 0:
                adv.append("Check the wire XIAO TX (D6) -> Teensy pin 7 (RX2).")
        self._set("bridge", worst(i["status"] for i in items), f"through {prev['kind']} {prev['addr']}", " ".join(adv), items)

    # ---- 8 wiggle ----
    def _event(self, t0, text, part="", level="fail"):
        with self.lock:
            self.s["events"].append({"t": round(time.time() - t0, 1), "run": self.s["wiggle"]["runs"], "text": text,
                                     "part": part, "level": level})

    def _wiggle(self):
        a = self.app
        pods = {p["name"]: p for p in parse_pods(a.info)}
        with self.lock:
            self.s["wiggle"].update(runs=self.s["wiggle"]["runs"] + 1, left_s=WIGGLE_S, total_s=WIGGLE_S)
            n0 = len(self.s["events"])
        self._set("wiggle", "running", f"watching for {WIGGLE_S} s")
        self._flush()
        t0, last, was_up, parts = time.time(), None, True, {}

        def hit(part):
            parts[part] = parts.get(part, 0) + 1

        def nums(s, key):
            return [int(x) if x.lstrip("-").isdigit() else 0 for x in str(s.get(key, "0")).split(",")]
        for head, kv, text in self._lines(WIGGLE_S):
            with self.lock:
                self.s["wiggle"]["left_s"] = max(0, round(WIGGLE_S - (time.time() - t0)))
            try:
                if self.user.get_nowait()[0] == "stop":
                    break
            except queue.Empty:
                pass
            up = a.link.connected
            if was_up and not up:
                self._event(t0, "the USB connection to the Teensy dropped", "the USB cable or the Teensy's micro-USB socket")
                hit("USB cable / socket")
            was_up = up
            if head is None:
                continue
            name = (kv.get("_") or [""])[0] if kv else ""
            p = pods.get(name)
            if head == "pod" and p and kv.get("state") == "lost":
                self._event(t0, f"{name} stopped ({kv.get('why', 'no reason given')})", f"bus {p['bus']}", "warn")
            elif head == "pod" and p and kv.get("state") in ("nomux", "noimu"):
                part = (f"Teensy -> mux {p['bus']} lead" if kv["state"] == "nomux" else f"cable mux {p['bus']} ch{p['ch']} -> {name}")
                self._event(t0, f"{name}: " + ("mux does not answer" if kv["state"] == "nomux" else "no IMU behind its channel"), part)
                hit(part)
            elif head == "pod" and p and kv.get("state") == "ok" and "kept" in kv:
                nomux, noimu = int(kv.get("nomux", 0) or 0), int(kv.get("noimu", 0) or 0)
                if nomux or noimu:
                    part = (f"Teensy -> mux {p['bus']} lead ({BUS_PINS[p['bus']]})" if nomux >= noimu
                            else f"cable mux {p['bus']} ch{p['ch']} -> {name}")
                    why = (f"mux {p['bus']} did not answer {nomux}x" if nomux >= noimu else f"the mux answered, {name} did not {noimu}x")
                else:
                    part, why = f"bus {p['bus']} (location not reported: firmware 2.7 needed)", "no location reported"
                self._event(t0, f"{name} back after {kv.get('down_ms', '?')} ms, heading "
                            + ("kept" if kv.get("kept") == "1" else f"lost (reset by {kv.get('reset', '?')})") + f": {why}", part)
                hit(part)
            elif head == "imuid" and p and kv.get("cause") == "1":
                self._event(t0, f"{name} had a power-on reset: its 3.3 V dropped out", f"supply of {name} (bus {p['bus']})")
            elif head == "vdip":
                self._event(t0, f"supply of mux {kv.get('bus')} dipped to {kv.get('min_mv')} mV for {kv.get('ms')} ms",
                            f"Teensy -> mux {kv.get('bus')} lead (3.3 V / GND)")
                hit(f"Teensy -> mux {kv.get('bus')} lead (3.3 V / GND)")
            elif head == "stat":
                if last is not None:
                    e0, e1 = nums(last, "i2c_err"), nums(kv, "i2c_err")
                    for k, bus in enumerate("AB"):
                        if k < len(e0) and k < len(e1) and e1[k] > e0[k]:
                            self._event(t0, f"bus {bus}: {e1[k] - e0[k]} I2C errors in this second", f"bus {bus}", "warn")
                            hit(f"bus {bus} (I2C errors)")
                    if float(kv.get("up_s", 0) or 0) < float(last.get("up_s", 0) or 0):
                        self._event(t0, "the Teensy restarted", "the Teensy's 5 V supply (USB cable) or a short on 3.3 V")
                        hit("Teensy supply")
                last = kv
            elif head == "#" and text.startswith("# Teensy 4.1 IMU logger"):
                self._event(t0, "the Teensy restarted", "the Teensy's 5 V supply (USB cable) or a short on 3.3 V")
                hit("Teensy supply")
        with self.lock:
            self.s["wiggle"]["left_s"] = 0
            new = len(self.s["events"]) - n0
            total = len(self.s["events"])
        if not new and not total:
            self._set("wiggle", "pass", f"no loss, no I2C error and no restart in {self.s['wiggle']['runs']} run(s)")
        elif not new:
            self._set("wiggle", "fail", "nothing in this run, but earlier runs had faults (see the list)")
        else:
            top = sorted(parts.items(), key=lambda kv_: -kv_[1])
            self._set("wiggle", "fail", f"{new} event(s) in this run",
                      ("Look first at: " + "; ".join(f"{p} ({n}x)" for p, n in top[:3]) + ". " if top else "")
                      + "Wiggle one cable at a time and run again to narrow it down; a fault that follows a cable when it is "
                      "swapped is the cable, one that stays is the socket or the solder joint.")
