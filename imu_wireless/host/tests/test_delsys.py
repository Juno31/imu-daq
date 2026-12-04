"""Delsys Trigno EMG with the recordings (delsys.py), end to end on the PC side, with the simulated Trigno SDK server
(sim_delsys.py) and the fake board of test_extras.py. Validation criteria D1-D6 of the EMG feature:

  D1  order: EMG data is arriving before the board is told to start; the board is stopped before the EMG
  D2  events.csv: emg_start_sent / _ack / _first_data and emg_stop_sent / _ack, with PC time, IMU frame and board time
  D3  data: emg.csv / emg_aux.csv hold every sample the server sent between START and STOP, each value exact, in
      order, whatever the TCP chunking (the simulator cuts blocks mid-sample); AUX columns only for active sensors
  D4  failures: no SDK server / START refused / no data after START never stop or spoil the IMU recording;
      "Require EMG" refuses to start instead (no board start, no folder left behind)
  D5  sync window: emg.json emg_t0_window contains the simulator's true sample-0 time, with and without link latency,
      and its width is within latency + one frame interval (13.5 ms)
  D6  the IMU recording itself is unchanged (all frames, none missing); jig trials never start the EMG
  D9  file names: the Settings pattern ({trial} {subject} {task} {date} {trialno}) names the EMG files, Save AUX /
      Save timing off leave those out, columns "all" keeps 16 EMG columns (default: active sensors), emg.json lists them
  D10 live view: streams between trials (5 ms min/max/sum-of-squares bins, nothing written); a trial joins the
      stream without a new START, starts on a whole sample with exact values and a valid sync window; Stop keeps the
      stream, Live view off sends STOP
  D11 Trigno Control Utility from the GUI: with nothing on the command port of this PC, Connect starts the utility
      (setting tcu_path) once and connects when it answers; a trial's Start and the start-up connect wait for the same
      connect; no start when the path is missing, the host is another PC, or "Start the utility" is off; a clear
      error when it never answers
  D12 sensor watch: between trials the paired / active state of every slot is re-read (a sensor switched off, a
      sensor paired later), not while the base streams; a closed utility is noticed and shown as disconnected
  D13 sampling rates: a sensor's mode (SETMODE) is set, kept in the settings and set again on Connect after the sensor
      lost it; its channels' native rates are read back; "sensors' own rate" (backwards compatibility off) records at
      the fastest sensor's rate (2148.1 Hz in mode 40) with t_s and the PC-clock rate agreeing; fixed stays 2000 Hz;
      the GUI takes master back when another program holds it (START refused "CONNECTION NOT MASTER" otherwise)
  D8  tools/emg_sync.py: on a synthetic trial with a known IMU <-> EMG offset and a tap in both, the tap offset is
      within the tap accuracy (10 ms + 3.4 ms) of the truth and inside the timestamp window (error_ms 0)

    python -m unittest discover -s host/tests -v        (from imu_wireless/; standard library only)
"""
import csv
import json
import os
import shutil
import sys
import tempfile
import time
import unittest

HOST = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HOST)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import server  # noqa: E402
import sim_delsys  # noqa: E402
from test_extras import INFO  # noqa: E402
from test_gopro import TimedBoard  # noqa: E402


class EmgWithRecordings(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="imu_emg_test_")
        self._settings = server.SETTINGS_FILE
        server.SETTINGS_FILE = os.path.join(self.tmp, "settings.json")
        self.app = server.App(os.path.join(self.tmp, "data"))
        self.board = TimedBoard(self.app)
        self.app.link.send = self.board.send
        self.app.link.connected = True
        self.app.link.kind, self.app.link.addr = "wifi", "test:3333"
        self.board.text(INFO)
        self.app.settings["record_extras"] = False
        self.sim = None

    def tearDown(self):
        self.app.emg.shutdown()
        if self.sim:
            self.sim.close()
        server.SETTINGS_FILE = self._settings
        shutil.rmtree(self.tmp, ignore_errors=True)

    def use_sim(self, **kw):
        self.sim = sim_delsys.SimTrigno(pattern=True, **kw)
        self.app.emg.ports = self.sim.ports
        self.app.emg.set_cfg({"enabled": True, "host": "127.0.0.1", "names": {"1": "ESL", "2": "ESR"}})
        self.app.emg.connect()

    def record(self, frames=50, secs=0.8, body=None):
        self.board.stream(20)
        r = self.app.start(dict({"date": "261203", "subject": "E01", "task": "flexion", "trial": 1}, **(body or {})))
        self.board.stream(frames)
        time.sleep(secs)
        self.app.stop()
        self.board.stream(10)
        return os.path.join(self.app.data_dir, r["rel"]), r

    def events(self, d):
        with open(os.path.join(d, "events.csv"), newline="", encoding="utf-8") as f:
            return list(csv.DictReader(f))

    def imu_ok(self, d, frames=50):
        summ = json.load(open(os.path.join(d, "summary.json")))
        self.assertEqual(summ["frames"], frames)
        self.assertEqual(summ["missing"], 0)

    def cmd_time(self, name):
        return [t for t, c in self.sim.commands if c == name]

    # ---------------- D1 D2 D3 D5 D6 ----------------
    def test_order_events_data_sync(self):
        self.use_sim()
        d, r = self.record()
        self.assertTrue(r["emg"])
        meta = json.load(open(os.path.join(d, "emg.json")))
        # D1
        self.assertLess(meta["start"]["t_first_emg"], self.board.times["S"], "the board started before EMG data arrived")
        self.assertGreater(self.cmd_time("STOP")[0] - self.board.times["E"], server.EMG_TAIL_S - 0.01,
                           "the EMG must keep recording a little after the board stopped")
        # D2
        ev = {e["kind"]: e for e in self.events(d)}
        for k in ("emg_start_sent", "emg_start_ack", "emg_start_first_data", "emg_stop_sent", "emg_stop_ack"):
            self.assertIn(k, ev)
            self.assertTrue(ev[k]["frame"] != "" and ev[k]["t_us"] != "", f"{k} has no IMU frame / board time")
        self.assertLessEqual(int(ev["emg_start_first_data"]["frame"]), 19)
        self.assertGreaterEqual(int(ev["emg_stop_sent"]["frame"]), 69)
        # D3: every sample, every value, in order
        self.assertEqual(meta["samples"]["emg"], self.sim.k_emg)
        self.assertEqual(meta["samples"]["aux"], self.sim.k_aux)
        with open(os.path.join(d, "emg.csv"), newline="") as f:
            rows = list(csv.reader(f))
        self.assertEqual(rows[0], ["sample", "t_s", "ESL_emg", "ESR_emg", "S3_emg", "S4_emg"], "active sensors only")
        self.assertEqual(len(rows) - 1, self.sim.k_emg)
        for i, row in enumerate(rows[1:]):
            self.assertEqual(int(row[0]), i)
            self.assertAlmostEqual(float(row[1]), i / 2000.0, places=6)
            for col, c in enumerate((1, 2, 3, 4)):
                self.assertEqual(float(row[2 + col]), (i % 65536) + c / 16, f"sample {i} channel {c}")
        with open(os.path.join(d, "emg_aux.csv"), newline="") as f:
            rows = list(csv.reader(f))
        self.assertEqual(len(rows[0]), 2 + 4 * 9, "AUX columns of the 4 active sensors only")
        self.assertEqual(rows[0][2], "ESL_aux1")
        self.assertEqual(len(rows) - 1, self.sim.k_aux)
        for i, row in enumerate(rows[1:]):
            for col, (s, j) in enumerate((s, j) for s in (1, 2, 3, 4) for j in range(9)):
                self.assertEqual(float(row[2 + col]), (i % 65536) + ((s - 1) * 9 + j) / 256)
        # D5
        lo, hi = meta["sync"]["emg_t0_window"]
        self.assertLessEqual(lo, self.sim.t_sample0)
        self.assertGreaterEqual(hi, self.sim.t_sample0)
        self.assertLess(hi - lo, 0.0135 + 0.01)
        # D6
        self.imu_ok(d)
        sess = json.load(open(os.path.join(d, "session.json")))
        self.assertEqual(sess["emg"]["sensors"], [1, 2, 3, 4])

    def test_sync_window_with_latency(self):
        self.use_sim(latency_s=0.04)
        d, _ = self.record()
        meta = json.load(open(os.path.join(d, "emg.json")))
        lo, hi = meta["sync"]["emg_t0_window"]
        self.assertTrue(lo <= self.sim.t_sample0 <= hi)
        self.assertLess(hi - lo, 0.04 + 0.0135 + 0.01)
        self.assertGreater(hi - lo, 0.035, "a 40 ms link latency must show in the window width")

    def test_slow_start_answer_and_no_sensors(self):
        """As TCU 3.5.9: START / STOP answered ~2 s late, MAX SAMPLES 0 without sensors (rates from the guide)."""
        self.use_sim(start_delay_s=1.5, paired=())
        self.assertEqual(self.app.emg.rates["emg_hz"], 2000.0)
        self.assertIn("guide", self.app.emg.rates["rate_source"])
        d, r = self.record(secs=0.5)
        self.assertTrue(r["emg"])
        meta = json.load(open(os.path.join(d, "emg.json")))
        lo, hi = meta["sync"]["emg_t0_window"]
        self.assertTrue(lo <= self.sim.t_sample0 <= hi)
        self.assertGreater(hi - lo, 1.4, "the window must include the slow START answer")
        self.assertEqual(meta["samples"]["emg"], self.sim.k_emg)
        self.assertLess(self.board.times["E"], self.cmd_time("STOP")[0])
        self.imu_ok(d)

    def test_file_name_pattern_and_options(self):
        """D9: the file-name pattern names the trial's EMG files; Save AUX / timing off leaves them out; 'all' keeps
        16 EMG columns; emg.json keeps its name and lists the files; a bad pattern is refused in Settings."""
        self.use_sim()
        self.app.emg.set_cfg({"file_name": "{trial}_EMG", "save_aux": False, "save_timing": False, "columns": "all"})
        d, r = self.record(secs=0.3)
        name = os.path.basename(d)
        self.assertEqual(sorted(f for f in os.listdir(d) if "EMG" in f or f.startswith("emg")),
                         sorted([f"{name}_EMG.csv", "emg.json"]))
        meta = json.load(open(os.path.join(d, "emg.json")))
        self.assertEqual(meta["files"], {"emg": f"{name}_EMG.csv", "aux": None, "timing": None})
        self.assertEqual(meta["samples"]["aux"], self.sim.k_aux, "AUX still counted when not saved")
        with open(os.path.join(d, f"{name}_EMG.csv"), newline="") as f:
            rows = list(csv.reader(f))
        self.assertEqual(len(rows[0]), 2 + 16)
        self.assertEqual(len(rows) - 1, self.sim.k_emg)
        self.assertEqual(self.app.last_summary["emg_files"], [f"{name}_EMG.csv"])
        self.app.emg.set_cfg({"file_name": "{subject}-{task}-{date}-t{trialno}"})
        d2, _ = self.record(secs=0.2, body={"trial": 2})
        self.assertTrue(os.path.isfile(os.path.join(d2, "E01-flexion-261203-t02.csv")))
        for bad in ("a/b", "has space", "{nope}", "imu", "events", "{trial"):
            with self.assertRaises(ValueError, msg=bad):
                self.app.emg.set_cfg({"file_name": bad})
        self.assertEqual(self.app.emg.cfg["file_name"], "{subject}-{task}-{date}-t{trialno}")

    def test_live_view_and_trial_joining_it(self):
        """D10: Live view streams between trials (bins for the GUI, nothing written); a trial joins the running
        stream without a new START, its file starts on a whole sample with exact values, its sync window holds the
        true time of its sample 0, and Stop keeps the stream; Live view off sends STOP."""
        self.use_sim(start_delay_s=0.3)
        self.app.emg.preview(True)
        self.assertTrue(self.app.emg.running and self.app.emg.monitor)
        time.sleep(0.6)
        cur, bins = self.app.emg.live_since(0)
        self.assertGreater(len(bins), 50)
        self.assertEqual(len(bins[0][1]), 4, "one min/max/ss triple per active sensor")
        k, c = (bins[0][0] - 1) * 10, 1                   # bin 1 holds samples 0..9: pattern (k % 65536) + c / 16
        self.assertEqual(bins[0][1][0][:2], [k + c / 16, k + 9 + c / 16])
        n_start = len(self.cmd_time("START"))
        d, r = self.record(secs=0.4)
        self.assertTrue(r["emg"])
        self.assertEqual(len(self.cmd_time("START")), n_start, "the trial must join the stream, not START again")
        self.assertEqual(self.cmd_time("STOP"), [], "Stop must keep the live stream")
        meta = json.load(open(os.path.join(d, "emg.json")))
        k0 = meta["sync"]["file_start_in_stream"]["emg"]
        self.assertGreater(k0, 0)
        with open(os.path.join(d, "emg.csv"), newline="") as f:
            rows = list(csv.reader(f))
        self.assertEqual(len(rows) - 1, meta["samples"]["emg"])
        for i, row in enumerate(rows[1:]):
            self.assertEqual(float(row[2]), ((k0 + i) % 65536) + 1 / 16, f"file sample {i}")
        lo, hi = meta["sync"]["emg_t0_window"]
        truth = self.sim.t_sample0 + k0 / 2000.0
        self.assertTrue(lo <= truth <= hi, (lo, truth, hi))
        self.assertTrue(self.app.emg.running)
        self.app.emg.preview(False)
        self.assertFalse(self.app.emg.running)
        self.assertEqual(len(self.cmd_time("STOP")), 1)

    def test_two_trials_in_a_row(self):
        self.use_sim()
        d1, _ = self.record(secs=0.3)
        self.board.next = 0
        d2, _ = self.record(secs=0.3, body={"trial": 2})
        for d in (d1, d2):
            m = json.load(open(os.path.join(d, "emg.json")))
            with open(os.path.join(d, "emg.csv"), newline="") as f:
                rows = list(csv.reader(f))
            self.assertEqual(len(rows) - 1, m["samples"]["emg"])
            self.assertEqual(float(rows[1][2]), 0 + 1 / 16, "each trial starts at the server's sample 0")

    # ---------------- D4 ----------------
    def test_no_server_records_without_emg(self):
        import socket
        s = socket.socket()
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
        s.close()                                      # nothing listens here
        self.app.emg.ports = (port, port + 3, port + 4)
        self.app.emg.set_cfg({"enabled": True, "tcu_auto": False})
        t0 = time.time()
        d, r = self.record(secs=0.1)
        self.assertLess(time.time() - t0, 5.0)
        self.assertFalse(r["emg"])
        self.assertIn("emg_start_error", [e["kind"] for e in self.events(d)])
        self.assertFalse(os.path.exists(os.path.join(d, "emg.csv")))
        self.imu_ok(d)

    def test_start_refused(self):
        self.use_sim()
        self.sim.refuse_start = True
        d, r = self.record(secs=0.1)
        self.assertFalse(r["emg"])
        self.assertIn("emg_start_error", [e["kind"] for e in self.events(d)])
        self.imu_ok(d)

    def test_no_data_after_start(self):
        self.use_sim()
        self.sim.silent = True
        d, r = self.record(secs=0.1)
        self.assertFalse(r["emg"])
        self.assertTrue(self.cmd_time("STOP"), "a silent START must be stopped again")
        self.assertFalse(os.path.exists(os.path.join(d, "emg.csv")), "no half EMG file is left in the trial")
        self.imu_ok(d)

    def test_required_emg_missing_refuses_start(self):
        self.use_sim()
        self.sim.refuse_start = True
        self.app.emg.set_cfg({"require": True})
        self.board.stream(5)
        with self.assertRaises(RuntimeError):
            self.app.start({"date": "261203", "subject": "E01", "task": "flexion", "trial": 1})
        self.assertNotIn("S", self.board.times)
        self.assertEqual(os.listdir(os.path.join(self.app.data_dir, "261203", "E01")), [])
        self.assertEqual(self.app.state, "idle")

    def test_jig_trial_has_no_emg(self):
        self.use_sim()
        d, r = self.record(secs=0.1, body={"task": "jigcal"})
        self.assertFalse(r["emg"])
        self.assertEqual(self.cmd_time("START"), [])

    def test_imu_calibration_never_starts_emg(self):
        """Step 3 recordings (still hold, forward bend, heading re-zero) are IMU only: no START, no EMG warning, also
        when the SDK would refuse START and "Require EMG" is on."""
        self.use_sim()
        self.sim.refuse_start = True
        self.app.emg.set_cfg({"require": True})
        for i, task in enumerate(("calstill", "calbend", "calrezero")):
            d, r = self.record(secs=0.1, body={"task": task, "trial": i + 1})
            self.assertFalse(r["emg"], task)
            self.assertNotIn("emg_start_error", [e["kind"] for e in self.events(d)], task)
            self.assertFalse([f for f in os.listdir(d) if f.startswith("emg")], task)
            self.imu_ok(d)
        self.assertEqual(self.cmd_time("START"), [])

    def test_imu_calibration_leaves_live_view_running(self):
        self.use_sim()
        self.app.emg.preview(True)
        d, r = self.record(secs=0.1, body={"task": "calstill"})
        self.assertFalse(r["emg"])
        self.assertTrue(self.app.emg.running, "the live view keeps streaming")
        self.assertEqual(self.cmd_time("STOP"), [])
        self.assertFalse([f for f in os.listdir(d) if f.startswith("emg")])
        self.app.emg.preview(False)

    def test_settings_saved(self):
        self.app.emg.set_cfg({"enabled": True, "host": "192.168.0.20", "names": {"1": " ESL ", "17": "x", "a": "y"}})
        self.assertEqual(self.app.emg.cfg["names"], {"1": "ESL"})
        with self.assertRaises(ValueError):
            self.app.emg.set_cfg({"host": "bad host"})


def free_base_port():
    """A port P with P, P + 3 and P + 4 free (the simulator's command / EMG / AUX ports)."""
    import socket
    for _ in range(50):
        s = socket.socket()
        s.bind(("127.0.0.1", 0))
        p = s.getsockname()[1]
        s.close()
        if p + 4 > 65535:
            continue
        ok = True
        for q in (p + 3, p + 4):
            t = socket.socket()
            try:
                t.bind(("127.0.0.1", q))
            except OSError:
                ok = False
            finally:
                t.close()
        if ok:
            return p
    raise RuntimeError("no free ports")


class TcuLaunch(unittest.TestCase):
    """D11: Connect starts the Trigno Control Utility (a stand-in that brings up the simulator after a delay)."""

    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="imu_tcu_test_")
        self._settings = server.SETTINGS_FILE
        server.SETTINGS_FILE = os.path.join(self.tmp, "settings.json")
        self.app = server.App(os.path.join(self.tmp, "data"))
        self.emg = self.app.emg
        self.exe = os.path.join(self.tmp, "SensorBaseControl.exe")
        open(self.exe, "w").close()
        self.p = free_base_port()
        self.emg.ports = (self.p, self.p + 3, self.p + 4)
        self.emg.cfg.update(enabled=True, host="127.0.0.1", tcu_auto=True, tcu_path=self.exe)
        self.spawned, self.sim = [], None

        def spawn(path, delay=1.0):
            self.spawned.append(path)

            def up():
                time.sleep(delay)
                self.sim = sim_delsys.SimTrigno(base_port=self.p, pattern=True)
            import threading
            threading.Thread(target=up, daemon=True).start()
            return None
        self.emg._spawn_tcu = spawn

    def tearDown(self):
        self.emg.shutdown()
        if self.sim:
            self.sim.close()
        server.SETTINGS_FILE = self._settings
        shutil.rmtree(self.tmp, ignore_errors=True)

    def _hung(self):
        """A utility that is open but sends nothing; _kill_tcu closes it (the test's stand-in for taskkill)."""
        import delsys
        self.sim = sim_delsys.SimTrigno(base_port=self.p, pattern=True)
        self.sim.mute = True
        self.killed = []

        def kill():
            self.killed.append(1)
            self.sim.close()
            self.sim = None
            time.sleep(0.2)
        self.emg._kill_tcu = kill
        self._g, delsys.GREET_S = delsys.GREET_S, 0.5
        self.addCleanup(lambda: setattr(delsys, "GREET_S", self._g))

    def test_hung_utility_is_restarted_on_connect(self):
        """D19: tcu_auto on, the utility is open but does not answer: Connect closes it, starts it and connects."""
        self._hung()
        snap = self.emg.connect()
        self.assertTrue(snap["connected"])
        self.assertEqual((len(self.killed), len(self.spawned)), (1, 1))
        self.assertFalse(snap["tcu_hung"])

    def test_restart_utility_button(self):
        """D20: tcu_auto off: Connect reports the hung utility and leaves it; Restart utility closes it, starts it
        again and connects."""
        self._hung()
        self.emg.cfg["tcu_auto"] = False
        with self.assertRaises(RuntimeError):
            self.emg.connect()
        self.assertEqual((len(self.killed), len(self.spawned)), (0, 0))
        self.assertTrue(self.emg.snapshot()["tcu_hung"])
        snap = self.emg.connect(restart=True)
        self.assertTrue(snap["connected"])
        self.assertEqual((len(self.killed), len(self.spawned)), (1, 1))

    def test_connect_starts_the_utility(self):
        t0 = time.time()
        snap = self.emg.connect()
        self.assertEqual(self.spawned, [self.exe])
        self.assertTrue(snap["connected"])
        self.assertGreater(time.time() - t0, 0.9)
        self.assertEqual(snap["busy_text"], "")
        self.assertFalse(self.emg.busy)
        self.emg.connect()                             # already running: no second start
        self.assertEqual(len(self.spawned), 1)

    def test_startup_connect_and_trial_start_share_it(self):
        board = TimedBoard(self.app)
        self.app.link.send = board.send
        self.app.link.connected = True
        self.app.link.kind, self.app.link.addr = "wifi", "test:3333"
        board.text(INFO)
        self.app.settings["record_extras"] = False
        self.app.emg_autoconnect()                     # as the GUI does on start-up with Record EMG on
        time.sleep(0.2)
        self.assertTrue(self.emg.busy)
        self.assertTrue(self.emg.snapshot()["busy_text"])
        board.stream(20)
        r = self.app.start({"date": "261204", "subject": "E01", "task": "flexion", "trial": 1})
        board.stream(30)
        time.sleep(0.4)
        self.app.stop()
        board.stream(10)
        self.assertTrue(r["emg"])
        self.assertEqual(len(self.spawned), 1, "one utility start for both")
        self.assertTrue(os.path.exists(os.path.join(self.app.data_dir, r["rel"], "emg.csv")))

    def test_no_start_when_not_wanted(self):
        os.remove(self.exe)
        t0 = time.time()
        with self.assertRaises(RuntimeError) as e:
            self.emg.connect()
        self.assertIn("not at", str(e.exception))
        open(self.exe, "w").close()
        self.emg.cfg["tcu_auto"] = False
        with self.assertRaises(RuntimeError) as e:
            self.emg.connect()
        self.assertIn("start the Trigno Control Utility", str(e.exception))
        self.emg.cfg.update(tcu_auto=True, host="127.0.0.2")   # another PC (refused at once on loopback)
        with self.assertRaises(RuntimeError) as e:
            self.emg.connect()
        self.assertIn("on 127.0.0.2", str(e.exception))
        self.assertEqual(self.spawned, [])
        self.assertLess(time.time() - t0, 10.0)
        self.assertFalse(self.emg.busy)

    def test_never_answers(self):
        import delsys
        self.emg._spawn_tcu = lambda path: self.spawned.append(path)
        old, delsys.TCU_WAIT_S = delsys.TCU_WAIT_S, 1.0
        try:
            with self.assertRaises(RuntimeError) as e:
                self.emg.connect()
        finally:
            delsys.TCU_WAIT_S = old
        self.assertIn("nothing answered", str(e.exception))
        self.assertEqual(self.spawned, [self.exe])
        self.assertFalse(self.emg.busy)
        self.assertEqual(self.emg.snapshot()["busy_text"], "")


class SensorWatch(unittest.TestCase):
    """D12"""

    def setUp(self):
        import delsys
        self.delsys = delsys
        self._w, delsys.WATCH_S = delsys.WATCH_S, 0.2
        self.logs = []
        self.sim = sim_delsys.SimTrigno(pattern=True, paired=(1, 2))
        self.t = delsys.Trigno(lambda lvl, txt, src="emg": self.logs.append((lvl, txt)),
                               {"enabled": True, "tcu_auto": False}, ports=self.sim.ports)
        self.t.connect()

    def tearDown(self):
        self.t.shutdown()
        self.sim.close()
        self.delsys.WATCH_S = self._w

    def state(self):
        return {x["slot"]: x["active"] for x in self.t.sensors if x["paired"]}

    def wait(self, cond, secs=3.0):
        end = time.time() + secs
        while time.time() < end and not cond():
            time.sleep(0.05)
        return cond()

    def test_sensor_off_and_new_sensor(self):
        self.assertEqual(self.state(), {1: True, 2: True})
        self.sim.inactive.add(2)
        self.assertTrue(self.wait(lambda: self.state() == {1: True, 2: False}))
        self.assertTrue(any("sensor 2: paired, not active" in t for _, t in self.logs))
        self.sim.paired.add(5)
        self.sim.inactive.discard(2)
        self.assertTrue(self.wait(lambda: self.state() == {1: True, 2: True, 5: True}))
        s5 = next(x for x in self.t.sensors if x["slot"] == 5)
        self.assertEqual(s5["start_index"], "5")
        self.assertLess(self.t.snapshot()["sensors_age_s"], 1.0)

    def test_excluded_slot_is_not_expected(self):
        """D14: a pairing left on the base for a sensor the lab does not have (slot 8, never active) is excluded:
        not paired for the app, no warning, kept over the 3 s checks and a reconnect, and back with Include."""
        self.sim.paired.add(8)
        self.sim.inactive.add(8)
        self.assertTrue(self.wait(lambda: self.state() == {1: True, 2: True, 8: False}))
        self.t.set_exclude(8, True)
        self.assertEqual(self.t.cfg["exclude"], [8])
        self.assertEqual(self.state(), {1: True, 2: True})
        s8 = next(x for x in self.t.sensors if x["slot"] == 8)
        self.assertEqual((s8["paired"], s8["excluded"], s8["base_active"]), (False, True, False))
        n = len(self.logs)
        time.sleep(0.7)                                  # a few sensor checks later: still excluded, no new warning
        self.assertEqual(self.state(), {1: True, 2: True})
        self.assertFalse([t for _, t in self.logs[n:] if "sensor 8" in t])
        self.t.disconnect()
        self.t.connect()
        self.assertEqual(self.state(), {1: True, 2: True})
        self.t.set_exclude(8, False)
        self.assertEqual(self.t.cfg["exclude"], [])
        self.assertEqual(self.state(), {1: True, 2: True, 8: False})
        self.assertIsNotNone(next(x for x in self.t.sensors if x["slot"] == 8).get("type"))

    def test_excluded_active_sensor_is_not_recorded(self):
        self.t.set_exclude(2, True)
        d = tempfile.mkdtemp(prefix="imu_emg_excl_")
        try:
            self.t.start(d, {"trial": "x"})
            time.sleep(0.3)
            self.t.stop()
            with open(os.path.join(d, "emg.csv"), newline="") as f:
                head = next(csv.reader(f))
            self.assertEqual(head, ["sample", "t_s", "S1_emg"])   # only the sensor in use
            self.assertEqual(self.t.live_meta()["slots"], [1])
        finally:
            shutil.rmtree(d, ignore_errors=True)

    def test_exclude_through_set_cfg_is_cleaned(self):
        self.assertEqual(self.t.set_cfg({"exclude": [8, "8", 0, 17, "x", 3]})["exclude"], [3, 8])

    def test_late_answer_is_not_read_as_the_next_commands(self):
        """D15: replies are matched by order. A query answered after its timeout left its answer in the line, and
        START then read it ("EMG did not start: Trigno SDK answered 'NO'"). The late answer is dropped."""
        self.sim.slow["SENSOR 16 PAIRED?"] = 0.6
        with self.assertRaises(RuntimeError):
            self.t.query("SENSOR 16 PAIRED?", timeout=0.2)           # its "NO" arrives 0.4 s later
        self.assertEqual(self.t.query("SENSOR 1 PAIRED?"), "YES")    # not the late NO
        self.assertEqual(self.t.query("ENDIANNESS?"), "LITTLE")
        self.assertTrue(any("late" in t for _, t in self.logs))
        self.sim.slow["SENSOR 16 PAIRED?"] = 0.6
        with self.assertRaises(RuntimeError):
            self.t.query("SENSOR 16 PAIRED?", timeout=0.2)
        self.t.preview(True)                                         # START is answered OK, not 'NO'
        self.assertTrue(self.t.running)
        self.t.preview(False)

    def test_hung_utility_is_reported_not_connected(self):
        """D16: the utility accepts the connection but sends no version line: a clear error, tcu_hung, no connection."""
        self.t.disconnect()
        self.sim.mute = True
        g, self.delsys.GREET_S = self.delsys.GREET_S, 0.5
        try:
            with self.assertRaises(RuntimeError) as cm:
                self.t.connect()
        finally:
            self.delsys.GREET_S = g
        self.assertIn("open but does not answer", str(cm.exception))
        self.assertTrue(self.t.snapshot()["tcu_hung"])
        self.assertFalse(self.t.connected)
        self.sim.mute = False
        self.t.connect()
        self.assertFalse(self.t.snapshot()["tcu_hung"])

    def test_base_left_streaming_is_stopped_on_connect(self):
        """D17: an earlier session left the base streaming: Connect stops it, and START then works."""
        self.t.disconnect()
        self.sim.reply("START")                          # streaming, nobody listening
        self.assertTrue(self.sim.running)
        self.t.connect()
        self.assertFalse(self.sim.running)
        self.assertTrue(any("still streaming" in x[1] for x in self.logs))
        st = self.t._begin_stream()
        self.assertEqual(st["reply"], "OK")
        self.t._end_stream()

    def test_failed_start_does_not_leave_the_base_streaming(self):
        """D18: START answered too late to be read: the base is stopped again, and the next START is answered."""
        self.t.watch_gen += 1                            # no watcher commands in between
        time.sleep(0.3)
        self.sim.slow["START"] = 1.0
        orig = self.t.query
        self.t.query = lambda text, timeout=5.0: orig(text, 0.3 if text == "START" else timeout)
        with self.assertRaises(RuntimeError) as cm:
            self.t._begin_stream()
        self.assertIn("did not answer 'START'", str(cm.exception))
        self.t.query = orig
        self.assertFalse(self.sim.running)
        self.assertFalse(self.t.running)
        st = self.t._begin_stream()
        self.assertEqual(st["reply"], "OK")
        self.t._end_stream()

    def test_no_answer_at_all_closes_the_connection(self):
        self._r, self.delsys.RESYNC_S = self.delsys.RESYNC_S, 0.3
        try:
            self.sim.slow["SENSOR 16 PAIRED?"] = 1.2
            self.sim.slow[self.delsys.RESYNC_CMD] = 1.2
            with self.assertRaises(RuntimeError):
                self.t.query("SENSOR 16 PAIRED?", timeout=0.1)
            with self.assertRaises(RuntimeError):
                self.t.query("ENDIANNESS?")
            self.assertFalse(self.t.connected)
            self.assertIn("in step", self.t.error)
            time.sleep(1.5)
            self.t.connect()                                         # a new connection is clean
            self.assertEqual(self.t.query("ENDIANNESS?"), "LITTLE")
        finally:
            self.delsys.RESYNC_S = self._r

    def test_not_while_streaming(self):
        self.t.preview(True)
        try:
            time.sleep(0.3)
            n0 = sum(1 for _, c in self.sim.commands if c.startswith("SENSOR"))
            time.sleep(0.8)
            n1 = sum(1 for _, c in self.sim.commands if c.startswith("SENSOR"))
            self.assertEqual(n0, n1, "no sensor queries while the base streams")
        finally:
            self.t.preview(False)

    def test_utility_closed(self):
        self.sim.close()
        self.assertTrue(self.wait(lambda: not self.t.connected))
        self.assertRegex(self.t.snapshot()["error"], "lost the Trigno SDK|Trigno SDK closed")   # command or data port


class Rates(unittest.TestCase):
    """D13"""

    def setUp(self):
        import delsys
        self.delsys = delsys
        self.tmp = tempfile.mkdtemp(prefix="imu_rate_test_")
        self.logs = []
        self.sim = sim_delsys.SimTrigno(pattern=True, paired=(1, 2))
        self.t = delsys.Trigno(lambda lvl, txt, src="emg": self.logs.append((lvl, txt)),
                               {"enabled": True, "tcu_auto": False}, ports=self.sim.ports)
        self.t.connect()

    def tearDown(self):
        self.t.shutdown()
        self.sim.close()
        shutil.rmtree(self.tmp, ignore_errors=True)

    def sensor(self, n):
        return next(x for x in self.t.sensors if x["slot"] == n)

    def trial(self, name, secs=1.0):
        d = os.path.join(self.tmp, name)
        os.makedirs(d)
        self.t.start(d)
        time.sleep(secs)
        self.t.stop()
        return d, json.load(open(os.path.join(d, "emg.json")))

    def test_mode_and_native_rate(self):
        self.assertEqual(self.sensor(1)["mode"], "0")
        self.assertEqual([c["rate_hz"] for c in self.sensor(1)["channels"]], [1925.926, 148.148, 148.148, 148.148])
        self.t.set_mode(1, 40)
        self.assertEqual(self.sim.modes[1], 40)
        self.assertEqual(self.t.cfg["modes"], {"1": 40})
        self.assertEqual(self.sensor(1)["mode"], "40")
        self.assertEqual([(c["rate_hz"], c["units"]) for c in self.sensor(1)["channels"]], [(2148.148, "V")])
        d, meta = self.trial("fixed")
        self.assertEqual(meta["rates"]["emg_hz"], 2000.0)
        self.t.set_cfg({"rate_mode": "native"})
        self.t.read_setup()
        self.assertFalse(self.sim.bc)
        self.assertAlmostEqual(self.t.rates["emg_hz"], 29 / 0.0135, places=2)
        d, meta = self.trial("native")
        fs = meta["rates"]["emg_hz"]
        self.assertAlmostEqual(fs, 2148.148, places=2)
        self.assertLess(abs(meta["measured_on_pc_clock"]["emg_hz"] - fs) / fs, 0.03)
        with open(os.path.join(d, "emg.csv"), newline="") as f:
            rows = list(csv.reader(f))[1:]
        self.assertEqual(len(rows), meta["samples"]["emg"])
        self.assertAlmostEqual(float(rows[100][1]), 100 / fs, places=6)
        self.assertEqual(float(rows[100][2]), 100.0 + 1 / 16)     # pattern: sample index + channel / 16, nothing lost
        self.assertFalse([t for lvl, t in self.logs if lvl == "warn"], "no warnings (MASTER answers NEW MASTER)")

    def test_imu_off_and_on(self):
        self.t.set_mode(1, 3)                          # EMG + accelerometer ±16 g
        self.t.set_imu(1, False)
        self.assertEqual(self.sim.modes[1], 40)
        self.assertEqual(self.sensor(1)["aux_channels"], "0")
        self.assertEqual(self.t.cfg["imu_prev"], {"1": 3})
        self.t.set_imu(1, False)                       # already off: stays, the kept mode too
        self.assertEqual(self.t.cfg["imu_prev"], {"1": 3})
        self.t.set_imu(1, True)
        self.assertEqual(self.sim.modes[1], 3)
        self.assertEqual(self.sensor(1)["aux_channels"], "3")
        self.t.set_imu(2, False)
        self.t.set_imu(2, True)                        # nothing kept before: mode 0
        self.assertEqual(self.sim.modes[2], 0)
        with self.assertRaises(RuntimeError):
            self.t.set_imu(9, False)

    def test_mode_change_during_live_view(self):
        self.t.preview(True)
        time.sleep(0.3)
        n0 = self.t.stream["total"]["emg"]
        self.assertGreater(n0, 0)
        self.t.pausing_live(lambda: self.t.set_imu(1, False))
        self.assertEqual(self.sim.modes[1], 40)
        self.assertTrue(self.t.monitor and self.t.running, "the live view runs again")
        time.sleep(0.3)
        self.assertGreater(self.t.stream["total"]["emg"], 0)
        self.assertIn("STOP", [c for _, c in self.sim.commands])
        self.t.preview(False)

    def test_mode_set_again_on_connect(self):
        self.t.set_mode(2, 4)
        self.sim.modes.clear()                         # e.g. the sensor was re-paired: back to mode 0
        self.t.connect()
        self.assertEqual(self.sim.modes.get(2), 4)
        self.assertEqual(self.sensor(2)["mode"], "4")
        with self.assertRaises(ValueError):
            self.t.set_cfg({"rate_mode": "fast"})
        self.t.set_cfg({"modes": {"1": "7", "x": 1, "3": "-1"}})
        self.assertEqual(self.t.cfg["modes"], {"1": 7})

    def test_master_taken_back(self):
        import socket
        other = socket.create_connection(("127.0.0.1", self.sim.ports[0]))
        other.recv(1024)
        other.sendall(b"MASTER\r\n\r\n")
        other.recv(1024)
        try:
            d, meta = self.trial("master", 0.5)
        finally:
            other.close()
        self.assertGreater(meta["samples"]["emg"], 500)   # Start re-reads the setup, which sends MASTER first

    def test_master_lost_just_before_start(self):
        import socket
        orig = self.t.read_setup
        other = socket.create_connection(("127.0.0.1", self.sim.ports[0]))
        other.recv(1024)

        def setup_then_lose_master():
            orig()
            other.sendall(b"MASTER\r\n\r\n")
            other.recv(1024)
        self.t.read_setup = setup_then_lose_master
        try:
            d, meta = self.trial("master2", 0.5)
        finally:
            other.close()
        self.assertGreater(meta["samples"]["emg"], 500)
        self.assertTrue(any("master" in t for _, t in self.logs))


class TapTool(unittest.TestCase):
    def test_tap_offset_recovered(self):
        sys.path.insert(0, os.path.join(os.path.dirname(HOST), "tools"))
        import emg_sync
        tmp = tempfile.mkdtemp(prefix="imu_emg_tap_")
        try:
            pc0, true_off = 1_700_000_000.0, -0.25        # EMG sample 0 at IMU time -0.25 s (EMG starts first)
            with open(os.path.join(tmp, "imu.csv"), "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["frame", "t_us", "pc_time_s", "L5_ax", "L5_ay", "L5_az", "L5_acc_new"])
                for fr in range(600):                    # 100 Hz, accelerometer new on even frames, tap at 3.00 s
                    tb = 1.0 + fr / 100
                    a = 9.81 + (40.0 if fr == 300 else 0.0)
                    w.writerow([fr, int(tb * 1e6), f"{pc0 + tb + 0.005 + 0.003 * (fr % 7):.6f}", 0, 0, a, int(fr % 2 == 0)])
            fs = 148.148
            with open(os.path.join(tmp, "emg_aux.csv"), "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["sample", "t_s"] + [f"S1_aux{j}" for j in range(1, 10)])
                k_tap = round((3.0 - true_off) * fs)
                for k in range(900):
                    w.writerow([k, f"{k / fs:.6f}", 0, 0, 1.0 + (3.0 if k == k_tap else 0.0)] + [0] * 6)
            pc_true = pc0 + 1.0 + true_off + 0.005           # PC clock of EMG sample 0 (same 5 ms floor as the IMU)
            with open(os.path.join(tmp, "emg.json"), "w") as f:
                json.dump({"names": {}, "sync": {"emg_t0_window": [pc_true - 0.003, pc_true + 0.012]}}, f)
            out = emg_sync.main([tmp, "--imu", "L5", "--slot", "1"])
            self.assertLess(abs(out["offset_s"] - true_off), 0.0134)
            self.assertEqual(out["error_ms"], 0.0)
            self.assertTrue(os.path.isfile(os.path.join(tmp, "emg_sync_tap.json")))
        finally:
            shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    unittest.main()
