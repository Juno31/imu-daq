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
        self.app.emg.set_cfg({"enabled": True})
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

    def test_settings_saved(self):
        self.app.emg.set_cfg({"enabled": True, "host": "192.168.0.20", "names": {"1": " ESL ", "17": "x", "a": "y"}})
        self.assertEqual(self.app.emg.cfg["names"], {"1": "ESL"})
        with self.assertRaises(ValueError):
            self.app.emg.set_cfg({"host": "bad host"})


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
