"""Step 5 MVC / RVC (mvc.py) end to end with the simulated Trigno SDK server (sim_delsys.py). Validation criteria:

  M1  EMG only: a trial runs with no board connected and sends nothing to the board; a task recording cannot start
      while an MVC / RVC trial runs, and an MVC / RVC trial cannot start while a task recording runs
  M2  cues: ready / go / relax / end are saved on the PC clock; the EMG file covers the whole cue sequence
  M3  analysis: on a sine of known amplitude switched on at the go cue (simulator truth), peak RMS (0.5 s window) and
      the RVC mean RMS are within 1 % of amplitude / sqrt(2), the peak lies inside the hold, and the onset found is
      within 40 ms of the cue
  M4  references: MVC = largest included value over all MVC tests, RVC = mean of the included reps of each RVC test;
      excluding a rep recomputes them; normalization.json / .csv are written
  M5  a later task trial with EMG gets emg_normalization.json (and an events.csv row)
  M6  failures: no SDK / no data -> no trial folder left, error reported; Abort -> trial kept, marked aborted and
      excluded; protocol / parameter input is checked

    python -m unittest discover -s host/tests -v        (from imu_wireless/; standard library only)
"""
import csv
import json
import math
import os
import shutil
import sys
import tempfile
import time
import unittest

HOST = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HOST)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import mvc  # noqa: E402
import server  # noqa: E402
import sim_delsys  # noqa: E402
from test_extras import INFO  # noqa: E402
from test_gopro import TimedBoard, wait_for  # noqa: E402

FAST = {"pre_s": 1.0, "post_s": 0.4, "window_s": 0.5, "rvc_trim_s": 0.2, "manual": 0}   # cued reps; manual: test M10
HOLD = 1.5
AMP = {1: 0.2e-3, 2: 0.5e-3}                        # sine amplitude per channel (V) while contracting


def jload(path):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def open_text(path):
    with open(path, encoding="utf-8") as f:
        return f.read().splitlines()


BASE = 0.004                                        # gain outside the hold


class Mvc(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="imu_mvc_test_")
        self._settings = server.SETTINGS_FILE
        server.SETTINGS_FILE = os.path.join(self.tmp, "settings.json")
        self.app = server.App(os.path.join(self.tmp, "data"))
        self.sent = []
        self.app.link.send = lambda chars: self.sent.append(chars) or True
        self.sim = None
        self.gain = 1.0
        self.app.emg.set_cfg({"enabled": True, "host": "127.0.0.1", "names": {"1": "ESL", "2": "ESR"}, "tcu_auto": False})
        self.app.emg.cfg["tcu_auto"] = False
        prot = [{"key": "ext", "kind": "MVC", "name": "Extension", "reps": 3, "hold_s": HOLD, "rest_s": 5},
                {"key": "flex", "kind": "MVC", "name": "Flexion", "reps": 3, "hold_s": HOLD, "rest_s": 5},
                {"key": "sor", "kind": "RVC", "name": "Sorensen hold", "reps": 3, "hold_s": HOLD, "rest_s": 5}]
        self.app.mvc.set_cfg({"protocol": prot, "params": FAST})

    def tearDown(self):
        self.app.emg.shutdown()
        if self.sim:
            self.sim.close()
        server.SETTINGS_FILE = self._settings
        shutil.rmtree(self.tmp, ignore_errors=True)

    def use_sim(self, connect=True, **kw):
        self.sim = sim_delsys.SimTrigno(paired=(1, 2), **kw)
        self.app.emg.ports = self.sim.ports

        def shape(k, c, t):                          # contraction = sine 100 Hz between the go and relax cues
            run = self.app.mvc.run
            cues = run["cues"] if run else {}
            on = cues.get("go") is not None and t >= cues["go"] and (cues.get("relax") is None or t < cues["relax"])
            a = AMP.get(c, 0.0) * (self.gain if on else BASE)
            return a * math.sin(2 * math.pi * 100 * k / 2000.0 + c)
        self.sim.shape = shape
        if connect:
            self.app.emg.connect()

    def run_trial(self, test="ext", gain=1.0, abort_after=None):
        self.gain = gain
        r = self.app.mvc.start({"date": "261204", "subject": "M01", "test": test})
        if abort_after is not None:
            time.sleep(abort_after)
            self.app.mvc.abort()
        self.assertTrue(wait_for(lambda: not self.app.mvc.active, 20), "trial did not finish")
        return r, self.app.mvc.last

    def meta(self, rel):
        return jload(os.path.join(self.app.data_dir, rel, "mvc.json"))

    # ---------------- M1 M2 M3 ----------------
    def test_emg_only_cues_and_analysis(self):
        self.use_sim()
        self.assertFalse(self.app.link.connected)
        self.gain = 1.0
        self.app.mvc.start({"date": "261204", "subject": "M01", "test": "ext"})
        with self.assertRaises(RuntimeError):            # M1: no task recording meanwhile
            self.app.link.connected = True
            try:
                self.app.start({"date": "261204", "subject": "M01", "task": "flexion"})
            finally:
                self.app.link.connected = False
        with self.assertRaises(RuntimeError):            # and no second MVC trial
            self.app.mvc.start({"date": "261204", "subject": "M01", "test": "ext"})
        self.assertTrue(wait_for(lambda: not self.app.mvc.active, 20))
        last = self.app.mvc.last
        self.assertIsNone(last["error"], last)
        self.assertEqual(self.sent, [], "nothing may be sent to the IMU board")
        m = self.meta(last["rel"])
        # M2
        c = m["cues"]
        self.assertTrue(c["ready"] < c["go"] < c["relax"] < c["end"])
        self.assertAlmostEqual(c["go"] - c["ready"], FAST["pre_s"], delta=0.1)
        self.assertAlmostEqual(c["relax"] - c["go"], HOLD, delta=0.1)
        cov = m["result"]["covered_vs_go"]
        self.assertLessEqual(cov["first_s"], -FAST["pre_s"])
        self.assertGreaterEqual(cov["last_s"], HOLD + FAST["post_s"] - 0.05)
        # M3
        for lab, ch in (("ESL", 1), ("ESR", 2)):
            s = m["result"]["sensors"][lab]
            truth = AMP[ch] / math.sqrt(2) * 1000
            self.assertAlmostEqual(s["peak_mV"], truth, delta=0.01 * truth, msg=f"{lab} peak")
            self.assertAlmostEqual(s["mean_mV"], truth, delta=0.01 * truth, msg=f"{lab} mean")
            self.assertEqual(s["value_mV"], s["peak_mV"])
            self.assertTrue(FAST["window_s"] / 2 - 0.01 <= s["peak_at_s"] <= HOLD - FAST["window_s"] / 2 + 0.01)
            self.assertLess(abs(s["onset_s"]), 0.04, f"{lab} onset {s['onset_s']}")
            self.assertGreater(s["ratio"], 50)
        self.assertEqual(sorted(f for f in os.listdir(os.path.join(self.app.data_dir, last["rel"]))),
                         ["emg.csv", "emg.json", "emg_aux.csv", "emg_timing.csv", "mvc.json"])
        self.assertTrue(m["rel"] if "rel" in m else True)
        # the trial is under data/<date>/<subject>/mvc_rvc/, not listed as an IMU recording
        self.assertTrue(last["rel"].startswith("261204/M01/mvc_rvc/M01_mvc-ext_rep01"))
        self.assertEqual(server.recorder.list_recordings(self.app.data_dir), [])

    def test_task_recording_blocks_mvc(self):
        self.use_sim()
        self.app.state = "recording"
        with self.assertRaises(RuntimeError):
            self.app.mvc.start({"date": "261204", "subject": "M01", "test": "ext"})
        self.app.state = "idle"
        self.assertEqual(os.listdir(self.app.data_dir) if os.path.isdir(self.app.data_dir) else [], [])

    # ---------------- M4 ----------------
    def test_references_and_exclusion(self):
        self.use_sim()
        _, a = self.run_trial("ext", 1.0)
        _, b = self.run_trial("flex", 0.6)
        _, c = self.run_trial("ext", 0.8)
        _, r1 = self.run_trial("sor", 0.3)
        _, r2 = self.run_trial("sor", 0.5)
        self.assertEqual([x["rep"] for x in (a, b, c, r1, r2)], [1, 1, 2, 1, 2])
        d = mvc.folder_of(self.app.data_dir, "261204", "M01")
        ref = jload(os.path.join(d, "normalization.json"))
        for lab, ch in (("ESL", 1), ("ESR", 2)):
            truth = AMP[ch] / math.sqrt(2) * 1000
            s = ref["sensors"][lab]
            self.assertAlmostEqual(s["mvc_mV"], truth, delta=0.01 * truth)
            self.assertEqual((s["mvc_from"]["test"], s["mvc_from"]["rep"]), ("ext", 1))
            self.assertAlmostEqual(s["rvc"]["sor"]["mean_mV"], 0.4 * truth, delta=0.01 * truth)
            self.assertEqual(s["rvc"]["sor"]["n"], 2)
            self.assertAlmostEqual(s["spread_pct"]["MVC:ext"], 20.0, delta=1.0)
        self.assertTrue(any(f["test"] == "MVC:ext" for f in ref["flags"]), "20 % spread > 10 % must be flagged")
        rows = list(csv.reader(open_text(os.path.join(d, "normalization.csv"))))
        self.assertEqual(rows[0], ["sensor", "mvc_mV", "mvc_test", "mvc_rep", "rvc_sor_mV", "rest_mV"])
        # exclude the best rep: the next best MVC (ext rep 2, 0.8) becomes the reference
        ref2 = mvc.set_excluded(self.app.data_dir, a["rel"], True, self.app.mvc.params)
        truth = AMP[1] / math.sqrt(2) * 1000
        self.assertAlmostEqual(ref2["sensors"]["ESL"]["mvc_mV"], 0.8 * truth, delta=0.01 * truth)
        self.assertEqual(ref2["sensors"]["ESL"]["mvc_from"]["rep"], 2)
        self.assertAlmostEqual(jload(os.path.join(d, "normalization.json"))["sensors"]["ESL"]["mvc_mV"],
                               0.8 * truth, delta=0.01 * truth)
        mvc.set_excluded(self.app.data_dir, a["rel"], False, self.app.mvc.params)
        ov = mvc.overview(self.app.data_dir, "261204", "M01", self.app.mvc)
        self.assertEqual(len(ov["trials"]), 5)
        self.assertEqual(ov["next_rep"], {"ext": 3, "flex": 2, "sor": 3, "rest": 1})
        with self.assertRaises(ValueError):
            mvc.set_excluded(self.app.data_dir, "../../etc", True)

    # ---------------- M7: EMG offset (resting baseline, step 6) ----------------
    def test_rest_baseline(self):
        self.use_sim()
        self.gain = 0.05
        self.app.mvc.start({"date": "261204", "subject": "M01", "test": "rest", "hold_s": 3})
        self.assertTrue(wait_for(lambda: not self.app.mvc.active, 20))
        last = self.app.mvc.last
        self.assertIsNone(last["error"], last)
        self.assertTrue(last["rel"].endswith("mvc_rvc/M01_rest_rep01"))
        m = self.meta(last["rel"])
        self.assertAlmostEqual(m["cues"]["relax"] - m["cues"]["go"], 3.0, delta=0.1)
        ref = jload(os.path.join(mvc.folder_of(self.app.data_dir, "261204", "M01"), "normalization.json"))
        truth = 0.05 * AMP[1] / math.sqrt(2) * 1000
        self.assertAlmostEqual(ref["sensors"]["ESL"]["rest_mV"], truth, delta=0.01 * truth)
        self.assertIsNone(ref["sensors"]["ESL"]["mvc_mV"])
        self.assertEqual(ref["flags"], [])
        rows = open_text(os.path.join(mvc.folder_of(self.app.data_dir, "261204", "M01"), "normalization.csv"))
        self.assertTrue(rows[0].endswith("rest_mV"))
        with self.assertRaises(ValueError):
            self.app.mvc.start({"date": "261204", "subject": "M01", "test": "rest", "hold_s": 1})
        self.assertEqual(mvc.check_protocol([{"name": "rest"}])[0]["key"], "rest2", "'rest' is reserved")

    # ---------------- M5 ----------------
    def test_copied_into_task_trial(self):
        self.use_sim()
        self.run_trial("ext", 1.0)
        board = TimedBoard(self.app)
        self.app.link.send = board.send
        self.app.link.connected = True
        self.app.link.kind, self.app.link.addr = "wifi", "test:3333"
        board.text(INFO)
        self.app.settings["record_extras"] = False
        board.stream(20)
        r = self.app.start({"date": "261204", "subject": "M01", "task": "flexion", "trial": 1})
        board.stream(30)
        time.sleep(0.4)
        self.app.stop()
        d = os.path.join(self.app.data_dir, r["rel"])
        ref = jload(os.path.join(d, "emg_normalization.json"))
        self.assertIn("ESL", ref["sensors"])
        with open(os.path.join(d, "events.csv"), newline="", encoding="utf-8") as f:
            self.assertIn("emg_normalization", [e["kind"] for e in csv.DictReader(f)])
        # R1: Data review gets the trial's EMG, with the saved MVC reference per sensor
        import review_data
        rv = review_data.load(d, self.app.data_dir)
        e = rv["emg"]
        self.assertEqual([c["name"] for c in e["channels"]], ["ESL", "ESR"])
        self.assertEqual(e["n_samples"], jload(os.path.join(d, "emg.json"))["samples"]["emg"])
        self.assertEqual(e["channels"][0]["ref_mv"], ref["sensors"]["ESL"]["mvc_mV"])
        per = round(e["bin_s"] * e["rate_hz"])                 # short recording: finer than 5 ms, >= 4000 bins if it can
        self.assertEqual(per, max(1, min(10, e["n_samples"] // review_data.EMG_MIN_BINS)))
        self.assertEqual(len(e["channels"][0]["rms"]), e["n_samples"] // per)
        self.assertIn("PC clock", e["t0_src"])
        # a task trial without EMG: no EMG card
        self.app.emg.cfg["enabled"] = False
        board.stream(5)
        r2 = self.app.start({"date": "261204", "subject": "M01", "task": "flexion", "trial": 2})
        board.stream(10)
        self.app.stop()
        self.assertIsNone(review_data.load(os.path.join(self.app.data_dir, r2["rel"]), self.app.data_dir)["emg"])

    def test_mvc_after_task_trials(self):
        """M8: MVC / RVC after the task trials (step 6): the trials recorded before get the references, updated per rep."""
        self.use_sim()
        board = TimedBoard(self.app)
        self.app.link.send = board.send
        self.app.link.connected = True
        self.app.link.kind, self.app.link.addr = "wifi", "test:3333"
        board.text(INFO)
        self.app.settings["record_extras"] = False
        board.stream(20)
        r = self.app.start({"date": "261204", "subject": "M01", "task": "flexion", "trial": 1})
        board.stream(30)
        time.sleep(0.4)
        self.app.stop()
        d = os.path.join(self.app.data_dir, r["rel"])
        f = os.path.join(d, "emg_normalization.json")
        self.assertFalse(os.path.exists(f), "no MVC yet: nothing to copy")
        self.app.link.connected = False
        self.run_trial("ext", 0.5)
        first = jload(f)["sensors"]["ESL"]["mvc_mV"]
        self.run_trial("ext", 1.0)
        ref = jload(f)
        self.assertGreater(ref["sensors"]["ESL"]["mvc_mV"], first * 1.5, "a stronger rep must update the trial's copy")
        self.assertEqual(ref, jload(os.path.join(mvc.folder_of(self.app.data_dir, "261204", "M01"), "normalization.json")))
        import review_data
        self.assertEqual(review_data.load(d, self.app.data_dir)["emg"]["channels"][0]["ref_mv"], ref["sensors"]["ESL"]["mvc_mV"])

    def test_manual_start_stop(self):
        """M10: manual rep (the default): recorded from Start until Stop; value from the whole recording; no onset."""
        self.assertEqual(mvc.DEFAULT_PARAMS["manual"], 1.0)
        self.app.mvc.set_cfg({"params": dict(FAST, manual=1)})
        self.use_sim()
        self.gain = 1.0
        self.app.mvc.start({"date": "261204", "subject": "M01", "test": "ext"})
        self.assertTrue(wait_for(lambda: self.app.mvc.run and self.app.mvc.run["phase"] == "go", 10))
        self.assertTrue(self.app.mvc.snapshot()["run"]["manual"])
        time.sleep(2.5)
        self.assertTrue(self.app.mvc.active, "a manual rep must not stop by itself")
        self.app.mvc.stop()
        self.assertTrue(wait_for(lambda: not self.app.mvc.active, 20))
        last = self.app.mvc.last
        self.assertFalse(last["aborted"])
        self.assertIsNone(last["error"])
        m = self.meta(last["rel"])
        self.assertTrue(m["manual"])
        self.assertNotIn("ready", m["cues"])
        self.assertGreater(m["cues"]["relax"] - m["cues"]["go"], 2.4)
        v = m["result"]["sensors"]["ESL"]
        self.assertAlmostEqual(v["value_mV"], AMP[1] / math.sqrt(2) * 1000, delta=AMP[1] * 1000 * 0.05)
        self.assertIsNone(v["onset_s"])
        self.assertIsNone(v["baseline_mV"])
        # the timed resting baseline still stops by itself
        self.app.mvc.start({"date": "261204", "subject": "M01", "test": "rest", "hold_s": 3})
        self.assertTrue(wait_for(lambda: not self.app.mvc.active, 20))
        self.assertFalse(self.app.mvc.last["aborted"])

    def test_emg_only_recordings_in_review(self):
        """R3: the EMG offset and MVC / RVC reps are in the Data review list and open as EMG-only recordings."""
        import review_data
        self.use_sim()
        self.app.mvc.start({"date": "261204", "subject": "M01", "test": "rest", "hold_s": 3})
        self.assertTrue(wait_for(lambda: not self.app.mvc.active, 20))
        _, last = self.run_trial("ext", 1.0)
        items = {x["rel"]: x for x in review_data.sessions(self.app.data_dir)}
        rest = [x for x in items.values() if x["task"] == "emg_rest"]
        self.assertEqual(len(rest), 1)
        self.assertTrue(rest[0]["emg_only"] and rest[0]["samples"] > 4000)
        self.assertEqual(items[last["rel"]]["task"], "emg_mvc")
        d = review_data.load(os.path.join(self.app.data_dir, last["rel"]), self.app.data_dir)
        self.assertIsNone(d["imu"])
        self.assertEqual(d["meta"]["task"], "emg_mvc")
        self.assertEqual([c["name"] for c in d["emg"]["channels"]], ["ESL", "ESR"])
        self.assertEqual(d["emg"]["t0"], 0.0)
        self.assertIsNotNone(d["emg"]["channels"][0]["ref_mv"], "its own MVC reference is found")
        self.assertEqual([e["detail"] for e in d["events"]], ["get ready", "start", "stop"])

    def test_default_protocol(self):
        """M9: the lab's five tests by default; an untouched first default in settings is replaced; a protocol saved
        before the obliques RVC / left-right split (no "rev") or in the earlier order (rev 2) is brought up once and
        later edits are kept."""
        keys = ["oblrvc", "esmfrvc", "oblr", "obll", "esmf"]
        p = mvc.check_protocol(mvc.DEFAULT_PROTOCOL)
        self.assertEqual([(t["kind"], t["key"]) for t in p],
                         [("RVC", "oblrvc"), ("RVC", "esmfrvc"), ("MVC", "oblr"), ("MVC", "obll"), ("MVC", "esmf")])
        self.assertEqual([t["reps"] for t in p], [3] * 5)
        new = lambda cfg: mvc.MvcRunner(self.app.emg, self.app.data_dir, lambda *a: None, cfg)   # noqa: E731
        old = [{"key": k, "kind": "MVC", "name": k} for k in mvc.OLD_DEFAULT_KEYS]
        self.assertEqual([t["key"] for t in new({"protocol": old}).protocol], keys)
        mine = [{"key": "ext", "kind": "MVC", "name": "Extension"}]
        self.assertEqual([t["key"] for t in new({"protocol": mine, "rev": 2}).protocol], ["ext"], "an edited protocol is kept")
        # saved three-test protocol (before rev 2) with edited reps / hold of the obliques MVC
        prev = [{"key": "esmfrvc", "kind": "RVC", "name": "Erector spinae + multifidus"},
                {"key": "esmf", "kind": "MVC", "name": "Erector spinae + multifidus"},
                {"key": "obl", "kind": "MVC", "name": "Obliques", "reps": 4, "hold_s": 6, "rest_s": 90}]
        run = new({"protocol": prev})
        self.assertEqual([t["key"] for t in run.protocol], keys)
        self.assertEqual([(t["reps"], t["hold_s"], t["rest_s"]) for t in run.protocol[2:4]], [(4, 6.0, 90.0)] * 2)
        self.assertEqual(run.protocol[0]["reps"], 3)
        self.assertEqual(run.cfg()["rev"], mvc.PROTOCOL_REV)
        # once at rev 2, removing the new tests sticks
        self.assertEqual([t["key"] for t in new({"protocol": prev[:2], "rev": 2}).protocol], ["esmfrvc", "esmf"])
        # rev 2 (the order before 2026-12-07) -> the lab's order; edited values and tests added by hand are kept
        r2 = [dict(t) for k in ("esmfrvc", "oblrvc", "esmf", "obll", "oblr") for t in mvc.DEFAULT_PROTOCOL if t["key"] == k]
        r2[4]["reps"] = 5
        r2.insert(1, {"key": "ext", "kind": "MVC", "name": "Extension"})
        run = new({"protocol": r2, "rev": 2})
        self.assertEqual([t["key"] for t in run.protocol], keys + ["ext"])
        self.assertEqual(run.protocol[2]["reps"], 5)
        # at rev 3 the saved order is left alone
        self.assertEqual([t["key"] for t in new({"protocol": r2, "rev": 3}).protocol], [t["key"] for t in r2])

    def test_obliques_references(self):
        """M10: left / right obliques MVC and an old "obl" rep all feed the MVC maximum; each RVC test has its own mean."""
        def rep(kind, test, n, vals):
            return {"kind": kind, "test": test, "name": test, "rep": n, "rel": f"{test}{n}",
                    "result": {"sensors": {k: {"value_mV": v} for k, v in vals.items()}}}
        items = [rep("MVC", "obll", 1, {"EOL": 0.9, "EOR": 0.2}), rep("MVC", "oblr", 1, {"EOL": 0.3, "EOR": 0.8}),
                 rep("MVC", "obl", 1, {"EOL": 0.5, "EOR": 0.85}), rep("MVC", "esmf", 1, {"EOL": 0.1, "EOR": 0.1})]
        items += [rep("RVC", "oblrvc", i, {"EOL": v, "EOR": v / 2}) for i, v in enumerate((0.10, 0.12, 0.14), 1)]
        items += [rep("RVC", "esmfrvc", 1, {"EOL": 0.02, "EOR": 0.02})]
        ref = mvc.references(items)
        s = ref["sensors"]
        self.assertEqual((s["EOL"]["mvc_mV"], s["EOL"]["mvc_from"]["test"]), (0.9, "obll"))
        self.assertEqual((s["EOR"]["mvc_mV"], s["EOR"]["mvc_from"]["test"]), (0.85, "obl"))
        self.assertEqual(s["EOL"]["rvc"]["oblrvc"], {"mean_mV": 0.12, "n": 3})
        self.assertEqual(s["EOL"]["rvc"]["esmfrvc"]["n"], 1)
        self.assertEqual(sorted(ref["tests"]), ["MVC:esmf", "MVC:obl", "MVC:obll", "MVC:oblr", "RVC:esmfrvc", "RVC:oblrvc"])

    def test_review_emg_time_and_values(self):
        """R2: EMG time in Review = emg.json sample-0 time mapped through imu.csv pc_time_s (fastest arrival);
        a sync tap file overrides it; envelope min / max / RMS in mV."""
        import review_data
        d = os.path.join(self.tmp, "trial")
        os.makedirs(d)
        T0, delays = 1000.0, [0.012, 0.005, 0.020, 0.008]      # board t=0 at PC T0; arrival delays per frame
        with open(os.path.join(d, "imu.csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["frame", "t_us", "pc_time_s"])
            for k, dl in enumerate(delays):
                w.writerow([k, 5_000_000 + k * 10000, f"{T0 + k * 0.01 + dl:.6f}"])
        pc0 = T0 - 0.5                                           # EMG sample 0 taken 0.5 s before IMU frame 0
        json.dump({"rates": {"emg_hz": 2000.0}, "files": {"emg": "emg.csv"},
                   "sync": {"emg_t0_window": [pc0 - 2.0, pc0], "emg_t0_window_ms": 2000.0}},
                  open(os.path.join(d, "emg.json"), "w"))
        A = 0.4e-3
        with open(os.path.join(d, "emg.csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["sample", "t_s", "ESL_emg"])
            for k in range(4000):
                w.writerow([k, k / 2000, repr(A * math.sin(2 * math.pi * 100 * k / 2000))])
        e = review_data._emg(d)
        self.assertAlmostEqual(e["t0"], -0.5 - 0.005, places=4)
        ch = e["channels"][0]
        self.assertAlmostEqual(max(ch["max"]), A * 1000, delta=0.01)
        self.assertAlmostEqual(ch["rms"][200], A * 1000 / math.sqrt(2), delta=0.002)
        self.assertIsNone(ch["ref_mv"])
        json.dump({"offset_s": -0.47}, open(os.path.join(d, "emg_sync_tap.json"), "w"))
        self.assertEqual(review_data._emg(d)["t0"], -0.47)

    # ---------------- M6 ----------------
    def test_no_sdk_leaves_nothing(self):
        self.app.emg.ports = (1, 2, 3)                   # nothing listens there
        _, last = self.run_trial("ext")
        self.assertTrue(last["error"])
        self.assertIsNone(last["rel"])
        d = mvc.folder_of(self.app.data_dir, "261204", "M01")
        self.assertEqual(os.listdir(d), [])

    def test_no_data_leaves_nothing(self):
        self.use_sim()
        self.sim.silent = True
        _, last = self.run_trial("ext")
        self.assertIn("no data", last["error"])
        self.assertEqual(os.listdir(mvc.folder_of(self.app.data_dir, "261204", "M01")), [])

    def test_abort(self):
        self.use_sim()
        _, last = self.run_trial("ext", abort_after=0.6)
        self.assertTrue(last["aborted"])
        m = self.meta(last["rel"])
        self.assertTrue(m["aborted"] and m["excluded"])
        self.assertNotIn("result", m)
        ref = jload(os.path.join(mvc.folder_of(self.app.data_dir, "261204", "M01"), "normalization.json"))
        self.assertEqual(ref["n_trials"], 0)
        with self.assertRaises(ValueError):
            mvc.set_excluded(self.app.data_dir, last["rel"], False)
        self.assertFalse(self.app.emg.running, "the stream must be stopped after the abort")

    def test_input_checks(self):
        for bad in ([], [{"name": ""}], [{"name": "x", "kind": "MAX"}], [{"name": "x", "reps": 0}],
                    [{"name": "x", "hold_s": 100}]):
            with self.assertRaises(ValueError):
                mvc.check_protocol(bad)
        with self.assertRaises(ValueError):
            mvc.check_params({"window_s": 0})
        p = mvc.check_protocol([{"name": "Trunk ext"}, {"name": "Trunk ext"}])
        self.assertEqual([t["key"] for t in p], ["trunkext", "trunkext2"])
        with self.assertRaises(ValueError):
            self.app.mvc.start({"date": "261204", "subject": "M01", "test": "nope"})


if __name__ == "__main__":
    unittest.main()
