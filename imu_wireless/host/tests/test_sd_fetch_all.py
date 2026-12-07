"""Fetch every SD copy of one session (date + subject) in one go, and the check of an SD copy against imu.csv.
End to end against the board simulator (sim_board.py) over a real TCP link.

    python -m unittest discover -s host/tests -v        (from imu_wireless/; standard library only)

Validation criteria (set before the change):
  B1  every recording of the session that has an SD file and no copy is fetched, oldest first, one at a time, by number;
      each saved sd_TRIALnnn.CSV is byte-identical to the file on the (simulated) card
  B2  a recording whose copy is already in the folder is not fetched again; a second run sends nothing to the board
  B3  another session (other subject) is not touched
  B4  a file that is missing on the card fails for that recording only; the others are fetched; the result names it
  B5  check: frames that are in imu.csv and in the SD copy have the same time stamp and quaternions (0 mismatches);
      with frames lost on the link, imu_filled.csv has every frame and 0 still missing
  B6  another recording's file under the same number (card cleared since) is detected, not used to fill, kept as
      wrong_sd_*, and reported; the recording still counts as not fetched
  B7  cancel: the running download is aborted, the remaining recordings are "not_fetched", nothing half saved; a
      later run fetches them
  B8  refused while recording; a recording cannot start while a session fetch runs
  B9  a copy in the folder that was never filled is checked and filled without the board
  B10 t_us that passed 2^32 in imu.csv (PC counts on) still matches the wrapped SD value
"""
import csv
import json
import os
import sys
import time
import unittest

HOST = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HOST)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import recorder  # noqa: E402
from test_sd_fetch import SdFetch, wait_for  # noqa: E402


class Base(SdFetch):
    def record(self, trial, subject="F01", secs=0.4):
        r = self.app.start({"date": "261207", "subject": subject, "task": "flexion", "trial": trial,
                            "video": False, "emg": False})
        time.sleep(secs)
        self.app.stop()
        return r["rel"], r["sd_file"]

    def run_all(self, subject="F01", timeout=40):
        self.sent.clear()
        r = self.app.fetch_sd_all("261207", subject)
        self.assertTrue(wait_for(lambda: not self.app.sd_batch["running"], timeout), "session fetch did not finish")
        return r, self.app._sd_batch_state()

    def summ(self, rel):
        with open(os.path.join(self.app.data_dir, rel, "summary.json")) as f:
            return json.load(f)


class FetchAll(Base):
    def test_b1_b2_b3_b5_all_then_nothing(self):
        recs = [self.record(n) for n in (1, 2, 3)]
        other = self.record(1, subject="F02")
        r, b = self.run_all()
        self.assertEqual((r["total"], r["todo"]), (3, 3))
        self.assertEqual([it["state"] for it in b["items"]], ["fetched"] * 3, b)
        self.assertEqual([c for c in self.sent if c.startswith("#F")], ["#F001", "#F002", "#F003"])
        self.assertNotIn("D", self.sent)
        for (rel, name), it in zip(recs, b["items"]):
            self.assertEqual(it["rel"], rel)
            self.assertEqual(self.sd_copy(rel, name), bytes(self.sim.files[name]))
            self.assertIs(it["verified"], True)
            self.assertGreater(it["overlap"], 10)
            self.assertEqual((it["q_mismatch"], it["sd_gaps"], it["still_missing"]), (0, 0, 0))
            c = self.summ(rel)["sd_check"]
            self.assertEqual((c["t_mismatch"], c["q_mismatch"]), (0, 0))
        self.assertIsNone(self.sd_copy(*other))                      # B3
        r, b = self.run_all()                                        # B2
        self.assertEqual(r["todo"], 0)
        self.assertEqual([it["state"] for it in b["items"]], ["have"] * 3)
        self.assertEqual([c for c in self.sent if c.startswith("#F") or c == "D"], [])
        self.assertIs(b["items"][0]["verified"], True)               # the stored check is shown again

    def test_b4_missing_file_does_not_stop_the_rest(self):
        recs = [self.record(n) for n in (1, 2, 3)]
        del self.sim.files[recs[1][1]]
        _, b = self.run_all()
        self.assertEqual([it["state"] for it in b["items"]], ["fetched", "failed", "fetched"], b)
        self.assertIn("not on the board's SD card", b["items"][1]["error"])
        self.assertIsNone(self.sd_copy(*recs[1]))
        self.assertIsNotNone(self.sd_copy(*recs[2]))

    def test_b6_another_recordings_file(self):
        recs = [self.record(n) for n in (1, 2)]
        self.sim.files[recs[0][1]] = bytearray(self.sim.files[recs[1][1]])   # the card now holds another recording as TRIAL001
        _, b = self.run_all()
        self.assertEqual([it["state"] for it in b["items"]], ["failed", "fetched"], b)
        self.assertIn("is not this recording", b["items"][0]["error"])
        folder = os.path.join(self.app.data_dir, recs[0][0])
        self.assertIsNone(self.sd_copy(*recs[0]))
        self.assertTrue(os.path.isfile(os.path.join(folder, f"wrong_sd_{recs[0][1]}")))
        self.assertFalse(os.path.isfile(os.path.join(folder, "imu_filled.csv")))
        s = self.summ(recs[0][0])
        self.assertIs(s["sd_check"]["match"], False)
        self.assertNotIn("filled", s)
        r, _ = self.run_all()                                        # still offered
        self.assertEqual(r["todo"], 1)

    def test_b7_cancel(self):
        recs = [self.record(n, secs=3.0) for n in (1, 2, 3)]
        self.sim.dump_service = lambda real=self.sim.dump_service: (time.sleep(0.02), real())[1]   # a slow link
        self.app.fetch_sd_all("261207", "F01")
        self.assertTrue(wait_for(lambda: self.app.dump is not None and self.app.dump["got"] > 0, 10))
        self.app.fetch_sd_all_cancel()
        self.assertTrue(wait_for(lambda: not self.app.sd_batch["running"], 10))
        b = self.app._sd_batch_state()
        self.assertEqual([it["state"] for it in b["items"]], ["not_fetched"] * 3, b)
        self.assertTrue(b["cancel"])
        self.assertIsNone(self.app.dump)
        for rel, name in recs:
            self.assertEqual([f for f in os.listdir(os.path.join(self.app.data_dir, rel)) if "sd_" in f], [])
        del self.sim.dump_service
        self.assertTrue(wait_for(lambda: self.sim.dump is None, 10))
        _, b = self.run_all()
        self.assertEqual([it["state"] for it in b["items"]], ["fetched"] * 3, b)

    def test_b8_recording(self):
        self.record(1)
        self.app.start({"date": "261207", "subject": "F01", "task": "flexion", "trial": 2, "video": False, "emg": False})
        with self.assertRaises(RuntimeError):
            self.app.fetch_sd_all("261207", "F01")
        self.app.stop()
        self.record(3, secs=2.0)
        self.sim.dump_service = lambda real=self.sim.dump_service: (time.sleep(0.02), real())[1]
        self.app.fetch_sd_all("261207", "F01")
        with self.assertRaises(RuntimeError) as e:
            self.app.start({"date": "261207", "subject": "F01", "task": "flexion", "trial": 4, "video": False, "emg": False})
        self.assertIn("SD download is running", str(e.exception))
        del self.sim.dump_service
        self.assertTrue(wait_for(lambda: not self.app.sd_batch["running"], 30))
        with self.assertRaises(FileNotFoundError):
            self.app.fetch_sd_all("261207", "../F01")
        with self.assertRaises(FileNotFoundError):
            self.app.fetch_sd_all("261207", "nobody")

    def test_b9_copy_there_but_not_filled(self):
        rel, name = self.record(1)
        with open(os.path.join(self.app.data_dir, rel, f"sd_{name}"), "wb") as f:
            f.write(bytes(self.sim.files[name]))
        self.app.disconnect()                                        # no board needed for this
        r, b = self.run_all()
        self.assertEqual(r["todo"], 0)
        self.assertEqual(b["items"][0]["state"], "filled", b)
        self.assertIs(b["items"][0]["verified"], True)
        self.assertEqual([c for c in self.sent if c.startswith("#F")], [])
        self.assertIn("filled", self.summ(rel))


class LossyLink(Base):
    def test_b5_gaps_filled(self):
        self.sim.drop = 0.1
        rel, name = self.record(1, secs=2.0)
        s = self.summ(rel)
        if not s["missing"]:
            self.skipTest("the simulated link lost no frame")
        _, b = self.run_all()
        it = b["items"][0]
        self.assertEqual(it["state"], "fetched", b)
        self.assertGreaterEqual(it["from_sd"], s["missing"])
        self.assertEqual((it["still_missing"], it["q_mismatch"]), (0, 0))
        self.assertIs(it["verified"], True)
        with open(os.path.join(self.app.data_dir, rel, "imu_filled.csv"), newline="") as f:
            rows = list(csv.DictReader(f))
        self.assertEqual([int(r["frame"]) for r in rows], list(range(len(rows))))
        self.assertEqual(sum(r["src"] == "sd" for r in rows), it["from_sd"])


class Check(unittest.TestCase):
    head = ["frame", "t_us", "pc_time_s", "T1_ok", "T1_fresh", "T1_w", "T1_x", "T1_y", "T1_z"]
    shead = ["F", "frame", "t_us", "T1_ok", "T1_fresh", "T1_w", "T1_x", "T1_y", "T1_z", "T7_ok", "T7_fresh", "T7_w", "T7_x", "T7_y", "T7_z"]

    def rows(self, t0, n=50, dq=0.0, wrap=0):
        live = {k: [str(k), str(t0 + wrap + 10000 * k), "1.0", "1", "1", f"{0.5 + dq:.5f}", "0.50000", "0.50000", "0.50000"] for k in range(0, n, 2)}
        sd = {k: ["F", str(k), str((t0 + 10000 * k) % (1 << 32)), "1", "1", "0.50000", "0.50000", "0.50000", "0.50000",
                  "1", "1", "1.00000", "0.00000", "0.00000", "0.00000"] for k in range(n)}
        return live, sd

    def test_same_recording(self):
        live, sd = self.rows(123456)
        c = recorder.check_sd(self.head, live, self.shead, sd)
        self.assertEqual((c["match"], c["overlap"], c["t_mismatch"], c["q_mismatch"], c["sd_gaps"]), (True, 25, 0, 0, 0))

    def test_b10_wrapped_time(self):
        live, sd = self.rows((1 << 32) - 200000, wrap=1 << 32)       # wraps inside the recording, PC already one wrap on
        c = recorder.check_sd(self.head, live, self.shead, sd)
        self.assertEqual((c["match"], c["t_mismatch"]), (True, 0))

    def test_other_recording_and_quaternion_difference(self):
        live, sd = self.rows(123456)
        other = {k: [r[0], r[1], str(int(r[2]) + 777)] + r[3:] for k, r in sd.items()}
        self.assertIs(recorder.check_sd(self.head, live, self.shead, other)["match"], False)
        live, sd = self.rows(123456, dq=0.001)
        c = recorder.check_sd(self.head, live, self.shead, sd)
        self.assertEqual((c["match"], c["q_mismatch"]), (True, 25))
        self.assertAlmostEqual(c["q_max_diff"], 0.001, places=5)
        live, sd = self.rows(123456)
        del sd[10], sd[11]
        c = recorder.check_sd(self.head, live, self.shead, sd)
        self.assertEqual((c["sd_gaps"], c["sd_first"], c["sd_last"]), (2, 0, 49))
        self.assertIsNone(recorder.check_sd(self.head, {}, self.shead, sd)["match"])


if __name__ == "__main__":
    unittest.main()
