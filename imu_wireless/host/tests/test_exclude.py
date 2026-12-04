"""IMUs excluded from the setup (step 1, Connection check: click an IMU, Exclude), with no hardware.

A fake board (as in test_extras.py) sends the real packet bytes for all six IMUs; the server leaves the excluded
ones out.

  X1  the choice is saved in settings.json ("excluded_imus") and read again by the next server start; an unknown
      name and a non-IMU kind are refused
  X2  status: "pods" / "hello" and the live rows hold the IMUs in use only (values of the right IMU in each place);
      "board_pods" still lists all six, "excluded_imus" the ones left out
  X3  a recording has no column of the excluded IMU (quaternion, age, accelerometer / gyroscope), the other IMUs keep
      their own values; session.json "imus" / "excluded_imus", summary.json "imus" / "rates_hz"
  X4  filling gaps from the SD copy (which holds all six IMUs) takes each column by name, also the jig-relative ones
  X5  an excluded IMU raises no warning (scan line, reset line, restart of the calibration check); the same lines
      of an IMU in use still do
  X6  not changed while a recording runs; a recording with every IMU excluded is refused
  X7  included again: its columns are back

    python -m unittest host.tests.test_exclude -v        (from imu_wireless/; standard library only)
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

import recorder  # noqa: E402
import server  # noqa: E402
from test_extras import FRAME_US, INFO, N, NAMES, FakeBoard, f_payload, sample, x_payload  # noqa: E402


def quat(k, frame=0):
    """A different quaternion per IMU (and frame), exactly representable in Q14 and in 5 decimals."""
    return [(16 - k) / 16, k / 16, frame / 32, 0.0]


class Board(FakeBoard):
    def stream(self, frames, skip=()):
        hold = None
        for fr in range(frames):
            if fr in skip:
                continue
            pk = []
            if self.extras:
                if fr % 2 == 0 or hold is None:
                    hold = [sample(fr - fr % 2, k) for k in range(N)]
                bits = (1 << N) - 1 if fr % 2 == 0 else 0
                pk.append(("X", x_payload(fr, [a for a, _ in hold], [g for _, g in hold], bits, bits)))
            pk.append(("F", f_payload(fr, 1_000_000 + fr * FRAME_US, [quat(k, fr) for k in range(N)], (1 << N) - 1)))
            self.deliver(*pk)


class Exclude(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="imu_exclude_test_")
        self._settings = server.SETTINGS_FILE
        server.SETTINGS_FILE = os.path.join(self.tmp, "settings.json")   # never read / write the real settings
        self.app = self.new_app()

    def new_app(self):
        app = server.App(os.path.join(self.tmp, "data"))
        self.board = Board(app)
        app.link.send = self.board.send
        app.link.connected = True
        app.link.kind, app.link.addr = "wifi", "test:3333"
        self.board.text(INFO)
        return app

    def tearDown(self):
        server.SETTINGS_FILE = self._settings
        shutil.rmtree(self.tmp, ignore_errors=True)

    def exclude(self, name, on=True):
        return self.app.set_excluded({"kind": "imu", "name": name, "exclude": on})

    def record(self, frames=6, skip=(), **body):
        r = self.app.start(dict({"date": "261204", "subject": "T01", "task": "flexion", "trial": 1}, **body))
        self.board.stream(frames, skip)
        self.app.stop()
        d = os.path.join(self.app.data_dir, r["rel"])
        with open(os.path.join(d, "imu.csv"), newline="") as f:
            rows = list(csv.reader(f))
        return d, rows[0], rows[1:]

    def warns(self):
        return [e for e in self.app.logbuf if "warn" in json.dumps(e)]

    # ---- X1
    def test_x1_saved_and_loaded(self):
        self.assertEqual(self.exclude("T7")["excluded_imus"], ["T7"])
        self.exclude("S2")
        self.exclude("T1")
        with open(server.SETTINGS_FILE, encoding="utf-8") as f:
            self.assertEqual(json.load(f)["excluded_imus"], ["T1", "T7", "S2"])        # board order
        app2 = self.new_app()
        self.assertEqual(app2.settings["excluded_imus"], ["S2", "T1", "T7"])
        self.assertEqual(app2.used, ["T12", "L3", "L5"])
        with self.assertRaises(ValueError):
            self.exclude("T99")
        with self.assertRaises(ValueError):
            self.app.set_excluded({"kind": "emg", "slot": 3, "exclude": True})

    # ---- X2
    def test_x2_status_and_live_rows(self):
        self.exclude("T7")
        self.board.stream(3)
        s = self.app.status()
        used = [n for n in NAMES if n != "T7"]
        self.assertEqual([p["name"] for p in s["pods"]], used)
        self.assertEqual([p.split(":")[0] for p in s["hello"]["pods"].split(",")], used)
        self.assertEqual((s["board_pods"], s["excluded_imus"]), (NAMES, ["T7"]))
        self.assertTrue(all(p["ok"] == 1 for p in s["pods"]))
        row = self.app.frames[-1][1]
        self.assertEqual(len(row), 3 + 6 * 5)
        for i, n in enumerate(used):
            k = NAMES.index(n)
            self.assertEqual(row[3 + 6 * i + 2:3 + 6 * i + 6], [round(v, 5) for v in quat(k, 2)], n)

    # ---- X3
    def test_x3_recording_has_no_excluded_columns(self):
        self.exclude("T7")
        d, head, rows = self.record()
        used = [n for n in NAMES if n != "T7"]
        self.assertFalse([h for h in head if h.startswith("T7_")])
        self.assertEqual(len(head), 3 + 6 * 5 + 5 + 8 * 5)
        self.assertEqual(len(rows), 6)
        col = {h: i for i, h in enumerate(head)}
        for r in rows:
            fr = int(r[col["frame"]])
            self.assertEqual(len(r), len(head))
            for n in used:
                k = NAMES.index(n)
                self.assertEqual([float(r[col[f"{n}_{c}"]]) for c in "wxyz"], quat(k, fr), n)
                acc, gyr = sample(fr - fr % 2, k)
                for c, a, g in zip("xyz", acc, gyr):
                    self.assertAlmostEqual(float(r[col[f"{n}_a{c}"]]), a, places=4)
                    self.assertAlmostEqual(float(r[col[f"{n}_g{c}"]]), g, places=5)
        with open(os.path.join(d, "session.json")) as f:
            meta = json.load(f)
        self.assertEqual((meta["imus"], meta["excluded_imus"]), (used, ["T7"]))
        with open(os.path.join(d, "summary.json")) as f:
            summ = json.load(f)
        self.assertEqual((summ["imus"], sorted(summ["rates_hz"])), (used, sorted(used)))
        self.assertEqual(recorder.load_recording(d)["names"], used)

    # ---- X4
    def test_x4_fill_from_sd_by_name(self):
        sub = recorder.subject_dir(self.app.data_dir, "261204", "T01")
        os.makedirs(sub)
        recorder.write_json(os.path.join(sub, "jig_alignment.json"), {
            "when": "2026-12-04T00:00:00Z", "imus": {n: {"q_mean": [1, 0, 0, 0]} for n in NAMES}})
        self.exclude("T7")
        self.exclude("L5")
        used = [n for n in NAMES if n not in ("T7", "L5")]
        d, head, rows = self.record(frames=6, skip=(2, 3))
        self.assertEqual([int(r[0]) for r in rows], [0, 1, 4, 5])
        shead = ["F", "frame", "t_us"]
        for n in NAMES:
            shead += [f"{n}_{c}" for c in ("ok", "fresh", "w", "x", "y", "z")]
        shead += [f"{n}_age_us" for n in NAMES]
        for n in NAMES:
            shead += [f"{n}_{c}" for c in ("ax", "ay", "az", "gx", "gy", "gz", "acc_new", "gyr_new")]
        with open(os.path.join(d, "sd_TRIAL001.CSV"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(shead)
            for fr in range(6):
                r = ["F", fr, 1_000_000 + fr * FRAME_US]
                for k in range(N):
                    r += [1, 1] + [f"{v:.5f}" for v in quat(k, fr)]
                r += [100 + k for k in range(N)]
                for k in range(N):
                    r += [f"{10 * k + c}.0000" for c in range(3)] + [f"{k}.{c}0000" for c in range(3)] + [1, 1]
                w.writerow(r)
        res = recorder.fill_from_sd(d)
        self.assertEqual((res["from_sd"], res["still_missing"]), (2, 0))
        with open(os.path.join(d, "imu_filled.csv"), newline="") as f:
            rd = list(csv.reader(f))
        fh, frows = rd[0], rd[1:]
        self.assertEqual(fh, head + ["src"])
        col = {h: i for i, h in enumerate(fh)}
        self.assertEqual([r[col["src"]] for r in frows], ["link", "link", "sd", "sd", "link", "link"])
        for r in frows[2:4]:
            fr = int(r[col["frame"]])
            self.assertEqual(len(r), len(fh))
            self.assertEqual(r[col["pc_time_s"]], "")
            for n in used:
                k = NAMES.index(n)
                self.assertEqual([float(r[col[f"{n}_{c}"]]) for c in "wxyz"], quat(k, fr), n)
                self.assertEqual(int(r[col[f"{n}_age_us"]]), 100 + k)
                self.assertEqual(float(r[col[f"{n}_ax"]]), 10.0 * k)
                self.assertEqual(float(r[col[f"{n}_gz"]]), k + 0.2)
                q = quat(k, fr)
                s = sum(v * v for v in q) ** 0.5
                for c, v in zip("wxyz", q):
                    self.assertAlmostEqual(float(r[col[f"{n}_j{c}"]]), v / s, places=4)

    # ---- X5
    def test_x5_no_warning_for_excluded(self):
        self.exclude("T7")
        self.app.logbuf.clear()
        self.board.text("@pod T7 state=noimu bus=A ch=1 addr=-")
        self.board.text("T7: no BNO08x on mux A ch1 (tried 0x4A, 0x4B)")
        self.board.text("@reset what=imu target=T7 event=pulse by=auto")
        self.assertEqual(self.warns(), [])
        self.assertEqual(self.app.pod_diag["T7"]["state"], "noimu")          # the scan result is still kept
        self.board.text("@pod L3 state=noimu bus=B ch=0 addr=-")
        self.assertEqual(len(self.warns()), 1)
        # calibration check: a restart of an excluded IMU does not make the calibration stale
        self.app.spine_cal = {"q0": {"T1": [1, 0, 0, 0], "T7": [1, 0, 0, 0]}, "when": "2026-12-01T00:00:00Z"}
        self.app.imu_started = {"T7": time.time()}
        self.assertEqual(self.app.cal_stale(), [])
        self.exclude("T7", False)
        self.assertEqual(self.app.cal_stale(), ["T7"])

    # ---- X6
    def test_x6_refused(self):
        self.app.start({"date": "261204", "subject": "T01", "task": "flexion", "trial": 1})
        with self.assertRaises(RuntimeError):
            self.exclude("T7")
        self.app.stop()
        for n in NAMES:
            self.exclude(n)
        with self.assertRaises(RuntimeError):
            self.app.start({"date": "261204", "subject": "T01", "task": "flexion", "trial": 2})

    # ---- X7
    def test_x7_include_again(self):
        self.exclude("T7")
        self.exclude("T7", False)
        d, head, rows = self.record()
        self.assertEqual(len(head), 3 + 6 * N + N + 8 * N)
        self.assertIn("T7_w", head)
        with open(os.path.join(d, "session.json")) as f:
            self.assertEqual(json.load(f)["excluded_imus"], [])


if __name__ == "__main__":
    unittest.main()
