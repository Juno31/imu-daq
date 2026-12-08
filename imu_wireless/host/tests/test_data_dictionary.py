"""docs/data_dictionary.csv / .md against the code.

D1  every row cites code that still exists (the cited text is found in the cited file)
D2  the "source_lines" column and the tables of docs/data_dictionary.md are up to date
    (python tools/data_dictionary.py --update)
D3  a recording written by recorder.Recording (IMU, accelerometer + gyroscope, jig columns, magnetometer comparison,
    events) has no column the dictionary does not name, and every imu.csv / mag.csv row of the dictionary is there
D4  every events.csv kind the server writes with a fixed name is in the dictionary (both systems)
D5  a recording written by the wired system's session.Session (frames with sensors, samples, events, pings,
    imu_synced.csv, summary.json) has no column or key the dictionary does not name. Skipped without pandas.
D6  the recording index (--index) has one row per recording, with the values of summary.json
"""
import os
import re
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
HOST = os.path.dirname(HERE)
sys.path.insert(0, HOST)
sys.path.insert(0, os.path.join(os.path.dirname(HOST), "tools"))

import data_dictionary as dd  # noqa: E402
import recorder  # noqa: E402


class DataDictionary(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows = dd.read_rows()
        cls.wl = [r for r in cls.rows if r["system"] == "wireless"]
        cls.bad = dd.resolve(cls.rows)

    def test_d1_cited_code_exists(self):
        self.assertEqual(self.bad, [])
        self.assertGreater(len(self.rows), 150)

    def test_d2_up_to_date(self):
        moved = [f"{r['file']} / {r['field']}" for r in self.rows if r["source_lines"] != r["_lines"]]
        self.assertEqual(moved, [], "run: python tools/data_dictionary.py --update")
        with open(dd.MD_PATH, encoding="utf-8") as f:
            self.assertEqual(f.read(), dd.md_with(self.rows), "run: python tools/data_dictionary.py --update")

    def test_d3_recording_columns(self):
        names = ["T1", "T7"]
        with tempfile.TemporaryDirectory() as root:
            sub = recorder.subject_dir(root, "261208", "S900")
            os.makedirs(sub)
            recorder.write_json(os.path.join(sub, "jig_alignment.json"),
                                {"when": "2026-12-08T00:00:00Z", "imus": {n: {"q_mean": [1, 0, 0, 0]} for n in names}})
            rec = recorder.Recording(root, {"date": "261208", "subject": "S900", "task": "walking"}, names,
                                     extras=True, mag=True)
            rec.begin("TRIAL001.CSV")
            q = [[1.0, 0.0, 0.0, 0.0]] * 2
            x = {"acc": [[0.0, 0.0, 9.8]] * 2, "gyr": [[0.0, 0.0, 0.0]] * 2, "acc_new": [1, 1], "gyr_new": [1, 0]}
            for k in range(3):
                rec.frame({"frame": k, "q": q, "ok": [1, 1], "fresh": [1, 1], "age_us": [100, 200]}, 10000 * k, 1.0 + k / 100, x)
            rec.mag_row({"frame": 1, "qm": q, "mag": [[1.0, 2.0, 3.0]] * 2, "rv_err": [0.05, 0.05], "rv_acc": [3, 3],
                         "mag_acc": [3, 2], "rv_new": [1, 1], "mag_new": [1, 0]}, 1.01)
            rec.event("marker", "m1")
            rec.close()
            res = dd.check_data(self.rows, rec.dir)
        self.assertEqual(res["unknown"], {})
        for fn in ("imu.csv", "mag.csv", "events.csv", "session.json", "summary.json"):
            self.assertIn(fn, res["files"])
        missing = [r["field"] for r in res["not_seen"] if r["file"] in ("imu.csv", "mag.csv")
                   or (r["file"] == "events.csv" and not r["field"].startswith("kind = "))]
        self.assertEqual(missing, [])

    def test_d4_event_kinds(self):
        with open(os.path.join(HOST, "server.py"), encoding="utf-8") as f:
            src = f.read()
        with open(os.path.join(HOST, "recorder.py"), encoding="utf-8") as f:
            src += f.read()
        used = set(re.findall(r"\.event\(\"([a-z_]+)\"", src))
        known = {v.strip() for r in self.wl if r["file"] == "events.csv" and r["field"].startswith("kind = ")
                 for v in r["field"][7:].split(",")}
        self.assertEqual(sorted(used - known), [])
        with open(os.path.join(dd.ROOT, "host", "server.py"), encoding="utf-8") as f:
            used = set(re.findall(r"\.event\([^,]+, \"([a-z_]+)\"", f.read()))
        kinds = dd.kinds_of([r for r in self.rows if r["system"] == "wired"])
        self.assertGreater(len(used), 8)
        self.assertEqual(sorted(k for k in used if not any(rx.match(k) for rx, _ in kinds)), [])

    def test_d5_wired_recording(self):
        try:
            import pandas  # noqa: F401
        except ImportError:
            self.skipTest("pandas is not installed (the wired system needs it)")
        code = (
            "import sys, time\n"
            "sys.path.insert(0, sys.argv[1])\n"
            "import session, clocksync\n"
            "s = session.Session(sys.argv[2], {'subject': '1', 'date': '261208', 'task': 'flexion', 'trial': 1}, ['T1', 'L3'], sensors=True)\n"
            "for k in range(4):\n"
            "    s.frame(k, 10000 * k, [1, 1, 1, 0, 0, 0] * 2 + [1, 1, 1, 0, 0, 9.8, 0, 0, 0, 1, 2, 3, 3] * 2)\n"
            "    s.sample(0, 0x08, k, 10000 * k, 3, [1, 0, 0, 0])\n"
            "    s.ping(k, 100.0 + k, 100.001 + k, 1000000 * k)\n"
            "s.event(time.time(), 'marker', 'm1', 100, 1)\n"
            "s.finalize(clocksync.ClockSync().fit_samples, 10000, {'frames': '4'})\n"
            "print(s.dir)\n")
        import subprocess
        with tempfile.TemporaryDirectory() as root:      # its own process: the wired host has modules of the same names
            out = subprocess.run([sys.executable, "-c", code, os.path.join(dd.ROOT, "host"), root],
                                 capture_output=True, text=True, encoding="utf-8")
            self.assertEqual(out.returncode, 0, out.stderr)
            res = dd.check_data(self.rows, root, "wired")
            idx = dd.index_rows(root, "wired")
        self.assertEqual(res["unknown"], {})
        for fn in ("imu.csv", "imu_synced.csv", "imu_samples.csv", "events.csv", "clock_sync.csv", "session.json", "summary.json"):
            self.assertIn(fn, res["files"])
        self.assertEqual([r["field"] for r in res["not_seen"] if r["file"] in ("imu_samples.csv", "clock_sync.csv")], [])
        self.assertEqual([(r["subject"], r["task"], r["frames"], r["missing_frames"]) for r in idx], [("sub01", "flexion", 4, 0)])

    def test_d6_index(self):
        with tempfile.TemporaryDirectory() as root:
            rec = recorder.Recording(root, {"date": "261208", "subject": "S900", "task": "walking"}, ["T1", "T7"])
            rec.begin("TRIAL001.CSV")
            for k in (0, 1, 3):
                rec.frame({"frame": k, "q": [[1.0, 0.0, 0.0, 0.0]] * 2, "ok": [1, 1], "fresh": [1, 1], "age_us": [1, 1]}, 10000 * k, 1.0)
            rec.close()
            idx = dd.index_rows(root)
        self.assertEqual(len(idx), 1)
        self.assertEqual((idx[0]["subject"], idx[0]["task"], idx[0]["frames"], idx[0]["missing_frames"], idx[0]["imus"]),
                         ("S900", "walking", 3, 1, "T1;T7"))


if __name__ == "__main__":
    unittest.main()
