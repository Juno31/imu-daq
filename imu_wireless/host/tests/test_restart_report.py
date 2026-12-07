"""tools/restart_report.py: incidents and their classes from a synthetic restart log.

  R1 a whole bus restarting by itself in one moment = bus_power; one IMU = imu_power; all back with heading = data_contact
  R2 a Teensy start logged late is placed at pc_time - teensy_up_s, in the incident where the bus dropped
  R3 firmware 2.7 columns: nomux > 0 = mux_unreachable, noimu only = imu_unreachable; the IMU's power-on cause counts
  R4 an old log (15 columns) and a new one are read together; --csv writes the incident table

    python -m unittest host.tests.test_restart_report -v        (from imu_wireless/)
"""
import csv
import io
import os
import shutil
import sys
import tempfile
import unittest
from contextlib import redirect_stdout

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(HERE)), "tools"))
sys.path.insert(0, os.path.dirname(HERE))

import restart_report  # noqa: E402
import server  # noqa: E402

OLD = server.RESTART_COLS[:15]


def row(t, kind, target, **kw):
    r = {c: "" for c in server.RESTART_COLS}
    r.update(time=f"2026-12-08 10:{int(t) // 60:02d}:{int(t) % 60:02d}", pc_time_s=f"{1000 + t:.3f}", kind=kind, target=target, fw="2.7")
    r.update(kw)
    return r


class Report(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="rr_")

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def write(self, name, rows, cols=None):
        p = os.path.join(self.tmp, name)
        with open(p, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=cols or server.RESTART_COLS, extrasaction="ignore")
            w.writeheader()
            w.writerows(rows)
        return p

    def classes(self, *paths):
        rows = restart_report.load(paths)
        return [restart_report.classify(g) for g in restart_report.incidents(rows)]

    def test_classes(self):                                                      # R1
        p = self.write("a.csv", [
            row(0, "imu_lost", "T1", cause="i2c"), row(0.2, "imu_lost", "T7", cause="i2c"), row(0.3, "imu_lost", "T12", cause="i2c"),
            row(0.8, "imu_restart", "T1", reset_by="self"), row(0.9, "imu_restart", "T7", reset_by="self"),
            row(1.0, "imu_restart", "T12", reset_by="self"),
            row(20, "imu_lost", "L5", cause="selfreset"), row(20.5, "imu_restart", "L5", reset_by="self"),
            row(40, "imu_lost", "T1", cause="i2c"), row(40.1, "imu_back", "T1", cause="i2c", heading_kept="1"),
        ])
        c = self.classes(p)
        self.assertEqual([x["class"] for x in c], ["bus_power", "imu_power", "data_contact"])
        self.assertEqual(c[0]["bus"], "A")
        self.assertEqual(c[0]["heading_lost"], "T1 T12 T7")

    def test_boot_placed_by_uptime(self):                                       # R2
        p = self.write("a.csv", [
            row(100, "imu_lost", "T1", cause="i2c"), row(100.1, "imu_lost", "T7", cause="i2c"),
            row(125, "imu_back", "L3", cause="boot", heading_kept="1"),
            row(125.5, "teensy_boot", "Teensy", teensy_up_s="25.2", note="power-up [SRC_SRSR 0x1]"),
        ])
        c = self.classes(p)
        self.assertEqual(c[0]["class"], "teensy_power")
        self.assertIn("T1", c[0]["imus"])

    def test_fw27_columns(self):                                                # R3
        p = self.write("a.csv", [
            row(0, "imu_lost", "T7", cause="i2c"), row(2, "imu_back", "T7", cause="i2c", heading_kept="1", nomux="9", noimu="0"),
            row(30, "imu_lost", "T7", cause="i2c"), row(32, "imu_back", "T7", cause="i2c", heading_kept="1", nomux="0", noimu="8"),
            row(60, "imu_lost", "S2", cause="i2c"), row(60.5, "imu_restart", "S2", reset_by="unknown"),
            row(61, "imu_cause", "S2", cause="power_on", imu_reset_cause="1"),
        ])
        self.assertEqual([x["class"] for x in self.classes(p)], ["mux_unreachable", "imu_unreachable", "imu_power"])

    def test_old_and_new_logs_and_csv(self):                                    # R4
        old = self.write("imu_restart_log_until_x.csv", [row(0, "imu_lost", "T1", cause="selfreset"),
                                                         row(0.5, "imu_restart", "T1", reset_by="self")], cols=OLD)
        new = self.write("imu_restart_log.csv", [row(50, "vdip", "A", dip_min_mv="2400", dip_ms="6")])
        out = os.path.join(self.tmp, "inc.csv")
        buf = io.StringIO()
        with redirect_stdout(buf):
            self.assertEqual(restart_report.main([old, new, "--csv", out, "--list"]), 0)
        with open(out, encoding="utf-8") as f:
            inc = list(csv.DictReader(f))
        self.assertEqual([x["class"] for x in inc], ["imu_power", "supply_dip"])
        self.assertEqual(inc[1]["vmin_mv"], "2400")
        self.assertIn("Heading lost per IMU", buf.getvalue())


if __name__ == "__main__":
    unittest.main()
