"""Magnetometer comparison (Settings > IMU recording; firmware 2.5 "#V"): the rotation vector (BNO085 fusion WITH the
magnetometer) and the magnetic field recorded next to the game rotation vector, with no hardware: the board simulator
(sim_board.py), whose magnetic heading is off per IMU by a constant plus a part that grows with the forward bend
(0 at T1 ... 10 deg at S2).

  G1  heading_diff: q_rv = Rz(delta) * q_game gives delta and no tilt mismatch; a tilt error shows as tilt mismatch
  G2  off (default): nothing is sent to the board, a trial has no mag.csv, imu.csv is as before
  G3  on at 10 Hz: "#V1" is sent, the status shows the rate, per IMU accuracy / field strength / heading difference;
      the setting is saved
  G4  a trial with it on: mag.csv has ~10 rows/s keyed by frame, imu.csv has no new column, session.json and
      summary.json say so; mag_compare.json finds the simulated distortion (S2 ~10 deg, L5-S2 ~4 deg, T1 ~0), both
      methods return to the start posture, and the two quaternions agree on tilt
  G5  rows missing in mag.csv (lost on the link) are taken from the SD copy
  G6  the rate cannot be changed while recording; after a Teensy restart (comparison off again) it is switched on again
  G7  firmware 2.4 (no mag_us in @info): reported as not supported, a trial is recorded without mag.csv
  G8  an excluded IMU has no columns in mag.csv
  G9  an 'M' packet that arrives after later frames (dongle) is still written, by its frame number

    python -m unittest host.tests.test_mag -v        (from imu_wireless/; standard library only)
"""
import csv
import json
import math
import os
import shutil
import socket
import sys
import tempfile
import threading
import time
import unittest

HOST = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HOST)

import mag_compare  # noqa: E402
import recorder  # noqa: E402
import server  # noqa: E402
import sim_board  # noqa: E402
from sim_board import qaxis, qmul  # noqa: E402


def free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def wait_for(fn, timeout=6.0):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if fn():
            return True
        time.sleep(0.02)
    return False


def jload(path):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def rows(path):
    with open(path, newline="") as f:
        rd = csv.reader(f)
        head = next(rd)
        return head, [r for r in rd if r]


class Math(unittest.TestCase):
    def test_heading_diff(self):                                        # G1
        q = qmul(qaxis([0, 0, 1], 77), qmul(qaxis([1, 0, 0], 35), qaxis([0, 1, 0], -20)))
        for delta in (-170.0, -30.0, 0.0, 12.5, 179.0):
            d, tilt = mag_compare.heading_diff(qmul(qaxis([0, 0, 1], delta), q), q)
            self.assertAlmostEqual(d, delta, places=6)
            self.assertAlmostEqual(tilt, 0.0, places=6)
        d, tilt = mag_compare.heading_diff(qmul(qaxis([0, 0, 1], 20), qmul(qaxis([1, 0, 0], 3), q)), q)
        self.assertAlmostEqual(tilt, 3.0, places=6)
        self.assertAlmostEqual(d, 20.0, places=6)
        self.assertEqual(mag_compare.unwrap([170, -175, -160, 175]), [170, 185, 200, 175])


class Base(unittest.TestCase):
    faults = ()
    ahead = 0.0

    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="imu_mag_test_")
        self._settings = server.SETTINGS_FILE
        server.SETTINGS_FILE = os.path.join(self.tmp, "settings.json")
        port = free_port()
        self.sim = sim_board.Sim(port=port, faults=self.faults)
        self.sim.t0 -= self.ahead                          # the simulated person: 8 s still, 8 s bending, from t = 0
        threading.Thread(target=self.sim.run, daemon=True, name="sim").start()
        time.sleep(0.2)
        self.app = server.App(os.path.join(self.tmp, "data"))
        self.app.settings.update(record_extras=False, auto_fill=False, auto_rezero=False, beep=False)
        self.app.connect("wifi", f"127.0.0.1:{port}", remember=False)
        self.assertTrue(wait_for(lambda: self.app.link.connected and self.app.info.get("pods") and self.app.stat.get("up_s")),
                        "no link to the simulator")

    def tearDown(self):
        self.app.shutdown()
        self.sim.conn = None
        server.SETTINGS_FILE = self._settings
        shutil.rmtree(self.tmp, ignore_errors=True)

    def record(self, seconds, **who):
        r = self.app.start(dict({"date": "261207", "subject": "G01", "task": "bend"}, **who))
        self.assertTrue(r.get("ok", True), r)
        folder = self.app.rec.dir
        time.sleep(seconds)
        self.app.stop()
        self.assertTrue(wait_for(lambda: os.path.isfile(os.path.join(folder, "summary.json"))))
        return folder


class Off(Base):
    def test_off_by_default(self):                                      # G2
        st = self.app.status()["mag"]
        self.assertEqual((st["supported"], st["hz"], st["want_hz"], st["imus"]), (True, 0, 0, None))
        self.assertEqual(self.sim.mag_us, 0)
        folder = self.record(1.0)
        self.assertFalse(os.path.exists(os.path.join(folder, "mag.csv")))
        self.assertIsNone(jload(os.path.join(folder, "session.json"))["magnetometer"])
        head, _ = rows(os.path.join(folder, "imu.csv"))
        self.assertEqual(len(head), 3 + 6 * 6 + 6)


class On(Base):
    ahead = 2.0

    def test_switch_and_status(self):                                   # G3
        self.assertTrue(self.app.set_mag_hz(10))
        self.assertEqual(self.sim.mag_us, 100000)
        self.assertEqual(jload(server.SETTINGS_FILE)["mag_hz"], 10)
        self.assertTrue(wait_for(lambda: (self.app.status()["mag"]["imus"] or {}).get("S2", {}).get("delta_deg") is not None))
        st = self.app.status()["mag"]
        self.assertEqual((st["supported"], st["hz"], st["want_hz"]), (True, 10.0, 10))
        self.assertEqual(set(st["imus"]), {"T1", "T7", "T12", "L3", "L5", "S2"})
        s2 = st["imus"]["S2"]
        self.assertEqual((s2["rv_acc"], s2["mag_acc"]), (3, 3))
        self.assertTrue(45 < s2["field_uT"] < 60, s2)
        self.assertTrue(wait_for(lambda: self.app.status()["mag"]["rv_hz"].get("T1") == "10.0", 4))
        with self.assertRaises(ValueError):
            self.app.set_mag_hz(25)
        self.assertTrue(self.app.set_mag_hz(0))
        self.assertEqual(self.sim.mag_us, 0)
        self.assertTrue(wait_for(lambda: self.app.status()["mag"]["imus"] is None))

    def test_trial_and_comparison(self):                                # G4, G5, G9
        self.assertTrue(self.app.set_mag_hz(10))
        phase = lambda: (time.perf_counter() - self.sim.t0) % 16.0
        self.assertTrue(wait_for(lambda: 6.0 <= phase() <= 6.3, 17))      # 1.7 s before the bend starts
        folder = self.record(11.5)                         # ~1.7 s still, 8 s bend and back, ~1.8 s still
        head, imu = rows(os.path.join(folder, "imu.csv"))
        self.assertEqual(len(head), 3 + 6 * 6 + 6, "imu.csv must not change")
        mh, mag = rows(os.path.join(folder, "mag.csv"))
        self.assertEqual(mh[:2] + mh[2:14], ["frame", "pc_time_s"] + [f"T1_{c}" for c in recorder.MAG_COLS])
        self.assertEqual(len(mh), 2 + 6 * 12)
        dur = len(imu) / 100.0
        self.assertTrue(0.9 * dur * 10 <= len(mag) <= 1.1 * dur * 10 + 2, (len(mag), dur))
        frames = {int(r[0]) for r in imu}
        self.assertTrue(all(int(r[0]) in frames for r in mag[:-1]), "mag.csv rows join imu.csv by frame")
        meta, summ = jload(os.path.join(folder, "session.json")), jload(os.path.join(folder, "summary.json"))
        self.assertEqual(meta["magnetometer"]["rate_hz"], 10.0)
        self.assertTrue(9.0 <= summ["rates_hz"]["S2"]["rv"] <= 11.0, summ["rates_hz"])
        self.assertTrue(wait_for(lambda: os.path.isfile(os.path.join(folder, mag_compare.JSON_NAME))))
        res = jload(os.path.join(folder, mag_compare.JSON_NAME))
        imus, pairs = res["imus"], {p["pair"]: p for p in res["pairs"]}
        self.assertEqual(list(pairs), ["T1-T7", "T7-T12", "T12-L3", "L3-L5", "L5-S2"])
        self.assertTrue(9.0 <= imus["S2"]["range_deg"] <= 11.0, imus["S2"])          # simulated: 10 deg at full bend
        self.assertLess(imus["T1"]["range_deg"], 0.6)                                # simulated: none
        self.assertTrue(3.3 <= pairs["L5-S2"]["range_deg"] <= 4.7, pairs["L5-S2"])   # 10 - 6
        self.assertTrue(2.3 <= pairs["L3-L5"]["range_deg"] <= 3.7, pairs["L3-L5"])   # 6 - 3
        self.assertLess(pairs["T1-T7"]["range_deg"], 1.1)                            # 0.5
        for p in pairs.values():
            self.assertTrue(p["return"]["still_start"] and p["return"]["still_end"], p)
            self.assertLess(p["return"]["game_deg"], 0.5, p)
            self.assertLess(p["return"]["rv_deg"], 0.5, p)
            self.assertLess(abs(p["end_minus_start_deg"]), 0.5, p)
        self.assertGreater(pairs["L5-S2"]["rel_max"]["rv_deg"], pairs["L5-S2"]["rel_max"]["game_deg"] - 4.7)
        for v in imus.values():
            self.assertLess(v["tilt_mismatch_deg"]["max"], 0.5, v)
            self.assertTrue(45 < v["field_uT"]["mean"] < 65, v)
            self.assertEqual(v["rv_accuracy"]["3"], v["samples"])
        self.assertTrue(res["series"]["dd"]["L5-S2"]["t"])
        # G5: half of the rows never arrived; the SD copy has them
        n_all = imus["S2"]["samples"]
        with open(os.path.join(folder, "mag.csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(mh)
            w.writerows(mag[::2])
        self.assertLess(mag_compare.analyse(folder)["imus"]["S2"]["samples"], 0.6 * n_all)
        sd = self.sim.last_trial
        self.assertIn(",S2_mw,", self.sim.files[sd].split(b"\n", 1)[0].decode())
        with open(os.path.join(folder, "sd_" + sd), "wb") as f:
            f.write(self.sim.files[sd])
        summ["sd_file"] = sd
        recorder.write_json(os.path.join(folder, "summary.json"), summ)
        again = mag_compare.analyse(folder)
        self.assertGreaterEqual(again["imus"]["S2"]["samples"], n_all - 2)
        self.assertEqual(again["source"], ["mag.csv", "sd_" + sd])
        self.assertEqual(recorder.fill_from_sd(folder)["still_missing"], 0)          # the SD copy's extra columns do no harm

    def test_late_packet(self):                                         # G9
        rec = recorder.Recording(os.path.join(self.tmp, "d2"), {"date": "261207", "subject": "G02", "task": "x"}, ["T1", "T7"], mag=True)
        rec.begin("-")
        f = lambda n: {"frame": n, "q": [[1, 0, 0, 0]] * 2, "ok": [1, 1], "fresh": [1, 1], "age_us": [0, 0]}
        m = lambda n: {"frame": n, "qm": [[1, 0, 0, 0]] * 2, "rv_err": [0.05] * 2, "mag": [[0, 30, -40]] * 2,
                       "rv_acc": [3, 3], "mag_acc": [3, 2], "rv_new": [1, 0], "mag_new": [1, 1]}
        for n in range(5):
            rec.frame(f(n), n * 10000, time.time())
        rec.mag_row(m(2), time.time())                     # arrives after frames 3 and 4
        rec.close()
        _, mag = rows(os.path.join(rec.dir, "mag.csv"))
        self.assertEqual([r[0] for r in mag], ["2"])
        self.assertEqual(mag[0][10:14], ["3", "3", "1", "1"])
        self.assertEqual(mag[0][22:26], ["3", "2", "0", "1"])

    def test_not_while_recording_and_after_reboot(self):                # G6
        self.assertTrue(self.app.set_mag_hz(50))
        self.assertEqual(self.sim.mag_us, 20000)
        self.app.start({"date": "261207", "subject": "G01", "task": "bend"})
        with self.assertRaises(RuntimeError):
            self.app.set_mag_hz(0)
        self.assertEqual(self.sim.mag_us, 20000)
        self.app.stop()
        self.assertTrue(wait_for(lambda: self.app.state == "idle"))
        self.assertTrue(wait_for(lambda: float(self.app.stat.get("up_s", 0)) >= 1, 8))
        self.app.reset({"what": "teensy"})
        self.assertTrue(wait_for(lambda: self.sim.mag_us == 0, 4))
        self.assertTrue(wait_for(lambda: self.sim.mag_us == 20000 and self.app.mag_us == 20000, 12), "not switched on again after the restart")

    def test_excluded(self):                                            # G8
        self.app.set_excluded({"name": "T7", "exclude": True})
        self.assertTrue(self.app.set_mag_hz(50))
        folder = self.record(1.0)
        mh, mag = rows(os.path.join(folder, "mag.csv"))
        self.assertEqual(len(mh), 2 + 5 * 12)
        self.assertFalse([h for h in mh if h.startswith("T7_")])
        self.assertTrue(mag and all(len(r) == len(mh) for r in mag))
        self.assertNotIn("T7", self.app.status()["mag"]["imus"] or {"x": 1})


class OldFirmware(Base):
    faults = ("fw24",)

    def test_not_supported(self):                                       # G7
        self.assertFalse(self.app.status()["mag"]["supported"])
        self.assertFalse(self.app.set_mag_hz(10))
        self.assertTrue([d for _, d in self.app.logbuf if "older than 2.5" in d["text"]])
        folder = self.record(0.8)
        self.assertFalse(os.path.exists(os.path.join(folder, "mag.csv")))
        self.assertTrue(os.path.isfile(os.path.join(folder, "imu.csv")))


if __name__ == "__main__":
    unittest.main()
