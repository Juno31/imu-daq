"""IMU restarts: why an IMU was lost, whether its heading survived, and the restart log (firmware 2.4), with no
hardware: the board simulator (sim_board.py) sends the firmware's lines.

  L1  lost through I2C errors and found again without a reset ("state=lost why=i2c", "state=ok kept=1"): NOT a restart
      - the IMU's start time (imu_starts.json) is unchanged, so the calibration stays valid; the log has both rows
  L2  lost and reset by the board ("kept=0 reset=host"): a restart from the moment it runs again
  L3  the chip restarted by itself ("why=selfreset"): a restart from the moment it was lost
  L4  firmware 2.3 (no cause, every loss is a reset): a restart, as before
  L5  the Teensy started again (up_s went back): one "teensy_boot" row with the decoded cause; every IMU restarted
  L6  data/imu_restart_log.csv holds every row (header once); the status has the per-IMU counts
  L7  a recording's events.csv gets the glitch / restart rows
  L8  I2C clock while streaming: 100 / 200 / 400 kHz is sent as #S1 / #S2 / #S4 and read back from @info; a wrong
      value and firmware 2.3 are refused
  L9  an excluded IMU: logged, but no warning line
  L11 firmware 2.7: where the fault was (nomux / noimu / errs) and the IMU's own reset cause ("@imuid") reach the CSV
  L12 firmware 2.7 supply monitor: "@stat .. vmin=" and "@vdip" reach the CSV
  L13 an imu_restart_log.csv with the old columns is kept aside and a new one started; incidents group close rows
  L14 calibration phase: jig alignment saved and no still hold since = "jig->still"
  L10 firmware 2.6: IMUs that ran on through a Teensy restart ("state=ok kept=1 .. boot=1") are not restarts; the others are

    python -m unittest host.tests.test_restart_log -v        (from imu_wireless/; standard library only)
"""
import csv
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

import server  # noqa: E402
import sim_board  # noqa: E402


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


class Base(unittest.TestCase):
    faults = ()

    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="imu_restart_test_")
        self._settings = server.SETTINGS_FILE
        server.SETTINGS_FILE = os.path.join(self.tmp, "settings.json")
        port = free_port()
        self.sim = sim_board.Sim(port=port, faults=self.faults)
        threading.Thread(target=self.sim.run, daemon=True, name="sim").start()
        time.sleep(0.2)
        self.app = server.App(os.path.join(self.tmp, "data"))
        self.app.settings.update(record_extras=False, auto_fill=False, auto_rezero=False)
        self.app.connect("wifi", f"127.0.0.1:{port}", remember=False)
        self.assertTrue(wait_for(lambda: self.app.link.connected and self.app.info.get("pods") and self.app.stat.get("up_s")),
                        "no link to the simulator")

    def tearDown(self):
        self.app.shutdown()
        self.sim.conn = None
        server.SETTINGS_FILE = self._settings
        shutil.rmtree(self.tmp, ignore_errors=True)

    def rows(self, kind=None, target=None):
        with self.app.lock:
            return [e for e in self.app.restart_log if (kind is None or e["kind"] == kind) and (target is None or e["target"] == target)]

    def logged(self, word):
        return [d for _, d in self.app.logbuf if word in d["text"]]


class RestartLog(Base):
    def test_kept_heading_is_not_a_restart(self):                       # L1
        t_before = dict(self.app.imu_started)
        self.sim.lose(1, why="i2c", kept=True, down_ms=60)
        self.assertTrue(wait_for(lambda: self.rows("imu_back", "T7")), "no 'back' row")
        self.assertEqual(self.app.imu_started.get("T7"), t_before.get("T7"), "a kept heading must not count as a restart")
        lost, back = self.rows("imu_lost", "T7")[0], self.rows("imu_back", "T7")[0]
        self.assertEqual(lost["cause"], "i2c")
        self.assertEqual((back["cause"], back["kept"], back["reset_by"], back["down_ms"]), ("i2c", True, "none", "60"))
        self.assertFalse(self.rows("imu_restart"))
        self.assertTrue(self.logged("T7: back after 60 ms without a reset - heading kept"))
        self.assertNotIn("T7", self.app.pod_pending)

    def test_reset_by_the_board_is_a_restart(self):                     # L2
        t0 = self.app.imu_started.get("L3", 0)
        t_lost = time.time()
        self.sim.lose(3, why="i2c", kept=False, reset_by="host", down_ms=300)
        self.assertTrue(wait_for(lambda: self.rows("imu_restart", "L3")), "no restart row")
        self.assertGreater(self.app.imu_started["L3"], max(t0, t_lost + 0.2), "restart time = when it ran again")
        r = self.rows("imu_restart", "L3")[0]
        self.assertEqual((r["cause"], r["kept"], r["reset_by"]), ("i2c", False, "host"))
        self.assertTrue(self.logged("L3: restarted after 300 ms (the board had to reset it) - new heading"))

    def test_self_reset_is_a_restart_at_once(self):                     # L3
        t0 = time.time()
        self.sim.lose(5, why="selfreset", kept=False, down_ms=400)
        self.assertTrue(wait_for(lambda: self.rows("imu_lost", "S2")))
        self.assertTrue(wait_for(lambda: self.app.imu_started.get("S2", 0) >= t0), "self reset: restarted when lost")
        self.assertNotIn("S2", self.app.pod_pending)
        self.assertTrue(wait_for(lambda: self.rows("imu_restart", "S2")))
        self.assertEqual(self.rows("imu_restart", "S2")[0]["reset_by"], "self")
        self.assertTrue(self.logged("the IMU chip restarted by itself"))

    def test_teensy_boot(self):                                         # L5
        self.assertTrue(wait_for(lambda: float(self.app.stat.get("up_s", 0)) >= 2, 8))
        t0 = time.time()
        self.app.reset({"what": "teensy"})
        self.assertTrue(wait_for(lambda: self.rows("teensy_boot"), 12), "no boot row")
        b = self.rows("teensy_boot")[0]
        self.assertIn("SRC_SRSR 0x2", b["note"])
        self.assertIn("software reset request", b["note"])
        self.assertTrue(all(self.app.imu_started.get(n, 0) >= t0 - 1 for n in self.app.names))
        self.assertEqual(self.app.restart_summary()["boots"], 1)

    def test_teensy_boot_imus_ran_on(self):                             # L10
        self.assertTrue(wait_for(lambda: float(self.app.stat.get("up_s", 0)) >= 2, 8))
        before = dict(self.app.imu_started)
        self.sim.boot_keep = {0, 4}                                     # T1 and L5 keep running through the reboot
        t0 = time.time()
        self.app.reset({"what": "teensy"})
        self.assertTrue(wait_for(lambda: self.rows("teensy_boot") and self.rows("imu_back", "L5"), 12), "no boot row")
        for n in ("T1", "L5"):
            self.assertEqual(self.app.imu_started.get(n), before.get(n), f"{n} kept running: its start time must not move")
            self.assertEqual(self.rows("imu_back", n)[0]["cause"], "boot")
        for n in ("T7", "T12", "L3", "S2"):
            self.assertGreaterEqual(self.app.imu_started.get(n, 0), t0 - 1, f"{n} restarted")
        self.assertTrue(self.logged("T1: still running after the Teensy restart") and self.logged("L5: still running after"))
        self.assertTrue(self.logged("ran on and kept the heading"))
        self.assertFalse(self.logged("every IMU has a new heading"))

    def test_csv_and_counts(self):                                      # L6
        self.sim.lose(0, why="i2c", kept=True, down_ms=50)
        self.sim.lose(2, why="silent", kept=False, reset_by="unknown", down_ms=120)
        self.assertTrue(wait_for(lambda: self.rows("imu_back", "T1") and self.rows("imu_restart", "T12")))
        with open(os.path.join(self.app.data_dir, "imu_restart_log.csv"), newline="", encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(sorted((r["kind"], r["target"], r["cause"], r["heading_kept"], r["reset_by"]) for r in rows),
                         sorted([("imu_lost", "T1", "i2c", "", ""), ("imu_back", "T1", "i2c", "1", "none"),
                                 ("imu_lost", "T12", "silent", "", ""), ("imu_restart", "T12", "silent", "0", "unknown")]))
        self.assertTrue(all(r["fw"] == "2.5" and r["i2c_khz"] == "400" and r["link"] == "wifi" for r in rows))
        s = self.app.status()["conn"]["restarts"]
        self.assertEqual(s["per"]["T1"], {"i2c": 1, "silent": 0, "selfreset": 0, "other": 0, "kept": 1, "restarted": 0})
        self.assertEqual(s["per"]["T12"], {"i2c": 0, "silent": 1, "selfreset": 0, "other": 0, "kept": 0, "restarted": 1})
        self.assertTrue(s["fw_reports"])
        self.assertEqual(s["i2c_khz"], 400)
        self.assertIn("power-up", s["boot_cause"])

    def test_recording_events(self):                                    # L7
        self.app.start({"date": "261206", "subject": "R01", "task": "flexion", "trial": 1, "video": False, "emg": False})
        self.assertTrue(wait_for(lambda: self.app.rec is not None and self.app.rec.started), "recording did not start")
        folder = self.app.rec.dir
        self.sim.lose(4, why="i2c", kept=True, down_ms=40)
        self.sim.lose(0, why="i2c", kept=False, reset_by="host", down_ms=200)
        self.assertTrue(wait_for(lambda: self.rows("imu_back", "L5") and self.rows("imu_restart", "T1")))
        self.assertTrue(self.rows("imu_back", "L5")[0]["recording"].endswith("R01_flexion_trial01"))
        self.app.stop()
        self.assertTrue(wait_for(lambda: self.app.state == "idle", 10))
        with open(os.path.join(folder, "events.csv"), newline="", encoding="utf-8") as f:
            ev = {r["kind"]: r["text"] for r in csv.DictReader(f)}
        self.assertIn("L5 back without a reset, heading kept", ev.get("imu_glitch", ""))
        self.assertIn("T1 restarted, new heading", ev.get("imu_restart", ""))

    def test_i2c_clock(self):                                           # L8
        r = self.app.reset({"what": "i2c", "target": "100"})
        self.assertEqual(r["sent"], "#S1")
        self.assertTrue(wait_for(lambda: self.app.info.get("i2c") == "100000"), "@info did not report 100 kHz")
        self.assertEqual(self.app.restart_summary()["i2c_khz"], 100)
        self.assertEqual(self.app.reset({"what": "i2c", "target": "400"})["sent"], "#S4")
        self.assertTrue(wait_for(lambda: self.app.info.get("i2c") == "400000"))
        with self.assertRaises(ValueError):
            self.app.reset({"what": "i2c", "target": "1000"})

    def test_excluded_imu_is_quiet(self):                               # L9
        self.app.set_excluded({"kind": "imu", "name": "T7", "exclude": True})
        self.sim.lose(1, why="i2c", kept=False, reset_by="host", down_ms=80)
        self.assertTrue(wait_for(lambda: self.rows("imu_restart", "T7")))
        self.assertFalse(self.logged("T7: lost"))
        self.assertFalse(self.logged("T7: restarted"))


class Firmware23(Base):
    faults = ("fw23",)

    def test_plain_lost_is_a_restart(self):                             # L4
        t0 = time.time()
        self.sim.lose(2, down_ms=100)
        self.assertTrue(wait_for(lambda: self.app.imu_started.get("T12", 0) >= t0), "2.3: every loss is a restart")
        self.assertEqual(self.rows("imu_lost", "T12")[0]["cause"], "")
        self.assertFalse(self.app.restart_summary()["fw_reports"])
        self.assertTrue(self.logged("T12: lost (mux A ch2)"))

    def test_i2c_clock_needs_24(self):                                  # L8
        with self.assertRaises(RuntimeError):
            self.app.reset({"what": "i2c", "target": "100"})


def csv_rows(app):
    with open(os.path.join(app.data_dir, "imu_restart_log.csv"), encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


class FaultLogging(Base):
    def test_where_and_cause(self):                                     # L11
        self.sim.lose(1, why="i2c", kept=False, reset_by="self", down_ms=50, extra=" nomux=0 noimu=4 errs=12")
        self.assertTrue(wait_for(lambda: self.rows("imu_restart", "T7")))
        self.sim.say("@imuid T7 cause=1 sw=3.2.13")
        self.assertTrue(wait_for(lambda: self.rows("imu_cause", "T7")))
        r = [x for x in csv_rows(self.app) if x["target"] == "T7"]
        back = [x for x in r if x["kind"] == "imu_restart"][0]
        self.assertEqual((back["nomux"], back["noimu"], back["i2c_errs_down"]), ("0", "4", "12"))
        cause = [x for x in r if x["kind"] == "imu_cause"][0]
        self.assertEqual((cause["cause"], cause["imu_reset_cause"]), ("power_on", "1"))
        self.assertIn("3.2.13", cause["note"])
        self.assertEqual(self.rows("imu_restart", "T7")[-1].get("imu_cause"), 1)
        self.assertTrue(self.logged("power-on reset"))
        self.sim.say("@imuid T1 cause=255 sw=0.0.0")                  # not known: no row
        time.sleep(0.3)
        self.assertFalse(self.rows("imu_cause", "T1"))

    def test_supply_monitor(self):                                      # L12
        self.app._on_text("@stat frame=1 rec=0 up_s=50 vmin=A:3010,B:-")
        self.app._on_text("@vdip bus=A min_mv=2400 ms=7 n=1")
        r = [x for x in csv_rows(self.app) if x["kind"] == "vdip"][0]
        self.assertEqual((r["target"], r["dip_min_mv"], r["dip_ms"]), ("A", "2400", "7"))
        self.assertEqual((r["vmin_a_mv"], r["vmin_b_mv"]), ("3010", ""))
        self.assertTrue(self.logged("supply dipped"))

    def test_old_columns_kept_aside_and_incidents(self):                # L13
        d = self.app.data_dir
        with open(os.path.join(d, "imu_restart_log.csv"), "w", encoding="utf-8") as f:
            f.write("time,pc_time_s,kind,target\n2026-12-07 11:00:00,1,teensy_boot,Teensy\n")
        with self.app.lock:
            self.app._restart_event("imu_lost", "T1", "i2c")
            self.app._restart_event("imu_lost", "T7", "i2c")
            first = self.app._incident
            self.app._incident_t -= 10                                  # 10 s later: a new incident
            self.app._restart_event("imu_lost", "T12", "i2c")
        old = [f for f in os.listdir(d) if f.startswith("imu_restart_log_until_")]
        self.assertEqual(len(old), 1)
        rows = csv_rows(self.app)
        self.assertEqual(list(rows[0].keys()), server.RESTART_COLS)
        self.assertEqual([r["incident"] for r in rows[:2]], [first, first])
        self.assertTrue(rows[2]["incident"])

    def test_cal_phase(self):                                           # L14
        with self.app.lock:
            self.app.cal_who = {"date": "261207", "subject": "S900"}
            self.app.spine_cal = None
            self.assertEqual(self.app._cal_phase(), "no_jig")
        import recorder
        sd = recorder.subject_dir(self.app.data_dir, "261207", "S900")
        os.makedirs(sd, exist_ok=True)
        recorder.write_json(os.path.join(sd, "jig_alignment.json"), {"when": "2026-12-07T08:36:14.808Z"})
        with self.app.lock:
            self.assertEqual(self.app._cal_phase(), "jig->still")
            self.app.spine_cal = {"when": "2026-12-07T08:49:35.463616Z"}
            self.assertEqual(self.app._cal_phase(), "calibrated")
            self.app._restart_event("imu_lost", "T1", "i2c")
        self.assertEqual(csv_rows(self.app)[-1]["cal_phase"], "calibrated")


if __name__ == "__main__":
    unittest.main()
