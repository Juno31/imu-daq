"""Record IMU off (Settings > IMU recording): trials with EMG and / or video only, with no hardware.

The simulated Trigno SDK server (sim_delsys.py), simulated GoPros (sim_gopro.py) and the fake board of test_extras.py.

  N1  the switch is saved in settings.json ("record_imu") and read again by the next server start; going off closes
      the link to the board, and a connect is refused while it is off
  N2  off with EMG and video off too: a start is refused (nothing to record), no folder is left
  N3  off with EMG on: the trial has the EMG files, events.csv and session / summary.json ("imu_recording": false,
      0 frames, duration from the PC clock) and no imu.csv; nothing is sent to the board
  N4  off: the IMU calibration recordings (still hold, forward bend, re-zero, jig) are refused
  N5  off with EMG that does not start (not required) and no camera: refused, no folder is left
  N6  off with video only: the cameras record, video.json and gopro_* rows are written, no imu.csv
  N7  Review data of such a trial: no IMU, EMG from t = 0, events and the video offset on the PC-clock axis; the
      recordings list marks it "no_imu"
  N8  frames that still arrive (a board left connected) are not written into such a trial
  N9  on again: the link is opened again and a trial records the IMUs as before

    python -m unittest host.tests.test_imu_off -v        (from imu_wireless/)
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

import review_data  # noqa: E402
import server  # noqa: E402
import sim_delsys  # noqa: E402
import sim_gopro  # noqa: E402
from test_extras import INFO  # noqa: E402
from test_gopro import TimedBoard, wait_for  # noqa: E402

def jload(path):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


WHO = {"date": "261206", "subject": "N01", "task": "flexion", "trial": 1}


class ImuOff(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="imu_off_test_")
        self._settings = server.SETTINGS_FILE
        server.SETTINGS_FILE = os.path.join(self.tmp, "settings.json")
        self.sim, self.srvs = None, []
        self.app = self.new_app()

    def new_app(self):
        app = server.App(os.path.join(self.tmp, "data"))
        self.board = TimedBoard(app)
        self.opened, self.closed = [], []
        app.link.send = self.board.send
        app.link.connect = lambda kind, addr: self.opened.append((kind, addr))
        close = app.link.close
        app.link.close = lambda: (self.closed.append(1), setattr(app.link, "connected", False), close())[-1]
        app.link.connected = True
        app.link.kind, app.link.addr, app.link.want = "wifi", "test:3333", ("wifi", "test:3333")
        self.board.text(INFO)
        app.settings["record_extras"] = False
        return app

    def tearDown(self):
        self.app.emg.shutdown()
        self.app.gopro.shutdown()
        if self.sim:
            self.sim.close()
        for s in self.srvs:
            s.shutdown()
        server.SETTINGS_FILE = self._settings
        shutil.rmtree(self.tmp, ignore_errors=True)

    def emg_on(self):
        self.sim = sim_delsys.SimTrigno(pattern=True)
        self.app.emg.ports = self.sim.ports
        self.app.emg.set_cfg({"enabled": True, "host": "127.0.0.1", "names": {"1": "ESL", "2": "ESR"}})
        self.app.emg.connect()

    def cams_on(self, n=1):
        addrs = []
        for _ in range(n):
            _c, a, s = sim_gopro.start_background()
            self.srvs.append(s)
            addrs.append(a)
        self.app.gopro.set_cfg({"enabled": True, "manual_ips": addrs})
        self.app.gopro.request("connect")
        self.assertTrue(wait_for(lambda: len(self.app.gopro.online()) == n, 15), "cameras did not connect")

    def trials(self):
        d = os.path.join(self.app.data_dir, "261206", "N01")
        return sorted(os.listdir(d)) if os.path.isdir(d) else []

    def events(self, d):
        with open(os.path.join(d, "events.csv"), newline="", encoding="utf-8") as f:
            return list(csv.DictReader(f))

    # ---------------- N1 ----------------
    def test_saved_and_link_closed(self):
        self.assertTrue(self.app.status()["settings"]["record_imu"])           # default: on
        self.app.set_record_imu(False)
        self.assertEqual(len(self.closed), 1)
        st = self.app.status()
        self.assertFalse(st["settings"]["record_imu"])
        self.assertEqual(st["state"], "disconnected")
        self.assertFalse(jload(server.SETTINGS_FILE)["record_imu"])
        with self.assertRaisesRegex(RuntimeError, "IMU recording is off"):
            self.app.connect("wifi", "192.168.4.1:3333")
        self.assertEqual(self.opened, [])
        app2 = server.App(os.path.join(self.tmp, "data"))                       # the next server start
        self.assertFalse(app2.imu_on)
        app2.auto_connect()                                                     # does not open a link
        self.assertIsNone(app2.link.want)

    def test_not_changed_while_recording(self):
        self.board.stream(20)
        self.app.start(WHO)
        with self.assertRaisesRegex(RuntimeError, "stop the recording first"):
            self.app.set_record_imu(False)
        self.app.stop()
        self.assertTrue(self.app.imu_on)

    # ---------------- N2 ----------------
    def test_nothing_to_record(self):
        self.app.set_record_imu(False)
        with self.assertRaisesRegex(RuntimeError, "nothing to record"):
            self.app.start(WHO)
        self.assertEqual(self.trials(), [])
        self.assertEqual(self.app.status()["state"], "disconnected")

    # ---------------- N3 N7 ----------------
    def test_emg_only_trial(self):
        self.emg_on()
        self.app.set_record_imu(False)
        self.board.sent.clear()
        r = self.app.start(WHO)
        self.assertEqual((r["imu"], r["emg"], r["sd_file"]), (False, True, None))
        st = self.app.status()
        self.assertEqual(st["state"], "recording")
        self.assertFalse(st["rec"]["imu"])
        self.app.marker("lift")
        time.sleep(0.6)
        out = self.app.stop()
        self.assertEqual(self.board.sent, [], "commands were sent to the board")
        self.assertEqual(self.app.status()["state"], "disconnected")
        d = os.path.join(self.app.data_dir, r["rel"])
        files = set(os.listdir(d))
        self.assertNotIn("imu.csv", files)
        self.assertNotIn("spine_cal.json", files)
        self.assertTrue({"emg.csv", "emg.json", "events.csv", "session.json", "summary.json"} <= files, files)
        sess, summ = jload(os.path.join(d, "session.json")), jload(os.path.join(d, "summary.json"))
        self.assertIs(sess["imu_recording"], False)
        self.assertEqual(sess["imus"], [])
        self.assertIs(summ["imu_recording"], False)
        self.assertEqual((summ["frames"], summ["missing"], summ["sd_file"]), (0, 0, None))
        self.assertGreater(summ["duration_s"], 0.5)
        self.assertLess(summ["duration_s"], 3.0)
        self.assertGreater(out["summary"]["emg_samples"]["emg"], 800)                 # 0.6 s + tail at 2000 Hz
        with open(os.path.join(d, "emg.csv")) as f:
            self.assertGreater(sum(1 for _ in f), 800)
        ev = self.events(d)
        kinds = [e["kind"] for e in ev]
        for k in ("start", "marker", "stop", "emg_start_sent", "emg_stop_sent"):
            self.assertIn(k, kinds)
        self.assertTrue(all(e["frame"] == "" and e["t_us"] == "" for e in ev), "a board frame / time in a no-IMU trial")
        # N7: Review
        D = review_data.load(d, self.app.data_dir)
        self.assertIsNone(D["imu"])
        self.assertTrue(D["meta"]["no_imu"])
        self.assertEqual(D["emg"]["t0"], 0.0)
        self.assertGreaterEqual(len(D["emg"]["channels"]), 2)
        mk = next(e for e in D["events"] if e["type"] == "marker")
        self.assertTrue(0.0 <= mk["t"] <= 0.5, mk)                              # pressed right after the start
        row = next(s for s in review_data.sessions(self.app.data_dir) if s["rel"] == r["rel"])
        self.assertTrue(row["no_imu"])
        self.assertGreater(row["samples"], 800)

    # ---------------- N4 ----------------
    def test_imu_calibrations_refused(self):
        self.emg_on()
        self.app.set_record_imu(False)
        for task in ("calstill", "calbend", "calrezero", "jigcal"):
            with self.assertRaisesRegex(RuntimeError, "IMU recording is off"):
                self.app.start(dict(WHO, task=task))
        self.assertEqual(self.trials(), [])
        with self.assertRaisesRegex(RuntimeError, "IMU recording is off"):
            self.app._auto_rezero_step(manual=True)
        self.assertEqual(self.app._auto_rezero_step()["state"], "off")

    # ---------------- N5 ----------------
    def test_emg_does_not_start(self):
        import socket
        s = socket.socket()
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
        s.close()                                      # nothing listens here
        self.app.emg.ports = (port, port + 3, port + 4)
        self.app.emg.set_cfg({"enabled": True, "tcu_auto": False})
        self.app.set_record_imu(False)
        with self.assertRaisesRegex(RuntimeError, "nothing was started"):
            self.app.start(WHO)
        self.assertEqual(self.trials(), [])
        self.assertIsNone(self.app.status()["rec"])
        self.assertEqual(self.app.status()["state"], "disconnected")

    # ---------------- N6 N7 ----------------
    def test_video_only_trial(self):
        self.cams_on(1)
        self.app.set_record_imu(False)
        r = self.app.start(WHO)
        self.assertEqual((r["imu"], r["emg"], len(r["video"])), (False, False, 1))
        time.sleep(0.4)
        self.app.stop()
        d = os.path.join(self.app.data_dir, r["rel"])
        self.assertNotIn("imu.csv", os.listdir(d))
        self.assertTrue(os.path.isfile(os.path.join(d, "video", "video.json")))
        kinds = [e["kind"] for e in self.events(d)]
        for k in ("gopro_start_sent", "gopro_start_encoding", "start", "stop", "gopro_stop_sent"):
            self.assertIn(k, kinds)
        D = review_data.load(d, self.app.data_dir)
        self.assertIsNone(D["imu"])
        self.assertIsNone(D["emg"])
        cam = D["video"]["cams"][0]
        self.assertIsNotNone(cam["window_s"], "no timestamp window for the video offset")
        self.assertLess(cam["offset_s"], 0.0)                                   # the camera started before the trial's start row
        self.assertGreater(cam["offset_s"], -5.0)

    # ---------------- N8 ----------------
    def test_stray_frames_not_recorded(self):
        self.emg_on()
        self.app.set_record_imu(False)
        r = self.app.start(WHO)
        self.board.stream(30)                          # a board that still sends
        st = self.app.status()["rec"]
        self.assertEqual((st["frames"], st["missing"]), (0, 0))
        self.app.stop()
        self.assertNotIn("imu.csv", os.listdir(os.path.join(self.app.data_dir, r["rel"])))

    # ---------------- N9 ----------------
    def test_on_again(self):
        self.app.set_record_imu(False)
        self.app.set_record_imu(True)
        self.assertEqual(self.opened, [("wifi", "test:3333")])                  # the link that was open before
        self.assertTrue(jload(server.SETTINGS_FILE)["record_imu"])
        self.app.link.connected = True                                         # the (fake) board is back
        self.app.state = "idle"
        self.board.stream(20)
        r = self.app.start(WHO)
        self.board.stream(50)
        self.app.stop()
        d = os.path.join(self.app.data_dir, r["rel"])
        summ, sess = jload(os.path.join(d, "summary.json")), jload(os.path.join(d, "session.json"))
        self.assertEqual(summ["frames"], 50)
        self.assertNotIn("imu_recording", summ)
        self.assertIs(sess["imu_recording"], True)
        self.assertTrue(os.path.isfile(os.path.join(d, "imu.csv")))


if __name__ == "__main__":
    unittest.main()
