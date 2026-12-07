"""Start / stop beep (Settings > IMU recording > Beep when a recording starts and stops), with no hardware.

The server asks for a tone (App.beep, sent to the GUI pages as stream message "b"), one page plays it and reports when
the tone began (POST /api/beep -> App.beep_played). The fake board of test_gopro.py.

  B1  a start asks for the "start" tone once the board confirmed; the report writes a beep_start row into events.csv
      at the reported time (now - age_ms) with the newest IMU frame / board time that had arrived by then
  B2  a second report of the same tone (another GUI page) and a report of an unknown tone are not logged
  B3  Stop asks for the "stop" tone before 'E' is sent to the board; a report that arrives after the recording was
      closed is still appended to events.csv (after the "stop" row)
  B4  the switch is saved in settings.json ("beep") and read by the next server start; off: no tone is asked and
      events.csv has no beep_* row
  B5  the tone is asked for every kind of recording that goes through start / stop (task, still hold, jig)
  B6  Review data: the beep rows are events with a time on the recording's axis; "start" / "stop" stay as they were

    python -m unittest host.tests.test_beep -v        (from imu_wireless/)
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
from test_extras import INFO  # noqa: E402
from test_gopro import TimedBoard  # noqa: E402

WHO = {"date": "261206", "subject": "B01", "task": "flexion", "trial": 1}


def events(folder):
    with open(os.path.join(folder, "events.csv"), newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


class Beep(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="imu_beep_test_")
        self._settings = server.SETTINGS_FILE
        server.SETTINGS_FILE = os.path.join(self.tmp, "settings.json")
        self.app = self.new_app()

    def new_app(self):
        app = server.App(os.path.join(self.tmp, "data"))
        self.board = TimedBoard(app)
        app.link.send = self.board.send
        app.link.connected = True
        app.link.kind, app.link.addr = "wifi", "test:3333"
        self.board.text(INFO)
        app.settings["record_extras"] = False
        return app

    def tearDown(self):
        self.app.emg.shutdown()
        self.app.gopro.shutdown()
        server.SETTINGS_FILE = self._settings
        shutil.rmtree(self.tmp, ignore_errors=True)

    def folder(self, res):
        return os.path.join(self.tmp, "data", res["rel"])

    def test_b1_b2_start_tone_logged_once(self):
        self.assertEqual(self.app.beep["n"], 0)
        self.board.stream(20)                                 # live frames before the start
        j = self.app.start(dict(WHO))
        b = dict(self.app.beep)
        self.assertEqual((b["n"], b["kind"]), (1, "start"))
        self.assertGreaterEqual(b["t"], self.board.times["S"])     # asked after 'S' was sent and confirmed
        self.board.stream(30)                                 # 30 frames of the recording (the fake board counts on: 20..49)
        time.sleep(0.12)
        t_report = time.time()
        r = self.app.beep_played({"n": 1, "kind": "start", "hz": 1320, "ms": 350, "latency_ms": 12.3, "age_ms": 100})
        self.assertTrue(r["logged"])
        self.assertAlmostEqual(r["t"], t_report - 0.1, delta=0.03)
        rows = [e for e in events(self.folder(j)) if e["kind"] == "beep_start"]
        self.assertEqual(len(rows), 1)
        self.assertAlmostEqual(float(rows[0]["pc_time_s"]), r["t"], delta=0.001)
        self.assertEqual(rows[0]["frame"], "49")              # newest frame that had arrived at the tone's time
        self.assertEqual(rows[0]["t_us"], str(1_000_000 + 49 * 10000))
        self.assertIn("1320 Hz 350 ms", rows[0]["text"])
        # B2: a second page, an unknown tone
        self.assertFalse(self.app.beep_played({"n": 1, "age_ms": 0})["logged"])
        self.assertFalse(self.app.beep_played({"n": 7, "age_ms": 0})["logged"])
        self.assertEqual(len([e for e in events(self.folder(j)) if e["kind"].startswith("beep")]), 1)
        self.app.stop()

    def test_b3_stop_tone_before_the_board_stops(self):
        j = self.app.start(dict(WHO))
        self.board.stream(50)
        self.app.beep_played({"n": 1, "age_ms": 0, "hz": 1320, "ms": 350})
        self.app.stop()
        b = dict(self.app.beep)
        self.assertEqual((b["n"], b["kind"]), (2, "stop"))
        self.assertLessEqual(b["t"], self.board.times["E"])   # asked before the board was told to stop
        r = self.app.beep_played({"n": 2, "age_ms": 30, "hz": 440, "ms": 350})    # the recording is closed by now
        self.assertTrue(r["logged"])
        kinds = [e["kind"] for e in events(self.folder(j))]
        self.assertEqual([k for k in kinds if k in ("start", "beep_start", "stop", "beep_stop")],
                         ["start", "beep_start", "stop", "beep_stop"])
        row = [e for e in events(self.folder(j)) if e["kind"] == "beep_stop"][0]
        self.assertEqual(row["frame"], "49")
        self.assertIn("440 Hz", row["text"])

    def test_b4_switch_saved_and_off_is_silent(self):
        self.assertTrue(self.app.settings["beep"])            # on by default
        self.app.settings["beep"] = False
        server.save_settings({"beep": False})
        with open(server.SETTINGS_FILE, encoding="utf-8") as f:
            self.assertIs(json.load(f)["beep"], False)
        self.app.emg.shutdown()
        self.app.gopro.shutdown()
        self.app = self.new_app()                             # the next server start
        self.assertIs(self.app.settings["beep"], False)
        j = self.app.start(dict(WHO))
        self.board.stream(10)
        self.app.stop()
        self.assertEqual(self.app.beep["n"], 0)
        self.assertFalse(self.app.beep_played({"n": 1, "age_ms": 0})["logged"])
        self.assertEqual([e["kind"] for e in events(self.folder(j)) if e["kind"].startswith("beep")], [])

    def test_b5_every_kind_of_recording(self):
        n = 0
        for task in ("flexion", "calstill", "calbend", "calrezero", "jigcal"):
            self.app.start(dict(WHO, task=task))
            self.assertEqual((self.app.beep["n"], self.app.beep["kind"]), (n + 1, "start"), task)
            self.board.stream(5)
            self.app.stop()
            self.assertEqual((self.app.beep["n"], self.app.beep["kind"]), (n + 2, "stop"), task)
            n += 2
            time.sleep(0.05)

    def test_b6_review_events(self):
        j = self.app.start(dict(WHO))
        self.board.stream(100)
        self.app.beep_played({"n": 1, "age_ms": 0, "hz": 1320, "ms": 350})
        self.board.stream(100)
        self.app.stop()
        self.app.beep_played({"n": 2, "age_ms": 0, "hz": 440, "ms": 350})
        d = review_data.load(self.folder(j), self.app.data_dir)
        ev = {e["type"]: e for e in d["events"]}
        for k in ("start", "beep_start", "stop", "beep_stop"):
            self.assertIn(k, ev)
        self.assertAlmostEqual(ev["beep_start"]["t"], 0.99, delta=0.011)     # frame 99 of 200 at 100 Hz
        self.assertAlmostEqual(ev["beep_stop"]["t"], 1.99, delta=0.011)


if __name__ == "__main__":
    unittest.main()
