"""USB dongle link (kind "dongle") end to end against the board simulator in dongle mode (sim_board.Sim(dongle=True),
reached as "tcp:127.0.0.1:<port>" in place of a COM port), and the link test (linktest.py).

Validation criteria (set before the change):
  D1  connecting with kind "dongle" brings the board's @info; the status has the dongle's own status, the bridges it
      hears, radio_up, and the port reads "Dongle ..."
  D2  a recording over the dongle starts, stops and is saved; summary.json has the dongle's radio counters for the
      recording; the SD file is fetched through the dongle and is complete; the fetch speed is reported
  D3  no radio link (dongle still on USB): Start is refused with a message that names the radio; Stop during a
      recording is kept pending and sent when the radio link is back; the board is asked for @info again
  D4  dongle commands: pair <address>, pair any, rate N reach the dongle; bad values are refused before sending;
      nothing is sent on a WiFi link
  D5  link test: with 5 % of the frames dropped the measured loss is between 2 and 9 %, pings are answered, the
      radio counters are in the result, and the result is saved in data/link_tests
  D6  frame_stats: loss, gaps and the longest gap from known frame numbers; a constant clock offset and a drift
      between PC and board do not show up as delay
  D7  the WiFi link is unchanged: commands still go out as 'C' packets, status has no dongle
"""
import json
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

import linktest  # noqa: E402
import server  # noqa: E402
import sim_board  # noqa: E402


def free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def wait_for(cond, timeout=10.0):
    t = time.time() + timeout
    while time.time() < t:
        if cond():
            return True
        time.sleep(0.05)
    return False


class Base(unittest.TestCase):
    dongle, drop = True, 0.0

    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="imu_dongle_test_")
        self._settings = server.SETTINGS_FILE
        server.SETTINGS_FILE = os.path.join(self.tmp, "settings.json")
        port = free_port()
        self.sim = sim_board.Sim(drop=self.drop, port=port, dongle=self.dongle)
        threading.Thread(target=self.sim.run, daemon=True, name="sim").start()
        time.sleep(0.2)
        self.app = server.App(os.path.join(self.tmp, "data"))
        self.app.settings.update(record_extras=False, auto_fill=False)
        self.sent = []
        orig = self.app.link.send

        def spy(chars):
            self.sent.append(chars)
            return orig(chars)
        self.app.link.send = spy
        if self.dongle:
            self.app.connect("dongle", f"tcp:127.0.0.1:{port}", remember=False)
        else:
            self.app.connect("wifi", f"127.0.0.1:{port}", remember=False)
        self.assertTrue(wait_for(lambda: self.app.link.connected and self.app.info.get("pods")), "no link to the simulator")

    def tearDown(self):
        self.app.shutdown()
        self.sim.conn = None
        server.SETTINGS_FILE = self._settings
        shutil.rmtree(self.tmp, ignore_errors=True)

    def start(self, trial=1):
        return self.app.start({"date": "261206", "subject": "F01", "task": "flexion", "trial": trial, "video": False, "emg": False})


class Dongle(Base):
    def test_status(self):                                               # D1
        self.assertTrue(wait_for(lambda: self.app.radio_up and self.app.dongle_seen))
        st = self.app.status()
        self.assertEqual(st["link"]["kind"], "dongle")
        self.assertTrue(st["port"].startswith("Dongle "))
        self.assertEqual(st["dongle"]["name"], "IMU-DONGLE-SIM")
        self.assertTrue(st["radio_up"])
        self.assertIn("IMU-WIFI-SIM", [b["name"] for b in st["dongle_seen"]])
        self.assertEqual(st["bridge"]["now"], "1")
        json.dumps(st)

    def test_record_and_fetch(self):                                     # D2
        self.assertTrue(wait_for(lambda: self.app.radio_up))
        r = self.start()
        time.sleep(1.5)
        s = self.app.stop()["summary"]
        self.assertGreater(s["frames"], 100)
        folder = os.path.join(self.app.data_dir, r["rel"])
        with open(os.path.join(folder, "summary.json"), encoding="utf-8") as f:
            summ = json.load(f)
        self.assertIn("radio", summ)
        self.assertGreaterEqual(summ["radio"]["rx_s"], 50)      # counters come with the 1 s status: up to 1 s behind
        self.assertEqual(summ["radio"]["lost"], 0)
        with open(os.path.join(folder, "session.json"), encoding="utf-8") as f:
            self.assertEqual(json.load(f)["dongle"]["name"], "IMU-DONGLE-SIM")
        self.app.last_dump = None
        self.app.fetch_sd(r["rel"])
        self.assertTrue(wait_for(lambda: (self.app.last_dump or {}).get("ok") is not None and self.app.dump is None, 20))
        self.assertTrue(self.app.last_dump["ok"], self.app.last_dump)
        self.assertEqual(self.app.last_dump["link"], "dongle")
        self.assertGreater(self.app.last_dump["kB_s"], 0)
        with open(os.path.join(folder, f"sd_{r['sd_file']}"), "rb") as f:
            self.assertEqual(f.read(), bytes(self.sim.files[r["sd_file"]]))

    def test_frames_and_text_out_of_order(self):                         # D8
        self.assertTrue(wait_for(lambda: self.app.radio_up))
        self.sim.out_of_order = True
        self.sim.frame = 50000                              # the board has been streaming for a while
        r = self.start()
        time.sleep(1.5)
        s = self.app.stop()["summary"]
        self.assertEqual(s["missing"], 0, s)
        self.assertEqual(s["frames"], s["board_frames"], s)
        with open(os.path.join(self.app.data_dir, r["rel"], "imu.csv"), encoding="utf-8") as f:
            rows = [ln.split(",") for ln in f.read().splitlines()[1:]]
        nums = [int(x[0]) for x in rows]
        self.assertEqual(nums, list(range(s["board_frames"])))  # starts at 0, no old frame, the last 3 are in

    def test_first_frames_lost_are_counted(self):                        # D9
        self.assertTrue(wait_for(lambda: self.app.radio_up))
        self.sim.head_lost = 7
        self.start()
        time.sleep(1.0)
        s = self.app.stop()["summary"]
        self.assertEqual(s["missing"], 7, s)
        self.assertEqual(s["gaps"][0], [0, 7], s)
        self.assertEqual(s["frames"] + 7, s["board_frames"], s)

    def test_radio_down(self):                                           # D3
        self.assertTrue(wait_for(lambda: self.app.radio_up))
        self.sim.set_radio(False)
        self.assertTrue(wait_for(lambda: self.app.radio_up is False))
        self.assertTrue(self.app.link.connected)
        with self.assertRaises(RuntimeError) as e:
            self.start()
        self.assertIn("radio", str(e.exception))
        self.sim.set_radio(True)
        self.assertTrue(wait_for(lambda: self.app.radio_up))
        r = self.start(2)
        time.sleep(0.5)
        self.sim.set_radio(False)
        self.assertTrue(wait_for(lambda: self.app.radio_up is False))
        self.sent.clear()
        s = self.app.stop()["summary"]
        self.assertTrue(self.app.stop_pending)
        self.assertNotIn("E", self.sent)
        self.assertIn("link was down", s.get("stop_note", ""))
        self.assertTrue(self.sim.recording)
        self.sim.set_radio(True)
        self.assertTrue(wait_for(lambda: not self.sim.recording), "the pending stop was not sent when the radio came back")
        self.assertFalse(self.app.stop_pending)
        self.assertIn("i", self.sent)
        self.assertTrue(r["rel"])

    def test_commands(self):                                             # D4
        self.assertTrue(wait_for(lambda: self.app.radio_up))
        self.app.dongle_cmd({"pair": "aabbcc0000b2"})
        self.assertTrue(wait_for(lambda: self.sim.pair == "AABBCC0000B2"))
        self.assertTrue(wait_for(lambda: self.app.dongle.get("pair") == "AABBCC0000B2"))
        self.app.dongle_cmd({"pair": "any"})
        self.assertTrue(wait_for(lambda: self.sim.pair == "any"))
        self.app.dongle_cmd({"rate": 4})
        self.assertTrue(wait_for(lambda: self.sim.rate == 4))
        for bad in ({"pair": "xyz"}, {"pair": "AABBCC"}, {"rate": 7}, {"rate": -1}, {}):
            with self.assertRaises(ValueError):
                self.app.dongle_cmd(bad)
        self.assertEqual(self.sim.rate, 4)
        self.assertTrue(self.app.reset({"what": "bridge"})["ok"])       # the bridge's 'Z' restart also goes through


class LossyDongle(Base):
    drop = 0.05

    def test_link_test(self):                                            # D5
        self.assertTrue(wait_for(lambda: self.app.radio_up))
        self.app.linktest.start(seconds=5, extras=False, label="unit test/1")
        self.assertTrue(self.app.status()["linktest"]["running"])
        with self.assertRaises(RuntimeError):
            self.app.linktest.start(seconds=5)
        self.assertTrue(wait_for(lambda: self.app.linktest.result is not None or self.app.linktest.error, 15))
        self.assertIsNone(self.app.linktest.error)
        r = self.app.linktest.result
        self.assertTrue(2.0 < r["frames"]["loss_pct"] < 9.0, r["frames"])
        self.assertGreater(r["frames"]["expected"], 400)
        self.assertGreaterEqual(r["ping"]["answered"], r["ping"]["sent"] - 2)
        self.assertLess(r["ping"]["p50_ms"], 200)
        self.assertGreater(r["radio"]["dongle"]["rx_s"], 300)
        self.assertGreater(r["radio"]["dongle"]["lost"], 3)
        self.assertEqual(r["radio"]["rssi_at_dongle"]["min"], -52)
        self.assertGreater(r["throughput_kbit_s"], 30)
        self.assertEqual(r["label"], "unit_test_1")
        self.assertTrue(os.path.isfile(os.path.join(self.app.data_dir, "link_tests", r["file"])))
        self.assertEqual(self.app.linktest.history()[0]["file"], r["file"])
        json.dumps(self.app.status())


class Wifi(Base):
    dongle = False

    def test_wifi_unchanged(self):                                       # D7 (and D4: no dongle commands on WiFi)
        st = self.app.status()
        self.assertEqual(st["link"]["kind"], "wifi")
        self.assertIsNone(st["dongle"])
        self.assertIsNone(st["radio_up"])
        self.assertTrue(self.app.board_reachable())
        with self.assertRaises(RuntimeError):
            self.app.dongle_cmd({"pair": "any"})
        self.assertFalse(self.app.link.send_dongle("status"))
        r = self.start()
        time.sleep(0.5)
        s = self.app.stop()["summary"]
        self.assertGreater(s["frames"], 20)
        self.assertNotIn("radio", s)
        self.assertTrue(r["sd_file"])


class FrameStats(unittest.TestCase):
    def test_loss_and_gaps(self):                                        # D6
        nums = [n for n in range(1000) if not (100 <= n < 105) and n != 500]
        # PC clock = board clock + 1234.5 s offset, drifting 50 ppm; every 10th frame arrives 4 ms late
        frames = [(1234.5 + n * 0.01 * (1 + 50e-6) + (0.004 if n % 10 == 0 else 0.0), n, n * 10000) for n in nums]
        fr, delay = linktest.frame_stats(frames, 10000)
        self.assertEqual((fr["expected"], fr["received"], fr["lost"], fr["gaps"]), (1000, 994, 6, 2))
        self.assertEqual(fr["longest_gap_frames"], 5)
        self.assertAlmostEqual(fr["longest_gap_ms"], 50.0)
        self.assertAlmostEqual(fr["loss_pct"], 0.6)
        self.assertLess(delay["p50_ms"], 0.2)
        self.assertTrue(3.5 < delay["max_ms"] < 4.5, delay)
        self.assertTrue(30 < delay["clock_drift_ppm"] < 70, delay)


if __name__ == "__main__":
    unittest.main()
