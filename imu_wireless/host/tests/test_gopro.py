"""GoPros with the recordings, end to end on the PC side, with simulated cameras (sim_gopro.py) and the fake board of
test_extras.py. Validation criteria V1-V5 of the GoPro feature:

  V1  order: every camera is encoding before the board is told to start; the board is stopped before the cameras
  V2  events.csv: gopro_start_sent / _ack / _encoding and gopro_stop_sent / _ack per camera, with PC time, IMU frame
      and board time
  V3  files: every chapter of every camera copied to <trial>/video/<trial>_<cam>[_chNN].mp4, byte for byte
  V4  failures: no camera / a camera that hangs / one that never encodes / one unplugged mid-recording / a cut
      download never stop or spoil the IMU recording; "Require all cameras" refuses to start instead
  V5  the IMU recording itself is unchanged (all frames, none missing)

    python -m unittest discover -s host/tests -v        (from imu_wireless/; standard library only)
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

import server  # noqa: E402
import sim_gopro  # noqa: E402
from test_extras import INFO, FakeBoard  # noqa: E402


class TimedBoard(FakeBoard):
    """FakeBoard that remembers when each command reached it and streams frames with growing numbers."""

    def __init__(self, app):
        super().__init__(app)
        self.times, self.next = {}, 0

    def send(self, chars):
        for c in chars:
            self.times.setdefault(c, time.time())
        return super().send(chars)

    def stream(self, frames):
        from test_extras import N, f_payload
        for _ in range(frames):
            fr = self.next
            self.next += 1
            self.deliver(("F", f_payload(fr, 1_000_000 + fr * 10000, [[1.0, 0.0, 0.0, 0.0]] * N, (1 << N) - 1)))


def wait_for(cond, timeout=10.0):
    end = time.time() + timeout
    while time.time() < end:
        if cond():
            return True
        time.sleep(0.05)
    return False


class GoProWithRecordings(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="imu_gopro_test_")
        self._settings = server.SETTINGS_FILE
        server.SETTINGS_FILE = os.path.join(self.tmp, "settings.json")
        self.app = server.App(os.path.join(self.tmp, "data"))
        self.board = TimedBoard(self.app)
        self.app.link.send = self.board.send
        self.app.link.connected = True
        self.app.link.kind, self.app.link.addr = "wifi", "test:3333"
        self.board.text(INFO)
        self.app.settings["record_extras"] = False
        self.cams, self.srvs = [], []

    def tearDown(self):
        self.app.gopro.shutdown()
        for s in self.srvs:
            s.shutdown()
        server.SETTINGS_FILE = self._settings
        shutil.rmtree(self.tmp, ignore_errors=True)

    def connect(self, n=1, **cam):
        addrs = []
        for _ in range(n):
            c, a, s = sim_gopro.start_background()
            for k, v in cam.items():
                setattr(c, k, v)
            self.cams.append(c)
            self.srvs.append(s)
            addrs.append(a)
        self.app.gopro.set_cfg({"enabled": True, "manual_ips": addrs})
        self.app.gopro.request("connect")
        self.assertTrue(wait_for(lambda: len(self.app.gopro.online()) == n, 15), "cameras did not connect")

    def record(self, frames=50, body=None, before_stop=None):
        self.board.stream(20)                         # live frames before the start
        r = self.app.start(dict({"date": "261203", "subject": "G01", "task": "flexion", "trial": 1}, **(body or {})))
        self.board.stream(frames)
        if before_stop:
            before_stop()
        self.app.stop()
        self.board.stream(10)                         # live frames after the stop (the cameras stop now)
        return os.path.join(self.app.data_dir, r["rel"]), r

    def events(self, d):
        with open(os.path.join(d, "events.csv"), newline="", encoding="utf-8") as f:
            return list(csv.DictReader(f))

    def calls(self, cam, path):
        return [t for t, p in cam.calls if p == path]

    def imu_ok(self, d, frames=50):
        """V5: every recorded frame is in imu.csv and none is missing."""
        summ = json.load(open(os.path.join(d, "summary.json")))
        self.assertEqual(summ["frames"], frames)
        self.assertEqual(summ["missing"], 0)

    # ---------------- V1 V2 V3 V5 ----------------
    def test_order_events_and_copy(self):
        self.connect(1)
        cam = self.cams[0]
        self.assertEqual(cam.group, 1000, "the camera was not switched to its video presets")
        self.assertIsNotNone(cam.clock, "the camera clock was not set")
        d, r = self.record()
        self.assertEqual(r["video"], ["cam1"])
        # V1
        t_enc = json.load(open(os.path.join(d, "video", "video.json")))["start"]["cam1"]["t_encoding_unix"]
        self.assertLess(self.calls(cam, "/gopro/camera/shutter/start")[0], self.board.times["S"])
        self.assertLess(t_enc, self.board.times["S"], "the board started before the camera was encoding")
        self.assertLess(self.board.times["E"], self.calls(cam, "/gopro/camera/shutter/stop")[0])
        # V2
        ev = {e["kind"]: e for e in self.events(d)}
        for k in ("gopro_start_sent", "gopro_start_ack", "gopro_start_encoding", "gopro_stop_sent", "gopro_stop_ack"):
            self.assertIn(k, ev)
            self.assertTrue(ev[k]["frame"] != "" and ev[k]["t_us"] != "", f"{k} has no IMU frame / board time")
            self.assertTrue(ev[k]["text"].startswith("cam1"))
        self.assertLessEqual(int(ev["gopro_start_encoding"]["frame"]), 19, "start events must carry the pre-start frame")
        self.assertGreaterEqual(int(ev["gopro_stop_sent"]["frame"]), 69)
        self.assertGreater(float(ev["gopro_start_encoding"]["pc_time_s"]), float(ev["gopro_start_sent"]["pc_time_s"]))
        meta = json.load(open(os.path.join(d, "session.json")))
        self.assertEqual(meta["gopro"]["cam1"]["serial"], cam.serial)
        # V3
        self.assertTrue(wait_for(lambda: (self.app.gopro.downloads.get("cam1") or {}).get("state") == "done"))
        name = os.path.basename(d)
        path = os.path.join(d, "video", f"{name}_cam1.mp4")
        new = [p for p in cam.files if p != "100GOPRO/GX010001.MP4"]
        self.assertEqual(len(new), 1)
        with open(path, "rb") as f:
            self.assertEqual(f.read(), sim_gopro.video_bytes(new[0], cam.chapter_bytes))
        vj = json.load(open(os.path.join(d, "video", "video.json")))
        self.assertEqual(vj["files"]["cam1"][0]["sd_path"], new[0])
        self.imu_ok(d)

    def test_chapters_and_two_cameras(self):
        self.connect(2, chapters=2)
        d, r = self.record()
        self.assertEqual(sorted(r["video"]), ["cam1", "cam2"])
        self.assertTrue(wait_for(lambda: all((self.app.gopro.downloads.get(n) or {}).get("state") == "done"
                                             for n in ("cam1", "cam2"))))
        name = os.path.basename(d)
        got = sorted(os.listdir(os.path.join(d, "video")))
        self.assertEqual(got, sorted([f"{name}_cam{c}_ch{k:02d}.mp4" for c in (1, 2) for k in (1, 2)] + ["video.json"]))
        self.imu_ok(d)

    def test_no_download_keeps_files_on_card(self):
        self.connect(1)
        self.app.gopro.set_cfg({"download": False})
        d, _ = self.record()
        time.sleep(1.0)
        self.assertEqual(os.listdir(os.path.join(d, "video")), ["video.json"])

    # ---------------- V4 ----------------
    def test_no_camera_records_without_video(self):
        self.app.gopro.set_cfg({"enabled": True, "manual_ips": []})
        t0 = time.time()
        d, r = self.record()
        self.assertLess(time.time() - t0, 3.0)
        self.assertEqual(r["video"], [])
        self.assertIn("S", self.board.times)
        self.imu_ok(d)

    def test_required_camera_missing_refuses_start(self):
        self.app.gopro.set_cfg({"enabled": True, "require": True, "manual_ips": []})
        self.board.stream(5)
        with self.assertRaises(RuntimeError):
            self.app.start({"date": "261203", "subject": "G01", "task": "flexion", "trial": 1})
        self.assertNotIn("S", self.board.times, "the board was started although the video is required")
        self.assertEqual(os.listdir(os.path.join(self.app.data_dir, "261203", "G01")), [])
        self.assertEqual(self.app.state, "idle")

    def test_camera_that_never_encodes(self):
        self.connect(1)
        self.cams[0].fault = "no_encode"
        t0 = time.time()
        d, r = self.record()
        self.assertLess(time.time() - t0, 6.0)
        self.assertEqual(r["video"], [])
        kinds = [e["kind"] for e in self.events(d)]
        self.assertIn("gopro_start_error", kinds)
        self.imu_ok(d)

    def test_camera_that_hangs_on_start(self):
        self.connect(1)
        self.cams[0].fault = "hang_start"
        t0 = time.time()
        d, r = self.record()
        self.assertLess(time.time() - t0, 8.0)          # 3 s request timeout + 3 s encoding wait at most
        self.assertEqual(r["video"], [])
        self.imu_ok(d)

    def test_camera_unplugged_while_recording(self):
        self.connect(1)
        d, r = self.record(before_stop=lambda: self.srvs[0].shutdown() or self.srvs[0].server_close())
        self.assertEqual(r["video"], ["cam1"])
        kinds = [e["kind"] for e in self.events(d)]
        self.assertIn("gopro_stop_error", kinds)
        self.imu_ok(d)

    def test_cut_download_leaves_no_half_file(self):
        self.connect(1, fault="cut_download")
        d, _ = self.record()
        self.assertTrue(wait_for(lambda: (self.app.gopro.downloads.get("cam1") or {}).get("state") == "error"))
        self.assertEqual(sorted(os.listdir(os.path.join(d, "video"))), ["video.json"])
        vj = json.load(open(os.path.join(d, "video", "video.json")))
        self.assertIn("error", vj["files"]["cam1"])
        self.imu_ok(d)

    def test_jig_trial_has_no_video(self):
        self.connect(1)
        d, r = self.record(body={"task": "jigcal", "extras": True})
        self.assertEqual(r["video"], [])
        self.assertEqual(self.calls(self.cams[0], "/gopro/camera/shutter/start"), [])


if __name__ == "__main__":
    unittest.main()
