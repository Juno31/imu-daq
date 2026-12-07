"""GoPros with the recordings, end to end on the PC side, with simulated cameras (sim_gopro.py) and the fake board of
test_extras.py. Validation criteria V1-V5 of the GoPro feature:

  V1  order: every camera is encoding before the board is told to start; the board is stopped before the cameras
  V2  events.csv: gopro_start_sent / _ack / _encoding and gopro_stop_sent / _ack per camera, with PC time, IMU frame
      and board time
  V3  files: every chapter of every camera copied to <trial>/video/<trial>_<cam>[_chNN].mp4, byte for byte
  V4  failures: no camera / a camera that hangs / one that never encodes / one unplugged mid-recording / a cut
      download never stop or spoil the IMU recording; "Require all cameras" refuses to start instead
  V5  the IMU recording itself is unchanged (all frames, none missing)
  V8  fetch later (Review): a trial recorded with "Download after stop" off is copied from the SD card afterwards,
      byte for byte, by the SD paths noted at Stop or, without them, by the files' creation times (camera clock in
      PC local time or UTC); a missing camera / deleted file is an error, never a half file
  V9  Review: /api/video serves the copy with HTTP ranges (seeking), 416 outside the file, nothing outside video/;
      review_data gives each camera's files and the video <-> IMU offset (sync.json > sync_tap.json > timestamps)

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
        # a camera counts as online after its first poll; the video presets and the clock are set right after that
        wait_for(lambda: cam.group == 1000 and cam.clock is not None, 5)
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

    def test_start_refused_until_usb_control_reset(self):
        """HTTP 500 on the start (camera idle and ready): wired USB control off / on, then the start works."""
        self.connect(2)
        self.cams[0].fault = "usb_stale"
        d, r = self.record()
        self.assertEqual(sorted(r["video"]), ["cam1", "cam2"])
        vj = json.load(open(os.path.join(d, "video", "video.json")))
        self.assertEqual(len([n for n, x in vj["start"].items() if x.get("retried")]), 1)   # only the stale camera
        self.assertTrue(all(x["ok"] and x.get("t_encoding_unix") for x in vj["start"].values()))
        kinds = [e["kind"] for e in self.events(d)]
        self.assertNotIn("gopro_start_error", kinds)
        self.assertTrue(wait_for(lambda: all((self.app.gopro.downloads.get(n) or {}).get("state") == "done" for n in ("cam1", "cam2"))))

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

    # ---------------- V8: fetch later ----------------
    def settled(self):
        """Wait until every camera's after-stop step ended (copied, noted 'on card' or failed)."""
        self.assertTrue(wait_for(lambda: all((self.app.gopro.downloads.get(f"cam{k + 1}") or {}).get("state")
                                             in ("done", "on card", "error") for k in range(len(self.cams)))))

    def fetch(self, d):
        cams = self.app.gopro.fetch_trial(d)
        self.assertTrue(wait_for(lambda: all((self.app.gopro.downloads.get(n) or {}).get("state") in ("done", "error")
                                             for n in cams)))
        return cams

    def test_fetch_later_by_sd_path(self):
        self.connect(2, chapters=2)
        self.app.gopro.set_cfg({"download": False})
        d, _ = self.record()
        self.settled()
        vj = json.load(open(os.path.join(d, "video", "video.json")))
        self.assertEqual([f["state"] for f in vj["files"]["cam1"]], ["on card", "on card"])
        self.assertEqual(sorted(self.fetch(d)), ["cam1", "cam2"])
        name = os.path.basename(d)
        vj = json.load(open(os.path.join(d, "video", "video.json")))
        for c in ("cam1", "cam2"):
            self.assertEqual(self.app.gopro.downloads[c]["state"], "done")
            for k, f in enumerate(vj["files"][c]):
                self.assertEqual(f["file"], f"{name}_{c}_ch{k + 1:02d}.mp4")
                with open(os.path.join(d, "video", f["file"]), "rb") as fh:
                    self.assertEqual(fh.read(), sim_gopro.video_bytes(f["sd_path"], 300_000))

    def test_fetch_later_by_creation_time(self):
        for off in (0, 9 * 3600):                    # camera reports local time as epoch (e.g. UTC+9) or real UTC
            with self.subTest(cre_offset=off):
                self.setUp() if off else None
                self.connect(1, cre_offset=off)
                cam = self.cams[0]
                old = int(time.time()) + off - 3600  # an older video one hour earlier on the same card
                cam.files["100GOPRO/GX010005.MP4"] = {"s": 1000, "cre": str(old), "mod": str(old)}
                self.app.gopro.set_cfg({"download": False})
                d, _ = self.record()
                self.settled()
                p = os.path.join(d, "video", "video.json")
                vj = json.load(open(p))
                del vj["files"]                      # a trial from before the SD paths were noted
                json.dump(vj, open(p, "w"))
                if off:
                    os.environ["TZ"], tz = "UTC-9", os.environ.get("TZ")
                    time.tzset()
                try:
                    self.fetch(d)
                finally:
                    if off:
                        if tz is None:
                            os.environ.pop("TZ")
                        else:
                            os.environ["TZ"] = tz
                        time.tzset()
                self.assertEqual(self.app.gopro.downloads["cam1"]["state"], "done", self.app.gopro.downloads["cam1"])
                new = [x for x in cam.files if x not in ("100GOPRO/GX010001.MP4", "100GOPRO/GX010005.MP4")]
                with open(os.path.join(d, "video", f"{os.path.basename(d)}_cam1.mp4"), "rb") as fh:
                    self.assertEqual(fh.read(), sim_gopro.video_bytes(new[0], cam.chapter_bytes))
                if off:
                    self.tearDown()

    def test_fetch_later_errors(self):
        self.connect(1)
        self.app.gopro.set_cfg({"download": False})
        d, _ = self.record()
        self.settled()
        cam = self.cams[0]
        for x in [x for x in cam.files if x != "100GOPRO/GX010001.MP4"]:
            del cam.files[x]                         # deleted on the camera
        self.fetch(d)
        self.assertEqual(self.app.gopro.downloads["cam1"]["state"], "error")
        self.assertIn("not on the camera", self.app.gopro.downloads["cam1"]["error"])
        self.assertEqual(os.listdir(os.path.join(d, "video")), ["video.json"])
        self.app.gopro.request("disconnect")
        self.assertTrue(wait_for(lambda: not self.app.gopro.online()))
        with self.assertRaises(RuntimeError):
            self.app.gopro.fetch_trial(d)
        with self.assertRaises(RuntimeError):         # a trial without video
            self.app.gopro.fetch_trial(self.tmp)

    # ---------------- V9: Review serves and aligns the video ----------------
    def test_review_video_ranges_and_offset(self):
        import threading
        import urllib.error
        import urllib.request
        import review_data
        self.connect(1)
        d, r = self.record()
        self.assertTrue(wait_for(lambda: (self.app.gopro.downloads.get("cam1") or {}).get("state") == "done"))
        rel = r["rel"]
        info = review_data.load(d, self.app.data_dir)["video"]["cams"][0]
        self.assertEqual(info["name"], "cam1")
        self.assertEqual(len(info["files"]), 1)
        lo, hi = info["window_s"]
        self.assertTrue(lo <= info["offset_s"] <= hi and hi - lo < 1.0, info)
        self.assertTrue(info["offset_src"].startswith("timestamps"))
        with open(os.path.join(d, "video", "sync_tap.json"), "w") as f:
            json.dump({"cam": "cam1", "offset_s": 1.25}, f)
        self.assertEqual(review_data.load(d, self.app.data_dir)["video"]["cams"][0]["offset_s"], 1.25)
        server.APP = self.app
        srv = server.ThreadingHTTPServer(("127.0.0.1", 0), server.Handler)
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        base = f"http://127.0.0.1:{srv.server_address[1]}"
        try:
            post = lambda path, body: json.load(urllib.request.urlopen(urllib.request.Request(
                base + path, json.dumps(body).encode(), {"Content-Type": "application/json"}), timeout=5))
            self.assertTrue(post("/api/video/offset", {"rel": rel, "cam": "cam1", "offset_s": -0.5})["ok"])
            self.assertEqual(review_data.load(d, self.app.data_dir)["video"]["cams"][0]["offset_s"], -0.5)
            post("/api/video/offset", {"rel": rel, "cam": "cam1", "offset_s": None})
            self.assertEqual(review_data.load(d, self.app.data_dir)["video"]["cams"][0]["offset_s"], 1.25)
            full = open(os.path.join(d, "video", info["files"][0]["file"]), "rb").read()
            url = base + info["files"][0]["url"]
            get = lambda u, rng=None: urllib.request.urlopen(urllib.request.Request(u, headers={"Range": rng} if rng else {}),
                                                             timeout=5)
            self.assertEqual(get(url).read(), full)
            g = get(url, "bytes=1000-1999")
            self.assertEqual((g.status, g.headers["Content-Range"], g.read()), (206, f"bytes 1000-1999/{len(full)}", full[1000:2000]))
            self.assertEqual(get(url, "bytes=-100").read(), full[-100:])
            for u, rng, code in ((url, f"bytes={len(full)}-", 416),
                                 (base + "/api/video?rel=" + rel + "&f=../session.json", None, 404),
                                 (base + "/api/video?rel=../..&f=x.mp4", None, 404)):
                with self.assertRaises(urllib.error.HTTPError) as e:
                    get(u, rng)
                self.assertEqual(e.exception.code, code, u)
        finally:
            srv.shutdown()
            srv.server_close()


if __name__ == "__main__":
    unittest.main()
