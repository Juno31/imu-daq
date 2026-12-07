"""H.264 copies of the GoPro videos for the Review player (video_h264.py), with a simulated camera that records a real
MP4 made by ffmpeg. The tests that convert are skipped on a PC without ffmpeg. Validation criteria:

  H1  codec(): HEVC / H.264 told apart from the MP4 sample description, moov before or after mdat; '' for other bytes
  H2  the copy is H.264, has the same number of frames and the same length as the camera's file, and lands in
      video/h264/ under the same name; the camera's file is untouched; no .part file is left
  H3  Review asks (POST /api/video/h264): the copy is made, its state goes to "done" with a URL that /api/video serves
      (HTTP ranges); review_data lists it as the file's "h264"; nothing outside video/ is served
  H4  after the first request (settings.json "video_h264") every downloaded video gets its copy without asking;
      before it, none is made
  H5  no ffmpeg and no way to install it: state "error" with the reason, the recording and its video stay as they are

    python -m unittest discover -s host/tests -v        (from imu_wireless/)
"""
import json
import os
import re
import struct
import subprocess
import sys
import tempfile
import threading
import unittest
import urllib.error
import urllib.parse
import urllib.request

HOST = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HOST)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import server  # noqa: E402
import video_h264  # noqa: E402
from test_gopro import GoProWithRecordings, wait_for  # noqa: E402

FFMPEG = video_h264.find_ffmpeg()
FRAMES = 45


def box(kind, body):
    return struct.pack(">I4s", 8 + len(body), kind) + body


def fake_mp4(fourcc, moov_first=False):
    stsd = box(b"stsd", b"\0" * 4 + struct.pack(">I", 1) + struct.pack(">I", 86) + fourcc + b"\0" * 78)
    moov = box(b"moov", box(b"trak", box(b"mdia", box(b"minf", box(b"stbl", stsd)))))
    parts = [box(b"ftyp", b"mp42" + b"\0" * 8), box(b"mdat", b"stsd" + os.urandom(64)), moov]
    if moov_first:
        parts[1], parts[2] = parts[2], parts[1]
    return b"".join(parts)


def info(path):
    """(codec, frames, seconds) of an MP4's video, from ffmpeg decoding it."""
    r = subprocess.run([FFMPEG, "-hide_banner", "-i", path, "-map", "0:v:0", "-f", "null", "-"],
                       capture_output=True, text=True, errors="replace")
    codec = re.search(r"Stream #0:0.*?Video: (\w+)", r.stderr).group(1)
    dur = re.search(r"Duration:\s*(\d+):(\d\d):(\d\d\.\d+)", r.stderr)
    return codec, int(re.findall(r"frame=\s*(\d+)", r.stderr)[-1]), int(dur.group(2)) * 60 + float(dur.group(3))


class Codec(unittest.TestCase):
    def test_codec_from_sample_description(self):                       # H1
        with tempfile.TemporaryDirectory() as tmp:
            for four, want in ((b"hvc1", "hevc"), (b"hev1", "hevc"), (b"avc1", "h264"), (b"zzzz", "")):
                for first in (False, True):
                    p = os.path.join(tmp, "a.mp4")
                    with open(p, "wb") as f:
                        f.write(fake_mp4(four, first))
                    self.assertEqual(video_h264.codec(p), want, (four, first))
            with open(p, "wb") as f:
                f.write(os.urandom(500))
            self.assertEqual(video_h264.codec(p), "")
            self.assertEqual(video_h264.codec(os.path.join(tmp, "missing.mp4")), "")


class H264Copies(GoProWithRecordings):
    def setUp(self):
        super().setUp()
        self.addCleanup(self.app.h264.shutdown)

    def clip(self):
        """A short MP4 that is not H.264 (MPEG-4 part 2: in every ffmpeg), 30 fps, with sound like a camera file."""
        if not FFMPEG:
            self.skipTest("no ffmpeg on this PC")
        p = os.path.join(self.tmp, "clip.mp4")
        subprocess.run([FFMPEG, "-hide_banner", "-y", "-f", "lavfi", "-i", "testsrc=size=320x240:rate=30",
                        "-f", "lavfi", "-i", "sine=frequency=440", "-frames:v", str(FRAMES), "-shortest",
                        "-c:v", "mpeg4", "-c:a", "aac", p], check=True, capture_output=True)
        return p

    def take(self, **settings):
        self.app.settings.update(settings)
        self.connect(1, mp4=self.clip())
        d, r = self.record()
        self.assertTrue(wait_for(lambda: (self.app.gopro.downloads.get("cam1") or {}).get("state") == "done"))
        name = [f for f in os.listdir(os.path.join(d, "video")) if f.endswith(".mp4")][0]
        return d, r["rel"], name

    def serve(self):
        server.APP = self.app
        srv = server.ThreadingHTTPServer(("127.0.0.1", 0), server.Handler)
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        self.addCleanup(srv.shutdown)
        base = f"http://127.0.0.1:{srv.server_address[1]}"
        post = lambda path, body: json.load(urllib.request.urlopen(urllib.request.Request(   # noqa: E731
            base + path, json.dumps(body).encode(), {"Content-Type": "application/json"}), timeout=5))
        return base, post

    def test_review_asks_for_a_copy(self):                              # H2 H3 H4 (before the first request)
        import review_data
        d, rel, name = self.take()
        vd = os.path.join(d, "video")
        src = os.path.join(vd, name)
        before = open(src, "rb").read()
        self.assertFalse(self.app.h264.busy())
        self.assertFalse(os.path.exists(os.path.join(vd, "h264")))
        self.assertIsNone(review_data.load(d, self.app.data_dir)["video"]["cams"][0]["files"][0]["h264"])
        base, post = self.serve()
        st = post("/api/video/h264", {"rel": rel, "files": [name]})["files"][name]
        self.assertIn(st["state"], ("queued", "converting", "done"))
        self.assertTrue(wait_for(lambda: post("/api/video/h264", {"rel": rel, "files": [name]})["files"][name]["state"]
                                 in ("done", "error"), 60))
        st = post("/api/video/h264", {"rel": rel, "files": [name]})["files"][name]
        self.assertEqual(st["state"], "done", st)
        self.assertEqual(os.listdir(os.path.join(vd, "h264")), [name])            # no .part
        self.assertEqual(open(src, "rb").read(), before)
        copy = os.path.join(vd, "h264", name)
        self.assertEqual(video_h264.codec(copy), "h264")
        a, b = info(src), info(copy)
        self.assertEqual((b[0], b[1]), ("h264", a[1]), (a, b))
        self.assertEqual(a[1], FRAMES)
        self.assertAlmostEqual(b[2], FRAMES / 30, delta=0.011)                   # picture length (the camera file's own length includes its sound)
        f = review_data.load(d, self.app.data_dir)["video"]["cams"][0]["files"][0]
        self.assertEqual(f["h264"], st["url"])
        self.assertEqual(urllib.request.urlopen(base + st["url"], timeout=5).read(), open(copy, "rb").read())
        req = urllib.request.Request(base + st["url"], headers={"Range": "bytes=10-19"})
        with urllib.request.urlopen(req, timeout=5) as r:
            self.assertEqual((r.status, r.read()), (206, open(copy, "rb").read()[10:20]))
        for bad in ("h264/../../meta.json", "h264/../" + name + "x", "h264/nothing.mp4"):
            with self.assertRaises(urllib.error.HTTPError) as e:
                urllib.request.urlopen(base + "/api/video?" + urllib.parse.urlencode({"rel": rel, "f": bad}), timeout=5)
            self.assertEqual(e.exception.code, 404)
        self.assertTrue(self.app.settings.get("video_h264"))
        self.assertTrue(json.load(open(server.SETTINGS_FILE)).get("video_h264"))
        with self.assertRaises(urllib.error.HTTPError):                           # a file that is not there
            post("/api/video/h264", {"rel": rel, "files": ["nothing.mp4"]})

    def test_copy_after_download_once_needed(self):                     # H4
        d, _rel, name = self.take(video_h264=True)
        self.assertTrue(wait_for(lambda: video_h264.has_copy(os.path.join(d, "video"), name), 60))
        self.assertEqual(video_h264.codec(video_h264.copy_path(os.path.join(d, "video"), name)), "h264")

    def test_no_ffmpeg(self):                                           # H5
        d, rel, name = self.take()
        find, inst = video_h264.find_ffmpeg, video_h264.install_ffmpeg

        def no_install():
            raise RuntimeError("no ffmpeg on this PC and it could not be installed")
        video_h264.find_ffmpeg, video_h264.install_ffmpeg = (lambda: None), no_install
        self.addCleanup(lambda: (setattr(video_h264, "find_ffmpeg", find), setattr(video_h264, "install_ffmpeg", inst)))
        self.app.video_h264(rel, [name])
        vd = os.path.join(d, "video")
        self.assertTrue(wait_for(lambda: self.app.h264.state(vd, name)["state"] == "error", 20))
        self.assertIn("no ffmpeg", self.app.h264.state(vd, name)["error"])
        self.assertEqual([f for f in os.listdir(vd) if f.endswith(".mp4")], [name])
        self.assertFalse(os.listdir(os.path.join(vd, "h264")) if os.path.isdir(os.path.join(vd, "h264")) else [])
        video_h264.find_ffmpeg = find                                    # ffmpeg is there again: asking again retries
        if FFMPEG:
            self.app.video_h264(rel, [name])
            self.assertTrue(wait_for(lambda: self.app.h264.state(vd, name)["state"] == "done", 60))


for _n in dir(GoProWithRecordings):                                    # its own tests run from test_gopro.py
    if _n.startswith("test_"):
        setattr(H264Copies, _n, None)
del GoProWithRecordings


if __name__ == "__main__":
    unittest.main()
