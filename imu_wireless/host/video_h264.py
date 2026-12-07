"""H.264 copies of the GoPro videos for the Review player.

A HERO12 / HERO13 records HEVC (H.265) only, and a browser plays HEVC only where it finds a hardware decoder it accepts.
Where it does not, the Review page asks for an H.264 copy, which every browser plays:

    <trial>/video/<name>.mp4            the camera's file, untouched (analysis, tools/gopro_sync.py)
    <trial>/video/h264/<name>.mp4       the copy for the player: same frames and frame times, picture only,
                                        at most 1080 lines, a key frame every 0.5 s (quick seeking)

The copy is made by ffmpeg (libx264): IMU_FFMPEG, an ffmpeg on the PATH, or the one in the Python package
imageio-ffmpeg, which is installed with pip on first use when no ffmpeg is found. One file at a time, at low
priority, so a recording that runs meanwhile is not disturbed.
"""
import os
import queue
import re
import shutil
import struct
import subprocess
import sys
import threading
from urllib.parse import urlencode

SUBDIR = "h264"
MAX_LINES = 1080
_LOW = getattr(subprocess, "BELOW_NORMAL_PRIORITY_CLASS", 0) | getattr(subprocess, "CREATE_NO_WINDOW", 0)


def codec(path):
    """Video codec of an MP4 from its sample description: 'hevc', 'h264', another fourcc, or '' (not found)."""
    try:
        with open(path, "rb") as f:
            size = os.fstat(f.fileno()).st_size
            pos = 0
            while pos + 8 <= size:                   # top-level boxes; GoPro writes moov after mdat
                f.seek(pos)
                n, kind = struct.unpack(">I4s", f.read(8))
                if n == 1:
                    n = struct.unpack(">Q", f.read(8))[0]
                elif n == 0:
                    n = size - pos
                if n < 8:
                    break
                if kind == b"moov":
                    moov = f.read(min(n, 64 << 20))
                    for m in re.finditer(rb"stsd.{12}(.{4})", moov, re.S):   # version/flags, count, entry size, fourcc
                        four = m.group(1)
                        if four in (b"hvc1", b"hev1"):
                            return "hevc"
                        if four in (b"avc1", b"avc3"):
                            return "h264"
                        if four in (b"av01", b"vp09", b"mp4v"):
                            return four.decode()
                    return ""
                pos += n
    except (OSError, struct.error):
        pass
    return ""


def copy_path(vdir, name):
    return os.path.join(vdir, SUBDIR, os.path.basename(name))


def url(rel, name):
    return "/api/video?" + urlencode({"rel": rel, "f": SUBDIR + "/" + os.path.basename(name)})


def has_copy(vdir, name):
    """True when an H.264 copy exists and is not older than the camera's file."""
    src, dst = os.path.join(vdir, os.path.basename(name)), copy_path(vdir, name)
    try:
        return os.path.getsize(dst) > 0 and os.path.getmtime(dst) >= os.path.getmtime(src)
    except OSError:
        return False


def find_ffmpeg():
    exe = os.environ.get("IMU_FFMPEG") or shutil.which("ffmpeg")
    if exe and (os.path.isfile(exe) or shutil.which(exe)):
        return exe
    try:
        import importlib
        importlib.invalidate_caches()
        import imageio_ffmpeg
        return imageio_ffmpeg.get_ffmpeg_exe()
    except Exception:
        return None


def install_ffmpeg():
    """pip install imageio-ffmpeg into this Python (it carries an ffmpeg program). Returns the ffmpeg path."""
    r = subprocess.run([sys.executable, "-m", "pip", "install", "--disable-pip-version-check", "imageio-ffmpeg"],
                       capture_output=True, text=True, timeout=600, creationflags=_LOW)
    exe = find_ffmpeg()
    if not exe:
        tail = (r.stderr or r.stdout or "").strip().splitlines()[-1:] or ["pip failed"]
        raise RuntimeError("no ffmpeg on this PC and it could not be installed (" + tail[0][:160]
                           + "); needs internet once, or run: pip install imageio-ffmpeg")
    return exe


def _duration(path, exe):
    """Length of the video in s from ffmpeg's banner (imageio-ffmpeg has no ffprobe); None when not found."""
    try:
        r = subprocess.run([exe, "-hide_banner", "-i", path], capture_output=True, text=True, errors="replace",
                           timeout=30, creationflags=_LOW)
        m = re.search(r"Duration:\s*(\d+):(\d\d):(\d\d(?:\.\d+)?)", r.stderr or "")
        return int(m.group(1)) * 3600 + int(m.group(2)) * 60 + float(m.group(3)) if m else None
    except Exception:
        return None


def command(exe, src, dst):
    # Picture only (the player is muted). Frames pass one to one with their times (mp4 output: variable frame rate
    # mode, nothing dropped or doubled); no B-frames, so every frame decodes on its own time stamp without an edit list.
    return [exe, "-hide_banner", "-nostdin", "-y", "-i", src, "-map", "0:v:0", "-an", "-sn", "-dn",
            "-vf", f"scale=-2:'min({MAX_LINES},ih)'", "-c:v", "libx264", "-preset", "veryfast", "-crf", "23",
            "-pix_fmt", "yuv420p", "-bf", "0", "-g", "60", "-movflags", "+faststart", "-f", "mp4",
            "-progress", "pipe:1", "-nostats", dst]


class Converter:
    """Queue of H.264 copies; state(vdir, name) is what the Review page shows."""

    def __init__(self, log=None):
        self.log = log or (lambda level, text, src="video": None)
        self.jobs = {}                               # camera file (full path) -> {"state", "pct", "error"}
        self.lock = threading.Lock()
        self.q = queue.Queue()
        self.exe = None
        self.proc = None
        self._stop = False
        self.worker = None

    def request(self, vdir, name):
        """Queue a copy of <vdir>/<name> unless there is one or one is being made. Returns state()."""
        name = os.path.basename(name or "")
        src = os.path.join(vdir, name)
        if not name.lower().endswith(".mp4") or not os.path.isfile(src):
            raise ValueError("no such video")
        with self.lock:
            j = self.jobs.get(src)
            if not has_copy(vdir, name) and not (j and j["state"] in ("queued", "installing", "converting")):
                self.jobs[src] = {"state": "queued", "pct": 0, "error": ""}
                self.q.put((vdir, name))
                if not self.worker or not self.worker.is_alive():
                    self.worker = threading.Thread(target=self._work, name="video-h264", daemon=True)
                    self.worker.start()
        return self.state(vdir, name)

    def state(self, vdir, name):
        name = os.path.basename(name or "")
        with self.lock:
            j = dict(self.jobs.get(os.path.join(vdir, name)) or {})
        if j.get("state") in ("queued", "installing", "converting", "error"):
            return j
        if has_copy(vdir, name):
            return {"state": "done", "pct": 100, "error": ""}
        return {"state": "none", "pct": 0, "error": ""}

    def busy(self):
        with self.lock:
            return any(j["state"] in ("queued", "installing", "converting") for j in self.jobs.values())

    def shutdown(self):
        self._stop = True
        p = self.proc
        if p and p.poll() is None:
            p.kill()

    # ---------------- worker ----------------
    def _set(self, src, **kv):
        with self.lock:
            self.jobs[src].update(kv)

    def _work(self):
        while not self._stop:
            try:
                vdir, name = self.q.get(timeout=5)
            except queue.Empty:
                return
            src = os.path.join(vdir, name)
            try:
                self._convert(vdir, name, src)
                self._set(src, state="done", pct=100)
                self.log("info", f"{name}: H.264 copy for the Review player made (video/{SUBDIR}/)", "video")
            except Exception as e:
                self._set(src, state="error", error=str(e) or type(e).__name__)
                self.log("warn", f"{name}: H.264 copy failed: {e}", "video")

    def _convert(self, vdir, name, src):
        if not self.exe:
            self.exe = find_ffmpeg()
        if not self.exe:
            self._set(src, state="installing")
            self.log("info", "installing ffmpeg (Python package imageio-ffmpeg) for the Review video player", "video")
            self.exe = install_ffmpeg()
        self._set(src, state="converting", pct=0)
        os.makedirs(os.path.join(vdir, SUBDIR), exist_ok=True)
        dst = copy_path(vdir, name)
        part = dst + ".part"
        total = _duration(src, self.exe)
        err = []
        try:
            self.proc = p = subprocess.Popen(command(self.exe, src, part), stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                             stdin=subprocess.DEVNULL, text=True, errors="replace", creationflags=_LOW)
            t = threading.Thread(target=lambda: err.extend(p.stderr.read().splitlines()[-6:]), daemon=True)
            t.start()
            for line in p.stdout:
                m = re.match(r"out_time_(?:us|ms)=(\d+)", line)      # both are microseconds
                if m and total:
                    self._set(src, pct=min(99, int(100 * int(m.group(1)) / 1e6 / total)))
            p.wait()
            t.join(2)
            p.stdout.close()
            p.stderr.close()
            if self._stop:
                raise RuntimeError("stopped")
            if p.returncode != 0 or not os.path.isfile(part) or not os.path.getsize(part):
                raise RuntimeError("ffmpeg: " + (" | ".join(x.strip() for x in err[-2:]) or f"exit {p.returncode}")[:300])
            os.replace(part, dst)
        finally:
            self.proc = None
            if os.path.exists(part):
                try:
                    os.remove(part)
                except OSError:
                    pass
