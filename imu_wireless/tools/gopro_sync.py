"""GoPro <-> IMU alignment check for IMU Wireless recordings (validation V6 / V7 of the GoPro feature).

V6, shutter latency over many trials (no tap needed):
    python tools/gopro_sync.py --summary data
  For every trial with video/video.json: request -> camera answer and request -> "encoding" seen, per camera
  (median, 10-90 % range, max). The first video frame lies inside the request -> encoding window; GoPro does not
  publish where.

V7, true offset from a sync tap (one trial):
    python tools/gopro_sync.py data/261203/sub01/sub01_walking_trial01 --imu L5 --video-tap 3.217 [--cam cam1]
  Tap one IMU sharply (e.g. with a pen) where the camera sees it, ideally right after Start. --video-tap is the video
  time of the tap in seconds (frame number / fps, read in a player that steps frames). The script finds the tap in
  that IMU's accelerometer (largest |a| - 9.81 peak; needs accelerometer + gyroscope recorded), and gives:
    offset_s      IMU time - video time (IMU time 0 = first frame of imu.csv): video time + offset = IMU time
    window_s      where the timestamps alone put video time 0 on the IMU time axis (request .. encoding)
    error_ms      distance of the tap result from that window (0 = inside it)
  Accuracy of the tap itself: +-10 ms (accelerometer at 50 Hz) plus +-1/2 video frame. The result is written to
  video/sync_tap.json.

Standard library only.
"""
import argparse
import csv
import glob
import json
import os
import statistics
import sys


def load_events(folder):
    with open(os.path.join(folder, "events.csv"), newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def imu_t0(folder):
    """Board time t_us and PC time of the first frame in imu.csv."""
    with open(os.path.join(folder, "imu.csv"), newline="") as f:
        rd = csv.reader(f)
        head = next(rd)
        row = next(rd)
    c = {h: i for i, h in enumerate(head)}
    return int(row[c["t_us"]]), float(row[c["pc_time_s"]])


def find_tap(folder, imu, g=9.81):
    """(IMU time s of the largest |a| - g peak among new accelerometer samples, peak m/s^2)."""
    path = os.path.join(folder, "imu_filled.csv")
    if not os.path.isfile(path):
        path = os.path.join(folder, "imu.csv")
    with open(path, newline="") as f:
        rd = csv.reader(f)
        head = next(rd)
        c = {h: i for i, h in enumerate(head)}
        need = [f"{imu}_ax", f"{imu}_ay", f"{imu}_az", f"{imu}_acc_new"]
        if any(n not in c for n in need):
            raise SystemExit(f"{os.path.basename(path)} has no accelerometer columns for {imu}: record with "
                             "'Record accelerometer + gyroscope in every trial' on")
        t0, best = None, (None, -1.0)
        for r in rd:
            if not r:
                continue
            t = int(r[c["t_us"]])
            t0 = t if t0 is None else t0
            if r[c[f"{imu}_acc_new"]] not in ("1", "1.0"):
                continue
            try:
                a = [float(r[c[n]]) for n in need[:3]]
            except ValueError:
                continue
            dev = abs((a[0] ** 2 + a[1] ** 2 + a[2] ** 2) ** 0.5 - g)
            if dev > best[1]:
                best = ((t - t0) / 1e6, dev)
    if best[0] is None:
        raise SystemExit(f"no accelerometer samples for {imu}")
    return best


def start_window(folder, cam):
    """IMU times (s) of this camera's start request and of 'encoding' seen, from events.csv (board clock)."""
    t0_us, _ = imu_t0(folder)
    ev = {e["kind"]: e for e in load_events(folder) if e["text"].split(" ")[0] == cam}
    try:
        lo = (int(ev["gopro_start_sent"]["t_us"]) - t0_us) / 1e6
        hi = (int(ev["gopro_start_encoding"]["t_us"]) - t0_us) / 1e6
    except (KeyError, ValueError):
        raise SystemExit(f"events.csv has no gopro_start_sent / gopro_start_encoding for {cam}")
    return lo, hi


def tap(args):
    folder = args.trial
    t_tap, peak = find_tap(folder, args.imu)
    offset = t_tap - args.video_tap
    lo, hi = start_window(folder, args.cam)
    err = 0.0 if lo <= offset <= hi else min(abs(offset - lo), abs(offset - hi))
    out = {"cam": args.cam, "imu": args.imu, "video_tap_s": args.video_tap, "imu_tap_s": round(t_tap, 4),
           "tap_peak_ms2": round(peak, 2), "offset_s": round(offset, 4),
           "window_s": [round(lo, 4), round(hi, 4)], "error_ms": round(1000 * err, 1),
           "meaning": "video time + offset_s = IMU time (s from the first frame of imu.csv); window_s = where the "
                      "timestamps alone put video time 0"}
    os.makedirs(os.path.join(folder, "video"), exist_ok=True)
    with open(os.path.join(folder, "video", "sync_tap.json"), "w", encoding="utf-8") as f:
        json.dump(out, f, indent=2)
    print(json.dumps(out, indent=2))
    if peak < 20:
        print(f"warning: the largest peak is only {peak:.1f} m/s^2 from 1 g; is this the tapped IMU?", file=sys.stderr)


def pct(v, p):
    v = sorted(v)
    k = (len(v) - 1) * p
    i = int(k)
    return v[i] + (v[min(i + 1, len(v) - 1)] - v[i]) * (k - i)


def summary(args):
    ack, enc, stop = {}, {}, {}
    n = 0
    for p in glob.glob(os.path.join(args.summary, "*", "*", "*", "video", "video.json")):
        try:
            vj = json.load(open(p, encoding="utf-8"))
        except (OSError, ValueError):
            continue
        n += 1
        for cam, r in (vj.get("start") or {}).items():
            if r.get("ok") and r.get("t_encoding_unix"):
                ack.setdefault(cam, []).append(1000 * (r["t_ack_unix"] - r["t_send_unix"]))
                enc.setdefault(cam, []).append(1000 * (r["t_encoding_unix"] - r["t_send_unix"]))
        for cam, r in (vj.get("stop") or {}).items():
            if r.get("ok"):
                stop.setdefault(cam, []).append(1000 * (r["t_ack_unix"] - r["t_send_unix"]))
    if not n:
        raise SystemExit(f"no video/video.json under {args.summary}")
    print(f"{n} trials with video\n")
    print(f"{'camera':8} {'step':24} {'n':>4} {'median':>8} {'p10':>8} {'p90':>8} {'max':>8}   (ms after the request)")
    for name, d in (("start answered", ack), ("start: encoding seen", enc), ("stop answered", stop)):
        for cam, v in sorted(d.items()):
            print(f"{cam:8} {name:24} {len(v):4d} {statistics.median(v):8.0f} {pct(v, .1):8.0f} {pct(v, .9):8.0f} {max(v):8.0f}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("trial", nargs="?", help="trial folder (for the sync tap)")
    ap.add_argument("--imu", default="L5", help="tapped IMU (default L5)")
    ap.add_argument("--video-tap", type=float, help="video time of the tap, s")
    ap.add_argument("--cam", default="cam1", help="camera name as in video.json (default cam1)")
    ap.add_argument("--summary", metavar="DATA_DIR", help="shutter latency over all trials under DATA_DIR")
    a = ap.parse_args()
    if a.summary:
        return summary(a)
    if not a.trial or a.video_tap is None:
        ap.error("give a trial folder and --video-tap, or --summary DATA_DIR")
    tap(a)


if __name__ == "__main__":
    main()
