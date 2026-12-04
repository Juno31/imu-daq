"""Delsys EMG <-> IMU alignment check for IMU Wireless recordings (validation D7 / D8 of the EMG feature).

D7, timestamp sync window over many trials (no tap needed):
    python tools/emg_sync.py --summary data
  For every trial with emg.json: width of the window that holds EMG sample 0 (START sent .. latest possible time of
  sample 0 from the data's arrival times), START command round trip, first data after START (median, 10-90 %, max).

D8, true offset from a sync tap (one trial):
    python tools/emg_sync.py data/261203/sub01/sub01_walking_trial01 --imu L5 --slot 1 [--aux 1,2,3]
  Tap an IMU and a Trigno sensor together, sharply (e.g. tape them together and tap with a pen), ideally right after
  Start. The script finds the tap as the largest deviation of |acceleration| from its median in
    - the IMU's accelerometer (imu.csv, needs "Record accelerometer + gyroscope"; 50 Hz)
    - the Trigno sensor's AUX channels --aux (default 1,2,3 of that slot in the AUX file named in emg.json;
      148 Hz; on the lab's sensor AUX 1-3 are the accelerometer in g). Which AUX channels
      hold the accelerometer depends on the sensor and its mode (Trigno SDK guide, section 7): check in the Trigno
      Control Utility; the default assumes the accelerometer comes first.
  and gives:
    offset_s     IMU time of EMG sample 0 (IMU time 0 = first frame of imu.csv): EMG t_s + offset_s = IMU time
    window_s     where the timestamps alone put EMG sample 0 on the IMU time axis
    error_ms     distance of the tap result from that window (0 = inside it)
  Accuracy of the tap itself: about +-10 ms (IMU accelerometer at 50 Hz) +-3.4 ms (AUX at 148 Hz). For the IMU time
  axis the PC time of each frame's arrival is mapped to board time through the fastest-arriving frame (smallest
  PC - board time), so the window is shifted by at most the IMU link's minimum latency. The result is written to
  emg_sync_tap.json.

Standard library only.
"""
import argparse
import csv
import glob
import json
import os
import statistics
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gopro_sync import find_tap  # noqa: E402


def pc_to_imu(folder):
    """f(pc time) -> IMU time (s from the first frame of imu.csv), through the frame with the smallest pc - board."""
    with open(os.path.join(folder, "imu.csv"), newline="") as f:
        rd = csv.reader(f)
        head = next(rd)
        c = {h: i for i, h in enumerate(head)}
        t0, best = None, None
        for r in rd:
            if not r:
                continue
            tb, pc = int(r[c["t_us"]]) / 1e6, float(r[c["pc_time_s"]])
            t0 = tb if t0 is None else t0
            d = pc - tb
            best = d if best is None else min(best, d)
    if best is None:
        raise SystemExit("imu.csv has no frames")
    return lambda pc: pc - best - t0


def find_emg_tap(folder, slot, aux, names, aux_file="emg_aux.csv"):
    """(EMG time t_s of the largest | |a| - median | peak in the slot's AUX accelerometer, peak)."""
    if not aux_file:
        raise SystemExit("this trial has no AUX file (Settings → Delsys EMG → Save AUX was off)")
    with open(os.path.join(folder, aux_file), newline="") as f:
        rd = csv.reader(f)
        head = next(rd)
        lab = names.get(str(slot)) or f"S{slot}"
        cols = [f"{lab}_aux{k}" for k in aux]
        c = {h: i for i, h in enumerate(head)}
        if any(x not in c for x in cols):
            raise SystemExit(f"emg_aux.csv has no {', '.join(cols)} (sensor {slot} not active at Start?)")
        ts, mags = [], []
        for r in rd:
            if not r:
                continue
            a = [float(r[c[x]]) for x in cols]
            ts.append(float(r[c["t_s"]]))
            mags.append(sum(v * v for v in a) ** 0.5)
    if not mags:
        raise SystemExit("emg_aux.csv has no samples")
    med = statistics.median(mags)
    k = max(range(len(mags)), key=lambda i: abs(mags[i] - med))
    return ts[k], abs(mags[k] - med)


def tap(args):
    folder = args.trial
    meta = json.load(open(os.path.join(folder, "emg.json"), encoding="utf-8"))
    t_imu, p_imu = find_tap(folder, args.imu)
    t_emg, p_emg = find_emg_tap(folder, args.slot, [int(x) for x in args.aux.split(",")], meta.get("names") or {},
                                (meta.get("files") or {"aux": "emg_aux.csv"}).get("aux"))
    f = pc_to_imu(folder)
    lo, hi = meta["sync"]["emg_t0_window"]
    win = (f(lo), f(hi))
    off = t_imu - t_emg
    err = 0.0 if win[0] <= off <= win[1] else min(abs(off - win[0]), abs(off - win[1]))
    out = {"imu": args.imu, "slot": args.slot, "tap_imu_s": round(t_imu, 4), "tap_emg_s": round(t_emg, 4),
           "imu_peak_ms2": round(p_imu, 2), "emg_peak": round(p_emg, 4), "offset_s": round(off, 4),
           "window_s": [round(win[0], 4), round(win[1], 4)], "error_ms": round(1000 * err, 1),
           "meaning": "EMG t_s + offset_s = IMU time (s from the first frame of imu.csv); window_s = where the "
                      "timestamps alone put EMG sample 0"}
    with open(os.path.join(folder, "emg_sync_tap.json"), "w", encoding="utf-8") as fo:
        json.dump(out, fo, indent=1)
    print(json.dumps(out, indent=1))
    return out


def pct(v, q):
    v = sorted(v)
    return v[min(len(v) - 1, max(0, round(q * (len(v) - 1))))]


def summary(root):
    rows = {"window_ms": [], "start_ack_ms": [], "first_data_ms": []}
    for p in glob.glob(os.path.join(root, "**", "emg.json"), recursive=True):
        try:
            m = json.load(open(p, encoding="utf-8"))
        except (OSError, ValueError):
            continue
        s = m.get("start") or {}
        if m.get("sync", {}).get("emg_t0_window_ms") is not None:
            rows["window_ms"].append(m["sync"]["emg_t0_window_ms"])
        if s.get("t_start_ack") and s.get("t_start_sent"):
            rows["start_ack_ms"].append(1000 * (s["t_start_ack"] - s["t_start_sent"]))
        if s.get("t_first_emg") and s.get("t_start_sent"):
            rows["first_data_ms"].append(1000 * (s["t_first_emg"] - s["t_start_sent"]))
    out = {}
    for k, v in rows.items():
        out[k] = ({"n": len(v), "median": round(statistics.median(v), 2), "p10": round(pct(v, .1), 2),
                   "p90": round(pct(v, .9), 2), "max": round(max(v), 2)} if v else {"n": 0})
    print(json.dumps(out, indent=1))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("trial", nargs="?")
    ap.add_argument("--summary", metavar="DATA")
    ap.add_argument("--imu")
    ap.add_argument("--slot", type=int, default=1)
    ap.add_argument("--aux", default="1,2,3", help="AUX channels (1..9) of the sensor's accelerometer x,y,z")
    a = ap.parse_args(argv)
    if a.summary:
        return summary(a.summary)
    if not a.trial or not a.imu:
        ap.error("give a trial folder and --imu, or --summary DATA")
    return tap(a)


if __name__ == "__main__":
    main()
