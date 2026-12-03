"""Data for the Review page (static/review.js, the IMU DAQ GUI's review page): same JSON as host/review.py, IMU only.

sessions(root)      -> the recordings list ({"sessions": [...]}, newest first)
load(folder, root)  -> {"ok", "meta", "imu", "emg": None, "events", "cal", "video"}
  imu   t (s, board clock from the first frame), frame, clock "board",
        pods {name: {ok, q [[w,x,y,z]...], acc / gyr when the recording has them (jig recordings)}}
  The SD-filled copy (imu_filled.csv) is used when there is one.
  video {cams: [{name, model, files [{file, url, bytes}], on_card [sd paths of the trial's files on the camera], offset_s, offset_src, window_s}]}:
        the GoPro videos of the trial (video/), with offset_s = IMU time (s, as imu.t) of video time 0 from, in order:
        video/sync.json (set in Review), video/sync_tap.json (tools/gopro_sync.py), or the start events in
        events.csv (middle of request .. encoding seen; window_s = that interval)
"""
import csv
import glob
import json
import os
from urllib.parse import urlencode

import numpy as np

MAX_ROWS = 60000              # longer recordings are thinned for the page (every n-th frame)


def _json(path):
    try:
        with open(path, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def _round(a, nd):
    return np.round(np.asarray(a, dtype=float), nd).tolist()


def sessions(root, limit=300):
    out = []
    for s in glob.glob(os.path.join(root, "*", "*", "*", "summary.json")):
        d = os.path.dirname(s)
        summ = _json(s) or {}
        meta = _json(os.path.join(d, "session.json")) or {}
        files = [{"name": e.name, "bytes": e.stat().st_size} for e in sorted(os.scandir(d), key=lambda e: e.name) if e.is_file()]
        vd = os.path.join(d, "video")                    # GoPro videos and video.json (gopro.py)
        if os.path.isdir(vd):
            files += [{"name": "video/" + e.name, "bytes": e.stat().st_size}
                      for e in sorted(os.scandir(vd), key=lambda e: e.name) if e.is_file() and not e.name.endswith(".part")]
        out.append({"name": os.path.basename(d), "dir": d, "rel": os.path.relpath(d, root).replace(os.sep, "/"),
                    "files": files, "bytes": sum(f["bytes"] for f in files),
                    "started": meta.get("created"), "date": meta.get("date", ""), "subject": meta.get("subject", ""),
                    "subject_id": meta.get("subject", ""), "task": meta.get("task", ""), "task_name": meta.get("task_name", ""),
                    "trial": meta.get("name", ""), "trial_n": meta.get("trial", ""), "notes": meta.get("note") or "",
                    "duration_s": summ.get("duration_s"), "frames": summ.get("frames"), "missing": summ.get("missing"),
                    "filled": bool(summ.get("filled") and not summ["filled"].get("still_missing")),
                    "sd_file": summ.get("sd_file"), "sync": None, "aborted": False,
                    "video": _video_brief(d),
                    "mtime": os.path.getmtime(s)})
    out.sort(key=lambda r: r["mtime"], reverse=True)
    return out[:limit]


def _imu(folder):
    path = os.path.join(folder, "imu_filled.csv")
    if not os.path.isfile(path):
        path = os.path.join(folder, "imu.csv")
    if not os.path.isfile(path):
        return None
    with open(path, newline="") as f:
        rd = csv.reader(f)
        head = next(rd)
        rows = [r for r in rd if r]
    if not rows:
        return None
    step = max(1, len(rows) // MAX_ROWS)
    rows = rows[::step]
    col = {h: i for i, h in enumerate(head)}
    num = lambda v: float(v) if v not in ("", "nan") else np.nan
    keep = [i for i, h in enumerate(head) if h != "src"]
    data = np.array([[num(r[i]) if i < len(r) else np.nan for i in keep] for r in rows], dtype=float)
    col = {head[i]: k for k, i in enumerate(keep)}
    names = [h[:-3] for h in head if h.endswith("_ok")]
    t_us = data[:, col["t_us"]]
    out = {"t": _round((t_us - t_us[0]) / 1e6, 5), "frame": data[:, col["frame"]].astype(int).tolist(), "clock": "board",
           "pods": {}, "source": os.path.basename(path), "step": step}
    for n in names:
        p = {"ok": np.nan_to_num(data[:, col[f"{n}_ok"]]).astype(int).tolist()}
        p["q"] = _round(data[:, [col[f"{n}_{c}"] for c in "wxyz"]], 5)
        for key, cols in (("acc", ("ax", "ay", "az")), ("gyr", ("gx", "gy", "gz"))):
            if all(f"{n}_{c}" in col for c in cols):
                p[key] = _round(data[:, [col[f"{n}_{c}"] for c in cols]], 4)
        out["pods"][n] = p
    return out


def _video_brief(d):
    """None (no GoPro in this trial) or {cams, mp4} for the recordings list."""
    vj = _json(os.path.join(d, "video", "video.json"))
    if not vj:
        return None
    cams = [n for n, r in (vj.get("start") or {}).items() if r.get("ok")]
    mp4 = [f for f in os.listdir(os.path.join(d, "video")) if f.lower().endswith(".mp4")]
    return {"cams": len(cams), "mp4": len(mp4)}


def _imu_path(folder):
    path = os.path.join(folder, "imu_filled.csv")
    return path if os.path.isfile(path) else os.path.join(folder, "imu.csv")


def _t0_us(folder):
    """Board time of the first row of the IMU file the page shows (imu.t = 0 there)."""
    try:
        with open(_imu_path(folder), newline="") as f:
            rd = csv.reader(f)
            head = next(rd)
            return int(next(rd)[head.index("t_us")])
    except (OSError, StopIteration, ValueError):
        return None


def _events(folder, imu):
    path = os.path.join(folder, "events.csv")
    t0 = _t0_us(folder)
    if not os.path.isfile(path):
        return []
    frames = imu["frame"] if imu else []
    fr2t = dict(zip(frames, imu["t"])) if imu else {}
    out = []
    with open(path, newline="", encoding="utf-8", errors="replace") as f:
        for r in csv.DictReader(f):
            try:
                fr = int(r.get("frame") or -1)
            except ValueError:
                fr = -1
            t = fr2t.get(fr)
            if r.get("kind", "").startswith("gopro_") and r.get("t_us") and t0 is not None:
                t = (int(r["t_us"]) - t0) / 1e6          # GoPro rows: live-stream frame numbers, use the board time
            elif t is None and frames:
                k = min(range(len(frames)), key=lambda i: abs(frames[i] - fr)) if fr >= 0 else 0
                t = imu["t"][k]
            out.append({"type": r.get("kind", ""), "detail": r.get("text", ""), "frame": fr, "t": t,
                        "pc_time": r.get("pc_time_s", "")})
    return out


def _video(folder, rel, events):
    vd = os.path.join(folder, "video")
    vj = _json(os.path.join(vd, "video.json"))
    if not vj:
        return None
    manual = _json(os.path.join(vd, "sync.json")) or {}
    tap = _json(os.path.join(vd, "sync_tap.json")) or {}
    have = sorted(f for f in os.listdir(vd) if f.lower().endswith(".mp4"))
    cams = []
    for name, r in (vj.get("start") or {}).items():
        if not r.get("ok"):
            continue
        files = [{"file": f, "url": "/api/video?" + urlencode({"rel": rel, "f": f}), "bytes": os.path.getsize(os.path.join(vd, f))}
                 for f in have if f.rsplit(".", 1)[0].split("_")[-1] == name
                 or f.rsplit(".", 1)[0].split("_")[-2:-1] == [name]]
        listed = (vj.get("files") or {}).get(name)
        on_card = [x.get("sd_path") for x in listed if x.get("sd_path")] if isinstance(listed, list) else []
        ev = {e["type"]: e["t"] for e in events if e["detail"].split(" ")[0] == name}
        lo, hi = ev.get("gopro_start_sent"), ev.get("gopro_start_encoding")
        window = [round(lo, 4), round(hi, 4)] if lo is not None and hi is not None else None
        if name in manual:
            off, src = manual[name]["offset_s"], "set by hand in Review"
        elif tap.get("cam") == name and tap.get("offset_s") is not None:
            off, src = tap["offset_s"], f"sync tap on {tap.get('imu')} ({tap.get('error_ms')} ms outside the timestamp window)"
        elif window:
            off, src = (lo + hi) / 2, f"timestamps: start request .. encoding seen, ±{1000 * (hi - lo) / 2:.0f} ms"
        else:
            off, src = 0.0, "unknown (no start events)"
        cams.append({"name": name, "model": r.get("model"), "serial": r.get("serial"), "settings": r.get("settings"),
                     "files": files, "on_card": on_card, "offset_s": round(off, 4), "offset_src": src, "window_s": window,
                     "error": listed.get("error") if isinstance(listed, dict) else None})
    return {"cams": cams}


def _cal(folder):
    sc = _json(os.path.join(folder, "spine_cal.json"))
    if sc and sc.get("q0"):
        return {"q0": sc.get("q0"), "B": sc.get("B"), "map": sc.get("map"), "height_cm": sc.get("height_cm"),
                "source": "spine_cal.json (saved with this recording)"}
    return None


def load(folder, root):
    imu = _imu(folder)
    summ = _json(os.path.join(folder, "summary.json")) or {}
    meta = _json(os.path.join(folder, "session.json")) or {}
    filled = summ.get("filled")
    if not summ.get("missing"):
        sd_note, sd_state = "not needed (no gaps)", "good"
    elif filled and not filled.get("still_missing"):
        sd_note, sd_state = f"filled {filled['from_sd']} frames from {summ.get('sd_file')}", "good"
    elif filled:
        sd_note, sd_state = f"filled {filled['from_sd']}, {filled['still_missing']} still missing", "bad"
    else:
        sd_note, sd_state = (f"{summ.get('sd_file')} not fetched" if summ.get("sd_file") else "no SD file"), "bad"
    meta.update({"session": meta.get("name"), "started": meta.get("created"), "duration_s": summ.get("duration_s"),
                 "frames_received": summ.get("frames"), "missing_frames": summ.get("missing"), "markers": summ.get("markers"),
                 "rate_hz": summ.get("rate_hz"), "aborted": False, "sync_ok": None, "sd_note": sd_note, "sd_state": sd_state,
                 "label": meta.get("name"), "notes": meta.get("note") or "",
                 "rel": os.path.relpath(folder, root).replace(os.sep, "/")})
    rel = meta["rel"]
    events = _events(folder, imu)
    return {"ok": True, "meta": meta, "imu": imu, "emg": None, "events": events, "cal": _cal(folder),
            "video": _video(folder, rel, events)}
