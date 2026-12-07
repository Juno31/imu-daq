"""Data for the Review page (static/review.js, the IMU DAQ GUI's review page): same JSON as host/review.py, IMU only.

sessions(root)      -> the recordings list ({"sessions": [...]}, newest first)
load(folder, root)  -> {"ok", "meta", "imu", "emg", "events", "cal", "video"}
  imu   t (s, board clock from the first frame), frame, clock "board",
        pods {name: {ok, q [[w,x,y,z]...], acc / gyr when the recording has them (jig recordings)}}
  The SD-filled copy (imu_filled.csv) is used when there is one.
  video {cams: [{name, model, files [{file, url, bytes, codec ('hevc' / 'h264' / ''), h264 (url of the H.264 copy for the player, or None)}], on_card [sd paths of the trial's files on the camera], offset_s, offset_src, window_s}]}:
        the GoPro videos of the trial (video/), with offset_s = IMU time (s, as imu.t) of video time 0 from, in order:
        video/sync.json (set in Review), video/sync_tap.json (tools/gopro_sync.py), or the start events in
        events.csv (middle of request .. encoding seen; window_s = that interval)
  emg   None, or the trial's Delsys EMG (emg.json + its EMG csv, delsys.py): t0 (IMU time of EMG sample 0), n_samples,
        rate_hz, bin_s, channels [{name, muscle, side, min, max (mV per bin), rms (mV, moving 100 ms), ref_mv, ref_kind}],
        t0_src, norm_source, norm_saved. t0 from, in order: emg_sync_tap.json (tools/emg_sync.py tap), else the PC
        clock: emg.json emg_t0_window[1] mapped to IMU time through imu.csv pc_time_s (smallest arrival delay).
        ref_mv: the MVC (else RVC) reference of that sensor from emg_normalization.json (copied in at the start) or
        the participant's mvc_rvc/normalization.json (step 5).
"""
import csv
import glob
import json
import os
import re
from urllib.parse import urlencode

import numpy as np

import video_h264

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
        no_imu = summ.get("imu_recording") is False
        samples = int((((_json(os.path.join(d, "emg.json")) or {}).get("samples") or {}).get("emg")) or 0) if no_imu else None
        out.append({"name": os.path.basename(d), "dir": d, "rel": os.path.relpath(d, root).replace(os.sep, "/"),
                    "files": files, "bytes": sum(f["bytes"] for f in files),
                    "started": meta.get("created"), "date": meta.get("date", ""), "subject": meta.get("subject", ""),
                    "subject_id": meta.get("subject", ""), "task": meta.get("task", ""), "task_name": meta.get("task_name", ""),
                    "trial": meta.get("name", ""), "trial_n": meta.get("trial", ""), "notes": meta.get("note") or "",
                    "duration_s": summ.get("duration_s"), "frames": summ.get("frames"), "missing": summ.get("missing"),
                    "filled": bool(summ.get("filled") and not summ["filled"].get("still_missing")),
                    "sd_file": summ.get("sd_file"), "sync": None, "aborted": False,
                    # recorded with Record IMU off (Settings): EMG / video only, no imu.csv
                    "no_imu": no_imu, "samples": samples,
                    "video": _video_brief(d),
                    "mtime": os.path.getmtime(s)})
    out += _emg_sessions(root)
    out.sort(key=lambda r: r["mtime"], reverse=True)
    return out[:limit]


EMG_TASK = {"REST": ("emg_rest", "EMG offset (resting baseline)"), "MVC": ("emg_mvc", "MVC"), "RVC": ("emg_rvc", "RVC")}


def _emg_meta(folder):
    """An EMG-only recording (data/<date>/<subject>/mvc_rvc/<name>/, written by mvc.py: EMG offset, MVC and RVC reps)
    in the shape of a trial's session.json + summary.json; None when the folder is not one."""
    m = _json(os.path.join(folder, "mvc.json"))
    ej = _json(os.path.join(folder, "emg.json"))
    if not m or not ej:
        return None
    task, label = EMG_TASK.get(m.get("kind"), ("emg_" + str(m.get("kind", "")).lower(), str(m.get("kind", "EMG"))))
    name = label if m.get("kind") == "REST" else f"{label} · {m.get('name') or m.get('test') or ''}"
    fs = float((ej.get("rates") or {}).get("emg_hz") or 0)
    n = int((ej.get("samples") or {}).get("emg") or 0)
    return {"date": m.get("date", ""), "subject": m.get("subject", ""), "task": task, "task_name": name, "trial": m.get("rep", ""),
            "name": m.get("trial") or os.path.basename(folder), "created": m.get("created"),
            "duration_s": round(n / fs, 2) if fs else None, "samples": n,
            "note": "excluded from the references" if m.get("excluded") and not m.get("aborted") else "",
            "aborted": bool(m.get("aborted")), "cues": m.get("cues") or {}}


def _emg_sessions(root):
    out = []
    for mj in glob.glob(os.path.join(root, "*", "*", "mvc_rvc", "*", "mvc.json")):
        d = os.path.dirname(mj)
        m = _emg_meta(d)
        if not m:
            continue
        files = [{"name": e.name, "bytes": e.stat().st_size} for e in sorted(os.scandir(d), key=lambda e: e.name) if e.is_file()]
        out.append({"name": os.path.basename(d), "dir": d, "rel": os.path.relpath(d, root).replace(os.sep, "/"),
                    "files": files, "bytes": sum(f["bytes"] for f in files), "started": m["created"], "date": m["date"],
                    "subject": m["subject"], "subject_id": m["subject"], "task": m["task"], "task_name": m["task_name"],
                    "trial": m["name"], "trial_n": m["trial"], "notes": m["note"], "duration_s": m["duration_s"],
                    "frames": 0, "missing": 0, "filled": False, "sd_file": None, "sync": None, "aborted": m["aborted"],
                    "emg_only": True, "samples": m["samples"], "video": None, "mtime": os.path.getmtime(mj)})
    return out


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
    for name, r in sorted((vj.get("start") or {}).items()):
        if not r.get("ok"):
            continue
        files = [{"file": f, "url": "/api/video?" + urlencode({"rel": rel, "f": f}), "bytes": os.path.getsize(os.path.join(vd, f)),
                  "h264": video_h264.url(rel, f) if video_h264.has_copy(vd, f) else None,   # copy for the player (video_h264.py)
                  "codec": video_h264.codec(os.path.join(vd, f))}
                 for f in have if re.search(rf"_{re.escape(name)}(_ch\d\d)?\.mp4$", f, re.I)]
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
                "align": sc.get("align"),     # jig offsets q0 was taken with (q_aligned = conj(offset) * q)
                "align_after": _align_after(folder, sc.get("align_after_restart")),
                "source": "spine_cal.json (saved with this recording)"}
    return None


def _align_after(folder, aar):
    """An IMU that restarted while this trial ran and was re-zeroed later: {imu: {"t": s, "align": q}}, the new offset
    from imu.t >= t on (t = the restart's PC time on the page's IMU time axis, through the fastest-arriving frame)."""
    if not aar:
        return None
    try:
        with open(_imu_path(folder), newline="") as f:
            rd = csv.reader(f)
            head = next(rd)
            it, ip = head.index("t_us"), head.index("pc_time_s")
            t0, best = None, None
            for r in rd:
                try:
                    tu = int(float(r[it]))
                except (ValueError, IndexError):
                    continue
                t0 = tu if t0 is None else t0
                try:
                    d = float(r[ip]) - (tu - t0) / 1e6
                except (ValueError, IndexError):
                    continue
                best = d if best is None or d < best else best
    except (OSError, StopIteration, ValueError):
        return None
    if best is None:
        return None
    return {n: {"t": round(float(v["pc_s"]) - best, 4), "align": v["align"]} for n, v in aar.items()
            if isinstance(v, dict) and v.get("pc_s") is not None and v.get("align")}


EMG_BIN_S = 0.005             # Review envelope bins (min / max / RMS per bin)
EMG_MIN_BINS = 4000           # short recordings: finer bins, so the plot has more bins than pixels
EMG_RMS_S = 0.1               # moving RMS shown in Review


def _pc_to_imu(folder):
    """(a, n): IMU time = PC time - a, from the imu.csv rows (a = smallest pc_time_s - board time: the frame that
    arrived fastest), and the number of rows used; (None, 0) without pc_time_s."""
    try:
        with open(_imu_path(folder), newline="") as f:
            rd = csv.reader(f)
            head = next(rd)
            it, ip = head.index("t_us"), head.index("pc_time_s")
            t0, best, n = None, None, 0
            for r in rd:
                try:
                    tu, pc = int(r[it]), float(r[ip])
                except (ValueError, IndexError):
                    continue
                t0 = tu if t0 is None else t0
                d = pc - (tu - t0) / 1e6
                best = d if best is None or d < best else best
                n += 1
            return best, n
    except (OSError, StopIteration, ValueError):
        return None, 0


def _emg(folder, subject_dir=None):
    ej = _json(os.path.join(folder, "emg.json"))
    if not ej:
        return None
    fs = float((ej.get("rates") or {}).get("emg_hz") or 0)
    path = os.path.join(folder, (ej.get("files") or {}).get("emg") or "emg.csv")
    if not fs or not os.path.isfile(path):
        return None
    with open(path, newline="") as f:
        rd = csv.reader(f)
        head = next(rd, [])
        cols = [i for i, h in enumerate(head) if h.endswith("_emg")]
        rows = [[r[i] for i in cols] for r in rd if len(r) >= len(head)]
    if not cols or not rows:
        return None
    x = np.array(rows, dtype=float) * 1000.0                 # V -> mV
    x -= x.mean(axis=0)
    # 5 ms bins, finer for a short recording (down to single samples) so its trace is as dense as the live view's:
    # the page gets at least EMG_MIN_BINS bins when the recording has that many samples
    per = max(1, min(int(round(EMG_BIN_S * fs)), len(x) // EMG_MIN_BINS))
    nb = len(x) // per
    if not nb:
        return None
    xb = x[:nb * per].reshape(nb, per, -1)
    ss = (xb ** 2).sum(axis=1)                               # per bin and channel
    k = max(1, int(round(EMG_RMS_S * fs / per)))
    cs = np.cumsum(np.vstack([np.zeros((1, ss.shape[1])), ss]), axis=0)
    lo = np.maximum(np.arange(nb) - k // 2, 0)
    hi = np.minimum(np.arange(nb) + (k - k // 2), nb)
    rms = np.sqrt((cs[hi] - cs[lo]) / ((hi - lo)[:, None] * per))
    tap = _json(os.path.join(folder, "emg_sync_tap.json"))
    if tap and tap.get("offset_s") is not None:
        t0, src = float(tap["offset_s"]), "sync tap (emg_sync_tap.json)"
    else:
        win = (ej.get("sync") or {}).get("emg_t0_window") or [None, None]
        pc0 = win[1] if win[1] is not None else win[0]
        a, n = _pc_to_imu(folder)
        if pc0 is None or a is None:
            t0, src = 0.0, "unknown (no PC times): EMG drawn from IMU time 0"
        else:
            t0 = pc0 - a
            w = (ej.get("sync") or {}).get("emg_t0_window_ms")
            if (ej.get("start") or {}).get("joined_live_stream"):    # live view on: no START, the file began in a running stream
                src = "PC clock (joined the live stream: sample 0 placed at the arrival of its block, so late by the unmeasured TCU / transfer delay; a sync tap gives the true offset)"
            else:
                src = f"PC clock (EMG start window {w} ms wide, sample 0 at its end; a sync tap gives the true offset)"
    # normalization references: copied into the trial at its start, else the participant's current file
    ref = _json(os.path.join(folder, "emg_normalization.json"))
    ref_src = "emg_normalization.json (saved with this trial)"
    if not ref:
        ref = _json(os.path.join(subject_dir or os.path.dirname(folder), "mvc_rvc", "normalization.json"))
        ref_src = "mvc_rvc/normalization.json (this participant)"
    names = [head[i][:-4] for i in cols]
    chans = []
    for j, nm in enumerate(names):
        r = ((ref or {}).get("sensors") or {}).get(nm) or {}
        ref_mv, ref_kind = r.get("mvc_mV"), "MVC"
        if not ref_mv and r.get("rvc"):
            # several RVC tests (erector spinae + multifidus, obliques): the one this sensor was most active in
            key = max(sorted(r["rvc"]), key=lambda k: r["rvc"][k].get("mean_mV") or 0)
            ref_mv, ref_kind = r["rvc"][key].get("mean_mV"), f"RVC {key}"
        chans.append({"name": nm, "muscle": "", "side": "", "min": _round(xb[:, :, j].min(axis=1), 4),
                      "max": _round(xb[:, :, j].max(axis=1), 4), "rms": _round(rms[:, j], 5),
                      "ref_mv": ref_mv or None, "ref_kind": ref_kind if ref_mv else None})
    return {"t0": round(t0, 4), "t0_src": src, "n_samples": int(len(x)), "rate_hz": fs, "bin_s": per / fs,
            "channels": chans, "norm_source": ref_src if any(c["ref_mv"] for c in chans) else None,
            "norm_saved": (ref or {}).get("created"), "file": os.path.basename(path)}


def load(folder, root):
    em = _emg_meta(folder) if os.path.basename(os.path.dirname(folder)) == "mvc_rvc" else None
    if em:                                           # EMG offset / MVC / RVC rep: EMG only, time from its first sample
        emg = _emg(folder, os.path.dirname(os.path.dirname(folder)))
        if emg is None:
            raise ValueError("no EMG samples in this recording")
        emg["t0"], emg["t0_src"] = 0.0, "EMG only: time from the first EMG sample"
        t0 = (((_json(os.path.join(folder, "emg.json")) or {}).get("sync") or {}).get("emg_t0_window") or [None, None])[1]
        events = [{"type": "marker" if k in ("go", "relax") else k, "detail": {"ready": "get ready", "go": "start", "relax": "stop"}.get(k, k),
                   "frame": -1, "t": round(v - t0, 3), "pc_time": v}
                  for k, v in sorted(em["cues"].items(), key=lambda kv: kv[1]) if t0 is not None and k in ("ready", "go", "relax")]
        meta = {"session": em["name"], "name": em["name"], "started": em["created"], "created": em["created"], "date": em["date"],
                "subject": em["subject"], "task": em["task"], "task_name": em["task_name"], "trial": em["trial"],
                "duration_s": em["duration_s"], "frames_received": 0, "missing_frames": 0, "markers": 0, "rate_hz": None,
                "aborted": em["aborted"], "sync_ok": None, "sd_note": "EMG only (no IMU)", "sd_state": "good", "label": em["name"],
                "notes": em["note"], "rel": os.path.relpath(folder, root).replace(os.sep, "/")}
        return {"ok": True, "meta": meta, "imu": None, "emg": emg, "events": events, "cal": None, "video": None}
    summ = _json(os.path.join(folder, "summary.json")) or {}
    meta = _json(os.path.join(folder, "session.json")) or {}
    no_imu = meta.get("imu_recording") is False       # recorded with Record IMU off: EMG / video only
    imu = None if no_imu else _imu(folder)
    filled = summ.get("filled")
    if no_imu:
        sd_note, sd_state = "IMU recording was off (no IMU in this trial)", "good"
    elif not summ.get("missing"):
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
    try:
        emg = _emg(folder)
    except (OSError, ValueError) as e:
        emg = None
        meta["emg_error"] = str(e)
    if no_imu:
        # No board clock: the page's time axis is the PC clock, 0 = the first EMG sample (the latest time it can have
        # been taken, emg.json emg_t0_window[1]), or without EMG the trial's "start" row in events.csv. Events and the
        # video offsets (gopro_* rows) are placed by their PC times on that axis.
        meta["no_imu"] = True
        win = (((_json(os.path.join(folder, "emg.json")) or {}).get("sync") or {}).get("emg_t0_window") or [None, None])
        pc0 = (win[1] if win[1] is not None else win[0]) if emg else None
        if pc0 is None:
            pc0 = next((float(e["pc_time"]) for e in events if e["type"] == "start" and e["pc_time"]), None)
        for e in events:
            try:
                e["t"] = round(float(e["pc_time"]) - pc0, 4) if pc0 is not None else None
            except (TypeError, ValueError):
                e["t"] = None
        if emg:
            emg["t0"], emg["t0_src"] = 0.0, "no IMU in this trial: time from the first EMG sample (PC clock)"
    return {"ok": True, "meta": meta, "imu": imu, "emg": emg, "events": events, "cal": _cal(folder),
            "video": _video(folder, rel, events)}
