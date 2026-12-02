"""Apply the six-face jig calibration (jig_calibration.json) to a recording's raw accelerometer / gyroscope.

The raw columns are never changed. The result is a new file next to them:

  imu_corrected.csv     every column of the source (imu_filled.csv when there is one, else imu.csv), unchanged,
                        then per IMU  <IMU>_ax_c, _ay_c, _az_c [m/s^2]   _gx_c, _gy_c, _gz_c [rad/s]
  imu_corrected.json    which calibration was used (path, SHA-256, when it was recorded, hours from this recording),
                        the frame, the equations, the parameters applied per IMU, and the IMUs left uncorrected and why
  summary.json          gets a short "sensor_correction" entry pointing at those two files

Model (jig_calibration.fit_accel, per IMU; a = raw accelerometer, w = raw gyroscope):
  accelerometer   C (a - b) = f_jig,  C = R K  (polar decomposition: R rotation, K symmetric)
                    frame "sensor" (default)  a_c = K (a - b)          sensor axes, bias + scale + cross-axis removed
                    frame "jig"               a_c = C (a - b) = R K (a - b)   also rotated into the jig axes
  gyroscope       w_c = w - b_g                (sensor);   w_c = R (w - b_g)   (jig)
                  A still jig cannot give gyroscope scale or cross-axis errors: only the bias is removed.

Held-out check (per IMU): the accelerometer is corrected only if, fitting on 5 faces and testing on the 6th, the
corrected gravity norm is closer to g than the raw one (mean over the 6 faces). Otherwise that IMU's _ax_c.._az_c stay
empty, with the numbers in imu_corrected.json (--force-accel overrides). The gyroscope bias is always removed.

Which calibration: every data/<date>/<subject>/<rec>/jig_calibration.json with "ok": true is a candidate. Its time is
the start of the jig recording it came from (session.json "created"; the analysis time "when" if that is missing).
"hours_from_recording" in the metadata = calibration time - recording time (negative: calibrated before).
The newest one recorded at or before this recording is used; if there is none, the oldest one after it (flagged
"after_recording"). Calibrations are matched to IMUs by name (T1, T7, ...: the board's mux slot), so they follow the
slot, not the physical board: swap boards between slots and re-run the jig calibration.

Not corrected by this: the quaternion columns (w, x, y, z and _jw.._jz). They are the BNO085's own on-chip fusion
of its internally calibrated accelerometer and gyroscope; the host cannot feed corrected samples back into it.

Usage:
  python host/sensor_correction.py <recording folder> [more ...] [--cal path/to/jig_calibration.json]
         [--frame sensor|jig] [--data <data dir>]
"""
import argparse
import csv
import hashlib
import json
import os
import sys
import time
from datetime import datetime

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import jig_calibration as jc   # noqa: E402

OUT_CSV = "imu_corrected.csv"
OUT_JSON = "imu_corrected.json"
SUFFIX = "_c"
TIME_FMT = "%Y-%m-%d %H:%M:%S"


def _json(path):
    try:
        with open(path, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def _write_json(path, data):
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2, ensure_ascii=False)
    os.replace(tmp, path)


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def _parse_time(s):
    try:
        return datetime.strptime(str(s), TIME_FMT)
    except (TypeError, ValueError):
        return None


# --------------------------------------------------------------------------- calibrations
def usable_imus(cal):
    """IMU names in a jig_calibration.json dict that have both an accelerometer fit and a gyroscope bias."""
    return sorted(p for p, r in (cal.get("imus") or {}).items() if r.get("accel") and r.get("gyro"))


def find_calibrations(data_dir):
    """Every jig_calibration.json under data_dir/<date>/<subject>/<rec>/, oldest first.
    Each: {path, recorded (datetime or None), when, ok, imus (usable)}."""
    import glob
    out = []
    for p in glob.glob(os.path.join(data_dir, "*", "*", "*", "jig_calibration.json")):
        cal = _json(p)
        if not cal or cal.get("kind") != "jig_calibration":
            continue
        meta = _json(os.path.join(os.path.dirname(p), "session.json")) or {}
        recorded = _parse_time(meta.get("created")) or _parse_time(cal.get("when"))
        out.append({"path": p, "recorded": recorded, "when": cal.get("when"), "ok": cal.get("ok") is True,
                    "imus": usable_imus(cal)})
    out.sort(key=lambda c: (c["recorded"] or datetime.min, c["path"]))
    return out


def select_calibration(cands, rec_time, names=None):
    """The newest valid calibration recorded at or before rec_time; else the oldest valid one after it.
    Valid: "ok" true and at least one of `names` (all, when names is None) has a full fit.
    Returns (candidate, after_recording) or (None, None)."""
    def fits(c):
        return c["ok"] and c["recorded"] is not None and (names is None or set(c["imus"]) & set(names))
    good = [c for c in cands if fits(c)]
    if not good:
        return None, None
    if rec_time is None:
        return good[-1], False
    before = [c for c in good if c["recorded"] <= rec_time]
    if before:
        return before[-1], False
    return good[0], True


# --------------------------------------------------------------------------- held-out check
def holdout_check(imu_cal, g):
    """Leave-one-face-out check of one IMU's accelerometer fit, from the 6 face means stored in jig_calibration.json.
    For each face: fit C, b on the other 5, then compare | |C (a - b)| - g | with the uncorrected | |a| - g | on the
    face left out. The norm is used because it does not depend on how the board sits in the jig.
    Returns {raw_ms2, corrected_ms2 (means over the 6 faces), better (corrected < raw)} or None without 6 faces."""
    poses = {k: np.array(v["acc_mean_ms2"], float) for k, v in (imu_cal.get("poses") or {}).items()}
    if len(poses) < 6:
        return None
    raw, cor = [], []
    for held in poses:
        fit = jc.fit_accel({k: v for k, v in poses.items() if k != held}, g)
        C, b = np.array(fit["C"]), np.array(fit["bias_ms2"])
        a = poses[held]
        raw.append(float(abs(np.linalg.norm(a) - g)))
        cor.append(float(abs(np.linalg.norm(C @ (a - b)) - g)))
    r, c = float(np.mean(raw)), float(np.mean(cor))
    return {"raw_ms2": round(r, 5), "corrected_ms2": round(c, 5), "better": c < r,
            "per_face_raw_ms2": [round(float(v), 5) for v in raw], "per_face_corrected_ms2": [round(float(v), 5) for v in cor]}


# --------------------------------------------------------------------------- correction
def correct_arrays(acc, gyr, imu_cal, frame="sensor"):
    """acc [m/s^2], gyr [rad/s] (n, 3) -> corrected (n, 3) each; NaN in, NaN out. Uses jig_calibration.apply_calibration."""
    if frame not in ("sensor", "jig"):
        raise ValueError("frame must be 'sensor' or 'jig'")
    return jc.apply_calibration(acc, gyr, imu_cal, to_jig=frame == "jig")


def applied_params(imu_cal, frame):
    a = imu_cal["accel"]
    M = a["C"] if frame == "jig" else a["K"]
    return {"acc_bias_ms2": a["bias_ms2"], "acc_matrix": M,
            "acc_matrix_name": "C = R K" if frame == "jig" else "K",
            "gyro_bias_rad_s": [round(v / jc.RAD2DEG, 9) for v in imu_cal["gyro"]["bias_dps"]],
            "gyro_matrix": a["R_sensor_to_jig"] if frame == "jig" else np.eye(3).tolist(),
            "fit_residual_rms_ms2": a.get("residual_rms_ms2"), "scale_error_pct": a.get("scale_error_pct"),
            "cross_axis_pct": a.get("cross_axis_pct"), "misalignment_deg": a.get("misalignment_deg")}


def _source(folder):
    for name in ("imu_filled.csv", "imu.csv"):
        p = os.path.join(folder, name)
        if os.path.isfile(p):
            return p
    raise FileNotFoundError(f"{folder}: no imu.csv")


def _num(v):
    try:
        return float(v) if v not in ("", "nan") else np.nan
    except ValueError:
        return np.nan


def correct_recording(folder, data_dir=None, cal_path=None, frame="sensor", force_accel=False):
    """Write imu_corrected.csv / .json into a recording folder. Returns the metadata dict (also written).
    cal_path: use this jig_calibration.json instead of choosing one. data_dir: where to look for calibrations
    (default: two levels above the recording, i.e. data/).
    The accelerometer of an IMU is corrected only if the correction beats no correction on faces left out of the fit
    (holdout_check); otherwise its _ax_c.._az_c stay empty and the reason is recorded. force_accel=True skips that gate.
    The gyroscope bias is always removed when the calibration has it."""
    folder = os.path.normpath(folder)
    data_dir = os.path.normpath(data_dir or os.path.join(folder, "..", "..", ".."))
    src = _source(folder)
    with open(src, newline="") as f:
        rd = csv.reader(f)
        head = next(rd)
        rows = [r for r in rd if r]
    col = {h: i for i, h in enumerate(head)}
    names = [h[:-3] for h in head if h.endswith("_ax")]
    if not names:
        raise ValueError(f"{os.path.basename(src)} has no accelerometer columns (recorded without accelerometer + gyroscope)")
    meta = _json(os.path.join(folder, "session.json")) or {}
    rec_time = _parse_time(meta.get("created"))

    if cal_path:
        cal_path = os.path.normpath(cal_path)
        cal = _json(cal_path)
        if not cal or cal.get("kind") != "jig_calibration":
            raise ValueError(f"{cal_path} is not a jig_calibration.json")
        cmeta = _json(os.path.join(os.path.dirname(cal_path), "session.json")) or {}
        chosen = {"path": cal_path, "recorded": _parse_time(cmeta.get("created")) or _parse_time(cal.get("when")),
                  "when": cal.get("when"), "ok": cal.get("ok") is True, "imus": usable_imus(cal)}
        after, how = (bool(rec_time and chosen["recorded"] and chosen["recorded"] > rec_time), "given (--cal)")
    else:
        here = os.path.normcase(os.path.join(folder, "jig_calibration.json"))
        cands = [c for c in find_calibrations(data_dir) if os.path.normcase(os.path.normpath(c["path"])) != here]
        chosen, after = select_calibration(cands, rec_time, names)
        if chosen is None:
            raise FileNotFoundError(f"no valid jig_calibration.json (\"ok\": true) under {data_dir} for {', '.join(names)}"
                                    " (a jig recording's own result is not applied to itself)")
        cal = _json(chosen["path"])
        how = "newest valid at or before the recording" if not after else "oldest valid after the recording (none before)"

    imus_cal = cal.get("imus") or {}
    n = len(rows)
    out_cols, applied, skipped, accel_gated = [], {}, {}, {}
    for nm in names:
        r = imus_cal.get(nm)
        if not r or not r.get("accel") or not r.get("gyro"):
            skipped[nm] = ("not in the calibration" if not r else
                           "no accelerometer fit (fewer than 6 faces)" if not r.get("accel") else "no gyroscope bias")
            out_cols.append(np.full((n, 6), np.nan))
            continue
        acc = np.array([[_num(rw[col[f"{nm}_{c}"]]) if col[f"{nm}_{c}"] < len(rw) else np.nan for c in ("ax", "ay", "az")]
                        for rw in rows], dtype=float).reshape(n, 3)
        gyr = np.array([[_num(rw[col[f"{nm}_{c}"]]) if col[f"{nm}_{c}"] < len(rw) else np.nan for c in ("gx", "gy", "gz")]
                        for rw in rows], dtype=float).reshape(n, 3)
        ac, gc = correct_arrays(acc, gyr, r, frame)
        chk = holdout_check(r, cal.get("gravity_ms2") or jc.local_gravity())
        p = applied_params(r, frame)
        p["holdout_check"] = chk
        p["accel_corrected"] = bool(force_accel or (chk and chk["better"]))
        if not p["accel_corrected"]:
            ac[:] = np.nan
            accel_gated[nm] = (f"accelerometer left uncorrected: on faces left out of the fit the correction gives "
                               f"{chk['corrected_ms2']:.4f} m/s^2 gravity-norm error vs {chk['raw_ms2']:.4f} uncorrected"
                               if chk else "accelerometer left uncorrected: the calibration has no 6 face means to check it")
        elif force_accel and not (chk and chk["better"]):
            p["forced"] = True
        out_cols.append(np.hstack([ac, gc]))
        applied[nm] = p

    new_head = [f"{nm}_{c}{SUFFIX}" for nm in names for c in ("ax", "ay", "az", "gx", "gy", "gz")]
    fmt = ["%.4f"] * 3 + ["%.5f"] * 3                     # same resolution as the raw columns
    tmp = os.path.join(folder, OUT_CSV + ".tmp")
    with open(tmp, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(head + new_head)
        for i, rw in enumerate(rows):
            extra = []
            for block in out_cols:
                extra += ["" if not np.isfinite(v) else fmt[k] % v for k, v in enumerate(block[i])]
            w.writerow(list(rw) + extra)
    os.replace(tmp, os.path.join(folder, OUT_CSV))

    rel = lambda p: os.path.relpath(p, data_dir).replace(os.sep, "/")
    hours = (round((chosen["recorded"] - rec_time).total_seconds() / 3600, 3)
             if chosen["recorded"] and rec_time else None)
    info = {
        "kind": "sensor_correction", "created": time.strftime(TIME_FMT), "frame": frame,
        "source_csv": os.path.basename(src), "source_sha256": sha256(src), "output_csv": OUT_CSV,
        "rows": n, "raw_columns_unchanged": True,
        "columns": "<IMU>_ax_c,_ay_c,_az_c [m/s^2], <IMU>_gx_c,_gy_c,_gz_c [rad/s], after all source columns",
        "calibration": {"path": rel(chosen["path"]), "sha256": sha256(chosen["path"]), "chosen": how,
                        "recorded": chosen["recorded"].strftime(TIME_FMT) if chosen["recorded"] else None,
                        "analysed": chosen.get("when"), "recording": cal.get("recording"),
                        "recordings": cal.get("recordings"), "ok": cal.get("ok"), "gravity_ms2": cal.get("gravity_ms2"),
                        "hours_from_recording": hours, "after_recording": bool(after)},
        "equations": ({"acc": "a_c = K (a - b)", "gyro": "w_c = w - b_g"} if frame == "sensor" else
                      {"acc": "a_c = C (a - b),  C = R K", "gyro": "w_c = R (w - b_g)"}),
        "imus": applied, "imus_not_corrected": skipped, "accel_not_corrected": accel_gated,
        "not_corrected": "quaternion columns (BNO085 on-chip fusion); gyroscope scale and cross-axis (a still jig "
                         "cannot observe them)",
    }
    _write_json(os.path.join(folder, OUT_JSON), info)
    sp = os.path.join(folder, "summary.json")
    summ = _json(sp)
    if summ is not None:
        summ["sensor_correction"] = {"file": OUT_CSV, "info": OUT_JSON, "calibration": info["calibration"]["path"],
                                     "frame": frame, "imus": sorted(applied), "not_corrected": sorted(skipped),
                                     "accel_not_corrected": sorted(accel_gated)}
        _write_json(sp, summ)
    return info


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("recordings", nargs="+", help="recording folder(s) with accelerometer + gyroscope columns")
    ap.add_argument("--cal", help="use this jig_calibration.json instead of the newest valid one")
    ap.add_argument("--frame", choices=("sensor", "jig"), default="sensor",
                    help="sensor: own axes, bias/scale/cross-axis removed (default); jig: also rotated into the jig axes")
    ap.add_argument("--force-accel", action="store_true",
                    help="correct the accelerometer even where the held-out check says it makes it worse")
    ap.add_argument("--data", help="data folder to search for calibrations (default: the recording's data/)")
    args = ap.parse_args(argv)
    status = 0
    for rec in args.recordings:
        try:
            info = correct_recording(rec, args.data, args.cal, args.frame, args.force_accel)
        except (OSError, ValueError) as e:
            print(f"{rec}: {e}")
            status = 1
            continue
        c = info["calibration"]
        print(f"{rec}: {info['rows']} rows -> {OUT_CSV} ({info['frame']} frame), calibration {c['path']}"
              f" ({c['chosen']}, {c['hours_from_recording']} h from the recording)")
        if info["imus_not_corrected"]:
            print("  not corrected: " + "; ".join(f"{k}: {v}" for k, v in info["imus_not_corrected"].items()))
        for k, v in info["accel_not_corrected"].items():
            print(f"  {k}: {v}")
    return status


if __name__ == "__main__":
    sys.exit(main())
