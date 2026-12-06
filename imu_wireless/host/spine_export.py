"""Per-frame spine kinematics of one recording, saved next to imu.csv (same maths as the Review page).

  spine_kinematics.csv   one row per frame of the source (imu_filled.csv when there is one, else imu.csv):
                         sensor-to-sensor orientations of adjacent IMUs (quaternions), the joint rotations and joint
                         angles of the Review page's "Spine model" card, kyphosis and lordosis
  spine_kinematics.json  what every column is: units, signs, frames, formulas, the calibration that was used

export(folder) writes both (or nothing, with the reason, when the recording has no jig alignment and no spine
calibration). The server calls it when a task recording stops, again when the SD copy filled its gaps, and when a heading
re-zero changed the recording's spine_cal.json. By hand, for older recordings:  python spine_export.py <trial folder> ...

This is a NumPy port of static/spinemath.js (alignQ, segment, jointAngles, curvature, spineAngles) and of the map /
alignment handling in static/review.js (openRec, calState); LAYOUTS mirrors static/braces.js. tests/test_spine_export.py
checks all three against the JavaScript. Differences from the page, on purpose:
  - every frame at the csv's precision (the page rounds quaternions to 5 decimals and thins recordings > 60000 frames)
  - a frame where an IMU was not running (<imu>_ok = 0) is left empty for everything that needs that IMU (the page
    computes with whatever the frame holds)
Quaternions are [w, x, y, z], unit, Hamilton convention (v_world = q v_sensor q*), as in imu.csv.
"""
import json
import os
import sys
import threading
import time

import numpy as np

CSV_NAME, JSON_NAME = "spine_kinematics.csv", "spine_kinematics.json"
FORMAT = 1
CAL_TASKS = ("jigcal", "calstill", "calbend", "calrezero")     # calibration recordings: no export

# static/braces.js BRACES (key, sensors top to bottom, up / lo, angles)
LAYOUTS = [
    {"key": "brace8", "sensors": ["C7", "T3", "T6", "T9", "T11", "L1", "L3", "S1"], "up": "T6", "lo": "T11",
     "angles": {"joints": [{"key": "j", "label": "T6–T11", "up": "T6", "lo": "T11"}], "kyphosis": None, "lordosis": None}},
    {"key": "set6", "sensors": ["T1", "T7", "T12", "L3", "L5", "S2"], "up": "T7", "lo": "T12",
     "angles": {"joints": [{"key": "ut", "label": "Upper thorax", "up": "T1", "lo": "T7"},
                           {"key": "lt", "label": "Lower thorax", "up": "T7", "lo": "T12"},
                           {"key": "ul", "label": "Upper lumbar", "up": "T12", "lo": "L3"},
                           {"key": "ll", "label": "Lower lumbar", "up": "L3", "lo": "L5"}],
                "kyphosis": {"up": "T1", "lo": "T12"}, "lordosis": {"up": "T12", "lo": "S2"}}},
]
_LOCK = threading.Lock()
ID = np.array([1.0, 0.0, 0.0, 0.0])


# ---------------- quaternion maths (static/spinemath.js, on (..., 4) arrays) ----------------
def qmul(a, b):
    aw, ax, ay, az = np.moveaxis(np.asarray(a, float), -1, 0)
    bw, bx, by, bz = np.moveaxis(np.asarray(b, float), -1, 0)
    return np.stack([aw * bw - ax * bx - ay * by - az * bz,
                     aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw], axis=-1)


def qconj(q):
    return np.asarray(q, float) * np.array([1.0, -1.0, -1.0, -1.0])


def qnorm(q):
    n = np.linalg.norm(q, axis=-1, keepdims=True)
    return q / np.where(n == 0, 1.0, n)


def euler_xyz(q):
    """Intrinsic X-Y-Z angles [flexion, lateral bend, axial rotation] in degrees (spinemath.js eulerXYZ)."""
    w, x, y, z = np.moveaxis(np.asarray(q, float), -1, 0)
    r00, r01, r02 = 1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)
    r12, r22 = 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)
    with np.errstate(invalid="ignore"):
        return np.degrees(np.stack([np.arctan2(-r12, r22), np.arcsin(np.clip(r02, -1, 1)), np.arctan2(-r01, r00)], axis=-1))


def segment(q, q0, B):
    """Segment rotation from the still hold in the body frame: B^-1 (q q0^-1) B."""
    return qnorm(qmul(qmul(qconj(B), qmul(q, qconj(q0))), B))


def joint_q(seg_up, seg_lo):
    return qmul(qconj(seg_lo), seg_up)


def curvature(q_up, q_lo, q0_lo, B):
    """Flexion component of the upper sensor relative to the lower one, in the lower segment's body axes [deg]."""
    M = qmul(qconj(q0_lo), B)
    return euler_xyz(qmul(qmul(qconj(M), qmul(qconj(q_lo), q_up)), M))[..., 0]


def layout_for(names):
    """braces.js braceFor: the layout that shares the most names with the recording's IMUs (first wins a tie)."""
    best, n = None, 0
    for b in LAYOUTS:
        k = sum(1 for s in b["sensors"] if s in names)
        if k > n:
            best, n = b, k
    return best


def seg_map(layout, cal_map, names):
    """review.js calState: {segment: IMU name}."""
    up, lo = layout["up"], layout["lo"]
    cm = cal_map if isinstance(cal_map, dict) else None
    if cm and cm.get(up) in names and cm.get(lo) in names:
        m = dict(cm)
    elif up in names and lo in names:
        m = {up: up, lo: lo}
    else:
        m = {up: names[0] if names else None, lo: names[1] if len(names) > 1 else None}
    for s in layout["sensors"]:
        if not m.get(s) and s in names:
            m[s] = s
    return m


# ---------------- one recording ----------------
def _json(path):
    try:
        with open(path, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def source_path(folder):
    p = os.path.join(folder, "imu_filled.csv")
    return p if os.path.isfile(p) else os.path.join(folder, "imu.csv")


def read_frames(path):
    """frame, t [s from the first row], {imu: (n, 4) quaternions as recorded, NaN where the IMU was not ok}."""
    import pandas as pd
    df = pd.read_csv(path, low_memory=False)
    if not len(df):
        raise ValueError("no frames in " + os.path.basename(path))
    t_us = df["t_us"].to_numpy(dtype=np.float64)
    names = [h[:-3] for h in df.columns if h.endswith("_ok")]
    Q = {}
    for n in names:
        q = df[[f"{n}_{c}" for c in "wxyz"]].to_numpy(dtype=np.float64, copy=True)
        ok = pd.to_numeric(df[f"{n}_ok"], errors="coerce").fillna(0).to_numpy()
        q[(ok <= 0) | ~np.isfinite(q).all(axis=1) | (np.abs(q).sum(axis=1) == 0)] = np.nan
        Q[n] = q
    return df["frame"].to_numpy(dtype=np.int64), (t_us - t_us[0]) / 1e6, names, Q


def compute(frame, t, names, Q, cal, align_after=None):
    """Columns for the file. cal: spine_cal.json content (or {"align": jig offsets}); align_after {imu: {"t", "align"}}
    as review_data._align_after gives it. Returns (head, columns {name: (n,) array}, info for the sidecar)."""
    cal = cal or {}
    n = len(t)
    align, q0, B = cal.get("align") or None, cal.get("q0") or {}, cal.get("B")
    layout = layout_for(names)
    if layout is None:
        raise ValueError("none of this recording's IMU names belongs to a known sensor layout")
    m = seg_map(layout, cal.get("map"), names)
    pod = lambda s: m.get(s) or s                                                     # noqa: E731
    # jig-aligned quaternions (review.js openRec): q_aligned = conj(offset) * q; a restarted IMU: its new offset from t on
    qa = {}
    for nm in names:
        q = Q[nm]
        if align and align.get(nm) is not None:
            a = qmul(qconj(align[nm]), q)
            aa = (align_after or {}).get(nm)
            if aa:
                late = t >= aa["t"]
                a[late] = qmul(qconj(aa["align"]), q[late])
            q = a
        qa[nm] = q
    nan = np.full(n, np.nan)
    cols, head = {"frame": frame, "t_s": t}, ["frame", "t_s"]

    def put(name, v):
        cols[name] = v
        head.append(name)

    # 1. sensor-to-sensor orientation of adjacent IMUs: needs the jig alignment only
    present = [s for s in layout["sensors"] if pod(s) in names]
    pairs = [(present[i], present[i + 1]) for i in range(len(present) - 1)]
    for up, lo in pairs:
        ok = bool(align and align.get(pod(up)) is not None and align.get(pod(lo)) is not None)
        r = qnorm(qmul(qconj(qa[pod(lo)]), qa[pod(up)])) if ok else np.full((n, 4), np.nan)
        with np.errstate(invalid="ignore"):
            r = np.where(r[:, :1] < 0, -r, r)                                        # w >= 0
        for k, c in enumerate("wxyz"):
            put(f"rel_{up}_{lo}_q{c}", r[:, k])
    # 2. joint rotations / angles and curvatures (spinemath.js spineAngles): need the still hold and the forward bend
    q0ok = bool(q0 and pod(layout["up"]) and pod(layout["lo"]) and q0.get(pod(layout["up"])) and q0.get(pod(layout["lo"])))
    live = q0ok and bool(B)
    Bq = np.array(B, float) if B else ID

    def seg(s):
        p = pod(s)
        return segment(qa[p], np.array(q0[p], float), Bq) if live and p in qa and q0.get(p) else None

    spec = layout["angles"]
    for j in spec.get("joints") or []:
        su, sl = seg(j["up"]), seg(j["lo"])
        jq = joint_q(su, sl) if su is not None and sl is not None else np.full((n, 4), np.nan)
        e = euler_xyz(jq)
        base = f"{j['key']}_{j['up']}_{j['lo']}"
        for k, c in enumerate("wxyz"):
            put(f"{base}_q{c}", jq[:, k])
        for k, a in enumerate(("flex", "lat", "axial")):
            put(f"{base}_{a}_deg", e[:, k])
    absolute = bool(align and B)
    d = "" if absolute else "_delta"

    def curve(c, sign):
        if not c or not live:
            return nan
        pu, pl = pod(c["up"]), pod(c["lo"])
        if absolute:
            if pu not in qa or pl not in qa or not q0.get(pl):
                return nan
            return sign * curvature(qa[pu], qa[pl], np.array(q0[pl], float), Bq)
        su, sl = seg(c["up"]), seg(c["lo"])
        return sign * euler_xyz(joint_q(su, sl))[:, 0] if su is not None and sl is not None else nan

    put(f"kyphosis{d}_deg", curve(spec.get("kyphosis"), 1))
    put(f"lordosis{d}_deg", curve(spec.get("lordosis"), -1))
    info = {"layout": layout["key"], "segment_to_imu": {s: pod(s) for s in present}, "pairs": pairs,
            "joints": spec.get("joints") or [], "kyphosis": spec.get("kyphosis"), "lordosis": spec.get("lordosis"),
            "has_align": bool(align), "has_q0": q0ok, "has_B": bool(B), "angles": live, "absolute": absolute,
            "curve_suffix": d}
    return head, cols, info


def describe(info, cal, source, n, align_after, folder):
    """The sidecar: every column, its unit, sign and frame."""
    cols = []

    def add(names, unit, text):
        cols.append({"names": names, "unit": unit, "description": text})

    add(["frame"], "count", "frame number of the source file (same as imu.csv 'frame'); use it to join with imu.csv")
    add(["t_s"], "s", "seconds from the first frame of the source file, board clock (t_us), as on the Review page")
    for up, lo in info["pairs"]:
        add([f"rel_{up}_{lo}_q{c}" for c in "wxyz"], "unit quaternion", (
            f"orientation of the {up} sensor expressed in the {lo} sensor's frame: conj(qa_{lo}) * qa_{up}, with "
            "qa = conj(jig offset) * q the jig-aligned quaternion. Unit quaternion, w >= 0. Identity when the two "
            "sensors are parallel as they were in the jig. Includes the standing posture; needs no still hold."))
    for j in info["joints"]:
        b = f"{j['key']}_{j['up']}_{j['lo']}"
        add([f"{b}_q{c}" for c in "wxyz"], "unit quaternion", (
            f"{j['label']}: rotation of {j['up']} relative to {j['lo']} since the still hold, in the body frame: "
            "conj(seg_lo) * seg_up, seg = conj(B) * qa * conj(q0) * B. Identity in the still hold."))
        add([f"{b}_{a}_deg" for a in ("flex", "lat", "axial")], "deg", (
            "intrinsic X-Y-Z Euler angles of that joint rotation [deg], 0 in the still hold: flexion (about X, + = "
            "forward), lateral bend (about Y, + = to the left), axial rotation (about Z, + = to the left). The values "
            "of the Review page's joint table."))
    d = info["curve_suffix"]
    if info["absolute"]:
        add(["kyphosis_deg"], "deg", ("sagittal angle between the %s and %s sensor surfaces, standing curvature included "
                                "[deg], + = kyphotic: flexion component of conj(qa_lo) * qa_up in the lower segment's "
                                "body axes (M = conj(q0_lo) * B; eulerXYZ(conj(M) * rel * M)[0])"
                                % ((info["kyphosis"] or {}).get("up"), (info["kyphosis"] or {}).get("lo"))))
        add(["lordosis_deg"], "deg", ("same between %s and %s with the sign turned: + = lordotic [deg]"
                                % ((info["lordosis"] or {}).get("up"), (info["lordosis"] or {}).get("lo"))))
    else:
        add([f"kyphosis{d}_deg"], "deg", "change of the kyphosis angle from the still hold (no jig alignment: the standing curvature is unknown)")
        add([f"lordosis{d}_deg"], "deg", "change of the lordosis angle from the still hold")
    notes = []
    if not info["has_align"]:
        notes.append("No jig alignment in this recording: the rel_* columns are empty (each IMU has its own heading zero), "
                     "and the joint angles assume the IMUs share one world frame.")
    if not info["angles"]:
        notes.append("No still hold and forward bend (spine_cal.json q0 / B) in this recording: joint and curvature columns are empty.")
    if not info["kyphosis"] and not info["lordosis"]:
        notes.append("Kyphosis / lordosis are not defined for this sensor layout: those columns are empty.")
    return {
        "format": FORMAT, "file": CSV_NAME, "source": os.path.basename(source), "frames": n,
        "written": time.strftime("%Y-%m-%d %H:%M:%S"),
        "written_by": "imu_wireless/host/spine_export.py (port of static/spinemath.js, the Review page's maths)",
        "layout": info["layout"], "segment_to_imu": info["segment_to_imu"],
        "conventions": {
            "quaternion": "[w, x, y, z], unit, Hamilton; v_parent = q * v_child * conj(q)",
            "body_frame": "fixed at the calibration: X to the participant's left (forward-bend axis), Y posterior, Z up (gravity). "
                          "World-fixed, heading not north-referenced (BNO085 game rotation vector, no magnetometer).",
            "sensor_alignment": "jig alignment (spine_cal.json 'align'): qa = conj(offset) * q puts every IMU in the "
                                "reference IMU's world frame, so sensors that were parallel in the jig give identity. "
                                "Assumes every pod sits on the back the same way round.",
            "euler": "intrinsic X-Y-Z of the joint rotation; flexion = atan2(-r12, r22), lateral = asin(r02), axial = atan2(-r01, r00)",
            "empty_cell": "not available: an IMU of that pair was not running in that frame (<imu>_ok = 0), was excluded, or the calibration is missing",
            "chaining": "non-adjacent pairs follow from the adjacent ones, lower pair first: rel_A_C = rel_B_C * rel_A_B",
        },
        "columns": cols,
        "calibration": {"source": "spine_cal.json" if cal.get("q0") else "jig_alignment.json" if cal.get("align") else None,
                        "when": cal.get("when"), "jig_alignment": info["has_align"], "still_hold_q0": info["has_q0"],
                        "forward_bend_B": info["has_B"], "B": cal.get("B"), "q0": cal.get("q0"), "align": cal.get("align"),
                        "align_after_restart": align_after or None,
                        "align_after_restart_note": "an IMU that restarted during this trial: its new offset from t_s >= t on" if align_after else None},
        "differences_from_review_page": "every frame at full csv precision (the page rounds quaternions to 5 decimals and "
                                        "thins recordings over 60000 frames); frames where an IMU was not running are empty",
        "notes": notes,
    }


def _fmt(v, nd):
    return "" if not np.isfinite(v) else f"{round(float(v), nd) + 0.0:.{nd}f}"        # + 0.0: no "-0.000"


def export(folder):
    """Write spine_kinematics.csv / .json into a trial folder. Returns {"ok": True, "file", "frames", ...} or
    {"ok": False, "skipped": reason}. Never touches imu.csv."""
    meta = _json(os.path.join(folder, "session.json")) or {}
    if meta.get("task") in CAL_TASKS:
        return {"ok": False, "skipped": "calibration recording"}
    src = source_path(folder)
    if not os.path.isfile(src):
        return {"ok": False, "skipped": "no imu.csv"}
    cal = _json(os.path.join(folder, "spine_cal.json")) or {}
    if not cal.get("q0"):
        ja = _json(os.path.join(folder, "jig_alignment.json")) or {}
        off = {n: v["q_world_offset"] for n, v in (ja.get("imus") or {}).items() if isinstance(v, dict) and v.get("q_world_offset")}
        cal = {"align": off, "when": ja.get("when")} if off else {}
    if not cal.get("q0") and not cal.get("align"):
        return {"ok": False, "skipped": "no jig alignment and no spine calibration in this recording"}
    import review_data
    aa = review_data._align_after(folder, cal.get("align_after_restart")) if cal.get("q0") else None
    with _LOCK:
        frame, t, names, Q = read_frames(src)
        head, cols, info = compute(frame, t, names, Q, cal, aa)
        nd = {h: 0 if h == "frame" else 5 if h == "t_s" else 3 if h.endswith("_deg") else 6 for h in head}
        tmp = os.path.join(folder, CSV_NAME + ".tmp")
        with open(tmp, "w", newline="", encoding="utf-8") as f:
            f.write(",".join(head) + "\n")
            arr = [cols[h] for h in head]
            for i in range(len(t)):
                f.write(",".join(str(int(a[i])) if h == "frame" else _fmt(a[i], nd[h]) for h, a in zip(head, arr)) + "\n")
        os.replace(tmp, os.path.join(folder, CSV_NAME))
        side = describe(info, cal, src, len(t), aa, folder)
        tmpj = os.path.join(folder, JSON_NAME + ".tmp")
        with open(tmpj, "w", encoding="utf-8") as f:
            json.dump(side, f, indent=1, ensure_ascii=False)
        os.replace(tmpj, os.path.join(folder, JSON_NAME))
    return {"ok": True, "file": CSV_NAME, "frames": len(t), "source": os.path.basename(src), "angles": info["angles"],
            "relative": info["has_align"], "absolute": info["absolute"]}


if __name__ == "__main__":
    if len(sys.argv) < 2:
        raise SystemExit("usage: python spine_export.py <trial folder> [<trial folder> ...]")
    for d in sys.argv[1:]:
        try:
            print(d, export(d))
        except Exception as e:  # noqa: BLE001
            print(d, "FAILED:", e)
