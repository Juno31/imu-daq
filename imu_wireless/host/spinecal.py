"""Spine calibration from saved recordings (same maths as the GUI's live still hold / forward bend).

still_from_recording(folder, names, align) -> {"q0": {imu: [w,x,y,z]}, "moved_deg", "window_s"}
    Static (quiet standing) trial: the stillest 3 s of it is the neutral posture.
bend_from_recording(folder, q0, align) -> {"B": [w,x,y,z], "peak_deg", "twist_deg"}
    Flexion trial: the forward bend sets the body's left-right axis.

align {imu: q_world_offset} from the participant's jig alignment: q_aligned = conj(offset) * q puts every IMU in
the reference IMU's world frame (the game rotation vector's heading differs per IMU).
Quaternions are [w, x, y, z] (imu.csv columns <imu>_w .. <imu>_z).
"""
import datetime
import os

import numpy as np

STILL_WIN_S = 3.0
STILL_MAX_DEG = 3.0


def iso_utc(t):
    return datetime.datetime.fromtimestamp(t, datetime.timezone.utc).isoformat().replace("+00:00", "Z")


def qmul(a, b):                    # (..., 4) x (..., 4)
    aw, ax, ay, az = np.moveaxis(a, -1, 0)
    bw, bx, by, bz = np.moveaxis(b, -1, 0)
    return np.stack([aw * bw - ax * bx - ay * by - az * bz,
                     aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw], axis=-1)


def qconj(q):
    return q * np.array([1, -1, -1, -1])


def rotvec(q):                     # (..., 4) -> (..., 3) axis * angle [rad]
    q = np.where(q[..., :1] < 0, -q, q)
    s = np.linalg.norm(q[..., 1:], axis=-1, keepdims=True)
    th = 2 * np.arctan2(s, q[..., :1])
    with np.errstate(invalid="ignore", divide="ignore"):
        return np.where(s > 1e-9, q[..., 1:] / s * th, 0.0)


def qmean(qs):
    ref = qs[0]
    s = np.where((qs @ ref) < 0, -1.0, 1.0)[:, None]
    m = (qs * s).sum(axis=0)
    return m / np.linalg.norm(m)


def q_from_axes(X, Y, Z):
    M = np.column_stack([X, Y, Z])
    tr = np.trace(M)
    if tr > 0:
        s = np.sqrt(tr + 1) * 2
        q = [s / 4, (M[2, 1] - M[1, 2]) / s, (M[0, 2] - M[2, 0]) / s, (M[1, 0] - M[0, 1]) / s]
    elif M[0, 0] > M[1, 1] and M[0, 0] > M[2, 2]:
        s = np.sqrt(1 + M[0, 0] - M[1, 1] - M[2, 2]) * 2
        q = [(M[2, 1] - M[1, 2]) / s, s / 4, (M[0, 1] + M[1, 0]) / s, (M[0, 2] + M[2, 0]) / s]
    elif M[1, 1] > M[2, 2]:
        s = np.sqrt(1 + M[1, 1] - M[0, 0] - M[2, 2]) * 2
        q = [(M[0, 2] - M[2, 0]) / s, (M[0, 1] + M[1, 0]) / s, s / 4, (M[1, 2] + M[2, 1]) / s]
    else:
        s = np.sqrt(1 + M[2, 2] - M[0, 0] - M[1, 1]) * 2
        q = [(M[1, 0] - M[0, 1]) / s, (M[0, 2] + M[2, 0]) / s, (M[1, 2] + M[2, 1]) / s, s / 4]
    q = np.array(q)
    return q / np.linalg.norm(q)


def load(folder, names, align):
    """t [s] and {imu: (n, 4) aligned quaternions, NaN where the IMU was not ok}."""
    import pandas as pd
    p = os.path.join(folder, "imu_filled.csv")
    df = pd.read_csv(p if os.path.isfile(p) else os.path.join(folder, "imu.csv"))
    t = df["t_us"].to_numpy(dtype=np.float64) / 1e6
    out = {}
    for n in names:
        cols = [f"{n}_{c}" for c in "wxyz"]
        if not all(c in df for c in cols):
            raise RuntimeError(f"{os.path.basename(folder)} has no data for {n}")
        q = df[cols].to_numpy(dtype=np.float64, copy=True)
        q[df[f"{n}_ok"].to_numpy() <= 0] = np.nan
        if align and n in align:
            q = qmul(qconj(np.array(align[n], float)), q)
        out[n] = q
    return t, out


def still_from_recording(folder, names, align):
    t, Q = load(folder, names, align)
    dt = np.median(np.diff(t)) if len(t) > 1 else 0.01
    w = max(20, int(round(STILL_WIN_S / dt)))
    step = max(1, w // 12)
    best = None
    for i in range(0, max(1, len(t) - w + 1), step):
        worst, means = 0.0, {}
        for n, q in Q.items():
            seg = q[i:i + w]
            seg = seg[np.isfinite(seg).all(axis=1)]
            if len(seg) < w * 0.6:
                worst = np.inf
                break
            m = qmean(seg)
            dev = np.degrees(np.linalg.norm(rotvec(qmul(seg, qconj(m))), axis=1)).max()
            worst = max(worst, dev)
            means[n] = m
        if best is None or worst < best[0]:
            best = (worst, i, means)
    if best is None or not np.isfinite(best[0]):
        raise RuntimeError("no stretch of 3 s with every IMU running in this recording")
    worst, i, means = best
    if worst > STILL_MAX_DEG:
        raise RuntimeError(f"the participant never stood still for 3 s (least movement {worst:.1f} deg): record the Static trial again")
    return {"q0": {n: [round(float(v), 7) for v in m] for n, m in means.items()},
            "moved_deg": round(float(worst), 2), "window_s": [round(float(t[i] - t[0]), 2), round(float(t[min(len(t) - 1, i + w)] - t[0]), 2)]}


def bend_from_recording(folder, q0, align):
    names = list(q0)
    t, Q = load(folder, names, align)
    ax, peak = np.zeros(3), 0.0
    for n in names:
        q = Q[n][np.isfinite(Q[n]).all(axis=1)]
        if not len(q):
            continue
        r = rotvec(qmul(q, qconj(np.array(q0[n], float))))
        deg = np.degrees(np.linalg.norm(r, axis=1))
        peak = max(peak, float(deg.max()))
        ax += r[deg >= 10].sum(axis=0)               # samples under 10 deg: noise and standing phases
    h = float(np.hypot(ax[0], ax[1]))
    if peak < 15 or h < 1e-6:
        raise RuntimeError(f"only {peak:.0f} deg of bending in this recording: it needs a forward bend of 40 deg or more")
    X = np.array([ax[0] / h, ax[1] / h, 0.0])
    Z = np.array([0.0, 0.0, 1.0])
    B = q_from_axes(X, np.cross(Z, X), Z)
    return {"B": [round(float(v), 7) for v in B], "peak_deg": round(peak, 1),
            "twist_deg": round(float(np.degrees(np.arctan2(abs(ax[2]), h))), 1)}
