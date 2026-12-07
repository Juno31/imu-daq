"""Magnetometer comparison of one recording: rotation vector (BNO085 fusion WITH the magnetometer) against the game
rotation vector (without), which were recorded side by side (Settings, IMU recording, Magnetometer comparison;
firmware 2.5 "#V"). Writes mag_compare.json into the trial folder; the Review page shows it.

    python mag_compare.py <trial folder>

WHAT IS COMPARED
Both quaternions turn sensor axes into a world frame whose Z is up (both use the accelerometer for tilt), so they can
only differ by a turn about the vertical:   q_rv = Rz(delta) * q_game
  - game rotation vector: its world heading is wherever the IMU started, and it drifts slowly (gyroscope);
  - rotation vector: its heading is magnetic north as the magnetometer sees it AT THAT SENSOR.
delta_i(t) of IMU i is therefore constant as long as neither is wrong. What matters for the spine angles is the heading
of one sensor RELATIVE to its neighbour: the two methods disagree about it by
    dd_ij(t) = delta_i(t) - delta_j(t)      (minus its value at the start of the trial)
A field that is bent differently at two sensors (steel in the floor, a chair, the treadmill, the electronics on the
back) shows as dd changing with place and posture; gyroscope drift shows as dd creeping slowly whatever the posture.

Per IMU   delta change (range, RMS, end - start), tilt mismatch between the two quaternions (should be ~0), field
          strength |B| (a bent field usually also changes its strength), the BNO085's own accuracy statuses.
Per pair  (neighbours in board order)
          dd change: range / RMS / end - start;
          return: the angle between the sensor-to-sensor orientation in the first and in the last second, for each
          method. With the same posture at the start and the end (still stand) the true value is 0, so this is each
          method's own error, without needing the other as a reference ("still": the window really was still);
          rel_max: the largest change of the sensor-to-sensor orientation during the trial, for each method. With the
          sensors fixed to each other (in the jig, carried around the lab) the true value is 0.

Timing: a rotation vector sample is paired with the game rotation vector of the frame it arrived in, so the two can
be up to one frame (10 ms) apart; during fast movement that adds noise of (angular velocity x 10 ms).
Nominal figures of the BNO080 / BNO085 data sheet (Hillcrest / CEVA, 1000-3927, Figure 6-12), for scale: rotation
vector 2.0 deg static / 3.5 deg dynamic rotation error; game rotation vector heading drift 0.5 deg/min.
"""
import csv
import json
import math
import os
import sys

JSON_NAME = "mag_compare.json"
MAG_COLS = ("mw", "mx", "my", "mz", "rv_err", "bx", "by", "bz", "rv_acc", "mag_acc", "rv_new", "mag_new")
WINDOW_S = 1.0                    # start / end window
STILL_DEG = 1.0                   # a window is "still" when no sample is further than this from its mean orientation
REFERENCE = {"source": "BNO080/BNO085 data sheet 1000-3927, Figure 6-12 (nominal)", "rv_static_deg": 2.0,
             "rv_dynamic_deg": 3.5, "game_heading_drift_deg_per_min": 0.5}


# ---------------- quaternions [w, x, y, z] ----------------
def qmul(a, b):
    return [a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
            a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
            a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
            a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]]


def qconj(q):
    return [q[0], -q[1], -q[2], -q[3]]


def qangle_deg(a, b):
    """Angle of the rotation that takes orientation a to b."""
    d = qmul(qconj(a), b)                                # (not acos of the dot product: that loses small angles)
    return math.degrees(2 * math.atan2(math.sqrt(d[1] * d[1] + d[2] * d[2] + d[3] * d[3]), abs(d[0])))


def qmean(qs):
    """Mean of nearby orientations (normalised sum, signs aligned to the first)."""
    s = [0.0, 0.0, 0.0, 0.0]
    for q in qs:
        sg = 1.0 if sum(x * y for x, y in zip(q, qs[0])) >= 0 else -1.0
        s = [a + sg * b for a, b in zip(s, q)]
    n = math.sqrt(sum(v * v for v in s)) or 1.0
    return [v / n for v in s]


def heading_diff(q_rv, q_game):
    """(delta, tilt) in degrees for q_rv = Rz(delta) * (tilt mismatch) * q_game: the turn about the vertical between the
    two world frames (-180..180) and what is left over (0 when both agree on where 'up' is)."""
    d = qmul(q_rv, qconj(q_game))
    delta = math.degrees(2 * math.atan2(d[3], d[0]))
    delta = (delta + 180.0) % 360.0 - 180.0
    tilt = math.degrees(2 * math.atan2(math.hypot(d[1], d[2]), math.hypot(d[0], d[3])))
    return delta, tilt


def unwrap(deg):
    out, off = [], 0.0
    for k, v in enumerate(deg):
        if k and v + off - out[-1] > 180:
            off -= 360
        elif k and v + off - out[-1] < -180:
            off += 360
        out.append(v + off)
    return out


def median(v):
    s = sorted(v)
    n = len(s)
    return (s[n // 2] if n % 2 else 0.5 * (s[n // 2 - 1] + s[n // 2])) if n else None


def interp(ts, vs, t):
    """Linear interpolation of the series (ts ascending, vs) at t; None outside it."""
    if not ts or t < ts[0] or t > ts[-1]:
        return None
    lo, hi = 0, len(ts) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if ts[mid] <= t:
            lo = mid
        else:
            hi = mid
    if hi == lo or ts[hi] == ts[lo]:
        return vs[lo]
    f = (t - ts[lo]) / (ts[hi] - ts[lo])
    a, b = vs[lo], vs[hi]
    if isinstance(a, list):                               # quaternion: normalised linear interpolation
        sg = 1.0 if sum(x * y for x, y in zip(a, b)) >= 0 else -1.0
        q = [(1 - f) * x + f * sg * y for x, y in zip(a, b)]
        n = math.sqrt(sum(v * v for v in q)) or 1.0
        return [v / n for v in q]
    return a + f * (b - a)


# ---------------- reading a trial ----------------
def _float(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def load(folder):
    """-> names, per IMU a list of samples {t, q (game), qm (rotation vector), rv_err, b, rv_acc, mag_acc}, one per new
    rotation vector, and the source of the magnetometer rows. The rotation vectors come from mag.csv (what arrived
    over the link) and, for frames missing there, from the Teensy's SD copy when it was fetched."""
    path = os.path.join(folder, "imu_filled.csv")
    if not os.path.isfile(path):
        path = os.path.join(folder, "imu.csv")
    if not os.path.isfile(path):
        raise FileNotFoundError("no imu.csv in this recording")
    game = {}
    with open(path, newline="") as f:
        rd = csv.reader(f)
        head = next(rd)
        col = {h: i for i, h in enumerate(head)}
        names = [h[:-3] for h in head if h.endswith("_ok")]
        for r in rd:
            if r:
                game[int(r[col["frame"]])] = r
    gcol = {n: [col[f"{n}_{c}"] for c in "wxyz"] for n in names}
    okcol = {n: col[n + "_ok"] for n in names}
    t_col = col["t_us"]
    if not game:
        raise ValueError("the recording has no frames")
    t0 = float(game[min(game)][t_col])
    mag, src = {}, []                                     # frame -> {name: [12 values]}

    def take(path_, frame_col, tag):
        if not os.path.isfile(path_):
            return
        with open(path_, newline="") as f:
            rd = csv.reader(f)
            h = next(rd, None)
            if not h:
                return
            c = {x: i for i, x in enumerate(h)}
            have = [n for n in names if f"{n}_mw" in c]
            if not have or frame_col not in c:
                return
            used = False
            for r in rd:
                if len(r) < len(h):
                    continue
                try:
                    fr = int(r[c[frame_col]])
                except ValueError:
                    continue
                row = mag.setdefault(fr, {})
                for n in have:
                    if n not in row and r[c[f"{n}_rv_new"]] == "1":
                        row[n] = [r[c[f"{n}_{k}"]] for k in MAG_COLS]
                        used = True
            if used:
                src.append(tag)

    take(os.path.join(folder, "mag.csv"), "frame", "mag.csv")
    summ = _read_json(os.path.join(folder, "summary.json")) or {}
    if summ.get("sd_file"):
        take(os.path.join(folder, f"sd_{summ['sd_file']}"), "frame", f"sd_{summ['sd_file']}")
    out = {n: [] for n in names}
    for fr in sorted(mag):
        g = game.get(fr)
        if g is None:
            continue
        t = (float(g[t_col]) - t0) / 1e6
        for n, v in mag[fr].items():
            if g[okcol[n]] != "1":
                continue
            q = [_float(g[i]) for i in gcol[n]]
            qm = [_float(x) for x in v[:4]]
            if None in q or None in qm or not any(qm) or not any(q):
                continue
            b = [_float(x) for x in v[5:8]]
            out[n].append({"t": t, "q": q, "qm": qm, "rv_err": _float(v[4]), "b": None if None in b else b,
                           "rv_acc": int(_float(v[8]) or 0), "mag_acc": int(_float(v[9]) or 0),
                           "b_new": v[11] == "1"})
    dur = (float(game[max(game)][t_col]) - t0) / 1e6
    return names, out, src, dur


def _read_json(path):
    try:
        with open(path, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


# ---------------- the comparison ----------------
def _window(samples, t0, t1):
    return [s for s in samples if t0 <= s["t"] <= t1]


def _still(qs):
    if len(qs) < 2:
        return False
    m = qmean(qs)
    return max(qangle_deg(m, q) for q in qs) <= STILL_DEG


def _stats(v, ref):
    d = [x - ref for x in v]
    return {"range_deg": round(max(d) - min(d), 2), "rms_deg": round(math.sqrt(sum(x * x for x in d) / len(d)), 2),
            "max_abs_deg": round(max(abs(x) for x in d), 2)}


def _thin(ts, vs, n=600):
    step = max(1, len(ts) // n)
    return [round(t, 2) for t in ts[::step]], [round(v, 2) for v in vs[::step]]


def analyse(folder):
    names, data, src, dur = load(folder)
    res = {"version": 1, "source": src, "duration_s": round(dur, 2), "window_s": WINDOW_S, "still_deg": STILL_DEG,
           "reference": REFERENCE, "imus": {}, "pairs": [], "series": {"delta": {}, "dd": {}},
           "notes": ["delta = turn about the vertical from the game rotation vector's world frame to the rotation "
                     "vector's (magnetic) one; its start value is arbitrary, its CHANGE is what counts",
                     "dd = delta of the upper IMU minus delta of the lower one: the disagreement of the two methods "
                     "about the relative heading of that pair",
                     "return / rel_max are per method and need no reference: return assumes the same posture in the "
                     "first and the last second, rel_max assumes sensors fixed to each other (jig)"]}
    series = {}
    for n in names:
        s = data[n]
        if len(s) < 5:
            continue
        ts = [x["t"] for x in s]
        hd = [heading_diff(x["qm"], x["q"]) for x in s]
        delta = unwrap([h[0] for h in hd])
        first = [d for t, d in zip(ts, delta) if t <= ts[0] + WINDOW_S]
        last = [d for t, d in zip(ts, delta) if t >= ts[-1] - WINDOW_S]
        ref = median(first)
        bm = [math.sqrt(sum(v * v for v in x["b"])) for x in s if x["b"]]
        errs = [math.degrees(x["rv_err"]) for x in s if x["rv_err"] is not None]
        st = _stats(delta, ref)
        res["imus"][n] = dict(
            st, samples=len(s), rate_hz=round((len(s) - 1) / (ts[-1] - ts[0]), 1) if ts[-1] > ts[0] else 0.0,
            delta_start_deg=round(ref, 2), end_minus_start_deg=round(median(last) - ref, 2),
            tilt_mismatch_deg={"median": round(median([h[1] for h in hd]), 2), "max": round(max(h[1] for h in hd), 2)},
            field_uT=({"mean": round(sum(bm) / len(bm), 1), "min": round(min(bm), 1), "max": round(max(bm), 1),
                       "sd": round(math.sqrt(sum((v - sum(bm) / len(bm)) ** 2 for v in bm) / len(bm)), 2)} if bm else None),
            rv_accuracy={str(k): sum(1 for x in s if x["rv_acc"] == k) for k in range(4)},
            mag_accuracy={str(k): sum(1 for x in s if x["mag_acc"] == k) for k in range(4)},
            rv_err_deg=({"median": round(median(errs), 2), "max": round(max(errs), 2)} if errs else None))
        series[n] = (ts, delta, ref)
        tt, vv = _thin(ts, [d - ref for d in delta])
        res["series"]["delta"][n] = {"t": tt, "deg": vv}
    have = [n for n in names if n in series]
    for a, b in zip(have, have[1:]):
        ta, da, _ = series[a]
        tb, db, _ = series[b]
        sa, sb = data[a], data[b]
        t, dd, rel_g, rel_m = [], [], [], []
        for k, x in enumerate(sa):                         # IMU a's sample times; IMU b interpolated to them
            v = interp(tb, db, x["t"])
            if v is None:
                continue
            t.append(x["t"])
            dd.append(da[k] - v)
            qb = interp(tb, [y["q"] for y in sb], x["t"])
            qmb = interp(tb, [y["qm"] for y in sb], x["t"])
            rel_g.append(qmul(qconj(qb), x["q"]))
            rel_m.append(qmul(qconj(qmb), x["qm"]))
        if len(t) < 5:
            continue
        i0 = [k for k, x in enumerate(t) if x <= t[0] + WINDOW_S]
        i1 = [k for k, x in enumerate(t) if x >= t[-1] - WINDOW_S]
        ref = median([dd[k] for k in i0])
        g0, g1 = qmean([rel_g[k] for k in i0]), qmean([rel_g[k] for k in i1])
        m0, m1 = qmean([rel_m[k] for k in i0]), qmean([rel_m[k] for k in i1])
        still0 = _still([sa[k]["q"] for k in range(len(sa)) if sa[k]["t"] <= t[0] + WINDOW_S]) and \
            _still([y["q"] for y in sb if y["t"] <= t[0] + WINDOW_S])
        still1 = _still([x["q"] for x in sa if x["t"] >= t[-1] - WINDOW_S]) and \
            _still([y["q"] for y in sb if y["t"] >= t[-1] - WINDOW_S])
        res["pairs"].append(dict(
            _stats(dd, ref), pair=f"{a}-{b}", samples=len(t),
            end_minus_start_deg=round(median([dd[k] for k in i1]) - ref, 2),
            **{"return": {"game_deg": round(qangle_deg(g0, g1), 2), "rv_deg": round(qangle_deg(m0, m1), 2),
                          "still_start": still0, "still_end": still1},
               "rel_max": {"game_deg": round(max(qangle_deg(g0, q) for q in rel_g), 2),
                           "rv_deg": round(max(qangle_deg(m0, q) for q in rel_m), 2)}}))
        tt, vv = _thin(t, [v - ref for v in dd])
        res["series"]["dd"][f"{a}-{b}"] = {"t": tt, "deg": vv}
    if not res["imus"]:
        raise ValueError("this recording has no rotation vector samples (magnetometer comparison was off)")
    return res


def export(folder):
    res = analyse(folder)
    tmp = os.path.join(folder, JSON_NAME + ".tmp")
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(res, f, indent=1)
    os.replace(tmp, os.path.join(folder, JSON_NAME))
    return res


def has_mag(folder):
    return os.path.isfile(os.path.join(folder, "mag.csv"))


if __name__ == "__main__":
    if len(sys.argv) != 2:
        raise SystemExit(__doc__)
    r = export(sys.argv[1])
    print(f"{'IMU':5} {'n':>5} {'delta range':>12} {'end-start':>10} {'|B| uT':>8} {'tilt max':>9}")
    for n, v in r["imus"].items():
        print(f"{n:5} {v['samples']:5d} {v['range_deg']:12.2f} {v['end_minus_start_deg']:10.2f} "
              f"{(v['field_uT'] or {}).get('mean', float('nan')):8.1f} {v['tilt_mismatch_deg']['max']:9.2f}")
    print(f"\n{'pair':9} {'dd range':>9} {'dd rms':>7} {'end-start':>10} {'return game':>12} {'return rv':>10} {'still':>6}")
    for p in r["pairs"]:
        print(f"{p['pair']:9} {p['range_deg']:9.2f} {p['rms_deg']:7.2f} {p['end_minus_start_deg']:10.2f} "
              f"{p['return']['game_deg']:12.2f} {p['return']['rv_deg']:10.2f} "
              f"{'yes' if p['return']['still_start'] and p['return']['still_end'] else 'no':>6}")
