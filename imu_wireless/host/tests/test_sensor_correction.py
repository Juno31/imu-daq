"""Six-face jig calibration -> corrected accelerometer / gyroscope, checked against known synthetic errors.

    python host/tests/test_sensor_correction.py        (or: python -m pytest host/tests)

Synthetic IMU with known accelerometer bias b, scale + cross-axis K (symmetric), mounting rotation R and gyroscope
bias b_g. Raw samples follow the model the fit assumes:  a = K^-1 f_s + b,  f_s = R^T f_jig,  w = w_true + b_g.
"""
import csv
import hashlib
import json
import math
import os
import shutil
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)

import jig_calibration as jc        # noqa: E402
import sensor_correction as sc      # noqa: E402

G = jc.local_gravity()
RAD = math.pi / 180


def rot(axis, deg):
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    t = deg * RAD
    return np.eye(3) + math.sin(t) * k + (1 - math.cos(t)) * k @ k


def truth(seed):
    """Known sensor errors for one IMU."""
    rng = np.random.default_rng(seed)
    scale = 1 + rng.uniform(-0.015, 0.015, 3)                     # +-1.5 % scale
    off = rng.uniform(-0.006, 0.006, 3)                           # +-0.6 % cross-axis (symmetric part)
    K = np.diag(scale)
    K[0, 1] = K[1, 0] = off[0]
    K[0, 2] = K[2, 0] = off[1]
    K[1, 2] = K[2, 1] = off[2]
    return {"K": K, "Kinv": np.linalg.inv(K),
            "R": rot(rng.normal(size=3), rng.uniform(0.5, 2.0)),   # 0.5-2 deg mounting error
            "b": rng.uniform(-0.12, 0.12, 3),                      # m/s^2
            "bg": rng.uniform(-0.5, 0.5, 3) * RAD}                 # rad/s (+-0.5 deg/s)


def raw_acc(T, f_s):
    return f_s @ T["Kinv"].T + T["b"]


# --------------------------------------------------------------------------- synthetic recordings
def write_recording(folder, names, acc, gyr, created, task="flexion"):
    """imu.csv in the recorder's layout (quaternions identity) + session.json + summary.json."""
    os.makedirs(folder, exist_ok=True)
    n = len(next(iter(acc.values())))
    head = ["frame", "t_us", "pc_time_s"]
    for p in names:
        head += [f"{p}_ok", f"{p}_fresh", f"{p}_w", f"{p}_x", f"{p}_y", f"{p}_z"]
    head += [f"{p}_age_us" for p in names]
    for p in names:
        head += [f"{p}_ax", f"{p}_ay", f"{p}_az", f"{p}_gx", f"{p}_gy", f"{p}_gz", f"{p}_acc_new", f"{p}_gyr_new"]
    with open(os.path.join(folder, "imu.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(head)
        for i in range(n):
            row = [i, 1000000 + i * 10000, f"{1000 + i * 0.01:.4f}"]
            for p in names:
                row += [1, 1, "1.00000", "0.00000", "0.00000", "0.00000"]
            row += [500] * len(names)
            for p in names:
                a, g = acc[p][i], gyr[p][i]
                row += [f"{a[0]:.4f}", f"{a[1]:.4f}", f"{a[2]:.4f}", f"{g[0]:.5f}", f"{g[1]:.5f}", f"{g[2]:.5f}", 1, 1]
            w.writerow(row)
    with open(os.path.join(folder, "session.json"), "w") as f:
        json.dump({"created": created, "task": task, "imus": names, "extras": True}, f)
    with open(os.path.join(folder, "summary.json"), "w") as f:
        json.dump({"name": os.path.basename(folder), "frames": n}, f)


def six_face_signals(T, rng, hold_s=12.0, move_s=3.0, fs=100.0):
    """Raw accelerometer / gyroscope of a jig resting on its 6 faces, with turns in between."""
    # consecutive faces 90 deg apart, so every turn is a quarter turn
    faces = [np.array(v, float) * G for v in ([0, 0, 1], [1, 0, 0], [0, 1, 0], [-1, 0, 0], [0, 0, -1], [0, -1, 0])]
    f_jig, w_true = [], []
    nh, nm = int(hold_s * fs), int(move_s * fs)
    for k, u in enumerate(faces):
        f_jig += [u] * nh
        w_true += [np.zeros(3)] * nh
        if k + 1 < len(faces):                                     # turning: gravity swings over, gyro reads ~35 deg/s
            v = faces[k + 1]
            for s in np.linspace(0, 1, nm, endpoint=False):
                x = (1 - s) * u + s * v
                f_jig.append(x / np.linalg.norm(x) * G)
                w_true.append(np.array([0.6, 0.0, 0.0]))
    f_jig, w_true = np.array(f_jig), np.array(w_true)
    f_s = f_jig @ T["R"]                                           # R^T f_jig, row-wise
    acc = raw_acc(T, f_s) + rng.normal(0, 0.01, f_s.shape)
    gyr = w_true + T["bg"] + rng.normal(0, 0.0005, w_true.shape)
    return acc, gyr


def motion_trial(rng, n=2000):
    """Arbitrary orientation + movement: true specific force (sensor frame) and true angular rate."""
    d = rng.normal(size=(n, 3))
    f_s = d / np.linalg.norm(d, axis=1, keepdims=True) * G + rng.normal(0, 3.0, (n, 3))   # gravity + body acc
    w = rng.normal(0, 2.0, (n, 3))                                                       # rad/s
    return f_s, w


class Env:
    """data/<date>/<subject>/<rec>/ tree in a temp folder, with a jig recording analysed by jig_calibration."""

    def __init__(self, names=("T1", "L3"), seed=7):
        self.root = tempfile.mkdtemp(prefix="sc_test_")
        self.data = os.path.join(self.root, "data")
        self.names = list(names)
        self.T = {p: truth(seed + k) for k, p in enumerate(self.names)}
        rng = np.random.default_rng(seed + 100)
        acc, gyr = {}, {}
        for p in self.names:
            acc[p], gyr[p] = six_face_signals(self.T[p], rng)
        self.jig_dir = os.path.join(self.data, "261201", "S998", "S998_jigcal_trial01")
        write_recording(self.jig_dir, self.names, acc, gyr, "2026-12-01 10:00:00", task="jigcal")
        self.cal = jc.analyze(self.jig_dir, G)
        jc.write(self.cal, self.jig_dir)

    def trial(self, name="S001_flexion_trial01", created="2026-12-01 11:00:00", seed=3, names=None):
        rng = np.random.default_rng(seed)
        names = names or self.names
        f_s, w, acc, gyr = {}, {}, {}, {}
        for p in names:
            f_s[p], w[p] = motion_trial(rng)
            T = self.T.get(p) or truth(999)
            acc[p] = raw_acc(T, f_s[p])
            gyr[p] = w[p] + T["bg"]
        folder = os.path.join(self.data, "261201", "S001", name)
        write_recording(folder, names, acc, gyr, created)
        return folder, f_s, w

    def close(self):
        shutil.rmtree(self.root, ignore_errors=True)


def read_cols(path, cols):
    with open(path, newline="") as f:
        rd = csv.reader(f)
        head = next(rd)
        rows = [r for r in rd if r]
    ix = [head.index(c) for c in cols]
    return np.array([[float(r[i]) if r[i] != "" else np.nan for i in ix] for r in rows])


def md5(path):
    with open(path, "rb") as f:
        return hashlib.md5(f.read()).hexdigest()


# --------------------------------------------------------------------------- tests
def test_fit_recovers_known_errors_noise_free():
    """fit_accel on exact 6-face means returns the K, R, b that generated them."""
    for seed in range(5):
        T = truth(seed)
        poses = {}
        for name, v in jc.AXIS_VEC.items():
            poses[name] = raw_acc(T, (np.array(v, float) * G) @ T["R"])
        fit = jc.fit_accel(poses, G)
        assert np.allclose(fit["bias_ms2"], T["b"], atol=2e-5), (fit["bias_ms2"], T["b"])
        assert np.allclose(fit["K"], T["K"], atol=2e-6), (fit["K"], T["K"])
        assert np.allclose(fit["R_sensor_to_jig"], T["R"], atol=2e-6)
        assert np.allclose(fit["C"], T["R"] @ T["K"], atol=2e-6)
        assert fit["residual_rms_ms2"] < 1e-4


def test_apply_calibration_inverts_the_model():
    """K (a - b) gives the true sensor-frame force; C (a - b) the jig-frame force; gyro bias removed / rotated."""
    T = truth(11)
    rng = np.random.default_rng(0)
    f_s, w = motion_trial(rng, 500)
    cal = {"accel": {"bias_ms2": T["b"].tolist(), "K": T["K"].tolist(), "C": (T["R"] @ T["K"]).tolist(),
                     "R_sensor_to_jig": T["R"].tolist()},
           "gyro": {"bias_dps": (T["bg"] / RAD).tolist()}}
    a_raw, g_raw = raw_acc(T, f_s), w + T["bg"]
    ac, gc = sc.correct_arrays(a_raw, g_raw, cal, "sensor")
    assert np.abs(ac - f_s).max() < 1e-9 and np.abs(gc - w).max() < 1e-12
    ac, gc = sc.correct_arrays(a_raw, g_raw, cal, "jig")
    assert np.abs(ac - f_s @ T["R"].T).max() < 1e-9 and np.abs(gc - w @ T["R"].T).max() < 1e-12
    nan = np.full((2, 3), np.nan)                                  # missing samples stay missing
    ac, gc = sc.correct_arrays(nan, nan, cal)
    assert np.isnan(ac).all() and np.isnan(gc).all()


def test_end_to_end_recording():
    """Synthetic jig recording -> jig_calibration.analyze -> correct a later trial: known values recovered,
    raw file and raw columns untouched, metadata names the calibration."""
    env = Env()
    try:
        assert env.cal["ok"], env.cal["problems"]
        for p in env.names:                                        # the analysis itself found the truth
            T, r = env.T[p], env.cal["imus"][p]
            assert np.allclose(r["accel"]["bias_ms2"], T["b"], atol=3e-3), (p, r["accel"]["bias_ms2"], T["b"])
            assert np.allclose(r["accel"]["K"], T["K"], atol=5e-4)
            assert np.allclose(r["accel"]["R_sensor_to_jig"], T["R"], atol=5e-4)
            assert np.allclose(np.array(r["gyro"]["bias_dps"]) * RAD, T["bg"], atol=2e-5)

        folder, f_s, w = env.trial()
        raw_before = md5(os.path.join(folder, "imu.csv"))
        info = sc.correct_recording(folder)
        assert md5(os.path.join(folder, "imu.csv")) == raw_before   # raw file unchanged

        out = os.path.join(folder, sc.OUT_CSV)
        with open(os.path.join(folder, "imu.csv"), newline="") as f:
            raw_rows = list(csv.reader(f))
        with open(out, newline="") as f:
            cor_rows = list(csv.reader(f))
        assert len(raw_rows) == len(cor_rows)
        k = len(raw_rows[0])
        assert all(c[:k] == r for c, r in zip(cor_rows, raw_rows))  # every raw column copied verbatim
        for p in env.names:
            ac = read_cols(out, [f"{p}_{c}_c" for c in ("ax", "ay", "az")])
            gc = read_cols(out, [f"{p}_{c}_c" for c in ("gx", "gy", "gz")])
            ar = read_cols(out, [f"{p}_{c}" for c in ("ax", "ay", "az")])
            err_c = np.abs(ac - f_s[p]).max()
            err_r = np.abs(ar - f_s[p]).max()
            assert err_c < 0.01, (p, err_c)                         # m/s^2, up to ~|f| = 20 m/s^2
            assert err_c < err_r / 10, (p, err_c, err_r)            # an order of magnitude better than raw
            assert np.abs(gc - w[p]).max() < 6e-5, p                # rad/s (CSV keeps 5 decimals)

        c = info["calibration"]
        assert c["path"] == "261201/S998/S998_jigcal_trial01/jig_calibration.json"
        assert c["sha256"] == sc.sha256(os.path.join(env.jig_dir, "jig_calibration.json"))
        assert c["recorded"] == "2026-12-01 10:00:00" and c["hours_from_recording"] == -1.0 and not c["after_recording"]
        assert info["source_sha256"] == sc.sha256(os.path.join(folder, "imu.csv"))
        assert sorted(info["imus"]) == sorted(env.names) and not info["imus_not_corrected"]
        assert not info["accel_not_corrected"] and all(info["imus"][p]["accel_corrected"] for p in env.names)
        with open(os.path.join(folder, "summary.json")) as f:
            assert json.load(f)["sensor_correction"]["calibration"] == c["path"]

        # jig frame: the corrected force is R f_s
        sc.correct_recording(folder, frame="jig")
        for p in env.names:
            ac = read_cols(out, [f"{p}_{c}_c" for c in ("ax", "ay", "az")])
            assert np.abs(ac - f_s[p] @ env.T[p]["R"].T).max() < 0.01
    finally:
        env.close()


def test_choice_of_calibration():
    """Newest valid one at or before the recording; invalid ("ok" false) ones skipped; one after only if none before."""
    env = Env()
    try:
        def clone(rec, created, ok=True):
            d = os.path.join(env.data, "261201", "S998", rec)
            shutil.copytree(env.jig_dir, d)
            with open(os.path.join(d, "session.json"), "w") as f:
                json.dump({"created": created, "task": "jigcal"}, f)
            p = os.path.join(d, "jig_calibration.json")
            cal = json.load(open(p))
            cal["ok"] = ok
            json.dump(cal, open(p, "w"))
            return d

        clone("S998_jigcal_trial02", "2026-12-01 10:30:00")            # newest valid before 11:00 -> chosen
        clone("S998_jigcal_trial03", "2026-12-01 10:45:00", ok=False)   # newer but not ok -> skipped
        clone("S998_jigcal_trial04", "2026-12-01 12:00:00")             # after the recording
        folder, _, _ = env.trial()
        assert sc.correct_recording(folder)["calibration"]["path"].endswith("S998_jigcal_trial02/jig_calibration.json")

        early, _, _ = env.trial("S001_flexion_trial02", created="2026-12-01 09:00:00")   # before every calibration
        c = sc.correct_recording(early)["calibration"]
        assert c["path"].endswith("S998_jigcal_trial01/jig_calibration.json") and c["after_recording"]

        given = os.path.join(env.data, "261201", "S998", "S998_jigcal_trial04", "jig_calibration.json")
        assert sc.correct_recording(folder, cal_path=given)["calibration"]["chosen"] == "given (--cal)"
    finally:
        env.close()


def test_imu_missing_from_calibration_left_empty():
    env = Env(names=("T1",))
    try:
        folder, f_s, _ = env.trial(names=["T1", "S2"])
        info = sc.correct_recording(folder)
        assert info["imus_not_corrected"] == {"S2": "not in the calibration"}
        out = os.path.join(folder, sc.OUT_CSV)
        assert np.isnan(read_cols(out, ["S2_ax_c", "S2_gz_c"])).all()
        assert np.abs(read_cols(out, ["T1_ax_c", "T1_ay_c", "T1_az_c"]) - f_s["T1"]).max() < 0.01
    finally:
        env.close()


def test_holdout_gate():
    """A fit that recovers the truth passes the held-out check; one whose faces disagree (bias changing between
    faces, as in the S998 recording) is refused: accelerometer columns empty, gyroscope still corrected."""
    env = Env()
    try:
        for p in env.names:
            chk = sc.holdout_check(env.cal["imus"][p], G)
            assert chk["better"] and chk["corrected_ms2"] < 0.003, chk
        # make the face means inconsistent: shift each opposite-face pair's midpoint along its own axis
        p = os.path.join(env.jig_dir, "jig_calibration.json")
        cal = json.load(open(p))
        shift = {"x": 0.08, "y": 0.01, "z": -0.045}
        for r in cal["imus"].values():
            for face, v in r["poses"].items():
                k = "xyz".index(face[1])
                v["acc_mean_ms2"][k] += shift[face[1]]
        json.dump(cal, open(p, "w"))
        refused = sorted(q for q in env.names if not sc.holdout_check(cal["imus"][q], G)["better"])
        assert "T1" in refused                                     # (deterministic: fixed seeds)
        folder, _, w = env.trial()
        info = sc.correct_recording(folder)
        assert sorted(info["accel_not_corrected"]) == refused
        out = os.path.join(folder, sc.OUT_CSV)
        for q in refused:
            assert np.isnan(read_cols(out, [f"{q}_ax_c", f"{q}_ay_c", f"{q}_az_c"])).all()
        for q in env.names:
            assert np.abs(read_cols(out, [f"{q}_gx_c", f"{q}_gy_c", f"{q}_gz_c"]) - w[q]).max() < 6e-5
        info = sc.correct_recording(folder, force_accel=True)
        assert not info["accel_not_corrected"] and info["imus"]["T1"]["forced"]
        assert np.isfinite(read_cols(out, ["T1_ax_c"])).all()
    finally:
        env.close()


def test_no_valid_calibration_raises():
    env = Env()
    try:
        p = os.path.join(env.jig_dir, "jig_calibration.json")
        cal = json.load(open(p))
        cal["ok"] = False
        json.dump(cal, open(p, "w"))
        folder, _, _ = env.trial()
        try:
            sc.correct_recording(folder)
        except FileNotFoundError:
            pass
        else:
            raise AssertionError("expected FileNotFoundError")
        assert not os.path.exists(os.path.join(folder, sc.OUT_CSV))
    finally:
        env.close()


def main():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_") and callable(v)]
    for t in tests:
        t()
        print(f"ok  {t.__name__}")
    print(f"{len(tests)} tests passed")


if __name__ == "__main__":
    main()
