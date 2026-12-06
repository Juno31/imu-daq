"""spine_kinematics.csv / .json written after a recording (spine_export.py). Criteria set before the code:

  E1  same numbers as the Review page's JavaScript (static/spinemath.js + braces.js, run by tests/spine_export_ref.mjs
      with review.js's alignment / map handling) on a trial in the recorder's format with jig offsets, a body frame, an
      IMU that restarted mid-trial (align_after_restart) and frames where an IMU was not running: every joint angle,
      kyphosis, lordosis within 1e-9 deg, every relative quaternion within 1e-12 (up to sign); the file itself within
      its printed precision. Needs Node.js (skipped without it).
  E2  ground truth: known joint rotations and a known standing curvature come back from the file within 0.01 deg (the
      limit of imu.csv's 5-decimal quaternions), whole-body motion changes nothing, not-running frames are empty
  E3  sensor-to-sensor quaternion = the known relative orientation of the two sensors (< 0.01 deg); adjacent pairs
      chain into a non-adjacent one as the sidecar says; identity for parallel sensors
  E4  no calibration -> nothing written; calibration recording -> nothing written; jig alignment only -> rel_* columns
      filled, joint columns empty; calibration without jig alignment -> rel_* empty, curvature columns named *_delta_deg
  E5  the sidecar names every column of the csv; LAYOUTS equals static/braces.js
  E6  imu_filled.csv, once there, is the source (frames filled from the SD copy are in the file)
  E7  server: the export runs for a finished trial folder and never raises (bad folder -> logged, no file)
"""
import csv
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import recorder  # noqa: E402
import review_data  # noqa: E402
import spine_export as se  # noqa: E402

NAMES = ["T1", "T7", "T12", "L3", "L5", "S2"]
ORDER = ["S2", "L5", "L3", "T12", "T7", "T1"]
JOINT_BELOW = {"L5": None, "L3": "ll", "T12": "ul", "T7": "lt", "T1": "ut"}
INCL = {"S2": 20, "L5": 5, "L3": -10, "T12": -25, "T7": 0, "T1": 20}     # kyphosis 45, lordosis 45 in the still hold
rng = np.random.default_rng(11)


def R(axis, deg):
    h = np.radians(deg) / 2
    return np.array([np.cos(h), *(np.sin(h) * np.array({"x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]}[axis]))])


def chain(*qs):
    out = se.ID
    for q in qs:
        out = se.qmul(out, q)
    return out


def rand_q():
    return chain(R("z", rng.uniform(0, 360)), R("y", rng.uniform(-90, 90)), R("x", rng.uniform(0, 360)))


def ang(a, b):
    d = se.qmul(se.qconj(np.asarray(a, float)), np.asarray(b, float))               # atan2: exact near 0 (arccos is not)
    return np.degrees(2 * np.arctan2(np.linalg.norm(d[1:]), abs(d[0])))


class Scene:
    """Aligned sensor quaternion of n: B * G * C_n * incl_n * mount (as tests/spine_angles_check.mjs)."""

    def __init__(self):
        self.B, self.mount = R("z", 37), rand_q()
        self.off = {n: se.ID if n == "T1" else rand_q() for n in NAMES}       # jig offsets: q = off * q_aligned

    def pose(self, G=se.ID, E=None):
        qa, C = {}, se.ID
        for n in ORDER:
            j = JOINT_BELOW.get(n)
            if j and E and j in E:
                C = se.qmul(C, E[j])
            qa[n] = chain(self.B, G, C, R("x", INCL[n]), self.mount)
        return qa

    def raw(self, qa, off=None):
        off = off or self.off
        return {n: se.qmul(off[n], q) for n, q in qa.items()}


def write_trial(folder, rows, t_start=1_000_000.0, down=None, names=NAMES, task="lifting", fmt=".5f"):
    """imu.csv in the recorder's layout. rows: [{imu: q}]; down {imu: set(frame)} = frames with ok 0."""
    os.makedirs(folder, exist_ok=True)
    recorder.write_json(os.path.join(folder, "session.json"), {"task": task, "imus": names})
    head = ["frame", "t_us", "pc_time_s"] + [f"{n}_{c}" for n in names for c in ("ok", "fresh", "w", "x", "y", "z")]
    with open(os.path.join(folder, "imu.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(head)
        for i, q in enumerate(rows):
            row = [i, 5_000_000 + i * 10_000, f"{t_start + i * 0.01 + 0.004:.4f}"]
            for n in names:
                ok = 0 if down and i in down.get(n, ()) else 1
                row += [ok, ok] + [format(v, fmt) for v in (q[n] if ok else (0, 0, 0, 0))]
            w.writerow(row)


def read_out(folder):
    with open(os.path.join(folder, se.CSV_NAME), newline="") as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) if r[k] != "" else np.nan for r in rows]) for k in rows[0]}


def motion(S, n=300):
    """Each joint moves on its own schedule + whole-body lean/turn; returns rows (aligned) and the joint angles put in."""
    rows, truth = [], []
    for i in range(n):
        s = i / n
        E = {"ut": chain(R("x", 20 * np.sin(2 * np.pi * s)), R("y", 4 * s)), "lt": R("x", -15 * s),
             "ul": chain(R("x", 10 * s), R("y", 8 * np.sin(3 * s)), R("z", 5 * s)), "ll": R("z", 12 * np.sin(2 * s))}
        G = chain(R("z", 90 * s), R("x", 40 * np.sin(np.pi * s)))
        rows.append(S.pose(G, E))
        truth.append(E)
    return rows, truth


class Base(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="spine_export_test_")
        self.S = Scene()
        self.cal = {"q0": {n: [float(v) for v in q] for n, q in self.S.pose().items()}, "B": [float(v) for v in self.S.B],
                    "map": {n: n for n in NAMES}, "align": {n: [float(v) for v in q] for n, q in self.S.off.items()},
                    "when": "2026-12-06T00:00:00Z"}

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def trial(self, name="P01_lifting_trial01", restart=True, cal="full", **kw):
        """A moving trial; T12 restarts (new heading offset) at frame 180 when restart is set."""
        S, d = self.S, os.path.join(self.tmp, name)
        rows_a, truth = motion(S)
        off2 = dict(S.off, T12=se.qmul(R("z", 133.0), S.off["T12"]))
        rows = [S.raw(q, off2 if restart and i >= 180 else S.off) for i, q in enumerate(rows_a)]
        write_trial(d, rows, **kw)
        c = dict(self.cal)
        if cal == "noalign":
            c["align"] = None
        if restart:
            c["align_after_restart"] = {"T12": {"pc_s": 1_000_000.0 + 180 * 0.01 + 0.004, "align": [float(v) for v in off2["T12"]]}}
        if cal != "none":
            recorder.write_json(os.path.join(d, "spine_cal.json"), c)
        return d, rows_a, truth


class TestGroundTruth(Base):
    def test_e2_e3_known_motion(self):
        down = {"T7": set(range(40, 50)), "S2": {5}}
        d, rows_a, truth = self.trial(down=down)
        res = se.export(d)
        self.assertTrue(res["ok"] and res["angles"] and res["relative"] and res["absolute"], res)
        o = read_out(d)
        self.assertEqual(len(o["frame"]), 300)
        worst = 0.0
        for i in range(300):
            for key, up, lo in (("ut", "T1", "T7"), ("lt", "T7", "T12"), ("ul", "T12", "L3"), ("ll", "L3", "L5")):
                got = [o[f"{key}_{up}_{lo}_{a}_deg"][i] for a in ("flex", "lat", "axial")]
                if i in down.get(up, ()) or i in down.get(lo, ()):
                    self.assertTrue(np.isnan(got).all(), (i, key))
                    continue
                want = se.euler_xyz(truth[i][key])
                worst = max(worst, float(np.abs(np.array(got) - want).max()))
        self.assertLess(worst, 0.01)
        # curvature: 45 + ut flex + lt flex exactly only for pure flexion; check the still frame and the definition
        self.assertAlmostEqual(o["kyphosis_deg"][0], 45 + se.euler_xyz(se.qmul(truth[0]["lt"], truth[0]["ut"]))[0], delta=0.01)
        self.assertAlmostEqual(o["lordosis_deg"][0], 45.0, delta=0.01)
        # E3 relative quaternion = known relative orientation of the two aligned sensors
        werr = 0.0
        for i in range(300):
            for up, lo in zip(NAMES[:-1], NAMES[1:]):
                got = np.array([o[f"rel_{up}_{lo}_q{c}"][i] for c in "wxyz"])
                if i in down.get(up, ()) or i in down.get(lo, ()):
                    self.assertTrue(np.isnan(got).all())
                    continue
                self.assertGreaterEqual(got[0], 0)
                werr = max(werr, ang(got, se.qmul(se.qconj(rows_a[i][lo]), rows_a[i][up])))
        self.assertLess(werr, 0.01)
        # chaining: rel_T1_T12 = rel_T7_T12 * rel_T1_T7, and kyphosis from it with the sidecar's formula
        i = 120
        r1 = np.array([o[f"rel_T1_T7_q{c}"][i] for c in "wxyz"])
        r2 = np.array([o[f"rel_T7_T12_q{c}"][i] for c in "wxyz"])
        M = se.qmul(se.qconj(np.array(self.cal["q0"]["T12"])), self.S.B)
        k = se.euler_xyz(chain(se.qconj(M), se.qmul(r2, r1), M))[0]
        self.assertAlmostEqual(k, o["kyphosis_deg"][i], delta=0.01)
        print(f"E2 joint angles vs truth: worst {worst:.4f} deg; E3 relative orientation: worst {werr:.4f} deg; chained kyphosis ok")

    def test_e3_parallel_sensors_identity(self):
        d = os.path.join(self.tmp, "jig")
        q = rand_q()
        write_trial(d, [self.S.raw({n: q for n in NAMES})] * 5)
        recorder.write_json(os.path.join(d, "spine_cal.json"), self.cal)
        se.export(d)
        o = read_out(d)
        for up, lo in zip(NAMES[:-1], NAMES[1:]):
            self.assertLess(ang(np.array([o[f"rel_{up}_{lo}_q{c}"][0] for c in "wxyz"]), se.ID), 0.01)

    def test_e4_missing_calibration(self):
        d, _, _ = self.trial("none", restart=False, cal="none")
        self.assertEqual(se.export(d)["ok"], False)
        self.assertFalse(os.path.exists(os.path.join(d, se.CSV_NAME)))
        d, _, _ = self.trial("P01_calstill_trial01", restart=False, task="calstill")
        self.assertEqual(se.export(d).get("skipped"), "calibration recording")
        # jig alignment only (no still hold yet)
        d, rows_a, _ = self.trial("jigonly", restart=False, cal="none")
        recorder.write_json(os.path.join(d, "jig_alignment.json"),
                            {"imus": {n: {"q_world_offset": [float(v) for v in q]} for n, q in self.S.off.items()}})
        r = se.export(d)
        self.assertTrue(r["ok"] and r["relative"] and not r["angles"], r)
        o = read_out(d)
        self.assertLess(ang(np.array([o[f"rel_T1_T7_q{c}"][7] for c in "wxyz"]), se.qmul(se.qconj(rows_a[7]["T7"]), rows_a[7]["T1"])), 0.01)
        self.assertTrue(np.isnan(o["ut_T1_T7_flex_deg"]).all())
        # calibration without jig alignment: Δ curvature columns, rel_* empty
        S = self.S
        d = os.path.join(self.tmp, "noalign")
        rows_a, truth = motion(S)
        write_trial(d, rows_a)                                   # one shared world frame, no offsets
        recorder.write_json(os.path.join(d, "spine_cal.json"), dict(self.cal, align=None))
        r = se.export(d)
        self.assertTrue(r["ok"] and r["angles"] and not r["relative"] and not r["absolute"], r)
        o = read_out(d)
        self.assertIn("kyphosis_delta_deg", o)
        self.assertNotIn("kyphosis_deg", o)
        self.assertTrue(np.isnan(o["rel_T1_T7_qw"]).all())
        self.assertAlmostEqual(o["ul_T12_L3_flex_deg"][200], se.euler_xyz(truth[200]["ul"])[0], delta=0.01)

    def test_e5_sidecar_names_every_column(self):
        d, _, _ = self.trial()
        se.export(d)
        with open(os.path.join(d, se.CSV_NAME)) as f:
            head = f.readline().strip().split(",")
        side = recorder.read_json(os.path.join(d, se.JSON_NAME))
        named = [n for c in side["columns"] for n in c["names"]]
        self.assertEqual(named, head)
        self.assertEqual(side["frames"], 300)
        self.assertEqual(side["calibration"]["align_after_restart"]["T12"]["t"], 1.8)

    def test_e6_filled_source(self):
        d, _, _ = self.trial(restart=False)
        with open(os.path.join(d, "imu.csv"), newline="") as f:
            rows = list(csv.reader(f))
        with open(os.path.join(d, "imu.csv"), "w", newline="") as f:      # link copy lost frames 100..119
            csv.writer(f).writerows(rows[:101] + rows[121:])
        self.assertEqual(se.export(d)["frames"], 280)
        with open(os.path.join(d, "imu_filled.csv"), "w", newline="") as f:
            csv.writer(f).writerows([rows[0] + ["src"]] + [r + ["sd" if 100 <= k < 120 else "link"] for k, r in enumerate(rows[1:])])
        r = se.export(d)
        self.assertEqual((r["frames"], r["source"]), (300, "imu_filled.csv"))
        self.assertTrue(np.isfinite(read_out(d)["ut_T1_T7_flex_deg"][110]))


@unittest.skipIf(shutil.which("node") is None, "Node.js not installed")
class TestSameAsReview(Base):
    def ref(self, d):
        cal = recorder.read_json(os.path.join(d, "spine_cal.json"))
        aa = review_data._align_after(d, cal.get("align_after_restart"))
        r = subprocess.run(["node", os.path.join(HERE, "spine_export_ref.mjs"), d, json.dumps(aa)], capture_output=True, text=True, encoding="utf-8")
        self.assertEqual(r.returncode, 0, r.stderr)
        return json.loads(r.stdout), cal, aa

    def test_e1_same_as_javascript(self):
        for label, kw in (("full calibration, T12 restarted mid-trial", {}), ("no jig alignment", {"restart": False, "cal": "noalign"}),
                          ("T7 excluded", {"restart": False, "names": [n for n in NAMES if n != "T7"]})):
            d, _, _ = self.trial("t_" + label.split()[0], down={"T1": {3, 4}, "L3": set(range(250, 260))}, **kw)
            js, cal, aa = self.ref(d)
            frame, t, names, Q = se.read_frames(se.source_path(d))
            head, cols, info = se.compute(frame, t, names, Q, cal, aa)
            self.assertEqual((js["layout"], js["map"]), (info["layout"], {k: v for k, v in se.seg_map(se.layout_for(names), cal.get("map"), names).items()}))
            nz = lambda v: np.nan if v is None else v                                   # noqa: E731
            da = dq = 0.0
            n_cmp = 0
            for i, fr in enumerate(js["frames"]):
                for j in info["joints"]:
                    w = fr["joints"].get(j["key"])
                    for k, a in enumerate(("flex", "lat", "axial")):
                        g, want = cols[f"{j['key']}_{j['up']}_{j['lo']}_{a}_deg"][i], nz(w[k]) if w else np.nan
                        self.assertEqual(np.isnan(g), np.isnan(want), (label, i, j["key"], a))
                        if not np.isnan(g):
                            da, n_cmp = max(da, abs(g - want)), n_cmp + 1
                for nm in ("kyphosis", "lordosis"):
                    g, want = cols[f"{nm}{info['curve_suffix']}_deg"][i], nz(fr[nm])
                    self.assertEqual(np.isnan(g), np.isnan(want), (label, i, nm))
                    if not np.isnan(g):
                        da, n_cmp = max(da, abs(g - want)), n_cmp + 1
                if info["has_align"]:
                    for up, lo in info["pairs"]:
                        g = np.array([cols[f"rel_{up}_{lo}_q{c}"][i] for c in "wxyz"])
                        want = np.array([nz(v) for v in fr["rel"][f"{up}_{lo}"]])
                        self.assertEqual(np.isnan(g).any(), np.isnan(want).any(), (label, i, up, lo))
                        if not np.isnan(g).any():
                            want = want / np.linalg.norm(want)
                            dq = max(dq, float(min(np.abs(g - want).max(), np.abs(g + want).max())))
            self.assertGreater(n_cmp, 1000)
            self.assertLess(da, 1e-9, label)
            self.assertLess(dq, 1e-12, label)
            # the file on disk = those numbers at its printed precision
            se.export(d)
            o = read_out(d)
            for h in head[2:]:
                both = np.isfinite(cols[h])
                self.assertTrue((np.isfinite(o[h]) == both).all(), h)
                self.assertLess(np.abs(o[h][both] - cols[h][both]).max(initial=0), 5.1e-4 if h.endswith("_deg") else 5.1e-7, h)
            print(f"E1 {label}: {n_cmp} angle values, max |Python - JavaScript| = {da:.2e} deg, quaternions {dq:.2e}")

    def test_e5_layouts_equal_braces_js(self):
        d, _, _ = self.trial()
        js, _, _ = self.ref(d)
        self.assertEqual(js["braces"], se.LAYOUTS)


class TestServer(Base):
    def test_e7_server_hook(self):
        import server
        app = server.App(os.path.join(self.tmp, "data"))
        try:
            d, _, _ = self.trial()
            app._spine_export(d, wait=True)
            self.assertTrue(os.path.isfile(os.path.join(d, se.CSV_NAME)))
            self.assertTrue(os.path.isfile(os.path.join(d, se.JSON_NAME)))
            app._spine_export(os.path.join(self.tmp, "nope"), wait=True)          # no folder: no exception
            bad = os.path.join(self.tmp, "bad")
            os.makedirs(bad)
            with open(os.path.join(bad, "imu.csv"), "w") as f:
                f.write("frame,t_us,pc_time_s\n")
            recorder.write_json(os.path.join(bad, "spine_cal.json"), self.cal)
            app._spine_export(bad, wait=True)                                     # unusable file: logged, no exception
            self.assertFalse(os.path.exists(os.path.join(bad, se.CSV_NAME)))
        finally:
            app.shutdown()


if __name__ == "__main__":
    unittest.main()
