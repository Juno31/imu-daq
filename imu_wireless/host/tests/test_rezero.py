"""Heading re-zero after an IMU restart (spinecal.rezero_headings / rezero_from_recording, server.App.rezero_heading).

Synthetic, yaw-scrambled restarts. Criteria set before the code:
  Z1 restarted IMU (also the jig reference, also two at once), participant facing another way: the corrected offset
     gives back the pre-restart aligned orientation within 0.01 deg, for any later posture.
  Z2 jig offsets with a 2 deg tilt error: still within 0.01 deg.
  Z3 posture differs from the still hold by a 5 deg twist at the restarted sensor: heading off by 5 deg (degree for
     degree, the documented caveat); by a 5 deg forward tilt: heading still right, tilt mismatch ~5 deg and ok=False.
  Z4 0.5 deg noise on every IMU: heading error < 1.5 deg.
  Z5 refused when none of the restarted IMUs is in the stand, or when the calibration has no jig alignment.
  Z6 server: re-zero from a saved recording clears the restart flag only for the re-zeroed IMU, and rewrites the
     spine_cal.json of trials started after the restart (not earlier ones).
"""
import csv
import json
import os
import shutil
import sys
import tempfile
import time
import unittest

import numpy as np

HOST = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HOST)

import recorder  # noqa: E402
import server  # noqa: E402
import spinecal as sc  # noqa: E402

NAMES = ["T1", "T7", "T12", "L3", "L5", "S2"]
rng = np.random.default_rng(3)


def ax(axis, deg):
    h = np.radians(deg) / 2
    v = np.zeros(4); v[0] = np.cos(h); v["xyz".index(axis) + 1] = np.sin(h)
    return v


def rand_q():
    q = rng.normal(size=4)
    return q / np.linalg.norm(q)


def chain(*qs):
    out = np.array([1.0, 0, 0, 0])
    for q in qs:
        out = sc.qmul(out, q)
    return out


def ang(a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    d = sc.qmul(sc.qconj(a / np.linalg.norm(a)), b / np.linalg.norm(b))
    return np.degrees(2 * np.arccos(min(1.0, abs(d[0]))))


class Scene:
    """Truth in one common world: q_true[n] = Rz(body) * posture[n] * mount[n]. IMU n reports
    q_raw = W[n] * q_true with its own world W[n] (a heading; plus a small tilt error in the jig offset if asked)."""

    def __init__(self, jig_tilt_deg=0.0):
        self.mount = {n: rand_q() for n in NAMES}
        self.W = {n: ax("z", rng.uniform(-180, 180)) for n in NAMES}
        self.incl = dict(zip(NAMES, [20, 0, -25, -10, 5, 20]))
        # stored jig offsets: W relative to the reference (T1), with an optional tilt error
        self.off = {n: chain(self.W[n], sc.qconj(self.W["T1"]), ax("x", jig_tilt_deg if n != "T1" else 0)) for n in NAMES}

    def true(self, body_yaw, extra=None):
        extra = extra or {}
        return {n: chain(ax("z", body_yaw), extra.get(n, [1, 0, 0, 0]), ax("x", self.incl[n]), self.mount[n]) for n in NAMES}

    def raw(self, qt, restart=None):
        restart = restart or {}
        return {n: chain(ax("z", restart.get(n, 0.0)), self.off[n], self.W["T1"], qt[n]) for n in NAMES}

    def aligned(self, qr, off=None):
        off = off or self.off
        return {n: sc.qmul(sc.qconj(np.asarray(off[n], float)), qr[n]) for n in NAMES}


class TestRezeroMaths(unittest.TestCase):
    def run_case(self, restart, jig_tilt=0.0, extra=None, noise=0.0):
        S = Scene(jig_tilt)
        q0 = S.aligned(S.raw(S.true(30)))                                  # still hold, facing 30 deg
        stand = S.aligned(S.raw(S.true(105, extra), restart))              # re-zero stand: facing 105 deg, restarted IMUs
        if noise:
            stand = {n: sc.qmul(q, chain(ax("x", rng.normal(0, noise)), ax("y", rng.normal(0, noise)), ax("z", rng.normal(0, noise))))
                     for n, q in stand.items()}
        res = sc.rezero_headings(stand, q0, S.off, list(restart))
        # a later movement: aligned with the new offsets vs the truth without any restart
        later = S.true(-40, {"T1": ax("x", 35), "L3": ax("y", -12), "T12": ax("z", 20)})
        want = S.aligned(S.raw(later))
        got = S.aligned(S.raw(later, restart), res["align"])
        return res, max(ang(want[n], got[n]) for n in NAMES)

    def test_z1_restart_recovered(self):
        for restart in ({"T1": 137.0}, {"T7": -170.0}, {"L3": 3.0}, {"T1": 64.0, "L3": -99.0}):
            res, err = self.run_case(restart)
            self.assertLess(err, 0.01, (restart, err))
            self.assertTrue(res["ok"], res)
            print(f"Z1 restart {restart}: max error {err:.2e} deg, tilt mismatch {res['tilt_mismatch_deg']} deg")

    def test_z2_tilted_jig_offsets(self):
        res, err = self.run_case({"T12": 80.0}, jig_tilt=2.0)
        self.assertLess(err, 0.01)
        print(f"Z2 2 deg jig tilt: max error {err:.2e} deg")

    def test_z3_posture_mismatch(self):
        res, err = self.run_case({"T7": 50.0}, extra={"T7": ax("z", 5)})
        self.assertAlmostEqual(err, 5.0, delta=0.1)
        print(f"Z3 5 deg twist at T7: error {err:.2f} deg (expected 5), tilt mismatch {res['tilt_mismatch_deg']} deg")
        res, err = self.run_case({"T7": 50.0}, extra={"T7": ax("x", 5)})
        self.assertLess(err, 0.5)
        self.assertAlmostEqual(res["tilt_mismatch_deg"], 5.0, delta=0.1)
        self.assertFalse(res["ok"])
        print(f"Z3 5 deg forward tilt at T7: error {err:.2f} deg, tilt mismatch {res['tilt_mismatch_deg']} deg, ok={res['ok']}")

    def test_z4_noise(self):
        errs = [self.run_case({"T1": 120.0}, noise=0.5)[1] for _ in range(20)]
        self.assertLess(max(errs), 1.5)
        print(f"Z4 0.5 deg noise: heading error mean {np.mean(errs):.2f}, max {max(errs):.2f} deg")

    def test_z5_refusals(self):
        S = Scene()
        q0 = S.aligned(S.raw(S.true(0)))
        with self.assertRaises(RuntimeError):
            sc.rezero_headings({n: q0[n] for n in NAMES if n != "T1"}, q0, S.off, ["T1"])
        with self.assertRaises(RuntimeError):
            sc.rezero_from_recording("/nonexistent", {"q0": q0, "align": None}, ["T1"])


class TestRezeroAll(unittest.TestCase):
    """Every IMU restarted: each IMU's heading from its own still hold (mode "all", no jig). Criteria set before the code:
      R1 random new headings on all 6 IMUs, participant facing 75 deg away from the still hold, same posture ->
         every IMU equals the truth up to ONE shared heading (error < 0.01 deg), so every pairwise relative rotation
         (joint angles, kyphosis / lordosis) is exact
      R2 segment joint angles B^-1 (q q0^-1) B with a forward-bend B from before the restart: error < 0.01 deg
      R3 a 5 deg twist between sensors in the stand -> 5 deg relative heading error for the pairs with that sensor
         (the stated limit; reported tilt mismatch stays 0)
      R4 5 deg tilt at one sensor -> tilt mismatch 5 deg reported, ok False
    """

    def setUp(self):
        self.S = Scene()
        self.q0 = self.S.aligned(self.S.raw(self.S.true(30)))
        self.restart = {n: float(rng.uniform(-180, 180)) for n in NAMES}
        self.later = self.S.true(-40, {"T1": ax("x", 35), "L3": ax("y", -12), "T12": ax("z", 20), "L5": ax("x", -20)})

    def solve(self, extra=None):
        stand = self.S.aligned(self.S.raw(self.S.true(105, extra), self.restart))
        res = sc.rezero_headings(stand, self.q0, self.S.off, NAMES)
        want = self.S.aligned(self.S.raw(self.later))
        got = self.S.aligned(self.S.raw(self.later, self.restart), res["align"])
        return res, want, got

    @staticmethod
    def rel_err(want, got, pairs):
        return {(a, b): ang(sc.qmul(sc.qconj(want[a]), want[b]), sc.qmul(sc.qconj(got[a]), got[b])) for a, b in pairs}

    def test_r1_shared_heading(self):
        res, want, got = self.solve()
        self.assertEqual(res["mode"], "all")
        self.assertTrue(res["ok"])
        err = max(ang(sc.qmul(ax("z", -75), want[n]), got[n]) for n in NAMES)
        self.assertLess(err, 0.01)
        rel = self.rel_err(want, got, [(a, b) for i, a in enumerate(NAMES) for b in NAMES[i + 1:]])
        self.assertLess(max(rel.values()), 0.01)
        print(f"R1 all restarted: shared heading -75 deg, per-IMU error {err:.2e} deg, worst pair {max(rel.values()):.2e} deg")

    def test_r2_joint_angles_with_B(self):
        res, want, got = self.solve()
        B = rand_q()
        seg = lambda q, n: sc.qmul(sc.qmul(sc.qconj(B), sc.qmul(q[n], sc.qconj(self.q0[n]))), B)
        pairs = list(zip(NAMES[1:], NAMES[:-1]))
        err = max(ang(sc.qmul(sc.qconj(seg(want, lo)), seg(want, up)), sc.qmul(sc.qconj(seg(got, lo)), seg(got, up))) for lo, up in pairs)
        self.assertLess(err, 0.01)
        print(f"R2 joint angles with the old forward-bend B: worst error {err:.2e} deg")

    def test_r3_twist(self):
        res, want, got = self.solve({"T7": ax("z", 5)})
        rel = self.rel_err(want, got, [("T1", "T7"), ("T7", "T12"), ("T12", "L3")])
        self.assertAlmostEqual(rel[("T1", "T7")], 5.0, delta=0.05)
        self.assertAlmostEqual(rel[("T7", "T12")], 5.0, delta=0.05)
        self.assertLess(rel[("T12", "L3")], 0.01)
        self.assertLess(res["tilt_mismatch_deg"], 0.05)
        print(f"R3 5 deg twist at T7: T1-T7 {rel[('T1', 'T7')]:.2f}, T7-T12 {rel[('T7', 'T12')]:.2f}, T12-L3 {rel[('T12', 'L3')]:.2e} deg; tilt reported {res['tilt_mismatch_deg']}")

    def test_r4_tilt(self):
        res, _, _ = self.solve({"L3": ax("x", 5)})
        self.assertAlmostEqual(res["tilt_mismatch_deg"], 5.0, delta=0.05)
        self.assertFalse(res["ok"])
        print(f"R4 5 deg tilt at L3: reported {res['tilt_mismatch_deg']} deg, ok {res['ok']}")


def write_trial(folder, rows_q, t_start):
    os.makedirs(folder, exist_ok=True)
    head = ["frame", "t_us", "pc_time_s"] + [f"{n}_{c}" for n in NAMES for c in ("ok", "fresh", "w", "x", "y", "z")]
    with open(os.path.join(folder, "imu.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(head)
        for i, q in enumerate(rows_q):
            w.writerow([i, i * 10000, f"{t_start + i * 0.01:.4f}"] + [v for n in NAMES for v in [1, 1, *[f"{x:.7f}" for x in q[n]]]])


class TestRezeroServer(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self.app = server.App(os.path.join(self.tmp, "data"))

    def tearDown(self):
        self.app.shutdown()
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_z6_server_flow(self):
        app, S = self.app, Scene()
        app.select_cal({"date": "261204", "subject": "P01"})
        q0 = S.aligned(S.raw(S.true(30)))
        t_cal = time.time() - 600
        cal = {"q0": {n: list(q0[n]) for n in NAMES}, "B": [1, 0, 0, 0], "map": {n: n for n in NAMES},
               "align": {n: list(S.off[n]) for n in NAMES}, "when": sc.iso_utc(t_cal), "align_when": sc.iso_utc(t_cal - 10)}
        app.set_spine_cal(cal)
        d = recorder.subject_dir(app.data_dir, "261204", "P01")
        before = os.path.join(d, "P01_lifting_trial01")              # recorded before the restart: must stay as it is
        write_trial(before, [S.raw(S.true(10))] * 50, t_cal + 60)
        recorder.write_json(os.path.join(before, "spine_cal.json"), cal)
        t_restart = time.time() - 300
        app.imu_started.update({"T1": t_restart, "L5": t_restart})  # two IMUs restarted
        self.assertEqual(sorted(app.cal_stale()), ["L5", "T1"])
        restart = {"T1": 137.0, "L5": -45.0}
        after = os.path.join(d, "P01_lifting_trial02")               # recorded after the restart, before the re-zero
        write_trial(after, [S.raw(S.true(10), restart)] * 50, t_restart + 60)
        recorder.write_json(os.path.join(after, "spine_cal.json"), cal)
        stand = os.path.join(d, "P01_calrezero_trial01")
        write_trial(stand, [S.raw(S.true(80), restart)] * 500, t_restart + 120)
        out = app.cal_from_recording("rezero", os.path.relpath(stand, app.data_dir))
        res = out["result"]
        self.assertEqual(app.cal_stale(), [])
        self.assertTrue(res["ok"], res)
        fixed = res["trials_fixed"]
        self.assertIn("261204/P01/P01_lifting_trial02", fixed)
        self.assertNotIn("261204/P01/P01_lifting_trial01", fixed)
        self.assertEqual(recorder.read_json(os.path.join(before, "spine_cal.json"))["align"], cal["align"])
        tr = recorder.read_json(os.path.join(after, "spine_cal.json"))
        qa = {n: sc.qmul(sc.qconj(np.asarray(tr["align"][n], float)), S.raw(S.true(10), restart)[n]) for n in NAMES}
        want = S.aligned(S.raw(S.true(10)))
        err = max(ang(want[n], qa[n]) for n in NAMES)
        self.assertLess(err, 0.01)
        self.assertIn("T1", tr["align_before_rezero"])
        # another restart of L5 only: only L5 is flagged
        app.imu_started["L5"] = time.time() + 10
        self.assertEqual(app.cal_stale(), ["L5"])
        print(f"Z6 server: stale cleared, trials fixed {fixed}, corrected trial error {err:.2e} deg; later L5 restart -> stale {app.cal_stale()}")


if __name__ == "__main__":
    unittest.main()


class TestAutoRezero(unittest.TestCase):
    """Automatic re-zero from the live stream (server.App._auto_rezero_step). Criteria set before the code:
      A1 restarted IMU, participant still in the still-hold posture (facing another way) -> applied in one check,
         error < 0.01 deg, restart flag cleared
      A2 participant moving (a 6 deg sway) -> not applied ("moving")
      A3 still, but 5 deg forward tilt at the restarted sensor -> not applied ("posture differs")
      A4 recording running -> paused; setting off -> off; every IMU restarted -> done, mode all (R5)
      A5 inside the 2 s after the restart -> not applied
    """

    def setUp(self):
        server.App.AUTO_REZERO_THREAD = False
        self.tmp = tempfile.mkdtemp()
        self.app = server.App(os.path.join(self.tmp, "data"))
        self.app.link.connected = True
        self.S = Scene()
        app, S = self.app, self.S
        app.names = list(NAMES)
        app.select_cal({"date": "261204", "subject": "P02"})
        q0 = S.aligned(S.raw(S.true(30)))
        t_cal = time.time() - 600
        app.set_spine_cal({"q0": {n: list(q0[n]) for n in NAMES}, "B": [1, 0, 0, 0], "map": {n: n for n in NAMES},
                           "align": {n: list(S.off[n]) for n in NAMES}, "when": sc.iso_utc(t_cal), "align_when": sc.iso_utc(t_cal)})

    def tearDown(self):
        server.App.AUTO_REZERO_THREAD = True
        self.app.link.connected = False
        self.app.shutdown()
        shutil.rmtree(self.tmp, ignore_errors=True)

    def feed(self, poses, restart, t_restart_ago=60.0, secs=4.0, hz=100):
        """Live frames for the last `secs` seconds: poses(i) -> {imu: true orientation}."""
        app = self.app
        app.frames.clear(); app.board_hist.clear()
        now, n = time.time(), int(secs * hz)
        for i in range(n):
            pc = now - secs + i / hz
            t = int(1e9 + i * 1e6 / hz)
            qr = self.S.raw(poses(i), restart)
            row = [t, "F", i]
            for nm in NAMES:
                row += [1, 1] + [float(v) for v in qr[nm]]
            app.frames.append((i, row))
            app.board_hist.append((pc, i, t))
        for nm in restart:
            app.imu_started[nm] = now - t_restart_ago

    def test_a1_applied(self):
        restart = {"T12": 120.0}
        self.feed(lambda i: self.S.true(95), restart)
        st = self.app._auto_rezero_step()
        self.assertEqual(st["state"], "done", st)
        self.assertEqual(self.app.cal_stale(), [])
        al = self.app.spine_cal["align"]
        later = self.S.true(-20, {"T12": ax("x", 30)})
        got = {n: sc.qmul(sc.qconj(np.asarray(al[n], float)), q) for n, q in self.S.raw(later, restart).items()}
        want = self.S.aligned(self.S.raw(later))
        err = max(ang(want[n], got[n]) for n in NAMES)
        self.assertLess(err, 0.01)
        print(f"A1 auto re-zero applied: error {err:.2e} deg, heading {st['last']['imus']['T12']['heading_deg']} deg")

    def test_a2_moving(self):
        self.feed(lambda i: self.S.true(95 + 6 * np.sin(i / 40)), {"T12": 120.0})
        st = self.app._auto_rezero_step()
        self.assertEqual(st["state"], "waiting"); self.assertIn("moving", st["msg"])
        self.assertEqual(self.app.cal_stale(), ["T12"])
        print("A2", st["msg"])

    def test_a3_posture(self):
        self.feed(lambda i: self.S.true(95, {"T12": ax("x", 5)}), {"T12": 120.0})
        st = self.app._auto_rezero_step()
        self.assertEqual(st["state"], "waiting"); self.assertIn("posture differs", st["msg"])
        print("A3", st["msg"])

    def test_a4_gates(self):
        self.feed(lambda i: self.S.true(95), {"T12": 120.0})
        self.app.settings["auto_rezero"] = False
        self.assertEqual(self.app._auto_rezero_step()["state"], "off")
        self.app.settings["auto_rezero"] = True
        self.app.rec = type("R", (), {"closed": False})()
        self.assertEqual(self.app._auto_rezero_step()["state"], "paused")
        self.app.rec = None
        self.feed(lambda i: self.S.true(95), {n: 50.0 + 17 * k for k, n in enumerate(NAMES)})
        st = self.app._auto_rezero_step()
        self.assertEqual(st["state"], "done", st)
        self.assertEqual(st["last"]["mode"], "all")
        self.assertEqual(self.app.cal_stale(), [])
        print("A4 off / paused as expected; R5 every IMU restarted -> re-zeroed automatically (mode all)")

    def test_a5_settle(self):
        self.feed(lambda i: self.S.true(95), {"T12": 120.0}, t_restart_ago=1.0)
        st = self.app._auto_rezero_step()
        self.assertEqual(st["state"], "waiting")
        self.assertEqual(self.app.cal_stale(), ["T12"])
        print("A5", st["msg"])


class TestRezeroNow(TestAutoRezero):
    """'Re-zero heading now' button (App._auto_rezero_step(manual=True), also while a trial records). Criteria set
    before the code:
      M1 trial recording, IMU restarted during it -> applied (error < 0.01 deg); that trial's spine_cal.json keeps the
         old offset and gets align_after_restart {pc_s = restart time, align = new}; a trial started after the restart
         gets the new offset in align; a trial that ended before the restart is untouched
      M2 moving -> error "moving", calibration unchanged
      M3 5 deg posture difference -> applied with ok False (warning), unlike the automatic check
      M4 no IMU restarted -> error; Review maps pc_s onto its IMU time axis within one frame (10 ms)
    """

    def trial(self, name, t0, t1, hz=100):
        d = os.path.join(recorder.subject_dir(self.app.data_dir, "261204", "P02"), "task", name)
        os.makedirs(d, exist_ok=True)
        recorder.write_json(os.path.join(d, "spine_cal.json"), self.app.spine_cal)
        with open(os.path.join(d, "imu.csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["frame", "t_us", "pc_time_s"])
            for i in range(int((t1 - t0) * hz)):
                w.writerow([i, 5_000_000 + i * 10_000, f"{t0 + i / hz + 0.004:.4f}"])
        return d

    def test_m1_recording(self):
        restart = {"T12": 120.0}
        self.feed(lambda i: self.S.true(95), restart, t_restart_ago=30.0)
        now, t_r = time.time(), self.app.imu_started.get("T12", 0)
        old = list(self.app.spine_cal["align"]["T12"])
        before = self.trial("before", now - 300, now - 200)
        during = self.trial("during", now - 60, now - 1)
        after = self.trial("after", now - 20, now - 5)
        self.app.imu_started["T12"] = now - 30
        t_r = self.app.imu_started["T12"]
        self.app.rec = type("R", (), {"closed": False, "dir": during, "t0": now - 60})()
        st = self.app._auto_rezero_step(manual=True)
        self.app.rec = None
        self.assertEqual(st["state"], "done", st)
        self.assertEqual(self.app.cal_stale(), [])
        al = self.app.spine_cal["align"]
        later = self.S.true(-20, {"T12": ax("x", 30)})
        got = {n: sc.qmul(sc.qconj(np.asarray(al[n], float)), q) for n, q in self.S.raw(later, restart).items()}
        want = self.S.aligned(self.S.raw(later))
        err = max(ang(want[n], got[n]) for n in NAMES)
        self.assertLess(err, 0.01)
        rd = lambda d: recorder.read_json(os.path.join(d, "spine_cal.json"))
        self.assertEqual(rd(before)["align"]["T12"], old)
        self.assertNotIn("align_after_restart", rd(before))
        dr = rd(during)
        self.assertEqual(dr["align"]["T12"], old)
        self.assertAlmostEqual(dr["align_after_restart"]["T12"]["pc_s"], t_r, places=3)
        self.assertEqual(dr["align_after_restart"]["T12"]["align"], al["T12"])
        self.assertEqual(rd(after)["align"]["T12"], al["T12"])
        self.assertEqual(sorted(st["last"]["trials_fixed"]), sorted(
            os.path.relpath(d, self.app.data_dir).replace(os.sep, "/") for d in (during, after)))
        import review_data
        aa = review_data._cal(during)["align_after"]["T12"]
        t_want = t_r - (now - 60)                      # first frame at now - 60 (+4 ms arrival delay)
        self.assertLess(abs(aa["t"] - t_want), 0.01)
        print(f"M1 button while recording: error {err:.2e} deg; Review switch at {aa['t']:.3f} s (expected {t_want:.3f} s)")

    def test_m2_moving(self):
        self.feed(lambda i: self.S.true(95 + 6 * np.sin(i / 40)), {"T12": 120.0})
        old = dict(self.app.spine_cal["align"])
        with self.assertRaisesRegex(RuntimeError, "moving"):
            self.app._auto_rezero_step(manual=True)
        self.assertEqual(self.app.spine_cal["align"], old)
        self.assertEqual(self.app.cal_stale(), ["T12"])
        print("M2 moving -> refused")

    def test_m3_posture_warn(self):
        self.feed(lambda i: self.S.true(95, {"T12": ax("x", 5)}), {"T12": 120.0})
        st = self.app._auto_rezero_step(manual=True)
        self.assertEqual(st["state"], "done")
        self.assertFalse(st["last"]["ok"])
        print(f"M3 posture off -> applied with warning, tilt {st['last']['tilt_mismatch_deg']:.1f} deg")

    def test_m4_nothing(self):
        self.feed(lambda i: self.S.true(95), {})
        with self.assertRaisesRegex(RuntimeError, "no IMU restarted"):
            self.app._auto_rezero_step(manual=True)
        print("M4 nothing restarted -> refused")
