"""Heading re-zero after an IMU restart (spinecal.rezero_headings / rezero_from_recording, server.App.rezero_heading).

Synthetic, yaw-scrambled restarts. Criteria set before the code:
  Z1 restarted IMU (also the jig reference, also two at once), participant facing another way: the corrected offset
     gives back the pre-restart aligned orientation within 0.01 deg, for any later posture.
  Z2 jig offsets with a 2 deg tilt error: still within 0.01 deg.
  Z3 posture differs from the still hold by a 5 deg twist at the restarted sensor: heading off by 5 deg (degree for
     degree, the documented caveat); by a 20 deg forward tilt (gate 15 deg since 2026-12-07, was 3): heading still
     right, tilt mismatch ~20 deg and ok=False.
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
        res, err = self.run_case({"T7": 50.0}, extra={"T7": ax("x", 20)})
        self.assertLess(err, 0.5)
        self.assertAlmostEqual(res["tilt_mismatch_deg"], 20.0, delta=0.1)
        self.assertFalse(res["ok"])
        print(f"Z3 20 deg forward tilt at T7: error {err:.2f} deg, tilt mismatch {res['tilt_mismatch_deg']} deg, ok={res['ok']}")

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
        res, _, _ = self.solve({"L3": ax("x", 20)})
        self.assertAlmostEqual(res["tilt_mismatch_deg"], 20.0, delta=0.05)
        self.assertFalse(res["ok"])
        print(f"R4 20 deg tilt at L3: reported {res['tilt_mismatch_deg']} deg, ok {res['ok']}")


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
      A3 still, but 20 deg forward tilt at the restarted sensor -> not applied (why "posture", names the IMU)
      A4 recording running -> paused; setting off -> off; every IMU restarted -> done, mode all (R5)
      A5 inside the 2 s after the restart -> not applied
    """

    def setUp(self):
        server.App.AUTO_REZERO_THREAD = False
        self.tmp = tempfile.mkdtemp()
        self.app = server.App(os.path.join(self.tmp, "data"))
        self.app.link.connected = True
        self.app.settings["rezero_auto_start"] = True          # these classes test the check itself; H9 tests the Start press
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
        self.feed(lambda i: self.S.true(95, {"T12": ax("x", 20)}), {"T12": 120.0})
        st = self.app._auto_rezero_step()
        self.assertEqual(st["state"], "waiting"); self.assertEqual(st["why"], "posture"); self.assertIn("T12 is tilted 20", st["msg"])
        print("A3", st["msg"])

    def test_a4_gates(self):
        self.feed(lambda i: self.S.true(95), {"T12": 120.0})
        self.app.settings["rezero_auto_start"] = False
        self.assertEqual(self.app._auto_rezero_step()["state"], "ready")
        self.app.settings["rezero_auto_start"] = True
        self.app.rec = type("R", (), {"closed": False})()
        self.assertEqual(self.app._auto_rezero_step()["state"], "ready")     # a trial records: waits for Start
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
      M3 20 deg posture difference -> applied with ok False (warning), unlike the automatic check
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
        self.feed(lambda i: self.S.true(95, {"T12": ax("x", 20)}), {"T12": 120.0})
        st = self.app._auto_rezero_step(manual=True)
        self.assertEqual(st["state"], "done")
        self.assertFalse(st["last"]["ok"])
        print(f"M3 posture off -> applied with warning, tilt {st['last']['tilt_mismatch_deg']:.1f} deg")

    def test_m4_nothing(self):
        self.feed(lambda i: self.S.true(95), {})
        with self.assertRaisesRegex(RuntimeError, "no IMU restarted"):
            self.app._auto_rezero_step(manual=True)
        print("M4 nothing restarted -> refused")


class TestHeadingCheck(TestAutoRezero):
    """One path after an IMU restart (2026-12-07): stand still, the heading is restored by itself. Criteria set
    before the code:
      H1 gate: a stand tilted 10 deg about two axes (flexion, then side bend) at the restarted IMU and 9.6 deg at a
         reference IMU (S015's real stand) -> applied automatically, heading error < 0.5 deg. Maths: tilt alone costs
         0 deg about one axis; about two axes < 0.5 deg at 10 deg, < 1.1 deg at 15 deg, any heading error.
      H2 a 20 deg tilt (sitting, bending) -> not applied; the state names the IMU and the angle (why "posture")
      H3 progress: still for 1.5 s after moving -> waiting, why "hold", still_s 1.0 .. 2.0 of need_s 3; moving -> 0
      H4 a restarted IMU with a 175 deg heading error and a jig offset tilted 2 deg, same posture: tilt mismatch
         reported < 0.1 deg (it read 4 deg before, from the heading error alone)
      H5 a new still hold while T12 is flagged: T12's heading is re-zeroed from that recording first (error
         < 0.01 deg), an IMU re-zeroed earlier keeps its offset, nothing is left flagged, jig_lost is empty
      H6 an IMU that restarted between the jig alignment and the first still hold (jig_lost, stage "before_still"):
         the still hold takes its heading from the standing posture (yaw set to the other IMUs' yaw). With housings
         that are not twisted the later orientation error is < 0.01 deg; the next still hold keeps it; a later
         restart is re-zeroable.
      H8 every IMU restarted (Teensy reboot) before the still hold: all six card yaws equal within 0.01 deg and the
         relative orientations right within 0.01 deg; a housing twisted 6 deg about the vertical gives 6 deg (the
         stated limit of the method); an IMU whose x axis is 70 deg from horizontal stays jig_lost ("in_cal")
      H7 a tone (kind "rezero") is asked of the GUI when the automatic check restored a heading
    """

    def test_h1_gate(self):
        for t in (3, 5, 10, 15, 20):
            for psi in (5, 60, 120, 179):
                q = sc.qmul(sc.zq(np.radians(psi)), sc.qmul(ax("x", t / np.sqrt(2)), ax("y", t / np.sqrt(2))))
                e = abs(sc.wrap_deg(np.degrees(sc.yaw_tilt(q)[0]) - psi))
                self.assertLess(e, {3: 0.05, 5: 0.12, 10: 0.5, 15: 1.1, 20: 1.9}[t])
                one = abs(sc.wrap_deg(np.degrees(sc.yaw_tilt(sc.qmul(sc.zq(np.radians(psi)), ax("x", t)))[0]) - psi))
                self.assertLess(one, 1e-6)
        restart = {"T12": 120.0}
        pose = {"T12": sc.qmul(ax("x", 7.07), ax("y", 7.07)), "T1": ax("x", 9.6)}
        self.feed(lambda i: self.S.true(95, pose), restart)
        st = self.app._auto_rezero_step()
        self.assertEqual(st["state"], "done", st)
        al = self.app.spine_cal["align"]
        later = self.S.true(-20)
        got = {n: sc.qmul(sc.qconj(np.asarray(al[n], float)), q) for n, q in self.S.raw(later, restart).items()}
        want = self.S.aligned(self.S.raw(later))
        err = max(ang(want[n], got[n]) for n in NAMES)
        self.assertLess(err, 0.5)
        print(f"H1 stand 10 deg off (two axes) at T12, 9.6 deg at T1: applied, heading error {err:.2f} deg, "
              f"tilt reported {st['last']['tilt_mismatch_deg']} deg at {st['last']['tilt_mismatch_imu']}")

    def test_h2_posture_named(self):
        self.feed(lambda i: self.S.true(95, {"S2": ax("x", 21.7)}), {"T12": 120.0})
        st = self.app._auto_rezero_step()
        self.assertEqual((st["state"], st["why"], st["posture_imu"]), ("waiting", "posture", "S2"))
        self.assertAlmostEqual(st["posture_deg"], 21.7, delta=0.1)
        self.assertEqual(self.app.cal_stale(), ["T12"])
        print("H2", st["msg"])

    def test_h3_progress(self):
        hz, n = 100, 400
        self.feed(lambda i: self.S.true(95 + (8 * np.sin(i / 10) if i < n - 150 else 0)), {"T12": 120.0})
        st = self.app._auto_rezero_step()
        self.assertEqual((st["state"], st["why"]), ("waiting", "hold"), st)
        self.assertTrue(1.0 <= st["still_s"] <= 2.0, st)
        self.assertEqual(st["need_s"], 3.0)
        self.assertEqual(self.app.cal_stale(), ["T12"])
        print(f"H3 still for 1.5 s: {st['still_s']} s of {st['need_s']} s ({st['msg']})")
        self.feed(lambda i: self.S.true(95 + 8 * np.sin(i / 10)), {"T12": 120.0})
        st = self.app._auto_rezero_step()
        self.assertEqual((st["why"], st["still_s"]), ("moving", 0.0), st)

    def test_h4_tilt_not_inflated(self):
        S = Scene(jig_tilt_deg=2.0)
        q0 = S.aligned(S.raw(S.true(30)))
        stand = S.aligned(S.raw(S.true(30), {"T12": 175.0}))
        res = sc.rezero_headings(stand, q0, S.off, ["T12"])
        self.assertLess(res["imus"]["T12"]["tilt_mismatch_deg"], 0.1)
        self.assertLess(res["tilt_mismatch_deg"], 0.1)
        self.assertTrue(res["ok"])
        print(f"H4 175 deg heading error, 2 deg jig tilt, same posture: tilt reported {res['imus']['T12']['tilt_mismatch_deg']} deg")

    def _jig(self, t):
        d = recorder.subject_dir(self.app.data_dir, "261204", "P02")
        os.makedirs(d, exist_ok=True)
        recorder.write_json(os.path.join(d, "jig_alignment.json"),
                            {"when": sc.iso_utc(t), "imus": {n: {"q_world_offset": [float(v) for v in self.S.off[n]]} for n in NAMES}})
        return d

    def _still(self, d, name, poses, restart, t0):
        f = os.path.join(d, name)
        write_trial(f, [self.S.raw(poses, restart)] * 500, t0)
        recorder.write_json(os.path.join(f, "summary.json"), {})
        recorder.write_json(os.path.join(f, "session.json"), {})
        os.utime(os.path.join(f, "summary.json"), (t0 + 5, t0 + 5))    # the still hold's time = end of that recording
        return os.path.relpath(f, self.app.data_dir).replace(os.sep, "/")

    def test_h5_still_hold_redo(self):
        app, S = self.app, self.S
        now = time.time()
        d = self._jig(now - 900)
        app.imu_started.update({n: now - 2000 for n in NAMES})
        out = app.cal_from_recording("still", self._still(d, "P02_calstill_trial01", S.true(30), {}, now - 700))
        self.assertEqual((out["result"]["jig_lost"], app.cal_stale(), app.cal_jig_lost()["imus"]), ([], [], []))
        # L5 restarts and is re-zeroed from the live stream; then T12 restarts; then the still hold is redone
        restart = {"L5": -70.0}
        self.feed(lambda i: S.true(50), restart, t_restart_ago=300.0)
        self.assertEqual(app._auto_rezero_step()["state"], "done")
        l5 = list(app.spine_cal["align"]["L5"])
        restart["T12"] = 120.0
        app.imu_started["T12"] = now - 100
        self.assertEqual(app.cal_stale(), ["T12"])
        out = app.cal_from_recording("still", self._still(d, "P02_calstill_trial02", S.true(-10), restart, now - 20))
        r = out["result"]
        self.assertEqual((sorted(r["rezeroed"]), r["heading_kept"], r["jig_lost"]), (["T12"], ["L5"], []))
        self.assertEqual((app.cal_stale(), app.cal_jig_lost()["imus"]), ([], []))
        al = app.spine_cal["align"]
        self.assertEqual(al["L5"], l5)
        later = S.true(-20, {"T12": ax("x", 30)})
        got = {n: sc.qmul(sc.qconj(np.asarray(al[n], float)), q) for n, q in S.raw(later, restart).items()}
        want = S.aligned(S.raw(later))
        err = max(ang(want[n], got[n]) for n in NAMES)
        self.assertLess(err, 0.01)
        # the new still hold is the neutral posture in the SAME heading frame as before the restarts
        q0_want = S.aligned(S.raw(S.true(-10)))
        e0 = max(ang(q0_want[n], app.spine_cal["q0"][n]) for n in NAMES)
        self.assertLess(e0, 0.01)
        print(f"H5 still hold redone with T12 flagged: T12 re-zeroed {r['rezeroed']['T12']} deg, L5 kept, "
              f"later error {err:.2e} deg, new q0 error {e0:.2e} deg")

    def yaws(self, restart, pose):
        """Card yaw (deg) of every IMU with the calibration's offsets, for a true pose."""
        al = self.app.spine_cal["align"]
        return {n: np.degrees(sc.x_heading(sc.qmul(sc.qconj(np.asarray(al[n], float)), q))[0]) for n, q in self.S.raw(pose, restart).items()}

    def flat_mounts(self):
        """Housings as on the back: x across the body, standing upright, tilted about x by the spine's curvature."""
        self.S.mount = {n: ax("x", 90) for n in NAMES}

    def test_h6_jig_lost_standing(self):
        app, S = self.app, self.S
        self.flat_mounts()
        now = time.time()
        d = self._jig(now - 900)
        app.imu_started.update({n: now - 2000 for n in NAMES})
        app.imu_started["T7"] = now - 800                       # restarted after the jig, before any still hold with it
        self.assertEqual(app.cal_jig_lost(), {"imus": ["T7"], "stage": "before_still"})
        restart = {"T7": 77.0}
        out = app.cal_from_recording("still", self._still(d, "P02_calstill_trial01", S.true(30), restart, now - 700))
        r = out["result"]
        self.assertEqual((r["jig_lost"], list(r["standing"])), ([], ["T7"]))
        self.assertAlmostEqual(abs(r["standing"]["T7"]), 77.0, delta=0.05)
        self.assertEqual((app.cal_jig_lost()["imus"], app.cal_stale(), app.spine_cal["heading_standing"]), ([], [], ["T7"]))
        # with these mountings (no housing twist) the standing heading is the true one: any later pose is right
        later = S.true(-20, {"T7": ax("x", 30)})
        al = app.spine_cal["align"]
        got = {n: sc.qmul(sc.qconj(np.asarray(al[n], float)), q) for n, q in S.raw(later, restart).items()}
        want = S.aligned(S.raw(later))
        err = max(ang(want[n], got[n]) for n in NAMES)
        self.assertLess(err, 0.01)
        # a later still hold keeps that heading; a later restart of T7 is repaired by a stand (not lost again)
        out = app.cal_from_recording("still", self._still(d, "P02_calstill_trial02", S.true(40), restart, now - 300))
        self.assertEqual((out["result"]["heading_kept"], out["result"]["jig_lost"], out["result"]["standing"]), (["T7"], [], {}))
        app.imu_started["T7"] = time.time() + 10
        self.assertEqual((app.cal_stale(), app.cal_jig_lost()["imus"]), (["T7"], []))
        print(f"H6 T7 restarted between jig and still hold: heading from the standing posture, yaw offset {r['standing']['T7']} deg, "
              f"later error {err:.2e} deg; kept by the next still hold; a later restart is re-zeroable")

    def test_h8_standing_all_and_limits(self):
        app, S = self.app, self.S
        self.flat_mounts()
        now = time.time()
        d = self._jig(now - 900)
        restart = {n: 40.0 * k - 100 for k, n in enumerate(NAMES)}          # Teensy reboot: every IMU, any heading
        app.imu_started.update({n: now - 800 for n in NAMES})
        out = app.cal_from_recording("still", self._still(d, "P02_calstill_trial01", S.true(30), restart, now - 700))
        r = out["result"]
        self.assertEqual((r["jig_lost"], sorted(r["standing"])), ([], sorted(NAMES)))
        y = self.yaws(restart, S.true(30))
        spread = max(abs(sc.wrap_deg(v - y["T1"])) for v in y.values())
        self.assertLess(spread, 0.01)                             # the cards show the same yaw on all six
        later = S.true(-20, {"T12": ax("x", 30), "L3": ax("y", 10)})
        al = app.spine_cal["align"]
        got = {n: sc.qmul(sc.qconj(np.asarray(al[n], float)), q) for n, q in S.raw(later, restart).items()}
        want = S.aligned(S.raw(later))
        rel = max(ang(sc.qmul(sc.qconj(want["T1"]), want[n]), sc.qmul(sc.qconj(got["T1"]), got[n])) for n in NAMES)
        self.assertLess(rel, 0.01)                                # relative orientations (joint angles) as with the jig
        # a housing twisted 6 deg about the vertical: 6 deg of heading error for that IMU (the stated limit)
        S.mount["L5"] = sc.qmul(ax("z", 6), ax("x", 90))
        self._jig(now - 600)
        app.imu_started.update({n: now - 500 for n in NAMES})
        app.cal_from_recording("still", self._still(d, "P02_calstill_trial02", S.true(30), restart, now - 400))
        al = app.spine_cal["align"]
        got = {n: sc.qmul(sc.qconj(np.asarray(al[n], float)), q) for n, q in S.raw(S.true(30), restart).items()}
        want = S.aligned(S.raw(S.true(30)))
        e5 = ang(sc.qmul(sc.qconj(want["T1"]), want["L5"]), sc.qmul(sc.qconj(got["T1"]), got["L5"]))
        self.assertAlmostEqual(e5, 6.0, delta=0.3)
        # x axis far from horizontal: no heading from the stand, stays lost
        S.mount["S2"] = sc.qmul(ax("y", 70), ax("x", 90))
        self._jig(now - 300)
        app.imu_started.update({n: now - 250 for n in NAMES})
        out = app.cal_from_recording("still", self._still(d, "P02_calstill_trial03", S.true(30), restart, now - 200))
        self.assertEqual(out["result"]["jig_lost"], ["S2"])
        self.assertEqual(app.cal_jig_lost(), {"imus": ["S2"], "stage": "in_cal"})
        print(f"H8 every IMU restarted before the still hold: yaw spread after the standing offset {spread:.2e} deg, relative error "
              f"{rel:.2e} deg; 6 deg housing twist -> {e5:.2f} deg; x axis 70 deg off horizontal -> stays lost")

    def test_h9_manual_start(self):
        """H9 (user, 2026-12-07: "make it a manual start"): by default nothing is applied until Start is pressed
        (state "ready"); the stand counts from the press, so a participant who stood still before it gains nothing;
        3 s after the press it is applied; with nobody still for 20 s the press expires; Start also works while a
        trial records."""
        app = self.app
        app.settings["rezero_auto_start"] = False
        restart = {"T12": 120.0}
        self.feed(lambda i: self.S.true(95), restart)
        st = app._auto_rezero_step()
        self.assertEqual((st["state"], app.cal_stale()), ("ready", ["T12"]))
        app.rezero_start()                                      # pressed now: the 4 s of stillness before it do not count
        st = app._auto_rezero_step()
        self.assertEqual((st["state"], app.cal_stale()), ("waiting", ["T12"]), st)
        app.rezero_arm = time.time() - 1.5                      # 1.5 s after the press
        st = app._auto_rezero_step()
        self.assertEqual((st["state"], st["why"]), ("waiting", "hold"), st)
        self.assertTrue(1.0 <= st["still_s"] <= 1.5, st)
        app.rezero_arm = time.time() - 3.2
        app.rec = type("R", (), {"closed": False, "dir": self.tmp, "t0": time.time() - 60})()   # also while a trial records
        st = app._auto_rezero_step()
        app.rec = None
        self.assertEqual((st["state"], app.cal_stale(), app.rezero_arm), ("done", [], None), st)
        # expiry
        self.feed(lambda i: self.S.true(95 + 8 * np.sin(i / 10)), {"T7": 50.0})
        app.rezero_arm = time.time() - 21
        st = app._auto_rezero_step()
        self.assertEqual((st["state"], st["expired"], app.rezero_arm), ("ready", True, None))
        app.imu_started["T7"] = 0
        with self.assertRaisesRegex(RuntimeError, "nothing to restore"):
            app.rezero_start()
        print("H9 manual start: ready until Start; counts from the press; applied 3 s after it (also while recording); expires after 20 s")

    def test_h7_tone(self):
        self.feed(lambda i: self.S.true(95), {"T12": 120.0})
        n0 = self.app.beep["n"]
        st = self.app._auto_rezero_step()
        self.assertEqual(st["state"], "done")
        self.app._tone("rezero")                                # what the loop does after a "done" step
        self.assertEqual((self.app.beep["n"], self.app.beep["kind"]), (n0 + 1, "rezero"))
        self.app.settings["beep"] = False
        self.app._tone("rezero")
        self.assertEqual(self.app.beep["n"], n0 + 1)
        self.assertEqual(self.app.beep_played({"n": n0 + 1})["logged"], False)
        print("H7 tone asked once; none with the beep setting off")
