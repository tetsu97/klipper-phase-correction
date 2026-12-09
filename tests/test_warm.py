"""CALIBRATE WARM=1: start from the previous calibration's response G.

The real point_retry() / point_warm() / check_refine() run against a linear
plant per direction (run_at replaced): an exact or moderately wrong prior
converges without probes, a badly wrong one falls back to probing, and
load_prior() reads the previous report.

    python -m unittest discover tests
"""
import cmath
import json
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load  # noqa: E402

try:
    import numpy as np
except ImportError:
    np = None

if np is not None:
    (_, _, _, _, _, _, _, measure, _, _, calibrate) = load(
        "accel", "groups", "mslut", "actuators", "raw", "speeds", "plots",
        "measure", "metrics", "models", "calibrate")

HS = [1, 2, 4, 8]
V = 40.0


class M:
    name, label, period = "stepper_x", "stepper_x", 0.8
    members = ["stepper_x"]

    def measurable(self, h, v):
        return True

    def member_cs(self, name, cs):
        return cs


class Store:
    def __init__(self):
        self.provenance = {}

    def set_constant(self, name, cs):
        pass


class Pc:
    def __init__(self):
        self.store = Store()
        self.profile_problems = {}
        self.results_dir = None

    def idle(self):
        pass

    def check_profile(self):
        pass


def plant(seed=7):
    rng = np.random.default_rng(seed)
    err = {h: cmath.rect(0.004 + 0.006 * rng.random(), 6.28 * rng.random())
           for h in HS}
    G = {h: cmath.rect(3000 + 2000 * rng.random(), 6.28 * rng.random())
         for h in HS}
    return (lambda cs: {h: G[h] * (err[h] + cs.get(h, 0j)) for h in HS},
            err, G)


def make():
    cal = calibrate.Calibration.__new__(calibrate.Calibration)
    cal.pc, cal.hs, cal.axes3d = Pc(), list(HS), False
    cal.lines = []
    cal.info = cal.lines.append
    cal.kinds = []
    z, err, G = plant()

    def run_at(m, v, sgn, delta, cs, active, kind=None):
        cal.kinds.append(kind)
        return z(cs), 1e-3
    cal.run_at = run_at
    return cal, err, G


@unittest.skipIf(np is None, "numpy needed")
class Warm(unittest.TestCase):
    def run_warm(self, factor, tol=0.05):
        cal, err, G = make()
        prior = {h: G[h] * factor for h in HS}
        cal.prior = {"stepper_x": {(V, 1): prior}}
        m = M()
        res = cal.drive(m, V, 10.0, {1: cal.point_retry(m, V, 1, 10.0)})[1]
        for h in HS:
            self.assertTrue(res[h]["ok"], (h, res[h]["why"]))
            if tol is None:
                # refining stops once the residual is small (in um)
                d = measure.displacement_um(res[h]["d"], h, V, M.period)
                r = measure.displacement_um(res[h]["resid"], h, V, M.period)
                self.assertLessEqual(r, max(calibrate.REFINE_MIN_UM,
                                            calibrate.WARM_RATIO * d))
            else:
                self.assertLess(abs(res[h]["c"] + err[h]),
                                tol * abs(err[h]))
        return res, cal.kinds

    def test_exact_prior_no_probes(self):
        res, kinds = self.run_warm(1.0)
        self.assertEqual(kinds, ["warm", "check"])
        self.assertTrue(all(res[h]["warm"] for h in HS))

    def test_moderately_wrong_prior_refines(self):
        # 30 % off in size and phase: refined, still no probes
        res, kinds = self.run_warm(cmath.rect(1.3, 0.3), tol=None)
        self.assertNotIn("probe", kinds)
        self.assertLessEqual(len(kinds), 2 + calibrate.REFINE_MAX)

    def test_wrong_prior_falls_back(self):
        # the opposite sign: the warm correction doubles the error, probes
        res, kinds = self.run_warm(-1.0)
        self.assertEqual(kinds.count("probe"), 4)
        self.assertTrue(all(res[h].get("warm_fallback") for h in HS))

    def test_skip_reason_no_probes(self):
        cal, err, G = make()
        prior = {h: G[h] for h in HS}
        prior[1] = "weak probe response (previous calibration)"
        cal.prior = {"stepper_x": {(V, 1): prior}}
        m = M()
        res = cal.drive(m, V, 10.0, {1: cal.point_retry(m, V, 1, 10.0)})[1]
        self.assertFalse(res[1]["ok"])
        self.assertEqual(res[1]["why"],
                         "weak probe response (previous calibration)")
        self.assertNotIn("probe", cal.kinds)
        for h in (2, 4, 8):
            self.assertTrue(res[h]["ok"])

    def test_missing_harmonic_full_point(self):
        cal, _, G = make()
        cal.prior = {"stepper_x": {(V, 1): {h: G[h] for h in (1, 2, 4)}}}
        m = M()
        cal.drive(m, V, 10.0, {1: cal.point_retry(m, V, 1, 10.0)})
        self.assertEqual(cal.kinds[:4], ["probe"] * 4)

    def test_load_prior(self):
        cal, _, _ = make()
        m = M()
        cal.motors, cal.leaders = {"stepper_x": m}, ["stepper_x"]
        entries = [
            {"speed": V, "dir": 1, "h": 1, "G": [100.0, 0.0], "ok": True,
             "why": None},
            {"speed": V, "dir": 1, "h": 2, "G": [50.0, 5.0], "ok": False,
             "why": "below noise"},
            {"speed": V, "dir": 1, "h": 4, "G": [1.0, 0.0], "ok": False,
             "why": "weak probe response"},
            {"speed": V, "dir": 1, "h": 8, "G": [9.0, 0.0], "ok": False,
             "why": "inconsistent probes twice"},
            # taken over by WARM=1 from s0, whose setup is recorded
            {"speed": V, "dir": -1, "h": 1, "G": [7.0, 0.0], "ok": False,
             "why": "weak probe response (previous calibration)",
             "warm": True, "probed": "s0"},
            # the same from a report written before "probed": the origin
            # is unknown, the point is probed again
            {"speed": V, "dir": -1, "h": 2, "G": [7.0, 0.0], "ok": False,
             "why": "weak probe response (previous calibration)",
             "warm": True},
            {"speed": 2 * V, "dir": 1, "h": 1, "G": [7.0, 0.0], "ok": True,
             "why": None, "warm": True}]
        with tempfile.TemporaryDirectory() as d:
            cal.pc.results_dir = d
            cal.pc.store.provenance["stepper_x"] = {"source": "s1"}
            with open(os.path.join(d, "calibration-s1.json"), "w") as f:
                json.dump({"session": "s1", "steppers": {"stepper_x": {
                    "report": entries,
                    "sources": {"s0": {"accel_chip": "adxl345"}}}}}, f)
            p = cal.load_prior()["stepper_x"]
        self.assertEqual(p[(V, 1)][1], 100 + 0j)
        self.assertEqual(p[(V, 1)][2], 50 + 5j)
        self.assertIn("previous calibration", p[(V, 1)][4])
        self.assertNotIn(8, p[(V, 1)])          # probe again: full point
        self.assertIn("previous calibration", p[(V, -1)][1])
        self.assertNotIn(2, p[(V, -1)])
        self.assertNotIn((2 * V, 1), p)
        self.assertEqual(cal.prior_origin["stepper_x"][(V, -1)], {1: "s0"})
        self.assertEqual(cal.prior_origin["stepper_x"][(V, 1)][1], "s1")
        # the fixture's own dictionaries, not the class's
        self.assertEqual(calibrate.Calibration.prior_origin, {})
        self.assertEqual(calibrate.Calibration.prior_setups, {})

    def test_load_prior_refuses_changed_setup(self):
        cal, _, _ = make()
        m = M()
        cal.motors, cal.leaders = {"stepper_x": m}, ["stepper_x"]
        cal.pc.store.provenance["stepper_x"] = {"source": "s1"}
        cal.pc.profile_problems = {"stepper_x": ["run_current"]}
        self.assertEqual(cal.load_prior(), {})
        self.assertIn("driver setup changed", cal.lines[-1])


if __name__ == "__main__":
    unittest.main()
