"""JointCalibration.at_speed() end to end on a simulated plant.

The real probe planning, joint solve, capping and acceptance run; only a
cruise + 3-axis lock-in (one_run) is replaced by a linear model: every
turning stepper adds G_s * L(e_s,d + c_s), L linear or antilinear
(reversed sense in the move), with a per-move phase between the motors.

    python -m unittest discover tests
"""
import cmath
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load  # noqa: E402

try:
    import numpy as np
except ImportError:
    np = None

if np is not None:
    (_, _, _, _, _, _, _, measure, _, _, calibrate, joint, jc) = load(
        "accel", "groups", "mslut", "actuators", "raw", "speeds", "plots",
        "measure", "metrics", "models", "calibrate", "joint",
        "joint_calibrate")

HS = [1, 2, 4, 8]
V = 40.0


class FakeM:
    name, period = "stepper_x", 0.8

    def measurable(self, h, v):
        return True


class Store:
    def __init__(self):
        self.const = {}

    def set_constant(self, name, cs):
        self.const[name] = dict(cs)


class Pc:
    def __init__(self, frames):
        self.store = Store()
        self.frames = frames

    def idle(self):
        pass

    def group_frames(self):
        return self.frames


def make(plant, groups, frames):
    cal = jc.JointCalibration.__new__(jc.JointCalibration)
    cal.pc, cal.hs, cal.iterations = Pc(frames), list(HS), 1
    cal.groups = groups
    cal.gains = {}
    cal.lines = []
    cal.info = cal.lines.append
    cal.progress = lambda *a, **k: None
    cal.progress_step = lambda *a, **k: None
    cal.plan = lambda m, v: (10.0, None)
    cal.with_center = lambda t, fn, *a: fn(*a)

    def one_run(t, v, sgn, delta, cs, hs, bare=False, kind=None):
        return plant(t, sgn, cs), 1e-4
    cal.one_run = one_run
    return cal


def plant_of(err, gains, fixed, belt):
    """fixed: a stepper's angle offset to its belt's (rigid, in its own
    angle, so mirrored with it); belt: per move, the phase of a belt's
    angle against the reference."""
    def plant(t, sgn, cs):
        out = {}
        for h in HS:
            a = np.zeros(3, dtype=complex)
            for s, sense in t["turning"]:
                d = 1 if sense * sgn > 0 else 0
                x = (err[(s, d, h)] + cs.get(s, {}).get(h, 0j)) * cmath.exp(
                    1j * fixed.get(s, 0.0) * h)
                if sense < 0:
                    x = -np.conj(x)
                a += gains[s] * x * cmath.exp(1j * belt.get(
                    (t["name"], s[:9]), 0.0) * h)
            out[h] = a
        return out
    return plant


def errors(names, seed=3):
    rng = np.random.default_rng(seed)
    return {(s, d, h): cmath.rect(0.004 + 0.006 * rng.random(),
                                  6.28 * rng.random())
            for s in names for d in (0, 1) for h in HS}


def residual(plant, tests, cs):
    out = []
    for t in tests:
        for sgn in (1, -1):
            z0, z1 = plant(t, sgn, {}), plant(t, sgn, cs)
            out += [np.linalg.norm(z1[h]) / np.linalg.norm(z0[h])
                    for h in HS]
    return max(out)


def apply(sol, sgn_tests):
    """Constant corrections per stepper for one move direction set."""
    return sol


@unittest.skipIf(np is None, "numpy needed")
class InterpCheck(unittest.TestCase):
    """A weak point is dropped when the table without it does as well."""
    K = ("stepper_x", 1)

    def run_check(self, err, point_scale):
        m = FakeM()
        tests = [{"name": "diag A", "m": m, "turning": [("stepper_x", 1)],
                  "diag": True}]
        G = np.array([40, 40, 1], complex)

        def one_run(t, v, sgn, delta, cs, hs, bare=False, kind=None):
            c = cs["stepper_x"]
            return {h: G * (err(v) + c.get(h, 0j)) for h in hs}, 1e-6
        cal = make(None, [["stepper_x"]], {})
        cal.hs, cal.model = [2], "table"
        cal.one_run = one_run
        cal.hold_rules = lambda n: ()
        speeds = [10.0, 20.0, 30.0]
        current = {(10.0, self.K, 2): -err(10.0),
                   (20.0, self.K, 2): -point_scale * err(20.0),
                   (30.0, self.K, 2): -err(30.0)}
        # the sign key for dir -1 (another table) stays uncorrected
        cal.gains = {20.0: {2: [1.0, 0.5]}}
        rows = []
        cal.interp_check(tests, speeds, current, rows)
        return current, rows, cal.lines

    def test_drop(self):
        # the error is a straight line in polar form: the interpolation of
        # 10 and 30 cancels it at 20, the point only halves it
        current, rows, lines = self.run_check(
            lambda v: cmath.rect(0.001 * v, 0.7), 0.5)
        self.assertNotIn((20.0, self.K, 2), current, lines)
        self.assertIn((10.0, self.K, 2), current)
        self.assertTrue(rows and "point dropped" in lines[-1], lines)

    def test_keep(self):
        # a resonance at 20: the interpolation misses it, the point fits
        def err(v):
            return cmath.rect(0.004 if v == 20.0 else 0.001, 0.7)
        current, _, lines = self.run_check(err, 0.9)
        self.assertIn((20.0, self.K, 2), current, lines)
        self.assertIn("point kept", lines[-1])

    def test_lookup(self):
        models = load("models")
        t = [(10.0, 1.0, 0.0), (20.0, 2.0, 1.0)]
        self.assertAlmostEqual(models.lookup(t, 15.0), cmath.rect(1.5, 0.5))
        self.assertAlmostEqual(models.lookup(t, 5.0), cmath.rect(1.0, 0.0))
        self.assertAlmostEqual(models.lookup(t, 40.0), cmath.rect(2.0, 1.0))
        self.assertEqual(models.lookup([], 3.0), 0j)


@unittest.skipIf(np is None, "numpy needed")
class JointAtSpeed(unittest.TestCase):
    def corexy(self, awd):
        names = ["stepper_x", "stepper_y"] + (
            ["stepper_x1", "stepper_y1"] if awd else [])
        GA, GB = np.array([42, 42, 2], complex), np.array([40, -40, -3j])
        gains = {"stepper_x": GA, "stepper_y": GB,
                 "stepper_x1": GA * 0.9, "stepper_y1": GB * 1.1}
        A = [("stepper_x", 1)] + ([("stepper_x1", 1)] if awd else [])
        B = [("stepper_y", 1)] + ([("stepper_y1", 1)] if awd else [])
        Bneg = [(s, -1) for s, _ in B]
        m = FakeM()
        tests = [
            {"name": "diag A", "m": m, "turning": A, "diag": True},
            {"name": "diag B", "m": m, "turning": B, "diag": True},
            {"name": "X", "m": m, "turning": A + B, "diag": False},
            {"name": "Y", "m": m, "turning": A + Bneg, "diag": False},
            {"name": "X @2", "m": m, "turning": A + B, "diag": False},
            {"name": "Y @2", "m": m, "turning": A + Bneg, "diag": False}]
        # belt B against the reference (belt A) depends on the position;
        # the partners of one belt keep a fixed offset (rigid coupling)
        belt = {(t, "stepper_y"): p for t, p in (
            ("X", 0.4), ("Y", 0.4), ("X @2", 1.6), ("Y @2", 1.6))}
        fixed = {"stepper_x1": 0.3, "stepper_y1": 0.5}
        groups = [["stepper_x", "stepper_x1"], ["stepper_y", "stepper_y1"]] \
            if awd else [["stepper_x"], ["stepper_y"]]
        frames = {"stepper_x1": ("own", 1), "stepper_y1": ("own", 1)} \
            if awd else {}
        return names, tests, gains, (fixed, belt), groups, frames

    def check(self, awd, iterations=1):
        names, tests, gains, phases, groups, frames = self.corexy(awd)
        err = errors(names)
        plant = plant_of(err, gains, *phases)
        cal = make(plant, groups, frames)
        cal.iterations = iterations
        sol, report = cal.at_speed(V, tests, {}, 1, 1)
        # per move and direction: the steppers' constant corrections
        worst = 0.0
        for t in tests:
            for sgn in (1, -1):
                cs = {s: {h: sol.get(((s, 1 if sense * sgn > 0 else 0), h),
                                     0j) for h in HS}
                      for s, sense in t["turning"]}
                z0, z1 = plant(t, sgn, {}), plant(t, sgn, cs)
                worst = max(worst, max(np.linalg.norm(z1[h])
                                       / np.linalg.norm(z0[h]) for h in HS))
        return worst, sol, report, cal.lines

    def test_corexy(self):
        worst, sol, report, lines = self.check(False)
        self.assertLess(worst, 0.02, lines)
        self.assertTrue(all(r["after_um"] < r["before_um"] for r in report))

    def test_min_gain(self):
        # a candidate that improves by less than MIN_GAIN is not kept
        names, tests, gains, phases, groups, frames = self.corexy(False)
        err = errors(names)
        plant = plant_of(err, gains, *phases)
        cal = make(plant, groups, frames)
        real = jc.joint.solve

        def weak_solve(fits, cur, ties=None):
            sol, r, w = real(fits, cur, ties=ties)
            # 80 % of the way from the held state to the solution
            return {k: cur.get(k, 0j) + 0.2 * (c - cur.get(k, 0j))
                    for k, c in sol.items()}, r, w
        jc.joint.solve = weak_solve
        try:
            sol, report = cal.at_speed(V, tests, {}, 1, 1)
        finally:
            jc.joint.solve = real
        self.assertFalse(any(abs(c) > 0 for c in sol.values()), cal.lines)
        self.assertIn("less than 30 % better", cal.lines[-1])
        self.assertIn(V, cal.gains)

    def test_two_iterations(self):
        # the second pass probes around the first result and is judged
        # against it: it must not undo the first pass
        w1, _, _, _ = self.check(False, 1)
        w2, _, report, lines = self.check(False, 2)
        self.assertLess(w2, max(w1, 0.02), lines)
        self.assertEqual(sorted(set(r["iteration"] for r in report)), [1, 2])

    def test_hybrid_four_motors(self):
        # issue #7: x = x-y and x1 = x+y drive one carriage (nearly the
        # same response), the Y pair turns only in Y moves; X and Y at two
        # positions are enough to separate them
        names = ["stepper_x", "stepper_x1", "stepper_y", "stepper_y1"]
        G = np.array([40, 30, 2], complex)
        gains = {"stepper_x": G,
                 "stepper_x1": G * 0.95 + np.array([0, 1.5, 1j]),
                 "stepper_y": np.array([5, 42, -3j]),
                 "stepper_y1": np.array([5, 42, -3j]) * 1.05}
        X = [("stepper_x", 1), ("stepper_x1", 1)]
        Y = [("stepper_x", -1), ("stepper_x1", 1), ("stepper_y", 1),
             ("stepper_y1", 1)]
        m = FakeM()
        tests = [{"name": n, "m": m, "turning": t, "diag": False}
                 for n, t in (("X", X), ("Y", Y), ("X @2", X), ("Y @2", Y))]
        ph = {("X", "stepper_x1"): 0.7, ("X @2", "stepper_x1"): 1.9,
              ("Y", "stepper_x1"): 0.7, ("Y @2", "stepper_x1"): 0.7,
              ("Y", "stepper_y"): 0.3, ("Y @2", "stepper_y"): 1.5,
              ("Y", "stepper_y1"): 0.8, ("Y @2", "stepper_y1"): 2.0}
        err = errors(names)

        def plant(t, sgn, cs):
            out = {}
            for h in HS:
                a = np.zeros(3, dtype=complex)
                for s, sense in t["turning"]:
                    d = 1 if sense * sgn > 0 else 0
                    x = err[(s, d, h)] + cs.get(s, {}).get(h, 0j)
                    if sense < 0:
                        x = -np.conj(x)
                    a += gains[s] * x * cmath.exp(
                        1j * ph.get((t["name"], s), 0.0) * h)
                out[h] = a
            return out
        cal = make(plant, [["stepper_x"], ["stepper_x1"],
                           ["stepper_y", "stepper_y1"]],
                   {"stepper_y1": ("own", 1)})
        sol, report = cal.at_speed(V, tests, {}, 1, 1)
        res = []
        for t in tests:
            for sgn in (1, -1):
                cs = {s: {h: sol.get(((s, 1 if sense * sgn > 0 else 0), h),
                                     0j) for h in HS}
                      for s, sense in t["turning"]}
                z0, z1 = plant(t, sgn, {}), plant(t, sgn, cs)
                res += [np.linalg.norm(z1[h]) / np.linalg.norm(z0[h])
                        for h in HS]
        self.assertLess(float(np.median(res)), 0.02, cal.lines)
        self.assertLess(max(res), 0.2, cal.lines)

    def test_corexy_awd(self):
        worst, sol, _, lines = self.check(True)
        self.assertLess(worst, 0.05, lines)

        def spread(sol):
            return sum(abs(sol[(("stepper_x", d), h)]
                           - sol[(("stepper_x1", d), h)])
                       for d in (0, 1) for h in HS)
        # ties pull the AWD partners toward equal tables (the split the
        # moves cannot see); with different motor errors not all the way
        tie = joint.TIE
        try:
            joint.TIE = 0.0
            _, free, _, _ = self.check(True)
        finally:
            joint.TIE = tie
        self.assertLess(spread(sol), 0.8 * spread(free))


if __name__ == "__main__":
    unittest.main()


class FakeSt:
    def period(self):
        return 0.8


class PlanPc:
    def __init__(self, rows):
        self.kin_rows = rows


def planner(rows, leaders, names, positions=1):
    cal = jc.JointCalibration.__new__(jc.JointCalibration)
    cal.pc, cal.hs = PlanPc(rows), list(HS)
    cal.rows = rows
    cal.names, cal.leaders = names, leaders
    cal.tests_kinds, cal.positions = {"diag", "axes"}, positions
    cal.accel, cal.machine_accel = 4000.0, 10000.0
    cal.center = np.array([150.0, 150.0, 20.0])
    cal.limits = ([0.0, 0.0, 0.0], [300.0, 300.0, 250.0])
    cal.cfg = {"margin": 10.0}
    cal.lines = []
    cal.info = cal.lines.append
    cal.motors = {}
    for n in leaders:
        r = np.array(rows[n][:2], dtype=float)
        u = np.array([*(r / np.dot(r, r)), 0.0])
        m = measure.Motor(n, FakeSt(), u, "adxl345", None)
        m.fs = 3200.0
        cal.motors[n] = m
    return cal


@unittest.skipIf(np is None, "numpy needed")
class Plan(unittest.TestCase):
    def test_corexy_awd(self):
        rows = {"stepper_x": (1, 1, 0), "stepper_x1": (1, 1, 0),
                "stepper_y": (1, -1, 0), "stepper_y1": (1, -1, 0)}
        cal = planner(rows, ["stepper_x", "stepper_y"],
                      ["stepper_x", "stepper_y", "stepper_x1", "stepper_y1"],
                      positions=2)
        tests = {t["name"]: t for t in cal.plan_tests()}
        self.assertEqual(sorted(tests), ["X", "X @2", "Y", "Y @2",
                                         "diag stepper_x", "diag stepper_y"])
        self.assertEqual(dict(tests["Y"]["turning"]),
                         {"stepper_x": 1, "stepper_x1": 1,
                          "stepper_y": -1, "stepper_y1": -1})
        self.assertEqual(dict(tests["diag stepper_x"]["turning"]),
                         {"stepper_x": 1, "stepper_x1": 1})
        # the second position moves the other axis by a fraction of a period
        self.assertAlmostEqual(tests["X @2"]["center"][1] - 150.0,
                               0.8 / 6.0)
        # motor speed = commanded speed: X move at 1 mm per motor mm
        self.assertAlmostEqual(tests["X"]["m"].un, 1.0)
        self.assertAlmostEqual(tests["diag stepper_x"]["m"].un, 0.5 ** 0.5)

    def test_hybrid_four_motors(self):
        # issue #7: RatRig V-Core 4.1 hybrid, stepper_x = x-y, stepper_x1 =
        # x+y (mirrored), stepper_y = stepper_y1 = y; no motor turns alone
        rows = {"stepper_x": (1, -1, 0), "stepper_x1": (1, 1, 0),
                "stepper_y": (0, 1, 0), "stepper_y1": (0, 1, 0)}
        names = ["stepper_x", "stepper_x1", "stepper_y", "stepper_y1"]
        cal = planner(rows, ["stepper_x", "stepper_x1", "stepper_y"], names,
                      positions=2)
        for n in cal.leaders:
            cal.motors[n].isolated = False
        tests = {t["name"]: t for t in cal.plan_tests()}
        self.assertEqual(sorted(tests), ["X", "X @2", "Y", "Y @2"])
        self.assertEqual(dict(tests["X"]["turning"]),
                         {"stepper_x": 1, "stepper_x1": 1})
        self.assertEqual(dict(tests["Y"]["turning"]),
                         {"stepper_x": 1, "stepper_x1": -1,
                          "stepper_y": -1, "stepper_y1": -1})
        # Y is referenced to stepper_x (first leader turning): 1 mm of
        # stepper_x is -1 mm of Y
        np.testing.assert_allclose(tests["Y"]["m"].u, [0, -1, 0])
        self.assertAlmostEqual(tests["X @2"]["center"][1] - 150.0,
                               0.8 / 6.0)
        self.assertAlmostEqual(tests["Y @2"]["center"][0] - 150.0,
                               0.8 / 6.0)

    def test_second_offset(self):
        # X move of the hybrid, shifted along Y: x (row y -1) and x1 (+1)
        # separate by 2 d; P/6 puts them 120 deg apart at H1, H2, H4, H8
        rows = {"stepper_x": (1, -1, 0), "stepper_x1": (1, 1, 0)}
        sense = [("stepper_x", 1), ("stepper_x1", 1)]
        d = jc.second_offset(rows, sense, 1, 0.8, [1, 2, 4, 8])
        self.assertAlmostEqual(d, 0.8 / 6.0)
        for h in (1, 2, 4, 8):
            ang = math.degrees(2 * math.pi * h * 2 * d / 0.8) % 360
            self.assertAlmostEqual(min(ang, 360 - ang), 120.0)
        # nothing to separate along that axis
        self.assertIsNone(jc.second_offset(
            {"a": (1, 0, 0), "b": (1, 0, 0)}, [("a", 1), ("b", 1)], 1, 0.8,
            [1, 2]))

    def test_move_vector(self):
        rows = {"stepper_x": (1, -1, 0), "stepper_y": (0, 1, 0),
                "stepper_z": (0, 0, 1)}
        np.testing.assert_allclose(measure.move_vector(rows, "stepper_x"),
                                   [1, 0, 0])
        np.testing.assert_allclose(measure.move_vector(rows, "stepper_y"),
                                   [0, 1, 0])
        with self.assertRaises(ValueError):
            measure.move_vector(rows, "stepper_z")

    def test_cartesian_dedup(self):
        rows = {"stepper_x": (1, 0, 0), "stepper_y": (0, 1, 0)}
        cal = planner(rows, ["stepper_x", "stepper_y"],
                      ["stepper_x", "stepper_y"])
        names = [t["name"] for t in cal.plan_tests()]
        self.assertEqual(names, ["diag stepper_x", "diag stepper_y"])
