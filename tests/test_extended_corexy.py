"""extended_corexy (issue #45, SnakeOil XY style): stepper_a = x + y
(CoreXY "+"), stepper_b = x - y (CoreXY "-"), stepper_c = stepper_c1 = y.
No motor turns alone in an XY move, so it takes the joint path like the
four-motor hybrid CoreXY (test_hybrid4.py): the standard calibration
points to JOINT=1, the joint calibration plans its moves, VERIFY MOVES=1
verifies per move, and C / C1 are found as one motor group.

Untested on a real machine; this checks the setup from the kinematics.

    python -m unittest discover tests
"""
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
    import test_hybrid4 as h4  # noqa: E402
    (_, groups, _, _, _, _, _, _, _, _, calibrate, _, jc,
     verify) = load(
        "accel", "groups", "mslut", "actuators", "raw", "speeds", "plots",
        "measure", "metrics", "models", "calibrate", "joint",
        "joint_calibrate", "verify")

NAMES = ["stepper_a", "stepper_b", "stepper_c", "stepper_c1"]
ROWS = {"stepper_a": (1.0, 1.0, 0.0), "stepper_b": (1.0, -1.0, 0.0),
        "stepper_c": (0.0, 1.0, 0.0), "stepper_c1": (0.0, 1.0, 0.0),
        "stepper_z": (0.0, 0.0, 1.0)}
GROUPS = [["stepper_a"], ["stepper_b"], ["stepper_c", "stepper_c1"]]


def runner(cls, **params):
    r = h4.runner(cls, h4.Kin(ROWS), **params)
    r.pc.steppers = {n: h4.PSt() for n in NAMES}
    r.pc.groups = [list(g) for g in GROUPS]
    r.pc.group_frames = lambda: {"stepper_c1": ("own", 1)}
    r.names = list(NAMES)
    r.groups = [list(g) for g in GROUPS]
    r.leaders = [g[0] for g in r.groups]
    return r


@unittest.skipIf(np is None, "numpy needed")
class ExtendedCoreXY(unittest.TestCase):
    def test_groups_auto(self):
        rows = groups.kin_rows(h4.Kin(ROWS).get_steppers(), (150, 150, 20))
        self.assertEqual(groups.detect(rows), [["stepper_c", "stepper_c1"]])
        out, partners = groups.resolve(NAMES, "auto", rows)
        self.assertEqual(out, GROUPS)
        self.assertEqual(partners, {})
        # C listed without C1: C1 is named as the unconfigured partner
        out, partners = groups.resolve(["stepper_a", "stepper_b",
                                        "stepper_c"], "auto", rows)
        self.assertEqual(partners, {"stepper_c": ["stepper_c1"]})

    def test_standard_calibration_points_to_joint(self):
        r = runner(calibrate.Calibration)
        with self.assertRaises(RuntimeError) as e:
            r.check_ready()
        self.assertIn("JOINT=1", str(e.exception))
        self.assertIn("MOVES=1", str(e.exception))

    def test_joint_setup_and_plan(self):
        r = runner(jc.JointCalibration)
        r.hs, r.tests_kinds, r.positions = [1, 2, 4, 8], {"diag", "axes"}, 2
        r.check_ready()
        self.assertTrue(all(not m.isolated for m in r.motors.values()))
        tests = {t["name"]: t for t in r.plan_tests()}
        self.assertIn("X", tests)
        self.assertIn("Y", tests)
        # X turns A and B in the same sense, C stands
        self.assertEqual(sorted(s for s, _ in tests["X"]["turning"]),
                         ["stepper_a", "stepper_b"])
        sx = dict(tests["X"]["turning"])
        self.assertEqual(sx["stepper_a"], sx["stepper_b"])
        # Y turns all four, A against B, C with C1
        self.assertEqual(sorted(s for s, _ in tests["Y"]["turning"]),
                         sorted(NAMES))
        sy = dict(tests["Y"]["turning"])
        self.assertEqual(sy["stepper_a"], -sy["stepper_b"])
        self.assertEqual(sy["stepper_c"], sy["stepper_c1"])

    def test_verify_moves(self):
        r = runner(verify.Verification)
        r.by_moves, r.moves, r.isolate = True, {}, False
        r.check_ready()
        r.use_moves()
        self.assertEqual(r.leaders, ["move X", "move Y"])
        self.assertEqual(sorted(r.motors["move Y"].members), sorted(NAMES))
        self.assertEqual(sorted(s for s, _ in r.moves["move X"]),
                         ["stepper_a", "stepper_b"])


if __name__ == "__main__":
    unittest.main()
