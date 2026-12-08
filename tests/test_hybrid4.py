"""Four-motor hybrid CoreXY (issue #7, RatRig V-Core 4 hybrid) through the
real setup: Runner.check_ready, the joint move plan and the move
verification, on a fake klippy (kinematics, toolhead, accelerometers).

stepper_x = x - y, stepper_x1 = x + y (mirrored), stepper_y = stepper_y1 =
y (one motor group); with inverted: true the X motors swap their signs.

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
    (_, _, _, _, _, _, _, measure, _, _, calibrate, joint, jc,
     verify) = load(
        "accel", "groups", "mslut", "actuators", "raw", "speeds", "plots",
        "measure", "metrics", "models", "calibrate", "joint",
        "joint_calibrate", "verify")

NAMES = ["stepper_x", "stepper_x1", "stepper_y", "stepper_y1"]


def rows(inverted=False):
    s = -1.0 if inverted else 1.0
    return {"stepper_x": (1.0, -s, 0.0), "stepper_x1": (1.0, s, 0.0),
            "stepper_y": (0.0, 1.0, 0.0), "stepper_y1": (0.0, 1.0, 0.0),
            "stepper_z": (0.0, 0.0, 1.0)}


class KSt:
    def __init__(self, name, row, nonlinear=False):
        self.name, self.row, self.nonlinear = name, row, nonlinear

    def get_name(self):
        return self.name

    def get_trapq(self):
        return object()

    def calc_position_from_coord(self, c):
        p = sum(a * b for a, b in zip(self.row, c))
        return p + (0.001 * c[0] * c[0] if self.nonlinear else 0.0)


class Kin:
    def __init__(self, r, nonlinear=False):
        self.st = [KSt(n, row, nonlinear) for n, row in r.items()]

    def get_steppers(self):
        return self.st


class Toolhead:
    def __init__(self, kin):
        self.kin = kin

    def get_kinematics(self):
        return self.kin

    def get_status(self, t):
        return {"homed_axes": "xyz", "max_accel": 10000.0,
                "minimum_cruise_ratio": 0.5, "max_velocity": 500.0,
                "axis_minimum": [0.0, 0.0, 0.0, 0.0],
                "axis_maximum": [300.0, 300.0, 300.0, 0.0]}


class PSt:
    def reference(self):
        return 0.0

    def ref_problem(self):
        return None

    def period(self):
        return 0.8


class Chip:
    def start_internal_client(self):
        raise AssertionError("no capture in this test")


class Printer:
    command_error = RuntimeError

    def lookup_object(self, name, default=None):
        if name.startswith("adxl345"):
            return Chip()
        return default

    def get_reactor(self):
        class R:
            def monotonic(self):
                return 0.0
        return R()


class Gcmd:
    def __init__(self, **params):
        self.params = params
        self.lines = []

    def get(self, k, default=None):
        return self.params.get(k, default)

    def error(self, msg):
        return RuntimeError(msg)

    def respond_info(self, msg):
        self.lines.append(msg)


class Pc:
    groups = [["stepper_x"], ["stepper_x1"], ["stepper_y", "stepper_y1"]]
    harmonics = [1, 2, 4, 8]

    def __init__(self):
        self.steppers = {n: PSt() for n in NAMES}

    def idle(self):
        pass

    def measure_fine_all(self):
        pass

    def check_not_printing(self, gcmd, allow=False):
        pass

    def group_frames(self):
        return {"stepper_y1": ("own", 1)}

    def group_offset(self, leader, member, rel):
        return 0.3


def runner(cls, kin, **params):
    r = cls.__new__(cls)
    pc = Pc()
    r.pc, r.gcmd = pc, Gcmd(**params)
    r.printer, r.toolhead = Printer(), Toolhead(kin)
    r.cfg = {"margin": 10.0}
    r.carriages = params.get("CARRIAGES")
    r.fixed_setup, r.rows = None, {}
    r.names = list(NAMES)
    r.groups = [list(g) for g in pc.groups]
    r.leaders = [g[0] for g in r.groups]
    r.accel, r.idex = 3000.0, None
    r._center_z = lambda: (np.array([150.0, 150.0, 20.0]), 20.0)
    r._accel_chip = lambda n, axis: ("adxl345", None)

    def preflight():
        for m in r.motors.values():
            m.fs = 3200.0
    r.accel_preflight = preflight
    return r


@unittest.skipIf(np is None, "numpy needed")
class Setup(unittest.TestCase):
    def joint(self, inverted=False):
        r = runner(jc.JointCalibration, Kin(rows(inverted)))
        r.hs, r.tests_kinds, r.positions = [1, 2, 4, 8], {"diag", "axes"}, 2
        r.check_ready()
        return r

    def test_standard_calibration_points_to_joint(self):
        r = runner(calibrate.Calibration, Kin(rows()))
        with self.assertRaises(RuntimeError) as e:
            r.check_ready()
        self.assertIn("JOINT=1", str(e.exception))
        self.assertIn("MOVES=1", str(e.exception))

    def test_joint_setup_and_plan(self):
        for inverted in (False, True):
            r = self.joint(inverted)
            self.assertTrue(all(not m.isolated for m in r.motors.values()))
            self.assertIn("does not turn alone", r.gcmd.lines[0])
            tests = {t["name"]: t for t in r.plan_tests()}
            # diagonals: no motor turns alone; Y moves keep equal speeds
            self.assertEqual(sorted(tests), ["X", "X @2", "Y", "Y @2"])
            self.assertEqual(sorted(s for s, _ in tests["X"]["turning"]),
                             ["stepper_x", "stepper_x1"])
            self.assertEqual(sorted(s for s, _ in tests["Y"]["turning"]),
                             sorted(NAMES))
            senses = dict(tests["Y"]["turning"])
            self.assertEqual(senses["stepper_x"], -senses["stepper_x1"])
            self.assertEqual(senses["stepper_y"], senses["stepper_y1"])
            # motor speed = toolhead speed in both moves
            for t in tests.values():
                self.assertAlmostEqual(t["m"].un, 1.0)
            self.assertAlmostEqual(tests["X @2"]["center"][1] - 150.0,
                                   0.8 / 6.0)

    def test_default_positions(self):
        # no POSITIONS given: 2 on the hybrid (x / x1 need the second
        # position), 1 where every motor turns alone
        r = runner(jc.JointCalibration, Kin(rows()))
        r.hs, r.tests_kinds, r.positions = [1, 2, 4, 8], {"diag", "axes"}, None
        r.check_ready()
        names = [t["name"] for t in r.plan_tests()]
        self.assertEqual(r.positions, 2)
        self.assertIn("X @2", names)
        corexy = {"stepper_x": (1.0, 1.0, 0.0), "stepper_y": (1.0, -1.0, 0.0),
                  "stepper_z": (0.0, 0.0, 1.0)}
        r = runner(jc.JointCalibration, Kin(corexy))
        r.names, r.groups = ["stepper_x", "stepper_y"], [["stepper_x"],
                                                         ["stepper_y"]]
        r.leaders = ["stepper_x", "stepper_y"]
        r.pc.groups = r.groups
        r.hs, r.tests_kinds, r.positions = [1, 2, 4, 8], {"diag", "axes"}, None
        r.check_ready()
        r.plan_tests()
        self.assertEqual(r.positions, 1)

    def test_motor_left_out_of_steppers(self):
        # the reporter's first try: only stepper_x, stepper_y listed
        r = runner(jc.JointCalibration, Kin(rows()))
        r.names = ["stepper_x", "stepper_y"]
        r.groups = [["stepper_x"], ["stepper_y"]]
        r.leaders = ["stepper_x", "stepper_y"]
        r.pc.groups = r.groups
        r.hs, r.tests_kinds, r.positions = [1, 2, 4, 8], {"diag", "axes"}, 2
        r.check_ready()
        with self.assertRaises(RuntimeError) as e:
            r.plan_tests()
        self.assertIn("no usable move", str(e.exception))
        self.assertTrue(any("[phase_correction] steppers" in x
                            for x in r.gcmd.lines))

    def test_nonlinear_still_refused(self):
        r = runner(jc.JointCalibration, Kin(rows(), nonlinear=True))
        with self.assertRaises(RuntimeError) as e:
            r.check_ready()
        self.assertIn("non-linear", str(e.exception))

    def test_verify_moves(self):
        r = runner(verify.Verification, Kin(rows()))
        r.by_moves, r.moves, r.isolate = True, {}, False
        r.check_ready()
        r.use_moves()
        self.assertEqual(r.leaders, ["move X", "move Y"])
        self.assertEqual(sorted(r.motors["move Y"].members), sorted(NAMES))
        self.assertEqual(r.moves["move X"],
                         [["stepper_x", 1], ["stepper_x1", 1]])
        for m in r.motors.values():
            self.assertIsNotNone(m.center)
            self.assertEqual(m.fs, 3200.0)


@unittest.skipIf(np is None, "numpy needed")
class Stop(unittest.TestCase):
    def test_stop_in_last_point_keeps_previous(self):
        # audit #15: a stop request that arrives during the last point
        # must not install / report; it raises like a stop before a point
        r = runner(calibrate.Calibration, Kin(rows()))
        r.pc.stop_request = True
        r.p_mode, r.p_done, r.p_total = "calibration", 10, 10
        with self.assertRaises(RuntimeError) as e:
            r.check_stop()
        self.assertIn("previous calibration is kept", str(e.exception))
        r.pc.stop_request = False
        r.check_stop()
        r.pc.stop_request, r.p_mode = True, "live"
        r.check_stop()          # the live view ends on its own


@unittest.skipIf(np is None, "numpy needed")
class SlowSpeeds(unittest.TestCase):
    def test_cruise_inside_step_history(self):
        # audit #20: a very slow cruise outlived klippy's step history
        r = runner(jc.JointCalibration, Kin(rows()))
        r.check_ready()
        r.max_speed, r.machine_velocity = 300.0, 500.0
        m = r.motors["stepper_y"]
        m.accel = 3000.0
        for v in (2.0, 5.0, 20.0):
            length, why = r.plan(m, v)
            self.assertIsNone(why)
            self.assertLessEqual((length - v * v / m.accel) / v,
                                 measure.MAX_CRUISE_TIME + 1e-9)
        length, why = r.plan(m, 1.0)
        self.assertIsNone(length)
        self.assertIn("too slow", why)


@unittest.skipIf(np is None, "numpy needed")
class SaveFailure(unittest.TestCase):
    def test_failed_save_is_reported(self):
        # audit #11: a failed profile write after a calibration is said
        # clearly instead of aborting before the report
        r = runner(calibrate.Calibration, Kin(rows()))
        r.session = "20261205-230000"
        r.pc.run_warnings = []

        def fail(extra):
            raise RuntimeError("cannot write profile.json: disk full")
        r.pc.save_profile = fail
        saved, text = r.save_result()
        self.assertFalse(saved)
        self.assertIn("NOT SAVED", text)
        self.assertIn("disk full", r.pc.run_warnings[0])
        r.pc.save_profile = lambda extra: "/x/profile.json"
        self.assertEqual(r.save_result(), (True, "/x/profile.json"))


if __name__ == "__main__":
    unittest.main()
