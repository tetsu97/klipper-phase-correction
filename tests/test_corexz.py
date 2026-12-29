"""Standard CoreXZ motor isolation and calibration travel limits."""
import os
import sys
import unittest
from types import SimpleNamespace as Stub
from unittest.mock import Mock

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load  # noqa: E402
from test_homing_mute import plugin_module  # noqa: E402

corexz = load("corexz")
try:
    import numpy as np
except ImportError:
    np = None

if np is not None:
    measure = load("measure")


class CoreXZKinematics:
    def __init__(self):
        self.steppers = [Stub(get_name=lambda n=n: "stepper_" + n,
                              get_trapq=lambda: True,
                              calc_position_from_coord=f)
                         for n, f in zip("xyz", (
                             lambda c: c[0] + c[2], lambda c: c[1],
                             lambda c: c[0] - c[2]))]

    def get_steppers(self):
        return self.steppers


class CoreXZChecks(unittest.TestCase):
    def test_bounds_and_default_height(self):
        self.assertEqual(corexz.z_range(-5, 210, 0), (10, 200))
        bounds = corexz.z_range(2, 200, 15)
        self.assertEqual(bounds, (17, 185))
        self.assertEqual(corexz.height(bounds, None), 101.)
        for invalid in (float("nan"), 17, 185, 0, 200):
            with self.assertRaises(ValueError):
                corexz.height(bounds, invalid)
        for limits in ((0, 20, 1), (-2, 200, 100), (0, float("inf"), 10)):
            with self.assertRaises(ValueError):
                corexz.z_range(*limits)

    def test_chip_roles_and_ambiguity(self):
        head = dict(chip="adxl345 head", source="printer.cfg", found=True)
        sensors = dict(stepper_x=head, stepper_z=head)
        corexz.check_sensors(sensors)
        sensors["stepper_y"] = head
        with self.assertRaisesRegex(ValueError, "bed accelerometer"):
            corexz.check_sensors(sensors)
        sensors["stepper_y"] = dict(head, chip="adxl345 bed")
        corexz.check_sensors(sensors)
        sensors["stepper_z"] = dict(head, source=(
            "first accelerometer in the config, also present: adxl345 bed"))
        with self.assertRaisesRegex(ValueError, "stepper_z"):
            corexz.check_sensors(sensors)

    def test_modes_blocked_before_motion(self):
        cls = plugin_module().PhaseCorrection
        pc = cls.__new__(cls)
        pc.kinematics_name = "corexz"
        for mode, params in (("joint_calibrate", {}), ("direct_test", {}),
                             ("lut_calibrate", {}), ("trim", {}),
                             ("calibrate", {"SPLIT": 1}),
                             ("verify", {"MOVES": 1}),
                             ("verify", {"ARMS": "off,LUT:4=0.1"})):
            cmd = Stub(get=params.get, get_int=params.get, error=ValueError)
            with self.assertRaisesRegex(ValueError, "CoreXZ beta"):
                pc._measure(cmd, mode, "unused")
        with self.assertRaisesRegex(ValueError, "CoreXZ beta"):
            pc.cmd_WOBBLESCOPE(cmd)

    def test_extra_rail_refused(self):
        kin = CoreXZKinematics()
        kin.steppers.append(Stub(get_name=lambda: "stepper_z1"))
        with self.assertRaisesRegex(ValueError, "standard corexz"):
            corexz.layout(kin)


@unittest.skipIf(np is None, "numpy needed")
class CoreXZStrokes(unittest.TestCase):
    def setUp(self):
        self.r = r = measure.Runner.__new__(measure.Runner)
        r.xz = True
        r.gcmd = Stub(error=ValueError)
        r.max_speed = r.machine_velocity = 200.
        r.machine_accel = 1000.
        r.cfg = {"margin": 10.}
        r.limits = ([0., 0., -3.], [250., 250., 250.])
        r.z_bounds = (10., 240.)
        r.center = np.array([125., 125., 20.])
        self.kin = CoreXZKinematics()

    def motor(self, name):
        u = measure.motor_vector(self.kin, name, self.r.center, xz=True)
        m = measure.Motor(name, Stub(period=lambda: .8), u, "chip", None)
        m.center = self.r.center
        m.accel = 1000.
        return m

    def test_only_explicit_corexz_allows_z(self):
        with self.assertRaisesRegex(ValueError, "moves Z"):
            measure.motor_vector(self.kin, "stepper_x", self.r.center)
        self.kin.steppers[2].calc_position_from_coord = lambda c: c[2]
        with self.assertRaisesRegex(ValueError, "unexpected CoreXZ"):
            self.motor("stepper_z")

    def test_endpoints_and_isolation(self):
        for name in corexz.DIRECTIONS:
            m = self.motor(name)
            length, why = self.r.plan(m, 80.)
            self.assertIsNone(why)
            for s in (-length / 2., length / 2.):
                end = self.r.motor_point(m, s)
                self.assertTrue(10. <= end[2] <= 240.)
                for st in self.kin.steppers:
                    f = st.calc_position_from_coord
                    self.assertAlmostEqual(f(end) - f(m.center),
                                           s if st.get_name() == name else 0.)

    def test_near_both_edges(self):
        m = self.motor("stepper_z")
        for z in (11., 239.):
            self.r.center[2] = z
            self.assertIn("CoreXZ travel", self.r.plan(m, 40.)[1])
            with self.assertRaisesRegex(ValueError, "outside travel"):
                self.r.motor_point(m, 50. if z == 11. else -50.)

    def test_robust_midpoints_respect_z_travel(self):
        candidates = load("robust_candidates")
        q = dict(h=2, dir=1, speed=120., neighbours=[100., 138.], trigger="endpoint")
        for name in ("stepper_x", "stepper_z"):
            m = self.motor(name)
            for z in (11., 239.):
                self.r.center[2] = z
                plan, why = candidates.plan(
                    self.r, m, {(2, 1): [(100., .01, 0)]}, q, [1, 2, 4])
                self.assertIsNone(plan)
                self.assertIn("cannot plan", why)

    def test_limit_in_both_directions(self):
        m = self.motor("stepper_x")
        self.r._move_limits = Mock(side_effect=[(80., 500.), (70., 700.)])
        m.vlim, a, limited = self.r.kin_limits(m)
        self.assertEqual((m.vlim, a, limited), (70., 500., True))
        self.assertEqual([call.args[1][2] for call in
                          self.r._move_limits.call_args_list], [19.5, 20.5])
        self.assertIsNone(self.r.plan(m, 100.)[0])

    def test_unavailable_limits_do_not_fall_back_to_xy(self):
        m = self.motor("stepper_x")
        for bad in (RuntimeError("not homed"), (0., 10.), (20., float("nan"))):
            self.r._move_limits = Mock(side_effect=[(80., 100.), bad])
            with self.assertRaisesRegex(ValueError, "cannot check"):
                self.r.kin_limits(m)
