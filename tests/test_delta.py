"""Linear delta (delta.py): one tower at a time along an arc, on the
geometry of a 300 mm printer.  The whole calibration on real klippy
kinematics runs in tests/run_delta.sh.

    python -m unittest discover tests
"""
import math
import os
import subprocess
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
    delta, measure = load("delta", "measure")

R, ARM = 163.0, 345.0
TOWERS = {n: (R * math.cos(math.radians(a)), R * math.sin(math.radians(a)))
          for n, a in (("stepper_a", 209.7), ("stepper_b", 329.8),
                       ("stepper_c", 90.0))}


class Stepper:
    def __init__(self, name):
        self.name, self.tower = name, TOWERS[name]

    def get_name(self):
        return self.name

    def calc_position_from_coord(self, c):
        dx, dy = c[0] - self.tower[0], c[1] - self.tower[1]
        return c[2] + math.sqrt(ARM ** 2 - dx * dx - dy * dy)


class Rail:
    def __init__(self, name):
        self.st = Stepper(name)

    def get_name(self):
        return self.st.name

    def get_steppers(self):
        return [self.st]


class DeltaKinematics:
    """The parts of klippy's class of this name that are used."""

    def __init__(self):
        self.rails = [Rail(n) for n in TOWERS]
        self.limit_xy2 = 7.0

    def get_steppers(self):
        return [r.st for r in self.rails]

    def get_status(self, t):
        return {"cone_start_z": 374.9}

    def calc_position(self, h):
        p1, p2, p3 = (np.array([*TOWERS[n], h[n]]) for n in TOWERS)
        ex = (p2 - p1) / np.linalg.norm(p2 - p1)
        i = ex @ (p3 - p1)
        ey = p3 - p1 - i * ex
        ey = ey / np.linalg.norm(ey)
        d, j = np.linalg.norm(p2 - p1), ey @ (p3 - p1)
        x = d / 2.0
        y = (i * i + j * j - 2.0 * i * x) / (2.0 * j)
        z2 = ARM ** 2 - x * x - y * y
        if z2 < 0:
            raise ValueError("math domain error")
        return list(p1 + ex * x + ey * y - np.cross(ex, ey) * math.sqrt(z2))

    def check_move(self, move):
        if math.hypot(*move.end_pos[:2]) > 150.0:
            raise RuntimeError("Move out of range")
        self.limit_xy2 = 1.0
        if move.axes_d[2]:
            r = move.move_d / abs(move.axes_d[2])
            move.limit_speed(700.0 * r, 1500.0 * r)


class Move:
    def __init__(self, toolhead, start, end, speed):
        self.end_pos = tuple(end)
        self.axes_d = [b - a for a, b in zip(start, end)]
        self.move_d = math.sqrt(sum(d * d for d in self.axes_d[:3]))
        self.accel, self.max_cruise_v2 = 20000.0, speed ** 2

    def limit_speed(self, v, a):
        self.max_cruise_v2 = min(self.max_cruise_v2, v * v)
        self.accel = min(self.accel, a)


class Toolhead:
    def __init__(self):
        self.kin, self.moves = DeltaKinematics(), []

    def get_kinematics(self):
        return self.kin

    def get_position(self):
        return [0.0, 0.0, 400.0, 0.0]

    def manual_move(self, pos, speed):
        self.moves.append((list(pos), speed))


class Gcmd:
    error = RuntimeError

    def __init__(self, **params):
        self.params = params

    def get_float(self, k, default=None):
        return self.params.get(k, default)


class Pc:
    harmonics = [1, 2, 4, 8]


def runner(point=None, **params):
    r = measure.Runner.__new__(measure.Runner)
    r.gcmd, r.toolhead, r.pc = Gcmd(**params), Toolhead(), Pc()
    r.cfg = {"margin": 10.0, "center": None, "z_height": None}
    r.limits = ([-150.0, -150.0, -5.0], [150.0, 150.0, 416.0])
    r.delta = True
    r.groups = [[n] for n in TOWERS]
    r.machine_accel, r.machine_velocity = 20000.0, 1000.0
    r.max_speed, r.accel, r.travel_speed = 250.0, 4000.0, 150.0
    r.now = lambda: 0.0

    class P:
        @staticmethod
        def lookup_object(name, default=None):
            if point is None:
                return default
            return type("RT", (), {"probe_points": [point]})
    r.printer = P
    return r


def motor(r, name="stepper_c"):
    class St:
        def period(self):
            return 0.81
    r.center, r.z = r._center_z()
    kin = r.toolhead.kin
    m = measure.Motor(name, St(), measure.motor_vector(kin, name, r.center),
                      "chip", None)
    m.center, m.limits = r.center, r.limits
    m.arc = delta.Arc(kin, name, r.center)
    m.reach = r._reach(m.arc)
    m.vlim, alim, _ = r.kin_limits(m)
    m.accel = min(r.accel, alim / m.un)
    return m


@unittest.skipIf(np is None, "numpy not installed")
class Path(unittest.TestCase):
    def test_only_the_linear_delta(self):
        self.assertTrue(delta.is_delta(DeltaKinematics()))
        for n in ("RotaryDeltaKinematics", "DeltesianKinematics",
                  "CoreXYKinematics"):
            kin = type(n, (DeltaKinematics,), {})()
            self.assertFalse(delta.is_delta(kin), n)

    def test_one_tower_moves(self):
        kin = DeltaKinematics()
        for name in TOWERS:
            arc = delta.Arc(kin, name, [20.0, -10.0, 60.0])
            np.testing.assert_allclose(arc.at(0), [20.0, -10.0, 60.0],
                                       atol=1e-9)
            for s in (-80.0, 35.0):
                p = arc.at(s)
                for st in kin.get_steppers():
                    self.assertAlmostEqual(
                        st.calc_position_from_coord(p) - arc.heights[st.name],
                        s if st.name == name else 0.0, places=6)

    def test_direction(self):
        u = measure.motor_vector(DeltaKinematics(), "stepper_c",
                                 [0.0, 0.0, 50.0])
        self.assertAlmostEqual(u[1], 1.244, places=2)    # towards its tower
        self.assertAlmostEqual(u[2], 1.0 / 3.0, places=2)
        with self.assertRaises(ValueError):
            measure.motor_vector(DeltaKinematics(), "extruder", [0, 0, 50.0])

    def test_pieces(self):
        kin = DeltaKinematics()
        arc = delta.Arc(kin, "stepper_a", [0.0, 0.0, 60.0])
        rows = delta.pieces(arc, -20.0, 20.0, 0.3)
        self.assertAlmostEqual(sum(t for _, _, t in rows), 40.0)
        np.testing.assert_allclose(rows[-1][0], arc.at(20.0))
        prev = arc.at(-20.0)
        for p, dist, travel in rows:
            self.assertAlmostEqual(dist, np.linalg.norm(p - prev))
            # half way along the straight piece the held towers are still
            mid = (p + prev) / 2.0
            for st in kin.get_steppers():
                if st.name != "stepper_a":
                    self.assertLess(abs(st.calc_position_from_coord(mid)
                                        - arc.heights[st.name]), 1e-3)
            prev = p

    def test_path_cache_preserves_direction_and_partial_segments(self):
        arc = delta.Arc(DeltaKinematics(), "stepper_a", [0., 0., 60.])
        for a, b, speed, orders in [(-8., 7., 60., [1, 2]),
                                     (7., -8., 60., [1, 2])] * 2 + [
                (-8., 7., 60., [1, 4]), (-8., 7., 90., [1, 4]),
                (-8., 7.1, 90., [1, 4])]:
            seg = delta.segment(speed, .81, orders)
            expected = delta.pieces(arc, a, b, seg)
            path = arc.stroke_path(a, b, speed, .81, orders)
            self.assertIs(path, arc.stroke_path(a, b, speed, .81, orders))
            self.assertEqual(len(expected), len(path))
            for (p, d, t), (q, e, u) in zip(path, expected):
                np.testing.assert_array_equal(p, q)
                self.assertEqual((d, t), (e, u))
        self.assertEqual(len(arc._paths), 2)

    def test_path_cache_period_and_size_limit(self):
        arc = delta.Arc(DeltaKinematics(), "stepper_a", [0., 0., 60.])
        a = arc.stroke_path(-5., 5., 25., .8, [1])
        b = arc.stroke_path(-5., 5., 25., .4, [1])
        self.assertIsNot(a, b)
        from unittest.mock import patch
        with patch.object(delta, "pieces", return_value=[None] * 1025) as f:
            for _ in range(2):
                arc.stroke_path(5., -5., 25., .4, [1])
            self.assertEqual(f.call_count, 2)

    def test_segments_miss_the_orders(self):
        for v in (5.0, 20.0, 50.0, 100.0, 150.0, 190.0, 280.0):
            orders = [o for o in (1, 2, 4, 8) + measure.NOISE_ORDERS
                      if o * v / 0.81 <= 1200.0]
            seg = delta.segment(v, 0.81, orders)
            self.assertLessEqual(v / seg, delta.SEG_RATE + 1e-6)
            q = 0.81 / seg
            near = min(abs(n * q - o) for o in orders for n in range(1, 40))
            self.assertGreater(near, 0.1, "%g mm/s" % v)


@unittest.skipIf(np is None, "numpy not installed")
class Run(unittest.TestCase):
    def test_stops_at_every_segment(self):
        r = runner()
        r.pc.check_not_printing = lambda *a, **kw: None
        r.toolhead.get_status = lambda t: dict(
            homed_axes="xyz", square_corner_velocity=0.0)
        with self.assertRaisesRegex(RuntimeError, "square_corner_velocity"):
            r.check_ready()
        self.assertEqual(r.toolhead.moves, [])

    def test_planar_comparisons_refused(self):
        from test_homing_mute import plugin_module
        cls = plugin_module().PhaseCorrection
        pc = cls.__new__(cls)
        pc.kinematics_name = "delta"
        for tool in pc.vibration_tools().values():
            self.assertFalse(tool["ok"])
        for cmd in (pc.cmd_SHAKETUNE, pc.cmd_WOBBLESCOPE):
            with self.assertRaisesRegex(RuntimeError, "PHASE_CORRECTION_VERIFY"):
                cmd(Gcmd())

    def test_raw_replay(self):
        sys.path.insert(0, os.path.join(os.path.dirname(__file__), "../tools"))
        try:
            import raw_lockin
        finally:
            sys.path.pop(0)
        t = np.arange(3200) / 3200.
        th = 2 * np.pi * 100 * t
        for u in (motor(runner()).u, [0.5, -0.5], [1., 0., 0.]):
            n = np.zeros(3)
            n[:len(u)] = u
            n /= np.linalg.norm(n)
            a = np.outer(np.cos(th), n) * (2 * np.pi * 100)**2 / 1000.
            replay = raw_lockin.analyse(
                dict(speed=81., period_mm=0.81, u=u),
                dict(t=t, theta=th, pos=t * 81., acc=a), [1])
            self.assertAlmostEqual(replay["along"], 1.)
            self.assertAlmostEqual(replay["z"], 0.)
            self.assertAlmostEqual(replay["across"], 0.)
            # A large linear trend leaks into a rectangular lock-in.
            tilted = dict(t=t, theta=th, pos=t*81., acc=a+np.outer(t, n)*1e5)
            cap = dict(speed=81., period_mm=.81, u=u)
            legacy = raw_lockin.analyse(cap, tilted, [1])
            filtered = raw_lockin.analyse(cap, tilted, [1], plugin_lockin=True)
            self.assertEqual(filtered["noise"], legacy["noise"])
            self.assertGreater(legacy["along"], 1.1)
            self.assertAlmostEqual(filtered["along"], 1., places=4)

    def test_low_frequency_raw_replay(self):
        sys.path.insert(0, os.path.join(os.path.dirname(__file__), "../tools"))
        try:
            import raw_lockin
        finally:
            sys.path.pop(0)
        t = np.arange(3200)/3200.
        th = 2*np.pi*25*t
        # The nearby 29 Hz tone leaks into a rectangular 0.8 s window.
        sig = (np.cos(th) + 2*np.cos(2*np.pi*29*t)) * (2*np.pi*25)**2/1000.
        r = dict(t=t, theta=th, pos=t*20., acc=np.outer(sig, [1., 0., 0.]))
        cap = dict(speed=20., period_mm=.8, u=[1., 0.])
        legacy = raw_lockin.analyse(cap, r, [1])
        filtered = raw_lockin.analyse(cap, r, [1], plugin_lockin=True)
        self.assertGreater(abs(legacy["along"]-1.), .03)
        self.assertLess(abs(filtered["along"]-1.), .02)

    def test_height(self):
        self.assertAlmostEqual(runner([0.0, 0.0, 50.0])._center_z()[1], 50.0)
        z = runner()._center_z()[1]          # 20 would dip below the clearance
        self.assertTrue(20.0 < z < 25.0, z)
        self.assertIsInstance(z, float)
        self.assertEqual(runner(Z_HEIGHT=100.0)._center_z()[1], 100.0)
        with self.assertRaisesRegex(RuntimeError, "Z_HEIGHT"):
            runner(Z_HEIGHT=5.0)._center_z()

    def test_invalid_motion(self):
        for v in (float("nan"), float("inf"), 0.):
            r = runner()
            self.assertIsNone(r.plan(motor(r), v)[0])
        for r in (runner(CENTER_X=float("nan"), CENTER_Y=0.),
                  runner([0., 0., float("nan")])):
            with self.assertRaisesRegex(RuntimeError, "finite"):
                r._center_z()
        r = runner()
        r.limits[1][2] = 8.
        with self.assertRaisesRegex(RuntimeError, "no room"):
            r._center_z()

    def test_round_bed(self):
        # inside the square of the axis limits, outside the round bed
        with self.assertRaisesRegex(RuntimeError, "radius"):
            runner(CENTER_X=110.0, CENTER_Y=110.0)._center_z()

    def test_strokes_stay_inside(self):
        for name in TOWERS:
            r = runner([15.0, 25.0, 30.0])
            m = motor(r, name)
            for v in (10.0, 60.0, 120.0):
                span, why = r.plan(m, v)
                self.assertIsNotNone(span, why)
                r.toolhead.moves.clear()
                r.stroke(m, -span / 2.0, span / 2.0, v)
                for p, speed in r.toolhead.moves:
                    self.assertLessEqual(math.hypot(p[0], p[1]), 140.0)
                    self.assertGreaterEqual(p[2], delta.Z_CLEAR)
                    self.assertLessEqual(speed, r.max_speed + 1e-6)

    def test_limits(self):
        r = runner([0.0, 0.0, 50.0])
        m = motor(r)
        # max_z_accel limits the toolhead where the arc is steepest
        self.assertTrue(1500.0 < m.accel * m.un < 1500.0 * 3.0)
        self.assertEqual(r.toolhead.kin.limit_xy2, -1.0)   # no stale cache
        self.assertIsNone(r.plan(m, 230.0)[0])

    def test_response_and_axes(self):
        u = np.array([0.0, 1.2, 0.33])
        n = u / np.linalg.norm(u)
        e = measure.response_axis(None, 5.0 * n * np.exp(0.7j), u)
        self.assertAlmostEqual(measure.project(3.0 * n, e), 3.0)
        th = np.linspace(0.0, 40.0 * math.pi, 8000, endpoint=False)
        out = measure.axes_lockin(np.outer(np.cos(th), 100.0 * n), th, u,
                                  [1], 50.0, 0.81, 1200.0)
        self.assertGreater(out["along"], 0.5)
        self.assertLess(out["across"] + out["z"], 1e-6)


class Simulation(unittest.TestCase):
    def test_failure_and_parent_preserved(self):
        script = os.path.join(os.path.dirname(__file__), "run_delta.sh")
        with tempfile.TemporaryDirectory() as root:
            a = os.path.join(root, "firmware")
            os.makedirs(os.path.join(a, "klippy", "extras"))
            w = os.path.join(root, "work")
            os.mkdir(w)
            marker = os.path.join(w, "keep")
            open(marker, "w").close()
            # Exit zero and actually create the log. Otherwise sed can fail
            # before the script checks that the simulation measured motion.
            fake = os.path.join(root, "fake-klippy")
            with open(fake, "w") as f:
                f.write('#!/bin/bash\necho "DELTA_SIM strokes 3" > "${@: -1}"\n')
            os.chmod(fake, 0o700)
            for py in ("/usr/bin/false", fake):
                result = subprocess.run(
                    ["bash", script], env=dict(os.environ, A=a, W=w, PY=py),
                    capture_output=True)
                self.assertNotEqual(result.returncode, 0)
                if py == fake:
                    self.assertIn(b"produced no measured strokes", result.stderr)
                self.assertTrue(os.path.exists(marker))
            self.assertEqual(len(os.listdir(w)), 3)


if __name__ == "__main__":
    unittest.main()
