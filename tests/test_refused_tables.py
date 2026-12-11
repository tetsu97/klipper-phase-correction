# What a calibration keeps when its end goes wrong: tables outside the limits
# (one motor only), a failed way back of JOINT=1, and the "little
# improvement" rule of SPLIT=1 (audit of 11 Dec 2026).
#   python3 -m unittest tests/test_refused_tables.py
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
try:
    import numpy as np
except ImportError:
    np = None
if np is not None:
    import test_joint_calibrate as tj
    import test_merge_run as mr
    import test_split as ts


@unittest.skipIf(np is None, "numpy needed")
class OutsideTheLimits(mr.Base if np else unittest.TestCase):
    def test_other_motor_and_report_survive(self):
        old = self.first()
        cal = mr.make(self.d, "s2", old, gain=0.8)
        cal.gaps = False
        before = cal.pc.store.snapshot()
        real = cal.install

        def install(m, tables, saved):
            if m.name == mr.Y:      # two speeds 0.01 mm/s apart
                tables = dict(tables)
                tables[(1, 1)] = [(20.0, 0.001, 0.0), (20.01, 0.02, 0.0)]
            return real(m, tables, saved)
        cal.install = install
        mr.run(cal)
        after = cal.pc.store.snapshot()
        self.assertNotEqual(after[mr.X], before[mr.X])
        self.assertEqual(after[mr.Y], before[mr.Y])
        self.assertEqual(after[mr.X][1]["source"], "s2")
        self.assertTrue(mr.read(cal.pc, "s2"))
        text = "\n".join(cal.lines)
        self.assertIn("changes too fast with speed", text)
        self.assertNotIn("no usable point", text)

    def test_other_errors_still_roll_back(self):
        old = self.first()
        cal = mr.make(self.d, "s2", old, gain=0.8)
        cal.gaps = False
        before = cal.pc.store.snapshot()

        def install(m, tables, saved):
            raise mr.Err("something else")
        cal.install = install
        with self.assertRaises(mr.Err):
            mr.run(cal)
        self.assertEqual(cal.pc.store.snapshot(), before)


@unittest.skipIf(np is None, "numpy needed")
class JointEnd(mr.Base if np else unittest.TestCase):
    def joint(self):
        old = self.first()
        pc = old
        cal = mr.make(self.d, "j1", pc)
        cal.__class__ = tj.jc.JointCalibration
        pc.enabled = False
        cal.leaders, cal.given_speeds, cal.iterations = cal.names, None, 1
        cal.own_hs = cal.hs_of = lambda n: list(mr.HS)
        cal.plan_tests = lambda: [{"m": cal.motors[mr.X], "name": "X",
                                   "turning": [(mr.X, 1)],
                                   "center": (0, 0)}]
        cal.speeds_for = lambda *a: [(20.0, 10.0), (50.0, 10.0)]
        cal.check_measurable = cal.interp_check = lambda *a: None
        cal.progress_start = cal.check_stop = lambda *a: None
        cal.hold_rules = lambda n: ()
        for m in cal.motors.values():
            m.u = (1.0, 0.0, 0.0)
        cal.group_entry = lambda n: None
        cal.at_speed = lambda v, *a: ({((n, d), h): 0.01 + 0j
                                       for n in cal.names for d in (0, 1)
                                       for h in mr.HS}, [])
        cal.save_result = lambda: (True, "profile")
        cal.write_json = lambda *a: "report"
        return cal

    def test_done(self):
        cal = self.joint()
        cal.run()
        for n in cal.names:
            self.assertEqual(cal.pc.store.provenance[n]["source"], "j1")
        self.assertTrue(cal.pc.enabled)

    def test_failed_way_back(self):
        cal = self.joint()
        before = cal.pc.store.snapshot()

        def end():
            raise mr.Err("carriage")
        cal.end = end
        with self.assertRaises(mr.Err):
            cal.run()
        self.assertEqual(cal.pc.store.snapshot(), before)
        self.assertFalse(cal.pc.enabled)

    def test_failed_last_wait(self):
        cal = self.joint()
        before = cal.pc.store.snapshot()
        real, calls = cal.finish_joint, []

        def finish(*a):
            def on_idle(_):
                calls.append(1)
                if len(calls) == 2:     # the correction is on already
                    raise mr.Err("shutdown")
            cal.pc.on_idle = on_idle
            return real(*a)
        cal.finish_joint = finish
        with self.assertRaises(mr.Err):
            cal.run()
        self.assertEqual(cal.pc.store.snapshot(), before)
        self.assertFalse(cal.pc.enabled)

    def test_outside_the_limits(self):
        cal = self.joint()
        before = cal.pc.store.snapshot()
        cal.at_speed = lambda v, *a: ({((n, d), h): (
            0.001 if v == 20.0 else 0.03) + 0j for n in cal.names
            for d in (0, 1) for h in mr.HS}, [])
        cal.speeds_for = lambda *a: [(20.0, 10.0), (20.1, 10.0)]
        cal.run()
        self.assertEqual(cal.pc.store.snapshot(), before)
        self.assertIn("refused", "\n".join(cal.lines))


@unittest.skipIf(np is None, "numpy needed")
class SplitLittleImprovement(unittest.TestCase):
    """A corrected pair that keeps more than 3 um and half of its vibration:
    the fit missed (Phoenix MINI, 28 -> 17 um)."""

    def measure(self, left):
        plant = ts.unlike_plant()
        for h in ts.HS:
            plant.H0[h] *= 1500.0
            plant.H1[h] *= 1500.0
        real = plant.z

        def z(const):
            out, base = real(const), real({})
            # no set of corrections gets below 'left' of the vibration
            return {h: out[h] if abs(out[h]) > left * abs(base[h])
                    else left * base[h] for h in ts.HS}
        plant.z = z
        m, cal = ts.motor(), ts.make_cal(plant)
        sh = ts.split_calibrate.Shifter(cal, m)
        return ts.split_calibrate.Point(cal, m, sh, ts.V, 10.0).measure()

    def test_gate(self):
        for res in self.measure(0.7).values():
            for h, r in res.items():
                rest = math.hypot(*[ts.measure.displacement_um(
                    x, h, ts.V, ts.PERIOD) for x in r["resid"]])
                poor = rest > 3.0 * math.sqrt(2)    # 70 % is left of all
                self.assertEqual(r["ok"], not poor, (h, rest, r["why"]))
                if poor:
                    self.assertEqual((r["why"], r["use"]),
                                     ("little improvement", (False, False)))
            self.assertFalse(res[1]["ok"])
            self.assertTrue(res[4]["ok"])           # small: kept

    def test_good_points_stay(self):
        for res in self.measure(0.2).values():
            for h, r in res.items():
                self.assertTrue(r["ok"], (h, r["why"]))


if __name__ == "__main__":
    unittest.main()
