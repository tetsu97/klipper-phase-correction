"""The calibration time estimate may only affect progress display."""
import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load
import test_merge_run as harness

eta = load("calibration_eta")


class History(unittest.TestCase):
    def test_bounded_median_and_key(self):
        history = []
        for i in range(10):
            timer = eta.CalibrationETA(history, "a")
            timer.mark("x", 10., i)
            history = timer.complete(history, 100.)
        self.assertEqual(len(history), 8)
        timer = eta.CalibrationETA(history, "a")
        self.assertEqual(timer.mark("x", 10., 33.), 92.)
        self.assertIsNone(timer.mark("x", 11., 0.))
        self.assertIsNone(timer.mark("y", 10., 0.))
        self.assertIsNone(eta.CalibrationETA(history, "b").mark("x", 10., 0.))

    def test_incomplete_or_invalid_clock(self):
        timer = eta.CalibrationETA([], "a")
        self.assertFalse(timer.complete([], 100.))
        timer.mark("x", 10., 80.)
        for t in (math.inf, math.nan, 0., 80., 79.):
            self.assertFalse(timer.complete([], t))


@unittest.skipIf(harness.np is None, "needs NumPy")
class Integration(unittest.TestCase):
    speeds = [10., 14.5, 20., 30., 40., 52., 64., 80., 100., 120.]

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = tmp.name
        self.pc = harness.Pc(tmp.name, [harness.X])
        self.logs = []
        self.pc.set_progress = lambda **x: self.logs.append(x)

    def new(self, name):
        cal = harness.make(self.folder, name, self.pc, (harness.X,))
        cal.gaps = False
        return cal

    def test_mode_and_plan_isolation(self):
        cal = self.new("a")
        plans = {harness.X: [(v, 1.) for v in self.speeds]}
        key = eta.plan_key(cal, plans)
        self.assertIsNotNone(key)
        for option in ("merge", "warm", "split", "axes3d", "joint_run"):
            a = self.new("b")
            setattr(a, option, True)
            self.assertIsNone(eta.plan_key(a, plans))
        for option in ("robust", "robust_h2", "robust_h2_verify",
                       "robust_adaptive", "robust_end", "robust_repair", "gaps", "accel"):
            a = self.new("b")
            setattr(a, option, 2)
            self.assertNotEqual(key, eta.plan_key(a, plans))
        self.assertIsNone(eta.plan_key(cal, {harness.X: plans[harness.X][:3]}))
        plans[harness.X][-1] = (120., .8)
        self.assertNotEqual(key, eta.plan_key(cal, plans))

    def test_repeat_and_abort(self):
        plan = {harness.X: self.speeds}
        a = self.new("a")
        harness.run(a, plan)
        self.assertTrue(self.logs)
        self.assertFalse(any("eta_source" in p for p in self.logs))
        self.assertEqual(len(self.pc._calibration_times), 1)
        self.logs.clear()
        b = self.new("b")
        harness.run(b, plan)
        self.assertTrue(any(p.get("eta_source") == "history" for p in self.logs))
        self.assertEqual(a.moves, b.moves)
        b.progress(harness.X, 10., 1, h2_stroke=1, h2_strokes=24)
        self.assertIsNone(self.logs[-1]["eta"])
        self.assertNotIn("eta_source", self.logs[-1])
        self.assertEqual(len(self.pc._calibration_times), 2)
        c = self.new("c")
        self.pc.stop_request = True
        with self.assertRaises(harness.Err):
            harness.run(c, plan)
        self.assertEqual(len(self.pc._calibration_times), 2)
