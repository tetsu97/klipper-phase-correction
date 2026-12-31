"""Offline-only four-way H2 search and paired stopping rules."""
import importlib.util
import itertools
import random
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools" / "phase_bench"))
if importlib.util.find_spec("numpy"):
    import direction_bench as bench


def pair(i, speed=100, value=.5):
    def row(arm, v):
        return dict(stepper="m", dir=1, speed=speed, rep=i, arm=arm,
                    disp_harm=v, disp_h={2: v}, noise_h={2: .001})
    return [row("candidate", value), row("base", 1.)]


@unittest.skipUnless(importlib.util.find_spec("numpy"), "needs NumPy")
class DirectionBench(unittest.TestCase):
    def test_blend_same_speed_only(self):
        old = dict(h=2, speed=100, c=[.008, 0.], G=[2., 0.], noise=1.)
        fresh = dict(c=.018j, G=1j, noise=1.)
        points = [(80., .01, 0.), (100., .008, 0.), (120., .02, 0.)]
        args = ([{}, old, {}], fresh, points)
        values = bench.four_choices(*args)
        self.assertAlmostEqual(values["interpolation"], .015)
        self.assertEqual(values["repeat"], fresh["c"])
        self.assertAlmostEqual(values["precision"], (.032 + .018j) / 5)
        fresh["noise"] = 0.
        self.assertNotIn("precision", bench.four_choices(*args))

    def test_prefix_rejection_implies_no_full_pass(self):
        # Exhaust the centre patterns (clear decrease, sub-threshold
        # decrease, increase). Both flanks improve in every pair.
        for pattern in itertools.product((.4, .97, 1.1), repeat=4):
            rows = []
            for i, value in enumerate(pattern):
                rows += pair(i, 90) + pair(i, value=value) + pair(i, 110)
            ev = bench.validation.evidence(rows, "m", [90, 100, 110], 1, [2], 2, 4)
            for adaptive in (False, True):
                if bench.stop_after(rows, 100, 2, [2], adaptive) < 24:
                    self.assertTrue(bench.validation.judge(ev, 2))
                    if adaptive:
                        self.assertFalse(bench.validation.promising(ev, 2))

    def test_eight_pair_boundary(self):
        rows = []
        for i in range(8):
            rows += pair(i, value=1.1 if i in (0, 4, 6) else .3)
        self.assertEqual(bench.stop_after(rows, 100, 2, [2], True), 14)
        self.assertIsNone(bench.stop_after(rows[:12], 100, 2, [2], True, prefix=True))
        self.assertEqual(bench.stop_after(pair(0, value=.98) + pair(1, value=.98),
                                          100, 2, [2], False, prefix=True), 4)

    def test_malformed_pairs(self):
        rows = pair(0) + pair(1)
        rows[-1]["dir"] = rows[-2]["dir"] = -1
        for seq in (rows, pair(0)[:1], pair(0)*2):
            with self.assertRaises(ValueError):
                bench.stop_after(seq, 100, 2, [2], False)

    def test_stroke_cost_and_restoration(self):
        old = bench.robust.recheck
        original = bench.run(262144, "asymmetric", "h2")
        fast = bench.run(262144, "asymmetric", "fast")
        self.assertEqual(original["total"], fast["total"])
        self.assertLess(fast["strokes"], original["strokes"])
        for policy in bench.POLICIES:
            self.assertEqual(bench.run(262150, "coupled", policy)["state"], "rollback")
        self.assertIs(old, bench.robust.recheck)
        self.assertIs(bench.ORIGINAL, bench.candidates.choices)

    def test_late_drift_last_check_only(self):
        rows = bench.batch((295101, "coupled", bench.DRIFT))
        results = {r["policy"]: r for r in rows}
        for name in ("four_adaptive", "repeat_adaptive"):
            self.assertEqual(results[name]["total"], results[name+"_last"]["total"])
        self.assertIs(bench.STROKE, bench.plant.Plant.stroke)

    def test_priority_does_not_change_rng_consumption_or_arm_order(self):
        old = [(v, .01, 0.) for v in (90, 100, 110)]
        new = [(90, .02, 0.), (100, .01, 0.), (110, .015, 0.)]
        normal, trial = random.Random(12), random.Random(12)
        priority = bench.PriorityOrder(trial, {1: old}, {1: new}, 1)
        speeds = [90, 100, 110]
        normal.shuffle(speeds[:])
        priority.shuffle(speeds)
        self.assertEqual(speeds, [100, 110, 90])
        for _ in speeds:
            a = ["base", "candidate"]
            b = a[:]
            normal.shuffle(a)
            priority.shuffle(b)
            self.assertEqual(a, b)
        self.assertEqual(normal.getstate(), trial.getstate())

    def test_order_last_check_keeps_acceptance(self):
        runs = bench.batch((335877, "asymmetric", bench.ORDER))
        self.assertEqual(len(runs), 15)
        by_name = {r["policy"]: r for r in runs}
        for name in ("h2", "four_adaptive", "repeat_adaptive"):
            for key in ("selections", "total"):
                self.assertEqual(by_name[name][key], by_name[name+"_last"][key])
        self.assertIs(bench.STROKE, bench.plant.Plant.stroke)
