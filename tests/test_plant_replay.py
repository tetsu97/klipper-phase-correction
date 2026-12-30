"""Synthetic calibration harness and file-only low-speed experiments."""
import importlib.util
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools' / 'phase_bench'))
import plant_policies as policies
import plant_replay as plant


class LowKnot(unittest.TestCase):
    def test_short_arc_and_missing_low(self):
        points = [(20, .010, 3.13), (30, .011, 3.16), (40, .011, 3.15)]
        candidate = policies.low_knot(points, "predict")
        self.assertNotEqual(candidate[0], points[0])
        self.assertLess(abs(candidate[0][2] - math.pi), .04)
        self.assertEqual(candidate[1:], points[1:])
        self.assertEqual(points[0][1], .010)
        for inactive in [points[:2], [(10, .01, 1.)] + points,
                         [(20, 0, 0)] + points[1:],
                         [(20, .01, .1)] + points[1:]]:
            self.assertEqual(policies.low_knot(inactive, "predict"), inactive)


@unittest.skipUnless(importlib.util.find_spec("numpy"), "needs NumPy")
class Plant(unittest.TestCase):
    def test_deterministic(self):
        for i in range(len(plant.KINDS)):
            point = plant.simulate(i)
            self.assertEqual(point, plant.simulate(i))
            self.assertEqual(point["state"], "rollback" if point["kind"] == "loss" else "ok")

    def test_low_does_not_change_other_order(self):
        before = plant.simulate(1)
        for mode in ("predict", "fade"):
            after = plant.simulate(1, mode)
            self.assertEqual(before["mid"], after["mid"])
            self.assertEqual(before["strokes"], after["strokes"])


class Dense(unittest.TestCase):
    def test_blind_selection(self):
        rows = [dict(speed=v, dir=1, h=2, ok=True, c=[.01, 0],
                     d=[12, 0], G=[100 if v == 80 else 900, 0], noise=.1)
                for v in (80, 90, 100, 110, 120)]
        self.assertEqual(policies.h2_midpoint(rows), 90.)
        rows[1]["c"] = [.8, 0]
        self.assertEqual(policies.h2_midpoint(rows), 90.)
        rows[0]["ok"] = False
        self.assertIsNone(policies.h2_midpoint(rows))

    @unittest.skipUnless(importlib.util.find_spec("numpy"), "needs NumPy")
    def test_preserve_low_band(self):
        before = plant.simulate(4)
        for policy in ("risk", "blend", "dense"):
            after = plant.simulate(4, policy)
            self.assertEqual(before["low"], after["low"])


@unittest.skipUnless(importlib.util.find_spec("numpy"), "needs NumPy")
class Budget(unittest.TestCase):
    def test_budget_and_loss(self):
        for seed in (57344, 57345, 57348, 57350):
            base = plant.simulate(seed)
            for pct in (5, 10, 20):
                case = plant.simulate(seed, "budget%d" % pct)
                self.assertEqual(case["state"], base["state"])
                self.assertLessEqual(case["cost"], base["cost"] * (1+pct/100.) + 1.e-7)
                if case["state"] == "ok":
                    self.assertLessEqual(case["changes"], case["attempted"])
                    self.assertLessEqual(case["attempted"], 4)
                else:
                    self.assertEqual(case["strokes"], base["strokes"])

    def test_accept_multiple_and_replay(self):
        trial = plant.simulate(57344, "budget20")
        self.assertEqual(trial, plant.simulate(57344, "budget20"))
        self.assertEqual(trial["changes"], 2)
        self.assertLess(trial["total"], plant.simulate(57344)["total"])

    def test_overlap_per_direction(self):
        from unittest.mock import patch
        import plant_budget
        # The second window overlaps the first. The opposite sign is independent.
        windows = [(1., sign, 1, v-10, v, v+10, .01j)
                   for sign, v in ((1, 30), (1, 40), (-1, 40))]
        with patch.object(plant_budget, "priority", return_value=windows), \
                patch.object(plant_budget, "validate", return_value=True) as validate:
            result = plant.simulate(57344, "budget20")
            self.assertEqual(result["attempted"], 2)
            self.assertEqual([x[0][5] for x in validate.call_args_list], [1, -1])

    def test_grid_is_read_only(self):
        import plant_grid
        grid = {}
        self.assertEqual(plant.simulate(1, "risk", grid), plant.simulate(1, "risk"))
        self.assertEqual(len(grid), 282)
        self.assertEqual(plant_grid.pair((1, "base"))[2:5], (1., 1., 0.))

    def test_selective_h2(self):
        for seed in (1, 4, 5):
            before = plant.simulate(seed)
            full = plant.simulate(seed, "risk")
            selective = plant.simulate(seed, "risk_h2")
            self.assertEqual(full["cost"], selective["cost"])
            self.assertEqual(full["mid"], selective["mid"])
            self.assertEqual(before["low"], selective["low"])
            for p in ("first_h2", "last_h2", "both_h2"):
                self.assertEqual(before["low"], plant.simulate(seed, p)["low"])
