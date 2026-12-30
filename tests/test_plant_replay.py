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
