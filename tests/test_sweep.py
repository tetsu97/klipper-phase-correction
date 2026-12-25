"""VERIFY SWEEP=: speed list, per-harmonic curves, calibration knots and
the largest residuals between them.

    python -m unittest discover tests
"""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load  # noqa: E402

try:
    import importlib.util
    verify = load("verify") if importlib.util.find_spec("numpy") else None
except ImportError:
    verify = None


class GCmd:
    def __init__(self, **p):
        self.p = p

    def get(self, k, d=None):
        return self.p.get(k, d)

    def error(self, m):
        return ValueError(m)


class M:
    period = 0.8


@unittest.skipIf(verify is None, "numpy needed")
class Sweep(unittest.TestCase):
    V = verify.Verification if verify else None

    def test_parse(self):
        self.assertIsNone(self.V.parse_sweep(GCmd()))
        self.assertEqual(self.V.parse_sweep(GCmd(SWEEP="1"))[0], "fe")
        self.assertEqual(self.V.parse_sweep(GCmd(SWEEP="10:20:5")),
                         ("mm", 10.0, 20.0, 5.0))
        for bad in ("20:10:1", "1:2", "a:b:c", "1:500:1"):
            with self.assertRaises(ValueError):
                self.V.parse_sweep(GCmd(SWEEP=bad))

    def test_resolution(self):
        v = self.V.__new__(self.V)
        for raw in ("0.001:1:0.1", "10:10.01:0.001"):
            v.gcmd = GCmd(SWEEP=raw)
            v.sweep = v.parse_sweep(v.gcmd)
            with self.assertRaisesRegex(ValueError, "0.01"):
                v.sweep_speeds(M())

    def test_default_speeds(self):
        v = self.V.__new__(self.V)
        v.sweep = self.V.parse_sweep(GCmd(SWEEP="1"))
        s = v.sweep_speeds(M())
        self.assertEqual((s[0], s[-1], s[1] - s[0], len(s)),
                         (16.0, 120.0, 2.0, 53))

    def test_curves_knots_top(self):
        hs, speeds = [1, 2], [100.0, 102.0, 104.0, 106.0]
        rows = []
        for arm, scale in (("off", 1.0), ("on", 0.2)):
            for v in speeds:
                # H2 residual peaks at 104 (a resonance between knots)
                h2 = 1.0 + (2.0 if v == 104.0 else 0.0)
                for d in (1, -1):
                    rows.append({"stepper": "x", "arm": arm, "speed": v,
                                 "dir": d, "out_of_band": [],
                                 "disp_h": {1: 0.1 * scale,
                                            2: h2 * scale + 0.01 * d}})
        cur = verify.sweep_curves(rows, "x", speeds, hs, ["off", "on"])
        self.assertAlmostEqual(cur["arms"]["on"]["2"][2], 0.6)
        self.assertAlmostEqual(cur["arms"]["off"]["1"][0], 0.1)
        tables = {1: {2: [[80.0, 0.01, 0.0], [120.0, 0.02, 1.0]],
                      1: [[0.0, 0.0, 0.0]]}, 0: {2: [[150.0, 0.01, 0]]}}
        cur["knots"] = verify.table_knots(tables)
        self.assertEqual(cur["knots"], [80.0, 120.0, 150.0])
        top = verify.top_residuals(cur, "off", "on")
        self.assertEqual((top[0]["speed"], top[0]["h"]), (104.0, 2))
        self.assertEqual(top[0]["between"], (80.0, 120.0))
        self.assertAlmostEqual(top[0]["off"], 3.0)


    def test_worse_harmonics(self):
        rows = []
        # Phoenix pair a after a bad restart (5. 12. 2026), 3 repeats x 2
        # directions: H1 raised by the correction, H2 lowered
        for arm, h1, h2 in (("off", [0.6, 0.7, 0.5, 0.65, 0.7, 0.6],
                             [15.0] * 6),
                            ("on", [1.2, 1.3, 1.1, 1.25, 1.3, 1.3],
                             [0.9] * 6)):
            for i in range(6):
                rows.append({"stepper": "a", "arm": arm, "speed": 20.0,
                             "dir": 1 if i % 2 else -1, "out_of_band": [],
                             "disp_h": {1: h1[i], 2: h2[i]}})
        w = verify.worse_harmonics(rows, "a", [20.0], [1, 2], "off", "on")
        self.assertEqual([(c["speed"], c["h"]) for c in w], [(20.0, 1)])
        # small absolute change: not flagged
        for r in rows:
            r["disp_h"][1] *= 0.1
        self.assertEqual(verify.worse_harmonics(rows, "a", [20.0], [1, 2],
                                                "off", "on"), [])

    def test_unreadable_cells(self):
        # H1 at 10 mm/s under the lock-in noise, H2 well above it
        rows = []
        for arm in ("off", "on"):
            for i in range(4):
                rows.append({"stepper": "a", "arm": arm, "speed": 10.0,
                             "dir": 1 if i % 2 else -1, "out_of_band": [],
                             "disp_h": {1: 2.0 + i, 2: 3.0},
                             "noise_h": {1: 3.0, 2: 0.2}})
        u = verify.unreadable(rows, "a", [10.0], [1, 2], "off")
        self.assertEqual([(c["speed"], c["h"]) for c in u], [(10.0, 1)])
        # reports before 0.13.1 have no noise: nothing flagged
        for r in rows:
            del r["noise_h"]
        self.assertEqual(verify.unreadable(rows, "a", [10.0], [1, 2], "off"),
                         [])


@unittest.skipIf(verify is None, "numpy not installed")
class CalibratedRange(unittest.TestCase):
    def test_range_and_outside(self):
        # Discord 8. 12. 2026: tables from 150-233 mm/s, verified at 5-140
        t = {0: {1: [(130.43, 0.0, .1), (150, .02, .1), (233, .01, .2),
                     (251.85, 0.0, .2)], 2: [], 4: []},
             1: {1: [(150, .02, .1)], 2: [], 4: []}}
        rng = verify.calibrated_range(t)
        self.assertEqual(rng, (150, 233))
        speeds = [5, 7.2, 10.5, 15.2, 22, 31.8, 46.1, 66.8, 96.7, 140]
        self.assertEqual(verify.outside_range(speeds, rng), speeds[:8])
        # a default calibration from 10 mm/s: 5 and 7.2 below it are normal
        self.assertEqual(verify.outside_range(speeds, (10, 140)), [])
        self.assertEqual(verify.outside_range(speeds, (15, 140)), [])
        self.assertIsNone(verify.calibrated_range({0: {1: []}, 1: {1: []}}))
        # far above the fade-out end
        self.assertEqual(verify.outside_range([150, 200, 300], (10, 100)),
                         [150, 200, 300])


if __name__ == "__main__":
    unittest.main()
