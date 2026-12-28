"""Pair VERIFY strokes across profiles, directions, speeds and repeats."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import trial_compare as tc


def fixture():
    arms = ["off", "file:h1.json", "file:both.json"]
    rows = [dict(stepper="x", speed=v, rep=i, dir=d, arm=a, disp_harm=y,
                 disp_band=y * 2, disp_h={"1": y, "2": y},
                 out_of_band=[2] if v == 566 else [])
            for v in (400, 566) for d in (-1, 1) for i in range(3)
            for a, y in zip(arms, (4., 2., 1.))]
    return dict(type="verify", arms=arms, rows=rows)


class TrialCompare(unittest.TestCase):
    def test_change_reference_and_bandwidth(self):
        rows = list(tc.comparisons(fixture(), "file:h1.json"))
        self.assertTrue(all(len(r) == len(tc.FIELDS) for r in rows))
        self.assertFalse(any(r[2] == "H2" and r[5] == 566 for r in rows))
        totals = {r[2]: r for r in rows if r[1] == "both" and
                  r[4] == "file:both.json" and r[5] == "all"}
        self.assertEqual(totals["disp_harm"][6:11], (12, 3, 2., 1., -50.))
        self.assertEqual(totals["H2"][6], 6)
        self.assertEqual({r[1] for r in rows}, {"both", 1, -1})

    def test_disturbed_third_arm_excludes_whole_pair_unless_retained(self):
        report = fixture()
        report["rows"][2]["disturbed"] = 1
        self.assertEqual(next(tc.comparisons(report))[6], 11)
        report["disturbed"] = {"x": {"kept_speeds": [400]}}
        row = next(tc.comparisons(report))
        self.assertEqual(row[6], 12)
        self.assertTrue(row[-1])

    def test_reject_mismatch(self):
        report = fixture()
        with self.assertRaises(ValueError):
            list(tc.comparisons(report, "missing"))
        report["rows"].append(report["rows"][0])
        with self.assertRaises(ValueError):
            list(tc.comparisons(report))
        report["rows"] = report["rows"][:-2]
        with self.assertRaises(ValueError):
            list(tc.comparisons(report))

    def test_band_edge_never_counts_a_placeholder_as_an_improvement(self):
        report = fixture()
        r = report["rows"][0]
        r["disp_h"]["2"] = 100.
        r["disp_harm"] = math.hypot(100., 4.)
        report["rows"][1]["out_of_band"] = [2]
        row = next(tc.comparisons(report))
        self.assertAlmostEqual(row[10], -50.)
        self.assertEqual(r["disp_h"]["2"], 100.)
        self.assertGreater(r["disp_harm"], 100.)

    def test_common_band_preserves_motor_subset_and_raw_orders(self):
        rows = [dict(stepper='x', speed=480, disp_h={1: 3., 2: 12., 4: 4.},
                     disp_harm=9., disp_harm_all=13., out_of_band=mask)
                for mask in ([], [4])]
        notes = tc.stats.common_band(rows, {'x': [1, 4]})
        self.assertEqual(notes[0]['excluded'], [4])
        for r in rows:
            self.assertEqual(r['disp_harm'], 3.)
            self.assertAlmostEqual(r['disp_harm_all'], math.hypot(3., 12.))
