"""Pair VERIFY strokes across profiles, directions, speeds and repeats."""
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
