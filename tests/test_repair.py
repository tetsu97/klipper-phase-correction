"""Screening never edits the report. Verification uses new, paired runs."""
import cmath
import copy
import importlib.util
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools" / "phase_bench"))
import repair


def sample():
    rows = []
    for sign in (-1, 1):
        for v in (80, 90, 110, 120):
            c = .03 if sign > 0 and v == 90 else .01
            rows.append(dict(dir=sign, h=2, speed=v, ok=True, c=[c, 0]))
    return dict(type="calibration", model="table", steppers={
        "y": dict(report=rows, speeds=[80, 90, 110, 120])})


class Screening(unittest.TestCase):
    def test_limit_per_motor_and_sign(self):
        report = sample()
        report["steppers"]["x"] = copy.deepcopy(report["steppers"]["y"])
        before = copy.deepcopy(report)
        points = repair.screen(report)
        self.assertEqual(len(points), 8)
        self.assertEqual([(p["motor"], p["speed"], p["direction"])
                          for p in repair.targets(points)],
                         [("x", 90, 1), ("y", 90, 1)])
        self.assertEqual(before, report)
        self.assertAlmostEqual(points[0]["deviation"], 20)

    def test_missing_and_rejected_points_break_tracks(self):
        for change in (dict(ok=False), dict(warm=True), dict(gap=True),
                       dict(c=[0, 0]), dict(c=[math.nan, 0]), dict(c=None)):
            report = sample()
            report["steppers"]["y"]["report"][5].update(change)
            self.assertFalse(any(p["direction"] > 0 for p in repair.screen(report)))
        report = sample()
        report["steppers"]["y"]["report"].pop(5)
        self.assertFalse(repair.targets(repair.screen(report)))

    def test_legacy_multi_motor_reports_are_diagnostic_only(self):
        report = sample()
        for name in ["x", "z"]:
            report["steppers"][name] = copy.deepcopy(report["steppers"]["y"])
        points = repair.screen(report)
        self.assertTrue(points)
        self.assertFalse(repair.targets(points))

    def test_invalid_plans(self):
        for field in ("report", "speeds"):
            report = sample()
            items = report["steppers"]["y"][field]
            items.append(items[0])
            with self.assertRaises(ValueError):
                repair.screen(report)

    def test_exclude_mixed_tables(self):
        for flag in ("merged", "split", "kept", "members"):
            report = sample()
            report["steppers"]["y"][flag] = ["x", "y"]
            self.assertEqual(repair.screen(report), [])
        for change in (dict(axes="all"), dict(model="static"), dict(warm=True)):
            self.assertFalse(repair.screen(dict(sample(), **change)))

    def test_wrap_and_irregular_grid(self):
        report = sample()
        for row, angle in zip(report["steppers"]["y"]["report"][4:],
                              [177, 179, -177, -175]):
            c = cmath.rect(.02, math.radians(angle))
            row["c"] = [c.real, c.imag]
        self.assertLess(repair.screen(report)[0]["deviation"], 1e-10)


class Decision(unittest.TestCase):
    def test_missing_evidence(self):
        fits = {15: dict(stable=True, size=15)}
        self.assertIsNone(repair.adaptive(fits))
        fits[10] = dict(stable=False, size=10)
        self.assertEqual(repair.adaptive(fits)["size"], 15)

    def test_two_successes_and_worst_case(self):
        ok = (.4, .5, 1.05)
        for bad in ((.9, .8, 1.), (.2, .9, .8), (.2, .2, 1.051)):
            self.assertIsNone(repair.choose({"a": [ok, bad]}))
        self.assertIsNone(repair.choose({"a": [ok]}))
        self.assertEqual(repair.choose({"new": [ok, ok], "interp": [ok, ok]}),
                         "interp")
        self.assertEqual(repair.choose({"new": [ok, ok], "interp": [
            (.1, .1, .8), (.1, .6, .8)]}), "new")

    def test_measured_neighbors_required(self):
        point = dict(left=90, speed=100, right=110)
        data = {v: [(1, 1, 1)]*4 for v in [90, 95, 100, 105, 110]}
        data[100] = [(.5, .5, 1)]*3 + [(1, 1, 1)]
        self.assertTrue(repair.validate(point, data))
        data[95] = [(.5, 1, 1.11)]*4
        self.assertFalse(repair.validate(point, data))
        del data[95]
        self.assertFalse(repair.validate(point, data))

    def test_matching_verification_only(self):
        cal = dict(sample(), tables_id={"y": "abc"})
        points = repair.screen(cal)
        rows = [dict(stepper="y", speed=90, dir=1, arm=a, rep=0,
                     disp_h={"2": n}, disp_harm=n, disp_band=1)
                for a, n in [("off", 2), ("on", 1)]]
        report = dict(type="verify", tables_id={"y": "abc"}, repeats=1,
                      arms=["off", "on"], rows=rows)
        result = repair.compare(points, cal, report)
        self.assertEqual(len(result), 1)
        self.assertEqual(result[0]["residual"], .5)
        for change in (dict(tables_id={"y": "other"}), dict(repeats=2),
                       dict(arms=["off", "file:test.json"]), dict(disturbed=True),
                       dict(rows=rows[:1]), dict(tables_id=None)):
            with self.assertRaises(ValueError):
                repair.compare(points, cal, dict(report, **change))

    def test_pair_identity(self):
        rows = [dict(stepper="y", speed=100, dir=1, arm=a, rep=i,
                     disp_h={"2": n}, disp_harm=n, disp_band=1)
                for i in [1, 0] for a, n in [("a", i+2), ("b", 1)]]
        self.assertEqual(repair.ratios(rows, "a", "b", 2)[0], (.5, .5, 1))
        for bad in (rows[:-1], rows+rows[:1]):
            with self.assertRaises(ValueError):
                repair.ratios(bad, "a", "b", 2)
        for change in (dict(dir=-1), dict(stepper="x"), dict(disturbed=True),
                       dict(disp_band=0), dict(out_of_band=[2])):
            with self.assertRaises(ValueError):
                repair.ratios(rows[:-1]+[dict(rows[-1], **change)], "a", "b", 2)

    @unittest.skipUnless(importlib.util.find_spec("numpy"), "needs NumPy")
    def test_fit_and_noise(self):
        from _pc import load
        fit = load("signal_analysis").fit_line
        obs = [(rep, x, 2j, 2j + x*100, .01) for rep in range(3)
               for x in (cmath.rect(.01, j*math.tau/3) for j in range(3))]
        result = repair.probe_fit(obs, 10, fit)
        self.assertTrue(result["stable"])
        self.assertAlmostEqual(result["correction"], -.02j)
        noisy = [(*r[:-1], .4) for r in obs]
        self.assertFalse(repair.probe_fit(noisy, 10, fit)["quality"])
        with self.assertRaises(ValueError):
            repair.probe_fit(obs[:-1]+obs[:1], 10, fit)
