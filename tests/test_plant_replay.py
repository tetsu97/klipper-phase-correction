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


@unittest.skipUnless(importlib.util.find_spec("numpy"), "needs NumPy")
class FlankCheck(unittest.TestCase):
    def test_veto_each_metric_and_noise_margin(self):
        import plant_budget as b

        def reading(total, target, noise=.01):
            return dict(disp_harm=total, disp_h={2: target}, noise_h={2: noise})

        pair = dict(base=reading(.3, .15), candidate=reading(.25, .16))
        self.assertTrue(b.flank_ok(pair, 2, "total"))
        self.assertFalse(b.flank_ok(pair, 2, "joint"))
        pair["candidate"] = reading(.31, .12)
        self.assertFalse(b.flank_ok(pair, 2, "joint"))
        pair["candidate"] = reading(.25, .14)
        self.assertTrue(b.flank_ok(pair, 2, "joint"))
        self.assertFalse(b.flank_ok(pair, 2, "margin"))
        pair["candidate"] = reading(.25, .12)
        self.assertTrue(b.flank_ok(pair, 2, "margin"))
        for bad in (math.nan, math.inf, -.1):
            pair["candidate"] = reading(.25, bad)
            self.assertFalse(b.flank_ok(pair, 2, "joint"))
            pair["base"] = reading(bad, .15)
            pair["candidate"] = reading(.25, .12)
            self.assertFalse(b.flank_ok(pair, 2, "joint"))
            pair["base"] = reading(.30, .15)

    def test_actual_speeds_and_stop_at_first_veto(self):
        import collections
        import random
        from types import SimpleNamespace
        from unittest.mock import patch
        import plant_budget as b
        m = SimpleNamespace(name="stepper_x", measurable=lambda h, v: True)

        def sample(cal, motor, v, s, length, tabs, hs, arm, rep, h):
            value = .4 if arm == "base" else .1
            if v == 82 and arm == "candidate":
                value = .5
            return dict(arm=arm, disp_harm=value, disp_h={2: value}), None

        for mode, expected in (("original", {90: 6, 85: 2, 95: 2}),
                               ("joint", {90: 6, 82: 2}),
                               ("five", {90: 10, 82: 2})):
            with patch.object(b.validation, "sample", side_effect=sample) as seen, \
                    patch.object(b.validation, "evidence",
                                 return_value={"total": [{"status": "improved"}]}):
                accepted = b.validate(None, m, [2], {}, {}, 1, 2, 80, 90, 100,
                                      random.Random(1), mode)
                self.assertEqual(accepted, mode == "original")
                self.assertEqual(collections.Counter(x[0][2] for x in seen.call_args_list),
                                 expected)

    def test_adaptive_checks_full_pairs_and_reserves_flanks(self):
        import random
        from types import SimpleNamespace
        from unittest.mock import patch
        import plant_budget as b
        m = SimpleNamespace(name="stepper_x", measurable=lambda h, v: True)

        def run(values, extra=True, mode="adaptive"):
            seen = []

            def sample(cal, motor, v, s, length, tabs, hs, arm, rep, h):
                seen.append((v, rep, arm))
                value = 1. if arm == "base" else (values[rep] if v == 90 else .8)
                return dict(stepper=m.name, speed=v, dir=s, rep=rep, arm=arm,
                            disp_harm=value, disp_h={2: value}, noise_h={2: .001}), None

            with patch.object(b.validation, "sample", side_effect=sample):
                ok = b.validate(None, m, [2], {}, {}, 1, 2, 80, 90, 100,
                                random.Random(1), mode, allow_extra=extra)
            self.assertEqual(len(seen), len(set(seen)))
            return ok, len(seen)

        self.assertEqual(run([.8]*5), (True, 10))
        self.assertEqual(run([.8]*5, mode="fixed5"), (True, 14))
        close = [.7, .8, .97, .75, .76]
        self.assertEqual(run(close), (True, 14))
        self.assertEqual(run(close, extra=False), (False, 6))
        self.assertEqual(run(close[:3]+[1.2, 1.2]), (False, 10))
        self.assertEqual(run([.5, .6, 1.2]), (False, 6))
        self.assertEqual(run([.96]*3), (False, 6))

    def test_adaptive_requires_both_metrics(self):
        import plant_budget as b
        good = dict(status="inconclusive", pairs=3, change=-.2, lower_raw=2, higher=0)
        for override in (dict(pairs=2), dict(lower_raw=1), dict(change=-.1),
                         dict(higher=1), dict(status="regression")):
            bad = dict(good, **override)
            for x, y in ((good, bad), (bad, good)):
                self.assertFalse(b.promising({"total": [x], "h2": [y]}, 2))
        for mode in ("guard_fixed5", "guard_adaptive"):
            case = plant.simulate(57344, mode, plant_name="coupled")
            self.assertEqual(case, plant.simulate(57344, mode, plant_name="coupled"))

    def test_fine_grid_reproduces_anchors_and_changes_no_decisions(self):
        import plant_grid
        for model in ("standard", "asymmetric"):
            coarse, fine = {}, {}
            a = plant.simulate(57344, "guard_joint", coarse, model)
            b = plant.simulate(57344, "guard_joint", fine, model, 4)
            self.assertEqual(a, b)
            self.assertEqual(len(fine), 1122)
            self.assertTrue(all(fine[k] == v for k, v in coarse.items()))
            self.assertEqual(plant_grid.pair((57344, "base", model), 4)[7:10], (0, 0, 0))
            self.assertEqual(plant_grid.pair((57344, "budget20", model), 4)[9],
                             plant_grid.pair((57344, "budget20", model))[7])

    def test_mode_caps_and_loss(self):
        import plant_budget as b
        for model in ("standard", "asymmetric"):
            for seed in (57344, 57348, 57350):
                ref = plant.simulate(seed, plant_name=model)
                for mode in b.CHECKS:
                    r = plant.simulate(seed, "guard_"+mode, plant_name=model)
                    self.assertEqual(r["state"], ref["state"])
                    self.assertLessEqual(r["cost"], 1.2*ref["cost"] + 1.e-7)
                    if r["state"] == "ok" and not r["changes"]:
                        self.assertEqual(r["total"], ref["total"])

    def test_bounded_veto_respects_both_limits(self):
        from plant_budget import flank_ok
        base = dict(disp_harm=.4, disp_h={2: .21}, noise_h={2: .006})
        trial = dict(disp_harm=.405, disp_h={2: .20}, noise_h={2: .008})
        pair = dict(base=base, candidate=trial)
        self.assertTrue(flank_ok(pair, 2, "bounded"))
        self.assertFalse(flank_ok(pair, 2, "joint"))
        trial["disp_harm"] = .411
        self.assertFalse(flank_ok(pair, 2, "bounded"))
        trial["noise_h"][2] = .05
        self.assertTrue(flank_ok(pair, 2, "bounded"))
        trial["disp_harm"] = .421
        self.assertFalse(flank_ok(pair, 2, "bounded"))
        trial["disp_harm"] = .3
        trial["disp_h"][2] = .21
        self.assertFalse(flank_ok(pair, 2, "bounded"))
        trial["disp_h"][2] = .15
        for bad in (None, {}, {2: -.01}, {2: math.nan}, {1: .01}):
            trial["noise_h"] = bad
            self.assertFalse(flank_ok(pair, 2, "bounded"))


@unittest.skipUnless(importlib.util.find_spec("numpy"), "needs NumPy")
class Coupling(unittest.TestCase):
    def test_only_applied_terms_mix(self):
        for s in (-1, 1):
            p = plant.CoupledPlant(0)
            q = plant.AsymmetricPlant(0)
            for cs in ({}, {4: .007j}):
                a, _ = p.stroke(None, 40, s, 1., cs, (1, 2, 4, 8))
                b, _ = q.stroke(None, 40, s, 1., cs, (1, 2, 4, 8))
                self.assertEqual(a[1], b[1])
                self.assertEqual(a[4], b[4])
                if cs:
                    self.assertNotEqual(a[2], b[2])
                    self.assertNotEqual(a[8], b[8])
                else:
                    self.assertEqual(a, b)

    def test_passive_order_only_on_corrected_side(self):
        p = plant.CoupledPlant(0)
        tabs = {(4, 1): [(30., .006, .6), (50., .006, .6)]}
        for h in (2, 5, 6):
            self.assertNotEqual(p.residual(tabs, h, 40., 1), p.residual({}, h, 40., 1))
            self.assertEqual(p.residual(tabs, h, 40., -1), p.residual({}, h, 40., -1))
        self.assertEqual(p.residual(tabs, 1, 40., 1), p.residual({}, 1, 40., 1))

    def test_coupled_repeat_and_loss(self):
        import plant_grid
        self.assertEqual(plant_grid.pair((0, "base", "coupled"))[7:10], (0, 0, 0))
        self.assertEqual(plant.simulate(6, "guard_bounded", plant_name="coupled")["state"],
                         "rollback")


class KnotPrediction(unittest.TestCase):
    def test_short_arc_and_switch(self):
        import knot_check as k
        x, y = complex(-1., .01), complex(-1., -.01)
        v = k.estimates(x, y, .5)
        self.assertAlmostEqual(v["polar"].real, -abs(x))
        self.assertEqual(v["polar"], v["switch"])
        self.assertAlmostEqual(abs(k.estimates(1, -1, .5)["switch"]), 0)
        with self.assertRaises(ValueError):
            k.estimates(0, 1, .5)

    def test_withheld_value_does_not_influence_priority(self):
        import knot_check as k
        rows = [dict(h=2, dir=1, speed=v, ok=True, c=(a, 0), G=(1e5, 0),
                     noise=1., d=(100, 0))
                for v, a in [(80, .01), (90, .011), (100, .012)]]
        a, = k.leave_one_out(rows, .8)
        self.assertAlmostEqual(a["polar"], 0.)
        rows[1]["c"] = (0, .009)
        b, = k.leave_one_out(rows, .8)
        self.assertEqual(a["predicted"], b["predicted"])
        self.assertGreater(b["polar"], a["polar"])
        rows[1]["ok"] = False
        self.assertEqual(list(k.leave_one_out(rows, .8)), [])
        self.assertIsNone(k.next_knot(rows, .8))
        self.assertEqual(k.next_knot(rows[::2], .8), 90.)
        with self.assertRaises(ValueError):
            list(k.tracks(rows+rows))

    def test_synthetic_variants(self):
        for mode in ("predict_h2", "probe_snr"):
            row = plant.simulate(229376, mode, plant_name="coupled")
            self.assertEqual(row, plant.simulate(229376, mode, plant_name="coupled"))
            self.assertNotEqual(row["mid"], plant.simulate(
                229376, plant_name="coupled")["mid"])
            self.assertEqual(plant.simulate(229382, mode)["state"], "rollback")
