"""Small synthetic fixtures for the offline replay harness."""
import copy
import importlib.util
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from phase_bench import bench, prepare, regress


def calibration():
    plan = [10., 14., 20., 30., 40., 55., 70., 80., 100., 120., 150., 200.]
    rows = [dict(speed=v, dir=d, h=h, c=[.01, 0.], d=[-.012, 0.],
                 G=[1., 0.], resid=[-.002, 0.], ok=True, noise=.0002,
                 why="inconsistent probes: do not copy this text")
            for v in plan for d in (-1, 1) for h in (1, 2)]
    st = dict(report=rows, speeds=plan, members=["test_motor"], period_mm=.8,
              fingerprint=dict(wavetable="default", owner="not for export"))
    return dict(schema=3, type="calibration", harmonics=[1, 2], axes="along",
                steppers=dict(test_motor=st))


class Replay(unittest.TestCase):
    def setUp(self):
        self.raw = calibration()
        self.motor = prepare.extract(self.raw, 1)["records"][0]
        self.train = self.motor["plan"][:9]

    def test_extract(self):
        self.assertNotIn("do not copy", str(self.motor))
        self.assertNotIn("not for export", str(self.motor))
        self.assertNotIn("test_motor", str(self.motor))
        st = self.raw["steppers"]["test_motor"]
        st["gap_points"] = [70.]
        m = prepare.extract(self.raw, 1)["records"][0]
        self.assertNotIn(70., m["plan"])
        self.assertTrue(all(x["speed"] != 70 for x in m["rows"]))
        for key in ("merged", "split", "kept", "joint"):
            st[key] = True
            self.assertIsNone(prepare.extract(self.raw, 1))
            st[key] = False
        st["members"].append("other")
        self.assertIsNone(prepare.extract(self.raw, 1))

    def test_no_future_information(self):
        modified = copy.deepcopy(self.motor)
        for r in modified["rows"]:
            if r["speed"] > 100:
                r["c"], r["ok"] = [1000., 0.], False
        for mode in bench.MODES:
            a = bench.candidate(self.motor, self.train, mode)
            b = bench.candidate(modified, self.train, mode)
            self.assertEqual(a, b)
            for h in (1, 2):
                self.assertAlmostEqual(bench.models.lookup(a[1][h], 95).real, .01)

    def test_unstable_direction(self):
        for x in self.motor["rows"]:
            if x["speed"] == 80 and x["dir"] == 1 and x["h"] == 1:
                x["c"] = [-.01, 0.]
        t = bench.candidate(self.motor, self.train, "long")
        self.assertEqual(t[1][1][-1][0], 125.)
        self.assertEqual(t[0][1][-1][0], 200.)
        self.assertEqual(t[0][2][-1][0], 125.)
        self.assertEqual(t[0][1][-1][1], 0.)

    def test_grid_is_causal(self):
        plan = self.motor["plan"]
        for mode in ("adaptive", "log", "fixed"):
            chosen = bench.select(self.motor, plan, 8, mode)
            self.assertEqual(len(set(chosen)), 8)
            self.assertEqual((chosen[0], chosen[-1]), (plan[0], plan[-1]))
            masked = dict(self.motor, rows=[r for r in self.motor["rows"]
                                           if r["speed"] in chosen])
            self.assertEqual(bench.select(masked, plan, 8, mode), chosen)
        runs = list(bench.grids(self.motor))
        self.assertEqual(len(runs), 8)
        self.assertTrue(all(math.isfinite(x) for r in runs
                            for x in r["values"].values()))

    def test_relative_residual_and_groups(self):
        t = bench.clipped(self.motor, self.train)
        self.assertAlmostEqual(bench.predict(t, self.motor["rows"][:4], .8),
                               .002/.012)
        rows = [dict(group=i, session=s, values=dict(ref=1., trial=x))
                for i, s, x in [(1, "a", .5), (1, "a", .5),
                                (1, "b", 1.), (2, "c", 1.)]]
        result = bench.aggregate(rows, "ref")
        self.assertEqual(result["groups"], 2)
        self.assertAlmostEqual(result["metrics"]["trial"]["median"], 12.5)

    def test_regression_and_coverage(self):
        baseline = dict(corpus="abc", results=dict(case=dict(beta2=.2)))
        self.assertEqual(regress.compare(baseline, baseline), (0, 0))
        changed = dict(baseline, results=dict(case=dict(beta2=.3)))
        self.assertEqual(regress.compare(baseline, changed), (1, 0))
        for bad in (dict(corpus="xyz"), dict(results={}),
                    dict(results=dict(case=dict(long=.2)))):
            with self.assertRaises(ValueError):
                regress.compare(baseline, dict(baseline, **bad))

    def test_previous_plan_boundaries(self):
        from phase_bench import protect
        # A dropped H4 endpoint at 64 mm/s must be restored, even if a
        # higher harmonic is still measurable and the other direction passes.
        plan = [10., 30., 40., 52., 64., 80., 100.]
        rows = [dict(speed=v, dir=d, h=h, ok=not
                     (d == -1 and h == 4 and v > 64))
                for v in plan for d in (-1, 1) for h in (1, 4, 8)]
        r = dict(rows=rows, plan=plan, hs=[1, 4, 8])
        audit = protect.protect(r, [10., 40., 52., 100.])
        self.assertEqual(audit["restored"], [64., 80.])
        self.assertIn(64., audit["speeds"])
        with self.assertRaises(ValueError):
            protect.protect(r, [10., 300.])
        with self.assertRaises(ValueError):
            protect.protect(r, [])
        # An isolated result needs both of its rejected neighbours.
        for row in rows:
            if row["h"] == 4 and row["dir"] == -1:
                row["ok"] = row["speed"] == 40
        self.assertEqual(protect.protect(r, [10., 100.])["restored"],
                         [30., 40., 52.])

    def test_extended_replay_is_additive(self):
        standard = list(bench.replay(self.motor))
        extended = list(bench.replay(self.motor, True))
        self.assertEqual(len(standard), len(extended))
        for ordinary, new in zip(standard, extended):
            for mode in ("combined", "h2"):
                self.assertIn(mode, new["values"])
                del new["values"][mode]
            self.assertEqual(ordinary, new)


class MotionReplay(unittest.TestCase):
    def setUp(self):
        from phase_bench import motion_grid, motion_models
        self.grid = motion_grid
        self.models = motion_models
        self.motor = prepare.extract(calibration(), 1)["records"][0]
        self.points = motion_models.series(self.motor, 1, 1)

    def test_masking_and_nested_selection(self):
        def predictions():
            train, test, values = list(self.models.folds(self.points))[3]
            self.assertIs(test, self.points[4])
            return values, self.models.select(train)
        old = predictions()
        self.points[4].update(c=[1, 0], G=[100, 100], noise=10)
        self.assertEqual(predictions(), old)
        self.assertEqual(old[1], 'polar')
        self.assertEqual(self.models.select(self.points[:6]), 'polar')
        for z in old[0].values():
            self.assertAlmostEqual(abs(z-.01), 0.)

    def test_phase_wrap_and_guard(self):
        a, b = self.points[:2]
        a['c'], b['c'] = [-.02, .001], [-.02, -.001]
        r = self.models.predict([a, b], 12.)
        self.assertLess(r['polar'].real, -.02)
        self.assertAlmostEqual(r['cart'], -.02)
        self.assertAlmostEqual(r['cubic'], -.02)
        with self.assertRaises(ValueError):
            self.models.predict([a, b], 20.)

    def test_grid_reads_selected_points_only(self):
        plan = self.motor['plan']
        chosen = self.grid.choose(self.motor, plan, 9)
        self.assertEqual(len(chosen), 9)
        self.assertEqual(chosen[::8], plan[::len(plan)-1])
        for r in self.motor['rows']:
            if r['speed'] not in chosen:
                r.update(ok=True, c=None, d=None)
        self.assertEqual(self.grid.choose(self.motor, plan, 9), chosen)
        for invalid in [plan[::-1], plan+[plan[-1]], plan[:6]]:
            with self.assertRaises(ValueError):
                self.grid.choose(self.motor, invalid, 7)

    def test_blind_replay_constant_profile(self):
        result = self.grid.evaluate((['test'], self.motor))
        self.assertEqual(result[:3], ['test', 11, 9])
        for predicted in result[3:]:
            self.assertAlmostEqual(predicted, 100 / 6.)

    @unittest.skipUnless(importlib.util.find_spec("numpy"), "needs numpy")
    def test_alias_window(self):
        from phase_bench import motion_noise
        self.assertEqual(motion_noise.fold(3000, 3200), 200)
        self.assertTrue(motion_noise.alias_risk(1, 200, 3200, 3))
        self.assertFalse(motion_noise.alias_risk(1, 100, 3200, 3))

    def test_scoring_matches_point_keys(self):
        from phase_bench import motion_scores
        row = dict(source='panel', group='1001', session='test', motor='0',
                   h='1', dir='1', v='10', model='polar', error_mrad='1',
                   residual_um='1', fitted_um='1', noise_um='.01')
        trial = dict(row, model='hybrid', residual_um='.75')
        report = list(motion_scores.summary([trial, row]))
        self.assertEqual(report[0][-4:], [-25., 0, 1, 1])
        with self.assertRaises(ValueError):
            list(motion_scores.summary([row, row]))

    @unittest.skipUnless(importlib.util.find_spec("numpy"), "needs numpy")
    def test_scatter_requires_matched_distinct_repeats(self):
        from phase_bench.motion_noise import repeat_errors
        # These complex readings have a sample standard deviation of two.
        a = (('test',), 3, 0, 3-2j, [2., 4.])
        b = (('test',), 3, 1, 3+0j, [2., 4.])
        c = (('test',), 3, 2, 3+2j, [2., 4.])
        self.assertEqual(list(repeat_errors([a, b])), [])
        with self.assertRaises(ValueError):
            list(repeat_errors([a, b, b]))
        result, = repeat_errors([c, a, b])
        self.assertEqual(result[:3], ('test', 3, 2.))
        self.assertAlmostEqual(result[3], 0.)
        self.assertAlmostEqual(result[4], 20*math.log10(2))
