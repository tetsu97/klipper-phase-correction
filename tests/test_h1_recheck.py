"""Synthetic turns on an uneven speed plan, including wraparound."""
import cmath
import copy
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from phase_bench.h1_recheck import suggest


def fixture(angles):
    plan = [30., 40., 52., 64., 80., 100., 120.][:len(angles)]
    rows = []
    for v, angle in zip(plan, angles):
        z = cmath.rect(.01, math.radians(angle))
        rows.append(dict(h=1, dir=-1, speed=v, ok=True, c=[z.real, z.imag],
                         G=[4., 0.], noise=.001))
    return dict(plan=plan, rows=rows)


class Recheck(unittest.TestCase):
    def test_select_one_without_editing(self):
        record = fixture([120, 122, 139, 121, 122, 110, 122])
        before = copy.deepcopy(record)
        result = suggest(record, -1)
        self.assertEqual(result["speed"], 52.)
        self.assertAlmostEqual(result["delta_deg"], 17.5)
        self.assertIsNone(suggest(record, 1))
        self.assertEqual(record, before)

    def test_short_arc_and_uneven_spacing(self):
        record = fixture([178, -157, -174])
        self.assertAlmostEqual(suggest(record, -1)["delta_deg"], 25-8*10/22)
        self.assertIsNone(suggest(fixture([178, -179, -174]), -1))

    def test_reject_weak_response_or_broken_neighbour(self):
        for change in (dict(ok=False), dict(c=[0, 0]), dict(noise=0),
                       dict(G=[0, 0]), dict(noise=1.), dict(noise=math.nan),
                       dict(c=[math.inf, 0]), dict(h=2)):
            record = fixture([120, 120, 140, 120, 120])
            record["rows"][1].update(change)
            self.assertIsNone(suggest(record, -1), change)
        del record["rows"][1]
        self.assertIsNone(suggest(record, -1))

    def test_skip_trend_plateau_and_small_turn(self):
        for angles in ([100, 120, 140], [120, 140, 140, 120],
                       [121, 130, 121], [120, 140], [121, 160, 135]):
            self.assertIsNone(suggest(fixture(angles), -1))

    def test_duplicate_and_invalid_plan(self):
        record = fixture([120, 140, 120])
        record["rows"].append(record["rows"][1])
        with self.assertRaises(ValueError):
            suggest(record, -1)
        record["plan"].reverse()
        with self.assertRaises(ValueError):
            suggest(record, -1)


class Simulate(unittest.TestCase):
    def test_injection_does_not_change_archive(self):
        from phase_bench.recheck_replay import trials
        record = fixture([179, -179, 179, -179, 179])
        before = copy.deepcopy(record)
        sims = list(trials(record, -1))
        self.assertEqual(len(sims), 13)
        self.assertEqual(record, before)
        for angle, v, test in sims:
            found = suggest(test, -1)
            if angle:
                self.assertEqual(found["speed"], v)
            else:
                self.assertIsNone(found)

    def test_stable_peak_is_also_flagged(self):
        record = fixture([120, 120, 140, 120, 120])
        self.assertEqual(suggest(record, -1)["speed"], 52.)
        self.assertEqual(suggest(copy.deepcopy(record), -1), suggest(record, -1))

    def test_filter_lab_inputs_and_account_for_extra_error(self):
        from phase_bench.recheck_replay import replay
        import tempfile
        import json
        with tempfile.TemporaryDirectory() as root:
            motor = fixture([120, 140, 120])
            for group in (0, 1002):
                doc = dict(group=group, session="test", records=[motor])
                (Path(root) / ("%d.json" % group)).write_text(json.dumps(doc))
            rows = list(replay(root))
            self.assertEqual(rows, list(replay(root)))
            self.assertEqual(len(rows), 5)
            self.assertEqual(rows[0]["before_sq"], 0.)
            self.assertGreater(rows[0]["repeat_sq"], 0.)
            for r in rows:
                self.assertEqual(r["group"], 1002)
                self.assertGreaterEqual(r["repeat_sq"], r["ideal_sq"])
