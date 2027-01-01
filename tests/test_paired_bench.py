import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools' / 'phase_bench'))
import paired_bench as bench


def report():
    rows = []
    for v in (100, 110):
        for d in (-1, 1):
            for i in (0, 1):
                for arm in ('a', 'b'):
                    ratio = 1 if arm == 'a' else (1.2 if d < 0 and v == 110 else .5)
                    rows.append(dict(stepper='y', speed=v, dir=d, rep=i, arm=arm,
                                     disp_harm=(i + 1)*ratio, disp_band=1,
                                     disp_h={'2': ratio}))
    return dict(type='verify', arms=['a', 'b'], repeats=2, rows=rows[::-1])


class PairedBench(unittest.TestCase):
    def test_cells(self):
        r = bench.compare(report(), 'a', 'b')
        self.assertEqual(r['strokes_compared'], 16)
        self.assertEqual(r['summary']['regressions'], 1)
        self.assertEqual(r['summary']['worst']['direction'], -1)
        self.assertEqual(r['summary']['worst']['speed'], 110)
        self.assertAlmostEqual(r['summary']['change_pct'], 100*(.15**.25 - 1))
        self.assertAlmostEqual(r['directions'][1]['change_pct'], -50)
        self.assertAlmostEqual(r['cells'][0]['total']['paired_log_sd'], 0)
        self.assertEqual(r['cells'][0]['h2']['lower_pairs'], 2)

    def test_missing_is_not_zero(self):
        d = report()
        for row in d['rows']:
            row.update(out_of_band=[2], disp_band=math.nan, disp_harm=0)
        r = bench.compare(d, 'a', 'b')
        self.assertIsNone(r['cells'][0]['h2'])
        self.assertIsNone(r['cells'][0]['band'])
        self.assertEqual(r['summary'], {'cells': 4, 'usable': 0})

    def test_invalid_inputs(self):
        for edit in (lambda d: d['rows'].pop(),
                     lambda d: d['rows'].append(d['rows'][0]),
                     lambda d: d['rows'][0].update(rep=-1),
                     lambda d: d['rows'][0].update(out_of_band=[2]),
                     lambda d: d.update(disturbed={'y': True}),
                     lambda d: d.update(link={'mcu': {'warn_from': 0}})):
            d = report()
            edit(d)
            with self.assertRaises(ValueError):
                bench.compare(d, 'a', 'b')
        for other in ('a', 'unknown'):
            with self.assertRaises(ValueError):
                bench.compare(report(), 'a', other)

    def test_cost(self):
        d = dict(type='calibration', runs=[dict(wall=1), dict(wall=3)],
                 steppers={'y': dict(robust=dict(directions=[
                     dict(direction=-1, decision='unchanged', reason='unconfirmed'),
                     dict(direction=1, decision='accepted', speed=100)]))})
        cost = bench.calibration_cost(d)
        self.assertEqual(cost['strokes'], 2)
        self.assertEqual(cost['checks'][1]['speed'], 100)
        self.assertEqual(cost['first_to_last_wall_s'], 2)
        del d['runs'][0]['wall']
        self.assertIsNone(bench.calibration_cost(d)['first_to_last_wall_s'])
