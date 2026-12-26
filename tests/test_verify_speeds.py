"""The offline experiment never uses future results or copied observations."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import verify_speeds as vs  # noqa: E402


def sample(day):
    grid = [10, 20, 30, 40, 50]
    rows = [dict(speed=v, h=1, dir=1, ok=True, c=[2 if v == 20 else 1, 0],
                 G=[(math.tau * v) ** 2 / 1000, 0]) for v in grid]
    motor = dict(fingerprint=dict(driver='tmc5160', run_current=1.2),
                 period_mm=1, accel=4000, accel_chip='adxl345',
                 speeds=grid, report=rows)
    return dict(type='calibration', schema=3, session='202601%02d-120000' % day,
                meta=dict(kinematics='corexy'), axes='along', model='table',
                center=[150, 150, 20], harmonics=[1], steppers=dict(x=motor))


class VerifySpeeds(unittest.TestCase):
    def test_strict_history(self):
        a, b, now, future = map(sample, range(1, 5))
        now['steppers']['x'].pop('report')
        self.assertEqual(vs.recommend(now, [a, a, now, future]), {'x': []})
        picks = vs.recommend(now, [a, b, b, now, future])['x']
        self.assertEqual([p['speed'] for p in picks], [20, 30])
        self.assertEqual(picks[0]['runs'], 2)
        self.assertAlmostEqual(picks[0]['proxy_um'], 1)
        self.assertEqual(vs.recommend(now, [a, b], 1, [20])['x'], picks[1:])

    def test_incompatible_history(self):
        a, now = sample(1), sample(3)
        for key, value in [('warm', ['x']), ('axes', '3d'), ('harmonics', [1, 2]),
                           ('center', [140, 150, 20])]:
            self.assertFalse(vs.recommend(now, [a, dict(sample(2), **{key: value})])['x'])
        for key, value in [('kept', True), ('merged', {'from': 'earlier'}),
                           ('accel_chip', 'other'), ('period_mm', .8),
                           ('members', ['x', 'x1']), ('effective_source', 'other'),
                           ('fingerprint', dict(driver='tmc5160', run_current=1.3))]:
            b = sample(2)
            b['steppers']['x'][key] = value
            self.assertFalse(vs.recommend(now, [a, b])['x'])

    def test_bad_rows(self):
        for key, value in [('ok', False), ('G', [math.inf, 0]), ('c', [math.nan, 0]),
                           ('carried', True), ('dir', 0), ('h', 0)]:
            m = sample(1)['steppers']['x']
            m['report'][1][key] = value
            self.assertNotIn(20, vs.errors(m))

    def test_phase_wrap(self):
        m = sample(1)['steppers']['x']
        m['report'] = m['report'][:3]
        for r, p in zip(m['report'], [math.pi - .1, math.pi, -math.pi + .1]):
            r['c'] = [math.cos(p), math.sin(p)]
        self.assertAlmostEqual(vs.errors(m)[20], 0)
