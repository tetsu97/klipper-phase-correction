"""Offline-only H2 probe choices and simulation isolation."""
import importlib.util
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools" / "phase_bench"))
if importlib.util.find_spec("numpy"):
    import probe_size as probes


@unittest.skipUnless(importlib.util.find_spec("numpy"), "needs NumPy")
class ProbeSize(unittest.TestCase):
    def point(self, **kw):
        point = dict(h=2, ok=True, G=1000j, noise=.5, fit_rms=1.)
        point.update(kw)
        return point

    def test_error_and_snr_boundaries(self):
        for size in probes.SIZES:
            p = self.point(fit_rms=size/4., G=[0., 1000.])
            self.assertEqual(probes.choose(p), size)
        self.assertEqual(probes.choose(self.point(noise=5./8)), 10)
        self.assertEqual(probes.choose(self.point(noise=10./8)), 15)
        self.assertEqual(probes.choose(self.point(noise=15./8)), 20)

    def test_fallback(self):
        for options in (dict(ok=False), dict(h=1), dict(weak_retry=True),
                        dict(G=0.), dict(G=complex(math.inf, 0)),
                        dict(noise=None), dict(noise=-1.), dict(noise=3.),
                        dict(fit_rms=5.1), dict(fit_rms=math.nan)):
            self.assertEqual(probes.choose(self.point(**options)), 10)

    def test_only_robust_h2_and_restore(self):
        b = probes.bench
        before = b.robust._run
        args = 401408, "asymmetric", "four_adaptive"
        result = b.run(*args)
        rows = probes.batch(args)
        self.assertIs(before, b.robust._run)
        for key in result:
            self.assertEqual(result[key], rows[0][key])
        self.assertIn("=5", rows[1]["probes"])
        self.assertIn("=10", rows[2]["probes"])
        self.assertNotIn("=5", rows[2]["probes"])
        for r in rows[3:]:
            self.assertTrue(r["probes"])
            for p in r["probes"].split():
                self.assertEqual(p.split("=")[1], r["size_policy"])

    def test_rollback_all_sizes(self):
        for r in probes.batch((401414, "coupled", "h2")):
            self.assertEqual(r["state"], "rollback")

    def test_preview_keeps_directions_separate(self):
        def row(sign, error, **kw):
            return self.point(G=[0., 1000.], fit_rms=error, speed=100,
                              dir=sign, **kw)
        data = [row(1, 3.1), row(-1, 3.9), row(1, 1., ok=False),
                row(1, 1., h=1), row(-1, 1., noise=None)]
        result = list(probes.preview(dict(steppers={"m": dict(report=data)})))
        self.assertEqual([(r["direction"], r["current"], r["adaptive"]) for r in result],
                         [(1, 5, 15), (-1, 5, 20)])
        self.assertAlmostEqual(result[0]["predicted_relative_error"], 3.1/15.)
        self.assertAlmostEqual(result[1]["predicted_snr"], 40.)
