"""Numerical checks for offline order analysis."""
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from phase_bench import order_scan as scan


class Orders(unittest.TestCase):
    def sample(self, sign=1, v=80, fs=3200):
        t = np.arange(fs) / fs
        theta = sign * 2*np.pi*t*v/.8
        a = 40*np.sin(1.5*theta) + 10*np.cos(2*np.pi*300*t)
        c = dict(speed=v, period_mm=.8, u=[1., 0.])
        return c, dict(t=t, theta=theta, pos=t*v*sign,
                       acc=np.column_stack([a, a*0, a*0]))

    def test_fractional_reverse(self):
        for sign in (-1, 1):
            r, f, p, fe = scan.features(*self.sample(sign))
            self.assertAlmostEqual(r["H1.5"], 40, places=3)
            self.assertAlmostEqual(r["band_rms"], 10/np.sqrt(2), places=3)
            self.assertLess(abs(r["peak_hz"]-300), .3)
            self.assertGreater(r["prom1.5"], 15)
            self.assertAlmostEqual(fe, 100)
            self.assertAlmostEqual(p.sum()*f[1], 850, places=2)

    def test_band_limit(self):
        r, f, _, _ = scan.features(*self.sample(v=180, fs=800))
        self.assertNotIn("band_rms", r)
        self.assertNotIn("H1.5", r)
        self.assertIn("H1", r)
        self.assertLessEqual(f[-1], 300.001)

    def test_raw_cap(self):
        c, data = self.sample()
        c["limit_hz"] = 180.
        r, f, _, _ = scan.features(c, data)
        self.assertLessEqual(f[-1], 180.)
        self.assertNotIn("band_rms", r)
        self.assertNotIn("H2", r)
        self.assertIn("H1.5", r)

    def test_dropout(self):
        c, data = self.sample()
        data["t"][1200:] += .005
        with self.assertRaises(ValueError):
            scan.features(c, data)

    def test_stationary(self):
        c, data = self.sample()
        data["pos"] *= 0
        with self.assertRaises(ValueError):
            scan.features(c, data)

    def test_no_angle(self):
        c, data = self.sample()
        data["theta"][800] = np.nan
        with self.assertRaises(ValueError):
            scan.features(c, data)

    def test_passive_orders_follow_measured_band(self):
        for fs in (8000, 15816, 32000):
            c, data = self.sample(v=240, fs=fs)
            c["limit_hz"] = min(3979., fs*.375)
            th = data["theta"]
            data["acc"][:, 0] = 15*np.cos(th*10) + 32*np.sin(th*12)
            r, _, _, _ = scan.features(c, data)
            if fs == 8000:
                self.assertNotIn("H12", r)
            else:
                self.assertAlmostEqual(r["H10"], 15, places=3)
                self.assertAlmostEqual(r["H12"], 32, places=3)
        c, data = self.sample(v=400, fs=15816)
        c["limit_hz"] = 3979
        r, _, _, _ = scan.features(c, data)
        self.assertIn("H6", r)
        for key in ("H8", "H10", "H12"):
            self.assertNotIn(key, r)
