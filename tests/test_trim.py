# PHASE_CORRECTION_TRIM: gain fit and the runtime scale
#   python3 -m unittest tests/test_trim.py
import cmath
import os
import sys
import types
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
if "chelper" not in sys.modules:              # core imports it (klippy)
    sys.modules["chelper"] = types.ModuleType("chelper")
from _pc import load  # noqa: E402

try:
    import numpy
except ImportError:
    numpy = None


def rows_for(err, corr, speeds=(24.0, 36.0), noise=0.01):
    """Verification-style rows: off = err, on = err + corr per speed and
    direction, H2 only (lock-in units = um)."""
    out = []
    for v in speeds:
        for d in (1, -1):
            e = err * cmath.exp(1j * v / 10.0)      # mechanics per speed
            for arm, z in (("off", e), ("on", e + corr * e / err)):
                out.append({"stepper": "stepper_x", "speed": v, "dir": d,
                            "arm": arm, "z_h": {"2": [z.real, z.imag]},
                            "disp_h": {"2": abs(z)},
                            "noise_h": {"2": noise}})
    return out


@unittest.skipIf(numpy is None, "numpy needed")
class Gain(unittest.TestCase):
    def setUp(self):
        self.trim = load("trim")

    def test_overshoot(self):
        # hot motor: error 9 % smaller than calibrated, the correction
        # cancels the calibrated size -> residual = -0.099 of the error
        rows = rows_for(1.0 + 0j, -1.0 / 0.91 + 0j)
        f, before, after = self.trim.best_gain(
            self.trim.cells_of(rows, "stepper_x", [2]))
        self.assertAlmostEqual(f, 0.91, places=6)
        self.assertLess(after, 1e-9)
        self.assertGreater(before, 0.05)

    def test_live_rows_int_keys(self):
        # rows straight from the measurement: int harmonic keys
        rows = rows_for(1.0 + 0j, -1.0 / 0.91 + 0j)
        for r in rows:
            for k in ("z_h", "disp_h", "noise_h"):
                r[k] = {int(h): x for h, x in r[k].items()}
        f, _, _ = self.trim.best_gain(
            self.trim.cells_of(rows, "stepper_x", [2]))
        self.assertAlmostEqual(f, 0.91, places=6)

    def test_not_measurable(self):
        # the correction does nothing there (empty table): no cell
        rows = rows_for(1.0 + 0j, 1e-6 + 0j)
        self.assertEqual(self.trim.cells_of(rows, "stepper_x", [2]), [])
        self.assertIsNone(self.trim.best_gain([]))

    def test_speeds(self):
        ts = self.trim.trim_speeds
        self.assertEqual(ts([80, 20, 40, 120]), [20, 40])
        self.assertEqual(ts(range(10, 61, 5)), [10, 25, 40, 55])
        self.assertEqual(ts([100, 80]), [80])

    def test_below_noise(self):
        rows = rows_for(0.02 + 0j, -0.02 + 0j, noise=0.05)
        self.assertEqual(self.trim.cells_of(rows, "stepper_x", [2]), [])


def check_rows(on, trim, noise=0.05, speeds=(10.0, 21.0, 44.0)):
    out = []
    for v, a, b in zip(speeds, on, trim):
        for d in (1, -1):
            for arm, x in (("on", a), ("trim", b)):
                out.append({"stepper": "stepper_x", "speed": v, "dir": d,
                            "arm": arm, "disp_harm": x,
                            "noise_h": {2: noise}})
    return out


@unittest.skipIf(numpy is None, "numpy needed")
class Judge(unittest.TestCase):
    def setUp(self):
        self.trim = load("trim")

    def test_better_everywhere(self):
        keep, a, b, worse = self.trim.judge(
            check_rows([1.0, 2.0, 0.5], [0.8, 1.5, 0.45]), "stepper_x")
        self.assertTrue(keep)
        self.assertEqual(worse, [])
        self.assertLess(b, a)

    def test_one_speed_worse(self):
        # black2 X warm: 21 mm/s better, 44 mm/s 0.45 -> 0.89 um
        keep, a, b, worse = self.trim.judge(
            check_rows([0.9, 1.26, 0.45], [0.9, 1.12, 0.89]), "stepper_x")
        self.assertFalse(keep)
        self.assertEqual(sorted(worse), ["44+", "44-"])

    def test_noise_allows(self):
        # 0.1 -> 0.2 um at a noise of 0.1 um is not "worse"
        keep, _, _, worse = self.trim.judge(
            check_rows([1.0, 2.0, 0.1], [0.8, 1.5, 0.2], noise=0.1),
            "stepper_x")
        self.assertTrue(keep)

    def test_sum_must_improve(self):
        keep, _, _, worse = self.trim.judge(
            check_rows([1.0, 1.0, 1.0], [1.05, 1.05, 1.05]), "stepper_x")
        self.assertFalse(keep)
        self.assertEqual(worse, [])

    def test_no_rows(self):
        self.assertFalse(self.trim.judge([], "stepper_x")[0])


class Scale(unittest.TestCase):
    """The gain follows the tables it was measured with."""

    def store(self):
        tables, profiles = load("tables", "profiles")
        st = tables.TableStore(["x"], [2], error=profiles.ProfileError)
        st.replace("x", {d: {2: [(10.0, 0.01, 0.0)]} for d in (0, 1)},
                   {"calibrated": "t1", "source": "s1"})
        st.pushed = []
        st.push = st.pushed.append
        return st, profiles

    def test_gain_and_new_calibration(self):
        st, _ = self.store()
        st.set_trim("x", 0.92)
        self.assertEqual(st.trim_gain("x"), 0.92)
        self.assertEqual(st.pushed, ["x"])
        # a new calibration (other provenance) ends it
        st.replace("x", st.copy("x"), {"calibrated": "t2", "source": "s2"})
        self.assertEqual(st.trim_gain("x"), 1.0)
        # verification arms swap tables with the provenance kept
        st.replace("x", st.copy("x"), {"calibrated": "t1", "source": "s1"})
        st.set_trim("x", 0.9)
        st.replace("x", st.copy("x"))
        self.assertEqual(st.trim_gain("x"), 0.9)
        st.set_trim("x", 1.0)
        self.assertEqual(st.trim, {})
        # deferred (while printing): no push now, the stepper does it
        n = len(st.pushed)
        st.set_trim("x", 0.95, push=False)
        self.assertEqual((len(st.pushed), st.trim_gain("x")), (n, 0.95))

    def test_limits(self):
        st, profiles = self.store()
        st.replace("x", {d: {2: [(10.0, 0.16, 0.0)]} for d in (0, 1)})
        with self.assertRaises(profiles.ProfileError):
            st.set_trim("x", 1.3)       # past the table limits

    def test_bad_gain(self):
        st, profiles = self.store()
        for g in (float("nan"), float("inf"), 0.5, 1.5):
            with self.assertRaises(profiles.ProfileError):
                st.set_trim("x", g)
        self.assertEqual(st.trim, {})

    def test_no_tables(self):
        # a gain on empty tables would scale the next calibration's probes
        tables, profiles = load("tables", "profiles")
        st = tables.TableStore(["x"], [2], error=profiles.ProfileError)
        with self.assertRaises(profiles.ProfileError):
            st.set_trim("x", 0.9)
        st.set_trim("x", 1.0)           # RESET is always fine

    def test_replacement_scaled_within_limits(self):
        # audit: a gain kept for other tables (same provenance) must not
        # take them past the limits
        st, profiles = self.store()
        st.set_trim("x", 1.3)
        with self.assertRaises(profiles.ProfileError):
            st.replace("x", {d: {2: [(10.0, 0.16, 0.0)]} for d in (0, 1)})
        self.assertEqual(st.tables["x"][0][2], [(10.0, 0.01, 0.0)])
        # other provenance: the gain does not apply, the table is fine
        st.replace("x", {d: {2: [(10.0, 0.16, 0.0)]} for d in (0, 1)},
                   {"calibrated": "t2", "source": "s2"})
        self.assertEqual(st.trim_gain("x"), 1.0)


@unittest.skipIf(numpy is None, "numpy needed")
class LargestFitting(unittest.TestCase):
    def test_ends_with_any_previous_gain(self):
        # 1.23417 (GAIN= by hand) rounded up to 1.2342, refused, for ever
        trim = load("trim")
        for prev in (1.23417, 1.2342, 1.0, 1.234149):
            asked = []

            def fits(g, asked=asked, limit=prev + 1e-6):
                asked.append(g)
                if len(asked) > 100:
                    raise AssertionError("no end")
                return g <= limit
            self.assertEqual(trim.largest_fitting(1.24, prev, fits), prev)
        self.assertEqual(trim.largest_fitting(1.2, 1.0, lambda g: True), 1.2)
        self.assertEqual(
            trim.largest_fitting(1.2, 1.0, lambda g: g < 1.187), 1.185)
        # a smaller gain always fits: not asked
        self.assertEqual(trim.largest_fitting(0.8, 1.0, lambda g: 1 / 0), 0.8)


if __name__ == "__main__":
    unittest.main()
