"""Offline-only H2 preparation and paired measurement checks."""
import copy
from pathlib import Path
import sys
import unittest

from test_extrapolate import report, X
from test_trial_compare import fixture
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import h2_trial as lab


def calibration():
    r = report((40., 60., 80., 100., 160.))
    for row in r["steppers"][X]["report"]:
        if row["h"] == 2 and row["dir"] == 1:
            if row["speed"] == 60.:
                row["c"] = [.014, 0.]
            row.update(G=[1., 0.], d=[-row["c"][0], 0.])
    return r


class Prepare(unittest.TestCase):
    def test_no_live_load(self):
        for profile in lab.prepare(calibration(), X, 100).values():
            with self.assertRaisesRegex(lab.profiles.ProfileError, "VERIFY"):
                lab.profiles.parse(profile, [X], [1, 2])
            lab.profiles.parse(profile, [X], [1, 2], trial=True)
            self.assertEqual(profile["extrapolation"], "high_speed")

    def test_only_extend_scattered_h2(self):
        r = calibration()
        saved = copy.deepcopy(r)
        p = lab.prepare(r, X, 100)
        self.assertEqual(r, saved)
        self.assertEqual(p["fill"]["directions"], [1])
        a, b = [v["steppers"][X]["tables"] for v in p.values()]
        self.assertEqual(a["neg"], b["neg"])
        self.assertEqual(a["pos"]["1"], b["pos"]["1"])
        x, y = a["pos"]["2"], b["pos"]["2"]
        self.assertEqual([pt for pt in x if pt[0] <= 100], y[:-3])
        self.assertEqual([round(v) for v, _, _ in y[-3:]], [110, 245, 280])
        self.assertEqual(y[-1][1], 0)
        self.assertEqual(x[-1][0], 125)
        for row in r["steppers"][X]["report"]:
            if row["speed"] > 100:
                row.clear()
                row["speed"] = 160
        self.assertEqual(lab.prepare(r, X, 100)["fill"]["steppers"],
                         p["fill"]["steppers"])

    def test_require_complete_accepted_end_and_valid_estimate(self):
        for change in (dict(ok=False), dict(c=[.01, 0.]), dict(G=[0., 0.]),
                       dict(d=[float("nan"), 0.]), dict(gap=True)):
            with self.subTest(change=change):
                r = calibration()
                for row in r["steppers"][X]["report"]:
                    if row["speed"] == 60 and row["dir"] == 1 and row["h"] == 2:
                        row.update(change)
                with self.assertRaises((ValueError, lab.profiles.ProfileError)):
                    lab.prepare(r, X, 100)

    def test_require_planned_cutoff(self):
        for cutoff in (40, 110, 160, float("nan")):
            with self.assertRaises(ValueError):
                lab.prepare(calibration(), X, cutoff)


def verify():
    r = dict(fixture(), repeats=3)
    for row in r["rows"]:
        row["noise_h"] = {"2": .01}
    return r


class Review(unittest.TestCase):
    def decisions(self, r):
        rows = list(lab.review(r, *r["arms"][1:]))
        self.assertTrue(all(len(x) == len(lab.FIELDS) for x in rows))
        return {(x[1], x[2]): x[6] for x in rows}

    def test_check_band_and_direction(self):
        r = verify()
        for row in r["rows"]:
            if row["dir"] == -1 and row["arm"] == r["arms"][2]:
                row["disp_band"] = 5.
        self.assertEqual(self.decisions(r), {
            (-1, 400): "worse", (1, 400): "improved",
            (-1, 566): "out_of_band", (1, 566): "out_of_band"})

    def test_require_complete_repeats_and_readable_reference(self):
        r = verify()
        for row in r["rows"]:
            if row["dir"] == -1:
                row["noise_h"]["2"] = 1.
            elif row["rep"] == 2:
                row["disturbed"] = True
        self.assertEqual(self.decisions(r)[1, 400], "insufficient")
        self.assertEqual(self.decisions(r)[-1, 400], "below_noise")
        r["disturbed"] = {"x": {"kept_speeds": [400]}}
        self.assertEqual(self.decisions(r)[1, 400], "disturbed")
        r = dict(verify(), link={"mcu": {"warn_from": 390}})
        self.assertEqual(self.decisions(r)[1, 400], "link_warning")

    def test_control_and_unrelated_changes(self):
        r = verify()
        for row in r["rows"]:
            row["trial_coefficients"] = {"1": {"c": [0., 0.]},
                                         "2": {"c": [.01, 0.]}}
        self.assertEqual(self.decisions(r)[1, 400], "control")
        for row in r["rows"]:
            if row["arm"] == r["arms"][2]:
                row["trial_coefficients"]["1"]["c"][0] = .02
        with self.assertRaisesRegex(ValueError, "only H2"):
            self.decisions(r)

    def test_h1_rise_is_visible_even_if_combined_displacement_falls(self):
        r = verify()
        for row in r["rows"]:
            row["noise_h"]["1"] = .01
            if row["arm"] == r["arms"][2]:
                row["disp_h"]["1"] = 4.
        point = next(lab.review(r, *r["arms"][1:]))
        self.assertEqual(point[-1], "rise")
        self.assertAlmostEqual(point[-4], 100.)
        self.assertEqual(point[6], "improved")

    def test_invalid_comparison(self):
        r = verify()
        with self.assertRaises(ValueError):
            list(lab.review(r, "off", "off"))
        r["rows"].pop()
        with self.assertRaises(ValueError):
            self.decisions(r)


class VerifyFile(unittest.TestCase):
    def test_file_arm_round_trip(self):
        import tempfile
        from types import SimpleNamespace
        runner = lab.load("verify").Verification
        v = object.__new__(runner)
        v.trial_arms, v.by_moves = set(), False
        with tempfile.TemporaryDirectory() as tmp:
            v.pc = SimpleNamespace(
                names=[X], harmonics=[1, 2], fade_start=None,
                resolve_file=lambda f: str(Path(tmp) / f),
                store=lab.tables.TableStore([X], [1, 2]),
                steppers={X: SimpleNamespace(
                    fingerprint=lambda: {"wavetable": "default"})})
            v.gcmd = SimpleNamespace(error=ValueError, get_int=lambda k, x: x)
            for tag, profile in lab.prepare(calibration(), X, 100).items():
                lab.profiles.write_atomic(v.pc.resolve_file(tag), profile)
                tables = v.arm_tables("file:" + tag, X)
                self.assertIn(("file:" + tag, X), v.trial_arms)
                self.assertEqual(tables[1][2][-1][0], 125 if tag == "hold" else 280)
                self.assertFalse(v.pc.store.has())
            v.pc.fade_start = 100
            with self.assertRaisesRegex(ValueError, "default fade"):
                v.arm_tables("file:fill", X)
