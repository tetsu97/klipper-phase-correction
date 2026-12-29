"""Local quality flags and isolated H1 refits."""
import cmath
import copy
import math
import os
import sys
import tempfile
import types
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load
from test_extrapolate import X, report

quality, ex, profiles, tables = load("quality", "extrapolate", "profiles",
                                     "tables")


def sample():
    data = report((40., 52., 64.))
    rows = data["steppers"][X]["report"]
    for row in rows:
        phi = {40.: 178., 52.: -158., 64.: -178.}[row["speed"]]
        if row["dir"] == -1 and row["h"] == 1:
            z = cmath.rect(.01, math.radians(phi))
            row.update(c=[z.real, z.imag], d=[10, 0], noise=2,
                       fit_rms=3, resid=[3, 4])
    return data


class Quality(unittest.TestCase):
    def setUp(self):
        self.data = sample()
        self.st = self.data["steppers"][X]
        self.store = tables.TableStore([X], [1, 2])

    def flags(self):
        return [r for r in quality.assess(self.st["report"], self.st["speeds"])
                if r["status"] == "recheck"]

    def test_coverage_from_old_rows(self):
        rows = [dict(speed=v, dir=1, h=2, ok=v <= 100, why=why, c=[.02, 0])
                for v, why in [(150, "inconsistent probes twice"),
                               (80, None), (120, "weak probe response"),
                               (100, None)]]
        t, = quality.coverage(rows)
        self.assertEqual((t["first"], t["last"], t["recheck"]), (80, 100, [150]))
        self.assertFalse(quality.ranges(X, [t], True))
        self.assertEqual(t["status"], "review")
        self.assertFalse(quality.coverage(rows + rows[:1]))
        self.assertFalse(quality.ranges(X, quality.coverage(rows[1:]), True))
        self.st["report"] = rows
        self.assertIn("early cutoff", quality.review(self.data, [X]))

    def test_cutoff_signal_and_sensor_limit(self):
        rows = [dict(speed=100, h=2, dir=1, ok=True, c=[.02, 0]),
                dict(speed=120, h=2, dir=1, ok=False, why="inconsistent probes",
                     noise=100., d=[2000, 0], G=[100000, 0])]

        def track(plan=(100, 120), rate=3200):
            return quality.coverage(rows, plan, .8, rate)[0]
        t = track()
        self.assertEqual(t["recommended"], 120)
        self.assertIn("SNR 20.0", quality.ranges(X, [t], True)[0])
        self.assertEqual(track([100, 110, 120])["status"], "review")
        for change in (dict(noise=None), dict(noise=400.), dict(d=[.1, 0]),
                       dict(G=[1, 0]), dict(G=None)):
            old = rows[1]
            rows[1] = dict(old, **change)
            self.assertEqual(track()["status"], "review")
            rows[1] = old
        rows.pop()
        self.assertEqual(track([100])["status"], "good")
        self.assertEqual(track([100, 500])["status"], "sensor_limit")
        self.assertEqual(track([100, 500], None)["status"], "review")
        rows[0].pop("c")
        self.assertEqual(quality.assess(rows, [100])[0]["status"], "accepted")

    def test_short_arc_and_noise(self):
        q, = self.flags()
        self.assertEqual((q["dir"], q["speed"], q["h"]), (-1, 52., 1))
        self.assertAlmostEqual(q["phase_error_deg"], 22.)
        self.assertEqual(q["signal_snr"], 5.)
        self.assertEqual(q["residual_ratio"], .5)
        self.assertEqual(q["fit_over_noise"], 1.5)
        self.st["report"][4]["noise"] = 0.
        self.assertIsNone(self.flags()[0]["signal_snr"])

    def test_does_not_bridge_missing_rejected_duplicate_or_zero(self):
        for op in ("missing", "reject", "duplicate", "zero", "turn"):
            self.st = sample()["steppers"][X]
            rr = self.st["report"]
            if op == "missing":
                self.st["speeds"].insert(1, 44.)
            elif op == "reject":
                rr[0]["ok"] = False
            elif op == "duplicate":
                rr.append(rr[0])
            elif op == "zero":
                rr[0]["c"] = [0., 0.]
            else:
                rr[0]["c"] = [.01, 0.]
            self.assertFalse(self.flags(), op)

    def test_old_report_recomputed(self):
        self.st["quality"] = []
        self.data["schema"] = 2
        self.assertIn("H1- at 52", quality.review(self.data, [X]))
        for bad in (dict(warm=True), dict(axes="3d"), dict(type="verify")):
            with self.assertRaises(ValueError):
                quality.review(dict(self.data, **bad), [X])

    def test_omit_only_one_knot(self):
        before = copy.deepcopy(self.data)
        ref = tables.refit(self.store, self.data, "table", [X])[0][X][0]
        trial, prov = ex.omit_h1(self.store, self.data, X, 52., "negative")[0][X]
        self.assertIsNone(prov["source"])
        self.assertEqual(self.data, before)
        self.assertEqual(ref[1], trial[1])
        self.assertEqual(ref[0][2], trial[0][2])
        self.assertEqual([p[0] for p in trial[0][1] if p[1]], [40, 64])
        self.assertLess(abs(trial[0][1][-1][2]-trial[0][1][-2][2]), .1)

    def test_omit_invalid(self):
        for v in (0, 40, 51, 52.001, 64, math.nan):
            with self.assertRaises(profiles.ProfileError):
                ex.omit_h1(self.store, self.data, X, v, "negative")
        for idx in (0, 4, 8):
            data = sample()
            data["steppers"][X]["report"][idx]["ok"] = False
            with self.assertRaises(profiles.ProfileError):
                ex.omit_h1(self.store, data, X, 52., "negative")

    def test_commands_are_read_only_or_file_only(self):
        from test_homing_mute import plugin_module
        cls = plugin_module().PhaseCorrection
        pc = cls.__new__(cls)
        pc.names, pc.groups = [X], [[X]]
        pc.harmonics, pc.harmonics_cfg = [1, 2], {}
        pc.store, pc.fade_start = self.store, None
        pc.joint_write = lambda names: None
        pc.kin_rows = {X: (1., 1., 0.)}
        msgs = []

        def command(**kw):
            return types.SimpleNamespace(get=kw.get, error=RuntimeError,
                                         get_float=lambda k, d, **o: kw.get(k, d),
                                         respond_info=msgs.append)
        with tempfile.TemporaryDirectory() as d:
            pc.results_dir = d
            pc.settings_path = pc.resolve_file("settings.json")
            pc.profile_path = pc.resolve_file("profile.json")
            profiles.write_atomic(pc.resolve_file("input.json"), self.data)
            pc.cmd_CHECK(command(REPORT="input.json"))
            self.assertIn("H1- at 52", msgs[0])
            args = dict(REPORT="input.json", STEPPER=X, MODEL="table",
                        H1_DIRECTION="negative", H1_OMIT=52., OUT="test.json")
            for bad in (dict(OUT=None), dict(OUT="input.json"),
                        dict(OUT="profile.json"), dict(MODEL="static"),
                        dict(EXTRAPOLATION="long"), dict(H1_BLEND=25),
                        dict(H1_DIRECTION=""), dict(H1_OMIT=math.inf),
                        dict(STEPPER=None)):
                with self.assertRaises(RuntimeError):
                    pc.cmd_REFIT(command(**dict(args, **bad)))
            pc.cmd_REFIT(command(**args))
            self.assertEqual(profiles.read(pc.resolve_file("test.json"))["h1_omit"], 52.)
            self.assertFalse(pc.store.has())
