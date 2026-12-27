"""Experimental REFIT file generation, including the shared runtime fade."""
import copy
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load

models, profiles, tables, ex = load("models", "profiles", "tables",
                                     "extrapolate")
X = "stepper_x"


def report(speeds=(60., 80., 100., 160.)):
    rows = [dict(speed=v, h=h, dir=d, c=[.02 / h, .0], ok=True)
            for v in speeds for h in (1, 2) for d in (-1, 1)]
    st = dict(report=rows, members=[X], speeds=list(speeds),
              fingerprint={"wavetable": "default"})
    return dict(type="calibration", schema=3, session="original",
                axes="along", harmonics=[1, 2], steppers={X: st})


class Experiment(unittest.TestCase):
    def setUp(self):
        self.store = tables.TableStore([X], [1, 2])

    def build(self, data, cap=100, adaptive=True):
        result, _ = ex.refit(self.store, data, [X], cap,
                             "adaptive" if adaptive else "off")
        tabs, prov = result[X]
        self.assertIsNone(prov["source"])
        return tabs

    def test_isolated_direction_and_harmonic(self):
        data = report()
        # A phase reversal at the middle speed only on H1 negative.
        data["steppers"][X]["report"][4]["c"][0] *= -1
        before = copy.deepcopy(data)
        plain = self.build(data, adaptive=False)
        out = self.build(data)
        self.assertEqual(data, before)
        self.assertFalse(self.store.has())
        for d in (0, 1):
            for h in (1, 2):
                t = out[d][h]
                self.assertEqual(t[:len(plain[d][h])], plain[d][h])
                a, b = (125., 165.) if d and h == 1 else (105., 125.)
                self.assertEqual(t[-1][:2], (b, 0.))
                for i in range(801):
                    v = 100. + .1 * i
                    u = min(1., max(0., (v - a) / (b - a)))
                    expected = 1. - u*u*(3. - 2.*u)
                    self.assertLess(abs(models.lookup(t, v) * h / .02
                                        - expected), .007)

    def test_missing_failed_or_zero(self):
        for v in (60, 80, 100):
            for mode in ("missing", "failed", "zero", "unstable"):
                data = report()
                st = data["steppers"][X]
                for r in st["report"][:]:
                    if r["speed"] != v or r["h"] != 1:
                        continue
                    if mode == "missing":
                        st["report"].remove(r)
                    elif mode == "failed":
                        r["ok"] = False
                    else:
                        r["c"] = [0., 0. if mode == "zero" else .02]
                self.assertEqual(self.build(data),
                                 self.build(data, adaptive=False), (v, mode))

    def test_no_information_from_above_cap_or_inserted_gaps(self):
        data = report((60., 80., 90., 100., 160.))
        st = data["steppers"][X]
        st["gap_points"] = [90.]
        for row in st["report"]:
            if row["speed"] in (90., 160.):
                row["c"] = [2., 1.]
        self.assertEqual(self.build(data, 120), self.build(report()))
        self.assertEqual(self.build(data, 80),
                         self.build(data, 80, adaptive=False))
        self.assertEqual(self.build(report(), None)[1][1][-1][0], 264.)

    def test_report_and_limits(self):
        for key, value in (("members", [X, "stepper_x1"]), ("members", None),
                           ("fingerprint", None), ("split", True),
                           ("merged", True), ("kept", True),
                           ("harmonics", [1]), ("joint", True)):
            data = report()
            data["steppers"][X][key] = value
            with self.assertRaises(profiles.ProfileError):
                self.build(data)
        for data in (dict(report(), warm=True), dict(report(), axes="xyz"),
                     dict(report(), schema=1), dict(report(), type="verify"),
                     report(range(10, 40)), report((40., 40., 50.))):
            with self.assertRaises(profiles.ProfileError):
                self.build(data)
        for limit in (0., -1., math.nan, math.inf, 1.):
            with self.assertRaises(profiles.ProfileError):
                self.build(report(), limit)
        self.assertFalse(self.store.has())

    def test_command_is_file_only_and_checks_current_kinematics(self):
        import tempfile
        import types
        from test_homing_mute import plugin_module
        cls = plugin_module().PhaseCorrection
        pc = cls.__new__(cls)
        pc.names, pc.groups = [X], [[X]]
        pc.harmonics, pc.harmonics_cfg = self.store.harmonics, {}
        pc.store, pc.fade_start = self.store, None
        pc.joint_write = lambda names: None
        pc.kin_rows = {X: (1., 1., 0.)}
        args = dict(REPORT="input.json", MAX_MOTOR_SPEED=100.,
                    MODEL="table", EXTRAPOLATION="adaptive", OUT="trial.json")

        def command(**kw):
            params = dict(args, **kw)
            pc.cmd_REFIT(types.SimpleNamespace(
                get=params.get, error=RuntimeError,
                get_float=lambda k, d, **opts: params.get(k, d),
                respond_info=lambda msg: None))

        with tempfile.TemporaryDirectory() as path:
            pc.results_dir = path
            pc.settings_path = pc.resolve_file("settings.json")
            pc.profile_path = pc.resolve_file("profile.json")
            profiles.write_atomic(pc.resolve_file("input.json"), report())
            for options in (dict(OUT=None), dict(OUT="input.json"),
                            dict(OUT="profile.json"), dict(MODEL="static"),
                            dict(EXTRAPOLATION="all"),
                            dict(MAX_MOTOR_SPEED=math.nan)):
                with self.assertRaises(RuntimeError):
                    command(**options)
            pc.fade_start = 0.
            with self.assertRaisesRegex(RuntimeError, "default fade"):
                command()
            pc.fade_start = None
            pc.kin_rows["stepper_x1"] = pc.kin_rows[X]
            with self.assertRaisesRegex(RuntimeError, "independent"):
                command()
            del pc.kin_rows["stepper_x1"]
            self.assertEqual(os.listdir(path), ["input.json"])
            command()
            saved = profiles.read(pc.resolve_file("trial.json"))
            parsed, _ = profiles.parse(saved, [X], pc.harmonics)
            self.assertEqual(parsed[X]["tables"], self.build(report()))
            self.assertFalse(self.store.has())
            command(EXTRAPOLATION="off", MAX_MOTOR_SPEED=None)
            saved = profiles.read(pc.resolve_file("trial.json"))
            self.assertEqual(saved["steppers"][X]["source"], "original")
            self.assertNotIn("extrapolation", saved)

    def test_beta3_modes_and_no_cross_talk(self):
        def build(mode, data):
            return ex.refit(self.store, data, [X], 100, mode)[0][X][0]
        data = report()
        for mode, expected in (("adaptive", (165., 125.)),
                               ("long", (200., 125.)),
                               ("h2", (125., 145.)),
                               ("adaptive_h2", (165., 145.)),
                               ("long_h2", (200., 145.))):
            tabs = build(mode, data)
            for d in (0, 1):
                for h, stop in enumerate(expected, 1):
                    self.assertAlmostEqual(tabs[d][h][-1][0], stop)
                    self.assertEqual(tabs[d][h][-1][1], 0.)
                    self.assertEqual(tabs[d][h][:3],
                                     build("off", data)[d][h][:3])
        # Only H2 positive exceeds the tighter 25 percent threshold.
        for r in data["steppers"][X]["report"]:
            if r["speed"] == 80 and r["dir"] == 1:
                r["c"][0] *= 1.30
        mixed = build("long_h2", data)
        self.assertEqual(mixed[1][2][-1][0], 125.)
        self.assertEqual(mixed[1][1][-1][0], 200.)
        self.assertAlmostEqual(mixed[0][2][-1][0], 145.)
        for r in data["steppers"][X]["report"]:
            if r["h"] == 1 and r["speed"] == 80:
                r["ok"] = False
        self.assertEqual(build("long_h2", data), build("h2", data))
        with self.assertRaises(profiles.ProfileError):
            build("unbounded", data)

    def test_h2_cannot_extend_past_failed_point(self):
        for v in (60, 80, 100):
            data = report()
            for r in data["steppers"][X]["report"]:
                if r["h"] == 2 and r["speed"] == v:
                    r["ok"] = False
            t = ex.refit(self.store, data, [X], 100, "long_h2")[0]
            self.assertEqual(t, ex.refit(self.store, data, [X], 100, "long")[0])
