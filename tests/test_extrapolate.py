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

    def test_blend_changes_only_one_h1_table_and_keeps_taper(self):
        for d, direction in enumerate(("negative", "positive")):
            data = report((30., 40., 52., 64., 80.))
            st = data["steppers"][X]
            st["gap_points"] = [52.]
            for r in st["report"]:
                if r["dir"] == (-1, 1)[d] and r["h"] == 1:
                    if r["speed"] == 52.:
                        r.update(c=[.0, .02], gap=True)
                    if r["speed"] == 80.:
                        r.update(ok=False)
            original = copy.deepcopy(data)
            plain = tables.refit(self.store, data, "table", [X])[0][X][0]
            for w in (25, 50):
                result, _ = ex.blend_h1(self.store, data, X, w, direction)
                tabs, prov = result[X]
                self.assertEqual(tabs[1-d], plain[1-d])
                self.assertEqual(tabs[d][2], plain[d][2])
                self.assertEqual(tabs[d][1][-1], plain[d][1][-1])
                self.assertEqual(tabs[d][1][-1][1], 0.)
                expected = .02 * (w / 100 + 1j * (1 - w / 100))
                self.assertLess(abs(models.lookup(tabs[d][1], 52.) - expected),
                                6e-6)
                self.assertIsNone(prov["source"])
            self.assertEqual(data, original)
            self.assertFalse(self.store.has())

    def test_blend_wraps_phase_on_the_short_arc(self):
        data = report()
        for i, r in enumerate(data["steppers"][X]["report"]):
            if r["h"] == 1:
                r["c"] = [-.02, .002 if i < 8 else -.002]
        result, _ = ex.blend_h1(self.store, data, X, 50, "negative")
        t = result[X][0][0][1]
        self.assertLess(models.lookup(t, 90.).real, -.0199)
        self.assertLess(abs(t[1][2] - t[2][2]), .11)

    def test_blend_rejects_bad_sources_and_sparse_directions(self):
        for opts in (dict(merged=True), dict(split=True), dict(kept=True),
                     dict(members=[X, "stepper_x1"]), dict(fingerprint=None)):
            data = report()
            data["steppers"][X].update(opts)
            with self.assertRaises(profiles.ProfileError):
                ex.blend_h1(self.store, data, X, 25, "negative")
        for value in (0., math.nan, math.inf, .061):
            data = report()
            for r in data["steppers"][X]["report"][:8]:
                if r["dir"] == -1 and r["h"] == 1:
                    r["c"] = [value, .0]
            with self.assertRaises(profiles.ProfileError):
                ex.blend_h1(self.store, data, X, 50, "negative")
        for data in (report((30., 40.)), dict(report(), warm=True),
                     dict(report(), joint=True), dict(report(), axes="xyz"),
                     dict(report(), harmonics=[2])):
            with self.assertRaises(profiles.ProfileError):
                ex.blend_h1(self.store, data, X, 25, "negative")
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
            blend = dict(EXTRAPOLATION="off", MAX_MOTOR_SPEED=None,
                         STEPPER=X, H1_BLEND="25", H1_DIRECTION="negative",
                         OUT="blend.json")
            for bad in (dict(OUT=None), dict(OUT="input.json"),
                        dict(OUT="profile.json"), dict(STEPPER=None),
                        dict(H1_BLEND="75"), dict(H1_BLEND="0"),
                        dict(H1_DIRECTION=""), dict(H1_DIRECTION="both"),
                        dict(MODEL="static"), dict(MAX_MOTOR_SPEED=90),
                        dict(EXTRAPOLATION="adaptive")):
                with self.assertRaises(RuntimeError):
                    command(**dict(blend, **bad))
            self.assertFalse(os.path.exists(pc.resolve_file("blend.json")))
            command(**blend)
            trial = profiles.read(pc.resolve_file("blend.json"))
            self.assertEqual(trial["h1_blend"], 25)
            self.assertEqual(trial["h1_direction"], "negative")
            self.assertNotIn("source", trial["steppers"][X])
            self.assertFalse(self.store.has())
            high = dict(EXTRAPOLATION="high_speed", H1_HOLD=150, H1_END=200,
                        OUT="fast.json")
            for bad in (dict(OUT=None), dict(H1_END=None), dict(H2_HOLD=150),
                        dict(H2_END=170), dict(EXTRAPOLATION="off"),
                        dict(H1_HOLD=math.nan), dict(H1_END=math.inf),
                        dict(OUT="profile.json"), dict(MODEL="static")):
                with self.assertRaises(RuntimeError):
                    command(**dict(high, **bad))
            self.assertFalse(os.path.exists(pc.resolve_file("fast.json")))
            command(**high)
            fast = profiles.read(pc.resolve_file("fast.json"))
            self.assertEqual(fast["motor_speed_bounds"]["1"],
                             {"hold": 150, "end": 200})
            self.assertTrue(any("hold through 150" in line
                                for line in fast["extension_notes"]))
            self.assertFalse(self.store.has())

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

    def test_explicit_motor_speeds_preserve_earlier_points_and_shared_fade(self):
        data = report((180., 220., 280.))
        for x in data["steppers"][X]["report"]:
            if x["dir"] == -1 and x["h"] == 2 and x["speed"] == 220:
                x["ok"] = False
        before = copy.deepcopy(data)
        bounds = {1: (580., 640.), 2: (410., 460.)}
        res, notes = ex.refit(self.store, data, [X], None, "high_speed", bounds)
        t, provenance = res[X]
        self.assertIsNone(provenance["source"])
        self.assertFalse(self.store.has())
        self.assertEqual(data, before)
        self.assertAlmostEqual(abs(models.lookup(t[1][1], 566)), .02)
        self.assertAlmostEqual(abs(models.lookup(t[1][1], 610)), .01)
        self.assertAlmostEqual(abs(models.lookup(t[1][2], 400)), .01)
        self.assertAlmostEqual(abs(models.lookup(t[1][2], 566)), 0.)
        self.assertAlmostEqual(abs(models.lookup(t[0][2], 400)), 0.)
        self.assertAlmostEqual(t[0][2][-1][0], 350.)
        self.assertIn("standard fade", notes[X][2, 0])
        self.assertIn("hold through 580", notes[X][1, 0])
        base = self.build(data, None, False)
        for d in (0, 1):
            for h in (1, 2):
                self.assertEqual(t[d][h][:len(base[d][h])], base[d][h])

    def test_explicit_h2_only_and_unchanged_higher_orders(self):
        data = report()
        data["harmonics"].extend((4, 8))
        st = data["steppers"][X]
        st["report"].extend(dict(speed=v, h=h, dir=d, c=[.005, 0.], ok=True)
                            for v in st["speeds"] for h in (4, 8) for d in (-1, 1))
        store = tables.TableStore([X], data["harmonics"])
        t = ex.refit(store, data, [X], 100., "high_speed", {2: (150., 170.)})[0]
        for d in (0, 1):
            for h in (1, 4, 8):
                self.assertEqual(t[X][0][d][h][-1][:2], (125., 0.))
            self.assertAlmostEqual(t[X][0][d][2][-1][0], 170.)

    def test_explicit_bounds_need_a_real_extension(self):
        for bounds in (None, {}, {4: (120, 150)}, {1: (None, 200)},
                       {2: (150, None)}, {1: (100, 160)}, {2: (120, 125)},
                       {1: (150, 150)}, {1: (200, 190)}, {2: (150, math.inf)},
                       {1: (math.nan, 160)}, {1: (150, 150.01)}):
            with self.assertRaises(profiles.ProfileError, msg=str(bounds)):
                ex.refit(self.store, report(), [X], 100, "high_speed", bounds)
        for mode in ("off", "long", "adaptive_h2"):
            with self.assertRaises(profiles.ProfileError):
                ex.refit(self.store, report(), [X], 100, mode, {1: (150, 200)})

    def test_no_silent_duplicate_arm_if_h2_unavailable(self):
        data = report()
        for row in data["steppers"][X]["report"]:
            if row["speed"] == 80 and row["h"] == 2:
                row["ok"] = False
        with self.assertRaisesRegex(profiles.ProfileError, "no eligible direction for H2"):
            ex.refit(self.store, data, [X], 100, "high_speed",
                     {1: (150, 200), 2: (130, 170)})

    def test_trial_coefficients_honor_global_fade_on_ineligible_motor(self):
        from test_homing_mute import plugin_module
        plugin_module()
        from phase_correction.verify import trial_coefficients
        t = self.build(report(), adaptive=False)
        self.assertAlmostEqual(trial_coefficients(t, -1, [1], 115, .8)[1]["c"][0],
                               .01)
        self.assertEqual(trial_coefficients(t, 1, [2], 566, .8)[2],
                         {"hz": 1415., "c": [0., 0.]})


class ExtensionDiagnostics(unittest.TestCase):
    def run_refit(self, rows):
        data = report((60., 80., 100.))
        data["steppers"][X]["report"] = rows
        return ex.refit(tables.TableStore([X], [1, 2]), data, [X], 100,
                        "high_speed", {2: (150., 190.)})

    def test_denial_explains_both_directions(self):
        rows = report((60., 80., 100.))["steppers"][X]["report"]
        for r in rows:
            if r["speed"] == 80 and r["h"] == 2:
                if r["dir"] == 1:
                    r.update(ok=False, why="inconsistent probes twice")
                else:
                    r["c"] = [.015, 0.]
        with self.assertRaises(profiles.ProfileError) as error:
            self.run_refit(rows)
        text = str(error.exception)
        self.assertIn("No file written", text)
        self.assertIn("stepper_x H2+", text)
        self.assertIn("80 mm/s inconsistent probes", text)
        self.assertIn("stepper_x H2-", text)
        self.assertIn("exceeds 25% limit", text)

    def test_partial_direction_stays_on_standard_fade(self):
        rows = report((60., 80., 100.))["steppers"][X]["report"]
        for r in rows:
            if r["speed"] == 100 and r["h"] == 2 and r["dir"] == 1:
                r.update(ok=False, why="unknown text from report")
        _, notes = self.run_refit(rows)
        self.assertIn("100 mm/s rejected", notes[X][2, 1])
        self.assertNotIn("unknown text", notes[X][2, 1])
        self.assertIn("standard fade", notes[X][2, 1])
        self.assertIn("hold through 150", notes[X][2, 0])

    def test_missing_speed(self):
        rows = report((60., 80., 100.))["steppers"][X]["report"]
        rows = [r for r in rows if (r["speed"], r["h"], r["dir"]) != (80, 2, 1)]
        _, notes = self.run_refit(rows)
        self.assertIn("80 mm/s missing", notes[X][2, 1])
