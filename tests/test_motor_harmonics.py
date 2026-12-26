"""Harmonics per motor: harmonics_<stepper> (issue #35, NSO2: H4 helps the
single X motor, not the Y pair).

A motor's list selects from `harmonics`.  It is what a calibration
measures on that motor (normal, SPLIT=1, WARM=1, MERGE=1), what the motor
may have a table for (a harmonic outside it gets none, whatever the old
profile had) and what its "motor vibration" counts in a verification.
Profiles and calibration reports from before have no list per motor and
keep working.

    python -m unittest discover tests
"""
import json
import os
import sys
import types
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load  # noqa: E402
import test_merge as tm  # noqa: E402
import test_merge_run as tr  # noqa: E402
import test_homing_mute as thm  # noqa: E402

profiles, tables, merge = load("profiles", "tables", "merge")
np = tm.np
if np is not None:
    import test_split as ts  # noqa: E402
    measure, calibrate, split_calibrate, verify = load(
        "measure", "calibrate", "split_calibrate", "verify")

HS = tm.HS                      # 1, 2, 4, 8
X, Y, Y1 = "stepper_x", "stepper_y", "stepper_y1"
Err = tr.Err
PTS = [[20.0, 0.01, 0.1], [80.0, 0.012, 0.3]]


def plugin_class():
    mod = thm.plugin_module()
    return next(v for v in vars(mod).values()
                if isinstance(v, type) and hasattr(v, "homing_muted"))


class Config:
    """[phase_correction] as far as the harmonics read it."""
    error = Err

    def __init__(self, prefix=True, **options):
        self.options = options
        if not prefix:
            self.get_prefix_options = None

    def get(self, key, default=None):
        return self.options.get(key, default)

    def get_prefix_options(self, prefix):
        return [k for k in self.options if k.startswith(prefix)]


class ConfigCheck(unittest.TestCase):
    def plugin(self, names=(X, Y, Y1), harmonics=(1, 2, 4)):
        cls = plugin_class()
        pc = cls.__new__(cls)
        pc.names, pc.harmonics = list(names), list(harmonics)

        class Printer:
            config_error = Err
        pc.printer = Printer()
        return pc

    def read(self, pc, **options):
        pc.harmonics_cfg = pc._motor_harmonics_cfg(Config(**options))
        pc.motor_harmonics = {n: list(pc.harmonics_cfg.get(n, pc.harmonics))
                              for n in pc.names}

    def test_issue_35(self):
        # stepper_x: all (1, 2, 4); the Y pair: 1, 2, given for its leader
        pc = self.plugin()
        self.read(pc, harmonics_stepper_y="1, 2")
        self.assertEqual(pc.harmonics_cfg, {Y: [1, 2]})
        pc.groups = [[X], [Y, Y1]]
        pc._group_harmonics()
        self.assertEqual(pc.motor_harmonics,
                         {X: [1, 2, 4], Y: [1, 2], Y1: [1, 2]})
        self.assertEqual(pc.harmonics_of(Y1), [1, 2])
        self.assertEqual(pc.harmonics_text(Y), "H1, H2")
        # a copy: the caller cannot change the plugin's list
        pc.harmonics_of(X).append(8)
        self.assertEqual(pc.harmonics_of(X), [1, 2, 4])

    def test_order_follows_harmonics(self):
        pc = self.plugin()
        self.read(pc, harmonics_stepper_x="4,1")
        self.assertEqual(pc.harmonics_cfg, {X: [1, 4]})

    def test_generic_cartesian_name(self):
        pc = self.plugin(names=("stepper a0", X))
        self.read(pc, harmonics_stepper_a0="2")
        self.assertEqual(pc.harmonics_cfg, {"stepper a0": [2]})

    def test_capital_letters(self):
        # klippy's config parser lists option names in lower case
        class Lower(Config):
            def get_prefix_options(self, prefix):
                return [k.lower() for k in
                        Config.get_prefix_options(self, prefix)]
        pc = self.plugin(names=("stepper A0", X))
        self.assertEqual(pc._motor_harmonics_cfg(
            Lower(harmonics_stepper_A0="2")), {"stepper A0": [2]})
        with self.assertRaises(Err):
            pc._motor_harmonics_cfg(Lower(harmonics_stepper_B0="2"))

    def test_refused(self):
        for options, text in (
                ({"harmonics_stepper_y": "1, 8"},
                 "harmonics_stepper_y: H8 is not in harmonics (1, 2, 4)"),
                ({"harmonics_stepper_y": "1, x"}, "must be integers"),
                ({"harmonics_stepper_y": " "}, "distinct harmonics"),
                ({"harmonics_stepper_y": "1, 1"}, "distinct harmonics"),
                ({"harmonics_stepper_z": "1"},
                 "harmonics_stepper_z: no stepper stepper_z in steppers "
                 "(stepper_x, stepper_y, stepper_y1)")):
            with self.subTest(options=options):
                with self.assertRaises(Err) as e:
                    self.read(self.plugin(), **options)
                self.assertIn(text, str(e.exception))

    def test_config_without_prefix_lookup(self):
        # an older configfile: Klipper itself names the unknown option
        pc = self.plugin()
        pc.harmonics_cfg = pc._motor_harmonics_cfg(
            Config(prefix=False, harmonics_stepper_z="1"))
        self.assertEqual(pc.harmonics_cfg, {})

    def test_follower_of_a_group_refused(self):
        pc = self.plugin()
        self.read(pc, harmonics_stepper_y1="1, 2")
        pc.groups = [[X], [Y, Y1]]
        with self.assertRaises(Err) as e:
            pc._group_harmonics()
        self.assertIn("harmonics_stepper_y1: stepper_y1 turns together "
                      "with stepper_y", str(e.exception))
        self.assertIn("set harmonics_stepper_y instead", str(e.exception))
        # not a group (e.g. other electrical periods): its own motor
        pc.groups = [[X], [Y], [Y1]]
        pc._group_harmonics()
        self.assertEqual(pc.motor_harmonics[Y1], [1, 2])
        self.assertEqual(pc.motor_harmonics[Y], [1, 2, 4])


class Pc(tr.Pc):
    """test_merge_run's plugin with the real plugin's profile side (load,
    save, what a save keeps, the notes) and a list per motor."""

    def __init__(self, d, names, sets=None, groups=None):
        tr.Pc.__init__(self, d, names)
        self.real = plugin_class()
        self.motor_harmonics = {n: list((sets or {}).get(n, HS))
                                for n in names}
        # the configured harmonics_<stepper> (here: one per stepper)
        self.harmonics_cfg = {n: list(v) for n, v in (sets or {}).items()}
        self.JOINT_MIX = self.real.JOINT_MIX
        self.store.sets = self.motor_harmonics
        self.groups = groups or [[n] for n in names]
        self.printer = tr.Printer()
        self._ids, self._profile_ids, self._profile_base = {}, {}, {}
        self._profile_src, self._profile_unused = {}, {}
        self._profile_key = {}
        self.store.push = lambda name: self._ids.pop(name, None)
        self.profile = self.profile_error = None
        for f in ("harmonics_of", "harmonics_text", "group_of", "tables_ids",
                  "_remember_profile", "unchanged_profile_ids",
                  "_load_profile", "_check_partial", "_unused_note", "_prov_key",
                  "_as_loaded", "_joint_problems", "_entry_now",
                  "joint_mix", "unit_of", "_override_sets",
                  "joint_unit", "joint_write", "_save_profile",
                  "_keep_joint_entries", "_forget_profile"):
            setattr(self, f, types.MethodType(getattr(self.real, f), self))

    def save_profile(self, extra=None):
        path = self.real.save_profile(self, extra)
        self.saves.append(self.profile)
        return path


def restart(pc, sets):
    """Klipper restarted with these harmonics_<stepper>: the profile is
    loaded again."""
    new = Pc(pc.results_dir, pc.names, sets, pc.groups)
    new._load_profile()
    return new


def saved(pc):
    with open(pc.profile_path) as f:
        return json.load(f)


def has(pc, n, h):
    return any(pc.store.tables[n][d][h] for d in (0, 1))


def old_report(pc, session):
    """The report as a plugin before harmonics per motor wrote it."""
    path = os.path.join(pc.results_dir, "calibration-%s.json" % session)
    with open(path) as f:
        rep = json.load(f)
    for st in rep["steppers"].values():
        del st["harmonics"]
    with open(path, "w") as f:
        json.dump(rep, f)
    return rep


@unittest.skipIf(np is None, "numpy needed")
class Calibrate(tr.Base):
    def calibrated(self, sets=None, old=True):
        """Both motors calibrated with every harmonic (s1, as before the
        feature when old), then a restart with harmonics per motor."""
        cal = tr.make(self.d, "s1", Pc(self.d, [X, Y]))
        cal.gaps = False
        tr.run(cal)
        if old:
            old_report(cal.pc, "s1")
            prof = saved(cal.pc)
            for st in prof["steppers"].values():
                self.assertNotIn("harmonics", st)   # none configured
            profiles.write_atomic(cal.pc.profile_path, prof)
        return restart(cal.pc, sets or {Y: [1, 2]})

    def run_cal(self, pc, session, names=(X, Y), hs=None, speeds=None,
                **kw):
        cal = tr.make(self.d, session, pc, names, gain=1.2)
        cal.gaps = False
        if hs:
            cal.hs = list(hs)
        tr.run(cal, speeds and {n: speeds for n in names}, **kw)
        return cal

    def test_report_and_profile_say_the_lists(self):
        cal = tr.make(self.d, "s1", Pc(self.d, [X, Y], {Y: [1, 2]}))
        cal.gaps = False
        tr.run(cal)
        rep = tr.read(cal.pc, "s1")
        self.assertEqual(rep["harmonics"], HS)
        self.assertEqual(rep["steppers"][X]["harmonics"], HS)
        self.assertEqual(rep["steppers"][Y]["harmonics"], [1, 2])
        self.assertEqual(set(x["h"] for x in rep["steppers"][Y]["report"]),
                         {1, 2})
        self.assertEqual(set(x["h"] for x in rep["steppers"][X]["report"]),
                         set(HS))
        self.assertEqual(set(rep["steppers"][Y]["tables"]),
                         {"1-pos", "1-neg", "2-pos", "2-neg"})
        prof = saved(cal.pc)
        self.assertEqual(prof["harmonics"], HS)
        self.assertNotIn("harmonics", prof["steppers"][X])
        self.assertEqual(prof["steppers"][Y]["harmonics"], [1, 2])
        self.assertIn("stepper_y [1, 2]", "\n".join(
            [cal.hs_text()]))

    def test_old_profile_loads_without_the_left_out_tables(self):
        pc = self.calibrated()
        # X as it was; Y's H4 / H8 are in the file and not in use
        for h in HS:
            self.assertTrue(has(pc, X, h))
        self.assertEqual([has(pc, Y, h) for h in HS],
                         [True, True, False, False])
        self.assertEqual(pc._profile_unused, {Y: [4, 8]})
        self.assertEqual(pc._unused_note(X), [])
        note = pc._unused_note(Y)
        self.assertEqual(len(note), 1)
        self.assertIn("the profile's H4, H8 tables are not used "
                      "(harmonics_stepper_y: 1, 2)", note[0])
        # the reports of the old profile still name these tables
        self.assertEqual(pc.unchanged_profile_ids()[Y],
                         tr.read(pc, "s1")["tables_id"][Y])
        self.assertNotEqual(pc.tables_ids()[Y],
                            tr.read(pc, "s1")["tables_id"][Y])
        self.assertNotIn(X, pc.unchanged_profile_ids())

    def test_calibration_drops_the_tables_outside_the_list(self):
        pc = self.calibrated()
        # X alone: Y did not change, its left-out tables stay in the file
        # (setting H4 back in the config brings them back)
        self.run_cal(pc, "s2", (X,))
        y = saved(pc)["steppers"][Y]
        self.assertTrue(y["tables"]["pos"]["4"] and y["tables"]["neg"]["8"])
        self.assertEqual(y["harmonics"], HS)
        self.assertNotIn("harmonics", saved(pc)["steppers"][X])
        self.assertEqual(len(pc._unused_note(Y)), 1)
        self.assertFalse(has(pc, Y, 4))
        # Y calibrated: H1, H2 only, and the old H4 / H8 are gone - from
        # the tables in use and from the profile.  X keeps its H4
        cal = self.run_cal(pc, "s3")
        rep = tr.read(pc, "s3")
        self.assertEqual(set(x["h"] for x in rep["steppers"][Y]["report"]),
                         {1, 2})
        self.assertEqual([has(pc, Y, h) for h in HS],
                         [True, True, False, False])
        self.assertEqual([has(pc, X, h) for h in HS], [True] * 4)
        prof = saved(pc)
        y = prof["steppers"][Y]
        self.assertEqual(y["harmonics"], [1, 2])
        for dn in ("pos", "neg"):
            self.assertEqual((y["tables"][dn]["4"], y["tables"][dn]["8"]),
                             ([], []))
            self.assertTrue(y["tables"][dn]["1"] and y["tables"][dn]["2"])
            self.assertTrue(prof["steppers"][X]["tables"][dn]["4"])
        self.assertEqual(pc._unused_note(Y), [])
        self.assertEqual(pc.unchanged_profile_ids(), {})
        self.assertEqual(rep["tables_id"][Y], pc.tables_ids()[Y])
        self.assertEqual(pc.fatal_msgs, [])
        self.assertIn("stepper_y [1, 2]", "\n".join([cal.hs_text()]))
        # and after the next restart nothing is left to note
        again = restart(pc, {Y: [1, 2]})
        self.assertEqual(again._profile_unused, {})
        self.assertEqual(again.tables_ids(), pc.tables_ids())

    def test_harmonics_parameter_within_each_list(self):
        pc = self.calibrated()
        # HARMONICS=1,4: X both, Y only H1 (its H2 kept, H4 none)
        before = pc.store.copy(Y)
        cal = self.run_cal(pc, "s2", hs=[1, 4])
        self.assertEqual((cal.hs_of(X), cal.hs_of(Y)), ([1, 4], [1]))
        rep = tr.read(pc, "s2")
        self.assertEqual(rep["harmonics"], [1, 4])
        self.assertEqual(rep["steppers"][X]["harmonics"], [1, 4])
        self.assertEqual(rep["steppers"][Y]["harmonics"], [1])
        now = pc.store.copy(Y)
        for d in (0, 1):
            self.assertEqual(now[d][2], before[d][2])
            self.assertNotEqual(now[d][1], before[d][1])
            self.assertEqual((now[d][4], now[d][8]), ([], []))
        # a HARMONICS= that leaves a selected motor nothing is refused
        # before anything moves
        with self.assertRaises(Err) as e:
            tr.construct(pc, HARMONICS="4,8")
        self.assertIn("HARMONICS=4,8: stepper_y has none of them (its "
                      "harmonics: 1, 2)", str(e.exception))
        self.assertIn("STEPPER=", str(e.exception))
        cal = tr.construct(pc, groups=[[X]], HARMONICS="4,8")
        self.assertEqual(cal.hs_of(X), [4, 8])
        cal = tr.construct(pc, HARMONICS="2,4")
        self.assertEqual((cal.hs_of(X), cal.hs_of(Y)), ([2, 4], [2]))
        # outside `harmonics` as before
        with self.assertRaises(Err) as e:
            tr.construct(pc, HARMONICS="3")
        self.assertIn("must be a subset", str(e.exception))

    def test_merge(self):
        # a report with the lists: both motors merge
        pc = Pc(self.d, [X, Y], {Y: [1, 2]})
        cal = tr.make(self.d, "s1", pc)
        cal.gaps = False
        tr.run(cal)
        self.run_cal(pc, "s2", speeds=[60.0], merge_into=True)
        rep = tr.read(pc, "s2")
        for n in (X, Y):
            self.assertEqual(tr.knots(pc, n), [20.0, 40.0, 60.0, 80.0,
                                               120.0])
            self.assertEqual(rep["steppers"][n]["merged"]["from"],
                             "calibration-s1.json")
        self.assertEqual(rep["steppers"][Y]["harmonics"], [1, 2])
        self.assertEqual(set(x["h"] for x in rep["steppers"][Y]["report"]),
                         {1, 2})
        self.assertFalse(has(pc, Y, 4))
        self.assertTrue(has(pc, X, 4))
        # HARMONICS= that fits one motor's calibration and not the
        # other's: the hint names what that motor was calibrated with
        with self.assertRaises(Err) as e:
            self.run_cal(pc, "s3", hs=[1, 2], speeds=[100.0],
                         merge_into=True)
        self.assertIn("stepper_x: MERGE=1 not possible", str(e.exception))
        self.assertIn("use HARMONICS=1,2,4,8", str(e.exception))
        self.run_cal(pc, "s3", (Y,), hs=[1, 2], speeds=[100.0],
                     merge_into=True)
        self.assertIn(100.0, tr.knots(pc, Y))

    def test_merge_into_a_report_from_before(self):
        self.fresh()
        pc = self.calibrated()
        # the old report calibrated H1..H8 on Y: not what Y has now
        before = tr.state(pc)
        with self.assertRaises(Err) as e:
            self.run_cal(pc, "s2", (Y,), speeds=[60.0], merge_into=True)
        self.assertIn("it calibrated the harmonics [1, 2, 4, 8] on this "
                      "motor, whose harmonics are now [1, 2] "
                      "(harmonics_stepper_y)", str(e.exception))
        self.assertIn("calibrate in full", str(e.exception))
        self.assertEqual(tr.state(pc), before)
        # X has the whole list, as the old report: merged
        self.run_cal(pc, "s2", (X,), speeds=[60.0], merge_into=True)
        self.assertIn(60.0, tr.knots(pc, X))
        self.assertEqual(tr.read(pc, "s2")["steppers"][X]["harmonics"], HS)
        # Y: a full calibration, then it merges
        self.run_cal(pc, "s3", (Y,))
        self.run_cal(pc, "s4", (Y,), speeds=[60.0], merge_into=True)
        self.assertIn(60.0, tr.knots(pc, Y))
        self.assertFalse(has(pc, Y, 4))

    def test_warm_start_from_a_report_from_before(self):
        pc = self.calibrated()
        cal = self.run_cal(pc, "s2", warm=True)
        self.assertIn("stepper_y: WARM=1 starts from calibration s1",
                      cal.lines)
        st = tr.read(pc, "s2")["steppers"][Y]
        self.assertEqual(st["harmonics"], [1, 2])
        self.assertEqual(set(x["h"] for x in st["report"]), {1, 2})
        self.assertTrue(all(x.get("warm") and x["probed"] == "s1"
                            for x in st["report"]))
        self.assertEqual(set(x["h"] for x in tr.read(pc, "s2")[
            "steppers"][X]["report"]), set(HS))
        self.assertNotIn("probe", set(k for _, k in cal.kinds))
        self.assertEqual([has(pc, Y, h) for h in HS],
                         [True, True, False, False])
        # the old response of a harmonic the motor no longer has is not a
        # reason to probe: every point of Y started warm
        self.assertTrue(all(
            set(p) >= {1, 2} for p in cal.prior[Y].values()))

    def test_refit_from_a_report_from_before(self):
        pc = self.calibrated()
        rep = tr.read(pc, "s1")
        self.assertNotIn("harmonics", rep["steppers"][Y])
        res, _ = tables.refit(pc.store, rep, "table", [X, Y])
        for d in (0, 1):
            self.assertEqual((res[Y][0][d][4], res[Y][0][d][8]), ([], []))
            self.assertTrue(res[Y][0][d][1] and res[X][0][d][4])
        for n in (X, Y):
            pc.store.replace(n, *res[n])
        # a report of H4 alone has nothing for Y
        rep["harmonics"] = [4]
        with self.assertRaises(profiles.ProfileError) as e:
            tables.refit(pc.store, rep, "table", [Y])
        self.assertIn("none of this motor's harmonics (1, 2)",
                      str(e.exception))


@unittest.skipIf(np is None, "numpy needed")
class Split(unittest.TestCase):
    """SPLIT=1 on the Y pair with harmonics_stepper_y: 1, 2 under
    harmonics: 1, 2, 4 (test_split's plant)."""

    def setUp(self):
        self.cal = ts.make_cal(ts.unlike_plant())
        self.cal.pc.harmonics = list(ts.HS)
        self.cal.pc.harmonics_of = lambda n: (
            list(ts.HS) if n == X else [1, 2])
        self.m = ts.motor()
        self.m.isolated = True

    def test_calibrates_the_pairs_list(self):
        cal, m = self.cal, self.m
        tabs, report, notes, info = split_calibrate.calibrate_group(
            cal, m, [(ts.V, 30.0)])
        self.assertEqual(set(x["h"] for x in report), {1, 2})
        for mb in m.members:
            self.assertEqual(set(h for h, _ in tabs[mb]), {1, 2})
            self.assertTrue(all(tabs[mb].values()))
        # installed next to an X that has H4, over old tables of the pair
        # that had it too: gone on both motors of the pair
        names = [X, ts.LEAD, ts.MEMB]
        sets = {X: list(ts.HS), ts.LEAD: [1, 2], ts.MEMB: [1, 2]}
        store = tables.TableStore(names, ts.HS, Err, sets)
        store.replace(X, {d: {h: PTS for h in ts.HS} for d in (0, 1)}, {})
        old = {d: {h: [tuple(p) for p in PTS] for h in ts.HS}
               for d in (0, 1)}
        cal.pc.store = store
        cal.split_results = {m.name: {"tables": tabs}}
        cal.session = "s1"
        cal.install(m, tabs[m.name], {n: (old, None) for n in m.members})
        for mb in m.members:
            for d in (0, 1):
                self.assertEqual(store.tables[mb][d][4], [])
                self.assertTrue(store.tables[mb][d][1])
                self.assertTrue(store.tables[mb][d][2])
            self.assertEqual(store.provenance[mb]["group"]["frame"], "split")
        self.assertTrue(store.tables[X][1][4])

    def test_harmonics_parameter(self):
        cal, m = self.cal, self.m
        cal.gcmd.error = Err
        cal.warm = False
        cal.leaders, cal.motors = [m.name], {m.name: m}
        cal.pc.group_frames = lambda: {ts.MEMB: ("own", 1)}
        # all of the pair's list: fine, also when HARMONICS= names it
        cal.hs = [1, 2]
        cal.check_split()
        cal.hs = [1, 2, 4]
        cal.check_split()
        cal.hs = [1]
        with self.assertRaises(Err) as e:
            cal.check_split()
        self.assertIn("SPLIT=1 calibrates all harmonics", str(e.exception))


class Cap:
    tx_bytes, cs_scale, fs, stealth = 100, None, 3200.0, None


@unittest.skipIf(np is None, "numpy needed")
class Verify(unittest.TestCase):
    """A verification of X (H1, H2, H4) and Y (H1, H2): Y's H4 is as
    large with the correction as without."""
    OFF = {1: 2.0, 2: 1.0, 4: 1.5}      # um
    ON = 0.1                            # of it, where corrected

    def make(self, sets):
        v = verify.Verification.__new__(verify.Verification)
        hs = [1, 2, 4]

        class Store:
            tables = {n: profiles.empty_tables(hs) for n in (X, Y)}

            def snapshot(self, names=None):
                return {n: None for n in names}

            def restore(self, snap):
                pass

            def has(self, name=None):
                return False

        class P:
            harmonics = hs
            enabled = True
            store = Store()
            prompt_lines = []

            def harmonics_of(self, n):
                return list(sets.get(n, hs))

            def idle(self):
                pass

            def set_enabled(self, on):
                pass

        class M:
            period, members = 0.8, None

            def __init__(self, name):
                self.name = self.label = name
                self.members = [name]

            def measurable(self, h, v):
                return True

            def where(self):
                return None
        v.pc = P()
        v.pc.prompt_lines = []
        v.arms, v.repeats, v.sweep, v.moves = ["off", "on"], 3, None, {}
        v.by_moves, v.lut_act = False, None
        v.names = v.leaders = [X, Y]
        v.motors = {n: M(n) for n in v.names}
        v.lines = []
        v.info = v.lines.append
        v.arm = "off"
        v.set_arm = lambda arm, tabs: setattr(v, "arm", arm)
        v.begin = v.end = lambda: None
        v.enter = lambda m: None
        for f in ("progress", "progress_start", "progress_step"):
            setattr(v, f, lambda *a, **k: None)
        v.cruise = lambda m, vv, sgn, delta, tag=None: Cap()

        def lockin(m, cap, vv, hs_, axes=False):
            out = {}
            for h in hs_:
                um = self.OFF[h] * (self.ON if v.arm == "on" and h in
                                    v.pc.harmonics_of(m.name) else 1.0)
                # displacement_um()'s inverse
                w = 2.0 * np.pi * h * vv / m.period
                out[h] = complex(um * 1e-3 * w * w, 0.0)
            return out, 1e-6, [0, 1]
        v.lockin = lockin
        v.disp_spectrum = lambda cap, idx: (np.array([50.0]),
                                            np.array([1.0]))
        v.link_report = lambda plans, rows: {}
        for f in ("current_note", "mode_note", "driver_note", "axes_note"):
            setattr(v, f, lambda: None)
        v.check_stop = lambda: None
        v.reports = []

        def write_json(prefix, data):
            v.reports.append(json.loads(json.dumps(data)))
            return "verify.json"
        v.write_json = write_json
        return v

    def run_it(self, sets):
        v = self.make(sets)
        plans = {n: [(20.0, 10.0), (40.0, 10.0)] for n in v.leaders}
        rows, spec = v.measure_arms(plans, {})
        v.finish(plans, rows, spec)
        return v, rows, v.reports[0], "\n".join(v.lines)

    def test_report_independent_of_console_and_missing_pairs(self):
        for missing in ("off", "on"):
            v = self.make({Y: [1, 2]})
            v.arms = ["off", "on", "zero"]
            plans = {n: [(20.0, 10.0), (40.0, 10.0)] for n in v.leaders}
            rows, spec = v.measure_arms(plans, {})
            rows = [r for r in rows if r["arm"] != missing]
            v.lines.clear()
            report = v._report(plans, rows, spec)
            self.assertFalse(v.lines or v.reports or v.pc.prompt_lines)
            self.assertEqual(list(report["by_arm"]), ["on", "zero"])
            on = report["by_arm"]["on"][X]["disp_harm"]["total"]
            self.assertIsNone(on["change"])
            v.finish(plans, rows, spec)
            self.assertEqual(v.reports, [json.loads(json.dumps(report))])
            self.assertIn("no valid pairs", v.lines[-1])

    def test_a_motor_counts_its_own_harmonics(self):
        v, rows, rep, text = self.run_it({Y: [1, 2]})
        rss = lambda hs: sum(self.OFF[h] ** 2 for h in hs) ** 0.5
        for r in rows:
            # every configured harmonic is still measured
            self.assertEqual(set(r["disp_h"]), {1, 2, 4})
            scale = self.ON if r["arm"] == "on" else 1.0
            if r["stepper"] == X:
                self.assertNotIn("disp_harm_all", r)
                self.assertAlmostEqual(r["disp_harm"],
                                       scale * rss([1, 2, 4]))
            else:
                self.assertAlmostEqual(r["disp_harm"], scale * rss([1, 2]))
                self.assertAlmostEqual(
                    r["disp_harm_all"],
                    (scale ** 2 * rss([1, 2]) ** 2 + self.OFF[4] ** 2)
                    ** 0.5)
        self.assertEqual(rep["motor_harmonics"], {X: [1, 2, 4], Y: [1, 2]})
        by = rep["by_arm"]["on"]
        self.assertNotIn("disp_harm_all", by[X])
        self.assertAlmostEqual(by[X]["disp_harm"]["total"]["change"], -0.9)
        self.assertAlmostEqual(by[Y]["disp_harm"]["total"]["change"], -0.9)
        # with the H4 it leaves alone, Y's motor harmonics fall less
        both = by[Y]["disp_harm_all"]["total"]
        self.assertAlmostEqual(
            both["change"], ((0.01 * 5.0 + 2.25) / (5.0 + 2.25)) ** 0.5 - 1)
        self.assertIn("stepper_y: motor vibration -90%", text)
        self.assertIn("counts H1, H2 (this motor's harmonics); with H4, "
                      "not corrected on it: -44%", text)
        self.assertEqual(text.count("this motor's harmonics"), 1)
        self.assertEqual(v.pc.prompt_lines[1].split(",")[0],
                         "stepper_y: motor vibration -90%")
        # nothing about H4 on Y: it is not the correction's
        self.assertNotIn("worse", text)

    def test_without_lists_as_before(self):
        v, rows, rep, text = self.run_it({})
        self.assertFalse(any("disp_harm_all" in r for r in rows))
        self.assertEqual(rep["motor_harmonics"], {X: [1, 2, 4],
                                                  Y: [1, 2, 4]})
        self.assertNotIn("this motor's harmonics", text)
        self.assertNotIn("disp_harm_all", rep["by_arm"]["on"][Y])

    def test_arms(self):
        v = self.make({Y: [1, 2]})
        zero = v.arm_tables("zero", Y)
        for d in (0, 1):
            self.assertEqual(zero[d][4], [])
            self.assertTrue(zero[d][1] and zero[d][2])
        self.assertTrue(v.arm_tables("zero", X)[1][4])
        # TRIM fits its gain on the motor's own harmonics
        self.assertEqual(v.motor_hs(Y), [1, 2])
        self.assertEqual(v.motor_hs(X), [1, 2, 4])
        # MOVES=1: a move counts what any of its motors corrects
        v.motors["move X"] = types.SimpleNamespace(members=[X, Y])
        self.assertEqual(v.motor_hs("move X"), [1, 2, 4])


class Profile(unittest.TestCase):
    NAMES = [X, Y]

    def profile(self, per_motor=True):
        t = {X: {d: {h: PTS for h in (1, 2, 4)} for d in (0, 1)},
             Y: {d: {h: PTS for h in (1, 2, 4)} for d in (0, 1)}}
        prov = {n: {"fingerprint": {"driver": "tmc5160"},
                    "calibrated": "2026-12-01 10:00:00"} for n in self.NAMES}
        return profiles.build(self.NAMES, [1, 2, 4], t, prov, None,
                              {X: [1, 2, 4], Y: [1, 2, 4]}
                              if per_motor else None)

    def test_old_profile_without_the_field(self):
        data = self.profile(per_motor=False)
        self.assertNotIn("harmonics", data["steppers"][Y])
        parsed, warnings = profiles.parse(data, self.NAMES, [1, 2, 4])
        self.assertEqual(warnings, [])
        self.assertTrue(parsed[Y]["tables"][1][4])
        # and the new one for a plugin that does not know the field
        data = self.profile()
        self.assertEqual(data["steppers"][Y]["harmonics"], [1, 2, 4])
        parsed, warnings = profiles.parse(data, self.NAMES, [1, 2, 4])
        self.assertEqual(warnings, [])

    def test_table_outside_the_motors_list(self):
        for per_motor in (True, False):
            data = self.profile(per_motor)
            sets = {X: [1, 2, 4], Y: [1, 2]}
            parsed, warnings = profiles.parse(data, self.NAMES, [1, 2, 4],
                                              sets)
            for d in (0, 1):
                self.assertEqual(parsed[Y]["tables"][d][4], [])
                self.assertTrue(parsed[Y]["tables"][d][2])
                self.assertTrue(parsed[X]["tables"][d][4])
            self.assertEqual(sorted(warnings), [
                "stepper_y neg H4 ignored (not in this motor's harmonics: "
                "1, 2)",
                "stepper_y pos H4 ignored (not in this motor's harmonics: "
                "1, 2)"])
            self.assertEqual(profiles.unused_tables(
                data, self.NAMES, [1, 2, 4], sets), {Y: [4]})
            self.assertEqual(profiles.unused_tables(
                data, self.NAMES, [1, 2, 4], None), {})
            # not configured at all: the older rule, no note per motor
            self.assertEqual(profiles.unused_tables(
                data, self.NAMES, [1, 2], {Y: [1]}), {Y: [2]})
            # the identity its reports carry (over all the file's tables)
            ids = profiles.profile_tables_ids(data, self.NAMES, [1, 2, 4],
                                              sets)
            full, _ = profiles.parse(data, self.NAMES, [1, 2, 4])
            self.assertEqual(ids, {Y: profiles.tables_id(
                full[Y]["tables"], [1, 2, 4])})
            self.assertEqual(profiles.profile_tables_ids(
                data, self.NAMES, [1, 2, 4]), {})
            # a table that is not valid is refused although left out
            data["steppers"][Y]["tables"]["pos"]["4"] = [[20.0, -1.0, 0.0]]
            with self.assertRaises(profiles.ProfileError):
                profiles.parse(data, self.NAMES, [1, 2, 4], sets)

    def test_save_keeps_or_drops_the_left_out_tables(self):
        loaded = self.profile(per_motor=False)
        sets = {X: [1, 2, 4], Y: [1, 2]}
        parsed, _ = profiles.parse(loaded, self.NAMES, [1, 2, 4], sets)
        t = {n: parsed[n]["tables"] for n in self.NAMES}
        prov = {n: {} for n in self.NAMES}
        new = profiles.build(self.NAMES, [1, 2, 4], t, prov, None, sets)
        self.assertEqual(new["steppers"][Y]["harmonics"], [1, 2])
        self.assertEqual(new["steppers"][Y]["tables"]["pos"]["4"], [])
        # Y's tables as loaded: its H4 stays in the file
        profiles.keep_left_out(new, loaded, {Y: "id"})
        self.assertEqual(new["steppers"][Y]["tables"]["pos"]["4"], PTS)
        self.assertEqual(new["steppers"][Y]["harmonics"], [1, 2, 4])
        self.assertEqual(new["harmonics"], [1, 2, 4])
        self.assertEqual(profiles.unused_tables(
            new, self.NAMES, [1, 2, 4], sets), {Y: [4]})
        # Y calibrated since (not "unchanged"): gone
        new = profiles.build(self.NAMES, [1, 2, 4], t, prov, None, sets)
        profiles.keep_left_out(new, loaded, {})
        self.assertEqual(new["steppers"][Y]["tables"]["pos"]["4"], [])
        self.assertEqual(new["steppers"][Y]["harmonics"], [1, 2])
        self.assertEqual(profiles.unused_tables(
            new, self.NAMES, [1, 2, 4], sets), {})

    def test_store_refuses_a_table_outside_the_list(self):
        sets = {X: [1, 2, 4], Y: [1, 2]}
        store = tables.TableStore(self.NAMES, [1, 2, 4], Err, sets)
        self.assertEqual((store.own(X), store.own(Y)), ([1, 2, 4], [1, 2]))
        full = {d: {h: PTS for h in (1, 2, 4)} for d in (0, 1)}
        store.replace(X, full, {})
        with self.assertRaises(Err) as e:
            store.replace(Y, full, {})
        self.assertIn("stepper_y: no table for H4 - not in this motor's "
                      "harmonics (1, 2)", str(e.exception))
        self.assertFalse(store.has(Y))
        store.replace(Y, {d: {h: PTS for h in (1, 2)} for d in (0, 1)}, {})
        # the probes of a calibration: nothing outside the list either
        store.set_constant(Y, {1: 0.01 + 0j, 4: 0.01 + 0j})
        self.assertEqual(store.tables[Y][1][4], [])
        self.assertTrue(store.tables[Y][1][1])
        # the plugin changes the lists in place (groups, at connect)
        sets[Y] = [1, 2, 4]
        store.replace(Y, full, {})
        # without lists: every configured harmonic, as before
        self.assertEqual(tables.TableStore([X], [1, 2]).own(X), [1, 2])


class Reports(unittest.TestCase):
    """A calibration report's harmonics per motor; one from before has
    only the report's list."""

    def report(self, **st):
        rows = [tm.row(v, d, h) for v in (20.0, 40.0) for d in (1, -1)
                for h in (1, 2)]
        return {"type": "calibration", "schema": 3, "session": "s1",
                "harmonics": [1, 2, 4], "axes": "along",
                "meta": {"plugin": "0.15.2"},
                "steppers": {"stepper_x": dict({
                    "members": ["stepper_x"], "speeds": [20.0, 40.0],
                    "period_mm": tm.PERIOD, "fingerprint": dict(tm.FP),
                    "accel_chip": "adxl345", "report": rows}, **st)}}

    def test_entry_harmonics(self):
        rep = self.report()
        st = rep["steppers"]["stepper_x"]
        self.assertEqual(merge.entry_harmonics(rep, st), [1, 2, 4])
        st["harmonics"] = [1, 2]
        self.assertEqual(merge.entry_harmonics(rep, st), [1, 2])
        self.assertEqual(tables.report_harmonics(rep, st), [1, 2])
        self.assertEqual(tables.report_harmonics(rep, {}), [1, 2, 4])
        for bad in ([], [1, 8], [1, 1], "1,2", [True], [1.0]):
            st["harmonics"] = bad
            with self.assertRaises(merge.MergeError) as e:
                merge.entry_harmonics(rep, st)
            self.assertIn("not a selection from the report's",
                          str(e.exception))

    def prior(self, rep, harmonics, own=None):
        return merge.prior_entry(rep, "stepper_x", ["stepper_x"], harmonics,
                                 tm.PERIOD, own=own)

    def test_merge_compares_the_motors_list(self):
        # calibrated with 1, 2 on this motor (the report: 1, 2, 4)
        rep = self.report(harmonics=[1, 2])
        self.prior(rep, [1, 2], [1, 2])
        with self.assertRaises(merge.MergeError) as e:
            self.prior(rep, [1, 2, 4], [1, 2, 4])
        self.assertIn("it calibrated the harmonics [1, 2], this run "
                      "[1, 2, 4]: use HARMONICS=1,2", str(e.exception))
        # a row of a harmonic the motor was not calibrated with: damage
        rep["steppers"]["stepper_x"]["report"].append(tm.row(20.0, 1, 4))
        with self.assertRaises(merge.MergeError) as e:
            self.prior(rep, [1, 2], [1, 2])
        self.assertIn("a harmonic the report does not list",
                      str(e.exception))

    def test_report_from_before_counts_as_the_whole_list(self):
        rep = self.report()
        for h in (4,):
            rep["steppers"]["stepper_x"]["report"] += [
                tm.row(v, d, h) for v in (20.0, 40.0) for d in (1, -1)]
        self.prior(rep, [1, 2, 4], [1, 2, 4])
        self.prior(rep, [1, 2, 4])
        with self.assertRaises(merge.MergeError) as e:
            self.prior(rep, [1, 2], [1, 2])
        self.assertIn("whose harmonics are now [1, 2] "
                      "(harmonics_stepper_x)", str(e.exception))
        self.assertNotIn("use HARMONICS", str(e.exception))
        with self.assertRaises(merge.MergeError) as e:
            self.prior(rep, [1, 2], [1, 2, 4])
        self.assertIn("use HARMONICS=1,2,4", str(e.exception))


if __name__ == "__main__":
    unittest.main()
