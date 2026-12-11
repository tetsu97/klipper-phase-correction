"""Harmonics per motor, what a review found (9. 12. 2026): a left-out table
that lost or changed its calibration in the saved profile, tables that
depend on another motor (JOINT=1, the angle of an AWD follower) left
standing, strokes with nothing to measure, and exceptions after the
moves in VERIFY MOVES=1 / LIVE / TRIM's acceptance check.

    python -m unittest discover tests
"""
import cmath
import os
import sys
import types
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load  # noqa: E402
import test_merge as tm  # noqa: E402
import test_merge_run as tr  # noqa: E402
import test_motor_harmonics as mh  # noqa: E402

profiles, tables, merge, groups, trim = load(
    "profiles", "tables", "merge", "groups", "trim")
np = tm.np
if np is not None:
    verify, live = load("verify", "live")

HS, X, Y, Err, PTS = mh.HS, mh.X, mh.Y, mh.Err, mh.PTS
X1 = "stepper_x1"
FP = tm.FP


def entry(hs, **prov):
    """A profile entry with tables for these harmonics."""
    return dict({"fingerprint": dict(FP),
                 "calibrated": "2026-12-01 10:00:00", "source": "s0",
                 "model": "table",
                 "tables": {dn: {str(h): (PTS if h in hs else [])
                                 for h in HS} for dn in ("pos", "neg")}},
                **prov)


def write_profile(pc, steppers):
    profiles.write_atomic(pc.profile_path, {
        "version": 2, "plugin": "phase_correction",
        "saved": "2026-12-01 10:00:00", "harmonics": list(HS),
        "steppers": steppers})


@unittest.skipIf(np is None, "numpy needed")
class Retention(tr.Base):
    """What a save keeps of the tables a motor's list leaves out."""

    def test_part_of_a_joint_calibration_is_refused(self):
        # LOAD FILE= of a one-motor profile over a JOINT=1 calibration
        pc = mh.Pc(self.d, [X, Y])
        both = {n: entry(HS, source="j1", joint=True) for n in (X, Y)}
        write_profile(pc, both)
        pc._load_profile()
        part = os.path.join(self.d, "part.json")

        def load_part(steppers):
            write_profile(types.SimpleNamespace(profile_path=part), steppers)
            pc._load_profile(path=part, keep_missing=True)
        for e in (entry(HS, source="s2"),
                  entry(HS, source="j2", joint=True)):
            with self.assertRaises(Exception) as err:
                load_part({X: e})
            self.assertIn("calibrated together", str(err.exception))
            self.assertEqual(pc.store.provenance[X]["source"], "j1")
        load_part({X: both[X]})                         # its own part
        load_part({n: entry(HS, source="s2") for n in (X, Y)})
        self.assertEqual(pc.store.provenance[Y]["source"], "s2")
        load_part({X: entry(HS, source="s3")})          # no unit any more
        self.assertEqual([pc.store.provenance[n]["source"] for n in (X, Y)],
                         ["s3", "s2"])

    def test_only_left_out_tables_keep_their_calibration(self):
        # Y's only table is H4; with harmonics_stepper_y: 1, 2 nothing of
        # it is in use.  A save must not strip the table of its
        # fingerprint and source: without them Y is off once the option
        # is taken out again
        pc = mh.Pc(self.d, [X, Y], {Y: [1, 2]})
        write_profile(pc, {X: entry(HS), Y: entry([4], source="s9")})
        pc._load_profile()
        self.assertFalse(pc.store.has(Y))
        self.assertIsNone(pc.store.provenance[Y])
        pc.save_profile()
        pc.save_profile()               # and again: nothing wears off
        y = mh.saved(pc)["steppers"][Y]
        self.assertEqual(y["tables"]["pos"]["4"], PTS)
        self.assertEqual((y["fingerprint"], y["source"], y["calibrated"],
                          y["model"]),
                         (FP, "s9", "2026-12-01 10:00:00", "table"))
        back = mh.restart(pc, {})
        self.assertTrue(mh.has(back, Y, 4))
        self.assertEqual(back.store.provenance[Y]["fingerprint"], FP)
        self.assertEqual(back.store.provenance[Y]["source"], "s9")
        # the plugin's check: the note is there although Y has no table
        # in use, and Y is no profile problem after the way back
        for p, notes in ((pc, 1), (back, 0)):
            p.driver_diffs = {}
            p.results_dir = self.d
            for f in ("_group_problems", "_stale_note", "_failed_speeds"):
                setattr(p, f, types.MethodType(getattr(p.real, f), p))
            p.real.check_profile(p)
            self.assertEqual(p.profile_problems, {})
            self.assertEqual(len(p.profile_notes.get(Y, [])), notes)
        self.assertIn("the profile's H4 table is not used",
                      pc.profile_notes[Y][0])

    def test_same_points_of_a_new_calibration_are_not_the_loaded_ones(self):
        # Y calibrated again, to the very same H1 / H2 points: the old H4
        # must not stay in the file under the new calibration's name
        cal = tr.make(self.d, "s1", mh.Pc(self.d, [X, Y]))
        cal.gaps = False
        tr.run(cal)
        pc = mh.restart(cal.pc, {Y: [1, 2]})
        ids = pc.tables_ids()
        self.assertIn(Y, pc.unchanged_profile_ids())
        cal = tr.make(self.d, "s2", pc, (Y,))
        cal.gaps = False
        tr.run(cal)
        self.assertEqual(pc.tables_ids(), ids)      # the same points
        y = mh.saved(pc)["steppers"][Y]
        self.assertEqual(y["source"], "s2")
        self.assertEqual(y["harmonics"], [1, 2])
        for dn in ("pos", "neg"):
            self.assertEqual((y["tables"][dn]["4"], y["tables"][dn]["8"]),
                             ([], []))
        self.assertEqual(pc._unused_note(Y), [])

    def test_tables_swapped_and_put_back_stay_the_loaded_ones(self):
        # a verification: other tables, then the snapshot back
        cal = tr.make(self.d, "s1", mh.Pc(self.d, [X, Y]))
        cal.gaps = False
        tr.run(cal)
        pc = mh.restart(cal.pc, {Y: [1, 2]})
        snap = pc.store.snapshot([Y])
        pc.store.clear(Y)
        self.assertNotIn(Y, pc.unchanged_profile_ids())
        self.assertEqual(pc._unused_note(Y), [])
        pc.store.restore(snap)
        self.assertIn(Y, pc.unchanged_profile_ids())
        # ... but its reports do not count as measuring the tables in
        # use: they measured Y with H4 corrected (the panel's "current")
        self.assertEqual(pc.real.status_profile_ids(pc), {})
        pc.save_profile()
        self.assertTrue(mh.saved(pc)["steppers"][Y]["tables"]["pos"]["4"])
        self.assertEqual(mh.saved(pc)["steppers"][Y]["source"], "s1")

    def test_configured_out_harmonic_still_counts_for_the_panel(self):
        # the older rule (H8 left out of `harmonics`) is as it was
        cal = tr.make(self.d, "s1", mh.Pc(self.d, [X, Y]))
        cal.gaps = False
        tr.run(cal)
        pc = mh.Pc(self.d, [X, Y])
        pc.harmonics = [1, 2, 4]
        pc.store.harmonics = [1, 2, 4]
        pc.motor_harmonics.update({X: [1, 2, 4], Y: [1, 2, 4]})
        pc.store.tables = {n: profiles.empty_tables([1, 2, 4])
                           for n in (X, Y)}
        pc._load_profile()
        self.assertEqual(sorted(pc.real.status_profile_ids(pc)), [X, Y])


X1_, Y1_ = "stepper_x1", "stepper_y1"


def jentry(hs, **kw):
    return entry(hs, **dict({"source": "j1", "joint": True}, **kw))


class Joint(unittest.TestCase):
    """harmonics_<stepper> and tables of a JOINT=1 calibration do not mix:
    while any list is configured the joint tables are off and nothing
    writes them; without the lists the profile is the one from before."""
    FOUR = [X, X1_, Y, Y1_]

    def setUp(self):
        import tempfile
        self._tmp = tempfile.TemporaryDirectory()
        self.d = self._tmp.name

    def tearDown(self):
        self._tmp.cleanup()

    def plugin(self, sets, names=(X, Y), steppers=None):
        pc = mh.Pc(self.d, list(names), sets)
        if steppers is not None:
            write_profile(pc, steppers)
        pc._load_profile()
        return pc

    def check(self, pc):
        """The plugin's own check_profile -> (problems, notes)."""
        pc.driver_diffs, pc.results_dir = {}, self.d
        for f in ("_group_problems", "_stale_note", "_failed_speeds",
                  "admitted", "group_problem_text"):
            setattr(pc, f, types.MethodType(getattr(pc.real, f), pc))
        pc.real.check_profile(pc)
        return pc.profile_problems, pc.profile_notes

    def test_any_list_refuses_the_joint_tables(self):
        group = {"members": [X, Y], "leader": X, "frame": "joint",
                 "rel": 1, "offset": 0.0}
        for mark in ({"joint": True}, {"group": group}):
            steppers = {n: entry([1, 2, 4], source="j1", **mark)
                        for n in (X, Y)}
            # the list of one motor, of both alike, of both the same:
            # every motor with joint tables, the same message
            for sets in ({Y: [1, 2]}, {X: [1, 2], Y: [1, 2]},
                         {X: [1, 2, 4, 8]}):
                pc = self.plugin(sets, steppers=steppers)
                problems, _ = self.check(pc)
                self.assertEqual(sorted(problems), [X, Y], (mark, sets))
                for n in (X, Y):
                    self.assertIn(pc.real.JOINT_MIX, problems[n])
                if "joint" in mark:
                    self.assertEqual(problems[X], [pc.real.JOINT_MIX])
                self.assertFalse(pc.admitted(X) or pc.admitted(Y))
            self.assertEqual(
                pc.real.JOINT_MIX,
                "harmonics_<stepper> cannot be combined with tables from "
                "a JOINT=1 calibration: remove the override, or "
                "recalibrate without JOINT")
        # a third motor without joint tables is not concerned
        pc = self.plugin({Y: [1, 2]}, (X, Y, X1_), {
            X: jentry([1, 2, 4]), Y: jentry([1, 2, 4]), X1_: entry([1])})
        self.assertEqual(sorted(self.check(pc)[0]), [X, Y])
        self.assertTrue(pc.admitted(X1_))

    def test_member_with_only_hidden_tables_is_a_problem_too(self):
        pc = self.plugin({Y: [1, 2]}, steppers={X: jentry([1, 2, 4]),
                                                Y: jentry([4])})
        self.assertFalse(pc.store.has(Y))
        problems, notes = self.check(pc)
        self.assertEqual(problems[Y], [pc.real.JOINT_MIX])
        self.assertIn(Y, notes)
        # not a joint one: a note only, as before
        pc = self.plugin({Y: [1, 2]}, steppers={X: entry([1, 2, 4]),
                                                Y: entry([4])})
        problems, notes = self.check(pc)
        self.assertEqual(problems, {})
        self.assertIn(Y, notes)

    def test_plain_joint_profiles_as_before(self):
        # no list configured: never this problem, the profile file gets
        # nothing new, and (as in 0.15.2) a motor calibrated alone or
        # cleared leaves the others running
        for names in ([X, Y], self.FOUR):
            steppers = {n: jentry([1, 2, 4]) for n in names}
            pc = self.plugin({}, names, steppers)
            self.assertEqual(self.check(pc), ({}, {}))
            self.assertTrue(all(pc.admitted(n) for n in names))
            pc.save_profile()
            after = mh.saved(pc)["steppers"]
            for n in names:
                self.assertEqual(set(after[n]) - {"adopted"},
                                 set(steppers[n]))
                self.assertNotIn("harmonics", after[n])
                self.assertEqual(after[n]["tables"], steppers[n]["tables"])
            pc.store.replace(names[-1], pc.store.copy(names[-1]), {
                "fingerprint": dict(FP), "source": "s6"})
            self.assertEqual(self.check(pc), ({}, {}))
            self.assertTrue(pc.admitted(X))
            pc.store.clear(names[-1])
            pc._forget_profile([names[-1]])
            self.assertEqual(self.check(pc), ({}, {}))
            self.assertTrue(pc.admitted(X))
            self.assertIsNone(pc.joint_mix(names))

    def test_save_keeps_joint_entries_and_no_list_is_as_before(self):
        steppers = {X: jentry([1, 2, 4]), Y: jentry([4]),
                    X1_: entry([1, 2])}
        names = (X, Y, X1_)
        pc = self.plugin({Y: [1, 2]}, names, steppers)
        pc.save_profile()
        pc.save_profile()
        saved = mh.saved(pc)["steppers"]
        # the joint entries as loaded, to the letter
        self.assertEqual(saved[X], steppers[X])
        self.assertEqual(saved[Y], steppers[Y])
        back = self.plugin({}, names)
        self.assertEqual(self.check(back), ({}, {}))
        for n in (X, Y):
            self.assertEqual(back.store.provenance[n]["source"], "j1")
            self.assertTrue(back.store.provenance[n]["joint"])
        self.assertTrue(mh.has(back, Y, 4))
        self.assertTrue(back.admitted(X) and back.admitted(Y))
        # CLEAR is the way out with the list kept: gone from the file
        pc = self.plugin({Y: [1, 2]}, names)
        pc.store.clear(X)
        pc._forget_profile([X])
        pc.save_profile()
        self.assertFalse(any(pts for per in mh.saved(pc)["steppers"][X][
            "tables"].values() for pts in per.values()))
        self.assertEqual(mh.saved(pc)["steppers"][Y], steppers[Y])

    def test_nothing_measures_or_writes_them(self):
        steppers = {n: jentry([1, 2, 4]) for n in (X, Y)}
        steppers[X1_] = entry([1, 2, 4], source="s1")
        pc = self.plugin({X1_: [1, 2]}, (X, Y, X1_), steppers)
        before = pc.store.snapshot()
        text = "stepper_x: " + pc.real.JOINT_MIX
        # a calibration of any kind: on its own, MERGE=1, WARM=1
        for params in ({}, {"MERGE": 1, "SPEEDS": "60"}, {"WARM": 1},
                       {"HARMONICS": "1,2"}):
            with self.assertRaises(Err) as e:
                tr.construct(pc, groups=[[X]], **params)
            self.assertIn(text, str(e.exception), params)
        with self.assertRaises(Err) as e:
            tr.construct(pc)
        self.assertIn("stepper_x, stepper_y: " + pc.real.JOINT_MIX,
                      str(e.exception))
        # the motor that has no joint tables calibrates
        self.assertEqual(tr.construct(pc, groups=[[X1_]]).leaders, [X1_])
        # REFIT
        pc.get_names = types.MethodType(pc.real.get_names, pc)
        pc.resolve_file = lambda f: os.path.join(self.d, f)
        with self.assertRaises(Err) as e:
            pc.real.cmd_REFIT(pc, tr.Gcmd(REPORT="calibration-s1.json",
                                          STEPPER=X))
        self.assertIn("refit: " + text, str(e.exception))
        # JOINT=1 itself, whatever the motors
        gcmd = tr.Gcmd(JOINT=1, STEPPER=X1_)
        with self.assertRaises(Err) as e:
            pc.real.cmd_CALIBRATE(pc, gcmd)
        self.assertIn("JOINT=1 cannot be combined with harmonics_<stepper> "
                      "(harmonics_stepper_x1)", str(e.exception))
        self.assertEqual(pc.store.snapshot(), before)

    @unittest.skipIf(np is None, "numpy needed")
    def test_trim_and_file_arms(self):
        trim_ = load("trim")
        v = mh.Verify().make({Y: [1, 2]})
        v.gcmd = types.SimpleNamespace(error=Err,
                                       get_int=lambda k, d=0: d)
        hs = [1, 2, 4]
        path = os.path.join(self.d, "joint.json")
        v.pc.resolve_file = lambda f: path
        v.pc.names = [X, Y]
        v.pc.steppers = {X: tm.Stepper(), Y: tm.Stepper()}
        v.pc.JOINT_MIX = mh.plugin_class().JOINT_MIX
        profiles.write_atomic(path, {
            "version": 2, "plugin": "phase_correction", "saved": "t",
            "harmonics": hs, "steppers": {n: jentry(hs) for n in (X, Y)}})
        # a list configured: no joint tables as an arm
        v.pc.harmonics_cfg = {Y: [1, 2]}
        with self.assertRaises(Err) as e:
            v.arm_tables("file:joint.json", X)
        self.assertIn("ARMS file:joint.json: stepper_x: " + v.pc.JOINT_MIX,
                      str(e.exception))
        # none configured: the whole unit or nothing
        v.pc.harmonics_cfg = {}
        v.pc.harmonics_of = lambda n: list(hs)
        v.pc.motor_harmonics = None
        self.assertTrue(v.arm_tables("file:joint.json", X)[1][4])
        v.names = [X]           # VERIFY STEPPER=stepper_x
        with self.assertRaises(Err) as e:
            v.arm_tables("file:joint.json", X)
        self.assertIn("stepper_x was calibrated together with stepper_y "
                      "(JOINT=1): the arm would install its tables without "
                      "theirs", str(e.exception))
        # TRIM: refused when it is made, before any stroke
        made = []
        real = trim_.Verification.__init__
        trim_.Verification.__init__ = lambda self_, pc, gcmd: (
            made.append(1), setattr(self_, "names", [X, Y]))[0]
        try:
            pc = types.SimpleNamespace(joint_mix=lambda names: "no: %s"
                                       % ",".join(names))
            with self.assertRaises(Err) as e:
                trim_.Trim(pc, tr.Gcmd())
            self.assertEqual(str(e.exception), "no: stepper_x,stepper_y")
        finally:
            trim_.Verification.__init__ = real

    def test_joint_unit_is_admitted_as_a_whole(self):
        # no list configured.  Y's driver setup changed: X's share of the
        # joint calibration must not run alone (0.15.2 let it)
        names = self.FOUR + ["stepper_z"]
        steppers = {n: jentry([1, 2, 4]) for n in self.FOUR}
        steppers["stepper_z"] = entry([1])
        pc = self.plugin({}, names, steppers)
        self.assertEqual(sorted(pc.unit_of(X)), sorted(self.FOUR))
        self.assertEqual(pc.unit_of("stepper_z"), ["stepper_z"])
        pc.steppers[Y].fp = dict(FP, run_current=0.8)
        problems, _ = self.check(pc)
        self.assertEqual(sorted(problems), [Y])
        for n in self.FOUR:
            self.assertFalse(pc.admitted(n), n)
            self.assertIn("stepper_y: run_current", pc.group_problem_text(n))
        self.assertTrue(pc.admitted("stepper_z"))
        pc.forced = True
        self.assertTrue(pc.admitted(X))
        pc.forced = False
        # the angle reference of one of them: the stepper's own check
        stepper = load("stepper")
        st = stepper.CorrectedStepper.__new__(stepper.CorrectedStepper)
        st.pc, st.name = pc, X
        pc.steppers[Y].fp = dict(FP)
        self.check(pc)
        pc.enabled, pc.broken = True, None
        pc.is_active = types.MethodType(pc.real.is_active, pc)
        refs = {n: 1 for n in names}
        for n in names:
            pc.steppers[n].reference = (lambda n=n: refs[n])
        st.flib = types.SimpleNamespace(itersolve_get_trapq=lambda cur: 7)
        pc.toolhead = types.SimpleNamespace(get_trapq=lambda: 7)
        self.assertTrue(st.wanted(None))
        refs[Y1_] = None
        self.assertFalse(st.wanted(None))
        # another calibration's motor does not hold them back
        refs[Y1_], refs["stepper_z"] = 1, None
        self.assertTrue(st.wanted(None))
        # two joint calibrations are two units; without a recorded
        # session joint tables count as one
        pc = self.plugin({}, self.FOUR, {
            X: jentry([1]), X1_: jentry([1]),
            Y: jentry([1], source="j2"), Y1_: jentry([1], source="j2")})
        self.assertEqual(sorted(pc.unit_of(X)), [X, X1_])
        self.assertEqual(sorted(pc.unit_of(Y1_)), [Y, Y1_])


class Refit(unittest.TestCase):
    def report(self, offset=0.0, **st):
        rows = [dict(tm.row(v, s, h), stepper=X)
                for v in (20.0, 60.0) for s in (1, -1) for h in (1, 2)]
        return {"type": "calibration", "schema": 3, "session": "s2",
                "harmonics": [1, 2], "meta": {"time": "t"},
                "steppers": {X: dict({
                    "members": [X, X1],
                    "member_frames": {X1: {
                        "members": [X, X1], "leader": X, "frame": "leader",
                        "rel": 1, "offset": offset}},
                    "speeds": [20.0, 60.0],
                    "fingerprints": {X: dict(FP), X1: dict(FP)},
                    "fingerprint": dict(FP), "report": rows}, **st)}}

    def store(self, offset):
        store = tables.TableStore([X, X1], [1, 2, 4])
        h4 = {d: {4: PTS} for d in (0, 1)}
        store.replace(X, h4, {"fingerprint": dict(FP), "source": "s1",
                              "group": {"members": [X, X1], "leader": X,
                                        "frame": "own", "rel": 1,
                                        "offset": None}})
        store.replace(X1, h4, {"fingerprint": dict(FP), "source": "s1",
                               "group": {"members": [X, X1], "leader": X,
                                         "frame": "leader", "rel": 1,
                                         "offset": offset}})
        return store

    def test_followers_kept_harmonic_needs_its_angle(self):
        # an H1/H2 report made at offset 0; the follower's H4 was turned
        # by 1 rad.  Kept under the report's offset it would be checked
        # (and trusted) at the wrong angle
        with self.assertRaises(profiles.ProfileError) as e:
            tables.refit(self.store(1.0), self.report(0.0), "table",
                         [X, X1])
        self.assertIn("stepper_x1: the report has no H4", str(e.exception))
        self.assertIn("another angle between the motors of the group "
                      "(offset 1.0 rad, the report's 0.0)", str(e.exception))
        # the same angle: H4 kept, as before
        out, _ = tables.refit(self.store(0.5), self.report(0.5), "table",
                              [X, X1])
        for n in (X, X1):
            self.assertEqual([tuple(p) for p in out[n][0][1][4]],
                             [tuple(p) for p in PTS])
            self.assertTrue(out[n][0][1][1])
        self.assertEqual(out[X1][1]["group"]["offset"], 0.5)
        # nothing kept (no H4 there): any angle
        store = tables.TableStore([X, X1], [1, 2, 4])
        tables.refit(store, self.report(0.0), "table", [X, X1])

    def test_malformed_harmonics_of_a_motor(self):
        # "harmonics": [] read as "the report's" would clear a table the
        # report never measured (here: with the report's 1, 2, 4)
        for bad in ([], [1, 8], [1, 1], "1", [True], {}, None):
            rep = self.report(0.5, harmonics=bad)
            rep["harmonics"] = [1, 2, 4]
            store = self.store(0.5)
            with self.assertRaises(profiles.ProfileError) as e:
                tables.refit(store, rep, "table", [X, X1])
            self.assertIn("not a selection from the report's harmonics",
                          str(e.exception))
            self.assertTrue(store.tables[X][1][4])
        rep = self.report(0.5, harmonics=[1, 2])
        rep["harmonics"] = [1, 2, 4]
        out, _ = tables.refit(self.store(0.5), rep, "table", [X, X1])
        self.assertTrue(out[X][0][1][4])        # kept, not cleared


class Band(tr.Mo):
    """An accelerometer that measures up to 100 Hz."""

    def measurable(self, h, v):
        return h * v / self.period <= 100.0


@unittest.skipIf(np is None, "numpy needed")
class NothingToMeasure(tr.Base):
    def test_harmonics_checked_before_suggested_filters_motors(self):
        # X has a suggestion, Y neither one nor H4: refused for Y, not
        # started for X alone
        cal = tr.make(self.d, "s1", mh.Pc(self.d, [X, Y]))
        cal.gaps = False
        tr.run(cal)
        pc = mh.restart(cal.pc, {Y: [1, 2]})
        seen = []
        real = tm.calibrate.Calibration.load_suggested

        def load_suggested(self_):
            seen.append(1)
            self_.groups, self_.leaders, self_.names = [[X]], [X], [X]
            return {X: [30.0]}
        tm.calibrate.Calibration.load_suggested = load_suggested
        try:
            with self.assertRaises(Err) as e:
                tr.construct(pc, SPEEDS="suggested", MERGE=1, HARMONICS="4")
            self.assertIn("HARMONICS=4: stepper_y has none of them",
                          str(e.exception))
            self.assertEqual(seen, [])
            # what both motors have: the suggestions are read
            cal = tr.construct(pc, SPEEDS="suggested", MERGE=1,
                               HARMONICS="1,2")
            self.assertEqual((seen, cal.leaders), ([1], [X]))
        finally:
            tm.calibrate.Calibration.load_suggested = real

    def cal(self, sets):
        cal = tr.make(self.d, "s1", mh.Pc(self.d, [X, Y], sets))
        cal.motors = {n: Band(n) for n in (X, Y)}
        return cal

    def test_speeds_above_the_band_are_not_run(self):
        # period 0.8 mm, band 100 Hz: H4 up to 20 mm/s, H1 up to 80
        cal = self.cal({X: [4]})
        plans = {n: tm.plan_of([20.0, 40.0, 80.0, 120.0]) for n in (X, Y)}
        out = cal.measurable_plans(plans)
        # the plan itself stays whole (the tables are built from it)
        self.assertEqual(out, plans)
        self.assertIn("stepper_x: no strokes at 40,80,120 mm/s - H4 is "
                      "above what the accelerometer measures there",
                      cal.lines)
        self.assertTrue(cal.nothing_at(cal.motors[X], 40.0))
        self.assertFalse(cal.nothing_at(cal.motors[Y], 40.0))
        # the run itself: no stroke of X above 20 mm/s
        cal.gaps = False
        cal.prepare = lambda: out
        cal.run()
        self.assertEqual(set(m for m in cal.moves if m.startswith(
            "run " + X)), {"run %s 20" % X})
        self.assertEqual(tr.knots(cal.pc, X, 4), [20.0])
        self.assertNotIn("run %s 120" % Y, cal.moves)
        self.assertEqual(tr.read(cal.pc, "s1")["steppers"][X]["speeds"],
                         [20.0, 40.0, 80.0, 120.0])

    def test_motor_without_a_measurable_speed_is_refused(self):
        cal = self.cal({X: [4]})
        with self.assertRaises(Err) as e:
            cal.measurable_plans({X: tm.plan_of([40.0, 80.0]),
                                  Y: tm.plan_of([40.0])})
        self.assertIn("stepper_x: nothing to measure - at 40,80 mm/s H4 "
                      "is above what the accelerometer measures",
                      str(e.exception))
        self.assertEqual(cal.moves, [])
        # HARMONICS= narrows it the same way
        cal = self.cal({})
        cal.hs = [8]
        with self.assertRaises(Err):
            cal.measurable_plans({X: tm.plan_of([20.0])})

    def test_gap_point_above_the_band_is_planned_not_run(self):
        # as in 0.15.2 the suggested speed takes its place in the plan
        cal = self.cal({X: [4]})
        cal.gaps = True
        cal.merges = {}
        rows = [dict(tm.row(v, d, 4, cmath.rect(0.01, 2.5 * i)),
                     stepper=X)
                for i, v in enumerate((10.0, 60.0)) for d in (1, -1)]
        extra = cal.gap_plan(cal.motors[X], tm.plan_of([10.0, 60.0]), rows)
        self.assertTrue(extra)
        self.assertTrue(any(cal.nothing_at(cal.motors[X], v)
                            for v, _ in extra))


@unittest.skipIf(np is None, "numpy needed")
class AfterTheMoves(unittest.TestCase):
    def test_verify_moves(self):
        # MOVES=1: the measured "motor" is a move, no stepper of the
        # table store (KeyError after all the strokes)
        v = mh.Verify().make({})
        v.pc.store.tables = {
            X: {1: {1: [(20.0, 0.01, 0.0)], 2: [], 4: []},
                0: {1: [], 2: [], 4: []}},
            Y: {1: {1: [], 2: [(60.0, 0.01, 0.0)], 4: []},
                0: {1: [], 2: [], 4: []}}}
        move = v.motors[X]
        move.name = move.label = "move X"
        move.members = [X, Y]
        v.motors, v.leaders = {"move X": move}, ["move X"]
        v.by_moves, v.moves = True, {"move X": [[X, 1], [Y, 1]]}
        self.assertEqual(v.knots_of("move X"), [20.0, 60.0])
        self.assertEqual(v.knots_of(X), [20.0])
        plans = {"move X": [(200.0, 10.0), (240.0, 10.0)]}
        rows, spec = v.measure_arms(plans, {})
        v.finish(plans, rows, spec)
        text = "\n".join(v.lines)
        self.assertIn("move X: motor vibration", text)
        # 200 / 240 mm/s against tables of 20-60 mm/s
        self.assertIn("outside the calibrated speeds 20-60 mm/s", text)
        # a sweep reads the calibration speeds the same way
        v.lines[:] = []
        v.sweep = ("mm", 200.0, 240.0, 40.0)
        v.finish(plans, rows, spec)
        self.assertEqual(v.reports[-1]["sweep"]["move X"]["knots"],
                         [20.0, 60.0])

    def test_verify_arms_one_rule(self):
        v = mh.Verify().make({Y: [1, 2]})
        v.gcmd = types.SimpleNamespace(error=Err)
        v.pc.store.tables = {n: {d: {h: [(20.0, 0.01, 0.0)]
                                     if h in v.pc.harmonics_of(n) else []
                                     for h in (1, 2, 4)} for d in (0, 1)}
                             for n in (X, Y)}
        for arm in ("h4", "h1+h4"):
            with self.assertRaises(Err) as e:
                v.arm_tables(arm, Y)
            self.assertIn("ARMS %s: stepper_y has no H4 (its harmonics: "
                          "1, 2)" % arm, str(e.exception))
            self.assertTrue(v.arm_tables(arm, X)[1][4])
        self.assertTrue(v.arm_tables("h1+h2", Y)[1][2])

    def test_live_without_a_change_to_give(self):
        # the harmonic reads 0.00 um without the correction: no ratio
        lv = live.LiveView.__new__(live.LiveView)
        lv.raw, lv.lines = None, []
        lv.info = lv.lines.append
        lv.axes_note = lambda: None
        lv.finish(X, 40.0, [4], [("off", {4: 0.0}), ("on", {4: 0.0}),
                                 ("off", {4: 0.0}), ("on", {4: 0.00001})])
        self.assertIn("stepper_x at 40 mm/s: motor harmonics 0.00 -> 0.00 "
                      "um (too small to compare; 2 off / 2 on strokes)",
                      lv.lines[0])
        lv.lines[:] = []
        lv.finish(X, 40.0, [4], [("off", {4: 2.0}), ("on", {4: 0.5})])
        self.assertIn("(-75%; 1 off / 1 on strokes)", lv.lines[0])


class Trim(unittest.TestCase):
    def rows(self):
        out = []
        # an H4-only motor: 60 mm/s gets 50 % worse with the fitted gain;
        # H1 (not this motor's) is noisy
        for v, on, tr_ in ((20.0, 1.0, 0.2), (60.0, 0.4, 0.6)):
            for arm, x in (("on", on), ("trim", tr_)):
                out.append({"stepper": X, "arm": arm, "speed": v, "dir": 1,
                            "disp_harm": x,
                            "noise_h": {1: 0.3, 2: 0.0, 4: 0.01}})
        return out

    def test_noise_of_the_motors_own_harmonics(self):
        keep, on, tr_, worse = trim.judge(self.rows(), X, [4])
        self.assertFalse(keep)
        self.assertEqual(worse, ["60+"])
        # counted with H1's noise the worse speed passed
        keep, _, _, worse = trim.judge(self.rows(), X)
        self.assertTrue(keep)
        self.assertEqual(worse, [])
        # report rows have string keys
        rows = [dict(r, noise_h={str(h): x for h, x in r["noise_h"].items()})
                for r in self.rows()]
        self.assertEqual(trim.judge(rows, X, [4])[3], ["60+"])


@unittest.skipIf(np is None, "numpy needed")
class AsBefore(tr.Base):
    """A plan whose top speed is out of the accelerometer's band: only the
    strokes are left out.  The tables are those of 0.15.2, where the
    strokes ran and gave no row (the plan speeds and vtop decide where a
    table tapers to zero)."""
    PLAN = [40.0, 80.0, 160.0]      # 100 Hz band: nothing at 160 mm/s

    def run_it(self, old):
        self.fresh()
        cal = tr.make(self.d, "s1", mh.Pc(self.d, [X, Y]), (X,))
        cal.motors = {X: Band(X)}
        cal.gaps = False
        if old:
            cal.nothing_at = lambda m, v: False     # 0.15.2: strokes run
        plans = {X: tm.plan_of(self.PLAN)}
        self.assertIs(cal.measurable_plans(plans), plans)
        cal.prepare = lambda: plans
        cal.run()
        return cal

    def test_tables_of_a_plan_with_an_unmeasurable_top_speed(self):
        new, old = self.run_it(False), self.run_it(True)
        self.assertIn("run %s 160" % X, old.moves)
        self.assertNotIn("run %s 160" % X, new.moves)
        self.assertEqual(new.pc.store.tables[X], old.pc.store.tables[X])
        for d in (0, 1):
            h1 = new.pc.store.tables[X][d][1]
            # measured at 40 and 80; tapered to zero between 80 and 160,
            # not held up to the top
            self.assertEqual([p[0] for p in h1 if p[1] > 0], [40.0, 80.0])
            self.assertTrue([p for p in h1 if 80.0 < p[0] < 160.0
                             and p[1] == 0.0], h1)
        a, b = (tr.read(c.pc, "s1")["steppers"][X] for c in (new, old))
        self.assertEqual(a["speeds"], self.PLAN)
        for k in ("speeds", "tables", "report", "notes", "gap_points"):
            self.assertEqual(a[k], b[k], k)

    def test_merge_and_gaps_keep_the_plan_too(self):
        # MERGE=1 of an out-of-band speed next to measurable ones
        def merged(old):
            self.fresh()
            cal = tr.make(self.d, "s1", mh.Pc(self.d, [X, Y]), (X,))
            cal.motors = {X: Band(X)}
            cal.gaps = False
            tr.run(cal, {X: [20.0, 40.0]})
            cal = tr.make(self.d, "s2", cal.pc, (X,))
            cal.motors = {X: Band(X)}
            cal.gaps = True
            if old:
                cal.nothing_at = lambda m, v: False
            tr.run(cal, {X: [80.0, 160.0]}, True)
            return cal
        new, old = merged(False), merged(True)
        self.assertNotIn("run %s 160" % X, new.moves)
        self.assertEqual(new.pc.store.tables[X], old.pc.store.tables[X])
        a, b = (tr.read(c.pc, "s2")["steppers"][X] for c in (new, old))
        for k in ("speeds", "tables", "gap_points", "merged"):
            self.assertEqual(a[k], b[k], k)
        self.assertIn(160.0, a["speeds"])

    def test_merge_with_a_gap_speed_the_sensor_cannot_measure(self):
        # calibrated at 120 and 200 mm/s; MERGE=1 of 90 mm/s with an
        # accelerometer of a narrower band, for which the suggested
        # 160 mm/s is out of reach.  160 stays a speed of the plan (H4
        # at zero through it), it only gets no strokes
        class Narrow(tr.Mo):
            def measurable(self, h, v):
                return h * v / self.period <= 120.0

        def merged(old):
            self.fresh()
            cal = tr.make(self.d, "s1", mh.Pc(self.d, [X, Y]), (X,))
            cal.gaps = False
            tr.run(cal, {X: [120.0, 200.0]})
            cal = tr.make(self.d, "s2", cal.pc, (X,))
            cal.motors = {X: Narrow(X)}
            cal.gaps = True
            if old:
                cal.nothing_at = lambda m, v: False
            tr.run(cal, {X: [90.0]}, True)
            return cal
        new, old = merged(False), merged(True)
        a, b = (tr.read(c.pc, "s2")["steppers"][X] for c in (new, old))
        gaps = a["gap_points"]
        self.assertTrue(gaps)
        for v in gaps:      # all out of the narrow band's reach
            self.assertIn("run %s %g" % (X, v), old.moves)
            self.assertNotIn("run %s %g" % (X, v), new.moves)
        self.assertIn("run %s 90" % X, new.moves)
        self.assertEqual(new.pc.store.tables[X], old.pc.store.tables[X])
        for k in ("speeds", "tables", "gap_points", "notes", "report"):
            self.assertEqual(a[k], b[k], k)
        self.assertEqual(a["speeds"], sorted([90.0, 120.0, 200.0] + gaps))

    def test_split(self):
        import test_split as ts

        def tabs(old):
            cal = ts.make_cal(ts.unlike_plant())
            m = ts.motor()
            m.measurable = lambda h, v: v < 100.0
            runs = []
            cruise = cal.cruise
            cal.cruise = lambda m_, v, *a, **k: (runs.append(v),
                                                 cruise(m_, v, *a, **k))[1]
            if old:
                cal.nothing_at = lambda m_, v: False
            out = ts.split_calibrate.calibrate_group(
                cal, m, [(ts.V, 30.0), (160.0, 30.0)])
            return out, runs, cal
        (new, runs, _), (old, runs_old, _) = tabs(False), tabs(True)
        self.assertIn(160.0, runs_old)
        self.assertNotIn(160.0, runs)
        self.assertEqual(new[0], old[0])        # tables per member
        self.assertEqual(new[2], old[2])        # notes
        self.assertEqual(len(new[1]), len(old[1]))


@unittest.skipIf(np is None, "numpy needed")
class RetentionAgain(tr.Base):
    def test_clear_then_save_keeps_nothing_hidden(self):
        pc = mh.Pc(self.d, [X, Y], {Y: [1, 2]})
        write_profile(pc, {X: entry(HS), Y: entry([4], source="s9")})
        pc._load_profile()
        self.assertIn(Y, pc.unchanged_profile_ids())
        # PHASE_CORRECTION_CLEAR STEPPER=stepper_y, the real command
        pc.check_not_printing = lambda gcmd: None
        pc.get_names = types.MethodType(pc.real.get_names, pc)
        pc._forget_profile = types.MethodType(pc.real._forget_profile, pc)
        said = []
        gcmd = tr.Gcmd(STEPPER=Y)
        gcmd.respond_info = said.append
        pc.real.cmd_CLEAR(pc, gcmd)
        self.assertEqual(said, ["cleared"])
        self.assertEqual(pc.unchanged_profile_ids(), {})
        self.assertEqual(pc._unused_note(Y), [])
        pc.save_profile()
        y = mh.saved(pc)["steppers"][Y]
        self.assertFalse(any(pts for per in y["tables"].values()
                             for pts in per.values()))
        self.assertIsNone(y["fingerprint"])
        self.assertNotIn("source", y)
        # X was not cleared
        self.assertTrue(mh.saved(pc)["steppers"][X]["tables"]["pos"]["4"])
        back = mh.restart(pc, {})
        self.assertFalse(back.store.has(Y))

    def test_refit_with_another_model_drops_the_hidden_tables(self):
        # only H4 in use; H1 / H2 / H8 of the "table" model hidden.  The
        # same report refitted as "static" gives the same H4 points: the
        # hidden tables must not be saved as part of a "static" entry
        cal = tr.make(self.d, "s1", mh.Pc(self.d, [X, Y]))
        cal.gaps = False
        tr.run(cal)
        pc = mh.restart(cal.pc, {Y: [4]})
        ids = pc.tables_ids()
        self.assertEqual(pc._profile_unused[Y], [1, 2, 8])
        res, _ = tables.refit(pc.store, tr.read(pc, "s1"), "static", [Y])
        pc.store.replace(Y, *res[Y])
        self.assertEqual(pc.tables_ids(), ids)      # the same H4 points
        self.assertEqual(pc.store.provenance[Y]["source"], "s1")
        self.assertEqual(pc.unchanged_profile_ids(), {})
        pc.save_profile()
        y = mh.saved(pc)["steppers"][Y]
        self.assertEqual(y["model"], "static")
        for dn in ("pos", "neg"):
            self.assertEqual([bool(y["tables"][dn][str(h)]) for h in HS],
                             [False, False, True, False])
        # the same model again: still the loaded tables, hidden ones stay
        pc = mh.restart(cal.pc, {Y: [4]})
        write_profile(pc, {X: entry(HS), Y: entry(HS, source="s1")})
        pc._load_profile()
        prov = dict(pc.store.provenance[Y])
        pc.store.replace(Y, pc.store.copy(Y), prov)
        pc.save_profile()
        self.assertTrue(mh.saved(pc)["steppers"][Y]["tables"]["pos"]["1"])


@unittest.skipIf(np is None, "numpy needed")
class JointBand(unittest.TestCase):
    def test_nothing_measurable_is_refused_before_moving(self):
        jc = load("joint_calibrate")
        cal = jc.JointCalibration.__new__(jc.JointCalibration)
        cal.hs = [4]
        cal.gcmd = types.SimpleNamespace(error=Err)
        tests = [{"m": Band(X)}]
        with self.assertRaises(Err) as e:
            cal.check_measurable(tests, [40.0, 80.0])
        self.assertIn("JOINT=1: nothing to measure - at 40,80 mm/s H4 is "
                      "above what the accelerometer measures",
                      str(e.exception))
        cal.check_measurable(tests, [20.0, 80.0])
        cal.hs = [1, 4]
        cal.check_measurable(tests, [80.0])


class NullHarmonics(unittest.TestCase):
    def test_merge_reads_null_as_damage(self):
        rep = {"harmonics": [1, 2, 4]}
        self.assertEqual(merge.entry_harmonics(rep, {}), [1, 2, 4])
        with self.assertRaises(merge.MergeError):
            merge.entry_harmonics(rep, {"harmonics": None})
        self.assertEqual(tables.report_harmonics(rep, {}), [1, 2, 4])
        with self.assertRaises(profiles.ProfileError):
            tables.report_harmonics(rep, {"harmonics": None})


NODE = None
try:
    import shutil
    NODE = shutil.which("node") or shutil.which("nodejs")
except Exception:
    pass

PANEL_JS = r"""
const fs = require("fs");
const L = fs.readFileSync(process.argv[2], "utf8").split("\n");
const cut = (a, b) => L.slice(L.findIndex(l => l.startsWith(a)), L.findIndex(l => l.startsWith(b))).join("\n");
let P = null;
const mergeTarget = new Function("pc", cut("const leaders =", "function resultsDir") + "\n" + cut("function mergeTarget", "function axesWarn") + "\nreturn mergeTarget;")(() => P);
const cases = JSON.parse(fs.readFileSync(0, "utf8"));
console.log(JSON.stringify(cases.map(c => { P = c.p; const t = mergeTarget(c.data, c.n); return t && t.harmonics; })));
"""


@unittest.skipIf(NODE is None, "no node")
class PanelButton(unittest.TestCase):
    """"Measure these speeds" of a calibration report (mergeTarget)."""

    def test_button(self):
        import json
        import subprocess
        import tempfile

        def status(y=(1, 2, 4)):
            return {"steppers": [X, Y], "harmonics": [1, 2, 4],
                    "groups": {}, "speeds": {"merge": True},
                    "sources": {X: "s1", Y: "s1"},
                    "motor_harmonics": {X: [1, 2, 4], Y: list(y)}}

        def rep(hs, cal=None, then=None):
            st = {}
            if cal is not None:
                st["harmonics"] = cal
            if then is not None:
                st["motor_harmonics"] = then
            return {"session": "s1", "harmonics": hs, "axes": "along",
                    "steppers": {X: dict(st), Y: dict(st)}}
        cases = [
            # HARMONICS=4 on a config without lists per motor: offered
            (status(), rep([4], [4], [1, 2, 4]), Y, [4]),
            # the same from a plugin before the fields
            (status(), rep([4]), Y, [4]),
            # all of the motor's list
            (status([1, 2]), rep([1, 2, 4], [1, 2], [1, 2]), Y, [1, 2]),
            # the motor's list grew / shrank since
            (status(), rep([1, 2, 4], [1, 2], [1, 2]), Y, None),
            (status([1, 2]), rep([1, 2, 4], [1, 2, 4], [1, 2, 4]), Y,
             None),
            (status([1, 2]), rep([1, 2], [1, 2], [1, 2, 4]), Y, None),
            # an old report with a harmonic the motor lost
            (status([1, 2]), rep([1, 2, 4]), Y, None),
            (status([1, 2]), rep([1, 2, 4]), X, [1, 2, 4]),
            # a plugin without motor_harmonics in its status
            ({k: v for k, v in status().items() if k != "motor_harmonics"},
             rep([4]), Y, [4])]
        html = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                            "..", "web", "index.html")
        with tempfile.TemporaryDirectory() as d:
            js = os.path.join(d, "t.js")
            with open(js, "w") as f:
                f.write(PANEL_JS)
            r = subprocess.run(
                [NODE, js, html], capture_output=True, text=True,
                input=json.dumps([{"p": p, "data": data, "n": n}
                                  for p, data, n, _ in cases]))
        self.assertEqual(r.returncode, 0, r.stderr[-2000:])
        self.assertEqual(json.loads(r.stdout), [c[3] for c in cases])


def keep_left_out_0152(data, loaded, unchanged):
    """profiles.keep_left_out() of 0.15.2, as released."""
    if not unchanged or not isinstance(loaded, dict):
        return data
    ph = loaded.get("harmonics")
    if not isinstance(ph, list):
        return data
    extra = [h for h in ph if isinstance(h, int) and h not in
             data["harmonics"]]
    src = loaded.get("steppers") or {}
    kept = set()
    for n in unchanged:
        t = ((src.get(n) or {}).get("tables") or {})
        dst = data["steppers"].get(n)
        if dst is None or not isinstance(t, dict):
            continue
        for dn in ("pos", "neg"):
            per = t.get(dn) or {}
            for h in extra:
                pts = per.get(str(h))
                if pts:
                    dst["tables"][dn][str(h)] = pts
                    kept.add(h)
    if kept:
        data["harmonics"] = sorted(set(data["harmonics"]) | kept)
    return data


class PlainRetention(unittest.TestCase):
    """No harmonics_<stepper> anywhere, H8 left out of `harmonics`: what
    a save keeps is what 0.15.2 kept (its rule: the points in use are
    the loaded ones), also for a motor whose only table is H8, after a
    CLEAR and after the same points got another calibration's name."""

    def setUp(self):
        import tempfile
        self._tmp = tempfile.TemporaryDirectory()
        pc = mh.Pc(self._tmp.name, [X, Y])
        pc.harmonics = [1, 2, 4]
        pc.store.harmonics = [1, 2, 4]
        pc.motor_harmonics.update({X: [1, 2, 4], Y: [1, 2, 4]})
        pc.store.tables = {n: profiles.empty_tables([1, 2, 4])
                           for n in (X, Y)}
        write_profile(pc, {X: entry(HS), Y: entry([8], source="s9")})
        pc._load_profile()
        self.pc = pc

    def tearDown(self):
        self._tmp.cleanup()

    def as_0152(self):
        """The steppers / harmonics 0.15.2 would write now."""
        pc = self.pc
        ids = pc.tables_ids()
        unchanged = {n: v for n, v in pc._profile_ids.items()
                     if ids.get(n) == pc._profile_base.get(n)}
        hs = set()
        for n in unchanged:
            hs.update(pc._profile_src[n][0])
        data = profiles.build(pc.names, pc.harmonics, pc.store.tables,
                              pc.store.provenance)
        keep_left_out_0152(data, {
            "harmonics": sorted(hs),
            "steppers": {n: pc._profile_src[n][1] for n in unchanged}},
            unchanged)
        return data["steppers"], data["harmonics"], unchanged

    def save(self):
        want, hs, unchanged = self.as_0152()
        self.assertEqual(self.pc.real.status_profile_ids(self.pc), unchanged)
        self.pc.save_profile()
        got = mh.saved(self.pc)
        self.assertEqual(got["steppers"], want)
        self.assertEqual(got["harmonics"], hs)
        return got["steppers"]

    def test_as_0152(self):
        pc = self.pc
        self.assertEqual(pc.harmonics_cfg, {})
        st = self.save()
        # the motor with only H8: its table stays, as in 0.15.2 without
        # a calibration of its own in the entry
        self.assertEqual(st[Y]["tables"]["pos"]["8"], PTS)
        self.assertIsNone(st[Y]["fingerprint"])
        self.assertTrue(st[X]["tables"]["neg"]["8"])
        # CLEAR (the real command) of that motor: nothing in use before
        # or after, its H8 and profile id stay
        pc.check_not_printing = lambda gcmd: None
        pc.get_names = types.MethodType(pc.real.get_names, pc)
        gcmd = tr.Gcmd(STEPPER=Y)
        gcmd.respond_info = lambda msg: None
        pc.real.cmd_CLEAR(pc, gcmd)
        self.assertIn(Y, pc.unchanged_profile_ids())
        self.assertEqual(self.save()[Y]["tables"]["pos"]["8"], PTS)
        # the same points in use under another source, time and model
        pc.store.replace(X, pc.store.copy(X), {
            "fingerprint": dict(FP), "calibrated": "2026-12-09 09:00:00",
            "source": "s7", "model": "static"})
        self.assertIn(X, pc.unchanged_profile_ids())
        st = self.save()
        self.assertEqual(st[X]["source"], "s7")
        self.assertTrue(st[X]["tables"]["pos"]["8"])
        # other points: dropped, then as now
        pc.store.replace(X, {d: {1: PTS} for d in (0, 1)}, {
            "fingerprint": dict(FP), "source": "s8"})
        self.assertNotIn("8", self.save()[X]["tables"]["pos"])


class LastRound(unittest.TestCase):
    def setUp(self):
        import tempfile
        self._tmp = tempfile.TemporaryDirectory()
        self.d = self._tmp.name

    def tearDown(self):
        self._tmp.cleanup()

    def plugin(self, sets, steppers, names=(X, Y)):
        pc = mh.Pc(self.d, list(names), sets)
        write_profile(pc, steppers)
        pc._load_profile()
        return pc

    def test_direction_null_is_refused_at_load(self):
        # "neg": null passed the loader and broke the save after the
        # strokes of an unrelated motor's calibration
        bad = jentry([1, 2, 4])
        bad["tables"]["neg"] = None
        pc = mh.Pc(self.d, [X, Y], {Y: [1, 2]})
        write_profile(pc, {X: bad, Y: entry([1, 2])})
        with self.assertRaises(Exception) as e:     # the plugin's own
            pc._load_profile()
        self.assertEqual(type(e.exception).__name__, "ProfileError")
        self.assertIn("stepper_x neg: not an object", str(e.exception))
        self.assertFalse(pc.store.has())
        with self.assertRaises(profiles.ProfileError):
            profiles.parse({"version": 2, "steppers": {X: bad}}, [X], HS)
        # a direction that is not there at all: no tables, as before
        ok = jentry([1])
        del ok["tables"]["neg"]
        parsed, _ = profiles.parse({"version": 2, "steppers": {X: ok}},
                                   [X], HS)
        self.assertEqual(parsed[X]["tables"][0][1], [])

    def test_save_never_fails_on_an_entry_it_keeps(self):
        # whatever such an entry holds (here put in behind the loader)
        pc = self.plugin({Y: [1, 2]}, {X: jentry([1, 2, 4]),
                                       Y: entry([1, 2])})
        for tabs in ({"pos": {"4": PTS}, "neg": None}, None, [],
                     {"pos": None, "neg": {"x": PTS, "4": []}}):
            weird = dict(jentry([4]), tables=tabs)
            pc._profile_src[X] = (pc._profile_src[X][0], weird)
            try:
                pc.save_profile()
            except Err:
                continue        # a command error: "profile NOT SAVED"
            self.assertEqual(mh.saved(pc)["steppers"][X], weird)
        # ... and whatever else goes wrong there is a command error
        pc._keep_joint_entries = lambda data: 1 / 0
        with self.assertRaises(Err) as e:
            pc.save_profile()
        self.assertIn("cannot keep the loaded profile's entries "
                      "(ZeroDivisionError", str(e.exception))

    def test_trim_gain_by_hand(self):
        pc = self.plugin({Y: [1, 2]}, {X: jentry([1, 2, 4]),
                                       Y: entry([1, 2])})
        for f in ("_trim_names", "set_trim", "trim_gain"):
            setattr(pc, f, types.MethodType(getattr(pc.real, f), pc))
        said = []

        def gcmd(**kw):
            return types.SimpleNamespace(
                error=Err, respond_info=said.append,
                get=lambda k, d=None: kw.get(k, d),
                get_int=lambda k, d=None, **_: int(kw.get(k, d)),
                get_float=lambda k, d=None, **_: kw.get(k, d))
        for params in ({"GAIN": 1.05}, {"GAIN": 1.05, "STEPPER": X}):
            with self.assertRaises(Err) as e:
                pc.real.cmd_TRIM(pc, gcmd(**params))
            self.assertIn("stepper_x: " + pc.real.JOINT_MIX,
                          str(e.exception))
            self.assertEqual(pc.store.trim, {})
        # the motor without joint tables; RESET=1 everywhere
        pc.real.cmd_TRIM(pc, gcmd(GAIN=1.05, STEPPER=Y))
        self.assertEqual(pc.store.trim_gain(Y), 1.05)
        pc.real.cmd_TRIM(pc, gcmd(RESET=1))
        self.assertEqual(pc.store.trim, {})
        self.assertEqual(len(said), 2)
        # no list configured: joint tables are trimmed as before
        pc = self.plugin({}, {X: jentry([1, 2, 4]), Y: entry([1, 2])})
        for f in ("_trim_names", "set_trim", "trim_gain"):
            setattr(pc, f, types.MethodType(getattr(pc.real, f), pc))
        pc.real.cmd_TRIM(pc, gcmd(GAIN=1.05, STEPPER=X))
        self.assertEqual(pc.store.trim_gain(X), 1.05)


class JointUnit(unittest.TestCase):
    """Tables of a JOINT=1 calibration are written and cleared as a whole
    unit only, with or without lists per motor (here: without)."""
    MSG = ("stepper_x has tables from a JOINT=1 calibration with "
           "stepper_y: recalibrate them together with JOINT=1, or "
           "PHASE_CORRECTION_CLEAR first")

    def setUp(self):
        import tempfile
        self._tmp = tempfile.TemporaryDirectory()
        self.d = self._tmp.name

    def tearDown(self):
        self._tmp.cleanup()

    def plugin(self, steppers, names=(X, Y, X1), sets=None):
        pc = mh.Pc(self.d, list(names), sets)
        write_profile(pc, steppers)
        pc._load_profile()
        pc.get_names = types.MethodType(pc.real.get_names, pc)
        pc.check_not_printing = lambda gcmd: None
        return pc

    def unit(self):
        return self.plugin({X: jentry(HS), Y: jentry(HS),
                            X1: entry(HS, source="s0")})

    def joint_run(self, pc, groups=None, **params):
        """JointCalibration(pc, gcmd) as far as its refusals go."""
        jc = load("joint_calibrate")
        real = tm.calibrate.Runner

        class Fake:
            @staticmethod
            def __init__(self, pc, gcmd):
                self.pc, self.gcmd = pc, gcmd
                self.cfg = {"speeds": None, "model": "table"}
                self.groups = [list(g) for g in
                               groups or [[n] for n in pc.names]]
                self.leaders = [g[0] for g in self.groups]
                self.names = [n for g in self.groups for n in g]
        tm.calibrate.Runner = Fake
        try:
            return jc.JointCalibration(pc, tr.Gcmd(**params))
        finally:
            tm.calibrate.Runner = real

    @unittest.skipIf(np is None, "numpy needed")
    def test_only_a_whole_joint_run_writes_them(self):
        pc = self.unit()
        self.assertEqual(pc.joint_unit(X), [X, Y])
        self.assertIsNone(pc.joint_unit(X1))
        before = pc.store.snapshot()
        # a calibration without JOINT=1: on its own, of both, some
        # harmonics, SPLIT=1, MERGE=1, WARM=1
        for groups, params in (([[X]], {}), (None, {}),
                               ([[X]], {"HARMONICS": "1,2"}),
                               ([[X]], {"SPLIT": 1}),
                               ([[X]], {"MERGE": 1, "SPEEDS": "60"}),
                               ([[X]], {"WARM": 1})):
            with self.assertRaises(Err) as e:
                tr.construct(pc, groups=groups, **params)
            self.assertEqual(str(e.exception), self.MSG, params)
        self.assertEqual(tr.construct(pc, groups=[[X1]]).leaders, [X1])
        # JOINT=1 of one motor of the two, or of some harmonics
        with self.assertRaises(Err) as e:
            self.joint_run(pc, [[X], [X1]])
        self.assertIn("stepper_x has tables from a JOINT=1 calibration "
                      "with stepper_y, and stepper_y is not selected: "
                      "recalibrate them together with JOINT=1",
                      str(e.exception))
        with self.assertRaises(Err) as e:
            self.joint_run(pc, HARMONICS="1,2")
        self.assertIn("also for H4, H8, which HARMONICS= leaves out: "
                      "recalibrate them together with JOINT=1 and all "
                      "harmonics, or PHASE_CORRECTION_CLEAR first",
                      str(e.exception))
        # the whole unit, all its harmonics (and more motors): fine
        self.assertIsNone(pc.joint_write([X, Y], HS))
        self.assertIsNone(pc.joint_write([X, Y, X1], HS))
        self.assertIsNone(pc.joint_write([X1]))
        # a harmonic the unit has no table for may be left out
        pc.store.replace(X, {d: {h: PTS for h in (1, 2)} for d in (0, 1)},
                         pc.store.provenance[X])
        pc.store.replace(Y, {d: {h: PTS for h in (1, 2)} for d in (0, 1)},
                         pc.store.provenance[Y])
        self.assertIsNone(pc.joint_write([X, Y], [1, 2]))
        pc.store.restore(before)
        # REFIT
        pc.resolve_file = lambda f: os.path.join(self.d, f)
        for params in ({"STEPPER": X}, {}, {"STEPPER": X, "OUT": "r.json"}):
            with self.assertRaises(Err) as e:
                pc.real.cmd_REFIT(pc, tr.Gcmd(REPORT="calibration-s1.json",
                                              **params))
            self.assertEqual(str(e.exception), "refit: " + self.MSG)
        self.assertEqual(pc.store.snapshot(), before)

    def test_trim_gain_of_the_whole_unit_only(self):
        pc = self.unit()
        for f in ("_trim_names", "set_trim", "trim_gain"):
            setattr(pc, f, types.MethodType(getattr(pc.real, f), pc))

        def gcmd(**kw):
            return types.SimpleNamespace(
                error=Err, respond_info=lambda msg: None,
                get=lambda k, d=None: kw.get(k, d),
                get_int=lambda k, d=None, **_: int(kw.get(k, d)),
                get_float=lambda k, d=None, **_: kw.get(k, d))
        with self.assertRaises(Err) as e:
            pc.real.cmd_TRIM(pc, gcmd(GAIN=1.05, STEPPER=X))
        self.assertIn("stepper_x has tables from a JOINT=1 calibration "
                      "with stepper_y, and stepper_y is not selected",
                      str(e.exception))
        self.assertEqual(pc.store.trim, {})
        pc.real.cmd_TRIM(pc, gcmd(GAIN=1.0, STEPPER=X))     # = reset
        pc.real.cmd_TRIM(pc, gcmd(RESET=1, STEPPER=X))
        pc.real.cmd_TRIM(pc, gcmd(GAIN=1.05))               # all of them
        self.assertEqual([pc.store.trim_gain(n) for n in pc.names],
                         [1.05] * 3)

    def test_clear_takes_the_whole_unit(self):
        pc = self.unit()
        said = []
        gcmd = tr.Gcmd(STEPPER=Y)
        gcmd.respond_info = said.append
        pc.real.cmd_CLEAR(pc, gcmd)
        self.assertEqual(said, ["cleared stepper_y, and with it: stepper_x "
                                "(tables of the same JOINT=1 calibration)"])
        self.assertEqual([pc.store.has(n) for n in pc.names],
                         [False, False, True])
        pc.save_profile()
        st = mh.saved(pc)["steppers"]
        for n in (X, Y):
            self.assertFalse(any(pts for per in st[n]["tables"].values()
                                 for pts in per.values()))
            self.assertNotIn("joint", st[n])
        # afterwards each motor calibrates on its own
        self.assertEqual(tr.construct(pc, groups=[[X]]).leaders, [X])
        # joint tables without a session: one unit; another session: not
        pc = self.plugin({X: jentry([1], source=None),
                          Y: jentry([1], source=None),
                          X1: jentry([1], source="j2")})
        gcmd = tr.Gcmd(STEPPER=X)
        gcmd.respond_info = said.append
        pc.real.cmd_CLEAR(pc, gcmd)
        self.assertEqual([pc.store.has(n) for n in pc.names],
                         [False, False, True])
        # a motor that is not of a joint calibration: as before
        pc = self.unit()
        gcmd = tr.Gcmd(STEPPER=X1)
        gcmd.respond_info = said.append
        pc.real.cmd_CLEAR(pc, gcmd)
        self.assertEqual(said[-1], "cleared")
        self.assertEqual([pc.store.has(n) for n in pc.names],
                         [True, True, False])

    def test_clear_leaves_nothing_hidden_of_the_unit(self):
        # H8 left out of `harmonics`: the joint H8 of both goes with a
        # CLEAR of one (0.15.2 kept a hidden-only motor's)
        pc = mh.Pc(self.d, [X, Y])
        pc.harmonics = pc.store.harmonics = [1, 2, 4]
        pc.motor_harmonics.update({X: [1, 2, 4], Y: [1, 2, 4]})
        pc.store.tables = {n: profiles.empty_tables([1, 2, 4])
                           for n in (X, Y)}
        write_profile(pc, {X: jentry(HS), Y: jentry([8])})
        pc._load_profile()
        self.assertEqual(pc.joint_unit(X), [X, Y])      # Y: hidden only
        pc.get_names = types.MethodType(pc.real.get_names, pc)
        pc.check_not_printing = lambda gcmd: None
        gcmd = tr.Gcmd(STEPPER=X)
        gcmd.respond_info = lambda msg: None
        pc.real.cmd_CLEAR(pc, gcmd)
        pc.save_profile()
        st = mh.saved(pc)
        self.assertEqual(st["harmonics"], [1, 2, 4])
        for n in (X, Y):
            self.assertFalse(any(pts for per in st["steppers"][n][
                "tables"].values() for pts in per.values()))

    @unittest.skipIf(np is None, "numpy needed")
    def test_joint_run_replaces_all_or_none(self):
        # a JOINT=1 run of X and Y in which nothing is accepted for Y:
        # X must not get the new session while Y keeps the old one
        jc = load("joint_calibrate")
        pc = self.unit()
        cal = jc.JointCalibration.__new__(jc.JointCalibration)
        cal.pc, cal.names, cal.hs = pc, [X, Y], list(HS)
        cal.model, cal.session = "table", "j2"
        cal.lines = []
        cal.info = cal.lines.append
        cal.motors = {n: types.SimpleNamespace(period=0.8) for n in (X, Y)}
        pc.group_frames = lambda: {}
        saved = pc.store.snapshot()
        for n in (X, Y):
            pc.store.clear(n)
        current = {(40.0, (X, d), 1): 0.01 + 0j for d in (0, 1)}
        cal.install_joint(current, [40.0], saved)
        self.assertEqual(cal.accepted, [])
        self.assertEqual(pc.store.snapshot(), saved)
        self.assertIn("stepper_y: nothing accepted, and it has tables of "
                      "a previous JOINT=1 calibration", cal.lines[0])
        # something for both: both replaced
        current.update({(40.0, (Y, d), 1): 0.01 + 0j for d in (0, 1)})
        cal.install_joint(current, [40.0], saved)
        self.assertEqual(cal.accepted, [X, Y])
        self.assertEqual([pc.store.provenance[n]["source"] for n in (X, Y)],
                         ["j2", "j2"])
        self.assertFalse(mh.has(pc, X, 4) or mh.has(pc, Y, 4))


class JointRetention(PlainRetention):
    """H8 left out of `harmonics`, no list per motor, tables of a JOINT=1
    calibration: kept as 0.15.2 kept them while they are the loaded
    calibration's - and, other than there, never under another name."""

    def setUp(self):
        PlainRetention.setUp(self)
        write_profile(self.pc, {X: jentry(HS), Y: jentry([8])})
        self.pc._load_profile()

    def test_as_0152(self):
        pc = self.pc
        st = self.save()
        self.assertTrue(st[X]["tables"]["pos"]["8"])
        self.assertEqual(st[Y]["tables"]["pos"]["8"], PTS)
        self.assertEqual((st[X]["source"], st[X]["joint"]), ("j1", True))
        self.save()
        # the same points in use under another calibration's name (what
        # a REFIT that reproduces them did): the joint H8 is not kept
        # under it.  0.15.2 kept it - this difference is meant
        want, _, unchanged = self.as_0152()
        pc.store.replace(X, pc.store.copy(X), {
            "fingerprint": dict(FP), "calibrated": "2026-12-09 09:00:00",
            "source": "s7", "model": "table"})
        want, _, unchanged = self.as_0152()
        self.assertIn(X, unchanged)                 # by 0.15.2's rule
        self.assertTrue(want[X]["tables"]["pos"]["8"])
        self.assertNotIn(X, pc.unchanged_profile_ids())
        pc.save_profile()
        st = mh.saved(pc)["steppers"]
        self.assertEqual(st[X]["source"], "s7")
        self.assertNotIn("8", st[X]["tables"]["pos"])
        self.assertEqual(st[Y]["tables"]["pos"]["8"], PTS)


class SaveNeverBreaks(unittest.TestCase):
    """Whatever goes wrong while the profile is put together or written
    is a command error ("profile NOT SAVED"), and the file stays."""

    def setUp(self):
        import tempfile
        self._tmp = tempfile.TemporaryDirectory()
        pc = mh.Pc(self._tmp.name, [X, Y], {Y: [1, 2]})
        write_profile(pc, {X: jentry([1, 2, 4]), Y: entry([1, 2])})
        pc._load_profile()
        self.pc = pc
        with open(pc.profile_path, "rb") as f:
            self.before = f.read()

    def tearDown(self):
        self._tmp.cleanup()

    def deep(self):
        x = []
        for _ in range(20000):
            x = [x]
        return x

    def intact(self):
        with open(self.pc.profile_path, "rb") as f:
            self.assertEqual(f.read(), self.before)
        self.assertEqual(sorted(os.listdir(os.path.dirname(
            self.pc.profile_path))), ["profile.json"])

    def test_writer(self):
        with self.assertRaises(profiles.ProfileError) as e:
            profiles.write_atomic(self.pc.profile_path, {"x": self.deep()})
        self.assertIn("RecursionError", str(e.exception))
        self.intact()
        with self.assertRaises(Err) as e:
            self.pc.save_profile({"note": self.deep()})
        self.assertIn("cannot write", str(e.exception))
        self.intact()

    def test_kept_entry_with_deep_metadata(self):
        # a loadable joint entry that the save keeps as it is
        pc = self.pc
        pc._profile_src[X][1]["extra"] = self.deep()
        with self.assertRaises(Err) as e:
            pc.save_profile()
        self.assertIn("RecursionError", str(e.exception))
        self.intact()

    def test_calibration_says_not_saved(self):
        # the caller of a measurement (measure.Runner.save_result)
        measure = load("measure")
        r = measure.Runner.__new__(measure.Runner)
        r.pc, r.printer, r.session = self.pc, tr.Printer(), "s3"
        r.lines = []
        r._warn = lambda note: (r.lines.append(note), note)[1]
        self.pc._profile_src[X][1]["extra"] = self.deep()
        saved, text = r.save_result()
        self.assertFalse(saved)
        self.assertIn("NOT SAVED", "".join(r.lines) + str(text))
        self.intact()


class Round7(unittest.TestCase):
    def setUp(self):
        import tempfile
        self._tmp = tempfile.TemporaryDirectory()
        self.d = self._tmp.name

    def tearDown(self):
        self._tmp.cleanup()

    def test_clear_reaches_the_whole_closure(self):
        # A/B of one joint calibration, C/D of another, and B + C one
        # motor group: CLEAR of A takes all four (A's calibration, B's
        # group, C's calibration), not E
        A, B, C, D, E = ("stepper_a", "stepper_b", "stepper_c",
                         "stepper_d", "stepper_e")
        pc = mh.Pc(self.d, [A, B, C, D, E],
                   groups=[[A], [B, C], [D], [E]])
        write_profile(pc, {A: jentry([1]), B: jentry([1]),
                           C: jentry([1], source="j2"),
                           D: jentry([1], source="j2"), E: entry([1])})
        pc._load_profile()
        pc.get_names = types.MethodType(pc.real.get_names, pc)
        pc.check_not_printing = lambda gcmd: None
        said = []
        gcmd = tr.Gcmd(STEPPER=A)
        gcmd.respond_info = said.append
        pc.real.cmd_CLEAR(pc, gcmd)
        self.assertEqual([pc.store.has(n) for n in pc.names],
                         [False, False, False, False, True])
        for n in (B, C, D):
            self.assertIn(n, said[0])
        self.assertNotIn(E, said[0])
        pc.save_profile()
        st = mh.saved(pc)["steppers"]
        self.assertFalse(any(pts for n in (A, B, C, D)
                             for per in st[n]["tables"].values()
                             for pts in per.values()))
        self.assertTrue(st[E]["tables"]["pos"]["1"])

    def test_save_fails_while_the_profile_is_built(self):
        pc = mh.Pc(self.d, [X, Y])
        write_profile(pc, {X: entry([1, 2]), Y: entry([1, 2])})
        pc._load_profile()
        pc._save_profile = types.MethodType(pc.real._save_profile, pc)
        with open(pc.profile_path, "rb") as f:
            before = f.read()
        mod = sys.modules[pc.real.__module__]
        build = mod.profiles.build

        def deep(*a, **k):
            raise RecursionError("maximum recursion depth exceeded")
        mod.profiles.build = deep
        try:
            with self.assertRaises(Err) as e:
                pc.save_profile()
            self.assertIn("cannot save", str(e.exception))
            self.assertIn("RecursionError", str(e.exception))
            # ... and after a measurement: its result, "NOT SAVED"
            measure = load("measure")
            r = measure.Runner.__new__(measure.Runner)
            r.pc, r.printer, r.session = pc, tr.Printer(), "s3"
            saved, text = r.save_result()
            self.assertFalse(saved)
            self.assertIn("NOT SAVED", text)
            self.assertIn("profile NOT SAVED", pc.run_warnings[-1])
            # even when the plugin's own guard is not in the way
            pc.save_profile = lambda extra=None: deep()
            saved, text = r.save_result()
            self.assertFalse(saved)
            self.assertIn("NOT SAVED (RecursionError", text)
        finally:
            mod.profiles.build = build
        with open(pc.profile_path, "rb") as f:
            self.assertEqual(f.read(), before)
        self.assertEqual(os.listdir(os.path.dirname(pc.profile_path)),
                         ["profile.json"])


if __name__ == "__main__":
    unittest.main()
