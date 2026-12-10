"""The status object's `calibrate` entry: per motor (group) what its
tables are and whether MERGE=1 / SPLIT=1 would be refused - for the web
panel's Calibrate dialog (merge.refusal / group_status,
split_calibrate.possible).

The status must say what the commands say: the same functions are behind
Calibration.load_merge and check_split, and the cases here are run through
both.

    python -m unittest discover tests
"""
import json
import os
import sys
import tempfile
import types
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load  # noqa: E402

_, _, _, _, speeds, merge, plain = load(
    "profiles", "models", "groups", "tables", "speeds", "merge", "plain")

try:
    import numpy as np
except ImportError:
    np = None

if np is not None:
    import test_merge as tm  # noqa: E402
    import test_split as ts  # noqa: E402
    split_calibrate = ts.split_calibrate

X, Y, Y1 = "stepper_x", "stepper_y", "stepper_y1"


class Store:
    def __init__(self, provenance):
        self.provenance = provenance

    def has(self, name=None):
        return bool((self.provenance.get(name) or {}).get("tables", True)
                    and self.provenance.get(name))


def pc_of(d, provenance, problems=()):
    return types.SimpleNamespace(
        store=Store(provenance), results_dir=d,
        profile_problems={n: ["run_current 1.2->1.6"] for n in problems})


def report(d, session):
    with open(os.path.join(d, merge.report_name(session)), "w") as f:
        json.dump({"session": session}, f)


class Refusal(unittest.TestCase):
    def test_order_and_texts(self):
        ok = {"source": "s1"}
        self.assertIsNone(merge.refusal(ok, True, False, ["s1"]))
        self.assertIsNone(merge.refusal(ok, True, False, ["s1", "s1"]))
        cases = [
            ((ok, True, True, ["s1"]), "the driver setup changed"),
            (({"source": "s1", "joint": True}, True, False, ["s1"]),
             "the tables come from a joint calibration"),
            (({"source": "s1", "group": {"frame": "joint"}}, True, False,
              ["s1"]), "the tables come from a joint calibration"),
            (({"source": "s1", "group": {"frame": "split"}}, True, False,
              ["s1", "s1"]), "the tables come from a SPLIT=1 calibration"),
            (({}, True, False, [None]), "no calibration report recorded"),
            ((None, False, False, [None]), "no calibration report recorded"),
            ((ok, False, False, ["s1"]), "no calibration report recorded"),
            ((ok, True, False, ["s1", "s2"]),
             "the motors of the group come from different calibrations"),
            # the driver setup comes first (as in WARM=1)
            (({"source": "s1", "group": {"frame": "split"}}, True, True,
              ["s1"]), "the driver setup changed"),
        ]
        for args, want in cases:
            self.assertEqual(merge.refusal(*args), want, args)

    def test_frame_kind(self):
        self.assertIsNone(merge.frame_kind(None))
        self.assertIsNone(merge.frame_kind({"group": {"frame": "own"}}))
        self.assertIsNone(merge.frame_kind({"group": {"frame": "leader"}}))
        self.assertEqual(merge.frame_kind({"group": {"frame": "split"}}),
                         "split")
        self.assertEqual(merge.frame_kind(
            {"joint": True, "group": {"frame": "split"}}), "joint")


class GroupStatus(unittest.TestCase):
    def test_kinds(self):
        with tempfile.TemporaryDirectory() as d:
            report(d, "s1")
            pc = pc_of(d, {
                X: {"source": "s1"},
                Y: {"source": "s1", "group": {"frame": "own"}},
                Y1: {"source": "s1", "group": {"frame": "own"}}})
            self.assertEqual(merge.group_status(pc, [X]),
                             {"tables": "single", "merge": None})
            self.assertEqual(merge.group_status(pc, [Y, Y1]),
                             {"tables": "shared", "merge": None})
            # a table per motor
            for n in (Y, Y1):
                pc.store.provenance[n]["group"] = {"frame": "split"}
            self.assertEqual(merge.group_status(pc, [Y, Y1]), {
                "tables": "split",
                "merge": "the tables come from a SPLIT=1 calibration"})
            pc.store.provenance[Y] = {"source": "s1", "joint": True}
            self.assertEqual(merge.group_status(pc, [Y, Y1])["tables"],
                             "joint")
            # the members from two calibrations (one loaded from a file)
            pc.store.provenance[Y] = {"source": "s1"}
            pc.store.provenance[Y1] = {"source": "s0"}
            self.assertEqual(merge.group_status(pc, [Y, Y1]), {
                "tables": "shared", "merge": "the motors of the group come "
                "from different calibrations"})
            # the driver setup of one member changed
            pc = pc_of(d, {Y: {"source": "s1"}, Y1: {"source": "s1"}},
                       problems=[Y1])
            self.assertEqual(merge.group_status(pc, [Y, Y1])["merge"],
                             "the driver setup changed")

    def test_no_tables_and_no_report(self):
        with tempfile.TemporaryDirectory() as d:
            pc = pc_of(d, {X: None, Y: {"source": "s9"}})
            self.assertEqual(merge.group_status(pc, [X]), {
                "tables": "none", "merge": "no calibration report recorded"})
            # the report is looked for, not read
            self.assertEqual(merge.group_status(pc, [Y]), {
                "tables": "single",
                "merge": "report calibration-s9.json not readable"})
            with open(os.path.join(d, "calibration-s9.json"), "w") as f:
                f.write("not json")
            self.assertIsNone(merge.group_status(pc, [Y])["merge"])

    def test_plain_json(self):
        with tempfile.TemporaryDirectory() as d:
            pc = pc_of(d, {X: {"source": "s1"}})
            st = merge.group_status(pc, [X])
        self.assertEqual(plain.plain(st), st)
        json.dumps(st)


@unittest.skipIf(np is None, "numpy needed")
class SameAsTheCommand(unittest.TestCase):
    """What the status gives as the reason is what MERGE=1 refuses with."""

    def both(self, change=lambda cal: None, session="s1"):
        with tempfile.TemporaryDirectory() as d:
            tm.calibrated(d)
            cal = tm.merging(d, session)
            change(cal)
            why = merge.group_status(cal.pc, [X])["merge"]
            try:
                cal.load_merge({X: tm.plan_of([60.0])})
            except RuntimeError as e:
                return why, str(e)
        return why, None

    def test_possible(self):
        self.assertEqual(self.both(), (None, None))

    def test_refusals(self):
        def no_report(cal):
            cal.pc.store.provenance[X] = {"fingerprint": tm.FP}

        def changed(cal):
            cal.pc.profile_problems = {X: ["run_current"]}

        def joint(cal):
            cal.pc.store.provenance[X]["joint"] = True

        def joint_frame(cal):
            cal.pc.store.provenance[X]["group"] = {"frame": "joint"}

        def split(cal):
            cal.pc.store.provenance[X]["group"] = {"frame": "split"}
        for change in (no_report, changed, joint, joint_frame, split):
            why, msg = self.both(change)
            self.assertTrue(why, change.__name__)
            self.assertIn("MERGE=1 not possible (%s)" % why, msg)
        why, msg = self.both(session="s0")
        self.assertEqual(why, "report calibration-s0.json not readable")
        self.assertIn("MERGE=1 not possible (%s)" % why, msg)

    def test_the_report_is_the_commands(self):
        # what only the report shows (other harmonics, another period):
        # the status does not read it, the command refuses
        def harmonics(cal):
            cal.hs = [4]
        why, msg = self.both(harmonics)
        self.assertIsNone(why)
        self.assertIn("use HARMONICS=1,2,4,8", msg)


class KStepper:
    def __init__(self, dist):
        self.dist = dist

    def get_step_dist(self):
        return self.dist


@unittest.skipIf(np is None, "numpy needed")
class SplitPossible(unittest.TestCase):
    def pc(self, lead=None, memb=None, hs=(1, 2, 4)):
        step = ts.PERIOD / 256.0

        def st(dist):
            return types.SimpleNamespace(stepper=KStepper(dist or step),
                                         period=lambda: ts.PERIOD)
        return types.SimpleNamespace(
            steppers={Y: st(lead), Y1: st(memb), "stepper_y2": st(None)},
            harmonics_of=lambda n: list(hs))

    def test_pair(self):
        pc = self.pc()
        for frames in ({Y1: ("own", 1)}, {Y1: ("leader", -1)}):
            self.assertIsNone(split_calibrate.possible(pc, [Y, Y1], frames))

    def test_refusals(self):
        pc, fr = self.pc(), {Y1: ("own", 1)}
        self.assertIn("groups of two motors", split_calibrate.possible(
            pc, [Y, Y1, "stepper_y2"], fr))
        self.assertIn("does not know how stepper_y1 turns",
                      split_calibrate.possible(pc, [Y, Y1], {}))
        why = split_calibrate.possible(pc, [Y, Y1], fr, isolated=False)
        self.assertIn("needs the group to turn on its own", why)
        self.assertTrue(why.startswith("stepper_y + stepper_y1: "), why)
        # microsteps: 4 on the member
        coarse = self.pc(memb=ts.PERIOD / 16.0)
        self.assertIn("needs microsteps: 8 or more on both motors; "
                      "stepper_y1 has 4",
                      split_calibrate.possible(coarse, [Y, Y1], fr))
        coarse = self.pc(lead=ts.PERIOD / 8.0)
        self.assertIn("stepper_y has 2",
                      split_calibrate.possible(coarse, [Y, Y1], fr))

    def test_same_as_the_command(self):
        # check() with the calibration's own motor and the status' answer
        for memb, isolated, frames in (
                (None, True, {Y1: ("own", 1)}),
                (None, True, {}),
                (None, False, {Y1: ("leader", -1)}),
                (ts.PERIOD / 16.0, True, {Y1: ("own", 1)})):
            cal = ts.make_cal(ts.unlike_plant())
            m = ts.motor()
            m.isolated = isolated
            if memb:
                cal.pc.steppers[Y1].stepper = KStepper(memb)
                cal.pc.steppers[Y].stepper = KStepper(ts.STEP)
            cal.pc.harmonics_of = lambda n: list(ts.HS)
            self.assertEqual(
                split_calibrate.possible(cal.pc, [Y, Y1], frames, isolated),
                split_calibrate.check(cal, m, frames))


class Speeds(unittest.TestCase):
    def test_split_estimate(self):
        self.assertGreater(speeds.SPLIT_SEC_PER_SPEED,
                           speeds.CAL_SEC_PER_SPEED)


if __name__ == "__main__":
    unittest.main()
