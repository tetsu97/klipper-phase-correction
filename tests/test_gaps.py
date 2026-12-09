"""CALIBRATE GAPS=1 (default) and SPEEDS=suggested.

GAPS=1: after the main pass the speeds the interval check suggests
(models.interval_checks: "the correction changes fast between ...") are
measured in the same run, one round.  SPEEDS=suggested (with MERGE=1)
takes them from the previous calibration report instead.

The choice of the speeds is tested on models.py alone; with numpy the real
calibrate_motor() runs on the linear plant of test_merge.py, whose error
turns with the speed fast enough to be flagged.

    python -m unittest discover tests
"""
import json
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load  # noqa: E402
import test_merge as tm  # noqa: E402

models, speeds, merge = load("models", "speeds", "merge")
np = tm.np
HS, PERIOD, FP = tm.HS, tm.PERIOD, tm.FP
TURN = 0.03         # rad per mm/s: 69 deg between speeds 40 mm/s apart


def iv(a, b, stake, h=1, d=1):
    return {"h": h, "dir": d, "from": a, "to": b, "dphi_deg": 60.0,
            "ratio": 1.0, "stake_um": stake, "kind": "step"}


def one(a, b):
    return models.interval_mids({"intervals": [iv(a, b, 1.0)]})


class Speeds(unittest.TestCase):
    CHK = {"intervals": [iv(75, 90, 0.5), iv(20, 30, 2.0), iv(75, 90, 0.9, 2),
                         iv(100, 125, 0.3), iv(150, 190, 0.25)], "dips": []}

    def test_mids(self):
        # the most at stake first, each speed once
        self.assertEqual(models.interval_mids(self.CHK), [25, 82, 112])
        self.assertEqual(models.interval_mids(self.CHK, None),
                         [25, 82, 112, 170])
        self.assertEqual(models.interval_mids({"intervals": []}), [])
        # what the note names
        self.assertTrue(models.interval_note("x", self.CHK).endswith(
            "add 25,82,112 to SPEEDS="))

    def test_largest_expected_error_first(self):
        # 0.15.2: the intervals carry err_um (the expected error of the
        # interpolated value) and are measured in that order - a small
        # change with much at stake does not go before a large one
        def e(a, b, stake, err):
            return dict(iv(a, b, stake), err_um=err)
        chk = {"intervals": [e(20, 30, 9.0, 0.4), e(40, 52, 1.0, 3.0),
                             e(64, 80, 5.0, 2.5), e(100, 125, 0.5, 0.6)],
               "dips": []}
        self.assertEqual(models.interval_mids(chk), [46, 72, 112])
        self.assertEqual(models.interval_mids(chk, 1), [46])
        self.assertEqual(models.gap_speeds(chk, [], 2), [46, 72])
        note = models.interval_note("x", chk)
        self.assertIn("largest at stake 9.00 um", note)
        self.assertTrue(note.endswith("add 46,72,112 to SPEEDS="))
        # a report from before (no err_um), or a damaged value: by stake
        old = {"intervals": [dict(x, err_um=bad) for x, bad in zip(
            chk["intervals"], (None, "7", float("nan"), True))], "dips": []}
        self.assertEqual(models.interval_mids(old), [25, 72, 46])
        self.assertEqual(models.interval_mids(old),
                         models.interval_mids({"intervals": [
                             {k: v for k, v in x.items() if k != "err_um"}
                             for x in chk["intervals"]]}))

    def test_inside_its_interval(self):
        # whole mm/s where that is inside and clear of both ends
        self.assertEqual(one(75, 90), [82.0])
        self.assertEqual(one(40, 80), [60.0])
        # else to 0.1 mm/s: 2.6-2.8 rounded to 3 is outside, 2.7 is only
        # 4 % from the ends
        self.assertEqual(one(2.6, 2.8), [])
        self.assertEqual(one(2.5, 3.0), [2.8])
        self.assertEqual(one(5.0, 6.0), [5.5])
        self.assertEqual(one(10.0, 11.4), [10.7])
        # 100-108: 104 is within 5 % of both ends - MERGE=1 would replace
        # the two points that flagged the interval
        self.assertEqual(one(100, 108), [])
        self.assertEqual(one(100, 112), [106.0])
        for a, b in ((75, 90), (5.0, 6.0), (10.0, 11.4), (100, 112),
                     (20.5, 25.5), (199, 240)):
            (v,) = one(a, b)
            self.assertTrue(a < v < b)
            p = merge.plan([a, b], [v])
            self.assertEqual((p["kept"], p["replaced"], p["added"]),
                             ([a, b], [], [v]), (a, b))

    def test_huge_speeds_do_not_overflow(self):
        # (a + b) / 2 of two finite speeds was inf, round(inf) an
        # OverflowError - after the strokes of a calibration
        self.assertEqual(one(1e308, 1.7e308), [1.35e308])
        self.assertEqual(one(1.7e308, 1.79e308), [])
        chk = {"intervals": [iv(1e308, 1.7e308, 1.0)], "dips": []}
        models.gap_speeds(chk, [1e308, 1.7e308], 5)
        models.suggested(chk, [1e308, 1.7e308])
        models.interval_note("x", chk)

    def test_note_without_a_suggestion(self):
        chk = {"intervals": [iv(100, 108, 1.0)], "dips": []}
        note = models.interval_note("x", chk)
        self.assertIn("100-108 mm/s", note)
        self.assertNotIn("SPEEDS=", note)
        self.assertIn("No speed in between is suggested", note)

    def test_stored_suggestions(self):
        # the calibration stores what its note names (computed with its
        # plan); a report without them: from the intervals and the plan
        chk = dict(self.CHK, suggested=[112.0, 25.0])
        self.assertEqual(models.suggested(chk), [25.0, 112.0])
        self.assertTrue(models.interval_note("x", chk).endswith(
            "add 25,112 to SPEEDS="))
        self.assertEqual(models.suggested(self.CHK), [25.0, 82.0, 112.0])
        self.assertEqual(models.suggested(self.CHK, [20, 30, 75, 83, 90]),
                         [25.0, 112.0, 170.0])

    def test_stored_suggestions_must_be_safe(self):
        chk = {"intervals": [iv(100, 108, 1.0), iv(20, 30, 0.5)],
               "dips": []}
        self.assertEqual(models.suggested(dict(chk, suggested=[104])), [])
        self.assertEqual(models.suggested(dict(chk, suggested=[25, 104])),
                         [25.0])
        # outside every interval, next to a planned speed, not a number
        self.assertEqual(models.suggested(
            dict(chk, suggested=[50, 25, None, "25", True]), [24.0]), [])
        # no more than the plan has places for
        chk = dict(self.CHK, suggested=[25.0, 82.0, 112.0])
        self.assertEqual(models.suggested(chk, room=2), [25.0, 82.0])
        self.assertEqual(models.suggested(chk, room=0), [])
        self.assertEqual(models.suggested(self.CHK, room=1), [25.0])

    def test_point_weight_is_bounded(self):
        # a noise of 1e-200 in a report overflowed (G / noise) ** 2
        self.assertEqual(models.point_weight(3000 + 100j, 1e-200),
                         models.WEIGHT_SNR_MAX ** 2)
        self.assertEqual(models.point_weight(3000.0, 1.0), 9e6)
        self.assertEqual(models.point_weight(3000.0, 0.0), 1.0)

    def test_caps_after_the_limits(self):
        # the suggestion with the most at stake cannot be measured (speed
        # limit): it takes no place, the next one does
        plan = [20, 30, 75, 90, 100, 125, 150, 190]
        self.assertEqual(models.gap_speeds(
            self.CHK, plan, 1, fits=lambda v: v != 25.0), [82.0])
        self.assertEqual(models.gap_speeds(
            self.CHK, plan, 10, fits=lambda v: v < 100), [25.0, 82.0])
        tried = []
        self.assertEqual(models.gap_speeds(
            self.CHK, plan, 10, limit=2,
            fits=lambda v: tried.append(v) or v > 30), [82.0, 112.0])
        self.assertEqual(tried, [25.0, 82.0, 112.0])     # not the fourth

    def test_gap_speeds(self):
        plan = [20, 30, 75, 90, 100, 125, 150, 190]
        self.assertEqual(models.GAP_MAX, 3)
        self.assertEqual(models.gap_speeds(self.CHK, plan, 10),
                         [25.0, 82.0, 112.0])
        # the free places of the plan
        self.assertEqual(models.gap_speeds(self.CHK, plan, 2), [25.0, 82.0])
        self.assertEqual(models.gap_speeds(self.CHK, plan, 0), [])
        self.assertEqual(models.gap_speeds(self.CHK, plan, 10, limit=1),
                         [25.0])

    def test_gap_at_a_planned_speed_is_skipped(self):
        # 75-90 flagged for a harmonic rejected at the planned 83: that
        # speed was measured already; the next suggestion takes its place
        plan = [20, 30, 75, 83, 90, 100, 125, 150, 190]
        self.assertEqual(models.gap_speeds(self.CHK, plan, 10),
                         [25.0, 112.0, 170.0])
        # 5 % of the suggested speed
        self.assertEqual(models.gap_speeds(
            {"intervals": [iv(90, 110, 1.0)]}, [90, 95, 110], 5), [])
        self.assertEqual(models.gap_speeds(
            {"intervals": [iv(90, 110, 1.0)]}, [90, 94.9, 110], 5), [100.0])


# The size of the plant's response.  6: H1 is 4.9 um at 20 mm/s, and the
# 34 deg the correction turns from 20 to 40 mm/s are 1.4 um of expected
# error half way - below models.STEP_ERR_UM, so only the 69 deg intervals
# are flagged.  20 (16 um, 4.8 um): that interval is flagged as well.
RESP = 6.0


def gappy(d, resp=RESP, **kw):
    cal = tm.make(d, turn=TURN, resp=resp, **kw)
    cal.gaps = True
    cal.plan = lambda m, v: (10.0, None)
    return cal


@unittest.skipIf(np is None, "numpy needed")
class Gaps(unittest.TestCase):
    VS = [20.0, 40.0, 80.0, 120.0]

    def test_measured_in_the_same_run(self):
        with tempfile.TemporaryDirectory() as d:
            cal = gappy(d)
            cal.p_total = 8
            tabs, rows, notes = cal.calibrate_motor(tm.M(), tm.plan_of(
                self.VS))
        # 40-80 and 80-120 turn 69 deg (H1 / H2 are flagged from 45)
        self.assertEqual(cal.gap_points, {"stepper_x": [60.0, 100.0]})
        self.assertEqual(cal.p_total, 12)        # the panel's progress
        self.assertIn("measuring 60,100 mm/s as well", cal.lines[8])
        self.assertIn("GAPS=0", cal.lines[8])
        self.assertIn("[12/12] 100 mm/s", cal.lines[-1])
        speeds_all = [20.0, 40.0, 60.0, 80.0, 100.0, 120.0]
        self.assertEqual(cal.plan_speeds(
            "stepper_x", {"stepper_x": tm.plan_of(self.VS)}), speeds_all)
        self.assertEqual(sorted(set(x["speed"] for x in rows)), speeds_all)
        for x in rows:
            self.assertEqual(x.get("gap", False),
                             x["speed"] in (60.0, 100.0))
            self.assertTrue(x["ok"])
        # the tables: all the points, by the calibration's rules
        ref, _ = models.build(
            "table", models.points_from_report(rows, HS), speeds_all,
            120.0, models.low_hold(FP),
            models.failed_from_report(rows, HS), models.hold_max(PERIOD))
        self.assertEqual(tabs, ref)
        self.assertEqual([p[0] for p in tabs[(1, 1)]], speeds_all)
        # one round: what is left is reported, not measured
        left = models.interval_checks(rows, PERIOD)["intervals"]
        self.assertFalse([x for x in left if x["h"] in (1, 2)])

    def test_off(self):
        with tempfile.TemporaryDirectory() as d:
            cal = gappy(d)
            cal.gaps = False
            tabs, rows, _ = cal.calibrate_motor(tm.M(), tm.plan_of(self.VS))
        self.assertEqual(cal.gap_points, {"stepper_x": []})
        self.assertEqual([p[0] for p in tabs[(1, 1)]], self.VS)
        self.assertTrue(models.interval_checks(rows, PERIOD)["intervals"])

    def test_nothing_flagged(self):
        with tempfile.TemporaryDirectory() as d:
            cal = tm.make(d, resp=20.0)
            cal.gaps = True
            tabs, rows, _ = cal.calibrate_motor(tm.M(), tm.plan_of(self.VS))
        self.assertEqual(cal.gap_points, {"stepper_x": []})
        self.assertEqual(len(rows), 4 * 2 * len(HS))

    def test_small_turn_with_much_at_stake_is_measured_too(self):
        # 0.15.2 (issue #39): 20-40 mm/s turns 34 deg only, with 16 um of
        # H1 at 20 mm/s the value half way is expected to be 4.8 um off
        with tempfile.TemporaryDirectory() as d:
            cal = gappy(d, resp=20.0)
            cal.gaps = False
            _, rows, _ = cal.calibrate_motor(tm.M(), tm.plan_of(self.VS))
            chk = models.interval_checks(rows, PERIOD)
            got = {(x["h"], x["from"], x["to"]): x for x in chk["intervals"]
                   if x["dir"] > 0}
            x = got[(1, 20.0, 40.0)]
            self.assertEqual(x["kind"], "step")
            self.assertLess(x["dphi_deg"], models.STEP_DEG[1])
            self.assertGreater(x["err_um"], models.STEP_ERR_UM)
            # the largest expected error goes first
            self.assertEqual(models.interval_mids(chk, 1), [30.0])
            cal = gappy(d, resp=20.0)
            cal.calibrate_motor(tm.M(), tm.plan_of(self.VS))
            self.assertEqual(cal.gap_points,
                             {"stepper_x": [30.0, 60.0, 100.0]})
            # the same motor with less vibration: not that interval
            cal = gappy(d)
            cal.gaps = False
            _, rows, _ = cal.calibrate_motor(tm.M(), tm.plan_of(self.VS))
            self.assertEqual(sorted(set(
                (x["from"], x["to"]) for x in models.interval_checks(
                    rows, PERIOD)["intervals"])),
                [(40.0, 80.0), (80.0, 120.0)])

    def test_speed_limit(self):
        # a suggested speed the plan refuses (toolhead limit, travel)
        with tempfile.TemporaryDirectory() as d:
            cal = gappy(d)
            cal.plan = lambda m, v: (None, "toolhead speed 100 > 90") \
                if v > 90 else (10.0, None)
            cal.calibrate_motor(tm.M(), tm.plan_of(self.VS))
        self.assertEqual(cal.gap_points, {"stepper_x": [60.0]})
        self.assertIn("stepper_x: 100 mm/s (between calibration speeds) "
                      "not measured - toolhead speed 100 > 90", cal.lines)

    def test_full_plan(self):
        # no place left under MAX_SPEEDS: nothing added
        vs = [20.0 + 4.0 * i for i in range(speeds.MAX_SPEEDS - 1)] + [240.0]
        with tempfile.TemporaryDirectory() as d:
            cal = gappy(d, resp=20.0)
            _, rows, _ = cal.calibrate_motor(tm.M(), tm.plan_of(vs))
        self.assertTrue(models.interval_checks(rows, PERIOD)["intervals"])
        self.assertEqual(cal.gap_points, {"stepper_x": []})

    def test_with_merge(self):
        # the gaps of the merged points: 40 is carried over, 80 measured
        # now, 60 between them is added
        with tempfile.TemporaryDirectory() as d:
            cal = gappy(d)
            cal.gaps = False
            _, prior, _ = cal.calibrate_motor(tm.M(), tm.plan_of(
                [20.0, 40.0]))
            with open(os.path.join(d, "calibration-s1.json"), "w") as f:
                json.dump(tm.report([20.0, 40.0], report=prior), f)
            cal = gappy(d)
            cal.pc.store.provenance["stepper_x"] = {
                "source": "s1", "model": "table", "fingerprint": FP}
            plan = tm.plan_of([80.0])
            cal.merges = cal.load_merge({"stepper_x": plan})
            tabs, rows, _ = cal.calibrate_motor(tm.M(), plan)
        self.assertEqual(cal.gap_points, {"stepper_x": [60.0]})
        self.assertEqual(cal.plan_speeds("stepper_x", {"stepper_x": plan}),
                         [20.0, 40.0, 60.0, 80.0])
        self.assertEqual(
            cal.merge_report("stepper_x", {"stepper_x": plan})["speeds"],
            [80.0])
        by = {}
        for x in rows:
            by.setdefault(x["speed"], set()).add(
                (x["carried"], x.get("gap", False)))
        self.assertEqual(by, {20.0: {(True, False)}, 40.0: {(True, False)},
                              60.0: {(False, True)}, 80.0: {(False, False)}})
        ref, _ = merge.build("table", rows, [20.0, 40.0, 60.0, 80.0], FP,
                             PERIOD, HS)
        self.assertEqual(tabs, ref)
        self.assertEqual([p[0] for p in tabs[(1, 1)]],
                         [20.0, 40.0, 60.0, 80.0])


# SPEEDS=suggested ------------------------------------------------------------
def suggesting(d, reports):
    """A Calibration before its setup (load_suggested runs in __init__);
    reports: {stepper: intervals of its calibration report, None: no
    report recorded, "missing": the file is gone}."""
    cal = tm.calibrate.Calibration.__new__(tm.calibrate.Calibration)
    cal.pc, cal.gcmd = tm.Pc(), tm.Gcmd()
    cal.pc.results_dir = d
    cal.lines = []
    cal.info = cal.lines.append
    cal.groups = [["stepper_x"], ["stepper_y", "stepper_y1"]]
    cal.leaders = ["stepper_x", "stepper_y"]
    cal.names = ["stepper_x", "stepper_y", "stepper_y1"]
    for i, (n, ivs) in enumerate(sorted(reports.items())):
        if ivs is None:
            continue
        cal.pc.store.provenance[n] = {"source": "s%d" % i}
        if ivs == "missing":
            continue
        with open(os.path.join(d, "calibration-s%d.json" % i), "w") as f:
            if ivs == "corrupt":
                f.write("{\"steppers\": {")
                continue
            st = {} if isinstance(ivs, dict) and "report" in ivs or \
                isinstance(ivs, dict) and "speeds" in ivs else None
            if st is not None:
                st, ivs = dict(ivs), ivs.pop("intervals", [])
                st.pop("intervals", None)
            chk = ivs if isinstance(ivs, dict) else {
                "intervals": ivs, "dips": []}
            # a whole report, as the calibration writes it: every selected
            # motor's is checked in full (merge.entry_of)
            vs = (st or {}).get("speeds", [20.0, 30.0, 200.0])
            rep = tm.report(vs, session="s%d" % i, interval_checks=chk)
            entry = rep["steppers"].pop("stepper_x")
            entry.update(st or {})
            rep["steppers"][n] = entry
            json.dump(rep, f)
    return cal


@unittest.skipIf(np is None, "numpy needed")
class Suggested(unittest.TestCase):
    def test_per_motor(self):
        with tempfile.TemporaryDirectory() as d:
            cal = suggesting(d, {
                "stepper_x": [iv(75, 90, 0.5), iv(20, 30, 2.0)],
                "stepper_y": [iv(100, 125, 0.3)]})
            self.assertEqual(cal.load_suggested(), {
                "stepper_x": [25.0, 82.0], "stepper_y": [112.0]})
        self.assertEqual(cal.leaders, ["stepper_x", "stepper_y"])
        self.assertEqual(cal.lines, [])

    def test_the_speeds_of_the_note(self):
        ivs = [iv(10 * i, 10 * i + 10, 0.1 * i) for i in range(2, 8)]
        with tempfile.TemporaryDirectory() as d:
            cal = suggesting(d, {"stepper_x": ivs, "stepper_y": []})
            got = cal.load_suggested()["stepper_x"]
        self.assertEqual(got, [55.0, 65.0, 75.0])
        self.assertTrue(models.interval_note("x", {
            "intervals": ivs, "dips": []}).endswith("add 55,65,75 to "
                                                    "SPEEDS="))

    def test_motor_without_a_suggestion_is_left_out(self):
        with tempfile.TemporaryDirectory() as d:
            cal = suggesting(d, {"stepper_x": [],
                                 "stepper_y": [iv(100, 125, 0.3)]})
            self.assertEqual(cal.load_suggested(), {"stepper_y": [112.0]})
        self.assertEqual(cal.leaders, ["stepper_y"])
        self.assertEqual(cal.groups, [["stepper_y", "stepper_y1"]])
        self.assertEqual(cal.names, ["stepper_y", "stepper_y1"])
        self.assertEqual(cal.lines, [
            "SPEEDS=suggested: nothing for stepper_x (calibration-s0.json "
            "flags no interval that a speed fits into) - not measured"])

    def test_nothing_suggested(self):
        with tempfile.TemporaryDirectory() as d:
            # y: an interval too narrow for a speed in between
            cal = suggesting(d, {"stepper_x": [],
                                 "stepper_y": [iv(100, 108, 1.0)]})
            with self.assertRaises(RuntimeError) as e:
                cal.load_suggested()
        msg = str(e.exception)
        self.assertIn("SPEEDS=suggested: no speed is suggested for "
                      "stepper_x (calibration-s0.json flags no interval "
                      "that a speed fits into), stepper_y + stepper_y1 (",
                      msg)
        self.assertIn("SPEEDS=<list> MERGE=1", msg)
        self.assertEqual(cal.leaders, ["stepper_x", "stepper_y"])

    def refused(self, text, reports):
        """One motor's report cannot be read: the whole command is
        refused (before the setup: nothing has moved), the motor is not
        dropped while the others start."""
        with tempfile.TemporaryDirectory() as d:
            cal = suggesting(d, reports)
            with self.assertRaises(RuntimeError) as e:
                cal.load_suggested()
        self.assertIn("SPEEDS=suggested: no suggestions can be read for "
                      + text, str(e.exception))
        self.assertIn("Nothing was measured", str(e.exception))
        self.assertEqual(cal.leaders, ["stepper_x", "stepper_y"])
        self.assertEqual(cal.names, ["stepper_x", "stepper_y",
                                     "stepper_y1"])

    def test_unreadable_report_refuses_the_command(self):
        good = [iv(75, 90, 0.5)]
        self.refused("stepper_y + stepper_y1 (report calibration-s1.json "
                     "not readable)", {"stepper_x": good,
                                       "stepper_y": "missing"})
        self.refused("stepper_y + stepper_y1 (report calibration-s1.json "
                     "not readable)", {"stepper_x": good,
                                       "stepper_y": "corrupt"})
        self.refused("stepper_y + stepper_y1 (no calibration report "
                     "recorded)", {"stepper_x": good, "stepper_y": None})
        # readable JSON, unusable content
        self.refused("stepper_x (report calibration-s0.json: it has no "
                     "interval checks)", {"stepper_x": {"intervals": "x"},
                                          "stepper_y": good})
        self.refused("stepper_x (report calibration-s0.json: its points "
                     "do not give tables (KeyError",
                     {"stepper_x": {"intervals": [{"from": 1}]},
                      "stepper_y": good})

    def test_every_report_is_checked_in_full(self):
        # Y's report suggests nothing, so Y would be left out - but its
        # rows are gone / damaged: MERGE=1 could not use it, the command is
        # refused instead of starting X
        good = [iv(75, 90, 0.5)]
        self.refused("stepper_y + stepper_y1 (report calibration-s1.json: "
                     "it has no measured point)",
                     {"stepper_x": good,
                      "stepper_y": {"intervals": [], "report": []}})
        rows = tm.rows_at([20.0, 30.0, 200.0])
        del rows[2]["c"]
        self.refused('stepper_y + stepper_y1 (report calibration-s1.json: '
                     'row 3 (20 mm/s + H4): "c" is not a pair of numbers)',
                     {"stepper_x": good,
                      "stepper_y": {"intervals": [], "report": rows}})
        self.refused('stepper_y + stepper_y1 (report calibration-s1.json: '
                     '"fingerprints" of the report is not an object',
                     {"stepper_x": good,
                      "stepper_y": {"intervals": [], "report": rows[:2],
                                    "fingerprints": 7}})

    def test_stored_suggestions_are_checked_again(self):
        # a stored list that is not safe (edited by hand, another version)
        # is not followed: 104 on 100-108 would replace both ends
        with tempfile.TemporaryDirectory() as d:
            cal = suggesting(d, {
                "stepper_x": {"intervals": [iv(100, 108, 1.0),
                                            iv(20, 30, 0.5)], "dips": [],
                              "suggested": [104.0, 25.0, "a", -5, 300.0]},
                "stepper_y": []})
            self.assertEqual(cal.load_suggested(), {"stepper_x": [25.0]})

    def test_full_plan_suggests_nothing(self):
        vs = [10.0 * i for i in range(1, speeds.MAX_SPEEDS + 1)]
        with tempfile.TemporaryDirectory() as d:
            cal = suggesting(d, {
                "stepper_x": {"intervals": [iv(10, 20, 1.0)], "speeds": vs,
                              "report": tm.rows_at(vs)},
                "stepper_y": [iv(75, 90, 0.5)]})
            self.assertEqual(cal.load_suggested(), {"stepper_y": [82.0]})
        self.assertIn("has all 31 speeds a table holds", cal.lines[0])

    def test_stored_suggestions_are_used(self):
        with tempfile.TemporaryDirectory() as d:
            cal = suggesting(d, {
                "stepper_x": {"intervals": [iv(75, 90, 0.5)], "dips": [],
                              "suggested": [83.0]},
                "stepper_y": []})
            self.assertEqual(cal.load_suggested(), {"stepper_x": [83.0]})

    def test_never_replaces_a_calibrated_speed(self):
        # a rejected planned speed inside the interval: no suggestion next
        # to it (MERGE=1 would replace it), the dense one: none at all
        with tempfile.TemporaryDirectory() as d:
            cal = suggesting(d, {
                "stepper_x": [iv(20, 30, 1.0), iv(198, 202, 3.0)],
                "stepper_y": [iv(20, 30, 1.0)]})
            got = cal.load_suggested()
        self.assertEqual(got, {"stepper_x": [25.0], "stepper_y": [25.0]})
        p = merge.plan([20.0, 30.0, 200.0], got["stepper_x"])
        self.assertEqual(p["replaced"], [])


if __name__ == "__main__":
    unittest.main()
