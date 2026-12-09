"""CALIBRATE SPEEDS=.. MERGE=1: new speeds merged into the calibration the
current tables come from (merge.py, calibrate.py load_merge / merged).

The merge plan, the refusals and the merged rows are tested on merge.py
alone (no numpy).  With numpy the real calibrate_motor() runs against a
linear plant (run_at replaced, as in test_warm.py): a calibration, its
report on disk, then a MERGE=1 run on top of it.

    python -m unittest discover tests
"""
import cmath
import json
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load  # noqa: E402

profiles, models, _, tables, speeds, merge = load(
    "profiles", "models", "groups", "tables", "speeds", "merge")

try:
    import numpy as np
except ImportError:
    np = None

if np is not None:
    (_, _, _, _, _, _, _, _, _, _, calibrate) = load(
        "accel", "groups", "mslut", "actuators", "raw", "speeds", "plots",
        "measure", "metrics", "models", "calibrate")

HS = [1, 2, 4, 8]
PERIOD = 0.8
FP = {"driver": "tmc5160", "run_current": 1.2, "wavetable": "default"}


def row(v, d, h, c=0.01 + 0.002j, ok=True, why="", **kw):
    return dict({"stepper": "stepper_x", "speed": v, "dir": d, "h": h,
                 "c": [c.real, c.imag], "G": [3000.0, 100.0], "d": [0, 0],
                 "noise": 1.0, "ok": ok, "why": why, "disp_um": 1.0}, **kw)


def rows_at(vs, c=0.01 + 0.002j, **kw):
    return [row(v, d, h, c * cmath.rect(1.0, 0.01 * v), **kw)
            for v in vs for d in (1, -1) for h in HS]


def report(vs, session="s1", **st):
    return {"type": "calibration", "schema": 3, "session": session,
            "harmonics": list(HS), "axes": "along", "model": "table",
            "meta": {"time": "2026-12-09 10:00:00"},
            "steppers": {"stepper_x": dict({
                "members": ["stepper_x"], "member_frames": {},
                "speeds": list(vs), "period_mm": PERIOD, "fingerprint": FP,
                "accel_chip": "adxl345",
                "fingerprints": {"stepper_x": FP},
                "report": rows_at(vs)}, **st)}}


def entry(rep, **kw):
    args = dict(name="stepper_x", members=["stepper_x"], harmonics=HS,
                period=PERIOD, axes="along",
                fingerprints={"stepper_x": FP}, frames={}, source="s1")
    args.update(kw)
    return merge.prior_entry(rep, **args)


class Plan(unittest.TestCase):
    def test_kept_replaced_added(self):
        p = merge.plan([20, 40, 75, 90, 120], [41, 83, 120])
        self.assertEqual(p["kept"], [20, 75, 90])
        self.assertEqual(p["replaced"], [(40, 41), (120, 120)])
        self.assertEqual(p["added"], [83])
        self.assertEqual(p["speeds"], [20, 41, 75, 83, 90, 120])

    def test_tolerance(self):
        # 5 % of the new speed, both sides, inclusive
        self.assertTrue(merge.same_speed(95.0, 100.0))
        self.assertTrue(merge.same_speed(105.0, 100.0))
        self.assertFalse(merge.same_speed(94.9, 100.0))
        self.assertFalse(merge.same_speed(105.1, 100.0))
        p = merge.plan([94.9, 95, 105, 105.1], [100])
        self.assertEqual(p["kept"], [94.9, 105.1])
        self.assertEqual(p["replaced"], [(95, 100), (105, 100)])
        self.assertEqual(p["added"], [])
        # the interval check's case: 83 between 75 and 90 replaces neither
        p = merge.plan([75, 90], [83])
        self.assertEqual((p["kept"], p["added"]), ([75, 90], [83]))

    def test_new_speeds_close_together_are_all_measured(self):
        p = merge.plan([80], [80, 83])
        self.assertEqual(p["speeds"], [80, 83])
        self.assertEqual(p["replaced"], [(80, 80)])
        self.assertEqual(p["added"], [83])

    def test_limit(self):
        prior = [10.0 * i for i in range(1, 32)]          # 31 speeds
        self.assertEqual(speeds.MAX_SPEEDS, 31)
        self.assertEqual(speeds.MAX_SPEEDS, profiles.NSPD - 1)
        # a replacement keeps the count
        self.assertEqual(len(merge.plan(prior, [101])["speeds"]), 31)
        with self.assertRaises(merge.MergeError) as e:
            merge.plan(prior, [15, 25, 101], label="stepper x")
        msg = str(e.exception)
        self.assertIn("stepper x: ", msg)
        self.assertIn("33 speeds, 2 more than the 31", msg)
        self.assertIn("10,20,30,40,50,60,70,80,90,100,110,120,130,140,150,"
                      "160,", msg)
        self.assertIn("new: 15,25", msg)

    def test_describe(self):
        txt = merge.describe("stepper x", "s1", merge.plan(
            [20, 40, 75, 90], [41, 83, 90]))
        self.assertEqual(
            txt, "stepper x: MERGE=1 into calibration s1: kept 20,75; "
            "measured again 90; replaced 40 by 41; added 83 mm/s "
            "(5 of 31 speeds)")


class PriorEntry(unittest.TestCase):
    def refused(self, text, rep=None, **kw):
        with self.assertRaises(merge.MergeError) as e:
            entry(report([20, 40]) if rep is None else rep, **kw)
        self.assertIn(text, str(e.exception))

    def test_ok(self):
        rep = report([20, 40])
        self.assertIs(entry(rep), rep["steppers"]["stepper_x"])
        # a current within the register's resolution is the same setup
        entry(rep, fingerprints={"stepper_x": dict(FP, run_current=1.21)})

    def test_not_a_report(self):
        self.refused("not a calibration report", rep={"type": "verify"})
        self.refused("format 1 not supported",
                     rep=dict(report([20]), schema=1))
        self.refused("no usable entry", name="stepper_y",
                     members=["stepper_y"])
        self.refused("row 1 has no valid speed / dir / h", rep=report(
            [20], report=[{"speed": 20.0}]))
        self.refused("no measured point", rep=report([20], report=[]))
        self.refused("no usable speeds", rep=report([20], speeds=[]))
        self.refused("no usable speeds", rep=report([20], speeds=["20"]))
        self.refused("does not list its harmonics",
                     rep=dict(report([20]), harmonics=None))
        # the file of another session under this name
        self.refused("report of calibration s1, the tables come from s7",
                     source="s7")
        # a calibration that was not installed is not the source of tables
        self.refused("was not installed", rep=report([20], kept=True))

    def test_split(self):
        self.refused("SPLIT=1", rep=report([20], split={"tables": {}}))

    def test_group_changed(self):
        self.refused("motor group changed",
                     members=["stepper_x", "stepper_x1"])

    def test_harmonics(self):
        self.refused("use HARMONICS=1,2,4,8", harmonics=[4])
        self.refused("HARMONICS=", harmonics=[1, 2, 4, 8, 16])

    def test_period(self):
        self.refused("electrical period changed", period=0.4)
        self.refused("electrical period changed",
                     rep=report([20], period_mm=None))

    def test_axes(self):
        self.refused("AXES=3d", axes="3d")

    def test_fingerprint(self):
        self.refused("the points of calibration s1: the driver setup of "
                     "stepper_x changed since (run_current",
                     fingerprints={"stepper_x": dict(FP, run_current=1.5)})
        # nothing recorded: refused, not passed
        rep = report([20], fingerprint=None, fingerprints={})
        self.refused("does not record the driver setup of stepper_x",
                     rep=rep)
        # a report from before "fingerprints": the leader's own entry
        entry(report([20], fingerprints=None))

    GROUP = ["stepper_y", "stepper_y1"]

    def group(self, fps=None, frame=None, **st):
        """A report of the pair stepper_y + stepper_y1 (leader frame,
        0.5 rad apart) checked against a live setup."""
        rep = report([20, 40])
        was = {"members": self.GROUP, "leader": "stepper_y",
               "frame": "leader", "rel": 1, "offset": 0.5}
        entry_y = dict(rep["steppers"]["stepper_x"], members=self.GROUP,
                       fingerprint=None,
                       fingerprints={n: FP for n in self.GROUP},
                       member_frames={"stepper_y1": was})
        entry_y.update(st)
        rep["steppers"] = {"stepper_y": entry_y}
        return entry(rep, name="stepper_y", members=self.GROUP,
                     fingerprints=dict({n: FP for n in self.GROUP},
                                       **(fps or {})),
                     frames={"stepper_y1": dict(was, **(frame or {}))})

    def group_refused(self, text, **kw):
        with self.assertRaises(merge.MergeError) as e:
            self.group(**kw)
        self.assertIn(text, str(e.exception))

    def test_group_every_member(self):
        self.group()
        # only the follower's current changed (the profile check passes
        # after SAVE ADOPT=1: the provenance follows the new setup)
        self.group_refused(
            "driver setup of stepper_y1 changed since (run_current",
            fps={"stepper_y1": dict(FP, run_current=1.6)})
        self.group_refused(
            "does not record the driver setup of stepper_y1",
            fingerprints={"stepper_y": FP})
        self.group_refused("driver setup of stepper_y1 is not known now",
                           fps={"stepper_y1": None})

    def test_group_frame(self):
        # within the tolerance of the profile check (groups.OFFSET_TOL)
        self.group(frame={"offset": 0.5 + 0.02})
        self.group_refused("angle between stepper_y and stepper_y1 changed "
                           "by 0.300 rad", frame={"offset": 0.8})
        self.group_refused("corrected in another way then (frame leader",
                           frame={"frame": "own"})
        self.group_refused("corrected in another way", frame={"rel": -1})
        self.group_refused("is not known now", frame={"offset": None})
        self.group_refused("does not record how stepper_y1 was corrected",
                           member_frames={})

    def test_shapes_and_derived_values(self):
        # a number where an object belongs, values that only fail when the
        # tables are built: all refused here, none raises anything else
        for key, bad in (("fingerprints", 7), ("member_frames", [1]),
                         ("sources", 3), ("sources", {"s0": 1}),
                         ("interval_checks", [1]), ("members", "stepper_x"),
                         ("members", [1]), ("speeds", 20), ("report", 5),
                         ("fingerprint", "x")):
            with self.assertRaises(merge.MergeError, msg=key):
                entry(report([20, 40], **{key: bad}))
        for rep in (None, [], 7, {"type": "calibration", "schema": 3,
                                   "session": "s1", "harmonics": HS,
                                   "steppers": 5}):
            with self.assertRaises(merge.MergeError):
                entry(rep)
        # a noise that overflowed the weight of a point: bounded now
        rep = report([20, 40])
        rep["steppers"]["stepper_x"]["report"][0]["noise"] = 1e-200
        st = entry(rep)
        merge.build("static", st["report"], [20, 40], FP, PERIOD, HS)
        # a correction no table takes
        rep = report([20, 40])
        for x in rep["steppers"]["stepper_x"]["report"]:
            x["c"] = [0.01, 0.0] if x["speed"] == 20 else [0.0, 0.01]
        rep["steppers"]["stepper_x"]["speeds"] = [20, 20.1]
        for x in rep["steppers"]["stepper_x"]["report"]:
            x["speed"] = 20 if x["speed"] == 20 else 20.1
        self.refused("its points do not give tables", rep=rep)
        # speeds no motor runs at (two of them add up to inf)
        self.refused("no usable speeds", rep=report([20, 1e308]))
        rep = report([20, 40])
        rep["steppers"]["stepper_x"]["report"][0]["speed"] = 10001.0
        self.refused("no valid speed / dir / h", rep=rep)
        rep = report([20, 40])
        rep["steppers"]["stepper_x"]["report"][0]["probed"] = 7
        self.refused('"probed" is not a session', rep=rep)

    def test_accepted_correction_within_the_cap(self):
        # models.CAP: what a calibration accepts per harmonic.  A row above
        # it is damaged, and "static" may average it into the table: one
        # H1 row of 0.30 rad was an outlier while the other speeds stood,
        # and became 0.15 rad over 20-120 mm/s once two of them were
        # measured again and failed
        self.assertEqual(models.cap(1), 0.06)
        self.assertEqual(models.cap(4), 0.06)       # 0.045 until 0.15.1
        self.assertEqual(models.cap(8), 0.015)
        self.assertEqual(models.cap(16), models.CAP_OTHER)
        vs = [20, 40, 80, 120]
        rep = report(vs)
        rows = rep["steppers"]["stepper_x"]["report"]
        bad = [x for x in rows if (x["speed"], x["dir"], x["h"])
               == (40, 1, 1)][0]
        bad["c"] = [0.30, 0.0]
        for model in models.MODELS:
            self.refused("row 9 (40 mm/s + H1): an accepted correction of "
                         "0.300 rad, above the 0.060 rad a calibration "
                         "accepts for H1", rep=rep, model=model)
        # what it would have built, with 80 and 120 failed since
        later = [dict(x, ok=False, why="no improvement")
                 if x["speed"] in (80, 120) else x for x in rows]
        t, _ = merge.build("static", later, vs, FP, PERIOD, HS)
        self.assertGreater(t[(1, 1)][0][1], models.cap(1))
        # at the cap, and a rejected row above it, are fine
        bad["c"] = [0.06, 0.0]
        entry(rep, model="static")
        bad.update(c=[0.30, 0.0], ok=False, why="correction too large")
        entry(rep, model="static")
        # H4, issue #39 Y at 10 mm/s: 0.0473 rad is a row a calibration
        # accepts from 0.15.2 on, 0.087 rad (an outlier of the corpus) not
        # - in a report written by 0.15.2 or later; an older (or unknown)
        # writer never accepted more than 0.045, so such a row in its
        # report is damaged
        rep = report(vs)
        rep["meta"]["plugin"] = "0.15.2"
        h4 = [x for x in rep["steppers"]["stepper_x"]["report"]
              if (x["speed"], x["dir"], x["h"]) == (20, 1, 4)][0]
        h4["c"] = [-0.04729, -0.00227]
        entry(rep)
        h4["c"] = [-0.087, 0.0]
        self.refused("an accepted correction of 0.087 rad, above the 0.060 "
                     "rad a calibration accepts for H4", rep=rep)
        h4["c"] = [-0.04729, -0.00227]
        for old in ("0.15.1", "0.14.3", None):
            if old is None:
                del rep["meta"]["plugin"]
            else:
                rep["meta"]["plugin"] = old
            self.refused("an accepted correction of 0.047 rad, above the "
                         "0.045 rad a calibration accepts for H4", rep=rep)
        rep["meta"]["plugin"] = "0.16.0-beta.1"
        entry(rep)
        self.assertEqual(models.cap_of_writer(4, "0.15.1"), 0.045)
        self.assertEqual(models.cap_of_writer(4, "0.15.2"), 0.06)
        self.assertEqual(models.cap_of_writer(4, "junk"), 0.045)
        self.assertEqual(models.cap_of_writer(1, None), 0.06)
        # H8 has its own
        rep = report(vs)
        rep["steppers"]["stepper_x"]["report"][3]["c"] = [0.0, 0.02]
        self.refused("above the 0.015 rad a calibration accepts for H8",
                     rep=rep)
        # numbers abs() overflows on - also on a rejected row, whose
        # response WARM=1 starts from
        for key in ("c", "G", "d", "resid"):
            rep = report([20, 40])
            rep["steppers"]["stepper_x"]["report"][1].update(
                ok=False, why="no improvement", **{key: [1.7e308, 1.7e308]})
            self.refused('"%s" is not a pair of numbers' % key, rep=rep)
        # an empty session on a carried row is no session
        rep = report([20, 40])
        rep["steppers"]["stepper_x"]["report"][0].update(carried=True,
                                                         measured="")
        self.refused("does not say which calibration measured it", rep=rep)

    def test_only_the_model_in_use_is_built(self):
        # H1 at 40 and 40.1 mm/s, 1.2 rad apart: as a table that is too
        # steep (profiles.MAX_SPEED_SLOPE), as "static" (one value per
        # direction) it is a valid calibration.  The model the tables were
        # built with decides, the other one is not built
        rep = report([40, 40.1, 80])
        for x in rep["steppers"]["stepper_x"]["report"]:
            # H4 / H8 are tables in both models: the same at every speed
            c = cmath.rect(0.01, {40: 0.0, 40.1: 1.2, 80: 0.1}[x["speed"]]
                           if x["h"] in models.STATIC_HARMONICS else 0.3)
            x["c"] = [c.real, c.imag]
        entry(rep, model="static")
        self.refused("its points do not give tables", rep=rep,
                     model="table")
        self.assertEqual(merge.effective_model("static", rep), "static")
        self.assertEqual(merge.effective_model(None, rep), "table")
        self.assertEqual(merge.effective_model(None, {}), "table")
        self.assertEqual(merge.effective_model(
            None, dict(rep, model="static")), "static")
        # absent is absent; anything recorded has to be a model - an empty
        # value is damage, and must not select the report's or the default
        self.assertEqual(merge.effective_model(None, {"model": None}),
                         "table")
        for prov, model in ((None, ["table"]), (None, "tabel"), (["x"], "t"),
                            (3, "table"), ("", {"a": 1}), ([], "static"),
                            ("", "static"), (None, []), (None, ""),
                            (None, 0), (False, "table"), ({}, "table")):
            with self.assertRaises(merge.MergeError) as e:
                merge.effective_model(prov, dict(rep, model=model))
            self.assertIn("the model of the tables", str(e.exception))

    def test_empty_probed_is_damage(self):
        # None is "unknown origin" (WARM=1 probes again, MERGE=1 names the
        # speeds); "" is not something the plugin writes
        rep = report([20, 40])
        rep["steppers"]["stepper_x"]["report"][0].update(warm=True,
                                                         probed="")
        self.refused("names an empty session as the one its WARM=1 start "
                     "came from", rep=rep)
        rep["steppers"]["stepper_x"]["report"][0]["probed"] = None
        merge.entry_of(rep, "stepper_x", "s1")

    def skips(self, chip="adxl345", **st):
        """H2 at 20 mm/s skipped as "weak probe response", H8 at 40 mm/s
        as "below noise", H4 at 40 mm/s failed ("no improvement")."""
        rep = report([20, 40, 80], accel_chip=chip, **st)
        for x in rep["steppers"]["stepper_x"]["report"]:
            k = (x["speed"], x["h"])
            why = {(20, 2): "weak probe response", (40, 8): "below noise",
                   (40, 4): "no improvement twice"}.get(k)
            if why:
                x.update(ok=False, why=why)
        return rep

    def test_skips_belong_to_the_accelerometer(self):
        entry(self.skips(), chip="adxl345")
        entry(self.skips(), chip=None)          # not compared
        self.refused(
            'the points at 20,40 mm/s were skipped for want of signal '
            '("weak probe response", "below noise") with adxl345, this run '
            'measures with lis2dw: what another accelerometer could not '
            'see says nothing about this one - measure 20,40 mm/s again '
            '(include them in SPEEDS=) or calibrate in full',
            rep=self.skips(), chip="lis2dw")
        # measured again, the skips are gone: the accepted corrections of
        # the other accelerometer stay (they are the motor's), and so does
        # a correction that failed
        entry(self.skips(), chip="lis2dw", new_speeds=[20.0, 40.0])
        self.refused("the points at 40 mm/s were skipped",
                     rep=self.skips(), chip="lis2dw", new_speeds=[20.0])
        # the accelerometer is not recorded
        self.refused("with an accelerometer that is not recorded",
                     rep=self.skips(chip=None), chip="adxl345")
        # IDEX: the same chip with the carriages in another mode
        rep = self.skips(where={"carriages": "PRIMARY"})
        entry(rep, chip="adxl345", where={"carriages": "PRIMARY"})
        self.refused("with adxl345 with the carriages in PRIMARY",
                     rep=rep, chip="adxl345", where={"carriages": "COPY"})

    def test_skip_inherited_from_another_accelerometer(self):
        # the row is this report's (lis2dw), the skip was taken over by
        # WARM=1 from s0, which measured with an adxl345
        def rep(chip0):
            r = self.skips(chip="lis2dw", sources={"s0": {
                "accel_chip": chip0, "fingerprints": {"stepper_x": FP}}})
            for x in r["steppers"]["stepper_x"]["report"]:
                if (x["speed"], x["h"]) == (20, 2):
                    x.update(warm=True, probed="s0", why="weak probe "
                             "response (previous calibration)")
            return r
        entry(rep("lis2dw"), chip="lis2dw")
        self.refused("the points at 20 mm/s were skipped for want of "
                     "signal", rep=rep("adxl345"), chip="lis2dw")
        self.refused("measure 20 mm/s again", rep=rep("adxl345"),
                     chip="lis2dw")
        # ... and the other way round: back on an adxl345, the skip taken
        # over from s0 is this accelerometer's again, the report's own
        # one (40 mm/s H8, measured with the lis2dw) is not
        self.refused("the points at 40 mm/s were skipped for want of "
                     "signal (\"weak probe response\", \"below noise\") "
                     "with lis2dw, this run measures with adxl345",
                     rep=rep("adxl345"), chip="adxl345")

    def test_refusal_names_every_speed_of_the_session(self):
        # s0 supplied a carried measurement (20 mm/s) and the origin of a
        # WARM=1 row at 80 mm/s; its setup does not fit any more.  Both
        # speeds have to be measured again, and the message says so
        # (s0 at 1.2 A; the report's own run, s1, and the live setup at
        # 1.5 A)
        now = {"stepper_x": dict(FP, run_current=1.5)}
        rep = report([20, 40, 80], fingerprint=now["stepper_x"],
                     fingerprints=dict(now), sources={"s0": {
                         "accel_chip": "adxl345",
                         "fingerprints": {"stepper_x": FP}}})
        for x in rep["steppers"]["stepper_x"]["report"]:
            if x["speed"] == 20:
                x.update(carried=True, measured="s0")
            if x["speed"] == 80 and x["h"] == 2:
                x.update(warm=True, probed="s0")
        # 20 measured again: only the WARM=1 origin at 80 is left of s0
        for new, want in (((), "20,80"), ((80.0,), "20"), ((20.0,), "80")):
            with self.assertRaises(merge.MergeError) as e:
                entry(rep, fingerprints=dict(now), new_speeds=new)
            msg = str(e.exception)
            self.assertIn("the points of calibration s0: the driver setup "
                          "of stepper_x changed since", msg)
            self.assertIn("measure %s mm/s again (include them in "
                          "SPEEDS=)" % want, msg, new)
        entry(rep, fingerprints=dict(now), new_speeds=(20.0, 80.0))
        # the report's own session not fitting: its own rows are named
        # (live setup 1.2 A again: s0 fits, s1 does not)
        for new, want in (((), "40,80"), ((20.0, 80.0), "40")):
            with self.assertRaises(merge.MergeError) as e:
                entry(rep, new_speeds=new)
            self.assertIn("the points of calibration s1: the driver setup",
                          str(e.exception))
            self.assertIn("measure %s mm/s again" % want, str(e.exception))

    def test_session_of_a_row(self):
        # a carried row is its own session's, never the report's; a row of
        # the report's run is the report's, whatever it carries along
        self.assertEqual(merge.session_of({"carried": True,
                                           "measured": "s0"}, "s1"), "s0")
        self.assertEqual(merge.session_of({"measured": "s0"}, "s1"), "s1")
        prior = rows_at([20, 40])
        prior[0]["measured"] = "s9"          # stray, the row is not carried
        prior[1].update(carried=True, measured="s0")
        out = merge.rows(prior, rows_at([60]), [60], "s1", HS)
        self.assertEqual([x["measured"] for x in out[:3]],
                         ["s1", "s0", "s1"])
        # a carried row that does not name its session
        rep = report([20, 40])
        rep["steppers"]["stepper_x"]["report"][0]["carried"] = True
        self.refused("does not say which calibration measured it", rep=rep)

    def test_every_source_of_the_carried_rows(self):
        # a merged report: the rows of 20 mm/s are from s0, measured at
        # 1.20 A; the entry's own fingerprint is the last run's (1.22 A)
        def merged(src):
            rep = report([20, 40], fingerprint=dict(FP, run_current=1.22),
                         fingerprints={"stepper_x": dict(
                             FP, run_current=1.22)}, sources=src)
            for x in rep["steppers"]["stepper_x"]["report"]:
                if x["speed"] == 20:
                    x.update(carried=True, measured="s0")
            return rep
        s0 = {"s0": {"accel_chip": "adxl345",
                     "fingerprints": {"stepper_x": FP},
                     "member_frames": {}}}
        now = {"stepper_x": dict(FP, run_current=1.24)}
        # each step is inside the tolerance of the current (2 %): 1.20 ->
        # 1.22 -> 1.24; s0's rows against the live 1.24 A are not
        entry(merged(s0), fingerprints={"stepper_x": dict(
            FP, run_current=1.22)})
        self.refused("the points of calibration s0: the driver setup of "
                     "stepper_x changed since (run_current",
                     rep=merged(s0), fingerprints=now)
        # ... unless this run measures those speeds again
        entry(merged(s0), fingerprints=now, new_speeds=[20.0])
        entry(merged(s0), fingerprints=now, new_speeds=[20.5])
        # a carried row whose session has no entry: refused
        self.refused("does not record how the points carried over from "
                     "calibration s0 were measured", rep=merged({}))
        self.refused("it does not record the driver setup of stepper_x "
                     "for the points carried over from calibration s0",
                     rep=merged({"s0": {"accel_chip": "adxl345"}}))
        # an entry with nothing in it is no record
        self.refused("does not record how the points carried over from "
                     "calibration s0 were measured", rep=merged({"s0": {}}))
        self.refused("does not record the driver setup of stepper_x for "
                     "the points carried over from calibration s0",
                     rep=merged({"s0": {"fingerprints": {"stepper_x": {}}}}))
        # carried over from itself: not an earlier calibration
        rep = merged(s0)
        for x in rep["steppers"]["stepper_x"]["report"]:
            if x.get("carried"):
                x["measured"] = "s1"
        self.refused("names this report's own calibration (s1)", rep=rep)
        self.assertEqual(merge.carried_sessions(
            merged(s0)["steppers"]["stepper_x"], "s1"), ["s0", "s1"])
        self.assertEqual(merge.carried_sessions(
            merged(s0)["steppers"]["stepper_x"], "s1", [20.0]), ["s1"])

    def test_rows(self):
        def bad(text, change, i=0):
            rep = report([20, 40])
            change(rep["steppers"]["stepper_x"]["report"][i])
            self.refused(text, rep=rep)
        bad('"c" is not a pair of numbers', lambda x: x.pop("c"))
        bad('"c" is not a pair', lambda x: x.update(c=[1.0, float("nan")]))
        bad('"G" is not a pair', lambda x: x.update(G=[1.0]))
        bad('"G" is not a pair', lambda x: x.update(G=None))
        bad('"d" is not a pair', lambda x: x.update(d="x"))
        bad('"ok" is not true / false', lambda x: x.update(ok=1))
        bad('"why" is not a text', lambda x: x.update(why=3))
        bad('"noise" is not a number', lambda x: x.update(noise="1"))
        bad('"disp_um" is not a number', lambda x: x.update(disp_um=-1.0))
        bad("no valid speed / dir / h", lambda x: x.update(speed="20"))
        bad("no valid speed / dir / h", lambda x: x.update(speed=0.0))
        bad("no valid speed / dir / h", lambda x: x.update(dir=0))
        bad("no valid speed / dir / h", lambda x: x.update(h=1.0))
        bad("a harmonic the report does not list", lambda x: x.update(h=3))
        bad('not in the report\'s "speeds"', lambda x: x.update(speed=30.0))
        bad("is there twice", lambda x: x.update(h=1), i=1)
        bad('"measured" is not a session', lambda x: x.update(measured=3))
        # a rejected row needs no correction, an accepted one does
        rep = report([20, 40])
        row0 = rep["steppers"]["stepper_x"]["report"][0]
        row0.update(ok=False, why="weak probe response", c=None, G=None)
        entry(rep)


class Rows(unittest.TestCase):
    def test_marked(self):
        prior = rows_at([20, 40, 80])
        new = rows_at([41, 60], c=0.02j)
        out = merge.rows(prior, new, [41, 60], "s1", HS)
        self.assertEqual(sorted(set(x["speed"] for x in out)),
                         [20, 41, 60, 80])
        self.assertEqual(len(out), 4 * 2 * len(HS))
        for x in out:
            self.assertIs(x["carried"], x["speed"] in (20, 80))
            self.assertEqual(x.get("measured"),
                             "s1" if x["carried"] else None)
        # otherwise the rows are the calibration's, in its order
        self.assertEqual(
            [(x["speed"], x["dir"], x["h"]) for x in out],
            [(v, d, h) for v in (20, 41, 60, 80) for d in (1, -1)
             for h in HS])
        for x in out:
            src = (prior if x["carried"] else new)
            ref = [y for y in src if (y["speed"], y["dir"], y["h"])
                   == (x["speed"], x["dir"], x["h"])][0]
            self.assertEqual({k: v for k, v in x.items()
                              if k not in ("carried", "measured")}, ref)
        # the inputs are not changed
        self.assertNotIn("carried", prior[0])
        self.assertNotIn("carried", new[0])

    def test_dropped_without_a_new_row(self):
        # a speed measured again whose point has no row (not measurable)
        out = merge.rows(rows_at([20, 40]), [], [40], "s1", HS)
        self.assertEqual(set(x["speed"] for x in out), {20})

    def test_merged_again(self):
        first = merge.rows(rows_at([20, 40, 80]), rows_at([60]), [60],
                           "s1", HS)
        out = merge.rows(first, rows_at([80]), [80], "s2", HS)
        by = {x["speed"]: x for x in out}
        self.assertEqual(by[20]["measured"], "s1")   # who measured it
        self.assertEqual(by[60]["measured"], "s2")
        self.assertTrue(by[60]["carried"])
        self.assertFalse(by[80]["carried"])
        self.assertNotIn("measured", by[80])


class Build(unittest.TestCase):
    def merged(self):
        prior = rows_at([20, 40, 80, 120])
        # 40 measured again and failed, 100 added
        new = rows_at([100], c=0.02j) + [
            row(40, d, h, ok=False, why="no improvement")
            for d in (1, -1) for h in HS]
        p = merge.plan([20, 40, 80, 120], [40, 100])
        return merge.rows(prior, new, [40, 100], "s1", HS), p

    def test_equals_models_build(self):
        rows, p = self.merged()
        got = merge.build("table", rows, p["speeds"], FP, PERIOD, HS)
        ref = models.build(
            "table", models.points_from_report(rows, HS), p["speeds"],
            max(p["speeds"]), models.low_hold(FP),
            models.failed_from_report(rows, HS), models.hold_max(PERIOD))
        self.assertEqual(got[0], ref[0])
        self.assertEqual(got[1], ref[1])
        t = got[0][(4, 1)]
        self.assertEqual([x[0] for x in t if x[1] > 0], [20, 80, 100, 120])
        self.assertAlmostEqual(abs(models.lookup(t, 100.0)), 0.02, places=5)

    def test_empty_harmonic_has_an_entry(self):
        rows = [x for x in self.merged()[0] if x["h"] != 8]
        t, _ = merge.build("table", rows, [20, 40, 80, 100, 120], FP,
                           PERIOD, HS)
        self.assertEqual(t[(8, 0)], [])
        self.assertEqual(t[(8, 1)], [])

    def test_refit_of_the_merged_report_gives_the_same_tables(self):
        rows, p = self.merged()
        got, _ = merge.build("static", rows, p["speeds"], FP, PERIOD, HS)
        rep = report(p["speeds"], session="s2", report=rows)
        store = tables.TableStore(["stepper_x"], HS)
        out, _ = tables.refit(store, rep, "static", ["stepper_x"])
        tabs, prov = out["stepper_x"]
        for (h, d), t in got.items():
            self.assertEqual(tabs[d][h], t, (h, d))
        self.assertEqual(prov["source"], "s2")


# the calibration itself ------------------------------------------------------
class M:
    name, label, period = "stepper_x", "stepper x", PERIOD
    members = ["stepper_x"]
    chip_name = "adxl345"

    def where(self):
        return None

    def measurable(self, h, v):
        return True

    def member_cs(self, name, cs):
        return cs


class Stepper:
    fp = FP

    def fingerprint(self):
        return dict(self.fp)


class Store:
    def __init__(self):
        self.provenance = {}
        self.cleared = []

    def set_constant(self, name, cs):
        pass

    def clear(self, name):
        self.cleared.append(name)

    def has(self, name=None):
        return bool(self.provenance.get(name))


class Pc:
    def __init__(self):
        self.store = Store()
        self.profile_problems = {}
        self.results_dir = None
        self.steppers = {"stepper_x": Stepper()}

    def idle(self):
        pass

    def check_profile(self):
        pass


class Gcmd:
    error = RuntimeError

    def __init__(self, **params):
        self.params = params

    def get(self, key, default=None):
        return self.params.get(key, default)


def make(results_dir, gain=1.0, turn=0.004, resp=1.0, **params):
    """A Calibration on a linear plant whose error turns with the speed
    (turn: rad per mm/s); gain: the error's size (another day's motor);
    resp: the size of the response (vibration at stake)."""
    cal = calibrate.Calibration.__new__(calibrate.Calibration)
    cal.pc, cal.hs = Pc(), list(HS)
    cal.axes3d = cal.axes_auto = cal.split = False
    cal.split_results = {}
    cal.gcmd = Gcmd(**params)
    cal.model = "table"
    cal.motors, cal.leaders = {"stepper_x": M()}, ["stepper_x"]
    cal.pc.results_dir = results_dir
    cal.lines = []
    cal.info = cal.lines.append
    cal.progress = lambda *a, **k: None
    cal.progress_step = lambda *a, **k: None
    rng = np.random.default_rng(3)
    err = {h: cmath.rect(0.004 + 0.006 * rng.random(), 6.28 * rng.random())
           for h in HS}
    G = {h: resp * cmath.rect(3000 + 2000 * rng.random(),
                              6.28 * rng.random()) for h in HS}

    def run_at(m, v, sgn, delta, cs, active, kind=None):
        return {h: G[h] * (gain * err[h] * cmath.rect(1.0, turn * v * sgn)
                           + cs.get(h, 0j)) for h in HS}, 1e-3
    cal.run_at = run_at
    return cal


def plan_of(vs):
    return [(v, 10.0) for v in vs]


def calibrated(d, vs=(20.0, 40.0, 80.0, 120.0), session="s1"):
    """A calibration at these speeds: its report on disk and the store's
    provenance pointing at it.  -> its rows"""
    cal = make(d)
    _, rows, _ = cal.calibrate_motor(M(), plan_of(vs))
    rep = report(list(vs), session=session, report=rows)
    with open(os.path.join(d, "calibration-%s.json" % session), "w") as f:
        json.dump(rep, f)
    return json.loads(json.dumps(rows))


def merging(d, session="s1", gain=1.2, **params):
    cal = make(d, gain=gain, **params)
    cal.pc.store.provenance["stepper_x"] = {
        "source": session, "model": "table", "fingerprint": FP}
    return cal


@unittest.skipIf(np is None, "numpy needed")
class Calibrate(unittest.TestCase):
    def test_merge_run(self):
        with tempfile.TemporaryDirectory() as d:
            prior = calibrated(d)
            cal = merging(d)
            plan = plan_of([41.0, 60.0])
            cal.merges = cal.load_merge({"stepper_x": plan})
            mg = cal.merges["stepper_x"]
            self.assertEqual(mg["plan"]["speeds"],
                             [20.0, 41.0, 60.0, 80.0, 120.0])
            tabs, rows, notes = cal.calibrate_motor(M(), plan)
        self.assertEqual(cal.plan_speeds("stepper_x", {"stepper_x": plan}),
                         [20.0, 41.0, 60.0, 80.0, 120.0])
        self.assertEqual(cal.merge_report("stepper_x", {"stepper_x": plan}),
                         {"from": "calibration-s1.json",
                          "speeds": [41.0, 60.0], "replaced": [40.0]})
        # rows: the previous ones at 20 / 80 / 120 untouched, 40 gone
        self.assertEqual(sorted(set(x["speed"] for x in rows)),
                         [20.0, 41.0, 60.0, 80.0, 120.0])
        for x in rows:
            self.assertIs(x["carried"], x["speed"] in (20.0, 80.0, 120.0))
            self.assertTrue(x["ok"], x)
        old = [x for x in prior if x["speed"] != 40.0]
        self.assertEqual([{k: v for k, v in x.items()
                           if k not in ("carried", "measured")}
                          for x in rows if x["carried"]], old)
        # the tables: models.build() on the merged rows and plan
        ref, ref_notes = models.build(
            "table", models.points_from_report(rows, HS),
            [20.0, 41.0, 60.0, 80.0, 120.0], 120.0, models.low_hold(FP),
            models.failed_from_report(rows, HS), models.hold_max(PERIOD))
        self.assertEqual(tabs, ref)
        self.assertEqual(notes, ref_notes)
        self.assertEqual([p[0] for p in tabs[(1, 1)]],
                         [20.0, 41.0, 60.0, 80.0, 120.0])
        # the new points are this run's (a 1.2x larger error), the others
        # the previous calibration's
        for (h, dr), t in tabs.items():
            c_old = {x["speed"]: abs(complex(*x["c"])) for x in prior
                     if x["h"] == h and (x["dir"] > 0) == bool(dr)}
            by = {p[0]: p[1] for p in t}
            self.assertAlmostEqual(by[80.0], c_old[80.0], places=5)
            self.assertAlmostEqual(by[41.0], 1.2 * c_old[40.0], delta=2e-4)
        self.assertFalse(cal.nothing_usable("stepper_x", tabs))
        # the interval check runs on the merged points
        chk = models.interval_checks(rows, PERIOD)
        self.assertEqual(set(chk), {"intervals", "dips"})
        self.assertIn("MERGE=1 into calibration s1", merge.describe(
            "stepper x", mg["from"], mg["plan"]))

    def test_no_new_point_keeps_the_previous_calibration(self):
        with tempfile.TemporaryDirectory() as d:
            calibrated(d)
            cal = merging(d)
            plan = plan_of([60.0])
            cal.merges = cal.load_merge({"stepper_x": plan})
            # the accelerometer sees nothing: every new point is skipped
            cal.run_at = lambda *a, **k: ({h: 0j for h in HS}, 1e-3)
            tabs, rows, _ = cal.calibrate_motor(M(), plan)
        self.assertFalse(any(x["ok"] for x in rows if not x["carried"]))
        self.assertTrue(any(tabs.values()))
        self.assertTrue(cal.nothing_usable("stepper_x", tabs))

    def test_normal_calibration_unchanged(self):
        with tempfile.TemporaryDirectory() as d:
            cal = make(d)
            tabs, rows, _ = cal.calibrate_motor(M(), plan_of([20.0, 40.0]))
        self.assertNotIn("carried", rows[0])
        self.assertFalse(cal.nothing_usable("stepper_x", tabs))
        self.assertIsNone(cal.merge_report("stepper_x", {}))
        self.assertEqual(cal.plan_speeds(
            "stepper_x", {"stepper_x": plan_of([20.0, 40.0])}),
            [20.0, 40.0])

    def refused(self, text, change=lambda cal: None, speeds=(60.0,),
                session="s1", **params):
        with tempfile.TemporaryDirectory() as d:
            calibrated(d)
            cal = merging(d, session, **params)
            change(cal)
            with self.assertRaises(RuntimeError) as e:
                cal.load_merge({"stepper_x": plan_of(speeds)})
        self.assertIn(text, str(e.exception))
        return str(e.exception)

    def test_refusals(self):
        msg = self.refused("report calibration-s0.json not readable",
                           session="s0")
        self.assertIn("stepper x: MERGE=1 not possible", msg)
        self.assertIn("Nothing was measured", msg)

        def no_report(cal):
            cal.pc.store.provenance["stepper_x"] = {"fingerprint": FP}
        self.refused("no calibration report recorded", no_report)

        def changed(cal):
            cal.pc.profile_problems = {"stepper_x": ["run_current"]}
        self.refused("driver setup changed", changed)

        def joint(cal):
            cal.pc.store.provenance["stepper_x"]["joint"] = True
        self.refused("joint calibration", joint)

        def split(cal):
            cal.pc.store.provenance["stepper_x"]["group"] = {
                "frame": "split"}
        self.refused("SPLIT=1 calibration", split)

        def split_now(cal):
            cal.split = True
        self.refused("not available with SPLIT=1", split_now)

        def harmonics(cal):
            cal.hs = [4]
        self.refused("use HARMONICS=1,2,4,8", harmonics)

        def period(cal):
            cal.motors["stepper_x"].period = 0.4
        self.refused("electrical period changed", period)

        def adopted(cal):
            # ADOPT: the provenance follows the new setup, the report's
            # points were measured on the old one
            cal.pc.steppers["stepper_x"].fp = dict(FP, run_current=1.6)
        self.refused("the points of calibration s1: the driver setup of "
                     "stepper_x changed since", adopted)

        def axes(cal):
            cal.axes3d = True
        self.refused("AXES=3d", axes)

    def test_refused_over_the_limit(self):
        vs = [10.0 * i for i in range(1, 32)]
        with tempfile.TemporaryDirectory() as d:
            cal = make(d)
            rep = report(vs)
            with open(os.path.join(d, "calibration-s1.json"), "w") as f:
                json.dump(rep, f)
            cal = merging(d)
            with self.assertRaises(RuntimeError) as e:
                cal.load_merge({"stepper_x": plan_of([75.0, 101.0])})
            # replacing 100 by 101 alone fits
            cal.load_merge({"stepper_x": plan_of([101.0])})
        msg = str(e.exception)
        self.assertIn("stepper x: MERGE=1 would give 32 speeds, 1 more "
                      "than the 31", msg)
        self.assertIn("Calibrated now: 10,20,30", msg)

    def test_model(self):
        # the model of the current tables, not this run's default
        with tempfile.TemporaryDirectory() as d:
            calibrated(d)
            cal = merging(d)
            cal.pc.store.provenance["stepper_x"]["model"] = "static"
            cal.load_merge({"stepper_x": plan_of([60.0])})
            self.assertEqual(cal.model, "static")
        self.refused("keeps the model of the current calibration (table)",
                     MODEL="static")


if __name__ == "__main__":
    unittest.main()
