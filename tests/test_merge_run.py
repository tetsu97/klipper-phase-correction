"""A calibration from the first move to the saved profile: what is left
when it fails on the way (review of MERGE=1 / GAPS=1, 9. 12. 2026).

The real run() (measure_motors, calibrate_motor, finish, the report
writer) with two motors on the linear plant of test_merge.py and a real
TableStore; the motion (begin / enter / end) is a spy, the setup
(check_ready, prepare) is given.  Failures are injected: a capture error,
a stop in a motor's last gap point, a stop / shutdown / carriage error on
the way back, a report or profile that cannot be written.  After each the
tables, their provenance, the correction state and the saved profile must
be the ones from before.

Then the chain a merged report has to survive: report writer -> REFIT ->
WARM=1 -> another MERGE=1, and a merge whose new points were all rejected.

    python -m unittest discover tests
"""
import cmath
import json
import os
import sys
import tempfile
import unittest
from types import SimpleNamespace

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load  # noqa: E402
import test_merge as tm  # noqa: E402

profiles, models, groups, tables, speeds, merge = load(
    "profiles", "models", "groups", "tables", "speeds", "merge")
np = tm.np
if np is not None:
    measure = load("measure")
    calibrate = tm.calibrate

HS, PERIOD, FP = tm.HS, tm.PERIOD, tm.FP
X, Y = "stepper_x", "stepper_y"
VS = [20.0, 40.0, 80.0, 120.0]
TURN = 0.03         # flagged between speeds 40 mm/s apart (test_gaps.py)


class Err(Exception):
    """gcmd.error = printer.command_error, as in Klipper."""


class Printer:
    command_error = Err
    down = False

    def is_shutdown(self):
        return self.down


class Gcmd(tm.Gcmd):
    error = Err

    def get_int(self, key, default=None, minval=None, maxval=None):
        return int(self.params.get(key, default))


class Mo:
    """A measure.Motor as far as the calibration reads it."""
    period, chip_name, accel, setup = PERIOD, "adxl345", 4000.0, None

    def __init__(self, name, members=None, frame=None):
        self.name = name
        self.members = list(members or [name])
        self.label = groups.label(self.members)
        self.frame = frame

    def measurable(self, h, v):
        return True

    def member_cs(self, name, cs):
        return cs

    def member_tables(self, name, t):
        return t

    def group_entry(self, member):
        if len(self.members) < 2:
            return None
        return dict({"members": list(self.members), "leader": self.name,
                     "frame": "leader", "rel": 1, "offset": 0.5},
                    **(self.frame or {}) if member != self.name else {})

    def where(self):
        return None


class Pc:
    def __init__(self, d, names):
        self.names, self.harmonics = list(names), list(HS)
        self.store = tables.TableStore(names, HS, error=Err)
        self.steppers = {n: tm.Stepper() for n in names}
        self.results_dir = d
        # its own directory: the reports can be unwritable without it
        self.profile_path = os.path.join(d, "cfg", "profile.json")
        # idle() = wait_moves + flush: where a stop or a shutdown can
        # arrive; on_idle(count) injects it
        self.idles, self.on_idle = 0, None
        # restore() of everything (the rollback), counted
        self.full_restores = 0
        real = self.store.restore

        def restore(snap):
            if len(snap) == len(self.names):
                self.full_restores += 1
            return real(snap)
        self.store.restore = restore
        self.profile_problems = {}
        self.enabled = self.forced = False
        self.prompt_lines, self.run_warnings, self.group_notes = [], [], []
        self.calibrating, self.calibrating_members = None, set()
        self.stop_request = False
        self.last_report = None
        self.saves, self.fatal_msgs = [], []
        self.fail_save = False

    def idle(self):
        self.idles += 1
        if self.on_idle:
            self.on_idle(self.idles)

    def check_profile(self):
        pass

    clear_recent = check_profile

    def set_live(self, *a):
        pass

    def set_progress(self, **k):
        pass

    def push_recent(self, item):
        pass

    def problem_text(self):
        return ""

    def fatal(self, msg):
        self.fatal_msgs.append(msg)

    def meta(self):
        return {"time": "2026-12-09 12:00:00"}

    def tables_ids(self):
        return {n: profiles.tables_id(self.store.tables[n], HS)
                for n in self.names}

    def save_profile(self, extra=None):
        if self.fail_save:
            raise Err("disk full")
        data = profiles.build(self.names, HS, self.store.tables,
                              self.store.provenance, extra)
        # the previous one stays as profile.prev.json, as in the plugin
        profiles.backup_previous(self.profile_path, data)
        # the report a saved profile names must be there already
        for st in data["steppers"].values():
            if st.get("source"):
                assert os.path.exists(os.path.join(
                    self.results_dir, "calibration-%s.json"
                    % st["source"])), st["source"]
        profiles.write_atomic(self.profile_path, data)
        self.saves.append(data)
        return self.profile_path


def state(pc):
    """What a failed calibration must leave as it was."""
    saved = None
    if os.path.exists(pc.profile_path):
        with open(pc.profile_path) as f:
            saved = f.read()
    return (pc.store.snapshot(), pc.enabled, pc.forced, len(pc.saves),
            saved, pc.calibrating, sorted(
                f for f in os.listdir(pc.results_dir)
                if f.startswith("calibration-")))


def make(d, session, pc=None, names=(X, Y), gain=1.0, turn=TURN, **params):
    cal = calibrate.Calibration.__new__(calibrate.Calibration)
    cal.pc = pc or Pc(d, [X, Y])
    cal.hs, cal.model, cal.session = list(HS), "table", session
    cal.axes3d = cal.axes_auto = cal.split = False
    cal.merge = cal.warm = False
    cal.split_results, cal.prior, cal.merges = {}, {}, {}
    cal.gaps = True
    cal.gcmd, cal.printer = Gcmd(**params), Printer()
    cal.names = cal.leaders = list(names)
    cal.groups = [[n] for n in names]
    cal.motors = {n: Mo(n) for n in names}
    cal.run_log, cal.accel_rates, cal.axes, cal.raw = [], {}, {}, None
    cal.idex, cal.center, cal.accel = None, (150.0, 150.0), 4000.0
    cal.lines, cal.moves = [], []
    cal.info = cal.lines.append
    for note in ("current_note", "mode_note", "driver_note", "axes_note"):
        setattr(cal, note, lambda: None)
    cal.begin = lambda: cal.moves.append("begin")
    cal.enter = lambda m: cal.moves.append("enter " + m.name)
    cal.end = lambda: cal.moves.append("end")
    cal.plan = lambda m, v, cruise_s=None: (10.0, None)
    cal.check_ready = lambda: None
    rng = np.random.default_rng(3)
    err = {h: cmath.rect(0.004 + 0.006 * rng.random(), 6.28 * rng.random())
           for h in HS}
    # 6.0: test_gaps.RESP (only the 69 deg intervals are flagged)
    G = {h: 6.0 * cmath.rect(3000 + 2000 * rng.random(),
                              6.28 * rng.random()) for h in HS}
    cal.dead = set()        # speeds where the accelerometer sees nothing
    # speeds where the motor does not follow the fitted correction: the
    # probes fit, the corrected run is worse ("no improvement")
    cal.worse = set()
    cal.on_run = lambda m, v: None

    cal.kinds = []          # (speed, kind of run): "probe", "warm", ...

    def run_at(m, v, sgn, delta, cs, active, kind=None):
        cal.moves.append("run %s %g" % (m.name, v))
        cal.kinds.append((v, kind))
        cal.on_run(m, v)
        if v in cal.dead:
            return {h: 0j for h in HS}, 1e-3
        out = {}
        for h in HS:
            e = gain * err[h] * cmath.rect(1.0, turn * v * sgn)
            x = e + cs.get(h, 0j)
            if v in cal.worse and abs(x) < 0.15 * abs(e):
                x = 2.0 * e
            out[h] = G[h] * x
        return out, 1e-3
    cal.run_at = run_at
    return cal


def at_finish(cal, hook):
    """hook(i) at the i-th wait from finish() on: 1 and 2 are finish()'s
    own (before and after the correction is switched on), later ones the
    rollback's."""
    orig = cal.finish

    def finish(*a):
        n = [0]

        def on_idle(_):
            n[0] += 1
            hook(n[0])
        cal.pc.on_idle = on_idle
        try:
            return orig(*a)
        finally:
            cal.pc.on_idle = None
    cal.finish = finish


def run(cal, speeds_by=None, merge_into=False, warm=False):
    """Calibration.run() with a given setup: the plans, and for MERGE=1
    and WARM=1 the real preflight."""
    plans = {n: tm.plan_of((speeds_by or {}).get(n, VS))
             for n in cal.leaders}

    def prepare():
        if merge_into:
            cal.merge = True
            cal.merges = cal.load_merge(plans)
        if warm:
            cal.warm = True
            cal.prior = cal.load_prior()
        return plans
    cal.prepare = prepare
    cal.run()
    return plans


def construct(pc, groups=None, **params):
    """Calibration(pc, gcmd): its own __init__ on a Runner that only
    selects the motors (the real one needs a toolhead)."""
    real = calibrate.Runner

    class Fake:
        @staticmethod
        def __init__(self, pc, gcmd):
            self.pc, self.gcmd = pc, gcmd
            self.cfg = {"speeds": None, "model": "table"}
            self.groups = [list(g) for g in
                           groups or [[n] for n in pc.names]]
            self.leaders = [g[0] for g in self.groups]
            self.names = [n for g in self.groups for n in g]
            self.lines = []
            self.info = self.lines.append
    calibrate.Runner = Fake
    try:
        return calibrate.Calibration(pc, Gcmd(**params))
    finally:
        calibrate.Runner = real


def knots(pc, n, h=1, d=1):
    return [p[0] for p in pc.store.tables[n][d][h] if p[1] > 0]


def read(pc, session):
    with open(os.path.join(pc.results_dir,
                           "calibration-%s.json" % session)) as f:
        return json.load(f)


@unittest.skipIf(np is None, "numpy needed")
class Base(unittest.TestCase):
    def setUp(self):
        self._plot = measure.plot
        measure.plot = lambda path: None        # no PNG process
        self._tmp = tempfile.TemporaryDirectory()
        self.fresh()

    def fresh(self):
        """A new results directory (a test with several cases)."""
        self.d = tempfile.mkdtemp(dir=self._tmp.name)

    def tearDown(self):
        measure.plot = self._plot
        self._tmp.cleanup()

    def first(self, **kw):
        """Both motors calibrated at VS, no gap points: session s1."""
        if "names" in kw:
            kw["pc"] = Pc(self.d, list(kw["names"]))
        cal = make(self.d, "s1", **kw)
        cal.gaps = False
        run(cal)
        return cal.pc


class Boundary(Base):
    def failing(self, text, arrange, names=(X, Y), merge_into=False,
                speeds_by=None, enabled=True):
        """A second calibration (s2) that fails: everything as before,
        put back by one rollback."""
        pc = self.first()
        pc.enabled = enabled        # False: switched off by the user since
        before = state(pc)
        cal = make(self.d, "s2", pc, names, gain=1.3)
        arrange(cal)
        with self.assertRaises(Err) as e:
            run(cal, speeds_by, merge_into)
        self.assertIn(text, str(e.exception))
        self.assertEqual(state(pc), before)
        self.assertEqual(pc.full_restores, 1)
        self.assertFalse(pc.forced)
        self.assertEqual(pc.fatal_msgs, [])
        self.assertEqual(pc.last_report, "calibration-s1.json")
        return cal

    def test_success(self):
        pc = self.first()
        self.assertTrue(pc.enabled)
        self.assertEqual(len(pc.saves), 1)
        self.assertEqual(knots(pc, X), VS)
        cal = make(self.d, "s2", pc, gain=1.3)
        run(cal)
        self.assertEqual(pc.full_restores, 0)
        # both motors: the flagged gaps measured in the same run
        self.assertEqual(knots(pc, X), [20.0, 40.0, 60.0, 80.0, 100.0,
                                        120.0])
        self.assertEqual(cal.moves[0], "begin")
        self.assertEqual(cal.moves[-1], "end")
        self.assertLess(cal.moves.index("enter " + Y),
                        cal.moves.index("run %s 20" % Y))
        self.assertEqual(pc.store.provenance[X]["source"], "s2")
        rep = read(pc, "s2")
        for n in (X, Y):
            st = rep["steppers"][n]
            self.assertEqual(st["gap_points"], [60.0, 100.0])
            self.assertFalse(st["kept"])
            self.assertEqual(st["effective_source"], "s2")
            self.assertEqual(rep["tables_id"][n], pc.tables_ids()[n])
            self.assertEqual(st["interval_checks"]["suggested"], [])

    def test_capture_failure_in_a_gap(self):
        def arrange(cal):
            def on_run(m, v):
                if m.name == Y and v == 60.0:
                    raise Err("accelerometer: no data")
            cal.on_run = on_run
        cal = self.failing("accelerometer: no data", arrange)
        self.assertEqual(cal.moves[-1], "end")      # the way back still runs

    def test_stop_between_probes_and_during_travel(self):
        # Exercise the real cruise boundary in a MERGE, including a stop
        # delivered by the reactor while waiting for the approach move.
        for during_travel in (False, True):
            with self.subTest(during_travel=during_travel):
                def arrange(cal):
                    def stop():
                        cal.pc.stop_request = True

                    cal.travel_speed = 90.
                    cal.motor_point = lambda m, s: [s, 0., None]
                    cal.toolhead = SimpleNamespace(
                        manual_move=lambda *a: cal.moves.append("travel"),
                        dwell=lambda t: None, wait_moves=stop)
                    cal.tx_bytes = lambda m: self.fail("started acquisition")
                    cal.pc.set_progress = lambda **kw: self.assertTrue(
                        kw["stop_after_stroke"])

                    def after_probe(m, v):
                        stop()
                        del cal.run_at  # use the real cruise for the next probe
                    if during_travel:
                        del cal.run_at
                    else:
                        cal.on_run = after_probe

                cal = self.failing("stopped on request after 0 of 2",
                                   arrange, names=(X,), merge_into=True,
                                   speeds_by={X: [60.]})
                self.assertEqual(cal.moves.count("travel"), int(during_travel))
                self.assertEqual(cal.moves[-1], "end")

    def test_stop_in_the_last_gap_point_of_a_motor(self):
        # the stop arrives in X's last stroke: nothing checks it inside
        # the motor any more.  The next motor must not move (on an IDEX
        # enter() moves the carriages)
        def arrange(cal):
            def on_run(m, v):
                if m.name == X and v == 100.0:
                    cal.pc.stop_request = True
            cal.on_run = on_run
        cal = self.failing("stopped on request", arrange)
        self.assertNotIn("enter " + Y, cal.moves)
        self.assertFalse([x for x in cal.moves if x.startswith("run " + Y)])
        self.assertEqual(cal.moves[-1], "end")

    def test_stop_in_the_very_last_point(self):
        def arrange(cal):
            def on_run(m, v):
                if m.name == Y and v == 100.0:
                    cal.pc.stop_request = True
            cal.on_run = on_run
        self.failing("stopped on request", arrange)

    def test_stop_on_the_way_back(self):
        def arrange(cal):
            def end():
                cal.moves.append("end")
                cal.pc.stop_request = True
            cal.end = end
        self.failing("stopped on request", arrange)

    def test_shutdown_on_the_way_back(self):
        def arrange(cal):
            def end():
                cal.moves.append("end")
                cal.printer.down = True
            cal.end = end
        self.failing("Klipper shut down during the calibration", arrange)

    def test_shutdown_between_the_motors(self):
        def arrange(cal):
            def on_run(m, v):
                if m.name == X and v == 100.0:
                    cal.printer.down = True
            cal.on_run = on_run
        cal = self.failing("Klipper shut down", arrange)
        self.assertNotIn("enter " + Y, cal.moves)

    def test_carriage_restore_failure(self):
        # IDEX: end() moves the carriages back and can fail
        def arrange(cal):
            def end():
                cal.moves.append("end")
                raise Err("dual_carriage: move out of range")
            cal.end = end
        self.failing("dual_carriage: move out of range", arrange)

    def test_finish_waits(self):
        # finish() waits twice before the result is final (around
        # switching the correction on).  A stop or an error there: the
        # previous tables, flags and profile, nothing saved, no report
        for wait in (1, 2):
            for kind in ("stop", "error"):
                for enabled in (True, False):
                    with self.subTest(wait=wait, kind=kind, on=enabled):
                        self.fresh()

                        def arrange(cal):
                            def hook(i):
                                if i != wait:
                                    return
                                if kind == "error":
                                    raise Err("toolhead: wait failed")
                                cal.pc.stop_request = True
                            at_finish(cal, hook)
                        cal = self.failing(
                            "stopped on request" if kind == "stop"
                            else "toolhead: wait failed", arrange,
                            enabled=enabled)
                        self.assertEqual(cal.moves[-1], "end")

    def test_failed_wait_in_the_rollback(self):
        # the wait fails for good (the reason for the rollback, and again
        # in it): the tables are put back all the same, once
        def arrange(cal):
            def hook(i):
                raise Err("toolhead: wait failed %d" % i)
            at_finish(cal, hook)
        self.failing("toolhead: wait failed 1", arrange)

        # a stop at the second wait, then the rollback's waits fail
        self.fresh()

        def arrange(cal):
            def hook(i):
                if i == 2:
                    cal.pc.stop_request = True
                if i > 2:
                    raise Err("toolhead: wait failed")
            at_finish(cal, hook)
        self.failing("stopped on request", arrange)

        # measure_motors' own rollback (an error in a stroke)
        self.fresh()

        def arrange(cal):
            def on_run(m, v):
                if m.name == Y and v == 80.0:
                    def on_idle(i):
                        raise Err("toolhead: wait failed")
                    cal.pc.on_idle = on_idle
                    raise Err("accelerometer: no data")
            cal.on_run = on_run
        self.failing("accelerometer: no data", arrange)

    def test_kept_motor_and_a_later_failure(self):
        # X keeps its previous calibration (its own partial restore), then
        # Y fails: one full restore
        def arrange(cal):
            cal.dead = set(VS)

            def on_run(m, v):
                if m.name == Y:
                    cal.dead = set()
                    if v == 120.0:
                        raise Err("accelerometer: no data")
            cal.on_run = on_run
            cal.gaps = False
        self.failing("accelerometer: no data", arrange)

    def unwritable(self, cal, when=(Y, 120.0)):
        """From that stroke on the results directory is a file."""
        def on_run(m, v):
            if (m.name, v) == when:
                blocker = os.path.join(self.d, "full")
                open(blocker, "w").close()
                cal.pc.results_dir = os.path.join(blocker, "x")
        cal.on_run = on_run

    def test_report_not_written_merge(self):
        # MERGE=1: merged tables without their rows are nothing - the
        # previous tables and the previous profile / report pair stay
        pc = self.first()
        before = state(pc)
        cal = make(self.d, "s2", pc, (X,), gain=1.3)
        self.unwritable(cal, (X, 60.0))
        cal.gaps = False
        with self.assertRaises(Err) as e:
            run(cal, {X: [60.0]}, True)
        self.assertIn("calibration report not written", str(e.exception))
        self.assertIn("the previous calibration is kept", str(e.exception))
        pc.results_dir = self.d
        self.assertEqual(state(pc), before)
        self.assertEqual(pc.full_restores, 1)
        self.assertEqual(pc.store.provenance[X]["source"], "s1")

    def test_report_replacement_fails_merge(self):
        # the report is written to a temporary file and moved into place:
        # the move fails, the rollback's waits fail too
        pc = self.first()
        before = state(pc)
        cal = make(self.d, "s2", pc, (X,), gain=1.3)
        cal.gaps = False

        def hook(i):
            if i > 2:
                raise Err("toolhead: wait failed")
        at_finish(cal, hook)
        real = os.replace

        def replace(a, b):
            if b.endswith("calibration-s2.json"):
                raise OSError(28, "No space left on device")
            return real(a, b)
        os.replace = replace
        try:
            with self.assertRaises(Err) as e:
                run(cal, {X: [60.0]}, True)
        finally:
            os.replace = real
        self.assertIn("No space left on device", str(e.exception))
        self.assertEqual(state(pc), before)
        self.assertEqual(sorted(os.listdir(self.d)),
                         ["calibration-s1.json", "cfg"])
        self.assertEqual(pc.full_restores, 1)

    def test_report_not_written_plain_calibration(self):
        # a read-only results directory, a writable profile: the
        # measurement is kept and saved, without a source, with a warning
        pc = self.first()
        cal = make(self.d, "s2", pc, gain=1.3)
        self.unwritable(cal)
        run(cal)
        pc.results_dir = self.d
        self.assertEqual(pc.full_restores, 0)
        self.assertEqual(knots(pc, X), [20.0, 40.0, 60.0, 80.0, 100.0,
                                        120.0])
        self.assertTrue(pc.enabled)
        for n in (X, Y):
            self.assertIsNone(pc.store.provenance[n]["source"])
            self.assertNotIn("source", pc.saves[-1]["steppers"][n])
        self.assertEqual(len(pc.saves), 2)
        self.assertFalse(os.path.exists(os.path.join(
            self.d, "calibration-s2.json")))
        warn = [w for w in pc.run_warnings if "NOT WRITTEN" in w]
        self.assertEqual(len(warn), 1)
        self.assertIn("WARM=1, MERGE=1 and PHASE_CORRECTION_REFIT cannot "
                      "work from this calibration", warn[0])
        self.assertIn("report NOT WRITTEN", cal.lines[-1])
        new = pc.store.snapshot()

        # SAVE ADOPT=1 after a driver change, then a restart: the new
        # measurement is what is saved and loaded
        fp = dict(FP, run_current=1.3)
        for n in (X, Y):
            pc.store.adopt(n, fp, "2026-12-09 13:00:00")
        pc.save_profile()
        with open(pc.profile_path) as f:
            parsed, _ = profiles.parse(json.load(f), pc.names, HS)
        for n in (X, Y):
            self.assertEqual(parsed[n]["tables"], new[n][0])
            self.assertEqual(parsed[n]["fingerprint"], fp)
            self.assertIsNone(parsed[n]["source"])
        # the calibration before it is still there
        # (PHASE_CORRECTION_RESTORE): s1, with its report
        with open(profiles.previous_path(pc.profile_path)) as f:
            prev, _ = profiles.parse(json.load(f), pc.names, HS)
        self.assertEqual([p[0] for p in prev[X]["tables"][1][1]], VS)
        self.assertEqual(prev[X]["source"], "s1")

        # nothing to merge into or to start from, said before any move
        cal = make(self.d, "s3", pc, (X,))
        with self.assertRaises(Err) as e:
            run(cal, {X: [60.0]}, True)
        self.assertIn("no calibration report recorded", str(e.exception))
        self.assertEqual(cal.moves, [])
        self.assertEqual(cal.load_prior(), {})
        self.assertIn("WARM=1 not possible (no calibration report "
                      "recorded)", cal.lines[-1])

    def test_neither_report_nor_profile_written(self):
        # no line may say "saved": the tables are in use until a restart
        pc = self.first()
        pc.fail_save = True
        cal = make(self.d, "s2", pc, gain=1.3)
        self.unwritable(cal)
        run(cal)
        self.assertEqual(knots(pc, X)[2], 60.0)
        text = "\n".join(cal.lines[-1:] + pc.run_warnings)
        self.assertIn("profile NOT SAVED", text)
        self.assertIn("report NOT WRITTEN", text)
        self.assertIn("The new tables are in use; the profile was not "
                      "saved either", text)
        self.assertNotIn("and saved", text)
        self.assertNotIn("calibration saved", text)
        last = cal.lines[-1]
        self.assertLess(last.index("NOT SAVED"),
                        last.index("WARNING calibration report NOT WRITTEN"))
        # and with the profile written: said after it
        self.fresh()
        pc = self.first()
        cal = make(self.d, "s2", pc, gain=1.3)
        self.unwritable(cal)
        run(cal)
        self.assertIn("The new tables are in use and saved in the profile",
                      cal.lines[-1])

    def test_profile_not_saved(self):
        # the report is there; the tables work until a restart (as before)
        pc = self.first()
        pc.fail_save = True
        cal = make(self.d, "s2", pc, gain=1.3)
        run(cal)
        self.assertEqual(pc.store.provenance[X]["source"], "s2")
        self.assertTrue(os.path.exists(os.path.join(
            self.d, "calibration-s2.json")))
        self.assertEqual(len(pc.saves), 1)
        self.assertTrue([w for w in pc.run_warnings if "NOT SAVED" in w])

    def test_merge_failures_restore_too(self):
        def arrange(cal):
            def on_run(m, v):
                if v == 60.0:
                    cal.pc.stop_request = True
            cal.on_run = on_run
        # 100 measured, the gap point 60 (between the carried 40 and 80)
        # takes the stop
        self.failing("stopped on request", arrange, names=(X,),
                     merge_into=True, speeds_by={X: [100.0]})

    def test_malformed_report_refused_before_anything_moves(self):
        pc = self.first()
        path = os.path.join(self.d, "calibration-s1.json")
        rep = read(pc, "s1")
        row = [x for x in rep["steppers"][X]["report"] if x["ok"]][3]
        del row["c"]
        with open(path, "w") as f:
            json.dump(rep, f)
        before = state(pc)
        cal = make(self.d, "s2", pc, (X,))
        with self.assertRaises(Err) as e:
            run(cal, {X: [60.0]}, True)
        self.assertIn('"c" is not a pair of numbers', str(e.exception))
        self.assertIn("Nothing was measured", str(e.exception))
        self.assertEqual(cal.moves, [])
        self.assertEqual(state(pc), before)

    def test_rows_that_still_fail_end_as_a_command_error(self):
        # whatever gets past the preflight: an error of the command (the
        # tables come back), never a raw exception (Klipper shuts down)
        pc = self.first()
        before = state(pc)
        cal = make(self.d, "s2", pc, (X,))
        plans = {X: tm.plan_of([60.0])}

        def prepare():
            cal.merges = cal.load_merge(plans)
            del cal.merges[X]["rows"][5]["dir"]
            cal.gaps = False
            return plans
        cal.prepare = prepare
        with self.assertRaises(Err) as e:
            cal.run()
        self.assertIn("cannot be merged (KeyError", str(e.exception))
        self.assertEqual(state(pc), before)


class Chain(Base):
    def merged(self, pc, session, vs, **kw):
        cal = make(self.d, session, pc, (X,), **kw)
        cal.gaps = False
        run(cal, {X: vs}, True)
        return cal

    def test_report_refit_warm_merge(self):
        pc = self.first()
        y_before = pc.store.snapshot([Y])
        self.merged(pc, "s2", [60.0], gain=1.2)
        self.assertEqual(knots(pc, X), [20.0, 40.0, 60.0, 80.0, 120.0])
        self.assertEqual(pc.store.snapshot([Y]), y_before)
        self.assertEqual(pc.store.provenance[X]["source"], "s2")
        self.assertEqual(pc.store.provenance[Y]["source"], "s1")
        rep = read(pc, "s2")
        st = rep["steppers"][X]
        self.assertEqual(st["speeds"], [20.0, 40.0, 60.0, 80.0, 120.0])
        self.assertEqual(st["merged"], {"from": "calibration-s1.json",
                                        "speeds": [60.0], "replaced": []})
        self.assertEqual(sorted(st["sources"]), ["s1", "s2"])
        self.assertEqual(st["sources"]["s1"]["accel_chip"], "adxl345")
        self.assertEqual(set((x["speed"], x["carried"], x.get("measured"))
                             for x in st["report"]),
                         {(20.0, True, "s1"), (40.0, True, "s1"),
                          (60.0, False, None), (80.0, True, "s1"),
                          (120.0, True, "s1")})
        self.assertEqual(rep["tables_id"][X], pc.tables_ids()[X])
        self.assertNotIn(Y, rep["steppers"])

        # REFIT of the merged report: the tables in use
        out, _ = tables.refit(pc.store, rep, "table", [X])
        self.assertEqual(out[X][0], pc.store.copy(X))
        self.assertEqual(out[X][1]["source"], "s2")

        # WARM=1 from it: the carried responses are the ones s1 measured
        s1 = {(x["speed"], x["dir"], x["h"]): complex(*x["G"])
              for x in read(pc, "s1")["steppers"][X]["report"]}
        cal = make(self.d, "s3", pc, (X,))
        prior = cal.load_prior()[X]
        self.assertEqual(sorted(set(k[0] for k in prior)),
                         [20.0, 40.0, 60.0, 80.0, 120.0])
        for (v, d), gs in prior.items():
            for h, g in gs.items():
                if v != 60.0:
                    self.assertEqual(g, s1[(v, d, h)])
        # ... but not with another accelerometer: its response differs
        cal.motors[X].chip_name = "lis2dw"
        self.assertEqual(cal.load_prior()[X], {})
        self.assertIn("measured with another accelerometer", cal.lines[-2])

        # MERGE=1 once more, with another accelerometer for the new point:
        # every source keeps its own
        cal = make(self.d, "s3", pc, (X,), gain=1.1)
        cal.gaps = False
        cal.motors[X].chip_name = "lis2dw"
        run(cal, {X: [41.0, 100.0]}, True)
        self.assertEqual(knots(pc, X), [20.0, 41.0, 60.0, 80.0, 100.0,
                                        120.0])
        st = read(pc, "s3")["steppers"][X]
        self.assertEqual(st["accel_chip"], "lis2dw")
        self.assertEqual({k: v["accel_chip"] for k, v in
                          st["sources"].items()},
                         {"s1": "adxl345", "s2": "adxl345", "s3": "lis2dw"})
        self.assertEqual(
            {x["speed"]: x.get("measured") for x in st["report"]},
            {20.0: "s1", 41.0: None, 60.0: "s2", 80.0: "s1", 100.0: None,
             120.0: "s1"})
        # WARM=1 on the new chip: only what that chip measured
        cal = make(self.d, "s4", pc, (X,))
        cal.motors[X].chip_name = "lis2dw"
        self.assertEqual(sorted(set(k[0] for k in cal.load_prior()[X])),
                         [41.0, 100.0])
        # the table still reaches the carried top speed, and equals the
        # calibration's rules on the merged rows
        ref, _ = merge.build("table", st["report"], st["speeds"], FP,
                             PERIOD, HS)
        for (h, d), t in ref.items():
            self.assertEqual(pc.store.tables[X][d][h], t)
        self.assertEqual(pc.store.tables[X][1][1][-1][0], 120.0)

    def test_failed_low_speed_and_carried_top(self):
        # 20 measured again; the probes fit, but the motor does not follow
        # the correction: "no improvement", a failed correction (not a
        # weak signal) - the table must not hold its 40 mm/s value across
        # it down to standstill
        pc = self.first()
        self.assertEqual(pc.store.tables[X][1][1][0][:2][0], 20.0)
        cal = make(self.d, "s2", pc, (X,))
        cal.gaps = False
        cal.worse = {20.0}
        run(cal, {X: [20.0, 60.0]}, True)
        st = read(pc, "s2")["steppers"][X]
        at20 = [x for x in st["report"] if x["speed"] == 20.0]
        self.assertEqual(len(at20), 2 * len(HS))
        for x in at20:
            self.assertFalse(x["ok"])
            self.assertFalse(x["carried"])
            self.assertTrue(x["why"].startswith("no improvement"), x["why"])
        self.assertEqual(models.failed_from_report(st["report"], HS)[(1, 1)],
                         [20.0])
        self.assertEqual(knots(pc, X), [40.0, 60.0, 80.0, 120.0])
        # ramps in from zero at the failed speed instead of holding
        for h in HS:
            for d in (0, 1):
                t = pc.store.tables[X][d][h]
                self.assertEqual(t[0][:2], (20.0, 0.0), (h, d))
                self.assertEqual(t[1][0], 40.0)
        ref, _ = merge.build("table", st["report"], st["speeds"], FP,
                             PERIOD, HS)
        for (h, d), t in ref.items():
            self.assertEqual(pc.store.tables[X][d][h], t)
        # vtop is the carried 120: no taper point below it
        self.assertEqual(pc.store.tables[X][1][1][-1][0], 120.0)
        self.assertGreater(pc.store.tables[X][1][1][-1][1], 0.0)

    def test_cumulative_drift(self):
        # the current drifts 1.20 -> 1.22 -> 1.24 A over three merges,
        # each step inside the tolerance (2 %).  The rows of s1 are checked
        # against the live setup themselves, not against the last report
        pc = self.first()

        def live(amps):
            pc.steppers[X].fp = dict(FP, run_current=amps)
        live(1.22)
        self.merged(pc, "s2", [60.0])
        st = read(pc, "s2")["steppers"][X]
        self.assertEqual(st["fingerprint"]["run_current"], 1.22)
        self.assertEqual({k: v["fingerprints"][X]["run_current"]
                          for k, v in st["sources"].items()},
                         {"s1": 1.2, "s2": 1.22})
        live(1.24)
        cal = make(self.d, "s3", pc, (X,))
        with self.assertRaises(Err) as e:
            run(cal, {X: [100.0]}, True)
        self.assertIn("the points of calibration s1: the driver setup of "
                      "stepper_x changed since (run_current",
                      str(e.exception))
        self.assertEqual(cal.moves, [])
        # measuring every speed of s1 again leaves only s2's 60 mm/s
        # point to carry, which is within the tolerance
        self.merged(pc, "s3", VS)
        st = read(pc, "s3")["steppers"][X]
        self.assertEqual(sorted(st["sources"]), ["s2", "s3"])
        self.assertEqual(knots(pc, X), [20.0, 40.0, 60.0, 80.0, 120.0])

    def test_warm_skips_an_unknown_accelerometer(self):
        pc = self.first()
        cal = make(self.d, "s2", pc, (X,))
        m = cal.motors[X]
        row = dict(tm.row(20.0, 1, 1), carried=True, measured="s0")
        fps = {"fingerprints": {X: FP}}
        for st in ({"accel_chip": "adxl345", "sources": {}},
                   {"accel_chip": "adxl345",
                    "sources": {"s0": dict(fps, where=None)}},
                   {"accel_chip": "adxl345",
                    "sources": {"s0": dict(fps, accel_chip="lis2dw")}},
                   # the chip fits, the driver setup is not recorded / not
                   # the live one
                   {"sources": {"s0": {"accel_chip": "adxl345"}}},
                   {"sources": {"s0": {
                       "accel_chip": "adxl345",
                       "fingerprints": {X: dict(FP, run_current=1.3)}}}}):
            self.assertEqual(cal.prior_points(m, st, [row]), ({}, 1))
        got, other = cal.prior_points(m, {
            "accel_chip": "lis2dw",
            "sources": {"s0": dict(fps, accel_chip="adxl345")}}, [row])
        self.assertEqual((sorted(got), other), ([(20.0, 1)], 0))
        # a row of the report's own run without a recorded chip
        self.assertEqual(cal.prior_points(m, {}, [tm.row(20.0, 1, 1)]),
                         ({}, 1))

    def test_warm_stroke_after_drift(self):
        # s1: at 20 mm/s the accelerometer sees nothing, the rows say
        # "weak probe response" - WARM=1 takes that as "do not probe
        # again".  Then the current drifts 1.20 -> 1.22 -> 1.24 A, each
        # merge within the tolerance.  Measuring s1's speeds again with
        # WARM=1 on 1.24 A must not start from decisions made on 1.20 A
        for drift in (False, True):
            with self.subTest(drift=drift):
                self.fresh()
                cal = make(self.d, "s1")
                cal.gaps = False
                cal.dead = {20.0}
                run(cal)
                pc = cal.pc
                for x in read(pc, "s1")["steppers"][X]["report"]:
                    if x["speed"] == 20.0:
                        self.assertEqual(x["why"], "weak probe response")
                if drift:
                    pc.steppers[X].fp = dict(FP, run_current=1.22)
                self.merged(pc, "s2", [60.0])
                if drift:
                    pc.steppers[X].fp = dict(FP, run_current=1.24)
                cal = make(self.d, "s3", pc, (X,))
                cal.gaps = False
                run(cal, {X: VS}, True, warm=True)
                at20 = [x for x in read(pc, "s3")["steppers"][X]["report"]
                        if x["speed"] == 20.0]
                kinds = set(k for v, k in cal.kinds if v == 20.0)
                if drift:
                    self.assertIn("another accelerometer or driver setup",
                                  "\n".join(cal.lines))
                    # only s2's point (1.22 A) is a start for 1.24 A
                    self.assertEqual(set(k[0] for k in cal.prior[X]),
                                     {60.0})
                    self.assertIn("probe", kinds)
                    self.assertNotIn("warm", kinds)
                    for x in at20:
                        self.assertTrue(x["ok"], x["why"])
                        self.assertNotIn("warm", x)
                    for h in HS:
                        self.assertEqual(knots(pc, X, h)[0], 20.0)
                else:
                    # the same setup: the previous decision stands (H1 is
                    # probed again anyway: weak_retry, WEAK_HARMONICS)
                    self.assertIn("warm", kinds)
                    for x in at20:
                        if x["h"] != 1:
                            self.assertEqual(
                                x["why"], "weak probe response (previous "
                                          "calibration)")
                    for h in (2, 4, 8):
                        self.assertEqual(knots(pc, X, h)[0], 40.0)

    def test_three_warm_runs_keep_the_origin_of_a_skip(self):
        # s1 (1.20 A): 20 mm/s gives "weak probe response".  s2, WARM=1 at
        # 1.22 A, takes that over without probing - the row is s2's, the
        # decision s1's ("probed").  s3, WARM=1 at 1.24 A: 1.22 -> 1.24 is
        # within the tolerance, 1.20 -> 1.24 is not; the decision must not
        # pass as s2's
        cal = make(self.d, "s1", names=(X,))
        cal.gaps = False
        cal.dead = {20.0}
        run(cal)
        pc = cal.pc

        def warm(session, amps):
            pc.steppers[X].fp = dict(FP, run_current=amps)
            cal = make(self.d, session, pc, (X,))
            cal.gaps = False
            run(cal, warm=True)
            return cal, read(pc, session)["steppers"][X]
        cal, st = warm("s2", 1.22)
        at20 = [x for x in st["report"] if x["speed"] == 20.0
                and x["h"] != 1]
        self.assertEqual(len(at20), 6)
        for x in at20:
            self.assertEqual(x["why"],
                             "weak probe response (previous calibration)")
            self.assertEqual(x["probed"], "s1")
            self.assertNotIn("carried", x)
        # the rows that started from s1's response say so as well
        self.assertEqual(set(x.get("probed") for x in st["report"]
                             if x["speed"] == 80.0), {"s1"})
        self.assertEqual(st["sources"]["s1"]["fingerprints"][X][
            "run_current"], 1.2)
        self.assertEqual(st["sources"]["s1"]["accel_chip"], "adxl345")
        for h in (2, 4, 8):
            self.assertEqual(knots(pc, X, h)[0], 40.0)

        cal, st = warm("s3", 1.24)
        self.assertIn("another accelerometer or driver setup",
                      "\n".join(cal.lines))
        # every origin is s1, but H1 at 20 mm/s: s2 probed that itself
        # (the long probe of a weak H1) - not enough for a warm point
        self.assertEqual(cal.prior[X], {
            k: {1: v[1]} for k, v in cal.prior[X].items()})
        self.assertEqual(sorted(cal.prior[X]), [(20.0, -1), (20.0, 1)])
        self.assertIn((20.0, "probe"), cal.kinds)
        for x in st["report"]:
            self.assertTrue(x["ok"], (x["speed"], x["h"], x["why"]))
            self.assertNotIn("probed", x)
        for h in HS:
            self.assertEqual(knots(pc, X, h)[0], 20.0)
        # s4 at the same current: starts from s3, which probed it all
        cal, st = warm("s4", 1.24)
        self.assertEqual(set(x.get("probed") for x in st["report"]),
                         {"s3"})
        self.assertNotIn("probe", set(k for _, k in cal.kinds))
        # a row whose origin is not recorded is probed again
        row = dict(tm.row(20.0, 1, 2), probed=None, warm=True)
        self.assertEqual(cal.prior_points(
            cal.motors[X], {"accel_chip": "adxl345", "fingerprint": dict(
                FP, run_current=1.24)}, [row], "s4"), ({}, 1))
        row = dict(row, probed="s0")     # no "sources" entry for s0
        self.assertEqual(cal.prior_points(
            cal.motors[X], {"accel_chip": "adxl345", "fingerprint": dict(
                FP, run_current=1.24)}, [row], "s4"), ({}, 1))

    def drifted(self, legacy=False):
        """s1 at 1.20 A (20 mm/s: "weak probe response"), s2 with WARM=1
        at 1.22 A (takes that over), now 1.24 A.  legacy: s2's report as a
        plugin from before "probed" wrote it."""
        cal = make(self.d, "s1", names=(X,))
        cal.gaps = False
        cal.dead = {20.0}
        run(cal)
        pc = cal.pc
        pc.steppers[X].fp = dict(FP, run_current=1.22)
        cal = make(self.d, "s2", pc, (X,))
        cal.gaps = False
        run(cal, warm=True)
        if legacy:
            data = read(pc, "s2")
            st = data["steppers"][X]
            self.assertTrue(any("probed" in x for x in st["report"]))
            for x in st["report"]:
                x.pop("probed", None)
            del st["sources"]
            with open(os.path.join(self.d, "calibration-s2.json"),
                      "w") as f:
                json.dump(data, f)
        for h in (2, 4, 8):
            self.assertEqual(knots(pc, X, h)[0], 40.0)
        pc.steppers[X].fp = dict(FP, run_current=1.24)
        return pc

    def test_legacy_warm_report_has_no_origin(self):
        # the middle run's skip is marked "warm" and nothing says where it
        # came from: not the middle run (1.22 A, within the tolerance of
        # 1.24 A) - unknown, so the point is probed
        pc = self.drifted(legacy=True)
        cal = make(self.d, "s3", pc, (X,))
        cal.gaps = False
        run(cal, warm=True)
        # only what s2 probed itself is a start: H1 at 20 mm/s
        self.assertEqual(sorted(cal.prior[X]), [(20.0, -1), (20.0, 1)])
        self.assertIn((20.0, "probe"), cal.kinds)
        for x in read(pc, "s3")["steppers"][X]["report"]:
            self.assertTrue(x["ok"], (x["speed"], x["h"], x["why"]))
        for h in HS:
            self.assertEqual(knots(pc, X, h)[0], 20.0)

    def test_merge_checks_the_origin_of_inherited_rows(self):
        for legacy in (False, True):
            with self.subTest(legacy=legacy):
                self.fresh()
                pc = self.drifted(legacy)
                before = state(pc)
                # s2's rows are 1.22 A, fine for 1.24 A - but what they
                # took over from s1 (1.20 A) would be carried along: the
                # H2/H4/H8 skips at 20 mm/s, the responses elsewhere
                cal = make(self.d, "s3", pc, (X,))
                with self.assertRaises(Err) as e:
                    run(cal, {X: [60.0]}, True)
                msg = str(e.exception)
                if legacy:
                    self.assertIn(
                        "the points at 20,40,80,120 mm/s were started by "
                        "WARM=1 from an earlier calibration, and the "
                        "report does not say which", msg)
                else:
                    self.assertIn(
                        "the points of calibration s1: the driver setup of "
                        "stepper_x changed since (run_current", msg)
                    self.assertIn("WARM=1 took points over from that "
                                  "calibration", msg)
                self.assertIn("measure 20,40,80,120 mm/s again (include "
                              "them in SPEEDS=)", msg)
                self.assertIn("Nothing was measured", msg)
                self.assertEqual(cal.moves, [])
                self.assertEqual(state(pc), before)
                # some of them are not enough
                cal = make(self.d, "s3", pc, (X,))
                with self.assertRaises(Err) as e:
                    run(cal, {X: [20.0, 60.0]}, True)
                self.assertIn("measure 40,80,120 mm/s again",
                              str(e.exception))
                self.assertEqual(cal.moves, [])
                # as the message says: with those speeds measured again
                cal = make(self.d, "s3", pc, (X,))
                cal.gaps = False
                run(cal, {X: VS + [60.0]}, True)
                for h in HS:
                    self.assertEqual(knots(pc, X, h),
                                     [20.0, 40.0, 60.0, 80.0, 120.0])
        # without the drift the merge of 60 mm/s goes through, the origin
        # (s1) is within the tolerance
        self.fresh()
        pc = self.drifted()
        pc.steppers[X].fp = dict(FP, run_current=1.22)
        self.merged(pc, "s3", [60.0])
        st = read(pc, "s3")["steppers"][X]
        self.assertEqual(sorted(st["sources"]), ["s1", "s2", "s3"])
        self.assertEqual(set(x.get("probed") for x in st["report"]
                             if x["speed"] == 80.0), {"s1"})

    def test_skip_across_an_accelerometer_change(self):
        # s1 (adxl345): 20 mm/s is "weak probe response".  s2 takes it
        # over with WARM=1.  Then a lis2dw is mounted, which sees 20 mm/s
        # fine: MERGE=1 SPEEDS=60 would carry the adxl345's skip along and
        # leave H2/H4/H8 starting at 40 mm/s
        for warm_run in (False, True):
            with self.subTest(warm_run=warm_run):
                self.fresh()
                cal = make(self.d, "s1", names=(X,))
                cal.gaps = False
                cal.dead = {20.0}
                run(cal)
                pc = cal.pc
                if warm_run:
                    cal = make(self.d, "s2", pc, (X,))
                    cal.gaps = False
                    run(cal, warm=True)
                before = state(pc)

                def other(session):
                    cal = make(self.d, session, pc, (X,))
                    cal.gaps = False
                    cal.motors[X].chip_name = "lis2dw"
                    return cal
                cal = other("s3")
                with self.assertRaises(Err) as e:
                    run(cal, {X: [60.0]}, True)
                msg = str(e.exception)
                self.assertIn("the points at 20 mm/s were skipped for want "
                              "of signal", msg)
                self.assertIn("with adxl345, this run measures with "
                              "lis2dw", msg)
                self.assertIn("measure 20 mm/s again (include them in "
                              "SPEEDS=)", msg)
                self.assertIn("Nothing was measured", msg)
                self.assertEqual(cal.moves, [])
                self.assertEqual(state(pc), before)
                # WARM=1 does not start from them either: probed
                cal = other("s3")
                prior = cal.load_prior().get(X, {})
                self.assertEqual(prior, {})
                # as the message says; the accepted corrections of the
                # adxl345 at 40 / 80 / 120 mm/s are carried over
                cal = other("s3")
                run(cal, {X: [20.0, 60.0]}, True)
                for h in HS:
                    self.assertEqual(knots(pc, X, h),
                                     [20.0, 40.0, 60.0, 80.0, 120.0])
                st = read(pc, "s3")["steppers"][X]
                self.assertEqual(st["accel_chip"], "lis2dw")
                self.assertEqual(
                    set(v["accel_chip"] for k, v in st["sources"].items()
                        if k != "s3"), {"adxl345"})
                self.assertTrue(all(x["carried"] for x in st["report"]
                                    if x["speed"] == 80.0))

    def test_substituted_report(self):
        # another calibration's report under the name the tables point at:
        # its weak 20 mm/s rows would take a good point out of this motor
        other = self.first
        cal = make(self.d, "s9", names=(X,))
        cal.gaps = False
        cal.dead = {20.0}
        run(cal)
        with open(os.path.join(self.d, "calibration-s9.json")) as f:
            foreign = f.read()
        self.fresh()
        pc = other(names=(X,))
        with open(os.path.join(self.d, "calibration-s1.json"), "w") as f:
            f.write(foreign)
        cal = make(self.d, "s2", pc, (X,))
        cal.gaps = False
        run(cal, warm=True)
        self.assertEqual(cal.prior, {})
        self.assertIn("WARM=1 not possible (report calibration-s1.json is "
                      "of another calibration): full calibration",
                      "\n".join(cal.lines))
        for h in HS:
            self.assertEqual(knots(pc, X, h)[0], 20.0)

    def test_fresh_rows_are_gated_by_the_cap(self):
        # an error 6x larger: H8 needs more than its 15 mrad cap - the
        # calibration's own gate rejects those points, no accepted row is
        # above the cap
        cal = make(self.d, "s1", names=(X,), gain=6.0)
        cal.gaps = False
        run(cal)
        rows = read(cal.pc, "s1")["steppers"][X]["report"]
        over = [x for x in rows if not x["ok"]
                and x["why"].startswith("correction too large")]
        self.assertTrue(over)
        for x in rows:
            if x["ok"]:
                self.assertLessEqual(abs(complex(*x["c"])),
                                     models.cap(x["h"]))

    def test_over_cap_carried_row(self):
        pc = self.first()
        path = os.path.join(self.d, "calibration-s1.json")
        data = read(pc, "s1")
        row = [x for x in data["steppers"][X]["report"] if x["ok"]
               and (x["speed"], x["h"]) == (40.0, 1)][0]
        row["c"] = [0.30, 0.0]
        with open(path, "w") as f:
            json.dump(data, f)
        before = state(pc)
        for model in ("static", "table"):
            pc.store.provenance[X] = dict(pc.store.provenance[X],
                                          model=model)
            before = state(pc)
            cal = make(self.d, "s2", pc, (X,))
            with self.assertRaises(Err) as e:
                run(cal, {X: [80.0, 120.0]}, True)
            self.assertIn("an accepted correction of 0.300 rad, above the "
                          "0.060 rad a calibration accepts for H1",
                          str(e.exception))
            self.assertEqual(cal.moves, [])
            self.assertEqual(state(pc), before)

    def test_interval_arithmetic_fails_after_the_strokes(self):
        # whatever the interval check does with the measured rows, also
        # with GAPS=0: a command error and the previous tables, never an
        # internal error
        for gaps in (False, True):
            self.fresh()
            pc = self.first()
            before = state(pc)
            cal = make(self.d, "s2", pc, gain=1.3)
            cal.gaps = gaps
            real = models.interval_mids

            def boom(*a, **k):
                raise OverflowError("cannot convert float infinity to "
                                    "integer")
            models.interval_mids = boom
            try:
                with self.assertRaises(Err) as e:
                    run(cal)
            finally:
                models.interval_mids = real
            self.assertIn("the interval check of the calibration failed "
                          "(OverflowError", str(e.exception))
            self.assertEqual(state(pc), before)
            self.assertEqual(pc.full_restores, 1)
            if gaps:
                self.assertIn("no gap points (the interval check failed: "
                              "OverflowError)", "\n".join(cal.lines))

    def test_overflowing_response(self):
        # a rejected row with a response abs() overflows on
        pc = self.first()
        path = os.path.join(self.d, "calibration-s1.json")
        data = read(pc, "s1")
        data["steppers"][X]["report"][2].update(
            ok=False, why="no improvement", G=[1.7e308, 1.7e308])
        with open(path, "w") as f:
            json.dump(data, f)
        before = state(pc)
        # WARM=1 alone: a note and a full calibration, no exception
        cal = make(self.d, "s2", pc, (X,))
        self.assertEqual(cal.load_prior(), {})
        self.assertIn("WARM=1 not possible (report calibration-s1.json "
                      "not readable): full calibration", cal.lines[-1])
        # with MERGE=1: refused before anything moves
        for warm in (False, True):
            cal = make(self.d, "s2", pc, (X,))
            with self.assertRaises(Err) as e:
                run(cal, {X: [60.0]}, True, warm=warm)
            self.assertIn('"G" is not a pair of numbers', str(e.exception))
            self.assertEqual(cal.moves, [])
        self.assertEqual(state(pc), before)

    def test_model_that_is_none(self):
        # a profile without "model", a report whose model is a list
        pc = self.first()
        path = os.path.join(self.d, "calibration-s1.json")
        data = read(pc, "s1")
        data["model"] = ["table"]
        with open(path, "w") as f:
            json.dump(data, f)
        del pc.store.provenance[X]["model"]
        cal = make(self.d, "s2", pc, (X,))
        with self.assertRaises(Err) as e:
            run(cal, {X: [60.0]}, True)
        self.assertIn("the model of the tables (['table']) is not one of "
                      "table, static", str(e.exception))
        self.assertEqual(cal.moves, [])
        with self.assertRaises(Err) as e:
            construct(pc, [[X]], SPEEDS="suggested", MERGE=1)
        self.assertIn("the model of the tables", str(e.exception))
        # an empty value is damage too, in the profile (a REFIT's model)
        # as in the report: no silent "table"
        for prov, model in (([], "table"), ("", "table"), (None, [])):
            data["model"] = model
            with open(path, "w") as f:
                json.dump(data, f)
            pc.store.provenance[X] = dict(pc.store.provenance[X],
                                          model=prov)
            cal = make(self.d, "s2", pc, (X,))
            with self.assertRaises(Err) as e:
                run(cal, {X: [60.0]}, True)
            self.assertIn("the model of the tables (", str(e.exception))
            self.assertEqual(cal.moves, [])
        # the profile's own model stands in for it
        pc.store.provenance[X]["model"] = "table"
        self.merged(pc, "s2", [60.0])

    def test_all_rejected_merge_is_not_installed(self):
        pc = self.first()
        before = pc.store.snapshot()
        saves = len(pc.saves)
        cal = make(self.d, "s2", pc, (X,))
        cal.gaps = False
        cal.dead = {40.0}
        run(cal, {X: [40.0]}, True)
        self.assertEqual(pc.store.snapshot(), before)
        self.assertEqual(knots(pc, X), VS)
        self.assertEqual(pc.store.provenance[X]["source"], "s1")
        self.assertIn("no usable point - previous calibration kept",
                      cal.lines[-1])
        self.assertEqual(len(pc.saves), saves + 1)
        rep = read(pc, "s2")
        st = rep["steppers"][X]
        self.assertTrue(st["kept"])
        self.assertEqual(st["effective_source"], "s1")
        # what was measured is under rejected_*; where a reader looks for
        # the calibration there is nothing
        self.assertEqual((st["report"], st["speeds"], st["tables"]),
                         ([], [], {}))
        self.assertEqual(st["rejected_speeds"], VS)
        self.assertEqual(sorted(set(x["speed"] for x in
                                    st["rejected_report"])), VS)
        self.assertTrue(st["rejected_tables"])
        self.assertEqual(rep["schema"], 3)
        # a plugin from before "kept" (same report format): its REFIT
        # (tables._refit then) finds no accepted point and refuses
        hs = [h for h in rep["harmonics"] if h in HS]
        measured = models.points_from_report(st.get("report", []), hs)
        self.assertTrue(not measured or not (st.get("speeds") or []))
        old = dict(st)
        del old["kept"]
        with self.assertRaises(profiles.ProfileError) as e:
            tables.refit(pc.store, dict(rep, steppers={X: old}), "table",
                         [X])
        self.assertIn("no accepted point in the report", str(e.exception))
        # not the report of the tables in use
        self.assertIsNone(rep["tables_id"][X])
        self.assertEqual(rep["tables_id"][Y], pc.tables_ids()[Y])
        # REFIT must not install what the calibration discarded
        with self.assertRaises(profiles.ProfileError) as e:
            tables.refit(pc.store, rep, "table", [X])
        self.assertIn("was not installed", str(e.exception))
        self.assertIn("calibration-s1.json", str(e.exception))
        # the next merge goes into s1 again, with its 40 mm/s point
        self.merged(pc, "s3", [60.0])
        self.assertEqual(knots(pc, X), [20.0, 40.0, 60.0, 80.0, 120.0])
        self.assertEqual(read(pc, "s3")["steppers"][X]["merged"]["from"],
                         "calibration-s1.json")
        # and a discarded report is no source to merge into
        pc.store.provenance[X]["source"] = "s2"
        cal = make(self.d, "s4", pc, (X,))
        with self.assertRaises(Err) as e:
            run(cal, {X: [100.0]}, True)
        self.assertIn("was not installed", str(e.exception))
        self.assertEqual(cal.moves, [])


class Command(Base):
    """What Calibration.__init__ refuses (nothing is set up, nothing has
    moved)."""

    def refused(self, pc, text, **params):
        before = state(pc)
        with self.assertRaises(Err) as e:
            construct(pc, **params)
        self.assertIn(text, str(e.exception))
        self.assertEqual(state(pc), before)
        return str(e.exception)

    def test_source(self):
        pc = self.first()
        # the calibration the panel's button was shown for is no longer
        # the one in use (a RESTORE queued before the command)
        msg = self.refused(pc, "stepper_x: the tables come from "
                           "calibration s1, not from s0 (SOURCE=)",
                           SPEEDS="60", MERGE=1, SOURCE="s0")
        self.assertIn("Nothing was measured", msg)
        # any selected motor
        pc.store.provenance[Y] = dict(pc.store.provenance[Y], source="s0")
        self.refused(pc, "stepper_y: the tables come from calibration s0, "
                     "not from s1", SPEEDS="60", MERGE=1, SOURCE="s1")
        pc.store.provenance[Y] = dict(pc.store.provenance[Y], source=None)
        self.refused(pc, "stepper_y: the tables come from calibration an "
                     "unknown source, not from s1",
                     SPEEDS="60", MERGE=1, SOURCE="s1")
        # a follower of a group, and before SPEEDS=suggested drops the
        # group (it suggests nothing): X + Y as one group, Y stale
        pc.store.provenance[Y] = dict(pc.store.provenance[Y], source="s0")
        for speeds_arg in ("60", "suggested"):
            self.refused(pc, "stepper_y: the tables come from calibration "
                         "s0, not from s1 (SOURCE=)", groups=[[X, Y]],
                         SPEEDS=speeds_arg, MERGE=1, SOURCE="s1")
        pc.store.provenance[Y] = dict(pc.store.provenance[Y], source="s1")
        self.refused(pc, "SOURCE= belongs to MERGE=1", SPEEDS="60",
                     SOURCE="s1")
        cal = construct(pc, [[X]], SPEEDS="60", MERGE=1, SOURCE="s1")
        self.assertEqual((cal.source, cal.given_speeds), ("s1", [60.0]))
        self.assertIsNone(construct(pc, [[X]], SPEEDS="60",
                                    MERGE=1).source)

    def suggested(self, change):
        """X's report suggests 60 and 100, Y's suggests nothing - and is
        damaged by change(Y's entry, the report)."""
        pc = self.first()
        data = read(pc, "s1")
        self.assertEqual(
            data["steppers"][X]["interval_checks"]["suggested"],
            [60.0, 100.0])
        st = data["steppers"][Y]
        st["interval_checks"] = {"intervals": [], "dips": [],
                                 "suggested": []}
        change(st, data)
        with open(os.path.join(self.d, "calibration-s1.json"), "w") as f:
            json.dump(data, f)
        return pc

    def test_suggested_checks_the_motor_it_would_drop(self):
        # Y would be left out (nothing suggested), X would run.  Y's
        # report is damaged where only a merge of Y would notice: the
        # command is refused as a whole
        def no_source(st, data):
            for x in st["report"][:8]:
                x.update(carried=True, measured="s0")

        def empty_id(st, data):
            st["sources"] = {"s0": {"fingerprints": {Y: FP}}}
            for x in st["report"][:8]:
                x.update(carried=True, measured="")

        def empty_source(st, data):
            st["sources"] = {"s0": {}}
            for x in st["report"][:8]:
                x.update(carried=True, measured="s0")

        def own_session(st, data):
            for x in st["report"][:8]:
                x.update(carried=True, measured="s1")

        def over_cap(st, data):
            [x for x in st["report"] if x["ok"] and x["h"] == 1][0]["c"] = [
                0.3, 0.0]

        def probed_empty(st, data):
            # a WARM=1 report whose origin's setup was emptied
            st["sources"] = {"s0": {}}
            for x in st["report"][:8]:
                x.update(warm=True, probed="s0")

        def probed_members(st, data):
            st["sources"] = {"s0": {"accel_chip": "adxl345"}}
            for x in st["report"][:8]:
                x.update(warm=True, probed="s0")

        def probed_blank(st, data):
            for x in st["report"][:8]:
                x.update(warm=True, probed="")

        def probed_own(st, data):
            for x in st["report"][:8]:
                x.update(warm=True, probed="s1")

        def bad_source(st, data):
            st["sources"] = {"s0": 5}
            for x in st["report"][:8]:
                x.update(carried=True, measured="s0")

        def bad_response(st, data):
            st["report"][3].update(ok=False, why="no improvement",
                                   G=[1.7e308, 1.7e308])
        for change, text in (
                (no_source, "does not record how the points carried over "
                            "from calibration s0 were measured"),
                (empty_id, "does not say which calibration measured it"),
                (bad_source, '"sources" of stepper_y: s0 is not an object'),
                (empty_source, "does not record how the points carried over "
                               "from calibration s0 were measured"),
                (own_session, "names this report's own calibration (s1)"),
                (probed_empty, "does not record how the points started by "
                               "WARM=1 from calibration s0 were measured"),
                (probed_members, "does not record the driver setup of "
                                 "stepper_y for the points started by "
                                 "WARM=1 from calibration s0"),
                (probed_own, "as the earlier one its WARM=1 start came "
                             "from"),
                (probed_blank, "names an empty session as the one its "
                               "WARM=1 start came from"),
                (over_cap, "above the 0.060 rad a calibration accepts"),
                (bad_response, '"G" is not a pair of numbers')):
            with self.subTest(change=change.__name__):
                self.fresh()
                pc = self.suggested(change)
                msg = self.refused(pc, text, SPEEDS="suggested", MERGE=1)
                self.assertIn("no suggestions can be read for stepper_y "
                              "(report calibration-s1.json: ", msg)
                self.assertIn("Nothing was measured", msg)
        # the report intact: Y is left out, X measures its suggestions
        self.fresh()
        pc = self.suggested(lambda st, data: None)
        cal = construct(pc, SPEEDS="suggested", MERGE=1)
        self.assertEqual(cal.suggested, {X: [60.0, 100.0]})
        self.assertEqual(cal.leaders, [X])
        self.assertIn("nothing for stepper_y", cal.lines[0])


class Gaps(Base):
    def test_split_command_measures_no_gaps(self):
        # SPLIT=1 excludes the gap points for the whole command, also for
        # a single motor calibrated in the same run
        real = calibrate.Runner
        seen = {}

        class Fake:
            @staticmethod
            def __init__(self, pc, gcmd):
                self.pc, self.gcmd = pc, gcmd
                self.cfg = {"speeds": None, "model": "table"}
        try:
            calibrate.Runner = Fake
            for params, want in (({}, True), ({"GAPS": 0}, False),
                                 ({"SPLIT": 1}, False),
                                 ({"SPLIT": 1, "GAPS": 1}, False)):
                pc = Pc(self.d, [X, Y])
                cal = calibrate.Calibration(pc, Gcmd(**params))
                seen[tuple(sorted(params))] = cal.gaps
                self.assertEqual(cal.gaps, want, params)
            for params, text in (
                    ({"MERGE": 1}, "MERGE=1 needs SPEEDS="),
                    ({"SPEEDS": "suggested"}, "SPEEDS=suggested needs "
                                              "MERGE=1"),
                    ({"SPEEDS": "60.001,60.004"}, "closer than 0.01 mm/s")):
                # (a calibration: its speeds become table points)
                with self.assertRaises(Err) as e:
                    calibrate.Calibration(Pc(self.d, [X, Y]),
                                          Gcmd(**params))
                self.assertIn(text, str(e.exception))
        finally:
            calibrate.Runner = real
        # the single motor of a mixed run: flagged, not measured
        cal = make(self.d, "s1", names=(X,))
        cal.split, cal.gaps = True, False
        run(cal)
        self.assertEqual(cal.gap_points, {X: []})
        self.assertEqual(knots(cal.pc, X), VS)
        st = read(cal.pc, "s1")["steppers"][X]
        self.assertTrue(st["interval_checks"]["intervals"])
        self.assertEqual(st["interval_checks"]["suggested"], [60.0, 100.0])

    def test_last_place_goes_to_a_speed_that_can_be_measured(self):
        # one place left in the plan; the suggestion tried first is above
        # the toolhead limit: the next one gets the place
        real = calibrate.MAX_SPEEDS
        try:
            calibrate.MAX_SPEEDS = len(VS) + 1
            cal = make(self.d, "s1", names=(X,))
            tried = []

            def plan(m, v):
                tried.append(v)
                return (None, "toolhead speed") if len(tried) == 1 \
                    else (10.0, None)
            cal.plan = plan
            run(cal)
        finally:
            calibrate.MAX_SPEEDS = real
        self.assertEqual(sorted(tried), [60.0, 100.0])
        self.assertEqual(cal.gap_points, {X: [tried[1]]})
        self.assertEqual(len(knots(cal.pc, X)), len(VS) + 1)

    def test_verify_keeps_close_speeds(self):
        # VERIFY / TRIM / the MSLUT calibration measure at the speeds and
        # build no table: 60.001 and 60.004 stay two speeds
        g = Gcmd(SPEEDS="60.004,60.001,20")
        self.assertEqual(measure.parse_speeds(g, "SPEEDS", None),
                         [20.0, 60.001, 60.004])
        self.assertEqual(measure.parse_speeds(Gcmd(), "SPEEDS",
                                              [60.001, 60.004]),
                         [60.001, 60.004])
        with self.assertRaises(Err):
            measure.parse_speeds(g, "SPEEDS", None, table=True)
        self.assertEqual(measure.parse_speeds(
            Gcmd(SPEEDS="60,60.01"), "SPEEDS", None, table=True),
            [60.0, 60.01])

    def test_collision_at_table_precision(self):
        with self.assertRaises(merge.MergeError) as e:
            merge.plan([20.0, 40.0], [60.001, 60.004])
        self.assertIn("60.001 and 60.004 mm/s are the same speed",
                      str(e.exception))
        # a carried speed and a new one just outside the 5 %
        with self.assertRaises(merge.MergeError):
            merge.plan([0.104], [0.099])
        merge.plan([20.0, 40.0], [60.0, 60.01])


class Reload(Base):
    """The profile saved, read back (a restart) and adopted."""
    GROUP = [Y, "stepper_y1"]

    def reloaded(self, pc):
        with open(pc.profile_path) as f:
            parsed, _ = profiles.parse(json.load(f), pc.names, HS)
        new = Pc(self.d, pc.names)
        for n in pc.names:
            p = parsed[n]
            prov = {k: p[k] for k in ("fingerprint", "calibrated",
                                      "adopted", "model", "source", "group")}
            if p.get("joint"):
                prov["joint"] = True
            new.store.replace(n, p["tables"], prov)
        return new

    def group_cal(self, pc, session, frame=None):
        cal = make(self.d, session, pc, (Y,))
        cal.motors = {Y: Mo(Y, self.GROUP, frame)}
        cal.groups, cal.names = [self.GROUP], list(self.GROUP)
        return cal

    def calibrated_group(self):
        pc = Pc(self.d, self.GROUP)
        cal = self.group_cal(pc, "s1")
        cal.gaps = False
        run(cal)
        self.assertEqual(pc.store.provenance["stepper_y1"]["group"]["frame"],
                         "leader")
        return self.reloaded(pc)

    def refused(self, pc, text, frame=None):
        cal = self.group_cal(pc, "s2", frame)
        with self.assertRaises(Err) as e:
            run(cal, {Y: [60.0]}, True)
        self.assertIn(text, str(e.exception))
        self.assertEqual(cal.moves, [])

    def test_group_merges_after_a_restart(self):
        pc = self.calibrated_group()
        cal = self.group_cal(pc, "s2")
        cal.gaps = False
        run(cal, {Y: [60.0]}, True)
        for n in self.GROUP:
            self.assertEqual(knots(pc, n), [20.0, 40.0, 60.0, 80.0, 120.0])
            self.assertEqual(pc.store.provenance[n]["source"], "s2")

    def test_adopted_follower_current(self):
        # only the follower's current changed, and SAVE ADOPT=1 accepted
        # it: the profile check passes, the report's points are from the
        # old setup
        pc = self.calibrated_group()
        new = dict(FP, run_current=1.6)
        pc.steppers["stepper_y1"].fp = new
        pc.store.adopt("stepper_y1", new, "2026-12-09 13:00:00")
        pc.save_profile()
        pc = self.reloaded(pc)
        pc.steppers["stepper_y1"].fp = new
        self.assertEqual(pc.store.provenance["stepper_y1"]["fingerprint"],
                         new)
        self.refused(pc, "driver setup of stepper_y1 changed since "
                         "(run_current")

    def test_adopted_follower_angle(self):
        pc = self.calibrated_group()
        pc.store.adopt("stepper_y1", FP, "2026-12-09 13:00:00", offset=1.1)
        pc.save_profile()
        pc = self.reloaded(pc)
        self.assertEqual(pc.store.provenance["stepper_y1"]["group"]["offset"],
                         1.1)
        self.refused(pc, "angle between stepper_y and stepper_y1 changed "
                         "by 0.600 rad", frame={"offset": 1.1})

    def test_joint_profile_after_a_restart(self):
        # the provenance's "joint" mark is saved with the profile; a joint
        # calibration has no calibration-<session>.json either
        pc = self.calibrated_group()
        for n in self.GROUP:
            pc.store.provenance[n]["joint"] = True
        pc.save_profile()
        pc = self.reloaded(pc)
        self.assertTrue(pc.store.provenance[Y]["joint"])
        self.refused(pc, "the tables come from a joint calibration")
        # a profile saved before that: the group's frame says it
        for n in self.GROUP:
            del pc.store.provenance[n]["joint"]
            pc.store.provenance[n]["group"]["frame"] = "joint"
        self.refused(pc, "the tables come from a joint calibration")
        # single motors of a joint calibration, no mark: no report
        pc = self.first()
        pc.store.provenance[X]["source"] = "j1"
        cal = make(self.d, "s2", pc, (X,))
        with self.assertRaises(Err) as e:
            run(cal, {X: [60.0]}, True)
        self.assertIn("report calibration-j1.json not readable",
                      str(e.exception))


if __name__ == "__main__":
    unittest.main()
