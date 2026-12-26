"""SPLIT=1 calibration of a motor group on a simulated two-motor plant.

The real split_calibrate code runs; the cruise, the lock-in and the single
motor move are replaced by a linear model of two motors that move one
carriage (a gantry with a motor per side, an AWD belt):

  z_h = H0 * (e0 + c0) + H1 * e^(S i h D) * (e1 + c1)

e_m: each motor's own error, c_m: its correction (own frame), H_m: how
strongly it moves the carriage, D: the member's angle minus the leader's,
S: the sense in which the member's angle shows in the leader's lock-in.

Regression (#35): with one table for both motors (the group calibration)
two unlike motors are cancelled at the calibration's angle only; after the
angle changed (an endstop per motor: every homing) the correction can be
worse than none.  With a table per motor it holds at any angle.

    python -m unittest discover tests
"""
import cmath
import math
import os
import random
import sys
import tempfile
import unittest
from types import SimpleNamespace

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load  # noqa: E402

try:
    import numpy as np
except ImportError:
    np = None

if np is not None:
    (_, groups, _, _, _, _, _, measure, _, models, calibrate, split,
     split_calibrate) = load(
        "accel", "groups", "mslut", "actuators", "raw", "speeds", "plots",
        "measure", "metrics", "models", "calibrate", "split",
        "split_calibrate")

HS = [1, 2, 4]
V = 40.0
PERIOD = 0.78
STEP = PERIOD / 256.0           # 64 microsteps, 4 full steps per period
NOISE = 1e-3
LEAD, MEMB = "stepper_y", "stepper_y1"


class Plant:
    def __init__(self, e0, e1, H0, H1, off, sense=1, noise=0.0, seed=1):
        self.e0, self.e1, self.H0, self.H1 = e0, e1, H0, H1
        self.off, self.sense, self.noise = off, sense, noise
        self.rng = random.Random(seed)

    def z(self, const):
        out = {}
        for h in HS:
            c0 = const.get(LEAD, {}).get(h, 0j)
            c1 = const.get(MEMB, {}).get(h, 0j)
            e = cmath.exp(self.sense * 1j * h * self.off)
            n = complex(self.rng.gauss(0, self.noise),
                        self.rng.gauss(0, self.noise))
            out[h] = (self.H0[h] * (self.e0[h] + c0)
                      + self.H1[h] * e * (self.e1[h] + c1) + n)
        return out


class Store:
    def __init__(self):
        self.const = {}

    def set_constant(self, name, cs):
        self.const[name] = dict(cs)

    def clear(self, name):
        self.const.pop(name, None)


class KStepper:
    """klippy's MCU_stepper: the MCU position follows the commanded
    position (the toolhead, every cruise moves it) plus an offset that a
    force move changes."""

    def __init__(self):
        self.cmd = 100.0
        self.offset = 1000 * STEP - 100.0

    def get_step_dist(self):
        return STEP

    def get_commanded_position(self):
        return self.cmd

    def get_mcu_position(self, cmd_pos=None):
        if cmd_pos is None:
            cmd_pos = self.cmd
        return int(round((cmd_pos + self.offset) / STEP))

    def solo(self):
        """Solo steps away from the start."""
        return self.get_mcu_position(100.0) - 1000


class St:
    def __init__(self):
        self.stepper = KStepper()
        self.mscnt_lag = 0.0       # counts the driver did not follow

    def mscnt_error(self):
        return 0, 0, self.mscnt_lag

    def fingerprint(self):
        return {"wavetable": "default"}

    def period(self):
        return PERIOD

    def dir_sign(self):
        return 1


class Pc:
    def __init__(self, plant):
        self.stop_request = False
        self.store = Store()
        self.plant = plant
        self.steppers = {LEAD: St(), MEMB: St()}
        self.results_dir = tempfile.mkdtemp(prefix="pc-split-")

    def idle(self):
        pass

    def group_offset(self, leader, member, rel):
        return self.plant.off % (2.0 * math.pi)


class ForceMove:
    def __init__(self, plant):
        self.plant = plant
        self.moves = []

    def manual_move(self, stepper, dist, speed, accel=0.0):
        self.moves.append(dist)
        stepper.offset += dist
        self.plant.off += 2.0 * math.pi * dist / PERIOD


class Printer:
    def __init__(self, fm):
        self.fm = fm

    def lookup_object(self, name, default=None):
        return self.fm if name == "force_move" else default


def make_cal(plant):
    cal = calibrate.Calibration.__new__(calibrate.Calibration)
    cal.pc = Pc(plant)
    cal.hs, cal.axes3d, cal.model = list(HS), False, "table"
    cal.fm = ForceMove(plant)
    cal.printer = Printer(cal.fm)
    def cruise(m, v, sgn, delta, tag=None):
        # every stroke moves the toolhead, and with it both motors'
        # commanded positions (ping-pong around the centre)
        for st in cal.pc.steppers.values():
            st.stepper.cmd = 100.0 + sgn * delta / 2.0
    cal.cruise = cruise
    cal.log_run = lambda *a, **k: None
    cal.info = lambda msg: None
    cal.progress = lambda *a, **k: None
    cal.progress_step = lambda *a, **k: None
    cal._warn = lambda note: note
    cal.plan = lambda m, v, cruise_s=None: (30.0, None)

    class Gcmd:
        @staticmethod
        def error(msg):
            return RuntimeError(msg)
    cal.gcmd = Gcmd()

    def lockin(m, cap, v, hs, axes=False):
        z = plant.z(cal.pc.store.const)
        return {h: z[h] for h in hs}, NOISE, None
    cal.lockin = lockin
    return cal


def motor():
    m = measure.Motor(LEAD, St(), np.array([0.0, 1.0, 0.0]), "adxl345",
                      None, [LEAD, MEMB], {MEMB: ("own", 1, 0.0)})
    m.fs = 3200.0
    return m


def unlike_plant(off=2.037, sense=1, noise=0.0):
    e0 = {h: cmath.rect(0.012 / h ** 0.5, 0.4 * h) for h in HS}
    # the member: other size and phase per harmonic (#35: the pair's sum
    # changes with the angle in no fixed ratio)
    e1 = {h: e0[h] * cmath.rect(0.5 + 0.3 * h, 1.1 - 0.5 * h) for h in HS}
    H0 = {h: cmath.rect(60.0, 0.2 * h) for h in HS}
    H1 = {h: cmath.rect(45.0, 0.2 * h + 0.3) for h in HS}
    return Plant(e0, e1, H0, H1, off, sense, noise)


def residual(plant, const, off):
    keep = plant.off
    plant.off = off
    noise, plant.noise = plant.noise, 0.0
    z0 = plant.z({})
    z1 = plant.z(const)
    plant.off, plant.noise = keep, noise
    return {h: abs(z1[h]) / abs(z0[h]) for h in HS}


def split_const(res):
    out = {LEAD: {}, MEMB: {}}
    for h, r in res.items():
        if r["ok"]:
            out[LEAD][h], out[MEMB][h] = r["c"]
    return out


@unittest.skipIf(np is None, "numpy needed")
class SplitModel(unittest.TestCase):
    def test_shift_steps(self):
        # 64 microsteps: 256 per period, a third of it for H1/H2/H4
        n, q = split.shift_steps([1, 2, 4], 256)
        self.assertEqual(n, 85)
        self.assertGreater(q, 0.85)
        # H3 too: not a third (H3 would turn a whole period)
        n3, q3 = split.shift_steps([1, 2, 3, 4], 256)
        self.assertNotEqual(n3, 85)
        self.assertGreater(q3, 0.3)
        self.assertLessEqual(n3, 256 / 3.0)

    def test_fit_recovers_both_motors(self):
        rng = random.Random(3)
        a0, a1 = 0.4 + 0.2j, -0.3 + 0.5j
        G0, G1 = 50 + 10j, 30 - 20j

        def runs_for(sense):
            runs = []
            for D in (2.0, 2.0 + 2 * math.pi / 3):
                for k in range(3):
                    c0 = 0.01 * cmath.exp(2j * math.pi * k / 3) if k else 0j
                    c1 = c0.conjugate()
                    e = cmath.exp(sense * 1j * 2 * D)
                    z = a0 + G0 * c0 + (a1 + G1 * c1) * e
                    z += complex(rng.gauss(0, 1e-4), rng.gauss(0, 1e-4))
                    runs.append((D, c0, c1, z))
            return runs
        f = split.fit(runs_for(1), 2)
        self.assertFalse(f["mismatch"])
        self.assertLess(f["cond"], split.COND_MAX)
        self.assertAlmostEqual(abs(f["a"][0] - a0), 0, delta=1e-3)
        self.assertAlmostEqual(abs(f["a"][1] - a1), 0, delta=1e-3)
        c0, c1 = split.corrections(f)
        self.assertAlmostEqual(abs(c0 + a0 / G0), 0, delta=1e-4)
        self.assertAlmostEqual(abs(c1 + a1 / G1), 0, delta=1e-4)
        # a machine where the other sense holds: flagged
        self.assertTrue(split.fit(runs_for(-1), 2)["mismatch"])

    def test_one_angle_does_not_tell_the_motors_apart(self):
        runs = [(2.0, 0.01 * cmath.exp(2j * math.pi * k / 3) if k else 0j,
                 (0.01 * cmath.exp(2j * math.pi * k / 3)).conjugate()
                 if k else 0j, 0.1 + 0.01j * k) for k in range(4)]
        self.assertGreater(split.fit(runs, 2)["cond"], split.COND_MAX)


@unittest.skipIf(np is None, "numpy needed")
class SplitPlant(unittest.TestCase):
    def test_shared_table_fails_when_the_angle_moves(self):
        # the group calibration (one table on both) on unlike motors: good
        # at the calibration's angle, not after it changed (#35)
        plant = unlike_plant()
        m = motor()
        cal = make_cal(plant)
        res = cal.point(m, V, 1, 10.0)
        c = {h: (r["c"] if r["ok"] else 0j) for h, r in res.items()}
        const = {LEAD: c, MEMB: c}
        at_cal = residual(plant, const, plant.off)
        moved = residual(plant, const, plant.off + 0.589)
        for h in HS:
            self.assertLess(at_cal[h], 0.05, "H%d" % h)
        self.assertGreater(max(moved.values()), 0.5)

    def check_split(self, sense, noise=0.0):
        plant = unlike_plant(sense=sense, noise=noise)
        off0 = plant.off
        m = motor()
        cal = make_cal(plant)
        sh = split_calibrate.Shifter(cal, m)
        both = split_calibrate.Point(cal, m, sh, V, 10.0).measure()
        # the member is back where it started
        self.assertAlmostEqual(plant.off, off0, places=9)
        self.assertAlmostEqual(sum(cal.fm.moves), 0.0, places=12)
        self.assertEqual(sh.state, 0)
        self.assertEqual(sh.out(), 0)
        for sgn in (1, -1):
            res = both[sgn]
            for h in HS:
                self.assertTrue(res[h]["ok"], (sgn, h, res[h]["why"]))
                self.assertFalse(res[h]["fit"]["mismatch"])
            const = split_const(res)
            # each motor carries its own error
            for h in HS:
                self.assertAlmostEqual(
                    abs(const[LEAD][h] + plant.e0[h]), 0,
                    delta=0.05 * abs(plant.e0[h]) + 3 * noise / 45.0)
                self.assertAlmostEqual(
                    abs(const[MEMB][h] + plant.e1[h]), 0,
                    delta=0.05 * abs(plant.e1[h]) + 3 * noise / 45.0)
            # and it holds at other angles
            for d in (0.0, 0.589, 1.7, -2.5):
                res_ = residual(plant, const, off0 + d)
                for h in HS:
                    self.assertLess(res_[h], 0.1 if noise else 0.02,
                                    "H%d sense %d moved %g" % (h, sense, d))

    def test_split_holds_at_any_angle(self):
        self.check_split(1)

    def test_other_sense_is_refused(self):
        # the member's angle showing the other way round is not what the
        # plugin's frames give: the model does not fit, nothing is stored
        plant = unlike_plant(sense=-1)
        m = motor()
        cal = make_cal(plant)
        sh = split_calibrate.Shifter(cal, m)
        both = split_calibrate.Point(cal, m, sh, V, 10.0).measure()
        for sgn in (1, -1):
            for h in HS:
                r = both[sgn][h]
                self.assertFalse(r["ok"], (sgn, h))
                self.assertIn("other sense", r["why"])

    def test_shift_that_does_not_turn_the_angle_stops(self):
        # the steps went out but the driver angle did not follow
        plant = unlike_plant()
        m = motor()
        cal = make_cal(plant)
        fm = cal.fm

        def stuck(stepper, dist, speed, accel=0.0):
            # the steps went out, the driver's counter did not follow
            stepper.offset += dist
            cal.pc.steppers[MEMB].mscnt_lag = 1024.0 * dist / PERIOD
        fm.manual_move = stuck
        with self.assertRaises(Exception) as cm:
            split_calibrate.calibrate_group(cal, m, [(V, 10.0)])
        self.assertIn("microstep counter", str(cm.exception))

    def test_split_with_noise(self):
        self.check_split(1, noise=2e-3)

    def test_stop_before_next_angle(self):
        plant = unlike_plant()
        cal = make_cal(plant)
        cal.p_mode, cal.p_done, cal.p_total = "calibration", 0, 2
        sh = SimpleNamespace(go=lambda state: self.fail("shifted after STOP"))
        point = split_calibrate.Point(cal, motor(), sh, V, 10.)
        cal.pc.stop_request = True
        with self.assertRaisesRegex(RuntimeError, "stopped on request"):
            point.block(1, {1: [({}, {}, "probe")]})

    def test_member_moved_back_on_error(self):
        plant = unlike_plant()
        off0 = plant.off
        m = motor()
        cal = make_cal(plant)
        calls = {"n": 0}

        def lockin(m_, cap, v, hs, axes=False):
            calls["n"] += 1
            if calls["n"] == 10:        # in the block at the second angle
                raise RuntimeError("accelerometer gone")
            z = plant.z(cal.pc.store.const)
            return {h: z[h] for h in hs}, NOISE, None
        cal.lockin = lockin
        msgs = []
        cal.info = msgs.append
        with self.assertRaises(RuntimeError):
            split_calibrate.calibrate_group(cal, m, [(V, 10.0)])
        self.assertAlmostEqual(plant.off, off0, places=9)
        self.assertEqual(cal.pc.steppers[MEMB].stepper.solo(), 0)
        self.assertFalse([x for x in msgs if "moved back" in x])

    def test_move_back_failure_is_reported(self):
        plant = unlike_plant()
        m = motor()
        cal = make_cal(plant)
        msgs = []
        cal.info = msgs.append
        calls = {"n": 0}

        def lockin(m_, cap, v, hs, axes=False):
            calls["n"] += 1
            if calls["n"] == 10:
                cal.fm.manual_move = boom
                raise RuntimeError("shutdown")
            z = plant.z(cal.pc.store.const)
            return {h: z[h] for h in hs}, NOISE, None

        def boom(*a, **k):
            raise RuntimeError("printer is shut down")
        cal.lockin = lockin
        with self.assertRaises(RuntimeError) as cm:
            split_calibrate.calibrate_group(cal, m, [(V, 10.0)])
        # the original error is the one raised, and the console says
        # where the member is
        self.assertIn("shutdown", str(cm.exception))
        # (the move back was started and not confirmed: last confirmed
        # out by the shift, not "back")
        self.assertTrue([x for x in msgs if "was NOT moved back" in x
                         and "Last confirmed: 85 microsteps (0.259 mm) out"
                         in x], msgs)
        # the next start says so too (and only once)
        note = split_calibrate.interrupted_note(cal.pc)
        self.assertIn(MEMB, note)
        self.assertIn("0.259 mm", note)
        self.assertIsNone(split_calibrate.interrupted_note(cal.pc))

    def test_calibrate_group_tables(self):
        plant = unlike_plant()
        m = motor()
        cal = make_cal(plant)
        tables, report, notes, info = split_calibrate.calibrate_group(
            cal, m, [(30.0, 10.0), (40.0, 10.0), (60.0, 10.0)])
        self.assertEqual(set(tables), {LEAD, MEMB})
        self.assertEqual(info["shift_steps"], 85)
        self.assertEqual(info["mismatch"], 0)
        self.assertEqual(info["points"], {LEAD: 18, MEMB: 18})
        for h in HS:
            for d in (0, 1):
                lead = tables[LEAD][(h, d)]
                memb = tables[MEMB][(h, d)]
                self.assertTrue(lead and memb, (h, d))
                # different motors, different tables
                self.assertNotAlmostEqual(lead[0][1], memb[0][1], places=4)
        rows = [r for r in report if r["ok"]]
        self.assertEqual(len(rows), 3 * 2 * len(HS))
        self.assertIn(MEMB, rows[0]["split"]["members"])

    def test_weak_harmonic_is_retried(self):
        # H1 barely moves the carriage at the normal probe: re-measured with
        # the larger probe on a longer cruise, then corrected
        # H1 at 40 mm/s: 0.5 um (RETRY_MIN_UM) is |z| ~ 52 here, so a big
        # response and noise that hides the normal probe (|G| 0.01 below
        # four times the noise) but not the 25 mrad one
        plant = unlike_plant()
        plant.H0[1] = cmath.rect(1000.0, 0.2)
        plant.H1[1] = cmath.rect(900.0, 0.5)
        plant.e0[1] = cmath.rect(0.05, 0.4)
        plant.e1[1] = cmath.rect(0.03, -0.7)
        m = motor()
        cal = make_cal(plant)
        lock = cal.lockin

        def lockin(m_, cap, v, hs, axes=False):
            z, _, idx = lock(m_, cap, v, hs, axes)
            return z, 3.0, idx
        cal.lockin = lockin
        msgs = []
        cal.info = msgs.append
        sh = split_calibrate.Shifter(cal, m)
        both = split_calibrate.Point(cal, m, sh, V, 10.0).measure()
        self.assertTrue([x for x in msgs if "re-measuring" in x], msgs)
        for sgn in (1, -1):
            r = both[sgn][1]
            self.assertTrue(r["ok"], r["why"])
            self.assertIs(r.get("weak_retry"), True)
        self.assertEqual(sh.out(), 0)

    def test_disturbed_point_is_retried(self):
        # #35: a point whose probes were disturbed (here H2 during the
        # first identification only) is measured once more, like the
        # group calibration does, instead of fading its table out early
        plant = unlike_plant()
        plant.H0[2] = cmath.rect(30000.0, 0.4)
        plant.H1[2] = cmath.rect(25000.0, 0.7)
        plant.e0[2] = cmath.rect(0.02, 0.8)
        plant.e1[2] = cmath.rect(0.015, -0.3)
        m = motor()
        cal = make_cal(plant)
        lock = cal.lockin
        rng = random.Random(7)
        calls = [0]

        def lockin(m_, cap, v, hs, axes=False):
            z, nz, idx = lock(m_, cap, v, hs, axes)
            calls[0] += 1
            if calls[0] <= 12 and 2 in z:
                # base + 3 probes at angle 0, base + 1 at angle 1, both
                # directions: the first identification
                z[2] += cmath.rect(800.0, rng.uniform(0, 2 * math.pi))
            return z, nz, idx
        cal.lockin = lockin
        msgs = []
        cal.info = msgs.append
        sh = split_calibrate.Shifter(cal, m)
        both = split_calibrate.Point(cal, m, sh, V, 10.0).measure()
        self.assertTrue([x for x in msgs if "re-measuring H2" in x], msgs)
        for sgn in (1, -1):
            r = both[sgn][2]
            self.assertTrue(r["ok"], r["why"])
            self.assertIs(r.get("retried"), True)
        self.assertEqual(sh.out(), 0)

    def test_retry_that_fails_again_says_twice(self):
        plant = unlike_plant(sense=-1)
        plant.H0[2] = cmath.rect(30000.0, 0.4)
        plant.H1[2] = cmath.rect(25000.0, 0.7)
        plant.e0[2] = cmath.rect(0.02, 0.8)
        plant.e1[2] = cmath.rect(0.015, -0.3)
        m = motor()
        cal = make_cal(plant)
        sh = split_calibrate.Shifter(cal, m)
        both = split_calibrate.Point(cal, m, sh, V, 10.0).measure()
        for sgn in (1, -1):
            r = both[sgn][2]
            self.assertFalse(r["ok"])
            self.assertTrue(r["why"].endswith(" twice"), r["why"])
            self.assertTrue(models._failed(r["why"]), r["why"])

    def test_refined_marks_only_moved_harmonics(self):
        plant = unlike_plant()
        m = motor()
        cal = make_cal(plant)
        sh = split_calibrate.Shifter(cal, m)
        both = split_calibrate.Point(cal, m, sh, V, 10.0).measure()
        # an exact linear plant: the first fit is already right, nothing
        # to refine
        for sgn in (1, -1):
            for h in HS:
                self.assertFalse(both[sgn][h]["refined"])

    def test_solo_moves_ignore_the_toolhead(self):
        # S1: the member's MCU position follows the cruises; only the solo
        # steps count, so every solo move is the shift and back, whatever
        # the stroke
        plant = unlike_plant()
        m = motor()
        cal = make_cal(plant)
        split_calibrate.calibrate_group(cal, m, [(V, 60.0), (60.0, 80.0)])
        mm = 85 * STEP
        for d in cal.fm.moves:
            self.assertAlmostEqual(abs(d), mm, places=9)
        self.assertAlmostEqual(sum(cal.fm.moves), 0.0, places=9)
        self.assertEqual(cal.pc.steppers[MEMB].stepper.solo(), 0)

    def test_oversized_solo_move_is_refused(self):
        plant = unlike_plant()
        m = motor()
        cal = make_cal(plant)
        sh = split_calibrate.Shifter(cal, m)
        cal.pc.steppers[MEMB].stepper.offset += 500 * STEP
        with self.assertRaises(RuntimeError) as cm:
            sh.go(0)
        # (500 solo microsteps the drivers never confirmed: stopped
        # before the size limit is even asked)
        self.assertIn("the host counts 500 solo microsteps, the drivers "
                      "confirmed 0", str(cm.exception))
        self.assertEqual(cal.fm.moves, [])
        # the size limit itself
        sh.lost, sh.verified = None, sh.out()   # had they confirmed them
        with self.assertRaises(RuntimeError) as cm:
            sh.go(0)
        self.assertIn("refusing a solo move of", str(cm.exception))
        self.assertEqual(cal.fm.moves, [])

    def test_no_refine_with_one_motor_left_out(self):
        # S3: the member too weak to probe at H2 - the leader alone must not
        # take a step that absorbs part of the member's error
        plant = unlike_plant()
        plant.H1[2] = plant.H1[2] * 1e-4
        m = motor()
        cal = make_cal(plant)
        sh = split_calibrate.Point(cal, m, split_calibrate.Shifter(cal, m),
                                   V, 10.0)
        both = sh.measure()
        for sgn in (1, -1):
            r = both[sgn][2]
            self.assertEqual(r["use"][1], False)
            self.assertFalse(r["refined"])

    def test_marker(self):
        plant = unlike_plant()
        m = motor()
        cal = make_cal(plant)
        sh = split_calibrate.Shifter(cal, m)
        path = split_calibrate.marker_path(cal.pc)
        sh.go(1)
        self.assertTrue(os.path.exists(path))
        sh.go(0)
        self.assertFalse(os.path.exists(path))
        self.assertIsNone(split_calibrate.interrupted_note(cal.pc))

    def test_check_refuses(self):
        cal = make_cal(unlike_plant())
        m = motor()
        self.assertIsNone(split_calibrate.check(
            cal, m, {MEMB: ("own", 1)}))
        # a member that turns the other way round: supported
        # (test_split_opposite.py); an unknown sense is not
        self.assertIsNone(split_calibrate.check(
            cal, m, {MEMB: ("leader", -1)}))
        self.assertIn("does not know how", split_calibrate.check(cal, m, {}))
        m3 = measure.Motor(LEAD, St(), np.array([0.0, 1.0, 0.0]),
                           "adxl345", None, [LEAD, MEMB, "stepper_y2"], {})
        self.assertIn("two motors", split_calibrate.check(cal, m3, {}))
        m.isolated = False
        self.assertIn("JOINT=1", split_calibrate.check(
            cal, m, {MEMB: ("own", 1)}))


@unittest.skipIf(np is None, "numpy needed")
class KeepPrevious(unittest.TestCase):
    def test_member_without_points_keeps_the_group(self):
        cal = calibrate.Calibration.__new__(calibrate.Calibration)
        full = {(1, 0): [(40.0, 0.01, 0.0)]}
        cal.split_results = {LEAD: {"tables": {LEAD: full, MEMB: {
            (1, 0): []}}}}
        self.assertTrue(cal.nothing_usable(LEAD, full))
        cal.split_results[LEAD]["tables"][MEMB] = full
        self.assertFalse(cal.nothing_usable(LEAD, full))
        cal.split_results = {}
        self.assertFalse(cal.nothing_usable(LEAD, full))
        self.assertTrue(cal.nothing_usable(LEAD, {(1, 0): []}))


@unittest.skipIf(np is None, "numpy needed")
class OwnOffsetNote(unittest.TestCase):
    def test_note(self):
        kind, _ = groups.own_offset_verdict("stepper_y", 2.037, 2.04)
        self.assertIsNone(kind)
        kind, text = groups.own_offset_verdict("stepper_y", 2.037, 2.626)
        self.assertEqual(kind, "note")
        self.assertIn("SPLIT=1", text)


if __name__ == "__main__":
    unittest.main()
