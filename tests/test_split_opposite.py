"""SPLIT=1 for a pair whose motors turn in opposite senses (Phoenix MINI:
"stepper y0" with the dir pin inverted, "stepper y1" not, both in the Y
row of a hybrid IDEX).

The member's electrical angle runs backwards along the shared travel:
member = K - leader, and normal motion keeps the SUM K of the two angles.
The plant here does not use split.py's formula.  It adds up, sample by
sample over the leader's angle, what each motor does in its own angle -
its error and its correction as the C helper applies it, mag * sin(h *
own angle + phase) - through a response that is real in time, and locks
in on the leader's angle like the measurement.  The model has to find
each motor's own error in that, at one K, and the result must hold at
another K.

    python -m unittest discover tests
"""
import cmath
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load  # noqa: E402

try:
    import numpy as np
except ImportError:
    np = None

groups = load("groups")
if np is not None:
    import test_split as ts  # noqa: E402
    import test_idex as ti  # noqa: E402
    measure, split, split_calibrate = load("measure", "split",
                                           "split_calibrate")

HS = [1, 2, 4]
LEAD, MEMB = "stepper_y", "stepper_y1"
N = 512         # samples of one electrical period of the leader


class Plant:
    """Two motors on one belt path, turning in opposite senses.

    Per travel direction sgn (the commanded one, the same for both
    motors: it picks the pos / neg table of each): e0, e1 each motor's
    own error {h: complex}, as a position error |e| sin(h * own angle +
    arg e); H0, H1: {h: complex} what a rotation at +h w of that motor's
    position does to the accelerometer reading.  off: K, the sum of the
    two angles (rad).  sgn: the direction of the stroke being measured."""

    def __init__(self, e0, e1, H0, H1, off, noise=0.0, seed=1):
        self.by_dir = {"e0": e0, "e1": e1, "H0": H0, "H1": H1}
        self.off, self.noise, self.sgn = off, noise, 1
        self.rng = np.random.default_rng(seed)

    e0 = property(lambda self: self.by_dir["e0"][self.sgn])
    e1 = property(lambda self: self.by_dir["e1"][self.sgn])
    H0 = property(lambda self: self.by_dir["H0"][self.sgn])
    H1 = property(lambda self: self.by_dir["H1"][self.sgn])

    def z(self, const):
        th = 2.0 * np.pi * np.arange(N) / N         # the leader's angle
        own = self.off - th                         # the member's
        y = np.zeros(N)
        for h in HS:
            c0 = const.get(LEAD, {}).get(h, 0j)
            c1 = const.get(MEMB, {}).get(h, 0j)
            # position ripple of each motor in its own angle ...
            p0 = (self.e0[h] + c0) * np.exp(1j * h * th)
            p1 = (self.e1[h] + c1) * np.exp(1j * h * own)
            # ... through its response: the leader's rotates at +h w,
            # the member's at -h w, where a response that is real in
            # time is the conjugate
            y += np.imag(self.H0[h] * p0) + np.imag(np.conj(self.H1[h]) * p1)
        out = {}
        for h in HS:
            n = complex(*self.rng.normal(0.0, self.noise, 2)) \
                if self.noise else 0j
            out[h] = 2.0 * np.mean(y * np.exp(-1j * h * th)) + n
        return out


def plant(off=2.037, noise=0.0):
    e0, e1, H0, H1 = {}, {}, {}, {}
    for sgn, turn in ((1, 0.0), (-1, 1.3)):
        # the other direction: other sizes and phases, of both motors
        e0[sgn] = {h: cmath.rect((0.012 if sgn > 0 else 0.008) / h ** 0.5,
                                 0.4 * h + turn) for h in HS}
        # the member: another size and phase per harmonic
        e1[sgn] = {h: e0[sgn][h] * cmath.rect(0.5 + 0.3 * h,
                                              1.1 - 0.5 * h - turn / 2)
                   for h in HS}
        H0[sgn] = {h: cmath.rect(60.0, 0.2 * h * sgn) for h in HS}
        H1[sgn] = {h: cmath.rect(45.0, (0.2 * h + 0.3) * sgn) for h in HS}
    return Plant(e0, e1, H0, H1, off, noise)


def motor(rel=-1):
    """The pair as measure.Runner sets it up: an opposite-sense member is
    a "leader"-frame member with rel -1 and the sum as its offset."""
    frames = {MEMB: ("leader", -1, 0.0) if rel < 0 else ("own", 1, 0.0)}
    m = measure.Motor(LEAD, ts.St(), np.array([0.0, 1.0, 0.0]), "adxl345",
                      None, [LEAD, MEMB], frames)
    m.fs = 3200.0
    return m


def make_cal(pl, member_sign=-1):
    """test_split's calibration on this plant.  member_sign: the member's
    own dir sense - a solo move of +d turns its angle, and with it the
    sum K, by member_sign * 2 pi d / period."""
    cal = ts.make_cal(pl)
    cal.rels = []
    cruise = cal.cruise

    def stroke(m, v, sgn, delta, tag=None):
        pl.sgn = sgn                    # what the next lock-in reads
        return cruise(m, v, sgn, delta, tag)
    cal.cruise = stroke

    def manual_move(stepper, dist, speed, accel=0.0):
        cal.fm.moves.append(dist)
        stepper.offset += dist
        pl.off += member_sign * 2.0 * math.pi * dist / ts.PERIOD
    cal.fm.manual_move = manual_move
    real = cal.pc.group_offset

    def group_offset(leader, member, rel):
        cal.rels.append(rel)
        return real(leader, member, rel)
    cal.pc.group_offset = group_offset
    return cal


def residual(pl, const, off):
    """|corrected| / |uncorrected| per harmonic at the sum angle off."""
    keep, noise = pl.off, pl.noise
    pl.off, pl.noise = off, 0.0
    z0, z1 = pl.z({}), pl.z(const)
    pl.off, pl.noise = keep, noise
    return {h: abs(z1[h]) / abs(z0[h]) for h in HS}


@unittest.skipIf(np is None, "numpy needed")
class Model(unittest.TestCase):
    def runs(self, pl, h, rel, angles=(2.0, 2.0 + 2 * math.pi / 3)):
        out = []
        for D in angles:
            pl.off = D
            for k in range(4):
                c0 = 0.01 * cmath.exp(2j * math.pi * (k - 1) / 3) \
                    if k else 0j
                c1 = complex(split.member_probe(c0, rel))
                z = pl.z({LEAD: {h: c0}, MEMB: {h: c1}})[h]
                out.append((D, c0, c1, z))
        return out

    def test_fit_finds_each_motors_own_error(self):
        pl = plant()
        for h in HS:
            f = split.fit(self.runs(pl, h, -1), h, rel=-1)
            self.assertEqual(f["rel"], -1)
            self.assertFalse(f["mismatch"], h)
            self.assertLess(f["cond"], split.COND_MAX)
            self.assertLess(f["rms"], 1e-9)
            c0, c1 = split.corrections(f)
            # in each motor's own frame, for every harmonic alike: no
            # extra sign or conjugate that depends on h
            self.assertAlmostEqual(abs(c0 + pl.e0[h]), 0, delta=1e-9)
            self.assertAlmostEqual(abs(c1 + pl.e1[h]), 0, delta=1e-9)
            # the model predicts the reading at a third angle
            for D in (0.3, 4.4):
                pl.off = D
                want = pl.z({LEAD: {h: 0.004j}, MEMB: {h: 0.003 - 0.002j}})
                self.assertAlmostEqual(abs(split.predict(
                    f, h, D, 0.004j, 0.003 - 0.002j) - want[h]), 0,
                    delta=1e-9)

    def test_same_sense_model_does_not_fit(self):
        # the model of a pair that turns alike (member - leader constant,
        # linear in c1) on this plant, with either probe sequence
        pl = plant()
        for h in HS:
            for probes in (-1, 1):
                runs = self.runs(pl, h, probes)
                good = split.fit(runs, h, rel=-1)
                old = split.fit(runs, h)
                self.assertEqual(old["rel"], 1)
                self.assertLess(good["rms"], 1e-9)
                self.assertGreater(old["rms"], 0.05, (h, probes))

    def test_refine_step(self):
        pl = plant()
        for h in HS:
            f = split.fit(self.runs(pl, h, -1), h, rel=-1)
            c = (0.5 * -pl.e0[h], 0.3 * -pl.e1[h])   # part of the way
            r = []
            for D in (1.0, 3.0):
                pl.off = D
                r.append(pl.z({LEAD: {h: c[0]}, MEMB: {h: c[1]}})[h])
            x0, x1 = split.refine(f, h, 1.0, 3.0, r[0], r[1])
            self.assertAlmostEqual(abs(c[0] + x0 + pl.e0[h]), 0, delta=1e-9)
            self.assertAlmostEqual(abs(c[1] + x1 + pl.e1[h]), 0, delta=1e-9)
            # the member alone: the least-squares step, in its own frame
            x0, x1 = split.refine(f, h, 1.0, 3.0, r[0], r[1],
                                  (False, True))
            self.assertEqual(x0, 0j)
            self.assertNotEqual(x1, 0j)

    def test_same_sense_pair_as_before(self):
        # rel = +1 is the model as it was (test_split's plant)
        pl = ts.unlike_plant()
        for h in HS:
            runs = []
            for D in (2.0, 2.0 + 2 * math.pi / 3):
                pl.off = D
                for k in range(4):
                    c0 = 0.01 * cmath.exp(2j * math.pi * k / 3) if k else 0j
                    c1 = c0.conjugate()
                    runs.append((D, c0, c1, pl.z(
                        {LEAD: {h: c0}, MEMB: {h: c1}})[h]))
            f = split.fit(runs, h)
            c0, c1 = split.corrections(f)
            self.assertAlmostEqual(abs(c0 + pl.e0[h]), 0, delta=1e-9)
            self.assertAlmostEqual(abs(c1 + pl.e1[h]), 0, delta=1e-9)
            self.assertEqual(complex(split.member_probe(1j)), -1j)
            self.assertEqual(complex(split.member_probe(1j, -1)), 1j)


@unittest.skipIf(np is None, "numpy needed")
class Calibration(unittest.TestCase):
    def measure(self, pl, member_sign=-1, rel=-1):
        m = motor(rel)
        cal = make_cal(pl, member_sign)
        sh = split_calibrate.Shifter(cal, m)
        both = split_calibrate.Point(cal, m, sh, ts.V, 10.0).measure()
        return cal, sh, both

    def check(self, member_sign, noise=0.0):
        pl = plant(noise=noise)
        off0 = pl.off
        cal, sh, both = self.measure(pl, member_sign)
        self.assertEqual(sh.rel, -1)
        # the pair's angle was read as the sum, every time
        self.assertEqual(set(cal.rels), {-1})
        # the member is back where it started
        self.assertAlmostEqual(pl.off, off0, places=9)
        self.assertAlmostEqual(sum(cal.fm.moves), 0.0, places=12)
        self.assertEqual((sh.state, sh.out()), (0, 0))
        # the size of the solo move: as for a same-sense pair
        self.assertEqual(sh.steps, split.shift_steps(HS, sh.spp)[0])
        self.assertLessEqual(max(abs(d) for d in cal.fm.moves),
                             split.SHIFT_MAX * ts.PERIOD + 1e-9)
        for sgn in (1, -1):
            res = both[sgn]
            pl.sgn = sgn        # this direction's errors and responses
            for h in HS:
                self.assertTrue(res[h]["ok"], (sgn, h, res[h]["why"]))
                self.assertFalse(res[h]["fit"]["mismatch"])
                self.assertEqual(res[h]["fit"]["rel"], -1)
                # measured at two sums a shift apart
                o = res[h]["offsets"]
                self.assertAlmostEqual(
                    groups.offset_change(o[0], o[1]),
                    2.0 * math.pi * sh.steps / sh.spp, places=6)
            const = ts.split_const(res)
            tol = 3 * noise / 45.0
            for h in HS:
                # each motor carries its own error, in its own frame
                self.assertAlmostEqual(abs(const[LEAD][h] + pl.e0[h]), 0,
                                       delta=0.05 * abs(pl.e0[h]) + tol)
                self.assertAlmostEqual(abs(const[MEMB][h] + pl.e1[h]), 0,
                                       delta=0.05 * abs(pl.e1[h]) + tol)
            # and it holds when the second motor is moved alone: other
            # sums than the two of the calibration
            for d in (0.0, 0.589, 1.7, -2.5):
                r = residual(pl, const, off0 + d)
                for h in HS:
                    self.assertLess(r[h], 0.1 if noise else 0.02,
                                    "H%d moved %g" % (h, d))
            # the other direction's corrections do not do here: a pos /
            # neg swap would show
            pl.sgn = -sgn
            self.assertGreater(max(residual(pl, const, off0).values()), 0.3)
        return cal, both

    def test_holds_at_any_angle(self):
        # either motor can be the one that runs against the travel: a
        # solo move turns the sum one way or the other
        self.check(-1)
        self.check(1)

    def test_with_noise(self):
        self.check(-1, noise=2e-3)

    def test_fixed_sign_model_fails_on_this_pair(self):
        # as before this change, had the pair not been refused: the
        # member taken for one that turns like the leader.  Nothing may
        # come out of it that passes for a calibration
        pl = plant()
        off0 = pl.off
        cal, sh, both = self.measure(pl, rel=1)
        self.assertEqual(sh.rel, 1)
        for sgn in (1, -1):
            res = both[sgn]
            pl.sgn = sgn
            const = ts.split_const(res)
            worst = {h: max(residual(pl, const, off0 + d)[h]
                            for d in (0.589, 1.7, -2.5)) for h in HS}
            for h in HS:
                self.assertTrue(not res[h]["ok"] or worst[h] > 0.3,
                                (sgn, h, res[h]["why"], worst[h]))
            self.assertFalse(all(res[h]["ok"] for h in HS))
        # a shared table (the group calibration) on the same pair: fine
        # at its own angle only - what SPLIT=1 is for
        m = motor()
        cal = make_cal(pl)
        cal.set_group = lambda m_, cs: [
            cal.pc.store.set_constant(n, {
                h: groups.member_const(c, h, "leader", -1, pl.off)
                for h, c in cs.items()} if n == MEMB else cs)
            for n in m_.members]
        res = cal.point(m, ts.V, 1, 10.0)
        pl.sgn = 1
        c = {h: (r["c"] if r["ok"] else 0j) for h, r in res.items()}
        shared = lambda off: {LEAD: c, MEMB: {
            h: groups.member_const(x, h, "leader", -1, off0)
            for h, x in c.items()}}
        self.assertLess(max(residual(pl, shared(off0), off0).values()), 0.05)
        self.assertGreater(max(residual(pl, shared(off0),
                                        off0 + 0.589).values()), 0.3)

    def test_tables_per_motor(self):
        pl = plant()
        m = motor()
        cal = make_cal(pl)
        lines = []
        cal.info = lines.append
        tabs, report, notes, info = split_calibrate.calibrate_group(
            cal, m, [(ts.V, 30.0)])
        self.assertEqual(info["rel"], -1)
        self.assertEqual(info["mismatch"], 0)
        self.assertIn("the motors turn in opposite senses", lines[0])
        # the "pos" table (d = 1) is the + direction's, of both motors:
        # the member turns backwards there and still takes that one
        for d, sgn in ((1, 1), (0, -1)):
            const = {mb: {h: cmath.rect(*next(
                p for p in tabs[mb][(h, d)] if p[0] == ts.V)[1:])
                for h in HS} for mb in m.members}
            pl.sgn = sgn
            for k in (0.0, 0.9, -2.0):
                r = residual(pl, const, pl.off + k)
                self.assertLess(max(r.values()), 0.02, (d, k))
            for h in HS:
                self.assertAlmostEqual(abs(const[MEMB][h] + pl.e1[h]), 0,
                                       delta=0.05 * abs(pl.e1[h]))
            pl.sgn = -sgn       # swapped: not this direction's
            self.assertGreater(max(residual(pl, const, pl.off).values()),
                               0.3)

    def shifter(self, rel=-1, lead_step=None, memb_step=None):
        pl = plant()
        m = motor(rel)
        cal = make_cal(pl)
        cal.gcmd.error = RuntimeError
        if memb_step:
            cal.pc.steppers[MEMB].stepper = Fine(memb_step)
        if lead_step:
            cal.pc.steppers[LEAD].stepper = Fine(lead_step)
        cal.lines = []
        cal.info = cal.lines.append
        return pl, m, cal, split_calibrate.Shifter(cal, m)

    def test_counters_of_both_drivers_after_the_solo_move(self):
        # the member's own counter follows its steps; then the pair's
        # angle as the two drivers count it - their sum for this pair -
        # by how it changed over the move
        for rel, word in ((-1, "sum"), (1, "difference")):
            pl, m, cal, sh = self.shifter(rel)
            tol = 1024.0 * split_calibrate.SHIFT_TOL_STEPS / sh.spp
            real = cal.fm.manual_move

            def moved(stepper, dist, speed, accel=0.0, real=real, cal=cal,
                      tol=tol, rel=rel):
                real(stepper, dist, speed, accel)
                # the leader's counter moved too (it must not): within
                # the member's own tolerance each, the pair not
                cal.pc.steppers[MEMB].mscnt_lag = 0.9 * tol
                cal.pc.steppers[LEAD].mscnt_lag += 3.5 * tol * (
                    1 if rel < 0 else -1)
            cal.fm.manual_move = moved
            with self.assertRaises(RuntimeError) as e:
                sh.go(1)
            # each motor against its own steps: the leader is named
            self.assertTrue(str(e.exception).startswith(
                "stepper_y: the driver's microstep counter is"), word)
            self.assertIsNotNone(sh.lost)
        # a clean move: confirmed, there and back
        pl, m, cal, sh = self.shifter()
        sh.go(1)
        self.assertEqual((sh.verified, sh.lost), (sh.steps, None))
        sh.home()
        self.assertEqual((sh.verified, sh.out()), (0, 0))
        self.assertFalse(os.path.exists(split_calibrate.marker_path(cal.pc)))

    def test_mixed_microsteps_and_a_constant_reference_error(self):
        # leader 16 microsteps, member 256; the leader's angle reference
        # is 8 counts off for good (a coarse phase, its fine offset not
        # read).  Not a reason to stop: nothing changed over the move
        for rel in (1, -1):
            pl, m, cal, sh = self.shifter(rel, ts.PERIOD / 64.0,
                                          ts.PERIOD / 1024.0)
            self.assertEqual(round(sh.spp), 1024)
            tol = 1024.0 * split_calibrate.SHIFT_TOL_STEPS / sh.spp
            self.assertEqual(tol, 2.0)          # the member's alone: 4
            cal.pc.steppers[LEAD].mscnt_lag = 8.0
            sh.go(1)
            sh.go(0)
            self.assertIsNone(sh.lost)
            self.assertEqual(sh.verified, 0)
            # ... and what the leader's coarser steps allow: 2 of its
            # microsteps (32 counts) on top of the member's 2
            real = cal.fm.manual_move

            def moved(stepper, dist, speed, accel=0.0, by=30.0):
                real(stepper, dist, speed, accel)
                cal.pc.steppers[LEAD].mscnt_lag += moved.by
            moved.by = 20.0
            cal.fm.manual_move = moved
            sh.go(1)
            self.assertIsNone(sh.lost)
            moved.by = 40.0
            with self.assertRaises(RuntimeError):
                sh.go(0)
            self.assertIsNotNone(sh.lost)

    def test_driver_that_ignores_the_outbound_move(self):
        # the host stepped the member out, its driver did not follow
        # (the counter shows the whole shift), and would follow the way
        # back: moving "back" by the host's count would leave it out by
        # the shift, with "0.000 mm" on the console
        pl, m, cal, sh = self.shifter()
        cal._warn = lambda note: note
        cal.plan = lambda m_, v, cruise_s=None: (30.0, None)
        off0 = pl.off
        real = cal.fm.manual_move
        asked = []

        def ignore_out(stepper, dist, speed, accel=0.0):
            asked.append(dist)
            if len(asked) == 1:
                stepper.offset += dist          # steps sent, nothing turned
                cal.pc.steppers[MEMB].mscnt_lag = -1024.0 * dist / ts.PERIOD
            else:
                real(stepper, dist, speed, accel)
        cal.fm.manual_move = ignore_out
        with self.assertRaises(RuntimeError) as e:
            split_calibrate.calibrate_group(cal, m, [(ts.V, 30.0)])
        text = str(e.exception)
        self.assertIn("stepper_y1: the driver's microstep counter is",
                      text)
        self.assertIn("Last confirmed: stepper_y1 at its start", text)
        self.assertIn("It is NOT moved back", text)
        # one move asked, none after it: not "back" by the host's count
        self.assertEqual(len(asked), 1)
        self.assertEqual(pl.off, off0)
        # the console does not claim it is back, the marker stays for
        # the next start, and an IDEX keeps its carriages where they are
        told = "\n".join(cal.lines)
        self.assertIn("stepper_y1 was NOT moved back", told)
        self.assertNotIn("0.000 mm", told)
        path = split_calibrate.marker_path(cal.pc)
        self.assertTrue(os.path.exists(path))
        self.assertIn("the motors are not confirmed back at their places",
                      cal.hold_carriages)
        note = split_calibrate.interrupted_note(cal.pc)
        self.assertIn("stepper_y1 was moved alone by up to", note)
        self.assertFalse(os.path.exists(path))

    def test_return_move_not_confirmed(self):
        pl, m, cal, sh = self.shifter()
        sh.go(1)
        real = cal.fm.manual_move

        def ignore(stepper, dist, speed, accel=0.0):
            stepper.offset += dist
            cal.pc.steppers[MEMB].mscnt_lag = -1024.0 * dist / ts.PERIOD
        cal.fm.manual_move = ignore
        with self.assertRaises(RuntimeError) as e:
            sh.home()
        self.assertIn("Last confirmed: stepper_y1 %d microsteps" % sh.steps,
                      str(e.exception))
        cal.fm.manual_move = real
        with self.assertRaises(RuntimeError) as e:
            sh.go(0)                    # nothing more, whoever asks
        self.assertIn("no further solo move", str(e.exception))
        self.assertTrue(os.path.exists(split_calibrate.marker_path(cal.pc)))

    def test_angle_reference_lost(self):
        # a motor without its electrical angle has nothing to predict
        # the counter from (stepper.mscnt_error would divide None): no
        # exception of that kind, the move counts as not confirmed
        for who in (LEAD, MEMB):
            pl, m, cal, sh = self.shifter()
            st = cal.pc.steppers[who]
            st.reference = lambda: None
            st.mscnt_error = lambda: 1 / 0
            # before any move: refused, nothing moved, nothing lost
            with self.assertRaises(RuntimeError) as e:
                sh.go(1)
            self.assertIn("cannot be read - no solo move", str(e.exception))
            self.assertEqual((cal.fm.moves, sh.lost), ([], None))
            # lost while the member is out
            st.reference = lambda: 1
            st.mscnt_error = lambda: (0, 0, 0.0)
            sh.go(1)
            sh.go(0)
            real = cal.fm.manual_move

            def moved(stepper, dist, speed, accel=0.0, st=st, real=real):
                real(stepper, dist, speed, accel)
                st.reference = lambda: None
                st.mscnt_error = lambda: (0, None, None / 1)
            cal.fm.manual_move = moved
            try:
                sh.go(1)
                self.fail("not stopped")
            except RuntimeError as e:
                self.assertIn("the electrical angle of %s cannot be read"
                              % who, str(e))
                self.assertIn("Last confirmed: stepper_y1 at its start",
                              str(e))
            self.assertIsNotNone(sh.lost)
            self.assertTrue(cal.hold_carriages)

    def test_no_restart_marker_no_move(self):
        # a full disk: nothing would say after a restart that the gantry is
        # out of square
        pl, m, cal, sh = self.shifter()
        off0, path = pl.off, split_calibrate.marker_path
        split_calibrate.marker_path = lambda pc: "/nonexistent/dir/marker"
        try:
            with self.assertLogs(level="ERROR"), \
                    self.assertRaises(Exception) as e:
                sh.go(1)
            self.assertIn("cannot write", str(e.exception))
            self.assertEqual(pl.off, off0)
            self.assertIsNone(sh.lost)
            self.assertFalse(cal.hold_carriages)
        finally:
            split_calibrate.marker_path = path
        sh.go(1)                        # writable again
        split_calibrate.marker_path = lambda pc: "/nonexistent/dir/marker"
        try:
            with self.assertLogs(level="ERROR"):
                sh.go(0)                # the way back always goes
        finally:
            split_calibrate.marker_path = path
        self.assertEqual(sh.verified, 0)

    def test_move_that_ends_in_an_exception(self):
        # the host counted the steps, the driver ignored them, and the
        # move (or the wait after it) raised before any counter was
        # read: marked unconfirmed beforehand, so the cleanup does not
        # command the same distance "back"
        for where in ("move", "idle"):
            pl, m, cal, sh = self.shifter()
            off0 = pl.off
            asked = []

            def manual_move(stepper, dist, speed, accel=0.0, cal=cal,
                            asked=asked, where=where):
                asked.append(dist)
                stepper.offset += dist              # counted, not turned
                if where == "move":
                    raise RuntimeError("move failed")
                cal.pc.idle = lambda: 1 / 0
            cal.fm.manual_move = manual_move
            with self.assertRaises(Exception) as e:
                sh.go(1)
            self.assertNotIn("microstep counter", str(e.exception))
            self.assertIn("started and not confirmed", sh.lost)
            self.assertTrue(cal.hold_carriages)
            cal.pc.idle = lambda: None
            # the marker says "up to", for the next start
            import json as json_
            with open(split_calibrate.marker_path(cal.pc)) as f:
                self.assertIn("not confirmed", json_.load(f)["unconfirmed"])
            with self.assertRaises(RuntimeError) as e:
                sh.home()
            self.assertIn("no further solo move", str(e.exception))
            self.assertEqual(len(asked), 1)
            self.assertEqual(pl.off, off0)
            self.assertIn("by up to", split_calibrate.interrupted_note(
                cal.pc))

    def test_out_and_no_way_back_holds_the_carriages(self):
        # the member is out by a confirmed shift; before the move back a
        # motor's angle reference is gone: no move, and an IDEX must not
        # move its carriages with the gantry out of square
        for who in (LEAD, MEMB):
            pl, m, cal, sh = self.shifter()
            sh.go(1)
            self.assertTrue(cal.hold_carriages)     # out: held already
            self.assertIsNone(sh.lost)
            cal.pc.steppers[who].reference = lambda: None
            moves = len(cal.fm.moves)
            with self.assertRaises(RuntimeError) as e:
                sh.home()
            self.assertIn("Last confirmed: stepper_y1 %d microsteps"
                          % sh.steps, str(e.exception))
            self.assertIn("NOT moved back", str(e.exception))
            self.assertEqual(len(cal.fm.moves), moves)
            self.assertTrue(sh.lost and cal.hold_carriages)
            self.assertTrue(os.path.exists(
                split_calibrate.marker_path(cal.pc)))
        # the same when its driver is switched off meanwhile
        pl, m, cal, sh = self.shifter()
        sh.go(1)
        sh._enabled = lambda: False
        with self.assertRaises(RuntimeError):
            sh.home()
        self.assertTrue(sh.lost and cal.hold_carriages)
        # back and confirmed: released
        pl, m, cal, sh = self.shifter()
        sh.go(1)
        sh.home()
        self.assertIsNone(cal.hold_carriages)

    def test_reference_dropped_by_the_read_itself(self):
        # mscnt_error() finds the driver elsewhere, drops the reference
        # and still returns a number
        for who in (LEAD, MEMB):
            pl, m, cal, sh = self.shifter()
            st = cal.pc.steppers[who]
            state = {"ok": True}
            st.reference = lambda state=state: 1 if state["ok"] else None

            def read(state=state):
                state["ok"] = False
                return 0, 0, 0.0
            st.mscnt_error = read
            with self.assertRaises(RuntimeError) as e:
                sh.go(1)
            self.assertIn("the electrical angle of %s cannot be read - no "
                          "solo move" % who, str(e.exception))
            self.assertEqual(cal.fm.moves, [])
            # after the move: not confirmed
            state["ok"] = True
            st.mscnt_error = lambda: (0, 0, 0.0)
            real = cal.fm.manual_move

            def moved(stepper, dist, speed, accel=0.0, st=st, real=real,
                      read=read):
                real(stepper, dist, speed, accel)
                st.mscnt_error = read
            cal.fm.manual_move = moved
            with self.assertRaises(RuntimeError) as e:
                sh.go(1)
            self.assertIn("NOT moved back", str(e.exception))
            self.assertTrue(sh.lost)

    def test_microsteps_too_coarse_to_check_the_move(self):
        # microsteps 1 / 2 / 4: 4 / 8 / 16 per electrical period, a shift
        # of 1 / 2 / 5 - within (or near) the 2 microsteps the check
        # allows, so a move the driver ignored would pass
        for per, steps in ((4, 1), (8, 2), (16, 5)):
            pl = plant()
            m = motor()
            cal = make_cal(pl)
            cal.gcmd.error = RuntimeError
            cal.pc.steppers[MEMB].stepper = Fine(ts.PERIOD / per)
            why = split_calibrate.check(cal, m, {MEMB: ("leader", -1)})
            self.assertEqual(split.shift_steps(HS, per)[0], steps)
            self.assertIn("SPLIT=1 needs microsteps: 8 or more on both "
                          "motors; stepper_y1 has %d" % (per // 4), why)
            with self.assertRaises(RuntimeError):
                split_calibrate.Shifter(cal, m)
            self.assertEqual(cal.fm.moves, [])
        # behind that rule: a shift too short for the harmonics asked for
        pl = plant()
        m = motor()
        cal = make_cal(pl)
        cal.pc.steppers[MEMB].stepper = Fine(ts.PERIOD / 32.0)
        real = split.shift_steps
        split.shift_steps = lambda hs, spp: (5, 0.5)
        try:
            self.assertIn("SPLIT=1 needs finer microsteps on stepper_y1: "
                          "the solo move would be 5 microsteps",
                          split_calibrate.check(cal, m,
                                                {MEMB: ("leader", -1)}))
        finally:
            split.shift_steps = real
        # microsteps 8 and finer: a move of 10 and more
        pl, m, cal, sh = self.shifter(memb_step=ts.PERIOD / 32.0)
        self.assertIsNone(split_calibrate.check(cal, m,
                                                {MEMB: ("leader", -1)}))
        self.assertEqual(sh.steps, 10)
        # ... which an ignoring driver does not get past
        def ignore(stepper, dist, speed, accel=0.0):
            stepper.offset += dist
            cal.pc.steppers[MEMB].mscnt_lag = -1024.0 * dist / ts.PERIOD
        cal.fm.manual_move = ignore
        with self.assertRaises(RuntimeError):
            sh.go(1)
        self.assertTrue(sh.lost)

    def test_counter_checked_before_the_way_back(self):
        # out by a confirmed shift, then the member's driver is reset
        # (its counter starts somewhere else): the way back must not be
        # commanded from a place that is not the confirmed one
        pl, m, cal, sh = self.shifter()
        sh.go(1)
        moves = list(cal.fm.moves)
        cal.pc.steppers[MEMB].mscnt_lag = 340.0
        with self.assertRaises(RuntimeError) as e:
            sh.home()
        self.assertIn("stepper_y1: the driver's microstep counter is 340 "
                      "counts from where", str(e.exception))
        self.assertIn("NOT moved back", str(e.exception))
        self.assertEqual(cal.fm.moves, moves)
        self.assertTrue(sh.lost and cal.hold_carriages)
        self.assertEqual(sh.verified, sh.steps)
        # at the start the same reading refuses the move out: nothing
        # moved, and it is for good all the same (the motor is not where
        # its steps put it)
        pl, m, cal, sh = self.shifter()
        cal.pc.steppers[MEMB].mscnt_lag = 340.0
        with self.assertRaises(RuntimeError) as e:
            sh.go(1)
        self.assertEqual(cal.fm.moves, [])
        self.assertTrue(sh.lost and cal.hold_carriages)
        # the host's count changed behind the shifter's back
        pl, m, cal, sh = self.shifter()
        sh.go(1)
        cal.pc.steppers[MEMB].stepper.offset += 3 * sh.dist
        with self.assertRaises(RuntimeError) as e:
            sh.home()
        self.assertIn("the host counts %d solo microsteps, the drivers "
                      "confirmed %d" % (sh.steps + 3, sh.steps),
                      str(e.exception))

    def test_way_back_that_makes_no_step_ends_the_calibration(self):
        # the return generated no step: the member is still out, and
        # nothing may go on as if it were back
        pl, m, cal, sh = self.shifter()
        cal._warn = lambda note: note
        cal.plan = lambda m_, v, cruise_s=None: (30.0, None)
        real = cal.fm.manual_move
        asked, strokes = [], []

        def no_return(stepper, dist, speed, accel=0.0):
            asked.append(dist)
            if dist > 0:
                real(stepper, dist, speed, accel)
        cal.fm.manual_move = no_return
        cruise = cal.cruise

        def stroke(m_, v, sgn, delta, tag=None):
            strokes.append(len(asked))
            return cruise(m_, v, sgn, delta, tag)
        cal.cruise = stroke
        with self.assertRaises(RuntimeError) as e:
            split_calibrate.calibrate_group(cal, m, [(ts.V, 30.0)])
        self.assertIn("left the motor at 85 instead of 0", str(e.exception))
        self.assertIn("Last confirmed: stepper_y1 85 microsteps",
                      str(e.exception))
        # one way out, one way back asked; no stroke after that and no
        # second try by the cleanup
        self.assertEqual(len(asked), 2)
        self.assertEqual(max(strokes), 1)
        self.assertTrue(cal.hold_carriages)
        self.assertTrue(os.path.exists(split_calibrate.marker_path(cal.pc)))
        self.assertIn("stepper_y1 was NOT moved back", "\n".join(cal.lines))

    def test_whole_and_half_steps_are_refused(self):
        # a full-step leader next to a 64-microstep member: the pair's
        # tolerance would be more than the counter can show (it wraps at
        # 512), a full step of the standing leader would pass
        for who, per, ms in ((LEAD, 4, 1), (LEAD, 16, 4), (MEMB, 8, 2)):
            pl = plant()
            m = motor()
            cal = make_cal(pl)
            cal.gcmd.error = RuntimeError
            cal.pc.steppers[who].stepper = Fine(ts.PERIOD / per)
            why = split_calibrate.check(cal, m, {MEMB: ("leader", -1)})
            self.assertIn("SPLIT=1 needs microsteps: 8 or more on both "
                          "motors; %s has %d" % (who, ms), why)
            with self.assertRaises(RuntimeError):
                split_calibrate.Shifter(cal, m)
            self.assertEqual(cal.fm.moves, [])
        # 8 on both: fine
        pl, m, cal, sh = self.shifter(lead_step=ts.PERIOD / 32.0,
                                      memb_step=ts.PERIOD / 32.0)
        sh.go(1)
        sh.home()
        self.assertEqual((sh.verified, sh.lost), (0, None))

    def lost_steps(self, rel, who, when):
        """A whole calibration in which 'who' loses 64 microsteps (a
        full step, 256 counts) in a stroke both motors make: when = the
        index of that stroke, or "last".  -> (exception text, cal,
        strokes made)"""
        def setup():
            pl = plant() if rel < 0 else ts.unlike_plant()
            m = motor(rel)
            cal = make_cal(pl, -1 if rel < 0 else 1)
            cal.gcmd.error = RuntimeError
            cal._warn = lambda note: note
            cal.lines = []
            cal.info = cal.lines.append
            cal.plan = lambda m_, v, cruise_s=None: (30.0, None)
            return m, cal
        m, cal = setup()
        n = []
        cruise = cal.cruise
        cal.cruise = lambda *a, **k: (n.append(1), cruise(*a, **k))[1]
        out = split_calibrate.calibrate_group(cal, m, [(ts.V, 30.0)])
        self.assertTrue(all(out[0][mb] for mb in m.members))
        self.assertIsNone(cal.hold_carriages)
        total = len(n)
        at = total if when == "last" else when
        m, cal = setup()
        n = []
        cruise = cal.cruise

        def stroke(*a, **k):
            n.append(1)
            if len(n) == at:
                cal.pc.steppers[who].mscnt_lag = 256.0
            return cruise(*a, **k)
        cal.cruise = stroke
        with self.assertRaises(RuntimeError) as e:
            split_calibrate.calibrate_group(cal, m, [(ts.V, 30.0)])
        return str(e.exception), cal, len(n), total

    def test_leader_loses_steps_between_the_solo_moves(self):
        # off by the same 256 counts before and after the next solo
        # move: only its own steps since the start show it
        for rel in (-1, 1):
            text, cal, made, total = self.lost_steps(rel, LEAD, 3)
            self.assertTrue(text.startswith(
                "stepper_y: the driver's microstep counter is 256 counts "
                "from where the motor's steps"), (rel, text))
            self.assertLess(made, total)
            self.assertTrue(cal.hold_carriages)
            self.assertTrue(os.path.exists(
                split_calibrate.marker_path(cal.pc)))

    def test_motor_loses_steps_in_the_last_stroke(self):
        # the member is back by the host's count and no solo move
        # follows: the counters are read all the same before anything
        # counts as done
        for rel in (-1, 1):
            for who in (MEMB, LEAD):
                text, cal, made, total = self.lost_steps(rel, who, "last")
                self.assertEqual(made, total)       # every stroke made
                self.assertTrue(text.startswith(
                    "%s: the driver's microstep counter is 256 counts"
                    % who), (rel, who, text))
                # no tables (the error is what comes out), and an IDEX
                # keeps its carriages where they are
                self.assertTrue(cal.hold_carriages)
                self.assertIn("was NOT moved back", "\n".join(cal.lines))

    def test_mismatch_that_reads_fine_again_stays_latched(self):
        # the member's counter: fine at the start, a full step off
        # before the first solo move, fine again when the cleanup looks.
        # The one bad reading is for good: no move, the marker kept, an
        # IDEX keeps its carriages
        for rel in (-1, 1):
            pl, m, cal, sh = self.shifter(rel)
            st = cal.pc.steppers[MEMB]
            st.mscnt_lag = 256.0
            with self.assertRaises(RuntimeError) as e:
                sh.go(1)
            self.assertTrue(str(e.exception).startswith(
                "stepper_y1: the driver's microstep counter is 256 counts"))
            st.mscnt_lag = 0.0
            for again in (sh.home, sh.check, lambda: sh.go(1)):
                with self.assertRaises(RuntimeError):
                    again()
            self.assertEqual(cal.fm.moves, [])
            self.assertTrue(sh.lost and cal.hold_carriages)
            self.assertTrue(os.path.exists(
                split_calibrate.marker_path(cal.pc)))
            # the calibration's own cleanup ends the same way
            r = measure.Runner.__new__(measure.Runner)
            calls = []
            r.toolhead = type("T", (), {
                "wait_moves": lambda self: None,
                "set_max_velocities": lambda self, *a: None})()
            r.idex = type("I", (), {"restore": lambda self, move, speed=None:
                                    calls.append(move)})()
            r.pc = type("P", (), {"broken": None})()
            r.orig_limits, r.travel_speed = (1.0, 2.0), 100.0
            r.info = lambda msg: None
            r.hold_carriages = cal.hold_carriages
            r.end()
            self.assertEqual(calls, [False])

    def test_constant_offset_of_a_counter_is_no_mismatch(self):
        # 12 counts off for good (a reference that is a little off; more
        # than the 8 the move check allows at 64 microsteps): accepted at
        # the start, so also before and after every solo move and at the
        # end - one check, against the start's reading
        for rel in (-1, 1):
            for who in (MEMB, LEAD):
                pl = plant() if rel < 0 else ts.unlike_plant()
                m = motor(rel)
                cal = make_cal(pl, -1 if rel < 0 else 1)
                cal.gcmd.error = RuntimeError
                cal.pc.steppers[who].mscnt_lag = 12.0
                sh = split_calibrate.Shifter(cal, m)
                self.assertGreater(12.0, sh.tol)
                sh.go(1)
                sh.home()
                self.assertEqual((sh.verified, sh.lost), (0, None))
                self.assertIsNone(cal.hold_carriages)
                # near the wrap of the counter as well
                cal.pc.steppers[who].mscnt_lag = 508.0
                sh = split_calibrate.Shifter(cal, m)
                cal.pc.steppers[who].mscnt_lag = -510.0     # 6 counts on
                sh.go(1)
                sh.home()
                self.assertIsNone(sh.lost)
                # a whole calibration with it
                cal.pc.steppers[who].mscnt_lag = 12.0
                cal.plan = lambda m_, v, cruise_s=None: (30.0, None)
                out = split_calibrate.calibrate_group(cal, m,
                                                      [(ts.V, 30.0)])
                self.assertTrue(all(out[0][mb] for mb in m.members))

    def test_idex_carriages_stay_when_the_place_is_not_confirmed(self):
        r = measure.Runner.__new__(measure.Runner)
        calls = []
        r.toolhead = type("T", (), {
            "wait_moves": lambda self: None,
            "set_max_velocities": lambda self, *a: None})()
        r.idex = type("I", (), {"restore": lambda self, move, speed=None:
                                calls.append(move)})()
        r.pc = type("P", (), {"broken": None})()
        r.orig_limits, r.travel_speed = (1.0, 2.0), 100.0
        r.lines = []
        r.info = r.lines.append
        r.end()
        self.assertEqual(calls, [True])
        r.hold_carriages = "stepper_y1 was moved alone and its place is " \
            "not confirmed"
        r.end()
        self.assertEqual(calls, [True, False])
        self.assertIn("carriages NOT moved back (stepper_y1 was moved "
                      "alone", r.lines[-1])


class Fine:
    """A stepper with another microstep size (test_split's follows the
    toolhead: the solo steps are its offset)."""

    def __init__(self, step):
        self.step = step
        self.cmd, self.offset = 100.0, 1000 * step - 100.0

    def get_step_dist(self):
        return self.step

    def get_commanded_position(self):
        return self.cmd

    def get_mcu_position(self, cmd_pos=None):
        return int(round(((self.cmd if cmd_pos is None else cmd_pos)
                          + self.offset) / self.step))


@unittest.skipIf(np is None, "numpy needed")
class Phoenix(unittest.TestCase):
    """generic_cartesian hybrid IDEX (test_idex's kinematics): a = x - y,
    b = u + y, y0 / y1 = y; y0's dir pin inverted, y1's not."""

    def test_y_pair_is_split(self):
        kin = ti.HybridKin()
        rows = groups.kin_rows(kin.get_steppers(), [150.0, 150.0, 10.0])
        self.assertEqual(rows["y0"], rows["y1"])
        names = ["a0", "a1", "b0", "b1", "y0", "y1"]
        found, _ = groups.resolve(names, "auto", rows)
        self.assertIn(["y0", "y1"], found)
        # Klipper: dir_inverted True -> the plugin's dir_sign +1
        signs = {"y0": 1, "y1": -1}
        frame = groups.frame_of(signs["y0"], signs["y1"])
        rel = 1 if signs["y0"] == signs["y1"] else -1
        self.assertEqual((frame, rel), ("leader", -1))
        m = measure.Motor("y0", ts.St(), np.array([0.0, 1.0, 0.0]),
                          "adxl345", None, ["y0", "y1"],
                          {"y1": (frame, rel, 1.0)})
        self.assertIsNone(split_calibrate.check(None, m, {"y1": (frame,
                                                                 rel)}))
        # what normal motion keeps is the sum of the two angles: both
        # counters turn, one up and one down
        k = 2.0 * math.pi / 1024.0
        for travel in (0, 37, 500):
            a0 = k * ((100 + travel) % 1024)        # y0 counts up
            a1 = k * ((900 - travel) % 1024)        # y1 counts down
            self.assertAlmostEqual(groups.offset_of(a0, a1, rel),
                                   k * 1000, places=9)
        # the profile's group entry of the member keeps that sense
        entry = dict(m.group_entry("y1"), frame="split")
        self.assertEqual((entry["frame"], entry["rel"], entry["offset"]),
                         ("split", -1, 1.0))
        profiles = load("profiles")
        self.assertTrue(profiles._valid_group(entry))


if __name__ == "__main__":
    unittest.main()
