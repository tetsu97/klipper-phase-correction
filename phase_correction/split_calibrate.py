# PHASE_CORRECTION_CALIBRATE SPLIT=1: a motor group of two, each motor
# with its own tables (runs inside klippy; the model is in split.py).
#
# Per speed, both directions in turn (ping-pong):
#   angle 0:  base + three probes, leader and member counter-rotating
#   member moved alone by shift_steps() microsteps -> angle 1
#   angle 1:  base + one probe (the sense of the member's angle)
#   a weak harmonic (H1 at low speed) that matters: the same once more with
#   a larger probe on a longer cruise, like calibrate.py's weak retry
#   angle 1:  the fitted corrections; member moved back -> angle 0: again
#   refine steps measured at both angles, kept per direction if both
#   together are better.
# The member is moved back by its measured step count, also when the
# calibration fails; if that is impossible (Klipper shut down) the console
# says so: home again (a gantry with an endstop per motor squares itself)
# or switch the motors off and on.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import json
import logging
import math
import os
import time
import types

import numpy as np

from . import groups
from . import models
from . import split
from .calibrate import (CAP, POOR_FRAC, POOR_MIN_UM, PROBE_MAG,
                        RETRY_MIN_UM, SNR_DIST, WEAK_CRUISE_S, WEAK_HARMONICS,
                        WEAK_PROBE_MAG, probe_sign)
from .measure import FIT_RMS_MAX, SNR_PROBE, displacement_um

# the angle actually reached may differ from the requested one by this
# many microsteps (the driver counts whole microsteps)
SHIFT_TOL_STEPS = 2
# the solo move must be at least this many times that tolerance, or a
# driver that ignored it would pass the check
SHIFT_MIN_TOL = 3
MIN_MICROSTEPS = 8      # on either motor of the pair
# written while the member is out, removed when it is back: after a
# shutdown, the next start says which motor is still out
MARKER = "split-shift.json"
# fit failures re-measured once when the point matters (RETRY_MIN_UM); a
# point that fails the after-check ("no improvement") is not, its
# refinement runs already measured it twice
SPLIT_RETRY_WHY = ("inconsistent probes", "model does not fit")


def marker_path(pc):
    return os.path.join(pc.results_dir, MARKER)


def interrupted_note(pc):
    """The console text for a shift a shutdown left behind (the marker is
    removed), or None."""
    path = marker_path(pc)
    if not os.path.exists(path):
        return None
    try:
        with open(path) as f:
            d = json.load(f)
        text = ("phase_correction: a SPLIT=1 calibration was interrupted "
                "(%s) while %s was moved alone by %s%.3f mm - the gantry may "
                "still be out of square by that: home it (with an endstop "
                "per motor that squares it) or switch the motors off, square "
                "it as you normally do, and home" % (
                    d.get("time", "?"), d.get("member", "?"),
                    "up to " if d.get("unconfirmed") else "",
                    float(d.get("mm", 0.0))))
    except (OSError, ValueError, TypeError):
        text = ("phase_correction: a SPLIT=1 calibration was interrupted "
                "while a motor was moved alone - check that the gantry is "
                "square and home")
    try:
        os.remove(path)
    except OSError:
        logging.exception("phase_correction: %s", path)
    return text


def check(cal, m, frames):
    """Why the group m cannot be split-calibrated, or None."""
    if len(m.members) != 2:
        return ("%s: SPLIT=1 supports groups of two motors"
                % m.label)
    if frames.get(m.members[1], (None, None))[1] not in (1, -1):
        return ("%s: SPLIT=1 does not know how %s turns against %s"
                % (m.label, m.members[1], m.name))
    if not getattr(m, "isolated", True):
        return ("%s: SPLIT=1 needs the group to turn on its own (here "
                "only JOINT=1 measures it)" % m.label)
    return coarse(cal, m)


def possible(pc, group, frames, isolated=True):
    """Why SPLIT=1 would be refused for this motor group (leader first)
    as the printer is configured, or None: check() itself, for the status
    object (the panel's dialog) - with all the group's harmonics, which
    is what SPLIT=1 calibrates.  isolated: the group turns on its own."""
    m = types.SimpleNamespace(
        name=group[0], members=list(group), label=groups.label(group),
        isolated=isolated, period=pc.steppers[group[0]].period())
    cal = types.SimpleNamespace(
        pc=pc, hs_of=lambda x: list(pc.harmonics_of(x.name)))
    return check(cal, m, frames)


def coarse(cal, m):
    """Why the member's microsteps are too coarse for SPLIT=1, or None.
    The solo move is checked by the driver's microstep counter, to
    SHIFT_TOL_STEPS microsteps; a move of fewer than SHIFT_MIN_TOL times
    that cannot be told from no move (microsteps: 1 or 2: the whole shift
    is within the tolerance)."""
    try:
        dist = cal.pc.steppers[m.members[1]].stepper.get_step_dist()
        lead = cal.pc.steppers[m.name].stepper.get_step_dist()
        hs = cal.hs_of(m)
    except AttributeError:
        return None     # no stepper to ask (offline)
    # Both motors: the pair's angle is checked within both drivers'
    # resolution, and with whole or half steps on either that is no
    # check (a full step of the motor that should stand still is within
    # it; the counter wraps at +-512)
    for name, d in ((m.name, lead), (m.members[1], dist)):
        if m.period / d < 4 * MIN_MICROSTEPS - 1e-6:
            return ("%s: SPLIT=1 needs microsteps: %d or more on both "
                    "motors; %s has %g (the solo move is checked by the "
                    "drivers' microstep counters, which is no check with "
                    "steps that coarse)" % (
                        m.label, MIN_MICROSTEPS, name,
                        round(m.period / d / 4.0, 3)))
    spp = m.period / dist
    steps = split.shift_steps(hs, spp)[0]
    need = SHIFT_MIN_TOL * SHIFT_TOL_STEPS
    if steps < need:
        return ("%s: SPLIT=1 needs finer microsteps on %s: the solo move "
                "would be %d microstep%s, too few for the driver's "
                "microstep counter to tell it from no move (at least %d; "
                "microsteps: 8 or more)" % (
                    m.label, m.members[1], steps, "" if steps == 1 else "s",
                    need))
    return None


class Shifter:
    """Moves the member alone between the two angles and back, by its
    measured solo step count (not by a remembered state)."""

    def __init__(self, cal, m):
        self.cal, self.m = cal, m
        self.member = m.members[1]
        # +1: the member turns like the leader (their angles differ by a
        # constant), -1: the other way round (their angles add up to
        # one) - which of the two the solo move changes (split.py)
        frames = getattr(m, "frames", None) or {}
        self.rel = -1 if frames.get(self.member, (None, 1))[1] == -1 else 1
        self.stepper = cal.pc.steppers[self.member].stepper
        self.dist = self.stepper.get_step_dist()
        self.spp = m.period / self.dist
        self.steps, self.quality = split.shift_steps(cal.hs_of(m), self.spp)
        self.mm = self.steps * self.dist
        why = coarse(cal, m)
        if why:
            raise cal.gcmd.error(why)
        # get_mcu_position() follows the toolhead; at a fixed commanded
        # position it changes only with the step offset, which is what a
        # force move changes: the solo steps
        self.cmd0 = self.stepper.get_commanded_position()
        self.base = self.stepper.get_mcu_position(self.cmd0)
        # Solo microsteps out as the drivers' microstep counters confirmed
        # them (go()).  A move they did not confirm - the member's counter
        # did not follow, a counter could not be read, a motor lost its
        # angle - leaves the real displacement unknown ('lost': why):
        # nothing moves after that, not the member back by a step count
        # that may be wrong, not the carriages of an IDEX
        self.verified = 0
        self.lost = None
        # Each driver's counter against where its own steps put it, at
        # the start of the session: the reference of every later check
        # (a constant error of a motor's angle reference is in it).  A
        # motor that loses steps in a stroke both make, or whose driver
        # is reset, is then off it - whichever of the two it is
        self.tol = 1024.0 * SHIFT_TOL_STEPS / self.spp
        try:
            lspp = m.period / cal.pc.steppers[m.name].stepper.get_step_dist()
        except Exception:
            lspp = self.spp
        self.ltol = 1024.0 * SHIFT_TOL_STEPS / lspp
        self.start = self._errors()
        if None in self.start:
            raise cal.gcmd.error(
                "%s: the microstep counter or the electrical angle of %s "
                "cannot be read - SPLIT=1 not started" % (
                    m.label, self.member if self.start[0] is None
                    else m.name))

    def _off(self, errs):
        """Why the counters (member, leader) are not where each motor's
        own steps since the start put them, or None."""
        for name, e, e0, tol in (
                (self.member, errs[0], self.start[0], self.tol),
                (self.m.name, errs[1], self.start[1], self.ltol)):
            d = (e - e0 + 512.0) % 1024.0 - 512.0
            if abs(d) > tol:
                return ("%s: the driver's microstep counter is %.0f counts "
                        "from where the motor's steps since the start of "
                        "this calibration put it (tolerance %.0f) - it "
                        "lost steps or its driver was reset" % (name, d,
                                                               tol))
        return None

    def check(self):
        """Both motors where their steps put them?  Also with the member
        back at its start by the host's count: a motor that lost steps
        in a stroke of both is out of place all the same.  Raises (for
        good: nothing is installed, an IDEX keeps its carriages)."""
        if self.lost:
            raise self.cal.gcmd.error(
                "%s: %s (last confirmed: %s)" % (
                    self.member, self.lost, self.where()))
        errs = self._errors()
        if None in errs:
            raise self._lose(
                "the microstep counter or the electrical angle of %s "
                "cannot be read" % (
                    self.member if errs[0] is None else self.m.name))
        why = self._off(errs)
        if why:
            raise self._lose(why)

    def where(self):
        """The last displacement the drivers confirmed, for the console."""
        return ("at its start" if not self.verified else
                "%d microsteps (%.3f mm) out" % (
                    self.verified, self.verified * self.dist))

    def _errors(self):
        """(member, leader) counter - predicted, in counts; None for a
        motor whose counter or angle cannot be read (no exception: a
        motor without its angle reference has no prediction)."""
        out = []
        for name in (self.member, self.m.name):
            st = self.cal.pc.steppers[name]
            try:
                if getattr(st, "reference", lambda: True)() is None:
                    out.append(None)    # no angle to predict from
                    continue
                e = st.mscnt_error()[2]
                # the read itself can find the driver somewhere else and
                # drop the reference: the number is then worth nothing
                if getattr(st, "reference", lambda: True)() is None:
                    out.append(None)
                    continue
                out.append(float(e) if math.isfinite(e) else None)
            except Exception:
                logging.exception("phase_correction: MSCNT of %s", name)
                out.append(None)
        return out

    def _hold(self, on):
        """An IDEX keeps its carriages where they are (measure.Runner
        .end: modes only) while the member is not confirmed at its
        start."""
        self.cal.hold_carriages = (
            "%s was moved alone for SPLIT=1 and the motors are not "
            "confirmed back at their places" % self.member) if on else None

    def _stop(self, msg):
        """The error of a solo move that cannot be made.  With the
        member out there is then no way back either: for good."""
        if self.verified:
            return self._lose(msg)
        return self.cal.gcmd.error(
            "%s - no solo move (last confirmed: %s %s)" % (
                msg, self.member, self.where()))

    def _lose(self, why):
        """The member's place is not confirmed, or it is out and cannot
        be moved back: stop for good."""
        self.lost = why
        self._hold(True)
        self._marker(True)
        named = why.startswith((self.member + ":", self.m.name + ":",
                                self.m.label + ":"))
        return self.cal.gcmd.error(
            "%s%s - stopped. Last confirmed: %s %s. It is NOT moved back "
            "(its real place is not known) and nothing else moves: home "
            "again (with an endstop per motor that squares the gantry), or "
            "switch the motors off, square the gantry and home" % (
                "" if named else self.member + ": ", why, self.member,
                self.where()))

    @property
    def state(self):
        return 0 if self.out() == 0 else 1

    def out(self):
        """Solo microsteps the member is away from its start."""
        return self.stepper.get_mcu_position(self.cmd0) - self.base

    def offset(self):
        off = self.cal.pc.group_offset(self.m.name, self.member, self.rel)
        if off is None:
            raise self.cal.gcmd.error(
                "%s: lost the electrical angle while split-calibrating"
                % self.member)
        return off

    def _enabled(self):
        se = self.cal.printer.lookup_object("stepper_enable", None)
        if se is None:
            return True
        try:
            return se.lookup_enable(self.member).is_motor_enabled()
        except Exception:
            return True

    def _marker(self, out):
        """Write (out) or remove the file; False if that failed."""
        path = marker_path(self.cal.pc)
        try:
            if out:
                with open(path, "w") as f:
                    json.dump({"member": self.member,
                               "mm": round(self.mm, 6),
                               # not confirmed by the drivers' counters:
                               # the real displacement is not known
                               "unconfirmed": getattr(self, "lost", None),
                               "time": time.strftime("%Y-%m-%d %H:%M:%S")},
                              f)
            elif os.path.exists(path):
                os.remove(path)
        except OSError:
            logging.exception("phase_correction: %s", path)
            return False
        return True

    def go(self, state):
        self.cal.pc.idle()
        if self.lost:
            raise self.cal.gcmd.error(
                "%s: no further solo move (%s; last confirmed: %s)" % (
                    self.member, self.lost, self.where()))
        target = self.steps if state else 0
        if self.out() != self.verified:
            # the host's step count is not the one the drivers confirmed
            # (something else moved the motor)
            raise self._lose(
                "the host counts %d solo microsteps, the drivers confirmed "
                "%d" % (self.out(), self.verified))
        n = target - self.out()
        if n == 0:
            return
        if abs(n) > self.steps + SHIFT_TOL_STEPS:
            raise self._stop(
                "%s: refusing a solo move of %d microsteps (at most %d) - "
                "stopped" % (self.member, n, self.steps))
        if not self._enabled():
            raise self._stop(
                "%s is not powered: cannot move it for SPLIT=1"
                % self.member)
        # both drivers' counters before the move: what counts afterwards
        # is how they changed (a constant error of a motor's angle
        # reference - a coarse phase, a fine offset that could not be
        # read - is in both readings)
        m0, l0 = self._errors()
        if m0 is None or l0 is None:
            raise self._stop(
                "%s: the microstep counter or the electrical angle of %s "
                "cannot be read" % (
                    self.m.label,
                    self.member if m0 is None else self.m.name))
        # ... and both must be where their own steps since the start put
        # them: no move from a place that is not the confirmed one (a
        # driver that was reset meanwhile counts from somewhere else; a
        # leader that lost steps in a stroke is off before and after the
        # solo move alike, a change over the move would not show it).
        # One check everywhere - here, after the move, at the start and
        # at the end: against the start's reading, wrapped, and every
        # mismatch is for good (_lose), also one that reads fine again
        # later
        why = self._off((m0, l0))
        if why:
            raise self._lose(why)
        # Not confirmed from here on, until the counters say so: whatever
        # ends this move early (the move itself, the wait after it) must
        # find it marked - the host has counted the steps by then, the
        # driver may not have made them.  The marker file says the same
        # ("up to" the shift) should Klipper stop here
        self.lost = ("a solo move of %d microsteps was started and not "
                     "confirmed" % n)
        self._hold(True)
        if not self._marker(True) and not self.verified:
            # without it nothing warns after a restart that the gantry is
            # out of square: do not start (the way back goes on)
            self.lost = None
            self._hold(False)
            raise self._stop(
                "cannot write %s" % marker_path(self.cal.pc))
        fm = self.cal.printer.lookup_object("force_move")
        fm.manual_move(self.stepper, n * self.dist, split.SHIFT_SPEED,
                       split.SHIFT_ACCEL)
        self.cal.pc.idle()
        m1, l1 = self._errors()
        if m1 is None or l1 is None:
            raise self._lose(
                "after a solo move of %d microsteps the microstep counter "
                "or the electrical angle of %s cannot be read" % (
                    n, self.member if m1 is None else self.m.name))
        # the driver's own microstep counter (MSCNT) must have followed
        # the steps: a driver that did not shows the whole shift
        why = self._off((m1, l1))
        if why:
            raise self._lose(why)
        if self.out() != target:
            # the move did not happen on the host's side either (no step
            # went out): the member is not where the calibration needs
            # it - nothing may go on as if it were
            raise self._lose(
                "a solo move of %d microsteps left the motor at %d instead "
                "of %d" % (n, self.out(), target))
        self.verified = target
        self.lost = None
        if self.verified == 0:
            self._hold(False)
            self._marker(False)
        else:
            self._marker(True)      # out, by a confirmed distance

    def home(self):
        """Back to the start (also cleanup), and both motors confirmed
        where their steps put them - before anything is installed and
        before an IDEX moves its carriages."""
        self.go(0)
        self.check()


def run(cal, m, sh, v, sgn, length, c0, c1, active, kind):
    """One cruise with each motor's correction; -> (D, z, noise, angle)."""
    pc = cal.pc
    pc.idle()
    D = sh.offset()
    pc.store.set_constant(m.name, c0)
    pc.store.set_constant(sh.member, c1)
    state = sh.state
    cap = cal.cruise(m, v, sgn, length, tag={"split": state})
    bare = not any(abs(c) > 0 for c in list(c0.values()) + list(c1.values()))
    z, nz, idx = cal.lockin(m, cap, v, active, axes=bare and state == 0)
    cal.log_run(m, v, sgn, cap, idx, {m.name: c0, sh.member: c1}, nz, kind,
                split={"angle": state, "offset": round(D, 6)})
    return D, z, nz, state


class Point:
    """Both directions of one speed."""
    SGNS = (1, -1)

    def __init__(self, cal, m, sh, v, delta):
        self.cal, self.m, self.sh, self.v, self.delta = cal, m, sh, v, delta
        self.active = [h for h in cal.hs_of(m) if m.measurable(h, v)]

    def block(self, state, wants, length=None):
        """wants: {sgn: [(c0, c1, kind)]} run at one angle, alternating the
        directions.  -> {sgn: [(D, z, noise, angle)]}"""
        # Skip the next solo move on STOP. Cleanup still homes the shifter.
        self.cal.check_stop()
        self.sh.go(state)
        out = {s: [] for s in wants}
        n = max(len(w) for w in wants.values())
        for i in range(n):
            for s in self.SGNS:
                if s in wants and i < len(wants[s]):
                    c0, c1, kind = wants[s][i]
                    out[s].append(run(self.cal, self.m, self.sh, self.v, s,
                                      length or self.delta, c0, c1,
                                      self.active, kind))
        return out

    def identify_runs(self, sgns, hs, mag, held, length=None):
        """Base + three probes at angle 0, base + one probe at angle 1 for
        the harmonics hs (probe amplitude mag); the other harmonics held
        at held[sgn] = ({h: c0}, {h: c1}).  -> {sgn: [(D, c0, c1, z,
        noise, angle)]}"""
        probes = {h: [0j] + [mag * np.exp(
            probe_sign(self.cal.hs_of(self.m), h) * 2j * math.pi * k / 3)
            for k in range(3)] for h in hs}

        def cs(s, k):
            c0 = {h: held[s][0].get(h, 0j) for h in self.active}
            c1 = {h: held[s][1].get(h, 0j) for h in self.active}
            for h in hs:
                # the member's sequence turns the other way round in the
                # model (split.member_probe: by the pair's sense)
                c0[h], c1[h] = probes[h][k], split.member_probe(
                    probes[h][k], self.sh.rel)
            return c0, c1
        runs = {s: [] for s in sgns}
        for state, ks in ((0, range(4)), (1, range(2))):
            got = self.block(state, {s: [cs(s, k) + ("probe",) for k in ks]
                                     for s in sgns}, length)
            for s in sgns:
                for k, (D, z, nz, a) in zip(ks, got[s]):
                    c0, c1 = cs(s, k)
                    runs[s].append((D, c0, c1, z, nz, a))
        return runs

    def measure(self):
        """-> {sgn: {h: result}}"""
        sgns, v, m, cal = self.SGNS, self.v, self.m, self.cal
        zero = {s: ({}, {}) for s in sgns}
        runs = self.identify_runs(sgns, self.active, PROBE_MAG, zero)
        res = {s: identify(self, runs[s], self.active, PROBE_MAG)
               for s in sgns}
        # weak harmonics that matter: once more with a larger probe on a
        # longer cruise, the others held at their corrections
        weak = {s: [h for h in self.active
                    if h in WEAK_HARMONICS and res[s][h]["weak"]
                    and max(res[s][h]["disp"]) >= RETRY_MIN_UM]
                for s in sgns}
        weak = {s: hs for s, hs in weak.items() if hs}
        if weak:
            length, _ = cal.plan(m, v, cruise_s=WEAK_CRUISE_S)
            cal.info("%s %.0f mm/s: %s weak, re-measuring with a %.0f mrad "
                     "probe on a longer cruise" % (
                         m.label, v, ", ".join(sorted({
                             "H%d" % h for hs in weak.values()
                             for h in hs})), WEAK_PROBE_MAG * 1e3))
            held = {s: ({h: res[s][h]["c"][0] for h in self.active},
                        {h: res[s][h]["c"][1] for h in self.active})
                    for s in weak}
            again = self.identify_runs(list(weak), sorted(
                {h for hs in weak.values() for h in hs}), WEAK_PROBE_MAG,
                held, length)
            for s, hs in weak.items():
                r2 = identify(self, again[s], hs, WEAK_PROBE_MAG)
                for h in hs:
                    better = r2[h]["ok"] and sum(r2[h]["use"]) >= sum(
                        res[s][h]["use"])
                    if better:
                        r2[h]["weak_retry"] = True
                        res[s][h] = r2[h]
                    else:
                        res[s][h]["weak_retry"] = "failed"
        # points rejected by the fit that matter (like calibrate.py's
        # retry): once more, around the corrections that passed; the
        # reason gets " twice" when the second set fails too
        redo = {s: [h for h in self.active
                    if not res[s][h]["ok"]
                    and str(res[s][h]["why"]).startswith(SPLIT_RETRY_WHY)
                    and max(res[s][h]["disp"]) >= RETRY_MIN_UM]
                for s in sgns}
        redo = {s: hs for s, hs in redo.items() if hs}
        if redo:
            cal.info("%s %.0f mm/s: re-measuring %s" % (
                m.label, v, ", ".join(
                    "H%d %s" % (h, "+" if s > 0 else "-")
                    for s in sgns for h in redo.get(s, ()))))
            held = {s: ({h: res[s][h]["c"][0] for h in self.active},
                        {h: res[s][h]["c"][1] for h in self.active})
                    for s in redo}
            again = self.identify_runs(list(redo), sorted(
                {h for hs in redo.values() for h in hs}), PROBE_MAG, held)
            for s, hs in redo.items():
                r2 = identify(self, again[s], hs, PROBE_MAG)
                for h in hs:
                    if r2[h]["ok"]:
                        r2[h]["retried"] = True
                        res[s][h] = r2[h]
                    else:
                        res[s][h]["why"] += " twice"

        def cs_of(s, c):
            return ({h: c[h][0] for h in self.active},
                    {h: c[h][1] for h in self.active})
        cur = {s: {h: res[s][h]["c"] for h in self.active} for s in sgns}
        # check at angle 1 (where the member is now), then at angle 0
        first = self.block(1, {s: [cs_of(s, cur[s]) + ("check",)]
                               for s in sgns})
        second = self.block(0, {s: [cs_of(s, cur[s]) + ("check",),
                                    ({}, {}, "repeat")] for s in sgns})
        for s in sgns:
            rep = second[s][1][1]
            for h in self.active:
                p = res[s][h]
                # half the difference of two identical runs, per run
                p["scatter"] = abs(rep[h] - p["d"][0]) / math.sqrt(2.0)
                p["repeat"] = rep[h]
        best = {s: {"c": cur[s], "r": {1: first[s][0], 0: second[s][0]},
                    "refined": set()} for s in sgns}

        def rss(s, r):
            return sum(displacement_um(r[a][1][h], h, v, m.period) ** 2
                       for a in (0, 1) for h in self.active
                       if res[s][h]["ok"])
        state = 0
        for _ in range(split.REFINE_MAX):
            nxt = {}
            for s in sgns:
                c, r = best[s]["c"], best[s]["r"]
                n, moved = dict(c), []
                for h in self.active:
                    p = res[s][h]
                    # with one motor left out the other would absorb part
                    # of its partner's error: a table that depends on the
                    # angle again
                    if not p["ok"] or not all(p["use"]):
                        continue
                    lim = max(0.05, 0.03 * max(p["disp"]))
                    if max(displacement_um(r[a][1][h], h, v, m.period)
                           for a in (0, 1)) <= lim:
                        continue
                    x0, x1 = split.refine(p["fit"], h, r[0][0], r[1][0],
                                          r[0][1][h], r[1][1][h], p["use"])
                    c0, c1 = c[h][0] + x0, c[h][1] + x1
                    if abs(c0) <= CAP.get(h, .02) and \
                            abs(c1) <= CAP.get(h, .02):
                        n[h] = (c0, c1)
                        moved.append(h)
                if moved:
                    nxt[s] = (n, moved)
            if not nxt:
                break
            a = self.block(state, {s: [cs_of(s, nxt[s][0]) + ("refine",)]
                                   for s in nxt})
            b = self.block(1 - state, {
                s: [cs_of(s, nxt[s][0]) + ("refine",)] for s in nxt})
            stop = True
            for s in nxt:
                r = {state: a[s][0], 1 - state: b[s][0]}
                if rss(s, r) < rss(s, best[s]["r"]):
                    best[s] = {"c": nxt[s][0], "r": r, "refined":
                               best[s]["refined"] | set(nxt[s][1])}
                    stop = False
            state = 1 - state
            if stop:
                break
        self.sh.go(0)
        out = {}
        for s in sgns:
            r = best[s]["r"]
            out[s] = {}
            for h in self.active:
                p = res[s][h]
                p.update(c=best[s]["c"][h],
                         resid=(r[0][1][h], r[1][1][h]),
                         offsets=(r[0][0], r[1][0]),
                         refined=p["ok"] and h in best[s]["refined"])
                if p["ok"]:
                    before = [displacement_um(x, h, v, m.period)
                              for x in p["d"]]
                    after = [displacement_um(x, h, v, m.period)
                             for x in p["resid"]]
                    tol = 2.0 * displacement_um(
                        max(p["noise"], p.get("scatter", 0.0)), h, v,
                        m.period)
                    if math.hypot(*after) >= math.hypot(*before) or any(
                            a > b + tol for a, b in zip(after, before)):
                        # not better than no correction at both angles
                        p.update(ok=False, why="no improvement",
                                 use=(False, False))
                    elif all(p["use"]) and math.hypot(*after) \
                            > math.sqrt(2.0) * max(
                                POOR_MIN_UM, POOR_FRAC * math.hypot(*before)
                                / math.sqrt(2.0)):
                        # as in a normal calibration: the fit missed.
                        # Phoenix MINI, pair b, H2 at 20 mm/s: 28 -> 17 um
                        # and 29 -> 15 um with one motor 60-90 deg off the
                        # two runs that reached 1.2 um; of 620 accepted
                        # points in 18 calibrations only 3 are above.  Not
                        # with one motor alone: the rest may be the other's
                        p.update(ok=False, why="little improvement",
                                 use=(False, False))
                out[s][h] = p
        return out


def identify(pt, rs, hs, mag):
    """Fit and gates of one direction for the harmonics hs (probe
    amplitude mag).  rs: [(D, c0, c1, z, noise, angle)].
    -> {h: result}"""
    m, v = pt.m, pt.v
    nz = float(np.median([r[4] for r in rs]))
    out = {}
    for h in hs:
        f = split.fit([(D, c0[h], c1[h], z[h])
                       for D, c0, c1, z, _, _ in rs], h,
                      getattr(pt.sh, "rel", 1))
        c = list(split.corrections(f))
        use = [True, True]
        whys = [None, None]
        for i in (0, 1):
            G, a = f["G"][i], f["a"][i]
            if abs(G) * mag <= SNR_PROBE * nz:
                whys[i] = "weak probe response"
            elif abs(a) <= SNR_DIST * nz:
                whys[i] = "below noise"
            elif abs(c[i]) > CAP.get(h, .02):
                whys[i] = "correction too large"
            if whys[i]:
                c[i], use[i] = 0j, False
        # the uncorrected reading at the two angles (the base runs)
        d = [next((z[h] for D, c0, c1, z, _, a in rs
                   if a == k and not c0[h] and not c1[h]), 0j)
             for k in (0, 1)]
        gs = [abs(f["G"][i]) for i in (0, 1) if use[i]] or \
            [max(abs(g) for g in f["G"])]
        why = None
        if f["cond"] > split.COND_MAX:
            why = "motors not told apart"
        elif f["rms"] > FIT_RMS_MAX * min(gs) * mag:
            why = ("model does not fit (other sense fits better)"
                   if f["mismatch"] else "inconsistent probes")
        elif max(abs(x) for x in d) <= SNR_DIST * nz:
            why = "below noise"
        elif not any(use):
            why = whys[0] if whys[0] == whys[1] else "; ".join(
                "%s %s" % (n, w) for n, w in zip(m.members, whys))
        if why:
            c, use = [0j, 0j], [False, False]
        out[h] = {"fit": f, "c": tuple(c), "use": tuple(use),
                  "why_m": whys, "noise": nz, "d": d,
                  "disp": [displacement_um(x, h, v, m.period) for x in d],
                  "ok": why is None, "why": why,
                  "weak": "weak probe response" in [why] + whys}
    return out


def calibrate_group(cal, m, plan):
    """Like Calibration.calibrate_motor() for a group of two.
    -> ({member: tables}, report rows, {member: notes}, info)"""
    pc = cal.pc
    pc.idle()
    for name in m.members:
        pc.store.clear(name)
    sh = Shifter(cal, m)
    cal.info("%s: each motor its own correction (SPLIT=1); %s is moved "
             "alone by %.3f mm (%d microsteps) between the measurements "
             "and back%s" % (m.label, sh.member, sh.mm, sh.steps,
                             "" if sh.rel > 0 else
                             " (the motors turn in opposite senses: the sum "
                             "of their angles is what the move changes)"))
    measured = {mb: {(h, d): [] for h in cal.hs_of(m) for d in (0, 1)}
                for mb in m.members}
    report = []
    mism = []
    total = 2 * len(plan)
    i = 0
    done = False
    try:
        for v, delta in plan:
            if cal.nothing_at(m, v):
                # no strokes, no solo move; the speed stays in the plan
                i += 2
                cal.p_done = getattr(cal, "p_done", 0) + 2
                continue
            cal.progress(m.name, v, 1, speeds=[p[0] for p in plan])
            both = Point(cal, m, sh, v, delta).measure()
            pc.idle()
            for name in m.members:
                pc.store.set_constant(name, {})
            for sgn in (1, -1):
                i += 1
                d = 1 if sgn > 0 else 0
                parts, live = [], {}
                for h in cal.hs_of(m):
                    r = both[sgn].get(h)
                    if r is None:
                        continue
                    f = r["fit"]
                    mism.append(bool(f["mismatch"]))
                    before = math.hypot(*r["disp"]) / math.sqrt(2.0)
                    after = math.hypot(*(displacement_um(x, h, v, m.period)
                                         for x in r["resid"])) / math.sqrt(2.0)
                    tag = "".join(t for t, on in (
                        ("(long probe)", r.get("weak_retry") is True),
                        ("(retry)", r.get("retried")),
                        ("(ref)", r["refined"])) if on)
                    if not r["ok"]:
                        tag = "(skip: %s)" % r["why"]
                    elif not all(r["use"]):
                        tag += "(%s only)" % m.members[r["use"].index(True)]
                    parts.append("H%d %.2f->%.2f%s" % (h, before, after, tag))
                    row = {
                        "stepper": m.name, "speed": v, "dir": sgn, "h": h,
                        # the leader's part (models / interval checks); d
                        # and resid: the pair at angle 0
                        "d": _c(r["d"][0]), "G": _c(f["G"][0]),
                        "c": _c(r["c"][0]), "base": [0.0, 0.0],
                        "resid": _c(r["resid"][0]),
                        "noise": r["noise"], "ok": r["ok"], "why": r["why"],
                        "fit_rms": f["rms"],
                        "retried": bool(r.get("retried")),
                        "refined": r["refined"],
                        "disp_um": before, "resid_um": after,
                        "split": {
                            "offsets": [round(x, 6) for x in r["offsets"]],
                            "d": [_c(x) for x in r["d"]],
                            "resid": [_c(x) for x in r["resid"]],
                            "rms_other": f["rms_other"],
                            "scatter": r.get("scatter"),
                            "repeat": _c(r["repeat"]) if "repeat" in r
                            else None,
                            "mismatch": bool(f["mismatch"]),
                            "cond": round(f["cond"], 2),
                            "members": {mb: {
                                "a": _c(f["a"][k]), "G": _c(f["G"][k]),
                                "c": _c(r["c"][k]), "ok": r["use"][k],
                                "why": r["why_m"][k]}
                                for k, mb in enumerate(m.members)}}}
                    if "weak_retry" in r:
                        row["weak_retry"] = r["weak_retry"]
                    report.append(row)
                    live[str(h)] = [round(before, 3), round(after, 3),
                                    bool(r["ok"])]
                    if r["ok"]:
                        for k, mb in enumerate(m.members):
                            if r["use"][k]:
                                measured[mb][(h, d)].append(
                                    (v, r["c"][k], models.point_weight(
                                        f["G"][k], r["noise"])))
                cal.progress_step({"m": "cal", "s": m.name, "v": v,
                                   "d": sgn, "h": live})
                cal.info("%s [%d/%d] %.0f mm/s %s: %s um" % (
                    m.label, i, total, v, "+" if sgn > 0 else "-",
                    ", ".join(parts)))
        done = True
    finally:
        try:
            sh.home()
        except Exception:
            out = sh.out() * sh.dist
            try:
                if sh.lost:
                    # not by the host's step count: that is what the
                    # drivers did not confirm
                    cal.info(cal._warn(
                        "%s was NOT moved back: %s. Last confirmed: %s; "
                        "the gantry may be out of square by up to %.3f mm "
                        "- home again (with an endstop per motor), or "
                        "switch the motors off, square it and home" % (
                            sh.member, sh.lost, sh.where(), sh.mm)))
                else:
                    cal.info(cal._warn(
                        "%s could not be moved back: it is %.3f mm off its "
                        "place, so the gantry is out of square by that - "
                        "home again (with an endstop per motor), or switch "
                        "the motors off and on" % (sh.member, out)))
            except Exception:
                pass
            if done:
                raise
    vtop = max(v for v, _ in plan)
    tables, notes = {}, {}
    for mb in m.members:
        tables[mb], notes[mb] = models.build(
            cal.model, measured[mb], [v for v, _ in plan], vtop,
            models.low_hold(pc.steppers[mb].fingerprint()),
            models.failed_from_report(report, cal.hs_of(m), mb),
            models.hold_max(m.period))
    points = {mb: sum(len(p) for p in measured[mb].values())
              for mb in m.members}
    info = {"member": sh.member, "rel": sh.rel,
            "shift_mm": round(sh.mm, 6),
            "shift_steps": sh.steps, "shift_quality": round(sh.quality, 3),
            "points": points, "mismatch": sum(mism)}
    cal.info("%s: corrected points per motor: %s" % (m.label, ", ".join(
        "%s %d" % kv for kv in points.items())))
    if any(points.values()) and not all(points.values()):
        # the group is corrected as a whole or not at all (a member without
        # tables switches its partner off too)
        cal.info(cal._warn(
            "%s: %s got no usable point - the previous calibration of the "
            "group is kept" % (m.label, ", ".join(
                mb for mb, n in points.items() if not n))))
    if len(mism) and sum(mism) > len(mism) // 4:
        cal.info(cal._warn(
            "%s: in %d of %d points the member's angle fitted better with "
            "the opposite sense - please report this (calibration report)"
            % (m.label, sum(mism), len(mism))))
    return tables, report, notes, info


def _c(x):
    return [float(x.real), float(x.imag)]
