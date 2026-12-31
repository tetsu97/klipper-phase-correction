# Phase correction verification: randomised, interleaved runs of two or more
# "arms" (correction states), paired log ratios against the first arm with
# repeats as blocks.  Default arms: off, on.
#   off          correction disabled
#   on           the loaded tables
#   h1+h2        the loaded tables restricted to these harmonics (ablation)
#   zero         a negligible (1e-5 rad) correction: only the wrapper and its
#                finer step compression, no correction (compression check)
#   previous     the backup used by RESTORE, verified without swapping
#   file:NAME    tables of another profile file (e.g. from REFIT OUT=)
#   lut:h4=E[+h8=E]  correction off, the driver's microstep table is
#                Klipper's default table plus a static angle offset E rad
#                (sine phase) - the MSLUT experiment; the original table
#                (default or custom) is restored afterwards
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
import math
import random

import numpy as np

from . import diagnostics
from . import groups
from . import models
from . import profiles
from . import mslut
from . import verification_stats
from .actuators import LutActuator, capabilities
from .measure import (
    FMAX_FRACTION,
    Runner,
    SPEC_EDGES,
    displacement_um,
    parse_speeds)
from .speeds import VER_FE, VER_SEC_PER_RUN
from .linkguard import link_kind  # noqa: F401 (shared, tests)

HANN_ENBW = 1.5        # noise bandwidth of the Hann window in FFT bins
BAND_HZ = (20.0, 1400.0)   # "all vibration": accelerometer band
MAX_ARMS = 5
# SWEEP=1: every 2.5 Hz of electrical frequency from 20 to 150 Hz (16..120
# mm/s in 2 mm/s steps for a 0.8 mm period), one repeat: the residual
# between the calibration speeds (docs/calibration.md, fine sweep)
SWEEP_FE = (20.0, 150.0, 2.5)
SWEEP_MAX = 200           # speeds
SWEEP_TOP = 3             # largest residuals listed per motor
# a harmonic the correction makes worse: arm mean above WORSE_RATIO x the
# reference mean, by more than WORSE_MIN_UM and 2 standard errors
WORSE_RATIO = 1.3
WORSE_MIN_UM = 0.2
# a harmonic is readable where the reference arm is above NOISE_SNR x the
# lock-in noise between the harmonics (orders 1.5, 2.5, ...), as
# displacement at the harmonic's frequency
NOISE_SNR = 2.0
# a disturbed stroke (a bump, the frame swaying, a fan): one harmonic above
# DIST_FACTOR x the median of the other repeats of its speed, direction and
# arm (and x its noise, and by DIST_MIN_UM), every other harmonic within
# DIST_OTHERS x its median.  A motor whose error changed shows in every
# repeat, not in one.  Left out of the comparison (the other arms' strokes
# of that repeat, speed and direction too, so the pairs stay paired) unless
# more than DIST_MAX_SHARE of a speed's strokes are hit.
DIST_FACTOR = 4.0
DIST_OTHERS = 2.0
DIST_MIN_UM = 1.0
DIST_MIN_REPEATS = 4
DIST_MAX_SHARE = 1.0 / 3.0
# host->MCU link: what the correction adds is compared with what the link
# carries; a warning above LINK_WARN of it (Timer too close, issue #26)
LINK_WARN = 0.6
ZERO_MAG = 1e-5        # rad, "zero" arm: wrapper attached, no correction



def arm_name(text):
    """An ARMS entry: lower case, except the file name of file:NAME (a
    case-sensitive file system; REFIT suggests file:<its OUT= name>)."""
    a = text.strip()
    if a[:5].lower() == "file:":
        return "file:" + a[5:].strip()
    return a.lower()

class Verification(Runner):
    MIN_REPEATS = 2          # on/off pairs per point (TRIM: 1)

    def __init__(self, pc, gcmd):
        Runner.__init__(self, pc, gcmd)
        # MOVES=1: verify X and Y moves (all motors that turn with them)
        # instead of each motor alone - for machines where no motor turns
        # alone (four-motor hybrid CoreXY, IDEX with CARRIAGES=COPY)
        self.trial_arms = set()
        self.by_moves = bool(gcmd.get_int("MOVES", 0, minval=0, maxval=1))
        self.moves = {}
        if self.by_moves:
            self.isolate = False
        self.sweep = self.parse_sweep(gcmd)
        self.midpoints = {}
        self.add_midpoints = gcmd.get_int("MIDPOINTS", 0, minval=0, maxval=1)
        if self.add_midpoints and self.sweep:
            raise gcmd.error("MIDPOINTS=1 and SWEEP= cannot be combined")
        if self.by_moves and self.sweep:
            raise gcmd.error("MOVES=1 and SWEEP= cannot be combined")
        self.given_speeds = None if self.sweep else parse_speeds(
            gcmd, "SPEEDS", self.cfg["verify_speeds"])
        self.repeats = gcmd.get_int("REPEATS", 1 if self.sweep else 3,
                                    minval=1 if self.sweep
                                    else self.MIN_REPEATS,
                                    maxval=10)
        self.arms = [arm_name(a) for a in
                     gcmd.get("ARMS", "off,on").split(",") if a.strip()]
        if len(self.arms) < 2 or len(set(self.arms)) != len(self.arms) \
                or len(self.arms) > MAX_ARMS:
            raise gcmd.error("ARMS: 2..%d distinct arms" % MAX_ARMS)
        if "previous" in self.arms and (
                self.arms != ["off", "on", "previous"] or self.sweep):
            raise gcmd.error("use ARMS=off,on,previous without SWEEP")
        self.luts = {}     # arm -> {h: eps} for "lut:" arms
        for arm in self.arms:
            if arm.startswith("lut:"):
                self.luts[arm] = self.parse_lut(arm, gcmd)
        if self.luts and self.by_moves:
            raise gcmd.error("MOVES=1 and ARMS lut: cannot be combined")
        self.lut_act = None

    @staticmethod
    def parse_sweep(gcmd):
        """SWEEP=1 (default range, per motor from its electrical period) or
        SWEEP=FROM:TO:STEP in motor mm/s.  -> None, ("fe", lo, hi, step)
        or ("mm", lo, hi, step)"""
        raw = gcmd.get("SWEEP", "0").strip()
        if raw in ("", "0"):
            return None
        if raw == "1":
            return ("fe",) + SWEEP_FE
        try:
            lo, hi, step = [float(x) for x in raw.split(":")]
        except ValueError:
            raise gcmd.error("SWEEP: 1 or FROM:TO:STEP in mm/s, e.g. "
                             "SWEEP=16:120:2")
        if not all(math.isfinite(x) for x in (lo, hi, step)) or \
                not (0 < lo < hi and step > 0) or \
                (hi - lo) / step + 1 > SWEEP_MAX:
            raise gcmd.error("SWEEP: FROM < TO, STEP > 0, at most %d "
                             "speeds" % SWEEP_MAX)
        return ("mm", lo, hi, step)

    def sweep_speeds(self, m):
        unit, lo, hi, step = self.sweep
        if unit == "fe":
            lo, hi, step = lo * m.period, hi * m.period, step * m.period
        n = int((hi - lo) / step + 1e-9) + 1
        speeds = [round(lo + i * step, 2) for i in range(n)]
        if speeds[0] <= 0.0 or len(set(speeds)) != len(speeds):
            raise self.gcmd.error(
                "SWEEP: speeds must stay positive and distinct when rounded "
                "to 0.01 mm/s")
        return speeds

    @staticmethod
    def parse_lut(arm, gcmd):
        eps = {}
        try:
            for part in arm[4:].split("+"):
                k, v = part.split("=")
                eps[int(k.strip().lower().lstrip("h"))] = float(v)
        except ValueError:
            raise gcmd.error("ARMS %s: use lut:h4=0.008[+h8=-0.002]" % arm)
        for h, e in eps.items():
            if h not in mslut.LUT_HARMONICS:
                raise gcmd.error("ARMS %s: the driver table can only carry "
                                 "H4/H8" % arm)
            if not abs(e) <= mslut.LUT_MAX:
                raise gcmd.error("ARMS %s: |offset| <= %g rad"
                                 % (arm, mslut.LUT_MAX))
        return eps

    def motor_hs(self, name):
        """The harmonics corrected on a measured motor (its group's
        harmonics_<leader>, else the configured ones; MOVES=1: on any
        motor of the move), in the configured order.  "Motor vibration"
        counts these; every configured harmonic is still measured."""
        pc = self.pc
        own = getattr(pc, "harmonics_of", None)
        if own is None:
            return list(pc.harmonics)
        m = getattr(self, "motors", {}).get(name)
        members = getattr(m, "members", None) or [name]
        mine = set(h for mb in members for h in own(mb))
        return [h for h in pc.harmonics if h in mine]

    def knots_of(self, name):
        """Calibration speeds of a measured motor's tables; MOVES=1 (the
        key is a move, not a stepper): of every motor turning in it."""
        store = self.pc.store
        names = [name] if name in store.tables else [
            mb for mb in getattr(self.motors.get(name), "members", ())
            if mb in store.tables]
        return sorted(set(k for n in names
                          for k in table_knots(store.tables[n])))

    def joint_alone(self, data, name):
        """Why a profile file's tables of 'name' cannot be an arm: they
        come from a JOINT=1 calibration and a list per motor is
        configured (the two do not mix), or a motor of that calibration
        is not verified along - the arm would install this motor's share
        alone.  None: fine."""
        pc = self.pc
        entries = data["steppers"]
        src = profiles.is_joint(entries.get(name))
        if src is None:
            return None
        if getattr(pc, "harmonics_cfg", None):
            return "%s: %s" % (name, pc.JOINT_MIX)
        alone = [o for o in pc.names if o not in self.names
                 and profiles.is_joint(entries.get(o)) == src]
        if alone:
            return ("%s was calibrated together with %s (JOINT=1): the "
                    "arm would install its tables without theirs - verify "
                    "them together (STEPPER= left out)" % (
                        name, ", ".join(alone)))
        return None

    def file_angle(self, parsed, name):
        """Why a profile's tables of a group member do not fit the angle
        between the motors now, None if they do (or it is unknown).  Only
        the frames "leader" and "joint" depend on it."""
        g = parsed[name].get("group") or {}
        lead = g.get("leader")
        if g.get("frame") not in ("leader", "joint") or name == lead:
            return None
        if lead not in self.pc.steppers:
            return ("it was calibrated together with %s, which is not in "
                    "steppers" % lead)
        then = g.get("offset")
        now = self.pc.group_offset(lead, name, g.get("rel", 1))
        if now is None or not isinstance(then, (int, float)):
            return None
        ch = groups.offset_change(now, then)
        if ch <= groups.OFFSET_TOL:
            return None
        return ("the angle offset to %s is %.3f rad away from the one of "
                "that calibration, its tables do not fit" % (lead, ch))

    def arm_tables(self, arm, name):
        """Tables {d: {h: [...]}} of an arm for one stepper, None = off."""
        pc = self.pc
        if arm == "off" or arm.startswith("lut:"):
            return None
        cur = pc.store.tables[name]
        if arm == "on":
            return {d: {h: list(cur[d][h]) for h in pc.harmonics}
                    for d in (0, 1)}
        if arm == "zero":
            # the motor's own harmonics; the others have no table
            own = getattr(pc, "harmonics_of", lambda n: pc.harmonics)(name)
            return {d: {h: ([(0.0, ZERO_MAG, 0.0)] if h in own else [])
                        for h in pc.harmonics} for d in (0, 1)}
        if arm.startswith("h"):
            try:
                keep = set(int(x.lstrip("h")) for x in arm.split("+"))
            except ValueError:
                raise self.gcmd.error("ARMS: bad arm %r (e.g. h1+h2)" % arm)
            if not keep <= set(pc.harmonics):
                raise self.gcmd.error("ARMS %s: harmonics must be in %s"
                                      % (arm, pc.harmonics))
            # one rule for h4 and h1+h4: a harmonic a selected motor does
            # not have (harmonics_<stepper>) is refused, before any stroke
            own = getattr(pc, "harmonics_of", lambda n: pc.harmonics)(name)
            if not keep <= set(own):
                raise self.gcmd.error(
                    "ARMS %s: %s has no %s (its harmonics: %s) - verify "
                    "the motors that have it on their own (STEPPER=)" % (
                        arm, name, ", ".join(
                            "H%d" % h for h in sorted(keep - set(own))),
                        ", ".join("%d" % h for h in own)))
            t = {d: {h: (list(cur[d][h]) if h in keep else [])
                     for h in pc.harmonics} for d in (0, 1)}
            if not profiles.has_tables(t):
                raise self.gcmd.error("ARMS %s: %s has no table for these "
                                      "harmonics" % (arm, name))
            return t
        if arm == "previous" or arm.startswith("file:"):
            # Read the backup once per run so all motors see one snapshot.
            previous = arm == "previous"
            path = (profiles.previous_path(pc.profile_path) if previous
                    else pc.resolve_file(arm[5:]))
            try:
                backup = getattr(self, "_backup", None) if previous else None
                if backup is None:
                    data = profiles.read(path)
                    parsed, _ = profiles.parse(
                        data, pc.names, pc.harmonics,
                        getattr(pc, "motor_harmonics", None), trial=not previous)
                    if previous:
                        self._backup = (data, parsed)
                else:
                    data, parsed = backup
            except profiles.ProfileError as e:
                raise self.gcmd.error("ARMS %s: %s" % (arm, e))
            if data.get("extrapolation") == "high_speed":
                if pc.fade_start is not None:
                    raise self.gcmd.error("ARMS %s: high_speed requires "
                                          "the default fade" % arm)
                if not self.by_moves:
                    self.trial_arms.add((arm, name))
            why = self.joint_alone(data, name)
            if why:
                raise self.gcmd.error("ARMS %s: %s" % (arm, why))
            if previous:
                saved_group = parsed[name].get("group") or {}
                members = list(saved_group.get("members") or [name])
                if members != pc.group_of(name):
                    raise self.gcmd.error(
                        "ARMS previous: %s motor group has changed" % name)
            t = parsed[name]["tables"]
            if not profiles.has_tables(t):
                raise self.gcmd.error("ARMS %s: no tables for %s"
                                      % (arm, name))
            fp = parsed[name]["fingerprint"]
            diff = profiles.fingerprint_diff(
                fp, pc.steppers[name].fingerprint()) if fp else \
                ["no fingerprint"]
            force = not previous and self.gcmd.get_int("FORCE", 0)
            if diff and not force:
                raise self.gcmd.error(
                    "ARMS %s: %s was calibrated on another driver setup "
                    "(%s)%s" % (arm, name, ", ".join(diff),
                                 "" if previous else
                                 "; FORCE=1 to verify it anyway"))
            why = self.file_angle(parsed, name)
            if why and not force:
                raise self.gcmd.error("ARMS %s: %s: %s%s" % (
                    arm, name, why, "" if previous else
                    "; FORCE=1 to verify it anyway"))
            return t
        raise self.gcmd.error("ARMS: unknown arm %r (off, on, h1+h2, zero, "
                              "file:NAME, lut:h4=E)" % arm)

    @staticmethod
    def disp_spectrum(cap, idx):
        """Displacement amplitude spectrum [um] of the cruise part: a sine
        of peak amplitude X shows as a line of height X.  The lock-in's
        cruise samples may have gaps (speed ripple outside the tolerance);
        an FFT needs evenly spaced samples, so it takes the whole span from
        the first to the last of them."""
        a = cap.acc[idx[0]:idx[-1] + 1]
        a = a - a.mean()
        n = len(a)
        w = np.hanning(n)
        A = np.fft.rfft(a * w) / (np.sum(w) / 2)
        f = np.fft.rfftfreq(n, 1.0 / cap.fs)
        limit = getattr(cap, "limit_hz", cap.fs * FMAX_FRACTION)
        sel = (f >= SPEC_EDGES[0]) & (f <= limit)
        f = f[sel]
        return f, np.abs(A[sel]) / (2 * np.pi * f) ** 2 * 1000.0

    @staticmethod
    def band_disp_um(f, disp, lo=BAND_HZ[0], hi=BAND_HZ[1]):
        """RMS displacement in the band: line amplitudes -> power (/2),
        corrected for the window's noise bandwidth (a line spreads over
        HANN_ENBW bins of power)."""
        sel = (f >= lo) & (f <= hi)
        return float(np.sqrt(np.sum(disp[sel] ** 2) / 2 / HANN_ENBW))

    @staticmethod
    def binned(f, disp):
        """Mean square line amplitude per log bin (None: no FFT line)."""
        out = []
        for lo, hi in zip(SPEC_EDGES[:-1], SPEC_EDGES[1:]):
            sel = (f >= lo) & (f < hi)
            out.append(float(np.mean(disp[sel] ** 2)) if sel.any() else None)
        return out

    def set_arm(self, arm, arm_tabs):
        """Switch every verified stepper to an arm at a flushed standstill
        (the enable switch is global, so all of them follow the same arm)."""
        pc = self.pc
        if self.lut_act is not None:
            eps = self.luts.get(arm, {})
            pc.idle()
            for n in self.names:
                self.lut_act.apply_offset(n, eps)
        if arm == "off" or arm.startswith("lut:"):
            if pc.enabled:
                pc.set_enabled(False)
            return
        pc.idle()
        if not hasattr(self, "base_prov"):
            self.base_prov = {n: pc.store.provenance[n] for n in self.names}
        for n in self.names:
            prov = self.base_prov[n]
            if arm == "previous" or arm.startswith("file:"):
                # as calibrated: the TRIM gain belongs to the tables in
                # use (tables.trim_key), not to another calibration's
                prov = dict(prov or {}, calibrated=arm, source=arm)
            pc.store.replace(n, arm_tabs[(arm, n)], prov)
        if not pc.enabled:
            pc.set_enabled(True)

    compare = staticmethod(verification_stats.compare)
    pairs = staticmethod(verification_stats.paired_rows)

    def link_kind(self, mcu):
        """(kind, KB/s the link carries) of an MCU from its config section
        and firmware constants: CAN (canbus_uuid), USB (serial over USB, or
        the USB-CAN bridge MCU itself), UART (baud / 10)."""
        # the same lookup as the link guard (configfile.get_status needs
        # an eventtime: without it every MCU came out as UART, #30)
        sec = self.pc.mcu_section(mcu.get_name())
        try:
            consts = mcu.get_constants()
        except Exception:
            consts = {}
        return link_kind(sec, consts)

    def link_report(self, plans, rows):
        """Host->MCU bytes per second that the correction adds, per MCU and
        speed: the median tx_bytes of a stroke with it minus without it,
        over the stroke's cruise time, summed over the measured motors on
        that MCU.  {mcu: {kind, budget_kBs, speeds, kBs, warn_from}}"""
        # Only the off/on pair estimates what enabling correction costs.
        # Reordering the arms or adding a control must not change this.
        if "off" not in self.arms or "on" not in self.arms:
            return {}
        per_mcu, mcus = {}, {}
        for name in self.leaders:
            try:
                mcu = self.motors[name].st.stepper.get_mcu()
                mcu_name = mcu.get_name()
            except Exception:
                continue
            mcus[mcu_name] = mcu
            rates = {}
            for v, delta in plans[name]:
                tx = {}
                for r in rows:
                    if r["stepper"] == name and r["speed"] == v and \
                            r["arm"] in ("off", "on") and \
                            r.get("tx_bytes") is not None:
                        tx.setdefault(r["arm"], []).append(r["tx_bytes"])
                if "off" in tx and "on" in tx and delta > 0:
                    extra = float(np.median(tx["on"]) - np.median(tx["off"]))
                    rates[v] = max(0.0, extra) / (delta / v) / 1000.0
            if rates:
                per_mcu.setdefault(mcu_name, []).append(rates)
        out = {}
        for mcu_name, lst in per_mcu.items():
            speeds = sorted(set.intersection(*[set(r) for r in lst]))
            kbs = [round(sum(r[v] for r in lst), 1) for v in speeds]
            kind, budget = self.link_kind(mcus[mcu_name])
            warn = [v for v, k in zip(speeds, kbs)
                    if budget and k > LINK_WARN * budget]
            out[mcu_name] = {"kind": kind, "budget_kBs": budget,
                             "speeds": speeds, "kBs": kbs,
                             "warn_from": warn[0] if warn else None}
        return out

    def run(self):
        self.check_ready()
        if self.by_moves:
            self.use_moves()
        plans, arm_tabs = self.prepare()
        rows, spec = self.measure_arms(plans, arm_tabs)
        self.check_stop()
        self.finish(plans, rows, spec)

    def use_moves(self):
        """MOVES=1: the X and Y moves of a joint calibration replace the
        motors (keys "move X", "move Y"); each is measured against its
        reference motor's angle, every turning motor with its own tables."""
        from .joint_calibrate import plan_moves
        tests = plan_moves(self, {"axes"}, 1, list(self.pc.harmonics))
        motors = {}
        for t in tests:
            m = t["m"]
            key = "move " + t["name"]
            m.center = t["center"]
            m.members = [s for s, _ in t["turning"]]
            m.label = "%s (%s)" % (key, ", ".join(
                "%s%s" % (s, "" if sense > 0 else " reversed")
                for s, sense in t["turning"]))
            motors[key] = m
            self.moves[key] = [[s, sense] for s, sense in t["turning"]]
            self.info("verify %s" % m.label)
        self.motors = motors
        self.leaders = list(motors)

    def prepare(self):
        """Checks and plan: ({stepper: [(speed, delta)]}, {(arm, stepper):
        tables or None})."""
        pc = self.pc
        pc.check_profile()
        arms = self.arms
        for n in self.names:
            if not pc.store.has(n):
                raise self.gcmd.error("%s has no calibration to verify "
                                      "(use STEPPER=)" % n)
            if not pc.admitted(n):
                raise self.gcmd.error(
                    "%s: profile does not match the driver setup (%s) - "
                    "recalibrate or PHASE_CORRECTION_ENABLE FORCE=1 first"
                    % (n, pc.group_problem_text(n)))
            if pc.steppers[n].reference() is None:
                raise self.gcmd.error("%s: no valid electrical angle" % n)
        arm_tabs = {(a, n): self.arm_tables(a, n)
                    for a in arms for n in self.names}
        for (a, n), t in arm_tabs.items():
            if t is not None:
                try:
                    profiles.check_limits(t, pc.harmonics, "%s %s" % (a, n))
                except profiles.ProfileError as e:
                    raise self.gcmd.error(str(e))
        if self.luts:
            if any(len(g) > 1 for g in self.groups):
                raise self.gcmd.error("ARMS lut: not supported with motor "
                                      "groups yet")
            for n in self.names:
                why = capabilities(pc.steppers[n]).get("lut_static")
                if why is not True:
                    raise self.gcmd.error("ARMS lut: %s: %s" % (n, why))
            self.lut_act = LutActuator(pc, self.names)
            for n in self.names:
                for arm, eps in self.luts.items():
                    try:
                        mslut.table(eps)
                    except ValueError as e:
                        raise self.gcmd.error("ARMS %s: %s" % (arm, e))
        plans = {n: self.speeds_for(
            self.motors[n], self.sweep_speeds(self.motors[n])
            if self.sweep else self.given_speeds, VER_FE)
            for n in self.leaders}
        if getattr(self, "add_midpoints", False):
            for name, plan in plans.items():
                self.midpoints[name] = self.insert_midpoints(self.motors[name], plan)
            if not any(self.midpoints.values()):
                raise self.gcmd.error("MIDPOINTS=1 needs two usable speeds "
                                      "with room for a midpoint")
        return plans, arm_tabs

    def insert_midpoints(self, motor, plan):
        """Expand only the already admitted range. Plan every extra stroke."""
        added = []
        for (lo, _), (hi, _) in zip(plan, plan[1:]):
            speed = lo + (hi - lo) / 2.
            if not lo < speed < hi:
                raise self.gcmd.error("MIDPOINTS: speeds too close together")
            delta, why = self.plan(motor, speed)
            if delta is None:
                self.info("%s: skipping midpoint %g mm/s - %s"
                          % (motor.name, speed, why))
            else:
                added.append((speed, delta))
        plan.extend(added)
        plan.sort()
        self.info("%s: added %d midpoints, %d speeds total"
                  % (motor.name, len(added), len(plan)))
        return [v for v, _ in added]

    def measure_arms(self, plans, arm_tabs):
        """All runs, arms and cells in random order; the tables and the
        on/off state are restored afterwards.  -> (rows, spectrum sums)"""
        pc = self.pc
        arms, ref = self.arms, self.arms[0]
        was_enabled = pc.enabled
        saved = pc.store.snapshot(self.names)
        rng = random.Random()
        rows = []
        n_runs = sum(len(p) for p in plans.values()) * 2 * len(arms) \
            * self.repeats
        self.info("phase correction verification: arms %s (vs %s), %d runs, "
                  "about %.0f min" % (", ".join(arms[1:]), ref, n_runs,
                                      n_runs * VER_SEC_PER_RUN / 60.0))
        spec = {}    # (name, speed, arm) -> (sums, counts) per bin
        self.progress_start("verification", n_runs)
        ok = False
        try:
            self.begin()
            for name in self.leaders:
                m = self.motors[name]
                self.enter(m)
                # every configured harmonic is measured; the motor's own
                # (harmonics_<stepper>) are what "motor vibration" counts
                hs = list(pc.harmonics)
                mine = self.motor_hs(name)
                for rep in range(self.repeats):
                    # speeds and arms in random order; within an arm the
                    # + and - stroke back to back (each stroke starts where
                    # the previous one ended, no travel back), the first
                    # direction random per speed
                    cells = list(plans[name])
                    rng.shuffle(cells)
                    for v, delta in cells:
                        order = list(arms)
                        rng.shuffle(order)
                        dirs = [1, -1] if rng.random() < 0.5 else [-1, 1]
                        for arm, sgn in [(a, d) for a in order for d in dirs]:
                            self.set_arm(arm, arm_tabs)
                            on = arm != "off"
                            self.progress(name, v, sgn, on=on, arm=arm,
                                          repeat=rep + 1,
                                          repeats=self.repeats,
                                          speeds=[p[0] for p in
                                                  plans[name]])
                            cap = self.cruise(m, v, sgn, delta, tag={
                                "arm": arm, "rep": rep})
                            # the axes check needs a motor alone
                            z, nz, idx = self.lockin(
                                m, cap, v, hs,
                                axes=arm == "off" and not self.by_moves)
                            dh = {h: (displacement_um(z[h], h, v, m.period)
                                      if m.measurable(h, v) else 0.0)
                                  for h in hs}
                            f, disp = self.disp_spectrum(cap, idx)
                            row = {
                                "stepper": name, "rep": rep, "speed": v,
                                "dir": sgn, "arm": arm,
                                "disp_h": dh,
                                # the lock-in noise between the harmonics
                                # as displacement at each harmonic
                                "noise_h": {h: round(displacement_um(
                                    nz, h, v, m.period), 4)
                                    for h in hs if m.measurable(h, v)},
                                # complex lock-in (acceleration, leader's
                                # angle): tells a changed motor error from
                                # a changed mechanical response afterwards
                                "z_h": {h: [round(z[h].real, 6),
                                            round(z[h].imag, 6)]
                                        for h in hs if m.measurable(h, v)},
                                "disp_harm": math.sqrt(sum(
                                    x * x for h, x in dh.items()
                                    if h in mine)),
                                "disp_band": self.band_disp_um(f, disp),
                                "band_hz": [BAND_HZ[0], round(min(
                                    BAND_HZ[1], cap.fs * FMAX_FRACTION), 1)],
                                # harmonics above the accelerometer's band:
                                # stored as 0 in disp_h, not measured
                                "out_of_band": [h for h in hs
                                                if not m.measurable(h, v)],
                                "tx_bytes": cap.tx_bytes,
                                # [lowest, median] CS_ACTUAL in the cruise
                                "cs_actual": cap.cs_scale,
                                # [stealth reads, reads] in the cruise
                                "stealth": getattr(cap, "stealth", None)}
                            if getattr(self, "trial_arms", None):
                                # Same print-time clock for OFF and file
                                # arms. A mic recording needs its own sync.
                                row["trial_cruise"] = [float(cap.t[idx[0]]),
                                                       float(cap.t[idx[-1]])]
                                row["period_mm"] = float(m.period)
                            if (arm, name) in getattr(self, "trial_arms", ()):
                                # Nominal table values, before runtime gain
                                # and step compression. Keep unmeasured
                                # orders visible via out_of_band.
                                row["trial_coefficients"] = trial_coefficients(
                                    arm_tabs[arm, name], sgn, mine, v, m.period)
                            if len(mine) < len(hs):
                                # with the harmonics this motor leaves
                                # uncorrected: the same yardstick as a
                                # motor (or a config) that corrects them
                                row["disp_harm_all"] = math.sqrt(sum(
                                    x * x for x in dh.values()))
                            rows.append(row)
                            sums, cnt = spec.setdefault(
                                (name, v, arm),
                                ([0.0] * (len(SPEC_EDGES) - 1),
                                 [0] * (len(SPEC_EDGES) - 1)))
                            for i, x in enumerate(self.binned(f, disp)):
                                if x is not None:
                                    sums[i] += x
                                    cnt[i] += 1
                            self.progress_step({
                                "m": "ver", "s": name, "v": v, "d": sgn,
                                "on": on, "arm": arm, "r": rep,
                                "harm": round(row["disp_harm"], 3),
                                "band": round(row["disp_band"], 3)})
                    self.info("%s repeat %d/%d done" % (m.label, rep + 1,
                                                        self.repeats))
                if self.lut_act is not None:
                    # the original table, live before the printer is used
                    pc.idle()
                    for n in m.members:
                        if n in self.names:
                            self.lut_act.restore(n)
                    self.reseed_restored(m)
            ok = True
        finally:
            def restore():
                for n in self.names:
                    if self.lut_act is not None:
                        try:
                            self.lut_act.restore(n)
                        except Exception:
                            logging.exception("phase_correction: restore "
                                              "MSLUT %s", n)
                            pc.fatal("could not restore the microstep table "
                                     "of %s after verification - restart "
                                     "Klipper" % n)
                    try:
                        pc.store.restore({n: saved[n]})
                    except Exception:
                        logging.exception("phase_correction: restore %s", n)
                        pc.fatal("could not restore the tables of %s after "
                                 "verification - restart Klipper" % n)
            self.cleanup([pc.idle, restore,
                          lambda: pc.set_enabled(was_enabled), self.end], ok)
        return rows, spec

    def _paired_rows(self, rows):
        """Mark disturbed strokes in place and omit their pairs from statistics."""
        pc, arms = self.pc, self.arms
        dist_out, drop = {}, set()
        for name in self.leaders:
            dist = disturbed(rows, name, list(pc.harmonics))
            if not dist:
                continue
            keys, kept = drop_keys(dist, self.repeats)
            drop |= {(name,) + k for k in keys}
            for r in rows:
                for rep_, v, sgn, arm, h in dist:
                    if r["stepper"] == name and (r["rep"], r["speed"], r["dir"],
                                                 r["arm"]) == (rep_, v, sgn, arm):
                        r["disturbed"] = h
            count = {a: sum(1 for d in dist if d[3] == a) for a in arms}
            dist_out[name] = {"strokes": [list(d) for d in dist],
                              "kept_speeds": kept, "per_arm": count}
        srows = [r for r in rows if (r["stepper"], r["rep"], r["speed"],
                                     r["dir"]) not in drop]
        return srows, dist_out

    def _comparisons(self, plans, srows):
        pc = self.pc
        arms, ref = self.arms, self.arms[0]
        by_arm = {}       # every arm vs ref
        for name in self.leaders:
            speeds = [v for v, _ in plans[name]]
            for arm in arms[1:]:
                res = {metric: self.compare(srows, name, speeds, metric,
                                            ref, arm)
                       for metric in ("disp_harm", "disp_band")}
                mine = self.motor_hs(name)
                left = [h for h in pc.harmonics if h not in mine]
                if left and all("disp_harm_all" in r for r in srows
                                if r["stepper"] == name):
                    res["disp_harm_all"] = self.compare(
                        srows, name, speeds, "disp_harm_all", ref, arm)
                by_arm.setdefault(arm, {})[name] = res
        return by_arm

    def _spectra(self, plans, spec):
        pc, arms = self.pc, self.arms
        spectra = {}
        for name in self.leaders:
            speeds = [v for v, _ in plans[name]]
            per_arm = {}
            for arm in arms:
                per_arm[arm] = []
                for v in speeds:
                    sums, cnt = spec.get((name, v, arm), ([], []))
                    per_arm[arm].append(
                        [round(math.sqrt(x / c), 5) if c else None
                         for x, c in zip(sums, cnt)])
            spectra[name] = {
                "edges": [round(float(e), 2) for e in SPEC_EDGES],
                "speeds": speeds, "period_mm": self.motors[name].period,
                "harmonics": list(pc.harmonics),
                "arms": per_arm}
        return spectra

    def _report(self, plans, rows, spec):
        """Build the report without formatting console or prompt text."""
        arms, ref = self.arms, self.arms[0]
        common = verification_stats.common_band(
            rows, {n: self.motor_hs(n) for n in self.leaders})
        srows, dist_out = self._paired_rows(rows)
        by_arm = self._comparisons(plans, srows)
        unread, worse, sweep = {}, {}, {}
        for name in self.leaders:
            speeds = [v for v, _ in plans[name]]
            hs = self.motor_hs(name)
            u = unreadable(srows, name, speeds, hs, ref)
            if u:
                unread[name] = u
            for arm in arms[1:]:
                w = worse_harmonics(srows, name, speeds, hs, ref, arm)
                if w:
                    worse.setdefault(arm, {})[name] = w
            if self.sweep:
                cur = sweep_curves(rows, name, speeds, hs, arms)
                cur["knots"] = self.knots_of(name)
                sweep[name] = cur
        link = self.link_report(plans, rows)
        spectra = self._spectra(plans, spec)
        report = {
            "rows": rows, "spectra": spectra,
            "groups": {n: self.motors[n].members for n in self.leaders
                       if len(self.motors[n].members) > 1},
            "where": {n: self.motors[n].where() for n in self.leaders
                      if self.motors[n].where()},
            "moves": self.moves or None,
            # per measured motor: the harmonics "disp_harm" counts
            # (harmonics_<stepper>; rows: "disp_harm_all" with the rest)
            "motor_harmonics": {n: self.motor_hs(n)
                                for n in self.leaders},
            "repeats": self.repeats, "arms": arms, "reference": ref,
            "sweep": sweep or None,
            "worse": worse or None,
            "unreadable": unread or None,
            "disturbed": dist_out or None,
            "link": link or None,
            "by_arm": by_arm}
        if getattr(self, "add_midpoints", False):
            report["midpoints"] = self.midpoints
        if common:
            report["mixed_band"] = common
        if arms == ["off", "on", "previous"]:
            # Pair within the same speed, direction and repeat. Intervals
            # against OFF cannot tell us which of two profiles is better.
            report["previous_saved"] = self._backup[0].get("saved")
            report["current_vs_previous"] = {
                n: self.compare(srows, n, [v for v, _ in plans[n]],
                                "disp_harm", "previous", "on")
                for n in self.leaders}
        if not self.sweep:
            for name in self.leaders:
                speeds = [v for v, _ in plans[name]]
                comparisons = [(ref, arm, by_arm[arm][name]["disp_harm"])
                               for arm in arms[1:]]
                if "current_vs_previous" in report:
                    comparisons.append(("previous", "on",
                                        report["current_vs_previous"][name]))
                for baseline, arm, result in comparisons:
                    result["evidence"] = verification_stats.evidence(
                        rows, name, speeds, self.motor_hs(name), baseline,
                        arm, self.repeats, NOISE_SNR)
        return report

    def _disturbance_lines(self, report):
        arms, ref = self.arms, self.arms[0]
        rows = report["rows"]
        lines = []
        for name, result in (report["disturbed"] or {}).items():
            dist = result["strokes"]
            count = result["per_arm"]
            kept = result["kept_speeds"]
            dropped = any(d[1] not in kept for d in dist)
            n_all = sum(1 for r in rows if r["stepper"] == name)
            lines.append(
                "%s: %d of %d strokes disturbed (%s far above the other "
                "repeats, the other harmonics normal: a bump or sway, not the "
                "motor; %s)%s" % (
                    self.motors[name].label, len(dist), n_all,
                    ", ".join(sorted({"H%d" % d[4] for d in dist})),
                    ", ".join("%s %d" % (a, count[a]) for a in arms),
                    "; left out of the comparison with their pairs"
                    if dropped else "") + (
                    "; not left out at %s mm/s (too many there: run again)"
                    % ", ".join("%g" % v for v in kept) if kept else ""))
            for arm in arms[1:]:
                if count[arm] >= 3 and count[arm] > 2 * count[ref]:
                    lines.append(
                        "WARNING %s: more disturbed strokes with %s (%d) "
                        "than %s (%d): possibly the correction itself; run "
                        "the verification again" % (
                            self.motors[name].label, arm, count[arm], ref,
                            count[ref]))
        return lines

    @staticmethod
    def _evidence_lines(result):
        evidence = result.get("evidence")
        if not evidence:
            return []
        lines = []
        counts = [sum(e["status"] == key for e in evidence)
                  for key in ("improved", "inconclusive", "regression")]
        lines.append("  Speed/direction checks: %d improved, "
                     "%d inconclusive, %d regression" % tuple(counts))
        for key in ("regression", "inconclusive"):
            hits = ["%g%s" % (e["speed"], "+" if e["direction"] > 0
                              else "-") for e in evidence
                    if e["status"] == key]
            if hits:
                lines.append("  %s (mm/s, direction): %s" %
                             (key.capitalize(), ", ".join(hits)))
        return lines

    def _comparison_lines(self, plans, by_arm):
        pc = self.pc
        arms, ref = self.arms, self.arms[0]

        def pct(x):
            return "%+.0f%%" % (100 * x) if x is not None else "n/a"
        lines = []
        for name in self.leaders:
            speeds = [v for v, _ in plans[name]]
            for arm in arms[1:]:
                res = by_arm[arm][name]
                mine = self.motor_hs(name)
                left = [h for h in pc.harmonics if h not in mine]
                head = "%s: %s" % (self.motors[name].label,
                                   "" if arms == ["off", "on"]
                                   else "%s vs %s: " % (arm, ref))
                th, tb = res["disp_harm"]["total"], res["disp_band"]["total"]
                if th["change"] is not None and "worst" in res["disp_harm"]:
                    w, bst = res["disp_harm"]["worst"], res["disp_harm"]["best"]
                    lines.append(
                        "%smotor vibration %s (average over %g-%g mm/s "
                        "%.2f -> %.2f um; per speed %s .. %s, weakest %g "
                        "mm/s; typical speed %s), all vibration >=20 Hz %s"
                        % (head, pct(th["change"]), speeds[0], speeds[-1],
                           th["off_um"], th["on_um"], pct(w["change"]),
                           pct(bst["change"]), w["speed"],
                           pct(res["disp_harm"]["overall"]),
                           pct(tb["change"])))
                    ta = res.get("disp_harm_all", {}).get("total")
                    if ta and ta["change"] is not None:
                        # not hidden: a list without a harmonic must not
                        # look better only because it counts less
                        lines.append(
                            "  counts %s (this motor's harmonics); with %s, "
                            "not corrected on it: %s (%.2f -> %.2f um)" % (
                                ", ".join("H%d" % h for h in mine),
                                ", ".join("H%d" % h for h in left),
                                pct(ta["change"]), ta["off_um"],
                                ta["on_um"]))
                    if arms == ["off", "on"]:
                        pc.prompt_lines.append(
                            "%s: motor vibration %s, all vibration %s"
                            % (self.motors[name].label, pct(th["change"]),
                               pct(tb["change"])))
                else:
                    lines.append("%sno valid pairs" % head)
                lines.extend(self._evidence_lines(res["disp_harm"]))
                for c in ([] if self.sweep else res["disp_harm"]["cells"]):
                    if c["change"] is None:
                        lines.append("  %g mm/s: no valid pairs"
                                     % c["speed"])
                        continue
                    lines.append("  %g mm/s: %.2f -> %.2f um (%s [%s, %s])"
                                 % (c["speed"], c["off_um"], c["on_um"],
                                    pct(c["change"]), pct(c["ci"][0]),
                                    pct(c["ci"][1])))
        return lines

    def _warning_lines(self, plans, report):
        pc = self.pc
        arms, ref = self.arms, self.arms[0]
        lines = []
        for item in report.get("mixed_band", []):
            lines.append("%s at %g mm/s omitted %s from harmonic totals "
                         "because sensor bandwidth varied between strokes."
                         % (item["stepper"], item["speed"], ", ".join(
                             "H%d" % h for h in item["excluded"])))
        cal_range, outside = {}, {}
        for name in self.leaders:
            if not self.sweep:
                # MOVES=1: "move X" is no stepper of the table store
                k = self.knots_of(name)
                rng = (k[0], k[-1]) if k else None
                if rng:
                    cal_range[name] = rng
                    out = outside_range([v for v, _ in plans[name]], rng)
                    if out:
                        outside[name] = out
                        lines.append(
                            "WARNING %s: %d of %d speeds (%s mm/s) are "
                            "outside the calibrated speeds %g-%g mm/s: "
                            "this checks the held or faded values there, "
                            "not the calibration. Calibrate the speeds you "
                            "verify in one run." % (
                                self.motors[name].label, len(out),
                                len(plans[name]),
                                ", ".join("%g" % v for v in out),
                                rng[0], rng[1]))
        for name, u in (report["unreadable"] or {}).items():
            byh = {}
            for c in u:
                byh.setdefault(c["h"], []).append(c["speed"])
            lines.append(
                "%s: below the accelerometer's noise, these readings say "
                "little either way: %s" % (
                    self.motors[name].label, "; ".join(
                        "H%d at %s mm/s" % (h, ", ".join("%g" % v for v in vs))
                        for h, vs in sorted(byh.items()))))
        worse = report["worse"] or {}
        for name in self.leaders:
            for arm in arms[1:]:
                w = worse.get(arm, {}).get(name)
                if not w:
                    continue
                byh = {}
                for c in w:
                    byh.setdefault(c["h"], []).append(c)
                far = set(outside.get(name, ()))
                why = ("- outside the calibrated speeds %g-%g mm/s: "
                       "calibrate these speeds" % cal_range[name]
                       if far and all(c["speed"] in far for c in w) else
                       "- the motor's error changed since the calibration "
                       "(after a restart or homing on some printers; "
                       "docs/troubleshooting.md). Check again after a "
                       "restart, then recalibrate this motor")
                if arm == "previous":
                    # The range above and any advice to recalibrate concern
                    # the active tables, not a backup with its own speeds.
                    why = "- this warning applies only to the previous profile"
                lines.append(
                    "WARNING %s: the correction (%s) makes %s worse than %s "
                    "%s."
                    % (self.motors[name].label, arm, "; ".join(
                        "H%d at %s%s" % (h, ", ".join(
                            "%g mm/s %.2f -> %.2f um" % (
                                c["speed"], c["ref_um"], c["arm_um"])
                            for c in sorted(cs, key=lambda c: c["ref_um"]
                                            - c["arm_um"])[:4]),
                            " and %d more speeds" % (len(cs) - 4)
                            if len(cs) > 4 else "")
                        for h, cs in sorted(byh.items())), ref, why))
                pc.prompt_lines.append(
                    "WARNING %s: %s makes %s worse at some speeds "
                    "- see the console" % (
                        self.motors[name].label,
                        "the previous profile" if arm == "previous" else
                        "the current profile" if arm == "on" else arm,
                        ", ".join("H%d" % h for h in sorted(byh))))
        return lines

    def _sweep_lines(self, plans, sweep):
        arms, ref = self.arms, self.arms[0]
        lines = []
        for name, cur in sweep.items():
            speeds = [v for v, _ in plans[name]]
            top = top_residuals(cur, ref, arms[1])
            lines.append("%s sweep %g-%g mm/s, %d speeds: largest "
                         "residuals (%s) %s" % (
                             self.motors[name].label, speeds[0],
                             speeds[-1], len(speeds), arms[1],
                             "; ".join(
                                 "%g mm/s H%d %.2f um (%s %.2f)%s" % (
                                     t["speed"], t["h"], t["on"], ref,
                                     t["off"], ", between calibration "
                                     "speeds %g and %g" % t["between"]
                                     if t["between"] else "")
                                 for t in top) or "none"))
        return lines

    def _link_lines(self, link):
        pc = self.pc
        lines = []
        for mcu_name, lk in sorted(link.items()):
            pts = ", ".join("%g KB/s at %g mm/s" % (k, v) for v, k in
                            zip(lk["speeds"], lk["kBs"]) if k is not None)
            if not pts:
                continue
            cap = ("%s, about %g KB/s" % (lk["kind"], lk["budget_kBs"])
                   if lk["budget_kBs"] else lk["kind"])
            lines.append("link to MCU '%s' (%s): the correction adds %s (all "
                         "its corrected motors turning)" % (mcu_name, cap, pts))
            if lk["warn_from"] is not None:
                lines.append(
                    "WARNING link to MCU '%s' (%s): from about %g mm/s the "
                    "corrected step data needs more than %d%% of what the "
                    "link carries (measured at compression_error). While "
                    "printing, the link guard coarsens the compression "
                    "there instead of a 'Timer too close' shutdown, which "
                    "keeps less of the correction at those speeds; "
                    "docs/hardware.md (link budget)"
                    % (mcu_name, lk["kind"], lk["warn_from"],
                       100 * LINK_WARN))
                pc.prompt_lines.append(
                    "WARNING: the step data to MCU '%s' gets close to what "
                    "its %s link carries from about %g mm/s - see the console"
                    % (mcu_name, lk["kind"], lk["warn_from"]))
        return lines

    def finish(self, plans, rows, spec):
        """Summarize the same comparisons we save in the JSON report."""
        report = self._report(plans, rows, spec)
        lines = self._disturbance_lines(report)
        lines.extend(self._comparison_lines(plans, report["by_arm"]))
        for name, result in report.get("current_vs_previous", {}).items():
            total = result["total"]
            lo, hi = total["ci"]
            text = ("%.1f%% (95%% CI %.1f%% to %.1f%%)" % (
                100 * total["change"], 100 * lo, 100 * hi)
                if lo is not None and hi is not None else "insufficient repeats")
            disturbed = (report.get("disturbed") or {}).get(name, {})
            if disturbed.get("kept_speeds"):
                text = "disturbed strokes retained, repeat the comparison"
            self.pc.prompt_lines.append(
                "%s: current vs previous %s" % (name, text))
            lines.append("%s: current vs previous %s. Negative is lower "
                         "motor vibration with current tables." % (name, text))
            lines.extend(self._evidence_lines(result))
        lines.extend(self._warning_lines(plans, report))
        lines.extend(self._sweep_lines(plans, report["sweep"] or {}))
        lines.extend(self._link_lines(report["link"] or {}))
        try:
            path = self.write_json("verify", report)
            diagnostics.record_verification(self.pc, report)
            lines.append("report %s (+ .png)" % path)
        except self.printer.command_error as e:
            lines.append("report NOT WRITTEN (%s)" % e)
        for note in (self.current_note(), self.mode_note(),
                     self.driver_note(),
                     self.axes_note()):
            if note:
                lines.append(note)
        self.info("\n".join(lines))


def sweep_curves(rows, name, speeds, hs, arms):
    """Mean displacement (um) per harmonic, speed and arm over directions
    and repeats: {"speeds", "harmonics", "arms": {arm: {"h": [um or
    None]}}}."""
    acc = {}
    for r in rows:
        if r["stepper"] != name:
            continue
        for h in hs:
            if h in r.get("out_of_band", ()):
                continue
            x = r["disp_h"].get(h, r["disp_h"].get(str(h)))
            if x is not None:
                acc.setdefault((r["arm"], h, r["speed"]), []).append(x)
    out = {"speeds": list(speeds), "harmonics": list(hs), "arms": {}}
    for arm in arms:
        out["arms"][arm] = {
            str(h): [round(sum(v) / len(v), 4) if v else None
                     for v in (acc.get((arm, h, s), []) for s in speeds)]
            for h in hs}
    return out


def disturbed(rows, name, hs):
    """Disturbed strokes of one motor (see DIST_FACTOR): [(rep, speed,
    dir, arm, h)].  The same test for every arm."""
    def val(r, key, h):
        d = r.get(key) or {}
        x = d.get(h, d.get(str(h)))
        return None if x is None else float(x)
    groups = {}
    for r in rows:
        if r["stepper"] == name:
            groups.setdefault((r["speed"], r["dir"], r["arm"]), []).append(r)
    out = []
    for (v, sgn, arm), g in sorted(groups.items(), key=lambda kv: (
            kv[0][0], kv[0][1], str(kv[0][2]))):
        if len(g) < DIST_MIN_REPEATS:
            continue
        med = {}
        for h in hs:
            xs = [val(r, "disp_h", h) for r in g
                  if h not in r.get("out_of_band", ())]
            xs = [x for x in xs if x is not None]
            if len(xs) >= DIST_MIN_REPEATS:
                med[h] = float(np.median(xs))
        for r in sorted(g, key=lambda r: r["rep"]):
            hits = []
            for h, m in med.items():
                x = val(r, "disp_h", h)
                nz = val(r, "noise_h", h) or 0.0
                if x is not None and x > DIST_FACTOR * max(m, nz) and \
                        x - m > DIST_MIN_UM:
                    hits.append(h)
            if len(hits) != 1:
                continue
            h = hits[0]
            calm = True
            for o, mo in med.items():
                x = val(r, "disp_h", o)
                if o != h and x is not None and \
                        x > DIST_OTHERS * max(mo, val(r, "noise_h", o) or 0.0):
                    calm = False
            if calm:
                out.append((r["rep"], v, sgn, arm, h))
    return out


def drop_keys(dist, repeats):
    """(rep, speed, dir) keys to leave out, and the speeds where too many
    strokes were disturbed to leave them out."""
    by_v = {}
    for rep, v, sgn, arm, h in dist:
        by_v.setdefault(v, set()).add((rep, sgn))
    keys, kept = set(), []
    for v, ks in sorted(by_v.items()):
        if len(ks) <= DIST_MAX_SHARE * 2 * repeats:
            keys |= {(rep, v, sgn) for rep, sgn in ks}
        else:
            kept.append(v)
    return keys, kept


# A verification speed below half the lowest calibration point or above
# the default fade-out end (1.25x the highest) tests no calibrated value.
OUTSIDE_LOW = 0.5
OUTSIDE_HIGH = 1.25


def calibrated_range(tables):
    """(lowest, highest) speed with a non-zero correction, or None."""
    k = table_knots(tables)
    return (k[0], k[-1]) if k else None


def trial_coefficients(tables, sgn, orders, speed, period):
    """Nominal coefficients including the upper fade, before compression."""
    # A file can include a motor with no eligible extensions. In this
    # case the shared default high-speed envelope is still significant.
    top = max((pts[-1][0] for group in tables.values()
               for pts in group.values() if pts), default=0.)
    u = min(1., max(0., (speed/top-1.05)/.2)) if top else 1.
    gain = 1.-u*u*(3.-2.*u)
    out = {}
    for h in orders:
        c = gain*models.lookup(tables[int(sgn > 0)][h], speed)
        out[h] = {"hz": round(h*speed/period, 3),
                  "c": [round(c.real, 9), round(c.imag, 9)]}
    return out


def outside_range(speeds, rng):
    """The speeds far outside the calibrated range, when they are at
    least a third of the plan (a few slow speeds below a default
    calibration are normal)."""
    lo, hi = rng
    out = [v for v in speeds
           if v < OUTSIDE_LOW * lo - 1e-6 or v > OUTSIDE_HIGH * hi + 1e-6]
    return out if out and 3 * len(out) >= len(speeds) else []


def table_knots(tables):
    """Speeds of the calibration points in these tables (any direction or
    harmonic with a non-zero correction)."""
    out = set()
    for per_h in tables.values():
        for pts in per_h.values():
            for p in pts or ():
                if p[1] > 0:
                    out.add(round(float(p[0]), 2))
    return sorted(out)


def cell_values(rows, name, v, h, arms, key="disp_h"):
    """{arm: [um]} of one speed and harmonic over repeats and directions
    (key "noise_h": the noise; missing in reports before 0.13.1)."""
    vals = {}
    for r in rows:
        if r["stepper"] != name or r["speed"] != v or \
                r["arm"] not in arms or h in r.get("out_of_band", ()):
            continue
        d = r.get(key) or {}
        x = d.get(h, d.get(str(h)))
        if x is not None:
            vals.setdefault(r["arm"], []).append(float(x))
    return vals


def unreadable(rows, name, speeds, hs, ref):
    """(speed, harmonic) cells where the reference arm is below NOISE_SNR
    x the noise: there neither an improvement nor a worsening is real."""
    out = []
    for v in speeds:
        for h in hs:
            noise = [x for xs in cell_values(rows, name, v, h, (ref,),
                                             "noise_h").values() for x in xs]
            a = cell_values(rows, name, v, h, (ref,)).get(ref, [])
            if not noise or not a:
                continue
            nm, am = sum(noise) / len(noise), sum(a) / len(a)
            if am < NOISE_SNR * nm:
                out.append({"speed": v, "h": h, "ref_um": round(am, 3),
                            "noise_um": round(nm, 3)})
    return out


def worse_harmonics(rows, name, speeds, hs, ref, arm):
    """(speed, harmonic) cells where arm is clearly above ref: the mean
    over repeats and directions above WORSE_RATIO x ref, by more than
    WORSE_MIN_UM and two standard errors of the difference.  A correction
    that raises a harmonic no longer matches the motor's error."""
    out = []
    for v in speeds:
        for h in hs:
            vals = {}
            for r in rows:
                if r["stepper"] != name or r["speed"] != v or \
                        r["arm"] not in (ref, arm) or \
                        h in r.get("out_of_band", ()):
                    continue
                x = r["disp_h"].get(h, r["disp_h"].get(str(h)))
                if x is not None:
                    vals.setdefault(r["arm"], []).append(float(x))
            a, b = vals.get(ref, []), vals.get(arm, [])
            if len(a) < 2 or len(b) < 2:
                continue
            ma, mb = sum(a) / len(a), sum(b) / len(b)
            va = sum((x - ma) ** 2 for x in a) / (len(a) - 1)
            vb = sum((x - mb) ** 2 for x in b) / (len(b) - 1)
            se = math.sqrt(va / len(a) + vb / len(b))
            if mb > WORSE_RATIO * ma and mb - ma > max(WORSE_MIN_UM,
                                                       2.0 * se):
                out.append({"speed": v, "h": h, "ref_um": round(ma, 3),
                            "arm_um": round(mb, 3)})
    return out


def top_residuals(cur, ref, arm, n=SWEEP_TOP):
    """The n largest residuals of arm (speed, harmonic), each a local
    maximum along speed, with ref's value and the calibration speeds
    around it."""
    speeds, knots = cur["speeds"], cur.get("knots") or []
    cand = []
    for h in cur["harmonics"]:
        on = cur["arms"][arm][str(h)]
        off = cur["arms"][ref][str(h)]
        for i, y in enumerate(on):
            if y is None:
                continue
            left = on[i - 1] if i > 0 else None
            right = on[i + 1] if i + 1 < len(on) else None
            if (left is not None and left > y) or \
                    (right is not None and right > y):
                continue
            v = speeds[i]
            lo = [k for k in knots if k <= v]
            hi = [k for k in knots if k >= v]
            between = None
            if lo and hi and v not in knots:
                between = (lo[-1], hi[0])
            cand.append({"speed": v, "h": h, "on": y,
                         "off": off[i] if off[i] is not None else
                         float("nan"), "between": between})
    cand.sort(key=lambda c: -c["on"])
    return cand[:n]
