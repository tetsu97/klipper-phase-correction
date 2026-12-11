# Joint calibration (experimental): PHASE_CORRECTION_CALIBRATE JOINT=1
#
# Instead of one motor at a time, the corrections of all configured motors
# are solved together from several kinds of moves at each speed (joint.py):
#   diag  - along each motor's own direction (on CoreXY one belt turns;
#           AWD partners of that belt turn with it)
#   axes  - along X and along Y (on CoreXY both belts turn, in the same or
#           the opposite sense), optionally at a second position of the
#           other axis that shifts the phase between the motors
# Every turning motor is probed on its own while the others hold their
# corrections; all three accelerometer axes are read.  The solution is
# measured before it is kept, per speed and harmonic.
#
# Same motion primitives and limits as the standard calibration (plan,
# cruise around the calibration centre, the machine's velocity and accel
# limits); a move whose motors would not all run at the calibrated motor
# speed is left out.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
import math
import time

import numpy as np

from . import joint, models, profiles
from .calibrate import CAP, PROBE_MAG, Calibration, probe_sign
from .measure import Motor, displacement_um
from .speeds import CAL_FE

RUN_SEC = 3.0           # rough time of one cruise incl. positioning
# a candidate is kept for a harmonic when the sum over all moves improves
# and no single move/direction gets worse than this (ratio + noise)
WORSE_RATIO = 1.25
WORSE_NOISE = 2.0
# ... and only when the sum improves by at least this fraction: at
# mechanical resonances the response is not repeatable, and a marginal
# point measured better than the held state can be worse than the
# interpolation between its neighbours (Phoenix IDEX, 6 motors: H2 at
# 64 and 100 mm/s, joint check -22 / -34 %, verification worse than the
# profile that had no point there)
MIN_GAIN = 0.3
# after all speeds, a point whose harmonic improved by less than this
# against no correction is measured once more against the table without
# it (what the runtime interpolates from the other speeds); the point is
# dropped when the interpolation is not worse
INTERP_CHECK_GAIN = 0.6
SPEED_TOL = 0.02        # motors of a move must run at the same speed


def _unit(x, y):
    n = math.hypot(x, y)
    return (x / n, y / n)


def second_offset(rows, sense, axis, period, hs):
    """Shift (mm) of the second position along 'axis' for a move whose
    turning motors are sense [(stepper, +-1)].  Moving the centre by d
    changes the phase between motors n and m (in the move's common angle)
    by h * 2 pi * (s_n row_n - s_m row_m)[axis] * d / period; the two
    positions separate them best when that difference stays far from 0 and
    2 pi for every harmonic.  -> the smallest d that maximises the worst
    harmonic's |sin(diff / 2)| (P/6 for CoreXY / the hybrid with H1, H2,
    H4, H8: 120 deg at each)."""
    k = [s * rows[n][axis] for n, s in sense]
    spread = max(k) - min(k)
    if spread < 1e-9:
        return None
    best, out = -1.0, None
    for j in range(1, 97):              # d in (0, P/2]
        d = period * j / 192.0
        score = min(abs(math.sin(math.pi * h * spread * d / period))
                    for h in hs)
        if score > best + 1e-9:
            best, out = score, d
    return out


def plan_moves(r, kinds, positions, hs):
    """The moves of a joint calibration / move verification for Runner r
    (after check_ready): [{name, m (Motor along the move, reference
    angle), turning [(stepper, sense)], center, diag}].
      diag: along each motor's own direction, for motors that turn alone
      axes: X and Y (all motors that turn with them), at POSITIONS=2 also
            at a second position that shifts the phase between them
    A move whose motors would not all run at the same speed is left out
    (e.g. the diagonals of a four-motor hybrid CoreXY: one X motor at
    twice the speed of the Y pair)."""
    rows = r.rows
    missing = [n for n in r.names if n not in rows]
    if missing:
        raise r.gcmd.error("joint moves: no kinematics for %s"
                           % ", ".join(missing))
    cands = []
    if "diag" in kinds:
        for n in r.leaders:
            if r.motors[n].isolated:
                u = r.motors[n].u
                cands.append(("diag %s" % r.motors[n].label,
                              _unit(u[0], u[1]), n))
    if "axes" in kinds:
        cands += [("X", (1.0, 0.0), None), ("Y", (0.0, 1.0), None)]
    out, seen = [], []
    for name, d, ref in cands:
        if any(abs(d[0] * e[1] - d[1] * e[0]) < 1e-3 for e in seen):
            continue        # the same line as an earlier move
        rr = {s: row[0] * d[0] + row[1] * d[1] for s, row in rows.items()}
        others = sorted(s for s in rr if abs(rr[s]) > 1e-3
                        and s not in r.names)
        if others:
            # a motor outside this calibration would move unmodelled
            r.info("joint: %s left out (%s turn%s too; list every XY "
                   "motor in [phase_correction] steppers and calibrate "
                   "without STEPPER=)" % (
                       name, ", ".join(others),
                       "s" if len(others) == 1 else ""))
            continue
        turning = [s for s in r.names if abs(rr[s]) > 1e-3]
        if not turning:
            continue
        if ref is None or ref not in turning:
            ref = next(s for s in r.leaders if s in turning) \
                if any(s in turning for s in r.leaders) else None
        if ref is None:
            continue
        speeds = set(round(abs(rr[s]) / abs(rr[ref]), 3) for s in turning)
        if any(abs(x - 1.0) > SPEED_TOL for x in speeds):
            r.info("joint: %s left out (its motors run at different "
                   "speeds)" % name)
            continue
        seen.append(d)
        base = r.motors[ref]
        u = np.array([d[0] / rr[ref], d[1] / rr[ref], 0.0])
        m = Motor(base.name, base.st, u, base.chip_name, base.chip)
        m.vlim, alim, _ = r.kin_limits(m) if hasattr(r, "kin_limits") \
            else (r.machine_velocity, r.machine_accel, False)
        m.accel = min(r.accel, alim / m.un)
        m.fs = base.fs
        # IDEX (CARRIAGES=COPY): the carriages as for the reference motor
        m.setup, m.targets, m.limits = base.setup, base.targets, base.limits
        m.where_center = base.center
        sense = [(s, 1 if rr[s] * rr[ref] > 0 else -1) for s in turning]
        c0 = base.center if base.center is not None else r.center
        centers = [np.array(c0, dtype=float)]
        if positions > 1 and name in ("X", "Y") and len(turning) > 1:
            c2 = centers[0].copy()
            i = 1 if name == "X" else 0
            c2[i] += second_offset(rows, sense, i, base.period, hs) or 0.0
            lo, hi = base.limits or r.limits
            margin = r.cfg["margin"]
            if lo[i] + margin <= c2[i] <= hi[i] - margin:
                centers.append(c2)
            else:
                r.info("joint: %s second position left out (outside "
                       "the axis limits minus calibration_margin)" % name)
        for i, c in enumerate(centers):
            out.append({"name": name + (" @2" if i else ""), "m": m,
                        "turning": sense, "center": c,
                        "diag": name.startswith("diag")})
    if not out:
        raise r.gcmd.error("joint calibration: no usable move")
    return out


class JointCalibration(Calibration):
    isolate = False         # motors that cannot turn alone: joint moves
    joint_run = True

    def __init__(self, pc, gcmd):
        Calibration.__init__(self, pc, gcmd)
        tests = gcmd.get("TESTS", "diag,axes").lower()
        self.tests_kinds = set(t.strip() for t in tests.split(",")
                               if t.strip())
        if not self.tests_kinds or not self.tests_kinds <= {"diag", "axes"}:
            raise gcmd.error("TESTS: diag and/or axes")
        # None: 1, or 2 where motors only turn together (plan_tests)
        self.positions = gcmd.get_int("POSITIONS", None, minval=1, maxval=2)
        self.iterations = gcmd.get_int("ITERATIONS", 1, minval=1, maxval=3)

    # plan ------------------------------------------------------------------
    def plan_tests(self):
        if self.positions is None:
            # motors that cannot turn alone (four-motor hybrid): with one
            # position the X motors are only partly separable
            self.positions = 1 if all(
                self.motors[n].isolated for n in self.leaders) else 2
            if self.positions == 2:
                self.info("joint: motors that only turn together - "
                          "POSITIONS=2 (POSITIONS=1 to override)")
        return plan_moves(self, self.tests_kinds, self.positions, self.hs)

    def ties(self):
        """Same-sense motors of one group: equal tables (joint.solve)."""
        frames = self.pc.group_frames()
        out = []
        for g in self.groups:
            for mb in g[1:]:
                if frames[mb][1] > 0:
                    out += [((g[0], d), (mb, d)) for d in (0, 1)]
        return out

    def group_entry(self, name):
        g = self.pc.group_of(name)
        if len(g) < 2:
            return None
        rel = 1
        off = None
        if name != g[0]:
            rel = self.pc.group_frames()[name][1]
            off = self.pc.group_offset(g[0], name, rel)
        return {"members": list(g), "leader": g[0], "frame": "joint",
                "rel": rel, "offset": None if off is None else round(off, 6)}

    # measurement -----------------------------------------------------------
    def with_center(self, t, fn, *args):
        old = self.center
        self.center = t["center"]
        try:
            return fn(*args)
        finally:
            self.center = old

    def one_run(self, t, v, sgn, delta, cs, hs, bare=False, kind=None):
        """cs: {stepper: {h: c}} on every turning stepper -> {h: C^3}."""
        self.pc.idle()
        for s, _ in t["turning"]:
            self.pc.store.set_constant(s, cs.get(s, {}))
        cap = self.with_center(t, self.cruise, t["m"], v, sgn, delta, {
            "joint": t["name"]})
        z, nz, idx = self.lockin3(t["m"], cap, v, hs,
                                  axes=bare and t["diag"])
        self.log_run(t["m"], v, sgn, cap, idx, cs, nz, kind,
                     move=t["name"])
        return z, nz

    def key(self, s, sense, sgn):
        return (s, 1 if sense * sgn > 0 else 0)

    def measure_test(self, t, v, sgn, delta, current, hs):
        """Held run + 3 probes per turning motor -> ({h: fit}, noise)."""
        keys = [(s, self.key(s, sense, sgn)) for s, sense in t["turning"]]
        held = {s: {h: current.get((k, h), 0j) for h in hs} for s, k in keys}
        runs = {h: [] for h in hs}
        noise = []
        plan = [None] + [(s, i) for s, _ in keys for i in range(3)]
        for p in plan:
            cs = {s: dict(c) for s, c in held.items()}
            if p is not None:
                s, i = p
                for h in hs:
                    cs[s][h] = held[s][h] + PROBE_MAG * np.exp(
                        probe_sign(self.hs, h) * 2j * math.pi * i / 3)
            bare = p is None and not any(
                abs(c) > 0 for c2 in held.values() for c in c2.values())
            z, nz = self.one_run(t, v, sgn, delta, cs, hs, bare,
                                 "held" if p is None else "probe")
            noise.append(nz)
            for h in hs:
                runs[h].append(({k: cs[s][h] for s, k in keys}, z[h]))
        nz = float(np.median(noise))
        out = {}
        for h in hs:
            f = joint.fit_response(runs[h])
            f["held_z"] = runs[h][0][1]      # measured with the held state
            f["w"] = 1.0 / max(float(np.linalg.norm(f["a0"])), 3.0 * nz,
                               1e-12)
            f["test"], f["dir"] = t["name"], sgn
            out[h] = f
        return out, nz

    def at_speed(self, v, tests, current, i_speed, n_speeds):
        """One speed: probes, joint solution, check.  -> {(key, h): c}
        accepted, report rows."""
        hs = [h for h in self.hs if tests[0]["m"].measurable(h, v)]
        report = []
        if not hs:
            return {}, report
        plans = {}
        for t in tests:
            delta, why = self.with_center(t, self.plan, t["m"], v)
            if delta is None:
                self.info("joint %.0f mm/s: %s left out - %s"
                          % (v, t["name"], why))
            else:
                plans[t["name"]] = delta
        use = [t for t in tests if t["name"] in plans]
        if not use:
            return {}, report
        best = dict(current)
        gains = {}
        for it in range(self.iterations):
            fits = {h: [] for h in hs}
            noise = []
            for t in use:
                for sgn in (1, -1):
                    self.progress(t["m"].name, v, sgn, test=t["name"],
                                  iteration=it + 1)
                    f, nz = self.measure_test(t, v, sgn, plans[t["name"]],
                                              best, hs)
                    noise.append(nz)
                    for h in hs:
                        fits[h].append(f[h])
                    self.progress_step({"m": "joint", "s": t["name"],
                                        "v": v, "d": sgn})
            nz = float(np.median(noise))
            new = dict(best)
            weak = {}
            for h in hs:
                cur = {k: best.get((k, h), 0j)
                       for f in fits[h] for k in f["B"]}
                sol, _, w = joint.solve(fits[h], cur, ties=self.ties())
                weak[h] = w
                for k, c in sol.items():
                    if abs(c) > CAP.get(h, .02):
                        c = c / abs(c) * CAP.get(h, .02)
                    new[(k, h)] = c
            # measure the candidate on every move and direction, against
            # the state held during the probes (no correction, or the
            # previous iteration's result)
            before = {h: 0.0 for h in hs}
            after = {h: 0.0 for h in hs}
            worse = {h: [] for h in hs}
            for t in use:
                for sgn in (1, -1):
                    keys = {s: self.key(s, sense, sgn)
                            for s, sense in t["turning"]}
                    cs = {s: {h: new.get((k, h), 0j) for h in hs}
                          for s, k in keys.items()}
                    z, _ = self.one_run(t, v, sgn, plans[t["name"]], cs, hs,
                                        kind="check")
                    for h in hs:
                        f = next(f for f in fits[h] if f["test"] == t["name"]
                                 and f["dir"] == sgn)
                        per = t["m"].period
                        b = displacement_um(np.linalg.norm(f["held_z"]), h,
                                            v, per)
                        a = displacement_um(np.linalg.norm(z[h]), h, v, per)
                        n_um = displacement_um(nz * 3 ** 0.5, h, v, per)
                        before[h] += b * b
                        after[h] += a * a
                        if a > WORSE_RATIO * b + WORSE_NOISE * n_um:
                            worse[h].append("%s%s" % (
                                t["name"], "+" if sgn > 0 else "-"))
                        report.append({
                            "speed": v, "iteration": it + 1,
                            "test": t["name"], "dir": sgn, "h": h,
                            "uncorrected_um": displacement_um(
                                np.linalg.norm(f["a0"]), h, v, per),
                            "before_um": b, "after_um": a,
                            "noise": nz, "noise_um": n_um,
                            "fit_rms": f["rms"]})
            parts = []
            for h in hs:
                b, a = math.sqrt(before[h]), math.sqrt(after[h])
                ok = a < (1.0 - MIN_GAIN) * b and not worse[h]
                if it == 0:
                    gains[h] = [b, b]     # [no correction, kept state]
                if ok:
                    gains[h][1] = a
                parts.append("H%d %.2f->%.2f%s" % (
                    h, b, a, "" if ok else "(kept: worse on %s)"
                    % ", ".join(worse[h]) if worse[h] else
                    "(kept: less than %.0f %% better)" % (100 * MIN_GAIN)))
                if ok:
                    for (k, hh), c in new.items():
                        if hh == h:
                            best[(k, h)] = c
                if weak[h]:
                    parts[-1] += "(weak %s)" % ",".join(
                        "%s%s" % (k[0], "+" if k[1] else "-")
                        for k in weak[h])
            self.info("joint [%d/%d] %.0f mm/s iteration %d: %s um (rss "
                      "over %d moves x 2 directions)" % (
                          i_speed, n_speeds, v, it + 1, ", ".join(parts),
                          len(use)))
        # Harmonics are accepted one by one although the candidate ran
        # with all of them, as in the standard calibration: the lock-in
        # separates the harmonics, the cross-effect of one harmonic's
        # correction on another is second order.
        self.gains[v] = gains
        return {kh: c for kh, c in best.items() if kh[1] in hs}, report

    def interp_values(self, current, speeds, v, h):
        """{key: c} the runtime would use at speed v for harmonic h if the
        point at v were left out (polar interpolation of the table built
        from the other accepted speeds, as phase_sk.c ps_lookup)."""
        keys = set(k for (vv, k, hh) in current if hh == h)
        out = {}
        for k in keys:
            pts = [(vv, c, 1.0) for (vv, kk, hh), c in current.items()
                   if kk == k and hh == h and vv != v and c != 0j]
            if not pts:
                out[k] = 0j
                continue
            tabs, _ = models.build(self.model, {(h, k[1]): pts}, speeds,
                                   max(speeds), *self.hold_rules(k[0]))
            out[k] = models.lookup(tabs[(h, k[1])], v)
        return out

    def hold_rules(self, name):
        """models.build() hold, failed, vhold of a stepper: which
        harmonics hold their lowest value below the first accepted speed,
        and up to which plan start, as in the other calibrations.  Failed
        speeds keep the rule of the joint calibration (None)."""
        return (models.low_hold(self.pc.steppers[name].fingerprint()), None,
                models.hold_max(
                    self.motors[self.pc.group_of(name)[0]].period))

    def interp_check(self, tests, speeds, current, rows):
        """Points with a weak gain against the table without them, measured
        back to back; a point that the interpolation matches is dropped."""
        for v in speeds:
            weak = [h for h, (b, a) in sorted(self.gains.get(v, {}).items())
                    if a < b and a > (1.0 - INTERP_CHECK_GAIN) * b
                    and any(vv == v and hh == h and c != 0j
                            for (vv, _, hh), c in current.items())]
            if not weak:
                continue
            plans = {}
            for t in tests:
                delta, _ = self.with_center(t, self.plan, t["m"], v)
                if delta is not None:
                    plans[t["name"]] = delta
            use = [t for t in tests if t["name"] in plans]
            if not use:
                continue
            point = {(k, h): c for (vv, k, h), c in current.items()
                     if vv == v}
            alt = dict(point)
            for h in weak:
                for k, c in self.interp_values(current, speeds, v,
                                               h).items():
                    alt[(k, h)] = c
            rss = {"point": {h: 0.0 for h in weak},
                   "interp": {h: 0.0 for h in weak}}
            worse = {h: [] for h in weak}
            for t in use:
                for sgn in (1, -1):
                    self.progress(t["m"].name, v, sgn, test=t["name"],
                                  check="interpolation")
                    keys = {s: self.key(s, sense, sgn)
                            for s, sense in t["turning"]}
                    per = t["m"].period
                    res = {}
                    for arm, sol in (("point", point), ("interp", alt)):
                        cs = {s: {h: sol.get((k, h), 0j) for h in self.hs}
                              for s, k in keys.items()}
                        z, nz = self.one_run(t, v, sgn, plans[t["name"]],
                                             cs, weak, kind="interp_check")
                        res[arm] = {h: displacement_um(
                            np.linalg.norm(z[h]), h, v, per) for h in weak}
                    n_um = {h: displacement_um(nz * 3 ** 0.5, h, v, per)
                            for h in weak}
                    for h in weak:
                        a, b = res["interp"][h], res["point"][h]
                        rss["point"][h] += b * b
                        rss["interp"][h] += a * a
                        if a > WORSE_RATIO * b + WORSE_NOISE * n_um[h]:
                            worse[h].append("%s%s" % (
                                t["name"], "+" if sgn > 0 else "-"))
                        rows.append({
                            "speed": v, "test": t["name"], "dir": sgn, "h": h,
                            "point_um": b, "interp_um": a,
                            "noise_um": n_um[h]})
            parts = []
            for h in weak:
                b = math.sqrt(rss["point"][h])
                a = math.sqrt(rss["interp"][h])
                drop = a <= b and not worse[h]
                if drop:
                    for kk in [kk for kk in current
                               if kk[0] == v and kk[2] == h]:
                        del current[kk]
                parts.append("H%d point %.2f, interpolated %.2f -> %s" % (
                    h, b, a, "point dropped" if drop else "point kept"))
            self.info("joint %.0f mm/s interpolation check: %s um"
                      % (v, ", ".join(parts)))

    # run -------------------------------------------------------------------
    def run(self):
        self.check_ready()
        pc = self.pc
        # every harmonic is solved over all the selected motors at once:
        # one list for all of them (harmonics per motor, harmonics_
        # <stepper>, only where the motors are calibrated one by one)
        own = self.own_hs(self.names[0])
        other = [n for n in self.names if self.own_hs(n) != own]
        if other:
            raise self.gcmd.error(
                "JOINT=1 solves the selected motors together, harmonic by "
                "harmonic: they need the same harmonics (%s). Nothing was "
                "measured; give these motors one list (harmonics, without "
                "harmonics_<stepper>) or select motors with the same one "
                "(STEPPER=)" % "; ".join("%s: %s" % (n, ", ".join(
                    "%d" % h for h in self.own_hs(n)))
                    for n in (self.names[0], other[0])))
        self.hs = self.hs_of(self.names[0])
        if len(self.hs) < len(own):
            # harmonics not calibrated now keep their tables and get the
            # current driver fingerprint: only if they were measured on it
            pc.check_profile()
            bad = [n for n in self.names if n in pc.profile_problems]
            if bad:
                raise self.gcmd.error(
                    "%s: the saved calibration does not match the driver "
                    "setup; recalibrate all harmonics (omit HARMONICS=)"
                    % ", ".join(bad))
            self.check_kept_angle(self.names)
        tests = self.plan_tests()
        lead = self.motors[self.leaders[0]]
        plan = self.speeds_for(lead, self.given_speeds, CAL_FE)
        speeds = [v for v, _ in plan]
        self.check_measurable(tests, speeds)
        runs = sum(2 * (1 + 3 * len(t["turning"])) + 2 for t in tests)
        est = runs * self.iterations * len(speeds) * RUN_SEC
        self.info("phase correction JOINT calibration (experimental): %s, "
                  "speeds %s mm/s, harmonics %s, %d iteration%s, moves: %s; "
                  "about %.0f min" % (
                      ", ".join(self.names), ",".join("%g" % v
                                                      for v in speeds),
                      self.hs, self.iterations,
                      "s" if self.iterations > 1 else "",
                      "; ".join("%s (%s)" % (t["name"], ", ".join(
                          "%s%s" % (s, "" if sense > 0 else " reversed")
                          for s, sense in t["turning"])) for t in tests),
                      est / 60.0))
        saved = self.saved = pc.store.snapshot()
        self.flags = (pc.enabled, pc.forced)
        self.rolled = False
        self.progress_start("calibration", len(speeds) * self.iterations
                            * 2 * len(tests))
        current, report = {}, []
        ok = False
        try:
            self.begin()
            # IDEX (CARRIAGES=COPY): carriages into their modes and places
            self.enter(self.motors[self.leaders[0]])
            for n in self.names:
                pc.store.clear(n)
            pc.calibrating = self.leaders[0]
            pc.calibrating_members = set(self.names)
            self.gains = {}
            for i, v in enumerate(speeds):
                sol, rows = self.at_speed(v, tests, {}, i + 1, len(speeds))
                report += rows
                for kh, c in sol.items():
                    current[(v,) + kh] = c
            self.interp_rows = []
            self.interp_check(tests, speeds, current, self.interp_rows)
            # inside the restore path: a failure leaves the old tables
            self.check_stop()
            self.install_joint(current, speeds, saved)
            ok = True
        finally:
            pc.calibrating = None
            pc.calibrating_members = set()
            if not ok:
                self.cleanup([self.rollback, self.end], False)
        # as in measure_motors(): until the way back is done, a failure
        # brings the old tables back
        try:
            self.cleanup([pc.idle, self.end, pc.idle], True)
        except Exception:
            self.rollback()
            raise
        self.finish_joint(current, speeds, tests, report)

    def check_measurable(self, tests, speeds):
        """Refuse, before anything moves, a run in which no harmonic can
        be measured at any speed (at_speed() would return at once, after
        the positioning moves, for no row at all)."""
        m = tests[0]["m"]
        if not any(m.measurable(h, v) for v in speeds for h in self.hs):
            raise self.gcmd.error(
                "JOINT=1: nothing to measure - at %s mm/s %s above what "
                "the accelerometer measures. Nothing was moved; give "
                "lower speeds (SPEEDS=)" % (
                    ",".join("%g" % v for v in speeds), ", ".join(
                        "H%d" % h for h in self.hs) + (
                        " is" if len(self.hs) == 1 else " are")))

    def install_joint(self, current, speeds, saved):
        pc = self.pc
        when = time.strftime("%Y-%m-%d %H:%M:%S")
        vtop = max(speeds)
        self.accepted = []
        got = set(s for (v, (s, d), h), c in current.items() if c != 0j)
        if got and any(n not in got and profiles.is_joint(saved[n][1])
                       is not None for n in self.names):
            # a motor with tables of a JOINT=1 calibration would keep
            # them while its partners get this one's: the unit is
            # replaced as a whole or not at all
            pc.store.restore(saved)
            self.info("%s: nothing accepted, and %s tables of a previous "
                      "JOINT=1 calibration - the previous calibration is "
                      "kept for all motors" % (
                          ", ".join(n for n in self.names if n not in got),
                          "it has" if len(self.names) - len(got) == 1
                          else "they have"))
            return
        for n in self.names:
            measured = {(h, d): [] for h in self.hs for d in (0, 1)}
            for (v, (s, d), h), c in current.items():
                if s == n and c != 0j:
                    measured[(h, d)].append((v, c, 1.0))
            old = saved[n][0]
            if not any(measured.values()):
                pc.store.restore({n: saved[n]})
                self.info("%s: nothing accepted - previous calibration kept"
                          % n)
                continue
            tabs, _ = models.build(self.model, measured, speeds, vtop,
                                   *self.hold_rules(n))
            self.accepted.append(n)
            prov = {"fingerprint": pc.steppers[n].fingerprint(),
                    "calibrated": when, "model": self.model,
                    "source": self.session, "joint": True}
            group = self.group_entry(n)
            if group:
                prov["group"] = group
            # outside the motor's own list: no table (not the old one)
            try:
                pc.store.replace(n, {d: {h: (
                    tabs.get((h, d), []) if h in self.hs else old[d][h])
                    for h in self.own_hs(n)} for d in (0, 1)}, prov)
            except Exception as e:
                if not getattr(e, "table_limits", False):
                    raise
                # outside the limits: the unit keeps its old tables as a
                # whole, the report is still written
                pc.store.restore(saved)
                self.accepted = []
                self.info(self._warn(
                    "%s: the new tables were refused (%s) - the previous "
                    "calibration is kept for all motors" % (n, e)))
                return

    def finish_joint(self, current, speeds, tests, report):
        pc = self.pc
        try:
            pc.idle()
            pc.forced = False
            pc.check_profile()
            accepted = getattr(self, "accepted", [])
            if accepted:
                pc.enabled = pc.store.has()
            pc.idle()
        except Exception:
            self.rollback()
            raise
        self.rolled = True      # final: nothing to roll back any more
        _, path = self.save_result()
        solution = [{"speed": v, "stepper": s, "dir": d, "h": h,
                     "c": [c.real, c.imag]}
                    for (v, (s, d), h), c in sorted(current.items())]
        # where interpolation between the calibration speeds is a guess;
        # AWD partners by their sum (models.joint_interval_checks)
        # (only a note: a failure here must not cost the report)
        try:
            checks = models.joint_interval_checks(solution, report, tests)
        except Exception:
            logging.exception("phase_correction: joint interval checks")
            checks = {}
        rep = self.write_json("joint", {
            "session": self.session, "harmonics": self.hs,
            "runs": self.run_log,
            "model": self.model, "center": list(self.center),
            "speeds": speeds, "steppers": list(self.names),
            "moves": [{"name": t["name"], "ref": t["m"].name,
                       "u": [float(x) for x in t["m"].u],
                       "turning": t["turning"],
                       "center": [float(x) for x in t["center"]]}
                      for t in tests],
            "solution": solution,
            "rows": report, "interval_checks": checks,
            "interp_checks": getattr(self, "interp_rows", [])})
        lines = ["joint calibration done: profile %s, report %s%s" % (
            path, rep, "" if accepted else " (nothing accepted)")]
        for chk in checks.values():
            if not all(n in accepted for n in chk["steppers"]):
                continue
            note = models.interval_note(" + ".join(chk["steppers"]) + (
                " (together)" if len(chk["steppers"]) > 1 else ""), chk)
            if note:
                lines.append(self._warn(note))
        self.info("\n".join(lines))
