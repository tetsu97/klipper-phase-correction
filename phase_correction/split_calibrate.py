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

import numpy as np

from . import models
from . import split
from .calibrate import (CAP, PROBE_MAG, RETRY_MIN_UM, SNR_DIST,
                        WEAK_CRUISE_S, WEAK_HARMONICS, WEAK_PROBE_MAG,
                        probe_sign)
from .measure import FIT_RMS_MAX, SNR_PROBE, displacement_um

# the angle actually reached may differ from the requested one by this
# many microsteps (the driver counts whole microsteps)
SHIFT_TOL_STEPS = 2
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
                "(%s) while %s was moved alone by %.3f mm - the gantry may "
                "still be out of square by that: home it (with an endstop "
                "per motor that squares it) or switch the motors off, square "
                "it as you normally do, and home" % (
                    d.get("time", "?"), d.get("member", "?"),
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
    frame, rel = frames[m.members[1]]
    if rel != 1:
        return ("%s: SPLIT=1 needs both motors with the same direction "
                "sense (dir_pin); %s runs the other way round"
                % (m.label, m.members[1]))
    if not getattr(m, "isolated", True):
        return ("%s: SPLIT=1 needs the group to turn on its own (here "
                "only JOINT=1 measures it)" % m.label)
    return None


class Shifter:
    """Moves the member alone between the two angles and back, by its
    measured solo step count (not by a remembered state)."""

    def __init__(self, cal, m):
        self.cal, self.m = cal, m
        self.member = m.members[1]
        self.stepper = cal.pc.steppers[self.member].stepper
        self.dist = self.stepper.get_step_dist()
        self.spp = m.period / self.dist
        self.steps, self.quality = split.shift_steps(cal.hs_of(m), self.spp)
        self.mm = self.steps * self.dist
        # get_mcu_position() follows the toolhead; at a fixed commanded
        # position it changes only with the step offset, which is what a
        # force move changes: the solo steps
        self.cmd0 = self.stepper.get_commanded_position()
        self.base = self.stepper.get_mcu_position(self.cmd0)

    @property
    def state(self):
        return 0 if self.out() == 0 else 1

    def out(self):
        """Solo microsteps the member is away from its start."""
        return self.stepper.get_mcu_position(self.cmd0) - self.base

    def offset(self):
        off = self.cal.pc.group_offset(self.m.name, self.member, 1)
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
        path = marker_path(self.cal.pc)
        try:
            if out:
                with open(path, "w") as f:
                    json.dump({"member": self.member,
                               "mm": round(self.mm, 6),
                               "time": time.strftime("%Y-%m-%d %H:%M:%S")},
                              f)
            elif os.path.exists(path):
                os.remove(path)
        except OSError:
            logging.exception("phase_correction: %s", path)

    def go(self, state):
        self.cal.pc.idle()
        n = (self.steps if state else 0) - self.out()
        if n == 0:
            return
        if abs(n) > self.steps + SHIFT_TOL_STEPS:
            raise self.cal.gcmd.error(
                "%s: refusing a solo move of %d microsteps (at most %d) - "
                "stopped" % (self.member, n, self.steps))
        if not self._enabled():
            raise self.cal.gcmd.error(
                "%s is not powered: cannot move it for SPLIT=1"
                % self.member)
        if state:
            self._marker(True)
        fm = self.cal.printer.lookup_object("force_move")
        fm.manual_move(self.stepper, n * self.dist, split.SHIFT_SPEED,
                       split.SHIFT_ACCEL)
        self.cal.pc.idle()
        # the driver's own microstep counter (MSCNT) must have followed
        # the steps: a driver that did not shows the whole shift
        err = self.cal.pc.steppers[self.member].mscnt_error()[2]
        tol = 1024.0 * SHIFT_TOL_STEPS / self.spp
        if abs(err) > tol:
            raise self.cal.gcmd.error(
                "%s: the driver's microstep counter is %.0f counts off "
                "after a solo move of %d microsteps (tolerance %.0f) - "
                "stopped" % (self.member, err, n, tol))
        if self.out() == 0:
            self._marker(False)

    def home(self):
        """Back to the start (also cleanup)."""
        self.go(0)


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
                # the member's sequence turns the other way round
                c0[h], c1[h] = probes[h][k], np.conj(probes[h][k])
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
                       for D, c0, c1, z, _, _ in rs], h)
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
             "and back" % (m.label, sh.member, sh.mm, sh.steps))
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
                cal.info(cal._warn(
                    "%s could not be moved back: it is %.3f mm off its "
                    "place, so the gantry is out of square by that - home "
                    "again (with an endstop per motor), or switch the "
                    "motors off and on" % (sh.member, out)))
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
    info = {"member": sh.member, "shift_mm": round(sh.mm, 6),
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
