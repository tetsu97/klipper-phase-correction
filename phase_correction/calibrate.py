# Phase correction calibration (runs inside klippy)
#
# Calibration = influence-coefficient identification per motor / speed /
# direction (all harmonics at once), like rotor balancing:
#   run 0: correction b (base, 0 at first)          -> a0
#   run k: probe b + p_k, p_k = m*exp(+-j*2pi*k/3)  -> a_k
#   least squares  a = d_b + G*p                    -> c1 = b - d_b/G
#   run r1 at c1; while the residual still matters: c_k+1 = c_k - r_k/G,
#   measured, kept only if the point as a whole measured better (at most
#   REFINE_MAX steps).  Every correction a point keeps was measured; the
#   model (models.py) then builds the tables from the points.
# Neighbouring harmonics use opposite probe sequences (with 1,2,4,8: H1+H4
# one way, H2+H8 the other), so a linear cross-coupling between neighbours
# averages out of the fit.  A rejected point is measured once more with the
# accepted harmonics of that point held at their corrections and only the
# rejected ones probed, which linearises a point dominated by one large
# harmonic.
# Each run is a constant-speed cruise of ONE motor (the toolhead moves along
# that motor's direction; the other motors stand still), recorded with the
# accelerometer; the response is a lock-in at h * electrical frequency.
# The + and - points of a speed are measured in turn (ping-pong): each
# stroke starts where the previous one ended, no travel back in between.
# Motors that always turn together (a motor group, groups.py: AWD pairs)
# are one unit: every probe goes to all members at once, the response is
# the group's, and every member gets the group's tables in its own frame.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import json
import math
import os
import time

import numpy as np

from . import metrics
from . import models
from .actuators import has_field
from .measure import (
    FIT_RMS_MAX,
    SNR_PROBE,
    Runner,
    coolstep_possible,
    displacement_um,
    fit_line,
    parse_speeds,
    project,
    response_axis)
from .speeds import CAL_FE, CAL_SEC_PER_SPEED

PROBE_MAG = 0.010      # rad probe amplitude
SNR_DIST = 3.0
CAP = {1: .06, 2: .06, 3: .03, 4: .045, 5: .02, 6: .02, 8: .015}
RETRY_WHY = ("inconsistent probes", "no improvement")
RETRY_MIN_UM = 0.5     # re-measure a rejected point once if it matters
# a refine step runs while the residual is above both thresholds; they are
# low because the mid speeds otherwise stop at c1, 2-4x above what a refine
# reaches (measured on the test printer); a step costs one run
REFINE_MIN_UM = 0.05   # um residual displacement
REFINE_MIN_FRAC = 0.03  # share of the uncorrected displacement d
REFINE_MAX = 3         # refine steps at most (each measured, kept if better)
# WARM=1: start from the response G of the previous calibration (no probes)
# where it was fitted reliably; a harmonic whose measured residual is not
# below this share of its uncorrected displacement is probed after all
WARM_RATIO = 0.25
WARM_G_OK = ("", "below noise", "correction too large", "no improvement")
WARM_SKIP = ("weak probe response",)   # not measurable last time: skipped
# A harmonic in WEAK_HARMONICS skipped as "weak probe response" while its
# uncorrected displacement matters (>= RETRY_MIN_UM) is measured once more
# with a larger probe and a longer cruise.  That is H1 at 20-30 mm/s on
# every printer so far: the largest error (3-5 um), the frame barely
# responds at 25-40 Hz.  2.5x the probe and ~3x the cruise give ~4x the
# probe SNR (inferred from the reports: the TMC2240 printer clears the gate
# with 12-20 mrad).  25 mrad = 3.2 um at a 0.8 mm period, inside the range
# of the corrections it has to find (10-30 mrad).
WEAK_HARMONICS = (1,)
WEAK_PROBE_MAG = 0.025
WEAK_CRUISE_S = 3.0


def probe_sign(harmonics, h):
    """+1 / -1 probe rotation, alternating over the sorted harmonics."""
    return 1 if sorted(harmonics).index(h) % 2 == 0 else -1


def high_plan_note(m, speeds, current=None):
    """Warning text when a calibration plan starts above the speeds a
    table may be held down from (models.hold_max): it replaces the motor's
    whole profile and leaves the slow speeds uncorrected.  current: the
    motor's tables now ({d: {h: [...]}}), to say what is replaced."""
    vh = models.hold_max(m.period)
    if not speeds or vh is None or min(speeds) <= vh + 1e-6:
        return None
    lo = min(speeds)
    knots = sorted(p[0] for t in (current or {}).values()
                   for pts in t.values() for p in pts or () if p[1] > 0)
    old = knots and knots[0] < lo - 1e-6
    return ("%s: the speeds start at %g mm/s. A calibration replaces the "
            "motor's whole profile%s, and below about %.0f mm/s nothing is "
            "measured, so the correction is off there. Calibrate slow and "
            "fast speeds in one run (PHASE_CORRECTION_RESTORE brings the "
            "previous profile back)." % (
                m.label, lo, " (now it reaches down to %g mm/s)" % knots[0]
                if old else "", lo / models.TAPER))


class Calibration(Runner):
    def __init__(self, pc, gcmd):
        Runner.__init__(self, pc, gcmd)
        self.given_speeds = parse_speeds(gcmd, "SPEEDS", self.cfg["speeds"])
        # AXES=3d (experimental): read each harmonic along the direction
        # the probes move the accelerometer (all three axes) instead of
        # along the motor direction - independent of axes_map.  AXES=auto:
        # per point and harmonic whichever of the two stands higher above
        # its own noise (the noise differs per axis)
        axes = gcmd.get("AXES", "along").lower()
        if axes not in ("along", "3d", "auto"):
            raise gcmd.error("AXES must be along, 3d or auto")
        self.axes3d = axes in ("3d", "auto")
        self.axes_auto = axes == "auto"
        hs = gcmd.get("HARMONICS", None)
        try:
            self.hs = sorted(set(int(x) for x in hs.split(",")
                                 if x.strip())) if hs else list(pc.harmonics)
        except ValueError:
            raise gcmd.error("HARMONICS: comma separated integers")
        if not self.hs or any(h not in pc.harmonics for h in self.hs):
            raise gcmd.error("HARMONICS must be a subset of %s"
                             % pc.harmonics)
        self.warm = bool(gcmd.get_int("WARM", 0, minval=0, maxval=1))
        # SPLIT=1: a group of two gets a table per motor (split_calibrate)
        self.split = bool(gcmd.get_int("SPLIT", 0, minval=0, maxval=1))
        self.split_results = {}
        self.prior = {}
        self.model = gcmd.get("MODEL", self.cfg.get("model", "table")).lower()
        if self.model not in models.MODELS:
            raise gcmd.error("MODEL must be one of %s"
                             % ", ".join(models.MODELS))

    def set_group(self, m, cs):
        """The constant correction cs on every member of the group."""
        for name in m.members:
            self.pc.store.set_constant(name, m.member_cs(name, cs))

    def run_at(self, m, v, sgn, delta, cs, active, kind=None):
        """One cruise with the correction cs applied; lock-in of active.
        kind: probe / check / refine (run log)."""
        self.pc.idle()
        self.set_group(m, cs)
        cap = self.cruise(m, v, sgn, delta, tag={"cs": {
            str(h): [c.real, c.imag] for h, c in cs.items()}})
        # the probes without any correction also feed the axes check
        bare = not any(abs(c) > 0 for c in cs.values())
        if getattr(self, "axes_auto", False):
            z, nz, idx = self.lockin3(m, cap, v, active, axes=bare,
                                      per_axis=True)
            self.log_run(m, v, sgn, cap, idx, {m.name: cs},
                         float(np.sqrt(np.mean(nz ** 2))), kind,
                         noise3=[float(x) for x in nz])
            return z, nz
        lock = self.lockin3 if self.axes3d else self.lockin
        z, nz, idx = lock(m, cap, v, active, axes=bare)
        self.log_run(m, v, sgn, cap, idx, {m.name: cs}, nz, kind)
        return z, nz

    def point(self, m, v, sgn, delta, base=None, d0=None, targets=None):
        """Identify harmonics at one speed/direction (runs one after the
        other; calibrate_motor() measures + and - in turn)."""
        gen = self.point_steps(m, v, sgn, delta, base, d0, targets)
        res = self.drive(m, v, delta, {sgn: gen})[sgn]
        self.pc.idle()
        self.set_group(m, {})
        return res

    def drive(self, m, v, delta, gens):
        """Run the measurement generators {sgn: gen} (point_steps /
        point_retry), alternating the directions while both still want
        runs, so every stroke starts where the previous one ended.
        -> {sgn: result}"""
        want, out = {}, {}

        def step(sgn, value):
            try:
                want[sgn] = gens[sgn].send(value)
            except StopIteration as e:
                out[sgn] = e.value
                want.pop(sgn, None)
        for sgn in sorted(gens, reverse=True):
            step(sgn, None)
        while want:
            for sgn in sorted(want, reverse=True):
                cs, active, kind, *length = want[sgn]
                step(sgn, self.run_at(m, v, sgn, length[0] if length
                                      else delta, cs, active, kind))
        return out

    def point_steps(self, m, v, sgn, delta, base=None, d0=None,
                    targets=None, probe=PROBE_MAG, length=None):
        """Identify harmonics at one speed/direction - a generator: yields
        (corrections, harmonics, kind[, stroke length]) for every run it
        wants, receives (lock-in, noise), returns the result per harmonic.
        probe: probe amplitude (rad); length: stroke length of every run
        (default: the speed's).
        base: corrections {h: complex} held during the runs; harmonics in
        targets (default: all measurable) are probed around their base value
        (0 if none), all others stay at their base value.  d0: uncorrected
        response from an earlier attempt, reported as "before" and used for
        the gates (the baseline of this call already has other harmonics
        corrected)."""
        base = dict(base or {})
        active = [h for h in self.hs if m.measurable(h, v)]
        fit = [h for h in active if targets is None or h in targets]
        held = {h: base[h] for h in active if h not in fit and h in base}
        run = (length,) if length else ()
        probes = {h: [0j] + [probe * np.exp(
            probe_sign(self.hs, h) * 2j * math.pi * k / 3) for k in range(3)]
            for h in fit}
        zs = {h: [] for h in fit}
        noise = []
        for k in range(4):
            cs = dict(held)
            cs.update({h: base.get(h, 0j) + probes[h][k] for h in fit})
            z, nz = yield (cs, fit, "probe") + run
            noise.append(nz)
            for h in fit:
                zs[h].append(z[h])
        auto = getattr(self, "axes_auto", False)
        if auto:
            sig = np.median(np.array(noise, dtype=float), axis=0)
            nz = float(np.sqrt(np.mean(sig ** 2)))
        else:
            nz = float(np.median(noise))
        nzh = {h: nz for h in fit}
        # AXES=3d / auto: one read-out direction per harmonic, from the
        # probes
        dirs, chosen = {}, {}
        if self.axes3d:
            along = [m.u[0], m.u[1], 0.0]
            for h in fit:
                A = np.array([[1.0, x] for x in probes[h]], dtype=complex)
                (dv, Gv), *_ = np.linalg.lstsq(
                    A, np.array(zs[h], dtype=complex), rcond=None)
                e = response_axis(dv, Gv, m.u)
                if e is None:
                    e = response_axis(dv, along, m.u)
                if auto:
                    ea = response_axis(dv, along, m.u)

                    def snr(e):
                        n = float(np.sqrt(np.sum(np.abs(e) ** 2 * sig ** 2)))
                        return abs(project(Gv, e)) / max(n, 1e-30), n
                    (s3, n3), (sa, na) = snr(e), snr(ea)
                    if sa >= s3:
                        e, n3 = ea, na
                        chosen[h] = "along"
                    else:
                        chosen[h] = "3d"
                    nzh[h] = n3
                dirs[h] = e
                zs[h] = [project(z, e) for z in zs[h]]

        def axes(z):
            return {h: project(z[h], dirs[h]) for h in fit} if dirs else z
        res, c1 = {}, dict(held)
        for h in fit:
            nz = nzh[h]
            db, G, rr = fit_line(probes[h], zs[h])
            b = base.get(h, 0j)
            d = d0[h] if (d0 and h in d0) else db
            c = b - db / G if abs(G) > 0 else 0j
            why = None
            if abs(G) * probe <= SNR_PROBE * nz:
                why = "weak probe response"
            elif abs(d) <= SNR_DIST * nz:
                why = "below noise"
            elif rr > FIT_RMS_MAX * abs(G) * probe:
                why = "inconsistent probes"
            elif abs(c) > CAP.get(h, .02):
                why = "correction too large"
            res[h] = {"d": d, "G": G, "fit_rms": rr, "noise": nz, "c": c,
                      "ok": why is None, "why": why, "refined": False,
                      "base": b}
            if h in dirs:
                # share of the response along x, y, z (axes check)
                res[h]["axes3d"] = [round(float(abs(x)) ** 2, 3)
                                    for x in dirs[h]]
            if h in chosen:
                res[h]["axes"] = chosen[h]
            c1[h] = c if why is None else 0j
        return (yield from self.check_refine(m, v, fit, res, c1, axes,
                                             length))

    def check_refine(self, m, v, fit, res, c1, axes, length=None):
        """Measure the fitted corrections c1, refine them, judge them
        against the uncorrected displacement; a generator like
        point_steps().  -> res"""
        # r1: measure the fitted correction
        run = (length,) if length else ()
        z1 = axes((yield (c1, fit, "check") + run)[0])

        def rss(z):
            return sum(displacement_um(z[h], h, v, m.period) ** 2
                       for h in fit if res[h]["ok"])
        # refine: c_k+1 = c_k - r_k/G while a residual still matters; each
        # step is measured and kept only if the point as a whole measured
        # better, so the stored combination is always one that was measured
        # (points near a frame resonance need more than one step)
        best_c, best_z = c1, z1
        for _ in range(REFINE_MAX):
            nxt, refine = dict(best_c), []
            for h in fit:
                r = res[h]
                if not r["ok"]:
                    continue
                lim = max(REFINE_MIN_UM, REFINE_MIN_FRAC * displacement_um(
                    r["d"], h, v, m.period))
                if displacement_um(best_z[h], h, v, m.period) > lim:
                    cand = best_c[h] - best_z[h] / r["G"]
                    if abs(cand) <= CAP.get(h, .02):
                        nxt[h] = cand
                        refine.append(h)
            if not refine:
                break
            z = axes((yield (nxt, fit, "refine") + run)[0])
            if rss(z) >= rss(best_z):
                break
            best_c, best_z = nxt, z
        for h in fit:
            res[h]["resid"] = best_z[h]
            if res[h]["ok"] and best_c[h] != c1[h]:
                res[h].update(c=best_c[h], refined=True)
        for h in fit:
            r = res[h]
            if r["ok"] and abs(r["resid"]) >= abs(r["d"]):
                # the measured result with the correction is not better
                # than no correction: do not keep this point
                r["ok"], r["why"] = False, "no improvement"
        return res

    def point_warm(self, m, v, sgn, delta, prior):
        """WARM=1: one uncorrected run, the correction from the previous
        calibration's response G, then check and refine as usual.  prior:
        {h: G or a reason string}.  A generator like point_steps()."""
        active = [h for h in self.hs if m.measurable(h, v)]
        z, nz = yield {}, active, "warm"
        fit = [h for h in active if not isinstance(prior.get(h), str)]
        res, c1 = {}, {}
        for h in active:
            d = z[h]
            G = prior.get(h)
            if isinstance(G, str):
                res[h] = {"d": d, "G": 0j, "fit_rms": 0.0, "noise": nz,
                          "c": 0j, "ok": False, "why": G, "refined": False,
                          "base": 0j, "resid": d, "warm": True}
                continue
            c = -d / G
            why = None
            if abs(d) <= SNR_DIST * nz:
                why = "below noise"
            elif abs(c) > CAP.get(h, .02):
                why = "correction too large"
            res[h] = {"d": d, "G": G, "fit_rms": 0.0, "noise": nz, "c": c,
                      "ok": why is None, "why": why, "refined": False,
                      "base": 0j, "warm": True}
            c1[h] = c if why is None else 0j
        if not fit:
            return res
        return (yield from self.check_refine(m, v, fit, res, c1,
                                             lambda z: z))

    def warm_failed(self, r, h, v, m):
        """A warm-started harmonic that has to be probed after all."""
        if not r.get("warm") or r["why"] == "below noise" or (
                r["why"] or "").endswith("(previous calibration)"):
            return False
        if not r["ok"]:
            return True
        lim = max(REFINE_MIN_UM, WARM_RATIO * displacement_um(
            r["d"], h, v, m.period))
        return displacement_um(r["resid"], h, v, m.period) > lim

    def load_prior(self):
        """WARM=1: {leader: {(speed, dir): {h: G or reason}}} from the
        calibration report the current tables come from, if they still
        match the driver setup and were measured the same way."""
        pc = self.pc
        pc.check_profile()
        out = {}
        for n in self.leaders:
            m = self.motors[n]
            prov = pc.store.provenance.get(n) or {}
            why = None
            if any(mb in pc.profile_problems for mb in m.members):
                why = "the driver setup changed"
            elif prov.get("joint"):
                why = "the tables come from a joint calibration"
            elif (prov.get("group") or {}).get("frame") == "split":
                why = "the tables come from a SPLIT=1 calibration"
            elif not prov.get("source"):
                why = "no calibration report recorded"
            rep = None
            if why is None:
                path = os.path.join(pc.results_dir, "calibration-%s.json"
                                    % prov["source"])
                try:
                    with open(path) as f:
                        rep = json.load(f)
                    entries = rep["steppers"][n]["report"]
                except (OSError, ValueError, KeyError, TypeError):
                    why = "report %s not readable" % os.path.basename(path)
                else:
                    if rep.get("axes", "along") != "along":
                        why = "it was read with AXES=%s" % rep.get("axes")
            if why is not None:
                self.info("%s: WARM=1 not possible (%s): full calibration"
                          % (m.label, why))
                continue
            p = {}
            for e in entries:
                key = (float(e["speed"]), int(e["dir"]))
                h = int(e["h"])
                why = (e.get("why") or "").replace(
                    " (previous calibration)", "")
                if e.get("ok") or (why in WARM_G_OK and not e.get("warm")):
                    G = complex(*e["G"])
                    if abs(G) > 0:
                        p.setdefault(key, {})[h] = G
                elif why in WARM_SKIP:
                    p.setdefault(key, {})[h] = "%s (previous calibration)" \
                        % why
            out[n] = p
            self.info("%s: WARM=1 starts from calibration %s" % (
                m.label, prov["source"]))
        return out

    def warm_prior(self, m, v, sgn):
        """{h: G or reason} for a point when every measurable harmonic has
        one, else None (full point)."""
        p = getattr(self, "prior", {}).get(m.name, {}).get(
            (float(v), int(sgn)))
        if not p:
            return None
        if any(h not in p for h in self.hs if m.measurable(h, v)):
            return None
        return p

    def point_retry(self, m, v, sgn, delta):
        """point_steps() plus one more measurement of rejected harmonics
        that matter, around the corrected state of the ones that passed (a
        large harmonic corrected first makes the others behave more
        linearly).  With WARM=1 and a usable previous response: the
        warm-started point, and the probes only for the harmonics that do
        not converge from it.  A generator like point_steps()."""
        prior = self.warm_prior(m, v, sgn)
        if prior is not None:
            res = yield from self.point_warm(m, v, sgn, delta, prior)
            redo = [h for h, r in res.items()
                    if self.warm_failed(r, h, v, m)]
            if not redo:
                return (yield from self.weak_retry(m, v, sgn, res))
            base = {h: r["c"] for h, r in res.items()
                    if r["ok"] and h not in redo}
            self.info("%s %.0f mm/s %s: %s not converged from the previous "
                      "response, probing" % (
                          m.name, v, "+" if sgn > 0 else "-",
                          ", ".join("H%d" % h for h in redo)))
            res2 = yield from self.point_steps(
                m, v, sgn, delta, base=base,
                d0={h: r["d"] for h, r in res.items()}, targets=redo)
            for h in redo:
                if h in res2:
                    res2[h]["warm_fallback"] = True
                    res[h] = res2[h]
            return (yield from self.weak_retry(m, v, sgn, res))
        res = yield from self.point_steps(m, v, sgn, delta)
        res = yield from self.weak_retry(m, v, sgn, res)
        retry = [h for h, r in res.items()
                 if not r["ok"] and r["why"] in RETRY_WHY
                 and displacement_um(r["d"], h, v, m.period) >= RETRY_MIN_UM]
        if not retry:
            return res
        base = {h: r["c"] for h, r in res.items() if r["ok"]}
        self.info("%s %.0f mm/s %s: re-measuring %s%s" % (
            m.name, v, "+" if sgn > 0 else "-",
            ", ".join("H%d" % h for h in retry),
            " around %s" % ", ".join("H%d" % h for h in sorted(base))
            if base else ""))
        res2 = yield from self.point_steps(
            m, v, sgn, delta, base=base,
            d0={h: r["d"] for h, r in res.items()}, targets=retry)
        for h in retry:
            r2 = res2.get(h)
            if r2 is not None and r2["ok"]:
                r2["retried"] = True
                res[h] = r2
            else:
                res[h]["why"] += " twice"
        return res

    def weak_retry(self, m, v, sgn, res):
        """Harmonics of WEAK_HARMONICS skipped as "weak probe response"
        (this time or, with WARM=1, last time) whose displacement matters:
        probed once more with WEAK_PROBE_MAG on a WEAK_CRUISE_S cruise,
        around the corrections that passed.  A generator like
        point_steps().  -> res"""
        weak = [h for h, r in res.items()
                if h in WEAK_HARMONICS and not r["ok"]
                and (r["why"] or "").startswith("weak probe response")
                and displacement_um(r["d"], h, v, m.period) >= RETRY_MIN_UM]
        if not weak:
            return res
        length, _ = self.plan(m, v, cruise_s=WEAK_CRUISE_S)
        base = {h: r["c"] for h, r in res.items() if r["ok"]}
        self.info("%s %.0f mm/s %s: %s weak, re-measuring with a %.0f mrad "
                  "probe on a longer cruise" % (
                      m.name, v, "+" if sgn > 0 else "-",
                      ", ".join("H%d" % h for h in weak), WEAK_PROBE_MAG * 1e3))
        # no d0: the long cruise measures the baseline better than the
        # first run did (the corrected harmonics barely change H1)
        res2 = yield from self.point_steps(
            m, v, sgn, None, base=base, targets=weak, probe=WEAK_PROBE_MAG,
            length=length)
        for h in weak:
            r2 = res2.get(h)
            if r2 is not None and r2["ok"]:
                r2["weak_retry"] = True
                res[h] = r2
            else:
                res[h]["weak_retry"] = "failed"
        return res

    def calibrate_motor(self, m, plan):
        if self.split and len(m.members) > 1:
            from . import split_calibrate
            tables, report, notes, info = split_calibrate.calibrate_group(
                self, m, plan)
            self.split_results[m.name] = {"tables": tables, "notes": notes,
                                          "info": info}
            return tables[m.name], report, notes[m.name]
        self.pc.idle()
        for name in m.members:
            self.pc.store.clear(name)
        measured = {(h, d): [] for h in self.hs for d in (0, 1)}
        report = []
        total = 2 * len(plan)
        i = 0
        for v, delta in plan:
            self.progress(m.name, v, 1, speeds=[p[0] for p in plan])
            both = self.drive(m, v, delta, {
                sgn: self.point_retry(m, v, sgn, delta) for sgn in (1, -1)})
            self.pc.idle()
            self.set_group(m, {})
            for sgn in (1, -1):
                res = both[sgn]
                i += 1
                d = 1 if sgn > 0 else 0
                parts = []
                live = {}
                for h in self.hs:
                    r = res.get(h)
                    if r is None:
                        continue
                    before = displacement_um(r["d"], h, v, m.period)
                    after = displacement_um(r["resid"], h, v, m.period)
                    tag = ""
                    if r["ok"]:
                        tag = "".join(t for t, on in (
                            ("(retry)", r.get("retried")),
                            ("(long probe)", r.get("weak_retry") is True),
                            ("(ref)", r.get("refined"))) if on)
                    else:
                        tag = "(skip: %s)" % r["why"]
                    parts.append("H%d %.2f->%.2f%s" % (h, before, after, tag))
                    report.append({
                        "stepper": m.name, "speed": v, "dir": sgn, "h": h,
                        "d": [r["d"].real, r["d"].imag],
                        "G": [r["G"].real, r["G"].imag],
                        "c": [r["c"].real, r["c"].imag],
                        "base": [r["base"].real, r["base"].imag],
                        "resid": [r["resid"].real, r["resid"].imag],
                        "noise": r["noise"], "ok": r["ok"],
                        "why": r["why"], "fit_rms": r["fit_rms"],
                        "retried": bool(r.get("retried")),
                        "refined": bool(r.get("refined")),
                        "disp_um": before, "resid_um": after})
                    for k in ("axes3d", "axes", "warm", "warm_fallback",
                              "weak_retry"):
                        if k in r:
                            report[-1][k] = r[k]
                    live[str(h)] = [round(before, 3), round(after, 3),
                                    bool(r["ok"])]
                    if r["ok"]:
                        weight = models.point_weight(r["G"], r["noise"])
                        measured[(h, d)].append((v, r["c"], weight))
                self.progress_step({"m": "cal", "s": m.name, "v": v,
                                    "d": sgn, "h": live})
                self.info("%s [%d/%d] %.0f mm/s %s: %s um" % (
                    m.name, i, total, v, "+" if sgn > 0 else "-",
                    ", ".join(parts)))
        vtop = max(v for v, _ in plan)
        tables, notes = models.build(
            self.model, measured, [v for v, _ in plan], vtop,
            models.low_hold(self.pc.steppers[m.name].fingerprint()),
            models.failed_from_report(report, self.hs),
            models.hold_max(m.period))
        return tables, report, notes

    def run(self):
        self.check_ready()
        plans = self.prepare()
        results, kept = self.measure_motors(plans)
        self.finish(plans, results, kept)

    def prepare(self):
        """Checks, plan and announcement: {stepper: [(speed, delta)]}."""
        pc = self.pc
        if len(self.hs) < len(pc.harmonics):
            pc.check_profile()
            bad = [n for n in self.names if n in pc.profile_problems]
            if bad:
                raise self.gcmd.error(
                    "%s: the saved calibration does not match the driver "
                    "setup; recalibrate all harmonics (omit HARMONICS=)"
                    % ", ".join(bad))
        plans = {n: self.speeds_for(self.motors[n], self.given_speeds,
                                    CAL_FE) for n in self.leaders}
        if self.warm:
            if self.axes3d:
                raise self.gcmd.error("WARM=1 needs AXES=along")
            self.prior = self.load_prior()
        if self.split:
            self.check_split()
        est = sum(len(p) * CAL_SEC_PER_SPEED for p in plans.values())
        self.info("phase correction calibration: %s, harmonics %s, model %s, "
                  "centre %s Z%.1f, about %.0f min" % (
                      ", ".join("%s %s mm/s" % (self.motors[n].label,
                                                ",".join("%g" % v for v, _
                                                         in plans[n]))
                                for n in self.leaders), self.hs, self.model,
                      "per motor group (IDEX)" if self.idex is not None
                      else "%.1f,%.1f" % (self.center[0], self.center[1]),
                      self.z, est / 60.0))
        for n in self.leaders:
            note = high_plan_note(self.motors[n], [v for v, _ in plans[n]],
                                  pc.store.copy(n) if pc.store.has(n)
                                  else None)
            if note:
                self.info("WARNING " + note)
                pc.prompt_lines.append("WARNING " + note)
        for n in self.leaders:
            if len(self.motors[n].members) > 1 and not self.split:
                self.info("%s turn together: calibrated as one group (the "
                          "same correction on every motor)"
                          % self.motors[n].label)
        for note in pc.group_notes:
            self.info("note: " + note)
        for n in self.names:
            tmc = pc.steppers[n].tmc
            semin = tmc.fields.get_field("semin") \
                if has_field(tmc, "semin") else 0
            # TMC2209/2226 in spreadCycle: CoolStep cannot act
            if semin and coolstep_possible(pc.steppers[n]):
                self.info("note: CoolStep is on for %s (semin=%d): the "
                          "current, and with it the motor error, changes "
                          "with load; see docs/troubleshooting.md" % (n,
                                                                     semin))
        return plans

    def measure_motors(self, plans):
        """Calibrate motor after motor; a motor's new tables replace its
        old ones as soon as it is done.  On an error every motor gets its
        previous tables back.  -> ({stepper: results}, [steppers kept])"""
        pc = self.pc
        saved = pc.store.snapshot()
        results = {}
        self.progress_start("calibration",
                            sum(2 * len(p) for p in plans.values()))
        kept = []
        ok = False
        try:
            self.begin()
            for name in self.leaders:
                m = self.motors[name]
                self.enter(m)
                pc.idle()
                pc.calibrating = name
                pc.calibrating_members = set(m.members)
                tables, report, notes = self.calibrate_motor(m, plans[name])
                results[name] = {"tables": tables, "report": report,
                                 "notes": notes}
                pc.idle()
                pc.calibrating = None
                pc.calibrating_members = set()
                if self.nothing_usable(name, tables):
                    # nothing usable measured: keep the previous calibration
                    kept.append(name)
                    pc.store.restore({n: saved[n] for n in m.members})
                    continue
                self.install(m, tables, saved)
            self.check_stop()       # a stop in the last point: keep the old
            ok = True
        finally:
            pc.calibrating = None
            pc.calibrating_members = set()

            def restore():
                if ok:
                    return
                try:
                    pc.store.restore(saved)
                except Exception:
                    pc.fatal("could not restore the tables after the "
                             "calibration - restart Klipper")
                    raise
            self.cleanup([pc.idle, restore, pc.idle, self.end], ok)
        return results, kept

    def check_split(self):
        """SPLIT=1: refuse what the split calibration does not support."""
        from . import split_calibrate
        if self.axes3d or self.warm:
            raise self.gcmd.error("SPLIT=1 needs AXES=along and no WARM=1")
        if len(self.hs) < len(self.pc.harmonics):
            # the group's frame covers all its tables: the harmonics kept
            # from before would lose their angle check
            raise self.gcmd.error("SPLIT=1 calibrates all harmonics (omit "
                                  "HARMONICS=)")
        frames = self.pc.group_frames()
        grouped = [n for n in self.leaders
                   if len(self.motors[n].members) > 1]
        if not grouped:
            raise self.gcmd.error("SPLIT=1: no motor group to split (it "
                                  "is for motors that turn together)")
        for n in grouped:
            why = split_calibrate.check(self, self.motors[n], frames)
            if why:
                raise self.gcmd.error(why)

    def nothing_usable(self, name, tables):
        """Keep the previous calibration: no usable point, or (SPLIT=1) a
        member without any - a group is corrected as a whole or not at
        all."""
        split = self.split_results.get(name)
        if split is None:
            return not any(tables.values())
        return not all(any(t.values()) for t in split["tables"].values())

    def split_report(self, n):
        """The report's "split" entry of a group (None without SPLIT=1)."""
        r = self.split_results.get(n)
        if r is None:
            return None
        return dict(r["info"], tables={
            mb: {"%d-%s" % (h, "pos" if d else "neg"): t
                 for (h, d), t in tabs.items()}
            for mb, tabs in r["tables"].items()})

    def install(self, m, tables, saved):
        """The group's new tables on every member (harmonics not calibrated
        now keep each member's tables)."""
        pc = self.pc
        when = time.strftime("%Y-%m-%d %H:%M:%S")
        new = {d: {h: tables.get((h, d), []) for h in self.hs}
               for d in (0, 1)}
        split = self.split_results.get(m.name)
        for name in m.members:
            if split:
                mine = {d: {h: split["tables"][name].get((h, d), [])
                            for h in self.hs} for d in (0, 1)}
            else:
                mine = m.member_tables(name, new)
            old = saved[name][0]
            prov = {"fingerprint": pc.steppers[name].fingerprint(),
                    "calibrated": when, "model": self.model,
                    "source": self.session}
            group = m.group_entry(name)
            if group and split:
                # each motor its own table: independent of the angle
                # between them (offset: the one at the calibration, for
                # information)
                group.update(frame="split", rel=1)
            if group:
                prov["group"] = group
            pc.store.replace(name, {d: {h: (
                mine[d][h] if h in self.hs else old[d][h])
                for h in pc.harmonics} for d in (0, 1)}, prov)

    def finish(self, plans, results, kept):
        """Enable and save the profile, write the report, summarise.  The
        correction is switched on when new tables were accepted; when every
        motor kept its previous calibration it stays as it was (off after a
        DISABLE)."""
        pc = self.pc
        accepted = [n for n in results if n not in kept]
        # where interpolation between the calibration speeds is a guess
        checks = {n: models.interval_checks(r["report"],
                                            self.motors[n].period)
                  for n, r in results.items()}
        pc.idle()
        pc.forced = False
        pc.check_profile()
        if accepted:
            pc.enabled = pc.store.has()
        pc.idle()
        saved, path = self.save_result()
        try:
            rep = self.write_json("calibration", {
                "session": self.session, "harmonics": self.hs,
                "runs": self.run_log,
                "axes": "auto" if getattr(self, "axes_auto", False) else (
                    "3d" if self.axes3d else "along"),
                "warm": sorted(self.prior) if self.prior else None,
                "model": self.model,
                "center": list(self.center), "accel": self.accel,
                "groups": {n: self.motors[n].members for n in self.leaders
                           if len(self.motors[n].members) > 1},
                "steppers": {n: {
                    "members": self.motors[n].members,
                    "member_frames": {
                        mb: dict(self.motors[n].group_entry(mb), **(
                            {"frame": "split", "rel": 1}
                            if n in self.split_results else {}))
                        for mb in self.motors[n].members[1:]},
                    "speeds": [v for v, _ in plans[n]],
                    "period_mm": self.motors[n].period,
                    "accel_chip": self.motors[n].chip_name,
                    "where": self.motors[n].where(),
                    "accel": self.motors[n].accel,
                    "fingerprint": pc.steppers[n].fingerprint(),
                    "fingerprints": {mb: pc.steppers[mb].fingerprint()
                                     for mb in self.motors[n].members},
                    "report": r["report"], "tables": {
                        "%d-%s" % (h, "pos" if d else "neg"): t
                        for (h, d), t in r["tables"].items()},
                    "notes": {"%d-%s" % (h, "pos" if d else "neg"): t
                              for (h, d), t in r["notes"].items()},
                    "interval_checks": checks[n],
                    "split": self.split_report(n)}
                    for n, r in results.items()}})
        except self.printer.command_error as e:
            rep = "NOT WRITTEN (%s)" % e
        lines = ["phase correction calibration %s; profile %s, report %s "
                 "(+ .png)" % (("saved" if saved else "done") + (
                     ", correction enabled" if pc.enabled
                     else ", correction off"), path, rep)]
        for n, r in results.items():
            ok_pts = [x for x in r["report"] if x["ok"]]
            label = self.motors[n].label
            if n in kept:
                lines.append("%s: no usable point - previous calibration "
                             "kept" % label)
                pc.prompt_lines.append("%s: no usable point, previous "
                                       "calibration kept" % label)
            elif ok_pts:
                k = metrics.calibration_summary(r["report"])
                pc.prompt_lines.append(
                    "%s: motor vibration %+.0f%% estimated during the run "
                    "(%d/%d points)" % (label, 100.0 * k["change"], k["ok"],
                                        k["n"]))
                lines.append("%s: %d/%d points corrected (%d refined)\n"
                             "  in-run estimate %+.0f%% (%g-%g mm/s, %.2f -> "
                             "%.2f um, skipped points unchanged), weakest "
                             "%g mm/s %+.0f%%" % (
                                 label, k["ok"], k["n"], k["refined"],
                                 100.0 * k["change"], k["lo"], k["hi"],
                                 k["off_um"], k["on_um"],
                                 k["worst"]["speed"],
                                 100.0 * k["worst"]["change"]))
            note = models.interval_note(label, checks[n])
            if note:
                lines.append(self._warn(note))
            if self.model != "table":
                lines += ["  %s %s: %s" % (n, "H%d%s" % (
                    h, "+" if d else "-"), t)
                    for (h, d), t in sorted(r["notes"].items())
                    if t.startswith("static")]
        if pc.profile_problems:
            lines.append("correction stays off for %s (profile mismatch)"
                         % pc.problem_text())
        for note in (self.current_note(), self.mode_note(),
                     self.driver_note(),
                     self.axes_note()):
            if note:
                lines.append(note)
        lines.append("PHASE_CORRECTION_VERIFY measures the real effect "
                     "(on vs off).")
        self.info("\n".join(lines))
