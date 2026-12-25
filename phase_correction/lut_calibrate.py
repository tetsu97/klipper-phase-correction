# Microstep table (MSLUT) calibration: the static H4 angle offset that
# cancels a motor's own fourth-harmonic error in the driver itself.
#
# Why: the H4 error of a hybrid stepper is mostly static (detent and
# magnetic non-linearity), so a constant offset eps*sin(4*theta) in the
# driver's current table removes it at every speed with no host or MCU
# load - also at low speeds, where the step-timing correction is weak.
# The table can only carry sine phase (quarter-wave symmetry); the cosine
# part stays and is reported.
#
# Method (per motor, correction off, H4 lock-in like the calibration):
# per speed and direction three cruises with the current table (eps0) and
# with tables eps0 +- STEP; z = a + G*eps by least squares, where eps is
# the offset each written table really carries after rounding to whole
# LSB (mslut.achieved).  Optimum over real eps: eps* = -Re(conj(G) a)/|G|^2.
# The points are combined with inverse-variance weights (|G|/noise)^2 and
# a weighted median.  Speeds put H4 at 30..100 Hz by default, where it is
# large and the accelerometer sees it well.
#
# Nothing persistent is changed: the result is a set of driver_* lines for
# printer.cfg.  After putting them in, run PHASE_CORRECTION_CALIBRATE
# (the profile records the table and refuses tables from another one).
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
import math

import numpy as np

from .settings import finite_param
from . import mslut
from .actuators import LutActuator, capabilities
from .models import point_weight
from .speeds import LUT_SEC_PER_RUN
from .measure import (
    FIT_RMS_MAX,
    SNR_PROBE,
    Runner,
    displacement_um,
    fit_line,
    parse_speeds)

LUT_F4 = (30.0, 40.0, 50.0, 65.0, 80.0, 100.0)   # Hz of H4
STEP = 0.006           # rad, probe offset around the current table
H = 4


def sensorless(pc, name):
    """True if this stepper's own driver is a homing endstop
    (endstop_pin: tmc5160_stepper_x:virtual_endstop in any section: its
    rail, or a [carriage ...] of generic_cartesian)."""
    try:
        settings = pc.printer.lookup_object("configfile").get_status(
            pc.reactor.monotonic())["settings"]
    except Exception:
        return False
    st = getattr(pc, "steppers", {}).get(name)
    # Klipper names the pin chip <driver>_<last word of the section>
    chip = "%s_%s:virtual_endstop" % (
        st.driver_name() if st is not None else "", name.split()[-1])
    for sec in settings.values():
        pin = str(sec.get("endstop_pin", "")).lstrip("^~!").strip()
        if pin.endswith(chip) and pin.startswith("tmc"):
            return True
    return False


def sg_option(driver):
    """The config option that sets this driver's StallGuard threshold."""
    return {"tmc2209": "driver_SGTHRS", "tmc2226": "driver_SGTHRS",
            "tmc2240": "driver_SG4_THRS (or driver_SGT with sg4 off)",
            "tmc5262": "driver_SG4_THRS"}.get(driver, "driver_SGT")


def weighted_median(xs, ws):
    order = sorted(range(len(xs)), key=lambda i: xs[i])
    half = 0.5 * sum(ws)
    acc = 0.0
    for i in order:
        acc += ws[i]
        if acc >= half:
            return xs[i]
    return xs[order[-1]]


def fit_point(xs, zs):
    """z = a + G*x (x real): (a, G, rms, eps*, residual at eps*)."""
    a, G, rms = fit_line(xs, zs)
    if abs(G) == 0:
        return a, G, rms, None, None
    eps = -float(np.real(np.conj(G) * a)) / abs(G) ** 2
    return a, G, rms, eps, a + G * eps


class LutCalibration(Runner):
    def __init__(self, pc, gcmd):
        Runner.__init__(self, pc, gcmd)
        self.given_speeds = parse_speeds(gcmd, "SPEEDS", None)
        self.step = finite_param(gcmd, "STEP", STEP, minval=0.002, maxval=0.02)
        if any(len(g) > 1 for g in self.groups):
            raise gcmd.error("PHASE_CORRECTION_CALIBRATE_LUT: not supported "
                             "with motor groups (%s) yet" % ", ".join(
                                 " + ".join(g) for g in self.groups
                                 if len(g) > 1))

    def run(self):
        self.check_ready()
        pc = self.pc
        for n in self.names:
            why = capabilities(pc.steppers[n]).get("lut_static")
            if why is not True:
                raise self.gcmd.error("%s: %s" % (n, why))
        lut = LutActuator(pc, self.names)
        eps0 = dict((n, lut.offset_of(lut.orig[n])[H]) for n in self.names)
        # the three tables per motor: centre and +-STEP, all inside the
        # limit and all from this encoder (a custom table from elsewhere
        # may differ in more than H4), and really different after rounding
        # The installed table is the centre ({}) when it is a consistent
        # table without H8 inside the probe range, so "now" is what the
        # printer has; else the centre is re-encoded from its H4 offset
        probes, self.centre_replaced = {}, {}
        for n in self.names:
            orig = lut.orig[n]
            c = min(max(eps0[n], -mslut.LUT_MAX + self.step),
                    mslut.LUT_MAX - self.step)
            keep = (not mslut.problems(orig) and c == eps0[n]
                    and abs(lut.offset_of(orig).get(8, 0.0)) < 0.001)
            self.centre_replaced[n] = not keep
            probes[n] = [{} if keep else {H: c}, {H: c + self.step},
                         {H: c - self.step}]
            xs = [LutActuator.offset_of(mslut.table(t)[0] if t else orig)[H]
                  for t in probes[n]]
            xs.sort()
            if min(b - a for a, b in zip(xs, xs[1:])) < self.step / 2.0:
                raise self.gcmd.error(
                    "%s: STEP=%g gives tables that differ by only %.1f mrad "
                    "after rounding - use a larger STEP" % (
                        n, self.step, 1000 * min(
                            b - a for a, b in zip(xs, xs[1:]))))
        # only speeds where the accelerometer sees H4
        plans = {n: [(v, dl) for v, dl in self.speeds_for(
            self.motors[n], self.given_speeds, [f / H for f in LUT_F4])
            if self.motors[n].measurable(H, v)] for n in self.names}
        for n, p in plans.items():
            if not p:
                raise self.gcmd.error("%s: H4 is above the accelerometer's "
                                      "band at every speed" % n)
        n_runs = sum(len(p) for p in plans.values()) * 2 * 3
        self.info("phase correction MSLUT calibration (H4, correction off): "
                  "%s, %d runs, about %.0f min" % (
                      ", ".join("%s %s mm/s (table now %+.1f mrad)" % (
                          n, ",".join("%g" % v for v, _ in plans[n]),
                          1000 * eps0[n]) for n in self.names),
                      n_runs, n_runs * LUT_SEC_PER_RUN / 60.0))
        self.progress_start("lut", n_runs)
        was_enabled = pc.enabled
        points = {n: [] for n in self.names}
        ok = False
        try:
            self.begin()
            if pc.enabled:
                pc.set_enabled(False)
            for n in self.names:
                m = self.motors[n]
                self.enter(m)
                tables = probes[n]
                for v, delta in plans[n]:
                    for sgn in (1, -1):
                        xs, zs, noise = [], [], []
                        for t in tables:
                            self.progress(n, v, sgn)
                            pc.idle()
                            x = lut.apply_offset(n, t)[H]
                            cap = self.cruise(m, v, sgn, delta, tag={
                                "lut_h%d" % H: x})
                            z, nz, _ = self.lockin(m, cap, v, [H])
                            xs.append(x)
                            zs.append(z[H])
                            noise.append(nz)
                            self.progress_step({"m": "lut", "s": n, "v": v,
                                                "d": sgn})
                        points[n].append(self.point(m, v, sgn, xs, zs,
                                                    float(np.median(noise))))
                pc.idle()
                lut.restore(n)
                self.reseed_restored(m)
            self.check_stop()
            ok = True
        finally:
            def restore():
                for n in self.names:
                    try:
                        lut.restore(n)
                    except Exception:
                        logging.exception("phase_correction: restore MSLUT "
                                          "%s", n)
                        pc.fatal("could not restore the microstep table of "
                                 "%s after the MSLUT calibration - restart "
                                 "Klipper" % n)
            self.cleanup([pc.idle, restore,
                          lambda: pc.set_enabled(was_enabled), self.end], ok)
        result, lines = {}, []
        for n in self.names:
            result[n] = self.combine(n, points[n], eps0[n],
                                     self.motors[n].period)
            lines += result[n]["text"]
        try:
            path = self.write_json("lut", {
                "harmonic": H, "step": self.step,
                "steppers": {n: dict(result[n], points=points[n],
                                     table_now=eps0[n],
                                     speeds=[v for v, _ in plans[n]],
                                     fingerprint=pc.steppers[n].fingerprint())
                             for n in self.names}})
        except self.printer.command_error as e:
            path = "NOT WRITTEN (%s)" % e
        homing = [n for n in self.names
                  if result[n].get("eps") is not None and sensorless(pc, n)]
        if homing:
            lines.append(
                "%s home%s sensorless: a custom table stays in the driver "
                "while homing and changes the StallGuard reading - after "
                "putting the lines in, home with a hand on the power switch "
                "and adjust %s if it triggers too early or not at all" % (
                    ", ".join(homing), "s" if len(homing) == 1 else "",
                    "; ".join(sorted(set(
                        sg_option(pc.steppers[n].driver_name())
                        for n in homing)))))
        lines.append("report %s - nothing was changed; put the lines in "
                     "printer.cfg, restart, then PHASE_CORRECTION_CALIBRATE"
                     % path)
        self.info("\n".join(lines))

    def point(self, m, v, sgn, xs, zs, nz):
        a, G, rms, eps, rest = fit_point(xs, zs)
        why = None
        if eps is None or abs(G) * self.step <= SNR_PROBE * nz:
            why = "weak response"
        elif rms > FIT_RMS_MAX * abs(G) * self.step:
            why = "inconsistent"
        elif abs(eps) > mslut.LUT_MAX:
            why = "offset too large"
        return {"speed": v, "dir": sgn, "x": xs,
                "z": [[float(z.real), float(z.imag)] for z in zs],
                "noise": nz, "a": [float(a.real), float(a.imag)],
                "G": [float(G.real), float(G.imag)],
                "eps": eps, "ok": why is None, "why": why,
                "now_um": displacement_um(zs[0], H, v, m.period),
                "best_um": (displacement_um(rest, H, v, m.period)
                            if rest is not None else None),
                "weight": point_weight(G, nz) if nz > 0 else 0.0}

    def combine(self, n, pts, eps0, period):
        ok = [p for p in pts if p["ok"]]
        text = []
        if not ok:
            text.append("%s: no usable point (H4 too small or too noisy) - "
                        "keep the current table" % n)
            return {"eps": None, "text": text}
        eps = weighted_median([p["eps"] for p in ok],
                              [p["weight"] for p in ok])
        spread = [p["eps"] for p in ok]
        f, note = mslut.table({H: eps})
        got = LutActuator.offset_of(f)[H]
        now = math.sqrt(sum(p["now_um"] ** 2 for p in ok) / len(ok))
        # expected residual with the one table really written (not each
        # point's own optimum)
        best = math.sqrt(sum(displacement_um(
            complex(*p["a"]) + complex(*p["G"]) * got, H, p["speed"],
            period) ** 2 for p in ok) / len(ok))
        text.append("%s: H4 offset %+.1f mrad (table now %+.1f; points "
                    "%d/%d, range %+.1f..%+.1f); H4 RMS over the points "
                    "%.2f%s -> ~%.2f um (rest = cosine part the table cannot "
                    "carry)" % (n, 1000 * eps, 1000 * eps0, len(ok),
                                len(pts), 1000 * min(spread),
                                1000 * max(spread), now,
                                " (with the table re-encoded from its H4, "
                                "not the installed one)"
                                if getattr(self, "centre_replaced", {}).get(n)
                                else "", best))
        for p in pts:
            if not p["ok"]:
                text.append("  %5.1f mm/s %+d: skipped (%s)"
                            % (p["speed"], p["dir"], p["why"]))
        cfg = mslut.config_lines(f)
        text.append("  [tmc... %s] lines (table %s, really %+.1f mrad):"
                    % (n, note, 1000 * got))
        text += ["  " + c for c in cfg]
        return {"eps": eps, "eps_written": got, "note": note,
                "rms_now_um": now, "rms_best_um": best, "config": cfg,
                "text": text}
