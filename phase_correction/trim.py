# PHASE_CORRECTION_TRIM: scale the correction to the motor's error now
#
# The motor's angle error changes in size, not in shape, with the motor
# temperature (heated-chamber series on a TMC2240 CoreXY, cold / motor
# 61 C / 87 C: the residual of a cold calibration turned to almost exactly
# minus the uncorrected error, H2 4 % and 9 % smaller, about -0.13 %/C,
# close to the remanence coefficient of NdFeB magnets).  A short off/on
# measurement finds the scale of the whole correction that fits now; it is
# kept until a restart, LOAD or a new calibration (the profile is not
# changed).
#
# Per motor (group), speed, direction and harmonic: off = the motor's error
# e (through the mechanics), C = on - off = what the correction does at the
# current gain g0.  The best gain g minimises sum |off + (g/g0) C|^2:
#   g/g0 = -Re(sum conj(C) off) / sum |C|^2
# in displacement units, so a strong speed counts more.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math

from .speeds import default_speeds
from .profiles import TRIM_MAX, TRIM_MIN
from .verify import Verification

# speeds: the verification speeds at or below this (the strong low-speed
# harmonics), at most TRIM_N of them
TRIM_VMAX = 60.0
TRIM_N = 4
MIN_SNR = 3.0          # uncorrected harmonic over its noise
MIN_EFFECT = 0.3       # |C| / |off|: the correction must act there
# the fitted gain is checked back to back against the current one and kept
# only when the sum improves and no speed/direction gets worse (the joint
# calibration's rule): one gain fits when the motor's error changed in
# size (heated-chamber series: x0.91-0.92 at every speed), not when the
# tables miss at one speed (black2 X: x1.14 at 21 mm/s, x1.04 at 44 mm/s;
# the fit x1.095 took 44 mm/s from 0.45 to 0.89 um)
WORSE_RATIO = 1.25
WORSE_NOISE = 2.0
NO_CHANGE = 0.02       # |g/g0 - 1| below this: the correction already fits


def trim_speeds(base):
    """Up to TRIM_N of these speeds at or below TRIM_VMAX, spread over
    them (the lowest one if none is that slow)."""
    base = sorted(base)
    vs = [v for v in base if v <= TRIM_VMAX] or base[:1]
    step = max(1, int(math.ceil(len(vs) / float(TRIM_N))))
    return vs[::step][:TRIM_N]


def best_gain(cells):
    """cells: [(off, C)] complex in displacement units -> (g/g0, before,
    after) RSS, or None if the correction does not act measurably."""
    num = sum((c.conjugate() * o).real for o, c in cells)
    den = sum(abs(c) ** 2 for o, c in cells)
    if not cells or den <= 0:
        return None
    f = -num / den
    before = math.sqrt(sum(abs(o + c) ** 2 for o, c in cells))
    after = math.sqrt(sum(abs(o + f * c) ** 2 for o, c in cells))
    return f, before, after


def _h(d, h):
    """Per-harmonic value: int keys in the live rows, str in a report."""
    d = d or {}
    return d.get(h, d.get(str(h)))


def judge(rows, name, hs=None):
    """Back-to-back rows of arms "on" (current gain) and "trim" (fitted)
    -> (keep, rss_on, rss_trim, [worse cells "speed+/-"]).  hs: the
    harmonics "disp_harm" counts (the motor's own; None: all in the row)
    - the noise it is weighed against is theirs, not that of a harmonic
    the motor does not correct."""
    cells = {}
    for r in rows:
        if r["stepper"] != name or r["arm"] not in ("on", "trim"):
            continue
        c = cells.setdefault((r["speed"], r["dir"]), {"on": [], "trim": [],
                                                      "noise": []})
        c[r["arm"]].append(r["disp_harm"])
        nz = r.get("noise_h") or {}
        c["noise"].append(math.sqrt(sum(
            x * x for h, x in nz.items()
            if hs is None or h in hs or str(h) in [str(q) for q in hs])))
    s_on = s_tr = 0.0
    worse = []
    for (v, d), c in sorted(cells.items()):
        if not c["on"] or not c["trim"]:
            continue
        a = sum(c["trim"]) / len(c["trim"])
        b = sum(c["on"]) / len(c["on"])
        n = sum(c["noise"]) / len(c["noise"])
        s_on += b * b
        s_tr += a * a
        if a > WORSE_RATIO * b + WORSE_NOISE * n:
            worse.append("%g%s" % (v, "+" if d > 0 else "-"))
    rss_on, rss_tr = math.sqrt(s_on), math.sqrt(s_tr)
    return (s_on > 0 and rss_tr < rss_on and not worse, rss_on, rss_tr,
            worse)


def cells_of(rows, name, harmonics):
    """[(off, C)] of one motor: per speed, direction and harmonic the mean
    complex lock-in of the off and on runs, in um (disp_h / |z_h|)."""
    out = []
    keys = sorted({(r["speed"], r["dir"]) for r in rows
                   if r["stepper"] == name})
    for v, d in keys:
        for h in harmonics:
            arm = {}
            for a in ("off", "on"):
                rs = [r for r in rows if r["stepper"] == name and
                      r["speed"] == v and r["dir"] == d and r["arm"] == a
                      and _h(r.get("z_h"), h) is not None
                      and _h(r.get("disp_h"), h) is not None]
                if not rs:
                    break
                zs = [complex(*_h(r["z_h"], h)) for r in rs]
                z = sum(zs) / len(zs)
                # um per lock-in unit, from the runs' own displacement
                scale = [_h(r["disp_h"], h) / abs(zr)
                         for r, zr in zip(rs, zs) if abs(zr) > 0]
                if not scale:
                    break
                noise = max(_h(r.get("noise_h"), h) or 0.0 for r in rs)
                arm[a] = (z * sum(scale) / len(scale), noise)
            if len(arm) < 2:
                continue
            (off, noise), (on, _) = arm["off"], arm["on"]
            c = on - off
            if abs(off) < MIN_SNR * noise or abs(c) < MIN_EFFECT * abs(off):
                continue
            out.append((off, c))
    return out


def largest_fitting(gain, previous, fits):
    """'gain', or less in steps of 0.005 until the tables take it; down to
    the previous gain, which is in use and is not asked for again.  Rounded
    before the comparison: a previous gain with more than four digits could
    round up to one that is refused again, for ever."""
    while gain > previous and not fits(gain):
        gain = max(round(gain - 0.005, 4), previous)
    return gain


class Trim(Verification):
    PRINT_OK = True          # ALLOW_PRINT=1: in PRINT_START after a soak
    MIN_REPEATS = 1

    def __init__(self, pc, gcmd):
        if gcmd.get("ARMS", None) is not None:
            raise gcmd.error("TRIM measures off and on; no ARMS=")
        Verification.__init__(self, pc, gcmd)
        if getattr(self, "add_midpoints", False):
            raise gcmd.error("MIDPOINTS=1 requires VERIFY")
        why = getattr(pc, "joint_mix", lambda names: None)(self.names)
        if why:
            raise gcmd.error(why)
        self.arms = ["off", "on"]
        self.luts = {}
        # black2 cold: REPEATS=1 x0.97 (first run after a restart) / 1.078
        # / 1.078, REPEATS=3 x1.073 / 1.082
        self.repeats = gcmd.get_int("REPEATS", 2, minval=1, maxval=5)
        self.explicit = gcmd.get("SPEEDS", None) is not None

    def speeds_for(self, m, given, default_fe):
        # verify_speeds unset: the verification's speeds of this motor
        if not self.explicit:
            given = trim_speeds(given or default_speeds(m.period,
                                                        default_fe))
        return Verification.speeds_for(self, m, given, default_fe)

    def arm_tables(self, arm, name):
        # "trim": the current tables at the fitted gain (set_arm)
        return Verification.arm_tables(self, "on" if arm == "trim" else arm,
                                       name)

    def set_arm(self, arm, arm_tabs):
        if arm in ("on", "trim"):
            # the tables are pushed by set_arm's replace() with this gain
            gains = self.fitted if arm == "trim" else self.g0
            for n in self.names:
                self.pc.store.set_trim(n, gains.get(n, self.g0[n]),
                                       push=False)
        Verification.set_arm(self, arm, arm_tabs)

    def run(self):
        self.check_ready()
        if self.by_moves or self.sweep:
            raise self.gcmd.error("TRIM: no MOVES= / SWEEP=")
        plans, arm_tabs = self.prepare()
        pc = self.pc
        # the on arm runs with the current gain
        self.g0 = dict((n, pc.trim_gain(n)) for n in self.names)
        self.fitted = {}
        self.final = {}
        try:
            self._run(plans, arm_tabs)
        finally:
            # whatever happened: the gains from before, unless one is kept
            pc.idle()
            for n in self.names:
                pc.set_trim(n, self.final.get(n, self.g0[n]))

    def _run(self, plans, arm_tabs):
        g0 = self.g0
        rows, _ = self.measure_arms(plans, arm_tabs)
        self.check_stop()
        lines, result, fits = [], {}, {}
        for lead in self.leaders:
            m = self.motors[lead]
            members = [n for n in m.members if n in self.names] or [lead]
            fit = best_gain(cells_of(rows, lead, self.motor_hs(lead)))
            if fit is None:
                lines.append("%s: the correction is not measurable at %s "
                             "mm/s - nothing changed (try SPEEDS= where the "
                             "verification shows the strongest harmonics)"
                             % (m.label, ",".join("%g" % v for v, _ in
                                                   plans[lead])))
                continue
            f, before, after = fit
            g = g0[lead] * f
            clamped = round(min(max(g, TRIM_MIN), TRIM_MAX), 4)
            result[lead] = {"fitted": round(g, 4), "previous": g0[lead],
                            "gain": g0[lead], "members": members,
                            "residual_um": [round(before, 3),
                                            round(after, 3)]}
            # a larger gain than the tables' limits allow would be refused
            # (and end the command, in PRINT_START the print)
            clamped = largest_fitting(clamped, g0[lead], lambda x: all(
                self.pc.store.fits_trim(n, x) for n in members))
            if abs(clamped / g0[lead] - 1.0) < NO_CHANGE:
                lines.append("%s: fits as it is (fit x%.3f, x%.3f stays)"
                             % (m.label, g, g0[lead]))
                continue
            fits[lead] = (clamped, g, members)
            for n in members:
                self.fitted[n] = clamped
        check = []
        if fits:
            # back to back: the current gain against the fitted one
            self.arms = ["on", "trim"]
            leaders, self.leaders = self.leaders, [n for n in self.leaders
                                                   if n in fits]
            try:
                check, _ = self.measure_arms(
                    plans, {(a, n): self.arm_tables(a, n)
                            for a in self.arms for n in self.names})
            finally:
                self.leaders = leaders
            self.check_stop()
        for lead, (clamped, g, members) in fits.items():
            m = self.motors[lead]
            keep, r_on, r_tr, worse = judge(check, lead,
                                            self.motor_hs(lead))
            result[lead].update(gain=clamped if keep else g0[lead],
                                check_um=[round(r_on, 3), round(r_tr, 3)],
                                worse=worse)
            if keep:
                for n in members:
                    self.final[n] = clamped
            lines.append(
                "%s: fit x%.3f%s; check %.2f -> %.2f um%s: %s" % (
                    m.label, g, "" if clamped == round(g, 4) else
                    " (limited to x%.3f)" % clamped, r_on, r_tr,
                    ", worse at %s mm/s" % " ".join(worse) if worse else "",
                    "correction x%.3f (was x%.3f)" % (clamped, g0[lead])
                    if keep else
                    "not kept, x%.3f stays - the motor's error changed in "
                    "shape, not only in size (recalibrate if the "
                    "verification got worse)" % g0[lead]))
        try:
            path = self.write_json("trim", {
                "steppers": list(self.names), "rows": rows,
                "check_rows": check,
                "speeds": {n: [v for v, _ in p] for n, p in plans.items()},
                "result": result})
        except self.printer.command_error as e:
            path = "NOT WRITTEN (%s)" % e
        lines.append("kept until a restart, LOAD or a new calibration "
                     "(profile unchanged); report %s" % path)
        self.info("phase correction trim:\n" + "\n".join(lines))
