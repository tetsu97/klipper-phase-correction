# PHASE_CORRECTION_TRIM: scale the correction to the motor's error now
#
# The motor's angle error changes in size, not in shape, with the motor
# temperature (heated-chamber series on a TMC2240 CoreXY, cold / motor
# 61 C / 87 C: the residual of a cold calibration turned to almost exactly
# minus the uncorrected error, H2 4 % and 9 % smaller, about -0.13 %/C,
# close to the remanence coefficient of NdFeB magnets).  A short off/on
# measurement finds the scale of the whole correction that fits now; it is
# kept until a restart or a new calibration (the profile is not changed).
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


class Trim(Verification):
    def __init__(self, pc, gcmd):
        if gcmd.get("ARMS", None) is not None:
            raise gcmd.error("TRIM measures off and on; no ARMS=")
        Verification.__init__(self, pc, gcmd)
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

    def run(self):
        self.check_ready()
        if self.by_moves or self.sweep:
            raise self.gcmd.error("TRIM: no MOVES= / SWEEP=")
        plans, arm_tabs = self.prepare()
        pc = self.pc
        # the on arm runs with the current gain
        g0 = dict((n, pc.trim_gain(n)) for n in self.names)
        rows, _ = self.measure_arms(plans, arm_tabs)
        self.check_stop()
        lines, result = [], {}
        pc.idle()
        for lead in self.leaders:
            m = self.motors[lead]
            members = [n for n in m.members if n in self.names] or [lead]
            fit = best_gain(cells_of(rows, lead, pc.harmonics))
            if fit is None:
                lines.append("%s: the correction is not measurable at %s "
                             "mm/s - nothing changed (try SPEEDS= where the "
                             "verification shows the strongest harmonics)"
                             % (m.label, ",".join("%g" % v for v, _ in
                                                   plans[lead])))
                continue
            f, before, after = fit
            g = g0[lead] * f
            clamped = min(max(g, TRIM_MIN), TRIM_MAX)
            for n in members:
                pc.set_trim(n, round(clamped, 4))
            result[lead] = {"gain": round(clamped, 4),
                            "fitted": round(g, 4), "previous": g0[lead],
                            "members": members,
                            "residual_um": [round(before, 3),
                                            round(after, 3)]}
            lines.append(
                "%s: correction x%.3f (was x%.3f%s); motor harmonics at "
                "these speeds %.2f -> ~%.2f um" % (
                    m.label, clamped, g0[lead],
                    "" if clamped == g else ", fit x%.3f outside %.2f..%.2f"
                    % (g, TRIM_MIN, TRIM_MAX), before, after))
        try:
            path = self.write_json("trim", {
                "steppers": list(self.names), "rows": rows,
                "speeds": {n: [v for v, _ in p] for n, p in plans.items()},
                "result": result})
        except self.printer.command_error as e:
            path = "NOT WRITTEN (%s)" % e
        lines.append("kept until a restart or a new calibration (profile "
                     "unchanged); report %s" % path)
        self.info("phase correction trim:\n" + "\n".join(lines))
