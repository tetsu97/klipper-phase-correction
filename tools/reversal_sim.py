#!/usr/bin/env python3
# What the correction's fade and direction switch add to the commanded
# motor position while a motor reverses at a constant acceleration
# (docs/tools.md).  Python copy of phase_sk.c ps_shift() with the tables of
# a calibration report.  Needs numpy.
#
#   tools/reversal_sim.py calibration-*.json [--stepper stepper_x]
#       [--accels 3000,7000,10600,15000] [--speed-min 2 --speed-full 10
#       --blend-band 10] [--compare 5,60]
#
# The angle is frozen at the crossing, so only the switching moves the
# correction (gain, direction blend, table lookup): the angle-driven part
# cancels the motor's own ripple and is no disturbance.  Reported: the
# peak acceleration of that switching (1 kHz low-pass as a stand-in for
# the motor and belt), worst over 16 crossing angles, against the move's
# own acceleration, and the velocity glitch.  A model, not a measurement:
# tools/direction_test.py measures it on the printer.
#
# --speed-min/--speed-full/--blend-band: the printer's values in motor mm/s
# (default: the plugin's 0.625 / 3 / 3 Hz electrical, i.e. 0.5 / 2.4 / 2.4
# mm/s at a 0.8 mm period; 2.5 / 12.5 / 12.5 Hz before 0.13.1);
# --compare MIN,FULL adds a second fade band.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import argparse
import json
import math

import numpy as np

H = (1, 2, 4, 8)


def smooth(u):
    u = np.clip(u, 0.0, 1.0)
    return u * u * (3 - 2 * u)


def load(path, stepper):
    st = json.load(open(path))["steppers"][stepper]
    tables, per = st["tables"], float(st.get("period_mm") or 0.8)
    k = 2 * math.pi / per
    out = {}
    for d, key in ((0, "neg"), (1, "pos")):
        for h in H:
            rows = tables.get("%d-%s" % (h, key)) or []
            if rows:
                out[(d, h)] = (np.array([r[0] for r in rows]),
                               np.array([r[1] for r in rows]) / k,
                               np.array([r[2] for r in rows]))
    return out, per


def s_of(tab, per, pos, v, a, mode, p):
    av = np.abs(v)
    if mode == "time":
        tt = av / abs(a)
        gain = smooth((tt - p["tg0"]) / (p["tg1"] - p["tg0"]))
        gain = np.where(av > p["vmin"], gain, 0.0)
        w = smooth((np.sign(v) * tt + p["tb"]) / (2 * p["tb"]))
    else:
        vmin, vfull, vband = p["vmin"], p["vfull"], p["vband"]
        gain = np.where(av > vmin, smooth((av - vmin) / (vfull - vmin)), 0.0)
        w = smooth((v + vband) / (2 * vband))
    angle = 2 * math.pi / per * pos
    s = np.zeros_like(v)
    for (d, h), (tv, mag, pha) in tab.items():
        wd = w if d else 1 - w
        s += wd * np.interp(av, tv, mag) * np.sin(h * angle
                                                  + np.interp(av, tv, pha))
    return gain * s


def lowpass(x, dt, fc=1000.0, zeta=0.7):
    wn = 2 * math.pi * fc
    y = np.zeros_like(x)
    y[0] = x[0]
    yd = 0.0
    for i in range(1, len(x)):
        ydd = wn * wn * (x[i] - y[i - 1]) - 2 * zeta * wn * yd
        yd += ydd * dt
        y[i] = y[i - 1] + yd * dt
    return y


def peak(tab, per, a, mode, p, vspan):
    """Worst over 16 crossing angles; the window covers +-vspan mm/s plus
    a margin for the filter to settle."""
    T = vspan / a
    dt = min(2e-6, T / 4000)
    t = np.arange(-T - 0.004, T + 0.004, dt)
    worst = 0.0, 0.0
    for x0 in np.linspace(0, per, 16, endpoint=False):
        v = a * t
        # angle frozen at the crossing: only the switching (gain, blend,
        # table lookup) moves s; the angle-driven part cancels the motor's
        # own ripple and is no disturbance
        pos = np.full_like(t, x0)
        s = s_of(tab, per, pos, v, a, mode, p)
        sf = lowpass(s, dt)
        vel = np.gradient(sf, dt)
        acc = np.gradient(vel, dt)
        inner = np.abs(v) < vspan
        worst = max(worst, (np.max(np.abs(acc[inner])),
                            np.max(np.abs(vel[inner]))))
    return worst


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("report")
    ap.add_argument("--stepper", default="stepper_x")
    ap.add_argument("--accels", default="3000,7000,10600,15000")
    ap.add_argument("--speed-min", type=float)
    ap.add_argument("--speed-full", type=float)
    ap.add_argument("--blend-band", type=float)
    ap.add_argument("--compare", help="MIN,FULL: a second fade band")
    a = ap.parse_args()
    tab, per = load(a.report, a.stepper)
    vmin = a.speed_min if a.speed_min is not None else 0.625 * per
    vfull = a.speed_full if a.speed_full is not None else 3.0 * per
    band = a.blend_band if a.blend_band is not None else 3.0 * per
    variants = [("speed_min %g, speed_full %g, blend %g" % (vmin, vfull,
                                                           band),
                 dict(vmin=vmin, vfull=vfull, vband=band))]
    if a.compare:
        cmin, cfull = (float(x) for x in a.compare.split(","))
        variants.append(("speed_min %g, speed_full %g, blend %g"
                         % (cmin, cfull, band),
                         dict(vmin=cmin, vfull=cfull, vband=band)))
    print("%s %s: switching transient during a reversal (1 kHz low-pass, "
          "worst crossing angle), period %g mm" % (a.report, a.stepper, per))
    for acc in (float(x) for x in a.accels.split(",")):
        print("motor accel %g mm/s2" % acc)
        for name, p in variants:
            span = 3 * max(p["vfull"], p["vband"])
            pk, vg = peak(tab, per, acc, "speed", p, span)
            print("  %-40s %7.0f mm/s2 (%4.0f %% of the move's), velocity "
                  "glitch %5.2f mm/s" % (name, pk, 100 * pk / acc, vg))


if __name__ == "__main__":
    main()
