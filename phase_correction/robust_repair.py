# Opt-in H2 repair on a single, isolated motor, one point per direction.
# This file may be distributed under the terms of the GNU GPLv3 license.
import cmath
import math
import random

from . import models, profiles, repair_rules as rules
from . import robust_candidates as candidates, robust_validation as validation
from .signal_analysis import displacement_um, fit_line
from .verify import NOISE_SNR, disturbed

# Three sizes x three phases x three repeats x paired zero and probe.
# Two screening blocks of up to four arms. Four new pairs at five speeds.
MAX_PER_DIRECTION = 3*3*3*2 + 2*4 + 4*2*5


class _Skip(Exception):
    """No usable evidence. Motion errors and user stops must propagate."""


def _schedule(cal, m, tables, point):
    a, v, b = point["left"], point["speed"], point["right"]
    knots = tables.get((2, int(point["direction"] > 0)), [])
    lo, mid, hi = map(models.knot_speed, (a, v, b))
    if [x for x, mag, _ in knots if mag and lo <= x <= hi] != [lo, mid, hi]:
        raise _Skip("missing knot")
    lengths = {}
    for speed in (a, (a+v)/2, v, (v+b)/2, b):
        length, why = cal.plan(m, speed)
        if not length or why or not m.measurable(2, speed):
            raise _Skip("cannot measure H2 at %g mm/s" % speed)
        lengths[speed] = length
    return lengths


def _options(stroke, m, v, held, rng, log):
    fits = {}
    for size in rules.SIZES:
        # Keep the other harmonics at the original table's values. Check
        # the aggregate bound even if the new probe exceeds the old knot.
        cs = dict(held)
        cs[2] = size*.001
        const = {h: [(0., abs(z), 0.)] for h, z in cs.items()}
        profiles.check_limits({0: const, 1: const}, list(cs), "ROBUST_REPAIR")
        obs = []
        for rep in range(3):
            phases = list(range(3))
            rng.shuffle(phases)
            for phase in phases:
                probe = cmath.rect(size*.001, 2*math.pi*phase/3)
                pair = [0j, probe]
                rng.shuffle(pair)
                values = {}
                for x in pair:
                    cs = dict(held)
                    cs[2] = x
                    z, noise = stroke(v, cs, "repair_probe")
                    values[x] = z[2], noise
                obs.append((rep, probe, values[0j][0], values[probe][0],
                            max(values[0j][1], values[probe][1])))
        fit = fits[size] = rules.probe_fit(obs, size, fit_line)
        c = fit["correction"]
        log.setdefault("probes", []).append(dict(
            size=size, quality=fit["quality"], stable=fit["stable"],
            change_mrad=fit["change_mrad"], c=[c.real, c.imag]))
        if fit["stable"]:
            break
    if fits[10]["quality"]:
        yield "standard", fits[10]["correction"]
    best = rules.adaptive(fits)
    if best:
        log["probe_mrad"] = best["size"]
        if best["size"] != 10:
            yield "adaptive", best["correction"]


def _measure(stroke, m, speeds, arms, repeats, sign, hs, rng):
    samples, centre = [], []
    kind = "repair_screen" if repeats == 2 else "repair_verify"
    for rep in range(repeats):
        order = list(speeds)
        rng.shuffle(order)
        for v in order:
            names = list(arms)
            rng.shuffle(names)
            for name in names:
                tabs = arms[name]
                cs = {h: models.lookup(tabs.get((h, int(sign > 0))), v)
                      for h in hs}
                z, noise, band = stroke(v, cs, kind)
                disp = {h: displacement_um(z[h], h, v, m.period)
                        for h in hs if m.measurable(h, v)}
                if v == speeds[len(speeds)//2]:
                    if name == "base" and abs(z[2]) <= NOISE_SNR * noise:
                        raise _Skip("H2 below noise")
                    if kind == "repair_verify" and name != "base":
                        centre.append(z[2])
                samples.append(dict(
                    stepper=m.name, speed=v, dir=sign, arm=name, rep=rep,
                    disp_h=disp, disp_band=band,
                    disp_harm=math.sqrt(sum(x*x for x in disp.values())),
                    noise_h={h: displacement_um(noise, h, v, m.period)
                             for h in disp}))
    if disturbed(samples, m.name, hs):
        raise _Skip("disturbed")
    return samples, centre


def _run(cal, m, plans, rows, tables, hs, point, log):
    sign, v = point["direction"], point["speed"]
    d = int(sign > 0)
    lengths = _schedule(cal, m, tables, point)
    rng = random.Random("%s/%s/repair/%d" % (cal.session, m.name, sign))
    old = next(r for r in rows if r["speed"] == v and r["dir"] == sign
               and r["h"] == 2)
    held = {h: models.lookup(tables.get((h, d)), v) for h in hs if h != 2}

    coverage = {s: [h for h in hs if m.measurable(h, s)] for s in lengths}

    def stroke(speed, cs, kind):
        cal.check_abort()
        log["strokes"] += 1
        cal.progress(m.name, speed, sign, h2_stroke=log["strokes"],
                     h2_strokes=MAX_PER_DIRECTION)
        result = cal.run_at(m, speed, sign, lengths[speed], cs, hs, kind,
                            band=kind != "repair_probe")
        cal.check_abort()
        reason = validation.interruption(cal, m)
        if reason:
            raise _Skip(reason)
        if [h for h in hs if m.measurable(h, speed)] != coverage[speed]:
            raise _Skip("sensor coverage changed at %g mm/s" % speed)
        return result

    bridge = profiles.continuous([p for p in tables[2, d]
                                  if p[0] != models.knot_speed(v)])
    options = dict(interp=models.lookup(bridge, models.knot_speed(v)))
    options.update(_options(stroke, m, v, held, rng, log))
    arms = {"base": tables}
    seen = {tuple(tables[2, d])}
    for arm, c in options.items():
        updated = dict(old, c=[c.real, c.imag])
        trial, reason = candidates.trial(
            cal, m, plans, rows, tables, hs, old, updated)
        if reason or tuple(trial[2, d]) in seen:
            continue
        seen.add(tuple(trial[2, d]))
        arms[arm] = trial
    if len(arms) == 1:
        raise _Skip("no distinct safe candidate")
    samples, _ = _measure(stroke, m, [v], arms, 2, sign, hs, rng)
    try:
        log["screen_pairs"] = {k: rules.ratios(samples, "base", k, 2)
                               for k in arms if k != "base"}
    except ValueError as exc:
        raise _Skip(str(exc))
    winner = rules.choose(log["screen_pairs"])
    if not winner:
        raise _Skip("no candidate passed both pairs")
    log["candidate"] = winner
    trial = arms[winner]
    samples, centre = _measure(stroke, m, sorted(lengths),
                               {"base": tables, winner: trial}, 4, sign, hs, rng)
    try:
        pairs = {s: rules.ratios([r for r in samples if r["speed"] == s],
                                 "base", winner, 4) for s in lengths}
    except ValueError as exc:
        raise _Skip(str(exc))
    log["verification"] = [dict(speed=s, pairs=p) for s, p in pairs.items()]
    if not rules.validate(point, pairs):
        raise _Skip("failed target or interval check")
    # Keep one observed residual for REFIT. No averaging of opposite phases.
    residual = sorted(centre, key=abs)[len(centre)//2]
    if abs(residual) >= abs(complex(*old["d"])):
        raise _Skip("no improvement over uncorrected H2")
    log.update(original=dict(old), decision="accepted")
    c = options[winner]
    old.update(c=[c.real, c.imag], resid=[residual.real, residual.imag],
               resid_um=displacement_um(residual, 2, v, m.period),
               robust=winner)
    return trial


def repair(cal, m, plans, rows, tables, hs, checks):
    """Decide separately. A failure in a later direction cannot undo the first."""
    gaps = set(cal.gap_points.get(m.name, []))
    points = []
    for q in checks:
        if q["h"] != 2 or not q.get("neighbours"):
            continue
        a, b = q["neighbours"]
        if gaps.intersection((a, q["speed"], b)):
            continue
        points.append(dict(motor=m.name, direction=q["dir"], h=2,
                           speed=q["speed"], left=a, right=b,
                           deviation=q["error_mrad"]))
    selected = {p["direction"]: p for p in rules.targets(points)}
    logs = []
    for sign in (1, -1):
        log = dict(direction=sign, decision="unchanged", strokes=0,
                   trigger="repair", harmonic=2)
        logs.append(log)
        if sign not in selected:
            log["reason"] = "no eligible H2 outlier"
            continue
        point = selected[sign]
        log.update(speed=point["speed"], point=point)
        label = "%s: ROBUST H2%s repair at %g mm/s" % (
            m.name, "+" if sign > 0 else "-", point["speed"])
        cal.info(label + " checking")
        cal.p_total += 1
        try:
            reason = validation.interruption(cal, m)
            if reason:
                raise _Skip(reason)
            candidates.limits(tables, hs)
            tables = _run(cal, m, plans, rows, tables, hs, point, log)
        except (_Skip, profiles.ProfileError) as exc:
            log["reason"] = str(exc)
        cal.pc.idle()
        cal.set_group(m, {})
        cal.p_done += 1
        cal.info("%s %s (%s)" % (label, log["decision"], log.get("reason")
                                 or log.get("candidate")))
    cal.robust_results[m.name] = dict(directions=logs, repair=True)
    return tables
