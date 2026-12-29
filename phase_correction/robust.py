# Opt-in local harmonic remeasurement and independent paired validation.
# This file may be distributed under the terms of the GNU GPLv3 license.
import math
import random

from . import extrapolate, groups, models, profiles, quality, verification_stats
from .signal_analysis import displacement_um

REPEATS = 4
# One point per independent motor. At most 4 probes + 1 check + 3
# refinements, 5 candidates and two arms at 3 speeds in four blocks.
MAX_STROKES = 37


def max_strokes(cal):
    return MAX_STROKES + (6 * REPEATS if cal.robust_adaptive else 0)


def check(cal):
    if (cal.joint_run or cal.merge or cal.split or cal.warm or cal.axes3d
            or cal.model != "table" or cal.pc.fade_start is not None):
        raise cal.gcmd.error(
            "ROBUST=1 requires a fresh MODEL=table AXES=along calibration "
            "with default fade and no WARM, MERGE, SPLIT or JOINT")
    for group in cal.groups:
        name = group[0]
        kin = cal.pc.kin_rows
        if (len(group) != 1 or name not in kin
                or any(groups.same_row(kin[name], row)
                       for n, row in kin.items() if n != name)):
            raise cal.gcmd.error("ROBUST=1 needs an independent motor")
        hs = cal.hs_of(name)
        if cal.robust_h2 and 2 not in hs:
            raise cal.gcmd.error("ROBUST_H2=1 needs H2 on each selected motor")
        if 1 not in hs or set(hs) != set(cal.own_hs(name)):
            raise cal.gcmd.error("ROBUST=1 needs H1 and all motor harmonics")


def _trial(tables, hs, order, d, v, value, rebuild):
    """Use exactly the rounded tables that CALIBRATE and REFIT will build."""
    if not 0 < abs(value) <= models.cap(order):
        return None
    trial = tables.copy()
    trial[order, d] = rebuild(value)
    if not any(x == models.knot_speed(v) and mag > 0 for x, mag, _ in trial[order, d]):
        return None
    try:
        _limits(trial, hs)
    except profiles.ProfileError:
        return None
    return trial


def _limits(tabs, hs):
    profiles.check_limits({d: {h: tabs.get((h, d), []) for h in hs}
                           for d in (0, 1)}, hs, "ROBUST")


def _choices(triple, fresh, pts):
    left, old, right = triple
    v = old["speed"]
    z = fresh["c"]
    ends = [complex(*r["c"]) for r in (left, right)]
    mid = extrapolate._centre(ends + [z])
    weights = [models.point_weight(complex(*r["G"]), r["noise"])
               for r in (left, right)]
    weights.append(models.point_weight(fresh["G"], fresh["noise"]))
    weighted = sum(x*w for x, w in zip(ends + [z], weights)) / sum(weights)
    bridge = profiles.continuous([p for p in pts if p[0] != models.knot_speed(v)])
    return {"repeat": z, "median": mid, "weighted": weighted,
            "interpolation": models.lookup(bridge, models.knot_speed(v)),
            "blend": (mid + complex(*old["c"])) / 2}


def _sample(cal, m, speed, sign, length, tabs, hs, arm, rep, order):
    cal.check_abort()
    d = int(sign > 0)
    # Apply the whole table even if the common sensor band is narrower.
    cs = {h: models.lookup(tabs.get((h, d)), speed) for h in cal.hs_of(m)}
    z, noise = cal.run_at(m, speed, sign, length, cs, hs,
                          "robust_screen" if rep < 0 else "robust_verify")
    disp = {h: displacement_um(z[h], h, speed, m.period) for h in hs}
    return (dict(stepper=m.name, speed=speed, dir=sign, arm=arm, rep=rep,
                 disp_h=disp, disp_harm=math.sqrt(sum(x*x for x in disp.values())),
                 noise_h={h: displacement_um(noise, h, speed, m.period)
                          for h in hs}), z[order])


def _evidence(samples, name, speeds, sign, hs, target, repeats):
    """Keep VERIFY's single-pair floor. Also record the uncertainty of the
    mean difference for the optional second pass, using independent pairs."""
    from .verify import NOISE_SNR
    result = {}
    for key, orders in (("total", hs), ("h%d" % target, [target])):
        rows = samples if key == "total" else [
            dict(r, disp_harm=r["disp_h"][target]) for r in samples]
        evidence = verification_stats.evidence(
            rows, name, speeds, orders, "base", "candidate", repeats, NOISE_SNR)
        cells = [r for r in evidence if r["direction"] == sign]
        result[key] = cells
        for cell in cells:
            if "change" not in cell:
                continue
            group = [r for r in rows if r["speed"] == cell["speed"]]
            pairs = {(r["rep"], r["arm"]): r["disp_harm"] for r in group}
            base = [pairs[i, "base"] for i in range(repeats)]
            trial = [pairs[i, "candidate"] for i in range(repeats)]
            noise = math.sqrt(sum((r["noise_h"][h] + .00005)**2
                                  for r in group for h in orders))
            threshold = max(.1 * sum(base), NOISE_SNR * noise)
            cell.update(lower_raw=sum(int(y < x) for x, y in zip(base, trial)),
                        delta_um=float(sum(base) - sum(trial)) / repeats,
                        threshold_um=float(threshold) / repeats)
    return result


def _judge(evidence, target, pooled=False):
    """Return a short explanation for the first failed condition."""
    order = "h%d" % target
    for key, cells in evidence.items():
        for i, cell in enumerate(cells):
            where = "%s at %g mm/s" % (key.upper(), cell["speed"])
            if "change" not in cell:
                return "%s: %s" % (where, cell.get("reason", "incomplete"))
            if key == order and i != 1:
                if cell["change"] > 0:
                    return "%s: increased" % where
                continue
            if pooled:
                if cell["ci"][1] >= 0:
                    return "%s: inconclusive interval" % where
                if cell["lower_raw"] * 4 < 3 * cell["pairs"]:
                    return "%s: only %d/%d lower" % (
                        where, cell["lower_raw"], cell["pairs"])
                if cell["delta_um"] <= cell["threshold_um"]:
                    return "%s: mean drop %.4g um, need >%.4g um" % (
                        where, cell["delta_um"], cell["threshold_um"])
            elif cell["status"] != "improved":
                return "%s: %s, %d/%d pairs clear the threshold" % (
                    where, cell.get("reason", cell["status"]),
                    cell["lower"], cell["pairs"])
    return None


def _promising(evidence, target):
    """Spend more time only on consistent drops, never chase a regression."""
    specific = evidence["h%d" % target]
    required = evidence["total"] + [specific[1]]
    return (all(c.get("change", 1.) <= 0 for c in specific)
            and all(c.get("change", 1.) < -.10
                    and c["lower_raw"] >= 3 for c in required))


def _verify(cal, m, speeds, sign, lengths, hs, original, trial, rng, log):
    from .verify import disturbed
    target = log["harmonic"]
    samples, centre = [], []
    for start in (0, REPEATS):
        for rep in range(start, start + REPEATS):
            order = list(speeds)
            rng.shuffle(order)
            for v in order:
                arms = [("base", original), ("candidate", trial)]
                rng.shuffle(arms)
                for arm, tabs in arms:
                    r, z = _sample(cal, m, v, sign, lengths[v], tabs, hs,
                                   arm, rep, target)
                    samples.append(r)
                    if v == speeds[1] and arm == "candidate":
                        centre.append(z)
        cal.check_abort()
        log["rule"] = "paired_mean" if start else "verify"
        log["repeats"] = start + REPEATS
        if (disturbed(samples, m.name, hs)
                or m.name in getattr(cal, "_gap_warned", ())
                or getattr(cal, "stealth_seen", {}).get(m.name)):
            log["reason"] = "disturbed"
            return None
        ev = _evidence(samples, m.name, speeds, sign, hs, target, log["repeats"])
        detail = _judge(ev, target, pooled=bool(start))
        if not detail:
            log.update(ev)
            # Use an actual held-out reading, not complex cancellation.
            return sorted(centre, key=abs)[len(centre)//2]
        if start or not cal.robust_adaptive or not _promising(ev, target):
            log.update(ev, reason="unconfirmed", detail=detail)
            return None
        log["initial"] = dict(ev, detail=detail)
        cal.info("%s: ROBUST %s. Adding four more pairs at each speed."
                 % (m.name, detail))


def _plan(cal, m, tables, q, hs):
    l, r = q["neighbours"]
    v = q["speed"]
    pts = tables.get((q["h"], int(q["dir"] > 0))) or []
    end = q.get("trigger") == "endpoint"
    lo, mid, hi = map(models.knot_speed, (l, v, r))
    if [x for x, mag, _ in pts if mag and lo <= x <= hi] != (
            [lo] if end else [lo, mid, hi]):
        return None, "missing knot"
    speeds = [round((l+v)/2, 2), v, round((v+r)/2, 2)]
    if not l < speeds[0] < v < speeds[2] < r:
        return None, "no midpoint"
    lengths = {}
    for speed in speeds:
        length, why = cal.plan(m, speed)
        if not length or why:
            return None, "cannot plan %g mm/s" % speed
        for h in hs:
            if (not end or h in (1, 2)) and not m.measurable(h, speed):
                return None, "H%d outside sensor band at %g mm/s" % (h, speed)
        lengths[speed] = length
    return lengths, None


def _run(cal, m, plans, rows, tables, q, hs, log, lengths):
    order = q["h"]
    v, sign = q["speed"], q["dir"]
    d = int(sign > 0)
    l, r = q["neighbours"]
    pts = tables[order, d]
    speeds = sorted(lengths)
    triple = [next(x for x in rows if x["h"] == order and x["dir"] == sign
                   and x["speed"] == s) for s in (l, v, r)]
    old = triple[1]
    # Limit the recheck to a small single-order probe. Reduce it only
    # when the response comfortably clears the SNR gate at half amplitude.
    gain = abs(complex(*old["G"]))
    strong = not old.get("weak_retry") and gain * .005 > 8 * old["noise"]
    probe = .005 if strong and old["fit_rms"] > .25 * gain * .010 else .010
    seconds = 1.5 if strong else 2.
    length, why = cal.plan(m, v, cruise_s=seconds)
    if not length or why:
        log["reason"] = "no recheck stroke"
        return tables
    log.update(probe_mrad=probe * 1000, requested_cruise=seconds)
    held = {h: models.lookup(tables.get((h, d)), v) for h in hs if h != order}
    again = cal.point_steps(m, v, sign, length, base=held, targets=[order],
                            probe=probe)
    fresh = cal.drive(m, v, length, {sign: again})[sign][order]
    cal.check_abort()
    if not fresh["ok"]:
        log["reason"] = fresh["why"]
        return tables
    log.update(repeat=[fresh["c"].real, fresh["c"].imag],
               repeat_delta_mrad=1000 * abs(fresh["c"] - complex(*old["c"])))
    rng = random.Random("%s/%s" % (cal.session, m.name))
    choices = list(_choices(triple, fresh, pts).items())
    rng.shuffle(choices)

    def rebuild(value):
        # Rebuild from unrounded measurements, just like a later REFIT.
        plan = [speed for speed, _ in plans]
        points = [(row["speed"], value if row is old else complex(*row["c"]))
                  for row in rows if row["h"] == order and row["dir"] == sign
                  and row["ok"]]
        fp = cal.pc.steppers[m.name].fingerprint()
        failed = models.failed_from_report(rows, hs).get((order, d), [])
        return models.table_model(points, plan, max(plan), order,
                                  models.low_hold(fp), failed,
                                  models.hold_max(m.period))

    screened, trials, seen = {}, {}, {tuple(pts)}
    for arm, c in choices:
        trial = _trial(tables, hs, order, d, v, c, rebuild)
        if trial is None or tuple(trial[order, d]) in seen:
            continue
        seen.add(tuple(trial[order, d]))
        cell, _ = _sample(cal, m, v, sign, lengths[v], trial, hs, arm, -1, order)
        screened[arm] = cell["disp_harm"]
        trials[arm] = trial, c
    log["screen_um"] = screened
    if not screened:
        log["reason"] = "no distinct safe candidate"
        return tables
    winner = min(screened, key=screened.get)
    log["candidate"] = winner
    trial, c = trials[winner]
    residual = _verify(cal, m, speeds, sign, lengths, hs, tables, trial, rng, log)
    if residual is None:
        return tables
    if abs(residual) >= min(abs(complex(*old["d"])), abs(complex(*old["resid"]))):
        log["reason"] = "original calibration residual was smaller"
        return tables
    log["original"] = dict(old)
    old.update(c=[c.real, c.imag], resid=[residual.real, residual.imag],
               resid_um=displacement_um(residual, order, v, m.period),
               robust=winner)
    log["decision"] = "accepted"
    return trial


def _ends(rows, speeds, period):
    """First failed H2 after two agreeing points. Never infer a missing row."""
    from .calibrate import RETRY_MIN_UM
    out = []
    plan = sorted(set(speeds))
    for sign in (-1, 1):
        track = [x for x in rows if x["dir"] == sign and x["h"] == 2]
        by_v = {x["speed"]: x for x in track}
        good = [i for i, v in enumerate(plan) if by_v.get(v, {}).get("ok")]
        if not good or len(track) != len(by_v):
            continue
        i = good[-1]
        if i < 1 or i + 2 >= len(plan):
            continue
        prev, left, v, right = plan[i-1:i+3]
        a, b = by_v.get(prev), by_v[left]
        row = by_v.get(v)
        if (not a or not a["ok"] or not row or row.get("retried")
                or row.get("weak_retry") or row.get("why") != "inconsistent probes"):
            continue
        c, last = complex(*a["c"]), complex(*b["c"])
        if not c or not last or abs(c - last) > .35 * max(abs(c), abs(last)):
            continue
        noise = displacement_um(row["noise"], 2, v, period)
        before = displacement_um(complex(*row["d"]), 2, v, period)
        expected = displacement_um(complex(*row["G"]) * last, 2, v, period)
        if max(.15, 8 * noise) <= before < RETRY_MIN_UM and expected >= .35:
            out.append(dict(h=2, dir=sign, speed=v, trigger="endpoint",
                            neighbours=[left, min(right, v * models.TAPER)],
                            expected_um=expected))
    return sorted(out, key=lambda x: -x["expected_um"])


def _end_run(cal, m, plans, rows, tables, q, hs, log, lengths):
    """Only a fresh fit may add a knot. Validate the rebuilt taper too."""
    v, sign = q["speed"], q["dir"]
    d = int(sign > 0)
    old = next(x for x in rows if x["h"] == 2 and x["dir"] == sign
               and x["speed"] == v)
    held = {h: models.lookup(tables.get((h, d)), v) for h in hs if h != 2}
    log.update(expected_um=q["expected_um"], probe_mrad=10.)
    probe = cal.point_steps(m, v, sign, lengths[v], base=held, targets=[2],
                            probe=.010)
    fit = cal.drive(m, v, lengths[v], {sign: probe})[sign][2]
    cal.check_abort()
    if not fit["ok"]:
        log["reason"] = fit["why"]
        return tables
    row = dict(old, ok=True, why=None, retried=True, refined=fit["refined"],
               noise=fit["noise"], fit_rms=fit["fit_rms"], robust="endpoint",
               disp_um=displacement_um(fit["d"], 2, v, m.period))
    for key in ("c", "d", "G", "base"):
        z = fit[key]
        row[key] = [z.real, z.imag]
    candidate = [row if x is old else x for x in rows]
    plan = [s for s, _ in plans]
    fp = cal.pc.steppers[m.name].fingerprint()
    trial, _ = models.build("table", models.points_from_report(candidate, hs),
                            plan, max(plan), models.low_hold(fp),
                            models.failed_from_report(candidate, hs),
                            models.hold_max(m.period))
    if (any(trial.get(k) != tables.get(k)
            for k in set(tables) | set(trial) if k != (2, d))
            or not any(x == models.knot_speed(v) and mag for x, mag, _ in trial.get((2, d), []))):
        log["reason"] = "unexpected table change"
        return tables
    try:
        _limits(trial, hs)
    except profiles.ProfileError:
        log["reason"] = "table limits"
        return tables
    log["candidate"] = "endpoint"
    speeds = sorted(lengths)
    active = [h for h in hs if all(m.measurable(h, s) for s in speeds)]
    log["verified_orders"] = active
    rng = random.Random("%s/%s" % (cal.session, m.name))
    residual = _verify(cal, m, speeds, sign, lengths, active, tables, trial,
                       rng, log)
    if residual is None:
        return tables
    if abs(residual) >= min(abs(fit["d"]), abs(complex(*old["resid"]))):
        log["reason"] = "original calibration residual was smaller"
        return tables
    log.update(original=dict(old), decision="accepted")
    row.update(resid=[residual.real, residual.imag],
               resid_um=displacement_um(residual, 2, v, m.period))
    old.update(row)
    return trial


def recheck(cal, m, plans, rows, tables):
    """One bounded recheck within Calibration's existing rollback scope."""
    hs = cal.hs_of(m)
    checks = quality.assess(rows, [v for v, _ in plans], probe_h2=cal.robust_h2)
    orders = (1, 2) if cal.robust_h2 else (1,)
    targets = [q for q in checks if q["h"] in orders and q["status"] == "recheck"]
    log = dict(decision="unchanged", flagged=len(targets),
               adaptive=cal.robust_adaptive, h2_enabled=cal.robust_h2)
    cal.robust_results[m.name] = log
    ends = []
    if cal.robust_end:
        ends = _ends(rows, [v for v, _ in plans], m.period)
        log["endpoints"] = len(ends)
    if not targets and not ends:
        return tables
    if (m.name in getattr(cal, "_gap_warned", ())
            or getattr(cal, "stealth_seen", {}).get(m.name)):
        log["reason"] = "disturbed"
        return tables
    try:
        _limits(tables, hs)
    except profiles.ProfileError:
        log["reason"] = "table limits"
        return tables
    ranked = sorted(targets, key=lambda x: -x["error_mrad"])
    # Preserve the single largest H1 check in the original mode. When
    # scanning both orders, skip ineligible targets before any movement.
    if not cal.robust_h2:
        ranked = ranked[:1]
    for q in ends + ranked:
        v, sign, order = q["speed"], q["dir"], q["h"]
        log.update(speed=v, direction=sign, harmonic=order,
                   trigger=q.get("trigger", "neighbours"))
        label = "%s: ROBUST H%d%s at %g mm/s" % (
            m.name, order, "+" if sign > 0 else "-", v)
        lengths, reason = _plan(cal, m, tables, q, hs)
        if not reason:
            break
        log.setdefault("skipped", []).append(dict(
            harmonic=order, speed=v, direction=sign, reason=reason))
        cal.info("%s skipped (%s)" % (label, reason))
    else:
        log["reason"] = reason
        return tables
    cal.info("%s checking" % label)
    cal.p_total += 1
    cal.progress(m.name, v, sign)
    run = _end_run if log["trigger"] == "endpoint" else _run
    new = run(cal, m, plans, rows, tables, q, hs, log, lengths)
    cal.pc.idle()
    cal.set_group(m, {})
    cal.p_done += 1
    cal.info("%s %s (%s)" % (label, log["decision"], log.get("detail")
                              or log.get("reason") or log["candidate"]))
    return new
