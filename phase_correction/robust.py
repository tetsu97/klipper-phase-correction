# Opt-in local harmonic remeasurement and independent paired validation.
# This file may be distributed under the terms of the GNU GPLv3 license.
import random

from . import groups, models, profiles, quality
from . import robust_candidates as candidates, robust_validation as validation
from .signal_analysis import displacement_um

# One point per check. At most 4 probes + 1 check + 3
# refinements, 5 candidates and two arms at 3 speeds in four blocks.
MAX_STROKES = 37


def max_strokes(cal):
    if cal.robust_repair:
        from .robust_repair import MAX_PER_DIRECTION
        return 2 * MAX_PER_DIRECTION
    budget = MAX_STROKES + (6 * validation.REPEATS if cal.robust_adaptive else 0)
    return budget * (2 if cal.robust == 2 else 1)


def check(cal):
    if (cal.joint_run or cal.merge or cal.split or cal.warm or cal.axes3d
            or cal.model != "table" or cal.pc.fade_start is not None):
        raise cal.gcmd.error(
            "ROBUST requires a fresh MODEL=table AXES=along calibration "
            "with default fade and no WARM, MERGE, SPLIT or JOINT")
    for group in cal.groups:
        name = group[0]
        if not groups.independent(group, cal.pc.kin_rows):
            raise cal.gcmd.error("ROBUST needs an independent motor")
        hs = cal.hs_of(name)
        if cal.robust_h2 and 2 not in hs:
            raise cal.gcmd.error("ROBUST_H2=1 needs H2 on each selected motor")
        if 1 not in hs or set(hs) != set(cal.own_hs(name)):
            raise cal.gcmd.error("ROBUST needs H1 and all motor harmonics")


def _common_orders(cal, m, hs, speeds, log):
    # Freeze coverage before the probe. Each cruise updates the estimated
    # sample rate. Do not silently drop orders in a later comparison.
    active = [h for h in hs if all(m.measurable(h, s) for s in speeds)]
    log["verified_orders"] = active
    if len(active) != len(hs):
        log["excluded_orders"] = [h for h in hs if h not in active]
        cal.info("%s: ROBUST comparing %s in the common sensor band" %
                 (m.name, ", ".join("H%d" % h for h in active)))
    return active


def _run(cal, m, plans, rows, tables, q, hs, log, lengths):
    active = _common_orders(cal, m, hs, lengths, log)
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
    choices = list(candidates.choices(triple, fresh, pts).items())
    rng.shuffle(choices)

    screened, trials, seen = {}, {}, {tuple(pts)}
    for arm, c in choices:
        updated = dict(old, c=[c.real, c.imag])
        trial, _ = candidates.trial(cal, m, plans, rows, tables, hs, old, updated)
        if trial is None or tuple(trial[order, d]) in seen:
            continue
        seen.add(tuple(trial[order, d]))
        cell, _ = validation.sample(
            cal, m, v, sign, lengths[v], trial, active, arm, -1, order)
        screened[arm] = cell["disp_harm"]
        trials[arm] = trial, c
    log["screen_um"] = screened
    if not screened:
        log["reason"] = "no distinct safe candidate"
        return tables
    winner = min(screened, key=screened.get)
    log["candidate"] = winner
    trial, c = trials[winner]
    residual = validation.verify(
        cal, m, speeds, sign, lengths, active, tables, trial, rng, log)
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


def _end_run(cal, m, plans, rows, tables, q, hs, log, lengths):
    """Only a fresh fit may add a knot. Validate the rebuilt taper too."""
    active = _common_orders(cal, m, hs, lengths, log)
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
    trial, reason = candidates.trial(cal, m, plans, rows, tables, hs, old, row)
    if reason:
        log["reason"] = reason
        return tables
    log["candidate"] = "endpoint"
    speeds = sorted(lengths)
    rng = random.Random("%s/%s" % (cal.session, m.name))
    residual = validation.verify(
        cal, m, speeds, sign, lengths, active, tables, trial, rng, log)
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


def _verify_interpolation(cal, m, tables, hs, item, lengths):
    """Measure the effect of omitting one H2 knot without adopting the trial."""
    sign, v = item["dir"], item["speed"]
    key = 2, int(sign > 0)
    log = item["verification"] = dict(harmonic=2, status="skipped")
    trial = dict(tables)
    trial[key] = profiles.continuous(
        [p for p in tables[key] if p[0] != models.knot_speed(v)])
    try:
        candidates.limits(tables, hs)
        candidates.limits(trial, hs)
    except profiles.ProfileError:
        log["reason"] = "table limits"
        return
    if models.lookup(tables[key], v) == models.lookup(trial[key], v):
        log["reason"] = "identical correction"
        return
    label = "%s: ROBUST H2%s interpolation at %g mm/s" % (
        m.name, "+" if sign > 0 else "-", v)
    cal.info("%s checking (report only)" % label)
    cal.p_total += 1

    def progress(speed, stroke, count):
        cal.progress(m.name, speed, sign, h2_stroke=stroke, h2_strokes=count)

    rng = random.Random("%s/%s/H2/%d" % (cal.session, m.name, sign))
    try:
        residual = validation.verify(cal, m, sorted(lengths), sign, lengths, hs,
                                     tables, trial, rng, log, progress=progress)
    except validation.BandChanged as exc:
        log["reason"] = str(exc)
        residual = None
    cal.pc.idle()
    cal.set_group(m, {})
    cal.p_done += 1
    # Passing the paired comparison is not an acceptance decision. The
    # calibration rows and original residual remain available for REFIT.
    log["status"] = "improved" if residual is not None else "unconfirmed"
    cal.info("%s %s (profile unchanged)" % (
        label, log.get("detail") or log.get("reason") or log["status"]))


def recheck(cal, m, plans, rows, tables):
    """Rank both directions before any trials. Keep one rollback scope."""
    hs = cal.hs_of(m)
    checks = quality.assess(rows, [v for v, _ in plans], probe_h2=cal.robust_h2)
    if cal.robust_repair:
        from .robust_repair import repair
        return repair(cal, m, plans, rows, tables, hs, checks)
    orders = (1, 2) if cal.robust_h2 else (1,)
    targets = [q for q in checks if q["h"] in orders and q["status"] == "recheck"]
    reviews = []
    ends = (candidates.ends(rows, [v for v, _ in plans], m.period,
                            directional=cal.robust == 2, reviews=reviews)
            if cal.robust_end else [])
    results = []
    for sign in ((1, -1) if cal.robust == 2 else (None,)):
        flagged = [q for q in targets if sign is None or q["dir"] == sign]
        endpoints = [q for q in ends if sign is None or q["dir"] == sign]
        log = dict(decision="unchanged", flagged=len(flagged),
                   adaptive=cal.robust_adaptive, h2_enabled=cal.robust_h2)
        if sign is not None:
            log["direction"] = sign
        if cal.robust_end:
            for review in reviews:
                if sign is not None and review["direction"] != sign:
                    continue
                log.setdefault("endpoint_reviews", []).append(review)
                if review.get("priority") == "reserve" and flagged:
                    review["reasons"].append("direction reserved for flagged point")
                    endpoints = []
            log["endpoints"] = len(endpoints)
        results.append(log)
        # Use only a vacant direction. No fallback may replace a flagged trial.
        if (sign is not None and cal.robust_h2 and not flagged and not endpoints
                and not validation.interruption(cal, m)):
            residual = candidates.h2_residual(rows, sign, m.period)
            if residual:
                log["h2_residual"] = residual
            for item in candidates.h2_reviews(rows, checks, sign, m.period):
                lengths, _ = candidates.plan(cal, m, tables, item, hs)
                if lengths:
                    log["h2_review"] = item
                    if cal.robust_h2_verify:
                        _verify_interpolation(cal, m, tables, hs, item, lengths)
                    break
        # Rebuild the next trial from the current rows and tables so an
        # accepted change in the opposite direction cannot be lost.
        tables = _recheck(cal, m, plans, rows, tables, hs, flagged, endpoints, log)
    cal.robust_results[m.name] = (dict(directions=results) if cal.robust == 2
                                  else results[0])
    return tables


def _recheck(cal, m, plans, rows, tables, hs, targets, ends, log):
    if not targets and not ends:
        return tables
    reason = validation.interruption(cal, m)
    if reason:
        log["reason"] = reason
        return tables
    try:
        candidates.limits(tables, hs)
    except profiles.ProfileError:
        log["reason"] = "table limits"
        return tables
    ranked = sorted(targets, key=lambda x: -x["error_mrad"])
    # Preserve the single largest H1 check in the original mode. When
    # scanning both orders, skip ineligible targets before any movement.
    if cal.robust == 1 and not cal.robust_h2:
        ranked = ranked[:1]
    for q in ends + ranked:
        v, sign, order = q["speed"], q["dir"], q["h"]
        log.update(speed=v, direction=sign, harmonic=order,
                   trigger=q.get("trigger", "neighbours"))
        label = "%s: ROBUST H%d%s at %g mm/s" % (
            m.name, order, "+" if sign > 0 else "-", v)
        lengths, reason = candidates.plan(cal, m, tables, q, hs)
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
    cal.progress(m.name, v, sign, robust_order=order)
    run = _end_run if log["trigger"] == "endpoint" else _run
    try:
        new = run(cal, m, plans, rows, tables, q, hs, log, lengths)
    except validation.BandChanged as exc:
        log["reason"] = str(exc)
        new = tables
    cal.pc.idle()
    cal.set_group(m, {})
    cal.p_done += 1
    cal.info("%s %s (%s)" % (label, log["decision"], log.get("detail")
                              or log.get("reason") or log["candidate"]))
    return new
