# Opt-in local H1 remeasurement and independent paired validation.
# This file may be distributed under the terms of the GNU GPLv3 license.
import math
import random

from . import extrapolate, groups, models, profiles, quality, verification_stats
from .signal_analysis import displacement_um

REPEATS = 4
# One H1 point per independent motor. At most 4 probes + 1 check + 3
# refinements, 5 candidates and two arms at 3 speeds in four blocks.
MAX_STROKES = 37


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
        if 1 not in hs or set(hs) != set(cal.own_hs(name)):
            raise cal.gcmd.error("ROBUST=1 needs H1 and all motor harmonics")


def _trial(tables, hs, d, v, value, rebuild):
    """Use exactly the rounded tables that CALIBRATE and REFIT will build."""
    if not 0 < abs(value) <= models.cap(1):
        return None
    trial = tables.copy()
    trial[1, d] = rebuild(value)
    if not any(x == v and mag > 0 for x, mag, _ in trial[1, d]):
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
    bridge = profiles.continuous([p for p in pts if p[0] != v])
    return {"repeat": z, "median": mid, "weighted": weighted,
            "interpolation": models.lookup(bridge, v),
            "blend": (mid + complex(*old["c"])) / 2}


def _sample(cal, m, speed, sign, length, tabs, hs, arm, rep):
    cal.check_abort()
    d = int(sign > 0)
    cs = {h: models.lookup(tabs.get((h, d)), speed) for h in hs}
    z, noise = cal.run_at(m, speed, sign, length, cs, hs,
                          "robust_screen" if rep < 0 else "robust_verify")
    disp = {h: displacement_um(z[h], h, speed, m.period) for h in hs}
    return (dict(stepper=m.name, speed=speed, dir=sign, arm=arm, rep=rep,
                 disp_h=disp, disp_harm=math.sqrt(sum(x*x for x in disp.values())),
                 noise_h={h: displacement_um(noise, h, speed, m.period)
                          for h in hs}), z[1])


def _verify(cal, m, speeds, sign, lengths, hs, original, trial, rng, log):
    from .verify import disturbed, NOISE_SNR
    samples, centre = [], []
    for rep in range(REPEATS):
        order = list(speeds)
        rng.shuffle(order)
        for v in order:
            arms = [("base", original), ("candidate", trial)]
            rng.shuffle(arms)
            for arm, tabs in arms:
                r, z = _sample(cal, m, v, sign, lengths[v], tabs, hs, arm, rep)
                samples.append(r)
                if v == speeds[1] and arm == "candidate":
                    centre.append(z)
    cal.check_abort()
    if (disturbed(samples, m.name, hs)
            or m.name in getattr(cal, "_gap_warned", ())
            or getattr(cal, "stealth_seen", {}).get(m.name)):
        log["reason"] = "disturbed"
        return None
    for metric, orders in (("total", hs), ("h1", [1])):
        rows = samples if metric == "total" else [
            dict(r, disp_harm=r["disp_h"][1]) for r in samples]
        result = verification_stats.evidence(
            rows, m.name, speeds, orders, "base", "candidate", REPEATS, NOISE_SNR)
        log[metric] = [r for r in result if r["direction"] == sign]
    # The centre must improve on both metrics. For the flanks, refuse
    # even a small increase in the paired point estimate. Require positive
    # evidence for total vibration on both sides as well.
    if (any(r["status"] != "improved" for r in log["total"])
            or log["h1"][1]["status"] != "improved"
            or any(r.get("change", 1.) > 0 for r in log["h1"])):
        log["reason"] = "unconfirmed"
        return None
    # Use an actual held-out reading, not cancellation of complex residuals.
    return sorted(centre, key=abs)[len(centre)//2]


def _run(cal, m, plans, rows, tables, q, hs, log):
    v, sign = q["speed"], q["dir"]
    d = int(sign > 0)
    l, r = q["neighbours"]
    pts = tables[1, d]
    triple = [next(x for x in rows if x["h"] == 1 and x["dir"] == sign
                   and x["speed"] == s) for s in (l, v, r)]
    old = triple[1]
    speeds = [round((l+v)/2, 2), v, round((v+r)/2, 2)]
    if not l < speeds[0] < v < speeds[2] < r:
        log["reason"] = "no midpoint"
        return tables
    lengths = {}
    for speed in speeds:
        length, why = cal.plan(m, speed)
        if not length or why or not all(m.measurable(h, speed) for h in hs):
            log["reason"] = "outside plan or band"
            return tables
        lengths[speed] = length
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
    held = {h: models.lookup(tables.get((h, d)), v) for h in hs if h != 1}
    again = cal.point_steps(m, v, sign, length, base=held, targets=[1],
                            probe=probe)
    fresh = cal.drive(m, v, length, {sign: again})[sign][1]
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
                  for row in rows if row["h"] == 1 and row["dir"] == sign
                  and row["ok"]]
        fp = cal.pc.steppers[m.name].fingerprint()
        failed = models.failed_from_report(rows, hs).get((1, d), [])
        return models.table_model(points, plan, max(plan), 1,
                                  models.low_hold(fp), failed,
                                  models.hold_max(m.period))

    screened, trials, seen = {}, {}, {tuple(pts)}
    for arm, c in choices:
        trial = _trial(tables, hs, d, v, c, rebuild)
        if trial is None or tuple(trial[1, d]) in seen:
            continue
        seen.add(tuple(trial[1, d]))
        cell, _ = _sample(cal, m, v, sign, lengths[v], trial, hs, arm, -1)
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
               resid_um=displacement_um(residual, 1, v, m.period),
               robust=winner)
    log["decision"] = "accepted"
    return trial


def recheck(cal, m, plans, rows, tables):
    """One bounded recheck within Calibration's existing rollback scope."""
    hs = cal.hs_of(m)
    checks = quality.assess(rows, [v for v, _ in plans])
    targets = [q for q in checks if q["h"] == 1 and q["status"] == "recheck"]
    log = dict(decision="unchanged", flagged=len(targets))
    cal.robust_results[m.name] = log
    if not targets:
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
    q = max(targets, key=lambda x: x["error_mrad"])
    v, sign = q["speed"], q["dir"]
    pts = tables.get((1, int(sign > 0))) or []
    lo, hi = q["neighbours"]
    if [x for x, mag, _ in pts if mag and lo <= x <= hi] != [lo, v, hi]:
        log["reason"] = "missing knot"
        return tables
    log.update(speed=v, direction=sign)
    cal.info("%s: ROBUST checking H1%s at %g mm/s" % (
        m.name, "+" if sign > 0 else "-", v))
    cal.p_total += 1
    cal.progress(m.name, v, sign)
    new = _run(cal, m, plans, rows, tables, q, hs, log)
    cal.pc.idle()
    cal.set_group(m, {})
    cal.p_done += 1
    cal.info("%s: ROBUST %s (%s)" % (m.name, log["decision"],
                                      log.get("reason", log.get("candidate"))))
    return new
