# Candidate selection, motion planning and bounded trial tables.
# This file may be distributed under the terms of the GNU GPLv3 license.
import math

from . import extrapolate, models, profiles, quality
from .signal_analysis import displacement_um


def trial(cal, m, plans, rows, tables, hs, old, updated):
    """Replace exactly one measurement and reject collateral changes."""
    h, sign, v = old["h"], old["dir"], old["speed"]
    if not 0 < abs(complex(*updated["c"])) <= models.cap(h):
        return None, "table limits"
    key = h, int(sign > 0)
    candidate = [updated if x is old else x for x in rows]
    rebuilt, _ = models.build_from_report(
        "table", candidate, hs, [speed for speed, _ in plans],
        cal.pc.steppers[m.name].fingerprint(), m.period)
    # Live calibration preallocates all tracks. REFIT omits tracks with
    # zero accepted points. Keep the explicit empty slots for installation.
    for k in tables:
        rebuilt.setdefault(k, [])
    if (any(rebuilt.get(k) != tables.get(k)
            for k in set(tables) | set(rebuilt) if k != key)
            or not any(x == models.knot_speed(v) and mag
                       for x, mag, _ in rebuilt.get(key, []))):
        return None, "unexpected table change"
    try:
        limits(rebuilt, hs)
    except profiles.ProfileError:
        return None, "table limits"
    return rebuilt, None


def limits(tabs, hs):
    for pts in tabs.values():
        profiles.validate_points(pts, "ROBUST")
    profiles.check_limits({d: {h: tabs.get((h, d), []) for h in hs}
                           for d in (0, 1)}, hs, "ROBUST")


def choices(triple, fresh, pts):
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


def plan(cal, m, tables, q, hs):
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


def h2_residual(rows, sign, period):
    """Report the strongest remaining H2, including the first and last knot.

    This is a measurement priority only. A large residual does not tell
    us whether a different coefficient would improve the result.
    """
    from .verify import NOISE_SNR
    best = None
    for row in rows:
        if (row["h"] != 2 or row["dir"] != sign or not row.get("ok")
                or row.get("weak_retry")):
            continue
        v, noise = row["speed"], row.get("noise")
        before = quality._vector(row, "d")
        after = quality._vector(row, "resid")
        if (not before or not after or not quality._vector(row, "G")
                or not noise or not math.isfinite(noise) or noise <= 0):
            continue
        base = displacement_um(before, 2, v, period)
        residual = displacement_um(after, 2, v, period)
        floor = displacement_um(noise, 2, v, period)
        threshold = max(.05, NOISE_SNR * floor, min(.5, .2 * base))
        ratio = residual / threshold
        if not math.isfinite(ratio) or ratio < 1:
            continue
        if best is None or (ratio, -v) > (best["ratio"], -best["speed"]):
            best = dict(speed=v, residual_um=residual, threshold_um=threshold,
                        noise_um=floor, ratio=ratio)
    return best


def h2_reviews(rows, checks, sign, period):
    """Rank unflagged interior H2 knots for inspection only.

    The response to leaving out a knot has unknown phase relative to the
    residual. The smaller of their magnitudes measures what is worth
    investigating, not how much an alternative table would save.
    """
    from .verify import NOISE_SNR
    track = {r["speed"]: r for r in rows if r["dir"] == sign and r["h"] == 2}
    ranked = []
    for q in checks:
        # assess() only supplies neighbours for unique, accepted triples
        # on consecutive planned speeds within the same direction.
        if (q["h"] != 2 or q["dir"] != sign or q["status"] != "accepted"
                or "neighbours" not in q):
            continue
        v = q["speed"]
        row = track[v]
        noise = row.get("noise")
        gain = quality._vector(row, "G")
        residual = quality._vector(row, "resid")
        if (not gain or not residual or not noise or noise <= 0
                or not math.isfinite(noise) or row.get("weak_retry")):
            continue
        response = abs(gain) * q["error_mrad"] / 1000.
        strength = min(abs(residual), response)
        if strength <= NOISE_SNR * noise or not math.isfinite(response):
            continue
        score = displacement_um(strength, 2, v, period)
        ranked.append(dict(h=2, dir=sign, speed=v, neighbours=q["neighbours"],
                           error_mrad=q["error_mrad"], score_um=score,
                           residual_um=displacement_um(residual, 2, v, period),
                           response_um=displacement_um(response, 2, v, period),
                           noise_um=displacement_um(noise, 2, v, period)))
    return sorted(ranked, key=lambda x: (-x["score_um"], x["speed"]))


def ends(rows, speeds, period):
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
