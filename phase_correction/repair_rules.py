# Shared, motion-free rules for experimental directional H2 repair.
# This file may be distributed under the terms of the GNU GPLv3 license.
import math


def targets(points, threshold=12.):
    """Limit the trial to one H2 intervention per motor and direction."""
    result = {}
    for p in sorted(points, key=lambda x: (-x["deviation"], x["speed"])):
        if (p["h"] == 2 and p["deviation"] >= threshold
                and not p.get("diagnostic_only")):
            result.setdefault((p["motor"], p["direction"]), p)
    return list(result.values())


SIZES = (10, 15, 20)


def probe_fit(observations, size, fit_line):
    """Fit an isolated H2 probe with three repeats of three paired phases.

    A row is (repeat, complex probe in rad, baseline, response, noise).
    All three signal quantities use the same units. Use the plugin's
    fit_line. Do not mix directions, motors or speeds in observations.
    """
    if size not in SIZES or len(observations) != 9:
        raise ValueError("expected three phases by three repeats")
    phases = {i: [] for i in range(3)}
    for rep, x, zero, response, noise in observations:
        if (rep not in phases or not all(math.isfinite(abs(z))
                                        for z in (x, zero, response, noise))
                or noise < 0 or abs(abs(x) - size*.001) > 1e-9):
            raise ValueError("invalid probe data")
        phases[rep].append(x)
    if any(len(p) != 3 or abs(sum(p)) > 1e-9 for p in phases.values()):
        raise ValueError("unbalanced probe phases")

    def fit(skip):
        pairs = []
        for rep, x, zero, response, _ in observations:
            if rep != skip:
                # The three zeros combined have the weight of one phase.
                pairs.append((0j, zero))
                pairs.extend([(x, response)] * 3)
        a, gain, error = fit_line(*zip(*pairs))
        c = complex(-a/gain) if abs(gain) > 1e-12 else 0j
        return float(abs(a)), float(abs(gain)), float(error), c

    base, gain, error, c = fit(None)
    noise = max(row[-1] for row in observations)
    response = gain * size * .001
    held = [fit(rep)[-1] for rep in phases]
    change = max(abs(z-c) for z in held) * 1000
    quality = (all(math.isfinite(v) for v in (base, gain, error, abs(c)))
               and response > 4*noise and base > 3*noise
               and 0 <= error <= .5*response and 0 < abs(c) <= .036)
    stable = (quality and all(0 < abs(z) < math.inf for z in held)
              and change <= 2.)
    return dict(size=size, correction=c, quality=quality, stable=stable,
                change_mrad=change, response=response, error=error)


def adaptive(fits):
    """Return the first stable size. Never jump across missing evidence."""
    for size in SIZES:
        candidate = fits.get(size)
        if not candidate or candidate["size"] != size:
            return None
        if candidate["stable"]:
            return candidate
    return None


def ratios(rows, reference, candidate, repeats):
    """Match one speed, motor and direction on repeat ID, never row order."""
    points = {}
    keys = set()
    for r in rows:
        arm = r["arm"]
        if arm not in (reference, candidate):
            continue
        keys.add((r["stepper"], r["speed"], r["dir"]))
        key = (arm, r["rep"])
        if key in points or r.get("disturbed") or 2 in r.get("out_of_band", ()):
            raise ValueError("duplicate or unreliable measurement")
        metrics = r["disp_h"].get("2", r["disp_h"].get(2)), r["disp_harm"], r["disp_band"]
        if not all(x is not None and math.isfinite(x) and x > 0 for x in metrics):
            raise ValueError("invalid measurement")
        points[key] = metrics
    if (reference == candidate or len(keys) != 1 or repeats < 1
            or set(points) != {(arm, rep) for arm in (reference, candidate)
                               for rep in range(repeats)}):
        raise ValueError("expected complete pairs at a single point")
    return [tuple(x/y for x, y in zip(points[candidate, i], points[reference, i]))
            for i in range(repeats)]


def improves(pair):
    h2, total, band = pair
    return 0 < h2 < .90 and 0 < total < .90 and 0 < band <= 1.05


def choose(trials):
    """Two independent selection pairs per arm. None keeps the original."""
    eligible = []
    for arm, pairs in trials.items():
        if len(pairs) == 2 and all(improves(r) for r in pairs):
            eligible.append((max(r[1] for r in pairs),
                             max(r[0] for r in pairs), arm != "interp", arm))
    return min(eligible)[-1] if eligible else None


def validate(point, pairs):
    """Check a newly assembled table on four fresh pairs per speed.

    The caller supplies ratios for this direction only, from an
    independent run. Both half intervals must have a measured midpoint.
    Endpoints are unchanged controls.
    """
    a, v, b = point["left"], point["speed"], point["right"]
    if not a < v < b or not {a, (a+v)/2, v, (v+b)/2, b} <= pairs.keys():
        return False
    for speed, group in pairs.items():
        if len(group) != 4 or any(len(r) != 3 or not all(
                math.isfinite(x) and x > 0 for x in r) for r in group):
            return False
        if a < speed < b:
            for column in (1, 2):
                if sum(math.log(r[column]) for r in group) > 4*math.log(1.10):
                    return False
    return sum(improves(r) for r in pairs[v]) >= 3
