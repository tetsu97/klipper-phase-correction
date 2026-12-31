"""Offline screening and paired validation of single-knot repairs.

No printer access. An outlier is a request for measurement, never a
replacement by itself. Speeds are motor speeds. Complex coefficients are
in radians, diagnostic distances and probe sizes in milliradians.
"""
import argparse
import json
import math
from pathlib import Path

from knot_check import estimates, tracks


def _coefficient(row):
    if row is None or row.get("ok") is not True:
        return None
    if any(row.get(k) for k in ("gap", "warm", "carried", "split")):
        return None
    c = row.get("c")
    if not isinstance(c, (tuple, list)) or len(c) != 2:
        return None
    if not all(isinstance(z, (int, float)) and math.isfinite(z) for z in c):
        return None
    value = complex(*c)
    return value if 0 < abs(value) <= .06 else None


def screen(report):
    """Rank direct planned triples. Missing/rejected points break a track."""
    if (report.get("type") != "calibration" or report.get("warm")
            or report.get("model", "table") != "table"
            or report.get("axes", "along") != "along"):
        return []
    # Older AWD captures can contain independent rows from members of
    # one physical group. Keep them in diagnostics only.
    diagnostic_only = len(report["steppers"]) > 2 and not report.get("groups")
    found = []
    for name, motor in report["steppers"].items():
        if (any(motor.get(k) for k in ("kept", "merged", "split"))
                or len(motor.get("members") or [name]) != 1):
            continue
        speeds = sorted(motor["speeds"])
        if (not all(math.isfinite(v) and v > 0 for v in speeds)
                or len(set(speeds)) != len(speeds)):
            raise ValueError("invalid speed plan")
        gaps = set(motor.get("gap_points") or [])
        for (sign, h), series in tracks(motor["report"]):
            if sign not in (-1, 1) or h not in (1, 2):
                continue
            points = {p["speed"]: _coefficient(p) for p in series}
            # Insert extra measured speeds as barriers even on old reports.
            plan = sorted(set(speeds).union(points, gaps))
            for a, v, b in zip(plan, plan[1:], plan[2:]):
                if any(w not in speeds or w in gaps for w in (a, v, b)):
                    continue
                x, c, y = (points.get(w) for w in (a, v, b))
                if not (x and c and y):
                    continue
                z = estimates(x, y, (v-a)/(b-a))["polar"]
                found.append(dict(motor=name, direction=sign, h=h, speed=v,
                                  left=a, right=b, deviation=1000*abs(c-z),
                                  diagnostic_only=diagnostic_only))
    return sorted(found, key=lambda x: (-x["deviation"], x["motor"],
                                        x["direction"], x["h"], x["speed"]))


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
        metrics = r["disp_h"]["2"], r["disp_harm"], r["disp_band"]
        if not all(math.isfinite(x) and x > 0 for x in metrics):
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


def compare(points, calibration, verification):
    """Attach the independent H2 residual for matching standard OFF/ON data.

    Verification with file arms may have a different active tables_id than
    the file. Never infer identity for those arms. Reject partial pairs.
    """
    if (verification.get("type") != "verify" or verification.get("moves")
            or verification.get("disturbed")
            or not {"off", "on"}.issubset(verification.get("arms", []))):
        raise ValueError("expected an undisturbed OFF/ON verification")
    repeat_count = verification.get("repeats")
    if type(repeat_count) is not int or repeat_count < 1:
        raise ValueError("missing repeat count")
    ids = calibration.get("tables_id") or {}
    active = verification.get("tables_id") or {}
    grouped = {}
    for row in verification["rows"]:
        key = row["stepper"], row["dir"], row["speed"]
        grouped.setdefault(key, []).append(row)
    result = []
    for point in points:
        motor = point["motor"]
        if (point["h"] != 2 or not ids.get(motor)
                or ids[motor] != active.get(motor)):
            continue
        rows = grouped.get((motor, point["direction"], point["speed"]))
        if not rows:
            continue
        try:
            pairs = ratios(rows, "off", "on", repeat_count)
        except ValueError:
            continue
        ratio = math.exp(sum(math.log(x[0]) for x in pairs) / repeat_count)
        result.append(dict(point, residual=ratio, repeats=repeat_count))
    if not result:
        raise ValueError("no complete H2 pairs for matching tables")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("report", type=Path)
    parser.add_argument("--verify", type=Path, help="paired OFF/ON report")
    args = parser.parse_args()
    calibration = json.loads(args.report.read_text())
    points = screen(calibration)
    output = dict(points=points, remeasure=targets(points))
    if args.verify:
        try:
            output["verification"] = compare(
                points, calibration, json.loads(args.verify.read_text()))
        except ValueError as exc:
            parser.error(str(exc))
    print(json.dumps(output, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
