"""Offline, paired comparisons within one VERIFY report. No printer I/O."""
import argparse
import json
import math
from pathlib import Path
import statistics
import time
import tracemalloc


def _positive(x):
    return type(x) in (float, int) and math.isfinite(x) and x > 0


def _metric(pairs):
    """One speed and direction. Missing or zero baselines have no ratio."""
    if not all(_positive(x) and _positive(y) for x, y in pairs):
        return None
    a, b = zip(*pairs)
    log_ratios = [math.log(y) - math.log(x) for x, y in pairs]
    return dict(reference_um=statistics.geometric_mean(a),
                candidate_um=statistics.geometric_mean(b),
                change_pct=100 * math.expm1(statistics.mean(log_ratios)),
                lower_pairs=sum(y < x for x, y in pairs),
                paired_log_sd=(statistics.stdev(log_ratios)
                               if len(pairs) > 1 else None))


def _summary(cells):
    valid = [c for c in cells if c["total"]]
    result = dict(cells=len(cells), usable=len(valid))
    if not valid:
        return result
    changes = [c["total"]["change_pct"] for c in valid]
    worst = max(valid, key=lambda c: c["total"]["change_pct"])
    result.update(
        change_pct=100 * math.expm1(statistics.mean(
            math.log(c["total"]["candidate_um"]) -
            math.log(c["total"]["reference_um"]) for c in valid)),
        regressions=sum(v > 10 + 1e-10 for v in changes),
        worst=dict(stepper=worst["stepper"], speed=worst["speed"],
                   direction=worst["direction"], change_pct=max(changes)))
    return result


def compare(report, reference, candidate):
    """Use repeat IDs. Never compare two calibrations by assuming row order."""
    arms = report.get("arms") or []
    repeats = report.get("repeats")
    if (report.get("type") != "verify" or report.get("moves")
            or report.get("disturbed") or any(
                link.get("warn_from") is not None
                for link in (report.get("link") or {}).values())):
        raise ValueError("need undisturbed motor VERIFY without link warnings")
    if (reference == candidate or arms.count(reference) != 1
            or arms.count(candidate) != 1 or type(repeats) is not int
            or repeats < 1):
        raise ValueError("expected two distinct recorded arms and a repeat count")
    groups = {}
    for r in report["rows"]:
        key = r["stepper"], r["dir"], r["speed"]
        if (not key[0] or type(key[1]) is not int or key[1] not in (-1, 1)
                or not _positive(key[2])):
            raise ValueError("invalid motor, direction or speed")
        group = groups.setdefault(key, {})
        if r["arm"] not in (reference, candidate):
            continue
        slot = r["arm"], r["rep"]
        if (slot in group or type(r["rep"]) is not int
                or not 0 <= r["rep"] < repeats or r.get("disturbed")):
            raise ValueError("duplicate, disturbed or invalid repeat")
        group[slot] = r
    if not groups:
        raise ValueError("no measurements")
    cells = []
    for (motor, sign, speed), group in sorted(groups.items()):
        if len(group) != 2 * repeats:
            raise ValueError("incomplete pairs")
        pairs = [(group[reference, i], group[candidate, i])
                 for i in range(repeats)]
        missing = {h for r in group.values() for h in r.get("out_of_band", [])}
        if any(set(r.get("out_of_band", [])) != missing for r in group.values()):
            raise ValueError("harmonic coverage changed inside a cell")

        def measure(field):
            return _metric([(a.get(field), b.get(field)) for a, b in pairs])

        def order(h):
            if h in missing:
                return None

            def value(r):
                values = r.get("disp_h") or {}
                return values.get(str(h), values.get(h))
            return _metric([(value(a), value(b)) for a, b in pairs])

        cells.append(dict(stepper=motor, direction=sign, speed=speed,
                          total=measure("disp_harm"), band=measure("disp_band"),
                          h1=order(1), h2=order(2)))
    directions = []
    for motor, sign in sorted({k[:2] for k in groups}):
        subset = [c for c in cells if (c["stepper"], c["direction"])
                  == (motor, sign)]
        directions.append(dict(stepper=motor, direction=sign,
                               **_summary(subset)))
    return dict(reference=reference, candidate=candidate, pairs=repeats,
                strokes_compared=2 * repeats * len(cells),
                summary=_summary(cells), directions=directions, cells=cells)


def calibration_cost(report):
    """Count recorded cruises, including retries, without inferring causality."""
    if report.get("type") != "calibration":
        raise ValueError("expected a calibration report")
    runs = report.get("runs")
    if not isinstance(runs, list) or not runs:
        raise ValueError("missing calibration strokes")
    times = [r.get("wall") for r in runs]
    span = None
    if all(_positive(x) for x in times) and times == sorted(times):
        span = times[-1] - times[0]
    checks = []
    for name, motor in report["steppers"].items():
        robust = motor.get("robust") or {}
        for q in robust.get("directions", [robust] if robust else []):
            checks.append(dict(stepper=name, direction=q.get("direction"),
                               speed=q.get("speed"), harmonic=q.get("harmonic"),
                               decision=q.get("decision"), reason=q.get("reason")))
    return dict(strokes=len(runs), first_to_last_wall_s=span, checks=checks)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("verify", type=Path)
    parser.add_argument("reference")
    parser.add_argument("candidate")
    parser.add_argument("--calibration", type=Path,
                        help="report costs separately for a calibration")
    parser.add_argument("--profile", action="store_true",
                        help="measure offline CPU and traced Python allocations")
    args = parser.parse_args()
    if args.profile:
        tracemalloc.start()
        start = time.process_time()
    try:
        result = compare(json.loads(args.verify.read_text()),
                         args.reference, args.candidate)
        if args.calibration:
            result["calibration"] = calibration_cost(
                json.loads(args.calibration.read_text()))
        if args.profile:
            result["offline"] = dict(cpu_s=time.process_time() - start,
                                     peak_bytes=tracemalloc.get_traced_memory()[1])
        print(json.dumps(result, indent=2, allow_nan=False))
    except (OSError, ValueError, KeyError, TypeError, AttributeError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
