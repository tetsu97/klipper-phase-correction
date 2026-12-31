"""Offline screening and paired validation of single-knot repairs.

No printer access. An outlier is a request for measurement, never a
replacement by itself. Speeds are motor speeds. Complex coefficients are
in radians, diagnostic distances and probe sizes in milliradians.
"""
import argparse
import json
import math
from pathlib import Path
import sys

from knot_check import estimates, tracks

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tests"))
from _pc import load

_rules = load("repair_rules")
targets, ratios = _rules.targets, _rules.ratios
SIZES, probe_fit, adaptive = _rules.SIZES, _rules.probe_fit, _rules.adaptive
improves, choose, validate = _rules.improves, _rules.choose, _rules.validate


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
