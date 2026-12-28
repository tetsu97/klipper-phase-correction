"""Compare VERIFY arms against any measured reference, offline (Python + NumPy)."""
import argparse
import csv
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tests"))
from _pc import load

stats = load("verification_stats")
FIELDS = ("stepper", "direction", "metric", "reference", "arm", "motor_mm_s",
          "pairs", "blocks", "reference_um", "arm_um", "change_pct",
          "low95_pct", "high95_pct", "retained_disturbance")


def measurements(report):
    """Apply VERIFY's exclusions to whole blocks of matched strokes."""
    seen, groups, drop, retained = set(), {}, set(), set()
    for r in report["rows"]:
        motor, arm, v = r["stepper"], r["arm"], r["speed"]
        key = (motor, r["rep"], v, r["dir"])
        if not (math.isfinite(v) and v > 0) or r["dir"] not in (-1, 1):
            raise ValueError("invalid motor speed or direction")
        if (key, arm) in seen:
            raise ValueError("duplicate arm in a paired measurement")
        seen.add((key, arm))
        groups.setdefault(key, set()).add(arm)
        if "disturbed" in r:
            info = (report.get("disturbed") or {}).get(motor, {})
            if v in info.get("kept_speeds", []):
                retained.add((motor, v))
            else:
                drop.add(key)
    if not groups or any(a != set(report["arms"]) for a in groups.values()):
        raise ValueError("incomplete set of arms in VERIFY report")
    rows = []
    strokes = [dict(r) for r in report["rows"]]
    stats.common_band(strokes, report.get("motor_harmonics") or {})
    for r in strokes:
        if (r["stepper"], r["rep"], r["speed"], r["dir"]) in drop:
            continue
        row = dict(r)
        for h, val in r["disp_h"].items():
            row["H" + h] = None if int(h) in r["out_of_band"] else val
        rows.append(row)
    if not rows:
        raise ValueError("no usable strokes")
    return rows, retained


def comparisons(report, ref=None):
    if report["type"] != "verify" or len(report["arms"]) < 2:
        raise ValueError("expected a multi-arm VERIFY report")
    arms = report["arms"]
    ref = arms[0] if ref is None else ref
    if ref not in arms or len(set(arms)) != len(arms):
        raise ValueError("select a unique reference from " + ", ".join(arms))
    rows, retained = measurements(report)
    for motor in sorted({r["stepper"] for r in rows}):
        motor_rows = [r for r in rows if r["stepper"] == motor]
        orders = sorted({int(h) for r in motor_rows for h in r["disp_h"]})
        metrics = ["disp_harm", "disp_band"] + ["H%d" % h for h in orders]
        for direction in ("both", -1, 1):
            subset = [r for r in motor_rows if direction in ("both", r["dir"])]
            for metric in metrics:
                valid = [r for r in subset if r.get(metric) is not None
                         and math.isfinite(r[metric]) and r[metric] > 0]
                for arm in arms:
                    if arm == ref:
                        continue
                    pairs = stats.paired_rows(valid, motor, metric, ref, arm)
                    if not pairs:
                        continue
                    speeds = sorted({v for _, v in pairs})
                    result = stats.compare(valid, motor, speeds, metric, ref, arm)
                    total = dict(result["total"], speed="all",
                                 pairs=sum(len(p) for p in pairs.values()),
                                 blocks=len({rep for rep, _ in pairs}))
                    for cell in [total] + result["cells"]:
                        speed = cell["speed"]
                        affected = speeds if speed == "all" else [speed]
                        pct = [None if x is None else 100 * x
                               for x in [cell["change"]] + cell["ci"]]
                        yield (motor, direction, metric, ref, arm, speed,
                               cell["pairs"], cell["blocks"], cell["off_um"],
                               cell["on_um"], *pct,
                               any((motor, v) in retained for v in affected))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("report", type=Path)
    parser.add_argument("--reference", help="exact arm name (default first arm)")
    args = parser.parse_args()
    try:
        rows = list(comparisons(json.loads(args.report.read_text()), args.reference))
        if not rows:
            raise ValueError("no valid pairs")
    except (OSError, ValueError, TypeError, KeyError, AttributeError) as e:
        parser.error(str(e))
    writer = csv.writer(sys.stdout)
    writer.writerow(FIELDS)
    writer.writerows(rows)


if __name__ == "__main__":
    main()
