"""Audit a proposed speed list against a previous calibration, offline."""
import argparse
import json
from pathlib import Path

if __package__:
    from .bench import ex
    from .prepare import extract
else:
    from bench import ex
    from prepare import extract


def protect(record, requested):
    """Keep measured range boundaries even if that exceeds the budget."""
    plan = record["plan"]
    if not requested or set(requested).difference(plan):
        raise ValueError("use a non-empty subset of the original speed plan")
    keep = ex.protected_speeds(record["rows"], plan, record["hs"])
    return dict(boundaries=keep, restored=sorted(set(keep).difference(requested)),
                speeds=sorted(set(requested).union(keep)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("report", type=Path)
    parser.add_argument("--speeds", type=str, required=True,
                        help="comma-separated subset of original motor speeds")
    args = parser.parse_args()
    raw = json.loads(args.report.read_text())
    data = extract(raw, 0)
    if not data or len(data["records"]) != len(raw["steppers"]):
        parser.error("need a complete, ungrouped along-axis calibration")
    if any(st.get("gap_points") or any(r.get("gap") for r in st["report"])
           for st in raw["steppers"].values()):
        parser.error("keep the full plan with its added gap probes")
    try:
        requested = [float(v) for v in args.speeds.split(",")]
        motors = {n: protect(record, requested) for n, record in
                  zip(raw["steppers"], data["records"])}
    except ValueError as err:
        parser.error(str(err))
    print(json.dumps(motors, indent=2))


if __name__ == "__main__":
    main()
