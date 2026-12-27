"""Extract numeric replay inputs from local calibration reports only."""
import argparse
import hashlib
import json
import math
from pathlib import Path

if __package__:
    from .bench import models
else:
    from bench import models


def extract(report, group):
    if (report.get("type") != "calibration" or report.get("schema") not in (2, 3)
            or report.get("axes") != "along" or report.get("joint")
            or report.get("warm") or (len(report["steppers"]) > 2
                                      and not report.get("groups"))):
        return None
    records = []
    for name, st in report["steppers"].items():
        if (st.get("members") != [name] or not st.get("fingerprint")
                or any(st.get(k) for k in ("kept", "merged", "split", "joint"))
                or any(r.get("warm") or r.get("carried") or r.get("split")
                       for r in st["report"])):
            continue
        gaps = set(st.get("gap_points") or [])
        plan = sorted(float(v) for v in st["speeds"] if v not in gaps)
        if (len(plan) != len(set(plan)) or not plan
                or any(v <= 0 or not math.isfinite(v) for v in plan)):
            raise ValueError("invalid speed plan")
        hs = st.get("harmonics", report["harmonics"])
        if not hs or any(type(h) is not int or h < 1 for h in hs):
            raise ValueError("invalid harmonics")
        period = float(st["period_mm"])
        if not 0 < period < math.inf:
            raise ValueError("invalid motor period")
        rows, seen = [], set()
        for row in st["report"]:
            if row.get("gap") or row["speed"] not in plan:
                continue
            idx = (row["speed"], row["dir"], row["h"])
            if idx in seen or idx[1] not in (-1, 1) or idx[2] not in hs:
                raise ValueError("duplicate or invalid measurement")
            seen.add(idx)
            x = dict(h=int(idx[2]), dir=int(idx[1]), speed=float(idx[0]),
                     ok=bool(row["ok"]), noise=float(row.get("noise") or 0.))
            # The table builder only needs the category, never free text.
            x["why"] = next((s for s in models.FAILED_WHY
                             if str(row.get("why", "")).startswith(s)), "")
            for field in ("G", "d", "c", "resid"):
                a, b = row[field]
                x[field] = [float(a), float(b)]
            rows.append(x)
        if rows:
            records.append(dict(hs=hs, period=period, plan=plan, rows=rows,
                                stock=st["fingerprint"].get(
                                    "wavetable", "default") == "default"))
    if not records:
        return None
    digest = hashlib.sha256(json.dumps(report, sort_keys=True).encode()).hexdigest()
    return dict(group=group, session=digest[:20], records=records)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("reports", type=Path, nargs="+")
    parser.add_argument("--group", required=True, type=int,
                        help="0 for a lab machine, 1-1000 for development, "
                             "1001+ for validation. Reuse IDs within an issue.")
    args = parser.parse_args()
    if args.group < 0:
        parser.error("group may not be negative")
    args.folder.mkdir(mode=0o700, parents=True, exist_ok=True)
    for path in args.reports:
        data = extract(json.loads(path.read_text()), args.group)
        if not data:
            print("Ineligible report")
            continue
        target = args.folder / (data["session"] + ".json")
        payload = json.dumps(data, allow_nan=False)
        if target.exists():
            if target.read_text() != payload:
                raise ValueError("report already assigned to another group")
            print("Duplicate report")
            continue
        with target.open("x") as f:
            f.write(payload)
        print(data["session"], len(data["records"]), "motor(s)")


if __name__ == "__main__":
    main()
