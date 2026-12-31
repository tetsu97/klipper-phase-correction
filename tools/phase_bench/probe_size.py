"""Offline-only H2 probe size experiment for directional ROBUST.

Measure a fixed family or choose from the *original* point. This does
not change live calibration. Each job runs in a separate process because
the calibration harness temporarily patches module globals.
"""
import argparse
import csv
import json
import math
import multiprocessing
from pathlib import Path
from unittest.mock import patch

import direction_bench as bench

SIZES = (5, 10, 15, 20)  # mrad
POLICIES = ("current", "adaptive", "floor10") + tuple(map(str, SIZES))


def choose(old):
    """Smallest size with predicted SNR > 8 and relative fit error <= 25%.

    The fit residual comes from simultaneous probes, so this assumption
    needs validation with the other orders held fixed. No extrapolation
    past 20 mrad. Return the nominal size if evidence is missing.
    """
    if old.get("h") != 2 or not old.get("ok") or old.get("weak_retry"):
        return 10
    gain, noise, error = old.get("G"), old.get("noise"), old.get("fit_rms")
    if gain is None or noise is None or error is None:
        return 10
    if isinstance(gain, (tuple, list)):
        gain = complex(*gain)
    gain = abs(gain)
    if not (0 < gain < math.inf and 0 < noise < math.inf and 0 <= error < math.inf):
        return 10
    for size in SIZES:
        response = gain * (size / 1000.)
        if response > 8 * noise and response >= 4 * error:
            return size
    return 10


def preview(report):
    """What would each accepted H2 point request if it were rechecked?"""
    for name, motor in report["steppers"].items():
        for r in motor.get("report", []):
            if r.get("h") != 2 or not r.get("ok") or r.get("weak_retry"):
                continue
            gain = r.get("G")
            if not isinstance(gain, (tuple, list)) or len(gain) != 2:
                continue
            g = abs(complex(*gain))
            noise, error = r.get("noise"), r.get("fit_rms")
            if (not noise or error is None or not 0 < g < math.inf
                    or not 0 < noise < math.inf or not 0 <= error < math.inf):
                continue
            current = 5 if g*.005 > 8*noise and error > .25*g*.010 else 10
            size = choose(r)
            yield dict(session=report.get("session"), motor=name,
                       direction=r["dir"], speed=r["speed"], current=current,
                       adaptive=size, floor10=max(10, size),
                       predicted_snr=size*.001*g/noise,
                       predicted_relative_error=error/(size*.001*g))


def run(seed, name, strategy, policy):
    if policy not in POLICIES:
        raise ValueError(policy)
    probes = []
    original = bench.robust._run

    def recheck(cal, motor, plans, rows, tables, q, hs, log, lengths):
        args = cal, motor, plans, rows, tables, q, hs, log, lengths
        if q["h"] != 2:
            return original(*args)
        point = cal.point_steps

        def change(*a, **kw):
            if kw.get("targets") != [2]:
                return point(*a, **kw)
            v, sign = q["speed"], q["dir"]
            old = next(r for r in rows if (r["speed"], r["dir"], r["h"]) == (v, sign, 2))
            if policy in ("adaptive", "floor10"):
                floor = 10 if policy == "floor10" else 5
                kw["probe"] = max(floor, choose(old)) / 1000.
            elif policy != "current":
                kw["probe"] = int(policy) / 1000.
            probes.append((sign, v, round(kw["probe"] * 1000)))
            return point(*a, **kw)

        with patch.object(cal, "point_steps", change):
            return original(*args)

    with patch.object(bench.robust, "_run", recheck):
        row = bench.run(seed, name, strategy)
    return dict(row, size_policy=policy, probes=" ".join(
        "%+d@%g=%d" % p for p in probes))


def batch(task):
    seed, name, strategy = task
    rows = [run(seed, name, strategy, p) for p in POLICIES]
    if len({r["state"] for r in rows}) != 1:
        raise AssertionError("unmatched failure")
    return rows


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("output", type=Path)
    ap.add_argument("--report", type=Path, action="append",
                    help="preview H2 sizes from a calibration JSON instead of simulating")
    ap.add_argument("--count", type=int, default=64)
    ap.add_argument("--start", type=int, default=401408)
    ap.add_argument("--jobs", type=int, default=1)
    args = ap.parse_args()
    if args.report:
        records = [row for path in args.report for row in preview(json.loads(path.read_text()))]
        if not records:
            ap.error("no accepted H2 fit with usable gain, noise and residual")
        with args.output.open("x") as f:
            writer = csv.DictWriter(f, records[0])
            writer.writeheader()
            writer.writerows(records)
        raise SystemExit(0)
    if args.count < 1 or args.jobs < 1:
        ap.error("positive count and workers required")
    tasks = ((seed, name, strategy)
             for seed in range(args.start, args.start + args.count)
             for name in ("asymmetric", "coupled")
             for strategy in ("h2", "four_adaptive"))
    with args.output.open("x") as f, multiprocessing.Pool(args.jobs) as pool:
        writer = None
        for rows in pool.imap(batch, tasks, chunksize=4):
            if writer is None:
                writer = csv.DictWriter(f, rows[0])
                writer.writeheader()
            writer.writerows(rows)
