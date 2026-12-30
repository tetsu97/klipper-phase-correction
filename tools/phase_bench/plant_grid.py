"""Rescore completed synthetic trials against the same seed at 1 mm/s spacing."""
import argparse
import csv
from functools import partial
import multiprocessing
from pathlib import Path

from plant_replay import simulate


def pair(task, subdivisions=1):
    seed, policy = task[:2]
    plant = task[2] if len(task) > 2 else "standard"
    ref, trial = {}, {}
    for mode, grid in (("base", ref), (policy, trial)):
        if simulate(seed, mode, grid, plant, subdivisions)["state"] != "ok":
            raise ValueError("unexpected failure replaying %s/%s" % (seed, mode))
    worst = max(ref, key=lambda k: trial[k]-ref[k])
    count = sum(trial[k] > max(ref[k]*1.1, ref[k]+.01) for k in ref)
    sensitive = sum(trial[k] > max(ref[k]*1.05, ref[k]+.005) for k in ref)
    integer = sum(trial[k] > max(ref[k]*1.1, ref[k]+.01)
                  for k in ref if k[0] == int(k[0]))
    return (seed, policy, sum(trial.values())/sum(ref.values()),
            max(trial.values())/max(ref.values()), trial[worst]-ref[worst],
            *worst, count, sensitive, integer, subdivisions, plant)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--start", type=int, default=0)
    parser.add_argument("--jobs", type=int, default=1)
    parser.add_argument("--changed-only", action="store_true",
                        help="only ROBUST rows with recorded accepted changes")
    parser.add_argument("--subdivisions", type=int, default=1)
    args = parser.parse_args()
    if args.subdivisions < 1 or args.jobs < 1:
        parser.error("subdivisions and jobs must be positive")
    with args.source.open() as src, args.output.open("x") as dst, \
            multiprocessing.Pool(args.jobs) as pool:
        tasks = ((int(r["seed"]), r["policy"], r.get("plant", "standard"))
                 for r in csv.DictReader(src)
                 if r["state"] == "ok" and int(r["seed"]) >= args.start
                 and (not args.changed_only or int(r["changes"])))
        out = csv.writer(dst)
        out.writerow(["seed", "policy", "mean_ratio", "peak_ratio", "max_delta_um",
                      "worst_v", "sign", "cells_above_10pct_and_0.01um",
                      "cells_above_5pct_and_0.005um", "integer_cells_above_10pct_and_0.01um",
                      "subdivisions", "plant"])
        out.writerows(pool.imap(partial(pair, subdivisions=args.subdivisions), tasks, chunksize=4))


if __name__ == "__main__":
    main()
