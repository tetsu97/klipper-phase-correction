"""Rescore completed synthetic trials against the same seed at 1 mm/s spacing."""
import argparse
import csv
import multiprocessing
from pathlib import Path

from plant_replay import simulate


def pair(task):
    seed, policy = task
    ref, trial = {}, {}
    for mode, grid in (("base", ref), (policy, trial)):
        if simulate(seed, mode, grid)["state"] != "ok":
            raise ValueError("unexpected failure replaying %s/%s" % (seed, mode))
    worst = max(ref, key=lambda k: trial[k]-ref[k])
    count = sum(trial[k] > max(ref[k]*1.1, ref[k]+.01) for k in ref)
    return (seed, policy, sum(trial.values())/sum(ref.values()),
            max(trial.values())/max(ref.values()), trial[worst]-ref[worst],
            *worst, count)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--start", type=int, default=0)
    parser.add_argument("--jobs", type=int, default=1)
    parser.add_argument("--changed-only", action="store_true",
                        help="only ROBUST rows with recorded accepted changes")
    args = parser.parse_args()
    with args.source.open() as src, args.output.open("x") as dst, \
            multiprocessing.Pool(args.jobs) as pool:
        tasks = ((int(r["seed"]), r["policy"]) for r in csv.DictReader(src)
                 if r["state"] == "ok" and int(r["seed"]) >= args.start
                 and (not args.changed_only or int(r["changes"])))
        out = csv.writer(dst)
        out.writerow(["seed", "policy", "mean_ratio", "peak_ratio", "max_delta_um",
                      "worst_v", "sign", "cells_above_10pct_and_0.01um"])
        out.writerows(pool.imap(pair, tasks, chunksize=4))


if __name__ == "__main__":
    main()
