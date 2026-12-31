"""Offline comparison of per-direction rechecks on the synthetic motor.

The four-way H2 experiment is confined to this process. No printer connection.
Use a process pool, never threads, because the spies patch module globals.
"""
import argparse
import csv
import math
import multiprocessing
from pathlib import Path
from unittest.mock import patch

import plant_replay as plant
from _pc import load

robust, candidates, validation, models, stats, verify, profiles = load(
    "robust", "robust_candidates", "robust_validation", "models",
    "verification_stats", "verify", "profiles")
POLICIES = ("base", "single", "both", "h2", "adaptive",
            "compact", "four", "four_adaptive", "fast", "four_fast")
ORIGINAL = candidates.choices


def four_choices(triple, fresh, pts):
    """The original is always the control. Only H2 changes its search."""
    old = triple[1]
    if old["h"] != 2:
        return ORIGINAL(triple, fresh, pts)
    v = models.knot_speed(old["speed"])
    bridge = profiles.continuous([p for p in pts if p[0] != v])
    result = {"repeat": fresh["c"], "interpolation": models.lookup(bridge, v)}
    weights = []
    for row in (old, fresh):
        g, noise = row.get("G"), row.get("noise")
        if isinstance(g, (tuple, list)):
            g = complex(*g)
        if not g or not noise or not (math.isfinite(abs(g)) and 0 < noise < math.inf):
            return result
        weights.append(models.point_weight(g, noise))
    a, b = weights
    if a + b > 0:
        result["precision"] = (a * complex(*old["c"]) + b * fresh["c"]) / (a + b)
    return result


def stop_after(samples, centre, h, hs, adaptive, *, prefix=False):
    """Identify the first impossible pair count. Never accept on a prefix.

    Strict comparisons need 3/4 wins. An adaptive extension needs at
    least 3/4 raw decreases, then 6/8. Only centre H and all three totals
    have those requirements. Do not apply a majority gate to flank H.
    """
    failures = {}
    seen = set()
    track = None
    if len(samples) % 2:
        raise ValueError("unmatched pair")
    for i in range(0, len(samples), 2):
        a, b = samples[i:i+2]
        if a["arm"] == "candidate":
            a, b = b, a
        v, rep = a["speed"], a["rep"]
        key = (v, rep)
        if track is None:
            track = a["stepper"], a["dir"]
        if track != (a["stepper"], a["dir"]):
            raise ValueError("mixed directions or motors")
        if ((a["arm"], b["arm"]) != ("base", "candidate") or key in seen
                or any(a[k] != b[k] for k in ("speed", "dir", "rep", "stepper"))):
            raise ValueError("unmatched or duplicate pair")
        seen.add(key)
        for order in ([0, h] if v == centre else [0]):
            x, y = a, b
            if order:
                x = dict(a, disp_harm=a["disp_h"][order])
                y = dict(b, disp_harm=b["disp_h"][order])
            if adaptive:
                win = y["disp_harm"] < x["disp_harm"]
            else:
                win = stats._direction_evidence(
                    [(x, y)], [order] if order else hs, 1, False, verify.NOISE_SNR)["lower"]
            if not win:
                tag = v, order
                failures[tag] = failures.get(tag, 0) + 1
                if failures[tag] >= (2 if rep < 4 else 3):
                    return i + 2
    return None if prefix else len(samples)


class PriorityOrder:
    """Try the speed with the smallest fractional correction change first.

    This is a risk proxy, not a measured benefit. Consume the same shuffle
    as the regular policy. Randomize ties and preserve each arm shuffle.
    """
    def __init__(self, rng, original, trial, key):
        self.rng = rng
        self.original = original[key]
        self.trial = trial[key]

    def _fraction(self, speed):
        old = models.lookup(self.original, speed)
        new = models.lookup(self.trial, speed)
        return abs(new - old) / (.001 + abs(old))

    def shuffle(self, items):
        self.rng.shuffle(items)
        if len(items) == 3:  # three speeds, two arms
            items.sort(key=self._fraction)


def score(p, m, tabs, sign, v):
    orders = tuple(plant.harness.HS) + getattr(p, "auxiliary", ())
    return math.sqrt(sum(p.residual(tabs, h, v, sign)**2
                         for h in orders if m.measurable(h, v)))


def truth(p, m, speeds, sign, before, trial):
    """Score only the affected interval, including unobserved speeds."""
    left, v, right = speeds
    lo, hi = 2*left-v, 2*right-v
    grid = [i/2 for i in range(int(lo*2)+1, math.ceil(hi*2))]
    pair = [(score(p, m, before, sign, t), score(p, m, trial, sign, t)) for t in grid]
    a, b = map(sum, zip(*pair))
    return dict(delta=(b-a)/len(pair), better=b < .9*a and a-b > .01*len(pair),
                worse=b > 1.1*a and b-a > .01*len(pair),
                spike=any(y > max(x*1.1, x+.01) for x, y in pair))


def run(seed, name, policy):
    if policy not in POLICIES + HOLDOUT + DRIFT + ORDER:
        raise ValueError(policy)
    four = policy.startswith(("four", "repeat"))
    adaptive = "adaptive" in policy
    shorten = policy.endswith("fast")
    checks = []
    real_recheck, real_one = robust.recheck, robust._recheck
    real_verify, real_sample = validation.verify, validation.sample

    def begin(cal, m, plans, rows, tables):
        cal.robust = 1 if policy == "single" else 2
        cal.robust_h2 = policy not in ("single", "both")
        cal.robust_adaptive = adaptive
        cal.robust_end = cal.robust_h2_verify = False
        return real_recheck(cal, m, plans, rows, tables)

    def one(cal, m, plans, rows, tables, hs, targets, ends, log):
        # Let an otherwise idle direction compete in the experiment only.
        if four and not targets and not ends and "h2_review" in log:
            targets = [dict(log["h2_review"], trigger="review")]
        return real_one(cal, m, plans, rows, tables, hs, targets, ends, log)

    def measure(cal, m, speeds, sign, lengths, hs, original, trial, rng, log,
                progress=None):
        # Only one motor is simulated. The negative direction is measured
        # last. This shortcut would not hold for the first of two motors.
        allow_stop = shorten or (policy.endswith("_last") and sign == -1)
        if "_risk" in policy:
            rng = PriorityOrder(rng, original, trial, (log["harmonic"], int(sign > 0)))
        samples = []
        p = cal.run_at.__self__

        class Impossible(Exception):
            pass

        def capture(*args, **kwargs):
            row, z = real_sample(*args, **kwargs)
            samples.append(row)
            if allow_stop and len(samples) % 2 == 0 and len(samples) not in (24, 48):
                if stop_after(samples, speeds[1], log["harmonic"], hs, adaptive, prefix=True):
                    raise Impossible
            return row, z

        with patch.object(validation, "sample", capture):
            try:
                z = real_verify(cal, m, speeds, sign, lengths, hs, original, trial,
                                rng, log, progress)
            except Impossible:
                cal.check_abort()
                log["reason"] = "early rejection"
                z = None
        cut = stop_after(samples, speeds[1], log["harmonic"], hs, adaptive)
        if cut < len(samples) and z is not None:
            raise AssertionError("incorrect early exit")
        key = log["harmonic"], int(sign > 0)
        if any(original.get(k, []) != trial.get(k, []) for k in
               set(original).union(trial) - {key}):
            raise AssertionError("collateral change")
        checks.append((log, len(samples), len(samples)-cut,
                       truth(p, m, speeds, sign, original, trial)))
        return z

    def choices(triple, fresh, pts):
        if policy.startswith("repeat") and triple[1]["h"] == 2:
            return {"repeat": fresh["c"]}
        if four or policy == "compact":
            return four_choices(triple, fresh, pts)
        return ORIGINAL(triple, fresh, pts)

    with patch.object(robust, "recheck", begin), patch.object(robust, "_recheck", one), \
            patch.object(validation, "verify", measure), \
            patch.object(candidates, "choices", choices):
        result = plant.simulate(seed, "base" if policy == "base" else "beta6",
                                plant_name=name)
    accepted = [item for item in checks if item[0]["decision"] == "accepted"]
    if result.get("changes", 0) != len(accepted):
        raise AssertionError("unexpected number of REFIT changes")
    return dict(plant=name, seed=seed, kind=result["kind"], policy=policy,
                state=result["state"], total=result.get("total"), strokes=result["strokes"],
                attempts=len(checks), accepted=len(accepted),
                extra=sum(n > 24 for _, n, _, _ in checks),
                paired=sum(n for _, n, _, _ in checks),
                early=sum(q.get("reason") == "early rejection" for q, _, _, _ in checks),
                saved=sum(cut for _, _, cut, _ in checks),
                useful=sum(t["better"] and not t["spike"] for _, _, _, t in accepted),
                missed=sum(t["better"] and not t["spike"] and q["decision"] != "accepted"
                           for q, _, _, t in checks),
                worse=sum(t["worse"] for _, _, _, t in accepted),
                spikes=sum(t["spike"] for _, _, _, t in accepted),
                delta=sum(t["delta"] for _, _, _, t in accepted),
                selections=" ".join("%+d/H%d/%s/%s/%s" % (
                    q["direction"], q["harmonic"], q["trigger"], q["candidate"],
                    q["decision"]) for q, _, _, _ in checks))


HOLDOUT = ("base", "h2", "fast", "adaptive", "adaptive_fast",
           "four_adaptive", "four_adaptive_fast", "repeat_adaptive",
           "repeat_adaptive_fast")


DRIFT = ("base", "four_adaptive", "four_adaptive_fast", "repeat_adaptive",
         "repeat_adaptive_fast", "four_adaptive_last", "repeat_adaptive_last",
         "h2", "fast")
ORDER = tuple(name + suffix
              for name in ("four_adaptive", "repeat_adaptive", "h2")
              for suffix in ("", "_fast", "_last", "_risk", "_risk_fast"))
STROKE = plant.Plant.stroke


def late_drift(self, m, v, s, length, cs, active, kind=None):
    """Continue drift to stroke 240. The scoring target is still settled."""
    drift = self.drift
    t = self.count + 1
    self.drift *= min(1., t/240.) / min(1., t/150.)
    try:
        return STROKE(self, m, v, s, length, cs, active, kind)
    finally:
        self.drift = drift


def batch(task):
    seed, name, policies = task
    if policies in (DRIFT, ORDER):
        with patch.object(plant.Plant, "stroke", late_drift):
            rows = [run(seed, name, policy) for policy in policies]
    else:
        rows = [run(seed, name, policy) for policy in policies]
    if len({r["state"] for r in rows}) != 1:
        raise AssertionError("unmatched capture failure")
    return rows


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("output", type=Path)
    group = ap.add_mutually_exclusive_group()
    group.add_argument("--holdout", action="store_true",
                       help="compare early stops and repeat-only on fresh seeds")
    group.add_argument("--drift", action="store_true",
                       help="stress checks during ongoing drift, drift seeds only")
    group.add_argument("--order", action="store_true",
                       help="compare speed order and early stops under late drift")
    ap.add_argument("--count", type=int, default=64)
    ap.add_argument("--start", type=int)
    ap.add_argument("--jobs", type=int, default=1)
    args = ap.parse_args()
    if args.jobs < 1 or args.count < 1:
        ap.error("positive count and workers required")
    if args.start is None:
        args.start = (335872 if args.order else 294912 if args.drift
                      else 278528 if args.holdout else 262144)
    if (args.drift or args.order) and args.start % len(plant.KINDS):
        ap.error("drift start must be a multiple of the number of plant kinds")
    with args.output.open("x") as f, multiprocessing.Pool(args.jobs) as pool:
        policies = (ORDER if args.order else DRIFT if args.drift
                    else HOLDOUT if args.holdout else POLICIES)
        if args.drift or args.order:
            seeds = (args.start + i*len(plant.KINDS) + plant.KINDS.index("drift")
                     for i in range(args.count))
        else:
            seeds = range(args.start, args.start+args.count)
        tasks = ((i, name, policies) for i in seeds
                 for name in ("asymmetric", "coupled"))
        writer = None
        for rows in pool.imap(batch, tasks, chunksize=4):
            if writer is None:
                writer = csv.DictWriter(f, rows[0])
                writer.writeheader()
            writer.writerows(rows)
