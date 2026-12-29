"""Replay the local paired gate on complete three-speed VERIFY blocks."""
import argparse
import cmath
from collections import Counter, defaultdict
import hashlib
import itertools
import json
import math
from pathlib import Path
import random
import resource
import statistics
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tests"))
from _pc import load


def extract(doc, kind, target, speeds):
    """Retain numeric measurements only. Baseline is the first VERIFY arm."""
    if (kind not in ("aa", "ab") or target not in (1, 2)
            or len(speeds) != 3 or sorted(set(speeds)) != speeds
            or doc.get("disturbed") or doc.get("type") != "verify"
            or doc.get("repeats") != 8 or len(doc["arms"]) < 2):
        raise ValueError("need a clean eight-pair VERIFY and three speeds")
    for trial in doc["arms"][1:]:
        arms = {doc["arms"][0]: "base", trial: "candidate"}
        for sign in (-1, 1):
            rows = []
            for r in doc["rows"]:
                if r["speed"] not in speeds or r["dir"] != sign or r["arm"] not in arms:
                    continue
                rows.append(dict(stepper="m", rep=r["rep"], arm=arms[r["arm"]],
                                 dir=sign, speed=r["speed"], disp_h=r["disp_h"],
                                 noise_h=r["noise_h"], disp_harm=r["disp_harm"],
                                 z=r.get("z_h", {}).get(str(target)),
                                 excluded=r.get("out_of_band", [])))
            yield dict(kind=kind, target=target, speeds=speeds, sign=sign, rows=rows)


def blocks(case):
    vs, h, sign = case["speeds"], case["target"], case["sign"]
    expected = Counter(itertools.product(range(8), vs, ("base", "candidate")))
    rows = case["rows"]
    if (len(vs) != 3 or sorted(set(vs)) != vs or sign not in (-1, 1)
            or h not in (1, 2) or case["kind"] not in ("aa", "ab")
            or Counter((r["rep"], r["speed"], r["arm"]) for r in rows) != expected):
        raise ValueError("incomplete or duplicate pairs")
    groups = [[] for _ in range(8)]
    orders = None
    for r in rows:
        row = dict(r, **{k: {int(i): v for i, v in r[k].items()}
                         for k in ("noise_h", "disp_h")})
        active = set(row["disp_h"]) - set(row["excluded"])
        if orders is None:
            orders = active
        if (row["dir"] != sign or row["stepper"] != "m" or active != orders
                or h not in active or not active <= row["noise_h"].keys()
                or any(not math.isfinite(x) or x < 0 for x in
                       [row["disp_harm"]] + [row[k][i] for i in active
                                             for k in ("disp_h", "noise_h")])):
            raise ValueError("invalid or mixed measurement band")
        groups[row["rep"]].append(row)
    return groups, sorted(orders)


def stability(rows, h):
    """Within-arm scatter of the target vibration, by speed."""
    cells = defaultdict(list)
    for r in rows:
        cells[r["speed"], r["arm"]].append(r)
    result = []
    for (speed, arm), group in sorted(cells.items()):
        z = [complex(*r["z"]) for r in group if r.get("z")]
        z = [x / abs(x) for x in z if x]
        phase = None
        if len(z) == len(group) and abs(sum(z)) > 1.e-10:
            phase = math.degrees(math.sqrt(statistics.mean(
                cmath.phase(x / sum(z)) ** 2 for x in z)))
        result.append(dict(speed=speed, arm=arm, phase_rms_deg=phase,
                           amplitude_sd_um=statistics.stdev(r["disp_h"][h] for r in group),
                           noise_um=statistics.median(r["noise_h"][h] for r in group)))
    return result


def replay(case, api, rng, null_trials):
    groups, orders = blocks(case)
    h = case["target"]
    decisions = []
    counts = Counter()

    def evaluate(indices, swaps):
        rows = []
        for rep, idx in enumerate(indices):
            for r in groups[idx]:
                arm = r["arm"]
                if idx in swaps:
                    arm = "base" if arm == "candidate" else "candidate"
                rows.append(dict(r, rep=rep, arm=arm))
        return api.evidence(rows, "m", case["speeds"], case["sign"], orders, h, len(indices))

    def decide(indices, flips):
        first = evaluate(indices[:4], flips)
        if not api.judge(first, h):
            return "accept4"
        if not api.promising(first, h):
            return "keep4"
        return "keep8" if api.judge(evaluate(indices, flips), h, True) else "accept8"

    for head in itertools.combinations(range(8), 4):
        indices = head + tuple(i for i in range(8) if i not in head)
        decisions.append(decide(indices, ()))
    counts.update(decisions)
    null = Counter()
    if case["kind"] == "aa":
        for _ in range(null_trials):
            indices = rng.sample(range(8), 8)
            flips = {i for i in indices if rng.getrandbits(1)}
            null[decide(indices, flips)] += 1
    return dict(kind=case["kind"], target=h, counts=dict(counts),
                null=dict(null), decisions=decisions,
                stability=stability(sum(groups, []), h))


def run(cases, seed, trials):
    # Also allow copying this standalone script to the pre-split checkout.
    root = Path(__file__).resolve().parents[2] / "phase_correction"
    if (root / "robust_validation.py").is_file():
        api = load("robust_validation")
    else:
        from types import SimpleNamespace
        old = load("robust")
        api = SimpleNamespace(evidence=old._evidence, judge=old._judge,
                              promising=old._promising)
    start, cpu = time.perf_counter(), time.process_time()
    rng = random.Random(seed)
    results = [replay(c, api, rng, trials) for c in cases]
    if not results:
        raise ValueError("empty corpus")
    counts, aa, null = Counter(), Counter(), Counter()
    for r in results:
        counts.update(r["counts"])
        if r["kind"] == "aa":
            aa.update(r["counts"])
            null.update(r["null"])
    summary = dict(cases=len(results), decisions=dict(counts),
                   paired_strokes=24 * (sum(counts.values()) + counts["accept8"] + counts["keep8"]),
                   aa_tests=sum(aa.values()), aa_false=aa["accept4"] + aa["accept8"],
                   null_tests=sum(null.values()), null_false=null["accept4"] + null["accept8"])
    rss = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    return dict(summary=summary, results=results, seed=seed, trials=trials,
                cpu_s=time.process_time() - cpu, elapsed_s=time.perf_counter() - start,
                peak_kib=rss / 1024 if sys.platform == "darwin" else rss)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("corpus", type=Path)
    parser.add_argument("--case", nargs=4, action="append",
                        metavar=("aa|ab", "ORDER", "SPEEDS", "VERIFY"))
    parser.add_argument("--output", type=Path)
    parser.add_argument("--baseline", type=Path)
    parser.add_argument("--seed", type=int, default=16833)
    parser.add_argument("--trials", type=int, default=1000)
    args = parser.parse_args()
    if args.case:
        cases = []
        for kind, h, vs, path in args.case:
            cases.extend(extract(json.loads(Path(path).read_text()), kind, int(h),
                                 list(map(float, vs.split(",")))))
        for c in cases:
            blocks(c)
        with args.corpus.open("x") as f:
            json.dump(cases, f, allow_nan=False)
        return
    if not args.output or args.trials < 0:
        parser.error("provide --output and a nonnegative trial count")
    source = args.corpus.read_bytes()
    result = run(json.loads(source), args.seed, args.trials)
    result["corpus_sha256"] = hashlib.sha256(source).hexdigest()
    changed = False
    if args.baseline:
        previous = json.loads(args.baseline.read_text())
        for key in ("seed", "trials", "corpus_sha256"):
            if previous[key] != result[key]:
                parser.error("incompatible baseline: " + key)
        changed = previous["results"] != result["results"]
        result["changed"] = changed
    with args.output.open("x") as f:
        json.dump(result, f, allow_nan=False)
    print(json.dumps({k: v for k, v in result.items() if k != "results"}))
    return int(changed)


if __name__ == "__main__":
    sys.exit(main())
