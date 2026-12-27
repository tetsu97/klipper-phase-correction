"""Lock and compare per-motor replay results on an identical private corpus."""
import argparse
import hashlib
import json
import math
from pathlib import Path


def fingerprint(folder):
    digest = hashlib.sha256()
    for path in sorted(folder.glob("*.json")):
        digest.update(hashlib.sha256(path.read_bytes()).digest())
    return digest.hexdigest()


def snapshot(folder, corpus):
    results = {}
    for task in ("tails", "grids"):
        for source in ("public", "panel", "machine"):
            data = json.loads((folder / (task + "-" + source + ".json")).read_text())
            if not data["rows"]:
                raise ValueError("empty results")
            for r in data["rows"]:
                if "skip" in r:
                    raise ValueError("unscored fit: " + r["skip"])
                key = "/".join(map(str, (task, source, r["group"], r["session"],
                                         r["motor"], r["cap"], r["sensitivity"])))
                if key in results:
                    raise ValueError("duplicate key")
                if not all(math.isfinite(x) and x >= 0 for x in r["values"].values()):
                    raise ValueError("invalid score")
                results[key] = r["values"]
    return dict(corpus=fingerprint(corpus), results=results)


def compare(old, new):
    if old["corpus"] != new["corpus"]:
        raise ValueError("corpus changed")
    if old["results"].keys() != new["results"].keys():
        raise ValueError("coverage changed")
    worse, better = 0, 0
    for case, before in old["results"].items():
        after = new["results"][case]
        if before.keys() != after.keys():
            raise ValueError("algorithm list changed")
        for model, x in before.items():
            y = after[model]
            if not math.isclose(x, y, abs_tol=1.e-9, rel_tol=1.e-6):
                if y > x:
                    worse += 1
                    if worse <= 5:
                        print("Higher residual:", case, model, x, y)
                else:
                    better += 1
    return worse, better


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("corpus", type=Path)
    parser.add_argument("results", type=Path)
    parser.add_argument("baseline", type=Path)
    parser.add_argument("--record", action="store_true")
    args = parser.parse_args()
    current = snapshot(args.results, args.corpus)
    print("Scores:", sum(map(len, current["results"].values())))
    if args.record:
        with args.baseline.open("x") as f:
            json.dump(current, f, sort_keys=True, allow_nan=False)
    else:
        worse, better = compare(json.loads(args.baseline.read_text()), current)
        print("Worse:", worse, "Better:", better)
        if worse:
            raise SystemExit(1)


if __name__ == "__main__":
    main()
