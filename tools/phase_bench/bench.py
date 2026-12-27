"""Offline-only phase correction replay. All velocities are motor mm/s."""
import argparse
import cmath
import collections
import concurrent.futures
import json
import math
from pathlib import Path
import statistics
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tests"))
from _pc import load

models, profiles, tables, ex = load("models", "profiles", "tables", "extrapolate")
MODES = ("standard", "beta2", "adaptive", "phase", "amplitude",
         "confidence", "h12", "long", "frequency")
CAPS = (60, 80, 100, 120, 150, 200)


def clipped(record, speeds, mode="off"):
    """Call the actual REFIT implementation on the selected rows only."""
    hs = record["hs"]
    fp = {"wavetable": "default" if record["stock"] else "custom"}
    st = dict(report=[x for x in record["rows"] if x["speed"] in speeds],
              members=["m"], fingerprint=fp, speeds=speeds,
              period_mm=record["period"])
    rep = dict(schema=3, type="calibration", axes="along", harmonics=hs,
               steppers={"m": st})
    store = tables.TableStore(["m"], hs)
    return ex.refit(store, rep, ["m"], None, mode)[0]["m"][0]


def tail(mode, h, direction, speeds, rows, period):
    # Return the hold and fade factors, bounded phase change, relative
    # amplitude change and confidence loss at the end of the prediction.
    if h != 1:
        return None
    samples = [dict(x, h=1) for x in rows if x["h"] == h]
    scatter = ex.stability(samples, speeds, direction)
    if scatter is None or scatter > .35:
        return None
    trust = max(0., 1. - scatter / .35)
    start, stop, angle, amp, loss = 1.25, 1.65, 0., 0., 0.
    if mode == "adaptive":
        start += .25 * trust
        stop += .35 * trust
    elif mode == "frequency":
        # At most 120 Hz additional hold, 200 Hz additional reach.
        start = min(1.5, 1 + 120 * period / speeds[-1])
        stop = min(2., 1 + 200 * period / speeds[-1])
    elif mode == "confidence":
        loss = .5 * (1. - trust)
    elif mode in ("phase", "amplitude"):
        series = {x["speed"]: complex(*x["c"]) for x in samples
                  if x["ok"] and (x["dir"] > 0) == bool(direction)}
        ratio = series[speeds[-1]] / series[speeds[-3]]
        if mode == "phase":
            angle = max(-.18, min(.18, .5 * cmath.phase(ratio)))
        else:
            amp = max(-.10, min(.10, .5 * (abs(ratio)-1.)))
    return start, stop, angle, amp, loss


def candidate(record, speeds, mode):
    runtime = {"standard": "off", "beta2": "adaptive", "h12": "adaptive_h2",
               "long": "long", "combined": "long_h2", "h2": "h2"}
    if mode in runtime:
        return clipped(record, speeds, runtime[mode])
    if mode not in MODES:
        raise ValueError(mode)
    tabs = clipped(record, speeds)
    top = round(speeds[-1], 2)
    rows = [r for r in record["rows"] if r["speed"] in speeds]
    tails = {}
    for d, direction in tabs.items():
        for h, pts in direction.items():
            if pts and pts[-1][0] == top and pts[-1][1]:
                rule = tail(mode, h, d, speeds, rows, record["period"])
                if rule:
                    tails[d, h] = rule
    if not tails:
        return tabs
    for d, direction in tabs.items():
        for h, pts in direction.items():
            if (d, h) not in tails:
                direction[h] = ex._taper(pts, top, ex.STANDARD, "ordinary")
                continue
            start, stop, angle, amp, loss = tails[d, h]
            _, mag, phase = pts[-1]
            for i in range(11):
                u = i/10.
                r = start + (stop-start)*u
                w = min(1., (r-1.)/.4)
                gain = (1-u*u*(3-2*u)) * (1+amp*w) * (1-loss*w)
                pts.append((top*r, mag*gain, phase+angle*w))
            direction[h] = profiles.validate_points(pts, "experimental")
    profiles.check_limits(tabs, record["hs"])
    return tabs


def predict(tabs, rows, period, sensitivity=False):
    top = max(p[-1][0] for direction in tabs.values()
              for p in direction.values() if p)
    error = baseline = 0.
    for r in rows:
        v, h = r["speed"], r["h"]
        u = max(0., min(1., (v/top - 1.05)/.2))
        c = models.lookup(tabs[int(r["dir"] > 0)][h], v) * (1-u*u*(3-2*u))
        g, a = complex(*r["G"]), complex(*r["d"])
        if sensitivity and r["ok"] and abs(complex(*r["c"])) > 1e-8:
            g = (complex(*r["resid"]) - a) / complex(*r["c"])
        scale = (1000/(2*math.pi*h*v/period)**2)**2
        error += abs(a + g*c)**2 * scale
        baseline += abs(a)**2 * scale
    if not baseline:
        raise ValueError("zero baseline")
    return math.sqrt(error/baseline)


def replay(record, extended=False):
    modes = MODES + ("combined", "h2") if extended else MODES
    for cap in CAPS:
        plan = [v for v in record["plan"] if v <= cap]
        test = [r for r in record["rows"] if cap < r["speed"] <= 280
                and r.get("G") and abs(complex(*r["G"]))]
        if len(plan) < 3 or not test:
            continue
        try:
            variants = {m: candidate(record, plan, m) for m in modes}
        except profiles.ProfileError as err:
            yield dict(skip=str(err), cap=cap)
            continue
        for alt in (False, True):
            scores = {m: predict(t, test, record["period"], alt)
                      for m, t in variants.items()}
            yield dict(cap=cap, sensitivity=alt, endpoint=plan[-1],
                       points=len(test), values=scores)


def select(record, plan, count, mode):
    """Select adaptively from available speeds. Only query chosen rows."""
    if count >= len(plan):
        return list(plan)
    if mode == "fixed":
        return [plan[round(i*(len(plan)-1)/(count-1))] for i in range(count)]
    chosen = {plan[0], plan[-1]}
    while len(chosen) < count:
        measured = {(r["speed"], r["h"], r["dir"]): complex(*r["c"])
                    for r in record["rows"] if r["speed"] in chosen and r["ok"]}
        best = []
        ordered = sorted(chosen)
        for a, b in zip(ordered, ordered[1:]):
            options = [v for v in plan if a < v < b]
            if not options:
                continue
            mid = min(options, key=lambda v: abs(math.log(v/math.sqrt(a*b))))
            uncertainty = 0.
            if mode == "adaptive" and len(chosen) >= 6:
                for h in record["hs"]:
                    for d in (-1, 1):
                        x, y = measured.get((a, h, d)), measured.get((b, h, d))
                        if x is None or y is None:
                            risk = .45 if x != y else 0.
                        else:
                            risk = min(1., abs(x-y)/max(.002, abs(x), abs(y)))
                        uncertainty = max(uncertainty, risk / math.sqrt(h))
            best.append((math.log(b/a)*(1+2*uncertainty), mid))
        chosen.add(max(best)[1])
    return sorted(chosen)


def grids(record):
    plan = record["plan"]
    if len(plan) < 10:
        return
    usable = [r for r in record["rows"] if r.get("G") and abs(complex(*r["G"]))]
    for budget in (60, 70, 80, 90):
        for blind in (False, True):
            sums = collections.defaultdict(float)
            weight = 0.
            count = round(len(plan)*budget/100)
            picks = {}
            try:
                for v in (plan[1:-1] if blind else [None]):
                    available = [s for s in plan if s != v]
                    test = [r for r in usable if v is None or r["speed"] == v]
                    if not test:
                        continue
                    w = sum(abs(complex(*r["d"]))**2/(r["speed"]*r["h"])**4
                            for r in test)
                    if not w:
                        continue
                    for mode in ("full", "fixed", "log", "adaptive"):
                        use = available if mode == "full" else select(
                            record, available, count, mode)
                        t = clipped(record, use)
                        sums[mode] += predict(t, test, record["period"])**2*w
                        if not blind:
                            picks[mode] = use
                    weight += w
            except profiles.ProfileError as err:
                yield dict(skip=str(err), cap=budget)
                continue
            if weight:
                yield dict(cap=budget, sensitivity=blind, original=len(plan),
                           chosen=count, plans=picks,
                           values={k: math.sqrt(v/weight) for k,v in sums.items()})


def process(args):
    filename, task, extended = args
    data = json.loads(Path(filename).read_text())
    def run(record):
        return replay(record, extended) if task == "tails" else grids(record)

    return [dict(row, group=data["group"], session=data["session"], motor=i)
            for i, record in enumerate(data["records"]) for row in run(record)]


def grouped(rows, key):
    groups = collections.defaultdict(list)
    for r in rows:
        groups[r[key]].append(r)
    return groups


def aggregate(rows, reference):
    def average(items):
        return {k: statistics.mean(item[k] for item in items)
                for k in items[0]}
    scores = []
    for group in grouped(rows, "group").values():
        sessions = [average([r["values"] for r in session])
                    for session in grouped(group, "session").values()]
        scores.extend(sessions if not group[0]["group"] else [average(sessions)])
    result = {}
    for mode in scores[0]:
        gains = [100*(1-s[mode]/s[reference]) for s in scores if s[reference]]
        result[mode] = dict(median=statistics.median(gains), worst=min(gains),
                            improved=sum(x > .01 for x in gains),
                            worse=sum(x < -.01 for x in gains),
                            mean=statistics.mean(gains),
                            residual=statistics.median(x[mode] for x in scores))
    return dict(groups=len(scores), sessions=len(grouped(rows, "session")),
                motors=len(rows), metrics=result)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task", choices=["tails", "grids"])
    parser.add_argument("corpus", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--source", choices=["public", "panel", "machine"], required=True)
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--extended", action="store_true",
                        help="include the beta.3 combined and H2-only arms")
    args = parser.parse_args()
    if args.extended and args.task != "tails":
        parser.error("--extended requires tails")
    files = []
    for file in sorted(args.corpus.glob("*.json")):
        group = json.loads(file.read_text())["group"]
        source = "machine" if group == 0 else "panel" if group > 1000 else "public"
        if source == args.source:
            files.append((file, args.task, args.extended))
    if not files:
        raise SystemExit("Empty corpus")
    with concurrent.futures.ProcessPoolExecutor(args.jobs) as pool:
        results = [r for batch in pool.map(process, files) for r in batch]
    good = [r for r in results if "skip" not in r]
    if not good:
        raise SystemExit("No usable measurements")
    summaries = {}
    for alt in (False, True):
        for cap, rows in sorted(grouped([r for r in good if r["sensitivity"] == alt], "cap").items()):
            ref = "standard" if args.task == "tails" else "full"
            record = aggregate(rows, ref)
            if args.task == "tails":
                record["vs_beta2"] = aggregate(rows, "beta2")["metrics"]
            summaries[str(cap) + ("_alt" if alt else "")] = record
            if not alt:
                print(cap, record["groups"], record["motors"], " ".join(
                    "%s=%.2f" % (m, s["median"]) for m, s in record["metrics"].items()))
    print("Skipped fits", len(results)-len(good))
    args.out.write_text(json.dumps(dict(summary=summaries, rows=results),
                                   sort_keys=True, allow_nan=False, indent=1))


if __name__ == "__main__":
    main()
