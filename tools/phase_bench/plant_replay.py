"""Offline-only synthetic motor through Calibration.measure_motors and REFIT.

Noise and response magnitudes are approximate medians from one CoreXY
machine. The complex optimum and disturbances are synthetic. No hardware
or G-code is used. See README for the limits of this experiment.
"""
import argparse
import cmath
import csv
import math
import multiprocessing
from pathlib import Path
import random
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tests"))
import test_merge_run as harness

GRID = (10., 14.5, 20., 30., 40., 52., 64., 80., 100., 120., 150.)
NOISE = (9.6, 11.9, 6.8, 15., 26., 26., 21., 29., 30., 21., 17.)
GAIN = {1: (768, 1405, 2469, 10088, 58087, 24561, 45653, 34356, 19802, 52654, 121277),
        2: (2995, 8754, 57199, 51025, 37338, 26051, 69474, 253738, 352837, 145467, 115470)}
TEST = (10., 12., 14.5, 17., 20., 25., 30., 35., 40., 46., 52., 58.,
        64., 72., 80., 85., 90., 95., 100., 110., 120., 135., 150.)
KINDS = ("quiet", "noise", "phase", "gain", "resonance", "drift", "loss", "outlier")


def interp(values, v):
    for i, right in enumerate(GRID[1:], 1):
        if v <= right:
            w = (v - GRID[i-1]) / (right - GRID[i-1])
            return values[i-1] * (1.-w) + values[i] * w
    raise ValueError("speed outside synthetic grid")


class Plant:
    def __init__(self, seed):
        self.seed = seed
        self.kind = KINDS[seed % len(KINDS)]
        rng = random.Random(seed)
        self.noise = rng.uniform(.65, 1.4) * (2 if self.kind == "noise" else 1)
        self.centre = rng.uniform(78, 115)
        self.width = rng.uniform(4, 19)
        self.peak = rng.uniform(.15, .95) if self.kind == "resonance" else .13
        self.drift = rng.uniform(-.35, .35) if self.kind == "drift" else 0
        self.angle = rng.uniform(-math.pi, math.pi)
        self.loss = rng.randrange(3, 91)
        self.turn = rng.uniform(-.65, .65) if self.kind == "phase" else .045
        self.scale = rng.uniform(.5, 1.8) if self.kind == "gain" else 1.
        self.count = 0
        self.cost = 0.
        self.streams = {}
        self.cache = {}

    def response(self, v, s, h):
        key = v, s, h
        if key not in self.cache:
            gain = interp(GAIN.get(h, GAIN[2]), v) * self.scale
            a = (v-self.centre)/self.width
            peak = self.peak / (1 + a*a) if h == 2 else 0.
            size = {1: .0108, 2: .016, 4: .006, 8: .002}[h]
            phase = self.angle + .15*s + h*.002*v + peak
            if h == 1:
                phase += self.turn * math.exp(-v/21.)
            if h > 2:
                phase += .016*v
            target = cmath.rect(size * (1.-.4*peak), phase)
            g = cmath.rect(gain * (1.+peak), .5*math.atan(a) + .1*s)
            self.cache[key] = target, g
        return self.cache[key]

    def stroke(self, m, v, s, length, cs, active, kind=None):
        self.count += 1
        self.cost += 1.1 + float(length)
        if self.kind == "loss" and self.count == self.loss:
            raise harness.Err("synthetic capture lost")
        # Independent streams keep measurements at other speeds matched
        # when a policy spends extra strokes on a retry.
        key = v, s, kind
        if key not in self.streams:
            self.streams[key] = random.Random("%d/%g/%d/%s" % (self.seed, v, s, kind))
        rng = self.streams[key]
        noise = self.noise * interp(NOISE, v)/math.sqrt(length)
        z = {}
        for h in active:
            c, g = self.response(v, s, h)
            c *= cmath.exp(1j*self.drift*min(1., self.count/150.))
            if self.kind == "outlier" and h in (1, 2) and v in (52., 100.) and kind == "probe":
                c *= cmath.exp(.36j)
            n = complex(rng.gauss(0, 1), rng.gauss(0, 1))*noise/math.sqrt(2.)
            z[h] = (cs.get(h, 0j)-c)*g + n
        return z, noise

    def residual(self, tabs, h, v, sign):
        c, g = self.response(v, sign, h)
        error = harness.models.lookup(tabs.get((h, int(sign > 0))), v)
        target = c * cmath.exp(1j*self.drift)
        return abs((error-target)*g) * 1000 / (math.tau*h*v/.8)**2


class AsymmetricPlant(Plant):
    """Stress transfer to shifted, sharper and direction-dependent H2 peaks."""
    def __init__(self, seed):
        super().__init__(seed)
        rng = random.Random("asymmetric/%d" % seed)
        self.params = {s: (rng.uniform(68, 128), rng.uniform(2, 14),
                           rng.uniform(.5, 1.6), rng.choice((-1, 1)))
                       for s in (-1, 1)}

    def response(self, v, s, h):
        if h != 2:
            return super().response(v, s, h)
        key = v, s, h
        if key not in self.cache:
            centre, width, gain, direction = self.params[s]
            a = (v-centre)/width
            peak = self.peak / (1 + a*a)
            phase = self.angle + .15*s + .004*v + direction*peak
            target = cmath.rect(.016 * (1.-.4*peak), phase)
            response = interp(GAIN[2], v) * self.scale * gain * (1.+peak)
            self.cache[key] = target, cmath.rect(response, .5*math.atan(a) + .1*s)
        return self.cache[key]


class CoupledPlant(AsymmetricPlant):
    """Stress test with complex cross terms, not a fit to a printer.

    Rows are observed orders. Columns are commanded corrections. Mix only
    the applied command, so the uncorrected response stays unchanged.
    Orders 3, 5 and 6 are passive observers, never calibration targets.
    """
    sources = {1: (2,), 2: (1, 4), 3: (1, 2), 4: (2,),
               5: (1, 4), 6: (2, 4), 8: (4,)}
    auxiliary = (3, 5, 6)

    def __init__(self, seed):
        super().__init__(seed)
        rng = random.Random("coupled/%d" % seed)
        self.mix = {}
        for sign in (-1, 1):
            for h, sources in self.sources.items():
                for j in sources:
                    self.mix[sign, h, j] = cmath.rect(
                        rng.uniform(.02, .12), rng.uniform(-math.pi, math.pi))

    def response(self, v, s, h):
        if h not in self.auxiliary:
            return super().response(v, s, h)
        # Passive tones have their own phase relative to the H2 resonance.
        c, gain = super().response(v, s, 2)
        return c * cmath.rect(.15, h*.7*s), gain

    def cross(self, cs, sign, h):
        return sum(self.mix[sign, h, j] * cs.get(j, 0j) for j in self.sources[h])

    def stroke(self, m, v, s, length, cs, active, kind=None):
        z, noise = super().stroke(m, v, s, length, cs, active, kind)
        for h in z:
            z[h] += self.response(v, s, h)[1] * self.cross(cs, s, h)
        return z, noise

    def residual(self, tabs, h, v, sign):
        cs = {j: harness.models.lookup(tabs.get((j, int(sign > 0))), v)
              for j in (h, *self.sources[h])}
        c, g = self.response(v, sign, h)
        target = c * cmath.exp(1j*self.drift)
        return abs((cs[h] + self.cross(cs, sign, h) - target)*g) * 1000 / (
            math.tau*h*v/.8)**2


PLANTS = {"standard": Plant, "asymmetric": AsymmetricPlant, "coupled": CoupledPlant}


def simulate(seed, policy="base", grid=None, plant_name="standard", subdivisions=1):
    """Optionally fill an independent evaluation grid after all decisions."""
    plant = PLANTS[plant_name](seed)
    with tempfile.TemporaryDirectory() as folder:
        name = harness.X
        pc = harness.Pc(folder, [name])
        cal = harness.make(folder, "synthetic", pc, (name,))
        cal.gaps = False
        cal.run_at = plant.stroke
        cal.plan = lambda m, v, cruise_s=None: (cruise_s or 1., None)
        m = cal.motors[name]
        m.measurable = lambda h, v: h*v/.8 <= 1152.
        plan = [(v, 1.) for v in GRID]
        guard = policy.startswith("guard_")
        budget = guard or policy in ("budget5", "budget10", "budget20")
        if policy == "beta6":
            cal.robust = cal.robust_h2 = cal.robust_adaptive = cal.robust_end = True
            cal.robust_results = {}
        elif policy != "base" and not budget:
            from plant_policies import configure
            plan = configure(cal, m, plan, policy, plant)
        before = harness.state(pc)
        try:
            results, kept = cal.measure_motors({name: plan})
        except harness.Err as exc:
            if "synthetic capture lost" not in str(exc) or before != harness.state(pc):
                raise
            return dict(seed=seed, kind=plant.kind, policy=policy, state="rollback",
                        strokes=plant.count, cost=plant.cost)
        if kept:
            return dict(seed=seed, kind=plant.kind, policy=policy, state="kept",
                        strokes=plant.count, cost=plant.cost)
        item = results[name]
        rows, tabs = item["report"], item["tables"]
        rebuilt, _ = harness.models.build_from_report(
            "table", rows, harness.HS, sorted({x["speed"] for x in rows}),
            pc.steppers[name].fingerprint(), m.period)
        if any(tabs.get(k, []) != rebuilt.get(k, []) for k in set(tabs) | set(rebuilt)):
            raise ValueError("REFIT mismatch")
        attempted = 0
        changes = sum(bool(r.get("robust")) for r in rows)
        if budget:
            from plant_budget import CHECKS, evaluate
            check = policy[6:] if guard else "original"
            if check not in CHECKS:
                raise ValueError("unknown flank check")
            tabs = dict(tabs)
            fraction = .20 if guard else int(policy[6:])/100
            attempted, changes = evaluate(cal, m, plant, tabs, rows, fraction, check)
        elif policy == "beta6":
            attempted = int("probe_mrad" in cal.robust_results[name])
        elif policy != "base":
            from plant_policies import postprocess
            from _pc import load
            if policy.endswith("_h2"):
                # Isolate application to H2. Acquisition still pays for each
                # full stroke, just as in an all-orders calibration.
                original, _ = harness.models.build_from_report(
                    "table", [r for r in rows if not r.get("gap")], harness.HS,
                    list(GRID), pc.steppers[name].fingerprint(), m.period)
                for key in set(tabs) | set(original):
                    if key[0] != 2:
                        tabs[key] = original.get(key, [])
            postprocess(tabs, policy, rows)
            load("robust_candidates").limits(tabs, harness.HS)
        scored = tuple(harness.HS) + getattr(plant, "auxiliary", ())

        def combined(v, s):
            return math.sqrt(sum(plant.residual(tabs, h, v, s)**2
                                 for h in scored if m.measurable(h, v)))

        if grid is not None:
            if subdivisions < 1:
                raise ValueError("invalid subdivisions")
            for tick in range(10*subdivisions, 150*subdivisions+1):
                v = tick/subdivisions
                for s in (-1, 1):
                    grid[v, s] = combined(v, s)
        scores = {}
        for key, h, speeds in (("low", 1, TEST[:5]), ("mid", 2, TEST[14:21])):
            errors = [plant.residual(tabs, h, v, s) for s in (-1, 1) for v in speeds]
            scores[key] = sum(errors)/len(errors)
            scores[key+"_peak"] = max(errors)
        aggregate = [combined(v, s) for s in (-1, 1) for v in TEST]
        return dict(seed=seed, kind=plant.kind, policy=policy, state="ok",
                    strokes=plant.count, cost=plant.cost, total=sum(aggregate)/len(aggregate),
                    changes=changes, attempted=attempted, **scores)


def block(task):
    start, stop, policies, plant_name = task
    return [simulate(i, p, plant_name=plant_name) for i in range(start, stop) for p in policies]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--count", type=int, default=128)
    parser.add_argument("--start", type=int, default=0)
    parser.add_argument("--jobs", type=int, default=1)
    parser.add_argument("--policies", default="base")
    parser.add_argument("--plant", choices=PLANTS, default="standard")
    args = parser.parse_args()
    if args.count < 1 or args.jobs < 1:
        parser.error("count and jobs must be positive")
    stop = args.start + args.count
    tasks = [(i, min(stop, i+16), args.policies.split(","), args.plant)
             for i in range(args.start, stop, 16)]
    fields = "seed kind policy state strokes cost total changes attempted low low_peak mid mid_peak"
    with args.output.open("x") as f, multiprocessing.Pool(args.jobs) as pool:
        out = csv.DictWriter(f, fields.split() + ["plant"])
        out.writeheader()
        for rows in pool.imap(block, tasks):
            out.writerows(dict(r, plant=args.plant) for r in rows)


if __name__ == "__main__":
    main()
