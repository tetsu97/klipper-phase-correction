"""Offline-only multi-point rechecks. Nothing is written to the printer."""
import cmath
import math
import random

from _pc import load
from plant_policies import risk

models, candidates, validation, profiles = load(
    "models", "robust_candidates", "robust_validation", "profiles")


def priority(rows):
    """Rank by response-weighted displacement, discount low SNR."""
    items = []
    for sign in (-1, 1):
        for h in (1, 2):
            track = sorted([r for r in rows if r["dir"] == sign and r["h"] == h],
                           key=lambda r: r["speed"])
            for left, right in zip(track, track[1:]):
                a, b = left["speed"], right["speed"]
                if h != 2 or not (64 <= a < b <= 120):
                    continue
                rank = risk(left, right)
                gain = min(abs(complex(*r["d"])) for r in (left, right))
                v = (a+b)/2
                if rank > .12:
                    items.append((rank*gain*1000/(math.tau*h*v/.8)**2,
                                  sign, h, a, v, b, None))
            for l, row, r in zip(track, track[1:], track[2:]):
                if not all(x["ok"] for x in (l, row, r)):
                    continue
                a, v, b = (x["speed"] for x in (l, row, r))
                x, c, y = (complex(*z["c"]) for z in (l, row, r))
                if not x or not y or abs(x-y) > .20*max(abs(x), abs(y)):
                    continue
                u = (v-a)/(b-a)
                mid = cmath.rect(abs(x)*(1-u)+abs(y)*u,
                                 cmath.phase(x)+u*cmath.phase(y/x))
                delta = abs(mid-c)
                if delta <= max(.001, .20*abs(mid)):
                    continue
                response = delta*abs(complex(*row["G"]))
                confidence = min(1., response/max(8*row["noise"], 1.e-9))
                items.append((confidence*response*1000/(math.tau*h*v/.8)**2,
                              sign, h, a, v, b, mid))
    return sorted(items, key=lambda x: -x[0])


def validate(cal, m, hs, before, trial, sign, h, a, v, b, rng):
    """Three independent centre pairs, then two held-out flank vetoes."""
    speeds = (v, (a+v)/2, (v+b)/2)
    visible = [i for i in hs if all(m.measurable(i, t) for t in speeds)]
    if h not in visible:
        return False
    for speed in speeds:
        cells = []
        for rep in range(3 if speed == v else 1):
            arms = [("base", before), ("candidate", trial)]
            rng.shuffle(arms)
            for label, tabs in arms:
                sample, _ = validation.sample(cal, m, speed, sign, 1., tabs,
                                               visible, label, rep, h)
                cells.append(sample)
        if speed == v:
            ev = validation.evidence(cells, m.name, [v], sign, visible, h, 3)
            if any(group[0]["status"] != "improved" for group in ev.values()):
                return False
        else:
            pair = {r["arm"]: r for r in cells}
            if pair["candidate"]["disp_harm"] > pair["base"]["disp_harm"]:
                return False
    return True


def evaluate(cal, m, plant, tabs, rows, fraction):
    """Run on a copy. Charge actual synthetic time and reserve worst case."""
    limit = plant.cost*(1.+fraction)
    hs = cal.hs_of(m)
    rng = random.Random(plant.seed)
    accepted = attempted = 0
    used = []
    for score, sign, h, a, v, b, estimate in priority(rows):
        if score < .02 or attempted >= 4:
            break
        if any(s == sign and a < right and left < b for s, left, right in used):
            continue
        required = 10 + (8 if estimate is None else 0)
        if plant.cost + required*2.1 > limit:
            continue
        attempted += 1
        key = h, int(sign > 0)
        if estimate is None:
            base = {i: models.lookup(tabs.get((i, key[1])), v) for i in hs if i != h}
            gen = cal.point_steps(m, v, sign, 1., base=base, targets=[h])
            result = cal.drive(m, v, 1., {sign: gen})[sign][h]
            if not result["ok"]:
                continue
            estimate = result["c"]
        if not 0 < abs(estimate) <= models.cap(h):
            continue
        trial = dict(tabs)
        pts = [p for p in tabs[key] if p[0] != v]
        pts.append((v, round(abs(estimate), 5), round(cmath.phase(estimate), 4)))
        try:
            trial[key] = profiles.validate_points(sorted(pts))
            candidates.limits(trial, hs)
        except profiles.ProfileError:
            continue
        if validate(cal, m, hs, tabs, trial, sign, h, a, v, b, rng):
            tabs.update(trial)
            used.append((sign, a, b))
            accepted += 1
    if plant.cost > limit+1.e-7:
        raise ValueError("budget exceeded")
    return attempted, accepted
