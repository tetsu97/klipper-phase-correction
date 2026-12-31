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


# Distances as fractions from each endpoint towards the proposed knot.
# Only the H2 insertion experiment changes. Existing knot checks stay fixed.
CHECKS = {
    "original": ((.5,), "total"),
    "outer": ((.2,), "total"),
    "third": ((.3,), "total"),
    "joint": ((.2,), "joint"),
    "bounded": ((.2,), "bounded"),
    "adaptive": ((.2,), "bounded"),
    "fixed5": ((.2,), "bounded"),
    "five": ((.2,), "joint"),
    "margin": ((.2,), "margin"),
    "double": ((.5, .2), "joint"),
}


def flank_ok(pair, h, rule):
    base, trial = pair["base"], pair["candidate"]
    x, y = base["disp_harm"], trial["disp_harm"]
    if not (0 <= x < math.inf and 0 <= y < math.inf):
        return False
    if rule == "bounded":
        floors = [(row.get("noise_h") or {}) for row in (base, trial)]
        if not floors[0] or floors[0].keys() != floors[1].keys() or h not in floors[0]:
            return False
        noise = [n for floor in floors for n in floor.values()]
        if not all(0 <= n < math.inf for n in noise):
            return False
        # The flank has only one pair. Limit noise allowance to 5% of
        # the initial total and still require a strict target decrease.
        return (y <= x + min(.05*x, math.sqrt(sum(n*n for n in noise)))
                and 0 <= trial["disp_h"][h] < base["disp_h"][h] < math.inf)
    if y > x:
        return False
    if rule == "total":
        return True
    if not 0 <= trial["disp_h"][h] <= base["disp_h"][h] < math.inf:
        return False
    drop = base["disp_h"][h] - trial["disp_h"][h]
    if rule == "joint":
        return True
    if rule == "margin":
        noise = [r["noise_h"][h] for r in (base, trial)]
        return all(x >= 0 for x in noise) and drop >= math.hypot(*noise)
    raise ValueError("unknown flank rule")


def centre_pairs(check):
    return 5 if check in ("five", "fixed5") else 3


def promising(ev, target):
    """Allow one extra look only after two consistent three-pair signals."""
    groups = [ev.get(k) for k in ("total", "h%d" % target)]
    if not all(g and len(g) == 1 for g in groups):
        return False
    return all(r["status"] in ("improved", "inconclusive")
               and r["pairs"] == 3 and r.get("change", 0) < -.10
               and r["lower_raw"] >= 2 and r["higher"] == 0
               for (r,) in groups)


def validate(cal, m, hs, before, trial, sign, h, a, v, b, rng, check="original",
             allow_extra=False):
    """Independent centre pairs, then one pair per flank location."""
    fractions, rule = CHECKS[check]
    speeds = [v] + [edge + f*(v-edge) for f in fractions for edge in (a, b)]
    visible = [i for i in hs if all(m.measurable(i, t) for t in speeds)]
    if h not in visible:
        return False
    for speed in speeds:
        cells = []
        n = centre_pairs(check) if speed == v else 1
        extend = speed == v and check == "adaptive" and allow_extra
        for rep in range(5 if extend else n):
            arms = [("base", before), ("candidate", trial)]
            rng.shuffle(arms)
            for label, tabs in arms:
                sample, _ = validation.sample(cal, m, speed, sign, 1., tabs,
                                               visible, label, rep, h)
                cells.append(sample)
            if speed != v:
                if not flank_ok({r["arm"]: r for r in cells}, h, rule):
                    return False
            elif rep + 1 == n:
                ev = validation.evidence(cells, m.name, [v], sign, visible, h, n)
                if all(group[0]["status"] == "improved" for group in ev.values()):
                    break
                if not extend or n == 5 or not promising(ev, h):
                    return False
                n = 5
    return True


def evaluate(cal, m, plant, tabs, rows, fraction, check="original"):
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
        mode = check if h == 2 and estimate is None else "original"
        # Reserve both arms at every location and at most eight probe strokes.
        required = 2*centre_pairs(mode) + 4*len(CHECKS[mode][0])
        if estimate is None:
            required += 8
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
        # Probing is complete. Reserve both flanks even if the centre
        # consumes all five pairs. Never borrow time from the next run.
        extra = (mode == "adaptive"
                 and plant.cost + (10 + 4*len(CHECKS[mode][0]))*2.1 <= limit)
        if validate(cal, m, hs, tabs, trial, sign, h, a, v, b, rng, mode,
                    allow_extra=extra):
            tabs.update(trial)
            used.append((sign, a, b))
            accepted += 1
    if plant.cost > limit+1.e-7:
        raise ValueError("budget exceeded")
    return attempted, accepted
