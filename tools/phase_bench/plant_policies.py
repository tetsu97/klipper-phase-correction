"""Experimental policies for the synthetic motor only."""
import cmath
import math
import statistics


def configure(cal, m, plan, policy, plant):
    if policy == "predict_h2":
        from knot_check import next_knot

        def by_error(m, plan, rows):
            v = next_knot(rows, m.period)
            return [(v, 1.)] if v else []

        cal.gap_plan = by_error
        return plan
    if policy == "probe_snr":
        # Use the most recent response in this direction. Retain the
        # calibrator's explicit overrides for retries and weak harmonics.
        original = cal.point_steps
        last = {}

        def point(m, v, sign, *args, **kwargs):
            if not kwargs and sign in last:
                kwargs["probe"] = last[sign]
            result = yield from original(m, v, sign, *args, **kwargs)
            required = [8*r["noise"]/abs(r["G"]) for h, r in result.items()
                        if h <= 2 and r["G"] and r["noise"] > 0]
            last[sign] = min(.018, max(.006, max(required, default=.010)))
            return result

        cal.point_steps = point
        return plan
    if policy == "dense":
        return sorted(plan+[(90., 1.), (110., 1.)])
    if policy in ("risk", "risk_h2", "both_h2", "first_h2", "last_h2"):
        def gap(m, plan, rows):
            if policy == "both_h2":
                return [(90., 1.), (110., 1.)]
            if policy == "first_h2":
                return [(90., 1.)]
            if policy == "last_h2":
                return [(110., 1.)]
            v = h2_midpoint(rows)
            return [(v, 1.)] if v else []
        cal.gap_plan = gap
        return plan
    if policy == "blend":
        return plan
    if policy == "long":
        return [(v, 2. if v <= 20 else length) for v, length in plan]
    if policy == "adaptive":
        original = cal.point_retry

        def retry(m, v, s, length):
            result = yield from original(m, v, s, length)
            row = result[1]
            if v <= 20 and not row["ok"] and abs(row["d"]) >= 1.5*row["noise"]:
                fresh = yield from cal.point_steps(
                    m, v, s, length, targets=[1], probe=.02, length=2.,
                    base={h: r["c"] for h, r in result.items() if r["ok"]})
                if fresh[1]["ok"]:
                    result[1] = fresh[1]
            return result
        cal.point_retry = retry
    elif policy not in ("predict", "fade"):
        raise ValueError("unknown policy")
    return plan


def low_knot(points, mode):
    """Test a low-speed hold only where no lower knot is present."""
    if len(points) < 3 or not 14.5 < points[0][0] <= 30 or not points[0][1]:
        return points
    v, mag, phase = points[0]
    if mode == "fade":
        return [(10., mag*.75, phase)] + list(points)
    values = [cmath.rect(a, p) for x, a, p in points if x <= 40 and a]
    if len(values) < 3:
        return points
    centre = complex(statistics.median(z.real for z in values),
                     statistics.median(z.imag for z in values))
    if not centre or max(abs(c-centre) for c in values) > .35 * abs(centre):
        return points
    angle = phase+math.remainder(cmath.phase(centre)-phase, 2*math.pi)
    return [(v, round(abs(centre), 5), round(angle, 4))] + list(points[1:])


def postprocess(tabs, policy, rows):
    if policy == "blend":
        h2_blend(tabs, rows)
    if policy in ("predict", "fade"):
        for direction in (0, 1):
            key = 1, direction
            tabs[key] = low_knot(tabs.get(key, []), policy)


def risk(left, right):
    """Dimensionless H2 change between two accepted endpoints."""
    if not left.get("ok") or not right.get("ok"):
        return 0.
    a, b = [complex(*r["c"]) for r in (left, right)]
    g, j = [complex(*r["G"]) for r in (left, right)]
    if not min(abs(a), abs(b), abs(g), abs(j)):
        return 0.
    snr = min(abs(complex(*r["d"]))/max(r["noise"], 1.e-9) for r in (left, right))
    return min(1., snr/8.) * (abs(a-b)/max(abs(a), abs(b))
                              + .3*abs(g-j)/max(abs(g), abs(j)))


def h2_midpoint(rows):
    by_dir = {(r["dir"], r["speed"]): r for r in rows if r["h"] == 2}
    scores = []
    for left, right in ((80., 100.), (100., 120.)):
        score = max(risk(by_dir.get((s, left), {}), by_dir.get((s, right), {}))
                    for s in (-1, 1))
        scores.append((score, (left+right)/2))
    value, speed = max(scores)
    return speed if value > .12 else None


def h2_blend(tabs, rows):
    """Blend each interior H2 knot by up to 25% toward its neighbours."""
    for direction in (0, 1):
        key = 2, direction
        pts = tabs.get(key, [])
        index = {r["speed"]: r for r in rows if r["h"] == 2
                 and int(r["dir"] > 0) == direction and r["ok"]}
        result = list(pts)
        for i in range(1, len(pts)-1):
            a, v, b = [p[0] for p in pts[i-1:i+2]]
            if not (80 <= v <= 120 and all(x in index for x in (a, v, b))):
                continue
            left, current, right = [index[x] for x in (a, v, b)]
            old = complex(*current["c"])
            if not old:
                continue
            bridge = ((b-v)*complex(*left["c"])+(v-a)*complex(*right["c"]))/(b-a)
            spread = max(abs(complex(*current["G"])), 1.e-9)
            uncertainty = max(current["noise"], current["fit_rms"])/spread
            alpha = .25 * min(1., uncertainty/max(abs(old-bridge), 1.e-9))
            z = old + alpha*(bridge-old)
            phase = pts[i][2]+cmath.phase(z/old)
            result[i] = v, round(abs(z), 5), round(phase, 4)
        tabs[key] = result
