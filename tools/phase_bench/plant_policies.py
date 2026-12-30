"""Experimental policies for the synthetic motor only."""
import cmath
import math
import statistics


def configure(cal, m, plan, policy, plant):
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


def postprocess(tabs, policy):
    if policy in ("predict", "fade"):
        for direction in (0, 1):
            key = 1, direction
            tabs[key] = low_knot(tabs.get(key, []), policy)
