# Optional upper-speed experiment for REFIT OUT= profiles.
# This file may be distributed under the terms of the GNU GPLv3 license.
import math

from . import profiles, tables
from .profiles import ProfileError


STANDARD = (1.05, 1.25)
H1 = (1.25, 1.65)
LONG = (1.5, 2.)
H2 = (1.12, 1.45)
LIMIT = {1: .35, 2: .25}
MODES = {"off": {}, "adaptive": {1: H1}, "long": {1: LONG},
         "h2": {2: H2}, "adaptive_h2": {1: H1, 2: H2},
         "long_h2": {1: LONG, 2: H2}}


def stability(rows, speeds, direction, harmonic=1):
    """Complex scatter of the last three planned measurements."""
    if len(speeds) < 3:
        return None
    samples = []
    for speed in speeds[-3:]:
        found = [r for r in rows if r["speed"] == speed and r["h"] == harmonic
                 and r["dir"] == (1 if direction else -1)]
        if len(found) != 1 or not found[0].get("ok"):
            return None
        samples.append(complex(*found[0]["c"]))
    last = samples[-1]
    if not abs(last) or not all(math.isfinite(abs(c)) for c in samples):
        return None
    return max(abs(c - last) for c in samples) / abs(last)


def _taper(points, top, envelope, where):
    # The C helper fades the motor at 1.05..1.25 of its highest knot.
    # Moving that knot affects every harmonic. Encode each nonzero tail
    # explicitly, so the shared fade starts only after all reach zero.
    if not points or not points[-1][1]:
        return points
    start, end = envelope
    _, mag, phase = points[-1]
    out = list(points)
    for i in range(11):
        t = i / 10.
        v = top * (start + (end - start) * t)
        out.append((v, mag * (1. - t*t*(3. - 2.*t)), phase))
    return profiles.validate_points(out, where)


def refit(store, report, names, cutoff, mode):
    """Create independent table profiles. No live tables or input mutated."""
    if mode not in MODES:
        raise ProfileError("unknown extrapolation mode")
    if cutoff is not None and (not math.isfinite(cutoff) or cutoff <= 0):
        raise ProfileError("MAX_MOTOR_SPEED must be finite and positive")
    if not isinstance(report, dict) or report.get("type") != "calibration":
        raise ProfileError("expected a calibration report")
    try:
        return _refit(store, report, names, cutoff, mode)
    except (KeyError, TypeError, ValueError, AttributeError, OverflowError) as e:
        raise ProfileError("invalid experiment input (%s)" % e)


def _refit(store, report, names, cutoff, mode):
    if (report.get("warm") or report.get("joint")
            or report.get("axes") != "along"):
        raise ProfileError("use a fresh single-motor ALONG calibration")
    selected = {}
    for n, st in report["steppers"].items():
        members = st.get("members") or [n]
        if not set(names).intersection(members):
            continue
        if (st.get("members") != [n] or not st.get("fingerprint")
                or st.get("split") or st.get("merged")
                or st.get("joint") or st.get("kept")
                or any(r.get("carried") or r.get("warm") or r.get("split")
                       for r in st["report"])):
            raise ProfileError("%s: need a fresh single-motor report" % n)
        if set(store.own(n)) - set(tables.report_harmonics(report, st)):
            raise ProfileError("%s: need all configured harmonics" % n)
        # Exclude gap probes chosen using information above the cutoff.
        gaps = set(st.get("gap_points") or [])
        plan = sorted(v for v in st["speeds"] if v not in gaps
                      and (cutoff is None or v <= cutoff))
        if not plan or any(not math.isfinite(v) or v <= 0 for v in plan) \
                or len(set(plan)) != len(plan):
            raise ProfileError("%s: no valid speed plan" % n)
        rows = [r for r in st["report"] if r["speed"] in plan
                and not r.get("gap")]
        selected[n] = dict(st, speeds=plan, report=rows)
    clipped = dict(report, steppers=selected, session=None)
    result, notes = tables.refit(store, clipped, "table", names)
    for n, (tabs, _) in result.items():
        plan = selected[n]["speeds"]
        top = round(plan[-1], 2)
        eligible = {}
        for d in tables.DIRS:
            for h in LIMIT:
                pts = tabs[d].get(h)
                if not pts and h not in MODES[mode]:
                    continue
                score = stability(selected[n]["report"], plan, d, h)
                if (h in MODES[mode] and score is not None
                        and score <= LIMIT[h] and pts
                        and pts[-1][0] == top and pts[-1][1]):
                    eligible[d, h] = MODES[mode][h]
                if not pts:
                    msg = "no table"
                elif (d, h) in eligible:
                    msg = "stable extension to %g mm/s" % (
                        top * eligible[d, h][1])
                else:
                    msg = "standard fade"
                notes[n][h, d] = "%g mm/s, %s, %s" % (
                    top, "insufficient data" if score is None else
                    "scatter %.1f%%" % (100 * score), msg)
        if eligible:
            for d in tables.DIRS:
                for h, pts in tabs[d].items():
                    envelope = eligible.get((d, h), STANDARD)
                    tabs[d][h] = _taper(pts, top, envelope, "%s H%d" % (n, h))
            profiles.check_limits(tabs, store.own(n), n)
    return result, notes


def protected_speeds(rows, plan, harmonics):
    """Boundaries of accepted ranges in a completed calibration.

    Retain the first and last accepted speed in each continuous run,
    including an isolated success. Keep the adjacent rejected speeds
    because they constrain ramps and show where a measurement failed.
    Never use a hidden validation speed to select training points.
    """
    protected = set(plan[:1] + plan[-1:])
    for d in (-1, 1):
        for h in harmonics:
            ok = {r["speed"] for r in rows if r["dir"] == d and r["h"] == h
                  and r.get("ok")}
            for a, b in zip(plan, plan[1:]):
                if (a in ok) != (b in ok):
                    protected.update((a, b))
    return sorted(protected)
