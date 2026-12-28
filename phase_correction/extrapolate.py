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
         "long_h2": {1: LONG, 2: H2}, "high_speed": {}}


def stability(rows, speeds, direction, harmonic=1):
    """Complex scatter of the last three planned measurements."""
    return _stability(rows, speeds, direction, harmonic)[0]


def _stability(rows, speeds, direction, harmonic):
    """Return scatter or a concise diagnostic for a missing final triplet."""
    if len(speeds) < 3:
        return None, "only %d planned speeds" % len(speeds)
    samples, problems = [], []
    for speed in speeds[-3:]:
        found = [r for r in rows if r["speed"] == speed and r["h"] == harmonic
                 and r["dir"] == (1 if direction else -1)]
        if len(found) != 1:
            why = "duplicate" if found else "missing"
        elif not found[0].get("ok"):
            # Only known categories should appear in user-facing messages.
            reasons = ("weak probe response", "below noise", "no improvement",
                       "inconsistent probes", "correction too large",
                       "model does not fit", "little improvement")
            why = next((w for w in reasons
                        if str(found[0].get("why")).startswith(w)), "rejected")
        else:
            samples.append(complex(*found[0]["c"]))
            continue
        problems.append("%g mm/s %s" % (speed, why))
    if problems:
        return None, ", ".join(problems)
    last = samples[-1]
    if not all(math.isfinite(abs(c)) for c in samples):
        return None, "non-finite sample"
    if not abs(last):
        return None, "zero last coefficient"
    return max(abs(c - last) for c in samples) / abs(last), None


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


def _envelopes(mode, bounds, top, motor):
    """Convert explicit motor speeds to the same units as the presets."""
    if mode != "high_speed":
        if bounds:
            raise ProfileError("H1_HOLD/H1_END and H2_HOLD/H2_END require "
                               "EXTRAPOLATION=high_speed")
        return MODES[mode]
    if not bounds or not set(bounds) <= set(LIMIT):
        raise ProfileError("high_speed needs H1_HOLD and H1_END, "
                           "H2_HOLD and H2_END, or both pairs")
    out = {}
    for h, (hold, end) in bounds.items():
        if (hold is None or end is None or not math.isfinite(hold)
                or not math.isfinite(end) or not top > 0
                or hold < STANDARD[0]*top or end <= max(hold, STANDARD[1]*top)
                or not math.isfinite(end*STANDARD[1])):
            raise ProfileError(
                "%s: H%d_HOLD must be at least %g motor mm/s and H%d_END "
                "must exceed both HOLD and %g motor mm/s" % (
                    motor, h, top*STANDARD[0], h, top*STANDARD[1]))
        out[h] = (hold/top, end/top)
    return out


def refit(store, report, names, cutoff, mode, bounds=None):
    """Create independent table profiles. No live tables or input mutated."""
    if mode not in MODES:
        raise ProfileError("unknown extrapolation mode")
    if cutoff is not None and (not math.isfinite(cutoff) or cutoff <= 0):
        raise ProfileError("MAX_MOTOR_SPEED must be finite and positive")
    if not isinstance(report, dict) or report.get("type") != "calibration":
        raise ProfileError("expected a calibration report")
    try:
        return _refit(store, report, names, cutoff, mode, bounds)
    except (KeyError, TypeError, ValueError, AttributeError, OverflowError) as e:
        raise ProfileError("invalid experiment input (%s)" % e)


def _refit(store, report, names, cutoff, mode, bounds):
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
    extended = set()
    for n, (tabs, _) in result.items():
        plan = selected[n]["speeds"]
        top = round(plan[-1], 2)
        requested = _envelopes(mode, bounds, top, n)
        eligible = {}
        for d in tables.DIRS:
            for h in LIMIT:
                pts = tabs[d].get(h)
                if not pts and h not in requested:
                    continue
                score, why = _stability(selected[n]["report"], plan, d, h)
                if (h in requested and score is not None
                        and score <= LIMIT[h] and pts
                        and pts[-1][0] == top and pts[-1][1]):
                    eligible[d, h] = requested[h]
                    extended.add(h)
                if not pts:
                    msg = "no table"
                elif (d, h) in eligible and mode == "high_speed":
                    msg = "hold through %g, zero at %g motor mm/s" % tuple(bounds[h])
                elif (d, h) in eligible:
                    msg = "stable extension to %g mm/s" % (
                        top * eligible[d, h][1])
                else:
                    msg = "standard fade"
                detail = ("insufficient data" if score is None else
                          "scatter %.1f%%" % (100 * score))
                if mode == "high_speed" and h in requested:
                    if why:
                        detail = why
                    elif score > LIMIT[h]:
                        detail += " exceeds %.0f%% limit" % (100 * LIMIT[h])
                    elif pts and (d, h) not in eligible:
                        detail += ", no nonzero endpoint at cutoff"
                notes[n][h, d] = "%g mm/s, %s, %s" % (top, detail, msg)
        if eligible:
            for d in tables.DIRS:
                for h, pts in tabs[d].items():
                    envelope = eligible.get((d, h), STANDARD)
                    tabs[d][h] = _taper(pts, top, envelope, "%s H%d" % (n, h))
            profiles.check_limits(tabs, store.own(n), n)
    if mode == "high_speed":
        missing = sorted(set(bounds) - extended)
        if missing:
            details = ["%s H%d%s: %s" % (name, h, "+" if d else "-", text)
                       for name, info in notes.items()
                       for (h, d), text in sorted(info.items()) if h in missing]
            raise ProfileError(
                "no eligible direction for %s: need three accepted, stable "
                "final points and a nonzero endpoint. No file written. %s" %
                (", ".join("H%d" % h for h in missing), " / ".join(details)))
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
