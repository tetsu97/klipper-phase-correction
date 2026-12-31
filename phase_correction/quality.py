# Review of local changes in measured complex coefficients.
# This file may be distributed under the terms of the GNU GPLv3 license.
import cmath
import math


def _vector(row, key):
    pair = row.get(key)
    if (isinstance(pair, (list, tuple)) and len(pair) == 2
            and all(isinstance(x, (int, float)) and math.isfinite(x)
                    for x in pair)):
        return complex(*pair)
    return None


def _point(row):
    if not row or not row.get("ok"):
        return None
    c = _vector(row, "c")
    return c if c and 1.e-12 < abs(c) <= 1 else None


def _ratio(value, scale):
    if scale and scale > 0 and math.isfinite(value / scale):
        return round(value / scale, 5)
    return None


def assess(rows, speeds, *, probe_h2=False):
    """Report one entry per measured order. Do not bridge a missing speed.

    The neighbour estimate follows the runtime's polar interpolation. Both
    neighbours must agree before the middle point can prompt a recheck.
    A local change can be real, so this is not a rejection test.
    """
    plan = sorted(set(speeds))
    neighbours = {v: (l, r) for l, v, r in zip(plan, plan[1:], plan[2:])}
    index = {}
    for row in rows:
        key = row["speed"], row["dir"], row["h"]
        index[key] = row if key not in index else None
    result = []
    for row in rows:
        v, sign, h = row["speed"], row["dir"], row["h"]
        c = _point(row)
        before = abs(_vector(row, "d") or 0.)
        item = dict(speed=v, dir=sign, h=h,
                    status="accepted" if row.get("ok") else "rejected",
                    signal_snr=_ratio(before, row.get("noise")),
                    fit_over_noise=None)
        if row.get("fit_rms") is not None:
            item["fit_over_noise"] = _ratio(row["fit_rms"], row.get("noise"))
        result.append(item)
        if _vector(row, "resid") is not None:
            item["residual_ratio"] = _ratio(abs(complex(*row["resid"])),
                                            before)
        if not c or v not in neighbours or index[v, sign, h] is None:
            continue
        lo, hi = neighbours[v]
        a = _point(index.get((lo, sign, h)))
        b = _point(index.get((hi, sign, h)))
        if not a or not b:
            continue
        u = (v - lo) / (hi - lo)
        pred = cmath.rect((1 - u) * abs(a) + u * abs(b),
                          cmath.phase(a) + u * cmath.phase(b / a))
        gap = abs(a - b) / max(abs(a), abs(b))
        delta = abs(c - pred)
        item.update(neighbours=[lo, hi], neighbour_gap=round(gap, 5),
                    phase_error_deg=round(math.degrees(
                        cmath.phase(c / pred)), 3),
                    amplitude_error_mrad=round(1000 * (abs(c) - abs(pred)), 4),
                    error_mrad=round(1000 * delta, 4))
        if delta > .20 * abs(pred) and delta >= .001:
            if gap <= .15:
                item["status"] = "recheck"
            elif (probe_h2 and h == 2 and gap <= .20
                  and (item.get("residual_ratio") or 0.) >= .20):
                # Experimental probe eligibility only. Do not relax CHECK
                # or the evidence needed to replace a measured point.
                item.update(status="recheck", trigger="h2_residual")
    return result


def notices(name, checks):
    return ["%s H%d%s at %g mm/s: recheck (phase %+.1f deg, "
            "amplitude %+.2f mrad vs neighbours)" % (
                name, q["h"], "+" if q["dir"] > 0 else "-", q["speed"],
                q["phase_error_deg"], q["amplitude_error_mrad"])
            for q in checks if q["status"] == "recheck"]


def cutoff_signal(row, previous, period):
    """Estimate the scale of a retry, never a guaranteed improvement."""
    c = _point(previous)
    d, gain = _vector(row, "d"), _vector(row, "G")
    noise = row.get("noise")
    if (not period or period <= 0 or not c or not d or not gain
            or not noise or noise <= 0 or not math.isfinite(noise)):
        return {}
    scale = 1000. / (2 * math.pi * (row["h"] * row["speed"] / period)) ** 2
    return dict(signal_snr=abs(d) / noise, before_um=abs(d) * scale,
                expected_um=abs(gain * c) * scale)


def coverage(rows, speeds=(), period=None, sample_rate=None, chip_name=None):
    """Accepted range and measured failures beyond it, by order and direction."""
    from .speeds import sensor_limit
    plan = sorted(set(speeds))
    tracks = {}
    for row in rows:
        key = row["h"], row["dir"]
        tracks.setdefault(key, []).append(row)
    result = []
    for (h, sign), track in sorted(tracks.items()):
        accepted = [x["speed"] for x in track if x.get("ok")]
        if not accepted or len({x["speed"] for x in track}) != len(track):
            continue
        last = max(accepted)
        # Missing measurements (including the sensor limit) and weak
        # signals alone are not evidence of inconsistent probes.
        retry = sorted(x["speed"] for x in track if x["speed"] > last
                       and str(x.get("why")).startswith("inconsistent probes"))
        by_speed = {x["speed"]: x for x in track}
        limit = (sensor_limit(sample_rate, chip_name) * period / h
                 if sample_rate and period and sample_rate > 0 else None)
        missing = [v for v in plan if v not in by_speed
                   and (not limit or v <= limit)]
        state = "good"
        if missing or any(not r.get("ok") and str(r.get("why")).startswith(
                "inconsistent probes") for r in track):
            state = "review"
        elif limit and plan and plan[-1] > limit and plan[-1] not in by_speed:
            state = "sensor_limit"
        item = dict(h=h, dir=sign, first=min(accepted), last=last,
                    accepted=len(accepted), measured=len(track), recheck=retry)
        # Only the adjacent failed knot can borrow the last accepted correction
        # estimate. Preserve every inconsistent point for manual review.
        if retry and retry[0] == min(v for v in set(plan) | set(by_speed)
                                    if v > last):
            signal = cutoff_signal(by_speed[retry[0]], by_speed[last], period)
            item.update(signal)
            if (signal and signal["signal_snr"] >= 8
                    and signal["before_um"] >= .15 and signal["expected_um"] >= .35
                    and (not limit or retry[0] <= limit)):
                state = "recheck_recommended"
                item["recommended"] = retry[0]
        result.append(dict(item, status=state))
    return result


def ranges(name, tracks, brief=False):
    lines = []
    for t in tracks:
        if brief and "recommended" not in t:
            continue
        msg = "%s H%d%s: accepted %g to %g mm/s (%d/%d)" % (
            name, t["h"], "+" if t["dir"] > 0 else "-", t["first"],
            t["last"], t["accepted"], t["measured"])
        msg += ", " + t["status"].replace("_", " ")
        if "recommended" in t:
            msg += " at %g mm/s (SNR %.1f, signal %.3f um, estimated response %.3f um)" % (
                t["recommended"], t["signal_snr"], t["before_um"], t["expected_um"])
        if t["recheck"] and not brief:
            msg += ", early cutoff, inconsistent probes at %s mm/s" % (
                ", ".join("%g" % v for v in t["recheck"]))
        lines.append(msg)
    return lines


def review(report, names):
    """Read historical reports without trusting previously saved flags."""
    if (not isinstance(report, dict) or report.get("type") != "calibration"
            or report.get("schema") not in (2, 3) or report.get("joint")
            or report.get("warm") or report.get("axes", "along") != "along"):
        raise ValueError("use a fresh ALONG calibration report (schema 2/3)")
    lines = []
    for name in names:
        st = report["steppers"].get(name)
        if not st:
            continue
        if (st.get("split") or st.get("kept") or st.get("merged")
                or (st.get("members") or [name]) != [name]
                or any(r.get("carried") or r.get("warm") or r.get("split")
                       for r in st["report"])):
            raise ValueError("%s requires a fresh independent motor report"
                             % name)
        checks = assess(st["report"], st["speeds"])
        flags = notices(name, checks)
        lines.append("%s: %d measured, %d rejected, %d to recheck" % (
            name, len(checks), sum(q["status"] == "rejected" for q in checks),
            len(flags)))
        lines.extend(flags)
        rate = (report.get("accel_rates") or {}).get(st.get("accel_chip"))
        lines.extend(ranges(name, coverage(st["report"], st["speeds"],
                                           st.get("period_mm"), rate,
                                           st.get("accel_chip"))))
    if not lines:
        raise ValueError("no selected motor in the report")
    return "\n".join(lines)
