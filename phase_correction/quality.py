# Review of local changes in measured complex coefficients.
# This file may be distributed under the terms of the GNU GPLv3 license.
import cmath
import math


def _point(row):
    if not row or not row.get("ok"):
        return None
    c = complex(*row["c"])
    return c if 1.e-12 < abs(c) <= 1 else None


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
        before = abs(complex(*row.get("d", (0, 0))))
        item = dict(speed=v, dir=sign, h=h,
                    status="accepted" if row.get("ok") else "rejected",
                    signal_snr=_ratio(before, row.get("noise")),
                    fit_over_noise=None)
        if row.get("fit_rms") is not None:
            item["fit_over_noise"] = _ratio(row["fit_rms"], row.get("noise"))
        result.append(item)
        if row.get("resid") is not None:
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


def coverage(rows):
    """Accepted range and measured failures beyond it, by order and direction."""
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
        result.append(dict(h=h, dir=sign, first=min(accepted), last=last,
                           accepted=len(accepted), measured=len(track),
                           recheck=retry))
    return result


def ranges(name, tracks, brief=False):
    lines = []
    for t in tracks:
        if brief and not t["recheck"]:
            continue
        msg = "%s H%d%s: accepted %g to %g mm/s (%d/%d)" % (
            name, t["h"], "+" if t["dir"] > 0 else "-", t["first"],
            t["last"], t["accepted"], t["measured"])
        if t["recheck"]:
            msg += ", early cutoff, inconsistent probes: recheck %s mm/s" % (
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
        lines.extend(ranges(name, coverage(st["report"])))
    if not lines:
        raise ValueError("no selected motor in the report")
    return "\n".join(lines)
