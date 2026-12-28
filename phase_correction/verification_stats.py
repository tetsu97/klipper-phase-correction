# Paired verification statistics for live measurements and offline analysis.
# This file may be distributed under the terms of the GNU GPLv3 license.
import math

import numpy as np

from . import metrics


def compare(rows, name, speeds, metric, ref, arm):
    """Paired change of arm against ref per speed + overall."""
    allr, cells = [], []
    pairs = paired_rows(rows, name, metric, ref, arm)
    for v in speeds:
        # repeat = block: average the two directions' log ratios
        # within a repeat, t interval over repeats
        per_rep = {k: [math.log(y / x) for x, y in p]
                   for (k, sv), p in pairs.items() if sv == v}
        off_v = [x for (k, sv), p in pairs.items() if sv == v
                 for x, _ in p]
        on_v = [y for (k, sv), p in pairs.items() if sv == v
                for _, y in p]
        lr = [float(np.mean(x)) for _, x in sorted(per_rep.items())]
        allr += lr
        cell = {"speed": v, "pairs": sum(len(x) for x in
                                         per_rep.values()),
                "blocks": len(lr),
                "off_um": float(np.mean(off_v)) if off_v else None,
                "on_um": float(np.mean(on_v)) if on_v else None,
                "change": None, "ci": [None, None]}
        cell["change"], cell["ci"] = metrics.log_ratio_ci(lr)
        cells.append(cell)
    # overall ("typical speed"): geometric mean over speeds and repeats
    # (equal weight per speed and repeat block)
    overall = math.exp(float(np.mean(allr))) - 1 if allr else None
    out = {"cells": cells, "overall": overall}
    # total (the headline): vibration averaged over log speed, per
    # repeat block, then mean + t interval of the log ratio; worst/best
    # speed for the range next to it
    s = metrics.summarize(cells)
    if s is not None:
        out["worst"], out["best"] = s["worst"], s["best"]
    out["total"] = total(pairs, speeds)
    return out


def paired_rows(rows, name, metric, ref, arm):
    """{(rep, speed): [(ref value, arm value)]}: both arms measured in
    the same repeat, speed and direction, both positive - the pairs
    compare() and total() use."""
    val = {}
    for r in rows:
        if r["stepper"] == name and r["arm"] in (ref, arm):
            val[(r["rep"], r["speed"], r["dir"], r["arm"])] = r[metric]
    out = {}
    for (k, v, sgn, a), x in val.items():
        if a != ref:
            continue
        y = val.get((k, v, sgn, arm))
        if y is not None and x > 0 and y > 0:
            out.setdefault((k, v), []).append((x, y))
    return out


def total(pairs, speeds):
    lr, offs, ons = [], [], []
    for k in sorted({k for k, _ in pairs}):
        sp = [v for v in speeds if (k, v) in pairs]
        off = metrics.log_avg(sp, [float(np.mean(
            [x for x, _ in pairs[(k, v)]])) for v in sp])
        on = metrics.log_avg(sp, [float(np.mean(
            [y for _, y in pairs[(k, v)]])) for v in sp])
        if off and on and off > 0 and on > 0:
            lr.append(math.log(on / off))
            offs.append(off)
            ons.append(on)
    out = {"change": None, "ci": [None, None], "off_um": None,
           "on_um": None}
    if not lr:
        return out
    out["change"], out["ci"] = metrics.log_ratio_ci(lr)
    out.update(off_um=float(np.mean(offs)), on_um=float(np.mean(ons)))
    return out


def common_band(rows, motor_harmonics):
    """Use the same orders in RSS for every stroke at one motor speed.

    At the sensor limit, measured sample rate can fluctuate across arms.
    Preserve individual measurements for per-order analysis. Only recalculate
    the aggregate where coverage actually differs. Supports JSON string keys.
    """
    groups = {}
    for row in rows:
        groups.setdefault((row["stepper"], row["speed"]), []).append(row)
    notes = []
    for (name, speed), group in sorted(groups.items()):
        masks = [set(r.get("out_of_band", ())) for r in group]
        if all(mask == masks[0] for mask in masks):
            continue
        excluded = set.union(*masks)
        mixed = sorted(excluded - set.intersection(*masks))
        orders = motor_harmonics.get(name)
        if orders is None and any("disp_harm_all" in r for r in group):
            raise ValueError("need motor_harmonics for mixed coverage")
        for r in group:
            data = {int(h): x for h, x in r["disp_h"].items()
                    if int(h) not in excluded}
            r["disp_harm"] = math.sqrt(sum(x*x for h, x in data.items()
                                           if orders is None or h in orders))
            if "disp_harm_all" in r:
                r["disp_harm_all"] = math.sqrt(sum(x*x for x in data.values()))
        notes.append(dict(stepper=name, speed=speed, excluded=mixed))
    return notes


def _direction_evidence(pairs, orders, repeats, disturbed, snr):
    """Descriptive per-direction screen. Never change the existing estimator."""
    logs, wins, losses = [], 0, 0
    reason = "disturbed" if disturbed else None
    if not orders:
        reason = "outside_band"
    for a, b in pairs:
        x, y = a["disp_harm"], b["disp_harm"]
        if not (x > 0 and y > 0 and math.isfinite(x) and math.isfinite(y)):
            continue
        logs.append(math.log(y) - math.log(x))
        # noise_h is the per-order lock-in displacement floor, rounded
        # to four decimals in um. Use the high end of each rounding bin.
        floors = [r.get("noise_h") or {} for r in (a, b)]
        noise = [f.get(h, f.get(str(h))) for f in floors for h in orders]
        if not noise or any(z is None or not math.isfinite(z) or z < 0
                            for z in noise):
            reason = reason or "missing_noise"
            continue
        floor = snr * math.sqrt(sum((z + .00005)**2 for z in noise))
        if abs(y - x) > max(.10*x, floor):
            wins += int(y < x)
            losses += int(y > x)
    n = len(logs)
    result = dict(status="inconclusive", pairs=n, lower=wins, higher=losses)
    if reason or n < 3 or n != repeats:
        result["reason"] = reason or "incomplete"
        return result
    change, ci = metrics.log_ratio_ci(logs)
    result.update(change=change, ci=ci)
    if ci[1] < 0 and wins * 2 > n:
        result["status"] = "improved"
    elif ci[0] > 0 and losses * 2 > n:
        result["status"] = "regression"
    else:
        result["reason"] = "interval" if ci[0] <= 0 <= ci[1] else "small"
    return result


def evidence(rows, name, speeds, orders, ref, arm, repeats, snr):
    """Assess paired harmonic totals at every speed, in each direction."""
    lookup, excluded, disturbed = {}, {}, set()
    for r in rows:
        if r["stepper"] != name:
            continue
        v = r["speed"]
        if "disturbed" in r:
            disturbed.add(v)
        excluded.setdefault(v, set()).update(r.get("out_of_band", ()))
        if r["arm"] in (ref, arm):
            lookup[v, r["dir"], r["rep"], r["arm"]] = r
    results = []
    for v in speeds:
        hs = set(orders) - excluded.get(v, set())
        for d in (-1, 1):
            pairs = [(lookup[v, d, i, ref], lookup[v, d, i, arm])
                     for i in range(repeats)
                     if (v, d, i, ref) in lookup and (v, d, i, arm) in lookup]
            entry = _direction_evidence(pairs, hs, repeats, v in disturbed, snr)
            results.append(dict(entry, speed=v, direction=d))
    return results
