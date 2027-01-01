# Paired verification of one local harmonic correction.
# This file may be distributed under the terms of the GNU GPLv3 license.
import math

from . import models, verification_stats
from .signal_analysis import displacement_um

REPEATS = 4


class BandChanged(Exception):
    """The actual capture lost a required order after planning."""


def interruption(cal, m):
    if (m.name in getattr(cal, "_gap_warned", ())
            or getattr(cal, "stealth_seen", {}).get(m.name)):
        return "disturbed"
    guard = getattr(cal.pc, "guard", None)
    if guard and guard.measurement_degraded(cal.pc.steppers[m.name]):
        return "link guard"
    return None


def sample(cal, m, speed, sign, length, tabs, hs, arm, rep, order):
    cal.check_abort()
    d = int(sign > 0)
    # Apply the whole table even if the common sensor band is narrower.
    cs = {h: models.lookup(tabs.get((h, d)), speed) for h in cal.hs_of(m)}
    z, noise = cal.run_at(m, speed, sign, length, cs, hs,
                          "robust_screen" if rep < 0 else "robust_verify")
    cal.check_abort()
    for h in hs:
        if not m.measurable(h, speed):
            raise BandChanged("lost H%d sensor coverage at %g mm/s" % (h, speed))
    disp = {h: displacement_um(z[h], h, speed, m.period) for h in hs}
    return (dict(stepper=m.name, speed=speed, dir=sign, arm=arm, rep=rep,
                 disp_h=disp, disp_harm=math.sqrt(sum(x*x for x in disp.values())),
                 noise_h={h: displacement_um(noise, h, speed, m.period)
                          for h in hs}), z[order])


def evidence(samples, name, speeds, sign, hs, target, repeats):
    """Keep VERIFY's single-pair floor. Also record the uncertainty of the
    mean difference for the optional second pass, using independent pairs."""
    from .verify import NOISE_SNR
    result = {}
    for key, orders in (("total", hs), ("h%d" % target, [target])):
        rows = samples if key == "total" else [
            dict(r, disp_harm=r["disp_h"][target]) for r in samples]
        evidence = verification_stats.evidence(
            rows, name, speeds, orders, "base", "candidate", repeats, NOISE_SNR)
        cells = [r for r in evidence if r["direction"] == sign]
        result[key] = cells
        for cell in cells:
            if "change" not in cell:
                continue
            group = [r for r in rows if r["speed"] == cell["speed"]]
            pairs = {(r["rep"], r["arm"]): r["disp_harm"] for r in group}
            base = [pairs[i, "base"] for i in range(repeats)]
            trial = [pairs[i, "candidate"] for i in range(repeats)]
            noise = math.sqrt(sum((r["noise_h"][h] + .00005)**2
                                  for r in group for h in orders))
            threshold = max(.1 * sum(base), NOISE_SNR * noise)
            cell.update(lower_raw=sum(int(y < x) for x, y in zip(base, trial)),
                        delta_um=float(sum(base) - sum(trial)) / repeats,
                        threshold_um=float(threshold) / repeats)
    return result


def judge(evidence, target, pooled=False):
    """Return a short explanation for the first failed condition."""
    order = "h%d" % target
    for key, cells in evidence.items():
        for i, cell in enumerate(cells):
            where = "%s at %g mm/s" % (key.upper(), cell["speed"])
            if "change" not in cell:
                return "%s: %s" % (where, cell.get("reason", "incomplete"))
            if key == order and i != 1:
                if cell["change"] > 0:
                    return "%s: increased" % where
                continue
            if pooled:
                if cell["ci"][1] >= 0:
                    return "%s: inconclusive interval" % where
                if cell["lower_raw"] * 4 < 3 * cell["pairs"]:
                    return "%s: only %d/%d lower" % (
                        where, cell["lower_raw"], cell["pairs"])
                if cell["delta_um"] <= cell["threshold_um"]:
                    return "%s: mean drop %.4g um, need >%.4g um" % (
                        where, cell["delta_um"], cell["threshold_um"])
            elif cell["status"] != "improved":
                return "%s: %s, %d/%d pairs clear the threshold" % (
                    where, cell.get("reason", cell["status"]),
                    cell["lower"], cell["pairs"])
    return None


def promising(evidence, target):
    """Spend more time only on consistent drops, never chase a regression."""
    specific = evidence["h%d" % target]
    required = evidence["total"] + [specific[1]]
    return (all(c.get("change", 1.) <= 0 for c in specific)
            and all(c.get("change", 1.) < -.10
                    and c["lower_raw"] >= 3 for c in required))


def verify(cal, m, speeds, sign, lengths, hs, original, trial, rng, log,
           progress=None):
    from .verify import disturbed
    target = log["harmonic"]
    samples, centre = [], []
    for start in (0, REPEATS):
        for rep in range(start, start + REPEATS):
            order = list(speeds)
            rng.shuffle(order)
            for v in order:
                arms = [("base", original), ("candidate", trial)]
                rng.shuffle(arms)
                for arm, tabs in arms:
                    if progress is not None:
                        progress(v, len(samples) + 1,
                                 (start + REPEATS) * len(speeds) * len(arms))
                    r, z = sample(cal, m, v, sign, lengths[v], tabs, hs,
                                   arm, rep, target)
                    samples.append(r)
                    if v == speeds[1] and arm == "candidate":
                        centre.append(z)
        cal.check_abort()
        log["rule"] = "paired_mean" if start else "verify"
        log["repeats"] = start + REPEATS
        reason = interruption(cal, m)
        if reason or disturbed(samples, m.name, hs):
            log["reason"] = reason or "disturbed"
            return None
        ev = evidence(samples, m.name, speeds, sign, hs, target, log["repeats"])
        detail = judge(ev, target, pooled=bool(start))
        if not detail:
            log.update(ev)
            # Use an actual held-out reading, not complex cancellation.
            return sorted(centre, key=abs)[len(centre)//2]
        if start or not cal.robust_adaptive or not promising(ev, target):
            log.update(ev, reason="unconfirmed", detail=detail)
            return None
        log["initial"] = dict(ev, detail=detail)
        cal.info("%s: ROBUST %s. Adding four more pairs at each speed."
                 % (m.name, detail))
