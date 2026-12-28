"""Prepare and review an offline H2 experiment. Never contacts a printer."""
import argparse
import cmath
import copy
import csv
import json
import math
from pathlib import Path
from statistics import median
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tests"))
from _pc import load

models, profiles, tables, ex = load("models", "profiles", "tables", "extrapolate")
HOLD, END = 245., 280.


def estimate(rows, top):
    """H2 only. Use accepted measured points and no imputed responses."""
    samples = []
    seen = set()
    for r in rows:
        v = r["speed"]
        if v in seen:
            raise ValueError("duplicate H2 measurement at %g" % v)
        seen.add(v)
        if r["ok"] is not True:
            continue
        gain, signal, correction = (complex(*r[key]) for key in ("G", "d", "c"))
        if not gain or not all(math.isfinite(abs(z)) for z in
                               (gain, signal, correction)):
            raise ValueError("invalid accepted H2 measurement")
        z = -signal / gain
        z += .85 * (correction - z)
        if not math.isfinite(abs(z)) or abs(z) > models.cap(2):
            raise ValueError("invalid H2 estimate")
        samples.append((z, (v / top)**3.5))
    if len(samples) < 3:
        return None
    center = complex(median(z.real for z, _ in samples),
                     median(z.imag for z, _ in samples))
    scale = max(.001, .55 * abs(center))
    for _ in range(3):
        weights = [w / (1 + (abs(z - center) / scale)**2) for z, w in samples]
        center = sum(z*w for (z, _), w in zip(samples, weights)) / sum(weights)
    if sum(abs(z - center) <= scale for z, _ in samples) < 3:
        return None
    return .9 * min(1., sum(weights) / .8) * center


def prepare(report, motor, cutoff):
    """Use REFIT for all validation, measured knots and beta.4 holds."""
    st = report["steppers"][motor]
    hs = tables.report_harmonics(report, st)
    store = tables.TableStore([motor], hs)
    if 2 not in hs or not 80 <= cutoff <= 150:
        raise ValueError("need H2 and a cutoff in 80..150 motor mm/s")
    plain = ex.refit(store, report, [motor], cutoff, "off")[0][motor][0]
    gaps = set(st.get("gap_points") or [])
    plan = sorted(v for v in st["speeds"] if v <= cutoff and v not in gaps)
    if plan[-1] != cutoff:
        raise ValueError("select an exact planned speed, excluding gap probes")
    rows = [r for r in st["report"] if r["speed"] in plan and not r.get("gap")]
    bounds, candidates = {}, {}
    for d, group in plain.items():
        for h in (1, 2):
            pts = group.get(h)
            if not pts or pts[-1][0] != cutoff or not pts[-1][1]:
                continue
            scatter = ex.stability(rows, plan, d, h)
            if scatter is None:
                continue
            if scatter <= ex.LIMIT[h]:
                bounds[h] = (HOLD, END)
            elif h == 2:
                history = [r for r in rows if r["h"] == 2 and r["dir"] == 2*d-1]
                z = estimate(history, cutoff)
                limit = max(abs(complex(*r["c"])) for r in history
                            if r["speed"] in plan[-3:])
                if z and abs(z) <= limit and abs(cmath.phase(
                        z * cmath.exp(-1j * pts[-1][2]))) < .2:
                    candidates[d] = z
    if not candidates or not bounds:
        raise ValueError("no guarded H2 trial with an eligible hold control")
    held = ex.refit(store, report, [motor], cutoff, "high_speed", bounds)[0]
    control, provenance = held[motor]
    trial = copy.deepcopy(control)
    for d, z in candidates.items():
        mag, phase = cmath.polar(z)
        trial[d][2] = profiles.validate_points(plain[d][2] + [
            (cutoff * 1.1, mag, phase), (HOLD, mag, phase), (END, 0., phase)])
    profiles.check_limits(trial, hs, motor)
    out = {}
    for tag, data in (("hold", control), ("fill", trial)):
        extra = dict(h2_trial=tag, cutoff=cutoff, extrapolation="high_speed",
                     directions=sorted(2*d-1 for d in candidates))
        profile = profiles.build([motor], hs, {motor: data}, {motor: provenance},
                                 extra)
        profiles.parse(profile, [motor], hs, trial=True)
        out[tag] = profile
    return out


METRICS = ("disp_harm", "H2", "disp_band")
FIELDS = ["stepper", "direction", "motor_mm_s", "reference", "trial", "pairs",
          "result"] + [m + suffix for m in METRICS
                       for suffix in ("_pct", "_low95", "_high95")]
FIELDS += ["H1_pct", "H1_low95", "H1_high95", "H1_check"]


def contrast(controls, trials):
    """Check that the measured arms isolate H2 when telemetry is present."""
    if not all("trial_coefficients" in r for r in controls + trials):
        return None  # Older VERIFY versions only record the arm names.
    def terms(row):
        return {int(h): tuple(x["c"]) for h, x in row["trial_coefficients"].items()}
    a, b = terms(controls[0]), terms(trials[0])
    if (set(a) != set(b) or 2 not in a
            or any(terms(r) != a for r in controls)
            or any(terms(r) != b for r in trials)
            or any(a[h] != b[h] for h in a if h != 2)):
        raise ValueError("the trial must change only H2 at a fixed speed")
    return a[2] != b[2]


def h1_check(strokes, motor, v, ref, arm):
    """Separate diagnostic. H2 can fall while H1 rises at the same speed."""
    import trial_compare as tc
    unavailable = [None, None, None, "unavailable"]
    if any(not math.isfinite(r.get("H1") or 0.) or not (r.get("H1") or 0.) > 0
           for r in strokes):
        return unavailable
    controls = [r for r in strokes if r["arm"] == ref]
    noise = [r["noise_h"].get("1") for r in controls]
    if any(x is None or not math.isfinite(x) or x < 0 for x in noise):
        return unavailable
    if sum(r["H1"] for r in controls) <= 2 * sum(x + .00005 for x in noise):
        return [None, None, None, "below_noise"]
    cell = tc.stats.compare(strokes, motor, [v], "H1", ref, arm)["cells"][0]
    return [100 * x for x in [cell["change"]] + cell["ci"]] + [
        "rise" if cell["ci"][0] > 0 else "no_clear_rise"]


def review(report, ref, arm):
    """Pointwise paired intervals. No ranking or automatic promotion."""
    import trial_compare as tc
    if (report["type"] != "verify" or report.get("sweep") or report.get("moves")
            or ref == arm or not {ref, arm} <= set(report["arms"])
            or len(set(report["arms"])) != len(report["arms"])):
        raise ValueError("need two distinct arms from a fixed-speed VERIFY")
    if not isinstance(report["repeats"], int) or not 1 <= report["repeats"] <= 10:
        raise ValueError("invalid repeat count")
    rows, retained = tc.measurements(report)
    warnings = [x["warn_from"] for x in (report.get("link") or {}).values()
                if x.get("warn_from") is not None]
    cells = {}
    for r in report["rows"]:
        for d in (-1, 1):
            cells.setdefault((r["stepper"], d, r["speed"]), {})
    for r in rows:
        if r["arm"] in (ref, arm):
            cell = cells[r["stepper"], r["dir"], r["speed"]]
            cell.setdefault(r["rep"], {})[r["arm"]] = r
    for (motor, d, v), pairs in sorted(cells.items()):
        result, values = "uncertain", [None] * 9
        h1 = [None, None, None, "unavailable"]
        controls = [p[ref] for p in pairs.values()]
        strokes = [r for p in pairs.values() for r in p.values()]
        if (motor, v) in retained:
            result = "disturbed"
        elif any(v >= w for w in warnings):
            result = "link_warning"
        elif len(pairs) < 3 or set(pairs) != set(range(report["repeats"])):
            result = "insufficient"
        elif 2 not in (report.get("motor_harmonics") or {}).get(motor, [2]):
            result = "no_h2"
        elif any(2 in r["out_of_band"] for r in strokes):
            result = "out_of_band"
        elif any(not math.isfinite(r.get(m, 0)) or r.get(m, 0) <= 0
                 for r in strokes for m in METRICS):
            result = "invalid"
        elif any(not math.isfinite(r["noise_h"]["2"]) or r["noise_h"]["2"] < 0
                 for r in controls) or sum(r["H2"] for r in controls) <= (
                     2 * sum(r["noise_h"]["2"] + .00005 for r in controls)):
            result = "below_noise"
        else:
            values = []
            for m in METRICS:
                cell = tc.stats.compare(strokes, motor, [v], m, ref, arm)["cells"][0]
                values.extend(100 * x for x in [cell["change"]] + cell["ci"])
            h1 = h1_check(strokes, motor, v, ref, arm)
            if contrast(controls, [p[arm] for p in pairs.values()]) is False:
                result = "control"
            elif any(lo > 0 for lo in values[1::3]):
                result = "worse"
            elif values[2] < 0 and values[5] < 0:
                result = "improved"
        yield [motor, d, v, ref, arm, len(pairs), result] + values + h1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="action", required=True)
    p = sub.add_parser("prepare")
    p.add_argument("calibration", type=Path)
    p.add_argument("motor")
    p.add_argument("cutoff", type=float)
    p.add_argument("directory", type=Path, help="new directory for both files")
    p = sub.add_parser("review")
    p.add_argument("report", type=Path)
    p.add_argument("reference")
    p.add_argument("trial")
    args = parser.parse_args()
    try:
        if args.action == "prepare":
            data = prepare(profiles.read(str(args.calibration)), args.motor,
                           args.cutoff)
            args.directory.mkdir()
            for tag, profile in data.items():
                path = args.directory / ("h2-" + tag + ".json")
                profiles.write_atomic(str(path), profile)
                print(path)
            print("VERIFY only. Changed directions:", data["fill"]["directions"])
        else:
            rows = list(review(json.loads(args.report.read_text()),
                               args.reference, args.trial))
            writer = csv.writer(sys.stdout)
            writer.writerow(FIELDS)
            writer.writerows(rows)
    except (OSError, ValueError, TypeError, KeyError, AttributeError,
            ArithmeticError, profiles.ProfileError) as e:
        parser.error(str(e))


if __name__ == "__main__":
    main()
