"""Rank an isolated H1 phase turn for a second measurement. Offline only."""
import argparse
import cmath
import json
import math
from pathlib import Path

if __package__:
    from . import prepare
else:
    import prepare


MIN_TURN = math.radians(10.)
MAX_SPAN = math.radians(10.)
MIN_SIGNAL = 3.


def _sample(row):
    if not row or not row["ok"]:
        return None
    c = complex(*row["c"])
    gain = abs(complex(*row["G"]))
    noise = row["noise"]
    if not all(math.isfinite(x) and x > 0 for x in (abs(c), gain, noise)):
        return None
    return c, noise / gain


def _angle(a, b):
    """Signed shortest turn from a to b, including across +/- pi."""
    return cmath.phase(b * a.conjugate())


def suggest(record, direction):
    """At most one suggestion per direction. Never synthesize a replacement."""
    if direction not in (-1, 1):
        raise ValueError("expected -1 or +1")
    plan = record["plan"]
    if (any(not math.isfinite(v) or v <= 0 for v in plan)
            or any(a >= b for a, b in zip(plan, plan[1:]))):
        raise ValueError("expected ascending positive motor speeds")
    by_speed = {}
    for r in record["rows"]:
        if r["dir"] != direction or r["h"] != 1 or r["speed"] not in plan:
            continue
        if r["speed"] in by_speed:
            raise ValueError("duplicate H1 speed")
        by_speed[r["speed"]] = _sample(r)
    best = None
    for a, v, b in zip(plan, plan[1:], plan[2:]):
        triple = [by_speed.get(x) for x in (a, v, b)]
        if None in triple:
            continue
        (left, nl), (z, nz), (right, nr) = triple
        span = _angle(left, right)
        if abs(span) > MAX_SPAN or _angle(left, z) * _angle(z, right) >= 0:
            continue
        t = (v - a) / (b - a)
        delta = _angle(left * cmath.exp(1j * t * span), z)
        if abs(delta) < MIN_TURN:
            continue
        # Chord at the measured magnitude. A magnitude spike alone
        # should not trigger a repeat. This is a noise proxy, not a p-value.
        chord = 2 * abs(z) * math.sin(.5 * abs(delta))
        floor = math.hypot(nz, (1 - t) * nl, t * nr)
        if not 0 < MIN_SIGNAL * floor < chord:
            continue
        degrees = math.degrees(delta)
        if best is None or abs(degrees) > abs(best["delta_deg"]):
            best = dict(speed=v, direction=direction, left=a, right=b,
                        delta_deg=degrees, span_deg=math.degrees(span),
                        signal_to_floor=chord / floor)
    return best


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("report", type=Path)
    args = parser.parse_args()
    report = json.loads(args.report.read_text())
    if not prepare.extract(report, 0):
        parser.error("need an eligible independent ALONG calibration")
    # Keep names local. The corpus format deliberately strips them and
    # may omit individual motors, so a positional zip would mislabel them.
    for name, motor in report["steppers"].items():
        one = prepare.extract(dict(report, steppers={name: motor}), 0)
        if not one:
            continue
        record, = one["records"]
        for d in (-1, 1):
            print(json.dumps(dict(stepper=name, direction=d,
                                  suggestion=suggest(record, d)),
                             allow_nan=False))


if __name__ == "__main__":
    main()
