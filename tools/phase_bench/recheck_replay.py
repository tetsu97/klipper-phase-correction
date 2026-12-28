"""Inject one H1 phase error at a time in a prepared local corpus."""
import argparse
import cmath
import csv
import math
import random
import sys

if __package__:
    from .h1_recheck import suggest
    from .motion_models import records, series
else:
    from h1_recheck import suggest
    from motion_models import records, series


def replace(record, direction, speed, value):
    """Build an isolated trial without changing any source coefficient."""
    rows = [dict(r, c=[value.real, value.imag])
            if (r["h"], r["dir"], r["speed"]) == (1, direction, speed)
            else r for r in record["rows"]]
    return dict(record, rows=rows)


def trials(record, direction):
    points = series(record, 1, direction)
    if len(points) < 3:
        return
    yield 0, None, record
    for point in points[1:-1]:
        v = point["speed"]
        for angle in (-30, -15, 15, 30):
            c = complex(*point["c"]) * cmath.exp(1j * math.radians(angle))
            yield angle, v, replace(record, direction, v, c)


def repeat(row, rng):
    """Optimistic resample around the archived value, RMS = noise / |G|."""
    sd = row["noise"] / abs(complex(*row["G"])) / math.sqrt(2.)
    return complex(*row["c"]) + complex(rng.gauss(0, sd), rng.gauss(0, sd))


def replay(root):
    rng = random.Random(16833)
    for (source, group, session, motor), record in records(root):
        if source == "machine":
            continue
        for d in (-1, 1):
            original = {p["speed"]: p for p in series(record, 1, d)}
            for angle, v, test in trials(record, d):
                flag = suggest(test, d)
                picked = flag["speed"] if flag else None
                hit = bool(flag and v == picked)
                # Squared distance from the stored coefficients over the
                # entire series. A repeat at the wrong speed adds error.
                error = 0.
                if v is not None:
                    error = abs(complex(*original[v]["c"]) *
                                (1 - cmath.exp(1j * math.radians(angle))))
                added = 0.
                if flag:
                    p = original[picked]
                    z = complex(*p["c"])
                    added = sum(abs(repeat(p, rng) - z)**2
                                for _ in range(32)) / 32
                yield dict(source=source, group=group, session=session,
                           motor=motor, direction=d, angle=angle, speed=v,
                           selected=picked, hit=int(hit),
                           before_sq=error**2, ideal_sq=0. if hit else error**2,
                           repeat_sq=(0. if hit else error**2) + added)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("corpus")
    args = parser.parse_args()
    writer = None
    for row in replay(args.corpus):
        if writer is None:
            writer = csv.DictWriter(sys.stdout, fieldnames=list(row))
            writer.writeheader()
        writer.writerow(row)


if __name__ == "__main__":
    main()
