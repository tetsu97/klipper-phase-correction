"""Offline interpolation experiments. No Klipper imports or profile writes."""
import cmath
from collections import defaultdict
import math

from plant_policies import risk


def estimates(x, y, t):
    """Shortest arc, straight chord, and a preselected 60 degree switch."""
    if not (x and y and 0 <= t <= 1):
        raise ValueError("two nonzero anchors and an interior fraction required")
    phase = cmath.phase(y / x)
    polar = cmath.rect((1-t)*abs(x) + t*abs(y), cmath.phase(x) + t*phase)
    chord = (1-t)*x + t*y
    return dict(polar=polar, chord=chord,
                switch=chord if abs(phase) > math.pi/3 else polar)


def predicted(left, right, period):
    """Rank an interval without using a measurement at its centre."""
    h = left["h"]
    v = (left["speed"] + right["speed"]) / 2
    gain = min(abs(complex(*r["G"])) for r in (left, right))
    amp = max(abs(complex(*r["c"])) for r in (left, right))
    return risk(left, right)*amp*gain*1000/(math.tau*h*v/period)**2


def tracks(rows):
    by_key = defaultdict(dict)
    for r in rows:
        track = by_key[r["dir"], r["h"]]
        if r["speed"] in track:
            raise ValueError("duplicate knot")
        track[r["speed"]] = r
    for key, values in sorted(by_key.items()):
        yield key, [values[v] for v in sorted(values)]


def leave_one_out(rows, period):
    """Score only consecutive accepted triples. The reference is a measured
    correction, not the unknown optimum or a measured vibration reduction.
    """
    for (sign, h), track in tracks(rows):
        for l, row, r in zip(track, track[1:], track[2:]):
            if not all(z["ok"] and z.get("G") and z.get("c") and z.get("d")
                       and z.get("noise") is not None for z in (l, row, r)):
                continue
            x, c, y = [complex(*z["c"]) for z in (l, row, r)]
            if not x or not y:
                continue
            a, v, b = [z["speed"] for z in (l, row, r)]
            gain = abs(complex(*row["G"]))
            if not gain:
                continue
            scale = gain*1000/(math.tau*h*v/period)**2
            errors = {key: abs(value-c)*scale for key, value in
                      estimates(x, y, (v-a)/(b-a)).items()}
            yield dict(sign=sign, h=h, left=a, v=v, right=b,
                       predicted=predicted(l, r, period), **errors)


def next_knot(rows, period):
    """One extra measurable H2 midpoint in the simulator's mid-speed band."""
    choices = []
    for (_, h), track in tracks(rows):
        if h != 2:
            continue
        for l, r in zip(track, track[1:]):
            a, b = l["speed"], r["speed"]
            if 64 <= a < b <= 120 and l["ok"] and r["ok"]:
                choices.append((predicted(l, r, period), (a+b)/2))
    score, v = max(choices, default=(0., None))
    return v if score >= .02 else None
