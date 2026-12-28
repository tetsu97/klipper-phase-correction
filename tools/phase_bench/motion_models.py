"""Offline cross-validation of accepted interior calibration points only.

No printer access. Predictions never read the held-out coefficient, noise or
response. The response is used only for scoring. Neither score is a VERIFY.
"""
import bisect
import cmath
import csv
import json
import math
from pathlib import Path
import statistics as st
import sys


def centre(points, weighted=False):
    """Geometric median. Limit leverage of estimated inverse errors."""
    zs = [complex(*p['c']) for p in points]
    ws = [abs(complex(*p['G'])) / max(p['noise'], 1e-8)
          if weighted else 1. for p in points]
    scale = max(st.median(ws), 1e-12)
    ws = [min(3., max(1/3, w / scale)) for w in ws]
    z = sum(zs) / len(zs)
    for _ in range(80):
        q = [w / max(abs(a - z), 1e-12) for a, w in zip(zs, ws)]
        y = sum(a * b for a, b in zip(zs, q)) / sum(q)
        if abs(y - z) < 1e-10:
            break
        z = y
    return z


def cubic(xs, ys, i, t):
    """Interior PCHIP slopes with one-sided limiting at either endpoint."""
    dx = [b - a for a, b in zip(xs, xs[1:])]
    dy = [(b - a) / h for a, b, h in zip(ys, ys[1:], dx)]

    def end(h, k, a, b):
        z = ((2*h+k)*a-h*b)/(h+k)
        return 0. if z*a <= 0 else math.copysign(min(abs(z), 3*abs(a)), a)

    def slope(j):
        if len(dx) == 1:
            return dy[0]
        if j == 0:
            return end(dx[0], dx[1], dy[0], dy[1])
        if j == len(dx):
            return end(dx[-1], dx[-2], dy[-1], dy[-2])
        if dy[j-1]*dy[j] <= 0:
            return 0.
        a, b = 2*dx[j]+dx[j-1], dx[j]+2*dx[j-1]
        return (a+b)/(a/dy[j-1]+b/dy[j])
    return (ys[i]+(ys[i+1]-ys[i])*t*t*(3-2*t)
            + dx[i]*t*(1-t)*((1-t)*slope(i)-t*slope(i+1)))


def predict(points, v):
    xs = [p['speed'] for p in points]
    zs = [complex(*p['c']) for p in points]
    if not xs[0] < v < xs[-1]:
        raise ValueError('interior speeds only')
    i = bisect.bisect_left(xs, v)-1
    t = (v-xs[i])/(xs[i+1]-xs[i])
    a, b = zs[i:i+2]
    polar = cmath.rect(abs(a)+t*(abs(b)-abs(a)),
                       cmath.phase(a)+t*cmath.phase(b*a.conjugate()))
    cart = a+(b-a)*t
    med = centre(points)
    pchip = complex(*(cubic(xs, [getattr(z, k) for z in zs], i, t)
                      for k in ('real', 'imag')))
    return dict(polar=polar, cart=cart, median=med,
                weighted=centre(points, True), hybrid=(polar+med)/2,
                cubic=pchip, shrink=.75*cart+.25*med)


def folds(points):
    for i in range(1, len(points)-1):
        train = points[:i]+points[i+1:]
        yield train, points[i], predict(train, points[i]['speed'])


def select(points):
    """Nested validation. Require a 10% margin and at least five tests."""
    if len(points) < 7:
        return 'polar'
    losses = {}
    for _, p, estimates in folds(points):
        for name, z in estimates.items():
            losses.setdefault(name, []).append(abs(z-complex(*p['c'])))
    scores = {name: st.mean(v) for name, v in losses.items()}
    best = min(scores, key=scores.get)
    return best if scores[best] < .9*scores['polar'] else 'polar'


def records(root):
    for f in sorted(Path(root).glob('*.json')):
        d = json.loads(f.read_text())
        g = d['group']
        src = 'machine' if not g else 'public' if g <= 1000 else 'panel'
        for i, motor in enumerate(d['records']):
            yield (src, g, d['session'], i), motor


def series(m, h, direction):
    pts = sorted((p for p in m['rows'] if p['h'] == h and
                  p['dir'] == direction and p['ok'] and p.get('c')
                  and p.get('G')), key=lambda p: p['speed'])
    return pts if len({p['speed'] for p in pts}) == len(pts) else []


def replay(root):
    for ident, m in records(root):
        for h in m['hs']:
            for direction in [-1, 1]:
                pts = series(m, h, direction)
                for train, p, estimates in folds(pts):
                    choice = select(train) if h == 1 else 'polar'
                    estimates['nested'] = estimates[choice]
                    v = p['speed']
                    unit = 1000 / (math.tau*h*v/m['period'])**2
                    g, a, c = (complex(*p[k]) for k in ('G', 'd', 'c'))
                    for method, z in estimates.items():
                        yield (*ident, h, direction, v, method, choice,
                               1000*abs(c-z), abs(a+g*z)*unit,
                               abs(a+g*c)*unit, abs(a)*unit, p['noise']*unit)


if __name__ == '__main__':
    writer = csv.writer(sys.stdout)
    writer.writerow('source group session motor h dir v model selected '
                    'error_mrad residual_um fitted_um off_um noise_um'.split())
    writer.writerows(replay(sys.argv[1]))
