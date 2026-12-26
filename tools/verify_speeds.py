#!/usr/bin/env python3
"""Offline experiment. Rank extra diagnostic VERIFY speeds for one printer.

Pass a directory of calibration-*.json files from ONE machine and optionally
--session YYYYMMDD-HHMMSS (default latest). A report has no machine ID.
Use only earlier independent calibrations of matching single motors.
The score estimates interpolation error at an omitted interior knot in um.
It does not predict measured OFF/ON gain. Keep these checks separate from
the normal VERIFY comparison. This tool sends no commands.
"""
import argparse
import cmath
from collections import defaultdict
import json
import math
from pathlib import Path
import re
from statistics import median


def positive(x):
    return type(x) in (float, int) and math.isfinite(x) and x > 0


def setup(doc, name):
    """Exclude inherited, pooled and split results from the experiment."""
    m = doc['steppers'][name]
    fp = m.get('fingerprint') or {}
    meta = doc.get('meta') or {}
    axes = doc.get('axes')
    if not axes and re.fullmatch(r'0\.(8|9|10|11)\.\d+', meta.get('plugin', '')):
        axes = 'along'  # before the AXES option
    hs = m.get('harmonics', doc.get('harmonics'))
    if (doc.get('type') != 'calibration' or doc.get('schema') not in (2, 3)
            or doc.get('model') != 'table' or doc.get('warm')
            or m.get('merged') or m.get('kept') or m.get('sources')
            or m.get('split') or m.get('members', [name]) != [name]
            or (doc.get('groups') or {}).get(name)
            or m.get('effective_source', doc['session']) != doc['session']
            or not fp.get('driver') or not positive(fp.get('run_current'))
            or not meta.get('kinematics') or not m.get('accel_chip')
            or not positive(m.get('period_mm')) or not positive(m.get('accel'))
            or not doc.get('center') or not hs or not all(map(positive, hs))
            or axes not in ('along', '3d', 'auto')):
        return None
    return (name, fp, meta['kinematics'], m['period_mm'], axes, sorted(hs),
            m['accel_chip'], m['accel'], m.get('where'), doc['center'])


def coefficient(pair):
    if (isinstance(pair, list) and len(pair) == 2
            and all(type(x) in (float, int) and math.isfinite(x) for x in pair)):
        z = complex(*pair)
        if 1.e-12 < abs(z) < math.inf:
            return z
    return None


def errors(m):
    """Worst polar leave-one-speed-out error over harmonics and directions."""
    series = defaultdict(dict)
    for row in m['report']:
        if row.get('carried'):
            return {}
        h, d, v = row.get('h'), row.get('dir'), row.get('speed')
        c, gain = coefficient(row.get('c')), coefficient(row.get('G'))
        if (row.get('ok') is not True or not positive(v) or not positive(h)
                or d not in (-1, 1) or c is None or gain is None):
            continue
        if v in series[h, d]:
            return {}  # ambiguous measurement
        series[h, d][v] = (c, abs(gain))
    out = {}
    for (h, _), points in series.items():
        vs = sorted(points)
        for a, v, b in zip(vs, vs[1:], vs[2:]):
            x, y = points[a][0], points[b][0]
            c, gain = points[v]
            t = (v - a) / (b - a)
            pred = cmath.rect(abs(x) + t * (abs(y) - abs(x)),
                              cmath.phase(x) + t * cmath.phase(y / x))
            omega = math.tau * h * v / m['period_mm']
            if not positive(omega):
                continue
            err = abs(pred - c) * gain * 1000 / omega / omega
            if math.isfinite(err):
                out[v] = max(out.get(v, 0), err)
    return out


def recommend(target, history, budget=2, exclude=()):
    result = {}
    for name, motor in target['steppers'].items():
        key = setup(target, name)
        if key is None:
            continue
        seen = set()
        scores = defaultdict(list)
        for doc in history:
            session = doc['session']
            if (session >= target['session'] or session in seen
                    or name not in doc['steppers'] or setup(doc, name) != key):
                continue
            seen.add(session)
            for v, err in errors(doc['steppers'][name]).items():
                scores[v].append(err)
        speeds = sorted({v for v in motor['speeds'] if positive(v)})
        choices = [dict(speed=v, proxy_um=median(scores[v]), runs=len(scores[v]))
                   for v in speeds[1:-1] if v not in exclude and len(scores[v]) >= 2]
        result[name] = sorted(choices, key=lambda x: (-x['proxy_um'], x['speed']))[:budget]
    return result


def read_history(directory):
    docs = {}
    for path in sorted(directory.glob('calibration-*.json')):
        doc = json.loads(path.read_text(encoding='utf-8'))
        session = doc.get('session')
        if not session or not re.fullmatch(r'\d{8}-\d{6}', session):
            continue
        if session in docs and docs[session] != doc:
            raise ValueError('conflicting records for ' + session)
        if isinstance(doc.get('steppers'), dict):
            docs[session] = doc
    return docs


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--session')
    parser.add_argument('--budget', type=int, default=2, choices=range(1, 9))
    parser.add_argument('--exclude', nargs='+', type=float, default=[],
                        help='speeds already included in the standard comparison')
    args = parser.parse_args()
    try:
        docs = read_history(args.directory)
        session = args.session or max(docs, default=None)
        if session not in docs:
            parser.error('no matching calibration session')
        plan = recommend(docs[session], docs.values(), args.budget, args.exclude)
        print(json.dumps(dict(session=session, diagnostic_only=plan), indent=2,
                         allow_nan=False))
    except (OSError, KeyError, TypeError, ValueError, OverflowError) as e:
        parser.error(str(e))


if __name__ == '__main__':
    main()
