"""Offline proxy for harmonic noise. Hold the measurement order out."""
import argparse
from collections import defaultdict
import csv
import json
import math
from pathlib import Path
import sys
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import raw_lockin as rl


def fold(hz, fs):
    return abs((hz+fs*.5) % fs-fs*.5)


def alias_risk(q, f, fs, window):
    """Can a folded motor order land within two frequency bins?"""
    return any(abs(fold(k*f, fs)-q*f) < 2*window
               for k in range(1, 17) if k*f > fs/2)


def audit(root, *, paired=False):
    for path in sorted(Path(root).glob('raw-*.npz')):
        idx, data = rl.load(path)
        if paired:
            report = path.with_name(path.name[4:]).with_suffix('.json')
            if not path.name.startswith('raw-verify-') or not report.is_file():
                continue
            doc = json.loads(report.read_text())
            if (doc['type'] != 'verify' or doc['session'] != idx['session']
                    or doc['raw']['file'] != path.name or idx['truncated']
                    or len(doc['rows']) != len(data)):
                raise ValueError('incomplete or mismatched report ' + path.name)
        for i, (c, a) in enumerate(zip(idx['cruises'], data)):
            if paired:
                row = doc['rows'][i]
                if (any(row[k] != c[k] for k in ('speed', 'dir', 'stepper'))
                        or any(row[k] != c['tag'][k] for k in ('arm', 'rep'))):
                    raise ValueError('stroke order mismatch in ' + path.name)
                if 'disturbed' in row:
                    continue
            v, p = c['speed'], c['period_mm']
            sel, fs = rl.cruise_part(a['t'], a['pos'].astype(float), v, p)
            if len(sel) < 80:
                continue
            u = np.zeros(a['acc'].shape[1])
            n = min(len(u), len(c['u']))
            u[:n] = c['u'][:n]
            sig = a['acc'][sel] @ (u/np.linalg.norm(u))
            sig -= sig.mean()
            angle = a['theta'][sel]
            f = v / p
            band = rl.sensor_limit(c, fs)
            window = fs / len(sel)

            def read(q):
                return abs(2*np.mean(sig*np.exp(-1j*angle*q)))

            def risk(q):
                return alias_risk(q, f, fs, window)

            broad = [read(q) for q in rl.NOISE_ORDERS if q*f <= band]
            if not broad:
                continue
            for h in (1, 2, 4, 8):
                if h*f > band:
                    continue
                near = [read(h+x) for x in (-.48, -.36, -.24, .24, .36, .48)
                        if (h+x)*f <= band and not risk(h+x)]
                hold = [read(h+x) for x in (-.31, .31)
                        if (h+x)*f <= band and not risk(h+x)]
                if len(near) < 3 or not hold:
                    continue
                rms = lambda x: float(np.sqrt(np.mean(np.square(x))))
                med = float(np.median(near))/math.sqrt(math.log(2))
                trimmed = rms(sorted(near)[:-1])
                estimates = rms(broad), med, trimmed, math.sqrt(rms(broad)*med)
                if paired:
                    z = row.get('z_h', {}).get(str(h))
                    if z and not risk(h):
                        key = (path.name, row['stepper'], row['arm'], row['dir'], v, h)
                        yield key, doc['repeats'], row['rep'], complex(*z), estimates
                else:
                    yield (path.name, i, h, v, int(risk(h)), rms(hold), *estimates)


def repeat_errors(samples):
    """Signed errors vs sample scatter of repeated complex readings, in dB."""
    blocks = defaultdict(dict)
    for key, n, rep, z, estimates in samples:
        block = blocks[key, n]
        if rep in block:
            raise ValueError('duplicate repeat')
        block[rep] = z, estimates
    for (key, n), block in blocks.items():
        if n < 2 or set(block) != set(range(n)):
            continue
        zs, levels = zip(*block.values())
        scatter = float(np.std(zs, ddof=1))
        predicted = np.sqrt(np.mean(np.square(levels), axis=0))
        if scatter > 0 and np.all(predicted > 0):
            yield (*key, n, scatter, *np.log10(predicted/scatter)*20)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root')
    parser.add_argument('--repeats', action='store_true',
                        help='pair raw VERIFY captures with adjacent reports')
    args = parser.parse_args()
    w = csv.writer(sys.stdout)
    if args.repeats:
        w.writerow(('file motor arm dir speed h n scatter broad_db median_db '
                    'trim_db mixed_db').split())
        w.writerows(repeat_errors(audit(args.root, paired=True)))
    else:
        w.writerow('file stroke h speed alias_risk target broad median trim mixed'.split())
        w.writerows(audit(args.root))
