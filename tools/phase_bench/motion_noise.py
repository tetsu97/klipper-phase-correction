"""Offline proxy for harmonic noise. Hold the measurement order out."""
import csv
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


def audit(root):
    for path in sorted(Path(root).glob('raw-*.npz')):
        idx, data = rl.load(path)
        for i, (c, a) in enumerate(zip(idx['cruises'], data)):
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
            band = .375*fs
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
                yield (path.name, i, h, v, int(risk(h)), rms(hold), rms(broad),
                       med, trimmed, math.sqrt(rms(broad)*med))


if __name__ == '__main__':
    w = csv.writer(sys.stdout)
    w.writerow('file stroke h speed alias_risk target broad median trim mixed'.split())
    w.writerows(audit(sys.argv[1]))
