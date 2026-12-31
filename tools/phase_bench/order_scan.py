"""Offline screening of steady RAW strokes. No calibration decisions."""
import argparse
import csv
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import raw_lockin as raw

ORDERS = (.25, .5, .75, 1, 1.5, 2, 2.5, 3, 3.5, 4, 5, 5.5, 6, 7.5, 8, 10, 12)


def spectrum(t, a, limit_hz=np.inf):
    """Hann one-sided acceleration PSD on a uniform clock. Exclude dropouts."""
    dt = np.diff(t)
    if (len(t) < 40 or not np.isfinite(t).all() or not np.isfinite(a).all()
            or np.min(dt) <= 0 or np.max(dt) > 1.5 * np.median(dt)):
        raise ValueError("invalid or discontinuous samples")
    n = len(t)
    fs = (n-1) / (t[-1]-t[0])
    x = np.interp(np.linspace(t[0], t[-1], n), t, a)
    w = np.hanning(n)
    size = 1 << (4*n-1).bit_length()
    f = np.fft.rfftfreq(size, 1/fs)
    power = abs(np.fft.rfft(w*(x-x.mean()), size))**2 * 2/(fs * (w @ w))
    stop = np.searchsorted(f, min(fs * raw.FMAX_FRACTION, limit_hz), side="right")
    power[0] *= .5
    return f[:stop], power[:stop], fs/n


def features(c, data, step=None):
    """Return along-motion features, frequencies, PSD and electrical frequency."""
    v, period = c["speed"], c["period_mm"]
    t, pos = data["t"], data["pos"].astype(float)
    if not (v > 0 and period > 0 and np.isfinite(pos).all()
            and len(t) >= 40 and np.all(np.diff(t) > 0)):
        raise ValueError("invalid cruise")
    if step:
        pos = (pos/step).round()*step
    idx, _ = raw.cruise_part(t, pos, v, period)
    if len(idx) < 40:
        raise ValueError("short cruise")
    dt = np.diff(t[idx[0]:idx[-1]+1])
    if np.max(dt) > 1.5 * np.median(dt):
        raise ValueError("gap within cruise")
    idx = max(np.split(idx, np.flatnonzero(np.diff(idx) != 1)+1), key=len)
    u = np.zeros(3)
    u[:len(c["u"])] = c["u"]
    if not np.linalg.norm(u):
        raise ValueError("missing direction")
    a = data["acc"][idx].astype(float) @ (u/np.linalg.norm(u))
    f, p, resolution = spectrum(t[idx], a, c.get("limit_hz", np.inf))
    if len(f) < 2:
        raise ValueError("invalid frequency limit")
    fe = v/period
    th = data["theta"][idx]
    if not np.isfinite(th).all():
        raise ValueError("invalid angle")
    w = np.hanning(len(a))
    x = (a - a.mean()) * (2*w / w.sum())
    r = dict(bin_hz=resolution, limit_hz=f[-1])
    band = (f >= 270) & (f <= 340)
    if f[-1] >= 340:
        r["band_rms"] = np.sqrt(p[band].sum()*f[1])
        r["peak_hz"] = f[band][p[band].argmax()]
    for h in ORDERS:
        freq = fe*h
        if not 6*resolution <= freq <= f[-1]:
            continue
        r["H%g" % h] = abs(x @ np.exp(-1j*h*th))
        # Line prominence against nearby bins. Stay within half the
        # shortest gap in the order grid, away from the Hann main lobe.
        width = .12*fe
        if width < 4*resolution or freq+width > f[-1]:
            continue
        offsets = np.linspace(2.5*resolution, width, 16)
        ref = np.median(np.interp(freq + np.r_[-offsets, offsets], f, p))
        peak = np.interp(freq, f, p)
        if ref > 0 and peak > 0:
            r["prom%g" % h] = 10*np.log10(peak/ref)
    return r, f, p, fe


def scan(path):
    index, data = raw.load(path)
    steps = index["meta"].get("steppers", {})
    for i, (c, d) in enumerate(zip(index["cruises"], data)):
        tag = c["tag"]
        rec = dict(session=index["session"], stroke=i, kind=index["type"],
                   motor=c["stepper"], speed=c["speed"], direction=c["dir"],
                   arm=tag.get("arm", ""), rep=tag.get("rep", ""))
        try:
            values, f, p, fe = features(c, d, steps.get(c["stepper"], {}).get("step_dist"))
        except ValueError as exc:
            yield dict(rec, excluded=str(exc)), None
            continue
        yield dict(rec, **values), (f, p, fe)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("raw", nargs="+", type=Path)
    args = parser.parse_args()
    rows = [r for path in args.raw for r, _ in scan(path)]
    writer = csv.DictWriter(sys.stdout, list(dict.fromkeys(k for r in rows for k in r)))
    writer.writeheader()
    writer.writerows(rows)


if __name__ == "__main__":
    main()
