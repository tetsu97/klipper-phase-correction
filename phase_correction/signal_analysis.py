# Offline and live analysis of accelerometer samples. No Klipper dependencies.
# This file may be distributed under the terms of the GNU GPLv3 license.
import math

import numpy as np

# noise floor of the lock-in: the same demodulation at orders between the
# motor harmonics, where the motor itself puts nothing
NOISE_ORDERS = (1.5, 2.5, 3.5, 5.5, 7.5)

# Harmonics below this frequency are read with a linear detrend and a Hann
# window: with only 20-40 cycles in a cruise, slow motion of the toolhead
# (start transient, frame sway) leaks into a rectangular lock-in.  Replayed
# on raw strokes (black2): H1 at 20 / 30 mm/s (25 / 38 Hz) scatters 3.5x /
# 1.8x less between the two halves of a cruise; above ~45 Hz the window
# only costs noise bandwidth.  The noise estimate stays rectangular (the
# gates stay conservative).
WINDOW_BELOW_HZ = 45.0

# axes check: the motor error moves the toolhead along the motor's direction,
# so its harmonics show up mostly along it.  Much more of them across that
# direction, or in Z, points to a wrong axes_map of the accelerometer
# Ratios of the displacement over all usable strokes (RSS, so the strong
# low-speed strokes count most).  On the test printer every correct map gave
# at most 0.92, every one of the 40 wrong maps that matter at least 1.62 on
# one motor
AXES_ACROSS_WARN = 1.5   # across/along ratio that warns
AXES_Z_WARN = 1.5        # z/along ratio that warns
AXES_SNR = 3.0           # a point counts when a direction stands above noise
AXES_MIN_POINTS = 3


def response_axis(d, G, u):
    """Unit vector (complex, 3 axes) to read a harmonic along: the direction
    the probes moved the accelerometer (G = response per rad of correction,
    3 axes), phased so the projected G keeps the phase it has along the
    motor direction u (continuity with the 1-axis reports).  None if the
    probes did not move it."""
    G = np.asarray(G, dtype=complex)
    n = float(np.linalg.norm(G))
    if n <= 0.0:
        return None
    uu = np.zeros(3)
    uu[:len(u)] = u
    nu = float(np.linalg.norm(uu))
    along = complex(np.dot(uu / nu, G)) if nu > 0 else 0j
    rot = along / abs(along) if abs(along) > 0 else 1.0
    return G / n * np.conj(rot)


def project(z, e):
    """A 3-axis lock-in value read along the unit vector e."""
    return complex(np.vdot(e, z))


def fit_line(xs, zs):
    """Least squares z = a + G*x over probe offsets x (real or complex),
    complex z: (a, G, rms residual)."""
    A = np.array([[1.0, x] for x in xs], dtype=complex)
    b = np.array(zs, dtype=complex)
    (a, G), *_ = np.linalg.lstsq(A, b, rcond=None)
    rms = float(np.sqrt(np.mean(np.abs(b - A @ np.array([a, G])) ** 2)))
    return a, G, rms


def sample_gap(t, lo, hi):
    """Largest gap between accelerometer samples in [lo, hi] against the
    usual sample interval -> (gap s, median s)."""
    t = np.asarray(t)
    s = t[(t >= lo) & (t <= hi)]
    if len(s) < 3:
        return 0.0, 0.0
    d = np.diff(s)
    return float(d.max()), float(np.median(d))


def detrend(a):
    """Samples (n, or n x 3) minus their straight-line fit: the offset
    (gravity on Z: ~9.8 m/s^2) leaks into a lock-in over a non-integer
    number of periods; on raw black2 strokes it was 2/3 of the Z harmonic
    value (median) above 45 Hz, 8x the half-to-half scatter (audit #19).
    Along the motor's direction it changes the values by ~0.1 noise."""
    a = np.asarray(a, dtype=float)
    if len(a) < 3:
        return a
    # Uniform sample indices, centred so the intercept is the mean.
    # Solve the two orthogonal terms directly without starting BLAS
    # workers for a two-column least-squares problem on every stroke.
    n = len(a)
    x = np.arange(n, dtype=float) - 0.5 * (n - 1)
    y = a - a.mean(axis=0)
    xx = n * (n * n - 1) / 12.0
    slope = np.einsum("i,i...->...", x, y) / xx
    y -= (x[:, None] if a.ndim == 2 else x) * slope
    return y


def harmonic_lockin(a, theta, hs, fe):
    """{h: complex lock-in amplitude} of the samples a (n, or n x 3) at the
    electrical angle theta, detrended; harmonics below WINDOW_BELOW_HZ also
    Hann weighted (unit mean, so the amplitude scale is unchanged)."""
    return _harmonics(detrend(a), theta, hs, fe)


def _demodulate(ad, e):
    """Project XYZ without allocating an N by 3 complex product."""
    if ad.ndim == 2:
        return (2.0 / len(ad)) * np.einsum("i,ij->j", e, ad)
    return 2.0 * np.mean(ad * e)


def _harmonics(ad, theta, hs, fe):
    """Harmonics of an already detrended channel or XYZ array."""
    w = None
    out = {}
    for h in hs:
        e = np.exp(-1j * h * theta)
        if h * fe < WINDOW_BELOW_HZ and len(ad) > 2:
            if w is None:
                w = np.hanning(len(ad) + 2)[1:-1]
                w = w / w.mean()
            e = w * e
        out[h] = _demodulate(ad, e)
    return out


def displacement_um(z, h, v, period):
    f = h * v / period
    return 1000.0 * abs(z) / (2 * math.pi * f) ** 2


def project_xyz(xyz, direction):
    """Project a stroke onto one axis, including Z for delta and CoreXZ.

    A tall matrix with just three columns can start several BLAS workers
    for each stroke on a Pi. Contract the rows directly instead.
    """
    return np.einsum("ij,j->i", xyz, direction)


def axes_lockin(xyz, theta, u, harmonics, v, period, fmax):
    """The measurable motor harmonics in three directions: along the
    toolhead motion of the motor, across it in the XY plane, and Z (for delta
    and CoreXZ this last direction is perpendicular to both others).
    -> {"along", "across", "z": displacement RSS over the harmonics [um],
    "<dir>_noise": the same at the in-between orders}"""
    e = np.zeros(3)
    e[:len(u)] = u
    e = e / np.linalg.norm(e)
    side = np.array([-e[1], e[0], 0.0]) / math.hypot(e[0], e[1])
    xyz = np.asarray(xyz, dtype=float)
    dirs = (("along", project_xyz(xyz, e)), ("across", project_xyz(xyz, side)),
            ("z", project_xyz(xyz, np.cross(e, side))))
    fe = v / period
    hs = [h for h in harmonics if h * fe <= fmax]
    qs = [q for q in NOISE_ORDERS if q * fe <= fmax]
    # All projections use the same phase. Keep just one vector at a time.
    signals = [a - np.mean(a) for _, a in dirs]

    def powers(orders):
        for order in orders:
            e = np.exp(-1j * order * theta)
            yield [displacement_um(2.0 * np.mean(a * e), order, v, period)
                   ** 2 for a in signals]

    hp, qp = list(powers(hs)), list(powers(qs))
    out = {}
    for i, (name, _) in enumerate(dirs):
        out[name] = float(math.sqrt(sum(row[i] for row in hp)))
        out[name + "_noise"] = float(math.sqrt(
            len(hs) * np.mean([row[i] for row in qp]))) if qs else 0.0
    return out


def axes_verdict(points):
    """Summary of axes_lockin() points of uncorrected strokes of one motor,
    None with too few usable points.  "warn": the directions that point to
    a wrong axes_map ("across", "z")."""
    use = [p for p in points
           if any(p[k] > AXES_SNR * p[k + "_noise"]
                  for k in ("along", "across", "z"))]
    if len(use) < AXES_MIN_POINTS:
        return None

    def rms(k):
        return float(math.sqrt(sum(p[k] ** 2 for p in use) / len(use)))
    along = max(rms("along"), 1e-9)
    r_across, r_z = rms("across") / along, rms("z") / along
    warn = [k for k, r, lim in (("across", r_across, AXES_ACROSS_WARN),
                                ("z", r_z, AXES_Z_WARN)) if r > lim]
    return {"points": len(use),
            "along_um": round(rms("along"), 4),
            "across_um": round(rms("across"), 4),
            "z_um": round(rms("z"), 4),
            "across_ratio": round(r_across, 3), "z_ratio": round(r_z, 3),
            "warn": warn}


def steady_samples(velocity, speed):
    """Samples within 2% of the target speed in either direction."""
    return np.flatnonzero(np.abs(np.abs(velocity) - speed) < 0.02 * speed)


def lockin(samples, theta, hs, fe, fmax, per_axis=False):
    """Harmonics and RMS noise for one channel or an N by 3 XYZ array."""
    ad = detrend(samples)
    out = _harmonics(ad, theta, hs, fe)
    if ad.ndim == 1:
        noise = [abs(2.0 * np.mean(ad * np.exp(-1j * q * theta)))
                 for q in NOISE_ORDERS if q * fe <= fmax] or [0.0]
        return out, float(np.sqrt(np.mean(np.square(noise))))
    noise = [np.abs(_demodulate(ad, np.exp(-1j * q * theta))) ** 2
        for q in NOISE_ORDERS if q * fe <= fmax] or [np.zeros(3)]
    sig = np.sqrt(np.mean(noise, axis=0))
    return out, sig if per_axis else float(np.sqrt(np.mean(sig ** 2)))
