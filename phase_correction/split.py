# Split calibration of a motor group (PHASE_CORRECTION_CALIBRATE SPLIT=1)
#
# A group calibration gives every member the same table, which cancels the
# pair's sum at the angle between the motors it was measured at.  Only the
# part of the error the motors share is independent of that angle; if the
# motors differ, the correction fits less as the angle changes (a power
# cycle, a motor sync, an endstop per motor: issue #35).
#
# Here each member gets its own table, measured at two angles between the
# motors.  For one harmonic h, with the lock-in on the leader's angle and
# the member's angle = leader + D:
#
#   z = a0 + G0 c0 + (a1 + G1 c1) e^(s i h D)
#
# a_m: each motor's own error, G_m: how its correction moves the reading,
# c_m: its correction (all in the motor's own frame), s = +1 the sense in
# which the member's angle shows in the leader's lock-in (fit()).
#
# A member that turns the other way round (opposite dir_pin sense, rel =
# -1: e.g. the two Y motors of a hybrid IDEX) has its angle running
# backwards along the shared travel: member = K - leader, and what stays
# constant in normal motion is the SUM K of the two angles (groups.py:
# kappa), not their difference.  In its own frame the member is a motor
# like any other, its part of the signal is Re[(a1 + G1 c1) e^(i h m)].
# With m = K - leader that is Re[conj(a1 + G1 c1) e^(-i h K) e^(i h l)]:
#
#   z = a0 + G0 c0 + conj(a1 + G1 c1) e^(-s i h K)
#
# The member's part enters conjugated, its correction included (the model
# is linear in conj(c1), not in c1), and it turns with -h K.  Nothing
# else depends on the harmonic: no extra sign for odd or even h, the
# conjugation is the same for H1, H2, H4.  c1 = -a1 / G1 as before, in the
# member's own frame, so its table is again independent of the angle.
# (A mechanical response that is real in time gives the member's rotation
# at -h w the conjugate of its response at +h w; a1 and G1 are fitted, so
# that is in them.)
#
# At one angle a0 and a1 only appear as a sum; between the two
# measurements the member is moved alone by a third of an electrical period
# (or what the harmonics need, shift_steps()), which turns its part by
# about 120 degrees.  Then c_m = -a_m / G_m: each motor cancels its own
# error, whatever the angle between them is later.
#
# Probes: the leader and the member are probed in the same runs with
# sequences that counter-rotate in the model, which keeps both responses
# apart in four runs (like neighbouring harmonics in calibrate.py): the
# member's sequence is the leader's conjugate for rel = +1 and the
# leader's own for rel = -1, where the model conjugates it
# (member_probe()).
#
# No klippy imports; numpy needed.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import cmath
import math

import numpy as np

# shift between the two angles: a fraction of the electrical period, at
# most SHIFT_MAX (0.26 mm on a 0.78 mm period: the gantry is out of square
# by that while the member is shifted), chosen for the harmonics
SHIFT_MIN = 0.15
SHIFT_MAX = 1.0 / 3.0
SHIFT_SPEED = 2.0       # mm/s of the single motor move
SHIFT_ACCEL = 100.0     # mm/s^2
REFINE_MAX = 2          # refine steps (each one run per angle)
# the other sense fits this much better: the model does not hold
SENSE_RATIO = 0.5
# above this condition number the runs do not tell the motors apart
COND_MAX = 50.0


def shift_steps(hs, steps_per_period):
    """Microsteps to move the member: the turn h * shift / period of every
    harmonic as far from a whole turn as possible (|1 - e^(i phi)| is how
    well the two angles tell the motors apart), within SHIFT_MIN..SHIFT_MAX
    of a period.  -> (steps, worst |sin(phi / 2)|)"""
    spp = int(round(steps_per_period))
    lo = max(1, int(math.ceil(SHIFT_MIN * spp)))
    hi = max(lo, int(math.floor(SHIFT_MAX * spp)))
    best = None
    for n in range(hi, lo - 1, -1):     # prefer the larger shift on a tie
        q = min(abs(math.sin(math.pi * h * n / spp)) for h in hs)
        if best is None or q > best[1] + 1e-9:
            best = (n, q)
    return best


def member_probe(c, rel=1):
    """The member's probe correction next to the leader's c: the one whose
    term in the model turns against the leader's."""
    return np.conj(c) if rel > 0 else c


def _turn(h, D, s, rel):
    """How the member's part turns with the angle offset D (delta for
    rel = +1, the sum kappa for rel = -1)."""
    return cmath.exp(rel * s * 1j * h * D)


def _design(runs, h, s, rel=1):
    """Rows [1, e, c0, c1' e] of the model for the unknowns (a0, a1', G0,
    G1'); rel = +1: c1' = c1 and the unknowns are a1, G1; rel = -1: c1' =
    conj(c1) and the unknowns are conj(a1), conj(G1)."""
    X = []
    for D, c0, c1, _ in runs:
        e = _turn(h, D, s, rel)
        X.append([1.0, e, c0, (c1 if rel > 0 else np.conj(c1)) * e])
    return np.array(X, dtype=complex)


def fit(runs, h, rel=1):
    """Fit the model to the runs of one point and harmonic.

    runs: [(D, c0, c1, z)] with the angle offset D (rad; rel = +1: member
    - leader, rel = -1: member + leader, as groups.offset_of), the
    corrections of leader and member and the lock-in z.  Needs runs at two
    angles and probes of both motors.  rel: +1 for a member with the
    leader's dir sense, -1 for one that turns the other way round (the
    model at the top).  The sense s is +1: the C helper shifts sin(h * own
    angle + phase) and the lock-in reads the leader's angle, so a member
    at leader + D shows with e^(+i h D), one at D - leader with e^(-i h
    D).  The other sense is fitted too, as a check: if it fits much
    better, the model does not describe this machine ("mismatch").
    -> {"a": (a0, a1), "G": (G0, G1) in each motor's own frame, "s": 1,
        "rel", "rms": float, "rms_other": float, "mismatch": bool,
        "cond": float (condition number of the design: the two motors
        told apart?)}"""
    z = np.array([r[3] for r in runs], dtype=complex)
    out = {}
    for s in (1, -1):
        X = _design(runs, h, s, rel)
        if X.shape[0] < 4:
            raise ValueError("too few runs: %d" % X.shape[0])
        coef, *_ = np.linalg.lstsq(X, z, rcond=None)
        rms = float(np.sqrt(np.mean(np.abs(z - X @ coef) ** 2)))
        out[s] = (coef, rms, X)
    coef, rms, X = out[1]
    sv = np.linalg.svd(X / np.maximum(np.abs(X).max(axis=0), 1e-30),
                       compute_uv=False)
    own = (lambda x: complex(x)) if rel > 0 else \
        (lambda x: complex(np.conj(x)))
    return {"a": (complex(coef[0]), own(coef[1])),
            "G": (complex(coef[2]), own(coef[3])),
            "s": 1, "rel": 1 if rel > 0 else -1,
            "rms": rms, "rms_other": out[-1][1],
            "mismatch": out[-1][1] < SENSE_RATIO * rms,
            "cond": float(sv[0] / max(sv[-1], 1e-30))}


def predict(f, h, D, c0, c1):
    """The model's reading at angle offset D with corrections c0, c1."""
    a0, a1 = f["a"]
    G0, G1 = f["G"]
    rel = f.get("rel", 1)
    e = _turn(h, D, f["s"], rel)
    part = a1 + G1 * c1
    return a0 + G0 * c0 + (part if rel > 0 else np.conj(part)) * e


def corrections(f):
    """Each motor's own correction: (c0, c1); 0 where G is 0."""
    a0, a1 = f["a"]
    G0, G1 = f["G"]
    return (-a0 / G0 if abs(G0) > 0 else 0j,
            -a1 / G1 if abs(G1) > 0 else 0j)


def refine(f, h, D0, D1, r0, r1, use=(True, True)):
    """Correction step (x0, x1) that cancels the residuals r0 (at D0) and
    r1 (at D1) by the fitted responses:
        r0 + G0 x0 + G1 e0 x1 = 0,  r1 + G0 x0 + G1 e1 x1 = 0
    (rel = -1: conj(G1) and conj(x1) in place of G1 and x1)
    use: which motors may change (a motor left out keeps x = 0, the other
    then takes the least-squares step)."""
    G0, G1 = f["G"]
    rel = f.get("rel", 1)
    e0 = _turn(h, D0, f["s"], rel)
    e1 = _turn(h, D1, f["s"], rel)
    g1 = G1 if rel > 0 else np.conj(G1)
    cols = []
    if use[0]:
        cols.append([G0, G0])
    if use[1]:
        cols.append([g1 * e0, g1 * e1])
    if not cols:
        return 0j, 0j
    A = np.array(cols, dtype=complex).T
    x, *_ = np.linalg.lstsq(A, -np.array([r0, r1], dtype=complex),
                            rcond=None)
    x = list(x)
    x0 = x.pop(0) if use[0] else 0j
    x1 = x.pop(0) if use[1] else 0j
    return x0, (x1 if rel > 0 else complex(np.conj(x1)))
