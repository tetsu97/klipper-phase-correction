# Trinamic microstep table (MSLUT) encoder / decoder (TMC5160 / TMC2160 /
# TMC2130 / TMC2240).  Used by the "lut:" verification arm and by the
# offline tool tools/mslut.py.
#
# The driver stores one quarter of the coil current wave as 256 entries
# Q[0..255] (the hardware convention; TMC2130 Rev 1.16 p.32, AN-026):
#   Q[0] = START_SIN, Q[k] = Q[k-1] + delta_k for k = 1..255, where
#   delta_k = base(W of the segment containing k) + bit k of MSLUT0..7
#   base: W=0 -> -1, 1 -> 0, 2 -> +1, 3 -> +2; segments [0,X1), [X1,X2),
#   [X2,X3), [X3,256) use W0..W3.
# At MSCNT m (0..255) the sine coil reads Q[m], at 256..511 Q[511-m], and
# the negative half wave is -Q-1; the cosine coil reads position m+256, so
# START_SIN90 must equal Q[255].  The wave is symmetric about half a
# microstep: Q[k] + 0.5 ~ 248*sin((k+0.5)*2*pi/1024), the power-on table is
# round(248*sin((k+0.5)*2*pi/1024)) - 1 (peak 247 = START_SIN90).  Checked
# against MSCURACT reads on a TMC5160 with a custom table.
# Bit 0 is not needed inside the quarter; it is kept as the step from the
# mirrored value -1-START_SIN to START_SIN (the default table does so).
#
# Here a table is 257 values y[j] = Q[j-1] with y[0] = -1-START_SIN, so the
# 256 deltas y[j+1]-y[j] map one to one onto the 256 bits; y[j] sits at the
# angle (j-0.5)*2*pi/1024.  Because of the mirror symmetry the table can
# only carry an angle offset delta(theta) = sum eps_h*sin(h*theta) with
# h = 4, 8, ... (sine phase only); theta is the wave's own angle, half a
# microstep (3 mrad, absorbed by the calibration) from 2*pi*MSCNT/1024.
#
# A correction is added to the decoded default table, not regenerated.
# 1 LSB of the table is ~4 mrad of electrical angle near the zero crossing.
# No klippy imports: this file is also loaded stand-alone by tools/.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math

DEFAULT = {
    "mslut0": 0xAAAAB554, "mslut1": 0x4A9554AA, "mslut2": 0x24492929,
    "mslut3": 0x10104222, "mslut4": 0xFBFFFFFF, "mslut5": 0xB5BB777D,
    "mslut6": 0x49295556, "mslut7": 0x00404222, "w0": 2, "w1": 1, "w2": 1,
    "w3": 1, "x1": 128, "x2": 255, "x3": 255, "start_sin": 0,
    "start_sin90": 247}
AMP = 248
LUT_HARMONICS = (4, 8)
LUT_MAX = 0.05     # rad, largest static offset written or proposed
LUT_FIELDS = tuple("mslut%d" % i for i in range(8)) + (
    "w0", "w1", "w2", "w3", "x1", "x2", "x3", "start_sin", "start_sin90")


def _seg(k, x):
    return 0 if k < x[0] else 1 if k < x[1] else 2 if k < x[2] else 3


def _bits(f):
    bits = []
    for i in range(8):
        word = f["mslut%d" % i]
        bits += [(word >> b) & 1 for b in range(32)]
    return bits


def decode(f):
    """257 values y: y[0] = -1-START_SIN (the mirrored value before entry
    0), y[k+1] = hardware entry Q[k]."""
    bits = _bits(f)
    x = (f["x1"], f["x2"], f["x3"])
    y = [-1 - f["start_sin"], f["start_sin"]]
    for k in range(1, 256):
        y.append(y[-1] + (f["w%d" % _seg(k, x)] - 1) + bits[k])
    return y


def problems(f):
    """What makes a table inconsistent (empty list = fine): START_SIN90
    not the last entry (the cosine coil would start off the wave), bit 0
    not the step from the mirrored value."""
    y = decode(f)
    out = []
    if y[256] != f["start_sin90"]:
        out.append("START_SIN90 %d, table ends at %d" % (f["start_sin90"],
                                                          y[256]))
    d0 = (f["w%d" % _seg(0, (f["x1"], f["x2"], f["x3"]))] - 1) \
        + _bits(f)[0]
    if d0 != y[1] - y[0]:
        out.append("bit 0 is not the step across zero")
    return out


def current(f, mscnt):
    """(sine coil, cosine coil) the driver sets at MSCNT, as MSCURACT
    reads them (offset_sin90 = 0)."""
    y = decode(f)

    def coil(m):
        m %= 1024
        neg, m = m >= 512, m % 512
        q = y[(m if m < 256 else 511 - m) + 1]
        return -q - 1 if neg else q
    return coil(mscnt), coil(mscnt + 256)


def encode(y):
    """Fields for 257 integer values in decode()'s layout (deltas must fit
    4 segments of {b, b+1}, b in -1..2; y[0] = -1-y[1]).  START_SIN90 is
    the last entry.  Raises ValueError otherwise."""
    if y[0] != -1 - y[1]:
        raise ValueError("y[0] must be -1-START_SIN")
    d = [y[k + 1] - y[k] for k in range(256)]
    segs = []          # (start, base)
    k = 0
    while k < 256:
        lo = hi = d[k]
        j = k
        while j < 256 and max(hi, d[j]) - min(lo, d[j]) <= 1:
            lo, hi = min(lo, d[j]), max(hi, d[j])
            j += 1
        base = lo if hi > lo else min(max(lo, -1), 2)
        if not -1 <= base <= 2 or hi > base + 1:
            raise ValueError("delta out of range at %d" % k)
        segs.append((k, base))
        k = j
    if len(segs) > 4:
        raise ValueError("needs %d segments (max 4)" % len(segs))
    while len(segs) < 4:
        segs.append((255, segs[-1][1]))
    f = {"start_sin": y[1], "start_sin90": y[256]}
    for i, (s, b) in enumerate(segs):
        f["w%d" % i] = b + 1
        if i:
            f["x%d" % i] = s
    words = [0] * 8
    xs = [f["x1"], f["x2"], f["x3"]]
    for k in range(256):
        seg = 0 if k < xs[0] else 1 if k < xs[1] else 2 if k < xs[2] else 3
        bit = d[k] - (f["w%d" % seg] - 1)
        if bit not in (0, 1):
            raise ValueError("bit %d at %d" % (bit, k))
        words[k // 32] |= bit << (k % 32)
    for i in range(8):
        f["mslut%d" % i] = words[i]
    return f


def _theta(j):
    """The wave's own angle at y[j] (= hardware entry j-1)."""
    return math.pi / 2 * (j - 0.5) / 256.0


def _angle(j, eps):
    """Electrical angle at y[j] with the offset sum eps_h*sin(h*theta)
    applied."""
    th = _theta(j)
    return th + sum(e * math.sin(h * th) for h, e in eps.items())


def target(eps=None):
    """The power-on rule round(AMP*sin(angle)) - 1 at the 256 entries, with
    an angle offset; decode()'s layout."""
    q = [int(round(AMP * math.sin(_angle(j, eps or {})))) - 1
         for j in range(1, 257)]
    return [-1 - q[0]] + q


def from_default_real(eps):
    """The Klipper default table plus only the change an angle offset
    makes (regenerating the sine from scratch would already differ from the
    default by +-1 LSB = ~4 mrad, as much as the correction itself)."""
    y = [v + AMP * (math.sin(_angle(j, eps)) - math.sin(_angle(j, {})))
         for j, v in enumerate(decode(DEFAULT))]
    y[0] = -1 - y[1]
    return y


def from_default(eps):
    """from_default_real() rounded to whole LSB."""
    y = [int(round(x)) for x in from_default_real(eps)]
    y[0] = -1 - y[1]
    return y


def monotone_fix(y):
    """Keep deltas within -1..3 by clamping (the target rarely needs it)."""
    out = [y[0]]
    for v in y[1:]:
        out.append(min(max(v, out[-1] - 1), out[-1] + 3))
    return out


def fit(target_real, eps=None):
    """Best effort table for a real-valued target (257 values): segments
    from the smooth slope of the ideal wave (eps = its angle offset), then
    each entry tracks the target with the deltas its segment allows.
    Returns (fields, values, max error LSB)."""
    ideal = [AMP * math.sin(_angle(k, eps or {})) for k in range(257)]
    slope = [ideal[k + 1] - ideal[k] for k in range(256)]
    segs, k = [], 0
    while k < 256:
        lo = hi = slope[k]
        j = k
        while j < 256 and max(hi, slope[j]) - math.floor(
                min(lo, slope[j])) <= 1.0:
            lo, hi = min(lo, slope[j]), max(hi, slope[j])
            j += 1
        segs.append((k, min(max(math.floor(lo), -1), 2)))
        k = j
    while len(segs) > 4:       # merge the shortest segment into a neighbour
        lens = [(segs[i + 1][0] if i + 1 < len(segs) else 256) - segs[i][0]
                for i in range(len(segs))]
        i = lens.index(min(lens))
        j = i - 1 if i > 0 else i + 1
        keep = segs[min(i, j)]
        segs[min(i, j)] = (keep[0], min(segs[i][1], segs[j][1]))
        del segs[max(i, j)]
    bounds = [s for s, _ in segs] + [256]
    y1 = int(round(target_real[1]))
    y = [-1 - y1, y1]
    for i, (s0, b) in enumerate(segs):
        for k in range(max(s0, 1), bounds[i + 1]):
            want = target_real[k + 1] - y[-1]
            y.append(y[-1] + min(max(int(round(want)), b), b + 1))
    f = encode(y)
    err = max(abs(a - b) for a, b in zip(y, target_real))
    return f, y, err


# START_SIN / START_SIN90 are where the driver's current accumulator
# starts at MSCNT 0; it then only adds the table's steps.  A seed moved by
# n LSB therefore puts a DC offset of n LSB on that coil over the whole
# period (black2 TMC5160, MSCURACT over a period at 249 / 245 / START_SIN 2,
# 2026-12-07): ~4 mrad of H1 per LSB, not an amplitude change.  Seed
# offsets are experimental (lut: verification arms only).
SEEDS = {"sin": "start_sin", "sin90": "start_sin90"}
SEED_MAX = 8


def split_seeds(eps):
    """{h: rad, 'sin'/'sin90': LSB} -> ({h: rad}, {field: LSB})."""
    harm = dict((h, e) for h, e in eps.items() if h not in SEEDS)
    seeds = dict((SEEDS[k], int(v)) for k, v in eps.items() if k in SEEDS)
    return harm, seeds


def with_seeds(f, seeds):
    """Fields with START_SIN / START_SIN90 moved by {field: LSB}."""
    out = dict(f)
    for field, d in seeds.items():
        if abs(d) > SEED_MAX:
            raise ValueError("%s %+d: at most +-%d" % (field, d, SEED_MAX))
        out[field] = f[field] + d
        if not 0 <= out[field] <= 255:
            raise ValueError("%s %d: out of 0..255" % (field, out[field]))
    return out


def config_lines(f):
    return ["driver_%s: %d" % (k.upper(), f[k]) for k in LUT_FIELDS]


TABLE_TOL = 0.004       # rad: largest accepted error of a written table


def table(eps):
    """Driver fields for an angle offset {h: eps_rad}: (fields, note)."""
    for h, e in eps.items():
        if h not in LUT_HARMONICS:
            raise ValueError("H%d: the table can only carry H%s" % (
                h, "/H".join(str(x) for x in LUT_HARMONICS)))
        if not abs(e) <= LUT_MAX + 1e-9:
            raise ValueError("H%d %+.1f mrad: over the %.0f mrad limit" % (
                h, 1000 * e, 1000 * LUT_MAX))
    if not any(eps.values()):
        return dict((k, DEFAULT[k]) for k in LUT_FIELDS), "default"
    try:
        y = monotone_fix(from_default(eps))
        f = encode(y)
        note = "exact"
    except ValueError:
        f, y, err = fit(from_default_real(eps), eps=eps)
        note = "approximated, max error %.1f LSB" % err
    if decode(f) != y or problems(f):
        raise ValueError("encoder round trip failed")
    # the fit can land far off for some H4+H8 pairs inside the limit (one
    # in ~50 random pairs, up to ~70 mrad); an exact encoding stays within
    # ~3 mrad of the request (rounding)
    got = achieved(f, harmonics=tuple(sorted(eps)))
    off = dict((h, got[h][0] - e) for h, e in eps.items())
    if any(abs(d) > TABLE_TOL for d in off.values()):
        raise ValueError("%s: the table cannot carry this combination "
                         "(%s); use smaller offsets" % (
                             " + ".join("H%d %+.1f mrad" % (h, 1000 * e)
                                        for h, e in sorted(eps.items())),
                             ", ".join("H%d gets %+.1f" % (
                                 h, 1000 * got[h][0])
                                 for h in sorted(off))))
    return f, note


def achieved(f, harmonics=LUT_HARMONICS):
    """Angle offset the table really produces: {h: (sin, cos) rad}, the
    Fourier components of atan2(sine coil, cosine coil) - theta over a
    quarter (the rest follows by symmetry; both coils measured from the
    wave's centre -0.5 LSB).  Rounding to whole LSB makes this differ from
    the requested eps."""
    y = decode(f)
    n = 256
    acc = dict((h, [0.0, 0.0]) for h in harmonics)
    for k in range(n):
        th = _theta(k + 1)
        a = y[k + 1] + 0.5                           # sine coil, entry k
        b = y[n - k] + 0.5                           # cosine: entry 255-k
        d = math.atan2(a, b) - th
        for h in harmonics:
            acc[h][0] += d * math.sin(h * th)
            acc[h][1] += d * math.cos(h * th)
    return dict((h, (2.0 * s / n, 2.0 * c / n)) for h, (s, c) in acc.items())
