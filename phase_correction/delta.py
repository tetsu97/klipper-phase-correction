# Linear delta printers: how one tower motor is measured on its own.
#
# The correction itself (phase_sk.c) works per motor on the carriage
# position and needs nothing special here.  Only the measuring moves do: a
# straight toolhead move turns all three motors, at speeds that change along
# the way.  With two carriages held still and the third one running at a
# constant speed, the toolhead follows an arc instead (around the line
# through the two held carriages' joints): sideways towards / away from the
# moving tower and up / down with it.
#
# The arc is sent as short straight toolhead moves, so the position stays
# known, the kinematics check every move and the input shaper works as in a
# print. The ideal arc fixes the other two carriage heights. The chord
# error scales with the square of the segment length. Input shaping can
# also move these carriages, especially on the ramps (tests/delta_sim.py).
#
# No klippy imports: unit-tested offline.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math

import numpy as np

GRID = 1.0             # mm of carriage travel between checked arc points
REACH_MAX = 400.0      # mm of carriage travel looked at to either side
Z_CLEAR = 10.0         # mm the nozzle keeps above the bed on the whole arc
SEG_MIN = 0.1          # mm of carriage travel per straight piece
SEG_RANGE = 2.5        # longest piece tried / shortest one
SEG_STEPS = 300        # lengths tried between them
SEG_RATE = 500.0       # pieces per second at most (host load)
# part of the acceleration the change of direction along the arc may use
CENTRIPETAL = 0.5


def is_delta(kin):
    """A linear delta (Klipper / Kalico kinematics/delta.py).  Not the
    rotary delta or the deltesian, whose motors do not move along a tower
    in the same way."""
    return type(kin).__name__ == "DeltaKinematics" \
        and hasattr(kin, "calc_position") and hasattr(kin, "rails")


class Arc:
    """The toolhead positions while the tower of stepper 'name' moves and
    the others hold: at(s) for s mm of carriage travel from 'center'."""

    def __init__(self, kin, name, center):
        self.kin = kin
        self.heights = {}
        self._paths = {}
        self.rail = None
        for rail in kin.rails:
            steppers = rail.get_steppers()
            key = rail.get_name()
            self.heights[key] = steppers[0].calc_position_from_coord(
                [float(x) for x in center[:3]])
            if any(s.get_name() == name for s in steppers):
                self.rail = key
        if self.rail is None:
            raise ValueError("%s is not a motion stepper" % name)

    def at(self, s):
        """Toolhead (x, y, z), ValueError where the arms do not reach."""
        h = dict(self.heights)
        h[self.rail] += float(s)
        p = self.kin.calc_position(h)
        if not all(math.isfinite(float(x)) for x in p[:3]):
            raise ValueError("outside the arms' reach")
        return np.array([float(x) for x in p[:3]])

    def stroke_path(self, s0, s1, v, period, orders):
        """One recent path per direction on this measurement's fixed arc.

        A partial last segment makes the return path different. Cache
        geometry only. Every point still passes through manual_move.
        """
        direction = s1 > s0
        key = (s0, s1, v, period, tuple(orders))
        cached = self._paths.get(direction)
        if cached is not None and cached[0] == key:
            return cached[1]
        path = pieces(self, s0, s1, segment(v, period, key[-1]))
        if len(path) <= 1024:
            self._paths[direction] = (key, path)
        return path

    def tangent(self, s=0.0, d=0.01):
        """Toolhead displacement (x, y, z) per mm of carriage travel."""
        return (self.at(s + d) - self.at(s - d)) / (2.0 * d)


class Reach:
    """Where on the arc around its centre a stroke may run, and how fast.

    limits: fn(start, end) -> (speed, accel) the kinematics allow for a
    toolhead move, raising if it is out of range (Runner.move_limits)."""

    def __init__(self, arc, radius, z_lo, z_hi, limits):
        self.arc = arc
        self.half = 0.0
        self.why = "the build volume"
        c = arc.at(0.0)
        self.points = [(0.0, float(np.linalg.norm(arc.tangent())),
                        float("inf"), float("inf"))]
        last = {1: c, -1: c}
        n = 1
        while n * GRID <= REACH_MAX:
            rows = []
            for side in (1, -1):
                s = side * n * GRID
                try:
                    p = arc.at(s)
                    t = arc.tangent(s)
                except ValueError:
                    self.why = "the arms' reach"
                    return
                if math.hypot(p[0], p[1]) > radius:
                    self.why = "the print radius"
                    return
                if p[2] < z_lo:
                    self.why = "the clearance above the bed"
                    return
                if p[2] > z_hi:
                    self.why = "the build height"
                    return
                a, b = last[side], p
                try:
                    v, acc = limits(a, b)
                except Exception:
                    return
                j = float(np.linalg.norm(t))
                # the turn of the path: radius of the arc from the change
                # of direction over one grid step
                t0 = arc.tangent(s - side * GRID)
                cos = float(np.dot(t, t0)) / (j * float(np.linalg.norm(t0)))
                turn = math.acos(max(-1.0, min(1.0, cos)))
                if turn > 1e-9:
                    r = float(np.linalg.norm(b - a)) / turn
                    v = min(v, math.sqrt(CENTRIPETAL * acc * r))
                rows.append((j, v, acc))
                last[side] = p
            self.points.append((n * GRID,
                                max(r[0] for r in rows),
                                min(r[1] for r in rows),
                                min(r[2] for r in rows)))
            self.half = n * GRID
            n += 1

    def ratio(self, half):
        """Largest toolhead mm per carriage mm within +-half."""
        return max(j for s, j, _, _ in self.points if s <= half + GRID)

    def speed(self):
        """Toolhead speed allowed next to the centre."""
        return self.points[1][2] if len(self.points) > 1 else 0.0

    def accel(self):
        """Toolhead acceleration allowed on the whole arc."""
        return min(a for _, _, _, a in self.points)

    def room(self, v, max_speed):
        """Carriage travel to either side of the centre within which the
        toolhead may follow a carriage at v mm/s."""
        half = 0.0
        for s, j, vlim, _ in self.points:
            if v * j > min(max_speed, vlim) + 1e-6:
                break
            half = s
        return min(half, self.half)


def depth(kin, names, center, radius, span=REACH_MAX):
    """(mm below, mm above) the centre height that arcs of up to +-span of
    carriage travel of these motors reach inside the print radius."""
    down = up = 0.0
    for n in names:
        arc = Arc(kin, n, center)
        z0 = arc.at(0.0)[2]
        for i in range(1, int(span / GRID) + 1):
            try:
                ps = [arc.at(s * i * GRID) for s in (1, -1)]
            except ValueError:
                break
            if any(math.hypot(p[0], p[1]) > radius for p in ps):
                break
            for p in ps:
                down = max(down, float(z0 - p[2]))
                up = max(up, float(p[2] - z0))
    return down, up


def pick_z(base, z_lo, z_hi, down, up):
    """Measuring height: base (the probe point's Z or the default), raised
    so that the arcs clear the bed; in the middle of what is there when the
    printer is too low for them (the strokes get shorter then)."""
    lo, hi = z_lo + down, z_hi - up
    if lo > hi:
        return min(max((lo + hi) / 2.0, z_lo), z_hi)
    return min(max(base, lo), hi)


def segment(v, period, orders):
    """Carriage mm per straight piece for a stroke at v.

    Every joint of two pieces is a small sideways jerk (v^2 / R on average),
    repeated period / segment times per electrical period: a comb in the
    acceleration, about as strong at its multiples.  The length is chosen so
    that the comb stays as far as possible from the orders the lock-in reads
    (the measurable harmonics and the orders its noise is taken from)."""
    lo = max(SEG_MIN, v / SEG_RATE)
    best, out = -1.0, lo
    for i in range(SEG_STEPS + 1):
        seg = lo * (1.0 + (SEG_RANGE - 1.0) * i / SEG_STEPS)
        q = period / seg
        score = min([abs(max(1, round(o / q)) * q - o) for o in orders]
                    or [0.0])
        if score > best + 1e-9:
            best, out = score, seg
    return out


def pieces(arc, s0, s1, seg):
    """[(toolhead position, toolhead mm, carriage mm)] of a stroke from s0
    to s1 in pieces of exactly seg (the last one takes the rest)."""
    span = abs(s1 - s0)
    sgn = 1.0 if s1 >= s0 else -1.0
    n = max(1, int(math.ceil(span / seg - 1e-6)))
    out, prev = [], arc.at(s0)
    for i in range(1, n + 1):
        d0, d1 = (i - 1) * seg, min(i * seg, span)
        p = arc.at(s0 + sgn * d1)
        out.append((p, float(np.linalg.norm(p - prev)), d1 - d0))
        prev = p
    return out
