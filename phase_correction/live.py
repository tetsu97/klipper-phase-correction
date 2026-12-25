# PHASE_CORRECTION_LIVE: watch the motor harmonics while the toolhead runs
# strokes back and forth at one speed, with the correction switched off and
# on in turns.  Every stroke is a lock-in like the calibration's; the result
# is published in the status object ("live") for the web panels and printed
# in the console.  A stop request (POST /printer/phase_correction/stop)
# ends it after the current stroke.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math

from .settings import finite_param
from .measure import Runner, displacement_um

# SPEED / STROKES defaults: live_speed (40 mm/s motor speed, the largest
# gains on the test printer) and live_strokes (24), settings.py
LIVE_SWITCH = 2       # strokes per state: one in each direction
MODES = ("alternate", "off", "on")


def live_state(stroke, switch, mode):
    """'off' or 'on' for stroke number `stroke` (from 0).  Strokes
    alternate in direction (+ on even strokes); with an odd `switch` plain
    alternation would give one state mostly the + and the other the -
    direction (SWITCH=1: off always +, on always -), so every second pair
    of blocks swaps the order (off,on,on,off): over 4 x switch strokes each
    state gets both directions equally (audit #22)."""
    if mode != "alternate":
        return mode
    block = stroke // switch
    if switch % 2:
        block += stroke // (2 * switch)
    return "off" if block % 2 == 0 else "on"


def live_summary(points, harmonics):
    """points: [(state, {h: um or None})] -> per state the RMS over its
    strokes per harmonic, the RSS over the harmonics and the change on vs
    off."""
    out = {"off": {}, "on": {}, "n": {"off": 0, "on": 0}, "total": {}}
    for state in ("off", "on"):
        sel = [d for s, d in points if s == state]
        out["n"][state] = len(sel)
        for h in harmonics:
            xs = [d[h] for d in sel if d.get(h) is not None]
            out[state][str(h)] = round(math.sqrt(
                sum(x * x for x in xs) / len(xs)), 4) if xs else None
        vals = [x for x in out[state].values() if x is not None]
        out["total"][state] = round(math.sqrt(sum(x * x for x in vals)),
                                    4) if vals else None
    off, on = out["total"]["off"], out["total"]["on"]
    out["total"]["change"] = round(on / off - 1.0, 4) if off and on is not \
        None else None
    return out


class LiveView(Runner):
    def __init__(self, pc, gcmd):
        Runner.__init__(self, pc, gcmd)
        # one motor (or motor group): STEPPER= or the first
        self.groups = self.groups[:1]
        self.names = list(self.groups[0])
        self.leaders = [self.names[0]]
        self.speed = finite_param(gcmd, "SPEED", pc.live_speed, above=0.0)
        self.strokes = gcmd.get_int("STROKES", pc.live_strokes, minval=2,
                                    maxval=400)
        self.switch = gcmd.get_int("SWITCH", LIVE_SWITCH, minval=1,
                                   maxval=20)
        self.mode = gcmd.get("MODE", "alternate").lower()
        if self.mode not in MODES:
            raise gcmd.error("MODE must be one of %s" % ", ".join(MODES))

    def run(self):
        self.check_ready()
        pc = self.pc
        name = self.names[0]
        m = self.motors[name]
        v = self.speed
        delta, why = self.plan(m, v)
        if delta is None:
            raise self.gcmd.error("%s at %g mm/s: %s" % (name, v, why))
        if self.mode != "off" and not all(pc.admitted(n)
                                          for n in self.names):
            raise self.gcmd.error(
                "%s has no usable calibration - run PHASE_CORRECTION_"
                "CALIBRATE first, or MODE=off to only watch" % name)
        # the motor's own harmonics (harmonics_<stepper>): the others are
        # not corrected on it, off and on are the same there
        hs = list(getattr(pc, "harmonics_of", lambda n: pc.harmonics)(name))
        measurable = [h for h in hs if m.measurable(h, v)]
        self.info("phase correction live view: %s at %g mm/s, %d strokes, "
                  "%s; harmonics %s (%s)" % (
                      m.label, v, self.strokes,
                      "off/on every %d stroke%s" % (
                          self.switch, "s" if self.switch > 1 else "")
                      if self.mode == "alternate" else "correction " +
                      self.mode,
                      " ".join("H%d" % h for h in measurable),
                      "stop: panel or POST /printer/phase_correction/"
                      "stop"))
        was_enabled = pc.enabled
        points = []
        self.progress_start("live", self.strokes)
        ok = False
        try:
            self.begin()
            self.enter(m)
            for i in range(self.strokes):
                if pc.stop_request:
                    self.info("live view stopped after %d strokes" % i)
                    break
                state = live_state(i, self.switch, self.mode)
                on = state == "on"
                if on != pc.enabled:
                    pc.set_enabled(on)
                sgn = 1 if i % 2 == 0 else -1
                self.progress(name, v, sgn, on=on, arm=state, stroke=i + 1,
                              strokes=self.strokes)
                cap = self.cruise(m, v, sgn, delta,
                                  tag={"state": state, "stroke": i})
                z, _, _ = self.lockin(m, cap, v, hs, axes=not on)
                dh = {h: displacement_um(z[h], h, v, m.period)
                      if h in measurable else None for h in hs}
                points.append((state, dh))
                pc.set_live(dict(live_summary(points, hs), stepper=name,
                                 speed=v, stroke=i + 1, strokes=self.strokes,
                                 state=state, running=True,
                                 harmonics=measurable,
                                 last={str(h): None if x is None else
                                       round(x, 4) for h, x in dh.items()}))
                self.progress_step({"m": "live", "s": name, "v": v,
                                    "d": sgn, "on": on, "h": {
                                        str(h): round(x, 3)
                                        for h, x in dh.items()
                                        if x is not None}})
                self.info("%s %s %s: %s um" % (
                    state, "+" if sgn > 0 else "-", "%d/%d" % (
                        i + 1, self.strokes), ", ".join(
                        "H%d %.2f" % (h, dh[h]) for h in measurable)))
            ok = True
        finally:
            self.cleanup([pc.idle, lambda: pc.set_enabled(was_enabled),
                          self.end], ok)
            if pc.live:
                pc.set_live(dict(pc.live, running=False))
        self.finish(name, v, hs, points)

    def finish(self, name, v, hs, points):
        s = live_summary(points, hs)
        lines = []
        off, on, ch = s["total"]["off"], s["total"]["on"], s["total"]["change"]
        if off is not None and on is not None:
            # no change of nothing: off rounds to 0 (a harmonic the
            # accelerometer does not see at this speed)
            lines.append("%s at %g mm/s: motor harmonics %.2f -> %.2f um "
                         "(%s; %d off / %d on strokes)" % (
                             name, v, off, on, "%+.0f%%" % (100.0 * ch)
                             if ch is not None else "too small to compare",
                             s["n"]["off"], s["n"]["on"]))
        else:
            st = "off" if off is not None else "on"
            lines.append("%s at %g mm/s: motor harmonics %.2f um with the "
                         "correction %s (%d strokes)" % (
                             name, v, s["total"][st] or 0.0, st,
                             s["n"][st]))
        lines.append("  " + ", ".join(
            "H%s %s -> %s" % (h, "-" if s["off"][h] is None
                              else "%.2f" % s["off"][h],
                              "-" if s["on"][h] is None
                              else "%.2f" % s["on"][h])
            for h in sorted(s["off"], key=int)))
        if self.raw is not None and points:
            try:
                path = self.write_json("live", {
                    "stepper": name, "speed": v, "summary": s,
                    "strokes": [{"state": st, "disp_h": {
                        str(h): x for h, x in d.items()}}
                        for st, d in points]})
                lines.append("report %s" % path)
            except self.printer.command_error as e:
                lines.append("report NOT WRITTEN (%s)" % e)
        note = self.axes_note()
        if note:
            lines.append(note)
        lines.append("A single speed and a few strokes: use "
                     "PHASE_CORRECTION_VERIFY for a measurement with "
                     "confidence intervals.")
        self.info("\n".join(lines))
