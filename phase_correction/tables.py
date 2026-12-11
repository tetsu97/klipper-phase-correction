# Phase correction tables and their provenance
#
# The one place that changes the live tables.  Tables are
#   {stepper: {dir (0 = negative, 1 = positive): {harmonic: [(speed mm/s,
#    magnitude rad, phase rad), ...]}}}
# and each stepper's provenance is the setup its tables were measured on:
#   None                                    no tables
#   {"fingerprint": None, ...}              set by hand / unknown origin
#   {"fingerprint": {...}, "calibrated", "model", "source", "adopted"}
# A change replaces all tables of one stepper at once: validated and
# limit-checked first (nothing changes on an error), then copied to the C
# helper once (push).
#
# No klippy imports: unit-tested offline.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import cmath
import math

from . import groups, models, profiles
from .profiles import ProfileError

KEEP = object()     # replace(): leave the provenance as it is
DIRS = (0, 1)


class TableStore:
    def __init__(self, names, harmonics, error=ProfileError, sets=None):
        self.names = list(names)
        self.harmonics = list(harmonics)
        # stepper -> the harmonics it may have a table for (the plugin's
        # motor_harmonics, read at every change); a stepper not in it: all
        self.sets = sets if sets is not None else {}
        self.error = error             # exception class raised to callers
        self.tables = {n: profiles.empty_tables(self.harmonics)
                       for n in self.names}
        self.provenance = {n: None for n in self.names}
        self.push = lambda name: None  # copies a stepper's tables to C
        # PHASE_CORRECTION_TRIM: name -> (gain, provenance key); a gain
        # applies only to the tables it was measured with
        self.trim = {}

    # queries ---------------------------------------------------------------
    def own(self, name):
        """The harmonics of this stepper (harmonics_<stepper>, else all),
        in the order of the configured ones."""
        mine = self.sets.get(name)
        if mine is None:
            return list(self.harmonics)
        return [h for h in self.harmonics if h in mine]

    def has(self, name=None):
        """Any table of this stepper (or of any stepper)?"""
        names = [name] if name else self.names
        return any(profiles.has_tables(self.tables[n]) for n in names)

    def trim_key(self, name, provenance=None):
        p = (self.provenance.get(name) if provenance is None
             else provenance) or {}
        return (p.get("calibrated"), p.get("source"))

    def trim_gain(self, name, provenance=None):
        """Scale of this motor's correction (TRIM), 1.0 = as calibrated;
        a new calibration or profile ends it.  provenance: the gain the
        tables with that provenance would get."""
        t = self.trim.get(name)
        return (t[0] if t is not None
                and t[1] == self.trim_key(name, provenance) else 1.0)

    def _check_scaled(self, name, tables, gain, what):
        if gain == 1.0:
            return
        try:
            profiles.check_limits(
                {d: {h: [(v, m * gain, p) for v, m, p in tables[d][h]]
                     for h in self.harmonics} for d in DIRS},
                self.harmonics, what)
        except ProfileError as e:
            raise self.error(str(e))

    def check_trim(self, name, gain):
        """Would this gain be accepted?  Raises self.error."""
        if not isinstance(gain, (int, float)) or not math.isfinite(gain) \
                or not profiles.TRIM_MIN <= gain <= profiles.TRIM_MAX:
            raise self.error("%s: trim gain %r outside %g..%g" % (
                name, gain, profiles.TRIM_MIN, profiles.TRIM_MAX))
        if gain != 1.0 and not self.has(name):
            # nothing to scale; a gain kept for the empty tables would
            # scale the probes of the next calibration
            raise self.error("%s: no correction tables to trim" % name)
        self._check_scaled(name, self.tables[name], gain,
                           "%s x%.3f" % (name, gain))

    def fits_trim(self, name, gain):
        """Do this motor's tables stay within the limits at this gain?"""
        try:
            self.check_trim(name, gain)
        except self.error:
            return False
        return True

    def set_trim(self, name, gain, push=True):
        """Scale the whole correction of a stepper.  push=True copies the
        tables to C now (caller: flushed standstill); push=False leaves it
        to the caller (next flush)."""
        self.check_trim(name, gain)
        if gain == 1.0:
            self.trim.pop(name, None)
        else:
            self.trim[name] = (float(gain), self.trim_key(name))
        if push:
            self.push(name)

    def copy(self, name):
        return {d: {h: list(self.tables[name][d][h]) for h in self.harmonics}
                for d in DIRS}

    def snapshot(self, names=None):
        """State of these steppers for restore()."""
        return {n: (self.copy(n), self.provenance[n])
                for n in (names or self.names)}

    # changes (caller: flushed standstill) -----------------------------------
    def replace(self, name, tables, provenance=KEEP):
        """All tables of a stepper; harmonics missing in 'tables' are
        cleared."""
        new = {d: {h: list(tables.get(d, {}).get(h, []))
                   for h in self.harmonics} for d in DIRS}
        # a harmonic outside the motor's own list never gets a table: an
        # empty table is what switches it off for this motor
        own = self.own(name)
        out = sorted(h for h in self.harmonics if h not in own and any(
            new[d][h] for d in DIRS))
        if out:
            raise self.error("%s: no table for %s - not in this motor's "
                             "harmonics (%s)" % (
                                 name, ", ".join("H%d" % h for h in out),
                                 ", ".join("%d" % h for h in own)))
        try:
            for d in DIRS:
                for h in self.harmonics:
                    new[d][h] = profiles.validate_points(
                        new[d][h], "%s H%d" % (name, h))
            profiles.check_limits(new, self.harmonics, name)
        except ProfileError as e:
            err = self.error(str(e))
            err.table_limits = True     # nothing changed: a calibration
            raise err                   # keeps this motor's old tables
        # with a TRIM gain these tables would run scaled: within the
        # limits as well
        prov = self.provenance[name] if provenance is KEEP else provenance
        g = self.trim_gain(name, prov or {})
        self._check_scaled(name, new, g, "%s x%.3f (trim)" % (name, g))
        self.tables[name] = new
        if provenance is not KEEP:
            self.provenance[name] = provenance
        self.push(name)

    def restore(self, snap):
        """Back to a snapshot().  Every stepper is attempted; the first
        error is raised afterwards."""
        first = None
        for n, (tables, prov) in snap.items():
            try:
                self.replace(n, tables, prov)
            except Exception as e:
                first = first or e
        if first is not None:
            raise first

    def set_by_hand(self, name, dirs, h, pts):
        """One harmonic of some directions; the stepper's tables count as
        set by hand from then on (no fingerprint)."""
        new = self.copy(name)
        for d in dirs:
            new[d][h] = pts
        self.replace(name, new, {"fingerprint": None, "calibrated": None})

    def set_constant(self, name, cs):
        """Speed-independent correction {h: complex rad} on both directions
        (identification probes); provenance unchanged."""
        t = {}
        own = self.own(name)
        for h in self.harmonics:
            c = cs.get(h, 0j) if h in own else 0j
            t[h] = [(0.0, abs(c), cmath.phase(c))] if c else []
        self.replace(name, {d: t for d in DIRS})

    def clear(self, name):
        self.replace(name, {}, None)
        # hand-set tables (SET / TABLE) and no tables have the same key
        # (no calibration): their gain would scale the next one's probes
        if name in self.trim and self.trim[name][1] == (None, None):
            del self.trim[name]

    def adopt(self, name, fingerprint, when, offset=None):
        """Accept the current driver setup for the existing tables; offset:
        the member's current angle offset in its group (groups.py), kept as
        the one the tables are checked against from now on."""
        prov = dict(self.provenance[name] or {})
        prov["fingerprint"] = fingerprint
        prov["adopted"] = when
        if offset is not None and prov.get("group"):
            prov["group"] = dict(prov["group"], offset=round(offset, 6))
        self.provenance[name] = prov


def refit(store, report, model, names):
    """Tables + provenance per stepper rebuilt from a calibration report
    with a model: ({name: (tables, provenance)}, {name: notes}).  Reads the
    store (harmonics the report does not have keep their tables), changes
    nothing.  Raises ProfileError."""
    if not isinstance(report, dict) or report.get("type") != "calibration":
        raise ProfileError("not a calibration report")
    schema = report.get("schema")
    if not isinstance(schema, int) or not 2 <= schema <= 3:
        raise ProfileError("calibration report format %r not supported - "
                           "calibrate again" % (schema,))
    try:
        return _refit(store, report, model, names)
    except (KeyError, TypeError, ValueError, AttributeError) as e:
        raise ProfileError("malformed calibration report (%s: %s)"
                           % (type(e).__name__, e))


def _refit(store, report, model, names):
    """A motor group's entry (key = leader, "members", "member_frames")
    refits every member the caller asked for."""
    out, notes = {}, {}
    for leader, st in (report.get("steppers") or {}).items():
        members = st.get("members") or [leader]
        todo = [n for n in members if n in names]
        if not todo:
            continue
        # the harmonics this motor was calibrated with (a report from
        # up to 0.15.2: the report's list), as far as it still has them
        own = store.own(todo[0])
        if any(store.own(n) != own for n in todo):
            raise ProfileError("%s: the motors of the group have different "
                               "harmonics" % groups.label(members))
        hs = [h for h in report_harmonics(report, st) if h in own]
        if not hs:
            raise ProfileError(
                "%s: the report has none of this motor's harmonics (%s)"
                % (groups.label(members), ", ".join("%d" % h for h in own)))
        if st.get("kept"):
            # nothing usable was measured (with MERGE=1: no new point):
            # its rows are the failed attempt, not the tables in use
            raise ProfileError(
                "%s: this calibration was not installed (the previous one "
                "was kept)%s" % (groups.label(members), (
                    " - refit calibration-%s.json" % st["effective_source"])
                    if st.get("effective_source") else ""))
        if st.get("split"):
            raise ProfileError("%s: a SPLIT=1 calibration (a table per "
                               "motor) cannot be refitted yet - calibrate "
                               "again" % groups.label(members))
        speeds_n = st.get("speeds") or []
        measured = models.points_from_report(st.get("report", []), hs)
        if not measured or not speeds_n:
            raise ProfileError("%s: no accepted point in the report"
                               % groups.label(members))
        tabs, nt = models.build(model, measured, speeds_n, max(speeds_n),
                                models.low_hold(st.get("fingerprint")),
                                models.failed_from_report(
                                    st.get("report", []), hs),
                                models.hold_max(st.get("period_mm")))
        lead = {d: {h: [] for h in hs} for d in DIRS}
        for (h, d), pts in tabs.items():
            lead[d][h] = pts
        frames = st.get("member_frames") or {}
        for n in todo:
            entry = frames.get(n) if n != leader else None
            if entry:
                mine = groups.member_tables(lead, entry["frame"],
                                            entry["rel"],
                                            entry.get("offset") or 0.0)
            else:
                mine = lead
            fp = (st.get("fingerprints") or {}).get(n) or (
                st.get("fingerprint") if n == leader else None)
            group = None
            if len(members) > 1:
                group = dict(entry) if entry else {
                    "members": list(members), "leader": leader,
                    "frame": "own", "rel": 1, "offset": None}
            out[n], notes[n] = _refit_one(store, report, model, n, hs, mine,
                                          nt, fp, group)
    if not out:
        raise ProfileError("report has none of %s" % ", ".join(names))
    return out, notes


def _same_frame(a, b):
    """Two provenance "group" entries describe the same group, frame and
    (where the tables depend on it: frames leader / joint) angle offset."""
    if not a and not b:
        return True
    if not a or not b:
        return False
    if any(a.get(k) != b.get(k) for k in ("members", "leader", "frame",
                                          "rel")):
        return False
    if a.get("frame") not in ("leader", "joint"):
        return True
    x, y = a.get("offset"), b.get("offset")
    if x is None or y is None:
        return x is None and y is None
    return abs(x - y) <= 1e-6


def report_harmonics(report, st):
    """The harmonics one motor's entry of a calibration report was
    calibrated with: its own "harmonics" (after 0.15.2, harmonics per
    motor), else the report's."""
    if not isinstance(st, dict) or "harmonics" not in st:
        return list(report["harmonics"])
    hs = st["harmonics"]        # there: a list, null is damage too
    # there and not a selection from the report's: damage.  Read as "all
    # of them" it would clear tables the calibration never measured
    if not isinstance(hs, list) or not hs or len(set(hs)) != len(hs) \
            or not all(isinstance(h, int) and not isinstance(h, bool)
                       and h in report["harmonics"] for h in hs):
        raise ProfileError("the report's \"harmonics\" of a motor are not a "
                           "selection from the report's harmonics")
    return list(hs)


def _refit_one(store, report, model, n, hs, mine, nt, fp, group):
    harmonics = store.own(n)
    # harmonics this report did not calibrate keep their tables, but
    # only if they were measured on the same driver setup: the refitted
    # motor gets the report's fingerprint
    kept = [h for h in harmonics if h not in hs and any(
        store.tables[n][d][h] for d in DIRS)]
    if kept:
        cur = (store.provenance[n] or {}).get("fingerprint")
        if not fp or not cur or profiles.fingerprint_diff(cur, fp,
                                                             both=True):
            raise ProfileError(
                "%s: the report has no %s, and the current tables of "
                "these harmonics come from another driver setup - "
                "refit from a report with all harmonics"
                % (n, ", ".join("H%d" % h for h in kept)))
        # ... and, for a motor that applies its group's tables turned by
        # the angle to the leader, at the same angle: the refitted motor
        # gets the report's group entry, which the kept tables would then
        # be checked against
        old = (store.provenance[n] or {}).get("group")
        if not _same_frame(old, group):
            raise ProfileError(
                "%s: the report has no %s, and the current tables of "
                "these harmonics were made at another angle between the "
                "motors of the group (offset %s rad, the report's %s) - "
                "refit from a report with all harmonics"
                % (n, ", ".join("H%d" % h for h in kept),
                   (old or {}).get("offset"), (group or {}).get("offset")))
    tables = {d: {h: ([] if h in hs else list(store.tables[n][d][h]))
                  for h in harmonics} for d in DIRS}
    for d in DIRS:
        for h in hs:
            tables[d][h] = profiles.validate_points(mine[d][h],
                                                    "%s H%d" % (n, h))
    profiles.check_limits(tables, harmonics, n)
    # every configured harmonic has an entry (the profile writer and the
    # store read them all); outside the motor's list: empty
    tables = {d: {h: tables[d].get(h, []) for h in store.harmonics}
              for d in DIRS}
    prov = {"fingerprint": fp or None,
            "calibrated": (report.get("meta") or {}).get("time"),
            "model": model, "source": report.get("session")}
    if group:
        prov["group"] = group
    return (tables, prov), nt
