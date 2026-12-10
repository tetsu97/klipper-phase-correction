# PHASE_CORRECTION_CALIBRATE SPEEDS=<list> MERGE=1: re-measure some speeds
# and merge them into the calibration the current tables come from
#
# The calibration report keeps every measured point (rows: speed, dir, h,
# c, G, noise, ok, why ...), and the tables are a function of these rows
# and the plan speeds (models.build, the same way REFIT rebuilds them).  A
# merge therefore works on the rows:
#   rows of the previous report at speeds measured again   dropped
#   rows of the previous report at the other speeds        carried over
#   rows measured now                                      added
# and the tables are rebuilt from all of them.  The merged report is a
# normal calibration report (REFIT, WARM=1 and the next MERGE=1 read it);
# every row says whether it was measured in this run ("carried": false) or
# carried over ("carried": true, "measured": the session that measured it).
#
# A previous speed within MERGE_TOL of a new one counts as the same speed:
# the new one replaces it.  Without that, "83" next to a calibrated "82.5"
# would leave two table points 0.5 mm/s apart, measured at different times
# (any drift between the sessions becomes a step the step generation
# interpolates across), and each would take one of the table's slots.
#
# No klippy or numpy dependency: unit-tested offline.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math
import os

from . import groups, models, profiles
from .speeds import MAX_SPEEDS

# Relative to the new speed, both sides: SPEEDS=83 replaces 78.85..87.15.
# The default plan's neighbours are 20 % or more apart (speeds.CAL_FE:
# 125 -> 150 Hz is the closest pair), as are the 15 points of the panel's
# "fine" preset over the default range, so a speed placed between two of
# them (what the interval check suggests) replaces neither.
MERGE_TOL = 0.05


class MergeError(Exception):
    """MERGE=1 refused (before anything moves); the text is for the user."""


def report_name(session):
    """The calibration report of a session (the file MERGE=1 reads)."""
    return "calibration-%s.json" % session


def frame_kind(prov):
    """A provenance -> "joint", "split" or None (anything else: one
    motor, or a group with one shared table)."""
    prov = prov or {}
    frame = (prov.get("group") or {}).get("frame")
    # the frame survives a restart (the provenance's own "joint" mark is
    # saved only since 9. 12. 2026)
    if prov.get("joint") or frame == "joint":
        return "joint"
    return "split" if frame == "split" else None


def refusal(prov, has_tables, changed, sources):
    """Why MERGE=1 cannot merge into a motor's (group's) tables, as far
    as that shows without reading their report, or None.  The one rule of
    the command (Calibration.load_merge, which then reads the report) and
    of the status object (group_status, the panel's dialog).
    prov: the leader's provenance; has_tables: it has any; changed: a
    member's driver setup differs from the profile; sources: the
    calibration session of each member's tables."""
    prov = prov or {}
    # the checks of WARM=1 (load_prior) first
    if changed:
        return "the driver setup changed"
    kind = frame_kind(prov)
    if kind == "joint":
        return "the tables come from a joint calibration"
    if kind == "split":
        return "the tables come from a SPLIT=1 calibration"
    src = prov.get("source")
    if not src or not has_tables:
        return "no calibration report recorded"
    if any(s != src for s in sources):
        return "the motors of the group come from different calibrations"
    return None


def group_status(pc, group):
    """The status object's entry of a motor (group, leader first):
    {"tables": what it has now - "none", "single" (one motor), "shared"
    (a group, one table for all), "split" (a table per motor) or "joint";
    "merge": None or why MERGE=1 would be refused}.  Polled: the report
    is not read, only looked for - the command checks its contents."""
    n = group[0]
    prov = pc.store.provenance.get(n) or {}
    has = pc.store.has(n)
    why = refusal(prov, has,
                  any(mb in pc.profile_problems for mb in group),
                  [(pc.store.provenance.get(mb) or {}).get("source")
                   for mb in group])
    if why is None:
        name = report_name(prov["source"])
        if not os.path.isfile(os.path.join(pc.results_dir, name)):
            why = "report %s not readable" % name
    return {"tables": "none" if not has else frame_kind(prov) or (
                "shared" if len(group) > 1 else "single"),
            "merge": why}


def same_speed(old, new, tol=MERGE_TOL):
    """Does the new speed replace this previously calibrated one?"""
    return abs(old - new) <= tol * new + 1e-9


def plan(prior, new, limit=MAX_SPEEDS, label="", tol=MERGE_TOL):
    """Previous plan speeds + speeds measured now ->
    {"speeds": merged plan, "kept": [...], "replaced": [(old, new)],
     "added": [...]}.  replaced: each previous speed that is dropped, with
    the nearest new speed (a new speed can replace several); added: new
    speeds that replace nothing.  Raises MergeError over 'limit' speeds."""
    prior = sorted(set(float(v) for v in prior))
    new = sorted(set(float(v) for v in new))
    kept, replaced = [], []
    for v in prior:
        near = [w for w in new if same_speed(v, w, tol)]
        if near:
            replaced.append((v, min(near, key=lambda w: abs(w - v))))
        else:
            kept.append(v)
    taken = set(w for _, w in replaced)
    added = [w for w in new if w not in taken]
    speeds = sorted(kept + new)
    for v, w in zip(speeds, speeds[1:]):
        # a table stores speeds to 0.01 mm/s (models.table_model): two that
        # round to the same one would be measured and then refused as a
        # table ("speeds must ascend")
        if round(v, 2) == round(w, 2):
            raise MergeError(
                "%s%.10g and %.10g mm/s are the same speed in a table "
                "(0.01 mm/s steps); give one of them" % (
                    label and label + ": ", v, w))
    if len(speeds) > limit:
        over = len(speeds) - limit
        raise MergeError(
            "%sMERGE=1 would give %d speeds, %d more than the %d a table "
            "holds. Calibrated now: %s mm/s; new: %s. A new speed within "
            "%.0f %% of a calibrated one replaces it, so move %d of the new "
            "speeds onto calibrated ones, leave %d out, or calibrate in "
            "full with at most %d speeds" % (
                label and label + ": ", len(speeds), over, limit,
                fmt(prior), fmt(added) or "none", 100.0 * tol, over, over,
                limit))
    return {"speeds": speeds, "kept": kept, "replaced": replaced,
            "added": added}


def fmt(speeds):
    return ",".join("%g" % v for v in speeds)


def describe(label, source, p):
    """The console line before the run: what is kept, replaced, added."""
    again = [o for o, n in p["replaced"] if o == n]
    moved = [(o, n) for o, n in p["replaced"] if o != n]
    parts = ["kept %s" % (fmt(p["kept"]) or "none")]
    if again:
        parts.append("measured again %s" % fmt(again))
    if moved:
        parts.append("replaced %s" % ", ".join(
            "%g by %g" % x for x in moved))
    if p["added"]:
        parts.append("added %s" % fmt(p["added"]))
    return "%s: MERGE=1 into calibration %s: %s mm/s (%d of %d speeds)" % (
        label, source, "; ".join(parts), len(p["speeds"]), MAX_SPEEDS)


# A response, correction or residual above this is no measurement (a real
# G is below 1e6, a correction below 1): abs() of [1.7e308, 1.7e308]
# overflows, in the WARM=1 start as well as in the tables
PAIR_MAX = 1e100
# No motor speed is above this (mm/s): two finite speeds of 1e308 pass
# every check on their own, and their sum is inf
SPEED_MAX = 10000.0


def _pair(x):
    """[re, im] of finite numbers of a sane size?"""
    return isinstance(x, (list, tuple)) and len(x) == 2 and all(
        _num(v) and abs(v) <= PAIR_MAX for v in x)


def _num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) \
        and math.isfinite(v)


def check_rows(rows, speeds, harmonics, plugin="0.15.2"):
    """Everything the merge reads from the previous report's rows later
    (models.points_from_report / failed_from_report / interval_checks, the
    WARM=1 start, the summary), checked before anything moves: a row that
    fails after the measurement would end the command with an internal
    error, which Klipper answers with a shutdown.  plugin: the version that
    wrote the report (its caps; models.cap_of_writer).  Raises MergeError."""
    if not isinstance(rows, list) or not rows:
        raise MergeError("it has no measured point")
    seen = set()
    for i, x in enumerate(rows):
        where = "row %d" % (i + 1)
        if not isinstance(x, dict):
            raise MergeError("%s is not an object" % where)
        v, d, h = x.get("speed"), x.get("dir"), x.get("h")
        if not _num(v) or not 0 < v <= SPEED_MAX or d not in (1, -1) \
                or isinstance(d, bool) or not isinstance(h, int) \
                or isinstance(h, bool):
            raise MergeError("%s has no valid speed / dir / h" % where)
        where = "%s (%g mm/s %s H%d)" % (where, v, "+" if d > 0 else "-", h)
        if h not in harmonics:
            raise MergeError("%s: a harmonic the report does not list"
                             % where)
        if not any(abs(v - s) <= 1e-6 for s in speeds):
            raise MergeError("%s: a speed that is not in the report's "
                             "\"speeds\"" % where)
        if (round(v, 6), d, h) in seen:
            raise MergeError("%s is there twice" % where)
        seen.add((round(v, 6), d, h))
        if not isinstance(x.get("ok"), bool):
            raise MergeError("%s: \"ok\" is not true / false" % where)
        if x.get("why") is not None and not isinstance(x["why"], str):
            raise MergeError("%s: \"why\" is not a text" % where)
        for k in ("c", "G", "d", "resid"):
            if (x["ok"] and k in ("c", "G")) or x.get(k) is not None:
                if not _pair(x.get(k)):
                    raise MergeError("%s: \"%s\" is not a pair of numbers"
                                     % (where, k))
        for k in ("noise", "disp_um", "resid_um"):
            if x.get(k) is not None and (not _num(x[k]) or x[k] < 0):
                raise MergeError("%s: \"%s\" is not a number" % (where, k))
        for k in ("measured", "probed"):
            if x.get(k) is not None and not isinstance(x[k], str):
                raise MergeError("%s: \"%s\" is not a session"
                                 % (where, k))
        lim = models.cap_of_writer(h, plugin)
        if x["ok"] and abs(complex(*x["c"])) > lim * (1 + 1e-9):
            # no calibration accepts it ("correction too large"): the row
            # is damaged, and a model may average it into the tables
            raise MergeError(
                "%s: an accepted correction of %.3f rad, above the %.3f "
                "rad a calibration accepts for H%d" % (
                    where, abs(complex(*x["c"])), lim, h))


def _shape(st, key, kind, what):
    """A container of the report that is there must have its shape: a
    number where an object belongs would raise a TypeError somewhere
    after the checks."""
    if st.get(key) is not None and not isinstance(st[key], kind):
        raise MergeError("\"%s\" of %s is not %s" % (
            key, what, "an object" if kind is dict else "a list"))


def _setup(src, name):
    """(fingerprints {member: {...}}, member_frames {member: {...}}) of a
    stepper entry or of one of its "sources" (leader 'name': an entry from
    before "fingerprints" has only its own "fingerprint")."""
    for key in ("fingerprints", "fingerprint", "member_frames"):
        _shape(src, key, dict, "the report")
    fps = dict(src.get("fingerprints") or {})
    if src.get("fingerprint"):
        fps.setdefault(name, src["fingerprint"])
    return fps, src.get("member_frames") or {}


def setup_of(st, name):
    """How one report's stepper entry was measured: the accelerometer and
    its placement, and the driver setup and group frame of every motor.
    A merged report keeps it per session that measured some of its rows
    ("sources"): the entry's own fields are the latest run's, and compared
    only against those a setup could drift from merge to merge, each step
    inside the tolerance (1.20 -> 1.22 -> 1.24 A)."""
    fps, frames = _setup(st, name)
    return {"accel_chip": st.get("accel_chip"), "where": st.get("where"),
            "accel": st.get("accel"), "fingerprints": fps,
            "member_frames": frames}


def check_setup(src, members, fingerprints, frames, session):
    """The driver setup and the group frame of every motor of the group, as
    recorded for the points of one session (src: the stepper entry or its
    "sources" entry), against the live ones - by the plugin's own
    tolerances (profiles.fingerprint_diff, groups.OFFSET_TOL).  The
    profile check (check_profile) compares the provenance, which
    PHASE_CORRECTION_SAVE ADOPT=1 moves to the new setup; the carried
    points were measured on the recorded one.  A member without a recorded
    fingerprint is refused: nothing says what it was measured on.  Raises
    MergeError."""
    name = members[0]
    then, was = _setup(src, name)
    of = "the points of calibration %s: " % session
    for mb in members:
        fp = then.get(mb)
        if not isinstance(fp, dict) or not fp:
            raise MergeError("%sit does not record the driver setup of %s"
                             % (of, mb))
        if not isinstance(fingerprints.get(mb), dict):
            raise MergeError("the driver setup of %s is not known now" % mb)
        try:
            diff = profiles.fingerprint_diff(fp, fingerprints[mb])
        except (TypeError, ValueError, AttributeError):
            raise MergeError("%sthe recorded driver setup of %s is not "
                             "readable" % (of, mb))
        if diff:
            # also after PHASE_CORRECTION_SAVE ADOPT=1
            raise MergeError("%sthe driver setup of %s changed since (%s)"
                             % (of, mb, ", ".join(str(d) for d in diff)))
    for mb in members[1:]:
        a, b = was.get(mb), frames.get(mb)
        if not isinstance(a, dict) or not isinstance(b, dict):
            raise MergeError("%sit does not record how %s was corrected in "
                             "the group" % (of, mb))
        if a.get("frame") != b.get("frame") or a.get("rel") != b.get("rel"):
            raise MergeError(
                "%s%s was corrected in another way then (frame %s, sense "
                "%s; now %s, %s)" % (of, mb, a.get("frame"), a.get("rel"),
                                     b.get("frame"), b.get("rel")))
        oa, ob = a.get("offset"), b.get("offset")
        if oa is None and ob is None:
            continue
        if not _num(oa) or not _num(ob):
            raise MergeError("%sthe angle between %s and %s is not known "
                             "%s" % (of, name, mb, "now" if _num(oa)
                                     else "for that calibration"))
        ch = groups.offset_change(ob, oa)
        if ch > groups.OFFSET_TOL:
            # the group's response (and with it every carried correction)
            # was measured at the angle then
            raise MergeError(
                "%sthe angle between %s and %s changed by %.3f rad since"
                % (of, name, mb, ch))


def effective_model(prov_model, report):
    """The model the tables in use were built with: the provenance's (a
    REFIT changes it after the calibration), else the report's, else the
    default.  Raises MergeError for anything that is not a model."""
    m = prov_model
    if m is None and isinstance(report, dict):
        m = report.get("model")
    if m is None:
        return "table"      # nothing recorded (before "model" was)
    # whatever is recorded must be a model: [] or "" is damage, not
    # "nothing" - falling back would rebuild a static calibration as a
    # table
    if not isinstance(m, str) or m not in models.MODELS:
        raise MergeError("the model of the tables (%r) is not one of %s"
                         % (m, ", ".join(models.MODELS)))
    return m


# Rows rejected because the accelerometer could not see enough: a verdict
# on the sensor (its noise, where it sits) as much as on the motor.  An
# ADXL345's "weak probe response" at 20 mm/s says nothing about what a
# LIS2DW measures there (review 9. 12. 2026: carried into a merge after
# the change, H2 began at 40 mm/s; probed again it had its 20 mm/s point)
SENSOR_SKIPS = ("weak probe response", "below noise")


def sensor_skip(x):
    return not x.get("ok") and (x.get("why") or "").startswith(SENSOR_SKIPS)


def inherited(x):
    """Did WARM=1 take this row's response, or its decision not to probe
    ("weak probe response (previous calibration)"), from an earlier
    calibration?  Then the session that really probed it is its
    "probed" - a report from before that was recorded does not say."""
    return bool(x.get("warm")) or (x.get("why") or "").endswith(
        "(previous calibration)")


def _recorded(st, name, s, what):
    """The "sources" entry of an earlier session s that rows refer to
    (what: "carried over from" / "started by WARM=1 from"): there, not
    empty, with the driver setup of every motor.  Raises MergeError."""
    src = (st.get("sources") or {}).get(s)
    if not isinstance(src, dict) or not src:
        raise MergeError(
            "it does not record how the points %s calibration %s were "
            "measured" % (what, s))
    fps = _setup(src, name)[0]
    for mb in st.get("members") or [name]:
        if not isinstance(fps.get(mb), dict) or not fps[mb]:
            raise MergeError(
                "it does not record the driver setup of %s for the points "
                "%s calibration %s" % (mb, what, s))
    return src


def session_of(x, session):
    """The session that measured a report row: a carried-over row names
    it ("measured", checked to be there by entry_of), any other row is
    the report's own.  Never the report's for a carried row: its setup is
    not the report's."""
    return x["measured"] if x.get("carried") else session


def entry_of(report, name, source=None, model="table"):
    """The stepper's entry of a calibration report that is the source of
    its tables, with everything in it that a merge (or SPEEDS=suggested)
    reads later checked: the rows, the shapes of the containers, and that
    the tables can be rebuilt from it at all.  Raises MergeError; nothing
    else (a raw exception in a command is a Klipper shutdown).  source:
    the session the tables name; model: the one they were built with
    (effective_model)."""
    try:
        return _entry_of(report, name, source, model)
    except MergeError:
        raise
    except Exception as e:      # whatever a damaged file can do
        raise MergeError("it cannot be read as a calibration report "
                         "(%s: %s)" % (type(e).__name__, e))


def entry_harmonics(report, st):
    """The harmonics a motor's entry was calibrated with: its own
    "harmonics" (after 0.15.2: harmonics per motor, harmonics_<stepper>),
    else the report's - a report from before counts as having calibrated
    the whole list on every motor.  Raises MergeError."""
    hs = report.get("harmonics")
    if "harmonics" not in st:
        return list(hs)
    own = st["harmonics"]       # there: a list, null is damage too
    if not isinstance(own, list) or not own or not all(
            isinstance(h, int) and not isinstance(h, bool) and h in hs
            for h in own) or len(set(own)) != len(own):
        raise MergeError("the motor's \"harmonics\" are not a selection "
                         "from the report's")
    return list(own)


def _entry_of(report, name, source, model):
    if not isinstance(report, dict) or report.get("type") != "calibration":
        raise MergeError("not a calibration report")
    schema = report.get("schema")
    if not isinstance(schema, int) or not 2 <= schema <= 3:
        raise MergeError("report format %r not supported" % (schema,))
    if source is not None and report.get("session") != source:
        raise MergeError("it is the report of calibration %s, the tables "
                         "come from %s" % (report.get("session"), source))
    hs = report.get("harmonics")
    if not isinstance(hs, list) or not hs or not all(
            isinstance(h, int) and not isinstance(h, bool) for h in hs):
        raise MergeError("it does not list its harmonics")
    steppers = report.get("steppers")
    st = steppers.get(name) if isinstance(steppers, dict) else None
    if not isinstance(st, dict):
        raise MergeError("the report has no usable entry for %s" % name)
    if st.get("kept"):
        raise MergeError("that calibration was not installed (the one "
                         "before it was kept)")
    speeds = st.get("speeds")
    if not isinstance(speeds, list) or not speeds or not all(
            _num(v) and 0 < v <= SPEED_MAX for v in speeds) \
            or len(set(speeds)) != len(speeds):
        raise MergeError("the report has no usable speeds for %s" % name)
    for key, kind in (("sources", dict), ("interval_checks", dict),
                      ("merged", dict), ("members", list),
                      ("gap_points", list)):
        _shape(st, key, kind, name)
    if not all(isinstance(x, str) for x in st.get("members") or []):
        raise MergeError("\"members\" of %s are not names" % name)
    for k, v in (st.get("sources") or {}).items():
        if not isinstance(v, dict):
            raise MergeError("\"sources\" of %s: %s is not an object"
                             % (name, k))
        _setup(v, name)
    _setup(st, name)
    hs = entry_harmonics(report, st)
    check_rows(st.get("report"), speeds, hs,
               (report.get("meta") or {}).get("plugin")
               if isinstance(report.get("meta"), dict) else None)
    session = report.get("session")
    for x in st["report"]:
        # a session a row names as the one that probed it (WARM=1) is an
        # earlier one, with its setup recorded; a row that names none
        # (None, or a report from before "probed") is handled where it is
        # used: WARM=1 probes it again, MERGE=1 refuses to carry it
        p = x.get("probed")
        if "probed" in x and p is not None and not p:
            # "" is not "unknown" (None, written when a start had no
            # recorded origin): it is damage
            raise MergeError("a row names an empty session as the one its "
                             "WARM=1 start came from")
        if p:
            if p == session:
                raise MergeError("a row names this report's own "
                                 "calibration (%s) as the earlier one its "
                                 "WARM=1 start came from" % p)
            _recorded(st, name, p, "started by WARM=1 from")
        if not x.get("carried"):
            continue
        s = x.get("measured")
        if not isinstance(s, str) or not s:
            raise MergeError("a carried-over row does not say which "
                             "calibration measured it")
        if s == session:
            # carried over means: measured by an earlier calibration
            raise MergeError("a carried-over row names this report's own "
                             "calibration (%s) as the one it was carried "
                             "over from" % s)
        _recorded(st, name, s, "carried over from")
    # the derived values: the tables the model in use builds from these
    # rows, within the limits of a profile, and the interval check.  Only
    # that model: the other one's tables are not used (two speeds 0.1 mm/s
    # apart are fine for "static" and too steep as a table)
    period = st.get("period_mm") if _num(st.get("period_mm")) else None
    try:
        if model is not None:
            tabs, _ = build(model, st["report"], speeds,
                            st.get("fingerprint"), period, hs)
            for pts in tabs.values():
                profiles.validate_points(pts, name)
            profiles.check_limits(
                {d: {h: tabs.get((h, d), []) for h in hs} for d in (0, 1)},
                hs, name)
        # ... and what a run computes from it after its moves: the
        # suggested speeds (gap points, the report's "suggested")
        chk = models.interval_checks(st["report"], period)
        models.gap_speeds(chk, speeds, MAX_SPEEDS)
        models.suggested(chk, speeds)
        if isinstance(st.get("interval_checks"), dict) and isinstance(
                st["interval_checks"].get("intervals"), list):
            models.suggested(st["interval_checks"], speeds)
    except Exception as e:
        raise MergeError("its points do not give tables (%s: %s)"
                         % (type(e).__name__, e))
    return st


def carried_sessions(st, session, new_speeds=(), tol=MERGE_TOL):
    """The sessions that measured the rows a merge would carry over (not
    the rows at a speed measured again)."""
    return sorted(set(
        session_of(x, session) for x in st["report"]
        if not any(same_speed(float(x["speed"]), w, tol)
                   for w in new_speeds)))


def prior_entry(report, name, members, harmonics, period, axes="along",
                fingerprints=None, frames=None, source=None, new_speeds=(),
                model="table", chip=None, where=None, own=None):
    """The stepper's entry of the previous calibration report when new
    points can be merged into it; raises MergeError with the reason.
    members: the motor group now (leader first); harmonics: the ones
    calibrated now; period: the motor's electrical period (mm); axes: how
    this run reads the accelerometer; fingerprints: {member: driver setup
    now}; frames: {member: its group entry now (Motor.group_entry)} for the
    members after the leader; source: the session the tables name;
    new_speeds: this run's (their rows are not carried over); chip,
    where: the accelerometer of this run and its placement (Motor.where),
    None: not compared; own: the motor's harmonics now (harmonics_
    <stepper>; None: any) - HARMONICS= can only select within them."""
    st = entry_of(report, name, source, model)
    try:
        return _prior_entry(report, st, name, members, harmonics, period,
                            axes, fingerprints, frames, new_speeds, chip,
                            where, own)
    except MergeError:
        raise
    except Exception as e:
        raise MergeError("it cannot be read as a calibration report "
                         "(%s: %s)" % (type(e).__name__, e))


def _prior_entry(report, st, name, members, harmonics, period, axes,
                 fingerprints, frames, new_speeds, chip=None, where=None,
                 own=None):
    # per motor after 0.15.2; before: the report's list
    hs = entry_harmonics(report, st)
    if st.get("split"):
        raise MergeError("the tables come from a SPLIT=1 calibration")
    if list(st.get("members") or [name]) != list(members):
        raise MergeError("the motor group changed (then %s)" % " + ".join(
            str(x) for x in st.get("members") or [name]))
    # the rows of a harmonic that is not measured now would have to be
    # dropped at the replaced speeds (losing them) or kept (a plan speed
    # with rows of two sessions and tolerances): refused in this version
    then = sorted(hs)
    if then != sorted(harmonics):
        if own is not None and not set(then) <= set(own):
            # no HARMONICS= brings back a harmonic the motor no longer has
            raise MergeError(
                "it calibrated the harmonics %s on this motor, whose "
                "harmonics are now %s (harmonics_%s)" % (
                    then, sorted(own), str(name).replace(" ", "_")))
        raise MergeError("it calibrated the harmonics %s, this run %s: use "
                         "HARMONICS=%s" % (
                             then, sorted(harmonics),
                             ",".join("%d" % h for h in then)))
    then = st.get("period_mm")
    if not _num(then) or abs(then - period) > 1e-6 * period:
        # speeds are mm/s of the motor: another period, another electrical
        # frequency at the same speed
        raise MergeError("the motor's electrical period changed (%s mm "
                         "then, %g mm now)" % (then, period))
    if report.get("axes", "along") != axes:
        raise MergeError("it was read with AXES=%s, this run with AXES=%s"
                         % (report.get("axes", "along"), axes))
    session = report.get("session")
    stay = [x for x in st["report"] if not any(
        same_speed(float(x["speed"]), w) for w in new_speeds)]

    def origin(x):
        """The session that probed what a staying row holds."""
        return x.get("probed") if inherited(x) else session_of(x, session)

    def again(s=None, rows=None):
        # every staying row that session has a part in: the points it
        # measured and the ones WARM=1 started from it
        rows = rows if rows is not None else [
            x for x in stay if s in (session_of(x, session), origin(x))]
        return ("measure %s mm/s again (include them in SPEEDS=) or "
                "calibrate in full" % fmt(sorted(set(
                    float(x["speed"]) for x in rows))))
    if fingerprints is not None:
        # every session whose rows stay, each against the live setup: the
        # rows a merged report carried over were measured on their own
        for s in carried_sessions(st, session, new_speeds):
            src = st if s == session else (st.get("sources") or {}).get(s)
            if not isinstance(src, dict):
                raise MergeError(
                    "it does not record how the points carried over from "
                    "calibration %s were measured" % s)
            try:
                check_setup(src, list(members), fingerprints, frames or {},
                            s)
            except MergeError as e:
                raise MergeError("%s: %s" % (e, again(s)))
        # ... and the session that probed what WARM=1 took over into a
        # row that stays: a "weak probe response" decided on 1.20 A,
        # taken over at 1.22 A, is not a decision for 1.24 A because the
        # row is 1.22 A's.  Measuring those speeds again replaces the rows
        taken = [x for x in stay if inherited(x)]
        unknown = [x for x in taken if not x.get("probed")]
        if unknown:
            raise MergeError(
                "the points at %s mm/s were started by WARM=1 from an "
                "earlier calibration, and the report does not say which "
                "(it was written before that was recorded), so their "
                "driver setup cannot be checked: %s" % (
                    fmt(sorted(set(float(x["speed"]) for x in unknown))),
                    again(rows=unknown)))
        for p in sorted(set(x["probed"] for x in taken)):
            try:
                check_setup(_recorded(st, name, p, "started by WARM=1 from"),
                            list(members), fingerprints, frames or {}, p)
            except MergeError as e:
                raise MergeError("%s (WARM=1 took points over from that "
                                 "calibration): %s" % (e, again(p)))
    if chip is not None:
        # a skip for want of signal is the accelerometer's verdict: it is
        # carried over only when the one that gave it is the one in use
        # (an accepted correction is the motor's, and stays)
        skips = [x for x in stay if sensor_skip(x)]

        def other(x):
            o = origin(x)
            src = st if o == session else (st.get("sources") or {}).get(o)
            if not o or not isinstance(src, dict):
                return "an accelerometer that is not recorded"
            then, now = src.get("where"), where
            if src.get("accel_chip") != chip:
                return "%s" % (src.get("accel_chip")
                               or "an accelerometer that is not recorded")
            if isinstance(then, dict) and isinstance(now, dict) \
                    and then.get("carriages") != now.get("carriages"):
                return "%s with the carriages in %s" % (
                    chip, then.get("carriages"))
            return None
        bad = [(x, other(x)) for x in skips]
        bad = [(x, why) for x, why in bad if why]
        if bad:
            raise MergeError(
                "the points at %s mm/s were skipped for want of signal "
                "(\"weak probe response\", \"below noise\") with %s, "
                "this run measures with %s: what another accelerometer "
                "could not see says nothing about this one - %s" % (
                    fmt(sorted(set(float(x["speed"]) for x, _ in bad))),
                    " / ".join(sorted(set(why for _, why in bad))), chip,
                    again(rows=[x for x, _ in bad])))
    return st


def sources(prior_st, prior_session, session, now, rows, name):
    """{session: setup_of()} for every session that measured a row of the
    merged report: this run ('now'), the previous report and what that one
    carried over itself.  The next merge checks each against the live
    setup; WARM=1 reads the accelerometer of a carried response from it."""
    old = prior_st.get("sources")
    out = dict(old) if isinstance(old, dict) else {}
    out.setdefault(prior_session, setup_of(prior_st, name))
    out[session] = now
    used = set(session_of(x, session) for x in rows)
    # ... and the sessions a WARM=1 start came from ("probed")
    used.update(x["probed"] for x in rows if x.get("probed"))
    return {k: v for k, v in out.items() if k in used}


def rows(prior_rows, new_rows, new_speeds, source, harmonics,
         tol=MERGE_TOL):
    """Merged report rows: the previous ones (harmonics measured now, not
    at a speed measured again) marked as carried over, plus the new ones.
    Copies; ordered like a calibration's (speed, + before -, harmonic).
    new_speeds: the speeds of this run's plan - a previous speed is dropped
    also when the new point there has no row."""
    out = []
    for x in prior_rows:
        if x.get("h") not in harmonics or any(
                same_speed(float(x["speed"]), w, tol) for w in new_speeds):
            continue
        x = dict(x)
        # carried over once more: the session that measured it stays; a
        # row of the previous report's own run is that report's
        if not x.get("carried"):
            x["measured"] = source
        x["carried"] = True
        out.append(x)
    for x in new_rows:
        x = dict(x, carried=False)
        x.pop("measured", None)
        out.append(x)
    order = {h: i for i, h in enumerate(harmonics)}
    out.sort(key=lambda x: (float(x["speed"]), -int(x["dir"]),
                            order[x["h"]]))
    return out


def measured(report, harmonics):
    """models.build() input from merged rows: every (harmonic, direction)
    has an entry, as in a calibration."""
    out = {(h, d): [] for h in harmonics for d in (0, 1)}
    out.update(models.points_from_report(report, harmonics))
    return out


def build(model, report, speeds, fingerprint, period, harmonics):
    """Tables and notes from merged rows and the merged plan, by the rules
    of a calibration (and of REFIT)."""
    return models.build(model, measured(report, harmonics), speeds,
                        max(speeds), models.low_hold(fingerprint),
                        models.failed_from_report(report, harmonics),
                        models.hold_max(period))
