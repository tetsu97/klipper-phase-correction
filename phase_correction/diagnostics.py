# Read-only correction diagnostics. Do not query driver registers here.
# This file may be distributed under the terms of the GNU GPLv3 license.


WAIT_MOTION = "waiting for motion on this motor"


def driver_context(st):
    """Use only the last status Klipper already collected."""
    try:
        cached = st.tmc.get_status(None)
    except Exception:
        return ""
    if not isinstance(cached, dict):
        return ""
    parts = []
    temp = cached.get("temperature")
    if isinstance(temp, (int, float)):
        parts.append("driver %.1f C" % temp)
    flags = cached.get("drv_status")
    if isinstance(flags, dict):
        warnings = [k for k in ("otpw", "ot", "s2ga", "s2gb", "s2vsa", "s2vsb")
                    if flags.get(k)]
        if warnings:
            parts.append("WARNING cached driver flags " + ", ".join(warnings))
    return ", ".join(parts)


def inactive_reasons(pc):
    """Explain inactive motors, including a blocker elsewhere in their group.

    'active' remains the actual wrapper attachment. During a measurement
    the plugin deliberately detaches or substitutes tables for some runs.
    """
    if pc.progress is not None or pc.calibrating is not None or pc._measuring:
        return {}
    out = {}
    for name, st in pc.steppers.items():
        if pc.broken:
            out[name] = "plugin disabled"
        elif st.attached and pc.enabled:
            continue
        elif pc.profile_error:
            out[name] = "profile could not be loaded"
        elif not pc.store.has(name):
            out[name] = "no calibration tables"
        elif pc.user_choice is False:
            out[name] = "disabled by command"
        elif not pc.enabled and not pc.auto_enable:
            out[name] = "automatic activation disabled"
        else:
            out[name] = _unit_reason(pc, name)
    return out


def _unit_reason(pc, name):
    for member in pc.unit_of(name):
        prefix = "" if member == name else member + " in this group: "
        if not pc.store.has(member):
            return prefix + "no calibration tables"
        if not pc.forced and member in pc.profile_problems:
            return prefix + "profile mismatch"
        st = pc.steppers.get(member)
        if st is None:
            return prefix + "stepper unavailable"
        if st.reversed or st.stuck:
            return prefix + "driver phase check failed"
        if not st.ref_ok:
            return prefix + "phase reference mismatch"
        if st.reference() is None:
            return prefix + "waiting for motor phase reference"
    if not pc.enabled:
        return "waiting for automatic activation"
    return WAIT_MOTION


class PrintWarning:
    """One advisory per file print after a sustained loss of correction."""

    def __init__(self):
        self.job = self.duration = self.since = None
        self.said = False

    def update(self, pc, stats, now):
        state = stats.get("state")
        if state not in ("printing", "paused"):
            self.job = self.duration = self.since = None
            self.said = False
            return
        job, duration = stats.get("filename"), stats.get("total_duration", 0.)
        if job != self.job or (self.duration is not None
                               and duration < self.duration):
            self.said = False
            self.since = None
        self.job, self.duration = job, duration
        if self.said:
            return
        # The startup timer already explains a pending auto-enable. A
        # deliberate DISABLE, a pause and homing are not failures.
        if (state != "printing" or pc.broken or pc.user_choice is False
                or (not pc.auto_enable and not pc.enabled)
                or (not pc._auto_done and pc.store.has() and not pc.enabled)
                or pc.homing_muted()):
            self.since = None
            return
        # A parked motor may stay detached for a whole print.
        off = {k: v for k, v in inactive_reasons(pc).items()
               if v != WAIT_MOTION}
        if not off:
            self.since = None
            return
        if self.since is None:
            self.since = now
        if now - self.since < 10.:
            return
        self.said = True
        return ("phase_correction: this print has no correction on %s. "
                "Check PHASE_CORRECTION_STATUS. The print continues."
                % ", ".join("%s (%s)" % item for item in off.items()))


def record_verification(pc, report):
    """Remember only complete OFF/ON measurements of the current tables."""
    if (report.get("sweep") or report["arms"][:2] != ["off", "on"]
            or not hasattr(pc, "_verification_ids")):
        return
    ids = pc.tables_ids()
    moves = report.get("moves") or {}
    results = report["by_arm"].get("on", {})

    def complete(key):
        cells = results.get(key, {}).get("disp_harm", {}).get("cells")
        return cells and all(c["blocks"] >= 2 and c["pairs"] >= c["blocks"]
                             and c["change"] is not None and None not in c["ci"]
                             for c in cells)

    def remember(members):
        if all(ids.get(m) for m in members):
            # RESTORE can bring back an earlier profile. Retain each
            # distinct verified combination once, without the report.
            pc._verification_ids.add(frozenset(
                (m, ids[m], pc.trim_gain(m)) for m in members))

    if moves:
        # A single move cannot stand in for the other directions.
        if all(complete(key) for key in moves):
            remember({m for move in moves.values() for m, _ in move})
        return
    for name in results:
        if complete(name):
            remember(report["groups"].get(name, [name]))


def readiness(pc):
    """Static checks only. Never move, probe a driver or change a pause."""
    checks = pc.guide_ready()
    blockers = [text for level, text in checks if level == "block"]
    warnings = [text for level, text in checks if level == "warn"]
    summary = " / ".join(blockers)
    if not blockers:
        summary = "passed with warnings" if warnings else "passed"
        summary += ". Clear the bed. Sensor and driver checks run at start."
    lines = ["Calibration checks: " + summary]
    lines.extend("Check: " + text for text in warnings)
    off = inactive_reasons(pc)
    ids = pc.tables_ids()
    current = {(n, ids.get(n), pc.trim_gain(n)) for n in pc.names}
    # All members of a group or MOVES run must still match together.
    verified = {n for snapshot in pc._verification_ids if snapshot <= current
                for n, _, _ in snapshot}
    for name in pc.names:
        st = pc.steppers.get(name)
        if st is None:
            lines.append("%s: stepper unavailable" % name)
            continue
        phase = "known" if st.reference() is not None else "unknown"
        setup = ("missing tables" if not ids.get(name) else
                 "setup mismatch" if name in pc.profile_problems else
                 "tables present")
        active = "attached" if st.attached else off.get(name, "detached")
        checked = "verified" if name in verified else "no matching VERIFY"
        lines.append("%s: %s, phase %s, %s, %s since restart" %
                     (name, setup, phase, active, checked))
        detail = driver_context(st)
        if detail:
            lines.append("%s: %s" % (name, detail))
    for member, group in pc.group_offsets().items():
        if group["offset"] is not None:
            lines.append("%s relative to %s: %.4f rad" %
                         (member, group["leader"], group["offset"]))
    if pc.kinematics_name == "extended_corexy":
        lines.append("Check motor groups with groups: auto. For coupled "
                     "motors use CALIBRATE JOINT=1 POSITIONS=2 and "
                     "VERIFY MOVES=1.")
    return "\n".join(lines)
