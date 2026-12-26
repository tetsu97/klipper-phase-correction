# Read-only correction diagnostics. Do not query driver registers here.
# This file may be distributed under the terms of the GNU GPLv3 license.


WAIT_MOTION = "waiting for motion on this motor"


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
