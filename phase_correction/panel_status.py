# Status fields shared with Moonraker and the web panel.
# This file may be distributed under the terms of the GNU GPLv3 license.
from . import diagnostics, plots, speeds


def speed_options(cfg, kinematics, periods, factors):
    """Default measurement plans for the leaders of configured groups."""
    defaults = {}
    for name, period in periods.items():
        defaults[name] = {
            "calibration": speeds.default_speeds(period, speeds.CAL_FE),
            "verify": speeds.default_speeds(period, speeds.VER_FE),
            "period_mm": round(period, 4), "un": factors.get(name)}
    return {
        "calibration": cfg["speeds"],
        "verify": cfg["verify_speeds"],
        "max_speed": cfg["max_speed"],
        "max_points": speeds.MAX_SPEEDS,
        "merge": True,      # CALIBRATE MERGE=1 (the panel's button)
        "kinematics": kinematics,
        "sec_per_speed": {
            "calibration": speeds.CAL_SEC_PER_SPEED,
            # a pair with SPLIT=1 (an estimate)
            "split": speeds.SPLIT_SEC_PER_SPEED,
            # default VERIFY: 2 directions x 2 arms x 3 repeats
            "verify": round(12 * speeds.VER_SEC_PER_RUN, 1)},
        "defaults": defaults}


def snapshot(pc, version):
    """Collect plugin state. The webhook boundary converts it to plain types."""
    root, rel = pc.results_root
    sensors = pc.accel_status()
    inactive = diagnostics.inactive_reasons(pc)
    return {"version": version,
            "enabled": pc.enabled,
            "active": {n: st.attached for n, st in pc.steppers.items()},
            "inactive_reasons": inactive,
            "waiting_motion": [n for n, reason in inactive.items()
                               if reason == diagnostics.WAIT_MOTION],
            "steppers": list(pc.names),
            "harmonics": list(pc.harmonics),
            # per stepper: harmonics, or its group's harmonics_<leader>
            "motor_harmonics": {n: pc.harmonics_of(n)
                                for n in pc.names},
            "calibrating": pc.calibrating,
            "groups": {g[0]: list(g) for g in pc.groups if len(g) > 1},
            "trim": {n: round(pc.trim_gain(n), 4) for n in pc.names
                     if pc.trim_gain(n) != 1.0},
            "group_notes": list(pc.group_notes),
            "profile": pc.profile_path,
            "profile_ok": not pc.profile_problems,
            "profile_problems": {n: list(v) for n, v in
                                 pc.profile_problems.items()},
            "profile_notes": {n: list(v) for n, v in
                              pc.profile_notes.items()},
            "profile_error": pc.profile_error,
            "forced": pc.forced,
            "models": {n: (pc.store.provenance[n] or {}).get("model")
                       for n in pc.names},
            "capabilities": pc.caps,
            "reversed": [n for n, st in pc.steppers.items()
                         if st.reversed],
            "stuck": {n: st.stuck for n, st in pc.steppers.items()
                      if st.stuck},
            "saved": (pc.profile or {}).get("saved"),
            "broken": pc.broken,
            "link": pc.guard.status() if pc.guard else {},
            "progress": pc.progress,
            "recent": pc.recent,
            "live": pc.live,
            "last_report": pc.last_report,
            "last_run": pc.last_run,
            "tables_id": pc.tables_ids(),
            "tables_id_profile": pc.status_profile_ids(),
            # the calibration session each motor's tables come from
            # (the report MERGE=1 merges into), or None
            "sources": {n: (pc.store.provenance.get(n) or {}).get(
                "source") for n in pc.names},
            # per motor (group leader): what its tables are and
            # whether MERGE=1 / SPLIT=1 are possible (the panel's
            # Calibrate dialog)
            "calibrate": pc.calibrate_status(),
            "previous": pc.previous_status(),
            "compare_previous": True,
            "verify_midpoints": True,
            "checks": {"numpy": pc.has_numpy,
                       "accelerometer": bool(pc._accel_chips) or any(
                           a["found"] for a in sensors.values()),
                       "accel": sensors,
                       "auto_enable": pc.auto_enable},
            "results_root": root,
            "results_path": rel,
            "plots": plots.status(),
            "speeds": pc.speed_status(),
            "settings": pc.settings_status()}
