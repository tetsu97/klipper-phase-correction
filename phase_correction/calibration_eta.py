# Display-only estimates for repeated full calibrations.
# This file may be distributed under the terms of the GNU GPLv3 license.
import math
from statistics import median


def plan_key(cal, plans):
    """Match the original plan before adaptive points are added."""
    if (cal.joint_run or cal.merge or cal.warm or cal.split or cal.axes3d
            or cal.idex is not None or cal.model != "table"
            or any(len(plans[n]) < 10 or len(cal.motors[n].members) != 1
                   for n in cal.leaders)):
        return None
    tracks = tuple((n, tuple(cal.hs_of(n)), cal.motors[n].accel,
                    tuple((v, distance) for v, distance in plans[n]))
                   for n in cal.leaders)
    return (tracks, tuple(cal.center), getattr(cal, "z", None), cal.accel,
            getattr(cal, "travel_speed", None), cal.raw is not None,
            cal.gaps, cal.robust, cal.robust_h2, cal.robust_adaptive,
            cal.robust_end, cal.robust_h2_verify, cal.robust_repair)


class CalibrationETA:
    """Remember time remaining at the start of each ordinary speed.

    Match by motor and speed. An extra check on the first motor can
    shift every subsequent progress index. Keep only completed runs
    in memory on this printer, with no report reads in the motion path.
    """
    def __init__(self, history, key):
        self.key = key
        self.previous = [times for plan, times in history if plan == key][-3:]
        self.starts = {}

    def mark(self, motor, speed, elapsed):
        key = motor, speed
        self.starts[key] = elapsed
        values = [times[key] for times in self.previous if key in times]
        return median(values) if values else None

    def complete(self, history, duration):
        remaining = {k: duration-t for k, t in self.starts.items()}
        if (not remaining or not math.isfinite(duration) or duration <= 0
                or any(not 0 < t <= duration for t in remaining.values())):
            return history
        return (history + [(self.key, remaining)])[-8:]
