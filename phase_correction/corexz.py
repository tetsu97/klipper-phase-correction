# Standard Klipper/Kalico CoreXZ only. No numpy needed for CHECK.
# This file may be distributed under the terms of the GNU GPLv3 license.
import math

from . import accel

DIRECTIONS = {"stepper_x": (0.5, 0., 0.5),
              "stepper_z": (0.5, 0., -0.5),
              "stepper_y": (0., 1., 0.)}
MODES = ("CoreXZ beta supports isolated CALIBRATE and VERIFY only. "
         "Omit JOINT, SPLIT, MOVES and LUT options.")


def layout(kin):
    names = sorted(s.get_name() for s in kin.get_steppers())
    if (type(kin).__name__ != "CoreXZKinematics"
            or names != sorted(DIRECTIONS)):
        raise ValueError("CoreXZ beta needs standard corexz with exactly "
                         "stepper_x, stepper_y and stepper_z")


def z_range(lo, hi, margin):
    # position_min may be below the bed to accommodate a Z probe.
    if not all(math.isfinite(x) for x in (lo, hi, margin)):
        raise ValueError("CoreXZ needs finite Z limits and margin")
    clearance = max(10., margin)
    bottom, top = max(0., lo) + clearance, hi - clearance
    if top <= bottom:
        raise ValueError("CoreXZ has no Z travel after %.1f mm clearance"
                         % clearance)
    return bottom, top


def height(bounds, requested):
    bottom, top = bounds
    if requested is None:
        return (bottom + top) * 0.5
    if not bottom < requested < top:
        raise ValueError("CoreXZ Z_HEIGHT must be between %.1f and %.1f mm "
                         "with room for both halves of a stroke" % bounds)
    return requested


def check_sensors(sensors):
    # Use the actual choices, including command overrides for this run.
    for name, row in sensors.items():
        if not row.get("found") or accel.ambiguous(row["source"]):
            raise ValueError("CoreXZ needs an unambiguous accelerometer "
                             "for %s. Set accel_chip_%s" % (name, name))
    bed = sensors.get("stepper_y")
    if bed and any(bed["chip"] == row["chip"] for name, row in sensors.items()
                   if name != "stepper_y"):
        raise ValueError("CoreXZ Y needs a separate bed accelerometer. Set "
                         "accel_chip_stepper_y or measure Y separately")


def preflight(pc, status, sensors):
    layout(pc.toolhead.get_kinematics())
    check_sensors(sensors)
    bounds = z_range(status["axis_minimum"][2], status["axis_maximum"][2],
                     pc.cal_cfg["margin"])
    z = height(bounds, pc.cal_cfg["z_height"])
    return ("CoreXZ beta: default centre Z%.1f, strokes within Z%.1f..%.1f. "
            "Clear the full XZ path and check sensor mounts. Actual stroke "
            "lengths and speeds are checked at start." % ((z,) + bounds))
