# Default measuring speeds (no numpy: also used by the status object that
# the web panels read to prefill their speed choice).
#
# The defaults are electrical frequencies; times the motor's electrical
# period (0.8 mm for a 1.8 deg motor with rotation_distance 40) they give
# motor speeds in mm/s.
#
# This file may be distributed under the terms of the GNU GPLv3 license.

# 12.5 and 18.125 Hz (10 and 14.5 mm/s at 0.8 mm) since 10. 12. 2026:
# below the lowest calibrated speed the tables hold that speed's value,
# and the held H1 / H4 overshot or missed there (a community AWD
# calibration from 20 mm/s: H1 at 10 mm/s 6 -> 12 um; Phoenix MINI with
# them measured: H4 at 10 mm/s 12-27 -> 0.1-1.1 um, two AWD pairs
# -57 / -60 % -> -90 / -84 %).
CAL_FE = (12.5, 18.125, 25, 37.5, 50, 65, 80, 100, 125, 150, 187.5, 225,
          275, 350)
# Evenly spaced on a log axis (#27: a constant ratio of 28^(1/9), about
# 1.45), 12.5 to 350 Hz.  The calibration measures the lowest one too
# (12.5 Hz); H1 there is often below the accelerometer's noise and then
# held from the next measured speed (the verification says so).
VER_FE = tuple(round(12.5 * 28 ** (i / 9.0), 2) for i in range(10))
FMAX_FRACTION = 0.375  # usable accelerometer band (1200 Hz @ 3200 Hz ODR)
MAX_SPEEDS = 31        # profiles.NSPD - 1: a slot is kept for the taper point


def sensor_limit(fs, chip_name=None):
    """Hz. The experimental Kalico icm426xx sets its AAF to 3979 Hz.
    Apply both limits. Filter cutoff alone does not establish accuracy.
    """
    limit = FMAX_FRACTION * fs
    if (chip_name or "").split()[:1] == ["icm426xx"]:
        return min(limit, 3979.)
    return limit


def default_speeds(period_mm, fe):
    """Motor speeds (mm/s) of the default electrical frequencies."""
    return [round(f * period_mm, 1) for f in fe]


# Measured durations (black2, 300 mm bed) for the time estimates of the
# commands and the panels: one calibration speed (both directions, probes
# and refine runs included), one verification or MSLUT cruise.
CAL_SEC_PER_SPEED = 30.0   # 5. 12. 2026, settle + ping-pong: 705 s / 24 speeds
# SPLIT=1, per speed of a pair: 9. 12. 2026 Phoenix MINI (IDEX, AWD
# pairs): 11 speeds in 11.7-12.1 min, 13 speeds in 14.3-17.3 min
SPLIT_SEC_PER_SPEED = 65.0
VER_SEC_PER_RUN = 2.1     # 5. 12. 2026: 802 s / 384 runs
LUT_SEC_PER_RUN = 4.0
