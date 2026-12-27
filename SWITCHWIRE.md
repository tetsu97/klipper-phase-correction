# Voron Switchwire · 0.18.0-beta.3

**Beta.3** adds a read-only [H1 and H2 preview and optional file comparison](docs/calibration.md#experimental-h1-fade). The steps below use the original fade. Please run them first. The ZIP instructions skip the optional web panel.

**Experimental, tested offline.** The first hardware trials should be cold, supervised and on an empty printer. Please start with XZ. The simulated sensor results do not predict print quality.

## Who can test

* Standard Klipper or Kalico `kinematics: corexz` with exactly one stepper each for X, Y and Z. No hybrid, limited, additional rails or screw-driven Z.
* Working homing and known travel limits, UART/SPI Trinamic drivers on the selected motors, a rigid three-axis accelerometer on the toolhead with correct X and Z mapping. Use the same axis conventions as Klipper. Check the sensor and cable clearance first.
* Recommended Klipper 0.14+ or Kalico 2026.12+, GCC and NumPy in the Klipper environment. See [requirements](docs/installation.md#requirements).

## Install the ZIP

These steps are for a fresh installation. Back up your configuration and existing profiles. Use the account that owns Klipper. Finish or cancel any print before installing, removing or restarting. Upload the ZIP to the home directory of the printer host.

```sh
cd ~
unzip klipper-phase-correction-0.18.0-beta.3-switchwire.zip
cd klipper-phase-correction-0.18.0-beta.3-switchwire
bash install.sh --no-moonraker --no-panel --no-matplotlib
```

The installer needs a reachable Moonraker to check the printer is idle. If the firmware checkout is elsewhere, set `KLIPPER_PATH` to that directory. Leave the extracted folder in place. The plugin links to it. This build uses the console and leaves the update manager and web server alone.

**Existing installation** — record the original folder, config and profile. With the printer idle, run `bash install.sh -u --no-moonraker --no-panel` from the original checkout before installing this ZIP. Keep that checkout for rollback. Avoid updates during testing. The installer refuses a link to another copy.

## Set up XZ

Add one section in printer.cfg or edit the existing one. Replace `adxl345` with the exact sensor name, for example `adxl345 head`. Use a separate, writable results folder for this beta. Adjust the example path for your printer instance.

```ini
[phase_correction]
steppers: stepper_x, stepper_z
accel_chip: adxl345
auto_enable: False
results_dir: ~/printer_data/config/phase_correction_switchwire
```

Restart the **Klipper service** while idle. A console RESTART can leave old Python code loaded. Check the printer is ready and the accelerometer responds. No MCU flashing is required.

## First cold test

1. Clear the full bed, the toolhead path and the moving gantry. Check for probe docks, clips, cables and any custom obstructions. Keep emergency stop accessible. Home normally, then run `PHASE_CORRECTION_CHECK`. Confirm that all axes are homed, both phases are known and the reported Z range is clear. Stop if you see any blocker. A CoreXZ path reminder is expected.
2. Run the following **one line at a time**. Wait for each result. Do not start verification after a failed calibration.

```gcode
PHASE_CORRECTION_CALIBRATE SPEEDS=20,40,60 ACCEL=600 TRAVEL_SPEED=40
PHASE_CORRECTION_VERIFY SPEEDS=20,40,60 ACCEL=600 TRAVEL_SPEED=40 REPEATS=3
PHASE_CORRECTION_CHECK
PHASE_CORRECTION_DISABLE
```

The head moves to the calibration height first, then to the XY centre. Each belt motor runs separately along its own XZ diagonal. Expect repeated **up and down** movement. A successful calibration saves and enables the profile immediately. `auto_enable: False` keeps it off on the next service start. VERIFY restores the previous state. The final DISABLE turns correction off after this trial.

**Stopping** — `PHASE_CORRECTION_STOP` requests a stop after the current stroke. For an imminent collision or uncontrolled motion use the printer’s emergency stop immediately. Stop testing if a belt skips, the position drifts, the accelerometer loses samples or the head moves unexpectedly. Do not print with an unverified profile.

## Limits and optional Y

The centre defaults to halfway through the usable Z range. The lower bound is the larger of zero and Z minimum, plus at least 10 mm. The same clearance applies below Z maximum. A larger `calibration_margin` increases both. An explicit `Z_HEIGHT` chooses the centre. The planner also needs room for acceleration and braking.

An isolated XZ motor at 100 mm/s moves the Z axis at 50 mm/s. Faster points will be skipped on a machine configured with that Z limit. Leave the printer limits unchanged. The short trial only covers motor speeds up to 60 mm/s. It does not impose a speed limit on normal prints.

After XZ passes, a tester with a second accelerometer mounted on the bed can edit the same section. Keep the toolhead setting and replace the steppers line. Adapt both chip names to match the configuration.

```ini
steppers: stepper_x, stepper_z, stepper_y
accel_chip: adxl345 head
accel_chip_stepper_y: adxl345 bed
```

Restart the service, home, CHECK and repeat the cold test. Keep the bed cable clear. A shared sensor name for the head and bed is refused in a combined run. For this beta use isolated CALIBRATE and VERIFY only. Advanced motion tests, including JOINT, MOVES, SPLIT, LUT, measured TRIM and external comparisons, are disabled on CoreXZ.

## What to send back

* Printer and modifications, firmware version, drivers, microsteps, rotation distances, Z limits and sensor mounts.
* CHECK output before and after, plus `calibration-*.json` and `verify-*.json` from the beta results directory. Include the exact command and relevant klippy.log excerpt if anything failed. Review the files for private information before sharing.
* Tell us about the direction of travel, noise, skipped points, drift or loss of position. After the cold test, homing, probing, first-layer repeatability and matching prints with correction off and on are especially useful. Only proceed if the cold run was clean and you have reviewed the results.

## Remove or roll back

With the printer ready and idle, disable correction, then run from the beta directory.

```sh
bash install.sh -u --no-moonraker --no-panel
```

Restore the original printer.cfg and, if applicable, the previous installation using its original installer from its own checkout. For a first installation remove the added section. Restart the Klipper service and check readiness. Keep the beta reports separate. Version 0.17.0 cannot calibrate the XZ pair.
