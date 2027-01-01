# High-speed CoreXY trials · 0.18.0-beta.7

**Test an extended H1 profile without replacing your printing profile.**
This beta includes explicit hold and end speeds for H1 and H2. Start with
one independent motor on a standard CoreXY machine. The existing
[Switchwire procedure](SWITCHWIRE.md) still uses its own speeds.

## Install and check

Use an idle printer with an existing working calibration. Back up the
configuration and profiles. Keep the original plugin checkout for rollback.
For a ZIP installation, use the account that owns Klipper. If the plugin
is already linked to a different checkout, first run
`bash install.sh -u --no-moonraker --no-panel` from that checkout while idle.
Keep Moonraker running for the installer’s print check.

```sh
cd ~
unzip klipper-phase-correction-0.18.0-beta.7.zip
cd klipper-phase-correction-0.18.0-beta.7
bash install.sh --no-moonraker --no-panel --no-matplotlib
```

Restart the Klipper service while idle. Confirm `PHASE_CORRECTION_STATUS`
shows **0.18.0-beta.7** before using the options below. Older versions
may ignore parameters. This ZIP leaves the update manager and web panel
alone. Keep the extracted folder in place. To roll back, uninstall the
beta with the same uninstall command, reinstall from the original checkout
and restart the service. No MCU flashing is required.

## Know the speed units

* `SPEEDS`, `MAX_MOTOR_SPEED`, `H1_HOLD`, `H1_END`, `H2_HOLD` and
  `H2_END` use **motor mm/s**. `MAX_SPEED` and `calibration_max_speed`
  limit **toolhead mm/s** during measurement. REFIT changes neither.
* Standard CoreXY motors run at |vx + vy| and |vx − vy|. On a 45° diagonal
  at 400 mm/s one motor reaches 566 mm/s. On a straight X move at the
  same speed both run at 400. A single-motor test isolates one diagonal.
* Harmonic frequency is order × motor speed / electrical period in mm.
  With a 0.8 mm period and 3200 samples/s the plugin uses up to 1200 Hz.
  At 400 motor mm/s H1 and H2 are 500 and 1000 Hz. At 566 they are
  707.5 and 1415 Hz. Use your own period and measured sample rate.
  Prefer actual measurements whenever possible.

## Create trial profiles without motion

Use a fresh single-motor `AXES=along` calibration with matching drivers,
all configured harmonics and default fades. Shared motors, joint, split,
warm, kept and merged data are excluded. Pick an unused output name for
each file. Substitute your report name and motor throughout. The following
examples assume a last planned motor speed of 280 mm/s.

```text
PHASE_CORRECTION_REFIT STEPPER=stepper_y REPORT=calibration-YYYYMMDD-HHMMSS.json MODEL=table OUT=base.json MAX_MOTOR_SPEED=280
PHASE_CORRECTION_REFIT STEPPER=stepper_y REPORT=calibration-YYYYMMDD-HHMMSS.json MODEL=table OUT=trial-h1.json MAX_MOTOR_SPEED=280 EXTRAPOLATION=high_speed H1_HOLD=580 H1_END=640
```

Review the console output for **each direction**. Only after a successful
H1 comparison, optionally create the same trial with H2 extended separately.

```text
PHASE_CORRECTION_REFIT STEPPER=stepper_y REPORT=calibration-YYYYMMDD-HHMMSS.json MODEL=table OUT=trial-both.json MAX_MOTOR_SPEED=280 EXTRAPOLATION=high_speed H1_HOLD=580 H1_END=640 H2_HOLD=410 H2_END=460
```

* HOLD keeps the last coefficient through that speed. END is where its
  amplitude reaches **zero**. Supply a complete pair per requested order.
  HOLD must be at least 1.05 times the last selected planned speed.
  END must exceed HOLD and 1.25 times that planned speed.
* Each direction needs three accepted final planned points, with maximum
  complex difference from the last point of 35% for H1 and 25% for H2.
  All other orders and ineligible directions retain their standard fade
  or earlier zero. The same 32-knot and correction limits apply.
* If an entire requested order fails the stability check, REFIT reports
  an error and writes nothing. An older file with that name could still
  exist. Do not test a stale file. Check the message for each direction.
  A missing speed has no sample. A rejected measurement can indicate weak
  response, noise or inconsistent probes. An excessive scatter means the
  last three accepted coefficients vary too much for this experiment. If H2 fails, continue with H1 alone.
  The three examples use the same cutoff and exclude inserted gap points.
  See [REFIT details](docs/calibration.md#experimental-h1-fade).

## Compare at known speeds first

**VERIFY moves the printer.** Use a homed, idle machine with clear travel
and supervise it. Stay within known mechanical and firmware limits.
Leave compression, link guard, current and acceleration settings unchanged.
Do not use FORCE or SAVE for these tests. The sample below assumes
the listed motor speeds are already proven on your printer. Replace them
as needed. A useful first experiment is a lower calibration cutoff and
a comparison inside the original measured range.

```text
PHASE_CORRECTION_VERIFY STEPPER=stepper_y SPEEDS=220,280,300 REPEATS=3 ARMS=off,on,file:base.json,file:trial-h1.json
```

Increase the test range in stages only where the machine supports it.
To compare both extensions, append `,file:trial-both.json` to ARMS.
The example H2 extension is already zero above 460 motor mm/s. Check
the actual accepted speeds in the report. VERIFY may skip a speed
for travel or velocity limits. A skipped speed provides no evidence.
Stop on unexpected noise, motion, timing faults or link warnings.

The REFIT examples write separate files. VERIFY interleaves the arms and
restores the original tables. Check status and the original profile after
the trial. This procedure never makes the extension the printing default.

## Read the result and optionally compare sound

In individual-motor VERIFY reports containing a high_speed file, every
row has `trial_cruise` (start and end in printer time) and `period_mm`.
A trial file row includes `trial_coefficients` with nominal frequency
and complex [real, imaginary] correction in radians. These values include
the upper fade and precede low-speed blending, trim and compression.
Check `out_of_band` before using `disp_h`. An out-of-band zero is a
placeholder. Inspect the broader band, disturbed strokes and link report.
For paired comparisons, keep motor, speed, direction and repeat together.

### Compare two profiles from the same run

On a computer with Python 3.9+ and NumPy, run the following from the
extracted release folder. Use the exact arm names in the report. Choose
the standard capped profile to test the benefit of extending correction,
or the H1 file to measure the extra benefit of H2.

```sh
python3 tools/trial_compare.py verify-YYYYMMDD-HHMMSS.json --reference file:base.json > vs-base.csv
python3 tools/trial_compare.py verify-YYYYMMDD-HHMMSS.json --reference file:trial-h1.json > vs-h1.csv
```

The default reference is the first arm. For each motor, start with
`direction=both`, `metric=disp_harm` and `motor_mm_s=all`. Negative
`change_pct` means lower vibration. The total follows VERIFY's paired
log-speed average. Inspect each speed and direction, then check
`disp_band` (broader vibration) and the separate orders. A 95% interval
spanning zero leaves the direction of change uncertain.

Only positive pairs measured in the same repeat, direction and speed
count. Missing or out-of-band orders have no row at that speed. Compare
pair counts before interpreting totals across orders. The tool excludes
disturbed pairs as VERIFY does. Repeat the test if
`retained_disturbance` is true. An incomplete set of arms or a duplicate
stroke is an error.

### Example from a cold CoreXY test

We limited calibration data to 100 motor mm/s and tested 115, 145 and
175 motor mm/s, all within a previously measured range. H1 held through
180 and faded to zero at 220. H2 held through 150 and faded to zero at
190. Both motors qualified in both directions. Five profiles, both
directions and three repeats produced 180 strokes. The printer ran
0.17.0 VERIFY with tables generated by beta.4.

| Reduction in harmonic displacement vs OFF | stepper_x | stepper_y |
|---|---:|---:|
| Standard fade from the capped data | 6.0% | 8.3% |
| Extend H1 | 81.4% | 51.3% |
| Extend H1 and H2 | 91.3% | 84.7% |
| Original calibration through 280 mm/s | 91.6% | 84.2% |

At 145 mm/s on stepper_y, harmonic displacement was 0.578 µm with
correction off, 0.579 µm with H1 extended and 0.070 µm with both
extended. H2 dominated at this speed. Broadband results were less
conclusive. At 145 mm/s on stepper_x, extending both orders increased
broadband displacement by 7.6% against the capped profile. This test
covered one printer and did not measure sound or travel at 400 mm/s.

### Optional audio comparison

Optionally record one continuous mono 16- or 32-bit PCM WAV at 48 kHz,
with fixed gain and position, no AGC or noise reduction. Note the WAV
time at the center of the first and last **measured cruises**, excluding
preflight and travel. On a computer with Python and NumPy, replace the
example timestamps with those two centers in seconds.

```sh
python3 tools/trial_audio.py verify-YYYYMMDD-HHMMSS.json recording.wav --first 5.42 --last 182.73 > comparisons.csv
```

The tool runs offline. It aligns the two anchors linearly and uses the
central 80% of the shorter cruise per pair. Check the alignment at several
intermediate speeds. With a Hann window it compares unweighted 45 Hz to
10 kHz levels and resolvable H1/H2/H4/H8 bands (±3% or two bins, whichever
is wider). Negative deltas indicate a reduction relative to OFF. The
displacement column stays blank when unavailable. Review rows flagged
disturbed and check the noise floor separately. Relative dBFS depends on
the recording setup. A quieter microphone recording alone cannot establish
a mechanical improvement outside the accelerometer band.

### Comparing strokes at the sensor limit

If an order falls outside the measured band on only some strokes at
the same motor speed, VERIFY excludes that order from the harmonic
totals for that motor and speed across all arms. The report lists
these exclusions in `mixed_band`. Individual `disp_h` measurements
and their `out_of_band` flags are preserved. The offline comparison
tool applies the same rule to older reports. Results describe only
the common measurable orders. Use the per-order counts to check
coverage before comparing different speeds.

## Optional H2 experiment with a measured control (beta.5)

Use this offline experiment to test an H2 extension when all three final
measurements succeeded but their complex scatter exceeds 25%. A failed,
missing or zero final measurement does not justify an extension. Use a
fresh single-motor ALONG calibration with the default fade. Choose an
exact planned motor speed from 80 through 150 mm/s, preferably below the
last measured speed so the test stays within a known range.

```sh
python3 tools/h2_trial.py prepare calibration-YYYYMMDD-HHMMSS.json stepper_x 80 new-trial
```

The output directory must be new. The tool excludes gap probes and all
measurements above the cutoff. It requires at least one ordinary H1 or
H2 hold. Both files keep these eligible holds through 245 motor mm/s
and fade to zero at 280. Only the directions printed by the tool change
between files. In those directions the control keeps the normal H2 fade.
The other file transitions to a reduced estimate by 1.1 times the cutoff,
holds to 245 and reaches zero at 280. These are table boundaries, not
suggested test speeds.

The estimate combines 85% of each accepted correction with 15% of its
linear cancellation estimate. It favors higher speeds and downweights
outliers using three Cauchy reweighting passes. At least three samples
must agree within the estimator scale. The result cannot exceed the
largest of the final three magnitudes or depart from the endpoint phase
by 0.2 rad or more. These are experimental limits from one machine.

Copy the two JSON files to the profile directory under unused names.
Keep the originals separate. Use only VERIFY file arms on the same
driver setup. Beta.5 rejects these files for live profile loading.
Older versions lack this protection. Never use FORCE or replace a
printing profile with these files. Follow the motion precautions above.
Example for a machine already checked at these motor speeds:

```text
PHASE_CORRECTION_VERIFY STEPPER=stepper_x ARMS=file:h2-hold.json,file:h2-fill.json SPEEDS=85,93,115,145 REPEATS=3
```

Download the VERIFY report and run the review with Python 3 and NumPy.
Pass the exact control and trial arm names in that order.

```sh
python3 tools/h2_trial.py review verify-YYYYMMDD-HHMMSS.json file:h2-hold.json file:h2-fill.json > review.csv
```

Each row compares a single motor, direction and speed. Negative change
means lower displacement. The intervals are pointwise 95% t intervals on
paired log ratios over repeats, without adjustment for multiple tests.
At least three complete repeats are required. The review flags disturbed
data, link warnings, missing coverage and a weak H2 reference. A clear
increase in H2, combined harmonic displacement or broadband displacement
is flagged as `worse`. An `improved` row requires both H2 and combined
harmonic upper bounds below zero and no clear broadband increase.
Check the broadband interval and the separate `H1_check` column. A
`rise` means the lower H1 bound is above zero, even if the combined
result improved. Investigate that speed before extending H2. This
additional diagnostic leaves the primary comparison unchanged.
An unchanged direction serves
as a control for repeatability. With trial coefficient telemetry, equal
coefficients are labelled `control` and changes outside H2 are rejected.
For older reports, check which directions changed in the profiles yourself.
Compare the speeds actually reported
against the requested list. No result approves an unmeasured speed,
quantifies sound pressure or automatically installs a profile.
