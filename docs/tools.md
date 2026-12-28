# Offline tools

Scripts in `tools/` that run on any computer with Python 3 (`vfa_scan.py`
also needs numpy and Pillow, `raw_lockin.py` numpy, `readme_figures.py`
matplotlib). None of them
talks to the printer, except `audio_ab.py run`: it reads the printer's
state through Moonraker and, with `--go`, sends ENABLE / DISABLE and
measuring moves. Run them as
`python3 tools/<script> ...`.

| Script | Use |
|---|---|
| `bench_phase_sk.py` | Build and time both C lookup paths with GCC, including a check for identical output on the workload. Runs offline with the supplied test stubs. |
| `verify_speeds.py <directory>` | Experimental ranking of extra diagnostic speeds from earlier calibrations of one printer. |
| `diag_eval.py verify-*.json` | Tables from verification reports: mean displacement per arm and speed (total and per harmonic), every arm paired against the first arm and against `on`, the repeat-to-repeat scatter (noise floor), host→MCU bytes per arm, and the diagnostic checks below. Use it for verifications with more than two `ARMS=`. |
| `mslut.py decode` / `mslut.py wave H4=0.008 H8=-0.004` | Decode the Trinamic microstep table (MSLUT) and generate `driver_MSLUT*` / `driver_W*` / `driver_X*` / `driver_START_SIN*` config lines for a static angle offset of H4/H8 (the only harmonics a quarter-wave table can carry, phase 0 or 180°). The offset is added to Klipper's default table; 1 LSB ≈ 4 mrad. It also prints the offset the rounded table really produces. A changed table invalidates the calibration (the fingerprint records it). Normally `PHASE_CORRECTION_CALIBRATE_LUT` prints these lines for you; try a table first with the verification arm `lut:h4=E` (see [calibration](calibration.md)). |
| `static_fit.py calibration-*.json` | Per motor, harmonic and direction: the constant correction the `static` model makes from a calibration report, and on how many speeds it rests. `PHASE_CORRECTION_REFIT MODEL=static` applies the same on the printer. |
| `vfa_test.py out.gcode --start "PRINT_START BED=100 HOTEND=250" --center 150,150 --max-accel 10000` | G-code for a blind ON/OFF print test, see below. |
| `vfa_scan.py wall.png --dpi 2400 --cols ... --rows ...` | Brightness profile along one wall of that print (scan or macro photo with side light), amplitude at the spatial periods of the motor harmonics and at the 2 mm GT2 period as a control. `--key out.gcode.key.json --band N` (band 0 = lowest speed) adds the ON/OFF labels afterwards. |
| `raw_lockin.py raw-*.npz [--plugin-lockin] [--harmonics 1,2,4,8] [--csv out.csv]` | Analyse the raw accelerometer data of a measurement again (written with `RAW=1` / `keep_raw`): per stroke the lock-in of each harmonic as displacement along the motor's direction, across it and in Z, grouped by motor, speed and what was measured (arm, probe, live state). `--csv` writes one row per stroke. Use `--plugin-lockin` in a full checkout to apply its linear detrending and low-frequency Hann window to the harmonic amplitudes. The diagnostic noise column stays unchanged. Select the motor’s actual harmonics when comparing with VERIFY. Totals can differ when a report omits orders with mixed sensor coverage. Needs numpy. |
| `direction_test.py out.gcode --center 150,150 --max-accel 10000 [--mode reversal\|circle]` | G-code for a direction-change test: back-and-forth strokes (the motor stops and reverses, at several accelerations) or circles of short segments (the motors reverse through segment junctions, like gyroid infill), correction OFF ON ON OFF, the accelerometer recording each block. See below. |
| `direction_eval.py <folder or csv files>` | Evaluate those records: around each reversal (and in mid-stroke as a reference) or over each circle block, the 150–1500 Hz acceleration, ON against OFF. Needs numpy. |
| `reversal_sim.py calibration-*.json [--stepper] [--compare 5,60]` | Model: what the correction's fade-out near zero speed and its switch between the direction tables add to the commanded position while a motor reverses at a given acceleration (the switching alone, as acceleration against the move's own). Needs numpy. |
| `readme_figures.py results verify-*.json --label "..."` / `readme_figures.py sound result.json --label "..."` / `readme_figures.py how-it-works` | Regenerate the README figures in `docs/img/` (dark and light PNG): the off/on result graph from a verification report (schema 2 or 3), the loudness graph from an `audio_ab.py` result and the four-panel "how it works" infographic. Needs matplotlib. |
| `audio_ab.py devices` / `audio_ab.py run --moonraker URL --source SRC [--cal FILE] [--go]` / `audio_ab.py analyse DIR` | **Experimental** acoustic ON/OFF test with a measurement microphone on the computer it is connected to (PipeWire): X/Y strokes at a few speeds, correction on/off in random order, repeats; dB(A) change per speed with a 95 % interval, the change at each motor harmonic and the spectra. Without `--go` a dry run (records, sends no G-code). Needs numpy, matplotlib, `pw-record`; turn off the interface's 'Air' mode and any noise suppression. |

## Print test (`vfa_test.py`)

* A single-wall octagon tube (2 × `--radius` + 16 mm wide with a marker
  tab, default radius 60 mm) with speed bands (`--speeds`, default
  20/40/80/140 mm/s **toolhead** speed). In each band the correction is
  switched per stripe in a random, balanced order (2× ON, 2× OFF) with
  `PHASE_CORRECTION_ENABLE/DISABLE ALLOW_PRINT=1` at layer changes. The key
  is written to `out.gcode.key.json`; look at it only after judging the
  print.
* `--start` is your printer's start macro with the temperatures for your
  filament, `--center` the middle of the bed, `--end` the end macro
  (default `PRINT_END`), `--max-accel` your `max_accel` from printer.cfg.
* Fixed print settings: 0.45 mm line, 0.2 mm layers, 1.75 mm filament,
  25 % fan. It prints with `ACCEL=5000` (or `--max-accel` when lower) and
  `MINIMUM_CRUISE_RATIO=0`, and before the end macro sets them back to
  `--max-accel` and `--cruise-ratio` (your `minimum_cruise_ratio`, default
  0.5). It needs `[exclude_object]`.
* It ends with the correction **enabled**. If `ENABLE` is refused (profile
  mismatch), the print stops there.
* Spatial periods on the wall (CoreXY, 0.8 mm electrical period): 0.8 /
  0.4 / 0.2 mm (H1/H2/H4) on X/Y walls, where both motors run; 0.566 mm on
  45° walls, where one motor runs √2 × the toolhead speed. On a cartesian
  printer each X/Y wall has one motor.

## Direction-change test (`direction_test.py`)

For a knock or thump at direction changes with the correction on (issue
#5): it measures whether the correction adds vibration where the motors
reverse, compared with the correction off.

```
python3 tools/direction_test.py dir-rev.gcode --center 150,150 --max-accel 15000
python3 tools/direction_test.py dir-circ.gcode --center 150,150 --max-accel 15000 --mode circle
```

* Upload the file and start it like a print, on a homed printer with an
  empty bed (nothing heated). Reversal: 12 blocks of 10 strokes, about two
  minutes; circle: 8 blocks.
* Reversal: `--direction a` (default) strokes along x = y, where only
  CoreXY motor A turns; `b` along x = −y (motor B), `x` / `y` along an axis
  (cartesian). `--stroke` (30 mm in X and Y), `--speed` (150 mm/s) and
  `--accels` (3000,8000,15000) set the moves; they must fit your printer.
* Circle: `--radius 20 --segments 36 --turns 6` at `--speeds 100,250` with
  `--circle-accel 15000`.
* `--max-accel` is your `max_accel` from printer.cfg (a G-code file cannot
  read it). An acceleration above it is refused: lower `--accels` /
  `--circle-accel` to what your printer is set up for.
* It switches the correction with `ALLOW_PRINT=1` at a standstill, sets
  `ACCEL` per block and ends with the correction enabled and
  `ACCEL=--max-accel`. Stopped halfway, the last block's `ACCEL` stays
  until `RESTART` (or `SET_VELOCITY_LIMIT ACCEL=<yours>`).
* Klipper writes `/tmp/<chip>-dir_<mode>_*.csv` on the printer. Copy them
  (e.g. `scp 'pi@printer:/tmp/adxl345-dir_*' .`), then
  `python3 tools/direction_eval.py <folder>`. Compare the two OFF blocks
  with each other first: their difference is the noise of the test.

On the test printer (Trident, TMC5160, input shaper on) the correction
lowered the vibration around reversals by 74 / 55 / 20 % at 3000 / 8000 /
15000 mm/s² and on 100 mm/s circles by 51 %; a wider fade band
(`speed_min: 5`, `speed_full: 60`) changed nothing.

## Extra verification speeds (experimental)

Run `python3 tools/verify_speeds.py ./reports --budget 2 --exclude 20 40 100`
on a folder of `calibration-*.json` reports from **one printer**. Reports
do not identify the machine. Keep different machines and sensor mountings
in separate directories. `--exclude` omits speeds already in your standard
comparison. The target is the latest calibration unless you select an
earlier one with `--session YYYYMMDD-HHMMSS`.

The tool ranks interior speeds in the target plan. For each earlier
calibration it hides one speed, interpolates the coefficient from its
neighbours and converts the difference to an estimated displacement using
the measured response. `proxy_um` is the median of the largest such errors
across harmonics and directions in each run. `runs` counts the sessions.

It requires at least two earlier matching measurements per speed, including
the same driver fingerprint, harmonics, sensor, acceleration and geometry.
Warm starts, merged results and motor groups are excluded. An empty list
means there is insufficient comparable history or no eligible speed.
The estimate cannot tell you whether correction improves vibration at that
speed. On one test printer, choosing two extra speeds from the history
did no better than always checking 40 and 180 mm/s. Use any suggestions
in a separate diagnostic comparison. The script
does not change the standard VERIFY plan or communicate with the printer.

## Offline regression checks

See the [phase correction benchmark](../tools/phase_bench/README.md)
for held-out speed tests, previous-plan checks and regression comparisons.
The tools run locally without moving the printer.

## Diagnostic run

Example (all on one printer, ~1 h, empty bed):

```
PHASE_CORRECTION_VERIFY SPEEDS=5,6.25,8,10,12.5,16           ; low speeds
PHASE_CORRECTION_VERIFY SPEEDS=20,30,40 ARMS=off,on,h1,h2,h4+h8 ; which harmonic matters
PHASE_CORRECTION_REFIT REPORT=calibration-<date>.json STEPPER=stepper_x OUT=static-x.json
PHASE_CORRECTION_VERIFY STEPPER=stepper_x ARMS=off,on,zero,file:static-x.json ; compression only, model comparison
PHASE_CORRECTION_VERIFY SPEEDS=5,8,10,16,20,30 ARMS=off,lut:h4=0.008,lut:h4=-0.008 ; microstep table
```

`diag_eval.py` labels these checks E1 (low speeds), E2 (harmonic
ablation), E3 (`zero` arm: step compression only), E4 (model comparison),
E5 (repeat scatter) and LUT (microstep table arms).

## High-speed CoreXY trials

See the [trial guide](../HIGH-SPEED.md) for the offline mono WAV comparison
in `tools/trial_audio.py`. It reads files only.

For a firmware checkout with a working Klippy Python environment, run
`A=~/klipper PY=~/klippy-env/bin/python bash tests/run_high_speed.sh`
in the project root. The fixture copies Klippy into a temporary directory
and uses MCU file output only. It simulates a 0.8 mm electrical period,
32 microsteps, a speed-independent error and a 3200 Hz sensor. Set
`ERROR` in seconds to compare compression tolerances in the simulation.
The printed workspace contains a summary.csv with mean displacement and
compressed step moves starting per second of trimmed cruise. A long move
can span the whole window and yield zero starts. This count cannot predict
transport bytes or MCU scheduling margins. The synthetic motor deliberately
favors holding coefficients. Real-printer validation is still required.

Use [trial_compare.py](../HIGH-SPEED.md#compare-two-profiles-from-the-same-run)
to compare any two VERIFY arms in an existing report. It reads local
files only and requires Python 3.9+ with NumPy.

## Virtual sensor regression

On Linux with a last-edge firmware checkout and its Python environment,
run `A=~/klipper PY=~/klippy-env/bin/python bash tests/run_virtual.sh`.
This uses a temporary firmware copy and MCU file output. The copied
verifier has a fixed shuffle seed. Each batch lookup is compared at every
sample with the firmware step history. CoreXY motor speeds are 40, 100
and 180 mm/s, with three OFF/ON pairs per speed, direction and motor.

The stress case delays the H4 disturbance by 0.5 ms, adds a damped 125 Hz
mode on X, extra noise and a 25-sample gap. It checks warning delivery
and residual displacement per cell. A separate capture failure must abort
calibration without replacing the saved profile. These are deliberately
synthetic regressions. They do not measure transport headroom, real motor
response or achievable vibration reduction on any particular machine.

For the optional Shake&Tune integration, use a trusted v7 checkout with
its host tests and dependencies installed in the test Python environment.
The fixture uses the v7 virtual accelerometer for both versions. Add
`ST6=/path/to/v6` to repeat with the fixed 2 mm/s start. This tests the
firmware command, saved records, capability detection and state restoration.

```sh
A=~/klipper PY=~/klippy-env/bin/python ST=/path/to/v7 bash tests/run_shaketune.sh
```
