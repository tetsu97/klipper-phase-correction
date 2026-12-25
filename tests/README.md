# Offline tests

## Unit tests

```bash
python3 -m unittest discover -s tests -p 'test_*.py'
```

No Klipper and no numpy needed (`test_phase_sk.py` needs a C compiler,
`test_web_shift.py` a C compiler and node; both skip without them). They cover the profile parser and limits,
the report metrics, the calibration models, the microstep table encoder and
the run-time table writer (with a mocked driver).

## Stock equivalence and Kalico vs Klipper

`run_platform.sh` runs Klipper in batch mode (`klippy.py -o`, no hardware)
and decodes the generated MCU step streams. Each test G-code runs on two
firmware trees, for example stock Kalico and mainline Klipper, four times:

* **on**: the plugin with the correction enabled (debug tables and a fixed
  angle reference, `PHASE_CORRECTION_TABLE` / `REF`);
* **zero**: the same with all table magnitudes 0. The correction attaches,
  flushes and compresses the step stream exactly like "on", only without a
  shift, so on − zero is the correction alone;
* **off**: the same G-code with ENABLE replaced by DISABLE;
* **stock**: a config without `[phase_correction]`, the plugin commands
  replaced by `M400`.

| test | G-code |
|---|---|
| `stock` | moves only, no correction commands |
| `skp` | correction + `SET_KINEMATIC_POSITION` mid-run |
| `is` | correction + `SET_INPUT_SHAPER` changes and shaping off |
| `dis` | `DISABLE`/`ENABLE` between moves |
| `fm` | `FORCE_MOVE` between moves (not run by default) |
| `home` | `G28 X Y`, `M84` + `G28`, `G28 X` between moves (the correction muted during homing); checks within each run only, see below |

It fails when, on either tree:

* **off is not bit-identical to stock** (step clocks and directions);
* on and zero differ in net travel, or in step count by more than a few
  step pairs (at 64/256 microsteps the correction is finer than a
  microstep and may add a pair where the motion reverses);
* the correction has no effect (the plugin refused to attach, a layout
  check failed) or, in the `stock` test, any effect;
* the on − zero step-time delta differs between the trees by more than
  10 %.

Why "zero" and not "off" as the reference for the correction: mainline
Klipper's step generation depends slightly on where it is flushed (a
correction switched on or off flushes it). The result differs by a few
step pairs at standstill and by nanoseconds, the net travel is the same;
Kalico is not affected. With "zero" both runs flush at the same points.

The plugin must be linked into both trees (`install.sh` with
`KLIPPER_PATH=`). `h723.dict` (the MCU data dictionary) and `batch.cfg` (a
CoreXY batch-mode config without hardware) are included.

```bash
A=~/kalico-pc-test B=~/klipper-mainline tests/run_platform.sh [tests...]
```

`HP=1` adds `high_precision_step_compress: True` to X and Y (Kalico
bleeding-edge only, so both trees are the same checkout) and needs the data
dictionary of a firmware built with high-precision stepping:

```bash
HP=1 DICT=~/hp.dict A=~/kalico-be B=~/kalico-be tests/run_platform.sh
```

`steps.py` decodes `queue_step_hp` with the MCU's arithmetic (32-bit path of
`src/stepper.c`: `shift` fractional bits, `add2`). It also checks that the
corrected steps stay in order (`min_intervals`).

In batch mode Klipper can disconnect before the serial writer finishes.
Missing the last moves looks like lost steps. For file input and output
only, `batch_klippy.py` waits up to two seconds at disconnect for both
serial queue byte counters to reach zero. A timeout fails the test.
This does not change the firmware checkout or the plugin. As a second
check, `run_platform.sh` requires both XY motor-off commands after the
last step in the standard stock/skp/is/dis fixtures. SPI traffic alone
also occurs mid-move. Custom configs, HP and other tests retain the
last-command heuristic.

Record: before the plugin, the private firmware-fork prototype was the
reference; on 2026-11-30 the plugin's step streams matched it exactly in
all five tests (except the FORCE_MOVE steps, which the plugin deliberately
does not correct).

Result on 2026-12-04, Kalico 122c70c and Klipper e6c3e65, all five
tests: off bit-identical to stock on both trees; on − zero delta rms
9.0–13.2 µs, the trees within 0.2 % of each other; step counts and net
travel unchanged. The decoded step streams of v0.8.0 are identical to
those of v0.7.2.

## Nightly check against upstream

The plugin depends on internal C structures and Python APIs of the
Klipper/Kalico host code, so an upstream change can break it silently.
`nightly.sh` updates Klipper `master` and Kalico `main` in a cache directory
(`~/.cache/phase-correction-nightly`), links its own copy of the plugin into
each (the printer's installation is not touched), and runs the unit tests
(`tests/test_*.py`) and `run_platform.sh` on both. The cache checkouts are hard-reset
and cleaned on every run: an overridden `CACHE=` must be a disposable
directory whose name contains `nightly`. `run_platform.sh` fails on the conditions
listed above.

```bash
tests/nightly.sh                  # now
# cron, skipped while printing, low priority:
30 3 * * * $HOME/klipper-phase-correction/tests/nightly.sh --cron
```

Result: `last.txt` (date, OK/FAIL, upstream commits), `history.txt` and,
with `--cron`, `last.log` in the cache directory (a manual run logs to the
terminal). Exit code 0 = OK, 1 = FAIL, 2 = skipped (printer busy).
`NOTIFY_CMD` is called with the result line when the result changes.
`NO_PRINTER=1` skips the "printer busy" check on a host without Moonraker;
`PY=` selects the Python interpreter.

## Delta simulation

`A=~/klipper tests/run_delta.sh` runs a calibration and a verification in
batch mode on a delta (`delta.cfg`): real kinematics, look-ahead, input
shaper and step compression of that firmware tree (a copy of its `klippy`
in a fresh `pc-delta.*` directory under `W` or the temporary directory).
The script prints the directory path and leaves the logs there. A failed
Klippy run, step generation error or missing cruise fails the script.
Compare the whole-stroke range in `DELTA_SIM strokes` (includes ramps)
with `DELTA_SIM cruise` (other towers sampled in the trimmed speed window).
`delta_sim.py` rebuilds the nozzle position from the
generated steps, adds a known motor error to every tower and reports the
acceleration as an accelerometer would. The errors must come back (3 um at
a tower is about 3.9 um at the nozzle) and be gone in the verification.
The measurement on a real delta (Kalico) is in
[results](../docs/results.md#v400-delta-24-dec-2026).
`CAL=` and `VER=` replace the commands, e.g. `CAL="PHASE_CORRECTION_CALIBRATE
SPEEDS=60"`.
