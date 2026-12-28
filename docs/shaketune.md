# Shake&Tune OFF/ON comparison

`PHASE_CORRECTION_VERIFY` is the reference measurement: it measures the
motor harmonics in micrometres, interleaved and repeated. This page is the
second opinion with a tool many people know: Shake&Tune's **vibrations
profile** (`CREATE_VIBRATIONS_PROFILE`), recorded with the correction off
and on in turn and drawn on **one** scale.

Shake&Tune records the moves and computes the energy. The comparison on a
common scale, the repeats and the split into "motor harmonics" and
"everything else" are ours.

**Web panel:** the *Vibration test* button (next to *Verify*) runs the
comparison with Shake&Tune or [Wobblescope](#wobblescope-sessions): it
shows which of them work on this printer (and why not), the run time and
the options, then starts `PHASE_CORRECTION_VIBRATION_TEST`. That command
runs `PHASE_CORRECTION_SHAKETUNE` or `PHASE_CORRECTION_WOBBLESCOPE` with
the same options; `TOOL=shaketune|wobblescope|auto` picks the tool,
default the setting `vibration_test` (`auto`: Wobblescope when its daemon
answers on the printer, else Shake&Tune; panel *Settings*, Advanced).

## What you need

* Shake&Tune v6 or v7 (`CREATE_VIBRATIONS_PROFILE`), with the raw recordings kept:

  ```
  [shaketune]
  keep_raw_data: True
  number_of_results_to_keep: 20     # at least the number of runs
  ```

  Restart Klipper after the change. Each run leaves a
  `vibrationsprofile_<date>_<time>.stdata` next to its PNG (tens of MB).
* A matching calibration: `PHASE_CORRECTION_STATUS` shows every motor
  active and no profile mismatch, no `FORCE=1`.
* About an hour with nothing else on the printer.
* Free disk space: about 300 MB plus 60 MB per run (the command checks
  before every run). A full disk during a Shake&Tune recording shuts
  Klipper down.

## Run it

```
G28
PHASE_CORRECTION_SHAKETUNE ESTIMATE=1      ; prints the run time, moves nothing
PHASE_CORRECTION_SHAKETUNE                 ; warm-up + OFF ON ON OFF, ~70 min
```

| Parameter | Default | |
|---|---|---|
| `PAIRS` | 2 | OFF/ON pairs in mirrored order (OFF ON, ON OFF, OFF ON …), 1–4. Three pairs give a usable confidence interval. |
| `WARMUP` | 1 | one run with the correction on first, not compared (motors and belts warm up most in the first minutes) |
| `ESTIMATE` | 0 | 1: print the plan and the run time only |
| `MIN_SPEED` | 2 | First toolhead speed in mm/s. Changing it requires the v7 worker API. Use at least two speeds and an increment of 1 mm/s or more. |
| `MAX_SPEED`, `SIZE`, `ACCEL`, `SPEED_INCREMENT`, `Z_HEIGHT`, `TRAVEL_SPEED` | 200, 100, 3000, 2, 20, 120 | passed to `CREATE_VIBRATIONS_PROFILE`, the same in every run |
| `CHIP` | the accelerometer phase correction uses | passed as `ACCEL_CHIP`, Klipper section name, e.g. `CHIP="adxl345 toolhead"`. If the motors use different chips, Shake&Tune picks one per angle from `[resonance_tester]` unless `CHIP=` is given |

The panel offers 2, 20, 40 and 60 mm/s on v7. For example, try
`PHASE_CORRECTION_SHAKETUNE MIN_SPEED=40 ESTIMATE=1` to preview a shorter
run. Skipped speeds have no measurements. The derived directional graph
can extrapolate below the measured range. These are toolhead speeds,
which differ from the motor speeds in VERIFY. Keep at least two recordings
per pair. The warm-up is excluded from the comparison.

One run with the defaults takes 14 min (black2). The command switches the
correction itself, restores the state you had, and can be stopped between
runs from the web panel (or `POST /printer/phase_correction/stop`).

Keep everything else the same during the sequence: no homing, no QGL or
Z tilt, no `SET_TMC_*`, heaters and fans off or constant, nothing on the
bed. Do not compare runs across a CoolStep or driver change.

Output in the results folder:

* `shaketune-<session>.json`: the manifest. Per run: OFF/ON, start and end,
  the `.stdata` file and its SHA-256, the correction state per motor,
  temperatures.
* `shaketune-<session>-compare.txt / .json / .png`: the comparison, written
  a minute or two after the last run (by `shaketune_compare.py` in its own
  process; errors go to `report.log`). Do not restart Klipper before
  these files are there: the restart also stops the comparison. If it was
  stopped, run it by hand (below) on the recordings in the manifest.

Shake&Tune's own PNG of every run stays untouched in its folder.

By hand, on recordings you made yourself (label each file in recording
order):

```
python3 phase_correction/shaketune_compare.py \
    off:vibrationsprofile_A.stdata on:vibrationsprofile_B.stdata \
    on:vibrationsprofile_C.stdata off:vibrationsprofile_D.stdata \
    --period 0.8 --kinematics corexy --title "my printer" --out compare
```

## Reading the result

![black2: Shake&Tune OFF vs ON](img/shaketune-black2.png)

The summary always shows these together:

| line | what it is | black2, 5. 12. 2026 |
|---|---|---|
| Shake&Tune's energy, both motors | the number on Shake&Tune's plot, whole recording, OFF vs ON on one scale | **−82 %** (CI −84 … −79 %) = −57 % as amplitude |
| at the motor harmonics H1, H2, H4, H8 | what the correction targets, constant-speed part only | **−89 %** |
| other motor orders | H3, H5, H6 … and the skirts of the lines; the correction lowers these too | −41 % |
| far from every motor order (control) | vibration that has nothing to do with the motor; should stay near 0 | −6 % (−9 … −2 %) |
| same-state runs differ by | OFF vs OFF, ON vs ON: the noise floor | 2 % / 0 % |
| peaks on OFF's scale | Shake&Tune's peak detection, one threshold for both | 4 → 0 |

How to read it:

* **The control must be small.** If it moved more than a few per cent, or
  more than the same-state runs differ, something besides the correction
  changed. A small drop is expected where the motor drove a resonance
  hard (on black2 at 66 mm/s, where motor B's harmonic sat on a
  resonance): less excitation, less rattle of everything else.
* **Energy is amplitude squared.** −82 % energy is −57 % amplitude; say
  both.
* Shake&Tune's energy weights high frequencies. The slow speeds where
  banding forms are nearly invisible on it; VERIFY shows them in µm.
* The vibrations profile moves one motor at a time; its X and Y curves are
  computed from the two motor directions.
* Above the calibrated speed the correction fades out by design.
* Shake&Tune's own peak counts ("13 bad peaks became 6") are each relative
  to that run's maximum and are **not** comparable between runs; use the
  count on OFF's scale.

## Wobblescope sessions

[Wobblescope](https://github.com/mjonuschat/wobblescope) records the same
vibrations profile in its own way (only the constant-speed part counts,
longer strokes above 100 mm/s, optionally more directions). Its sessions
go through the same comparison; never mix them with Shake&Tune recordings.

### Automatic: PHASE_CORRECTION_WOBBLESCOPE (experimental)

**Experimental:** tested on one printer so far (the Voron Trident test
printer, Wobblescope 0.4.4, one OFF/ON pair, 2–100 mm/s: motor harmonics
−97 %). Watch the first run; please report how it went (the manifest
`wobblescope-<date>.json` and the console output help).

With the Wobblescope daemon running on the printer (its default address
`http://127.0.0.1:7140`), one command does the whole comparison:

```
G28
PHASE_CORRECTION_WOBBLESCOPE ESTIMATE=1    ; prints the run time, moves nothing
PHASE_CORRECTION_WOBBLESCOPE               ; warm-up + OFF ON ON OFF
PHASE_CORRECTION_WOBBLESCOPE ANGULAR_STEP=45   ; + pure X / Y (both motors)
```

It starts Wobblescope's vibrations test through Wobblescope's API, waits
for each session, switches the correction between the tests at a
standstill, then downloads the sessions, **pins** them in Wobblescope (so
its storage limit does not delete them) and compares them:
`wobblescope-<date>.json` (manifest: correction state and temperatures of
every run, Wobblescope's session ids and SHA-256 of the downloads) and
`wobblescope-<date>-compare.txt / .json / .png` in the reports folder, in
the panel's *Past tests*. The console gets a one-line summary.

Unlike SHAKETUNE the command **returns at once** and the comparison runs
in the background: Wobblescope moves the printer through the G-code
queue, which must stay free. Meanwhile:

* the panel shows the run and its *Stop after this test* button;
  `PHASE_CORRECTION_STOP` does the same from the console. A running
  Wobblescope test is not interrupted (use Wobblescope's own stop);
* `PHASE_CORRECTION_ENABLE` / `DISABLE` and the other measurements are
  refused, the comparison switches the correction itself;
* do not start other moves; Wobblescope refuses a test while the toolhead
  is busy.

| Option | Default | |
|---|---|---|
| `PAIRS`, `WARMUP` | 2, 1 | as SHAKETUNE |
| `MIN_SPEED`, `MAX_SPEED`, `SPEED_INCREMENT` | 2, 200, 2 | mm/s, Wobblescope's test |
| `SIZE`, `Z_HEIGHT`, `ACCEL`, `TRAVEL_SPEED` | 100, 20, 3000, 120 | as in Wobblescope |
| `ANGULAR_STEP` | 0 | 0: the two motor directions; 45, 22.5 or 15: more directions |
| `CHIP` | the accelerometer phase correction uses | Klipper section name as Wobblescope lists it, e.g. `adxl345 toolhead` |
| `URL` | `http://127.0.0.1:7140/api` | Wobblescope's API |

The comparison needs the `zstd` command (`sudo apt install zstd`) or
`zstandard` in the klippy environment to read the sessions; the command
checks it first. The sessions are downloaded to a temporary folder (about
100 MB per run) and removed after the comparison.

### By hand

1. In Wobblescope, run the vibrations test with the correction off and on
   in turn, everything else the same: OFF, ON, ON, OFF (better a warm-up
   run first). Switch with `PHASE_CORRECTION_DISABLE` / `ENABLE` between
   the tests. "Angular resolution 45°" adds the pure X and Y moves, where
   both motors run corrected together: neither Shake&Tune nor VERIFY
   measures those.
2. Download each session (History, the session's download; a `.zip`), or
   use the session folders under Wobblescope's `storage_dir`.
3. Compare, labelled in recording order:

   ```
   python3 phase_correction/shaketune_compare.py \
       off:sessionA.zip on:sessionB.zip on:sessionC.zip off:sessionD.zip \
       --period 0.8 --title "my printer" --out compare
   ```

   Kinematics, speeds and stroke timing come from the sessions (they must
   all have the same settings). `--chip "adxl345 toolhead"` picks the
   accelerometer when a session recorded several.

The summary has the same lines as for Shake&Tune; the "whole-step energy"
is Shake&Tune's formula on each Wobblescope step (Wobblescope's own number
is close to the constant-speed total). A session with more directions
adds a block for the directions where both motors move, with pure X / Y
on its own line, and its curve replaces Shake&Tune's "Maximum" plot.
Wobblescope session formats 1-3 (Wobblescope 0.4) are read; a newer one is
refused with a message.

## Sharing results

Send the `.stdata` files with the manifest (or which was OFF and which ON),
the compare `.txt`/`.png`, Shake&Tune's native PNGs, and the
`calibration-*.json` and a `verify-*.json` of the same day. Say what
printer, motors, drivers, currents and CoolStep setting it was.

A fair one-line description:

> Same printer, same hour, same Shake&Tune test, correction off and on in
> turn: the vibration at the motors' step-error frequencies fell by X %
> (Y % as amplitude), the unrelated vibration stayed within Z %, and
> Shake&Tune's total energy over 2–200 mm/s fell by W %.

Not: a peak count, an energy percentage without the amplitude, anything
about print quality, or "validated by Shake&Tune".
