# Calibration and verification

## Before you start

* **Whole bed clear**, nothing loose on the toolhead. The printer must be
  idle: the measurements are refused while `print_stats` reports a print as
  printing or paused, but a job streamed by another tool (OctoPrint, a
  serial host) is not detected; stop it first.
* All axes homed: `G28`. The measurements need X, Y and Z.
* Motors and drivers configured as you print: same microsteps, current,
  chopper settings and what `[autotune_tmc]` (klipper_tmc_autotune) applies.
  Run input shaper calibration first; phase correction does not replace it.
* Belts tensioned. A belt change should not invalidate the calibration in
  principle (untested); run `PHASE_CORRECTION_VERIFY` after re-tensioning. A
  motor or driver change does invalidate it.

### Time remaining on repeat runs

The web panel marks an estimate from previous calibrations as **past runs**.
For each motor and speed it uses the median time remaining at that point
in up to three matching runs. It keeps the last eight eligible runs in
memory until Klipper restarts. A stopped run or a calibration that kept
a motor's old table does not enter this history.

This applies to fresh, independent table calibrations along the motion
axis with at least ten planned speeds per motor. The motor order, planned
distances and speeds, harmonics, acceleration and ROBUST settings must
match. Short checks, unmatched points, MERGE, WARM, SPLIT, JOINT and
IDEX use the existing progress estimate. During a ROBUST recheck the
panel shows the harmonic being checked in place of a time estimate.
An H2 interpolation test shows its stroke count. Extra retries and gap probes can
change the actual duration. Timing history only affects the display.

### What the measurements do to the printer

* Z moves to the calibration height at 10 mm/s at the current XY position
  (default 20 mm or the `[resonance_tester]` probe point), then the toolhead
  travels to the centre at `calibration_travel_speed` (150 mm/s).
* Each measurement is a stroke of **one motor**: on CoreXY along a 45°
  diagonal, on cartesian along an axis. Up to 300 mm of motor travel plus
  the ramps, as far as the bed allows: about ±75 mm in X and Y around the
  centre on the 300 mm CoreXY test printer, more along the axis on a
  cartesian printer, never closer than `calibration_margin` (10 mm) to the
  axis limits.
  The plugin knows only the axis limits, not clips, docks, parked IDEX
  carriages or other objects; check the path yourself.
* Motor speeds 10–280 mm/s (198 mm/s toolhead speed on CoreXY), motor
  acceleration 4000 mm/s², both limited so the toolhead stays within the
  printer's `max_velocity` / `max_accel` (on CoreXY a motor turning alone
  moves the toolhead at 0.71× its speed, so the motor may accelerate up to
  `max_accel` / 0.71). The travel moves between the measuring strokes use
  at most 5000 mm/s² and `minimum_cruise_ratio` is set to 0 during the
  run; both are restored at the end.
* A measurement cannot be paused. Use the panel's stop button or
  `POST /printer/phase_correction/stop` while the G-code queue is busy.
  Calibration finishes the current stroke, skips the remaining probes
  and restores the previous tables. Verification finishes the current
  point and writes no report. Cleanup may still move the toolhead or
  restore a shifted motor to its starting position. An emergency stop
  ends it at once. The saved profile is only written at the end of a
  calibration; the one it replaces is kept as `profile.prev.json`
  (`PHASE_CORRECTION_RESTORE`).
* Heaters are not touched.

## PHASE_CORRECTION_CALIBRATE

```
PHASE_CORRECTION_CALIBRATE [STEPPER=<name>] [SPEEDS=<mm/s,...>]
    [HARMONICS=1,2,...] [CENTER_X= CENTER_Y=] [Z_HEIGHT=]
    [MAX_SPEED=<toolhead mm/s>] [ACCEL=<motor mm/s^2>] [ACCEL_CHIP=<name>]
    [TRAVEL_SPEED=<mm/s>] [MODEL=table|static] [RAW=0|1] [GAPS=0|1]
    [MERGE=1 [SOURCE=<session>]]
    [ROBUST=1|2 [ROBUST_H2=1 [ROBUST_END=1] [ROBUST_H2_VERIFY=1] [ROBUST_REPAIR=1]] [ROBUST_ADAPTIVE=1]]
```

All parameters are optional:

| Parameter | Default | |
|---|---|---|
| `STEPPER` | all configured motors | one motor, with the rest of its group (e.g. its AWD partner) |
| `SPEEDS` | electrical 12.5–350 Hz, 14 points (10–280 mm/s at a 0.8 mm period; 20–280 mm/s up to 0.15.2) | **motor** speeds, at most 31, positive; sorted and de-duplicated |
| `HARMONICS` | configured `harmonics`, per motor its own list (`harmonics_<stepper>`, [configuration](configuration.md#harmonics-per-motor)) | a subset of `harmonics`; each motor measures the ones in its own list, and the command is refused when that leaves a selected motor nothing. The other harmonics of the motor's list keep their tables; refused on a motor whose saved calibration does not match the driver setup |
| `CENTER_X`, `CENTER_Y` | `calibration_center` | give both |
| `Z_HEIGHT` | `calibration_z_height` | |
| `MAX_SPEED` | `calibration_max_speed` (250) | **toolhead** mm/s, above 10; faster points are skipped |
| `ACCEL` | `calibration_accel` (4000) | motor mm/s², capped so the toolhead stays within `max_accel` |
| `ACCEL_CHIP` | see [hardware](hardware.md#accelerometers) | |
| `TRAVEL_SPEED` | `calibration_travel_speed` (150) | positioning moves |
| `MODEL` | `calibration_model` (`table`) | see step 4 below |
| `GAPS` | 1 | after the planned speeds, up to 3 more per motor are measured where the correction changes fast between two of them (see ["the correction changes fast"](#console-output)); `0` switches that off |
| `MERGE` | 0 | `1` measures only `SPEEDS=` and merges them into the current calibration, see [MERGE=1](#merge1-re-measure-or-add-some-speeds); `SPEEDS=suggested` takes the speeds the previous calibration suggested |
| `ROBUST` | 0 | [Recheck one point per motor (1) or per motor direction (2)](#experimental-robust-recheck) |
| `ROBUST_H2` | 0 | With ROBUST, consider H2 as well as H1 |
| `ROBUST_END` | 0 | With ROBUST and ROBUST_H2, check one early H2 cutoff first |
| `ROBUST_H2_VERIFY` | 0 | With ROBUST=2 and ROBUST_H2=1, measure one otherwise unflagged H2 interpolation per available direction for the report |
| `ROBUST_REPAIR` | 0 | Experimental [directional H2 repair](#experimental-directional-h2-repair) with separate screening and interval checks |
| `ROBUST_ADAPTIVE` | 0 | With ROBUST, allow a second set of four pairs per speed for a promising result |
| `SOURCE` | none | with `MERGE=1`: the calibration session the speeds were chosen for (e.g. `20261209-101500`); refused before anything moves when the tables of any selected motor (every motor of a group) come from another one. The panel's button sends it |
| `RAW` | `keep_raw` (0) | `1` also writes every stroke's accelerometer data as `raw-calibration-<session>.npz` (see [raw data](#raw-data)) |

It takes about 6 min per motor on a 300 mm bed (about 12 min for two on the
test printer); the console and the panel show the estimate for your
settings before it starts.

### Choosing the speeds

The defaults cover 10–280 mm/s **motor** speed in 14 points. Change them if
your printer cannot or should not go that fast, or to save time. Up to
0.15.2 they started at 20 mm/s: below the lowest calibrated speed the
tables hold that speed's value, which can miss at 10–15 mm/s. For a
calibration like that, *Add speeds* in the panel (or `SPEEDS=10,14.5
MERGE=1`) adds the slow points without a new calibration.

* **Limit the speed**: `MAX_SPEED=<toolhead mm/s>` for one run, or
  `calibration_max_speed:` in `[phase_correction]` (or the panel's
  Settings) permanently. Points above
  the limit (or above `max_velocity`) are skipped and the console says so.
  On CoreXY one motor runs alone and moves the toolhead diagonally, so the
  toolhead goes at motor speed × 0.71: a 150 mm/s limit still measures up
  to about 210 mm/s motor speed.
* **Pick the points**: `SPEEDS=20,30,40,...` (motor mm/s, at most 31), or
  `calibration_speeds:` / `verify_speeds:` permanently.
* **In the web panel**: the Calibrate and Verify dialogs have a *Speeds*
  section with presets (quick 6 / standard / fine 15 points), the motor
  speed range, the toolhead limit and single points to leave out, plus an
  estimate of the duration. The points are spread up to the speed the
  toolhead limit allows, so none is wasted. The dialog starts from the
  printer's defaults every time; only a changed choice is sent (`SPEEDS=`,
  `MAX_SPEED=`) and applies to that run. Defaults are changed in the
  panel's *Settings* tab (or in `printer.cfg`). The Mainsail dashboard panel
  offers the presets and the toolhead limit.

  Above *Speeds* the Calibrate dialog offers two more choices, where
  they apply:
  * **What to do** (with a calibration installed): *New calibration*
    measures all speeds and replaces the tables. *Add speeds to the
    current calibration* measures only the speeds you pick and merges
    them into the current tables (`MERGE=1`, [below](#merge1-re-measure-or-add-some-speeds)); the other
    speeds keep their values. Per motor (group) it shows the calibrated
    speeds and a list of speeds to add, which starts with the
    verification speeds below the lowest calibrated one (10 and 14.5
    mm/s under a calibration that starts at 20 mm/s) and the speeds the
    calibration report suggests between calibration speeds, as far as
    the table has room. You can remove them and type others; the dialog
    says which calibrated speed a new one replaces (within 5 %), how
    many table points result and how long it takes. A motor that cannot
    be merged into is listed with the reason (no calibration yet, a
    table per motor, a joint calibration, a changed driver setup or
    harmonics list, a missing report) and left out; when that holds for
    every motor the choice is disabled. Each motor gets its own command
    with `SOURCE=` of its calibration (one command when all motors get
    the same speeds and come from one calibration), with `GAPS=0`:
    exactly the speeds shown.
  * **Motor pairs** (a new calibration on a printer with a group of two
    motors): *a table per motor* is `SPLIT=1`
    ([below](#experimental-split1-a-table-per-motor-of-a-group)) for the
    pairs it names. Ticked when the pairs have a table per motor now. A
    pair `SPLIT=1` would refuse (coarse microsteps, a group that does
    not turn on its own) is shown with the reason and keeps its shared
    table, as does a group of more than two motors; the dialog then
    sends one command per motor, since `SPLIT=1` holds for a whole
    command. The time estimate counts a split pair with about twice the
    time (65 s per speed on the Phoenix MINI).

What the choice means:

* Above the highest calibrated speed the correction fades out (from 1.05×
  to 1.25× of it, `fade_start` / `fade_end`). If you print faster than you
  calibrated, those moves run uncorrected; banding on outer walls is mostly
  a 20–100 mm/s matter, so a lower top speed costs little there.
* Between points the tables are interpolated; fewer points are faster
  (about 30 s per point and motor) but follow speed-dependent harmonics
  (H4/H8) less closely. Quick (6 points) is a reasonable first run.
* Below 20 mm/s the accelerometer signal is weak and many points are
  skipped (see [troubleshooting](troubleshooting.md#measurements)).
* VERIFY only compares the speeds it measures; use the same range as the
  calibration.

### What it does

The motion is planned like Shake&Tune's measurement macros:

1. **Plan.** Choose the centre, Z and accelerometer (the console prints
   them). Each accelerometer is read for 0.4 s at standstill first: with
   no data the command stops before anything moves, and the measured
   sample rate (printed) sets which harmonics are measurable. Then solve each motor's direction from the kinematics: on CoreXY
   motor A moves the toolhead along +X+Y, motor B along +X−Y; on a
   [delta](hardware.md#delta) each tower moves it along an arc. The speeds
   follow from the motor's electrical period, are capped by `MAX_SPEED`,
   and are fitted to the bed. Speeds that do not fit are skipped and
   reported.
2. **Measure.** For each motor, speed and direction there are 5 to 8
   constant-speed moves of that motor alone, each recorded with the
   accelerometer:
   * no correction (the baseline);
   * 3 small probe corrections, 0.01 rad, on every harmonic at once. The
     probe phase steps 0°/120°/240° for H1 and H4 and 0°/240°/120° for H2
     and H8, so a linear coupling between neighbouring harmonics averages
     out of the fit;
   * the computed optimum `c1`, measured;
   * while the residual still matters (> 0.05 µm and > 3 % of the
     uncorrected value): a refined value `c(k+1) = c(k) − r(k)/G`,
     measured too, up to three steps. A step is kept only if the point as
     a whole measured better; otherwise the refinement stops. Points near a
     frame resonance often need more than one step. `(ref)` in the console
     marks a refined point.

   Each stored point is a correction that was measured on the printer;
   candidates that measured worse are dropped.

   The uncorrected strokes also feed an **axes check**: the motor error
   moves the toolhead along the motor's direction, so its harmonics should
   be strongest along it. If they are clearly stronger across it or in Z,
   the accelerometer's `axes_map` is probably wrong and the console warns
   (see [troubleshooting](troubleshooting.md#axes-check-warning)).
3. **Analyse.** The electrical angle of every accelerometer sample is
   known. The lock-in amplitude of each harmonic is fitted with
   `a = d + G·c`, giving the motor's own error `d` and the system response
   `G`. The optimum correction is `c = −d/G`. Points with too little signal
   (SNR) or an implausible result are skipped.
4. **Model.** The accepted points become tables (`MODEL=`, default from
   `calibration_model`):
   * `table` (default): one table point per speed, interpolated in between;
   * `static`: H1 and H2 as one constant per direction (a weighted mean
     over all speeds, outliers dropped; needs at least two accepted points
     per direction, otherwise that series uses `table`), H4/H8 as tables.
     On the test printer it was slightly worse than `table` (−83 % against
     −89 % on motor A); compare both with `PHASE_CORRECTION_REFIT` and
     `VERIFY ARMS=` before using it.
5. **Save.** Write per-direction, per-harmonic speed tables to the profile
   together with the driver fingerprint and the model, **overwrite**
   `profile.json`, enable the correction (also if it was disabled), and
   write `calibration-<date>.json` and `.png`.

### Console output

```
stepper_x [6/24] 40 mm/s -: H1 8.65->0.96, H2 0.37->0.09, H4 1.09->0.39, H8 0.01->0.03(skip: below noise) um
```

* The first number is the motor harmonic's toolhead vibration (µm) without
  correction, from the fit. The second is the value measured with the
  correction that is stored for this point.
* `(skip: reason)` means the point did not pass the quality checks:
  * `below noise` or `weak probe response` (normal for tiny harmonics);
  * `inconsistent probes` (the four identification runs do not fit a
    linear model);
  * `correction too large` (above 0.06 rad for H1/H2/H4, 0.015 for H8;
    H4 was 0.045 before 0.15.2);
  * `no improvement` (the measured result with the fitted correction was
    not better than without it);
  * `little improvement` (more than 3 µm and more than half of the
    vibration was left with the correction: typical of a frame resonance,
    where the table does better interpolating from the neighbouring
    speeds).

  A point rejected as inconsistent or with no or little improvement, with at least
  0.5 µm of vibration, is measured once more (`re-measuring H1` in the
  console, `(retry)` when the second run passed, `... twice` when it failed
  again). The second attempt probes around the corrections that already
  passed at that point (`re-measuring H1 around H2`), which helps when one
  large harmonic makes the others non-linear.

  H1 skipped as `weak probe response` with at least 0.5 µm of vibration
  (typical at 20–30 mm/s: the error is largest there, but the frame barely
  responds at 25–40 Hz) is measured once more with a 2.5× larger probe
  (25 mrad) on a cruise of about 3 s (`H1 weak, re-measuring with a 25 mrad
  probe on a longer cruise`; `(long probe)` when it passed). With
  `WARM=1` this also runs for points the previous calibration skipped as
  weak. It adds 20–30 s per such point and direction.

  Harmonics below 45 Hz (H1 up to 36 mm/s) are read with a Hann window
  over the detrended cruise: with few cycles per cruise, slow toolhead
  motion otherwise leaks into them. The higher ones are read over the
  detrended cruise too (since 0.13.0-beta.4): the accelerometer's offset,
  on Z the gravity, leaked into them before. That mattered for the
  three-axis reading (`JOINT=1`, `AXES=3d/auto`); along the motor's
  direction the values stay the same.
* Skips are normal: on the test printer 55–63 of 84 points per motor are
  accepted, the rest are mostly tiny harmonics.
* A skipped point is not stored. Between stored speeds the table is
  interpolated. If the lowest speeds are skipped, H1 and H2 keep their
  lowest stored value down to the lowest speed: they barely change with
  speed, and at 20–30 mm/s H1 is often too weak for the probes to measure
  while its error is the largest. H4 does the same on the stock
  microstep wave (also every driver without a wave table, e.g. TMC2209):
  on the community calibrations it is just as flat in speed. With a custom
  wave table (MSLUT) H4 changes with speed, so there H4 and H8 ramp in
  from zero at the highest skipped speed instead. A held value is held
  only across speeds the probes could not measure (weak probe response,
  below noise): where a lower speed was measured and its correction
  failed (no improvement, inconsistent probes, correction too large), the
  table ramps in from zero at the highest such speed instead (the
  `MODEL=static` fit of H1/H2 and `JOINT=1` keep their own rules). On a dual-Y
  SPLIT=1 calibration (#35) H4 failed at 20–50 mm/s and was accepted only
  at 60 / 80 mm/s; held down from there it more than doubled H4 at
  30 mm/s (0.7 → 1.6–1.9 µm). If a custom-wave H4 was accepted down
  to the lowest speed, it ramps toward zero below that speed: half the
  value at half the speed (on black2 the held value overcorrected H4 at
  8–14.5 mm/s). With a custom wave table, add one or two lower speeds
  to get measured points there, e.g.
  `SPEEDS=10,14.5,20,30,40,52,64,80,100,120,150,180,220,280`: on black2
  that took H4 at 8–14.5 mm/s from 0.36–0.89 µm to 0.04–0.21 µm. A harmonic whose last accepted point is
  well below the top speed tapers to zero above it. A calibration whose
  speeds all start above about 100 Hz electrical (40 mm/s on a 0.9°
  motor, 80 mm/s on a 1.8°) holds nothing: every table ramps in from zero
  just below its lowest speed, and the calibration warns that the slow
  speeds stay uncorrected. A tester's 150–300 mm/s-only calibration held
  H1 from 150 mm/s down to 5 mm/s and made H1 at 31.8 mm/s 3.1 → 11.9 µm.
  Calibrate slow and fast speeds in one run: a calibration replaces the
  motor's whole profile. Speeds the bed could not fit are not
  in the plan at all. Separately, the whole correction fades out above
  1.05–1.25× the highest stored speed (`fade_start`/`fade_end`).
* If a motor gets no usable point at all, its previous calibration is
  kept.
* At the end you get a summary: points corrected and the **expected
  reduction**: the harmonic vibration averaged over the speed range (log
  speed axis), before and after, with skipped points counted as unchanged,
  and the weakest speed. It is an in-run estimate ("after" is measured in
  the same run, with the correction tuned to that point); only
  `PHASE_CORRECTION_VERIFY` gives an independent number.
* **"the correction changes fast between 64-80 mm/s (H1+: 78 deg)"**:
  between two neighbouring calibration speeds the measured correction
  turns or changes size more than interpolation can be trusted with (a
  phase error over about 60° stops helping, over 120° can make it worse),
  and there is enough vibration at stake. Flagged are a turn of more than
  45° (H1, H2) or 75° (H4), a size change of more than ×2 (H1) or ×2.5
  (H2, H4), a turn of more than 120° for any harmonic, and from 0.15.2
  also a smaller change where much is at stake: when the interpolated
  value half way is expected to be more than 2 µm off (half the change of
  the correction times the vibration per rad of correction at the two
  speeds; `err_um` in the report). The last one is what a frame resonance
  at a calibration speed looks like: a large vibration there, a much
  smaller one at the next speed, and a correction that turns 40° in
  between. Never flagged: an interval with less than 0.2 µm at stake, or a
  change within the noise of the two points. The step generation
  interpolates
  between the speeds, so the value in between is a guess. The calibration
  measures the middle of such intervals itself, right after the planned
  speeds: at most 3 more speeds per motor (the intervals with the largest
  expected error first; a speed the toolhead limit or the travel
  refuses takes none of the three), one round, only speeds that fit the 31
  of a table. A suggested speed is a whole mm/s inside its interval (to
  0.1 mm/s where the interval is that narrow) and at least 5 % away from
  both ends and from every planned speed, so two speeds less than about
  10 % apart get none (`the correction changes fast between calibration speeds (40-80
  mm/s): measuring 60 mm/s as well`; about 30 s each; `GAPS=0` switches it
  off; not in a run with `SPLIT=1` or `JOINT=1`). The report lists them
  (`gap_points`, `"gap": true` on their rows). The note at the end is about
  what is left after that (the report has those speeds as
  `interval_checks.suggested`): add the suggested speed(s) to `SPEEDS=` and
  calibrate again, or measure only them with
  [`MERGE=1`](#merge1-re-measure-or-add-some-speeds)
  (`SPEEDS=suggested MERGE=1`, or *Measure these speeds* next to the note
  in the panel's report). Seen
  on a resonance or with motor groups that turn in opposite directions; on
  healthy single motors about 1 % of intervals are flagged. The report
  keeps the details (`interval_checks`) and the panel shows the same note.

The PNG report (next to the JSON) shows the vibration before and after as
heat maps, curves per harmonic and the correction that was stored:

![calibration example](img/calibration-example.png)

### Experimental: WARM=1 (quicker recalibration)

`PHASE_CORRECTION_CALIBRATE WARM=1` starts every point from the response
measured by the previous calibration (the one the current tables come
from) instead of probing it again: one run without correction, the
correction computed from the stored response, then the usual check and
refinement. A harmonic that does not get below 25 % of its uncorrected
displacement this way is probed after all; a harmonic the previous
calibration could not measure ("weak probe response") is skipped again; a
point whose previous response is incomplete is measured in full. Every
correction that is kept was measured, as in a full calibration.

It is refused (full calibration, with a console note) when the driver
setup changed since, when the tables come from `JOINT=1`, or when the
previous report is missing; it needs `AXES=along`. On black2 data it saved
about a quarter of the runs. Recalibrate in full after mechanical changes
(belts, motors, toolhead).

### MERGE=1 (re-measure or add some speeds)

`PHASE_CORRECTION_CALIBRATE SPEEDS=83 MERGE=1` measures only the given
speeds and merges them into the calibration the current tables come from,
instead of measuring everything again. It is for a speed the interval
check or a verification sweep asks for, or for a few speeds that
verified badly:

```
PHASE_CORRECTION_CALIBRATE SPEEDS=83 MERGE=1                  ; add 83 mm/s
PHASE_CORRECTION_CALIBRATE STEPPER=stepper_y SPEEDS=40,150 MERGE=1
PHASE_CORRECTION_CALIBRATE SPEEDS=suggested MERGE=1    ; what the note asked for
```

`SPEEDS=suggested` takes, per motor, the speeds the note of its
calibration names ("the correction changes fast between ... add 83 to
`SPEEDS=`": the `interval_checks` of the report the current tables come
from, at most 3 and no more than the table has places for). A suggested
speed never replaces a calibrated one: the stored list is checked again
(inside a flagged interval, 5 % from its ends and from every calibrated
speed), whatever wrote it. The report of every selected motor is read
and checked in full first; if one is missing or damaged, the command is
refused before anything moves (name the others with `STEPPER=`). Then
motors whose report suggests nothing are left out of the run (the
console names them); if no motor has a suggestion, the command is
refused. The residual peaks of a verification sweep are
not used: add those by hand.

The previous calibration report keeps every measured point. The merge
takes its points, drops those at the speeds measured now, adds the new
ones and builds the tables from all of them by the rules of a full
calibration (the same model, hold and fade-out rules, the top speed of
all the speeds together).

* **Same speed:** a previous speed within ±5 % of a new one is replaced
  by it (`SPEEDS=83` replaces anything from 78.85 to 87.15 mm/s; the
  speeds of the default plan are 20 % or more apart, so a speed between
  two of them replaces neither). Two points that close would be measured
  at different times and take two of the 31 places of a table.
* **At most 31 speeds** in the merged calibration. If the new speeds do
  not fit, the command is refused before anything moves, and says how
  many are too many and which speeds are calibrated now: put a new speed
  within 5 % of one of them to replace it, or leave some out.
* Before the run the console says what is kept, measured again, replaced
  and added, e.g. `stepper x: MERGE=1 into calibration 20261209-101500:
  kept 20,30,40,52,64,100; replaced 80 by 83; added 90 mm/s (8 of 31
  speeds)`.
* The profile is installed and saved as after a full calibration. On an
  error, a stop or a Klipper shutdown the previous tables and the
  previous on/off state come back; that holds up to the last wait before
  the profile is saved (the way back, on an IDEX the carriages, and
  switching the correction on).
* If none of the new points is accepted, the previous calibration is
  kept as it is. The report of that run then says `"kept": true` (with
  `effective_source`, the calibration still in use) and has no
  `tables_id` for the motor; what was measured is under `rejected_report`,
  `rejected_speeds`, `rejected_tables`, `rejected_notes` and
  `rejected_interval_checks`, and `report`, `speeds` and `tables` are
  empty, so no `REFIT` (of this or an older plugin version) and no
  `MERGE=1` can install it.
* With `MERGE=1` the report is written before the profile is saved, right
  after the last wait. If it cannot be written (disk full, a read-only
  results directory), the previous tables come back and the command
  fails: merged tables are of no use without the rows they were built
  from. A calibration without `MERGE=1` (also `SPLIT=1`) writes the
  report first as well, but keeps and saves its tables when that fails,
  without a report as their source and with a WARNING that `WARM=1`,
  `MERGE=1` and `REFIT` cannot work from them. `JOINT=1` saves the
  profile first and then writes its `joint-*.json` report (it is no
  source for `REFIT`, `WARM=1` or `MERGE=1` either way).
* The report is a normal calibration report with all the points
  (`REFIT`, `WARM=1` and the next `MERGE=1` work from it). Its stepper
  entry has `"merged": {"from": "calibration-<session>.json", "speeds":
  [...], "replaced": [...]}`, and every row says whether it was measured
  in this run (`"carried": false`) or carried over (`"carried": true`,
  `"measured"`: the session that measured it); `"sources"` keeps, per
  session, the accelerometer and its placement, the driver setup of every
  motor and the group frames. The next `MERGE=1` checks every session
  whose points it carries over against the live setup, each by itself (a
  current that drifts a little from merge to merge is caught once it is
  too far from the oldest carried points), and refuses carried points
  whose session is not recorded; `WARM=1` starts only from responses
  measured with the accelerometer in use, not from one that is not
  recorded. The interval check runs on
  all the points; the console summary (points corrected, in-run estimate)
  is of the points measured in this run. Gaps between the merged points
  are measured in the same run as in a full calibration (`GAPS=0`: off).
* The carried-over points were measured at another time (temperature,
  belt tension). Run `PHASE_CORRECTION_VERIFY` afterwards; if the old and
  new points do not fit together any more, calibrate in full.

`SOURCE=<session>` names the calibration the speeds were chosen for
(the session in the report's file name). If the tables of one of the
selected motors come from another calibration by the time the command
runs (a `PHASE_CORRECTION_RESTORE` or a calibration in between), it is
refused before anything moves: speeds picked for one set of calibration
speeds can replace points of another. The panel's *Measure these speeds*
and the Calibrate dialog's *Add speeds to the current calibration* send
it.

`WARM=1` (alone or with `MERGE=1`) starts a point only from rows that
were probed with the accelerometer in use and with a driver setup and
group angle within the plugin's tolerances of the live ones; that also
holds for the "weak probe response" rows it would otherwise skip without
probing. A row that itself started from an earlier calibration keeps the
session that really probed it (`"probed"`, with that session's setup in
`"sources"`), however many warm runs lie in between, so a current that
drifts a little from run to run is caught. Rows whose origin is not
recorded (among them every `WARM=1` row of a report written before
`"probed"` existed), and all rows when the report file is not the one of
the session the tables name, are probed in full. `MERGE=1` checks the
same for the rows it carries over: when what `WARM=1` took over into
them was probed on a setup outside the tolerances, or the report does
not say where it came from, the merge is refused before anything moves
and the message names the speeds to include in `SPEEDS=` (measured
again, their rows are replaced). Points that were skipped for want of
signal (`weak probe response`, `below noise`) are the accelerometer's
verdict: `MERGE=1` carries them over only when the accelerometer that
gave it (on an IDEX also the carriage mode) is the one in use, and
otherwise refuses in the same way. Corrections that were accepted with
another accelerometer are carried over.

After a downgrade to a plugin version from before `MERGE=1`: that
version's `WARM=1` reads a merged report as if one run had measured all
of it, with one accelerometer and one driver setup. Do not use `WARM=1`
there on tables that come from a merged report; calibrate in full.

It is refused, before anything moves, when there is no previous report,
it cannot be read, is not the report of that session or does not hold
what the merge needs (a row without its numbers, a field of the wrong
kind, an accepted correction above what a calibration accepts for its
harmonic, speeds above 10000 mm/s, carried-over points without a recorded
earlier session and its driver setups, a model that is not `table` or
`static`, points that give no valid tables: the message says what); when the
driver setup of any motor of the group differs from the one recorded for
the points that are carried over (also after `PHASE_CORRECTION_SAVE
ADOPT=1`, and when it is not recorded), or the angle between the motors
of a group changed since; when the
tables come from `JOINT=1` or
`SPLIT=1`, or with `JOINT=1` / `SPLIT=1` now; when the motor group or the
electrical period of the motor changed; when two speeds are the same
at the 0.01 mm/s a table stores (that check is the calibration's:
`PHASE_CORRECTION_VERIFY` and the others take such speeds); when
`HARMONICS=` or `AXES=`
differ from the previous calibration (the message names the harmonics to
give; they are compared per motor, and a report from before harmonics per
motor counts as having calibrated all of `harmonics` on every motor, so a
motor whose `harmonics_<stepper>` list got shorter since needs one full
calibration first); with `MODEL=` other than the model of the current tables (the
merge keeps that model, and checks that the previous points give valid
tables with it; `PHASE_CORRECTION_REFIT` changes it); and without
`SPEEDS=`. Motor groups and IDEX work as in a full calibration. `WARM=1`
can be combined: a speed measured again at exactly its previous value
then starts from its previous response.

### Experimental: SPLIT=1 (a table per motor of a group)

Motors that always turn together (two Y motors of a gantry, an AWD pair)
are calibrated as a group: both get the same table. That cancels the
pair at the angle between the two motors it was measured at, but the
angle is not fixed on every machine: an endstop per motor (each motor
stops at its own switch), a motor sync or a driver that lost power change
it. With one table only the error both motors share follows the angle;
where the motors differ, the correction fits less after a change, up to
worse than none (#35, a gantry with an endstop per Y motor: −65 % right
after the calibration, between +8 % and −28 % after later homings).

`PHASE_CORRECTION_CALIBRATE SPLIT=1` gives each motor of a group of two
its own table, which cancels its own error and therefore holds at any
angle between them. One accelerometer only sees the sum, so each point
is measured at two angles: the second motor of the group is moved
**alone** by about a third of an electrical period (0.26 mm on a 0.78 mm
period; the console names the motor and the distance) and back again.
While it is out, the gantry is that much out of square (like an endstop
that triggers 0.26 mm later), and the belt between AWD motors is that
much tighter or looser. Both motors are probed in the same runs; the
motor is moved back after every point and also when the calibration
fails; before and after each move, and once more at the end before
anything is installed, the microstep counter (MSCNT) of each of the two
drivers is checked against that motor's own steps since the start of the
calibration (a motor that lost steps in a stroke, or whose driver was
reset, is named), and a solo move larger than the shift is refused. A move the counters do not confirm
(the driver did not follow, a counter or a motor's angle cannot be read)
stops the calibration for good: the motor is **not** moved back by a
step count that may be wrong, on an IDEX the carriages stay where they
are, and the console names the motor and the last place the drivers
confirmed; home again, or switch the motors off, square the gantry and
home. A move counts as unconfirmed from the moment it is sent until the
counters have been read, so the same holds when the move itself fails;
and the carriages of an IDEX stay put whenever the motor is not
confirmed back at its place. Before every solo move the motor's counter
must still be where the last move left it (a driver that was reset
meanwhile is not moved "back"), and a way back that does not arrive at
the start ends the calibration. The counters are no check with coarse
steps: `SPLIT=1` needs `microsteps: 8` or more on both motors of the
pair and is refused otherwise. If Klipper shuts down while it is out, the console says so at
the next start: home again (with an endstop per motor that squares the
gantry), or switch the motors off, square the gantry as you normally do
and home.

* Groups of two motors that turn on their own, with the same direction
  sense (`dir_pin`) or with opposite ones; `JOINT=1 SPLIT=1` is refused.
  Single motors in the same run are calibrated as usual (a run with no
  pair to split is refused).
* A pair that turns in opposite senses (one `dir_pin` inverted, both in
  the same kinematic row: e.g. the two Y motors of a hybrid IDEX). The
  second motor's electrical angle then runs backwards along the travel,
  and what normal motion keeps constant is the **sum** of the two
  angles (of the two drivers' microstep counters), not their difference.
  The solo move changes that sum, the console says so
  (`the motors turn in opposite senses`), and the checks after the move
  read both counters: each against its own steps, then their sum. Seen
  from the first motor, the second one's part of the vibration, and the
  effect of its correction, is the complex conjugate and turns with
  −h × the sum, for every harmonic alike. Each motor still gets a table
  in its own angle that cancels its own error, so the result holds at
  any angle as for other pairs, and the correction is applied per motor
  as always. The profile records the sum as the pair's angle at the
  calibration (`group.rel: -1`, for information).
* All harmonics of the group (no `HARMONICS=` that leaves one out; with
  `harmonics_<stepper>` for the group that list is all of them),
  `AXES=along` only, no `WARM=1`, no `REFIT` of the report yet.
* A point counts only if the two angles together get better and neither
  angle gets worse by more than twice the scatter between two identical
  runs (or the noise, whichever is larger; measured at every speed). Points
  where one motor cannot be probed correct only the other motor, without
  refinement. If one motor of the
  pair gets no usable point at all, the previous calibration of the group
  is kept (a group is corrected as a whole).
* A point the fit rejects (`inconsistent probes`, `model does not fit`)
  with at least 0.5 µm of vibration is identified once more around the
  harmonics that passed (`re-measuring H2 -`, `(retry)` when it passed,
  `... twice` when it failed again), like the group calibration does.
  `model does not fit (other sense fits better)` at single points means
  the two angles do not agree with the model there (a disturbed run, a
  frame response); only when it shows at many points is the direction
  sense a suspect (the console warns then).
* About 18 runs per speed before refinement (a group calibration needs
  about 10), plus two short single-motor moves per speed.
* The report keeps each motor's error, response and correction per point
  (`split` in the rows) and the per-motor tables.

Without `SPLIT=1`, a group calibrated with one table now gets a note
(console, `profile_notes`, panel) when the angle between its motors has
changed since the calibration: whether it costs anything depends on how
much the motors differ, so the correction stays on.

Status: tested on one independently homed dual-Y cartesian gantry (#35:
motor vibration −78 / −76 % over ten verifications after two separate
calibrations and four homing cycles each, where one shared table had made
it worse after a homing). Please report your results.

### Experimental: AXES=3d and JOINT=1

Both are untested on hardware and may change. They follow the approach of
MRX8024's stepper ripple compensation for Klipper.

`PHASE_CORRECTION_CALIBRATE AXES=3d` reads every harmonic on all three
accelerometer axes, along the direction the probes actually moved the
accelerometer, instead of along the motor direction. For one motor the
result is the same; a wrong `axes_map` then no longer costs signal, and
the report shows how the response splits over X, Y and Z (`axes3d`), a
direct check of the mounting.

`AXES=auto` decides per point and harmonic: it reads along the motor
direction or along the 3-axis response direction, whichever stands higher
above its own noise (the noise is measured per axis; on black2 about a
third of the motor response is on Z, but Z can also be the noisiest axis).
The report marks the choice per point (`axes`). In the black2 data the
3-axis read-out was 1.2-1.4x better in the median and worse in about one
point in ten, which is the case `auto` avoids.

Lists of harmonics per motor (`harmonics_<stepper>`,
[configuration](configuration.md#harmonics-per-motor)) are not supported
with `JOINT=1`: while one is configured, `JOINT=1` is refused and tables
from a joint calibration stay off and are not changed.

The tables of one joint calibration are a unit, since each harmonic is
solved over the motors together:

* the motors are corrected together or not at all (a profile mismatch or
  a lost angle of one switches all of them off);
* they get new tables only from a `JOINT=1` run of all of them that
  includes every harmonic they have. A calibration without `JOINT=1`
  (also `SPLIT=1`, `MERGE=1`, `WARM=1`), a `JOINT=1` run of fewer motors
  or with a `HARMONICS=` that leaves one of their harmonics out,
  `PHASE_CORRECTION_REFIT` and `PHASE_CORRECTION_TRIM GAIN=` for fewer
  than all of them are refused before anything moves;
* `PHASE_CORRECTION_CLEAR STEPPER=<one of them>` clears all of them. Do
  that first to calibrate one of the motors on its own, or all of them
  without `JOINT=1`;
* a `JOINT=1` run in which nothing is accepted for one of them keeps the
  previous calibration for all.

`PHASE_CORRECTION_ENABLE FORCE=1` and the debug commands
(`PHASE_CORRECTION_SET` / `_TABLE`, then `SAVE ADOPT=1`) bypass these
checks, as they bypass the others.

Known limitations (experimental; they apply to 0.15.2 as well):

* Taking a motor of a joint calibration out of `steppers:` can leave part
  of a unit running. Use `PHASE_CORRECTION_CLEAR` first.
  (`PHASE_CORRECTION_LOAD FILE=` of a profile that replaces only some of
  the motors of a joint calibration is refused since 0.16.0-beta.6.)
* `PHASE_CORRECTION_TRIM` measures and sets a gain per motor (group),
  `TRIM RESET=1` can be given for a part of a unit, and a
  `VERIFY ARMS=h1+h2` arm of one motor (`STEPPER=`) switches only that
  motor's harmonics: these act per motor, not on the unit.
* With a harmonic left out of `harmonics` for all motors (e.g. H8), the
  tables a joint unit has for it follow the usual rule for such tables
  (kept in the file while the tables in use are the loaded ones).

`PHASE_CORRECTION_CALIBRATE JOINT=1 [TESTS=diag,axes] [POSITIONS=1|2]
[ITERATIONS=1..3]` solves the corrections of all motors together:

* moves along each motor's direction (`diag`) and along X and Y (`axes`,
  where on CoreXY both belts turn, one of them reversed in Y moves);
  `POSITIONS=2` repeats the axis moves a fraction of a millimetre further
  along the other axis, which changes the phase between the motors (the
  shift is chosen so every harmonic gets a large phase change: 0.13 mm,
  120° at H1/H2/H4/H8, on a 0.8 mm period);
* every turning motor is probed on its own while the others hold their
  corrections; all three accelerometer axes are read and the response
  model has a conjugate term, so a reversed motor needs no special case;
* per speed and harmonic the solution is measured on every move before it
  is kept: the sum over the moves must improve by at least 30 % and no
  move may get clearly worse ("kept: less than 30 % better" / "kept: worse
  on …" otherwise; `ITERATIONS=2` and 3 refine against the kept state by
  the same rule). AWD partners of one belt are pulled toward equal tables
  (the moves cannot tell them apart; the console marks them "weak");
* after the last speed, a point whose harmonic improved by less than 60 %
  against no correction (typically at a mechanical resonance, where the
  response is not repeatable) is measured once more, back to back with
  the table **without** that point (the interpolation between the other
  speeds). The point is dropped when the interpolation does as well
  ("interpolation check … point dropped"); the report keeps the runs
  (`interp_checks`). On a 6-motor IDEX machine two such points at
  resonances had passed the check against no correction and made the
  verification worse there than the profile without them;
* at the end the same note as after the standard calibration, **"the
  correction changes fast between …"** (above), names the speed intervals
  where the stored correction turns or changes size too fast for the
  interpolation between two calibration speeds; add the suggested speeds
  to `SPEEDS=` and calibrate again. Motors that turn together with the
  same sense in every move (AWD partners, "stepper_y + stepper_y1
  (together)") are checked by the sum of their corrections: the split
  between them jumps from speed to speed without harm, a move feels the
  sum. A motor that the moves can tell apart is checked on its own. What
  is at stake is the motor's share of the uncorrected vibration of its
  moves; a change within the measurement's error (noise, or a response
  fit that is off by more) is not reported. If most intervals of a pair
  are listed, the solution itself is not consistent from speed to speed
  and more speeds will not settle it. The report keeps the details
  (`interval_checks`, per motor or pair).

It takes several times longer than the standard calibration (the console
shows an estimate) and writes `joint-<date>.json` instead of the
calibration report (no PNG, no `REFIT`). Verify the result with
`PHASE_CORRECTION_VERIFY` as usual.

#### Machines where no motor turns alone (four-motor hybrid CoreXY)

On some machines every move turns several motors, e.g. a RatRig V-Core 4
hybrid with four XY motors (`stepper_x` = x−y, `stepper_x1` = x+y
mirrored, `stepper_y` and `stepper_y1` = y): an X move turns both X
motors, a Y move all four, a diagonal one X motor at twice the speed of
the Y pair. The standard calibration and verification need a motor that
turns alone, so they stop with "cannot move on its own"; use the joint
calibration and verify by moves instead (since 0.13):

```gcode
G28
PHASE_CORRECTION_CALIBRATE JOINT=1 POSITIONS=2
PHASE_CORRECTION_VERIFY MOVES=1
```

* The joint calibration then uses the X and Y moves at two positions (the
  second shifts the phase between the X motors); diagonals whose motors
  would run at different speeds are left out (console: "left out"). Motors
  with identical rows (the Y pair) are a motor group as usual.
* `PHASE_CORRECTION_VERIFY MOVES=1` compares OFF and ON for the X and the
  Y move (report keys `move X`, `move Y`, with the turning motors under
  `moves`) instead of per motor. It also works on any other machine.
* On an IDEX, `CARRIAGES=COPY` runs both with the carriages in COPY mode
  (the primary carriage at the measuring centre, the other one following
  at the safe distance); a hybrid CoreXY IDEX then turns its motors like
  the four-motor hybrid above. The modes are restored at the end. Each
  move is read by one accelerometer, so the motors of the other carriage
  are seen only through the frame: a test mode, the standard per-carriage
  calibration stays the right one for an IDEX.
* Without `POSITIONS=`, `JOINT=1` uses two positions on such machines.

Status: the solution was checked on a simulated machine; the first run on
a printer is still to come. Please report your results (README, FAQ).

## PHASE_CORRECTION_VERIFY

```
PHASE_CORRECTION_VERIFY [STEPPER=] [SPEEDS=] [REPEATS=3] [ARMS=off,on]
    [MIDPOINTS=0|1] [SWEEP=1|FROM:TO:STEP] [FORCE=1] [CENTER_X= CENTER_Y=] [Z_HEIGHT=]
    [MAX_SPEED=] [ACCEL=] [ACCEL_CHIP=] [TRAVEL_SPEED=] [RAW=0|1]
```

An independent measurement: new runs in randomised, interleaved ON/OFF
order; no value from the calibration report is reused.

* Every speed and direction runs with the correction ON and OFF.
* `REPEATS` 2–10, default 3. `SPEEDS` default: 10 points over 12.5–350 Hz
  (10, 14.5, 21, 30.4, 44, 63.7, 92.2, 133.5, 193.4, 280 mm/s at a 0.8 mm
  period: evenly spaced on a log axis, each about 1.45x the one before).
  The two lowest are below the calibration speeds, where the correction
  uses held values. About 4–5 min per motor.
* A harmonic whose reading (correction off) is below twice the
  accelerometer's noise at that speed is listed as such: there neither an
  improvement nor a worsening is real. This happens mostly for H1 at
  10–20 mm/s, where its frequency is 12–25 Hz.
* Every verified motor needs a loaded calibration that matches its driver
  setup (use `STEPPER=` to verify only one motor and its group).

**Check between speeds** (beta.5). In the panel, open Verify and expand
the speed settings. Select the halfway option for this run, or run

```
PHASE_CORRECTION_VERIFY STEPPER=stepper_y SPEEDS=145,160,175 MIDPOINTS=1
```

This checks 145, **152.5**, 160, **167.5** and 175 motor mm/s. Each motor
uses its own sorted list of usable verification speeds. To test interpolation
between calibration points, supply those speeds explicitly. The default list
comes from VERIFY. Every extra speed must pass the same motion checks. If no
motor has room for a midpoint the command stops before measuring.

With three repeats, two arms and both directions, five speeds take 60
measurement strokes per motor. The extra speeds count towards the totals.
Use identical speed lists when comparing runs. The JSON `midpoints` field
lists the added speeds per motor. This option defaults to off and cannot be
combined with SWEEP or TRIM. VERIFY leaves the saved profile unchanged.

**Reading the direction checks** (beta.5). Fixed-speed VERIFY reports
`improved`, `regression` or `inconclusive` separately for each motor,
speed, direction and comparison against the first arm. The Compare action
also pairs current directly against previous. The console lists speeds to
review. Expand the panel's repeatability card for the individual changes,
pair counts and reasons. These checks use the printer's accelerometer alone.

* The check uses the motor's harmonic RSS. Where sensor coverage changes
  across strokes, only orders measured throughout that speed count. See
  `mixed_band` for the orders omitted because coverage varied.
* All requested repeats must have a positive pair, with at least three
  repeats. A disturbed stroke makes the whole speed inconclusive. Missing
  noise estimates or no common measurable orders also prevent a decision.
* A 95% t interval on paired log ratios must exclude zero change. In the
  same direction as that change, a strict majority of pairs must exceed
  both 10% of the reference value and twice the combined noise floor.
  The floor combines the per-order noise estimates from both strokes by
  root-sum-square, allowing for rounding.
* These are per-comparison checks. There is no adjustment for testing many
  speeds. Confirm isolated regressions in a repeat run. An inconclusive
  result can also mean the change was too small to distinguish. The pooled
  speed and range statistics remain available.
* JSON readers can use `by_arm.<arm>.<motor>.disp_harm.evidence` and
  `current_vs_previous.<motor>.evidence`. Older reports lack these fields.

The calibration panel also shows skipped points, estimated sensor limits
and endpoint scatter for high-speed REFIT. It uses the final three planned
speeds, excluding gap points, and checks H1 and H2 separately in each
direction. Treat it as a preview. REFIT checks the actual requested cutoff
and reports why a direction was excluded. See [High-speed trials](../HIGH-SPEED.md).

**Fine sweep** (`SWEEP=1`): many speeds instead of 10, one repeat
(`REPEATS=` still works), to find a residual *between* the calibration
speeds, where a harmonic crosses a resonance of the motor or the frame.
`SWEEP=1` is every 2.5 Hz of electrical frequency from 20 to 150 Hz (16 to
120 mm/s in 2 mm/s steps at a 0.8 mm period, 53 speeds, about 8 min per
motor); `SWEEP=150:260:2` sets the range in motor mm/s (at most 200
speeds). The report plots each harmonic over speed (correction on solid,
off dashed, the calibration speeds as grey lines) and the summary lists
the largest residuals with the calibration speeds around them, e.g.
`162 mm/s H2 0.61 um (off 0.93), between calibration speeds 150 and
188`. A residual peak there is the place for an extra calibration speed
(`PHASE_CORRECTION_CALIBRATE SPEEDS=<the new speed> MERGE=1`, or
`SPEEDS=` with the whole grid plus the new speed).

It reports, per speed:

* **motor harmonics**: displacement at the corrected harmonics, combined
  as root-sum-square (RSS). This is what phase correction can remove. On
  the test printer about −80 to −90 % over 20–280 mm/s
  ([results](results.md)). Harmonics above the accelerometer's band are not measured
  (the report lists them per row as `out_of_band`, stored as 0).
  With `harmonics_<stepper>` a motor counts the harmonics of its own list
  (`motor_harmonics` in the report). Every harmonic of `harmonics` is
  still measured on it (`disp_h`), and for such a motor the console, the
  PNG and the panel also give the change with the others counted
  (`disp_harm_all`, `by_arm.<arm>.<motor>.disp_harm_all`): a harmonic that
  is not corrected is as large on as off, so it pulls that figure towards
  zero. Compare two lists (H4 in a motor's list or not) on this second
  figure or per harmonic; the first one counts fewer harmonics for the
  shorter list and looks better for that alone. The checks for a
  correction that makes a harmonic worse and for readings below the
  noise look at the motor's own harmonics.
* **all vibration ≥20 Hz**: RMS displacement along the motor's direction
  of travel from 20 Hz to the accelerometer's band limit (1200 Hz with an
  ADXL345, at most 1400 Hz; `band_hz` in the report), all frequencies, not
  only the motor's harmonics. Above ~100 mm/s frame resonances usually
  dominate, so the change there is small.

How to read the numbers:

* `off_um` / `on_um` are mean amplitudes over the repeats. The **change**
  is the geometric mean of the paired ON/OFF ratios (directions averaged
  within each repeat), so it is not exactly `on/off` of the means.
* Brackets / whiskers show the 95 % confidence interval over the repeats.
  An interval that crosses 0 % means that speed showed no clear change.
* When at least a third of the speeds lie far outside the calibrated
  speeds (below half the lowest stored speed, or above the fade-out end),
  the verification says so: there it tests held or faded values, not the
  calibration. A correction that makes only such speeds worse is reported
  as outside the calibrated speeds, not as a changed motor error.
* The headline ("motor vibration change", `total` in the report; negative
  is less vibration) compares
  the vibration averaged over the speed range on a log speed axis: the
  shaded area between the off and on curves. Large vibration weighs more
  than small, one speed cannot carry it. Its confidence interval comes from
  the repeats.
* Next to it: the per-speed range with the weakest speed (`worst`), and the
  "typical speed" (`overall`), the geometric mean of the per-speed changes,
  where every speed weighs the same.
* Look at the speeds you print at, and at any speed that got worse.

### Comparing other states: ARMS=

`ARMS=` compares other correction states, interleaved in the same way
(2–5 distinct arms, each compared with the first):

| arm | |
|---|---|
| `off` | correction disabled |
| `on` | the loaded tables |
| `h1+h2`, `h4`, ... | the loaded tables, only these harmonics (ablation) |
| `zero` | a negligible correction (1e-5 rad): only the finer step compression of a corrected motor, no correction |
| `previous` | The backup used by RESTORE. Only in `ARMS=off,on,previous` without SWEEP. The plugin checks the backup before the first stroke, even with `FORCE=1`. |
| `file:NAME` | the tables of another profile file in the results directory, e.g. one written by `PHASE_CORRECTION_REFIT OUT=`. The file needs tables for every verified motor (use `STEPPER=` for a one-motor file); a file calibrated on another driver setup is refused unless `FORCE=1` |
| `lut:h4=E` / `lut:h4=E+h8=F` | experimental, drivers with `lut_static` (TMC5160/2160/5262/2130/2240): correction off, the driver's microstep table (MSLUT) gets Klipper's **default** table plus `E·sin(4θ)` (+ `F·sin(8θ)`) rad. Absolute, not added to a custom table already in `printer.cfg`; `lut:h4=0` is the stock table. Written at run time only for this arm and restored afterwards. \|E\| ≤ 0.05 rad; the table resolution is ~4 mrad. To keep a table, use `PHASE_CORRECTION_CALIBRATE_LUT`. |

Example: `PHASE_CORRECTION_VERIFY ARMS=off,on,file:static.json` compares the
table and the static model against no correction in one run. In the report
`by_arm` holds every arm against the first (`arms[0]`, the reference) and
`spectra.<stepper>.arms` the spectrum of every arm. The web panel and the
PNG show the second arm against the first; for more arms use the JSON or
`tools/diag_eval.py`.

### Compare with the previous profile

```text
PHASE_CORRECTION_VERIFY ARMS=off,on,previous
```

This measures all selected motors in three interleaved states, about 50 %
more strokes than a normal verification. Use `STEPPER=` for a single
motor or group. The previous profile must have compatible tables for
every selected motor. Neither profile is written. As with file arms,
a temporary TRIM on the active tables does not scale the backup.
The result dialog reports the paired change. A warning that names
the previous profile concerns the backup alone. Check which profile
produced the warning before changing an active calibration.

The panel plots all three curves and shows the direct change from the
previous profile to the current one. A negative value means less motor
vibration with the current profile. The report adds `previous_saved` and
`current_vs_previous`. Each direct comparison uses pairs from the same
speed, direction and repeat, with a 95 % interval across repeat blocks.
In these direct results, `off_um` is the previous value and `on_um` is
the current value. The ordinary `by_arm` entries still use off as the
reference. Look at individual speeds as well as the average. A gain at
one speed can mask a loss at another.

Reports carry a format number (`schema`, 3 since 0.9.0). Verification
reports must be format 3 (the panel, the PNG and `tools/diag_eval.py`
refuse others); calibration reports of format 2 and 3 are read (panel,
PNG, `REFIT`).

The report also stores the displacement spectrum per speed (every arm) and
the host→MCU bytes of each run (`tx_bytes`) and, on drivers that report
it, the lowest and median `CS_ACTUAL` during the cruise (`cs_actual`, the
current scale CoolStep may lower; calibration and verification print a
note when it drops below `IRUN`). The PNG shows the spectrum at
the speed with the largest vibration, plus a map of the ON/OFF change in dB over
speed and frequency (one band per measured speed: nothing between two speeds
is measured; `SWEEP=1` measures a fine sweep). The [web panel](web_panel.md)
shows the spectrum at any speed.

**Disturbed strokes.** A stroke where one harmonic is more than 4× the
median of the other repeats of its speed, direction and arm (and 4× its
noise) while every other harmonic stays within 2× of its median is a bump or
a sway during that stroke, not the motor: a changed motor error shows in
every repeat. With 4 or more repeats such strokes are marked in the report
(`disturbed`: rep, speed, direction, arm, harmonic) and left out of the
comparison together with the other arms' strokes of the same repeat, speed
and direction, so the pairs stay paired. The test is the same for every
arm; if more than a third of a speed's strokes are hit they stay in (run
again), and more disturbed strokes with the correction than without is a
warning.

**Link to the MCU.** From `tx_bytes` the verification prints what the
correction adds to the host→MCU data per speed for each MCU and warns when
that gets close to what its link carries ([link budget](hardware.md#link-budget);
the USB-CAN bridge MCU itself counts as USB).

![verification example](img/verify-example.png)

Progress of the measurements is visible in Mainsail's status line (with
`[display_status]`) and, in detail, in the [web panel](web_panel.md).

## PHASE_CORRECTION_CALIBRATE_LUT

```
PHASE_CORRECTION_CALIBRATE_LUT [STEPPER=] [SPEEDS=] [STEP=0.006]
    [CENTER_X= CENTER_Y=] [Z_HEIGHT=] [ACCEL=] [ACCEL_CHIP=] ...
```

Drivers with a programmable microstep table (TMC5160, TMC2160, TMC5262, TMC2130,
TMC2240; `lut_static` in the status `capabilities`) can cancel the
**static** part of a motor's fourth harmonic (H4) inside the driver:
Klipper's default sine table plus an angle offset `ε·sin(4θ)`. In
spreadCycle that works at every speed, also below ~20 mm/s where the
step-timing correction is weak, and costs no host or MCU load (stealthChop
regulates voltage, not current, so there the effect depends on speed and
temperature). TMC2209/2208 have a fixed table and cannot do this. A driver
with `OFFSET_SIN90` set (TMC2240, TMC5262) is refused: the tables assume
0.

The command measures ε per motor with the correction off: at speeds that
put H4 at 30–100 Hz (default 6, 8, 10, 13, 16, 20 mm/s at a 0.8 mm period;
`STEPPER` default all motors), three runs per speed and direction with the
current table and with tables ±`STEP` rad around it (`STEP` 0.002–0.02;
kept inside the ±50 mrad limit, and refused when rounding to whole table
steps would leave the three tables too close), then the optimum by least
squares, combined over the points. About 2–3 minutes per motor. The motion
is the same as for the calibration. The driver takes over a rewritten
table fully only after passing MSCNT 0, so after every table change the
motor first moves over a little more than one electrical period inside the
stroke before it is measured (also in `lut:` verification arms), with a
short stop at each end so input shaping cannot cut the move short. After
the original table is written back at the end, the motor makes the same
move around the centre, so the printer gets the original currents back
before the next print.

It **changes nothing permanently**: the driver's table is rewritten during
the measurement and restored at the end (after an emergency stop in the
middle, a Klipper restart restores it). The result is a `lut-<date>.json`
report and, per motor, the `driver_MSLUT*`, `driver_W*`, `driver_X*` and
`driver_START_SIN*` lines. To use them:

1. Copy your current `[tmc5160 stepper_x]` (etc.) section first, so you can
   go back.
2. Put the lines into that section.
3. Restart Klipper. The saved calibration no longer matches the driver
   (`wavetable default->custom-…`) and the correction stays off.
4. Run `PHASE_CORRECTION_CALIBRATE` again (and `PHASE_CORRECTION_VERIFY`).

The table is a driver setting: `PHASE_CORRECTION_DISABLE`, the `off` arm of
a verification and removing the plugin do not remove it. To go back, restore
the previous driver lines and restart Klipper.

**Sensorless homing:** the table also stays in the driver while homing (the
plugin only mutes the step-timing correction there), and a different
current wave changes the StallGuard reading. After installing a table on an
axis that homes sensorless, home once with a hand on the power switch and
adjust the StallGuard threshold (`driver_SGTHRS` on TMC2209, `driver_SGT`
on TMC2130/5160, `driver_SG4_THRS` on TMC2240 with StallGuard4; the
console names it) if it triggers too early or not at
all. The command reminds you when the motor's `endstop_pin` is a
`virtual_endstop`.

To try a table before editing `printer.cfg`, use a verification arm:
`PHASE_CORRECTION_VERIFY SPEEDS=6,8,10,13,16,20 ARMS=off,lut:h4=0.012`.
Running the command again with the new table in place measures around it;
a result within ~1 mrad of the current table means it is done.

The table can only carry the sine part of H4 (quarter-wave symmetry); the
cosine part and H1/H2 remain for the step-timing correction. On the test
printer (Voron Trident, OMC 17HS19-2504S-H, 64 µsteps):

* the measured offsets were +12 mrad (X) and +10 mrad (Y); a second run
  with these tables installed measured within 1 mrad of them;
* with the tables installed and the step timing recalibrated, the
  motor-harmonic vibration at 6–16 mm/s with correction on fell from 10.7
  to 5.6 µm (X) and from 5.2 to 3.6 µm (Y); most of that gain comes from
  the table itself and also shows with the correction off.

Other motors need other values: measure, do not copy.

**H1 through `START_SIN` / `START_SIN90`: tried, not used.** The two seed
fields are where the driver's current accumulator starts at MSCNT 0; it
then only adds the table's steps. Moving one by n LSB puts a DC offset of n
LSB on that coil for the whole period (black2, TMC5160: coil current reads
over a period at `START_SIN90` 249 / 245 and `START_SIN` 2 were off by
exactly +2 / −2 / +2 on that coil only). That is an H1 angle error of about
4 mrad per LSB, so it can cancel a static H1 in the driver. On black2
(verification arms `lut:h4=0.012+sin=3` etc., correction off, 8–64 mm/s)
`START_SIN` +3 cut H1 in one direction by 60–92 % from 14.5 mm/s up (at the
40 mm/s resonance 9.4 → 0.7 µm), but only partly in the other direction
(9.5 → 7.2 µm: H1 differs between the directions, the offset is one fixed
phase), and at 8–10 mm/s H4 got 3–10 times larger with every seed offset
(the offset moves the coil's zero crossing, probably where the chopper
distorts the current at low speed). Overall −8 %, `START_SIN90` ±3 +19 % and
+50 %. The step-timing correction handles H1 per direction already, and the
low speeds are the reason for a table in the driver, so the plugin does not
write seeds (the `+sin=N` / `+sin90=N` arms of that test were removed
again: a seed offset stays in the driver until the motor next passes
MSCNT 0).

## PHASE_CORRECTION_LIVE

```
PHASE_CORRECTION_LIVE [STEPPER=<name>] [SPEED=] [STROKES=] [SWITCH=2]
    [MODE=alternate|off|on] [CENTER_X= CENTER_Y=] [Z_HEIGHT=] [ACCEL=]
    [ACCEL_CHIP=] [TRAVEL_SPEED=] [RAW=0|1]
```

A quick look at one motor (default: the first configured) at one motor
speed: strokes back and forth through the centre, the correction switched
off and on every `SWITCH` strokes. After every stroke the console prints
the motor harmonics in µm, and the status object `live` (and the web
panel's **Live** button) shows the RMS per harmonic for off and on and the
change. About 1.5 s per stroke.

* `SPEED` (motor mm/s) and `STROKES` default to `live_speed` (40) and
  `live_strokes` (24).
* With an odd `SWITCH` (e.g. 1) the order goes off,on,on,off so that
  both states get both directions equally; use a multiple of
  4 × `SWITCH` strokes for a fully balanced comparison.
* `MODE=off` only watches the uncorrected motor (also without a
  calibration), `MODE=on` keeps the correction on.
* Stop it after the current stroke with the panel's *Stop* button or
  `POST /printer/phase_correction/stop` (the G-code queue is busy while it
  runs, so a G-code cannot stop it; `live_stop` is the older name). An
  emergency stop works too.
* The correction state from before is restored afterwards.
* A few strokes at one speed are not a verification: use
  `PHASE_CORRECTION_VERIFY` for numbers with confidence intervals. With
  `RAW=1` it also writes `live-<session>.json` and the raw data.

## Experimental step history lookup

Add `BATCH_HISTORY=1` to CALIBRATE or VERIFY to try batched position lookup
on firmware with last-edge step history. The default is off. This only reads
completed strokes. Nearest-edge histories, unsupported packet formats, full
buffers and failed cross-checks use the standard firmware lookup. Reports
include the number of strokes on each path in `history_counts` when requested.
This option leaves the correction, step compression and sensor limits unchanged.

## Raw data

With `RAW=1` (or `keep_raw: True`) CALIBRATE, VERIFY, CALIBRATE_LUT and
LIVE keep every stroke's accelerometer samples and write them as
`raw-<type>-<session>.npz` next to the report (the report's `raw` field
names it). Each stroke has the sample times, the acceleration in X/Y/Z
(after `axes_map`), the motor's electrical angle and position, plus the
motor, speed, direction and what was measured (probe correction, arm,
repeat). `tools/raw_lockin.py` analyses a file again without the printer:
the lock-in per harmonic and the axes check per stroke, grouped like the
report ([tools](tools.md)). Reports also contain `accel_rates` (samples/s
per accelerometer) and `axes_check` (per motor: RMS displacement along,
across and in Z, their ratios and warnings).

## Other commands

| Command | |
|---|---|
| `PHASE_CORRECTION_STATUS [MSCNT=1]` | State, tables, speed range, capabilities. `MSCNT=1` reads every driver's microstep counter and checks the electrical-angle reference against it; the error should be 0. Refused while printing. |
| `PHASE_CORRECTION_ENABLE [FORCE=1] [ALLOW_PRINT=1]` | Enable. Refused with "no calibration" when there are no tables, and with "profile does not match the driver setup (...)" when **any** calibrated motor's fingerprint differs from the current setup. `FORCE=1` enables anyway and also corrects the mismatched motors, until `DISABLE`, `LOAD`, the next calibration or a restart. (At startup it is different: matching motors are enabled automatically and only mismatched ones stay off. To get that state back after a manual `DISABLE`, restart or `CLEAR STEPPER=` the mismatched motor.) |
| `PHASE_CORRECTION_DISABLE [ALLOW_PRINT=1]` | Disable until the next restart (or `ENABLE`). The step output is then stock (see [how it works](how_it_works.md)). A microstep table in `printer.cfg` stays active. |
| `PHASE_CORRECTION_VIBRATION_TEST [TOOL=auto\|shaketune\|wobblescope]` | OFF/ON comparison with Shake&Tune or Wobblescope (setting `vibration_test`), the other options as `PHASE_CORRECTION_SHAKETUNE` / `WOBBLESCOPE` ([docs](shaketune.md)) |
| `PHASE_CORRECTION_PLOT [REPORT=calibration-...json] [THEME=light\|dark]` | Draw the PNG of a report in the background (default: the newest reports without a PNG). `THEME=` draws in that theme instead of `plot_theme`; without `REPORT=` it redraws the recent reports. Needs matplotlib in Klipper's Python; errors go to `report.log` in the results folder. The panel's *Draw PNG*. |
| `PHASE_CORRECTION_STOP` | Stop after the current calibration stroke, verification point or comparison test. The same as the panel's stop button (`POST /printer/phase_correction/stop`); from the console it works only when the G-code queue is free (WOBBLESCOPE), the other measurements hold it. |
| `PHASE_CORRECTION_GUIDE [STEP=0-4]` | The web panel's first calibration guide as a pop-up (`action:prompt`: Mainsail, Fluidd, KlipperScreen), text only: what the correction does, what the calibration will do on this printer (time, motors), a readiness check (numpy, accelerometer per motor, homing, nothing printing) and how to read the result. Moves nothing itself; its *Home all axes…* and *Calibrate…* buttons ask once more before `G28` / `PHASE_CORRECTION_CALIBRATE` (the buttons call it with `ACTION=` / `FROM=`, not meant to be typed). Without a profile Klipper's start prints a one-line hint to it. |
| `PHASE_CORRECTION_PROMPT [ACTION=close\|verify\|disable]` | The buttons of the result pop-up shown after a calibration or verification (`end_prompt`): close it, and with `ACTION=` run the verification or disable the correction. |
| `PHASE_CORRECTION_SAVE [ADOPT=1]` | Save the tables to the configured profile. Each motor keeps the driver fingerprint it was calibrated with. `ADOPT=1` records the current setup for **every** motor with tables (and the current angle between the motors of a pair, see [hardware](hardware.md#awd)); check all listed differences first, and recalibrate a motor that really changed (`CALIBRATE STEPPER=`). `ADOPT=1` is refused while printing (it can switch a motor's correction on). |
| `PHASE_CORRECTION_TRIM [STEPPER=] [SPEEDS=] [REPEATS=2] [ALLOW_PRINT=1]` / `GAIN=0.95` / `RESET=1` | Experimental. Scale the whole correction to the size of the motor's error now, e.g. in `PRINT_START` after a heat soak (see [Tips](#tips), temperature). The measurement moves the toolhead and needs it homed; inside a print (`PRINT_START`) it needs `ALLOW_PRINT=1`, otherwise it is refused and the print stops. `STEPPER=` takes the motor's whole group. Measures off/on at up to four of the verification speeds up to 60 mm/s (the lowest one if none is that slow; `SPEEDS=` uses exactly those), `REPEATS=1`–`5`, both directions (about 2 min; black2: x1.073 / x1.082 from two runs with `REPEATS=3`), and fits one gain per motor (group) that minimises the remaining motor harmonics; limited to 0.7–1.3. A gain within 2 % of the current one is left as it is. Otherwise the fitted gain is measured back to back against the current one (about 2 min more) and kept only when the sum gets smaller and no speed/direction gets worse (more than 25 % plus twice the noise, the joint calibration's rule): one gain fits when the motor's error changed in size, not when the tables miss at some speeds (black2 warm, X: x1.14 at 21 mm/s but x1.04 at 44 mm/s; the fit x1.095 took 44 mm/s from 0.45 to 0.89 µm and the verification from −85 to −83 %). Then it says so and keeps the current gain; recalibrate if the verification got worse. `GAIN=` sets it without measuring (only motors with tables; a group changes together or not at all), `RESET=1` goes back to 1; both also while printing (e.g. from a temperature macro) without waiting for the motion queue: the correction moves to the new gain over the next step generations, at most a quarter of a microstep each (a large change takes a few seconds of printing). Kept until a restart, a new calibration or `LOAD`; the profile is not changed. `STATUS`, the status object (`trim`) and every report written meanwhile (`meta.steppers.<motor>.trim`) show it. |
| `PHASE_CORRECTION_RESTORE` | Swap the profile with the previous one (`profile.prev.json` next to it). A calibration or `SAVE` that changes the tables keeps the replaced profile there; `RESTORE` loads it (whole file checked first, as `LOAD`) and makes the replaced one the previous, so `RESTORE` again goes back. Not while printing. |
| `PHASE_CORRECTION_LOAD [FILE=]` | Load a profile (default: the configured `profile`). A relative `FILE=` is looked up in the results directory. The whole file is checked first; on any error (also a report or another JSON file) the previous tables stay. Motors that are not in the file keep their current tables (refused when one of them was calibrated together with a motor in the file, `JOINT=1`: `CLEAR` first). `SAVE` afterwards writes everything to the configured profile. |
| `PHASE_CORRECTION_CLEAR [STEPPER=]` | Clear tables in memory. The saved profile comes back at the next restart; follow with `SAVE` to make it permanent. |
| `PHASE_CORRECTION_SETTINGS [<OPTION>=<value>] [<OPTION>=default] [RESET=1]` | Show or change the measurement settings that the web panel's Settings tab edits (see [configuration](configuration.md#settings-from-the-web-panel)). Option names as in `printer.cfg`, e.g. `CALIBRATION_MAX_SPEED=200`, `CALIBRATION_SPEEDS=20,40,80`, `CALIBRATION_CENTER=auto`, `ACCEL_CHIP="adxl345 toolhead"`; `=default` goes back to `printer.cfg`. Refused while a measurement runs. |
| `PHASE_CORRECTION_REFIT REPORT= [MODEL=static] [STEPPER=] [OUT=] [MAX_MOTOR_SPEED=] [EXTRAPOLATION=off] [H1_BLEND=0] [H1_OMIT=] [H1_DIRECTION=]` | Rebuild the tables from a saved `calibration-*.json` with another model, without moving the printer. Reports of another format (`schema`) are refused. Without `OUT=` the result is applied (then `SAVE`; refused while printing); with `OUT=name.json` it is written as a separate profile in the results directory, e.g. for a `VERIFY ARMS=` comparison (a plain file name; it may not replace the profile, `settings.json` or a report). |

ENABLE, DISABLE, LOAD, CLEAR, `STATUS MSCNT=1`, REFIT without `OUT=` and the
measurements are refused while a print is running or paused, because each of
them waits for the motion queue to drain. `PHASE_CORRECTION_ENABLE
ALLOW_PRINT=1` / `DISABLE ALLOW_PRINT=1` accept that short pause, e.g. from
a layer-change macro that switches the correction for an ON/OFF comparison
print.

The status is in Moonraker as the `phase_correction` object; see
[status.md](status.md).

### Reusing calibration reports

Open a saved `calibration-*.json` in the panel under **Calibration →
Correction by speed**. For standard individual table calibrations, select
the motor and harmonic, then choose **Export PNG**. The panel plots
amplitude in µm and unwrapped phase in degrees for both directions.
Calibration report schemas 2 and 3 work without RAW data or new motion.
The saved profile alone does not contain all the measurement rows.

To compare orders, choose **All harmonics** in the **Harmonic** menu
of a multi-harmonic table report. Pick the positive or negative motor
direction, then use the checkboxes to show individual curves. The two
plots share a speed axis. Amplitude is in milliradians of electrical
angle (mrad) or equivalent travel (µm). Phase is unwrapped separately
for each harmonic in degrees. **Export PNG** saves both plots together.

The overlay shows nonzero table coefficients at accepted calibration
speeds, before runtime gain. Lines connect those samples, including
across gaps. Added hold and fade points are omitted. Use the single
harmonic view to compare both directions or preview a fade.

To compare a speed-dependent table with a fixed H1/H2 fit, use
`PHASE_CORRECTION_REFIT REPORT=calibration-YYYYMMDD-HHMMSS.json MODEL=static OUT=static.json`.
If the original table is active, compare `ARMS=off,on,file:static.json`
with [VERIFY](#phase_correction_verify). Reuse prior verification results
if the relevant variants and speeds were already measured. A calibration
report cannot reconstruct an independent vibration measurement.

### Experimental ROBUST recheck

All ROBUST options default to off. `PHASE_CORRECTION_CALIBRATE ROBUST=1`
can remeasure **one suspect H1 point per independent motor**. This moves
the printer and saves the calibration as usual. Home first, clear the bed,
supervise the run and keep your usual speed range. The additional work can
cost up to **37 strokes per motor** beyond the estimate, or **61** with
`ROBUST_ADAPTIVE=1`. This can be a large fraction of a short calibration.

Use a fresh `MODEL=table` run with all configured motor harmonics including
H1, default fade and `AXES=along`. Incompatible with WARM, MERGE, SPLIT,
JOINT or shared motors. GAPS may run first. With no suitable point ROBUST
adds no motion. It uses only the configured accelerometer.

1. Pick the largest H1 deviation flagged by the [neighbour check](#checking-a-calibration-point).
   Repeat that order with the others held at their new table values.
   The probe is 10 mrad, reduced to 5 mrad for a strong but inconsistent
   response. The planner requests 1.5 or 2 seconds of cruise, travel permitting.
2. Screen distinct safe corrections at that speed. Compare the repeat,
   a geometric median and a response-weighted mean of the repeat and its
   neighbours, interpolation across the neighbours, and a half blend of
   the median with the original point.
3. Independently compare the best candidate against the ordinary calibration
   **from this run**. Use four new randomized pairs at the point and at each
   adjacent midpoint in the affected direction. The VERIFY evidence rule
   must show improvement in the harmonic total at all three speeds and in
   the selected order at the centre, with no increase in that order's
   estimated vibration on either flank.
4. Keep the original value on missing required bandwidth, detected disturbance,
   unsuccessful repeat or insufficient evidence. The upper median of
   the candidate's measured centre residuals must also beat both the
   original residual and the uncorrected amplitude for that order.

#### Independent decisions for each direction

Use 0.18.0-beta.7 or newer for these options. Check the version in
`PHASE_CORRECTION_STATUS` after restarting Klipper. Beta.6 accepts at
most `ROBUST=1`. Its reports contain a single decision per motor.

In the panel, open **Calibrate → New calibration** and select **Check
each motor direction separately**. This option starts unchecked. It
appears when the plugin reports eligible independent motors with H1,
the table model and default fade. It includes H2 when all motors
support it. Adding speeds to an existing calibration skips ROBUST.

`PHASE_CORRECTION_CALIBRATE ROBUST=2 ROBUST_H2=1` checks up to one
suspect H1 or H2 point **in each direction of each independent motor**.
Without `ROBUST_H2=1` only H1 is eligible. Each direction gets its own
ranking, screening, paired checks and decision. The two directions can
select different speeds and orders. A direction with no eligible point
adds no motion. The existing thresholds apply separately to each direction.

For example, a confirmed H2 correction in the positive direction can
be saved while the negative direction keeps its initial fit. A normal
rejection leaves the other direction's decision intact. Stopping the
calibration or encountering a fatal error rolls back the entire run.
The report stores the two results in `steppers.<name>.robust.directions`,
with `direction` equal to 1 or -1. The panel displays each result.

With both `ROBUST=2` and `ROBUST_H2=1`, a direction without a flagged
point or endpoint can include an optional `h2_review` in its report.
By default this suggests one interior speed for a separate experiment.
The suggestion adds no motion and cannot change the profile or decision. The two
adjacent planned speeds must have accepted H2 measurements. The
measured residual and the estimated response to interpolating across
the middle point must both exceed twice the noise. The smaller of the
two displacements (`score_um`) sets priority among feasible checks.
The score gives no indication of whether interpolation would help.
Compare the two tables at the centre and on both sides before drawing
a conclusion.

The same direction can also report `h2_residual` for one accepted H2
point worth measuring again. The first and last speeds are eligible too.
A poor neighbour can affect an interpolation test, so this speed can
differ from the suggested interior speed. The panel shows the remaining
H2 displacement and the experimental threshold, both in µm.
The threshold is the largest of 0.05 µm, twice the measured noise at H2
and the smaller of 0.5 µm and 20% of the original H2 displacement.
The largest residual divided by its threshold wins, provided the ratio
is at least one. This ranking adds no moves and never replaces a point.
A repeat measurement is needed to tell whether a different fit would help.

To measure the interpolation suggestion during calibration, enable
**Check each motor direction separately** and **Test H2 interpolation**
in the panel's new calibration dialog. Both default to off. The second
option appears only when the plugin advertises support for every
selected motor. The equivalent console command is
`PHASE_CORRECTION_CALIBRATE ROBUST=2 ROBUST_H2=1 ROBUST_H2_VERIFY=1`.
This experimental option uses only the accelerometer. It compares
the original table with a temporary copy missing the selected H2 point.
There are four pairs at the point and four at each neighbouring midpoint
(24 strokes per available direction, up to 48 with adaptive checks).
The panel shows the current stroke and the total for this direction.
The total doubles if an adaptive check starts a second round.
It shares the existing one-check budget and never displaces a flagged
check or endpoint. The result is under `h2_review.verification`.
`improved` means the paired vibration checks passed. `unconfirmed`
and `skipped` include a reason. This comparison never updates the
calibration, even when it passes. Regular flagged checks and the fresh
calibration can still update the profile as usual.

For example, with accepted H2 points at 80, 100 and 120 mm/s, testing
the 100 mm/s point compares the two tables at 90, 100 and 110 mm/s.
These are motor speeds. If the calibration rejected 100 mm/s, the
table may already interpolate across that gap. If it rejected 120 mm/s,
the right neighbour is missing. Neither case qualifies for this test.
Check both directions in the current report before interpreting an
`improved` result. A new calibration can give a different result at
the same speed. Do not copy the decision to another table or direction.

Allow up to **74 extra strokes per motor** or **122** with
`ROBUST_ADAPTIVE=1`. The endpoint option also works independently in
each direction. This mode rechecks flagged points. It does not insert
new intermediate speeds into the calibration plan.

#### Experimental directional H2 repair

This optional calibration mode moves the printer and can change the saved
correction. Back up the current profile, use an idle homed printer with
clear travel and supervise the measurement. Check that the installed
version supports this option. Older versions can ignore unknown parameters.

```text
PHASE_CORRECTION_CALIBRATE STEPPER=stepper_y MODEL=table ROBUST=2 ROBUST_H2=1 ROBUST_REPAIR=1
```

Use the name of an independent motor. The usual ROBUST prerequisites
apply. This mode replaces the regular rechecks with H2 trials only.
Leave ROBUST_END, ROBUST_ADAPTIVE and ROBUST_H2_VERIFY off. No microphone
is needed. Allow up to **102 extra strokes per direction, 204 per motor**
beyond the estimate. The stroke counter shows an upper bound. The check
can finish early.

1. In each direction consider the largest H2 deviation of at least
   12 mrad from polar interpolation between immediate accepted neighbors.
   Skip triples containing added gap points. The threshold is experimental.
   A large deviation can reflect real motor behavior.
2. Hold the other orders fixed. Measure paired zero and probe responses
   at three phases with three repeats each. Try 10, 15 and 20 mrad in
   order until the estimated correction passes signal and fit checks
   and changes by at most 2 mrad when any one repeat is omitted.
3. At the target compare the original table with safe, distinct alternatives
   from interpolation, a qualified 10 mrad measurement and the stable fit.
   Both new pairs must reduce H2 and total harmonic displacement by more
   than 10% while increasing broadband displacement by at most 5%.
   Rank by the worse total ratio, then the worse H2 ratio.
4. Test the winner on four fresh pairs per speed at the target, both
   adjacent midpoints and both unchanged endpoints. Require at least
   three successful pairs at the target. Reject a geometric mean increase
   above 10% in total or broadband displacement at any interior test speed.
   The endpoints are controls. The measured residual must also remain
   below the uncorrected H2 magnitude.

The report records trial sizes, screening ratios, verification pairs
and the decision for each direction under `robust.directions`. Each
verification triple is the candidate divided by the original for H2,
harmonic total and broadband displacement, in that order. A failed trial
keeps the original calibration point from this run. A cancellation or
failed calibration restores the previous profile. Verify any accepted
change with a separate run over the affected interval before printing.

#### Including H2

`PHASE_CORRECTION_CALIBRATE ROBUST=1 ROBUST_H2=1` requires H1 and H2
on every selected motor. Rank suspect H1 and H2 points together by
absolute complex deviation in mrad. Skip points with missing knots,
unplannable verification speeds or missing required bandwidth.
Remeasure **at most one point per motor**, even if both orders are
flagged. The other orders stay fixed.

For H1 checks in either ROBUST mode, H1 and any configured H2 must be
measurable at the target and both midpoints. The comparison uses the
same orders at all three speeds. For example, when H8 leaves the sensor
band, H1, H2 and H4 can still be scored together. Screening and paired
checks apply the full table. The report lists the measured orders in
`verified_orders` and any omitted orders in `excluded_orders`. A drop
in measured bandwidth that loses a required order during comparison
keeps the original point. A smaller in-band total cannot establish
improvement outside that band. Interior H2 checks still require all
configured orders.

H2 also qualifies for a probe when the neighbour gap exceeds 15% but
is at most 20% and the measured residual is at least 20% of the original
vibration. The usual deviation requirements still apply (over 20% of
the predicted amplitude and at least 1 mrad). This experimental trigger
only requests a measurement. It leaves CHECK and acceptance criteria
unchanged.

#### Experimental H2 endpoint

`PHASE_CORRECTION_CALIBRATE ROBUST=1 ROBUST_H2=1 ROBUST_END=1`
gives the first rejected point after the last accepted H2 point priority
over interior checks. The budget remains one recheck per motor. This is
a targeted experiment for early cutoffs due to inconsistent probes. It
does not extend the sensor band or copy values from an older profile.

Two consecutive accepted coefficients must agree within 35% of the
larger magnitude. The next measurement must have failed for inconsistent
probes, below the normal 0.5 µm retry threshold but at least 0.15 µm
and eight times the estimated noise. The measured gain times the last
accepted correction must predict at least 0.35 µm of response. This
estimate ranks candidates only. A later planned speed is required.

With `ROBUST=2 ROBUST_H2=1 ROBUST_END=1`, a direction without a flagged
interior point can use its spare check for a smaller predicted response.
The previous two coefficients must agree within **15%** of the larger
magnitude. Both the uncorrected H2 and predicted response must reach
0.15 µm and eight times the measured noise. The other requirements
still apply. This experimental reserve check can add motion within the
existing budget. It does not relax the fit or acceptance tests.
`ROBUST=1` keeps the 0.35 µm prediction threshold.

For an inconsistent first point after the last accepted H2, the panel
and `endpoint_reviews` list the direction, speed and screening reasons.
A prediction is shown when enough data is available. The list describes
eligibility for another measurement. See the separate decision for the
result of the measurement.

A fresh H2-only probe must pass the regular fit and residual checks.
Paired verification compares the original table with the rebuilt table
at the new point, halfway from the previous point, and halfway towards
the next speed or the end of the taper, whichever is closer. H1 and H2
must be measurable at all three speeds. The full correction is applied,
but only orders in the common sensor band enter the comparison. The
report records these orders in `robust.verified_orders`. The usual
paired criteria and optional adaptive follow-up apply.

The panel and `PHASE_CORRECTION_CHECK REPORT=calibration-YYYYMMDD-HHMMSS.json` show accepted
ranges and flag inconsistent probes above the last accepted speed. They
can also read older reports with measured rows. A range describes the
first and last accepted points and can contain gaps. The alert is a
reason to investigate, not proof that a correction should be added.

#### Adaptive follow-up

`PHASE_CORRECTION_CALIBRATE ROBUST=1 ROBUST_ADAPTIVE=1` works with or
without `ROBUST_H2=1`. The usual four-pair test runs first. If that
test passes, no further measurements are needed. For an inconclusive
result the plugin may collect four more randomized pairs at each of
the same three speeds, keeping the same candidate.

To continue, the estimated drop must exceed 10% and at least three
of four readings must be lower for the total at all three speeds and
for the selected order at the centre. The selected order must show
no estimated increase on either flank. Missing data or a disturbance
blocks the extension.

With eight pairs, each required comparison must have at least six
lower readings and a 95% paired log-ratio interval entirely below zero.
The mean drop must exceed both 10% of the baseline mean and twice the
estimated noise of the mean difference (root sum of squared noise
floors across both arms and orders, divided by eight). The flank
and residual checks still apply. The noise calculation assumes
independent errors. Intervals describe these measurements and do
not account for repeated testing.

The motor's `robust` report entry includes the selected harmonic,
speed, direction, trigger and decision when a point is selected.
For paired tests it records the number of pairs per speed and the
decision rule (`verify` or `paired_mean`). The per-speed `status`
always describes the ordinary VERIFY criterion. The extra fields
`lower_raw`, `delta_um` and `threshold_um` describe the mean-difference
test. An extended test preserves its first pass in `initial`. A
replacement preserves the original measurement and is probed again
on a later warm start. Run VERIFY over your normal speed range to
check the whole profile.

### Checking a calibration point

Check a saved calibration without moving, modifying the report or loading
a profile. The usual CHECK without REPORT still checks printer readiness.

```text
PHASE_CORRECTION_CHECK REPORT=calibration-YYYYMMDD-HHMMSS.json STEPPER=stepper_x
```

For a fresh, independent ALONG calibration (schema 2 or 3), CHECK lists
accepted points worth measuring again. It compares each order and direction
with its immediate planned neighbours using the same short phase arc as
the runtime. It skips missing, zero, duplicate and rejected neighbours.
A recheck means the neighbours agree within 15% of the larger magnitude
and the measured coefficient differs from their interpolation by more
than 20% and at least 1 mrad. These are exploratory thresholds. A real
resonance can also trigger a recheck. An unflagged point can still be wrong.

New reports include a per-motor `quality` list with the signal/noise ratio,
fit error divided by noise, residual fraction and, where available, signed
phase and amplitude differences from the neighbour estimate. Missing ratios
are null. These flags alone never alter the calibration.

The coverage summary separates **Good**, **Sensor limit**, **Review**
and **Recheck recommended**. A recommendation needs inconsistent probes
at the first speed after the last accepted knot, a signal at least eight
times the noise and at least 0.15 µm, and an estimated response of at
least 0.35 µm. The estimate uses the last accepted correction and the
measured gain at the failed speed. It measures the scale of the response
and cannot predict the actual reduction. Older reports without these
flags can be checked again with CHECK. In the panel they stay available
for manual review. These thresholds do not enable ROBUST or add moves.

The panel shows the local paired test for ROBUST, including the candidate
and the reason for keeping the original when available. Bars are relative
to the original table at each speed. Run VERIFY for an independent test.
If the link guard fails or raises the compression tolerance during the
measurement on this motor's link, ROBUST keeps the initial fit.

To compare one interior H1 point with interpolation, use its exact **motor
speed** and direction. Replace the example speeds with ones on your table.

```text
PHASE_CORRECTION_REFIT REPORT=calibration-YYYYMMDD-HHMMSS.json MODEL=table STEPPER=stepper_x H1_OMIT=52 H1_DIRECTION=negative OUT=omit52.json
```

This rebuilds the table from the report and drops only that knot. It requires
three consecutive accepted, nonzero H1 measurements with the requested
one in the middle, a fresh independent motor report with all configured
orders, default fade and a separate output file. Use it without blending
or extrapolation. For a fair test, first make sure the unmodified table
from the same calibration is active. VERIFY moves the printer. Home it,
clear the bed and supervise the test.

```text
PHASE_CORRECTION_VERIFY STEPPER=stepper_x ARMS=on,file:omit52.json SPEEDS=48,52,56 REPEATS=5
```

### Experimental H1 smoothing

Use 0.18.0-beta.6 or newer. Older versions can silently ignore
these parameters. Check that the REFIT output explicitly says
`H1 blend 25%` or `H1 blend 50%` before comparing files.

Use a fresh `AXES=along` calibration of one independent motor with all its
configured harmonics and a driver fingerprint. Start with the same report
and `MODEL=table` as the active profile. Replace the filename and adjust the
motor speeds for your printer. REFIT only writes files here. VERIFY moves
the printer, so home it, clear the bed and supervise it.

```text
PHASE_CORRECTION_REFIT REPORT=calibration-YYYYMMDD-HHMMSS.json MODEL=table STEPPER=stepper_x H1_BLEND=25 H1_DIRECTION=negative OUT=h125.json
PHASE_CORRECTION_REFIT REPORT=calibration-YYYYMMDD-HHMMSS.json MODEL=table STEPPER=stepper_x H1_BLEND=50 H1_DIRECTION=negative OUT=h150.json
PHASE_CORRECTION_VERIFY STEPPER=stepper_x ARMS=on,file:h125.json,file:h150.json SPEEDS=44,48,52,56,60 REPEATS=4
```

With `H1_BLEND=25` or `50`, REFIT moves each nonzero H1 coefficient
by that percentage toward the geometric median of the accepted complex
coefficients in the selected direction (`negative` or `positive`). It
requires at least three nonzero measured speeds and includes accepted
gap points. Zero anchors, other harmonics and the opposite direction
follow the ordinary table refit. The default is off.

Use a separate `OUT=` file, the default fade and no speed experiment.
Shared motors, WARM, MERGE, SPLIT, JOINT and kept results are excluded.
Check individual speeds as well as the average. Blending can mask a real
phase change. If only one point looks unusual, remeasure it and check
the speeds on either side before changing the whole direction. The [offline H1 diagnostic](../tools/phase_bench/README.md#check-an-isolated-h1-phase-turn)
can suggest one speed to recheck per motor and direction. It makes no
changes to the printer.

### Experimental H1 fade

The default calibration, speed limits and runtime fade stay unchanged.
Use this experiment to compare a shorter table against the full measurement.
A full calibration across the intended speed range is still preferred.

In **Calibration → Correction by speed**, select a motor and a harmonic.
The dots are accepted measurements. The solid curves show the report's
table before speed gain. Phase is unwrapped in degrees. For eligible table
reports, choose a last training speed under **Preview from** to overlay
the standard and experimental H1 fades. The full table remains visible
so you can compare the prediction to higher measured speeds. The preview
does not send commands. **Export PNG** saves both plots locally.

Check that STATUS reports 0.18.0-beta.4 or newer before running these
commands. Older releases can silently ignore the new parameters.
The example assumes a single-motor-per-belt CoreXY printer with
a full profile loaded from the same report. Replace the report filename,
choose unused output names and use speeds appropriate for the printer.
The first two commands only write files. VERIFY moves the printer, so
home it, clear the bed and supervise it. **Keep the Switchwire test
speeds from [the CoreXZ guide](../SWITCHWIRE.md)** on a Switchwire.

```text
PHASE_CORRECTION_REFIT REPORT=calibration-YYYYMMDD-HHMMSS.json MODEL=table MAX_MOTOR_SPEED=150 OUT=base150.json
PHASE_CORRECTION_REFIT REPORT=calibration-YYYYMMDD-HHMMSS.json MODEL=table MAX_MOTOR_SPEED=150 EXTRAPOLATION=adaptive OUT=h1150.json
PHASE_CORRECTION_VERIFY ARMS=off,on,file:base150.json,file:h1150.json SPEEDS=150,180,200,220,240,260 REPEATS=3
```

* `MAX_MOTOR_SPEED` selects planned **motor** speeds up to that value.
  It never raises a motion limit. Both experiments exclude automatically
  inserted gap points. Without a cap, experimental REFIT uses the entire
  original plan. Use `STEPPER=` on all three commands to select one motor.
* Use a fresh `AXES=along` report with explicit single-motor membership,
  driver fingerprint and all configured harmonics. WARM, MERGE, SPLIT,
  JOINT, kept results, shared motor rows and custom fade settings are
  unsupported. Both experimental parameters require `MODEL=table OUT=`
  when a cap or any extension is requested. Ordinary REFIT is unchanged.
* For each direction independently, all three final planned H1 points
  must be accepted. For each of those three complex coefficients,
  `abs(c - c_last) / abs(c_last)` must be at most 0.35. A zero final
  value or a failed check leaves the standard fade in place. The threshold
  is experimental. A stable tail does not guarantee improvement.
* With a final point at 150 mm/s, the default fade runs from 157.5 to
  187.5 mm/s. Adaptive H1 holds the final coefficient to 187.5 mm/s and
  reaches zero at 247.5 mm/s. The factors are 1.25 and 1.65. The helper
  normally fades the entire motor together. To keep the other harmonics
  and directions on the standard envelope, an extended motor encodes
  each nonzero tail as 11 extra table points. Piecewise linear sampling
  approximates the smooth fade within 0.7% of the endpoint amplitude.
  REFIT refuses tables exceeding 32 points or the motion correction limits.
* Compare the two file arms above the cap at each speed, including
  broadband displacement. Check the full profile and the OFF reference
  too. Watch for increases in individual directions. Use the generated
  files only as VERIFY arms. They carry no calibration source for
  WARM or MERGE. VERIFY restores the original tables after the run.

#### Explicit motor speeds in beta.4

Use `EXTRAPOLATION=high_speed` with `H1_HOLD` and `H1_END`, or
`H2_HOLD` and `H2_END`, or both pairs. All four values are motor mm/s.
The [CoreXY trial guide](../HIGH-SPEED.md) covers the stability check,
speed conversion, optional recording and file comparison. This mode
requires a separate output profile. The panel previews the presets only.

#### H1 and H2 options in beta.3

The `EXTRAPOLATION` setting applies only to the REFIT command that creates
the file. The table shows the fade start and end as multiples of the
last planned motor speed used by the fit. Standard fade is 1.05–1.25
times the highest table speed. A table can also reach zero earlier.

| EXTRAPOLATION | H1 | H2 |
|---|---|---|
| `off` (default) | Standard | Standard |
| `adaptive` (beta.2) | 1.25–1.65 | Standard |
| `long` | 1.50–2.00 | Standard |
| `h2` | Standard | 1.12–1.45 |
| `adaptive_h2` | 1.25–1.65 | 1.12–1.45 |
| `long_h2` | 1.50–2.00 | 1.12–1.45 |

Each harmonic and direction qualifies independently. H2 uses the same
three-point rule as H1, with a tighter 25% scatter limit. An unstable
direction, failed point, missing table or zero endpoint prevents that
extension. H4 and H8 keep the standard envelope. The panel previews one
harmonic at a time. Choose **Long** on H1 and inspect H2 separately to
preview the two parts of `long_h2`. A table with too many points for the
additional knots cannot be exported.

Example comparison on an independent CoreXY motor pair with a known
full-range calibration. With the fit capped at 100 mm/s, H1 and H2
extensions overlap between 125 and 145 mm/s. Only use these trial speeds
where the printer supports them. Follow the [Switchwire guide](../SWITCHWIRE.md)
for CoreXZ and leave the machine limits unchanged.

```text
PHASE_CORRECTION_REFIT REPORT=calibration-YYYYMMDD-HHMMSS.json MODEL=table MAX_MOTOR_SPEED=100 EXTRAPOLATION=adaptive OUT=ref.json
PHASE_CORRECTION_REFIT REPORT=calibration-YYYYMMDD-HHMMSS.json MODEL=table MAX_MOTOR_SPEED=100 EXTRAPOLATION=long OUT=long.json
PHASE_CORRECTION_REFIT REPORT=calibration-YYYYMMDD-HHMMSS.json MODEL=table MAX_MOTOR_SPEED=100 EXTRAPOLATION=adaptive_h2 OUT=short-h2.json
PHASE_CORRECTION_REFIT REPORT=calibration-YYYYMMDD-HHMMSS.json MODEL=table MAX_MOTOR_SPEED=100 EXTRAPOLATION=long_h2 OUT=both.json
PHASE_CORRECTION_VERIFY ARMS=file:ref.json,file:long.json,file:short-h2.json,file:both.json SPEEDS=130,135,140 REPEATS=3
```

#### Retaining critical calibration speeds

New single-motor reports include `protected_speeds` in each eligible
stepper entry. **Correction by speed** lists these speeds for the motor.
Keep both sides of each change between an accepted and a rejected or
missing measurement, for every harmonic in both directions. Keep the
ends of the plan too. Dropping the last accepted speed can cause a
harmonic to fade to zero prematurely. The list is advisory. It never
changes CALIBRATE or increases the speed cap. The optional
[offline audit](../tools/phase_bench/README.md) restores missing boundaries
in a proposed subset. Retaining them alone cannot guarantee a good fit.

## When to recalibrate

* Different microsteps, run current (more than 2 %), chopper or CoolStep
  settings, interpolation or microstep table (`driver_MSLUT*`,
  `driver_START_SIN90`, ...). Auto-enable is then refused for that motor
  with a console message.
* Motor or driver replaced, or motor swapped to another axis. The
  fingerprint cannot see a different motor with the same settings.
* After belt, accelerometer-mount or larger temperature changes: run
  `PHASE_CORRECTION_VERIFY`; recalibrate if the result got worse.

## Tips

* Temperature: calibrate in the state you print in, warmed up and after a
  few minutes of moving. Measured so far:
  * black2 (Voron Trident, 0.13.1): calibrated cold (toolhead board 36 °C),
    then verified after 35 min with the bed at 110 °C and the motors warmed
    by a speed test (toolhead board 59-64 °C). The motors' own error grew
    (up to +55 % at one speed), but the cold profile still removed −85 % (X)
    / −91 % (Y), against −81 / −89 % cold. A hot recalibration (toolhead
    board 69 °C) gave the same −85 / −92 %.
  * A Trident with TMC2209
    ([#6](https://github.com/tetsu97/klipper-phase-correction/issues/6)):
    the first verification after 14 h switched off removed only −24 % on X
    (−62 % on Y). One verification later, with the same profile, it was back
    at −79 / −78 %, so the first minutes of a cold machine can differ.
  * A CoreXY with TMC2240 in a heated chamber (calibrated cold, verified
    cold / chamber 40 °C, motors 61 °C / chamber 65 °C, motors 87 °C):
    −93 / −93 / −89 % (X), −93 / −92 / −87 % (Y). The motor's error kept its
    phase and got smaller, about 4 % at 61 °C and 9 % at 87 °C (about
    −0.13 %/°C, close to the remanence coefficient of NdFeB magnets), so
    the cold correction overshot. `PHASE_CORRECTION_TRIM` measures that
    scale: on these three verifications it gives x0.98 / x0.96 / x0.92, and
    x0.92 brings the hot residual back to the cold one. Put
    `PHASE_CORRECTION_TRIM ALLOW_PRINT=1` in `PRINT_START` after the heat
    soak and homing, or set it from a temperature with `GAIN=`
    (1 − 0.0013 × (motor °C − calibration °C)).
  * If `PHASE_CORRECTION_VERIFY` gets clearly worse at printing
    temperature, try `PHASE_CORRECTION_TRIM` first, else recalibrate warm.
    `TRIM` keeps a gain only when the sum of the motor harmonics gets
    smaller and no measured speed gets clearly worse; when it refuses, the error changed in shape (e.g. a resonance moved), which
    only a recalibration fixes.
* Long commands sent through Moonraker's HTTP API (`curl`) or a reverse
  proxy may time out before the measurement ends, but the command keeps
  running. Check the console or the status before sending it again.
