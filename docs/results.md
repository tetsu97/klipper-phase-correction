# Results

Everything measured so far, with the details behind the summary in the
[README](../README.md#results). The numbers are accelerometer measurements
of idle moves, one [print comparison](#print-comparison-voron-24-350-8-dec-2026)
and one [sound measurement](#sound-voron-trident-11-dec-2026) so far.
More print tests are welcome ([tools](tools.md)).

## Print comparison, Voron 2.4 350, 8 Dec 2026

The first A/B print, by a tester: the same faceted part (a Stealthburner
mock-up) printed without (left) and with the correction (right). Voron 2.4
350 with Monolith 9 mm 2WD gantry, LDO 42STH48-2504AH (1.8°, 0.8 mm
electrical period), TMC2240 at 1.6 A with autotune, outer wall 50 mm/s at
3000 mm/s². Without the correction some facets show a fine diagonal
texture; with it they are plain.

![close-up of one facet, correction off (left) and on (right)](img/print-ab-closeup.jpg)

![the same facets without (left) and with (right) the correction](img/print-ab-facets.jpg)

![a second facet, without (left) and with (right) the correction](img/print-ab-facets-2.jpg)

Why only some facets: on a CoreXY each motor runs at v·|cos θ ± sin θ|
for a wall at angle θ to X, so at 50 mm/s a motor runs anywhere from 0 to
71 mm/s depending on the facet. This printer's verification
([#24](https://github.com/tetsu97/klipper-phase-correction/issues/24),
the same machine) has its largest motor vibration at 24 and 36 mm/s
motor speed (X: 16.7 and 15.0 µm without the correction, 1.1 and 0.4 µm
with it), which a 50 mm/s wall reaches at about 15–25° from the X or Y
axis (or the same angle mirrored); facets at other angles run the motors
where they vibrate less. That link between facet angle and motor speed is
derived, not measured on the part.

## Community test reports

`PHASE_CORRECTION_VERIFY` reports posted in the issues, recomputed on
10 Dec 2026 (#1 and #54–#56 on 11 Dec) from the attached `verify-*.json` on one
basis, so that the rows can be compared:

* the plugin's headline formula (vibration at the motor harmonics averaged
  over log speed, per repeat, on vs off), but always over **20–280 mm/s**
  motor speed, whatever range the run measured. A report that stops
  earlier is marked with its range;
* **10–15 mm/s** separately, where it was measured (plugin 0.13.1 and
  newer verify below the calibration range);
* per printer the latest run made right after a calibration with all
  motors configured; earlier runs, cold starts and next-day repeats are in
  the notes;
* two values are motor A / motor B (`stepper_x` / `stepper_y`; on AWD the
  pair `stepper_x` + `stepper_x1` / `stepper_y` + `stepper_y1`);
* "panel report" rows are reports sent from the web panel whose sender
  asked for them to be public. They are **headline only**: the plugin's
  own figure over the range that run measured ("as reported"), not
  recomputed on the 20–280 mm/s basis and not part of the medians below.

Sorted by the motor vibration removed. The plugin versions differ, see the
column. New reports are added here; the README keeps a small selection.

| Printer | Drive | Driver | Plugin | Motor vibration removed, 20–280 mm/s | Before → after (µm) | 10–15 mm/s | All vibration ≥20 Hz | Report | Notes |
|---|---|---|---|---|---|---|---|---|---|
| Monolith Zero 120, CoreXY, Kalico | 2WD | TMC5160, 32 µsteps, interpolated | 0.13 beta | −94 % (as reported) | | | −48 % | [#12](https://github.com/tetsu97/klipper-phase-correction/issues/12) | not recomputed: the attached report is no longer available |
| Voron 2.4 350 Monolith 2WD, CoreXY, Klipper | 2WD | TMC2240, 32 µsteps, interpolated | 0.13.1 | −93 / −93 % (20–247; measured to 300) | 4.57 → 0.30 / 4.24 → 0.31 | | −48 / −42 % | [#24](https://github.com/tetsu97/klipper-phase-correction/issues/24) | first run (0.13.0-beta.7) −91 / −92 % |
| Voron Trident 300 Monolith AWD, CoreXY, Kalico | AWD | TMC5160 external, 32 µsteps, interpolated | 0.15.2 | −91 / −94 % | 4.02 → 0.37 / 4.43 → 0.27 | −38 / −15 % (1.2 → 0.7 / 1.0 → 0.8 µm, near the noise) | −56 / −61 % | [#1](https://github.com/tetsu97/klipper-phase-correction/issues/1) | after the two motors of each pair were synchronised mechanically (within 3 microsteps at 32 µsteps); before that (0.11.3, CoolStep on) −68 / −86 %, with an H1 resonance on X near 100 mm/s; before the pairs were calibrated as groups (0.11.0) −13 / −7 % |
| Voron 2.4 350, CoreXY, Kalico, 48 V | 2WD | TMC5160, 32 µsteps, interpolated | 0.13.0-beta.5 | −92 / −91 % | 3.58 → 0.29 / 3.43 → 0.30 | | −31 / −30 % | [#10](https://github.com/tetsu97/klipper-phase-correction/issues/10) | CoolStep on (`semin` 2) |
| Voron Trident 250, CoreXY, Kalico | 2WD | TMC2240, 32 µsteps, interpolated | 0.14.0 | −92 / −91 % | 2.67 → 0.23 / 2.89 → 0.27 | −80 / −83 % | −31 / −28 % | [#43](https://github.com/tetsu97/klipper-phase-correction/issues/43) | |
| Voron 2.4 300 LDO Rev D, CoreXY, Kalico, 48 V | 2WD | TMC5160, 32 µsteps, interpolated | 0.15.2 | −91 / −89 % | 2.13 → 0.19 / 1.28 → 0.14 | −84 / −88 % | −19 / −11 % | [#37](https://github.com/tetsu97/klipper-phase-correction/issues/37) | earlier run (0.13.1) −93 / −89 % |
| Voron Trident 350 Siboor 2WD, CoreXY, Klipper | 2WD | TMC2240, 32 µsteps, interpolated | 0.13.1 | −88 / −92 % | 2.45 → 0.28 / 3.10 → 0.25 | −65 / −63 % | −23 / −39 % | [#33](https://github.com/tetsu97/klipper-phase-correction/issues/33) | |
| Voron Trident 250, CoreXY, Kalico | 2WD | TMC2240, 32 µsteps | 0.15.2 | −90 / −89 % (as reported, 8–352) | | | | panel report | headline only, not recomputed |
| Micron 180, CoreXY, Kalico | 2WD | TMC2209, 32 µsteps | 0.15.2 | −90 / −89 % (as reported, 10–284) | | | | panel report | headline only, not recomputed |
| Sovol SV08 (CN3D gantry), CoreXY, Klipper | 2WD | TMC2209, 64 µsteps, not interpolated | 0.14.3 | −89 / −88 % | 1.65 → 0.18 / 1.55 → 0.18 | −90 / −92 % | −14 / −11 % | [#50](https://github.com/tetsu97/klipper-phase-correction/issues/50) | |
| Sovol SV06, Cartesian bed-slinger, Klipper | Cartesian | TMC2209, 64 µsteps, not interpolated | 0.15.2 | −93 / −82 % (X / Y, 21–193) | 6.43 → 0.42 / 1.42 → 0.26 | −83 / −89 % | −52 / −17 % | [#54](https://github.com/tetsu97/klipper-phase-correction/issues/54) | measured 10–193 mm/s; X measured on the toolhead, Y on the bed, with one accelerometer moved between two runs |
| Voron 2.4 350 Monolith AWD, CoreXY, Kalico, 24 V | AWD | TMC2209, 32 µsteps, interpolated | 0.14.3 | −89 / −87 % | 2.92 → 0.33 / 1.78 → 0.23 | −74 / −56 % | −39 / −23 % | [#48](https://github.com/tetsu97/klipper-phase-correction/issues/48) | the plugin's figure over 10–280 mm/s was −86 / −81 % |
| Voron 2.4 350, CoreXY, Klipper, 48 V | 2WD | TMC5160, 16 µsteps, interpolated | 0.13.0-beta.7 | −84 / −91 % | 1.73 → 0.27 / 3.52 → 0.32 | | −24 / −50 % | [#23](https://github.com/tetsu97/klipper-phase-correction/issues/23) | CoolStep on (`semin` 2); the run before it −86 / −92 % |
| Voron 2.4 300 Stealthchanger, CoreXY, Klipper | 2WD | TMC2209, 64 µsteps, interpolated | 0.14.0 | −88 / −86 % | 2.37 → 0.29 / 1.53 → 0.22 | −89 / −92 % | −18 / −11 % | [#49](https://github.com/tetsu97/klipper-phase-correction/issues/49) | |
| E3NG (CoreXY conversion), Klipper, 0.4 mm electrical period | 2WD | TMC2209, 32 µsteps, not interpolated | 0.14.0 | −88 / −84 % (22–140) | 1.24 → 0.14 / 0.63 → 0.10 | −77 / −78 % | −5 / −6 % | [#55](https://github.com/tetsu97/klipper-phase-correction/issues/55) | measured 5–140 mm/s |
| Voron 2.4 300, CoreXY, Klipper | 2WD | TMC2209, not interpolated | 0.13.0-beta.5 | −85 / −89 % (console output) | 2.00 → 0.30 / 1.73 → 0.20 | | −13 / −14 % | [#21](https://github.com/tetsu97/klipper-phase-correction/issues/21) | no JSON attached, the figures are the plugin's own over 20–280 mm/s; next day −85 / −87 % |
| Voron 0.2, CoreXY, Klipper | 2WD | TMC2209, 32 µsteps, not interpolated | 0.13.0-beta.5 | −81 / −91 % | 1.27 → 0.25 / 3.13 → 0.28 | | −14 / −44 % | [#15](https://github.com/tetsu97/klipper-phase-correction/issues/15) | next day with the same tables −66 / −87 % |
| Voron Trident 250, CoreXY, Kalico | 2WD | TMC5160, 32 µsteps, interpolated | 0.13.0-beta.8 | −81 / −91 % | 2.85 → 0.55 / 3.94 → 0.36 | | −31 / −35 % | [#8](https://github.com/tetsu97/klipper-phase-correction/issues/8) | the day-2 repeat with the day-1 tables; the day-1 report (−90 % as reported) is no longer available |
| Voron 0.2, CoreXY, Klipper | 2WD | TMC2209, 32 µsteps, not interpolated, 0.37 A | 0.13.1 | −85 / −86 % | 1.25 → 0.19 / 1.40 → 0.20 | −83 / −80 % | −11 / −15 % | [#36](https://github.com/tetsu97/klipper-phase-correction/issues/36) | |
| Voron 2.4 350, CoreXY, Kalico | 2WD | TMC5160, 32 µsteps, interpolated | 0.7 | −85 / −85 % (as reported) | | | −41 / −34 % | [results](#voron-24-350-community-test) | not recomputed: the report is not in the issues |
| Voron Trident 250, CoreXY, Klipper, 0.4 mm electrical period | 2WD | TMC2209, 32 µsteps, interpolated | 0.14.0 | −87 / −80 % (22–140) | 1.31 → 0.17 / 1.29 → 0.26 | −88 / −87 % | −37 / −27 % | [#44](https://github.com/tetsu97/klipper-phase-correction/issues/44) | measured 5–140 mm/s |
| VZBot 330 AWD, CoreXY, Kalico, 48 V | AWD | TMC5160, 16 µsteps, interpolated | 0.15.2 | −82 / −85 % | 2.66 → 0.47 / 1.94 → 0.29 | −52 / −63 % | −45 / −37 % | [#40](https://github.com/tetsu97/klipper-phase-correction/issues/40) | the plugin's figure over 10–280 mm/s was −79 / −82 %; weakest 193 mm/s (−41 / −52 %); previous run (0.14.0) −80 / −81 % (10–280: −76 / −78 %); run before it, with `stepper_x1` / `stepper_y1` missing from `steppers:` (the pairs half corrected): −38 / −57 %; first run without interpolation −34 / −41 % (10–280 mm/s, as reported) |
| Voron Trident 250, CoreXY, Klipper | 2WD | TMC2209, 64 µsteps, interpolated | 0.13.0-beta.7 | −82 / −84 % | 2.43 → 0.45 / 2.00 → 0.32 | | −31 / −24 % | [#6](https://github.com/tetsu97/klipper-phase-correction/issues/6) | first calibration, on a cold machine: +11 / −77 %; cold start after 14 h: −26 / −58 %; five other warm runs −74 … −84 % |
| Voron Trident 350, CoreXY, Kalico | 2WD | TMC2209, 32 µsteps | 0.16.0-beta.1 | −83 / −83 % (as reported, 10–280) | | | | panel report | headline only, not recomputed |
| Voron Trident LDO AWD, CoreXY, Kalico | AWD | TMC5160, 32 µsteps, interpolated | 0.14.3 | −84 / −80 % | 3.81 → 0.63 / 2.76 → 0.54 | −33 / −25 % (10.1 → 6.2 / 9.1 → 7.0 µm) | −32 / −22 % | [#52](https://github.com/tetsu97/klipper-phase-correction/issues/52) | the two motors of a pair have opposite `dir_pin` sense; the plugin's figure over 10–280 mm/s was −71 / −66 % |
| Voron 2.4 350, CoreXY, Klipper | 2WD | TMC2209, 16 µsteps, interpolated | 0.13.0-beta.6 | −85 / −77 % | 1.49 → 0.23 / 0.89 → 0.21 | | −24 / −11 % | [#22](https://github.com/tetsu97/klipper-phase-correction/issues/22) | |
| Voron 2.4 350, CoreXY, Klipper | 2WD | TMC5160, 128 µsteps | 0.15.2 | −71 / −83 % (as reported, 10–280) | | | | panel report | headline only, not recomputed |
| Voron 2.4 350 LDO Rev D StealthChanger, CoreXY, Klipper, 0.4 mm electrical period | 2WD | TMC5160, 32 µsteps, not interpolated | 0.13.0 | −70 / −83 % (22–140) | 1.04 → 0.31 / 0.44 → 0.07 | −74 / −66 % | −4 / +5 % | [#56](https://github.com/tetsu97/klipper-phase-correction/issues/56) | measured 5–140 mm/s; four days later with the same tables −59 / −80 % (0.48 / 0.08 µm left; 10–15 mm/s −79 / −51 %) and, 19 min after that on 0.15.2, −64 / −82 % (0.40 / 0.08 µm left; 10–15 mm/s −81 / −69 %) |
| Voron 2.4 350 AWD toolchanger, CoreXY, Klipper, 48 V | AWD | TMC5160, 32 µsteps, interpolated | 0.13.1 | −77 / −75 % | 2.69 → 0.62 / 2.46 → 0.62 | −2 / −39 % | −37 / −33 % | [#46](https://github.com/tetsu97/klipper-phase-correction/issues/46) | the plugin's figure over 10–279 mm/s was −68 / −73 % |
| HevORT 400 AWD, limited CoreXY, Kalico, 48 V, 0.9° motors | AWD | TMC5160, 32 µsteps, interpolated | 0.14.0 | −69 / −80 % (21–140) | 1.82 → 0.57 / 2.96 → 0.59 | −83 / −80 % | −20 / −35 % | [#39](https://github.com/tetsu97/klipper-phase-correction/issues/39) | measured 10–140 mm/s; on 0.15.2 (11 Dec, 31 speeds) −86 / −67 % over 10–140 mm/s as reported, no JSON attached, so not recomputed; cold start next day with a new calibration (0.14.3): −55 / −82 %, 10–15 mm/s −84 / −30 %; first run −55 / −81 % |
| Micron R1 180, CoreXY, Klipper | 2WD | TMC5160, 32 µsteps | 0.15.2 | −83 / −61 % (as reported, 8–224) | | | | panel report | headline only, not recomputed |
| Voron 2.4 350 LDO Rev D, CoreXY, Klipper, 0.4 mm electrical period | 2WD | TMC5160, 64 µsteps, not interpolated | 0.14.3 | −63 / −75 % (20–240) | 0.57 → 0.21 / 0.34 → 0.09 | −69 / −70 % | −3 / 0 % | [#47](https://github.com/tetsu97/klipper-phase-correction/issues/47) | measured 5–240 mm/s; very little motor vibration to begin with |
| RatRig V-Core 4 300, hybrid CoreXY (4 motors), Kalico | hybrid | TMC2240, 32 µsteps, interpolated | 0.14.3 | −76 / −61 % (X / Y moves, 21–193) | 10.30 → 2.51 / 8.66 → 3.40 | −61 / −62 % | −53 / −31 % | [#51](https://github.com/tetsu97/klipper-phase-correction/issues/51) | measured 10–193 mm/s |
| Voron Trident 300 Monolith AWD, CoreXY, Kalico | AWD | TMC5160, 128 µsteps | 0.15.2 | −78 / −58 % (as reported, 10–280) | | | | panel report | headline only, not recomputed; the run right after the calibration; the next morning −54 / −47 % |
| Sovol SV08, CoreXY, Kalico | 2WD | TMC2209, 64 µsteps, interpolated | 0.11.2 | −57 / −71 % | 0.89 → 0.38 / 1.16 → 0.33 | | −5 / −11 % | [#5](https://github.com/tetsu97/klipper-phase-correction/issues/5) | |
| Voron 2.4 300, CoreXY, Klipper | 2WD | TMC2209, 16 µsteps, interpolated | 0.14.0 | −72 / −53 % | 1.34 → 0.37 / 1.21 → 0.58 | −62 / −62 % | −6 / −1 % | [#41](https://github.com/tetsu97/klipper-phase-correction/issues/41) | |
| Voron 2.4 300 LDO, CoreXY, Klipper | 2WD | TMC2209, 64 µsteps | 0.14.4 | −71 / −54 % (as reported, 5–139) | | | | panel report | headline only, not recomputed; two days earlier −72 / −55 % |
| Voron 2.4 350, CoreXY, Kalico | 2WD | TMC2209, 32 µsteps, interpolated | 0.11.2 | −60 / −57 % | 1.43 → 0.57 / 1.53 → 0.66 | | −7 / −10 % | [#2](https://github.com/tetsu97/klipper-phase-correction/issues/2) | CoolStep on (`semin` 2) |
| RatRig V-Core 4.0 IDEX, hybrid CoreXY (RatOS), Klipper | hybrid IDEX | TMC2209, 16 µsteps | 0.15.2 | −39 / −53 / −42 % (`stepper_x` / `dual_carriage` / `stepper_y`; as reported, 10–193 and 10–134) | | | | panel report | headline only, not recomputed; verified after a joint calibration (`JOINT=1`), which on an IDEX is a test mode |

"Motor vibration" is the vibration at the motor's own frequencies, the
part the plugin targets; "all vibration" also contains the frame's
resonances and everything else the accelerometer sees (same speed range).
"Before → after" is the motor vibration without and with the correction,
averaged over the same range. "Drive": 2WD = one motor per belt (two
motors listed and nothing in the report says otherwise), AWD = two motors
per belt, calibrated and verified as a pair, Cartesian = one motor per
axis (on a bed-slinger the Y motor moves the bed and is measured there).
"next day": a repeat verification with the same tables a day later.

### 2WD against AWD

Medians over the printers recomputed from a JSON report (the mean of a
printer's two motors counts once):

| | printers | motor vibration removed, 20–280 mm/s | left (µm) | before (µm) | 20–70 mm/s | 10–15 mm/s |
|---|---|---|---|---|---|---|
| 2WD | 20 | −86 % (middle half −89 … −80, all −93 … −59) | 0.26 | 1.7 | −86 % | −81 % (11 printers, −91 … −62) |
| AWD | 6 | −83 % (middle half −87 … −78, all −92 … −74) | 0.48 | 2.5 | −86 % | −43 % (6 printers, −82 … −20) |
| hybrid CoreXY | 1 | −68 % | 3.0 | 9.5 | −72 % | −62 % |
| Cartesian bed-slinger | 1 | −88 % | 0.34 | 3.9 | −88 % | −86 % |

* Over 20–280 mm/s the AWD printers are 3 percentage points behind. That
  is less than the spread among the 2WD printers (10 points for the middle
  half, 35 points in all), every AWD printer lies inside the 2WD range,
  and with six AWD printers the difference is not statistically reliable
  (permutation test on the medians: p ≈ 0.4). So far the data does not
  show that AWD by itself does worse.
* The earlier, larger gap came mostly from the speed range: the newer AWD
  reports were quoted over 10–280 mm/s, most older 2WD reports over
  20–280 mm/s.
* At 20–70 mm/s, where the motor vibration is largest, the two classes
  are level. The AWD printers lose at the higher speeds (#46, #40)
  and, more clearly, at 10–15 mm/s: −43 % against −81 %, but from six
  and eleven printers and with a wide spread (#39 reaches −83 / −80 %, #46
  −2 / −39 %; #1 has only about 1 µm there without the correction, close
  to what the accelerometer resolves).
* The AWD printers start with more motor vibration and keep about twice
  as much in µm (0.48 against 0.26 µm).
* The classes differ in more than the drive: five of the six AWD printers run
  TMC5160 (three at 48 V), #39 was measured only to 140 mm/s. There is one hybrid printer and
  one Cartesian bed-slinger (#54), and the only public IDEX report is a
  headline after a joint calibration, so nothing can be said about those
  classes yet.

## Voron Trident, 4 Dec 2026

Voron Trident (CoreXY, TMC5160 at 64 microsteps with interpolation,
ADXL345), plugin v0.8.0, right after a calibration
(`verify-20261204-102439`): randomised ON/OFF pairs, 3 repeats, 20–280 mm/s
motor speed, both directions.

| | motor vibration removed | per speed (weakest) | all vibration ≥20 Hz |
|---|---|---|---|
| motor A (`stepper_x`) | **−84 %** (95 % CI −88 … −80) | −63 … −95 % (30 mm/s) | −42 % |
| motor B (`stepper_y`) | **−91 %** (95 % CI −91 … −90) | −70 … −96 % (100 mm/s) | −52 % |

![verification report](img/verify-example.png)

### How to read it

* **Motor vibration removed** compares the vibration at the motor
  harmonics averaged over the whole speed range, with and without the
  correction: the shaded area between the off and on curves (speed on a
  log axis). It is not the best speed; the per-speed column shows the
  weakest one.
* **All vibration** is the same for everything the accelerometer sees from
  20 Hz up, frame resonances included.
* The full report format is described in
  [calibration and verification](calibration.md#phase_correction_verify).

### Per speed

* The biggest gains are at 20–70 mm/s (outer walls): motor A at 40 mm/s
  drops from 9.6 to 1.0 µm, motor B at 20 mm/s from 11.5 to 1.0 µm.
* The weakest points are motor A at 30 mm/s (2.8 → 1.3 µm, −63 %) and
  motor B at 100 mm/s (2.8 → 0.9 µm, −70 %).
* **Below 20 mm/s** (first layers, small perimeters) the default
  calibration does not measure; the correction is extrapolated and fades
  out towards 2 mm/s. In five low-speed runs (5–16 mm/s) motor B still
  improved by 35–47 %, motor A did not change (−6 to +12 %). The driver's
  microstep table (`PHASE_CORRECTION_CALIBRATE_LUT`) helps both motors at
  low speed.

## Sound, Voron Trident, 11 Dec 2026

The same Trident, plugin v0.16.0, recorded with [`audio_ab.py`](tools.md), a
Sonarworks XREF20 measurement microphone with its individual calibration
file and a Focusrite Scarlett Solo 4th Gen audio interface: 120 mm strokes of the toolhead at
3000 mm/s², 4 pairs with the correction off and on in random order per speed.
Change of the A-weighted level with the correction on, in dB, with the 95 %
interval:

| Toolhead speed (mm/s) | X moves | Y moves |
|---|---|---|
| 20 | −0.3 ± 0.3 | −0.2 ± 0.3 (not significant) |
| 40 | −2.0 ± 0.3 | −0.8 ± 0.4 |
| 64 | −5.4 ± 0.7 | −9.9 ± 0.1 |
| 100 | −6.5 ± 0.7 | −5.1 ± 0.5 |
| 150 | −3.0 ± 0.1 | −3.4 ± 0.1 |

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="img/sound-dark.png">
  <img src="img/sound-light.png" alt="loudness over the room noise per toolhead speed, correction off and on">
</picture>

How to read it:

* The levels are relative to the room noise, not absolute sound pressure:
  the microphone was not set up for that. The differences are what counts.
* A change of 10 dB is commonly heard as about half as loud.
* At 20 mm/s the printer is only about 2 dB above the room noise, so a
  change there can hardly show.
* What goes away is the low buzz. In a separate recording of Y moves at
  64 mm/s the sound below 1 kHz fell by 14 dB; above 1 kHz it stayed
  within 1 dB.
* Idle moves of one printer in one room, heaters off; no print.

## Voron 2.4 350, community test

A second printer, tested by a user: Voron 2.4 with a 350 mm bed (CoreXY,
TMC5160 at 32 microsteps with interpolation, spreadCycle, 1.59 A), Kalico
v2026.12.00, plugin v0.7, 3 Dec 2026, right after a calibration:
randomised ON/OFF pairs, 3 repeats, 20–280 mm/s motor speed, both
directions. The summary is recomputed from the report with the current
formula (the same as for the Trident above).

| | motor vibration removed | per speed (weakest … best) | all vibration ≥20 Hz |
|---|---|---|---|
| motor A (`stepper_x`) | **−85 %** (95 % CI −86 … −84) | −26 % (20 mm/s) … −97 % | −41 % |
| motor B (`stepper_y`) | **−85 %** (95 % CI −86 … −84) | −5 % (20 mm/s) … −97 % | −34 % |

* From 40 mm/s up both motors improve by 84–97 % (motor B at 280 mm/s:
  −69 %, on a very small signal: 0.2 → 0.1 µm). The largest motor
  vibration on this printer is at 100 and 200 mm/s: motor A 4.6 → 0.4 µm
  and 8.7 → 0.5 µm, motor B 5.3 → 0.4 µm and 6.0 → 0.2 µm.
* At 20 mm/s the correction helped little (motor A 2.4 → 1.8 µm, motor B
  1.9 → 1.8 µm): the calibration reported a weak response of H1/H2 there,
  so the tables at the lowest speed are less certain.

## V400 (delta), 24 Dec 2026

The first delta: a V400 with a 300 mm round bed, 345 mm arms, LDO
42STH48-2504AC motors (1.8°, 0.81 mm electrical period), TMC5160 at 32
microsteps with interpolation, 1.8 A with autotune, and an ADXL345 on the
effector; Kalico v2026.12.00. Verified right after a calibration, CoolStep
off (`semin: 0`): ON/OFF pairs, 3 repeats, 15–280 mm/s motor speed with
`MAX_SPEED=400`, one tower at a time at the centre of the bed.

| | motor vibration removed | average | per speed (weakest … best) | all vibration ≥20 Hz |
|---|---|---|---|---|
| tower A (`stepper_a`) | **−85 %** | 2.08 → 0.32 µm | −43 % (280 mm/s) … −95 % | −35 % |
| tower B (`stepper_b`) | **−89 %** | 1.39 → 0.16 µm | −55 % (280 mm/s) … −94 % | −30 % |
| tower C (`stepper_c`) | **−83 %** | 1.04 → 0.18 µm | −73 % (280 mm/s) … −94 % | −22 % |

Motor vibration per motor speed, without → with the correction, in µm:

| mm/s | tower A | tower B | tower C |
|---|---|---|---|
| 15 | 6.61 → 0.83 | 3.92 → 0.51 | 2.02 → 0.56 |
| 30 | 2.65 → 0.72 | 2.13 → 0.27 | 1.79 → 0.36 |
| 65 | 1.86 → 0.09 | 1.09 → 0.06 | 0.90 → 0.07 |
| 121 | 0.95 → 0.06 | 0.63 → 0.05 | 0.59 → 0.04 |
| 182 | 0.13 → 0.03 | 0.14 → 0.01 | 0.21 → 0.02 |
| 280 | 0.07 → 0.04 | 0.06 → 0.03 | 0.11 → 0.03 |

* At 15 and 30 mm/s the repeats scatter more (tower C at 15 mm/s: 95 % CI
  −92 … −10 %). H1 is close to the accelerometer's noise there, so the
  calibration left it uncorrected at the lowest speeds.
* At 280 mm/s there is little to remove, which is why the percentages there
  are small.
* An earlier calibration the same day, with CoolStep on (`semin` 2), gave
  −88 / −87 / −88 %: no clear difference.
* No print comparison yet.

## Repeatability

Voron Trident:

* On 3 Dec (v0.7.0), six verifications after six separate calibrations gave
  −83 to −88 % (A) and −87 to −90 % (B).
* The profile of that evening, verified again the next morning without a
  new calibration, gave −77 % (A) and −88 % (B).
* The 4 Dec profile verified 1.5 h later gave the same −84 / −91 % as right
  after calibrating; one more calibration (with CoolStep off) gave
  −80 / −90 %.

A few percentage points are calibration-to-calibration scatter. The motor
error drifts somewhat over longer times (not from CoolStep: it never
lowered the current), so recalibrate after changes to the motors, belts or
driver settings ([when to recalibrate](calibration.md#when-to-recalibrate)).

## Test coverage

* **Kalico:** tested on three real printers (the Voron Trident on
  v2026.11.00, the Voron 2.4 and the V400 delta on v2026.12.00, above) and
  offline.
* **Klipper:** tested on a printer (Phoenix MINI, hybrid CoreXY IDEX with
  AWD, Klipper v0.14.0-8: verification with 3 repeats, motor harmonics
  a0+a1 −89 %, b0+b1 −91 %, y0+y1 −86 %; the report is not in this
  repository) and offline in batch mode, nightly against `master`
  ([tests](../tests/README.md)).
* **Testers** report results from other printers and drivers (TMC2209,
  TMC2240, AWD Trident) in the
  [issues](https://github.com/tetsu97/klipper-phase-correction/issues).
* Other kinematics and accelerometers are expected to work but are
  untested; see [supported hardware](hardware.md).

The README figure is generated from the verification report with
`tools/readme_figures.py` ([tools](tools.md)).
