# Results

Everything measured so far, with the details behind the summary in the
[README](../README.md#results). The numbers are accelerometer measurements
of idle moves; one [print comparison](#print-comparison-voron-24-350-8-dec-2026)
so far. More print tests are welcome ([tools](tools.md)).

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

`PHASE_CORRECTION_VERIFY` reports posted in the issues, the motors as
reported, 20–280 mm/s, different plugin versions, sorted by the motor
vibration removed. New reports are added here; the README keeps a small
selection.

| Printer | Driver | Motor vibration removed | All vibration ≥20 Hz | Report |
|---|---|---|---|---|
| Monolith Zero 120, CoreXY, Kalico | TMC5160, 32 µsteps | −94 % | −48 % | [#12](https://github.com/tetsu97/klipper-phase-correction/issues/12) |
| Voron 2.4 350 Monolith 2WD, CoreXY, Klipper | TMC2240, 32 µsteps | −93 / −93 % (20–300 mm/s) | −45 / −39 % | [#24](https://github.com/tetsu97/klipper-phase-correction/issues/24) |
| Voron 2.4 350, CoreXY, Kalico, 48 V | TMC5160, 32 µsteps | −92 % | −31 % | [#10](https://github.com/tetsu97/klipper-phase-correction/issues/10) |
| Voron 2.4 300 LDO Rev D, CoreXY, Kalico, 48 V | TMC5160, 32 µsteps | −92 / −89 % | −33 / −28 % | [#37](https://github.com/tetsu97/klipper-phase-correction/issues/37) |
| Voron Trident 250, CoreXY, Kalico | TMC5160, 32 µsteps | −90 % | −35 % | [#8](https://github.com/tetsu97/klipper-phase-correction/issues/8) |
| Sovol SV08 (CN3D gantry), CoreXY, Klipper | TMC2209, 64 µsteps | −90 / −90 % | −24 / −23 % | [#50](https://github.com/tetsu97/klipper-phase-correction/issues/50) |
| Voron Trident 250, CoreXY, Kalico | TMC2240, 32 µsteps | −89 / −90 % | −39 / −38 % | [#43](https://github.com/tetsu97/klipper-phase-correction/issues/43) |
| Voron 2.4 300 Stealthchanger, CoreXY, Klipper | TMC2209, 64 µsteps | −89 / −90 % | −35 / −32 % | [#49](https://github.com/tetsu97/klipper-phase-correction/issues/49) |
| Voron Trident 350 Siboor 2WD, CoreXY, Klipper | TMC2240, 32 µsteps | −88 / −92 % | −24 / −39 % | [#33](https://github.com/tetsu97/klipper-phase-correction/issues/33) |
| Voron 2.4 350 Monolith AWD, CoreXY, Kalico, 24 V | TMC2209, 32 µsteps | −86 / −81 % | −43 / −23 % | [#48](https://github.com/tetsu97/klipper-phase-correction/issues/48) |
| Voron Trident 250, CoreXY, Klipper | TMC2209, 32 µsteps | −86 / −79 % (5–140 mm/s) | −54 / −35 % | [#44](https://github.com/tetsu97/klipper-phase-correction/issues/44) |
| Voron 2.4 300, CoreXY, Klipper | TMC2209 | −85 / −89 % | −13 / −14 % | [#21](https://github.com/tetsu97/klipper-phase-correction/issues/21) |
| Voron 2.4 350, CoreXY, Klipper | TMC2209, 16 µsteps | −85 / −77 % | −24 / −11 % | [#22](https://github.com/tetsu97/klipper-phase-correction/issues/22) |
| Voron 2.4 350, CoreXY, Kalico | TMC5160, 32 µsteps | −85 % | | [results](#voron-24-350-community-test) |
| Voron 0.2, CoreXY, Klipper | TMC2209, 32 µsteps, 0.37 A | −85 / −86 % | −11 / −15 % | [#36](https://github.com/tetsu97/klipper-phase-correction/issues/36) |
| Voron 2.4 350, CoreXY, Klipper, 48 V | TMC5160, 16 µsteps | −84 / −91 % | −24 / −50 % | [#23](https://github.com/tetsu97/klipper-phase-correction/issues/23) |
| Voron Trident 250, CoreXY, Klipper | TMC2209 | −84 / −83 % (cold start after 14 h: −24 / −62 %) | −34 / −20 % | [#6](https://github.com/tetsu97/klipper-phase-correction/issues/6) |
| Voron 0.2, CoreXY, Klipper | TMC2209, 32 µsteps | −81 / −91 % (next day −67 / −86 %) | −14 / −44 % | [#15](https://github.com/tetsu97/klipper-phase-correction/issues/15) |
| RatRig V-Core 4 300 AWD, hybrid CoreXY, Kalico | TMC2240, 32 µsteps | −74 / −61 % (X / Y moves, 10–193 mm/s) | −54 / −32 % | [#51](https://github.com/tetsu97/klipper-phase-correction/issues/51) |
| HevORT 400 AWD, limited CoreXY, Kalico, 48 V, 0.9° motors | TMC5160, 32 µsteps | −73 / −80 % (10–140 mm/s; cold start next day −66 / −70 %) | −31 / −44 % | [#39](https://github.com/tetsu97/klipper-phase-correction/issues/39) |
| Trident 300 AWD (4 motors), Kalico | TMC5160 external | −69 / −85 % (pairs) | | [#1](https://github.com/tetsu97/klipper-phase-correction/issues/1) |
| Sovol SV08, CoreXY, Kalico | TMC2209, 64 µsteps | −71 % | −11 % | [#5](https://github.com/tetsu97/klipper-phase-correction/issues/5) |
| Voron Trident LDO AWD, CoreXY, Kalico | TMC5160, 32 µsteps | −71 / −66 % | −32 / −21 % | [#52](https://github.com/tetsu97/klipper-phase-correction/issues/52) |
| Voron 2.4 350 AWD toolchanger, CoreXY, Klipper, 48 V | TMC5160, 32 µsteps | −68 / −73 % | −35 / −35 % | [#46](https://github.com/tetsu97/klipper-phase-correction/issues/46) |
| Voron 2.4 350 LDO Rev D, CoreXY, Klipper | TMC5160, 64 µsteps | −68 / −67 % (5–240 mm/s) | −10 / −5 % | [#47](https://github.com/tetsu97/klipper-phase-correction/issues/47) |
| Voron 2.4 300, CoreXY, Klipper | TMC2209, 16 µsteps | −68 / −59 % | −9 / −4 % | [#41](https://github.com/tetsu97/klipper-phase-correction/issues/41) |
| Voron 2.4 350, CoreXY, Kalico | TMC2209, 32 µsteps | −60 / −57 % | −7 / −10 % | [#2](https://github.com/tetsu97/klipper-phase-correction/issues/2) |
| VZBot 330 AWD, CoreXY, Kalico, 48 V | TMC5160, 16 µsteps | −41 / −53 % (stepper_x1 / stepper_y1 not in `steppers:`, the AWD pairs ran half corrected; first run −34 / −41 %) | −16 / −24 % | [#40](https://github.com/tetsu97/klipper-phase-correction/issues/40) |

"Motor vibration" is the vibration at the motor's own frequencies, the
part the plugin targets; "all vibration" also contains the frame's
resonances and everything else the accelerometer sees. "next day": a
repeat verification with the same tables a day later.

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

* **Kalico:** tested on two real printers (the Voron Trident on
  v2026.11.00 and the Voron 2.4 on v2026.12.00, above) and offline.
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
