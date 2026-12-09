# How it works

## The motor error

A hybrid stepper with a microstepping driver should turn by exactly the
commanded electrical angle θ. In practice the rotor angle differs by a
periodic error e(θ):

* **detent torque** and magnetic non-linearity: mostly 4th-harmonic per
  full step, i.e. H4 of the electrical cycle;
* **current-waveform errors** from the driver's sine table, chopper and
  back-EMF: H1, H2, H4;
* **load angle**: the rotor lags with speed and load, so the error's phase
  and size change with speed.

On the belt this is a µm-level ripple. Its frequency is h·v/P, where P is
the electrical period: 4 full steps, 0.8 mm for a 1.8° motor with 40 mm
rotation distance. At 40 mm/s, H1 is 50 Hz. That is where many frames
resonate, so a small motor error is amplified into several µm of toolhead
vibration and visible bands on walls.

Units used throughout: H*h* has *h* cycles per electrical period (H4 = one
per full step). Corrections are electrical angle in radians:
1 rad = P/2π of belt = 127 µm at P = 0.8 mm, so 10 mrad = 0.57° = 1.3 µm.
Vibration values (µm) are the amplitude of the toolhead displacement along
the motor's direction of travel, measured at the accelerometer
(acceleration divided by (2πf)²); "RSS" sums harmonics or speeds as root
sum of squares.

## Prusa's phase stepping

Prusa's Buddy firmware (XL, CORE One) drives the TMC2130 coils directly
in XDIRECT mode. It adds a correction to the commanded angle:

    θ' = θ + Σ_h mag_h · sin(h·θ + pha_h)          (per direction)

The correction is calibrated with the accelerometer:

1. A speed sweep finds the speed where each harmonic is strongest.
2. A phase and magnitude search finds the values that minimise it.

Prusa calibrates harmonics 2 and 4, with one (mag, pha) pair per direction,
speed-independent.

## This plugin

Normal Klipper motion uses STEP/DIR: the driver generates the coil
waveform, and the host controls **STEP timing**. Shifting
the motor position by `shift/k` mm, where k = 2π/P, moves the electrical
angle by `shift` radians. So the same correction is applied as a position
shift:

    position(t) = kinematics(t) + gain(|v|) · Σ_h mag_h,dir(|v|) · sin(h·θ + pha_h,dir(|v|)) / k
    θ           = θ0 + s · k · (motor position − origin)

(s = ±1: the motor's direction sense, `dir_pin` inverted or not; the
magnitude uses |k|.)

Differences from Prusa:

* **No coil current control.** The driver still generates the currents
  from its own sine table (MSLUT); only the timing of the STEP pulses
  changes. The corrected angle is therefore quantized to microsteps
  (1.4° electrical at 64 µsteps; stored corrections are 0.1–2° on the test
  printer): the
  correction moves the moment each microstep is taken, and the motor's
  inductance and inertia smooth the result. The current amplitude cannot
  be shaped. Strictly speaking this is step-timing phase correction, not
  phase stepping.
* **Speed tables.** Driving through the driver's own current loop
  (STEP/DIR) has speed-dependent lag, so mag and pha are tables over speed,
  up to 32 points per direction and harmonic, linearly interpolated.
* **More harmonics.** The default is 1, 2, 4 (8 optional). H1 and H2
  dominate on the tested Trident, each where it crosses the ~50 Hz frame
  resonance (H1 at 40 mm/s, H2 at 20 mm/s). H8 measured 0-1 % of the
  vibration on both test printers and costs the most step commands: its
  0.1 mm period makes the step intervals vary every 16 microsteps, which
  the step compression cannot follow with long commands.
* **Influence-coefficient calibration** instead of a 1D search. Four runs
  per speed and direction identify every harmonic at once, with SNR
  gating; one to four more measure and refine the result. It is faster
  and self-checking.
* **Zero at low speed.** The correction fades in from 0.5 to 2.4 mm/s
  (0.625–3 Hz electrical at a 0.8 mm period; 2–10 mm/s before 0.13.1). At standstill the shift is exactly zero, so
  `SET_KINEMATIC_POSITION` and enable/disable never cause a position jump,
  and slow probing is unaffected. Homing and probing moves are muted at
  any speed (since 0.12.0): the wrapper stays attached with a shift of
  zero, so endstop and probe triggers are not moved.
  Direction tables are blended within ±2.4 mm/s.

### Compared with phase stepping

| | Phase stepping (Prusa, RRF `M970`) | This plugin |
|---|---|---|
| How | firmware sets the coil currents directly (TMC XDIRECT over SPI) | the driver keeps its own sine table (MSLUT); the plugin moves *when* each STEP pulse lands |
| What is corrected | electrical angle | electrical angle |
| Angle resolution | continuous | microsteps (1.4° electrical at 64 µsteps), smoothed by the motor's inductance and inertia |
| Current waveform | can be shaped | driver's table; a static H4 offset can be written into it (`CALIBRATE_LUT`) |
| Driver bus traffic | continuous SPI stream per motor | one MSCNT read per motor after homing and on enable |
| Host→MCU step data | unchanged | about 10× more for the corrected motors (finer step compression) |
| Drivers | TMC2130/2160/5160 with direct mode | TMC5160 tested, TMC2209 and TMC2240 tested by users; other Trinamic drivers with SPI/UART read access expected to work |
| Firmware | dedicated firmware | stock Kalico or Klipper |

The correction itself is the same idea: the commanded electrical angle gets
the inverse of the measured harmonic error. Direct mode does it more cleanly
and at a finer resolution; step timing does it without a firmware fork and
without a fast driver bus.

## Architecture: why no firmware fork is needed

Kalico and Klipper (v0.14+) generate steps in C. Each stepper's `syncemitter` holds a
`stepper_kinematics` object, whose `calc_position_cb` gives the motor
position at time t. The input shaper already works by wrapping that object.

The plugin:

1. **Compiles `phase_sk.c`** against the installed firmware headers. It
   provides a wrapper `stepper_kinematics` that calls the real one, input
   shaper included, and adds the shift.
2. **Installs the wrapper only in the C syncemitter.** Python, homing,
   `FORCE_MOVE` and the input shaper keep seeing the stock objects.
3. **Registers a `motion_queuing` flush callback.** It runs immediately
   before every step generation and does four things:
   * re-attaches the wrapper if anything replaced the stepper kinematics
     (input shaper changes, `FORCE_MOVE`);
   * mirrors the fields Python may have changed;
   * recomputes the angle origin from the current MCU position mapping,
     which homing and `SET_KINEMATIC_POSITION` change;
   * mutes the shift while a homing or probing move runs.
4. **Sets the step compression tolerance** of corrected steppers to 2 µs.
   It is restored to 25 µs when disabled.
5. **Takes the electrical angle** from the firmware's TMC phase tracking
   (`get_phase_offset`). That tracking resolves whole microsteps; the
   plugin adds one MSCNT read for the sub-microstep remainder.

When disabled, or with no calibration, the wrapper is detached and the step
output is bit-identical to stock. The offline tests compare MCU step streams
in batch mode (`tests/run_platform.sh`). One footnote for mainline
Klipper: switching the correction off or on flushes the step generation,
and Klipper's later step times can then differ from a run without that
flush by nanoseconds (a few extra step pairs at standstill, the same
travel); Kalico is not affected.

## Safety properties

* The shift is bounded: Σ mag ≤ 0.195 rad (Prusa's range; 25 µm of belt at
  a 0.8 mm period) and Σ h·mag ≤ 0.9 keeps the corrected angle monotonic.
  Calibrated profiles on the test printer use 5–9 µm.
* The profile fingerprint (driver type, microsteps, interpolation, current,
  chopper and CoolStep fields, microstep table, step distance, direction)
  blocks auto-enable for a motor after a driver setup change. It cannot
  detect a different motor with the same settings.
* An unknown angle reference, for example before the first motor enable,
  means no correction.
* The wrapper struct layout is checked when the wrapper attaches; a
  mismatch disables the correction. The helper is rebuilt when the
  firmware headers change.
* At standstill the shift is exactly zero; it fades in with the motor's
  electrical frequency (zero below 0.625 Hz, full from 3 Hz: with a 0.8 mm
  period zero below 0.5 mm/s motor speed, full from 2.4 mm/s). Homing and
  probing moves are never corrected (since 0.12.0), so endstop and probe
  triggers are not shifted.
* Switching the correction on or off, loading or clearing a profile and
  all measurements are refused while a print from the SD card is running
  or paused, unless the command says `ALLOW_PRINT=1` (ENABLE / DISABLE at
  a layer change, `PHASE_CORRECTION_TRIM` in `PRINT_START`). A print
  streamed by the host (OctoPrint) is not seen as printing until it is
  paused.
* If the saved calibration does not match, or the runtime check of the
  firmware's internal structures fails, the printer runs stock and says
  why. If the section cannot work at all (unsupported Klipper version, no
  Trinamic driver, C helper cannot be built), Klipper reports a
  configuration error at start until the section is fixed or removed.
