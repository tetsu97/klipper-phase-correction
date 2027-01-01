# Offline correction benchmark

Replay local calibration JSON files with the checkout's REFIT and polar
interpolation code. The scripts use Python 3.9+ and its standard library.
They do not send commands to a printer, install profiles or contact a service.

## Collect inputs

Run from the repository root. Store the inputs, results and baseline outside
the checkout. Only use reports you have permission to analyse. Keep the
numeric corpus private, too. It contains measurements and a short digest
per session. Printer names, paths, free text and driver identifiers are omitted.

```sh
tool=tools/phase_bench
lab="$HOME/pc-replay"
mkdir -p "$lab"
python3 "$tool/prepare.py" "$lab/corpus" --group 1 /path/to/first-issue/calibration-*.json
python3 "$tool/prepare.py" "$lab/corpus" --group 1001 /path/to/validation-issue/calibration-*.json
python3 "$tool/prepare.py" "$lab/corpus" --group 0 /path/to/lab-printer/calibration-*.json
```

- Reuse the same group number for every report from one issue. Use 1–1000
  for development (`public`) and numbers above 1000 for validation (`panel`).
  Group 0 (`machine`) represents repeated sessions from one lab printer.
  A group can contain several machines, or a machine may appear in several
  issues. Split by known printer where possible.
- Use fresh, single-member, along-axis reports with fingerprints. Warm,
  merged, split, kept and joint calibrations are excluded. The extractor
  drops inserted gap probes to prevent information from later speeds
  leaking into training. Membership in the report cannot prove mechanical
  independence.
- A digest catches exact duplicate reports. Check for re-exports with
  changed metadata before adding them to a different split.

## Run

For one split, run either test independently. For example, choose candidates
on development data before inspecting the other two sets.

```sh
python3 "$tool/bench.py" tails "$lab/corpus" "$lab/tails.json" --source public
python3 "$tool/bench.py" grids "$lab/corpus" "$lab/grids.json" --source public
```

With all three splits present, run the full suite. Record a baseline on a
known revision and keep that file when checking a later revision.

```sh
JOBS=8 bash "$tool/run.sh" "$lab/corpus" "$lab/first" "$lab/baseline.json" --record
JOBS=8 bash "$tool/run.sh" "$lab/corpus" "$lab/next" "$lab/baseline.json"
```

The baseline is created exclusively. A different corpus, missing case,
skipped fit, changed model list, invalid score or higher residual beyond
numerical tolerance fails the comparison. Review changes in the JSON before
accepting a new baseline. A repeat on the same revision checks reproducibility.
A changed revision needs its own review. For a synthetic smoke test, run
`python3 -m unittest discover -s tests -p test_phase_bench.py`.

## Interpret the results

- **Tails** builds tables using planned speeds up to each cap. At least
  three speeds are required. The actual endpoint can be below the cap.
  Only measured speeds strictly above the cap through 280 mm/s are scored.
  Standard and beta2 go through the actual REFIT implementation.
  The other choices are offline hypotheses. All use the three-point
  stability check. Long holds H1 to 1.5 times the endpoint and reaches
  zero at twice the endpoint. Adaptive uses scatter to vary both factors.
  Frequency caps the additional hold and reach in electrical Hz.
  Phase and amplitude limit a projected trend to 0.18 rad or 10%.
  Confidence reduces gain as scatter rises. H12 adds a shorter H2 fade
  with a 25% stability threshold. Each extended table has 11 extra knots.
- **Grids** keeps about 60, 70, 80 or 90 percent of the original speeds,
  rounding the count to the nearest integer. Plans need at least ten speeds.
  Fixed spaces indices evenly. Log bisects the widest logarithmic interval
  at the nearest available point. Adaptive starts with six speeds and
  prioritises high changes in measured complex coefficients. The full-plan
  comparison includes training points and favours the full fit. The
  separate `_alt` result hides each interior speed in turn from every
  variant, including the reference, before selecting points. Counts of
  speeds are a proxy for cost. Time, retries and skipped harmonics can vary.
- The response estimate is `abs(d + G*c)`, converted to displacement with
  the motor period and harmonic frequency. Only available rows with
  nonzero response enter scoring, including rejected corrections.
  The tails `_alt` result estimates response from the measured residual
  on accepted points. Divide the root sum of squares by the uncorrected
  equivalent for each motor. Average motors per session and sessions per
  issue, then report the median paired percentage reduction. Positive
  values mean a smaller residual. See `vs_beta2` for direct paired changes.
  The terminal shows the standard or full reference. Per-motor results
  and counts are in the output JSON.
- These proxies cannot estimate motion outside the measured data, Z errors,
  broadband vibration, filament behaviour or print quality. Use independent
  physical measurements before considering a runtime change.

## Beta.3 checks

Run `bench.py tails` with `--extended` to include `combined` (long H1 and
short H2) and `h2` (short H2 only). The original nine arms stay in the
default regression run, so a baseline recorded before beta.3 remains
comparable. Standard, beta2, long, h12 and the two new arms use the plugin
REFIT implementation. The other four options are offline hypotheses.

Audit a proposed subset of the speeds of an existing calibration on a host
with the checkout. Use the actual report filename and measured speeds.

```sh
python3 tools/phase_bench/protect.py calibration-YYYYMMDD-HHMMSS.json --speeds 10,20,40,80,100
```

The audit returns a separate list for each motor. It restores endpoints
and transitions between accepted and missing or rejected measurements
even when this exceeds the requested count. A single shared plan needs
to retain the requirements of every motor. The command only reads files.
Use complete independent reports without gap probes. This retrospective
audit sees the original measurements. It is separate from the blind grid
benchmark and cannot predict boundaries on a new printer.

## Experimental comparisons

Use the numeric corpus prepared above. These experiments run offline and do
not change calibration, accepted points, sensor bandwidth or step timing.
The optional raw analysis and the history benchmark also require NumPy.

```sh
python3 "$tool/motion_models.py" "$lab/corpus" > "$lab/models.csv"
python3 "$tool/motion_scores.py" "$lab/models.csv" > "$lab/scores.csv"
python3 "$tool/motion_grid.py" "$lab/corpus" > "$lab/grid.csv"
python3 "$tool/motion_noise.py" "$lab/raw" > "$lab/noise.csv"
OPENBLAS_NUM_THREADS=1 python3 "$tool/history_batch.py" /path/to/klipper
```

* Models hold out one accepted interior point per harmonic and direction.
  Polar interpolation follows the shortest arc. Other options are Cartesian
  linear, monotone cubic on each component, a geometric median, a capped
  inverse-error weighted median, and blends. Hybrid averages polar and median.
  Shrink uses 75% Cartesian and 25% median. Nested selection tests H1 models
  inside the training fold and needs a 10% margin. Other harmonics use polar
  for the nested column.
* Scores compare coefficient error in electrical mrad and predicted residual
  displacement in µm from the held-out linear fit. These estimates depend on
  the quality of that fit. Group medians use the percent change of RMS vs
  polar within each issue (each local session for group zero). Zero reference
  groups are omitted from ratios. `worse10` counts points above 110% of
  reference plus 0.01 µm. `recheck` flags a predicted improvement over the
  fitted correction above both twice the noise and 10% of the fitted residual.
  A flag is a reason for a repeat measurement.
* Grid replay withholds each interior speed including rejected points.
  Seven fixed seed speeds are supplemented using only previously selected
  endpoints. Compare the remaining uncorrected percentage against full
  (all other speeds) and fixed (same budget). Inspect worst motors and the
  number of excluded records as well as median savings. Fewer planned speeds
  need not save time if more measurements must be repeated.
* Noise compares a broad floor, a local Rayleigh-scaled median, a trimmed
  RMS and a blend. Targets are two nearby orders held out of the local
  estimator. A rotating harmonic can contaminate nearby orders. Use raw
  repeat measurements to evaluate uncertainty before changing any gates.
* History compiles a standalone harness with GCC against a trusted firmware
  checkout and uses CFFI. Each row gives tree, microsteps, direction, compressed records,
  query count, then median milliseconds for individual ctypes calls, NumPy
  the standalone C sweep and the plugin adapter (three runs each). All batch
  timings include extraction. The adapter uses an identity clock conversion.
  Checks exact agreement at sample clocks and around step edges with synthetic
  last-edge histories (48 MHz, 2 µs). Directions 0 and 1 run at 160 mm/s.
  Case 2 includes ramps, idle gaps and reversals.
  Neither real MCU traffic nor the full measurement loop is timed.

To check the noise proxy against actual repeatability, place the matching
`verify-*.json` next to each `raw-verify-*.npz` and run

```sh
python3 "$tool/motion_noise.py" "$lab/raw" --repeats > "$lab/scatter.csv"
```

The target is the sample standard deviation of the repeated **complex**
acceleration readings for each motor, arm, direction, speed and harmonic.
Signed dB columns compare RMS predicted floors to that scatter. Negative
values indicate underestimation. Incomplete groups, flagged strokes, alias
risks and zero levels are excluded. Check the sample counts and group by
harmonic. With few repeats, individual scatter estimates are highly variable.
Keep this output local as it includes motor and arm names.

### Host latency replay

On Linux, point the benchmark at a **copy** of a trusted firmware tree and
a local, complete RAW capture. Use the firmware Python environment plus
NumPy. No live printer, serial device or configuration is opened.

```sh
OPENBLAS_NUM_THREADS=1 python tools/phase_bench/host_profile.py /tmp/fw raw-verify-EXAMPLE.npz --raw
```

Compare separate fresh processes with and without `--raw`. All timing arrays
give median, p95, p99 and max in milliseconds. A 5 ms heartbeat shares
the firmware reactor with callbacks replaying recorded samples at 12 ms
intervals after each callback returns. GC runs under reactor control.
High-water RSS includes preloaded fixtures. The peak delta is more useful
than absolute RSS. This measures conversion, projection, cruise selection,
lock-in, optional retention and FFT. It excludes MCU history lookup, USB,
physical motion, compression and report generation. A late heartbeat in
this accelerated replay is not a measured printer shutdown.

Add `--worker` to test a separate process for the FFT and band calculation
only. Lock-in and optional RAW retention stay on the host. A private socket
carries one bounded, contiguous cruise at a time. The reactor checks the
reply before the next stroke, retrying after 1 ms if needed. Missing results,
a disconnected child or a two-second timeout fail the replay. In this mode
`fft_ms` measures submission, and `stroke_ms` measures the host callback
excluding reply polling. Wall time and the heartbeat include polling.
`cpu_s` is host CPU time. Add `child_cpu_s` for combined CPU time, excluding
startup. Child peak RSS can include shared pages. Check `totals`, `retries`
and `truncated` before comparing timings. No worker runs in the plugin.

### Check an isolated H1 phase turn

Run the diagnostic on a full calibration report. Run the separate synthetic
replay on the numeric corpus prepared above. Both commands are offline.

```sh
python3 "$tool/h1_recheck.py" /path/to/calibration-EXAMPLE.json
python3 "$tool/recheck_replay.py" "$lab/corpus" > "$lab/rechecks.csv"
```

The diagnostic returns at most one suggestion per motor and direction.
It uses only three consecutive planned, accepted H1 points with a nonzero
response and a positive noise estimate. The two neighbours must agree
within 10 degrees. The middle phase must reverse the local trend and deviate
by at least 10 degrees from the shortest arc interpolated at its speed.
The phase change, measured as a chord at the original magnitude, must
exceed three times the combined noise estimate. Each coefficient uses
`noise / abs(G)`, with the two neighbours weighted by interpolation
distance and the three contributions combined in quadrature. The largest
qualifying absolute phase departure wins. A null suggestion can also
indicate insufficient data. These thresholds are experimental.

A narrow physical resonance can produce the same pattern. Remeasure the
point, keep the original profile and independently verify both the point and
nearby speeds before drawing conclusions. A suggestion never edits a table,
starts motion or changes the extrapolation model.

The replay excludes group 0. For every H1 direction with at least three
accepted points, it first tests the unchanged series (`angle=0`). It then
rotates each interior accepted coefficient separately by ±15 and ±30 degrees.
Only a selection at the injected speed counts as a hit. Unaltered flags
measure the extra work a policy could request. They have no error labels.

* `before_sq` is the summed squared coefficient error in rad² relative to
  the stored series. `ideal_sq` restores the stored value at the selected
  speed. A wrong selection leaves the injected error in place.
* `repeat_sq` includes the average squared error of 32 simulated individual
  repeats at the selected speed. Each draw uses independent circular
  Gaussian noise with RMS `noise / abs(G)` around the stored value. A wrong
  selection can therefore add error even on an unchanged series.
* The stored value serves as synthetic ground truth. These trials measure
  localization and model sensitivity. They cannot establish actual
  vibration reduction or identify which original measurements were wrong.

## Local ROBUST decision replay

This optional benchmark needs NumPy and a POSIX host. Use clean VERIFY
reports with eight paired repeats at three selected motor speeds. Select
one motor per report and keep the same measured orders at all three speeds.
The first arm is the reference. Each additional arm is a separate comparison.
Use `aa` only for physically identical profiles and `ab` for different ones.
The tool cannot verify that label from file names.

```sh
tool=tools/phase_bench/robust_replay.py
python3 "$tool" cases.json --case aa 1 46,52,58 control.json --case ab 2 90,100,110 comparison.json
python3 "$tool" cases.json --output baseline.json
# After changing the implementation, reuse the exact same corpus and seed.
python3 "$tool" cases.json --output result.json --baseline baseline.json
```

All filenames above are local. Use new output paths for each run. The
benchmark checks all 70 choices of four initial blocks, then conditionally
uses all eight. It also permutes A/A blocks and swaps arms within whole
blocks with a fixed seed (`--trials 1000 --seed 16833`). These are dependent
resamples. A zero count of false accepts cannot establish a zero population
risk. The replay covers the paired decision rule only. Screening, the
residual veto, motor travel, disturbances and link checks require separate
tests. Stroke counts cover the simulated paired checks only.

Results include within-arm vibration amplitude and phase scatter, median
noise, paired stroke counts, CPU time, elapsed time and peak process RSS.
Phase is relative to the circular mean of the recorded target vibration.
Timings exclude imports and file I/O. They are descriptive and excluded
from the baseline comparison. A decision or measurement change exits 1.
An incompatible corpus, seed or trial count exits 2.

## Synthetic calibration experiments

Run from the checkout with NumPy installed. Use fresh output filenames.
The following commands reproduce the seed windows used in the experiments.
Use smaller counts for a smoke test. Increase `--jobs` on a dedicated host.

```sh
cd tools/phase_bench
python3 plant_replay.py base.csv --count 100000
python3 plant_replay.py low.csv --policies long,adaptive,predict,fade --start 61440 --count 8192
python3 plant_replay.py mid.csv --policies dense,risk,blend --start 61440 --count 8192
python3 plant_replay.py only.csv --policies risk_h2,first_h2,last_h2,both_h2 --start 61440 --count 8192
python3 plant_replay.py budget.csv --policies beta6,budget5,budget10,budget20 --start 57344 --count 16384
python3 plant_grid.py budget.csv budget-grid.csv --start 65536 --changed-only
python3 plant_grid.py only.csv only-grid.csv --start 65536
python3 plant_grid.py mid.csv mid-grid.csv --start 65536
python3 plant_grid.py low.csv low-grid.csv --start 65536
```

Pair policies against `base` by seed and check states before comparing
metrics. Seeds from 65536 onwards are the evaluation split. Stress classes
cycle every eight seeds. Capture loss checks the test fixture's state on
abort. The other classes model noise, gain, phase, drift, isolated outliers,
resonance and a quiet motor. The simulator uses one synthetic motor, two
directions, a fixed electrical period of 0.8 mm and approximate magnitudes
from one CoreXY. It exercises measurement and table reconstruction before
any experimental table edits. It skips firmware installation, persistence,
step timing, mechanics, USB and the print environment.

Low-speed variants double the measurement length, retry weak H1, predict
the first knot from nearby complex values or test a fade. H2 variants try
both extra speeds, choose one from endpoint information, or smooth noisy
knots. The extra-speed variants measure all visible orders at that speed.
Variants ending in `_h2` acquire extra speeds after the main grid and
restore all other orders from the original rows. They use the blind choice,
90, 110 or both points respectively. The beta6 comparison enables all ROBUST switches, including the end check.
Budget variants rank local candidates by estimated displacement, skip
accepted overlapping regions per direction and try at most four candidates.
They reserve synthetic cost before probing, use three centre pairs and
a single pair at each flank. This is weaker evidence than the full paired
check. Only the offline tables are edited. The changes column counts
accepted ROBUST edits, so use `--changed-only` only with ROBUST runs.

Cost is 1.1 plus normalized cruise length per stroke. It is a proxy for
time. Low and mid are mean single-order displacement errors in µm for
H1 at 10–20 and H2 at 80–120 mm/s. Total averages the root sum of squares
of visible orders across 23 speeds and both signs. The grid pass recomputes
this quantity at every integer speed from 10 through 150 mm/s. It counts
cells worse by both 10% and 0.01 µm as a diagnostic, with the largest signed
increase and its location. These thresholds have no validated print-quality
interpretation. Grid errors use the hidden synthetic optimum only after
decisions are final. A lower mean can hide local regressions.

### Local H2 checks

The following policies change only the validation of additional H2 knots
in the offline 20% budget experiment. Rechecks of existing knots keep the
original rule. The centre needs improvement in both target and combined
displacement. Flanks are single pairs, so a pass at a flank is a screening
result. It cannot establish a statistically significant improvement.

| Policy | Flank speeds for 80–90–100 | Acceptance at both flanks |
| --- | --- | --- |
| budget20 | 85, 95 | Combined displacement does not rise |
| guard_outer | 82, 98 | Same as budget20 |
| guard_third | 83, 97 | Same as budget20 |
| guard_joint | 82, 98 | Neither combined displacement nor H2 rises |
| guard_margin | 82, 98 | Combined does not rise and H2 drops by at least the paired noise floor |
| guard_double | 85, 95, 82, 98 | Same as guard_joint at four speeds |
| guard_five | 82, 98 | Same as guard_joint with five centre pairs instead of three |
| guard_bounded | 82, 98 | H2 drops and any combined rise stays within both 5% and the paired noise floor |
| guard_fixed5 | 82, 98 | Same as guard_bounded with five centre pairs |
| guard_adaptive | 82, 98 | Same as guard_bounded with three or five centre pairs |

The adaptive simulation stops at three pairs on success. If at least one
metric is inconclusive, both H2 and combined displacement must fall by
more than 10% geometrically, with at least two raw wins apiece and no
loss above the noise threshold. Only then can it spend two more pairs
within the budget, keeping both flank checks. It recomputes both tests
over all five pairs. The two looks affect false acceptance rates. Compare
against unchanged profiles too. These policies are offline experiments.

The outer check is one fifth of the distance from each endpoint to the
new knot. A larger reservation may leave too little budget for another
attempt. Compare changed counts and regressions among those changed, as
well as the average effect across all completed seeds.

```sh
python3 plant_replay.py development.csv --start 100000 --count 4096 --policies base,budget20,guard_outer,guard_third,guard_joint,guard_margin,guard_double
python3 plant_grid.py development.csv development-grid.csv --changed-only
for model in standard asymmetric
do
  python3 plant_replay.py "$model.csv" --plant "$model" --start 120000 --count 8192 --policies base,budget20,guard_joint,guard_five
  python3 plant_grid.py "$model.csv" "$model-grid.csv" --changed-only --subdivisions 4
  python3 plant_replay.py "next-$model.csv" --plant "$model" --start 140000 --count 8192 --policies base,budget20,guard_joint,guard_bounded
  python3 plant_grid.py "next-$model.csv" "next-$model-grid.csv" --changed-only --subdivisions 4
done
```

The asymmetric model draws a separate H2 resonance centre (68–128 mm/s),
width (2–14 mm/s), gain multiplier (0.5–1.6) and phase bending direction
for each motor direction. Other orders use the same generator. The two
models share seeds and are correlated. The grid reader takes the model
from the replay CSV and treats older files as standard. Four subdivisions
evaluate 1,122 direction and speed combinations including the integer grid.
The output also counts integer-only regressions and cells exceeding the
more sensitive 5% and 0.005 µm threshold.

### Offline order screening

Run `python3 tools/phase_bench/order_scan.py raw-*.npz > strokes.csv`
with NumPy. Use one copy of each session. The scanner uses the longest
continuous part of the trimmed cruise, the projection along motion and
the electrical angle saved in RAW. H columns are Hann-weighted peak
accelerations in mm/s² for orders with at least six cycles. The frequency
spectrum uses a uniform time grid and a Hann PSD up to 0.375 times the
measured sample rate, capped by the optional RAW sensor limit.
H6, H10 and H12 are passive measurements only. The peak and RMS band
covers 270–340 Hz.
`prom` is the nominal line power relative to the median local background
in dB, outside 2.5 native bins and within 0.12 electrical orders, only
when at least four bins fit on each side. Missing metrics are blank.
This is a screening statistic, not a significance test. Check for lines
moving with speed, compare matching motor, direction, session, speed and
repeat, and keep probes separate from verification. Do not equate
acceleration with sound pressure or use these values as calibration input.

### Cross-order stress test

Use `--plant coupled` with `plant_replay.py` and rescore its CSV using
`plant_grid.py --changed-only --subdivisions 4`. This model starts with
the asymmetric H2 resonance. It adds fixed complex fractions of applied
corrections to other measured orders in the same direction. Each coefficient
has a seeded random phase and magnitude 0.02 to 0.12. The receiving
order's gain scales the sum. Both simulated strokes and the independent
grid use the same mixing coefficients. H3, H5 and H6 are passive terms
in the independent total only. Their uncorrected amplitudes use 15% of
the H2 target and an order-dependent phase offset. Calibration still sees
only H1, H2, H4 and H8. Compare policies to base **within** a model since
the totals include different orders. These parameters are hypothetical.
No physical coupling coefficients were inferred from a single printer.

### Held-out knots and probe size

Use `knot_check.leave_one_out(rows, period_mm)` on a single motor's
unmerged calibration report. For each accepted triple, hide the middle
correction and compare a short polar arc, a Cartesian chord and a switch
to the chord above 60 degrees of phase separation. Each error is the
distance to the measured correction times its local response converted
to micrometres. This proxy includes measurement noise. Verify on hardware
before treating a smaller error as an improvement. The priority score
only uses the two visible endpoints.

In `plant_replay.py`, `predict_h2` uses that score to choose at most one
additional H2 midpoint in 64–120 mm/s and retains the original knots of
all other orders. Compare with `first_h2` (fixed 90), `risk_h2` (existing
relative score), and `guard_bounded` (different budget and validation).
The independent `probe_snr` experiment uses the preceding response in
each direction to request a 6–18 mrad probe targeting eight times the
estimated noise for H1 and H2. It leaves explicit retry sizes intact.
These are simulator options only. For unguarded policies score every
successful seed with `plant_grid.py` without `--changed-only`.

## Directional rechecks and early rejection

Run this NumPy experiment in its own process. It temporarily replaces
functions inside the synthetic calibration harness. It never writes a
printer profile. Each file must be new.

```sh
tool=tools/phase_bench/direction_bench.py
python3 "$tool" "$lab/directions.csv" --count 2048 --jobs 4
python3 "$tool" "$lab/holdout.csv" --holdout --count 2048 --jobs 4
python3 "$tool" "$lab/drift.csv" --drift --count 512 --jobs 4
python3 "$tool" "$lab/order.csv" --order --count 512 --jobs 4
```

Each seed is paired across policies for the asymmetric and coupled plants.
Default seed starts are 262144, 278528 and 294912 respectively. The drift
suite selects only the drift member of each block of eight. Simulated
capture losses exercise rollback. Exclude these rows from cost comparisons.

- `base`, `single`, `both`, `h2` and `adaptive` compare standard calibration,
  one H1 recheck per motor, one H1 recheck per direction, H1 or H2 per
  direction, and H1 or H2 with an optional second verification pass.
- `compact` keeps the same eligibility as `h2`. For H2 the original knot
  competes with a fresh fit, polar interpolation and a complex average of
  old and fresh fits weighted by the existing gain/noise precision rule.
  The original remains the paired control. Only the screen winner goes to
  the separate three-speed comparison.
- `four` adds a recheck at an otherwise diagnostic H2 point in a vacant
  direction. `repeat` restricts the H2 alternative to the fresh fit.
  This experimental selection happens only in the benchmark. The live
  interpolation diagnostic never adopts a point. `_adaptive` permits eight
  pairs per speed for promising results.
- `fast` shortens `h2`. The suffix `_fast` shortens the named policy.
  A candidate can only be rejected early, after a complete pair. Strict
  mode needs three clear wins out of four on each total and the centre
  harmonic. Adaptive mode needs at least three raw decreases in the
  first four and six in eight to pass the extended check. `saved` counts
  remaining possible savings on the recorded sequence. Compare actual
  `strokes` on matched runs to measure the shortened policy.
- Drift normally settles after 150 strokes. The stress suite extends
  that to 240. Skipping a pair changes when the next direction is measured.
  The `_last` variants shorten only the final direction of the single
  simulated motor. This is not equivalent to doing it after each motor
  in a multi-motor calibration.
- `--order` runs the same late drift model with fresh seeds starting at
  335872. For each of `h2`, `four_adaptive` and `repeat_adaptive`, compare
  the regular, `_fast`, `_last`, `_risk` and `_risk_fast` variants. The
  risk variants put the smallest relative correction change first in
  each block, using `abs(new - old) / (0.001 + abs(old))` in radians.
  The idea is to test the least promising speed early. The shuffle still
  consumes the same random draws. Compare `selections` as well as `total`
  and stroke count. The number of accepted changes alone can hide a
  switch between directions.

`total` uses the plant's fixed evaluation speeds after settling. For each
trial the benchmark also checks the affected interval at 0.5 mm/s spacing.
`spikes` counts accepted trials with any increase over both 10% and 0.01 µm.
`worse` uses those limits on the interval mean. `useful` counts accepted
trials with an interval mean drop above both limits and no spike. `missed`
counts screened winners satisfying that same condition but rejected.
Unscreened alternatives have no such label. A missed opportunity is
defined against this synthetic response only. The model cannot establish
a physical error rate or predict acoustic benefit.

## Adaptive H2 probe experiment

Run the offline comparison on two synthetic motors with direction-dependent
responses. It uses the same paired verification and rollback checks as the
directional benchmark. It never writes a printer profile.

```sh
tool=tools/phase_bench/probe_size.py
python3 "$tool" "$lab/probes.csv" --start 401408 --count 768 --jobs 4
python3 "$tool" "$lab/probes-holdout.csv" --start 442368 --count 768 --jobs 4
```

The `h2` strategy exercises flagged points. The `four_adaptive` strategy also
tries otherwise diagnostic H2 points and allows a second round of paired
verification. Only an isolated H2 recheck can change probe amplitude.
H1, the initial calibration, travel length and acceptance rules stay fixed.

* `current` keeps the production choice. The numeric policies force one
  amplitude in mrad, either 5, 10, 15 or 20.
* `adaptive` picks the smallest tested amplitude whose predicted response
  exceeds eight times the noise and reaches four times the original fit
  RMS error. Missing evidence, a weak retry or an unreachable target
  falls back to 10 mrad. `floor10` applies a minimum of 10 mrad.
* `probes` records the direction, motor speed and actual size of each H2
  recheck. An empty field means no H2 recheck took place. Pair runs by
  plant, seed and strategy, excluding rollback cases from score comparisons.
  Accepted changes can include H1. Check both the final score and local
  spikes, since a cleaner fit can still yield a worse correction.

The model assumes that a simultaneous fit predicts the response of an
isolated probe. Test this assumption on hardware before using the rule.
The benchmark does not change the options available in Klipper.

Preview a saved calibration without moving a printer or creating a profile.
Pass `--report` again to include another JSON file.

```sh
python3 tools/phase_bench/probe_size.py "$lab/preview.csv" --report calibration.json
```

Each row describes a hypothetical recheck of an accepted H2 point with
a recorded fit. It does not imply that ROBUST flagged the point. Sizes
are in mrad. The predicted SNR and relative error use the original fit
and the adaptive size. They are estimates, not measured improvements.

## Screen interior knots for a directional recheck

Run this offline on a saved, single-motor or standard XY table calibration.

```sh
python3 tools/phase_bench/repair.py calibration.json > screen.json
```

The `points` array ranks H1 and H2 separately identifiable by motor, direction,
order and motor speed. `deviation` is the magnitude in mrad of the complex
difference from the immediate neighbors' polar interpolation at that speed.
The interpolation accounts for unequal spacing and phase wrap. Missing,
rejected and inserted points break a triple. The screen skips mixed or
shared tables and marks older ungrouped multi-motor data as diagnostic only.

`remeasure` lists at most one H2 point per motor and direction. The 12 mrad
threshold is an experimental trigger from one machine. Real changes in
motor response can produce large deviations, and poor corrections can
have small deviations. The screen does not modify any profile.

The offline functions support a separate experiment with measured data.

1. Supply `probe_fit` with three balanced phases for each of three repeats
   at one motor, direction and speed. Keep other harmonics fixed. Use the
   plugin's `signal_analysis.fit_line`. The fitted correction is limited to
   36 mrad for this experiment. `adaptive` checks 10, 15 and 20 mrad in order
   and stops at the first qualifying size whose estimate changes by at most
   2 mrad when any one repeat is omitted.
2. Use `ratios` on complete pairs at a single point. Check the report for
   disturbances and matching tables before passing its rows. Compare
   interpolation, a qualified 10 mrad fit and the adaptive fit against the
   original table. `choose` requires two pairs with both H2 and combined
   displacement below 90% of the original and broadband displacement no
   higher than 105%. If nothing qualifies, retain the original table.
3. Validate the assembled trial table with fresh measurements at the
   target, both midpoints and both unchanged endpoints. `validate` requires
   three successes in four pairs at the target. It rejects a geometric
   mean increase above 10% in combined or broadband displacement anywhere
   sampled inside the interval. Report endpoint drift separately. Changing
   a neighbor can also change an interpolated value at an omitted speed.

These are research thresholds. The helper shares the decision rules
with [experimental H2 repair](../../docs/calibration.md#experimental-directional-h2-repair).
Running the offline tool never starts a calibration or changes a profile.

To check the screen against a separate, paired OFF/ON report, add
`--verify verify.json`. The output field `verification` includes the
geometric mean H2 amplitude ratio ON/OFF for complete pairs with matching
motor, table ID, direction and speed. Values above 1 indicate an increase.
Check absolute amplitudes and the noise floor before interpreting a ratio.
The command never infers a file arm's identity from the active table ID.

### Compare paired motor measurements

Run the following command on a saved, undisturbed VERIFY report. Replace
the two arm names with the exact values from its `arms` array. The first
arm is the reference.

```sh
python3 tools/phase_bench/paired_bench.py verify.json off on \
  --calibration calibration.json --profile > comparison.json
```

The comparison pairs by motor, direction, speed and repeat number.
It reports H1, H2, total harmonic and broadband displacement in µm.
A negative percentage means less displacement. A cell uses the geometric
mean of paired ratios. Summary and direction statistics give equal weight
to each usable cell, flag total increases above 10% and list the worst
cell. Check the absolute levels, measurement noise and band before
drawing conclusions. Missing, out-of-band and nonpositive values have no
ratio. `paired_log_sd` measures scatter of the natural log ratios within
a cell. It cannot establish repeatability across calibrations.

The optional calibration input reports recorded cruise count, wall time
between first and last logged cruises and ROBUST decisions separately.
Use the same plan and a standard run to estimate extra motion. The tool
does not infer which calibration produced a file arm. A rejected point
needs an independent test of the competing table before it can count as
a missed improvement. A separate OFF/ON report alone cannot show this.
`--profile` measures offline CPU time and peak traced Python allocation
including input parsing. It does not measure Klipper or MCU load.
