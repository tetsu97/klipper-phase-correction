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
