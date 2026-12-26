# Status reference

`printer.phase_correction` in Moonraker (also usable from macros as
`printer.phase_correction.<field>` and by other clients):

| field | meaning |
|---|---|
| `version` | plugin version (also written into every report as `meta.plugin`) |
| `enabled` | correction requested on (`ENABLE`, auto-enable or a calibration). Does not say that a motor is corrected; see `active`. |
| `active` | per motor: `true` when the correction is attached to that motor's step generator. A motor with a profile mismatch or an unknown angle reference stays `false` while `enabled` is `true`. |
| `steppers`, `harmonics` | configured motors and harmonics |
| `motor_harmonics` | per motor: the harmonics corrected on it (`harmonics`, or its group's `harmonics_<stepper>`). A motor whose own list leaves a table of the profile out has no `tables_id_profile`: the reports with that id measured it with that harmonic corrected |
| `groups` | motor groups of more than one motor (AWD, `groups:`): leader → list of its motors; empty without groups |
| `waiting_motion` | motors waiting for motion before the correction can attach. A parked motor can stay in this state throughout a print. |
| `trim` | `PHASE_CORRECTION_TRIM` gains in effect, motor → gain (only motors not at 1.0) |
| `group_notes` | notes about the groups found at startup (e.g. why a motor was not grouped) |
| `calibrating` | motor that `PHASE_CORRECTION_CALIBRATE` is measuring, or null. Verification and MSLUT calibration do not set it; use `progress`. |
| `profile` | path of the configured profile file |
| `profile_ok` | `true` when no loaded motor has a fingerprint mismatch. Also `true` without any profile or with an unreadable one: check `profile_error` and `saved` too. |
| `profile_problems` | per motor with a mismatch: the list of differences (e.g. `mres 2->3`). Every motor of its group is then uncorrected. |
| `profile_notes` | per motor: what is worth a look but keeps the correction on (a small change of the angle between the motors of a pair) |
| `profile_error` | why the profile file could not be loaded at startup, or null |
| `forced` | `true` after `ENABLE FORCE=1`, until `DISABLE`, `LOAD`, the next calibration or a restart |
| `models` | per motor: how the tables were built (`table`, `static`, or null) |
| `capabilities` | per motor: `shift_timing`, `phase_ref`, `lut_static`, `quadrature_trim`, `direct` as `true`/`false`. A snapshot taken when Klipper becomes ready; `PHASE_CORRECTION_STATUS` recomputes them and prints the reasons. `direct` (current streaming) is always `false` today; it is not related to `DIRECT_TEST`. |
| `stuck` | `{motor: why}` for motors whose driver's microstep counter does not move with the steps (no angle reference, CALIBRATE / VERIFY refuse); `why` names the likely cause from the driver's IOIN register |
| `reversed` | motors whose driver's microstep counter runs against the steps (the `[tmc]` section reads another driver, or the driver direction is inverted); they get no angle reference and stay uncorrected. Found by comparing two standstill reads (after homing), so empty until then. |
| `saved` | time the profile file was last written (calibration, `SAVE`, `SAVE ADOPT=1`), or null |
| `broken` | reason the plugin disabled itself at runtime (e.g. a struct layout mismatch), or null |
| `link` | the link guard, per link with corrected motors (a CAN bus by its interface name, else the MCU name); `{}` with `link_guard: False`: `kind` (`CAN`, `USB`, `USB-CAN bridge`, `UART`), `mcus`, `error_us` (step compression of its corrected motors now; for the next move when none is moving), `base_us` (`compression_error`; a motor group spread over several links uses the largest `error_us` of them), `peak_us` (highest since Klipper started), `rate_kbs` (data per second of print time, last check), `budget_kbs` (null = backlog only), `backlog` (bytes due but unsent on the host, last check), `changes`, `raised_pct` (share of the checks with the compression raised), `holding` (a measurement runs: held at `base_us`), `stats` (`false`: no serial statistics, the guard cannot watch the link; null before the first check), `failed` (the guard broke on this link and `compression_error` applies, or null) |
| `progress` | while a measurement runs: `mode` (`calibration`, `verification` (also both passes of `PHASE_CORRECTION_TRIM`), `lut`, `live`, `shaketune`, `wobblescope`; the last two add their own keys), `stepper`, `index`, `total`, `speed`, `dir`, `elapsed`, `eta`, plus `speeds` and, for verification, `arm`, `on`, `repeat`, `repeats`; null otherwise |
| `recent` | the last measurements of the current or last run (at most 96, newest last); `m` = `cal`, `ver`, `lut`, `live` or `joint` |
| `live` | result of `PHASE_CORRECTION_LIVE` (cleared when the next measurement starts), or null: `stepper`, `speed`, `stroke`, `strokes`, `state` (`off`/`on` of the last stroke), `running`, `harmonics` (the measurable ones), `off` / `on` (per harmonic: RMS displacement over the strokes of that state, µm), `n` (strokes per state), `total` (`off`, `on`: RSS over the harmonics; `change` = on/off − 1) and `last` (the last stroke per harmonic) |
| `last_report` | file name of the newest report written in this session |
| `inactive_reasons` | Reasons by inactive motor, including blockers in a motor group. Empty during measurements. Check `active` for actual attachment. |
| `last_run` | outcome of the last measurement (calibration, verification, trim, MSLUT, live, Shake&Tune or Wobblescope comparison, direct test) since Klipper started, or null: `mode` (`trim` for `PHASE_CORRECTION_TRIM`), `stepper` (null = all), `started`, `finished`, `ok`, `error` (the message when it failed), `stopped` (ended by a stop request), `report` (the report it wrote, or null) and `warnings` (axes check / CoolStep notes). `compare_previous` is true for a comparison with the previous profile. |
| `tables_id` | per motor: a short identity of the tables in use (the same tables give the same id after a save or a restart), null without tables. Reports from 0.11 on carry the same `tables_id` (calibration: the new tables, verification: the tables its `on` arm measured), so a panel can tell whether a report belongs to the tables in use. The id names the unscaled tables: a report made with a `PHASE_CORRECTION_TRIM` gain has it in `meta.steppers.<motor>.trim` |
| `tables_id_profile` | per motor (only where it differs): the `tables_id` of the loaded profile's tables over all the harmonics the profile was made with, when the config leaves some out (e.g. a profile with H8 under the 0.13 default `harmonics: 1, 2, 4`). Reports made before the change carry this id; the panel counts them as measuring the tables in use |
| `previous` | saved time of the previous profile (`profile.prev.json`, kept when a calibration or `SAVE` changes the tables; `PHASE_CORRECTION_RESTORE` swaps it in), or null |
| `compare_previous` | Host supports `VERIFY ARMS=off,on,previous`. The backup timestamp is in `previous`. |
| `checks` | `numpy` (measurements possible), `accelerometer` (one is configured), `auto_enable`, and `accel`: per motor (group leader) the accelerometer the measurements use: `chip`, `source` (how it was chosen), `found` |
| `plots` | PNG graphs (0.12.2): `matplotlib` (installed in Klipper's Python), `why` (if not: the reason and the `pip install` command), `drawing` (report names being drawn now), `error` (the last failed drawing, the last line of `report.log`, or null) |
| `sources` | per stepper the calibration session its tables come from (the `calibration-<session>.json` that `MERGE=1` merges into), or null |
| `calibrate` | per motor (group leader), for the panel's Calibrate dialog: `tables` (what it has now: `none`, `single` = one motor, `shared` = a group with one table, `split` = a table per motor, `joint`), `merge` (null, or why `CALIBRATE MERGE=1` would be refused: the driver setup changed, tables of a `SPLIT=1` or joint calibration, no report recorded or the report file is missing, group members from different calibrations) and, for a group, `split` (null, or why `SPLIT=1` would be refused: not two motors, unknown direction sense, a group that cannot turn on its own, microsteps too coarse). The same rules as the commands'; `merge` does not read the report, so what only the report shows (another harmonics list, a changed measuring setup, a full table) is still the command's to refuse. `split` is worked out once after connect |
| `speeds` | measuring speeds for the panels: `calibration` / `verify` (the configured motor speeds, null = default), `max_speed` (toolhead limit), `max_points` (31; 15 before the tables grew to 32 points), `merge` (true: `CALIBRATE MERGE=1` exists), `kinematics`, `sec_per_speed` (measured seconds per speed and motor: `calibration`, default `verify`; `split`: an estimate for a pair with `SPLIT=1`), and `defaults` per motor (`calibration`, `verify`, `period_mm`, `un` = toolhead mm/s per motor mm/s while that motor runs alone, null without numpy); null until the motors are connected |
| `settings` | measurement settings for the panel's Settings tab: `values` (effective), `sources` per setting (`panel`, `printer.cfg`, `default`), `config` (the `printer.cfg` value or default), `file` (`settings.json`), `problem` (why the file was partly ignored, or null) and `accel_chips` (accelerometers in the config). Changed with `PHASE_CORRECTION_SETTINGS` or `POST /printer/phase_correction/settings` `{"set": {"calibration_max_speed": 200}, "reset": ["keep_raw"]}` (`"reset": true` = all) |
| `results_root`, `results_path` | report location for Moonraker's file API (`config` and the directory below it); null when `results_dir` is outside the config directory |

Example macro condition:

```
{% if printer.phase_correction.active.stepper_x %} ... {% endif %}
```

## Quick check

Run `PHASE_CORRECTION_CHECK` to see the calibration prerequisites, the
phase reference and attachment of each motor, and whether the current
tables have a matching off/on measurement since Klipper started. A first
calibration can start without tables. The command leaves the printer,
profile and any pause unchanged. Driver and sensor checks at the start
of a measurement still apply.

The command uses the same checks as the calibration guide. It also shows
the current relative angle in motor groups, plus cached driver temperature
and fault flags when Klipper exposes them. These values are a snapshot.
Check the Klipper log for events that happened earlier.

A matching verification needs usable paired intervals at every measured
speed. The tables and TRIM gains of all motors in the group must match.
A MOVES report requires usable intervals for every move and matching
tables and gains for every participating motor. A matching measurement
can show increased vibration. CHECK remembers all matching combinations
since startup, including a profile brought back by RESTORE after another
profile was verified. The panel can also look up older
reports on disk, so its coverage can survive a restart.
