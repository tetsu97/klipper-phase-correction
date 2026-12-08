<p align="center">
  <img src="docs/img/banner.webp" width="880" alt="klipper-phase-correction: step-timing phase correction for Klipper and Kalico">
</p>

<h3 align="center">Take the microstep buzz out of your X/Y motors.</h3>

<p align="center">
  Removes 57–94 % of the motor vibration that reaches the toolhead on the printers tested so far.<br>
  About 20 minutes from the Mainsail panel, then you measure the difference on your own printer.<br>
  No firmware flashing, no new hardware: Trinamic drivers and the accelerometer you use for input shaping.
</p>

<p align="center">
  <a href="https://github.com/tetsu97/klipper-phase-correction/releases"><img alt="release" src="https://img.shields.io/github/v/release/tetsu97/klipper-phase-correction"></a>
  <img alt="status: public test release" src="https://img.shields.io/badge/status-public%20test%20release-orange">
  <img alt="Kalico v2026.11+" src="https://img.shields.io/badge/Kalico-v2026.11%2B-blue">
  <img alt="Klipper v0.14+" src="https://img.shields.io/badge/Klipper-v0.14%2B-blue">
  <a href="LICENSE"><img alt="license GPLv3" src="https://img.shields.io/badge/license-GPLv3-green"></a>
</p>

<p align="center">
  <a href="#results">Results</a> •
  <a href="#how-it-works">How it works</a> •
  <a href="#will-it-work-on-my-printer">Compatibility</a> •
  <a href="#quick-start">Quick start</a> •
  <a href="#help-test-it">Help test it</a> •
  <a href="#documentation">Docs</a>
</p>

> [!NOTE]
> **Public test release.** Developed on a Voron Trident 300 (CoreXY, TMC5160, Kalico) and a
> Phoenix MINI (hybrid CoreXY IDEX with AWD, mainline Klipper); testers report results from
> Vorons with TMC2209 and TMC2240 ([issues](https://github.com/tetsu97/klipper-phase-correction/issues)).
> Results are accelerometer measurements, plus [one A/B print](docs/results.md#print-comparison-voron-24-350-8-dec-2026) so far. [Test reports](#help-test-it) are very welcome,
> including "it did not help".

Stepper motors do not follow the commanded microstep angle perfectly: the rotor runs a
little ahead or behind, periodically, with every electrical cycle. That ripple shakes the
toolhead and is one cause of fine vertical banding (VFA) on walls. Prusa cancels it with
phase stepping. This plugin applies the same kind of correction on Klipper printers with
Trinamic drivers and an accelerometer, through step timing instead of coil currents.

## Results

<p align="center">
  <img src="docs/img/print-ab-closeup.jpg" width="880"
       alt="The same facet of a test print without the correction (a diagonal woven texture) and with it (plain lines)">
  <br>
  <sub>The same facet of a test print: without the correction a diagonal, woven texture
  from the motors' ripple; with it only the layer lines. A tester's Voron 2.4 350
  (TMC2240, outer wall 50 mm/s). <a href="docs/results.md#print-comparison-voron-24-350-8-dec-2026">More photos and why only some facets show it</a>.</sub>
</p>

Measured with the accelerometer: Voron Trident, CoreXY, TMC5160 at 64 microsteps,
ADXL345. Correction ON vs OFF, 20–280 mm/s motor speed:

| | Motor A (`stepper_x`) | Motor B (`stepper_y`) |
|---|---|---|
| **Motor vibration removed** | **−84 %** (95 % CI −88 … −80) | **−91 %** (95 % CI −91 … −90) |
| Per speed, weakest … best | −63 % (30 mm/s) … −95 % | −70 % (100 mm/s) … −96 % |
| All vibration ≥20 Hz, frame resonances included | −42 % | −52 % |

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/img/results-dark.png">
    <img src="docs/img/results-light.png" width="880"
         alt="Motor vibration over motor speed with the correction off and on, for both motors">
  </picture>
</p>

* **Biggest gains at 20–70 mm/s** (outer walls): motor A at 40 mm/s drops from 9.6 to
  1.0 µm, motor B at 20 mm/s from 11.5 to 1.0 µm.
* **Below 20 mm/s** the default calibration does not measure; the correction is
  extrapolated and fades out towards standstill (zero below about 0.5 mm/s).
* **Mostly accelerometer measurements of idle moves.** One A/B print so far
  ([faceted part, diagonal texture gone](docs/results.md#print-comparison-voron-24-350-8-dec-2026)),
  no sound measurement yet (one tester: "you could really hear the difference").

**Community test reports**, a selection (`PHASE_CORRECTION_VERIFY`, the motors
as reported, 20–280 mm/s; different plugin versions):

| Printer | Driver | Motor vibration removed | All vibration ≥20 Hz | Report |
|---|---|---|---|---|
| Monolith Zero 120, CoreXY, Kalico | TMC5160, 32 µsteps | −94 % | −48 % | [#12](https://github.com/tetsu97/klipper-phase-correction/issues/12) |
| Voron 2.4 300, CoreXY, Klipper | TMC2209 | −85 / −89 % | −13 / −14 % | [#21](https://github.com/tetsu97/klipper-phase-correction/issues/21) |
| Trident 300 AWD (4 motors), Kalico | TMC5160 external | −69 / −85 % (pairs) | | [#1](https://github.com/tetsu97/klipper-phase-correction/issues/1) |
| Sovol SV08, CoreXY, Kalico | TMC2209, 64 µsteps | −71 % | −11 % | [#5](https://github.com/tetsu97/klipper-phase-correction/issues/5) |
| Voron 2.4 350, CoreXY, Kalico | TMC2209, 32 µsteps | −60 / −57 % | −7 / −10 % | [#2](https://github.com/tetsu97/klipper-phase-correction/issues/2) |

All 12 community reports so far (motor vibration −57 … −94 %) are in
[docs/results.md](docs/results.md#community-test-reports).

"Motor vibration" is the vibration at the motor's own frequencies, the part the plugin
targets; "all vibration" also contains the frame's resonances and everything else the
accelerometer sees.

<details>
<summary>How to read these numbers</summary>

"Motor vibration removed" compares the vibration averaged over the whole speed range,
with and without the correction: the shaded area between the two curves (speed on a log
axis). It is not the best speed; the second row shows the weakest one. Measured with
`PHASE_CORRECTION_VERIFY` (v0.8.0, 4 Dec 2026): randomised ON/OFF pairs, 3 repeats, both
directions. Six calibrations on 3 Dec gave −83 to −88 % (A) and −87 to −90 % (B); a few
percentage points are calibration-to-calibration scatter. Repeatability, low speeds and
test coverage: [results](docs/results.md).

</details>

## How it works

1. **The motor is not perfect.** The rotor runs a little ahead of or behind the commanded
   microstep, repeating every electrical cycle (4 full steps).
2. **It shakes the toolhead** at the motor's harmonics, f = h · speed / electrical period;
   near a frame resonance that is one cause of fine vertical banding (VFA).
3. **Measure it.** One motor at a time, at 20–280 mm/s, with the printer's own accelerometer.
4. **Cancel it with step timing.** The plugin shifts when each STEP pulse lands, by the
   inverse of the measured error. Nothing is flashed.

<p align="center">
  <a href="docs/img/how-it-works-light.png">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/img/how-it-works-dark.png">
    <img src="docs/img/how-it-works-light.png" width="880"
         alt="Four steps: the motor's periodic error, the vibration it causes, measuring it with the accelerometer, cancelling it with step timing">
  </picture>
  </a>
  <br><sub>Click the picture for full size.</sub>
</p>

`PHASE_CORRECTION_CALIBRATE` runs one motor at a time through the bed centre at
20–280 mm/s and measures the motor harmonics (H1, H2, H4 of the electrical cycle; H8 optional) with
the accelerometer. The result is a table per motor, direction, harmonic and speed. While
printing, a small C helper attached to Klipper's step generator shifts each STEP pulse by
the inverse of that error. With the correction disabled, the step output is bit-identical
to stock. [More: how it works](docs/how_it_works.md)

The web panel's *How it works* tab draws the same thing live from your own profile:

<p align="center">
  <img src="docs/img/panel-how.png" width="720" alt="Web panel How it works tab: estimated motor error against the commanded position and the correction the plugin applies over one electrical cycle">
</p>

## Will it work on my printer?

| | Needs | Status |
|---|---|---|
| Firmware | Kalico v2026.11+ or Klipper v0.14+ | Kalico and Klipper **tested** on printers |
| X/Y drivers | Trinamic with SPI or UART register access | TMC5160 **tested**; TMC2209 and TMC2240 tested by users; TMC2130/2160/5262/2208/2224/2225/2660 expected to work |
| Kinematics | cartesian, CoreXY, hybrid CoreXY | CoreXY and hybrid CoreXY IDEX (with AWD) **tested**; cartesian expected to work |
| Accelerometer | anything that works with `SHAPER_CALIBRATE` | ADXL345 **tested**; LIS2DW, MPU-xxxx, Beacon expected to work |
| Host | `gcc`, `numpy` in the klippy environment | |
| Not possible | standalone / STEP-DIR-only drivers (A4988, DRV8825, external drivers) | |

Full list and recommendations (spreadCycle, `[autotune_tmc]`, microsteps):
[supported hardware](docs/hardware.md).

## Quick start

```bash
cd ~ && git clone https://github.com/tetsu97/klipper-phase-correction.git && ./klipper-phase-correction/install.sh
```

The installer links the plugin into Klipper/Kalico and registers it with Moonraker's
update manager, and installs the web panel (`--no-panel` skips it). Then add to `printer.cfg`
and restart the **Klipper service** while nothing is printing (Mainsail: Power menu → Service
Control → Klipper → Restart, or `sudo systemctl restart klipper`; a plain `RESTART` /
"Save & Restart" may report `Section 'phase_correction' is not a valid config section`):

```ini
[phase_correction]
steppers: stepper_x, stepper_y
```

> [!TIP]
> **Finish the driver setup first, and turn CoolStep off on the corrected motors.**
> The calibration belongs to the current driver settings (run current, microsteps,
> chopper, CoolStep): if they change later, the correction switches off for that motor
> (and its whole group, e.g. an AWD pair) until the setting is back or you calibrate again.
> CoolStep lowers the coil current with the load, and the motor's error depends on the
> current. [klipper_tmc_autotune](https://github.com/andrewmcgr/klipper_tmc_autotune)
> turns it on for every motor, so with autotune add `semin: 0` to
> `[autotune_tmc stepper_x]` and `[autotune_tmc stepper_y]` (a `driver_SEMIN` line in
> the `[tmc...]` section is overwritten by autotune); without autotune remove
> `driver_SEMIN`. Restart, then calibrate. Details: [supported hardware](docs/hardware.md).

> [!WARNING]
> The calibration moves the toolhead across the bed at 20–280 mm/s motor speed.
> * Clear the **whole bed** first.
> * It cannot be paused; the web panel's *Stop after this point* (or an emergency stop) ends it, keeping the previous calibration.
> * At the end it overwrites `phase_correction/profile.json` (the old one is kept as `profile.prev.json`, `PHASE_CORRECTION_RESTORE` brings it back) and enables the correction (when no motor got usable new tables, the previous calibration and the on/off state stay).

Then open **Phase correction** in the Mainsail sidebar (installed by `install.sh`). Before
the first calibration the Overview offers a **five-step guide**: what the correction does,
what the calibration will do to your printer, a readiness check, and how to read the result.
It moves nothing. The Overview then says what to do next: home the printer, then
**Calibrate** (~12 min for two motors) with *Verify afterwards* ticked (~7 min, the ON/OFF
check with graphs). The reports open in the panel when they are done.

<p align="center">
  <img src="docs/img/panel-overview.png" width="720" alt="Web panel Overview with the next step, status and the Calibrate button">
</p>

<details>
<summary>The same from the console</summary>

```gcode
G28                             ; all axes
PHASE_CORRECTION_CALIBRATE      ; ~12 min for two motors
PHASE_CORRECTION_VERIFY         ; optional, ~7 min, ON/OFF check with graphs
```

</details>

```mermaid
flowchart LR
  A["install.sh<br/>+ 2 lines in printer.cfg"] --> B["G28"]
  B --> C["PHASE_CORRECTION_CALIBRATE<br/>~12 min"]
  C --> D["PHASE_CORRECTION_VERIFY<br/>optional, ~7 min"]
  D --> E["Correction loads<br/>at every start"]
  D -.-> F["Send a test report"]
```

After that nothing else is needed: the profile loads and the correction switches on at
every start. [Installation, updates, uninstall](docs/installation.md)

## Updating

The installer registered the plugin with Moonraker, so it updates like Klipper or
Mainsail:

1. Wait until the printer is **idle** (not printing, no measurement running).
2. Open the update list: **Mainsail** → *Machine* → *Update Manager*;
   **Fluidd** → *Settings* → *Software Updates*.
3. Press the **refresh** button (circular arrow). Moonraker looks for new versions by
   itself only every few weeks.
4. At **phase_correction** press **Update**. Moonraker downloads it and restarts Klipper
   by itself.
5. Reload the web panel page (Ctrl+F5 / Cmd+Shift+R). The panel's header shows the new
   version.
6. Read the release notes ([Releases](https://github.com/tetsu97/klipper-phase-correction/releases)):
   they say when a recalibration is needed. Usually it is not; your profile stays.

**phase_correction is not in the list?** Run the installer once more; it adds the entry.
Your profile, results and settings stay as they are (it may ask for `sudo` for the web
panel and whether to install matplotlib):

```bash
~/klipper-phase-correction/install.sh
```

**Without the update manager** (over SSH):

```bash
cd ~/klipper-phase-correction && git pull
sudo systemctl restart klipper
```

Restart the Klipper *service*; the `RESTART` command does not reload the plugin's code.
Moonraker offers tagged releases (`channel: stable`); installations of 0.12.2 and older
follow every commit (`dev`) until `~/klipper-phase-correction/install.sh --channel stable`.
Testers can choose `beta`: [releases and update channels](docs/releasing.md).
If you installed a specific release with `install.sh --version`, Moonraker stays on it;
`~/klipper-phase-correction/install.sh --version main` goes back to the newest. More in
[installation and updates](docs/installation.md#updates).

## Commands

| Command | What it does |
|---|---|
| `PHASE_CORRECTION_CALIBRATE` | Measure, save the profile, enable the correction |
| `PHASE_CORRECTION_VERIFY` | Randomised ON/OFF check with graphs |
| `PHASE_CORRECTION_SHAKETUNE` | OFF/ON comparison with [Shake&Tune](https://github.com/Frix-x/klippain-shaketune)'s vibrations profile on one scale ([docs](docs/shaketune.md)) |
| `PHASE_CORRECTION_VIBRATION_TEST` | Either of the two above, by the `vibration_test` setting (`auto`); the panel's *Vibration test* button |
| `PHASE_CORRECTION_WOBBLESCOPE` | **Experimental**: the same with Wobblescope's vibrations test, run in the background ([docs](docs/shaketune.md#wobblescope-sessions)) |
| `PHASE_CORRECTION_STATUS` | State, tables, speed range, driver capabilities |
| `PHASE_CORRECTION_PLOT [REPORT=]` | Draw a report's PNG graph now (needs matplotlib; the panel's *Draw PNG*) |
| `PHASE_CORRECTION_ENABLE` / `DISABLE` | Switch on / off until the next restart |
| `PHASE_CORRECTION_CALIBRATE_LUT` | Static H4 offset in the driver's microstep table (TMC5160/2160/5262/2130/2240) |

All commands and options: [calibration and verification](docs/calibration.md),
[configuration](docs/configuration.md).

## Web panel

<p align="center">
  <img src="docs/img/panel-verify.png" width="720" alt="Web panel: verification report with off/on curves, change per speed and spectra">
</p>

Live progress while calibrating, interactive reports and enable / verify / calibrate
buttons, as its own item in the Mainsail sidebar (or at `http://<printer>/server/phase-correction/`),
installed by `install.sh`. The *How it works* tab draws the picture above live from your
own profile: the correction per motor, speed and direction, the step timing, and the
measured off/on harmonics. A Mainsail build with a native
dashboard panel is available as an **experimental** extra. [Web panel](docs/web_panel.md)

On a touch screen: a [KlipperScreen menu](docs/klipperscreen.md), and the result of a calibration
or verification pops up in Mainsail, Fluidd and KlipperScreen.

## Help test it

1. Install, calibrate and run `PHASE_CORRECTION_VERIFY`. A result without improvement, or
   an error, is as useful as a good one.
2. If you can, run `PHASE_CORRECTION_VERIFY` again a day later without recalibrating.
3. Send the result: in the [web panel](docs/web_panel.md), *Past tests* → tick the tests →
   **Report**. It sends them, without any account, either **only to the developer**
   (private) or **public on GitHub** (after a check). Or
   [open a test report](https://github.com/tetsu97/klipper-phase-correction/issues/new?template=test-report.yml)
   with the newest `calibration-*.json` / `verify-*.json` (+ `.png`) from
   `printer_data/config/phase_correction/` (*Report* → *Save ZIP* packs them for you).
4. Questions, quick results or just chatting about it: the **klipper-phase-correction**
   thread in the **#voc_works** forum (VOC section) of the [Voron Discord](https://discord.gg/voron).

How to report a problem and what to attach: [FAQ](#how-do-i-report-a-problem-or-share-my-logs).

**Most wanted:**
- [ ] more TMC2209 / TMC2240 (UART) printers
- [ ] mainline Klipper on CoreXY printers
- [ ] cartesian and bed-slinger printers
- [ ] other accelerometers (LIS2DW, MPU-xxxx, Beacon)
- [ ] print comparisons (`tools/vfa_test.py`, [tools](docs/tools.md))

To back out: `PHASE_CORRECTION_DISABLE` switches it off until the next restart,
`auto_enable: False` keeps it off, removing the `[phase_correction]` section returns the
printer to stock.

## Phase stepping vs this plugin

<details>
<summary>The idea comes from Prusa's phase stepping, but this is <b>not</b> phase stepping</summary>

| | Phase stepping (Prusa, RRF `M970`) | This plugin |
|---|---|---|
| How | firmware sets the coil currents directly (TMC XDIRECT over SPI) | the driver keeps its own sine table; the plugin moves *when* each STEP pulse lands |
| Angle resolution | continuous | microsteps, smoothed by the motor's inductance and inertia |
| Host→MCU step data | unchanged | about 10× more for the corrected motors |
| Firmware | dedicated firmware | stock Kalico or Klipper |

Direct mode does it more cleanly and at a finer resolution; step timing does it without a
firmware fork and without a fast driver bus. [Full comparison](docs/how_it_works.md#compared-with-phase-stepping)

</details>

## FAQ

### How do I report a problem or share my logs?

* **Web panel (easiest, no account):** *Past tests* → tick the tests → **Report**
  (with nothing ticked: *Report a problem*). Fill in the printer and a title, tick
  `klippy.log` for an error, look at what is in it and send it **only to the developer**
  (private: the ZIP is deleted after 90 days or when you delete it, and the details in
  the developer's private issue are blanked then; GitHub keeps that issue's edit history,
  which only the developer can see) or **public on GitHub** (after the developer's check,
  without your contact). The panel replaces home directories, IP and MAC addresses,
  serial device names and the printer's host name in the text files, cuts the
  `printer.cfg` in `klippy.log` down to the motor, driver and accelerometer sections,
  and points out anything that looks like a password or token. Images are sent as they
  are: untick any that show something you do not want to send. You get a report code; mention it if you write about it.
* **GitHub (results stay findable):**
  [open an issue](https://github.com/tetsu97/klipper-phase-correction/issues/new/choose).
  For a measurement use the *Test report* template; the link in the web panel's
  verification tab fills in the versions, motors and result of that report
  (they go to GitHub with the link when you open it; nothing else is sent).
* **Voron Discord:** the **klipper-phase-correction** thread in the **#voc_works** forum
  (VOC section) of the [Voron Discord](https://discord.gg/voron), for questions and quick
  results.

Attach (drag and drop into the issue or the Discord message; *Report* → *Save ZIP* in the
web panel packs the reports, the plugin's state and a cleaned `klippy.log` into one file):

| File | Where |
|---|---|
| `verify-*.json` / `calibration-*.json` (+ `.png`) | `printer_data/config/phase_correction/`, or *Past tests* in the web panel |
| `klippy.log` (zip it if it is big) | Mainsail: *Machine* → *Logs*; Fluidd: *Configuration* → *logs*; or `printer_data/logs/` |
| `report.log`, if a PNG is missing | `printer_data/config/phase_correction/` |
| The output of `PHASE_CORRECTION_STATUS` | the console |
| Printer, board, drivers, firmware (Klipper/Kalico version) | if the report does not have them already |

For an error, `klippy.log` from the same session matters most: it holds the traceback and
the MCU statistics. A result without improvement is as useful as a good one.

**Issues and Discord are public.** `klippy.log` contains your whole `printer.cfg`
including macros: search it for passwords, API keys and tokens (Telegram, Discord,
webhooks, MQTT) and delete those lines before you attach it. Never attach the whole
config folder or `moonraker.conf`.

### How do I update?

Like Klipper or Mainsail: Moonraker's update manager in Mainsail or Fluidd, while the
printer is idle. Step by step: [Updating](#updating).

### Where are my results?

In `printer_data/config/phase_correction/` (reports, the profile `profile.json`, images,
raw data): the web panel's *Past tests* lists them with downloads. They stay on the
printer; only a report you send yourself (*Report*) leaves it.

### The report has no PNG graph / the PNG link shows a 404 page

The PNG is drawn with matplotlib, which is optional. From 0.12.2 the panel says why and
offers *Draw PNG*; to install it: `~/klippy-env/bin/pip install matplotlib`, then
*Draw PNG* (no restart). Details: [troubleshooting](docs/troubleshooting.md#png-graphs).

### How do I turn it off?

`PHASE_CORRECTION_DISABLE` (until the next restart), `auto_enable: False` in
`[phase_correction]` (stays off), or remove the section (stock printer). Uninstall:
[installation](docs/installation.md#uninstall).

<details>
<summary>Does it replace input shaping?</summary>

No. Input shaping suppresses frame resonances excited by the motion; this plugin removes a
source of excitation in the motors themselves. Run `SHAPER_CALIBRATE` first, as usual.
</details>

<details>
<summary>Is it safe for homing and printing?</summary>

At standstill the correction is exactly zero; it fades in with the motor's electrical
frequency (zero below 0.625 Hz, full from 3 Hz: with a 0.8 mm period zero below
0.5 mm/s motor speed, full from 2.4 mm/s). Homing and probing moves are never corrected
(since 0.12.0), so endstop and probe triggers are not shifted. Switching it on or off and
the measurements are refused while a print from the SD card is running or paused, unless
the command says `ALLOW_PRINT=1` (ENABLE / DISABLE at a layer change,
`PHASE_CORRECTION_TRIM` in `PRINT_START`). A print streamed by the host (OctoPrint) is
not seen as printing until it is paused.
</details>

<details>
<summary>What if I change motor current or driver settings?</summary>

A fingerprint of the driver setup is stored with the calibration. After a change the
correction switches off for that motor and its group (e.g. both motors of an AWD pair)
and the plugin says why (status `profile_problems`; `active` shows which motors are
corrected). Set it back and the next check at a standstill switches it on again; keep
the new setting and recalibrate.
</details>

## Documentation

[Results](docs/results.md) ·
[Installation](docs/installation.md) ·
[Supported hardware](docs/hardware.md) ·
[Configuration](docs/configuration.md) ·
[Calibration and verification](docs/calibration.md) ·
[Status reference](docs/status.md) ·
[Web panel](docs/web_panel.md) ·
[KlipperScreen](docs/klipperscreen.md) ·
[How it works](docs/how_it_works.md) ·
[Troubleshooting](docs/troubleshooting.md) ·
[Offline tools](docs/tools.md) ·
[Upstream hooks](docs/upstream_hooks.md) ·
[Releases and update channels](docs/releasing.md) ·
[Tests](tests/README.md) ·
[Changelog](CHANGELOG.md)

## License

GNU GPLv3, like Klipper/Kalico; see [LICENSE](LICENSE). Parts of the correction model and
calibration follow Prusa's Buddy firmware (GPLv3). The experimental 3-axis read-out and joint
calibration (`AXES=3d`, `JOINT=1`) follow the approach of MRX8024's
[stepper ripple compensation](https://github.com/MRX8024/klipper/blob/work-stepper-ripple-comp-20261015/docs/Stepper_Ripple_Compensation.md)
for Klipper (GPLv3).
