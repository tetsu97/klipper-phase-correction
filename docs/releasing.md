# Releases and update channels

## For users: which updates you get

Moonraker's update manager follows one of three channels. `install.sh`
writes the channel into the `[update_manager phase_correction]` entry of
`moonraker.conf`.

| Channel | You get | For |
|---|---|---|
| `stable` (default) | tagged releases `vX.Y.Z` | everyone |
| `beta` | also pre-releases `vX.Y.Z-beta.N` (new features a few days before stable) | testers who report back |
| `dev` | every commit on `main` | development; may be broken for a while |

Switch with `~/klipper-phase-correction/install.sh --channel stable`
(or `beta`, `dev`). It changes only the entry `install.sh` added and
restarts Moonraker. An entry you wrote by hand: set `channel:` in it
yourself.

* Installations of 0.12.2 and older have `channel: dev` (every commit). Run
  `install.sh --channel stable` once to get releases only.
* A new installation starts on the newest release of its channel
  (`install.sh` moves the fresh clone there; `dev`: the newest commit).
  Installations made before 0.16.0-beta.3 started on `main`, so some have
  `channel: stable` but run a beta: they stay there until the next stable
  release, or use `--channel beta` to get the next beta.
* On `stable`/`beta`, Moonraker offers a tag only if it comes after the
  commit you are on. If you were on `dev` ahead of the newest release, the
  update list stays empty until the next release.
* `install.sh --version vX.Y.Z` pins one release (`pinned_commit`) in any
  channel; `--version main` removes the pin.

## Version numbers

* **Patch** (0.12.x): fixes, documentation, small panel changes. Profiles
  and reports stay compatible.
* **Minor** (0.13.0): new features, new or changed settings, a new report
  or profile format.
* A release that needs a **recalibration** says so in the first line of its
  notes.
* New features go out as `-beta.N` first, then as the final release once
  they have run on more than our printers (usually a few days).

## For maintainers: making a release

Checklist:

1. `main` is pushed; the [tests](../.github/workflows/tests.yml) and the
   [nightly](../.github/workflows/nightly.yml) upstream check are green.
2. Hardware check on the test printers: `PHASE_CORRECTION_VERIFY` (and the
   new feature) on black2 (Kalico, CoreXY, TMC5160) and Phoenix (Klipper,
   IDEX, TMC2209).
3. `CHANGELOG.md` has a `## Unreleased` section with everything since the
   last release (user-facing wording; recalibration first).
4. `REMOTE=github tools/release.sh 0.13.0-beta.1` (or `0.13.0`), optionally
   `--notes file.md` for the GitHub release text and `--dry-run` first.

`tools/release.sh` checks the branch, a clean tree, sync with the remote
and an unused tag; bumps the version (`phase_correction/__init__.py`, and for
final releases the `--version` example in `docs/installation.md` and the
issue template), turns `## Unreleased` into `## <version> (<date>)`, runs
pyflakes, the unit tests, the panel script check and `bash -n`, then
commits `Release v<version>`, tags, pushes and creates the GitHub release
(pre-release for `-beta.N`/`-rc.N`).

**A fix for the stable release while `main` holds a beta:** branch
`release/X.Y` from the stable tag, commit the fix and a `## Unreleased`
section, push the branch and run `tools/release.sh X.Y.Z` on it. Then merge
the branch into `main` (keep main's version and code, add the changelog
section below the betas) and push: Moonraker offers only tags that are part
of `main`, the newest by date first. So release the stable fix *before* the
next beta, or testers coming from stable get the fix instead of the beta.

For the final release after a beta, add a new `## Unreleased` (or
`## 0.13.0`) section with the changes since the beta, or a summary of the
whole cycle.

## Automatic checks

* **tests** (every push and pull request): pyflakes and unit tests on
  Python 3.9 / 3.11 / 3.13, the panel's script syntax, `bash -n` of the
  shell scripts.
* **nightly** (02:17 UTC, and on demand from the Actions tab with any
  Klipper/Kalico branch): `tests/nightly.sh` against the newest Klipper
  `master` and Kalico `main`: unit tests, the C helper build and klippy
  batch runs on both trees (correction off = stock bit for bit; on: the
  RMS of the timing shift within 10 % between the trees, where the two
  trees are comparable; homing and long-flush cases are checked per run
  only). It catches upstream changes before users update
  their firmware. The same script also runs nightly on black2
  (`tests/nightly.sh --cron`).
