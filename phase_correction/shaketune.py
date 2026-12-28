# PHASE_CORRECTION_SHAKETUNE: an independent OFF/ON comparison with
# Shake&Tune's vibrations profile (docs/shaketune.md).
#
# Runs CREATE_VIBRATIONS_PROFILE a warm-up and then in pairs with the
# correction off and on, in mirrored order (OFF ON, ON OFF, ...), keeps a
# manifest of every run (state, raw recording and its SHA-256,
# temperatures) and starts shaketune_compare.py on the recordings in its
# own process: shaketune-<session>-compare.txt / .json / .png next to the
# reports.  Shake&Tune records and computes the energy; the comparison on
# one scale and the harmonic / control split are ours.
#
# No numpy here; the comparison process needs numpy (matplotlib for the
# PNG, zstandard or the zstd command for the recordings - Shake&Tune
# installs them).
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import hashlib
import json
import logging
import math
import os
import shutil
import subprocess
import sys
import time

from .settings import finite_param

CMD = "CREATE_VIBRATIONS_PROFILE"
COMPARE = os.path.join(os.path.dirname(os.path.realpath(__file__)),
                       "shaketune_compare.py")
DEFAULT_RESULTS = "~/printer_data/config/ShakeTune_results"
MIN_SPEED = 2.0               # fixed in v6, default in v7
SPEED_OVERHEAD_S = 2.86       # per speed, both directions (black2, 5. 12.)
FIND_TIMEOUT_S = 60.0         # the recording appears after the command
# free disk space needed: Shake&Tune writes its measurement chunks and a
# ~15 MB recording + PNG per run; a full disk shuts Klipper down mid-run
# (black2, 5. 12. 2026)
FREE_MB_BASE = 300.0
FREE_MB_PER_RUN = 60.0
PARAMS = (("SIZE", 100.0), ("Z_HEIGHT", 20.0), ("MAX_SPEED", 200.0),
          ("SPEED_INCREMENT", 2.0), ("ACCEL", 3000.0),
          ("TRAVEL_SPEED", 120.0))


def arms(pairs, warmup):
    """Run order: warm-up (correction on, not compared), then the pairs in
    mirrored order so a steady drift cancels: off on, on off, off on ..."""
    out = ["warm"] if warmup else []
    for k in range(pairs):
        out += ["off", "on"] if k % 2 == 0 else ["on", "off"]
    return out


def stroke_s(speed, size, accel):
    """Duration of one stroke of CREATE_VIBRATIONS_PROFILE (its move plan:
    shorter strokes below 100 mm/s, accel/decel at ACCEL)."""
    mult = 1.0 if speed >= 100 else 0.2 + 0.8 * speed / 100.0
    length = size * mult
    t_r = speed / accel
    d_r = 0.5 * speed * t_r
    if 2 * d_r >= length:
        return 2 * math.sqrt(length / accel)
    return 2 * t_r + (length - 2 * d_r) / speed


MAX_STEPS = 300      # speeds of one profile (the defaults: 100)


def check_steps(p, lo=None, gcmd=None):
    """Number of speeds of MAX_SPEED / SPEED_INCREMENT (from MIN_SPEED or
    lo); a G-code error (gcmd) or ValueError above MAX_STEPS - also keeps
    the time estimate's loop short."""
    lo = p.get("MIN_SPEED", MIN_SPEED) if lo is None else lo
    n = int((p["MAX_SPEED"] - lo) / p["SPEED_INCREMENT"] + 1e-9) + 1
    if n > MAX_STEPS:
        msg = ("MAX_SPEED / SPEED_INCREMENT give %d speeds, at most %d"
               % (n, MAX_STEPS))
        if gcmd is not None:
            raise gcmd.error(msg)
        raise ValueError(msg)
    return n


def run_seconds(p, lo=None):
    """Estimated duration of one CREATE_VIBRATIONS_PROFILE: the moves of
    both motor directions plus the per-speed overhead measured on black2
    (843 s for the defaults).  lo: the lowest speed (Wobblescope's
    MIN_SPEED), default Shake&Tune's."""
    lo = p.get("MIN_SPEED", MIN_SPEED) if lo is None else lo
    n = check_steps(p, lo=lo)
    motion = 0.0
    for i in range(n):
        v = lo + i * p["SPEED_INCREMENT"]
        strokes = 2 * (1 if v < 150 else (2 if v < 250 else 3))
        motion += strokes * stroke_s(v, p["SIZE"], p["ACCEL"])
    return 2.0 * motion + n * SPEED_OVERHEAD_S


def compare_period(pc):
    """(period, note) for the comparison: one electrical period for the XY
    motors (the vibrations profile cannot tell them apart); a note when
    they differ (audit #21)."""
    xy = [(n, s.period()) for n, s in pc.steppers.items()
          if not n.replace("stepper", "").strip(" _").startswith("z")] or \
        [(n, s.period()) for n, s in pc.steppers.items()]
    period = xy[0][1]
    if len(set(round(p, 6) for _, p in xy)) > 1:
        return period, ("the motors have different electrical periods (%s): "
                        "the comparison uses %g mm, its harmonic/other split "
                        "is approximate" % (", ".join(
                            "%s %g mm" % (n, p) for n, p in xy), period))
    return period, None


def compare_args(runs, out, p, period, kinematics, title, harmonics=None):
    """Command line of shaketune_compare.py (the warm-up is left out)."""
    files = ["%s:%s" % (r["arm"], r["stdata"]) for r in runs
             if r["arm"] in ("off", "on") and r.get("stdata")]
    return [sys.executable, COMPARE] + files + [
        "--out", out, "--size", "%g" % p["SIZE"],
        "--accel", "%g" % p["ACCEL"], "--max-speed", "%g" % p["MAX_SPEED"],
        "--increment", "%g" % p["SPEED_INCREMENT"],
        "--period", "%.6g" % period, "--kinematics", kinematics,
        "--title", title] + (["--harmonics", ",".join(
            "%d" % h for h in harmonics)] if harmonics else [])


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for block in iter(lambda: fh.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def supports_min_speed(printer):
    # v6 silently ignores MIN_SPEED. Recognise the v7 worker API without
    # importing the optional module. Unknown versions keep the v6 default.
    plugin = printer.lookup_object("shaketune", None)
    return callable(getattr(plugin, "_start_worker", None))


def unavailable(printer):
    """Why Shake&Tune's vibrations profile cannot be used here (None: it
    can).  No numpy, no motion (the panel asks before its dialog)."""
    gcode = printer.lookup_object("gcode")
    handlers = getattr(gcode, "ready_gcode_handlers", None) or \
        getattr(gcode, "gcode_handlers", {})
    cf = printer.lookup_object("configfile")
    st = cf.get_status(printer.get_reactor().monotonic())
    sts = st.get("settings", {}).get("shaketune")
    if sts is None or CMD not in handlers:
        return "Shake&Tune (%s) is not installed - see docs/shaketune.md" \
            % CMD
    if str(sts.get("keep_raw_data", False)).lower() not in ("true", "1"):
        return ("set keep_raw_data: True in [shaketune] (the comparison "
                "needs the raw recordings), then restart Klipper")
    return None


# how long the console waits for the background comparison to report
COMPARE_WAIT_S = 900

class ShakeTuneComparison:
    def __init__(self, pc, gcmd):
        self.pc = pc
        self.gcmd = gcmd
        self.printer = pc.printer
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object("gcode")
        pc.check_not_printing(gcmd)
        if pc.calibrating is not None:
            raise gcmd.error("phase correction measurement already running")
        self.pairs = gcmd.get_int("PAIRS", 2, minval=1, maxval=4)
        self.warmup = gcmd.get_int("WARMUP", 1, minval=0, maxval=1)
        self.params = {k: finite_param(gcmd, k, v, above=0.0)
                       for k, v in PARAMS}
        lo = finite_param(gcmd, "MIN_SPEED", MIN_SPEED)
        if lo != MIN_SPEED:
            if not supports_min_speed(self.printer):
                raise gcmd.error("MIN_SPEED requires Shake&Tune v7")
            self.params["MIN_SPEED"] = lo
        if lo < 1 or lo >= self.params["MAX_SPEED"]:
            raise gcmd.error("MIN_SPEED must be >= 1 and below MAX_SPEED")
        if self.params["SPEED_INCREMENT"] < 1:
            raise gcmd.error("Shake&Tune requires SPEED_INCREMENT >= 1")
        if check_steps(self.params, gcmd=gcmd) < 2:
            raise gcmd.error("need at least two speeds for comparison")
        # the accelerometer (issue #25): CHIP= as for Wobblescope, else
        # the one phase correction measures with
        self.chip = gcmd.get("CHIP", None) or None
        self.estimate_only = gcmd.get_int("ESTIMATE", 0, minval=0, maxval=1)
        self.session = time.strftime("%Y%m%d-%H%M%S")

    def info(self, msg):
        self.gcmd.respond_info(msg)

    # checks ----------------------------------------------------------------
    def shaketune_settings(self):
        cf = self.printer.lookup_object("configfile")
        st = cf.get_status(self.reactor.monotonic())
        return st.get("settings", {}).get("shaketune")

    def check(self):
        pc, g = self.pc, self.gcmd
        why = unavailable(self.printer)
        if why:
            raise g.error(why)
        sts = self.shaketune_settings()
        keep = int(sts.get("number_of_results_to_keep", 10))
        if keep < 2 * self.pairs:
            raise g.error("set number_of_results_to_keep in [shaketune] to "
                          "at least %d to keep all OFF/ON recordings"
                          % (2 * self.pairs))
        pc.check_profile()
        if pc.forced:
            raise g.error("correction is forced (ENABLE FORCE=1): compare "
                          "only with a matching calibration")
        bad = [n for n in pc.names if not pc.admitted(n)]
        if bad:
            raise g.error("%s: no matching calibration - calibrate first"
                          % ", ".join(bad))
        folder = os.path.expanduser(str(sts.get("result_folder")
                                        or DEFAULT_RESULTS))
        self.folder = os.path.join(folder, "vibrations")
        self.chip = self.pick_chip()

    def pick_chip(self):
        """The chip passed to Shake&Tune as ACCEL_CHIP, or None: then
        Shake&Tune picks one per angle from [resonance_tester]."""
        pc, g = self.pc, self.gcmd
        known = list(getattr(pc, "_accel_chips", None) or [])
        chip = self.chip
        if chip is None:
            chips = []
            for v in pc.accel_status().values():
                if v.get("chip") and v["chip"] not in chips:
                    chips.append(v["chip"])
            if len(chips) > 1:
                self.info("the motors are measured with different "
                          "accelerometers (%s): Shake&Tune picks one per "
                          "angle from [resonance_tester]; give CHIP= to use "
                          "one of them" % ", ".join(chips))
                return None
            chip = chips[0] if chips else None
        if chip is not None and known and chip not in known:
            raise g.error("accelerometer [%s] not found; configured: %s"
                          % (chip, ", ".join(known)))
        return chip

    def command(self):
        args = ["%s=%g" % kv for kv in self.params.items()]
        if self.chip:
            args.append('ACCEL_CHIP="%s"' % self.chip)
        return CMD + " " + " ".join(args)

    def free_mb(self):
        path = self.folder
        while path and not os.path.isdir(path):
            path = os.path.dirname(path)
        try:
            return shutil.disk_usage(path or "/").free / 1e6
        except OSError:
            return None

    def check_space(self, runs_left):
        need = FREE_MB_BASE + FREE_MB_PER_RUN * runs_left
        free = self.free_mb()
        if free is not None and free < need:
            raise self.gcmd.error(
                "only %.0f MB free on the disk, %d run(s) need about %.0f "
                "MB (Shake&Tune's recordings and temporary files): free "
                "some space first" % (free, runs_left, need))

    def recordings(self):
        try:
            return set(f for f in os.listdir(self.folder)
                       if f.endswith(".stdata") and not f.startswith("snt_tmp-"))
        except OSError:
            return set()

    def state(self):
        """What the run is recorded with: correction state per motor and
        the temperatures."""
        pc = self.pc
        now = self.reactor.monotonic()
        temps = {}
        for name in ("heater_bed", "extruder"):
            obj = self.printer.lookup_object(name, None)
            if obj is not None:
                try:
                    temps[name] = round(obj.get_status(now)["temperature"], 1)
                except Exception:
                    pass
        return {"enabled": pc.enabled,
                "active": {n: pc.is_active(n) for n in pc.names},
                "accel_chip": self.chip,
                "temperatures": temps}

    # run -------------------------------------------------------------------
    def run(self):
        self.check()
        order = arms(self.pairs, self.warmup)
        one = run_seconds(self.params)
        self.info("Shake&Tune comparison: runs %s, %s each, about %.0f min "
                  "in all (%s)" % (
                      " ".join(order), "%.0f min" % (one / 60.0),
                      len(order) * one / 60.0, self.command()))
        if self.estimate_only:
            return
        self.check_space(len(order))
        pc = self.pc
        was_enabled = pc.enabled
        runs = []
        t_start = time.time()
        try:
            for i, arm in enumerate(order):
                if pc.stop_request:
                    self.info("Shake&Tune comparison stopped on request "
                              "after %d of %d runs" % (i, len(order)))
                    break
                self.check_space(len(order) - i)
                el = time.time() - t_start
                pc.set_progress(mode="shaketune", stepper=arm, index=i + 1,
                                total=len(order), elapsed=round(el, 1),
                                eta=round((len(order) - i) * one, 1))
                pc.set_enabled(arm != "off")
                before = self.recordings()
                rec = dict(arm=arm, state=self.state(),
                           start=time.strftime("%Y-%m-%d %H:%M:%S"))
                self.info("Shake&Tune comparison: run %d/%d, correction %s"
                          % (i + 1, len(order), "OFF" if arm == "off"
                             else "ON"))
                self.gcode.run_script_from_command(self.command())
                rec["end"] = time.strftime("%Y-%m-%d %H:%M:%S")
                new = self.wait_new(before)
                if not new:
                    raise self.gcmd.error(
                        "no new raw recording in %s after %s - is "
                        "keep_raw_data: True in [shaketune]?"
                        % (self.folder, CMD))
                if len(new) != 1:
                    raise self.gcmd.error("multiple new Shake&Tune recordings, "
                                          "cannot identify the current run")
                path = os.path.join(self.folder, next(iter(new)))
                rec["stdata"] = path
                rec["sha256"] = sha256(path)
                runs.append(rec)
        finally:
            pc.set_progress()
            try:
                pc.set_enabled(was_enabled)
            finally:
                self.finish(runs)

    def wait_new(self, before):
        deadline = time.time() + FIND_TIMEOUT_S
        while True:
            new = self.recordings() - before
            if new or time.time() > deadline:
                return new
            self.reactor.pause(self.reactor.monotonic() + 1.0)

    def finish(self, runs):
        pc = self.pc
        if not runs:
            return
        os.makedirs(pc.results_dir, exist_ok=True)
        base = os.path.join(pc.results_dir, "shaketune-%s" % self.session)
        kin = (pc.meta() or {}).get("kinematics") or ""
        kinematics = "corexy" if kin in ("corexy", "limited_corexy") \
            else "cartesian"
        period, note = compare_period(pc)
        if note:
            self.info(note)
        # the manifest names each recording by its file name only (no home
        # directory in a report that may be shared); the comparison below
        # gets the full paths
        manifest = {"type": "shaketune", "session": self.session,
                    "command": CMD, "params": self.params,
                    "pairs": self.pairs, "warmup": bool(self.warmup),
                    "runs": [dict(r, stdata=os.path.basename(r["stdata"]))
                             if r.get("stdata") else r for r in runs],
                    "kinematics": kinematics,
                    "period_mm": period, "meta": pc.meta()}
        tmp = base + ".json.tmp"
        try:
            with open(tmp, "w") as fh:
                json.dump(manifest, fh, indent=1)
            os.replace(tmp, base + ".json")
        except OSError as e:
            self.info("manifest NOT WRITTEN (%s); runs: %s" % (e, "; ".join(
                "%s %s" % (r["arm"], r.get("stdata")) for r in runs)))
            return
        compared = [r for r in runs if r["arm"] in ("off", "on")]
        if not ({"off", "on"} <= set(r["arm"] for r in compared)):
            self.info("manifest %s.json (no OFF/ON pair to compare)" % base)
            return
        args = compare_args(runs, base + "-compare", self.params, period,
                            kinematics, "", pc.harmonics)
        log = os.path.join(pc.results_dir, "report.log")
        try:
            with open(log, "a") as fh:
                proc = subprocess.Popen(args, stdout=subprocess.DEVNULL,
                                        stderr=fh, close_fds=True)
        except OSError as e:
            logging.exception("phase_correction: shaketune compare failed")
            self.info("Shake&Tune measurement finished, the printer is free. "
                      "The comparison could not start (%s); manifest %s.json"
                      % (e, base))
            return
        # issue #16: say clearly that the motion is over, and again when
        # the background comparison is done
        self.info("Shake&Tune measurement finished - the printer is free "
                  "again. The OFF/ON comparison runs in the background (a "
                  "minute or two); a message follows when it is ready. "
                  "Manifest %s.json" % base)
        self.watch(proc, base, log)

    def watch(self, proc, base, log):
        gcode, t0 = self.gcode, time.time()

        def check(eventtime):
            rc = proc.poll()
            if rc is None and time.time() - t0 < COMPARE_WAIT_S:
                return eventtime + 2.0
            if rc is None:
                gcode.respond_info("Shake&Tune comparison still running "
                                   "after %d min; see %s" % (
                                       COMPARE_WAIT_S // 60, log))
            elif rc == 0:
                gcode.respond_info("Shake&Tune comparison ready: "
                                   "%s-compare.txt / .png (docs/shaketune.md)"
                                   % base)
            else:
                gcode.respond_info("Shake&Tune comparison failed (exit %s), "
                                   "see %s" % (rc, log))
            return self.reactor.NEVER
        self.reactor.register_timer(check, self.reactor.monotonic() + 2.0)
