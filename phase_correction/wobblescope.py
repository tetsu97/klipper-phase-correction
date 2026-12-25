# PHASE_CORRECTION_WOBBLESCOPE: an independent OFF/ON comparison with
# Wobblescope's vibrations test (docs/shaketune.md, Wobblescope).
#
# Wobblescope (github.com/mjonuschat/wobblescope) runs its tests itself and
# moves the printer through Moonraker's G-code API, so this command cannot
# hold the G-code queue the way PHASE_CORRECTION_SHAKETUNE does: it checks,
# starts a worker thread and returns.  The worker drives Wobblescope's HTTP
# API (POST /api/vibrations, then GET /api/sessions/<id> until the session
# is sealed), switches the correction between the runs at a standstill
# (through the reactor), downloads the sessions, pins them in Wobblescope
# and starts shaketune_compare.py on them: wobblescope-<session>.json
# (manifest) and -compare.txt / .json / .png next to the reports.
#
# Run order as SHAKETUNE: a warm-up, then OFF/ON pairs in mirrored order.
# A stop request (panel, POST /printer/phase_correction/stop or
# PHASE_CORRECTION_STOP) ends the comparison after the running test.
#
# No numpy here.  This file may be distributed under the terms of the GNU
# GPLv3 license.
import hashlib
import json
import logging
import os
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.parse
import urllib.request

from .settings import finite_param
from . import shaketune

API = "http://127.0.0.1:7140/api"
MAX_REPLY = 4 << 20        # JSON replies of the API
MAX_DOWNLOAD = 2 << 30     # one session download (zip of sample files)
COMPARE = shaketune.COMPARE
# Wobblescope's vibrations request (its names) from the command's
PARAMS = (("MIN_SPEED", "min_speed", 2.0), ("MAX_SPEED", "max_speed", 200.0),
          ("SPEED_INCREMENT", "speed_increment", 2.0),
          ("SIZE", "size", 100.0), ("Z_HEIGHT", "z_height", 20.0),
          ("ACCEL", "accel", 3000.0),
          ("TRAVEL_SPEED", "travel_speed", 120.0))
ANGULAR_STEPS = (0.0, 45.0, 22.5, 15.0)     # 0: the motor pair alone
POLL_S = 5.0
START_RETRY_S = 60.0          # toolhead not idle yet right after a switch
RETRY_CHECKS = ("toolhead_idle", "busy")
FREE_MB_BASE = 200.0          # temporary download of the sessions
FREE_MB_PER_RUN = 120.0
COMPARE_TIMEOUT_S = 1800.0


class WobblescopeError(Exception):
    pass


def request_body(params, chips, angular_step):
    body = {name: params[key] for key, name, _ in PARAMS}
    body["chips"] = list(chips)
    if angular_step:
        body["angular_step"] = angular_step
    return body


def run_seconds(params, angular_step):
    """Rough duration of one vibrations test: Shake&Tune's move model for
    the two motor directions, scaled by the number of directions."""
    p = {"MAX_SPEED": params["MAX_SPEED"],
         "SPEED_INCREMENT": params["SPEED_INCREMENT"],
         "SIZE": params["SIZE"], "ACCEL": params["ACCEL"]}
    directions = 2 if not angular_step else int(round(180.0 / angular_step))
    return shaketune.run_seconds(
        p, lo=params.get("MIN_SPEED")) * directions / 2.0


def compare_args(runs, out, period, chip, title, harmonics=None):
    files = ["%s:%s" % (r["arm"], r["zip"]) for r in runs
             if r["arm"] in ("off", "on") and r.get("zip")]
    return [sys.executable, COMPARE] + files + [
        "--out", out, "--period", "%.6g" % period, "--chip", chip,
        "--title", title] + (["--harmonics", ",".join(
            "%d" % h for h in harmonics)] if harmonics else [])


def have_zstd():
    try:
        import importlib.util
        if importlib.util.find_spec("zstandard") is not None:
            return True
    except Exception:
        pass
    return shutil.which("zstd") is not None


class Api:
    """Wobblescope's HTTP API.  Requests carry no Origin, which the daemon
    accepts from scripts; the client header names us."""

    reactor = None      # set: requests run in a thread, Klipper keeps going

    def __init__(self, base, timeout=10.0):
        # only Wobblescope's own HTTP API: urllib would also open file:,
        # ftp: and data: URLs
        if urllib.parse.urlsplit(base).scheme not in ("http", "https") \
                or not urllib.parse.urlsplit(base).netloc:
            raise WobblescopeError("URL: http://host:port/api of "
                                   "Wobblescope, not %r" % base)
        self.base = base.rstrip("/")
        self.timeout = timeout

    def call(self, method, path, body=None, timeout=None):
        """-> (HTTP status, decoded JSON or {}).  With a reactor the
        request runs in a thread while the reactor keeps serving Klipper
        (a slow or hanging Wobblescope must not stall the printer)."""
        # the comparison's worker thread calls directly (it may block)
        if self.reactor is None or \
                threading.current_thread() is not threading.main_thread():
            return self._call(method, path, body, timeout)
        return off_reactor(self.reactor, self._call, method, path, body,
                           timeout)

    def _call(self, method, path, body=None, timeout=None):
        data = None if body is None else json.dumps(body).encode()
        req = urllib.request.Request(
            self.base + path, data=data, method=method,
            headers={"Content-Type": "application/json",
                     "Accept": "application/json",
                     "X-Wobblescope-Client": "phase_correction"})
        try:
            with urllib.request.urlopen(
                    req, timeout=timeout or self.timeout) as r:
                raw = r.read(MAX_REPLY + 1)
                status = r.status
            if len(raw) > MAX_REPLY:
                raise WobblescopeError("reply of %s larger than %d MB"
                                       % (path, MAX_REPLY >> 20))
        except urllib.error.HTTPError as e:
            raw, status = e.read(MAX_REPLY), e.code
        except (urllib.error.URLError, OSError) as e:
            raise WobblescopeError("cannot reach Wobblescope at %s (%s)"
                                   % (self.base, getattr(e, "reason", e)))
        try:
            out = json.loads(raw.decode() or "{}")
        except ValueError:
            out = {"message": raw.decode(errors="replace")[:300]}
        return status, out if isinstance(out, dict) else {"value": out}

    def download(self, path, dest):
        """Stream path to the file dest -> (bytes, sha256)."""
        req = urllib.request.Request(
            self.base + path,
            headers={"X-Wobblescope-Client": "phase_correction"})
        h, n = hashlib.sha256(), 0
        try:
            with urllib.request.urlopen(req, timeout=60.0) as r, \
                    open(dest, "wb") as fh:
                for block in iter(lambda: r.read(1 << 20), b""):
                    n += len(block)
                    if n > MAX_DOWNLOAD:
                        raise WobblescopeError(
                            "download of %s larger than %d MB - stopped"
                            % (path, MAX_DOWNLOAD >> 20))
                    fh.write(block)
                    h.update(block)
        except (urllib.error.URLError, OSError) as e:
            raise WobblescopeError("download of %s failed (%s)"
                                   % (path, getattr(e, "reason", e)))
        return n, h.hexdigest()


class _NoLock:
    def __enter__(self):
        return self

    def __exit__(self, *a):
        return False


def off_reactor(reactor, fn, *args):
    """fn(*args) in a thread; the calling greenlet pauses in the reactor
    until it ends (G-code commands and webhooks may pause)."""
    box = {}

    def work():
        try:
            box["out"] = fn(*args)
        except Exception as e:      # re-raised in the caller
            box["err"] = e
    t = threading.Thread(target=work, name="phase_correction-http")
    t.daemon = True
    t.start()
    while t.is_alive():
        reactor.pause(reactor.monotonic() + 0.02)
    if "err" in box:
        raise box["err"]
    return box["out"]


def probe(url=API, timeout=0.5, reactor=None):
    """Is Wobblescope usable here?  -> {"ok", "why", "version"}.  Quick
    (localhost; the panel asks before its dialog, in Klipper's reactor)."""
    try:
        api = Api(url)
        api.reactor = reactor
        status, st = api.call("GET", "/status", timeout=timeout)
    except WobblescopeError as e:
        return {"ok": False, "why": str(e), "version": None}
    version = st.get("version")
    if status != 200:
        return {"ok": False, "version": version,
                "why": "Wobblescope at %s answered %d: %s"
                % (url, status, failure_text(st))}
    if not have_zstd():
        return {"ok": False, "version": version,
                "why": "install zstd (sudo apt install zstd): the "
                       "comparison reads Wobblescope's zstd sample files"}
    return {"ok": True, "why": None, "version": version}


def failure_text(out):
    msg = out.get("message") or out.get("error") or "refused"
    fails = [f.get("message") for f in out.get("failures") or []
             if isinstance(f, dict) and f.get("message")]
    return "; ".join(fails) or msg


class WobblescopeComparison:
    def __init__(self, pc, gcmd, api=None):
        self.pc = pc
        self.gcmd = gcmd
        self.printer = pc.printer
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object("gcode")
        pc.check_not_printing(gcmd)
        if pc.calibrating is not None or pc.progress is not None \
                or getattr(pc, "background", None) is not None:
            raise gcmd.error("phase correction measurement already running")
        self.pairs = gcmd.get_int("PAIRS", 2, minval=1, maxval=4)
        self.warmup = gcmd.get_int("WARMUP", 1, minval=0, maxval=1)
        self.params = {k: finite_param(gcmd, k, d, above=0.0)
                       for k, _, d in PARAMS}
        shaketune.check_steps(self.params, lo=self.params["MIN_SPEED"],
                              gcmd=gcmd)
        self.angular = finite_param(gcmd, "ANGULAR_STEP", 0.0, minval=0.0)
        if self.angular not in ANGULAR_STEPS:
            raise gcmd.error("ANGULAR_STEP: 0 (the motors alone), 45, 22.5 "
                             "or 15")
        self.estimate_only = gcmd.get_int("ESTIMATE", 0, minval=0, maxval=1)
        self.chip = gcmd.get("CHIP", None)
        try:
            self.api = api or Api(gcmd.get("URL", None) or
                                  getattr(pc, "wobblescope_url", None) or API)
        except WobblescopeError as e:
            raise gcmd.error(str(e))
        if api is None:
            self.api.reactor = self.reactor
        self.session = time.strftime("%Y%m%d-%H%M%S")
        self.abort_reason = None
        self.thread = None

    def info(self, msg):
        self.gcmd.respond_info(msg)

    # checks (G-code context) ----------------------------------------------
    def homed(self):
        th = self.printer.lookup_object("toolhead")
        st = th.get_status(self.reactor.monotonic())
        return st.get("homed_axes", "")

    def default_chip(self):
        chips = [v.get("chip") for v in self.pc.accel_status().values()]
        chips = [c for c in chips if c]
        return chips[0] if chips else None

    def check(self):
        pc, g = self.pc, self.gcmd
        pc.check_profile()
        if pc.forced:
            raise g.error("correction is forced (ENABLE FORCE=1): compare "
                          "only with a matching calibration")
        bad = [n for n in pc.names if not pc.admitted(n)]
        if bad:
            raise g.error("%s: no matching calibration - calibrate first"
                          % ", ".join(bad))
        if not have_zstd():
            raise g.error("the comparison reads Wobblescope's zstd sample "
                          "files: install the zstd command (sudo apt "
                          "install zstd) or zstandard in the klippy "
                          "environment")
        status, st = self.api.call("GET", "/status", timeout=3.0)
        if status != 200:
            raise g.error("Wobblescope at %s answered %d: %s" % (
                self.api.base, status, failure_text(st)))
        self.ws_version = st.get("version")
        # GET /chips: the chip list is flattened into the snapshot
        status, chips = self.api.call("GET", "/chips", timeout=3.0)
        known = [c.get("section") for c in chips.get("chips") or []
                 if isinstance(c, dict)]
        chip = self.chip or self.default_chip()
        if not chip:
            raise g.error("no accelerometer configured: give CHIP=")
        if known and chip not in known:
            raise g.error("accelerometer [%s] is not one of Wobblescope's "
                          "chips (%s): give CHIP=" % (chip, ", ".join(known)))
        self.chip = chip
        missing = [a.upper() for a in "xyz" if a not in self.homed()]
        if missing and not self.estimate_only:
            raise g.error("home the printer first (Wobblescope needs X, Y "
                          "and Z homed; not homed: %s)" % ", ".join(missing))

    def free_mb(self, path):
        try:
            return shutil.disk_usage(path).free / 1e6
        except OSError:
            return None

    # start (G-code context) -----------------------------------------------
    def run(self):
        try:
            self.check()
        except WobblescopeError as e:      # a G-code error, not "internal"
            raise self.gcmd.error(str(e))
        self.order = shaketune.arms(self.pairs, self.warmup)
        try:
            self.one = run_seconds(self.params, self.angular)
        except ValueError as e:            # a G-code error, not "internal"
            raise self.gcmd.error(str(e))
        self.info("Wobblescope comparison: runs %s, about %.0f min each, "
                  "%.0f min in all (chip %s%s, %s)" % (
                      " ".join(self.order), self.one / 60.0,
                      len(self.order) * self.one / 60.0, self.chip,
                      ", angular step %g" % self.angular
                      if self.angular else "",
                      " ".join("%s=%g" % (k, self.params[k])
                               for k, _, _ in PARAMS)))
        if self.estimate_only:
            return
        tmp = tempfile.gettempdir()
        need = FREE_MB_BASE + FREE_MB_PER_RUN * len(self.order)
        free = self.free_mb(tmp)
        if free is not None and free < need:
            raise self.gcmd.error(
                "only %.0f MB free in %s, the sessions need about %.0f MB "
                "for the comparison: free some space first" % (
                    free, tmp, need))
        pc = self.pc
        self.was_enabled = pc.enabled
        pc.stop_request = False
        pc.background = self
        self.t_start = time.time()
        self.progress(0, self.order[0])
        self.thread = threading.Thread(target=self.work,
                                       name="phase_correction-wobblescope")
        self.thread.daemon = True
        self.thread.start()
        self.info("Wobblescope comparison started; it runs in the "
                  "background (the console stays free for Wobblescope). "
                  "Stop after the running test: PHASE_CORRECTION_STOP or "
                  "the panel")

    def progress(self, i, arm):
        el = time.time() - self.t_start
        self.pc.set_progress(mode="wobblescope", stepper=arm, arm=arm,
                             index=i + 1, total=len(self.order),
                             elapsed=round(el, 1),
                             eta=round((len(self.order) - i) * self.one, 1))

    def abort(self, why):
        """Klipper shut down or restarts: the worker ends at its next step
        (a running Wobblescope test is Wobblescope's to end)."""
        self.abort_reason = why

    # worker thread ---------------------------------------------------------
    def in_reactor(self, fn, timeout=300.0):
        """Run fn in Klipper's reactor and wait for its result.  A call
        given up (timeout, abort) is cancelled: when Klipper gets to it
        later it does nothing, so it cannot switch the correction after
        the comparison restored it."""
        done, box = threading.Event(), {}
        lock = threading.Lock()

        def cb(eventtime):
            with lock:
                if box.get("cancel"):
                    return
                box["running"] = True
            try:
                box["r"] = fn()
            except Exception as e:
                box["e"] = e
            done.set()
        self.reactor.register_async_callback(cb)
        end = time.time() + timeout
        while not done.wait(0.5):
            if self.abort_reason or time.time() > end:
                with lock:
                    started = box.get("running")
                    box["cancel"] = True
                if started:
                    done.wait()     # already running: let it finish
                    break
                raise WobblescopeError(self.abort_reason or
                                       "Klipper did not answer")
        if "e" in box:
            raise box["e"]
        return box.get("r")

    def say(self, msg):
        try:
            self.in_reactor(lambda: self.gcode.respond_info(msg), 10.0)
        except Exception:
            logging.info("phase_correction: %s", msg)

    def prepare(self, i, arm):
        """Reactor: switch the correction (standstill) -> recorded state.
        Holds the G-code mutex like a command (no other command runs in
        between) and refuses while a print runs."""
        mutex = getattr(self.gcode, "get_mutex", None)
        with (mutex() if mutex else _NoLock()):
            if self.pc.is_printing():
                raise WobblescopeError("a print is running - comparison "
                                       "stopped, correction not switched")
            self.progress(i, arm)
            self.pc.set_enabled(arm != "off")
            return shaketune.ShakeTuneComparison.state(self)

    def start_test(self):
        body = request_body(self.params, [self.chip], self.angular)
        end = time.time() + START_RETRY_S
        while True:
            status, out = self.api.call("POST", "/vibrations", body)
            if status in (200, 201, 202) and out.get("id"):
                return out["id"]
            checks = set(f.get("check") for f in out.get("failures") or []
                         if isinstance(f, dict))
            retry = status in (409, 429) and checks and \
                checks <= set(RETRY_CHECKS)
            if not retry or time.time() > end or self.abort_reason:
                raise WobblescopeError("Wobblescope refused the test (%d): %s"
                                       % (status, failure_text(out)))
            time.sleep(2.0)

    def wait_sealed(self, sid):
        """GET /sessions/<id> answers 404 until the test seals it."""
        limit = max(2.5 * self.one, self.one + 1200.0)
        end = time.time() + limit
        while True:
            if self.abort_reason:
                raise WobblescopeError(self.abort_reason)
            status, out = self.api.call("GET", "/sessions/%s" % sid)
            if status == 200:     # OutcomeKind: Complete / Incomplete / Failed
                outcome = (out.get("summary") or {}).get("outcome")
                return str(outcome or "").lower() or None, out
            if status != 404:
                raise WobblescopeError("Wobblescope session %s: %d %s" % (
                    sid, status, failure_text(out)))
            if time.time() > end:
                raise WobblescopeError(
                    "session %s not finished after %.0f min" % (
                        sid, limit / 60.0))
            time.sleep(POLL_S)

    def work(self):
        runs, error, stopped = [], None, False
        pc = self.pc
        try:
            for i, arm in enumerate(self.order):
                if pc.stop_request:
                    stopped = True
                    self.say("Wobblescope comparison stopped on request "
                             "after %d of %d runs" % (i, len(self.order)))
                    break
                state = self.in_reactor(lambda: self.prepare(i, arm))
                self.say("Wobblescope comparison: run %d/%d, correction %s"
                         % (i + 1, len(self.order),
                            "OFF" if arm == "off" else "ON"))
                rec = dict(arm=arm, state=state,
                           start=time.strftime("%Y-%m-%d %H:%M:%S"))
                t0 = time.time()
                rec["session_id"] = self.start_test()
                outcome, detail = self.wait_sealed(rec["session_id"])
                rec.update(end=time.strftime("%Y-%m-%d %H:%M:%S"),
                           outcome=outcome)
                if i == 0:      # the real duration for the estimate
                    self.one = max(time.time() - t0, 60.0)
                runs.append(rec)
                if outcome != "complete":
                    raise WobblescopeError(
                        "Wobblescope test %s ended %s" % (
                            rec["session_id"], outcome or "without data"))
        except Exception as e:
            error = str(e)
            logging.exception("phase_correction: Wobblescope comparison")
        try:
            self.in_reactor(lambda: self.restore(), 120.0)
        except Exception as e:
            error = error or "restoring the correction state: %s" % e
        report = None
        try:
            report = self.finish(runs, error)
        except Exception as e:
            logging.exception("phase_correction: Wobblescope finish")
            error = error or str(e)
        try:
            self.in_reactor(lambda: self.done(error, stopped, report), 30.0)
        except Exception:
            pc.background = None

    def restore(self):
        self.pc.set_progress()
        mutex = getattr(self.gcode, "get_mutex", None)
        with (mutex() if mutex else _NoLock()):
            if self.pc.is_printing():
                # a print started meanwhile: switching would stop it for
                # a flush; leave the state and say so (this runs in the
                # reactor: say() would wait for the reactor, itself)
                self.gcode.respond_info("phase correction left %s (a print is running); "
                         "it was %s before the comparison" % (
                             "on" if self.pc.enabled else "off",
                             "on" if self.was_enabled else "off"))
                return
            self.pc.set_enabled(self.was_enabled)

    def done(self, error, stopped, report):
        pc = self.pc
        pc.background = None
        pc.last_run = {"mode": "wobblescope",
                       "started": time.strftime(
                           "%Y-%m-%d %H:%M:%S",
                           time.localtime(self.t_start)),
                       "finished": time.strftime("%Y-%m-%d %H:%M:%S"),
                       "ok": error is None, "error": error,
                       "stopped": bool(stopped or pc.stop_request),
                       "report": report, "warnings": []}
        pc.stop_request = False
        if error:
            self.gcode.respond_info("Wobblescope comparison ended with an "
                                    "error: %s" % error)
        else:
            # issue #16: the last line of the run, after the report
            self.gcode.respond_info(
                "Wobblescope comparison finished%s - the printer is free "
                "again%s" % (" (stopped)" if stopped else "",
                             ", report %s" % report if report else ""))

    def finish(self, runs, error):
        """Worker: manifest, downloads, comparison -> report file name."""
        pc = self.pc
        if not runs:
            return None
        os.makedirs(pc.results_dir, exist_ok=True)
        base = os.path.join(pc.results_dir, "wobblescope-%s" % self.session)
        tmpdir = tempfile.mkdtemp(prefix="phase_correction-wobblescope-")
        try:
            for k, r in enumerate(runs):
                if r.get("outcome") != "complete":
                    continue
                path = os.path.join(tmpdir, "%d-%s.zip" % (k, r["arm"]))
                r["bytes"], r["sha256"] = self.api.download(
                    "/sessions/%s/download" % r["session_id"], path)
                r["zip"] = path
                st, out = self.api.call("PATCH", "/sessions/%s"
                                        % r["session_id"], {"pinned": True})
                r["pinned"] = st == 200
            kin = (pc.meta() or {}).get("kinematics") or ""
            period, note = shaketune.compare_period(pc)
            if note:
                self.say(note)
            manifest = {"type": "wobblescope", "session": self.session,
                        # no URL: a report may be shared
                        "wobblescope": {"version": getattr(
                            self, "ws_version", None)},
                        "request": request_body(self.params, [self.chip],
                                                self.angular),
                        "pairs": self.pairs, "warmup": bool(self.warmup),
                        "error": error,
                        "runs": [{k: v for k, v in r.items() if k != "zip"}
                                 for r in runs],
                        "kinematics": kin, "period_mm": period,
                        "meta": pc.meta()}
            tmp = base + ".json.tmp"
            with open(tmp, "w") as fh:
                json.dump(manifest, fh, indent=1)
            os.replace(tmp, base + ".json")
            compared = [r for r in runs if r["arm"] in ("off", "on")
                        and r.get("zip")]
            if not ({"off", "on"} <= set(r["arm"] for r in compared)):
                self.say("manifest %s.json (no OFF/ON pair to compare)"
                         % base)
                return os.path.basename(base + ".json")
            self.say("Wobblescope comparison: sessions downloaded and "
                     "pinned in Wobblescope, comparing ...")
            args = compare_args(runs, base + "-compare", period, self.chip,
                                "", pc.harmonics)
            log = os.path.join(pc.results_dir, "report.log")
            with open(log, "a") as fh:
                proc = subprocess.Popen(args, stdout=subprocess.DEVNULL,
                                        stderr=fh, close_fds=True)
                try:
                    rc = proc.wait(timeout=COMPARE_TIMEOUT_S)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    rc = "timeout"
            if rc != 0:
                self.say("Wobblescope comparison failed (%s), see %s; the "
                         "sessions stay pinned in Wobblescope" % (rc, log))
                return os.path.basename(base + ".json")
            self.say(self.summary_line(base + "-compare.json")
                     + " - %s-compare.txt / .png" % base)
            return os.path.basename(base + "-compare.json")
        finally:
            shutil.rmtree(tmpdir, ignore_errors=True)

    @staticmethod
    def summary_line(path):
        try:
            with open(path) as fh:
                s = json.load(fh).get("summary", {})
        except (OSError, ValueError):
            return "Wobblescope comparison written"
        pct = lambda k: "%+.0f %%" % (100.0 * s[k]["change"]) \
            if isinstance(s.get(k), dict) and \
            s[k].get("change") is not None else "?"
        out = ("Wobblescope comparison: motor harmonics %s, whole-step "
               "energy %s, control %s" % (pct("cruise_harm"), pct("st_both"),
                                          pct("cruise_other")))
        if "xy_harm" in s:
            out += ", pure X/Y harmonics %s" % pct("xy_harm")
        return out
