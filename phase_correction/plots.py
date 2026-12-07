# Background rendering of report PNGs (report.py in its own process)
#
# No numpy here: plot_missing() runs at every start, also on installs
# without numpy.  report.py needs matplotlib; its errors (also a missing
# matplotlib) go to report.log in the results directory, and its last line
# is a one-line reason that status() hands to the web panel.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import importlib
import importlib.util
import logging
import os
import subprocess
import sys

SCRIPT = os.path.join(os.path.dirname(os.path.realpath(__file__)),
                      "report.py")
PLOTTED = ("calibration", "verify")     # report types with a PNG
LOG = "report.log"
LOG_MAX = 256 * 1024
NO_MPL = 3                  # report.py's exit code: matplotlib not usable

_procs = []                 # [(Popen, [report names], log path)]
_last = {"error": None}     # reason of the last failed run, None after OK
_mpl = {}                   # cached matplotlib check


def pip_hint(python=None):
    return "%s install matplotlib" % os.path.join(
        os.path.dirname(python or sys.executable), "pip")


def matplotlib_status(refresh=False):
    """(ok, why): is matplotlib installed in Klipper's Python (report.py
    runs with the same interpreter)?  A find_spec, no import: cheap, but
    a broken install shows up only when report.py runs (NO_MPL)."""
    if refresh or "ok" not in _mpl:
        importlib.invalidate_caches()
        try:
            ok = importlib.util.find_spec("matplotlib") is not None
        except (ImportError, ValueError):
            ok = False
        _mpl["ok"] = ok
        _mpl["why"] = None if ok else (
            "matplotlib is not installed in Klipper's Python (%s); the PNG "
            "graphs are optional. Install it with: %s, then press Draw PNG "
            "(or PHASE_CORRECTION_PLOT)" % (sys.executable, pip_hint()))
    return _mpl["ok"], _mpl["why"]


def _last_line(path):
    try:
        with open(path, "rb") as f:
            f.seek(0, 2)
            f.seek(max(0, f.tell() - 4096))
            lines = [x.strip() for x in f.read().decode(
                "utf-8", "replace").splitlines() if x.strip()]
    except OSError:
        return None
    return lines[-1][:400] if lines else None


def _reap():
    for item in list(_procs):
        proc, names, log_path = item
        code = proc.poll()
        if code is None:
            continue
        _procs.remove(item)
        if code == 0:
            _last["error"] = None
            continue
        _last["error"] = _last_line(log_path) or \
            "report.py ended with code %s" % code
        if code == NO_MPL:
            _mpl["ok"] = False
            _mpl["why"] = _last["error"]


def status():
    """For the web panel: matplotlib usable, why not, which reports are
    being drawn now and the reason of the last failed run."""
    _reap()
    ok, why = matplotlib_status()
    return {"matplotlib": ok, "why": why,
            "drawing": sorted({n for _, names, _ in _procs for n in names}),
            "error": _last["error"]}


MAX_PROCS = 2
THEMES = ("light", "dark")
THEME = "light"             # [phase_correction] plot_theme


def _nice():
    # drawing must not take CPU from klippy on a small host
    try:
        os.nice(10)
    except OSError:
        pass


def _spawn(paths, theme=None):
    """Start report.py for these JSON files.  A Klipper restart kills it
    (same service cgroup); plot_missing() renders those after the next
    start.  Reports being drawn now are skipped (a repeated PLOT or Draw
    PNG starts no second process for them); at most MAX_PROCS run."""
    _reap()
    busy = {n for _, names, _ in _procs for n in names}
    paths = [p for p in paths if os.path.basename(p) not in busy]
    if not paths:
        return True
    if len(_procs) >= MAX_PROCS:
        return False
    log_path = os.path.join(os.path.dirname(paths[0]), LOG)
    try:
        mode = "a" if os.path.getsize(log_path) < LOG_MAX else "w"
    except OSError:
        mode = "w"
    try:
        with open(log_path, mode) as log:
            proc = subprocess.Popen([sys.executable, SCRIPT, "--theme",
                                     theme or THEME] + list(paths),
                                    stdout=subprocess.DEVNULL, stderr=log,
                                    close_fds=True, preexec_fn=_nice)
    except OSError:
        logging.exception("phase_correction: report plot failed")
        return False
    _procs.append((proc, [os.path.basename(p) for p in paths], log_path))
    return True


def _plotted(name):
    return name.endswith(".json") and name.split("-")[0] in PLOTTED


def plot(path):
    """Render the PNG of one report, if its type has one (skipped without
    matplotlib; status() says why)."""
    if _plotted(os.path.basename(path)) and matplotlib_status()[0]:
        _spawn([path])


def recent(results_dir, newest=6):
    """The newest reports with a PNG type (paths), PNG or not."""
    try:
        names = sorted((f for f in os.listdir(results_dir) if _plotted(f)),
                       key=lambda f: f.split("-", 1)[-1])   # by session
    except OSError:
        return []
    return [os.path.join(results_dir, f) for f in names[-newest:]]


def missing(results_dir, newest=6):
    """The newest reports (paths) that have no PNG."""
    try:
        names = sorted((f for f in os.listdir(results_dir) if _plotted(f)),
                       key=lambda f: f.split("-", 1)[-1])   # by session
    except OSError:
        return []
    return [os.path.join(results_dir, f) for f in names[-newest:]
            if not os.path.exists(os.path.join(results_dir, f[:-5] + ".png"))]


def plot_missing(results_dir, newest=6):
    """Render PNGs of the newest reports that have none (one process)."""
    if not matplotlib_status()[0]:
        return []
    todo = missing(results_dir, newest)
    if todo:
        _spawn(todo)
    return todo


def plot_reports(results_dir, names, theme=None):
    """PHASE_CORRECTION_PLOT: (re)draw these reports (bare file names in
    results_dir) now, in theme (None: plot_theme).  Returns the paths
    started; ValueError with the reason otherwise."""
    ok, why = matplotlib_status(refresh=True)
    if not ok:
        raise ValueError(why)
    todo = []
    for n in names:
        if os.path.basename(n) != n or not _plotted(n):
            raise ValueError("%s: not a calibration-*.json or verify-*.json "
                             "file name" % n)
        p = os.path.join(results_dir, n)
        if not os.path.isfile(p):
            raise ValueError("%s: no such report in %s" % (n, results_dir))
        todo.append(p)
    if todo and not _spawn(todo, theme):
        raise ValueError("could not start report.py (%s)" % (
            "%d drawings are running, try again shortly" % MAX_PROCS
            if len(_procs) >= MAX_PROCS else "see klippy.log"))
    return todo
