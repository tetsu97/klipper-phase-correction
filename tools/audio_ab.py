#!/usr/bin/env python3
"""Acoustic ON/OFF test of the phase correction with a measurement microphone.

Runs on the computer the microphone is connected to (PipeWire, e.g. a USB
interface with 48 V phantom power) and drives the printer over Moonraker:
X and Y strokes at a few speeds, correction ON and OFF in random order,
several repeats, one continuous recording.  The result is the change in
A-weighted level (dB(A)) per speed with a 95 % interval over the repeats,
the change at each motor harmonic and the ON/OFF spectra.

  # list the sources, pick the raw one (not a noise filter such as rnnoise)
  tools/audio_ab.py devices
  # dry run: records the same timeline, sends no G-code
  tools/audio_ab.py run --moonraker http://black2.local:7125 --source SRC
  # the real test (moves the toolhead; homed, idle printer, Z >= --min-z)
  tools/audio_ab.py run --moonraker ... --source SRC --cal 12345.txt --go
  # recompute from a saved run
  tools/audio_ab.py analyse audio-20261206-120000

Levels are relative (dBFS) unless --ref-db gives the offset from a 94 dB
calibrator recording; the ON-OFF differences do not need it.  --cal reads
a per-microphone calibration file (frequency, dB columns: Sonarworks TXT,
miniDSP, REW).  Keep the microphone, its position and the interface gain
fixed for the whole run; switch off the interface's 'Air'/presence mode and
any noise suppression; fans off if possible.

Needs numpy and matplotlib (a venv is fine), pw-record (PipeWire).
"""
import argparse
import json
import math
import os
import random
import subprocess
import sys
import time
import urllib.request
import wave

import numpy as np

RATE = 48000
HARMONICS = (1, 2, 4, 8)
OFF_C = "#f47230"     # same colours as the plugin's reports
ON_C = "#257de0"
GUARD_S = 0.3         # trimmed at both ends of a segment
# two-sided 95 % t quantiles, df 1..10
T95 = (12.71, 4.30, 3.18, 2.78, 2.57, 2.45, 2.36, 2.31, 2.26, 2.23)


# -- printer ------------------------------------------------------------------

class Moonraker:
    def __init__(self, url):
        self.url = url.rstrip("/")

    def _req(self, path, data=None, timeout=30):
        body = None if data is None else json.dumps(data).encode()
        req = urllib.request.Request(
            self.url + path, data=body,
            headers={"Content-Type": "application/json"} if body else {})
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.load(r)["result"]

    def query(self, **objs):
        q = "&".join(k if v is None else "%s=%s" % (k, v)
                     for k, v in objs.items())
        return self._req("/printer/objects/query?" + q)["status"]

    def gcode(self, script, timeout=600):
        return self._req("/printer/gcode/script", {"script": script},
                         timeout=timeout)


def printer_setup(mr, args):
    st = mr.query(print_stats="state", toolhead=None, configfile="settings",
                  phase_correction=None)
    if "phase_correction" not in st:
        sys.exit("no [phase_correction] on this printer")
    state = st["print_stats"]["state"]
    if state not in ("standby", "complete", "cancelled"):
        sys.exit("printer is %s - run this on an idle printer" % state)
    th = st["toolhead"]
    if "x" not in th["homed_axes"] or "y" not in th["homed_axes"]:
        sys.exit("home X and Y first")
    if th["position"][2] < args.min_z:
        sys.exit("Z is %.1f mm, below --min-z %.1f: raise the toolhead first"
                 % (th["position"][2], args.min_z))
    cfg = st["configfile"]["settings"]
    sx = cfg.get("stepper_x", {})
    rd = float(sx.get("rotation_distance", 40.))
    fs = int(sx.get("full_steps_per_rotation", 200))
    period = rd / (fs / 4.)
    lo, hi = th["axis_minimum"], th["axis_maximum"]
    cx = args.center[0] if args.center else (lo[0] + hi[0]) / 2.
    cy = args.center[1] if args.center else (lo[1] + hi[1]) / 2.
    half = args.length / 2.
    for c, a, b, n in ((cx, lo[0], hi[0], "X"), (cy, lo[1], hi[1], "Y")):
        if c - half < a + 10 or c + half > b - 10:
            sys.exit("%s stroke %.0f..%.0f leaves the axis range %.0f..%.0f "
                     "(10 mm margin): shorten --length or move --center"
                     % (n, c - half, c + half, a, b))
    accel = float(th.get("max_accel", 3000.))
    return dict(period=period, center=(cx, cy), accel=accel,
                kinematics=cfg.get("printer", {}).get("kinematics", "?"))


def stroke_gcode(axis, v, center, length, n_strokes):
    cx, cy = center
    half = length / 2.
    f = v * 60.
    if axis == "X":
        a, b = ("X%.3f Y%.3f" % (cx - half, cy), "X%.3f Y%.3f" % (cx + half, cy))
    else:
        a, b = ("X%.3f Y%.3f" % (cx, cy - half), "X%.3f Y%.3f" % (cx, cy + half))
    lines = ["G90", "G1 %s F%.0f" % (a, f), "M400"]
    for i in range(n_strokes):
        lines.append("G1 %s F%.0f" % (b if i % 2 == 0 else a, f))
    lines.append("M400")
    return lines


def stroke_time(v, length, accel):
    """Time of one stroke from rest to rest (trapezoid or triangle)."""
    d_acc = v * v / accel
    if d_acc >= length:
        return 2. * math.sqrt(length / accel)
    return length / v + v / accel


# -- recording ----------------------------------------------------------------

def list_sources():
    out = subprocess.run(["pactl", "list", "short", "sources"],
                         capture_output=True, text=True).stdout
    for line in out.splitlines():
        f = line.split("\t")
        if len(f) < 2 or f[1].endswith(".monitor"):
            continue
        note = ""
        if any(k in f[1].lower() for k in ("rnnoise", "effect", "echo",
                                           "filter", "noise")):
            note = "   <- processed (noise filter?): do not measure with it"
        print("%-90s %s%s" % (f[1], " ".join(f[2:4]), note))


class Recorder:
    def __init__(self, source, path):
        self.path = path
        self.proc = subprocess.Popen(
            ["pw-record", "--target", source, "--rate", str(RATE),
             "--channels", "1", "--format", "s32", path],
            stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
        # the clock starts when data arrives (header 44 bytes)
        t_end = time.monotonic() + 10.
        while time.monotonic() < t_end:
            if self.proc.poll() is not None:
                sys.exit("pw-record failed: %s"
                         % self.proc.stderr.read().decode().strip())
            if os.path.exists(path) and os.path.getsize(path) > 4096:
                break
            time.sleep(0.01)
        else:
            self.stop()
            sys.exit("no audio from the source within 10 s")
        self.t0 = time.monotonic() - (os.path.getsize(path) - 44) / (4. * RATE)

    def now(self):
        return time.monotonic() - self.t0

    def stop(self):
        self.proc.terminate()
        try:
            self.proc.wait(5)
        except subprocess.TimeoutExpired:
            self.proc.kill()


def read_wav(path):
    with wave.open(path, "rb") as w:
        if w.getsampwidth() != 4 or w.getnchannels() != 1:
            raise ValueError("expected mono 32-bit PCM")
        n = w.getnframes()
        raw = w.readframes(n)
        rate = w.getframerate()
    if not raw:   # header not finalised (interrupted pw-record)
        with open(path, "rb") as f:
            raw = f.read()[44:]
        raw = raw[:len(raw) // 4 * 4]
    x = np.frombuffer(raw, dtype="<i4").astype(np.float64) / 2.**31
    return x, rate


# -- analysis -----------------------------------------------------------------

def a_weight_db(f):
    f2 = np.maximum(f, 1e-3) ** 2
    ra = (12194.**2 * f2 * f2) / (
        (f2 + 20.6**2) * np.sqrt((f2 + 107.7**2) * (f2 + 737.9**2))
        * (f2 + 12194.**2))
    return 20. * np.log10(ra) + 2.00


def load_cal(path):
    fr, db = [], []
    with open(path, errors="replace") as fh:
        for line in fh:
            parts = line.replace(",", " ").replace(";", " ").split()
            try:
                a, b = float(parts[0]), float(parts[1])
            except (ValueError, IndexError):
                continue
            if a > 0:
                fr.append(a)
                db.append(b)
    if len(fr) < 10:
        sys.exit("%s: no frequency/dB columns found" % path)
    return np.array(fr), np.array(db)


def welch(x, rate, nper=8192):
    if len(x) < nper:
        nper = 1 << int(math.log2(max(len(x), 256)))
    win = np.hanning(nper)
    step = nper // 2
    scale = rate * (win * win).sum()
    acc, k = 0., 0
    for i in range(0, len(x) - nper + 1, step):
        seg = x[i:i + nper]
        seg = (seg - seg.mean()) * win
        acc = acc + np.abs(np.fft.rfft(seg)) ** 2
        k += 1
    psd = 2. * acc / (k * scale)              # one-sided, FS^2/Hz
    return np.fft.rfftfreq(nper, 1. / rate), psd


def ci95(d):
    d = np.asarray(d, float)
    n = len(d)
    if n < 2:
        return float(d.mean()), float("nan")
    t = T95[min(n - 1, len(T95)) - 1]
    return float(d.mean()), float(t * d.std(ddof=1) / math.sqrt(n))


def analyse(run_dir, cal=None, ref_db=None):
    meta = json.load(open(os.path.join(run_dir, "segments.json")))
    x, rate = read_wav(os.path.join(run_dir, "audio.wav"))
    cal = cal or meta.get("cal")
    cal_fn = None
    if cal:
        cf, cd = load_cal(cal)
        cal_fn = lambda f: np.interp(np.log10(np.maximum(f, cf[0])),
                                     np.log10(cf), cd)
    ref = ref_db if ref_db is not None else meta.get("ref_db")
    off_db = ref if ref is not None else 0.
    unit = "dB SPL" if ref is not None else "dBFS"
    period = meta["period"]

    def spectrum(seg):
        a = int((seg["t0"] + GUARD_S) * rate)
        b = int((seg["t1"] - GUARD_S) * rate)
        if b - a < rate // 2:
            return None
        f, p = welch(x[a:b], rate)
        if cal_fn is not None:
            p = p / 10. ** (cal_fn(f) / 10.)
        return f, p

    def level(f, p, weight=True, band=(20., 20000.)):
        m = (f >= band[0]) & (f <= band[1])
        g = 10. ** (a_weight_db(f[m]) / 10.) if weight else 1.
        return 10. * math.log10(max((p[m] * g).sum() * (f[1] - f[0]),
                                    1e-30)) + off_db

    noise = None
    for s in meta["segments"]:
        if s["kind"] == "noise":
            r = spectrum(s)
            if r:
                noise = r
    rows, spectra = [], {}
    for s in meta["segments"]:
        if s["kind"] != "move":
            continue
        r = spectrum(s)
        if r is None:
            continue
        f, p = r
        harm = {}
        for h in HARMONICS:
            fh = h * s["speed"] / period
            m = (f >= fh * 0.97) & (f <= fh * 1.03)
            if fh < 20000 and m.any():
                harm[h] = 10. * math.log10(
                    max(p[m].sum() * (f[1] - f[0]), 1e-30)) + off_db
        rows.append(dict(s, la=level(f, p), lz=level(f, p, weight=False),
                         harm=harm))
        key = (s["axis"], s["speed"], s["state"])
        spectra.setdefault(key, []).append(p)
    if not rows:
        sys.exit("no usable segments")
    nla = level(*noise) if noise else None

    out = []
    for axis in sorted({r["axis"] for r in rows}):
        for v in sorted({r["speed"] for r in rows if r["axis"] == axis}):
            pairs = {}
            for r in rows:
                if r["axis"] == axis and r["speed"] == v:
                    pairs.setdefault(r["rep"], {})[r["state"]] = r
            d_la, d_h, la_on, la_off = [], {}, [], []
            for pr in pairs.values():
                if "on" in pr and "off" in pr:
                    d_la.append(pr["on"]["la"] - pr["off"]["la"])
                    la_on.append(pr["on"]["la"])
                    la_off.append(pr["off"]["la"])
                    for h in HARMONICS:
                        if h in pr["on"]["harm"] and h in pr["off"]["harm"]:
                            d_h.setdefault(h, []).append(
                                pr["on"]["harm"][h] - pr["off"]["harm"][h])
            if not d_la:
                continue
            m, ci = ci95(d_la)
            out.append(dict(axis=axis, speed=v, n=len(d_la),
                            la_off=float(np.mean(la_off)),
                            la_on=float(np.mean(la_on)),
                            d_la=m, d_la_ci=ci,
                            harm={h: ci95(d) for h, d in sorted(d_h.items())}))
    res = dict(unit=unit, noise_la=nla, rows=out, dry=meta.get("dry", False),
               calibrated=bool(cal), period=period)
    json.dump(res, open(os.path.join(run_dir, "result.json"), "w"), indent=1)
    lines = ["Acoustic ON/OFF test%s, %s(A)%s, microphone %s"
             % (" (DRY RUN - no motion)" if res["dry"] else "", unit,
                "" if ref is not None else " (relative)",
                "calibrated" if cal else "uncalibrated")]
    if nla is not None:
        lines.append("background noise %.1f %s(A)" % (nla, unit))
    for o in out:
        snr = "" if nla is None else ", %+.1f dB over background" % (
            min(o["la_on"], o["la_off"]) - nla)
        hs = "  ".join("H%d %+.1f" % (h, m) for h, (m, c) in o["harm"].items())
        lines.append("%s %3.0f mm/s: OFF %.1f -> ON %.1f, change %+.1f dB(A)"
                     " [95 %% +/- %.1f, n=%d]%s   harmonics: %s"
                     % (o["axis"], o["speed"], o["la_off"], o["la_on"],
                        o["d_la"], o["d_la_ci"], o["n"], snr, hs))
    txt = "\n".join(lines)
    open(os.path.join(run_dir, "result.txt"), "w").write(txt + "\n")
    print(txt)
    plot(run_dir, res, spectra, noise, period, off_db, unit, rate)
    return res


def plot(run_dir, res, spectra, noise, period, off_db, unit, rate):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    rows = res["rows"]
    axes_ = sorted({r["axis"] for r in rows})
    speeds = sorted({r["speed"] for r in rows})
    fig = plt.figure(figsize=(12, 4 + 3 * len(speeds)))
    gs = fig.add_gridspec(1 + len(speeds), len(axes_))
    for j, axis in enumerate(axes_):
        ax = fig.add_subplot(gs[0, j])
        rs = [r for r in rows if r["axis"] == axis]
        xs = np.arange(len(rs))
        ci = [0 if math.isnan(r["d_la_ci"]) else r["d_la_ci"] for r in rs]
        unsure = [not math.isnan(r["d_la_ci"]) and abs(r["d_la"]) <= r["d_la_ci"]
                  for r in rs]
        for k, r in enumerate(rs):
            ax.bar(xs[k], r["d_la"], 0.6, yerr=ci[k], capsize=3,
                   color=ON_C, alpha=0.3 if unsure[k] else 1.)
        ax.axhline(0, color="#888", lw=0.8)
        ax.set_xticks(xs)
        ax.set_xticklabels(["%.0f" % r["speed"] for r in rs])
        ax.set_xlabel("%s speed, mm/s" % axis)
        ax.set_ylabel("ON - OFF, dB(A)")
        ax.set_title("%s moves: change in level, 95 %% CI (faded: CI incl. 0)"
                     % axis, fontsize=10)
        ax.grid(axis="y", alpha=0.3)
        for i, v in enumerate(speeds):
            ax2 = fig.add_subplot(gs[1 + i, j])
            for state, c in (("off", OFF_C), ("on", ON_C)):
                ps = spectra.get((axis, v, state))
                if not ps:
                    continue
                f = np.fft.rfftfreq(2 * (len(ps[0]) - 1), 1. / rate)
                p = np.mean(ps, axis=0)
                ax2.semilogx(f[1:], 10 * np.log10(p[1:] + 1e-30) + off_db,
                             color=c, lw=1, label=state.upper())
            if noise is not None:
                ax2.semilogx(noise[0][1:], 10 * np.log10(noise[1][1:] + 1e-30)
                             + off_db, color="#999", lw=0.8, ls="--",
                             label="background")
            for h in HARMONICS:
                fh = h * v / period
                if fh < rate / 2:
                    ax2.axvline(fh, color="#bbb", lw=0.6, ls=":")
                    ax2.text(fh, 0.97, " H%d" % h, fontsize=7, color="#777",
                             transform=ax2.get_xaxis_transform(),
                             ha="left", va="top")
            ax2.set_xlim(20, 20000)
            ax2.set_ylabel("%s/Hz" % unit, fontsize=8)
            ax2.set_title("%s %.0f mm/s spectrum" % (axis, v), fontsize=9)
            ax2.grid(alpha=0.25, which="both")
            if i == 0:
                ax2.legend(fontsize=7, loc="upper right")
            if i == len(speeds) - 1:
                ax2.set_xlabel("frequency, Hz")
    fig.suptitle("Acoustic ON/OFF%s" % (" - DRY RUN" if res["dry"] else ""))
    fig.tight_layout()
    fig.savefig(os.path.join(run_dir, "result.png"), dpi=110)


# -- run ----------------------------------------------------------------------

def run(args):
    mr = Moonraker(args.moonraker) if args.moonraker else None
    dry = not args.go
    if dry:
        setup = dict(period=args.period, center=(0., 0.), accel=3000.,
                     kinematics="?")
        if mr:
            try:
                setup = printer_setup(mr, args)
            except SystemExit as e:
                print("printer check (dry run, ignored): %s" % e)
            except OSError as e:
                print("printer not reachable (dry run): %s" % e)
    else:
        if not mr:
            sys.exit("--go needs --moonraker")
        setup = printer_setup(mr, args)
    if args.cal:
        load_cal(args.cal)          # fail early on a bad file
    run_dir = args.out or time.strftime("audio-%Y%m%d-%H%M%S")
    os.makedirs(run_dir, exist_ok=True)
    rng = random.Random(args.seed)
    plan = []
    for rep in range(args.repeats):
        cells = [(a, v) for a in args.axes for v in args.speeds]
        rng.shuffle(cells)
        for a, v in cells:
            states = ["on", "off"]
            rng.shuffle(states)
            for s in states:
                plan.append((rep, a, v, s))
    total = sum(args.seconds + 1.5 for _ in plan) + args.noise_s
    print("%s: %d segments (%s, speeds %s, %d repeats), about %.0f min%s"
          % (run_dir, len(plan), "/".join(args.axes),
             ",".join("%g" % v for v in args.speeds), args.repeats, total / 60.,
             " - DRY RUN, no G-code is sent" if dry else ""))
    meta = dict(period=setup["period"], center=setup["center"],
                accel=setup["accel"], length=args.length, cal=args.cal,
                ref_db=args.ref_db, dry=dry, source=args.source,
                moonraker=args.moonraker, segments=[])
    state_gcode = {"on": args.on_gcode.replace("|", "\n"),
                   "off": args.off_gcode.replace("|", "\n")}
    meta.update(on_gcode=state_gcode["on"], off_gcode=state_gcode["off"],
                accel_chip=args.accel_chip, label=args.label)
    rec = Recorder(args.source, os.path.join(run_dir, "audio.wav"))
    try:
        t = rec.now()
        time.sleep(args.noise_s)
        meta["segments"].append(dict(kind="noise", t0=t, t1=rec.now()))
        for i, (rep, axis, v, state) in enumerate(plan):
            t_one = stroke_time(v, args.length, setup["accel"])
            n = max(2, int(math.ceil(args.seconds / t_one)))
            lines = stroke_gcode(axis, v, setup["center"], args.length, n)
            if dry:
                time.sleep(0.5)
                t_send = rec.now()
                time.sleep(n * t_one)
            else:
                mr.gcode(state_gcode[state])
                mr.gcode("\n".join(lines[:3]))      # to the stroke start
                if args.accel_chip:
                    mr.gcode("ACCELEROMETER_MEASURE CHIP=%s" % args.accel_chip)
                t_send = rec.now()
                mr.gcode("\n".join(lines[3:]))
            t_done = rec.now()
            seg = dict(kind="move", rep=rep, axis=axis, speed=v, state=state,
                       strokes=n)
            if args.accel_chip and not dry:
                seg["accel"] = "seg%03d" % i
                mr.gcode("ACCELEROMETER_MEASURE CHIP=%s NAME=%s"
                         % (args.accel_chip, seg["accel"]))
            t_start = max(t_send, t_done - n * t_one)
            seg.update(t0=t_start, t1=t_done)
            meta["segments"].append(seg)
            print("  [%d/%d] %s %g mm/s %s, %d strokes, %.1f s"
                  % (i + 1, len(plan), axis, v, state.upper(), n,
                     t_done - t_start))
            json.dump(meta, open(os.path.join(run_dir, "segments.json"), "w"),
                      indent=1)
    finally:
        rec.stop()
        json.dump(meta, open(os.path.join(run_dir, "segments.json"), "w"),
                  indent=1)
        if not dry and mr:
            # leave the printer as the user had it: correction enabled
            try:
                mr.gcode(args.end_gcode.replace("|", "\n"))
            except OSError:
                pass
    analyse(run_dir, args.cal, args.ref_db)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("devices", help="list PipeWire sources")
    r = sub.add_parser("run", help="record (and with --go: move) the test")
    r.add_argument("--moonraker", help="e.g. http://black2.local:7125")
    r.add_argument("--source", required=True, help="PipeWire source name")
    r.add_argument("--go", action="store_true",
                   help="really move the printer (otherwise a dry run)")
    r.add_argument("--speeds", default="40,64,100,150",
                   type=lambda s: [float(x) for x in s.split(",")])
    r.add_argument("--axes", default="X,Y",
                   type=lambda s: [a.strip().upper() for a in s.split(",")])
    r.add_argument("--repeats", type=int, default=5)
    r.add_argument("--seconds", type=float, default=6.,
                   help="motion per segment")
    r.add_argument("--length", type=float, default=120., help="stroke, mm")
    r.add_argument("--center", type=lambda s: [float(x) for x in s.split(",")],
                   help="X,Y of the stroke centre (default: bed centre)")
    r.add_argument("--min-z", type=float, default=5.)
    r.add_argument("--noise-s", type=float, default=8.,
                   help="background noise recording before the moves")
    r.add_argument("--period", type=float, default=0.8,
                   help="electrical period, mm (dry run without printer)")
    r.add_argument("--cal", help="microphone calibration file")
    r.add_argument("--ref-db", type=float,
                   help="dB SPL = dBFS + this (from a calibrator)")
    r.add_argument("--on-gcode", default="PHASE_CORRECTION_ENABLE",
                   help="G-code before an ON segment ('|' = new line)")
    r.add_argument("--off-gcode", default="PHASE_CORRECTION_DISABLE",
                   help="G-code before an OFF segment ('|' = new line)")
    r.add_argument("--end-gcode", default="PHASE_CORRECTION_ENABLE",
                   help="G-code at the end, also after an error")
    r.add_argument("--accel-chip",
                   help="also record this accelerometer per segment "
                        "(ACCELEROMETER_MEASURE CHIP=..., files in /tmp)")
    r.add_argument("--label", help="free text kept in segments.json")
    r.add_argument("--seed", type=int)
    r.add_argument("--out", help="output directory")
    a = sub.add_parser("analyse", help="recompute a saved run")
    a.add_argument("dir")
    a.add_argument("--cal")
    a.add_argument("--ref-db", type=float)
    args = ap.parse_args()
    if args.cmd == "devices":
        list_sources()
    elif args.cmd == "run":
        run(args)
    else:
        analyse(args.dir, args.cal, args.ref_db)


if __name__ == "__main__":
    main()
