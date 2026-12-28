#!/usr/bin/env python3
"""OFF/ON comparison of Shake&Tune vibrations profiles on ONE scale.

Started by PHASE_CORRECTION_SHAKETUNE after its runs (docs/shaketune.md),
or by hand on the recordings.  Standalone script: no klippy, numpy only
(matplotlib for the PNG).  Checked on synthetic recordings and on black2
OFF,ON,ON,OFF (5. 12. 2026), where its Motor A/B curves match Shake&Tune's
own PNG of each file.

Input: the raw recordings Shake&Tune v6 keeps with `keep_raw_data: True`
(`vibrationsprofile_<date>_<time>.stdata`, zstd-compressed JSON lines), each
labelled with the correction state it was recorded in, in recording order:

    shaketune_compare.py off:run1.stdata on:run2.stdata on:run3.stdata off:run4.stdata

The i-th "off" file is paired with the i-th "on" file.

Wobblescope (github.com/mjonuschat/wobblescope) vibrations sessions work
the same way: a session directory (with its meta.json) or the session
download (.zip) per run, never mixed with .stdata files:

    shaketune_compare.py off:sessA.zip on:sessB.zip on:sessC.zip off:sessD.zip

The kinematics, speeds and stroke timing come from each session's
meta.json (all runs must share them).  A session measured at more angles
(Wobblescope's "angular resolution") also gets the directions where both
motors run together, e.g. pure X and Y on CoreXY: those are summarised
separately.  `--chip` picks the accelerometer when a session has several.

What it computes, per file, motor direction and speed:
  1. Shake&Tune's own number: Klipper's Welch PSD of the whole recording
     (ramps and turnarounds included), X+Y+Z, integrated 0..max_freq.  The
     functions marked "port" follow klippy/extras/shaper_calibrate.py and
     Shake&Tune's vibrations_computation.py / common_func.py (both GPLv3).
  2. A split of the constant-speed part only, three parts:
     - the corrected harmonics: a narrow band around h*v_motor/period for
       the calibrated orders (what phase correction targets; the broadband
       floor under each line, taken from its flanks, is subtracted);
     - the other motor orders: every order 1..16 and a guard of GUARD line
       widths around each (H3, H6 ... and the skirts of the lines; the
       correction changes these too, so they are not a control);
     - the control: everything farther from every motor order.  This is
       vibration that has nothing to do with the motor; it should NOT
       change.  (On black2, 5. 12. 2026, lumping the other orders into the
       control made it drop 20 %; far from every order it moved +2 %.)
  3. The same split as displacement (acceleration / (2 pi f)^2).

Output: <out>.txt (summary), <out>.json (all curves), <out>.png (overlay,
needs matplotlib; skipped without it).

    shaketune_compare.py --estimate [--max-speed 200 --increment 2 ...]

prints how long one CREATE_VIBRATIONS_PROFILE takes for those parameters.

Needs numpy; zstandard or the `zstd` command to read .stdata.
This file may be distributed under the terms of the GNU GPLv3 license.
"""
import argparse
import io
import json
import math
import os
import re
import struct
import subprocess
import sys
import tempfile
import threading
import zipfile

import numpy as np

MIN_SPEED = 2.0          # Shake&Tune default
F_LO = 5.0               # Hz, lower edge of the constant-speed analysis
CRUISE_MARGIN = 0.03     # s cut from both ends of a cruise (shaper smear)
MIN_CRUISE = 0.10        # s, shorter cruises are not analysed
ORDERS = 16              # motor orders kept out of the control
GUARD = 3.0              # control starts this many line widths from them
T95 = {1: 12.71, 2: 4.30, 3: 3.18, 4: 2.78, 5: 2.57, 6: 2.45, 7: 2.36,
       8: 2.31, 9: 2.26}
_trapz = getattr(np, "trapezoid", None) or np.trapz


# ---------------------------------------------------------------- loading
def read_stdata(path):
    """Yield (name, samples[n,4]) from a .stdata (or plain JSON-lines) file."""
    with open(path, "rb") as fh:
        magic = fh.read(4)
    if magic == b"\x28\xb5\x2f\xfd":
        try:
            import zstandard
            raw = open(path, "rb")
            stream = io.TextIOWrapper(
                zstandard.ZstdDecompressor().stream_reader(raw), "utf-8")
        except ImportError:
            proc = subprocess.Popen(["zstd", "-dc", path],
                                    stdout=subprocess.PIPE)
            stream = io.TextIOWrapper(proc.stdout, "utf-8")
    else:
        stream = open(path, encoding="utf-8")
    for line in stream:
        if line.strip():
            m = json.loads(line)
            yield m["name"], np.asarray(m["samples"], dtype=float)


def angle_speed(name):
    # Shake&Tune's own regex drops the decimals; keep them here.
    m = re.search(r"an(\d+)_(\d+)sp(\d+)_(\d+)", name)
    if not m:
        raise ValueError("not a vibrations-profile measurement: %r" % name)
    return (float("%s.%s" % m.group(1, 2)), float("%s.%s" % m.group(3, 4)))


# ------------------------------------------------- Wobblescope sessions
WS_FORMATS = (1, 2, 3)   # meta.json format_version this reader knows
WS_PAUSE = 0.3           # s after the last stroke of every step


def is_wobblescope(path):
    return (os.path.isdir(path) or path.lower().endswith(".zip")
            or os.path.basename(path) == "meta.json")


# a sample file of one Wobblescope step is a few MB; more than this is not
# a sample file (a corrupt or hostile download), not worth the memory
MAX_UNPACKED = 256 << 20


def zstd_decompress(raw, limit=MAX_UNPACKED):
    try:
        import zstandard
        out = zstandard.ZstdDecompressor().stream_reader(
            io.BytesIO(raw)).read(limit + 1)
    except ImportError:
        # from a file, the output read up to the limit: a small hostile
        # frame must not unpack into the host's memory
        with tempfile.NamedTemporaryFile(suffix=".zst") as f:
            f.write(raw)
            f.flush()
            proc = subprocess.Popen(["zstd", "-dc", f.name],
                                    stdin=subprocess.DEVNULL,
                                    stdout=subprocess.PIPE)
            timer = threading.Timer(120.0, proc.kill)
            timer.start()
            try:
                out = proc.stdout.read(limit + 1)
                if len(out) > limit:
                    proc.kill()          # more is not read: stop it
                rc = proc.wait()
            finally:
                timer.cancel()
                if proc.poll() is None:
                    proc.kill()
                    proc.wait()
                proc.stdout.close()
        if len(out) <= limit and rc:
            raise ValueError("zstd failed or timed out (exit %d)" % rc)
    if len(out) > limit:
        raise ValueError("sample file larger than %d MB unpacked"
                         % (limit >> 20))
    return out


def ws_samples(raw):
    """Wobblescope sample file: one zstd frame around b"WSSAMPLE", u32
    version, u64 count n, then the columns t, x, y, z as n f64 each (all
    little-endian).  Returns samples[n, 4]."""
    buf = zstd_decompress(raw)
    if buf[:8] != b"WSSAMPLE":
        raise ValueError("not a Wobblescope sample file")
    n = struct.unpack_from("<Q", buf, 12)[0]
    if len(buf) < 20 + 32 * n:
        raise ValueError("Wobblescope sample file truncated")
    cols = np.frombuffer(buf, dtype="<f8", count=4 * n, offset=20)
    return cols.reshape(4, n).T.astype(float)


def ws_open(path):
    """(meta, read(name) -> bytes) of a session directory, its meta.json
    or its download (.zip)."""
    if path.lower().endswith(".zip"):
        zf = zipfile.ZipFile(path)
        names = {os.path.basename(n): n for n in zf.namelist()}
        if "meta.json" not in names:
            raise ValueError("%s: no meta.json in the zip" % path)
        for info in zf.infolist():
            if info.file_size > MAX_UNPACKED:
                raise ValueError("%s: %s is larger than %d MB unpacked"
                                 % (path, info.filename, MAX_UNPACKED >> 20))
        meta = json.loads(zf.read(names["meta.json"]))
        return meta, lambda name: zf.read(names[name])
    d = os.path.dirname(path) if os.path.basename(path) == "meta.json" \
        else path
    with open(os.path.join(d, "meta.json"), encoding="utf-8") as fh:
        meta = json.load(fh)

    def read(name):
        if os.path.basename(name) != name:
            raise ValueError("bad sample file name %r" % name)
        with open(os.path.join(d, name), "rb") as fh:
            return fh.read()
    return meta, read


def ws_pair_angles(kinematics):
    if kinematics in ("corexy", "limited_corexy"):
        return [45.0, 135.0]
    if kinematics in ("cartesian", "limited_cartesian", "corexz",
                      "limited_corexz"):
        return [0.0, 90.0]
    raise ValueError("Wobblescope session with kinematics %r: not supported"
                     % kinematics)


def ws_profile(run, speed, stroke_mm):
    """port: wobblescope session/src/moves.rs VibrationsRun::move_profile_for
    -> (moves, ramp s, cruise s)."""
    actual = min(speed, run.get("max_velocity") or float("inf"))
    mult = 1.0 if speed >= 100 else 0.2 + 0.8 * speed / 100.0
    length = stroke_mm if stroke_mm else run["size"] * mult
    ramp_d = actual * actual / run["accel"]
    if ramp_d < length:
        ramp, cruise = actual / run["accel"], (length - ramp_d) / actual
    else:
        ramp, cruise = math.sqrt(length / run["accel"]), 0.0
    reps = 1 if speed < 150 else (2 if speed < 250 else 3)
    return 2 * reps, ramp, cruise


def ws_cruise_ranges(t, profile):
    """port: wobblescope core/src/vibrations/cruise.rs
    constant_speed_stretches (strokes laid out backwards from the pause at
    the end of the step), then trimmed by CRUISE_MARGIN like the
    Shake&Tune path."""
    moves, ramp, cruise = profile
    out = []
    if cruise - 2 * CRUISE_MARGIN < MIN_CRUISE or len(t) < 2:
        return out
    rate = (len(t) - 1) / (t[-1] - t[0])
    end = len(t) - WS_PAUSE * rate
    stroke = (2 * ramp + cruise) * rate
    for i in range(moves):
        c_end = end - (moves - 1 - i) * stroke - ramp * rate
        i0 = int(round(c_end - (cruise - CRUISE_MARGIN) * rate))
        i1 = int(round(c_end - CRUISE_MARGIN * rate))
        if i0 >= 0 and i1 <= len(t) and i1 - i0 > 16:
            out.append((i0, i1))
    return out


def read_wobblescope(path, chip=None):
    """Session settings and the steps of one chip:
    (settings, [(angle, speed, samples[n,4], profile)])."""
    meta, read = ws_open(path)
    ver = meta.get("format_version")
    if ver not in WS_FORMATS:
        raise ValueError("%s: Wobblescope session format %r is not supported "
                         "(known: %s); update phase_correction"
                         % (path, ver, WS_FORMATS))
    run = meta.get("vibrations_run")
    if not run:
        raise ValueError("%s: not a Wobblescope vibrations session" % path)
    chips = [c["name"] for c in meta.get("chips", [])]
    if not chips:
        raise ValueError("%s: no accelerometer in the session" % path)
    if chip is None:
        chip = chips[0]
    if chip not in chips:
        raise ValueError("%s: no chip %r (has: %s)" % (path, chip,
                                                       ", ".join(chips)))
    ci = chips.index(chip)
    pair = ws_pair_angles(run["kinematics"])
    steps = []
    for k, seg in enumerate(meta.get("segments", [])):
        if run.get("angular_step"):
            ax = seg.get("axis")
            if not (isinstance(ax, dict) and "Angle" in ax):
                raise ValueError("%s: segment %d is not at a bed angle"
                                 % (path, k))
            angle = ax["Angle"] / 1000.0
        elif k < len(pair):
            angle = pair[k]
        else:
            break
        f = next((f for f in seg.get("files", []) if f["chip"] == ci), None)
        if f is None or not seg.get("steps"):
            continue
        data = ws_samples(read(f["sample_file"]))
        t = data[:, 0]
        for st in seg["steps"]:
            w = st["window"]
            i0, i1 = np.searchsorted(t, [w["start"], w["end"]])
            steps.append((angle, float(st["speed"]), data[i0:i1],
                          ws_profile(run, st["speed"], st.get("stroke_mm"))))
    keys = ("kinematics", "size", "accel", "min_speed", "max_speed",
            "speed_increment", "max_velocity", "angular_step")
    settings = {k: run.get(k) for k in keys}
    settings["chip"] = chip
    return settings, steps


def motor_ratios(angle, kinematics):
    """Motor speed / toolhead speed of each motor that moves at `angle`
    (degrees in the XY plane), duplicates merged."""
    c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
    if kinematics in ("corexy", "limited_corexy"):
        r = [abs(c + s), abs(c - s)]
    else:
        r = [abs(c), abs(s)]
    out = []
    for x in r:
        if x > 1e-6 and not any(abs(x - y) < 1e-9 for y in out):
            out.append(x)
    return out


# ------------------------------------------------- Shake&Tune's own energy
def klipper_psd_sum(data):
    """port: ShaperCalibrate.calc_freq_response / _psd (Welch, Kaiser 6,
    0.5 s windows rounded up to 2^n, half overlap), summed over X, Y, Z."""
    n = data.shape[0]
    fs = n / (data[-1, 0] - data[0, 0])
    nfft = 1 << int(fs * 0.5 - 1).bit_length()
    if n <= nfft:
        return None, None
    window = np.kaiser(nfft, 6.0)
    scale = 1.0 / (window ** 2).sum()
    step = nfft - nfft // 2
    count = (n - nfft // 2) // step
    total = 0.0
    for axis in (1, 2, 3):
        x = np.stack([data[i * step:i * step + nfft, axis]
                      for i in range(count)], axis=1)
        x = window[:, None] * (x - x.mean(axis=0))
        r = np.fft.rfft(x, n=nfft, axis=0)
        r = (np.conjugate(r) * r).real * (scale / fs)
        r[1:-1, :] *= 2.0
        total = total + r.mean(axis=-1)
    return np.fft.rfftfreq(nfft, 1.0 / fs), total


def st_energy(data, max_freq):
    f, psd = klipper_psd_sum(data)
    if f is None:
        return float("nan")
    sel = f <= max_freq
    return float(_trapz(psd[sel], f[sel]))


# ------------------------------------------------------ move timing model
def n_strokes(speed):
    return 2 * (1 if speed < 150 else (2 if speed < 250 else 3))


def stroke_times(speed, size, accel):
    """(ramp s, cruise s) of one stroke of CREATE_VIBRATIONS_PROFILE."""
    mult = 1.0 if speed >= 100 else 0.2 + 0.8 * speed / 100.0
    length = size * mult
    t_r = speed / accel
    d_r = 0.5 * speed * t_r
    if 2 * d_r >= length:
        return math.sqrt(length / accel), 0.0
    return t_r, (length - 2 * d_r) / speed


def cruise_ranges(t, speed, size, accel):
    """Sample ranges of the constant-speed stretches, laid out backwards
    from the end of the recording (it ends with the last move).  Also
    returns measured minus modelled duration of the whole recording."""
    t_r, t_c = stroke_times(speed, size, accel)
    n = n_strokes(speed)
    one = 2 * t_r + t_c
    mismatch = (t[-1] - t[0]) - n * one
    out = []
    if t_c - 2 * CRUISE_MARGIN >= MIN_CRUISE:
        for k in range(n):
            end = t[-1] - k * one - t_r - CRUISE_MARGIN
            start = end - t_c + 2 * CRUISE_MARGIN
            i0, i1 = np.searchsorted(t, [start, end])
            if i0 >= 0 and i1 - i0 > 16 and start >= t[0]:
                out.append((int(i0), int(i1)))
    return out, mismatch


def blackman_harris(n):
    """4-term window, side lobes below -90 dB: a strong harmonic line must
    not leak into the "everything else" band.  Main lobe +-4 bins."""
    k = 2 * np.pi * np.arange(n) / max(n - 1, 1)
    return (0.35875 - 0.48829 * np.cos(k) + 0.14128 * np.cos(2 * k)
            - 0.01168 * np.cos(3 * k))


def cruise_split(data, speed, ratios, period, harmonics, max_freq,
                 size, accel, ranges=None):
    """Energy [(mm/s^2)^2] and squared displacement [mm^2] of the cruise
    parts, total and within the motor-harmonic band.  `ratios`: motor
    speed / toolhead speed of each moving motor; `ranges`: the cruise
    sample ranges when known (Wobblescope), else the Shake&Tune model."""
    t = data[:, 0]
    if ranges is None:
        ranges, mismatch = cruise_ranges(t, speed, size, accel)
    else:
        mismatch = 0.0
    res = dict(e_tot=np.nan, e_harm=np.nan, d_tot=np.nan, d_harm=np.nan,
               e_far=np.nan, d_far=np.nan,
               mismatch=mismatch, cruises=len(ranges))
    if not ranges:
        return res
    fs = (len(t) - 1) / (t[-1] - t[0])
    acc = {k: 0.0 for k in ("e_tot", "e_harm", "d_tot", "d_harm", "e_far",
                            "d_far")}
    for i0, i1 in ranges:
        n = i1 - i0
        w = blackman_harris(n)
        f = np.fft.rfftfreq(n, 1.0 / fs)
        df = fs / n
        psd = 0.0
        for axis in (1, 2, 3):
            x = data[i0:i1, axis]
            x = x - np.polyval(np.polyfit(np.arange(n), x, 1), np.arange(n))
            r = np.fft.rfft(x * w)
            psd = psd + 2.0 * (r.real ** 2 + r.imag ** 2) / (fs * (w ** 2).sum())
        band = (f >= F_LO) & (f <= max_freq)
        with np.errstate(divide="ignore"):
            to_disp = np.where(f > 0, (2 * np.pi * f) ** -4.0, 0.0)
        acc["e_tot"] += psd[band].sum() * df
        acc["d_tot"] += (psd * to_disp)[band].sum() * df
        near = np.zeros(len(f), bool)
        for ratio in ratios:
            fe = speed * ratio / period
            for h in range(1, ORDERS + 1):
                fh = h * fe
                near |= np.abs(f - fh) <= GUARD * max(4.5 * df, 0.015 * fh)
        far = band & ~near
        acc["e_far"] += psd[far].sum() * df
        acc["d_far"] += (psd * to_disp)[far].sum() * df
        taken = np.zeros(len(f), bool)   # a bin counts for one line only
        for ratio in ratios:
            for h in harmonics:
                fh = h * speed * ratio / period
                if not F_LO <= fh <= max_freq:
                    continue
                bw = max(4.5 * df, 0.015 * fh)
                off = np.abs(f - fh)
                line = (off <= bw) & band & ~taken
                taken |= line
                # broadband floor under the line, from the flanks
                flank = (off > bw) & (off <= 3 * bw) & band
                floor = np.median(psd[flank]) if flank.any() else 0.0
                for key, wgt in (("e_harm", 1.0), ("d_harm", to_disp)):
                    val = ((psd - floor) * wgt)[line].sum() * df
                    acc[key] += max(val, 0.0)
    for k in acc:
        res[k] = acc[k] / len(ranges)
    return res


# --------------------------------- Shake&Tune's derived curves (ports)
def global_curves(speeds, e_a, e_b, kinematics):
    """port: _compute_dir_speed_spectrogram + _compute_speed_powers.
    Returns the 6x finer speed grid, min/max over directions, the raw
    variance over directions and the smoothing helper."""
    speeds = np.asarray(speeds, float)
    grid = np.linspace(speeds.min(), speeds.max(), len(speeds) * 6)
    ang = np.deg2rad(np.linspace(0, 360, 720))

    def interp(e, s):               # linear, extrapolating below the range
        idx = np.clip(np.searchsorted(speeds, s, side="left"), 1,
                      len(speeds) - 1)
        lo, hi = speeds[idx - 1], speeds[idx]
        return e[idx - 1] + (s - lo) * (e[idx] - e[idx - 1]) / (hi - lo)

    c, s = np.cos(ang)[:, None], np.sin(ang)[:, None]
    if kinematics == "corexy":
        s1 = np.abs(grid[None, :] * (c + s) / math.sqrt(2))
        s2 = np.abs(grid[None, :] * (c - s) / math.sqrt(2))
    else:
        s1, s2 = np.abs(grid[None, :] * c), np.abs(grid[None, :] * s)
    spec = interp(np.asarray(e_a), s1) + interp(np.asarray(e_b), s2)

    def smooth(v, width=15):
        pad = np.pad(v, (width // 2,), mode="edge")
        return np.convolve(pad, np.ones(width) / width, mode="valid")

    return grid, spec.min(axis=0), spec.max(axis=0), spec.var(axis=0), smooth


def detect_peaks(data, threshold, rel=0.04, window=10, vicinity=10):
    """port: common_func.detect_peaks."""
    sm = np.convolve(data, np.ones(window) / window, mode="valid")
    sm = np.concatenate(([np.mean(data[:window])] * (window // 2), sm))
    pk = np.where((sm[:-2] < sm[1:-1]) & (sm[1:-1] > sm[2:]))[0] + 1
    pk = pk[sm[pk] > threshold]
    out = []
    for p in pk:
        lo, hi = max(0, p - vicinity), min(len(sm), p + vicinity + 1)
        if sm[p] - sm[lo:hi].min() > rel * sm[p]:
            seg = data[max(0, p - vicinity):min(len(data), p + vicinity + 1)]
            out.append(int(p + np.argmax(seg) - vicinity))
    return out


# ------------------------------------------------------------- statistics
def common_finite(curves, keep):
    """Cells (speeds) kept and finite in every run's curve: sums over runs
    must cover the same cells, a NaN read as 0 in one run is a fake
    change (audit #21)."""
    ok = np.array(keep, bool).copy()
    for v in curves:
        ok &= np.isfinite(v)
    return ok


def paired_change(off, on):
    """Geometric mean of the paired ON/OFF ratios, with a 95 % CI over the
    pairs (None with a single pair) and the single-pair values."""
    lr = np.log(np.asarray(on, float) / np.asarray(off, float))
    lr = lr[np.isfinite(lr)]
    if not len(lr):
        return None
    mean = float(lr.mean())
    ci = None
    if len(lr) > 1:
        half = T95.get(len(lr) - 1, 2.0) * lr.std(ddof=1) / math.sqrt(len(lr))
        ci = [math.exp(mean - half) - 1, math.exp(mean + half) - 1]
    return dict(change=math.exp(mean) - 1, ci=ci, n=int(len(lr)),
                pairs=[float(math.exp(x) - 1) for x in lr])


def pct(x):
    return "n/a" if x is None or not np.isfinite(x) else "%+.0f %%" % (100 * x)


def amp(c):
    """An energy change as the equivalent amplitude change (square root):
    -96 % energy is -80 % amplitude."""
    return pct(math.sqrt(1 + c["change"]) - 1) if c else "n/a"


def fmt_change(c):
    if c is None:
        return "n/a"
    txt = pct(c["change"])
    if c["ci"]:
        txt += " (95 %% CI %s ... %s, %d pairs)" % (
            pct(c["ci"][0]), pct(c["ci"][1]), c["n"])
    else:
        txt += " (ONE pair: no uncertainty estimate)"
    return txt


# ------------------------------------------------------------------- main
def analyse_file(path, args):
    """{(angle, speed): row} and, for a Wobblescope session, its settings."""
    rows = {}
    if is_wobblescope(path):
        settings, steps = read_wobblescope(path, args.chip)
        kin = settings["kinematics"]
        for angle, speed, data, profile in steps:
            if data.ndim != 2 or len(data) < 64:
                continue
            r = cruise_split(data, speed, motor_ratios(angle, kin),
                             args.period, args.harmonics, args.max_freq,
                             args.size, args.accel,
                             ranges=ws_cruise_ranges(data[:, 0], profile))
            r["st"] = st_energy(data, args.max_freq)
            rows[(angle, speed)] = r
        return rows, settings
    for name, data in read_stdata(path):
        if data.ndim != 2 or len(data) < 64:
            continue
        angle, speed = angle_speed(name)
        r = cruise_split(data, speed, motor_ratios(angle, args.kinematics),
                         args.period, args.harmonics, args.max_freq,
                         args.size, args.accel)
        r["st"] = st_energy(data, args.max_freq)
        rows[(angle, speed)] = r
    return rows, None


def estimate(args):
    speeds = np.arange(args.min_speed, args.max_speed + 1e-9, args.increment)
    speeds = speeds[:int((args.max_speed - args.min_speed) / args.increment + 1)]
    motion = 0.0
    short = []
    for s in speeds:
        t_r, t_c = stroke_times(s, args.size, args.accel)
        motion += n_strokes(s) * (2 * t_r + t_c)
        nfft_s = 2048 / 3200.0
        if t_c < nfft_s:
            short.append(s)
    per_angle = motion + len(speeds) * 0.3
    lo, hi = 2 * (per_angle + len(speeds) * 0.3), 2 * (per_angle + len(speeds) * 1.5)
    print("%d speeds x 2 directions (%g..%g mm/s, step %g)" % (
        len(speeds), speeds[0], speeds[-1], args.increment))
    print("recorded motion: %.1f min, with the 0.3 s dwells: %.1f min" % (
        2 * motion / 60, 2 * per_angle / 60))
    print("with 0.3..1.5 s of per-speed overhead (travel, sample retrieval, "
          "writing; a guess): %.0f..%.0f min, plus Shake&Tune's graph "
          "generation" % (lo / 60, hi / 60))
    if short:
        print("constant-speed stretch shorter than one 0.64 s analysis window "
              "(3200 Hz chip) from %g mm/s up" % short[0])
    t_r, t_c = stroke_times(speeds[-1], args.size, args.accel)
    print("at %g mm/s: cruise %.2f s of a %.2f s stroke (%.0f %%)" % (
        speeds[-1], t_c, 2 * t_r + t_c, 100 * t_c / (2 * t_r + t_c)))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("files", nargs="*", help="off:FILE / on:FILE, in "
                    "recording order")
    ap.add_argument("--out", default="st-offon")
    ap.add_argument("--size", type=float, default=100.0)
    ap.add_argument("--accel", type=float, default=3000.0)
    ap.add_argument("--min-speed", type=float, default=MIN_SPEED)
    ap.add_argument("--max-speed", type=float, default=200.0)
    ap.add_argument("--increment", type=float, default=2.0)
    ap.add_argument("--max-freq", type=float, default=1000.0)
    ap.add_argument("--period", type=float, default=0.8,
                    help="electrical period in mm of belt (rotation_distance"
                    " / 50 for a 1.8 deg motor)")
    ap.add_argument("--kinematics", default="corexy",
                    choices=("corexy", "cartesian"))
    ap.add_argument("--harmonics", default="1,2,4,8",
                    type=lambda s: [int(x) for x in s.split(",")])
    ap.add_argument("--corrected-max", type=float, default=None,
                    help="toolhead speed up to which the correction is fully"
                    " applied; the summary is restricted to it")
    ap.add_argument("--title", default="")
    ap.add_argument("--chip", default=None,
                    help="Wobblescope: the accelerometer (Klipper section "
                    "name, e.g. 'adxl345'); default the session's first")
    ap.add_argument("--estimate", action="store_true")
    args = ap.parse_args()
    if args.estimate:
        if (not all(math.isfinite(x) for x in (args.min_speed, args.max_speed,
                                               args.increment))
                or args.min_speed < 1 or args.increment < 1
                or not 1 <= (args.max_speed-args.min_speed)/args.increment < 300):
            ap.error("expected 2..300 speeds, min-speed and increment >= 1")
        return estimate(args)
    runs = []
    for item in args.files:
        arm, _, path = item.partition(":")
        if arm not in ("off", "on") or not path:
            ap.error("files must be given as off:FILE or on:FILE")
        runs.append((arm, path))
    arms = [a for a, _ in runs]
    if "off" not in arms or "on" not in arms:
        ap.error("need at least one off: and one on: file")
    ws = [is_wobblescope(p) for _, p in runs]
    if any(ws) and not all(ws):
        ap.error("do not mix Wobblescope sessions and Shake&Tune .stdata "
                 "files: the two tools measure differently")
    source = "Wobblescope" if all(ws) else "Shake&Tune"
    data, settings = [], []
    for arm, path in runs:
        sys.stderr.write("reading %s (%s)\n" % (path, arm))
        try:
            rows, st = analyse_file(path, args)
        except (ValueError, OSError, KeyError, zipfile.BadZipFile) as e:
            sys.exit("%s: %s" % (path, e))
        data.append(rows)
        settings.append(st)
    if source == "Wobblescope":
        diff = sorted(k for k in settings[0] if k != "chip" and any(
            st.get(k) != settings[0].get(k) for st in settings[1:]))
        if diff:
            sys.exit("the sessions were recorded with different settings "
                     "(%s): compare only runs with the same settings"
                     % ", ".join("%s %s" % (k, "/".join(
                         str(st.get(k)) for st in settings)) for k in diff))
        kin = settings[0]["kinematics"]
        args.kinematics = "corexy" if kin.endswith("corexy") else "cartesian"
        args.size, args.accel = settings[0]["size"], settings[0]["accel"]
    main_angles = (45.0, 135.0) if args.kinematics == "corexy" else (0.0, 90.0)
    for rows, (arm, path) in zip(data, runs):
        missing = [a for a in main_angles
                   if not any(k[0] == a for k in rows)]
        if missing:
            sys.exit("%s: no measurements at %s deg (wrong --kinematics?)"
                     % (path, missing))
    speeds = sorted(set.intersection(*[
        set(s for (a, s) in rows if a == ang)
        for rows in data for ang in main_angles]))
    if len(speeds) < 2:
        ap.error("need at least two common speeds")
    speeds = np.array(speeds)
    keep = np.ones(len(speeds), bool)
    if args.corrected_max:
        keep = speeds <= args.corrected_max

    def curve(i, angle, key):
        return np.array([data[i][(angle, s)][key] for s in speeds])

    idx = {arm: [i for i, a in enumerate(arms) if a == arm]
           for arm in ("off", "on")}
    npairs = min(len(idx["off"]), len(idx["on"]))
    notes = []
    if len(idx["off"]) != len(idx["on"]):
        notes.append("unequal number of off and on runs: only the first %d "
                     "of each are paired" % npairs)
    if arms[:2 * npairs] == ["off", "on"] * npairs and npairs > 1:
        notes.append("strict OFF,ON,OFF,ON order: a steady drift biases "
                     "every pair the same way; OFF,ON,ON,OFF is better")
    mism = [abs(r["mismatch"]) for rows in data for r in rows.values()]
    if max(mism) > 0.25:
        notes.append("recordings are up to %.2f s longer/shorter than the "
                     "move model for SIZE=%g ACCEL=%g: check --size/--accel; "
                     "the harmonic/other split may be wrong"
                     % (max(mism), args.size, args.accel))
    nocruise = [s for s in speeds
                if not np.isfinite(curve(0, main_angles[0], "e_tot")[
                    list(speeds).index(s)])]
    if nocruise:
        notes.append("no usable constant-speed stretch at %g..%g mm/s: these "
                     "speeds are missing from the harmonic/other split"
                     % (nocruise[0], nocruise[-1]))

    # per-run sums over speed = area under the curve on Shake&Tune's x axis,
    # over the cells every run has: a cell missing in one run (no cruise,
    # NaN) would otherwise count as 0 there and look like a change
    masks = {}

    def cells(key, angles):
        if (key, angles) not in masks:
            masks[(key, angles)] = {a: common_finite(
                [curve(i, a, key) for i in range(len(data))], keep)
                for a in angles}
        return masks[(key, angles)]

    def area(i, key, angles=main_angles):
        angles = tuple(angles)
        m = cells(key, angles)
        return float(sum(np.sum(curve(i, a, key)[m[a]]) for a in angles))

    def change(key, angles=main_angles, fn=None):
        fn = fn or (lambda i: area(i, key, angles))
        return paired_change([fn(i) for i in idx["off"][:npairs]],
                             [fn(i) for i in idx["on"][:npairs]])

    def spread(key, arm):
        v = [area(i, key) for i in idx[arm]]
        return None if len(v) < 2 else max(v) / min(v) - 1

    summary = {
        "st_motor_a": change("st", (main_angles[0],)),
        "st_motor_b": change("st", (main_angles[1],)),
        "st_both": change("st"),
        "cruise_harm": change("e_harm"),
        "cruise_other": change("e_far"),
        "cruise_orders": change(None, fn=lambda i: area(i, "e_tot")
                                - area(i, "e_harm") - area(i, "e_far")),
        "cruise_total": change("e_tot"),
        "disp_harm": change(None, fn=lambda i: math.sqrt(area(i, "d_harm"))),
        "disp_total": change(None, fn=lambda i: math.sqrt(area(i, "d_tot"))),
        "spread_off": spread("st", "off"), "spread_on": spread("st", "on"),
    }
    # directions beyond the two motor-alone ones (Wobblescope's angular
    # resolution): with both motors moving, e.g. pure X and Y on CoreXY
    extra = sorted(set.intersection(*[
        set(a for (a, s) in rows) for rows in data]) - set(main_angles))
    extra = [a for a in extra if all((a, s) in rows for rows in data
                                     for s in speeds)]
    if extra:
        summary["extra_angles"] = extra
        summary["extra_harm"] = change("e_harm", tuple(extra))
        summary["extra_orders"] = change(
            None, fn=lambda i: area(i, "e_tot", extra)
            - area(i, "e_harm", extra) - area(i, "e_far", extra))
        summary["extra_other"] = change("e_far", tuple(extra))
        summary["extra_total"] = change("e_tot", tuple(extra))
        summary["extra_st"] = change("st", tuple(extra))
        xy = [a for a in (0.0, 90.0) if a in extra]
        if xy:
            summary["xy_harm"] = change("e_harm", tuple(xy))
            summary["xy_total"] = change("e_tot", tuple(xy))
    harm_share = np.mean([area(i, "e_harm") / area(i, "e_tot")
                          for i in idx["off"]])
    far_share = np.mean([area(i, "e_far") / area(i, "e_tot")
                         for i in idx["off"]])

    # Shake&Tune's derived curves from the arm means, on OFF's scale
    mean = {arm: {a: np.mean([curve(i, a, "st") for i in idx[arm]], axis=0)
                  for a in main_angles} for arm in ("off", "on")}
    glob, peaks = {}, {}
    for arm in ("off", "on"):
        g, mn, mx, var, smooth = global_curves(
            speeds, mean[arm][main_angles[0]], mean[arm][main_angles[1]],
            args.kinematics)
        glob[arm] = dict(grid=g, mn=mn, mx=mx, var=var, smooth=smooth)
    k_off = glob["off"]["mx"].max() / glob["off"]["var"].max()
    for arm in ("off", "on"):
        gl = glob[arm]
        k_own = gl["mx"].max() / gl["var"].max()
        own = gl["smooth"](gl["mx"] * gl["var"] * k_own)
        common = gl["smooth"](gl["mx"] * gl["var"] * k_off)
        gl["metric_common"] = common
        peaks[arm] = dict(own=len(detect_peaks(own, 0.05 * own.max())))
        gl["max_s"] = gl["smooth"](gl["mx"])
    thr = 0.05 * glob["off"]["metric_common"].max()
    for arm in ("off", "on"):
        peaks[arm]["common"] = len(detect_peaks(glob[arm]["metric_common"],
                                                thr))

    # per-speed ON/OFF change (both motors), only where OFF is not tiny
    def per_speed(fn):
        off = np.mean([fn(i) for i in idx["off"][:npairs]], axis=0)
        lr = np.mean([np.log(fn(j) / fn(i)) for i, j in
                      zip(idx["off"][:npairs], idx["on"][:npairs])], axis=0)
        return np.where(off > 0.01 * np.nanmax(off), np.exp(lr) - 1, np.nan)

    both = lambda key: (lambda i: sum(curve(i, a, key) for a in main_angles))
    ratio = {"harm": per_speed(both("e_harm")),
             "other": per_speed(both("e_far")),
             "st": per_speed(both("st"))}

    rng_txt = "%g-%g mm/s" % (speeds[keep][0], speeds[keep][-1])
    lines = [
        "%s vibrations profile, phase correction OFF vs ON" % source
        + (" - " + args.title if args.title else ""),
        "runs in recording order: %s; %d speeds, %s toolhead speed, "
        "SIZE=%g ACCEL=%g" % (",".join(arms), int(keep.sum()), rng_txt,
                               args.size, args.accel),
        "",
        ("Shake&Tune's energy (whole recording, all axes, 0-%g Hz), area "
         "under the per-motor curves:" if source == "Shake&Tune" else
         "Energy of each whole step as Shake&Tune computes it (ramps "
         "included, all axes, 0-%g Hz; Wobblescope's own number uses the "
         "constant-speed part, below):") % args.max_freq,
        "  motor A (%g deg): %s" % (main_angles[0],
                                    fmt_change(summary["st_motor_a"])),
        "  motor B (%g deg): %s" % (main_angles[1],
                                    fmt_change(summary["st_motor_b"])),
        "  both motors:      %s" % fmt_change(summary["st_both"]),
        "  energy is amplitude squared; as amplitude: both motors %s"
        % amp(summary["st_both"]),
        "  same-state runs differ by: OFF %s, ON %s (largest/smallest - 1)"
        % (pct(summary["spread_off"]), pct(summary["spread_on"])),
        "",
        "Constant-speed part only, %g-%g Hz:" % (F_LO, args.max_freq),
        "  at the motor harmonics (H%s): %s" % (
            ",".join(map(str, args.harmonics)),
            fmt_change(summary["cruise_harm"]))
        + "; as amplitude %s" % amp(summary["cruise_harm"]),
        "  other motor orders (H1..%d not calibrated, line skirts): %s"
        % (ORDERS, fmt_change(summary["cruise_orders"])),
        "  far from every motor order (control, should stay ~0): %s"
        % fmt_change(summary["cruise_other"]),
        "  total: %s" % fmt_change(summary["cruise_total"]),
        "  the harmonics carried %.0f %% of the OFF energy, the control "
        "%.0f %%" % (100 * harm_share, 100 * far_share),
        "",
        "As displacement (acceleration / (2 pi f)^2, RMS over the speeds):",
        "  at the motor harmonics: %s" % fmt_change(summary["disp_harm"]),
        "  total %g-%g Hz: %s" % (F_LO, args.max_freq,
                                  fmt_change(summary["disp_total"])),
        "",
        "Bad peaks: Shake&Tune's own count OFF %d / ON %d (each relative to "
        "its own maximum, NOT comparable); with OFF's threshold and scale "
        "for both: OFF %d / ON %d" % (peaks["off"]["own"], peaks["on"]["own"],
                                      peaks["off"]["common"],
                                      peaks["on"]["common"]),
    ]
    if extra:
        lines[lines.index("As displacement (acceleration / (2 pi f)^2, "
                          "RMS over the speeds):"):0] = [
            "Directions with both motors moving (%s deg), constant-speed "
            "part:" % ", ".join("%g" % a for a in extra),
            "  at the motor harmonics: %s" % fmt_change(summary["extra_harm"]),
            "  other motor orders: %s" % fmt_change(summary["extra_orders"]),
            "  far from every motor order (control): %s"
            % fmt_change(summary["extra_other"]),
            "  total: %s" % fmt_change(summary["extra_total"])]
        if "xy_harm" in summary:
            lines.insert(lines.index("As displacement (acceleration / (2 pi "
                                     "f)^2, RMS over the speeds):"),
                         "  pure X / Y moves only: harmonics %s, total %s"
                         % (fmt_change(summary["xy_harm"]),
                            fmt_change(summary["xy_total"])))
        lines.insert(lines.index("As displacement (acceleration / (2 pi f)^2,"
                                 " RMS over the speeds):"), "")
    lines += ["", "Notes:"] + ["  * " + n for n in notes] if notes else []
    text = "\n".join(lines)
    print(text)
    with open(args.out + ".txt", "w") as fh:
        fh.write(text + "\n")

    def clean(v):
        if isinstance(v, dict):
            return {str(k): clean(x) for k, x in v.items()
                    if not callable(x)}
        if isinstance(v, (list, tuple)):
            return [clean(x) for x in v]
        if isinstance(v, np.ndarray):
            return clean(v.tolist())
        if isinstance(v, (float, np.floating)):
            return float(v) if np.isfinite(v) else None
        if isinstance(v, np.integer):
            return int(v)
        return v

    report = dict(
        schema=1, tool="phase_correction shaketune_compare", source=source,
        arms=arms, wobblescope=settings[0] if source == "Wobblescope"
        else None,
        files=[p for _, p in runs], params=dict(
            size=args.size, accel=args.accel, max_freq=args.max_freq,
            period=args.period, kinematics=args.kinematics,
            harmonics=args.harmonics, corrected_max=args.corrected_max),
        speeds=speeds, summary=summary, harmonic_share_off=harm_share,
        peaks=peaks, notes=notes, per_speed_change=ratio,
        runs=[{"arm": arm, "file": path, "curves": {
            "%g" % a: {k: curve(i, a, k) for k in
                       ("st", "e_tot", "e_harm", "d_tot", "d_harm")}
            for a in list(main_angles) + extra}}
            for i, (arm, path) in enumerate(runs)])
    with open(args.out + ".json", "w") as fh:
        json.dump(clean(report), fh)
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        sys.stderr.write("matplotlib not found: no PNG\n")
        return
    plot(plt, args, speeds, idx, npairs, curve, main_angles, glob, ratio,
         summary, peaks, arms, source)


def plot(plt, args, speeds, idx, npairs, curve, main_angles, glob, ratio,
         summary, peaks, arms, source="Shake&Tune"):
    col = {"off": "#f47230", "on": "#257de0"}
    ink, ink2, grid = "#191919", "#666666", "#e6e6e6"
    plt.rcParams.update({"font.size": 10, "axes.edgecolor": grid,
                         "axes.labelcolor": ink2, "xtick.color": ink2,
                         "ytick.color": ink2, "axes.titlecolor": ink,
                         "axes.titlesize": 11, "axes.titleweight": "bold",
                         "axes.titlelocation": "left"})
    fig, axes = plt.subplots(3, 2, figsize=(13, 12.5))
    fig.subplots_adjust(top=0.865, bottom=0.05, left=0.07, right=0.975,
                        hspace=0.36, wspace=0.16)

    def band(ax, fn, label=True):
        top = 0.0
        for arm in ("off", "on"):
            vals = np.array([fn(i) for i in idx[arm]])
            m = vals.mean(axis=0)
            if len(vals) > 1:
                ax.fill_between(speeds, vals.min(axis=0), vals.max(axis=0),
                                color=col[arm], alpha=0.22, linewidth=0)
            ax.plot(speeds, m, color=col[arm], linewidth=2,
                    label="correction %s (mean of %d; band = all runs)"
                    % (arm.upper(), len(vals)))
            top = max(top, np.nanmax(vals))
        ax.set_ylim(0, top * 1.08)
        return top

    def style(ax, title, ylabel):
        ax.set_title(title)
        ax.set_xlabel("toolhead speed (mm/s)")
        ax.set_ylabel(ylabel)
        ax.set_xlim(speeds[0], speeds[-1])
        ax.grid(color=grid, linewidth=0.8)
        ax.set_axisbelow(True)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
        if args.corrected_max and args.corrected_max < speeds[-1]:
            ax.axvspan(args.corrected_max, speeds[-1], color="#efefef",
                       zorder=0)

    en = "energy, (mm/s²)²"
    t1 = band(axes[0, 0], lambda i: curve(i, main_angles[0], "st"))
    t2 = band(axes[0, 1], lambda i: curve(i, main_angles[1], "st"))
    for ax, name, key in ((axes[0, 0], "A", "st_motor_a"),
                          (axes[0, 1], "B", "st_motor_b")):
        ax.set_ylim(0, max(t1, t2) * 1.08)
        style(ax, "Motor %s alone - %s, same scale   %s"
              % (name, "Shake&Tune's energy" if source == "Shake&Tune"
                 else "whole-step energy", pct(summary[key]["change"])), en)
    axes[0, 0].legend(loc="upper left", frameon=False)

    both = lambda key: (lambda i: sum(curve(i, a, key) for a in main_angles))
    t3 = band(axes[1, 0], both("e_harm"))
    t4 = band(axes[1, 1], both("e_far"))
    for ax in axes[1]:
        ax.set_ylim(0, max(t3, t4) * 1.08)
    style(axes[1, 0], "At the motor harmonics (constant speed only)   %s"
          % pct(summary["cruise_harm"]["change"]), en)
    style(axes[1, 1], "Far from every motor order - the control   %s"
          % pct(summary["cruise_other"]["change"]), en)

    ax = axes[2, 0]
    extra = summary.get("extra_angles")
    if extra:
        # both motors moving (pure X / Y on CoreXY): what neither
        # Shake&Tune's motor-alone directions nor VERIFY measure
        t5 = band(ax, lambda i: sum(curve(i, a, "e_harm") for a in extra))
        ax.set_ylim(0, t5 * 1.08)
        style(ax, "Both motors moving (%s deg), at the harmonics   %s"
              % (", ".join("%g" % a for a in extra),
                 pct(summary["extra_harm"]["change"])), en)
    else:
        for arm in ("off", "on"):
            ax.plot(glob[arm]["grid"], glob[arm]["max_s"], color=col[arm],
                    linewidth=2, label="correction %s" % arm.upper())
        ax.set_ylim(0, max(glob[a]["max_s"].max() for a in glob) * 1.08)
        style(ax, "Shake&Tune's \"Maximum\" curve (worst direction, "
              "computed)", en)
        ax.legend(loc="upper left", frameon=False)

    ax = axes[2, 1]
    ax.axhline(0, color=ink2, linewidth=1)
    ax.plot(speeds, 100 * ratio["harm"], color="#257de0", linewidth=2,
            label="at the motor harmonics")
    ax.plot(speeds, 100 * ratio["other"], color="#f47230", linewidth=2,
            label="far from every motor order (control)")
    ax.set_ylim(-100, 100)
    style(ax, "Change ON vs OFF per speed (where OFF > 1 % of its peak)",
          "energy change, %")
    ax.legend(loc="upper right", frameon=False)

    c = summary["st_both"]
    head = "Phase correction OFF vs ON - %s vibrations profile" % source
    if args.title:
        head += " - " + args.title
    fig.text(0.07, 0.978, head, fontsize=15, fontweight="bold", color=ink,
             va="top")
    # one line that fits the figure (the .txt has the long form)
    short = "n/a" if c is None else pct(c["change"]) + (
        " (95 %% CI %s...%s)" % (pct(c["ci"][0]), pct(c["ci"][1]))
        if c["ci"] else " (one pair)")
    sub = (("Shake&Tune energy" if source == "Shake&Tune" else
            "Whole-step energy") + ", both motors: %s, %s as amplitude.   "
           "Motor harmonics: %s, control (unrelated vibration): %s" % (
               short, amp(c), pct(summary["cruise_harm"]["change"]),
               pct(summary["cruise_other"]["change"])))
    fig.text(0.07, 0.951, sub, fontsize=10.5, color=ink, va="top")
    sub2 = ("Runs in order: %s.  Same-state runs differ by OFF %s / ON %s.  "
            "Peaks on OFF's scale: OFF %d / ON %d.\nEnergy is acceleration²:"
            " it weights high frequencies; see the .txt for displacement."
            % (",".join(arms), pct(summary["spread_off"]),
               pct(summary["spread_on"]), peaks["off"]["common"],
               peaks["on"]["common"]))
    fig.text(0.07, 0.930, sub2, fontsize=9, color=ink2, va="top")
    fig.savefig(args.out + ".png", dpi=110, facecolor="white")


if __name__ == "__main__":
    main()
