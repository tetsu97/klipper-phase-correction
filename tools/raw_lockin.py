#!/usr/bin/env python3
"""Analyse the raw accelerometer data of a measurement again (raw-*.npz,
written with RAW=1 or keep_raw: True).

  raw_lockin.py raw-verify-<session>.npz [--harmonics 1,2,4,8] [--csv out.csv]

For every stroke: the motor harmonics in the cruise part (lock-in on the
motor's electrical angle, the same method as the plugin) as displacement in
um, along the motor's direction, plus the axes check (along / across / Z).
On a delta the Z column is normal to the along and across directions.
Strokes are grouped by stepper, speed and the caller's tag (verify: arm;
calibration: probe corrections; live: state).  Needs numpy.
"""
import argparse
import csv
import functools
import importlib.util
from pathlib import Path
import json
import math
import sys

import numpy as np

NOISE_ORDERS = (1.5, 2.5, 3.5, 5.5, 7.5)
FMAX_FRACTION = 0.375
VEL_HALF_WINDOW = 0.005


def load(path):
    with np.load(path) as z:
        index = json.loads(bytes(z["index"]).decode("utf-8"))
        if index.get("format") != 1:
            sys.exit("%s: raw format %r is not supported"
                     % (path, index.get("format")))
        data = [{k: z["%s%d" % (k, i)] for k in ("t", "acc", "theta", "pos")}
                for i in range(len(index["cruises"]))]
    return index, data


def cruise_part(t, pos, v, period):
    """Sample indices at the commanded speed (as measure.Runner.lockin)."""
    fs = 1.0 / np.median(np.diff(t))
    n = max(2, int(max(VEL_HALF_WINDOW, 0.5 * period / v) * fs))
    idx = np.arange(len(t))
    i0 = np.clip(idx - n, 0, len(t) - 1)
    i1 = np.clip(idx + n, 0, len(t) - 1)
    vel = (pos[i1] - pos[i0]) / np.maximum(t[i1] - t[i0], 1e-6)
    ok = np.flatnonzero(np.abs(np.abs(vel) - v) < 0.02 * v)
    k = int(0.1 * len(ok))
    return ok[k: len(ok) - k], fs


def sensor_limit(c, fs):
    """Respect the acquisition limit even in a standalone RAW replay."""
    return min(FMAX_FRACTION * fs, c.get("limit_hz", math.inf))


def disp_um(z, h, v, period):
    return 1000.0 * abs(z) / (2 * math.pi * h * v / period) ** 2


def label(tag):
    """Group strokes by what was measured, not by stroke / repeat number;
    calibration probes by their correction."""
    tag = {k: v for k, v in tag.items() if k not in ("stroke", "rep")}
    if "cs" in tag:
        cs = tag.pop("cs")
        if not any(abs(a) + abs(b) > 0 for a, b in cs.values()):
            tag["probe"] = "none"
        else:
            tag["probe"] = " ".join("H%s %.4f@%.0f" % (
                h, math.hypot(a, b), math.degrees(math.atan2(b, a)))
                for h, (a, b) in sorted(cs.items(), key=lambda x: int(x[0]))
                if abs(a) + abs(b) > 0)
    return " ".join("%s=%s" % kv for kv in sorted(tag.items())) or "-"


@functools.lru_cache(maxsize=1)
def _analysis():
    # Keep the original standalone mode usable outside a checkout.
    src = Path(__file__).resolve().parents[1] / "phase_correction" / "signal_analysis.py"
    if not src.is_file():
        raise SystemExit("--plugin-lockin requires a full project checkout")
    spec = importlib.util.spec_from_file_location("signal_analysis", src)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def analyse(c, d, harmonics, *, plugin_lockin=False):
    v, period = c["speed"], c["period_mm"]
    t = d["t"]
    idx, fs = cruise_part(t, d["pos"].astype(float), v, period)
    if len(idx) < 40:
        return None
    th = d["theta"][idx]
    acc = d["acc"][idx].astype(float)
    # Match measure.axes_lockin, including delta tower motion in Z.
    # Older captures can contain just the two planar components.
    e = np.zeros(3)
    e[:len(c["u"])] = c["u"]
    e /= np.linalg.norm(e)
    side = np.array([-e[1], e[0], 0.0]) / math.hypot(e[0], e[1])
    dirs = {"along": acc @ e, "across": acc @ side,
            "z": acc @ np.cross(e, side)}
    fmax = sensor_limit(c, fs)
    hs = [h for h in harmonics if h * v / period <= fmax]
    out = {"fs": fs, "samples": len(idx)}
    for name, a in dirs.items():
        centered = a - a.mean()
        if plugin_lockin:
            values = _analysis().harmonic_lockin(a, th, hs, v / period)
        else:
            values = {h: 2.0 * np.mean(centered * np.exp(-1j * h * th))
                      for h in hs}
        lock = {h: disp_um(z, h, v, period) for h, z in values.items()}
        out[name] = math.sqrt(sum(x * x for x in lock.values()))
        if name == "along":
            out["h"] = lock
            qs = [q for q in NOISE_ORDERS if q * v / period <= fmax]
            out["noise"] = math.sqrt(np.mean([disp_um(2.0 * np.mean(
                centered * np.exp(-1j * q * th)), q, v, period) ** 2
                for q in qs])) if qs else 0.0
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("raw")
    ap.add_argument("--harmonics", default=None,
                    help="comma separated (default: the report's)")
    ap.add_argument("--plugin-lockin", action="store_true",
                    help="use this checkout's detrending and low-frequency "
                         "window for harmonic amplitudes only")
    ap.add_argument("--csv", help="write one row per stroke")
    args = ap.parse_args()
    index, data = load(args.raw)
    hs = [int(x) for x in args.harmonics.split(",")] if args.harmonics \
        else index["meta"].get("harmonics", [1, 2, 4, 8])
    print("%s %s: %d strokes%s, harmonics %s" % (
        index["type"], index["session"], len(data),
        " (truncated: memory limit reached)" if index["truncated"] else "",
        hs))
    rows, groups = [], {}
    for i, (c, d) in enumerate(zip(index["cruises"], data)):
        r = analyse(c, d, hs, plugin_lockin=args.plugin_lockin)
        if r is None:
            print("stroke %d: cruise too short" % i)
            continue
        tag = label(c.get("tag", {}))
        rows.append(dict(stroke=i, stepper=c["stepper"], speed=c["speed"],
                         dir=c["dir"], tag=tag, harm_um=r["along"],
                         across_um=r["across"], z_um=r["z"],
                         noise_um=r["noise"], fs=r["fs"],
                         **{"H%d_um" % h: x for h, x in r["h"].items()}))
        groups.setdefault((c["stepper"], c["speed"], tag), []).append(r)
    width = max([len(k[2]) for k in groups] + [3])
    print("%-10s %7s  %-*s %3s %9s %9s %9s" % (
        "stepper", "mm/s", width, "tag", "n", "harm um", "across", "Z"))
    for (st, v, tag), rs in sorted(groups.items()):
        def rms(k):
            return math.sqrt(sum(r[k] ** 2 for r in rs) / len(rs))
        print("%-10s %7g  %-*s %3d %9.3f %9.3f %9.3f" % (
            st, v, width, tag, len(rs), rms("along"), rms("across"),
            rms("z")))
    if args.csv and rows:
        keys = sorted({k for r in rows for k in r},
                      key=lambda k: (k.startswith("H"), k))
        with open(args.csv, "w", newline="") as f:
            w = csv.DictWriter(f, keys)
            w.writeheader()
            w.writerows(rows)
        print("wrote %s" % args.csv)


if __name__ == "__main__":
    main()
