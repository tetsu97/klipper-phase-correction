#!/usr/bin/env python3
"""Compare a synchronized mono PCM recording with a high_speed VERIFY report."""
import argparse
import csv
import json
import math
from pathlib import Path
import sys
import wave

import numpy as np


def window_times(rows, first, last):
    """Align the first and last measured cruise centers to the WAV clock."""
    spans = np.asarray([r["trial_cruise"] for r in rows], dtype=float)
    if (len(rows) < 2 or spans.shape != (len(rows), 2)
            or not np.isfinite(spans).all() or np.any(np.diff(spans.ravel()) <= 0)):
        raise ValueError("need consecutive, non-overlapping trial cruises")
    centers = spans.mean(axis=1)
    scale = (last-first)/(centers[-1]-centers[0])
    if not 0.99 <= scale <= 1.01:
        raise ValueError("check anchors: duration differs by more than 1%")
    return first + (spans-centers[0])*scale


def samples(wav, span):
    rate = wav.getframerate()
    start, stop = [round(x*rate) for x in span]
    if start < 0 or stop > wav.getnframes() or stop-start < .04*rate:
        raise ValueError("cruise outside recording or shorter than 40 ms")
    wav.setpos(start)
    size = wav.getsampwidth()
    data = np.frombuffer(wav.readframes(stop-start), dtype="<i%d" % size)
    if len(data) != stop-start:
        raise ValueError("truncated WAV")
    return data.astype(float)/2**(8*size-1)


def spectrum(x, rate):
    w = np.hanning(len(x))
    power = 2*np.abs(np.fft.rfft(w*(x-x.mean())))**2/(len(x)*np.dot(w, w))
    return np.fft.rfftfreq(len(x), 1./rate), power


def level(spec, lo, hi):
    f, p = spec
    value = p[(f >= lo) & (f <= hi)].sum()
    return 10*math.log10(value) if value > 0 else None


def compare(report, wav, first, last):
    rows = report["rows"]
    if report["type"] != "verify" or report.get("moves"):
        raise ValueError("need an individual motor VERIFY report")
    rate = wav.getframerate()
    if wav.getnchannels() != 1 or wav.getsampwidth() not in (2, 4) or rate < 22050:
        raise ValueError("use mono 16/32-bit PCM WAV at >= 22050 Hz")
    by_key = {}
    for r, span in zip(rows, window_times(rows, first, last)):
        key = r["stepper"], r["speed"], r["dir"], r["rep"]
        arms = by_key.setdefault(key, {})
        if r["arm"] in arms:
            raise ValueError("duplicate arm in a paired measurement")
        arms[r["arm"]] = r, span
    for key, arms in by_key.items():
        if set(arms) != set(report["arms"]) or "off" not in arms:
            raise ValueError("each repeat needs OFF and all comparison arms")
        base, ref_span = arms["off"]
        ref = samples(wav, ref_span)
        for arm, (r, span) in arms.items():
            if arm == "off":
                continue
            if r["period_mm"] != base["period_mm"]:
                raise ValueError("motor period changed")
            test = samples(wav, span)
            # Equal central segments for identical spectral bins and margin
            # against small alignment errors. Never use ramp or dwell audio.
            n = int(.8*min(len(ref), len(test)))
            chunks = [x[(len(x)-n)//2:(len(x)-n)//2+n] for x in (ref, test)]
            if any(np.max(np.abs(x)) >= .9999 for x in chunks):
                raise ValueError("possible clipping, reduce recording gain")
            specs = [spectrum(x, rate) for x in chunks]
            bands = [("wide", 45., 10000.)]
            for h in (1, 2, 4, 8):
                freq = h*r["speed"]/r["period_mm"]
                width = max(.03*freq, 2*rate/n)
                if width < freq/3 and freq+width < rate/2:
                    bands.append((h, freq-width, freq+width))
            for h, lo, hi in bands:
                a, b = [level(s, lo, hi) for s in specs]
                delta = b-a if a is not None and b is not None else None
                motion = None
                if h != "wide" and all(h not in x["out_of_band"] for x in (r, base)):
                    u, v = [x["disp_h"].get(str(h)) for x in (base, r)]
                    if u and v:
                        motion = 20*math.log10(v/u)
                disturbed = any("disturbed" in x for x, _ in arms.values())
                yield (*key, arm, h, lo, hi, disturbed, a, b, delta, motion)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("report", type=Path)
    parser.add_argument("recording")
    parser.add_argument("--first", type=float, required=True,
                        help="WAV time in seconds at first cruise center")
    parser.add_argument("--last", type=float, required=True,
                        help="WAV time in seconds at last cruise center")
    args = parser.parse_args()
    try:
        report = json.loads(args.report.read_text())
        with wave.open(args.recording, "rb") as wav:
            rows = list(compare(report, wav, args.first, args.last))
    except (ValueError, KeyError, TypeError, OSError, wave.Error, EOFError) as e:
        parser.error(str(e))
    out = csv.writer(sys.stdout)
    out.writerow(("stepper", "motor_mm_s", "direction", "repeat", "arm", "order",
                  "low_hz", "high_hz", "disturbed", "off_dbfs", "arm_dbfs", "mic_delta_db",
                  "displacement_delta_db"))
    out.writerows(rows)


if __name__ == "__main__":
    main()
