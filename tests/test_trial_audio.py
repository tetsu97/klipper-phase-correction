"""Known microphone and displacement ratios, independently of printer hardware."""
import io
import math
from pathlib import Path
import sys
import unittest
import wave

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import trial_audio as audio


def fixture(peak=.5):
    rows = [dict(stepper="x", speed=400., dir=-1, rep=0, arm=arm, period_mm=.8,
                 trial_cruise=[10.+i, 10.4+i], out_of_band=[2, 4, 8],
                 disp_h={"1": .25 if i == 0 else 1., "2": 0.})
            for i, arm in enumerate(("file:trial.json", "off"))]
    buf = io.BytesIO()
    rate = 48000
    t = np.arange(rate*2)/rate
    x = peak*np.where(t < 1., .5, 1.) * np.sin(2*math.pi*500*t)
    with wave.open(buf, "wb") as w:
        w.setparams((1, 2, rate, 0, "NONE", "NONE"))
        w.writeframes((x*32767).astype("<i2").tobytes())
    buf.seek(0)
    return dict(rows=rows, type="verify", arms=[r["arm"] for r in rows]), buf


class TrialAudio(unittest.TestCase):
    def test_matched_levels_and_unmeasured_orders(self):
        report, buf = fixture()
        with wave.open(buf) as w:
            out = {r[5]: r for r in audio.compare(report, w, .4, 1.4)}
        for band in ("wide", 1):
            self.assertAlmostEqual(out[band][-2], -6.0206, places=2)
        self.assertAlmostEqual(out[1][-1], -12.0412, places=3)
        self.assertIsNone(out[2][-1])
        self.assertIsNone(out["wide"][-1])

    def test_alignment_and_clipping(self):
        report, buf = fixture(1.)
        with wave.open(buf) as w:
            for a, b in ((.1, 1.1), (.4, 1.5), (.4, 1.4)):
                with self.assertRaises(ValueError):
                    list(audio.compare(report, w, a, b))

    def test_mismatched_pairs(self):
        report, buf = fixture()
        report["rows"][0]["dir"] = 1
        with wave.open(buf) as w, self.assertRaisesRegex(ValueError, "repeat"):
            list(audio.compare(report, w, .4, 1.4))
