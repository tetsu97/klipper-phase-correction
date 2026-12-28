"""Plot a recorded spectrum on the same frequency axis as its analysis."""
import contextlib
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
import wave

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import audio_ab as ab


class AudioRate(unittest.TestCase):
    def test_imported_wav_rate_reaches_plot(self):
        for rate in (44100, 48000):
            with self.subTest(rate=rate), tempfile.TemporaryDirectory() as tmp:
                p = Path(tmp)
                tone = np.sin(np.arange(rate * 4) * (2 * np.pi * 1000 / rate))
                with wave.open(str(p / "audio.wav"), "wb") as w:
                    w.setparams((1, 4, rate, 0, "NONE", ""))
                    w.writeframes((tone * 2**28).astype("<i4").tobytes())
                segs = [dict(kind="move", axis="X", speed=100, rep=0, state=state,
                             t0=t, t1=t + 2) for t, state in [(0, "off"), (2, "on")]]
                (p / "segments.json").write_text(json.dumps(dict(period=.8, segments=segs)))
                with patch.object(ab, "plot") as plot, contextlib.redirect_stdout(io.StringIO()):
                    ab.analyse(tmp)
                args = plot.call_args[0]
                self.assertEqual(args[-1], rate)
                psd = args[2]["X", 100, "on"][0]
                peak = np.argmax(psd) * args[-1] / (2 * (len(psd) - 1))
                self.assertAlmostEqual(peak, 1000, delta=3)
