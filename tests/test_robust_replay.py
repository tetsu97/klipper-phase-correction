"""Small complete-block fixtures for the ROBUST decision benchmark."""
import importlib.util
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from phase_bench import robust_replay as replay


def sample():
    speeds = [40, 52, 64]
    rows = [dict(speed=v, dir=d, rep=i, arm=a, disp_h={"1": 1.},
                 disp_harm=1., noise_h={"1": .001},
                 z_h={"1": [-1., .01 * (-1)**i]})
            for v in speeds for d in (-1, 1) for i in range(8)
            for a in ("reference", "copy")]
    doc = dict(type="verify", repeats=8, arms=["reference", "copy"], rows=rows)
    return list(replay.extract(doc, "aa", 1, speeds))


class PairedReplay(unittest.TestCase):
    def test_bad_blocks(self):
        for op in ("missing", "duplicate", "band", "nan"):
            c = sample()[0]
            rows = c["rows"]
            if op == "missing":
                rows.pop()
            elif op == "duplicate":
                rows[-1] = rows[0]
            elif op == "band":
                rows[0]["excluded"] = [1]
            else:
                rows[0]["disp_harm"] = float("nan")
            with self.assertRaises(ValueError):
                replay.blocks(c)

    @unittest.skipUnless(importlib.util.find_spec("numpy"), "needs NumPy")
    def test_control_and_phase_wrap(self):
        cases = sample()
        a = replay.run(cases, 10, 4)
        self.assertEqual(a["results"], replay.run(cases, 10, 4)["results"])
        self.assertEqual(a["summary"]["aa_tests"], 140)
        self.assertEqual(a["summary"]["null_tests"], 8)
        self.assertEqual(a["summary"]["aa_false"], 0)
        self.assertEqual(a["summary"]["null_false"], 0)
        self.assertEqual(a["summary"]["paired_strokes"], 140 * 24)
        self.assertLess(a["results"][0]["stability"][0]["phase_rms_deg"], 1.)
