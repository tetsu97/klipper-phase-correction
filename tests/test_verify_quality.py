"""Fixed-speed paired evidence and optional additional verification points."""
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_motor_harmonics as mh
from _pc import load

if mh.np is not None:
    stats = load("verification_stats")


@unittest.skipIf(mh.np is None, "requires numpy")
class Evidence(unittest.TestCase):
    def rows(self, ratios=(.5, .5, .5), noise=.001):
        return [dict(stepper="x", speed=40, dir=d, rep=i, arm=arm,
                     disp_harm=1 if arm == "off" else (ratio if d > 0 else 2),
                     noise_h={"1": noise})
                for d in (-1, 1) for i, ratio in enumerate(ratios)
                for arm in ("off", "on")]

    def assess(self, rows, orders=(1,), repeats=3):
        return stats.evidence(rows, "x", [40], orders, "off", "on", repeats, 2.)

    def test_opposite_directions_are_not_averaged_out(self):
        rows = self.rows()
        a, b = self.assess(rows)
        self.assertEqual((a["status"], b["status"]), ("regression", "improved"))
        self.assertAlmostEqual(a["change"], 1.)
        self.assertAlmostEqual(b["change"], -.5)
        self.assertEqual(a["higher"], b["lower"])
        self.assertAlmostEqual(stats.compare(rows, "x", [40], "disp_harm",
                                             "off", "on")["overall"], 0.)

    def test_near_noise_small_change_or_uncertain(self):
        for rows, reason in [(self.rows(noise=.2), "small"),
                             (self.rows((.95,)*3), "small"),
                             (self.rows((.5, .5, 1.1)), "interval")]:
            result = self.assess(rows)[1]
            self.assertEqual(result["status"], "inconclusive")
            self.assertEqual(result["reason"], reason)

    def test_missing_noise_pair_or_short_run(self):
        rows = self.rows()
        del rows[-1]["noise_h"]
        self.assertEqual(self.assess(rows)[1]["reason"], "missing_noise")
        self.assertEqual(self.assess(rows[:-1])[1]["reason"], "incomplete")
        self.assertEqual(self.assess(self.rows(), repeats=2)[1]["reason"],
                         "incomplete")

    def test_disturbance_marks_whole_speed(self):
        rows = self.rows()
        rows[-1]["disturbed"] = 1
        self.assertEqual([x["reason"] for x in self.assess(rows)],
                         ["disturbed"] * 2)

    def test_same_band_for_both_arms_and_noise(self):
        rows = self.rows()
        for r in rows:
            r["disp_h"] = {"1": r["disp_harm"], "4": 9}
        rows[0]["out_of_band"] = [4]
        stats.common_band(rows, {"x": [1, 4]})
        self.assertEqual(self.assess(rows, (1, 4))[1]["status"], "improved")
        self.assertEqual(self.assess(rows, (4,))[1]["reason"], "outside_band")


@unittest.skipIf(mh.np is None, "requires numpy")
class Midpoints(unittest.TestCase):
    def test_every_point_needs_a_plan(self):
        v = mh.Verify().make({})
        v.plan = lambda m, s: (None, "travel") if s == 167.5 else (12, None)
        plan = [(145, 10), (160, 10), (175, 10)]
        self.assertEqual(v.insert_midpoints(v.motors[mh.X], plan), [152.5])
        self.assertEqual(plan, [(145, 10), (152.5, 12), (160, 10), (175, 10)])
        self.assertIn("travel", v.lines[0])
        self.assertEqual(v.insert_midpoints(v.motors[mh.X], plan[:1]), [])

    def test_sweep_rejected(self):
        class Command:
            error = ValueError

            def get_int(self, key, default, **kw):
                return int(key == "MIDPOINTS")

            def get(self, key, default):
                return "1" if key == "SWEEP" else default

        with patch.object(mh.verify.Runner, "__init__", return_value=None):
            with self.assertRaisesRegex(ValueError, "MIDPOINTS.*SWEEP"):
                mh.verify.Verification(None, Command())

    def test_no_extra_points_by_default(self):
        _, _, report, text = mh.Verify().run_it({})
        self.assertNotIn("midpoints", report)
        checks = report["by_arm"]["on"][mh.X]["disp_harm"]["evidence"]
        self.assertEqual([e["status"] for e in checks], ["improved"] * 4)
        self.assertIn("4 improved, 0 inconclusive, 0 regression", text)
