"""Status options are usable even on a host without NumPy."""
import os
import sys
import unittest
from types import SimpleNamespace

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_homing_mute import plugin_module  # noqa: E402
from test_plain import strict  # noqa: E402


class PanelStatus(unittest.TestCase):
    def test_leader_defaults_and_cache(self):
        mod = plugin_module()
        pc = mod.PhaseCorrection.__new__(mod.PhaseCorrection)
        pc._speed_status = None
        pc.steppers = {}
        self.assertIsNone(pc.speed_status())
        pc.steppers = {"x": SimpleNamespace(period=lambda: .8),
                       "y": SimpleNamespace(period=lambda: .4), "y1": None}
        pc._motor_speed_factors = lambda: {"x": .5}
        pc.is_leader = lambda n: n != "y1"
        pc.cal_cfg = dict(speeds=None, verify_speeds=[30, 60], max_speed=120)
        pc.kinematics_name = "corexy"
        result = pc.speed_status()
        strict(result)
        self.assertEqual(list(result["defaults"]), ["x", "y"])
        self.assertEqual(result["defaults"]["x"]["un"], .5)
        self.assertIsNone(result["defaults"]["y"]["un"])
        self.assertEqual(result["defaults"]["x"]["calibration"][0], 10)
        self.assertEqual(result["defaults"]["y"]["calibration"][0], 5)
        self.assertEqual(result["verify"], [30, 60])
        self.assertIs(pc.speed_status(), result)
