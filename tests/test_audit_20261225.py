"""Regression cases for link reporting and bench-test cleanup, no hardware."""
import importlib.util
import os
import sys
import unittest
from types import SimpleNamespace as Stub
from unittest.mock import Mock

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load  # noqa: E402


@unittest.skipUnless(importlib.util.find_spec("numpy"), "needs numpy")
class Audit(unittest.TestCase):
    def test_link_report_uses_off_on_pair(self):
        verify = load("verify")
        v = verify.Verification.__new__(verify.Verification)
        v.leaders = ["stepper_a"]
        stepper = Stub(get_mcu=lambda: Stub(get_name=lambda: "mcu"))
        v.motors = {"stepper_a": Stub(st=Stub(stepper=stepper))}
        v.link_kind = lambda mcu: ("UART", 22.5)
        plans = {"stepper_a": [(60., 60.)]}
        for arms in (["off", "on"], ["off", "on", "zero"], ["on", "off"],
                     ["off", "zero"], ["on", "zero"]):
            v.arms = arms
            rows = [dict(stepper="stepper_a", speed=60., arm=a,
                         tx_bytes=20000 if a == "on" else 2000)
                    for a in arms]
            result = v.link_report(plans, rows)
            if set(arms) >= {"off", "on"}:
                self.assertEqual(result["mcu"]["kBs"], [18.])
                self.assertEqual(result["mcu"]["warn_from"], 60.)
            else:
                self.assertEqual(result, {})

    def test_direct_reset_limits_after_switch_error(self):
        direct = load("direct_test")
        r = direct.DirectTest.__new__(direct.DirectTest)
        r.check_ready = Mock()
        r.name, r.current = "stepper_c", 0.5
        r.st = Stub(driver_name=lambda: "tmc5160")
        r.tmc = Stub(get_status=lambda t: {"run_current": 1.0})
        r.pc = Stub(enabled=False, set_enabled=Mock(
            side_effect=RuntimeError("switch failed")))
        r.printer = Stub(lookup_object=lambda name: Stub(
            get_status=lambda t: {"settings": {}},
            run_script_from_command=Mock()))
        r.begin, r.end = Mock(side_effect=RuntimeError("begin")), Mock()
        with self.assertRaisesRegex(RuntimeError, "switch failed"):
            r.run()
        r.end.assert_called_once_with()
