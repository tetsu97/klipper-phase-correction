"""Read-only register fixture for ADI TMC2262 Rev. 0, pp. 126–127, 178–179,
183–184. No SPI, driver registration, current conversion or hardware claims.
"""
import os
import sys
import unittest
from types import SimpleNamespace, ModuleType

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load

sys.modules.setdefault("chelper", ModuleType("chelper"))
stepper, profiles = load("stepper", "profiles")


class RegisterFixture:
    __module__ = "fixture.tmc2262"
    fields_map = {"mscnt": ("MSCNT", 0, 10),
                  "irun": ("IHOLD_IRUN", 8, 8),
                  "stealth": ("DRV_STATUS", 14, 1),
                  "cs_actual": ("DRV_STATUS", 16, 8)}

    def __init__(self):
        self.fields = self.mcu_tmc = self
        self.regs = {"MSCNT": 1020, "IHOLD_IRUN": 215 << 8,
                     "DRV_STATUS": (201 << 16) | (1 << 14)}

    def lookup_register(self, field, default=None):
        return self.fields_map.get(field, (default,))[0]

    def get_register(self, name):
        return self.regs[name]

    def get_field(self, name, value=None):
        key, shift, bits = self.fields_map[name]
        if value is None:
            value = self.get_register(key)
        return (value >> shift) & ((1 << bits)-1)

    def get_phase_offset(self):
        return 0, 256

    def get_status(self, eventtime):
        return {}


class Readback(unittest.TestCase):
    def setUp(self):
        self.driver = RegisterFixture()
        self.st = stepper.CorrectedStepper.__new__(stepper.CorrectedStepper)
        self.st.tmc = self.driver
        self.st.stepper = SimpleNamespace(get_step_dist=lambda: .003125,
                                          get_dir_inverted=lambda: (False, False))

    def test_rollover_both_directions_and_ambiguous_steps(self):
        for sign in (-1, 1):
            start = 1020 if sign > 0 else 4
            self.driver.regs["MSCNT"] = start
            prev = (0, self.st.read_mscnt())
            for steps, delta, expected in ((7, 28, "same"), (7, -28, "opposite"),
                                           (7, 0, "stuck"), (7, 48, "mismatch"),
                                           (128, 512, None)):
                self.driver.regs["MSCNT"] = (start + sign*delta) % 1024
                now = (steps, self.st.read_mscnt())
                self.assertEqual(stepper.counting_verdict(
                    prev, now, sign, self.st.phases()), expected)

    def test_missing_counter(self):
        del self.driver.regs["MSCNT"]
        with self.assertRaises(KeyError):
            self.st.read_mscnt()

    def test_profile_identity_and_full_current_width(self):
        saved = self.st.fingerprint()
        self.assertEqual(saved["driver"], "tmc2262")
        self.assertEqual(saved["irun"], 215)
        self.assertTrue(profiles.fingerprint_diff(dict(saved, driver="tmc5160"), saved))
        self.driver.regs["IHOLD_IRUN"] = (215-32) << 8
        self.assertTrue(profiles.fingerprint_diff(saved, self.st.fingerprint()))

    def test_diagnostics(self):
        try:
            __import__("numpy")
        except ImportError:
            self.skipTest("measurement requires numpy")
        measure = load("measure")
        reg, field, target = measure.current_source(self.driver)
        word = self.driver.get_register(reg)
        self.assertEqual(self.driver.get_field(field, word), 201)
        self.assertEqual(self.driver.get_field(target), 215)
        self.assertEqual(self.driver.get_field("stealth", word), 1)
        self.assertEqual(self.driver.get_field("stealth", word ^ (1 << 14)), 0)
