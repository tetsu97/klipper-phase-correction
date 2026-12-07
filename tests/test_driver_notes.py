# Driver settings the data sheets warn against (stepper.driver_notes):
#   python3 -m unittest tests/test_driver_notes.py
import os
import sys
import types
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
if "chelper" not in sys.modules:              # core imports it (klippy)
    sys.modules["chelper"] = types.ModuleType("chelper")
from _pc import load  # noqa: E402

stepper = load("stepper")


class Fields:
    def __init__(self, values):
        self.values = values

    def lookup_register(self, f, default=None):
        return "REG" if f in self.values else default

    def get_field(self, f, reg=None):
        return self.values[f]


def fake(module, values, period=0.8):
    tmc_cls = type("TMC", (), {"__module__": "klippy.extras." + module})
    tmc = tmc_cls()
    tmc.fields = Fields(values)
    tmc.get_phase_offset = lambda: (0, 1024)
    st = types.SimpleNamespace(tmc=tmc, period=lambda: period)
    st.driver_name = lambda: stepper.CorrectedStepper.driver_name(st)
    return st


def notes(st):
    return stepper.CorrectedStepper.driver_notes(st)


class DriverNotes(unittest.TestCase):
    def test_autotune_chopper(self):
        st = fake("tmc2209", {"toff": 1, "tbl": 1})
        self.assertEqual(len(notes(st)), 1)
        self.assertIn("TBL>=2", notes(st)[0])
        self.assertEqual(notes(fake("tmc2209", {"toff": 1, "tbl": 2})), [])
        self.assertEqual(notes(fake("tmc2209", {"toff": 3, "tbl": 1})), [])
        self.assertEqual(notes(fake("tmc5160", {"toff": 1, "tbl": 0}))[0][:6],
                         "TOFF=1")
        # the 2660 has its own blank time rule
        self.assertEqual(notes(fake("tmc2660", {"toff": 1, "tbl": 0})), [])

    def test_multistep_filter_with_dedge(self):
        st = fake("tmc2209", {"toff": 3, "tbl": 2, "multistep_filt": 1,
                              "dedge": 1})
        self.assertEqual(len(notes(st)), 1)
        self.assertIn("150 mm/s", notes(st)[0])
        self.assertEqual(notes(fake("tmc2209", {"multistep_filt": 1,
                                                "dedge": 0})), [])
        # other families describe the filter differently
        self.assertEqual(notes(fake("tmc5160", {"multistep_filt": 1,
                                                "dedge": 1})), [])


class CurrentSource(unittest.TestCase):
    def setUp(self):
        self.measure = load("measure")

    def test_sources(self):
        m = self.measure
        self.assertEqual(m.current_source(fake("tmc5160", {
            "cs_actual": 0, "irun": 31}).tmc),
            ("DRV_STATUS", "cs_actual", "irun"))
        self.assertEqual(m.current_source(fake("tmc2660", {
            "se": 0, "cs": 31}).tmc), ("REG", "se", "cs"))
        self.assertIsNone(m.current_source(fake("tmc2208", {}).tmc))

    def test_coolstep_possible(self):
        m = self.measure
        self.assertTrue(m.coolstep_possible(fake("tmc5160", {"semin": 2})))
        self.assertFalse(m.coolstep_possible(fake("tmc5160", {"semin": 0})))
        self.assertFalse(m.coolstep_possible(fake("tmc2208", {})))
        # TMC2209: CoolStep needs stealthChop
        self.assertFalse(m.coolstep_possible(fake("tmc2209", {
            "semin": 2, "en_spreadcycle": 1})))
        self.assertTrue(m.coolstep_possible(fake("tmc2209", {
            "semin": 2, "en_spreadcycle": 0})))


if __name__ == "__main__":
    unittest.main()
