# Unit test for actuators.LutActuator with a mock TMC driver:
#   python3 -m unittest tests/test_lut_actuator.py
import os
import sys
import types
import unittest

try:
    import numpy
except ImportError:
    numpy = None

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load  # noqa: E402

mslut, actuators = load("mslut", "actuators")

REGS = {"mslut%d" % i: ("MSLUT%d" % i, 0xFFFFFFFF, 0) for i in range(8)}
REGS.update({"w0": ("MSLUTSEL", 3, 0), "w1": ("MSLUTSEL", 3, 2),
             "w2": ("MSLUTSEL", 3, 4), "w3": ("MSLUTSEL", 3, 6),
             "x1": ("MSLUTSEL", 255, 8), "x2": ("MSLUTSEL", 255, 16),
             "x3": ("MSLUTSEL", 255, 24),
             "start_sin": ("MSLUTSTART", 255, 0),
             "start_sin90": ("MSLUTSTART", 255, 16)})


class Fields:
    def __init__(self):
        self.regs = {}
        for f, v in mslut.DEFAULT.items():
            self.set_field(f, v)

    def lookup_register(self, f, default=None):
        return REGS[f][0] if f in REGS else default

    def set_field(self, f, v):
        reg, mask, sh = REGS[f]
        r = self.regs.get(reg, 0) & ~(mask << sh)
        self.regs[reg] = r | ((v & mask) << sh)
        return self.regs[reg]

    def get_field(self, f):
        reg, mask, sh = REGS[f]
        return (self.regs.get(reg, 0) >> sh) & mask


class McuTmc:
    def __init__(self):
        self.writes = []

    def set_register(self, reg, val, print_time=None):
        self.writes.append((reg, val))


class Lut(unittest.TestCase):
    def setUp(self):
        tmc = types.SimpleNamespace(fields=Fields(), mcu_tmc=McuTmc())
        self.tmc = tmc
        st = types.SimpleNamespace(tmc=tmc)
        toolhead = types.SimpleNamespace(get_last_move_time=lambda: 1.0)
        printer = types.SimpleNamespace(lookup_object=lambda n: toolhead)
        self.pc = types.SimpleNamespace(steppers={"x": st}, printer=printer)

    def test_offset_and_restore(self):
        act = actuators.LutActuator(self.pc, ["x"])
        got = act.apply_offset("x", {4: 0.008})
        self.assertAlmostEqual(got[4], 0.008, delta=0.0015)
        regs = dict(self.tmc.mcu_tmc.writes)
        self.assertEqual(len(regs), 10)          # MSLUT0..7, SEL, START
        live = dict((f, self.tmc.fields.get_field(f))
                    for f in mslut.LUT_FIELDS)
        want, _ = mslut.table({4: 0.008})
        self.assertEqual(live, dict((f, want[f]) for f in mslut.LUT_FIELDS))
        ach = mslut.achieved(live)[4][0] - mslut.achieved(mslut.DEFAULT)[4][0]
        self.assertAlmostEqual(ach, 0.008, delta=0.0015)
        n = len(self.tmc.mcu_tmc.writes)
        act.apply_offset("x", {4: 0.008})       # unchanged: no writes
        self.assertEqual(len(self.tmc.mcu_tmc.writes), n)
        act.restore("x")
        live = dict((f, self.tmc.fields.get_field(f))
                    for f in mslut.LUT_FIELDS)
        self.assertEqual(live, dict((f, mslut.DEFAULT[f])
                                    for f in mslut.LUT_FIELDS))

    def test_failed_write_is_restored(self):
        act = actuators.LutActuator(self.pc, ["x"])
        mt = self.tmc.mcu_tmc
        orig_set = mt.set_register

        def failing(reg, val, print_time=None):
            if len(mt.writes) == 1:
                raise RuntimeError("bus error")
            orig_set(reg, val, print_time)
        mt.set_register = failing
        with self.assertRaises(RuntimeError):
            act.apply_offset("x", {4: 0.008})
        mt.set_register = orig_set
        n = len(mt.writes)
        act.restore("x")                 # must rewrite the whole table
        self.assertEqual(len(mt.writes) - n, 10)
        live = dict((f, self.tmc.fields.get_field(f))
                    for f in mslut.LUT_FIELDS)
        self.assertEqual(live, dict((f, mslut.DEFAULT[f])
                                    for f in mslut.LUT_FIELDS))

    def test_absolute_over_custom_table(self):
        f, _ = mslut.table({4: 0.012})
        for k in mslut.LUT_FIELDS:
            self.tmc.fields.set_field(k, f[k])
        act = actuators.LutActuator(self.pc, ["x"])
        self.assertAlmostEqual(act.offset_of(act.orig["x"])[4], 0.012,
                               delta=0.0015)
        got = act.apply_offset("x", {4: 0.004})
        self.assertAlmostEqual(got[4], 0.004, delta=0.0015)
        self.assertAlmostEqual(act.apply_offset("x", {})[4], 0.012,
                               delta=0.0015)       # {} = original table
        with self.assertRaises(ValueError):
            mslut.table({2: 0.01})

    def test_write_marks_the_motor_unseeded(self):
        # the driver reloads the table at MSCNT 0: the next stroke has to
        # move the motor over a whole electrical period first
        self.pc.lut_unseeded = set()
        act = actuators.LutActuator(self.pc, ["x"])
        act.apply_offset("x", {})                # unchanged: nothing
        self.assertEqual(self.pc.lut_unseeded, set())
        act.apply_offset("x", {4: 0.008})
        self.assertEqual(self.pc.lut_unseeded, {"x"})

    def test_offset_sin90_blocks_the_table_tools(self):
        REGS["offset_sin90"] = ("MSLUTSTART", 255, 8)
        try:
            st = types.SimpleNamespace(tmc=self.tmc, ref_ok=True,
                                       reversed=False,
                                       ref_problem=lambda: None)
            self.assertIs(actuators.capabilities(st)["lut_static"], True)
            self.tmc.fields.set_field("offset_sin90", 3)
            self.assertIn("OFFSET_SIN90",
                          actuators.capabilities(st)["lut_static"])
        finally:
            del REGS["offset_sin90"]

    def test_seed_offset(self):
        act = actuators.LutActuator(self.pc, ["x"])
        act.apply_offset("x", {4: 0.012, "sin90": -3, "sin": 2})
        f, _ = mslut.table({4: 0.012})
        self.assertEqual(self.tmc.fields.get_field("start_sin90"),
                         f["start_sin90"] - 3)
        self.assertEqual(self.tmc.fields.get_field("start_sin"), 2)
        with self.assertRaises(ValueError):
            act.apply_offset("x", {"sin": -1})       # START_SIN is 0
        with self.assertRaises(ValueError):
            act.apply_offset("x", {"sin90": 9})
        act.restore("x")


@unittest.skipIf(numpy is None, "numpy needed")
class Sensorless(unittest.TestCase):
    def test_detect(self):
        lut_calibrate = load("lut_calibrate")
        settings = {"stepper_x": {"endstop_pin":
                                  "tmc5160_stepper_x:virtual_endstop"},
                    "stepper_y": {"endstop_pin": "^PG10"},
                    "stepper_z": {"endstop_pin": "probe:z_virtual_endstop"}}
        cf = types.SimpleNamespace(
            get_status=lambda t: {"settings": settings})
        pc = types.SimpleNamespace(
            printer=types.SimpleNamespace(lookup_object=lambda n: cf),
            reactor=types.SimpleNamespace(monotonic=lambda: 0.0))
        self.assertTrue(lut_calibrate.sensorless(pc, "stepper_x"))
        self.assertTrue(lut_calibrate.sensorless(pc, "stepper_x1"))
        self.assertFalse(lut_calibrate.sensorless(pc, "stepper_y"))
        self.assertFalse(lut_calibrate.sensorless(pc, "stepper_z1"))


if __name__ == "__main__":
    unittest.main()
