"""Driver fingerprint (Kalico review): the current scaling behind
run_current is recorded; profiles of older versions without it stay
valid.

    python -m unittest discover tests
"""
import os
import sys
import types
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
if "chelper" not in sys.modules:              # core imports it (klippy)
    sys.modules["chelper"] = types.ModuleType("chelper")
from _pc import load  # noqa: E402

stepper, profiles = load("stepper", "profiles")

REGS = {"mres": 4, "toff": 3, "hstrt": 5, "hend": 2, "tbl": 2, "chm": 0,
        "irun": 24, "globalscaler": 180, "en_pwm_mode": 0}


class Fields:
    def __init__(self, regs):
        self.regs = regs

    def lookup_register(self, name, default=None):
        return "R" if name in self.regs else default

    def get_field(self, name):
        return self.regs[name]


class Tmc:
    def __init__(self, regs):
        self.fields = Fields(regs)

    def get_phase_offset(self):
        return None, 0

    def get_status(self, eventtime):
        return {"run_current": 1.293}


class St:
    def get_step_dist(self):
        return 0.003125

    def get_dir_inverted(self):
        return (False, 0)


def fp(regs, driver="tmc5160"):
    cs = stepper.CorrectedStepper.__new__(stepper.CorrectedStepper)
    cs.stepper, cs.tmc = St(), Tmc(regs)
    cs.phases = lambda: 1024
    cs.driver_name = lambda: driver
    return cs.fingerprint()


class Fingerprint(unittest.TestCase):
    def test_current_scaling_recorded(self):
        f = fp(REGS)
        self.assertEqual((f["irun"], f["globalscaler"]), (24, 180))
        self.assertNotIn("current_range", f)        # 5160: no such field

    def test_same_amps_other_scaling(self):
        old = fp(REGS)
        new = fp(dict(REGS, irun=31, globalscaler=139))
        self.assertEqual(new["run_current"], old["run_current"])
        diff = profiles.fingerprint_diff(old, new)
        self.assertIn("irun 24->31", diff)
        self.assertIn("globalscaler 180->139", diff)

    def test_older_profile_still_valid(self):
        saved = {k: v for k, v in fp(REGS).items()
                 if k not in ("irun", "globalscaler")}
        self.assertEqual(profiles.fingerprint_diff(saved, fp(REGS)), [])


class StealthOnly(unittest.TestCase):
    PI = {"cur_p": 0, "cur_i": 0, "angle_p": 0, "angle_i": 0}

    def test_regulator_ignored_in_spreadcycle(self):
        # a 0.13 profile of a TMC5262 in spreadCycle recorded the
        # regulator gains (0: never written); Klipper PR #7408 sets them
        f = fp(dict(REGS, **self.PI), "tmc5262")
        self.assertNotIn("cur_p", f)
        saved = dict(f, **self.PI)
        now = fp(dict(REGS, cur_p=64, cur_i=10, angle_p=50, angle_i=20),
                 "tmc5262")
        self.assertEqual(profiles.fingerprint_diff(saved, now), [])

    def test_regulator_counts_in_stealthchop(self):
        r = dict(REGS, en_pwm_mode=1, tpwmthrs=117, sg4_angle_offset=1,
                 **self.PI)
        saved = fp(r, "tmc2240")
        self.assertEqual(saved["sg4_angle_offset"], 1)
        now = fp(dict(r, sg4_angle_offset=0), "tmc2240")
        self.assertIn("sg4_angle_offset 1->0",
                      profiles.fingerprint_diff(saved, now))
        # the TMC5262 regulator in stealthChop
        r = dict(REGS, en_pwm_mode=1, cur_p=64, cur_i=10, angle_p=50,
                 angle_i=20)
        saved = fp(r, "tmc5262")
        now = fp(dict(r, cur_p=32), "tmc5262")
        self.assertIn("cur_p 64->32", profiles.fingerprint_diff(saved, now))

    def test_sg4_only_with_a_switch(self):
        # stealthChop at every speed (TPWMTHRS 0): never switches into
        # spreadCycle, sg4_angle_offset does nothing
        r = dict(REGS, en_pwm_mode=1, tpwmthrs=0, sg4_angle_offset=1)
        self.assertNotIn("sg4_angle_offset", fp(r, "tmc2240"))
        r = dict(r, tpwmthrs=117)
        self.assertIn("sg4_angle_offset", fp(r, "tmc2240"))

    def test_older_report_missing_keys(self):
        # REFIT compares the current provenance against an older report:
        # keys the report never recorded are not differences
        now = fp(dict(REGS, multistep_filt=1), "tmc2209")
        old = dict(now)
        del old["multistep_filt"]
        self.assertEqual(profiles.fingerprint_diff(now, old, both=True), [])
        self.assertEqual(profiles.fingerprint_diff(old, now, both=True), [])
        self.assertTrue(profiles.fingerprint_diff(
            now, dict(now, multistep_filt=0), both=True))
        # the live check keeps a key the driver no longer reports
        self.assertTrue(profiles.fingerprint_diff(now, old))

    def test_filter_recorded_edges_not(self):
        f = fp(dict(REGS, multistep_filt=1, dedge=1), "tmc2209")
        self.assertEqual(f["multistep_filt"], 1)
        # dedge follows the MCU build; a 0.14 development profile with it
        # stays valid
        self.assertNotIn("dedge", f)
        self.assertEqual(profiles.fingerprint_diff(dict(f, dedge=1), f), [])

    def test_2660_vsense_not_recorded(self):
        # the TMC2660 current helper switches VSENSE with the idle current
        self.assertNotIn("vsense", fp(dict(REGS, vsense=1), "tmc2660"))
        self.assertIn("vsense", fp(dict(REGS, vsense=1), "tmc2130"))


if __name__ == "__main__":
    unittest.main()
