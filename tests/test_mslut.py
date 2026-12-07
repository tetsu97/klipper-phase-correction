# Unit tests for phase_correction/mslut.py:  python3 -m unittest tests/test_mslut.py
import math
import os
import sys
import random
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load  # noqa: E402

mslut = load("mslut")


class Mslut(unittest.TestCase):
    def test_default_is_the_datasheet_table(self):
        # TMC2130 Rev 1.16 p.32: round(248*sin(2*pi*i/1024 + pi/1024)) - 1,
        # peak 247 = START_SIN90; AN-026 lists 0, 1, 3, 4, 6, 7, 9, 10
        y = mslut.decode(mslut.DEFAULT)
        want = [int(round(248 * math.sin(2 * math.pi * i / 1024
                                         + math.pi / 1024))) - 1
                for i in range(256)]
        self.assertEqual(y[1:], want)
        self.assertEqual(y[1:9], [0, 1, 3, 4, 6, 7, 9, 10])
        self.assertEqual(max(y), mslut.DEFAULT["start_sin90"])
        self.assertEqual(mslut.problems(mslut.DEFAULT), [])
        self.assertEqual(mslut.target(), y)

    # black2 [tmc5160 stepper_x] register image as installed in printer.cfg
    # (the encoder of 2026-12-03), frozen: the reads below were taken with
    # exactly these registers
    BLACK2_X = {"mslut0": 2867508692, "mslut1": 1251302570,
                "mslut2": 608766249, "mslut3": 1065474,
                "mslut4": 4227856384, "mslut5": 3048961917,
                "mslut6": 1495881046, "mslut7": 4211234, "w0": 2, "w1": 1,
                "w2": 1, "w3": 1, "x1": 138, "x2": 255, "x3": 255,
                "start_sin": 0, "start_sin90": 247}

    def test_mscuract_reads(self):
        # DUMP_TMC MSCNT / MSCURACT at settled positions over a whole
        # period (black2, 2026-12-07): MSCNT -> (cur_a, cur_b)
        f = self.BLACK2_X
        self.assertEqual(mslut.problems(f), [])
        for mscnt, a, b in ((10, 16, 246), (106, 151, 195), (218, 239, 58),
                            (314, 230, -90), (410, 145, -200),
                            (522, -17, -247), (618, -152, -196),
                            (730, -240, -59), (810, -239, 65),
                            (918, -151, 196), (1002, -34, 245)):
            self.assertEqual(mslut.current(f, mscnt), (a, b), mscnt)

    def test_default_currents(self):
        # the power-on wave: -Q-1 for the negative half, mirrored quarters
        f = mslut.DEFAULT
        self.assertEqual(mslut.current(f, 0), (0, 247))
        self.assertEqual(mslut.current(f, 255), (247, 0))
        self.assertEqual(mslut.current(f, 256), (247, -1))
        self.assertEqual(mslut.current(f, 512), (-1, -248))

    def test_round_trip(self):
        y = mslut.decode(mslut.DEFAULT)
        self.assertEqual(mslut.decode(mslut.encode(y)), y)
        for eps in ({4: .008}, {4: -.008, 8: .004}, {8: .01}):
            try:
                y = mslut.monotone_fix(mslut.from_default(eps))
                f = mslut.encode(y)
            except ValueError:
                f, y, err = mslut.fit(mslut.from_default_real(eps), eps=eps)
                self.assertLess(err, 1.5, eps)
            self.assertEqual(mslut.decode(f), y)

    def test_every_table_is_consistent(self):
        # START_SIN90 = last entry, bit 0 = the step across zero, also for
        # H8 near the limit (the old encoder left START_SIN90 at 247 there)
        base = mslut.achieved(mslut.DEFAULT)
        for h in mslut.LUT_HARMONICS:
            for e in range(-50, 51, 2):
                f, _ = mslut.table({h: e / 1000.0})
                self.assertEqual(mslut.problems(f), [], (h, e))
                got = 1000 * (mslut.achieved(f)[h][0] - base[h][0])
                self.assertLess(abs(got - e), 2.5, (h, e, got))

    def test_limit(self):
        with self.assertRaises(ValueError):
            mslut.table({4: mslut.LUT_MAX + 0.006})
        mslut.table({4: mslut.LUT_MAX})

    def test_single_harmonic_full_range(self):
        # CALIBRATE_LUT writes one harmonic: every value up to the limit
        for h in (4, 8):
            for i in range(-50, 51):
                f, _ = mslut.table({h: i / 1000.0})
                got = mslut.achieved(f)[h][0]
                self.assertLess(abs(got - i / 1000.0), mslut.TABLE_TOL)

    def test_bad_pair_refused(self):
        # a pair inside the limit where the fit lands far off (review
        # 2026-12-07: H4 came out -76 mrad)
        with self.assertRaises(ValueError):
            mslut.table({4: 0.01122, 8: 0.03512})
        rng = random.Random(5)
        for _ in range(300):
            e = {4: rng.uniform(-.05, .05), 8: rng.uniform(-.05, .05)}
            try:
                f, _ = mslut.table(e)
            except ValueError:
                continue
            got = mslut.achieved(f)
            for h in e:
                self.assertLess(abs(got[h][0] - e[h]), mslut.TABLE_TOL)

    def test_inconsistent_seed_is_reported(self):
        f = dict(mslut.DEFAULT, start_sin90=248)
        self.assertTrue(mslut.problems(f))

    def test_zero_change(self):
        self.assertEqual(mslut.from_default({}),
                         mslut.decode(mslut.DEFAULT))


if __name__ == "__main__":
    unittest.main()
