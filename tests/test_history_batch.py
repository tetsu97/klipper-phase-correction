import os
import sys
import unittest
from types import SimpleNamespace

try:
    import numpy as np
    import cffi
except ImportError:
    cffi = None

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load
from test_phase_sk import CC, build

if cffi:
    history = load("history")


@unittest.skipUnless(cffi and CC, "needs NumPy, CFFI and a C compiler")
class History(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.ffi = ffi = cffi.FFI()
        ffi.cdef("""
          struct packet { int step_count, add; uint64_t first_clock, last_clock;
                          int64_t start_position; unsigned int interval; };
          int phase_history_batch(const int64_t *, int, const int64_t *,
                                  double *, int);
        """)
        cls.lib = ffi.dlopen(build()._name)

    def setUp(self):
        # Newest first. Forward steps at 10, 15, 21, reverse at 35, 38, 40.
        self.packets = self.ffi.new("struct packet[]",
                                    [[-3, -1, 35, 40, 4, 4],
                                     [3, 1, 10, 21, 1, 4]])
        self.t = np.arange(5, 45)
        self.pos = 1 + np.searchsorted([10, 15, 21], self.t, side="right")
        self.pos -= np.searchsorted([35, 38, 40], self.t, side="right")
        self.stepper = SimpleNamespace(
            get_mcu=lambda: SimpleNamespace(print_time_to_clock=int),
            dump_steps=lambda *args: (self.packets, 2),
            get_past_mcu_position=lambda x: self.pos[x-5])
        self.st = SimpleNamespace(stepper=self.stepper, ffi=self.ffi, plib=self.lib)

    def lookup(self):
        return history.lookup(self.st, self.t, "last-edge")

    def test_clock_conversion_on_strided_edges_and_chunk_boundaries(self):
        # Non-integer clocks, adjusted secondary MCU and sample times
        # on both sides of step edges. Include a short final chunk.
        freq = 120000003.25
        edge = (2**44 + np.arange(5001)) / freq
        t = np.empty((len(edge), 3))
        t[:, 0] = np.nextafter(edge, -np.inf)
        t[:, 1] = edge
        t[:, 2] = np.nextafter(edge, np.inf)
        for times in t.T:
            for back in (0., .003125/2/380.):
                for offset in (0., 1.125):
                    def clock(x):
                        return int((x-offset)*freq)
                    expected = [clock(x-back) for x in times]
                    actual = history.map_times(times, clock, np.int64, back)
                    np.testing.assert_array_equal(actual, expected)
        self.assertEqual(len(history.map_times([], int, float)), 0)

    def test_edges(self):
        np.testing.assert_array_equal(self.lookup(), self.pos)

    def test_unknown_and_truncated(self):
        for mode in ("nearest-edge", None):
            self.assertIsNone(history.lookup(self.st, self.t, mode))
        for n in (0, history.MAX_RECORDS):
            self.stepper.dump_steps = lambda *args: (None, n)
            self.assertIsNone(self.lookup())

    def test_reset_or_invalid_packet(self):
        for name, value in (("start_position", 7), ("step_count", 0),
                            ("interval", 0), ("last_clock", 42), ("add", 40000)):
            old = getattr(self.packets[0], name)
            setattr(self.packets[0], name, value)
            self.assertIsNone(self.lookup())
            setattr(self.packets[0], name, old)

    def test_unsorted_or_firmware_disagrees(self):
        self.t[11] = 8
        self.assertIsNone(self.lookup())
        self.t[11] = 16
        self.pos[20] += 1
        self.assertIsNone(self.lookup())

    def test_constant_intervals_before_at_and_after_edges(self):
        for count in (1, 2, 17, 65535):
            for sign in (-1, 1):
                start, step = 2**35, 101
                edges = start + step*np.arange(count, dtype=np.int64)
                self.packets = self.ffi.new(
                    "struct packet[]",
                    [[sign*count, 0, start, int(edges[-1]), 17, step]])
                self.stepper.dump_steps = lambda *args: (self.packets, 1)
                self.t = np.sort(np.concatenate([edges-1, edges, edges+1]))
                self.pos = 17 + sign*np.searchsorted(edges, self.t, side="right")
                self.stepper.get_past_mcu_position = lambda x: (
                    17 + sign*np.searchsorted(edges, x, side="right"))
                np.testing.assert_array_equal(self.lookup(), self.pos)
