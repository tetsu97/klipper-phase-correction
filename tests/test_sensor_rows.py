import os
import sys
import unittest
from types import SimpleNamespace
try:
    import numpy as np
except ImportError:
    np = None

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load


@unittest.skipIf(np is None, "needs numpy")
class Conversion(unittest.TestCase):
    def setUp(self):
        runner = load("measure").Runner
        self.runner = runner.__new__(runner)
        self.runner.gcmd = SimpleNamespace(error=ValueError)

    def convert(self, rows):
        return self.runner._sensor_rows(SimpleNamespace(chip_name="test"), rows)

    def test_duplicates_and_nonmonotonic(self):
        rows = [(2, 1, 0, 0), [1, 9, 8, 7], (2, 2, 0, 0)]
        expected = np.array([rows[1], rows[0], rows[2]], dtype=float)
        for data in (rows, tuple(rows), expected, expected.tolist()):
            actual = self.convert(data)
            np.testing.assert_array_equal(actual, expected)
            self.assertEqual(actual.dtype, np.float64)

    def test_metadata_and_indexed_records(self):
        expected = [(1, 2, 3, 4), (2, 5, 6, 7)]
        for data in ([expected[0], expected[1] + ("extra",)],
                     [dict(enumerate(row)) for row in expected]):
            np.testing.assert_array_equal(self.convert(data), expected)

    def test_reject_invalid(self):
        for data in ([], [(1, 2, 3), (2, 3, 4, 5, 6)], [(1, 2, 3, np.nan)],
                     [[1, np.inf, 2, 3]], [(None, 1, 2, 3)], [(1, 2, "X", 3)]):
            with self.assertRaisesRegex(ValueError, "invalid accelerometer"):
                self.convert(data)
