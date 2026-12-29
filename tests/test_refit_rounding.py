# Live calibration can return numpy scalars. REFIT reads native complex.
import os
import sys
import unittest

try:
    import numpy as np
except ImportError:
    np = None

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load  # noqa: E402

models = load("models")


@unittest.skipIf(np is None, "numpy needed")
class TableRounding(unittest.TestCase):
    def test_h4_low_ramp_matches_refit(self):
        def table(c):
            return models.table_model([(10., c)], [10.], 10., 4)

        c = np.complex128(.00195j)
        live = table(c)
        refitted = table(complex(c.real, c.imag))
        self.assertEqual(live[0][0], 5.)
        self.assertEqual(live, refitted)
