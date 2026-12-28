"""Offline-only checks for the benchmark subprocess."""
import os
import socket
import sys
import time
import unittest
from types import SimpleNamespace
try:
    import numpy as np
except ImportError:
    np = None

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(sys.path[0], "..", "tools", "phase_bench"))
from _pc import load


@unittest.skipUnless(sys.platform == "linux" and np is not None, "Linux and NumPy")
class WorkerTest(unittest.TestCase):
    def setUp(self):
        import fft_worker
        self.worker = fft_worker.Worker()
        self.addCleanup(self.worker.close)
        self.cap = SimpleNamespace(acc=np.random.default_rng(42).normal(size=32000),
                                   fs=3200.)
        self.idx = (11, 31234)

    def test_partial_write_and_busy(self):
        w = self.worker
        w.socket.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4096)
        w.submit(self.cap, self.idx)
        with self.assertRaises(BufferError):
            w.submit(self.cap, self.idx)
        band = w.poll()
        while band is None:
            time.sleep(.001)
            band = w.poll()
        v = load("verify").Verification
        self.assertAlmostEqual(band, v.band_disp_um(*v.disp_spectrum(self.cap, self.idx)))
        self.assertFalse(w.pending)

    def test_crash(self):
        self.worker.proc.kill()
        self.worker.proc.wait()
        with self.assertRaises((BrokenPipeError, ConnectionResetError, EOFError)):
            self.worker.submit(self.cap, self.idx)
            self.worker.poll()

    def test_timeout(self):
        self.worker.submit(self.cap, self.idx)
        self.worker.deadline = 0
        with self.assertRaises(TimeoutError):
            self.worker.poll()
