# Unit tests for the axes check (measure.py), the live view summary
# (live.py) and the raw data file (raw.py).  They need numpy and are
# skipped without it (the nightly run uses the klippy environment):
#   python3 -m unittest tests/test_checks.py
import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load  # noqa: E402

try:
    import numpy as np
except ImportError:
    np = None

if np is not None:
    _, _, _, _, raw, _, _, measure, live = load(
        "accel", "groups", "mslut", "actuators", "raw", "speeds", "plots",
        "measure", "live")

PERIOD = 0.8
FS = 3200.0


def stroke(v, along, across, z, u=(1.0, 0.0), seconds=1.0, noise=0.0,
           seed=1):
    """Accelerations of a stroke at motor speed v whose H1 displacement is
    along/across/z um in those directions; u: motor direction (XY)."""
    rng = np.random.default_rng(seed)
    t = np.arange(0, seconds, 1.0 / FS)
    theta = 2 * math.pi * v * t / PERIOD
    w = 2 * math.pi * v / PERIOD
    e = np.array(u, dtype=float) / np.linalg.norm(u)
    p = np.array([-e[1], e[0]])

    def acc(um):      # x(t) = um sin(theta) -> a = -w^2 x  (mm/s^2)
        return -w * w * um / 1000.0 * np.sin(theta)
    a_al, a_ac, a_z = acc(along), acc(across), acc(z)
    xyz = np.stack([a_al * e[0] + a_ac * p[0], a_al * e[1] + a_ac * p[1],
                    a_z], axis=1)
    xyz += rng.normal(0.0, noise, xyz.shape)
    return xyz, theta


@unittest.skipIf(np is None, "numpy not installed")
class AxesLockin(unittest.TestCase):
    def test_components(self):
        for u in ((1.0, 0.0), (1.0, 1.0), (0.3, -1.0)):
            xyz, th = stroke(40.0, 3.0, 1.0, 0.5, u=u)
            r = measure.axes_lockin(xyz, th, list(u) + [0.0], [1, 2, 4, 8],
                                    40.0, PERIOD, 1200.0)
            self.assertAlmostEqual(r["along"], 3.0, places=2)
            self.assertAlmostEqual(r["across"], 1.0, places=2)
            self.assertAlmostEqual(r["z"], 0.5, places=2)
            self.assertLess(r["along_noise"], 0.01)

    def test_swapped_corexy_axis_sign(self):
        # CoreXY motor A runs along (1, 1); an axes_map with one sign wrong
        # reports the motion along (1, -1): all of it "across"
        xyz, th = stroke(40.0, 2.0, 0.2, 0.1, u=(1.0, 1.0))
        xyz[:, 1] *= -1
        r = measure.axes_lockin(xyz, th, [1.0, 1.0, 0.0], [1, 2, 4, 8],
                                40.0, PERIOD, 1200.0)
        self.assertGreater(r["across"], 5 * r["along"])


@unittest.skipIf(np is None, "numpy not installed")
class AxesVerdict(unittest.TestCase):
    def pts(self, along, across, z, n=5, noise=0.05):
        return [{"along": along, "across": across, "z": z,
                 "along_noise": noise, "across_noise": noise,
                 "z_noise": noise} for _ in range(n)]

    def test_ok(self):
        r = measure.axes_verdict(self.pts(3.0, 0.8, 0.5))
        self.assertEqual(r["warn"], [])
        self.assertEqual(r["points"], 5)

    def test_across_and_z(self):
        self.assertEqual(measure.axes_verdict(self.pts(0.5, 3.0, 0.2))
                         ["warn"], ["across"])
        self.assertEqual(measure.axes_verdict(self.pts(0.5, 0.2, 3.0))
                         ["warn"], ["z"])

    def test_weighted_by_amplitude(self):
        # strong motor harmonics at low speed decide, not the weak
        # resonance-dominated strokes at high speed
        pts = self.pts(9.0, 4.0, 5.0, n=3) + self.pts(1.0, 1.0, 2.0, n=3)
        r = measure.axes_verdict(pts)
        self.assertEqual(r["warn"], [])
        self.assertLess(r["z_ratio"], 1.0)

    def test_too_few_or_noise(self):
        self.assertIsNone(measure.axes_verdict(self.pts(3, 1, 1, n=2)))
        self.assertIsNone(measure.axes_verdict(
            self.pts(0.01, 0.05, 0.01, noise=0.1)))


@unittest.skipIf(np is None, "numpy not installed")
class Live(unittest.TestCase):
    def test_state(self):
        s = [live.live_state(i, 2, "alternate") for i in range(8)]
        self.assertEqual(s, ["off", "off", "on", "on"] * 2)
        self.assertEqual(live.live_state(3, 2, "on"), "on")
        # audit #22: odd SWITCH - each state both directions (+ on even
        # strokes) equally over 4 x SWITCH strokes
        for sw in (1, 3, 5):
            n = 4 * sw
            dirs = {"off": [], "on": []}
            for i in range(n):
                dirs[live.live_state(i, sw, "alternate")].append(i % 2)
            for st in ("off", "on"):
                self.assertEqual(len(dirs[st]), n // 2)
                self.assertEqual(dirs[st].count(0), n // 4, (sw, st))
        self.assertEqual([live.live_state(i, 1, "alternate")[:2]
                          for i in range(4)], ["of", "on", "on", "of"])

    def test_summary(self):
        pts = [("off", {1: 3.0, 2: 4.0, 8: None}),
               ("off", {1: 3.0, 2: 4.0, 8: None}),
               ("on", {1: 0.3, 2: 0.4, 8: None})]
        s = live.live_summary(pts, [1, 2, 8])
        self.assertEqual(s["n"], {"off": 2, "on": 1})
        self.assertAlmostEqual(s["total"]["off"], 5.0)
        self.assertAlmostEqual(s["total"]["on"], 0.5)
        self.assertAlmostEqual(s["total"]["change"], -0.9)
        self.assertIsNone(s["off"]["8"])

    def test_summary_one_state(self):
        s = live.live_summary([("off", {1: 2.0})], [1])
        self.assertIsNone(s["total"]["on"])
        self.assertIsNone(s["total"]["change"])


@unittest.skipIf(np is None, "numpy not installed")
class Raw(unittest.TestCase):
    def test_time_column_does_not_retain_capture(self):
        samples = np.ones((1024, 4), dtype=np.float64)
        st = raw.RawStore()
        st.add({}, samples[:, 0], samples[:, 1:], np.zeros(1024),
               np.zeros(1024))
        for a in st.arrays.values():
            self.assertFalse(np.shares_memory(a, samples))
        self.assertEqual(st.size, sum(a.nbytes for a in st.arrays.values()))

    def test_high_rate_lossless_and_owned(self):
        st = raw.RawStore()
        a = np.random.default_rng(16).normal(size=(4096, 6))
        a[:, 0] = 1000 + np.arange(len(a)) / 15816
        a[0, 4], a[2, 5] = -0., np.nan
        source = (a[:, 0], a[:, 1:4], a[:, 4], a[:, 5])
        expected = [x.astype(dtype) for x, dtype in zip(
            source, (np.float64, np.float32, np.float64, np.float32))]
        self.assertTrue(st.add({"fs": 15816}, *source))
        a[:] = 0
        st._packer.join(10)
        self.assertFalse(st._packer.is_alive())
        with tempfile.TemporaryDirectory() as d:
            path = st.write(os.path.join(d, "raw.npz"), "verify", "x", {},
                            background=True)
            st.thread.join(10)
            index, data = raw.load(path)
        self.assertLess(st.size, st.expanded)
        self.assertEqual(st.size, sum(x.nbytes for x in st.arrays.values()))
        self.assertEqual(index["format"], 1)
        for key, want in zip(("t", "acc", "theta", "pos"), expected):
            got = data[0][key]
            self.assertEqual((got.dtype, got.shape), (want.dtype, want.shape))
            self.assertEqual(got.tobytes(), want.tobytes())

    def test_high_rate_expansion_cap_and_sticky_truncation(self):
        n = 2048
        st = raw.RawStore(limit=2*n*raw.BYTES_PER_SAMPLE)
        a = np.zeros((n, 4))
        for i in range(4):
            self.assertTrue(st.add({"fs": 16000}, a[:, 0], a[:, 1:], a[:, 0], a[:, 0]))
            st._packer.join(10)
        for length in (n, 1):
            t = a[:length, 0]
            self.assertFalse(st.add({"fs": 16000}, t, a[:length, 1:], t, t))
        self.assertEqual(len(st.arrays), 16)
        self.assertEqual(st.expanded, 2*st.limit)
        self.assertLess(st.size, st.limit)

    def test_busy_packer_does_not_queue_or_block_write(self):
        from unittest.mock import patch
        import threading
        gate = threading.Event()
        st = raw.RawStore()
        t = np.ones(2048)
        with patch.object(raw, "_pack", side_effect=lambda *args: gate.wait(10)) as pack:
            try:
                for i in range(2):
                    st.add({"fs": 16000}, t*i, np.zeros((len(t), 3)), t, t)
                with tempfile.TemporaryDirectory() as d:
                    path = st.write(os.path.join(d, "raw.npz"), "verify", "x", {})
                    index, data = raw.load(path)
                self.assertTrue(st._packer.is_alive())
                self.assertEqual(pack.call_count, 1)
                self.assertFalse(index["truncated"])
                self.assertEqual([x["t"][0] for x in data], [0., 1.])
            finally:
                gate.set()
                st._packer.join(10)

    def test_pack_failure_and_atomic_write_failure(self):
        from unittest.mock import patch
        st = raw.RawStore()
        t = np.ones(2048)
        with patch.object(raw, "_Packed", side_effect=ValueError), self.assertLogs(level="WARNING"):
            st.add({"fs": 16000}, t, np.zeros((len(t), 3)), t, t)
            st._packer.join(10)
        with tempfile.TemporaryDirectory() as d:
            path = st.write(os.path.join(d, "raw.npz"), "verify", "x", {})
            self.assertEqual(st.size, st.expanded)
            with patch.object(raw.os, "replace", side_effect=OSError), self.assertRaises(OSError):
                st.write(path, "verify", "y", {})
            self.assertFalse(os.path.exists(path + ".tmp"))
            self.assertEqual(raw.load(path)[0]["session"], "x")

    def test_rate_and_length_gate(self):
        st = raw.RawStore()
        for fs, n in ((3200, 2048), (16000, 50), (16000, raw.PACK_MAX_SAMPLES + 1)):
            t = np.ones(n)
            st.add({"fs": fs}, t, np.zeros((n, 3)), t, t)
            self.assertIsNone(st._packer)

    def test_roundtrip_and_limit(self):
        st = raw.RawStore(limit=3 * 1000 * raw.BYTES_PER_SAMPLE)
        for i in range(4):
            t = np.arange(1000) / FS + i
            kept = st.add({"stepper": "stepper_x", "speed": 40.0, "dir": 1,
                           "tag": {"arm": "off"}}, t, np.ones((1000, 3)) * i,
                          t * 3.0, t * 0.5)
            self.assertEqual(kept, i < 3)
        self.assertTrue(st.truncated)
        with tempfile.TemporaryDirectory() as d:
            path = st.write(os.path.join(d, "raw-verify-x.npz"), "verify",
                            "x", {"plugin": "test"})
            index, data = raw.load(path)
        self.assertEqual(len(data), 3)
        self.assertTrue(index["truncated"])
        self.assertEqual(index["cruises"][2]["samples"], 1000)
        self.assertEqual(index["cruises"][0]["tag"], {"arm": "off"})
        self.assertEqual(data[2]["acc"].dtype, np.float32)
        self.assertAlmostEqual(float(data[2]["acc"][0, 1]), 2.0)
        self.assertAlmostEqual(float(data[1]["theta"][0]), 3.0)

    def test_background_write(self):
        # written in a thread (the reactor must not stall); same file
        st = raw.RawStore()
        t = np.arange(1000) / FS
        st.add({"stepper": "stepper_x", "speed": 40.0, "dir": 1}, t,
               np.ones((1000, 3)), t, t)
        with tempfile.TemporaryDirectory() as d:
            path = st.write(os.path.join(d, "raw-calibration-x.npz"),
                            "calibration", "x", {}, background=True)
            st.thread.join(30)
            self.assertFalse(st.thread.is_alive())
            self.assertFalse(os.path.exists(path + ".tmp"))
            index, data = raw.load(path)
        self.assertEqual(index["type"], "calibration")
        self.assertEqual(len(data[0]["t"]), 1000)

    def test_background_write_error_logged(self):
        st = raw.RawStore()
        t = np.arange(10) / FS
        st.add({"stepper": "stepper_x"}, t, np.ones((10, 3)), t, t)
        with self.assertLogs(level="ERROR"):
            st.write("/nonexistent-dir/raw.npz", "verify", "x", {},
                     background=True)
            st.thread.join(30)


if __name__ == "__main__":
    unittest.main()
