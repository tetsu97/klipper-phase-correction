"""measure.harmonic_lockin(): harmonics below WINDOW_BELOW_HZ read with a
detrend + Hann window (same amplitude scale, slow drift rejected), the rest
detrended and rectangular (audit #19: the offset - gravity on Z - leaked
into a lock-in over a non-integer number of periods).

    python -m unittest discover tests
"""
import os
import sys
import unittest
from types import SimpleNamespace as Stub

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load  # noqa: E402

try:
    import numpy as np
except ImportError:
    np = None

if np is not None:
    (_, _, _, _, _, _, _, measure) = load(
        "accel", "groups", "mslut", "actuators", "raw", "speeds", "plots",
        "measure")


@unittest.skipIf(np is None, "numpy needed")
class Window(unittest.TestCase):
    def signal(self, drift):
        n = 2000
        th = np.linspace(0.0, 2 * np.pi * 23.3, n)   # 23.3 cycles
        x = np.linspace(-1.0, 1.0, n)
        a = 2.0 * np.cos(th + 0.6) + 0.5 * np.cos(2 * th - 1.0) \
            + drift * (x + 0.8 * np.cos(np.pi * x))
        return a, th

    def test_detrend_matches_linear_fit(self):
        rng = np.random.RandomState(317)
        for n in (0, 1, 2, 3, 10, 639, 2048, 4097):
            x = np.arange(n, dtype=float)
            samples = rng.normal(size=(n, 6))[:, ::2] + 9800 + x[:, None]
            for a in (samples, samples[:, 0]):
                original = a.copy()
                if n < 3:
                    expected = original
                else:
                    slope, offset = np.polyfit(x, a, 1)
                    t = x if a.ndim == 1 else x[:, None]
                    expected = a - (slope * t + offset)
                np.testing.assert_allclose(measure.detrend(a), expected,
                                           rtol=0, atol=1e-9)
                np.testing.assert_array_equal(a, original)

    def test_projection_of_strided_xyz_includes_z(self):
        rows = np.random.RandomState(3).normal(size=(5213, 4))
        for xyz in (rows[:, 1:], rows[:5, 1:].copy()):
            for u in ([0.5, -0.5, 0.0], [-0.12, 0.37, 1.08]):
                projected = measure.signal_analysis.project_xyz(xyz, u)
                np.testing.assert_allclose(projected, xyz @ u, atol=1e-14)

    def test_amplitude_and_drift(self):
        a, th = self.signal(30.0)
        z = measure.harmonic_lockin(a, th, [1, 2], 25.0)   # H1 25, H2 50 Hz
        self.assertAlmostEqual(abs(z[1]), 2.0, delta=0.15)
        self.assertAlmostEqual(np.angle(z[1]), 0.6, delta=0.05)
        rect = 2.0 * np.mean(a * np.exp(-1j * th))
        # the slow drift leaks into the rectangular H1, not the windowed one
        self.assertGreater(abs(rect - 2.0 * np.exp(0.6j)),
                           5 * abs(z[1] - 2.0 * np.exp(0.6j)))
        # H2 at 50 Hz: rectangular over the detrended samples
        self.assertEqual(z[2], 2.0 * np.mean(measure.detrend(a)
                                             * np.exp(-2j * th)))

    def test_three_axes(self):
        a, th = self.signal(5.0)
        z = measure.harmonic_lockin(np.c_[a, -a, 2 * a], th, [1], 25.0)
        z1 = measure.harmonic_lockin(a, th, [1], 25.0)[1]
        np.testing.assert_allclose(z[1], [z1, -z1, 2 * z1], rtol=1e-12)

    def test_fast_offset_rejected(self):
        # 100 Hz, 23.3 periods: a gravity offset (Z) does not leak in
        a, th = self.signal(0.0)
        z = measure.harmonic_lockin(a + 9810.0, th, [1, 2], 100.0)
        self.assertAlmostEqual(abs(z[1]), 2.0, delta=0.01)
        # (H2 carries the usual rectangular leakage of H1, not the offset)
        z0 = measure.harmonic_lockin(a, th, [2], 100.0)[2]
        self.assertAlmostEqual(abs(z[2] - z0), 0.0, delta=1e-6)
        rect = 2.0 * np.mean((a + 9810.0) * np.exp(-1j * th))
        self.assertGreater(abs(rect - z[1]), 10.0)    # it did before



@unittest.skipIf(np is None, "numpy needed")
class StepHistory(unittest.TestCase):
    """Kalico bleeding-edge reports the nearest step, mainline the last one
    emitted (tests/history_probe.py); past_positions() gives the last one
    on both."""

    class Stepper:
        def __init__(self, nearest, interval=1e-4, sdir=1):
            self.nearest, self.i, self.sdir = nearest, interval, sdir

        def get_step_dist(self):
            return 0.003125

        def get_past_mcu_position(self, t):
            k = t / self.i                  # steps at 0, i, 2i, ...
            n = int(np.floor(k + 0.5)) if self.nearest else int(np.floor(k))
            return self.sdir * (n + 1)

    def test_both_conventions_give_the_last_step(self):
        v = 0.003125 / 1e-4                 # motor mm/s: a step per 100 us
        t = 0.0101037 + np.arange(977) * 1.0031e-5    # off the step grid
        for sdir in (1, -1):
            last = measure.past_positions(self.Stepper(False, sdir=sdir), t,
                                          v, "last-edge")
            raw = measure.past_positions(self.Stepper(True, sdir=sdir), t,
                                         v, "last-edge")
            fixed = measure.past_positions(self.Stepper(True, sdir=sdir), t,
                                           v, "nearest-edge")
            self.assertGreater(np.mean(raw != last), 0.4)    # half ahead
            np.testing.assert_array_equal(fixed, last)


@unittest.skipIf(np is None, "numpy needed")
class AccelIntegrity(unittest.TestCase):
    """Kalico review: a non-critical accelerometer MCU that drops out, and
    lost samples."""

    def setUp(self):
        self.events = []
        self.rows = [(i / 3200., 0., 1., 2.) for i in range(60)]
        self.mcu = Stub(is_non_critical=True, get_name=lambda: "head")
        self.client = Stub(get_samples=lambda: self.rows,
                           finish_measurements=lambda: self.events.append("end"))
        chip = Stub(mcu=self.mcu, start_internal_client=lambda: self.client)
        self.m = Stub(chip=chip, chip_name="custom", members=["x"],
                      accel=1500., un=1.)
        r = self.r = measure.Runner.__new__(measure.Runner)
        r.pc = Stub(stop_request=False, mcu_drops={"head": 0})
        r.p_mode = "calibration"
        r.gcmd = Stub(error=RuntimeError)
        r.travel_speed, r.travel_accel = 90., 2000.
        r.motor_point = lambda m, s: [s, 0., None]
        r.toolhead = Stub(manual_move=lambda *a: None, wait_moves=lambda: None,
                          dwell=lambda t: None, set_max_velocities=lambda *a:
                          self.events.append(a[1]))
        r.stroke = lambda *a: self.events.append("stroke")
        r.tx_bytes = lambda m: 0
        r.poll_current = lambda m: ({}, lambda: self.events.append("unpoll"))

    def test_disconnect_and_reconnect_inside_a_stroke(self):
        self.mcu._reconnecting = True
        with self.assertRaisesRegex(RuntimeError, "is disconnected"):
            self.r.cruise(self.m, 60., 1, 10.)
        self.assertEqual(self.events, [])
        self.mcu._reconnecting = False
        self.r.stroke = lambda *a: self.r.pc.mcu_drops.update(head=2)
        with self.assertRaisesRegex(RuntimeError, "disconnected during"):
            self.r.cruise(self.m, 60., 1, 10.)
        self.assertEqual(self.events, [1500., "end", 2000., "unpoll"])

    def test_icm_rate_and_spectral_cutoff(self):
        verify, quality = load("verify", "quality")
        for nominal, measured, limit in [(8000, 7908, 2965.5), (16000, 15816, 3979.)]:
            self.m.chip_name = "icm426xx head"
            self.m.chip.data_rate = nominal
            ideal = np.arange(measured) / measured
            t = np.round(ideal, 6)
            a = 40*np.sin(2*np.pi*2800*ideal)
            self.rows = list(zip(t, a, a, a))
            fs = self.r._sample_rate(self.m)
            self.assertAlmostEqual(fs, measured, places=1)
            cap = measure.CaptureData(t, a, t, t, self.m.chip_name)
            self.assertAlmostEqual(cap.limit_hz, limit, places=1)
            f, disp = verify.Verification.disp_spectrum(cap, np.arange(len(t)))
            self.assertLessEqual(max(f), limit+.02)
            self.assertAlmostEqual(f[disp.argmax()], 2800., places=1)
            self.m.fs = fs
            self.assertEqual(measure.Motor.fmax(self.m), cap.limit_hz)
            row = dict(h=8, dir=1, speed=200, ok=True)
            cov = quality.coverage([row], [200, 400], .8, fs, self.m.chip_name)
            self.assertEqual(cov[0]["status"], "sensor_limit")

    def test_icm_cruise_records_actual_rate_and_limit(self):
        raw = load("raw")
        m = self.m
        m.name, m.chip_name, m.period = "x", "icm426xx lab", .8
        m.chip.data_rate = 16000
        m.u = [1., 0., 0.]
        stepper = Stub(get_step_dist=lambda: .003125,
                       get_past_mcu_position=lambda t: round(t*280/.003125))
        m.st = Stub(stepper=stepper, reference=lambda: (0, 0.),
                    dir_sign=lambda: 1, phases=lambda: 256)
        self.r.raw = raw.RawStore()
        t = np.arange(7908)/15816.
        self.rows = list(zip(np.round(t, 6), 100*np.cos(2*np.pi*2800*t), t, t))
        cap = self.r.cruise(m, 280., 1, 140.)
        saved, = self.r.raw.cruises
        self.assertAlmostEqual(saved["fs"], 15816., places=1)
        self.assertEqual(saved["limit_hz"], 3979.)
        self.assertAlmostEqual(cap.fs, m.fs)
        self.assertEqual(len(cap.t), 7908)
        self.assertEqual(self.events[-1], "unpoll")

    def test_icm_rejects_bad_capture(self):
        self.m.chip_name = "icm426xx"
        self.m.chip.data_rate = 16000
        good = [(round(i/15816., 6), 0., 1., 2.) for i in range(500)]
        for self.rows in (self.rows, good[:5]+good[6:], good[:6]+good[5:],
                          good[::-1]):
            with self.assertRaisesRegex(RuntimeError, "icm426xx"):
                self.r._sample_rate(self.m)
        self.rows = good
        for flag in ("rate", "overflow"):
            self.m.chip.warned = {flag}
            with self.assertRaisesRegex(RuntimeError, "FIFO"):
                self.r.cruise(self.m, 60., 1, 10.)
        self.m.chip.warned = set()
        self.m.chip.last_error_count = 1
        with self.assertRaisesRegex(RuntimeError, "invalid samples"):
            self.r._sample_rate(self.m)

    def test_bad_sensor_readings(self):
        for row in ((float("nan"), 1., 2., 3.), (0., 1., float("inf"), 3.),
                    (0., 1.), (0., None, 2., 3.)):
            with self.subTest(row=row):
                self.rows[0] = row
                with self.assertRaisesRegex(RuntimeError, "invalid.*custom"):
                    self.r._sample_rate(self.m)
                with self.assertRaisesRegex(RuntimeError, "invalid.*custom"):
                    self.r.cruise(self.m, 60., 1, 10.)

    def test_repeated_timestamps_and_empty_capture(self):
        for self.rows in ([], [self.rows[0]] * 60):
            with self.assertRaisesRegex(RuntimeError, "custom"):
                self.r._sample_rate(self.m)
            with self.assertRaisesRegex(RuntimeError, "custom"):
                self.r.cruise(self.m, 60., 1, 10.)

    def test_failed_poll_setup_closes_sensor_and_removes_first_timer(self):
        def register(poll, now):
            if self.events:
                raise RuntimeError("timer failure")
            self.events.append("registered")
            return "unregistered"

        reactor = Stub(register_timer=register, NOW=0.,
                       unregister_timer=self.events.append)
        self.r.printer = Stub(get_reactor=lambda: reactor)
        fields = Stub(lookup_register=lambda n, d=None:
                      "DRV_STATUS" if n == "stealth" else d)
        st = Stub(tmc=Stub(fields=fields), stepper=Stub(get_mcu=lambda: self.mcu))
        self.m.members = ["x", "y"]
        self.r.pc.steppers = {"x": st, "y": st}
        del self.r.poll_current
        with self.assertRaisesRegex(RuntimeError, "timer failure"):
            self.r.cruise(self.m, 60., 1, 10.)
        self.assertEqual(self.events, ["registered", "unregistered", "end",
                                       2000.])

    def test_failed_sensor_cleanup_still_restores_acceleration(self):
        def fail():
            raise RuntimeError("sensor failure")
        self.client.finish_measurements = fail
        with self.assertRaisesRegex(RuntimeError, "sensor failure"):
            self.r.cruise(self.m, 60., 1, 10.)
        self.assertEqual(self.events, [1500., "stroke", 2000., "unpoll"])

    def test_accel_mcu(self):
        class Mcu:
            is_non_critical = True
            non_critical_disconnected = False

            def get_name(self):
                return "toolboard"

        class Chip:
            pass
        chip = Chip()
        self.assertIsNone(measure.accel_mcu(chip))      # Klipper: none
        chip.mcu = Mcu()
        self.assertIs(measure.accel_mcu(chip), chip.mcu)
        self.assertFalse(measure.mcu_down(chip.mcu))
        chip.mcu._reconnecting = True
        self.assertTrue(measure.mcu_down(chip.mcu))
        chip.mcu.is_non_critical = False
        self.assertIsNone(measure.accel_mcu(chip))

    def test_sample_gap(self):
        t = np.arange(0.0, 1.0, 1 / 3200.0)
        gap, med = measure.sample_gap(t, 0.1, 0.9)
        self.assertAlmostEqual(med, 1 / 3200.0)
        self.assertLess(gap, 2 * med)
        t = np.concatenate([t[:1000], t[1100:]])     # 31 ms lost
        gap, med = measure.sample_gap(t, 0.1, 0.9)
        self.assertGreater(gap, 0.03)
        self.assertEqual(measure.sample_gap(t, 2.0, 3.0), (0.0, 0.0))


@unittest.skipIf(np is None, "needs numpy")
class DenseXYZ(unittest.TestCase):
    def test_xyz_against_independent_channels(self):
        sa = load("signal_analysis")
        rng = np.random.default_rng(20261231)
        for fs in (3067, 8000, 15816, 32000):
            xyz = rng.normal(size=(fs, 6))[:, ::2]
            xyz[:, 2] += 9806.
            theta = np.arange(fs)*(-2*np.pi*35.1/fs) + 2.4
            hs = [1, 2, 4, 6, 8, 10, 12]
            got, noise = sa.lockin(xyz, theta, hs, 35.1, 3979, True)
            for i, a in enumerate(xyz.T):
                expected, floor = sa.lockin(a, theta, hs, 35.1, 3979)
                for h in hs:
                    self.assertAlmostEqual(got[h][i], expected[h], places=11)
                self.assertAlmostEqual(noise[i], floor, places=11)
            _, pooled = sa.lockin(xyz, theta, hs, 35.1, 3979)
            self.assertAlmostEqual(pooled, np.sqrt(np.mean(noise**2)))


if __name__ == "__main__":
    unittest.main()
