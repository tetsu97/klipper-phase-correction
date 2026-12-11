# A correction that ends or starts while the motor moves (reference lost
# mid-print): the shift fades in small steps, it never jumps (several steps
# on one clock tick: "Invalid sequence", klippy shuts down).
#   python3 -m unittest tests/test_fade.py
import ctypes
import math
import os
import sys
import types
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
if "chelper" not in sys.modules:              # core imports it (klippy)
    sys.modules["chelper"] = types.ModuleType("chelper")
from _pc import load  # noqa: E402
try:
    import test_phase_sk as tps
except ImportError:
    tps = None

stepper, profiles = load("stepper", "profiles")
DIST = 40.0 / 200 / 256


@unittest.skipIf(tps is None or tps.CC is None, "no C compiler")
class Pending(unittest.TestCase):
    """phase_sk_pending(): the shift where step generation stands."""

    @classmethod
    def setUpClass(cls):
        cls.lib = lib = tps.build()
        d = ctypes.c_double
        for f in (lib.harness_pending, lib.harness_queue):
            f.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.POINTER(d),
                          ctypes.POINTER(d), ctypes.POINTER(d), d,
                          ctypes.c_int, d]
            f.restype = d
        lib.phase_sk_set_mute.argtypes = [ctypes.c_void_p, ctypes.c_int]
        cls.sk = sk = lib.phase_sk_alloc()
        lib.phase_sk_attach(sk, lib.harness_inner())
        lib.phase_sk_set_params(sk, 0.0, 0.0, tps.K, 1.0, 5.0, 0., 0., 0.)
        lib.phase_sk_set_harmonics(sk, 1, (ctypes.c_int * 1)(1))
        arr = d * 1
        for k in (0, 1):
            lib.phase_sk_set_table(sk, k, 0, 1, arr(10.0), arr(tps.MAG),
                                   arr(0.3))

    # accelerate to 100 mm/s, cruise, stop
    MOVES = [(0.05, 0.0, 2000.0), (0.1, 100.0, 0.0), (0.05, 100.0, -2000.0)]

    def call(self, f, idx, t):
        d = ctypes.c_double * len(self.MOVES)
        c = [d(*[m[k] for m in self.MOVES]) for k in range(3)]
        return f(self.sk, len(self.MOVES), *c, 5.0, idx, t)

    def test_shift_of_the_motion(self):
        seen = 0.0
        start = [5.0, 7.5, 17.5]
        for i, (mt, v, a) in enumerate(self.MOVES):
            for k in range(20):
                t = mt * k / 20.0
                inner = start[i] + (v + a / 2 * t) * t
                want = abs(self.call(self.lib.harness_queue, i, t) - inner)
                got = self.call(self.lib.harness_pending, i, t)
                self.assertAlmostEqual(got, want, delta=1e-9, msg=(i, t))
                seen = max(seen, got)
        self.assertGreater(seen, 0.9 * tps.MAG)

    def test_none_at_rest(self):
        # past the last move (the state after a flush), and muted
        for t in (0.05, 0.06, 5.0):
            self.assertAlmostEqual(self.call(self.lib.harness_pending, 2, t),
                                   0.0, delta=1e-12)
        self.lib.phase_sk_set_mute(self.sk, 1)
        try:
            self.assertEqual(self.call(self.lib.harness_pending, 1, 0.03), 0)
        finally:
            self.lib.phase_sk_set_mute(self.sk, 0)


class Fake:
    """A CorrectedStepper over fakes: the C side keeps the gain it got, the
    shift is gain * PEAK while the motor moves."""
    PEAK = 0.14             # rad

    def __init__(self):
        st = self.st = stepper.CorrectedStepper.__new__(
            stepper.CorrectedStepper)
        t = profiles.empty_tables([1])
        for d in (0, 1):
            t[d][1] = [(20.0, self.PEAK, 0.0)]
        self.moving, self.ref, self.c_gain = True, (0, 0.0), 0.0
        self.sk, self.jumps, self.shift_was = "inner", [], 0.0
        k = st.k = 2 * math.pi / 0.8

        def set_table(w, d, slot, n, v, m, p):
            self.c_gain = m[0] * k / self.PEAK
            return 0
        st.plib = types.SimpleNamespace(
            phase_sk_set_harmonics=lambda *a: 0, phase_sk_set_table=set_table,
            phase_sk_presync=lambda w: 0, phase_sk_detach=lambda w: None,
            phase_sk_attach=lambda w, i: None, phase_sk_lookback=lambda: 2e-5,
            phase_sk_set_params=lambda *a: None,
            phase_sk_set_mute=lambda *a: None,
            phase_sk_pending=lambda w: self.c_gain * self.PEAK / k
            if self.moving else 0.0)
        st.flib = types.SimpleNamespace(
            syncemitter_get_stepper_kinematics=lambda se: self.sk,
            syncemitter_set_stepper_kinematics=lambda se, x: setattr(
                self, "sk", x),
            itersolve_get_trapq=lambda sk: "tq")
        st.ffi = types.SimpleNamespace(NULL=None,
                                       new=lambda t, v: list(v))
        st.pc = types.SimpleNamespace(
            harmonics=[1], is_active=lambda n: True, group_of=lambda n: [n],
            steppers={"s": st}, homing_muted=lambda: False,
            link_error=lambda s: 0.0, trim_gain=lambda n: 1.0,
            store=types.SimpleNamespace(tables={"s": t}),
            toolhead=types.SimpleNamespace(get_trapq=lambda: "tq"))
        st.name, st.se, st.wrapper = "s", "se", "wrapper"
        st.stepper = types.SimpleNamespace(
            get_step_dist=lambda: DIST, get_stepper_kinematics=lambda: "inner",
            mcu_to_commanded_position=lambda m: 0.0)
        st.attached = st.fading = st.tables_dirty = False
        st.inner_ref = st.pushed = st.pushed_k = None
        st.pushed_gain = st.pushed_mute = None
        st.k_abs = lambda: k
        st.reference = lambda: self.ref
        st.dir_sign = lambda: 1
        st.speed_params = lambda: (0.0,) * 5
        st.set_max_error = lambda e: None
        st.peek_ok = st.layout_ok = lambda i: True

    def step(self):
        """One step generation: how far does the motor jump?"""
        self.st.reconcile()
        shift = 0.0
        if self.st.attached and self.moving:
            shift = self.c_gain * self.PEAK / self.st.k
        self.jumps.append(abs(shift - self.shift_was) / DIST)
        self.shift_was = shift


class Fade(unittest.TestCase):
    def test_lost_and_back_while_moving(self):
        f = Fake()
        f.moving = False
        f.step()                # put on at rest: whole at once
        self.assertTrue(f.st.attached)
        self.assertAlmostEqual(f.c_gain, 1.0)
        f.moving = True
        f.shift_was = f.PEAK / f.st.k
        f.jumps, f.ref = [], None
        for n in range(200):
            f.step()
            if not f.st.attached:
                break
        self.assertFalse(f.st.attached)
        self.assertGreater(n, 5)        # not at once
        self.assertEqual(f.sk, "inner")
        f.ref = (0, 0.0)                # and back, still moving
        for _ in range(200):
            f.step()
        self.assertTrue(f.st.attached)
        self.assertAlmostEqual(f.c_gain, 1.0)
        self.assertLessEqual(max(f.jumps), stepper.RAMP_STEPS + 1e-6)

    def test_back_before_it_is_gone(self):
        f = Fake()
        f.moving = False
        f.step()
        f.moving, f.ref = True, None
        for _ in range(5):
            f.step()
        self.assertTrue(f.st.attached and f.st.fading)
        low = f.c_gain
        f.ref = (0, 0.0)
        f.step()
        self.assertGreater(f.c_gain, low)
        for _ in range(100):
            f.step()
        self.assertFalse(f.st.fading or f.st.tables_dirty)
        self.assertAlmostEqual(f.c_gain, 1.0)

    def test_at_rest_at_once(self):
        # DISABLE, the arms of VERIFY: at a standstill nothing lingers, and
        # after a fade that was cut short the tables come back whole
        f = Fake()
        f.moving = False
        f.step()
        f.moving, f.ref = True, None
        for _ in range(5):
            f.step()
        f.moving = False
        f.step()
        self.assertFalse(f.st.attached)
        f.ref = (0, 0.0)
        f.step()
        self.assertTrue(f.st.attached)
        self.assertAlmostEqual(f.c_gain, 1.0)


if __name__ == "__main__":
    unittest.main()
