# Regression tests for the code audit of 11 Dec 2026 (0.16.0-beta.2):
#   python3 -m unittest tests/test_audit_20261211.py
import math
import os
import re
import sys
import types
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
if "chelper" not in sys.modules:              # core imports it (klippy)
    sys.modules["chelper"] = types.ModuleType("chelper")
from _pc import load  # noqa: E402

try:
    import numpy
except ImportError:
    numpy = None

profiles, models, groups, tables = load("profiles", "models", "groups",
                                        "tables")
HS = [1, 2, 4]
X, X1 = "stepper_x", "stepper_x1"
PTS = [(20.0, 0.02, 0.5), (100.0, 0.02, 0.5)]


class Err(Exception):
    pass


def tabs(pts=PTS, h=2):
    t = profiles.empty_tables(HS)
    for d in (0, 1):
        t[d][h] = list(pts)
    return t


def group(frame="leader", offset=1.0):
    return {"members": [X, X1], "leader": X, "frame": frame, "rel": -1,
            "offset": offset}


def gcmd(**kw):
    return types.SimpleNamespace(
        error=Err, get_int=lambda k, d=0, **_: kw.get(k, d))


class TrimOfHandSetTables(unittest.TestCase):
    """The gain of SET / TABLE tables must not scale the next calibration's
    probes (no tables and hand-set ones have the same key)."""

    def test_cleared_with_the_tables(self):
        s = tables.TableStore([X], HS, error=Err)
        s.set_by_hand(X, (0, 1), 2, [(0.0, 0.01, 0.0)])
        s.set_trim(X, 1.2)
        self.assertEqual(s.trim_gain(X), 1.2)
        s.clear(X)
        s.set_constant(X, {2: 0.01})
        self.assertEqual(s.trim_gain(X), 1.0)

    def test_calibrated_tables_keep_theirs(self):
        # an aborted calibration restores the tables: their gain with them
        s = tables.TableStore([X], HS, error=Err)
        s.replace(X, tabs(), {"calibrated": "t", "source": "s1"})
        s.set_trim(X, 1.2)
        snap = s.snapshot()
        s.clear(X)
        self.assertEqual(s.trim_gain(X), 1.0)
        s.restore(snap)
        self.assertEqual(s.trim_gain(X), 1.2)

    def test_fits_trim(self):
        s = tables.TableStore([X], HS, error=Err)
        big = profiles.empty_tables(HS)
        for d in (0, 1):
            for h in (1, 2):
                big[d][h] = [(20.0, 0.055, 0.0), (100.0, 0.055, 0.0)]
            big[d][4] = [(20.0, 0.045, 0.0), (100.0, 0.045, 0.0)]
        s.replace(X, big, {"calibrated": "t", "source": "s1"})
        ok = [g for g in (1.0, 1.1, 1.2, 1.3) if s.fits_trim(X, g)]
        self.assertIn(1.0, ok)
        self.assertNotIn(1.3, ok)
        self.assertEqual(s.trim_gain(X), 1.0)       # only asked


@unittest.skipIf(numpy is None, "numpy needed")
class FileArm(unittest.TestCase):
    def verification(self, now=1.0):
        verify = load("verify")
        v = verify.Verification.__new__(verify.Verification)
        store = tables.TableStore([X, X1], HS, error=Err)
        for n in (X, X1):
            store.replace(n, tabs(), {"calibrated": "t", "source": "s1"})
        v.pc = types.SimpleNamespace(
            store=store, enabled=True, harmonics=HS, idle=lambda: None,
            steppers={X: None, X1: None},
            group_offset=lambda a, b, rel: now)
        v.names, v.lut_act = [X, X1], None
        return v

    def test_trim_gain_is_not_applied(self):
        v = self.verification()
        store = v.pc.store
        store.set_trim(X, 1.2)
        arms = {(a, n): tabs() for a in ("on", "file:old.json")
                for n in v.names}
        seen = []
        for a in ("on", "file:old.json", "on"):
            v.set_arm(a, arms)
            seen.append((store.trim_gain(X), store.trim_gain(X1)))
        self.assertEqual(seen, [(1.2, 1.0), (1.0, 1.0), (1.2, 1.0)])

    def test_angle_of_the_file(self):
        fa = lambda v, g, n=X1: v.file_angle(  # noqa: E731
            {X: {"group": g}, X1: {"group": g}}, n)
        v = self.verification(now=1.3)
        self.assertIn("0.300 rad", fa(v, group()))
        self.assertIsNone(fa(v, group(), X))            # the leader
        self.assertIsNone(fa(v, group("own")))
        self.assertIsNone(fa(v, group("split")))
        self.assertIsNone(fa(v, None))
        self.assertIsNone(fa(self.verification(now=1.01), group()))
        self.assertIsNone(fa(self.verification(now=None), group()))
        # the offset is an angle: across the wrap it did not change
        self.assertIsNone(fa(self.verification(now=2 * math.pi - 0.01),
                             group(offset=0.005)))
        # its leader is not corrected any more: an answer, not a KeyError
        v.pc.steppers = {X1: None}
        self.assertIn("calibrated together with stepper_x", fa(v, group()))


@unittest.skipIf(numpy is None, "numpy needed")
class KeptHarmonics(unittest.TestCase):
    """CALIBRATE HARMONICS= on a pair whose angle changed."""

    def cal(self, now, frame="leader"):
        calibrate = load("calibrate")
        c = calibrate.Calibration.__new__(calibrate.Calibration)
        store = tables.TableStore([X, X1], HS, error=Err)
        for n in (X, X1):
            store.replace(n, tabs(), {"group": group(frame)})
        c.pc = types.SimpleNamespace(
            store=store, group_offset=lambda a, b, rel: now)
        c.gcmd = gcmd()
        return c

    def test_refused(self):
        with self.assertRaises(Err) as e:
            self.cal(1.15).check_kept_angle([X, X1])
        self.assertIn("stepper_x1: the angle offset to stepper_x changed by "
                      "0.150 rad", str(e.exception))
        with self.assertRaises(Err):
            self.cal(1.15, "joint").check_kept_angle([X, X1])

    def test_allowed(self):
        for now, frame in ((1.01, "leader"), (None, "leader"),
                           (1.15, "own"), (1.15, "split")):
            self.cal(now, frame).check_kept_angle([X, X1])


@unittest.skipIf(numpy is None, "numpy needed")
class JointHold(unittest.TestCase):
    """JOINT=1 holds a low end only as the other calibrations do."""

    def test_fast_plan_holds_nothing(self):
        jc = load("joint_calibrate")
        c = jc.JointCalibration.__new__(jc.JointCalibration)
        c.motors = {X: types.SimpleNamespace(period=0.4)}
        c.pc = types.SimpleNamespace(
            group_of=lambda n: [X, X1],
            steppers={X1: types.SimpleNamespace(
                fingerprint=lambda: {"wavetable": "default"})})
        speeds = [150.0, 200.0, 250.0, 300.0]
        measured = {(1, 1): [(v, 0.022 + 0j, 1.0) for v in speeds]}
        build = lambda *a: models.build(  # noqa: E731
            "table", measured, speeds, 300.0, *a)[0][(1, 1)]
        self.assertAlmostEqual(abs(models.lookup(build(), 30.0)), 0.022)
        self.assertAlmostEqual(
            abs(models.lookup(build(*c.hold_rules(X1)), 30.0)), 0.0)


class TrimRamp(unittest.TestCase):
    """TRIM GAIN= while printing: the shift moves by at most a quarter of
    a microstep per step generation (a jump shut klippy down)."""

    def test_small_steps_to_the_target(self):
        stepper = load("stepper")
        st = stepper.CorrectedStepper.__new__(stepper.CorrectedStepper)
        dist = 40.0 / 200 / 256
        k = 2 * math.pi / 0.8
        st.pc = types.SimpleNamespace(harmonics=HS)
        st.stepper = types.SimpleNamespace(get_step_dist=lambda: dist)
        t = tabs([(20.0, 0.10, 0.0)], 1)
        t[0][2] = [(20.0, 0.04, 0.0)]
        for start, want in ((0.7, 1.3), (1.3, 0.7), (1.0, 1.001)):
            st.pushed_gain, n = start, 0
            while st.pushed_gain != want:
                g = st.ramp_gain(t, want, k)
                self.assertLessEqual(abs(g - st.pushed_gain) * 0.14 / k,
                                     0.2501 * dist)
                st.pushed_gain, n = g, n + 1
                self.assertLess(n, 200)
        st.pushed_gain = None           # nothing in C yet: at once
        self.assertEqual(st.ramp_gain(t, 1.3, k), 1.3)
        st.pushed_gain = 1.0            # no tables: nothing to ramp
        self.assertEqual(st.ramp_gain(tabs([]), 1.3, k), 1.3)


class McuName(unittest.TestCase):
    def test_settings_are_lower_case(self):
        # [mcu EBB]: configfile keeps the settings under "mcu ebb"
        with open(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                               "..", "phase_correction", "__init__.py"),
                  encoding="utf-8") as f:
            src = f.read()
        body = re.search(r"    def mcu_section\(.*?(?=\n    def )", src,
                         re.S).group(0)
        ns = {}
        exec("import logging\n" + re.sub(r"(?m)^    ", "", body), ns)
        cfg = types.SimpleNamespace(get_status=lambda t: {"settings": {
            "mcu": {"serial": "a"}, "mcu ebb": {"canbus_uuid": "1"}}})
        pc = types.SimpleNamespace(
            printer=types.SimpleNamespace(lookup_object=lambda n: cfg),
            reactor=types.SimpleNamespace(monotonic=lambda: 0.0))
        self.assertEqual(ns["mcu_section"](pc, "EBB"), {"canbus_uuid": "1"})
        self.assertEqual(ns["mcu_section"](pc, "mcu"), {"serial": "a"})
        self.assertEqual(ns["mcu_section"](pc, "other"), {})


class PanelEscapes(unittest.TestCase):
    def test_link_table_of_a_report(self):
        # a foreign verify-*.json: link.<mcu>.kBs went into the page as HTML
        with open(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                               "..", "web", "index.html"),
                  encoding="utf-8") as f:
            html = f.read()
        m = re.search(r"l\.speeds\.map\(.*?\.join", html)
        self.assertIsNotNone(m)
        self.assertEqual(re.findall(r"\$\{(?!esc\()", m.group(0)), [])


if __name__ == "__main__":
    unittest.main()
