"""PHASE_CORRECTION_SHAKETUNE: run order, duration, and one simulated
sequence against a fake printer (Shake&Tune replaced by a function that
writes a recording).

    python -m unittest discover tests
"""
import json
import os
import shutil
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load  # noqa: E402

shaketune = load("shaketune")


class Pure(unittest.TestCase):
    def test_arms_mirrored(self):
        self.assertEqual(shaketune.arms(2, 1), ["warm", "off", "on", "on",
                                                "off"])
        self.assertEqual(shaketune.arms(3, 0), ["off", "on", "on", "off",
                                                "off", "on"])

    def test_run_seconds_from_a_given_lowest_speed(self):
        # Wobblescope MIN_SPEED=80 MAX_SPEED=100 SPEED_INCREMENT=0.2: 101
        # speeds are fine, counting from 2 mm/s (491) raised ValueError
        p = {"MAX_SPEED": 100.0, "SPEED_INCREMENT": 0.2, "SIZE": 60.0,
             "ACCEL": 3000.0}
        self.assertGreater(shaketune.run_seconds(p, lo=80.0), 0.0)
        with self.assertRaises(ValueError):
            shaketune.run_seconds(p)

    def test_run_seconds_defaults(self):
        # black2, 5. 12. 2026: 843-844 s per run with the defaults
        p = dict(shaketune.PARAMS)
        self.assertAlmostEqual(shaketune.run_seconds(p), 843.0, delta=2.0)

    def test_compare_args_leave_out_warmup(self):
        runs = [{"arm": a, "stdata": "/r/%d.stdata" % i}
                for i, a in enumerate(["warm", "off", "on"])]
        a = shaketune.compare_args(runs, "/o/x", dict(shaketune.PARAMS),
                                   0.8, "corexy", "black2")
        self.assertIn("off:/r/1.stdata", a)
        self.assertIn("on:/r/2.stdata", a)
        self.assertNotIn("warm:/r/0.stdata", a)
        self.assertEqual(a[a.index("--period") + 1], "0.8")


class Period(unittest.TestCase):
    def test_compare_period(self):
        class S:
            def __init__(self, p):
                self.p = p

            def period(self):
                return self.p

        class P:
            pass
        pc = P()
        pc.steppers = {"stepper_x": S(0.8), "stepper_y": S(0.8),
                       "stepper_z": S(0.16)}
        self.assertEqual(shaketune.compare_period(pc), (0.8, None))
        pc.steppers["stepper_y"] = S(1.6)
        period, note = shaketune.compare_period(pc)
        self.assertEqual(period, 0.8)
        self.assertIn("stepper_y 1.6 mm", note)


class Unavailable(unittest.TestCase):
    def printer(self, handlers, cfg):
        g = Gcode(".", None)
        g.ready_gcode_handlers = handlers
        return Printer({"gcode": g, "configfile": cfg})

    def test_reasons(self):
        ok = self.printer({"CREATE_VIBRATIONS_PROFILE": None},
                          ConfigFile("/x"))
        self.assertIsNone(shaketune.unavailable(ok))
        self.assertIn("keep_raw_data", shaketune.unavailable(self.printer(
            {"CREATE_VIBRATIONS_PROFILE": None}, ConfigFile("/x", False))))
        self.assertIn("not installed", shaketune.unavailable(self.printer(
            {}, ConfigFile("/x"))))


class Err(Exception):
    pass


class GCmd:
    def __init__(self, params):
        self.params = params
        self.lines = []

    def get(self, k, d=None):
        return self.params.get(k, d)

    def get_int(self, k, d, minval=None, maxval=None):
        return int(self.params.get(k, d))

    def get_float(self, k, d, above=None):
        return float(self.params.get(k, d))

    def respond_info(self, m):
        self.lines.append(m)

    def error(self, m):
        return Err(m)


class Reactor:
    NEVER = 9e99

    def __init__(self):
        self.timers = []

    def monotonic(self):
        return 0.0

    def pause(self, t):
        pass

    def register_timer(self, cb, when):
        self.timers.append(cb)

    def run_timers(self):
        """Run every timer until it returns NEVER."""
        for cb in self.timers:
            t = 0.0
            for _ in range(10):
                t = cb(t)
                if t >= self.NEVER:
                    break


class Printer:
    def __init__(self, objs):
        self.objs = objs

    def get_reactor(self):
        if not hasattr(self, "reactor"):
            self.reactor = Reactor()
        return self.reactor

    def lookup_object(self, name, default=None):
        return self.objs.get(name, default)


class Gcode:
    def __init__(self, folder, pc):
        self.folder, self.pc = folder, pc
        self.ready_gcode_handlers = {"CREATE_VIBRATIONS_PROFILE": None}
        self.scripts = []
        self.infos = []
        self.n = 0

    def respond_info(self, msg):
        self.infos.append(msg)

    def run_script_from_command(self, s):
        self.scripts.append((s, self.pc.enabled))
        self.n += 1
        with open(os.path.join(self.folder, "vibrationsprofile_%02d.stdata"
                               % self.n), "w") as fh:
            fh.write("x")


class ConfigFile:
    def __init__(self, folder, keep=True):
        self.s = {"result_folder": folder, "keep_raw_data": keep}

    def get_status(self, t):
        return {"settings": {"shaketune": self.s}}


class St:
    def period(self):
        return 0.8


class Pc:
    def __init__(self, results):
        self.calibrating = None
        self.enabled = True
        self.forced = False
        self.stop_request = False
        self.names = ["stepper_x", "stepper_y"]
        self.steppers = {n: St() for n in self.names}
        self.harmonics = [1, 2, 4, 8]
        self.results_dir = results
        self.progress = []
        self._accel_chips = ["adxl345 bed", "adxl345 toolhead"]
        self.chips = {"stepper_x": "adxl345 toolhead",
                      "stepper_y": "adxl345 toolhead"}

    def accel_status(self):
        return {n: {"chip": c, "source": "accel_chip (panel)"}
                for n, c in self.chips.items()}

    def check_not_printing(self, g):
        pass

    def check_profile(self):
        pass

    def admitted(self, n):
        return True

    def is_active(self, n):
        return self.enabled

    def set_enabled(self, on):
        self.enabled = on

    def set_progress(self, **kw):
        self.progress.append(kw)

    def meta(self):
        return {"kinematics": "corexy"}


class Sequence(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self.st = os.path.join(self.tmp, "st")
        os.makedirs(os.path.join(self.st, "vibrations"))
        self.res = os.path.join(self.tmp, "pc")
        self.spawned = []
        self._popen = shaketune.subprocess.Popen
        test = self

        class Proc:
            def __init__(self, a, **kw):
                test.spawned.append(a)

            def poll(self):
                return test.compare_rc
        self.compare_rc = 0
        shaketune.subprocess.Popen = Proc

    def tearDown(self):
        shaketune.subprocess.Popen = self._popen
        shutil.rmtree(self.tmp)

    def make(self, params=None, keep=True, worker=False):
        pc = Pc(self.res)
        gc = Gcode(os.path.join(self.st, "vibrations"), pc)
        pc.printer = Printer({"gcode": gc,
                              "configfile": ConfigFile(self.st, keep)})
        if worker:
            pc.printer.objs["shaketune"] = type("V7", (), {"_start_worker": print})
        g = GCmd(params or {})
        return shaketune.ShakeTuneComparison(pc, g), pc, gc, g

    def test_minimum_speed(self):
        default, _, _, _ = self.make()
        self.assertNotIn("MIN_SPEED", default.command())
        with self.assertRaisesRegex(Err, "v7"):
            self.make({"MIN_SPEED": 40})
        run, _, gc, _ = self.make({"MIN_SPEED": 40}, worker=True)
        self.assertEqual(shaketune.check_steps(run.params), 81)
        self.assertAlmostEqual(shaketune.run_seconds(run.params), 585.45, places=1)
        run.run()
        self.assertTrue(all("MIN_SPEED=40" in s for s, _ in gc.scripts))

    def test_invalid_speed_ranges(self):
        for p in ({"MIN_SPEED": 0.9}, {"MIN_SPEED": 200}, {"MIN_SPEED": 199},
                  {"MIN_SPEED": float("nan")}, {"SPEED_INCREMENT": .2}):
            with self.assertRaises(Err):
                self.make(p, worker=True)

    def test_retention_and_staging(self):
        run, pc, gc, _ = self.make()
        pc.printer.objs["configfile"].s["number_of_results_to_keep"] = 3
        with self.assertRaisesRegex(Err, "at least 4"):
            run.run()
        self.assertFalse(gc.scripts)
        run.folder = gc.folder
        for f in ("snt_tmp-123.stdata", "vibrationsprofile_123.stdata"):
            with open(os.path.join(gc.folder, f), "w"):
                pass
        self.assertEqual(run.recordings(), {"vibrationsprofile_123.stdata"})

    def test_sequence(self):
        run, pc, gc, g = self.make()
        pc.enabled = False                     # user had it off
        run.run()
        self.assertEqual([on for _, on in gc.scripts],
                         [True, False, True, True, False])
        self.assertFalse(pc.enabled)           # restored
        self.assertTrue(all("SIZE=100" in s for s, _ in gc.scripts))
        man = json.load(open(os.path.join(
            self.res, "shaketune-%s.json" % run.session)))
        self.assertEqual([r["arm"] for r in man["runs"]],
                         ["warm", "off", "on", "on", "off"])
        self.assertTrue(all(len(r["sha256"]) == 64 for r in man["runs"]))
        # a shared manifest names recordings without the home directory;
        # the comparison still gets the full paths
        self.assertTrue(all("/" not in r["stdata"] for r in man["runs"]))
        self.assertTrue(all(os.path.isabs(a.split(":", 1)[1]) for a in self.spawned[0] if a[:4] in ("off:", "on:/")))
        self.assertEqual(len(self.spawned), 1)
        files = [a for a in self.spawned[0] if a[:3] in ("off", "on:")]
        self.assertEqual(len(files), 4)
        a = self.spawned[0]
        self.assertEqual(a[a.index("--harmonics") + 1], "1,2,4,8")
        # issue #16: the console says the motion is over, then when the
        # comparison is ready
        self.assertTrue(any("measurement finished" in x for x in g.lines),
                        g.lines)
        pc.printer.reactor.run_timers()
        self.assertTrue(any("comparison ready" in x for x in gc.infos),
                        gc.infos)

    def test_uses_the_chip_phase_correction_measures_with(self):
        # issue #25: not the [resonance_tester] one Shake&Tune would pick
        run, pc, gc, g = self.make()
        pc.chips = {"stepper_x": "adxl345 bed", "stepper_y": "adxl345 bed"}
        run.run()
        self.assertTrue(all('ACCEL_CHIP="adxl345 bed"' in s
                            for s, _ in gc.scripts), gc.scripts)
        man = json.load(open(os.path.join(
            self.res, "shaketune-%s.json" % run.session)))
        self.assertEqual(man["runs"][0]["state"]["accel_chip"], "adxl345 bed")

    def test_chip_parameter(self):
        run, pc, gc, g = self.make({"CHIP": "adxl345 bed"})
        run.run()
        self.assertTrue(all('ACCEL_CHIP="adxl345 bed"' in s
                            for s, _ in gc.scripts), gc.scripts)

    def test_unknown_chip_refused(self):
        run, pc, gc, g = self.make({"CHIP": "lis2dw nozzle"})
        with self.assertRaises(Err) as e:
            run.run()
        self.assertIn("not found", str(e.exception))
        self.assertEqual(gc.scripts, [])

    def test_different_chips_left_to_shaketune(self):
        run, pc, gc, g = self.make()
        pc.chips = {"stepper_x": "adxl345 toolhead", "stepper_y": "adxl345 bed"}
        run.run()
        self.assertFalse(any("ACCEL_CHIP" in s for s, _ in gc.scripts))
        self.assertTrue(any("different accelerometers" in x
                            for x in g.lines), g.lines)

    def test_estimate_only_moves_nothing(self):
        run, pc, gc, g = self.make({"ESTIMATE": 1})
        run.run()
        self.assertEqual(gc.scripts, [])
        self.assertTrue(any("about 70 min" in x for x in g.lines), g.lines)

    def test_refuses_on_full_disk(self):
        run, pc, gc, g = self.make()
        run.free_mb = lambda: 100.0
        with self.assertRaises(Err) as e:
            run.run()
        self.assertIn("MB free", str(e.exception))
        self.assertEqual(gc.scripts, [])

    def test_needs_raw_data(self):
        run, pc, gc, g = self.make(keep=False)
        with self.assertRaises(Err) as e:
            run.run()
        self.assertIn("keep_raw_data", str(e.exception))
        self.assertEqual(gc.scripts, [])


if __name__ == "__main__":
    unittest.main()
