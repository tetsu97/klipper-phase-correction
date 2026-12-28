"""Inactive corrections and one non-blocking advisory per print."""
from pathlib import Path
import re
import shutil
import subprocess
import sys
from types import SimpleNamespace as Stub
import unittest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from _pc import load  # noqa: E402

diagnostics = load("diagnostics")


class Diagnostics(unittest.TestCase):
    def setUp(self):
        def stepper():
            return Stub(attached=False, reversed=False, stuck=None,
                        ref_ok=True, reference=lambda: (1, 0.))
        self.pc = Stub(
            steppers={"x": stepper(), "y": stepper()},
            unit_of=lambda n: [n], store=Stub(has=lambda n=None: False),
            profile_error=None, profile_problems={}, forced=False,
            enabled=False, broken=None, user_choice=None, auto_enable=True,
            progress=None, calibrating=None, _measuring=False, _auto_done=True,
            homing_muted=lambda: False)
        self.guard = diagnostics.PrintWarning()

    def tick(self, t, state="printing", duration=None):
        stats = {"state": state, "filename": "test.gcode",
                 "total_duration": t if duration is None else duration}
        return self.guard.update(self.pc, stats, t)

    def test_warn_once_across_pause_and_new_jobs(self):
        self.assertIsNone(self.tick(0))
        self.assertIn("no calibration tables", self.tick(10))
        self.assertIsNone(self.tick(15, "paused"))
        self.assertIsNone(self.tick(100))
        self.assertIsNone(self.tick(105, duration=0))
        self.assertIn("this print", self.tick(115))
        self.assertIsNone(self.tick(120, "complete"))
        self.assertIsNone(self.tick(121))
        self.assertIn("this print", self.tick(131))
        self.assertFalse(self.pc.enabled)

    def test_suppressed_when_paused_busy_or_voluntary(self):
        for state in ("paused", "standby"):
            for t in (0, 20):
                self.assertIsNone(self.tick(t, state))
        for key, value in [("progress", {"mode": "verification"}),
                           ("user_choice", False), ("auto_enable", False),
                           ("homing_muted", lambda: True), ("_measuring", True)]:
            old = getattr(self.pc, key)
            setattr(self.pc, key, value)
            self.assertIsNone(self.tick(1))
            self.assertIsNone(self.tick(60))
            setattr(self.pc, key, old)

    def test_short_detach_and_group(self):
        pc = self.pc
        pc.store.has = lambda n=None: True
        pc.enabled = True
        self.assertIsNone(self.tick(1))
        self.assertIsNone(self.tick(12))  # parked motors
        for st in pc.steppers.values():
            st.attached = True
        self.assertIsNone(self.tick(15))
        self.assertEqual(diagnostics.inactive_reasons(pc), {})
        for st in pc.steppers.values():
            st.attached = False
        pc.unit_of = lambda n: ["x", "y"]
        pc.profile_problems = {"y": ["run_current"]}
        off = diagnostics.inactive_reasons(pc)
        self.assertIn("y in this group", off["x"])
        self.assertIn("mismatch", off["y"])
        pc.profile_problems.clear()
        pc.steppers["y"].ref_ok = False
        self.assertIn("reference", diagnostics.inactive_reasons(pc)["x"])
        pc.profile_error = "bad file"
        self.assertIn("loaded", diagnostics.inactive_reasons(pc)["x"])

    @unittest.skipUnless(shutil.which("node"), "needs node")
    def test_panel(self):
        html = (HERE.parent / "web/index.html").read_text(encoding="utf-8")
        code = html.split("// >>> correction diagnostics")[1].split(
            "// <<< correction diagnostics")[0]
        esc = re.search(r"^const esc = .*", html, re.M).group()
        subprocess.run(["node", "-"], text=True, check=True, input=esc + code + """
const assert = require("assert").strict;
const p = {inactive_reasons:{"<x>":"mismatch & off"}};
assert.equal(correctionDiagnostics({},false), "");
const wait = {inactive_reasons:{x:"waiting"},waiting_motion:["x"]};
assert(!correctionDiagnostics(wait,true).includes("warnbox"));
const both = correctionDiagnostics({...wait,inactive_reasons:{x:"waiting",y:"problem"}},true);
assert(both.includes("problem") && !both.split("</div>")[0].includes("waiting"));
assert(correctionDiagnostics(p,true).includes("during this print"));
assert(correctionDiagnostics(p,false).includes("&lt;x&gt; · mismatch &amp; off"));
assert.equal(correctionDiagnostics({...p,progress:{}},true), "");
""")


class Readiness(unittest.TestCase):
    def setUp(self):
        from test_homing_mute import plugin_module
        cls = plugin_module().PhaseCorrection
        pc = self.pc = cls.__new__(cls)
        pc.names = ["x", "y"]
        pc.groups = [["x"], ["y"]]
        pc.broken = pc.background = pc.progress = pc.calibrating = None
        pc._measuring = pc.forced = False
        pc.enabled = pc.has_numpy = pc.auto_enable = True
        pc._verification_ids = set()
        pc.kinematics_name = "delta"
        pc.user_choice = None
        pc.profile = pc.profile_error = None
        pc.profile_notes, pc.profile_problems = {}, {}
        pc.group_notes = []
        pc._accel_chips = []
        pc._motor_axes = {}
        pc.accel_for = lambda *a: ("custom_sensor", "config")
        pc.store = Stub(has=lambda n=None: False)
        pc.steppers = {n: Stub(attached=False, dir_sign=lambda: 1, reference=lambda: None,
                               reversed=False, stuck=False) for n in pc.names}
        self.gains = {"x": 1., "y": 1.}
        pc.trim_gain = self.gains.get
        self.ids = {"x": None, "y": None}
        pc.tables_ids = lambda: self.ids.copy()
        self.objects = {"custom_sensor": Stub(start_internal_client=True)}
        pc.printer = Stub(lookup_object=self.objects.get)
        pc.reactor = Stub(monotonic=lambda: 0.)
        self.tool = {"homed_axes": "xyz", "square_corner_velocity": 5}
        pc.toolhead = Stub(get_status=lambda now: self.tool)

    def check(self):
        lines = []
        self.pc.cmd_CHECK(Stub(respond_info=lines.append, get={}.get))
        return lines[0]

    def test_custom_sensor_and_no_profile(self):
        text = self.check()
        self.assertIn("checks: passed", text)
        self.assertIn("missing tables", text)
        self.assertIn("phase unknown", text)
        self.objects.clear()
        self.assertIn("no accelerometer", self.check())

    def test_moves_need_every_direction_and_matching_gains(self):
        self.ids.update(x="a", y="b")
        self.gains["x"] = .9
        result = {"disp_harm": {"cells": [
            dict(blocks=3, pairs=6, change=-.4, ci=[-.6, -.2])]}}
        moves = {"left": [["x", 1]], "right": [["y", -1]]}
        on = {"left": result}
        report = dict(arms=["off", "on"], moves=moves, by_arm={"on": on})
        diagnostics.record_verification(self.pc, report)
        self.assertFalse(self.pc._verification_ids)
        on["right"] = result
        diagnostics.record_verification(self.pc, report)
        self.assertEqual(self.check().count("verified since restart"), 2)
        self.ids["y"] = "new"
        diagnostics.record_verification(self.pc, report)
        self.ids["y"] = "b"
        self.assertEqual(self.check().count("verified since restart"), 2)
        self.gains["x"] = 1.
        self.assertEqual(self.check().count("no matching VERIFY"), 2)

    def test_restore_after_verifying_both_profiles(self):
        self.ids.update(x="a", y="same")
        result = {"disp_harm": {"cells": [
            dict(blocks=3, pairs=6, change=-.4, ci=[-.6, -.2])]}}
        on = {"x": result, "y": result}
        report = dict(arms=["off", "on"], groups={}, by_arm={"on": on})
        diagnostics.record_verification(self.pc, report)
        self.ids["x"] = "b"
        self.assertEqual(self.check().count("verified since restart"), 1)
        del on["y"]
        report["arms"].append("previous")
        diagnostics.record_verification(self.pc, report)
        for key in ("a", "b", "a"):
            self.ids["x"] = key
            self.assertEqual(self.check().count("verified since restart"), 2)
        self.gains["x"] = .98
        self.assertEqual(self.check().count("verified since restart"), 1)
        self.gains["x"] = 1.
        self.assertEqual(self.check().count("verified since restart"), 2)

    def test_check_warns_for_missing_selected_sensor(self):
        self.pc.accel_for = lambda n, axis: (
            "missing" if n == "x" else "custom_sensor", "config")
        self.assertIn("passed with warnings", self.check())
        self.assertIn("accelerometer missing", self.check())

    def test_pause_unhomed_and_delta(self):
        self.tool.update(homed_axes="xy", square_corner_velocity=0.)
        self.objects["pause_resume"] = Stub(
            get_status=lambda now: {"is_paused": True})
        text = self.check()
        for part in ("Axes not homed", "is_paused=True", "square_corner"):
            self.assertIn(part, text)

    def test_cached_driver_flags_and_group_offsets(self):
        self.pc.steppers["x"].tmc = Stub(get_status=lambda now: {
            "temperature": 44.1, "drv_status": {"otpw": 1, "ot": 0}})
        self.pc.group_offsets = lambda: {"y": {"offset": 1.2, "leader": "x"}}
        text = self.check()
        self.assertIn("driver 44.1 C", text)
        self.assertIn("flags otpw", text)
        self.assertNotIn("otpw, ot", text)
        self.assertIn("relative to x: 1.2000 rad", text)

    def test_verification_follows_tables_and_blocks(self):
        pc = self.pc
        self.ids.update(x="a", y="b")
        cell = dict(blocks=1, pairs=2, change=-.4, ci=[None, None])
        report = dict(arms=["off", "on"], groups={"x": ["x", "y"]},
                      by_arm={"on": {"x": {"disp_harm": {"cells": [cell]}}}})
        diagnostics.record_verification(pc, report)
        self.assertFalse(pc._verification_ids)
        cell.update(blocks=2, ci=[-.6, -.2])
        diagnostics.record_verification(pc, report)
        diagnostics.record_verification(pc, report)
        self.assertEqual(len(pc._verification_ids), 1)
        self.assertEqual(self.check().count("verified since restart"), 2)
        self.gains["y"] = .9
        self.assertEqual(self.check().count("no matching VERIFY"), 2)
        self.gains["y"] = 1.
        self.assertIn("verified since restart", self.check())
        self.ids["x"] = "new"
        self.assertEqual(self.check().count("no matching VERIFY"), 2)
