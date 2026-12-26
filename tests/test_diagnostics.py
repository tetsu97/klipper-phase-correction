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
assert(correctionDiagnostics(p,true).includes("during this print"));
assert(correctionDiagnostics(p,false).includes("&lt;x&gt; · mismatch &amp; off"));
assert.equal(correctionDiagnostics({...p,progress:{}},true), "");
""")
