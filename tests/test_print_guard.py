"""A PAUSE can outlive a print or come from a host without virtual SD."""
import json
import os
import shutil
import subprocess
import sys
import unittest
from unittest.mock import patch
from types import SimpleNamespace as Stub

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from test_homing_mute import plugin_module  # noqa: E402

NODE = shutil.which("node") or shutil.which("nodejs")


class PrintGuard(unittest.TestCase):
    def setUp(self):
        cls = plugin_module().PhaseCorrection
        self.pc = cls.__new__(cls)
        self.pc.reactor = Stub(monotonic=lambda: 1.)
        self.pc.background = self.pc.last_report = None
        self.objects = {}
        self.pc.printer = Stub(lookup_object=self.objects.get)
        self.gcmd = Stub(get=lambda name, default: default, error=ValueError,
                         get_int=lambda name, default:
                         1 if name == "ALLOW_PRINT" else default)

    def state(self, state=None, paused=None):
        self.objects.clear()
        if state is not None:
            self.objects["print_stats"] = Stub(
                get_status=lambda now: {"state": state})
        if paused is not None:
            self.objects["pause_resume"] = Stub(
                get_status=lambda now: {"is_paused": paused})
        return self.pc._print_block()

    def test_job_takes_priority_over_pause(self):
        for state in ("printing", "paused"):
            for flag in (None, False, True):
                why = self.state(state, flag)
                self.assertIn("print_stats.state=" + state, why)
                self.assertNotIn("CLEAR_PAUSE", why)
                self.assertTrue(self.pc.is_printing())
                with self.assertRaises(ValueError) as err:
                    self.pc.cmd_CALIBRATE(self.gcmd)
                self.assertNotIn("ALLOW_PRINT", str(err.exception))
                self.assertIn(why, str(err.exception))

    def test_pause_without_job_and_clear(self):
        for state in (None, "standby", "complete", "cancelled"):
            why = self.state(state, True)
            self.assertIn("pause_resume.is_paused=True", why)
            self.assertIn("CLEAR_PAUSE", why)
            with self.assertRaises(ValueError) as err:
                self.pc.cmd_CALIBRATE(self.gcmd)
            self.assertNotIn("ALLOW_PRINT", str(err.exception))
            self.assertTrue(self.pc.is_printing())
            for flag in (False, None):
                self.assertFalse(self.state(state, flag))
                self.pc.check_not_printing(self.gcmd)

    def test_explicit_opt_in_still_works_for_supported_commands(self):
        self.state("printing")
        self.pc.check_not_printing(self.gcmd, allow=True)
        self.gcmd.get_int = lambda name, default: default
        with self.assertRaisesRegex(ValueError, "ALLOW_PRINT=1"):
            self.pc.check_not_printing(self.gcmd, allow=True)
        self.pc._trim_names = lambda g: []
        self.gcmd.get_float = lambda *a, **k: None
        with self.assertRaisesRegex(ValueError, "PRINT_START.*moves"):
            self.pc.cmd_TRIM(self.gcmd)
        with self.assertRaisesRegex(ValueError, "ALLOW_PRINT=1"):
            self.pc.cmd_DISABLE(self.gcmd)
        with self.assertRaises(ValueError) as err:
            self.pc.cmd_VERIFY(self.gcmd)
        self.assertNotIn("ALLOW_PRINT", str(err.exception))

    def test_comparison_prompt_cannot_disable_current_profile(self):
        pc = self.pc
        pc.guard_hold = pc.guard_release = lambda: None
        pc.enabled = pc.end_prompt = True
        pc.broken = None
        messages = []
        self.objects["gcode"] = Stub(respond_raw=messages.append)
        job = Stub(arms=["off", "on", "previous"],
                   run=lambda: pc.prompt_lines.append("current vs previous"))
        module = Stub(Verification=lambda pc, cmd: job)
        with patch.object(plugin_module().importlib, "import_module",
                          return_value=module):
            pc.cmd_VERIFY(self.gcmd)
        self.assertIn("current vs previous", " ".join(messages))
        self.assertNotIn("ACTION=disable", " ".join(messages))

    @unittest.skipUnless(NODE, "panel test needs node")
    def test_panel_matches_plugin(self):
        # Exercise the actual subscription, status updates, buttons and
        # final check after a dialog opened before a PAUSE.
        cases = [[state, flag, self.state(state, flag)]
                 for state in ("standby", "printing", "paused", None)
                 for flag in (None, True, False)]
        subprocess.run([NODE, "-e", PANEL, os.path.join(
            HERE, "..", "web", "index.html")], input=json.dumps(cases),
            check=True, text=True, timeout=15)


PANEL = r"""
const assert = require("node:assert/strict"), fs = require("fs");
const html = fs.readFileSync(process.argv[1], "utf8");
const cases = JSON.parse(fs.readFileSync(0, "utf8"));
const names = ["initKlippy", "onStatus", "measBlock", "printBlock",
               "runState", "buttons", "stillOk", "readiness"];
const code = names.map(name => html.match(new RegExp(
  "^(?:async )?function " + name + "\\([^]*?^}", "m"))[0]).join("\n");
const S = {connected: true, sel:{}}, els = {}, pc = () => S.status.phase_correction;
const document = {getElementById: id => els[id] ??= {classList:{toggle(){}}}};
const esc = String, leaders = () => [], setTab = () => {}, refreshFiles = () => {};
let lastKey, lastLiveKey, lastPlotsKey, renders = 0, hasPause;
function render() { renders++; buttons(); }
async function rpc(method, args) {
  if (method === "printer.info") return {state:"ready"};
  if (method === "printer.objects.list") return {objects:
    ["phase_correction", ...(hasPause ? ["pause_resume"] : [])]};
  assert.equal(method, "printer.objects.subscribe");
  assert.deepEqual(args.objects.pause_resume, hasPause ? ["is_paused"] : undefined);
  return {status:{phase_correction:{}, toolhead:{homed_axes:"xyz"}}};
}
async function test() {
  for (hasPause of [false, true]) {
    await initKlippy();
    assert.ok(S.klippyReady && !S.error, S.error);
  }
  for (const [state, flag, why] of cases) {
    const before = renders;
    S.status.print_stats = state === null ? undefined : {state};
    S.status.pause_resume = flag === null ? undefined : {is_paused: flag};
    onStatus();
    assert.equal(runState().why, why);
    assert.equal(els["b-cal"].disabled, !!why);
    assert.equal(readiness().some(i => i.lvl === "block"), !!why);
    assert.equal(stillOk(), !why);
    assert.equal(stillOk(true), !why);
    if (state === "standby" && flag !== null) assert.equal(renders, before + 1);
  }
}
eval(code + "\ntest()").catch(e => {console.error(e); process.exitCode = 1;});
"""
