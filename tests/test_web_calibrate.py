# The web panel's Calibrate dialog: "What to do" (a new calibration, or add
# speeds to the current one with MERGE=1) and "Motor pairs" (SPLIT=1).  Its
# logic sits in web/index.html between the "calibrate dialog logic" markers
# and runs here in node: the merge plan against merge.py plan() (one rule
# for what a new speed replaces), the suggested speeds, what the dialog
# offers for a status object and the commands it sends.
# Skipped without node.
import json
import os
import random
import shutil
import subprocess
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from _pc import load  # noqa: E402

_, _, _, _, speeds, merge = load(
    "profiles", "models", "groups", "tables", "speeds", "merge")

HTML = os.path.join(HERE, "..", "web", "index.html")
NODE = shutil.which("node") or shutil.which("nodejs")

# reads {"calls": [[function, args...], ...]} on stdin, prints the results.
# acArgs (the accelerometer arguments of a command) is a marker here
RUNNER = r"""
const fs = require("fs");
const html = fs.readFileSync(process.argv[1], "utf8");
const m = /\/\/ >>> calibrate dialog logic\n([\s\S]*?)\/\/ <<< calibrate dialog logic/.exec(html);
if (!m) { console.error("markers not found"); process.exit(2); }
const pre = [/^const leaders = .*$/m, /^const glabel = .*$/m, /^function gq\(v\) \{[\s\S]*?^\}/m].map(re => {
  const x = re.exec(html);
  if (!x) { console.error("helper not found: " + re); process.exit(2); }
  return x[0];
}).join("\n");
const api = new Function(pre + "\n" + m[1] + "\nreturn { mergePlan, gapSpeeds, slowSpeeds, addSuggest, calChoices, calCommands, addCommands, MERGE_TOL };")();
const ac = n => n ? ` AC[${n}]` : " AC";
const inp = JSON.parse(fs.readFileSync(0, "utf8"));
const out = inp.calls.map(([fn, ...a]) => {
  if (fn === "calCommands") return api.calCommands(api.calChoices(a[0]), a[1], a[2], ac, a[3], a[4]);
  if (fn === "addCommands") return api.addCommands(a[0], a[1], ac);
  if (fn === "MERGE_TOL") return api.MERGE_TOL;
  const r = api[fn](...a);
  return r === undefined ? null : r;
});
process.stdout.write(JSON.stringify(out));
"""


def run_js(calls):
    r = subprocess.run([NODE, "-e", RUNNER, HTML],
                       input=json.dumps({"calls": calls}),
                       capture_output=True, text=True, timeout=60)
    if r.returncode:
        raise AssertionError(r.stderr[-2000:])
    return json.loads(r.stdout)


def status(groups=(), singles=("stepper_x", "stepper_y"), **cal):
    """A status object: single motors and groups (lists, leader first);
    cal: leader -> its `calibrate` entry (default: no tables)."""
    names = list(singles) + [n for g in groups for n in g]
    lead = list(singles) + [g[0] for g in groups]
    c = {}
    for n in lead:
        c[n] = {"tables": "none", "merge": "no calibration report recorded"}
        if n not in singles:
            c[n]["split"] = None
        c[n].update(cal.get(n, {}))
    return {"steppers": names, "groups": {g[0]: list(g) for g in groups},
            "calibrate": c}


YY = ["stepper_y", "stepper_y1"]
XX = ["stepper_x", "stepper_x1"]
OK = {"tables": "shared", "merge": None}


@unittest.skipIf(NODE is None, "needs node")
class CalibrateDialog(unittest.TestCase):
    def test_merge_plan_is_the_hosts(self):
        rng = random.Random(7)
        cases = []
        for _ in range(300):
            prior = sorted(set(round(rng.uniform(5, 300), 1)
                               for _ in range(rng.choice(
                                   (rng.randint(1, 31), 30, 31)))))
            add = [round(rng.choice(prior) * rng.uniform(0.9, 1.1), 1)
                   if rng.random() < 0.6 else round(rng.uniform(5, 300), 1)
                   for _ in range(rng.randint(1, 6))]
            cases.append((prior, add))
        # the default plan and what the dialog suggests below it
        cal = speeds.default_speeds(0.8, speeds.CAL_FE)
        cases += [(cal, [10.0, 14.5]), (cal, [20.0]), (cal, [21.0, 19.0]),
                  (cal, [83.0]), ([20.0, 20.004], [50.0]),
                  ([20.0], [20.004, 20.0])]
        js = run_js([["MERGE_TOL"]] + [
            ["mergePlan", p, a, speeds.MAX_SPEEDS] for p, a in cases])
        self.assertEqual(js[0], merge.MERGE_TOL)
        refused = 0
        for (prior, add), got in zip(cases, js[1:]):
            try:
                want = merge.plan(prior, add)
            except merge.MergeError:
                refused += 1
                self.assertTrue(got["error"], (prior, add))
                continue
            self.assertIsNone(got["error"], (prior, add))
            self.assertEqual(got["speeds"], want["speeds"])
            self.assertEqual(got["kept"], want["kept"])
            self.assertEqual(got["added"], want["added"])
            self.assertEqual([tuple(x) for x in got["replaced"]],
                             want["replaced"])
        # both kinds in numbers: full tables refused, the rest planned
        self.assertGreater(refused, 20)
        self.assertGreater(len(cases) - refused, 100)

    def test_suggested_speeds(self):
        # a calibration from 20 mm/s up (the default plan of a 0.8 mm
        # period up to 0.15.2): the verification's two speeds below it
        cal = [20.0, 30.0, 40.0, 52.0, 64.0, 80.0, 100.0, 120.0, 150.0,
               180.0, 220.0, 280.0]
        self.assertEqual(speeds.default_speeds(0.8, speeds.CAL_FE)[2:], cal)
        ver = speeds.default_speeds(0.8, speeds.VER_FE)
        st = {"speeds": cal, "interval_checks": {
            "intervals": [{"from": 80, "to": 100, "h": 2, "dir": 1,
                           "dphi_deg": 70}],
            # 81: within 5 % of 80; 150: in no flagged interval
            "suggested": [90.0, 81.0, 150.0]}}
        full = {"speeds": [float(v) for v in range(10, 310, 10)],
                "interval_checks": st["interval_checks"]}
        js = run_js([
            ["slowSpeeds", cal, ver],
            ["gapSpeeds", st, speeds.MAX_SPEEDS],
            ["addSuggest", st, ver, speeds.MAX_SPEEDS],
            # room for one only: the slow speed next to the lowest point
            ["addSuggest", st, ver, len(cal) + 1],
            ["addSuggest", st, ver, len(cal)],
            # nothing below the lowest calibrated speed, no flag
            ["addSuggest", {"speeds": [10.0, 20.0]}, ver, 31],
            # a verification speed within 5 % of the lowest point is it
            ["slowSpeeds", [20.0, 40.0], [19.2, 14.5, 10.0, 28.0]],
            ["addSuggest", full, [5.0], 31],
            ["addSuggest", None, ver, 31]])
        self.assertEqual(js[0], [10.0, 14.5])
        self.assertEqual(js[1], [90.0])
        self.assertEqual(js[2], [10.0, 14.5, 90.0])
        self.assertEqual(js[3], [14.5])
        self.assertEqual(js[4], [])
        self.assertEqual(js[5], [])
        self.assertEqual(js[6], [10.0, 14.5])
        self.assertEqual(js[7], [5.0])
        self.assertEqual(js[8], [])
        # what it suggests, MERGE=1 takes: added, nothing replaced
        p = merge.plan(cal, js[2])
        self.assertEqual((p["added"], p["replaced"]), (js[2], []))

    def test_directional_opt_in_and_capability(self):
        both = {"robust_directions": 2}
        xy = status(stepper_x=both, stepper_y=both)
        mixed = status(stepper_x={"robust_directions": 1}, stepper_y=both)
        pair = status(groups=[XX], singles=(), stepper_x=both)
        cmds = run_js([["calCommands", pc, False, "", enabled]
                       for pc, enabled in ((xy, False), (xy, True), (mixed, True),
                                           (status(), True), (pair, True))])
        base = "PHASE_CORRECTION_CALIBRATE"
        self.assertEqual(cmds, [[base + suffix + " AC"] for suffix in
                               ("", " ROBUST=2 ROBUST_H2=1", " ROBUST=2", "", "")])

    def test_interpolation_requires_both_opt_ins_and_motor_support(self):
        both = {"robust_directions": 2, "robust_h2_verify": True}
        xy = status(stepper_x=both, stepper_y=both)
        old = status(stepper_x=both, stepper_y={"robust_directions": 2})
        cmds = run_js([["calCommands", pc, False, "", enabled, verify]
                       for pc, enabled, verify in (
                           (xy, True, True), (old, True, True),
                           (xy, False, True), (xy, True, False))])
        base = "PHASE_CORRECTION_CALIBRATE"
        check = " ROBUST=2 ROBUST_H2=1"
        self.assertEqual(cmds, [[base + suffix + " AC"] for suffix in
                               (check + " ROBUST_H2_VERIFY=1", check, "", check)])

    def test_choices(self):
        plain = status(stepper_x={"tables": "single", "merge": None})
        awd = status(groups=[XX, YY], singles=(),
                     stepper_x={"tables": "split", "merge": "the tables "
                                "come from a SPLIT=1 calibration"},
                     stepper_y=dict(OK, split="stepper_y + stepper_y1: "
                                    "SPLIT=1 needs microsteps: 8 or more"))
        three = status(groups=[YY + ["stepper_y2"]], singles=("stepper_x",))
        old = {"steppers": ["stepper_x"], "groups": {}}
        js = run_js([["calChoices", s] for s in (plain, awd, three, old)])
        a, b, c, d = js
        self.assertEqual([m["n"] for m in a["motors"]],
                         ["stepper_x", "stepper_y"])
        self.assertTrue(a["installed"])
        self.assertEqual((a["pairs"], a["splittable"], a["splitNow"]),
                         ([], [], False))
        self.assertEqual([m["merge"] for m in a["motors"]],
                         [None, "no calibration report recorded"])
        self.assertEqual([m["label"] for m in b["pairs"]],
                         ["stepper_x + stepper_x1", "stepper_y + stepper_y1"])
        self.assertEqual([m["n"] for m in b["splittable"]], ["stepper_x"])
        self.assertTrue(b["splitNow"])
        self.assertIn("microsteps", b["pairs"][1]["split"])
        self.assertEqual(([m["n"] for m in c["others"]], c["pairs"],
                          c["installed"]), (["stepper_y"], [], False))
        self.assertIsNone(d)

    def test_new_calibration_commands(self):
        cart = status(groups=[YY], singles=("stepper_x",))
        awd = status(groups=[XX, YY], singles=())
        part = status(groups=[XX, YY], singles=(),
                      stepper_y={"split": "stepper_y + stepper_y1: no"})
        three = status(groups=[XX, YY + ["stepper_y2"]], singles=())
        sp = " SPEEDS=20,40"
        js = run_js([
            ["calCommands", cart, False, sp],
            ["calCommands", cart, True, sp],
            ["calCommands", awd, True, ""],
            ["calCommands", part, True, sp],
            ["calCommands", three, True, ""],
            ["calCommands", status(), True, sp],
            ["calCommands", {"steppers": ["stepper_x"]}, True, sp],
            ["calCommands", status(groups=[["stepper b0", "stepper b1"],
                                           YY + ["stepper_y2"]],
                                   singles=()), True, ""]])
        C = "PHASE_CORRECTION_CALIBRATE"
        self.assertEqual(js[0], [C + sp + " AC"])
        # the single motor next to the pair: the same command
        self.assertEqual(js[1], [C + " SPLIT=1" + sp + " AC"])
        self.assertEqual(js[2], [C + " SPLIT=1 AC"])
        # a group SPLIT=1 would refuse: a command per motor
        self.assertEqual(js[3], [
            C + " STEPPER=stepper_x SPLIT=1" + sp + " AC[stepper_x]",
            C + " STEPPER=stepper_y" + sp + " AC[stepper_y]"])
        self.assertEqual(js[4], [C + " STEPPER=stepper_x SPLIT=1"
                                 " AC[stepper_x]",
                                 C + " STEPPER=stepper_y AC[stepper_y]"])
        # nothing to split, a plugin without the status entry
        self.assertEqual(js[5], [C + sp + " AC"])
        self.assertEqual(js[6], [C + sp + " AC"])
        self.assertEqual(js[7][0], C + ' STEPPER="stepper b0" SPLIT=1'
                         ' AC[stepper b0]')

    def test_add_commands(self):
        x = {"n": "stepper_x", "session": "20261209-101500",
             "speeds": [10, 14.5], "harmonics": [1, 2, 4], "axes": "along",
             "model": "table"}
        y = dict(x, n="stepper_y")
        C = "PHASE_CORRECTION_CALIBRATE"
        A = (" MERGE=1 GAPS=0 SOURCE=20261209-101500 SPEEDS=10,14.5 "
             "HARMONICS=1,2,4")
        js = run_js([
            ["addCommands", [x, y], 2],
            ["addCommands", [x], 2],
            ["addCommands", [x], 1],
            ["addCommands", [x, dict(y, session="20261201-080000")], 2],
            ["addCommands", [x, dict(y, speeds=[10])], 2],
            ["addCommands", [x, dict(y, harmonics=[1, 2])], 2],
            ["addCommands", [x, dict(y, model="static")], 2],
            ["addCommands", [dict(x, axes="3d"), dict(y, axes="3d")], 2],
            ["addCommands", [x, y], 3]])
        # all motors, one calibration, the same speeds: one command
        self.assertEqual(js[0], [C + A + " AC"])
        for i in (1, 2):
            self.assertEqual(js[i], [C + " STEPPER=stepper_x" + A
                                     + " AC[stepper_x]"])
        # SOURCE= is one session for all motors of a command
        self.assertEqual(js[3], [
            C + " STEPPER=stepper_x" + A + " AC[stepper_x]",
            C + " STEPPER=stepper_y MERGE=1 GAPS=0 SOURCE=20261201-080000 "
            "SPEEDS=10,14.5 HARMONICS=1,2,4 AC[stepper_y]"])
        for i in (4, 5, 6, 8):
            self.assertEqual(len(js[i]), 2, i)
            self.assertTrue(all(" STEPPER=" in c for c in js[i]), i)
        self.assertIn("SPEEDS=10 ", js[4][1])
        self.assertIn("HARMONICS=1,2 ", js[5][1])
        self.assertEqual(js[7], [C + A + " AXES=3d AC"])


if __name__ == "__main__":
    unittest.main()
