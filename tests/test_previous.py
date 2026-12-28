"""Profile comparison without swapping the previous backup."""
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
from types import SimpleNamespace as Stub
import unittest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import test_motor_harmonics as mh  # noqa: E402
import test_motor_harmonics_fixes as fixes  # noqa: E402
from test_merge import Stepper  # noqa: E402
from test_motor_harmonics import X, Y, Err, profiles  # noqa: E402


@unittest.skipIf(mh.np is None, "needs numpy")
class Previous(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        v = self.v = mh.Verify().make({})
        v.arms = ["off", "on", "previous"]
        v.gcmd = Stub(error=Err, get_int=lambda k, d: 1)
        v.pc.names = [X, Y]
        v.pc.group_of = lambda n: [n]
        v.pc.steppers = {X: Stepper(), Y: Stepper()}
        v.pc.profile_path = str(Path(tmp.name) / "custom.json")
        self.path = profiles.previous_path(v.pc.profile_path)
        self.data = {"version": 2, "plugin": "phase_correction",
                     "saved": "then", "harmonics": mh.HS,
                     "steppers": {n: fixes.entry([1, 2]) for n in v.names}}

    def test_validated_snapshot_even_if_backup_replaced(self):
        v = self.v
        with self.assertRaises(Err):
            v.arm_tables("previous", X)
        profiles.write_atomic(self.path, self.data)
        self.assertTrue(v.arm_tables("previous", X)[1][1])
        Path(self.path).write_text("{}")
        self.assertTrue(v.arm_tables("previous", Y)[1][1])
        self.assertFalse(Path(v.pc.profile_path).exists())

    def test_rejects_changed_group_before_switching(self):
        profiles.write_atomic(self.path, self.data)
        self.v.pc.group_of = lambda n: [X, Y]
        with self.assertRaisesRegex(Err, "group has changed"):
            self.v.arm_tables("previous", X)

    def test_force_cannot_bypass_previous_mismatch(self):
        self.data["steppers"][X]["fingerprint"]["run_current"] = 0.6
        profiles.write_atomic(self.path, self.data)
        with self.assertRaisesRegex(Err, "driver setup"):
            self.v.arm_tables("previous", X)

    def test_backup_warning_does_not_blame_current_tables(self):
        v = self.v
        profiles.write_atomic(self.path, self.data)
        v.arm_tables("previous", X)
        v.names = v.leaders = [X]
        plans = {X: [(40., 10.)]}
        rows, spec = v.measure_arms(plans, {})
        for r in rows:
            if r["arm"] == "previous":
                r["disp_h"][4] = 6.
                r["disp_harm"] = sum(x*x for x in r["disp_h"].values())**.5
        v.finish(plans, rows, spec)
        result = " ".join(v.pc.prompt_lines)
        self.assertIn("current vs previous", result)
        self.assertIn("the previous profile makes H4 worse", result)
        self.assertNotIn("recalibrate this motor", v.lines[-1])
        v.pc.prompt_lines.clear()
        for r in rows:
            if r["arm"] == "on":
                r["disp_h"][4] = 7.
        v.finish(plans, rows, spec)
        self.assertIn("current profile makes H4 worse", " ".join(v.pc.prompt_lines))
        self.assertIn("recalibrate this motor", v.lines[-1])

    def test_direct_pairs_and_partial_results(self):
        v = self.v
        profiles.write_atomic(self.path, self.data)
        v.arm_tables("previous", X)
        plans = {n: [(20., 10.), (40., 10.)] for n in v.leaders}
        rows, spec = v.measure_arms(plans, {})
        for r in rows:
            if r["arm"] == "previous":
                r["disp_harm"] *= .5
        report = v._report(plans, rows, spec)
        self.assertEqual(report["previous_saved"], "then")
        self.assertEqual(set(report["by_arm"]), {"on", "previous"})
        a = report["current_vs_previous"][X]
        self.assertAlmostEqual(a["total"]["change"], -.8)
        self.assertAlmostEqual(a["evidence"][0]["change"], -.8)
        self.assertEqual(a["evidence"][0]["status"], "improved")
        self.assertEqual(a["cells"][0]["blocks"], 3)
        v.finish(plans, rows, spec)
        self.assertIn("current vs previous -80.0%", v.lines[-1])
        rows = [r for r in rows if r["arm"] != "previous"]
        d = v._report(plans, rows, spec)
        self.assertIsNone(d["current_vs_previous"][X]["total"]["change"])
        self.assertIsNotNone(d["by_arm"]["on"][X]["disp_harm"]["total"]["change"])
        json.dumps(d, allow_nan=False)


@unittest.skipUnless(shutil.which("node"), "needs node")
class Panel(unittest.TestCase):
    def test_follow_up_after_calibration(self):
        html = (HERE.parent / "web/index.html").read_text(encoding="utf-8")
        code = html[html.index("function nextStep()"):html.index("// the link guard (linkguard.py)")]
        code += html[html.index("function canCompare("):html.index("function comparisonCurrent(")]
        subprocess.run(["node", "-"], text=True, check=True, input=code + r"""
const assert = require("assert").strict, esc=String, estMin=()=>2, leaders=()=>["x"];
const p = {saved:"now",previous:"then",compare_previous:true,verify_midpoints:true};
const state = {p,ok:true,homed:true}, runState = () => state;
assert.match(nextStep(),/data-click="b-compare"/);
assert.match(nextStep(),/data-click="b-verify"/);
assert.match(nextStep(),/midpoints/);
assert.doesNotMatch(nextStep(),/PHASE_CORRECTION_|RESTORE/);
for (const key of ["verified","busy","printing","why"]) {
  state[key]=true;
  assert.doesNotMatch(nextStep(),/b-compare/);
  delete state[key];
}
state.homed=false;
assert.match(nextStep(),/b-home/);
assert.doesNotMatch(nextStep(),/b-compare/);
state.homed=true;
for (const change of [{profile_ok:false},{previous:null},{compare_previous:false},
    {profile_problems:{x:"driver"}},{forced:true},{saved:null}]) {
  state.p={...p,...change};
  assert.doesNotMatch(nextStep(),/b-compare/);
}
""")

    def test_verdict_and_staleness(self):
        html = (HERE.parent / "web/index.html").read_text(encoding="utf-8")
        code = html[html.index("const pct ="):html.index("const rms =")]
        code += html.split("// >>> profile comparison")[1].split(
            "// <<< profile comparison")[0]
        code += html[html.index("function speedEvidence("):
                     html.index("function hasVerification(")]
        code += html[html.index("function fits("):html.index('// "...-YYYYMMDD')]
        code += html[html.index("function covered("):html.index("function isStale(")]
        subprocess.run(["node", "-"], text=True, check=True, input=code + r"""
const assert = require("assert").strict, esc=String, fmt=String;
const state={saved:"today",previous:"then",compare_previous:true,tables_id:{x:"now",y:"y1"}};
const pc=()=>state, css=String, legend=()=>"",
      chart=x=>{assert.equal(x.series.length,3);return "chart";};
const cell={speed:20,pairs:6,blocks:3,ci:[.1,.3],change:.2,off_um:5,on_um:6};
const d={total:{ci:[.1,.3],change:.2},cells:[cell]};
const dirs=(speed,status="improved")=>[-1,1].map(direction=>({speed,direction,pairs:3,status,
  ci:status==="improved"?[-.5,-.1]:[.1,.5]}));
const a={x:{disp_harm:{cells:d.cells,total:{ci:[-.6,-.4]},evidence:dirs(20)}}};
const data={type:"verify",arms:["off","on","previous"],repeats:3,
  by_arm:{on:a,previous:a},previous_saved:"then",
  tables_id:{x:"now",y:"y1"},current_vs_previous:{x:d}};
const vers={x:{file:"same",data},y:{file:"same",data}};
const overview=()=>comparisonOverview(vers,["x","y"]);
const render=()=>profileComparison(data,"x");
assert(render().includes("Incomplete direction"));
d.evidence=dirs(20,"regression");
assert(render().includes("Review all motors"));
data.meta={steppers:{x:{trim:.9}}};
assert(render().includes("Historical"));
delete data.meta;
data.disturbed={x:{kept_speeds:[40]}};
assert(render().includes("retained at 40"));
assert(!render().includes("Review all motors"));
delete data.disturbed;
data.moves={x:[["x",1]]};
assert(render().includes("Combined move"));
delete data.moves;
data.previous_saved="older";
assert(render().includes("Historical"));
data.previous_saved="then";
d.cells.push({...cell,ci:[-.6,-.2],change:-.4,speed:30});
assert(render().includes("Mixed result"));
d.cells.shift();
d.total.ci=[-.4,-.1];
d.evidence=dirs(30);
a.x.disp_harm.evidence=dirs(30);
a.y=a.x;
assert(overview().includes("Review before switching"));
data.current_vs_previous.y=JSON.parse(JSON.stringify(d));
assert(overview().includes("Keep the current profile"));
vers.y.file="other";
assert.equal(overview(),"");
vers.y.file="same";
state.tables_id.y="other";
assert.equal(overview(),"");
state.tables_id.y="y1";
state.profile_problems={y:"changed"};
assert.equal(overview(),"");
delete state.profile_problems;
state.forced=true;
assert.equal(overview(),"");
delete state.forced;
data.current_vs_previous.y={total:{ci:[.1,.2]},cells:[cell],evidence:dirs(20,"regression")};
a.y={disp_harm:{total:{ci:[-.6,-.4]},evidence:dirs(20)}};
assert(overview().includes("Review before switching"));
d.evidence[0].direction=1;
assert(render().includes("Incomplete direction"));
d.evidence=dirs(30);
d.evidence[1].reason="disturbed";
assert(render().includes("Incomplete direction"));
d.evidence=dirs(30);
data.mixed_band=[{stepper:"x",speed:30}];
assert(render().includes("sensor coverage"));
delete data.mixed_band;
a.x.disp_harm.evidence=dirs(30,"regression");
assert(render().includes("correction off"));
a.x.disp_harm.evidence=dirs(30);
assert(render().includes("Keep it"));
d.evidence=[{status:"inconclusive"}];
assert(render().includes("Inconclusive by direction"));
d.evidence.push({status:"regression"});
assert(render().includes("Mixed result"));
delete d.evidence;
d.cells[0].pairs=5;
assert(render().includes("Incomplete"));
assert.equal(profileComparison({},"x"),"");
d.total.change=-.004102;
assert(render().includes("Current vs previous · −0.4 %"));
assert.equal(pct(.004102), "+0.4 %");
assert.equal(pct(-.94683), "−95 %");
assert.equal(pct(-0), "0 %");
assert.equal(pct(-.00001), "0 %");
assert.equal(pct(null), "–");
""")
