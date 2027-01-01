"""Run the inline report loader with controlled Moonraker replies."""
from pathlib import Path
import re
import shutil
import subprocess
import unittest

NODE = shutil.which("node") or shutil.which("nodejs")
HTML = Path(__file__).resolve().parents[1] / "web/index.html"


@unittest.skipUnless(NODE, "requires Node")
class Reports(unittest.TestCase):
    def test_stop_request(self):
        html = HTML.read_text(encoding="utf-8")
        code = html[html.index("const canStop ="):html.index("function runOutcome(")]
        subprocess.run([NODE, "-"], input=code + r"""
const assert = require("assert").strict, S = {}, pc = () => ({last_run:null});
const renderLive = () => {}, render = () => {};
let calls = [];
async function rpc(method) {
  calls.push(method);
  if (calls.length > 1) throw Error("offline");
}
(async () => {
  await requestStop();
  assert.deepEqual(calls, ["printer.phase_correction.stop"]);
  assert.equal(S.stopping, true);
  await requestStop();
  assert.equal(S.stopping, false);
  assert.equal(S.cmdError.msg, "offline");
})().catch(err=>{console.error(err); process.exitCode = 1;});
""", text=True, check=True)

    def test_quality_cards(self):
        html = HTML.read_text(encoding="utf-8")
        code = html[html.index("const esc = s =>"):html.index("const fmtTime =")]
        code += html[html.index("function verifyQuality("):html.index("function viewCalibration(")]
        code += html[html.index("function profileEdge("):html.index("function profilePreview(")]
        subprocess.run([NODE, "-"], input=code + r"""
const assert = require("assert").strict, hsText = a => a.join(",");
const data = {arms:["off","on"], axes:"along", model:"table", accel_rates:{chip:3200}};
assert.equal(verifyQuality(data, "x"), "");
const evidence = [{speed:152.5, direction:1, status:"regression", pairs:3, change:.5, ci:[.4,.6]},
                  {speed:160, direction:-1, status:"inconclusive", reason:"disturbed", pairs:3},
                  {speed:160, direction:1, status:"<unknown>"}];
data.by_arm = {on:{x:{disp_harm:{evidence}}}};
data.mixed_band = [{stepper:"x", speed:160, excluded:[4]}];
data.midpoints = {x:[152.5]};
const card = verifyQuality(data, "x");
assert.match(card, /Regression <b>1/);
assert.match(card, /152.5 .*midpoint/);
assert.match(card, /Disturbed strokes/);
assert.match(card, /Sensor coverage varied/);
assert.doesNotMatch(card, /<unknown>/);
assert.equal(robustQuality({}), "");
const q = {decision:"accepted", candidate:"endpoint", harmonic:2, speed:150, direction:1,
  original:{ok:false,c:[.5,0]}, repeats:4, verified_orders:[1,2,4],
  total:[{speed:135,change:-.75,ci:[-.8,-.7]}, {speed:150,change:Infinity}]};
const result = robustQuality({robust:q, report:[{h:2,dir:1,speed:120,ok:true},
  {h:2,dir:1,speed:150,ok:true,c:[0,.01]}]});
assert.match(result,/last at 120 mm.s/);
assert.match(result,/10.00 mrad · 90.0°/);
assert.match(result,/width:25%/);
const review = robustQuality({robust:{decision:"unchanged", endpoint_reviews:[
  {speed:120, direction:-1, expected_um:.172, priority:"reserve", reasons:["<reserved>"]},
  {speed:Infinity, direction:1, reasons:["invalid"]}, null]}});
assert.match(review,/H2− endpoint at 120 mm.s.*0.172 µm.*reserve.*&lt;reserved&gt;/);
assert.doesNotMatch(review,/invalid|<reserved>/);
const limitedCard = robustQuality({robust:{...q,excluded_orders:[8, "<bad>"]}});
assert.match(limitedCard,/Outside the common sensor band · H8/);
assert.match(limitedCard,/H1, H2, H4/);
assert.doesNotMatch(limitedCard,/<bad>/);
assert.doesNotMatch(result,/500.00 mrad|Infinity/);
assert.match(robustQuality({robust:{decision:"unchanged"}}), /No eligible point/);
const reject = robustQuality({robust:{...q,decision:"unchanged",reason:"<x>",candidate:"<i>"}});
assert.match(reject,/&lt;x&gt;/);
assert.doesNotMatch(reject,/<x>|<i>|Updated/);
const two = robustQuality({robust:{directions:[
  {...q,direction:-1,decision:"unchanged",reason:"<noise>"},q]}});
assert.match(two, /Positive · Accepted/);
assert.match(two, /Negative · Unchanged/);
assert.match(two, /&lt;noise&gt;/);
assert.equal((two.match(/Updated/g)||[]).length, 1);
const repairCheck = {direction:1, decision:"unchanged", trigger:"repair",
  speed:100, harmonic:2, candidate:"standard", probe_mrad:15,
  probes:[{size:10},{size:15},{size:"<x>"}],
  verification:[90,95,100,105,110].map(speed => ({speed,
    pairs:Array(4).fill([.15, speed === 105 ? 1.75 : .5, 1])}))};
const checked = robustQuality({robust:{directions:[repairCheck]}});
assert.match(checked,/selected 10 mrad/);
assert.match(checked,/100 · target/);
assert.match(checked,/\+75\.0%/);
assert.match(checked,/-85\.0%/);
assert.doesNotMatch(checked,/<x>|selected 15 mrad/);
repairCheck.verification[2].pairs[0] = [NaN,1,1];
assert.doesNotMatch(robustQuality({robust:repairCheck}),/geometric mean|NaN/);
const hint = {speed:100,residual_um:1.246,threshold_um:.5};
const view = verification => robustQuality({robust:{directions:[{
  direction:-1,decision:"unchanged",h2_residual:hint,h2_review:{speed:90,verification}}]}});
const improved = view({status:"improved",total:q.total,repeats:4});
assert.match(improved,/Negative · Unchanged/);
assert.match(improved,/H2 interpolation at 90 mm.s/);
assert.match(improved,/Improved in the paired test. Measured point kept/);
assert.match(improved,/100 mm.s warrants a repeat/);
assert.match(improved,/1.246 µm/);
assert.match(improved,/4 pairs per speed/);
assert.match(improved,/width:25%/);
assert.doesNotMatch(improved,/No eligible point|Accepted/);
assert.match(view(),/Suggested comparison only/);
assert.match(view({status:"skipped",reason:"<x>"}),/Comparison skipped.*[\s\S]*&lt;x&gt;/);
assert.match(view({status:"unconfirmed",detail:"<test>"}),/Improvement unconfirmed/);
assert.doesNotMatch(view({status:"unconfirmed",detail:"<test>"}),/<test>/);
const speeds = [80,100,120,280];
const st = {speeds, accel_chip:"chip", period_mm:.8, members:["x"], fingerprint:"ok",
  tables:{"1-pos":[[280,.01,0]]}, report:speeds.map(speed => ({speed, dir:1, ok:true, h:1, c:[.01,0]}))};
st.report.push({speed:120, dir:-1, ok:false, h:4, why:"<skipped>"});
const summary = calibrationQuality(data, "x", st, [1,4]);
const icm = {...data, accel_rates:{chip:15816}, accel_limits_hz:{chip:3979}};
const icmRow = {...st, speeds:[80,400], report:[{speed:80, dir:1, ok:true, h:8}]};
assert.match(calibrationQuality(icm, "x", icmRow, [8]), /3979 Hz/);
assert.match(calibrationQuality(icm, "x", icmRow, [8]), /397.9 mm.s/);
assert.doesNotMatch(calibrationQuality({...icm,accel_limits_hz:{}}, "x", icmRow, [8]), /3979 Hz/);
assert.match(summary,/Stable endpoint/);
const tail = { ...st, report:[...st.report, {h:2,dir:1,speed:80,ok:true},
  {h:2,dir:1,speed:100,ok:true}, {h:2,dir:1,speed:120,ok:false,why:"inconsistent probes"}] };
assert.match(calibrationQuality(data,"x",tail,[2]), /Review/);
assert.doesNotMatch(calibrationQuality(data,"x",tail,[2]), /Recheck recommended/);
tail.coverage = [{h:2,dir:1,last:100,status:"recheck_recommended",recommended:120,
                 signal_snr:9,before_um:.32,expected_um:.41}];
assert.match(calibrationQuality(data,"x",tail,[2]), /SNR 9.0/);
assert.match(calibrationQuality(data,"x",tail,[2]), /last accepted 100 mm.s · recheck 120/);
tail.report.at(-1).why = "weak probe response";
assert.doesNotMatch(calibrationQuality(data,"x",tail,[2]), /Recheck recommended/);
assert.match(summary,/80–280/);
assert.match(summary,/Good/);
const limited = {...st, report:[80,100,120].map(speed=>({speed,dir:1,h:4,ok:true}))};
assert.match(calibrationQuality(data,"x",limited,[4]), /Sensor limit/);
assert.match(summary,/H4 ≈ 240.0/);
assert.match(summary,/120 · &lt;skipped&gt;/);
assert.doesNotMatch(summary,/<skipped>/);
assert.doesNotMatch(calibrationQuality(data,"x",st,[4]), /280 · missing/);
assert.doesNotMatch(calibrationQuality({...data, warm:true},"x",st,[1]), /Stable endpoint/);
""", text=True, check=True)

    def test_midpoints_off_by_default_and_capability_gated(self):
        html = HTML.read_text(encoding="utf-8")
        code = html[html.index("const esc = s =>"):html.index("const fmtTime =")]
        code += html[html.index("const SP_POINTS ="):html.index('document.getElementById("b-toggle").onclick')]
        subprocess.run([NODE, "-"], input=code + r"""
const assert = require("assert").strict, S = {status:{}}, nodes = {};
const p = {speeds:{verify:[145,160,175]}}, pc = () => p;
const node = id => nodes[id] || (nodes[id] = {});
const document = {getElementById:node}, el = {querySelector:node, querySelectorAll:() => []};
assert.doesNotMatch(spForm("verify").html, /sp-midpoints/);
p.verify_midpoints = true;
assert.doesNotMatch(spForm("calibration").html, /sp-midpoints/);
const f = spForm("verify");
assert.match(f.html, /sp-midpoints/);
f.bind(el);
assert.equal(f.args(),"");
node("#sp-midpoints").onchange({target:{checked:true}});
assert.equal(f.args()," MIDPOINTS=1");
assert.match(node("#sp-head").textContent, /2 midpoints/);
node("#sp-max").oninput({target:{value:"145"}});
assert(!f.valid());
node("#sp-reset").onclick({preventDefault:()=>{}});
assert(f.valid());
assert.equal(f.args(),"");
""", text=True, check=True)

    def test_overview_with_calibration_before_first_verify(self):
        html = HTML.read_text(encoding="utf-8")
        code = html[html.index("async function fillOverview()"):
                    html.index("// report formats this panel reads")]
        code += html[html.index("function speedEvidence("):
                     html.index("function repeatAdvice(")]
        code += html[html.index("function verifies("):
                     html.index("function isStale(")]
        code += html.split("// >>> profile comparison")[1].split(
            "// <<< profile comparison")[0]
        code += html[html.index("function logAvg("):
                     html.index("function verKpi(")]
        subprocess.run([NODE, "-"], input=code + r"""
const assert = require("assert").strict, el = {}, S = {files:[{}]};
const document = {getElementById: id => id === "ov-latest" ? el : null,
                  body:{contains: () => true}};
const pc = () => ({}), leaders = () => ["x"], uniq = a => [...new Set(a)];
const esc = String, tile = (...a) => a.join(" "), reportDate = String;
const pct = String, fits = () => true, bindView = () => {}, drawAll = () => {};
const x = {report:[{speed:40, dir:1, ok:true, disp_um:1, resid_um:0.1}]};
const cal = {file:"calibration-example.json", data:{steppers:{x}}};
const buttons = () => {}, isStale = () => false;
const data = {arms:["off","on"], repeats:3}, move = "move X";
let history = {};
const latestReports = async (type,want,coverage) =>
  type === "calibration" ? {x:cal} : coverage ? history : {};
async function check() {
  await fillOverview();
  assert.match(el.innerHTML, /calibration estimate/);
  assert.match(el.innerHTML, /not verified yet/);
  assert(!S.verified);
  for (history of [{x:{data}}, {[move]:{data:{...data,moves:{[move]:[["x",1]]}}}}]) {
    await fillOverview();
    assert.match(el.innerHTML, /calibration estimate/);
    assert.doesNotMatch(el.innerHTML, /not verified yet/);
    assert(S.verified);
  }
}
check().catch(e => {console.error(e); process.exitCode = 1;});
""", text=True, check=True, timeout=15)

    def test_loader(self):
        html = HTML.read_text(encoding="utf-8")
        code = html.split("// >>> report store\n")[1].split("// <<< report store")[0]
        for name in ("numbers", "readable", "verifies", "verSummary", "fits",
                     "covered", "isStale", "tstamp"):
            code += re.search(r"^function %s\([^\n]*?(?: \}$|\n.*?^\})" % name,
                              html, re.M | re.S).group() + "\n"
        code += re.search(r"^const NUM_KEYS = .*", html, re.M).group()
        subprocess.run([NODE, "-"], input=code + TEST, text=True,
                       check=True, timeout=15)


TEST = r"""
const assert = require("assert").strict, S = { sel: {} };
let dir = "config/a", files = [], calls = 0, queue = [], version = 0;
const resultsDir = () => dir, fileHref = name => dir + "/" + name;
const status = {tables_id:{x:"id", y:"current", xy:"current"}, trim:{}};
const pc = () => status;
const render = () => {}, loadLabels = async () => ({});
let rpc = async () => ({files});
const fetch = async url => {
  ++calls;
  const data = {url, version, type:"verify", schema:3, repeats:"2",
    arms:["off","on"], rows:[{speed:"42"}], tables_id:{x:"id",y:url.endsWith("/verify-0.json") ? "current" : "old"},
    moves:{xy:[["x",1],["y",1]]}, by_arm:{on:{xy:{disp_harm:{cells:[good]}}}}};
  return queue.length ? queue.shift() : Promise.resolve({ok:true, json:async () => data});
};
const good = {speed:40, pairs:4, blocks:2, change:-0.8, ci:[-0.9,-0.6]};
async function test() {
  const report = {arms:["off","on"], repeats:2, tables_id:{xy:"current"},
    by_arm:{on:{xy:{disp_harm:{cells:[good]}}}}};
  assert.equal(fits(null,"xy"),null);
  assert(hasVerification(report,"xy"));
  assert.equal(repeatAdvice(report,"xy"),"");
  for (const bad of [{blocks:1}, {pairs:1}, {ci:[null,null]}, {ci:[2,1]}, {ci:[0,Infinity]}, {change:null}])
    assert.equal(speedEvidence({...good,...bad}),"missing");
  report.by_arm.on.xy.disp_harm.cells.push({...good,speed:30,ci:[-1,0]},
    {...good,speed:60,change:.3,ci:[.1,.4]});
  assert(hasVerification(report,"xy"));
  report.by_arm.on.xy.disp_harm.cells.push({...good,speed:90,blocks:1});
  assert(!hasVerification(report,"xy"));
  const advice = repeatAdvice(report,"xy");
  for (const v of [30,60,90]) assert(advice.includes(v+" mm/s"));
  assert(!advice.includes("40 mm/s"));
  for (const skip of [{moves:{xy:[["x",1]]}}, {sweep:true}, {tables_id:{}},
                      {tables_id:{xy:"old"}}, {arms:["off","on","zero"]}])
    assert.equal(repeatAdvice({...report,...skip},"xy"),"");
  const group = {...report, type:"verify", schema:3, groups:{x:["x","y"]},
    tables_id:{x:"id",y:"current"}, meta:{steppers:{y:{trim:.9,extra:"large"}}},
    by_arm:{on:{x:{disp_harm:{cells:[good]}}}}};
  const summary = verificationSummary("test",group);
  assert.deepEqual(summary.meta.steppers.y,{trim:.9});
  for (const data of [group,summary]) {
    assert.equal(fits(data,"x"),false);
    status.trim.y=.9;
    assert.equal(fits(data,"x"),true);
    status.tables_id.y="other";
    assert(isStale({data},null,"x"));
    status.tables_id.y="current";
    delete status.trim.y;
  }
  delete status.tables_id.xy;
  const moves = {...group,moves:{left:[["x",1]],right:[["y",-1]]},
    by_arm:{on:{left:group.by_arm.on.x,right:{disp_harm:{cells:[{...good,blocks:1}]}}}}};
  assert(!hasVerification(moves,"left"));
  assert.equal(fits(moves,"left"),false);
  assert.equal(fits({...group,meta:{}}, "x"),true);
  status.trim.y=.9;
  assert.equal(fits({...group,meta:{}}, "x"),false);
  delete status.trim.y;
  files = Array.from({length:200}, (_,i) => ({filename:"verify-"+i+".json", modified:i, size:123}));
  await refreshFiles();
  const name = files[0].filename;
  const [a,b,c] = await Promise.all([loadReport(name),loadReport(name),loadReport(name,true)]);
  assert.equal(calls,1);
  assert.equal(a,b);
  assert.equal(a.rows[0].speed,42);
  assert.deepEqual(c.keys,["xy"]);
  assert.deepEqual(c.moves,a.moves);
  assert.deepEqual(c.tables_id,a.tables_id);
  for (const f of files) await loadReport(f.filename);
  assert.equal(reports.size,16);
  assert(!reports.has(name));
  for (const f of files) await loadReport(f.filename,true);
  const count = calls;
  for (const f of files) await loadReport(f.filename,true);
  assert.equal(calls,count);
  assert.equal(verificationIndex.size,200);
  const covered = await latestReports("verify", ["xy"], true);
  assert.equal(covered.xy.file, name);
  assert.equal(calls, count);
  const shown = await latestReports("verify", ["xy"]);
  assert.equal(shown.xy.file, "verify-199.json");
  S.pin = {verify:name};
  assert.equal((await latestReports("verify", ["xy"])).xy.file, name);
  for (const d of verificationIndex.values()) assert(!d.rows && !d.by_arm);
  for (const field of ["modified","size"]) {
    version++;
    files[0][field]++;
    await refreshFiles();
    assert(!verificationIndex.has(name));
    assert.equal((await loadReport(name)).version,version);
  }
  ++version;
  maybeRefreshFiles({item:{root:"config",path:"a/"+name}});
  assert.equal((await loadReport(name)).version,version);
  ++version;
  await refreshFiles(true);
  assert.equal((await loadReport(name)).version,version);
  dir = "config/b";
  await refreshFiles();
  assert.equal((await loadReport(name)).url, dir+"/"+name);
  for (const fail of [false,true]) {
    let finish;
    queue.push(new Promise(res => finish=res));
    forgetReport(name);
    const old = loadReport(name);
    maybeRefreshFiles({source_item:{root:"config",path:"b/"+name}});
    const fresh = await loadReport(name);
    finish({ok:!fail,status:500,json:async () => a});
    await assert.rejects(old,fail ? /HTTP 500/ : /changed/);
    assert.equal(await loadReport(name),fresh);
  }
  forgetReport(name);
  queue.push({ok:false,status:404});
  await assert.rejects(loadReport(name),/404/);
  assert(await loadReport(name));
  await loadReport(name,true);
  let slow;
  rpc = () => new Promise(resolve => slow=resolve);
  const older = refreshFiles();
  rpc = async () => ({files:[]});
  await refreshFiles();
  slow({files});
  await older;
  assert.equal(S.files.length,0);
  assert.equal(reports.size+verificationIndex.size+pendingReports.size,0);
}
test().catch(e => { console.error(e); process.exitCode = 1; });
"""


@unittest.skipUnless(NODE, "requires Node")
class ProfilePreview(unittest.TestCase):
    def test_overlay_accepted_table_points(self):
        html = HTML.read_text(encoding="utf-8")
        code = html[html.index("function profileOverlay("):
                    html.index("async function profilePng(")]
        code += html[html.index("function psRound("):
                     html.index("// The helper's state for one motor")]
        subprocess.run([NODE, "-"], input=code + r"""
const assert = require("assert").strict, SERIES = () => ["a","b","c","d"];
const hs = [1,2,4,8], rad = Math.PI/180;
const st = {period_mm:.8, report:[
  {h:1,dir:1,speed:30,ok:true}, {h:1,dir:1,speed:40,ok:false},
  {h:1,dir:1,speed:50,ok:true}, {h:2,dir:1,speed:30.004,ok:true},
  {h:2,dir:-1,speed:30,ok:true}, {h:4,dir:1,speed:30,ok:true}
], tables:{
  "1-pos":[[20,.01,179*rad],[30,.01,179*rad],[40,.008,-179*rad],
           [50,.012,-178*rad],[55,.012,0],[60,0,0]],
  "2-pos":[[30,.005,-1]], "2-neg":[[30,.006,2]], "4-pos":[[30,0,0]]
}};
const original = JSON.stringify(st), plus = profileOverlay(st,hs,1,"mrad");
assert.deepEqual(plus.missing,["H4","H8"]);
assert.deepEqual(plus.plots[0].series.map(s=>s.points),[[[30,10],[50,12]],[[30,5]]]);
assert.ok(Math.abs(plus.plots[1].series[0].points[1][1]-182)<1e-8);
const minus = profileOverlay(st,hs,-1,"µm",[2]);
assert.deepEqual(minus.missing,[]);
assert.equal(minus.plots[0].series[0].color,plus.plots[0].series[1].color);
assert.ok(Math.abs(minus.plots[0].series[0].points[0][1]-.006*800/(2*Math.PI))<1e-9);
assert.equal(minus.plots[1].series[0].points.length,1);
assert.deepEqual(profileOverlay(st,hs,1,"mrad",[]).plots[0].series,[]);
assert.equal(JSON.stringify(st),original);
st.tables["1-pos"] = [[30,NaN,0]];
assert.equal(profileOverlay(st,hs,1,"mrad",[1]).bad.length,1);
""", text=True, check=True)

    def test_direction_stability_and_cutoff(self):
        html = HTML.read_text(encoding="utf-8")
        code = html[html.index("function profileEdge("):
                    html.index("async function profilePng(")]
        code += html[html.index("function psSmoothstep("):
                     html.index("function psLookup(")]
        subprocess.run([NODE, "-"], input=code + r"""
const assert = require("assert").strict, SERIES = () => ["a","b"];
const hiwPoints = p => p || [];
const speeds = [60,80,90,100,150];
const report = speeds.flatMap(speed => [1,-1].map(dir => ({
  speed,dir,h:1,ok:!(speed === 80 && dir < 0),
  c:[speed === 90 || speed === 150 ? -.01 : .01, 0]
})));
const st = {speeds, gap_points:[90], report, period_mm:.8,
  members:["x"],fingerprint:{},tables:{"1-pos":[[60,.01,0],[100,.01,0]]}};
const data = {steppers:{x:st},axes:"along",model:"table"};
const m = profilePreview(data,"x",1,100);
assert.deepEqual(m.cuts,[100,150]);
assert.equal(m.extended,true);
assert.match(m.notes[0],/stable/);
assert.match(m.notes[1],/three accepted/);
const lines = m.plots[0].series.filter(s => s.dash);
assert.equal(lines.length,2);
assert.deepEqual(lines[0].points.slice(-1)[0],[125,0]);
assert.deepEqual(lines[1].points.slice(-1)[0],[165,0]);
assert.equal(profilePreview(data,"x",1,150).extended,false);
assert.equal(profilePreview(data,"x",2,100).preview,false);
const long = profilePreview(data,"x",1,100,"long");
assert.equal(long.plots[0].series.find(s => s.name === "+ long H1").points.slice(-1)[0][0],200);
st.report = report.concat(report.map(r => ({...r,h:2})));
st.protected_speeds = [60,80,100,150];
const short = profilePreview(data,"x",2,100,"long");
assert.deepEqual(short.boundaries,st.protected_speeds);
assert.equal(short.plots[0].series.find(s => s.name === "+ short H2").points.slice(-1)[0][0],145);
st.report.find(r => r.h===2 && r.speed===80 && r.dir===1).c = [.013,0];
assert.equal(profilePreview(data,"x",2,100).extended,false);
assert.equal(profilePreview(data,"x",1,100).extended,true);
st.members.push("x1");
assert.equal(profilePreview(data,"x",1,100).preview,false);
""", text=True, check=True)
