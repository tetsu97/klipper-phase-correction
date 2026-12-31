#!/bin/bash
# Offline only. Run with A=~/klipper PY=~/klippy-env/bin/python.
set -euo pipefail
A=${A:-$HOME/klipper}
PY=${PY:-$HOME/klippy-env/bin/python}
T=$(cd "$(dirname "$0")" && pwd)
parent=${W:-${TMPDIR:-/tmp}}
mkdir -p "$parent"
W=$(mktemp -d "$(cd "$parent" && pwd)/pc-virtual.XXXXXXXX")
echo "CoreXY simulation $W"
tar -C "$A" --exclude=phase_correction --exclude='*.so' --exclude=__pycache__ -cf - klippy | tar -C "$W" -xf -
tar -C "$T/.." --exclude='*.so' --exclude=__pycache__ -cf - phase_correction | tar -C "$W/klippy/extras" -xf -
cp "$T"/{delta_sim,switchsim}.py "$W/klippy/extras/"
cd "$W"
# Synthetic CoreXY, MCU file output only. Never send these commands to hardware.
sed -e 's/kinematics: corexz/kinematics: corexy/' \
    -e 's/^max_velocity: .*/max_velocity: 450/' \
    -e 's/^max_accel: .*/max_accel: 10000/' \
    -e 's/switchsim head/switchsim xy/' "$T/switchwire.cfg" > base.cfg
cat >> base.cfg <<CFG
[phase_correction]
debug: True
auto_enable: False
accel_chip: switchsim xy
profile: $W/profile.json
results_dir: $W
compression_error: ${ERROR:-0.000002}
CFG
cat > init.gcode <<'G'
SET_KINEMATIC_POSITION X=125 Y=125 Z=100
PHASE_CORRECTION_REF STEPPER=stepper_x MSCNT=100
PHASE_CORRECTION_REF STEPPER=stepper_y MSCNT=100
G
# Fix both shuffles only in the private copy. ROBUST normally seeds
# from the session timestamp, so a change of wall clock changes which
# candidate sees each synthetic noise sample.
sed -i 's/cal.session, m.name/"20261231-000000", m.name/g' klippy/extras/phase_correction/robust.py
sed -i 's/random.Random()/random.Random(618)/' klippy/extras/phase_correction/verify.py
# Compare every returned position at identical sample times. Only the
# private copy carries this expensive test oracle.
cat >> klippy/extras/phase_correction/history.py <<'PYTHON'

original_lookup = lookup

def lookup(st, t, convention):
    positions = original_lookup(st, t, convention)
    expected = [st.stepper.get_past_mcu_position(x) for x in t]
    np.testing.assert_array_equal(positions, expected)
    return positions
PYTHON
batch() {
    "$PY" klippy/klippy.py sim.cfg -i sim.gcode -o "$1.bin" -d "$T/h723.dict" \
        -l "$1.log" > "$1-console.log" 2>&1 || { tail -25 "$1.log"; exit 1; }
    if grep -Eq 'Traceback|Transition to shutdown' "$1.log"; then exit 1; fi
}
for scenario in standard stress; do
    mkdir "$scenario"
    sed -e "/^\[switchsim xy\]/a scenario: $scenario" \
        -e "s!^results_dir: .*!results_dir: $W/$scenario!" base.cfg > sim.cfg
    cp init.gcode sim.gcode
    cat >> sim.gcode <<'G'
PHASE_CORRECTION_CALIBRATE SPEEDS=40,100,180 ACCEL=8000 BATCH_HISTORY=1
M400
G
    batch "$scenario-train"
    cp profile.json "$scenario/saved.json"
    cp init.gcode sim.gcode
    report=$(basename "$scenario"/calibration-*.json)
    cat >> sim.gcode <<G
PHASE_CORRECTION_CHECK REPORT=$report STEPPER=stepper_x
PHASE_CORRECTION_REFIT REPORT=$report STEPPER=stepper_x MODEL=table H1_OMIT=100 H1_DIRECTION=negative OUT=omit.json
PHASE_CORRECTION_REFIT REPORT=$report STEPPER=stepper_x MODEL=table H1_BLEND=25 H1_DIRECTION=negative OUT=blend.json
PHASE_CORRECTION_VERIFY SPEEDS=40,100,180 ACCEL=8000 REPEATS=3 BATCH_HISTORY=1
M400
G
    batch "$scenario-verify"
    cmp profile.json "$scenario/saved.json"
    "$PY" - "$scenario" <<'PY'
from collections import Counter
import json
from pathlib import Path
from statistics import median
import sys
root = Path(sys.argv[1])
trial = json.loads((root / "blend.json").read_text())
assert trial["h1_blend"] == 25 and trial["h1_direction"] == "negative"
assert list(trial["steppers"]) == ["stepper_x"]
before = json.loads((root / "saved.json").read_text())["steppers"]["stepper_x"]
after = trial["steppers"]["stepper_x"]
omit = json.loads((root / "omit.json").read_text())
assert omit["h1_omit"] == 100
expected = json.loads(json.dumps(before["tables"]))
expected["neg"]["1"] = [p for p in expected["neg"]["1"] if p[0] != 100]
assert omit["steppers"]["stepper_x"]["tables"] == expected
assert "source" not in after
for d, hs in before["tables"].items():
    for h, pts in hs.items():
        assert (after["tables"][d][h] != pts) == (d == "neg" and h == "1")
for kind in ("calibration", "verify"):
    path, = root.glob(kind+"-*.json")
    data = json.loads(path.read_text())
    counts = data["history_counts"]
    assert counts["batch"] and not counts["fallback"], counts
    print(root, kind, counts)
rows = data["rows"]
assert Counter((r["arm"], r["stepper"], r["dir"], r["speed"]) for r in rows) == {
    (arm, m, d, v): 3 for arm in ("off", "on") for m in ("stepper_x", "stepper_y")
    for d in (-1, 1) for v in (40, 100, 180)}
for m in ("stepper_x", "stepper_y"):
    ratios = []
    for v in (40, 100, 180):
        for d in (-1, 1):
            cell = [r for r in rows if (r["stepper"], r["speed"], r["dir"]) == (m, v, d)]
            off, on = [median(r["disp_harm"] for r in cell if r["arm"] == a)
                       for a in ("off", "on")]
            ratios.append(on/off)
    print(root, m, "median residual %.3f, worst %.3f" % (median(ratios), max(ratios)))
    assert median(ratios) < .5 and max(ratios) < 1
PY
done
grep -q 'dropped data during a stroke' stress-verify.log || grep -q 'dropped data during a stroke' stress-verify-console.log
# Drop all sensor data part way through a new calibration.
sed '/^\[switchsim xy\]/a scenario: loss' base.cfg > sim.cfg
cp init.gcode sim.gcode
echo "PHASE_CORRECTION_CALIBRATE SPEEDS=40,100,180 ACCEL=8000 BATCH_HISTORY=1" >> sim.gcode
"$PY" klippy/klippy.py sim.cfg -i sim.gcode -o loss.bin -d "$T/h723.dict" \
    -l loss.log > loss-console.log 2>&1 || true
grep -q 'SWSIM lost capture 5' loss.log
grep -q 'no accelerometer samples' loss.log loss-console.log
if grep -q 'Traceback' loss.log loss-console.log; then exit 1; fi
cmp profile.json stress/saved.json
echo "Dropped samples warned. Sensor loss rejected and profile unchanged."
# Calibration with the optional local recheck enabled, on the quiet plant.
mkdir robust
sed "s!^results_dir: .*!results_dir: $W/robust!" base.cfg > sim.cfg
cp init.gcode sim.gcode
echo "PHASE_CORRECTION_CALIBRATE STEPPER=stepper_x SPEEDS=40,52,64 ROBUST=1 ROBUST_H2=1 ROBUST_ADAPTIVE=1 ROBUST_END=1 GAPS=0 ACCEL=3000" >> sim.gcode
batch robust
"$PY" - robust/calibration-*.json <<'PYTHON'
import json
import sys
with open(sys.argv[1]) as f:
    motor = json.load(f)["steppers"]["stepper_x"]
assert motor["quality"] and motor["robust"]["decision"] == "unchanged"
assert motor["coverage"] and motor["robust"]["endpoints"] == 0
assert not motor["kept"]
PYTHON
mkdir transient
sed -e '/^\[switchsim xy\]/a scenario: transient' \
    -e "s!^results_dir: .*!results_dir: $W/transient!" base.cfg > sim.cfg
batch transient
"$PY" - transient/calibration-*.json <<'PYTHON'
import json
import sys
with open(sys.argv[1]) as f:
    data = json.load(f)
st = data["steppers"]["stepper_x"]
out = st["robust"]
print("Transient", out["decision"], out.get("candidate"))
assert out["decision"] == "accepted", out
assert out["flagged"] and not st["kept"]
assert sum(x["kind"] == "robust_verify" for x in data["runs"]) == 24
PYTHON
mkdir transient_h2
sed -e '/^\[switchsim xy\]/a scenario: transient_h2' \
    -e "s!^results_dir: .*!results_dir: $W/transient_h2!" base.cfg > sim.cfg
sed -i 's/ROBUST=1 /ROBUST=1 ROBUST_H2=1 ROBUST_ADAPTIVE=1 /' sim.gcode
batch transient_h2
"$PY" - transient_h2/calibration-*.json <<'PYTHON'
import json
import sys
with open(sys.argv[1]) as f:
    data = json.load(f)
st = data["steppers"]["stepper_x"]
out = st["robust"]
print("Transient H2", out["decision"], out.get("candidate"))
assert out["harmonic"] == 2 and out["decision"] == "accepted", out
assert out["original"]["h"] == 2 and out["adaptive"]
assert sum(x["kind"] == "robust_verify" for x in data["runs"]) in (24, 48)
PYTHON

# With this second deterministic order the repeated verification improves
# but still fails the original-residual check. Keep that veto covered too.
sed -i 's/20261231-000000/20261231-000005/g' klippy/extras/phase_correction/robust.py
mkdir transient_veto
sed -i "s!^results_dir: .*!results_dir: $W/transient_veto!" sim.cfg
batch transient_veto
"$PY" - transient_veto/calibration-*.json <<'PYTHON'
import json
import sys
with open(sys.argv[1]) as f:
    st = json.load(f)["steppers"]["stepper_x"]
out = st["robust"]
assert out["harmonic"] == 2 and out["decision"] == "unchanged", out
assert out["reason"] == "original calibration residual was smaller", out
assert all(r["status"] == "improved" for r in out["total"] + out["h2"])
assert not any(r.get("robust") for r in st["report"])
print("Transient H2 original residual veto confirmed")
PYTHON

# Same transient in both directions. Each must get its own held-out
# measurements and either a verified change or a recorded veto.
mkdir directional
sed -i "s!^results_dir: .*!results_dir: $W/directional!" sim.cfg
sed -i 's/ROBUST=1 /ROBUST=2 /' sim.gcode
batch directional
"$PY" - directional/calibration-*.json <<'PYTHON'
import json
import sys
with open(sys.argv[1]) as f:
    data = json.load(f)
st = data["steppers"]["stepper_x"]
checks = st["robust"]["directions"]
assert [q["direction"] for q in checks] == [1, -1]
for q in checks:
    sign = q["direction"]
    assert q["flagged"] and q["harmonic"] == 2, q
    assert q["decision"] == "accepted" or q.get("reason"), q
    assert len(q["total"]) == 3 and all(c["direction"] == sign for c in q["total"])
    changed = [r for r in st["report"] if r["dir"] == sign and r.get("robust")]
    assert len(changed) == int(q["decision"] == "accepted"), q
    print("Directional H2", sign, q["decision"], q.get("reason", ""))
assert sum(x["kind"] == "robust_verify" for x in data["runs"]) == sum(
    6 * q["repeats"] for q in checks)
PYTHON

# A smaller transient misses the regular flag. Exercise the optional
# comparison on a real host, including the report and saved calibration.
mkdir subtle
sed -i -e 's/scenario: transient_h2/scenario: subtle_h2/' \
    -e "s!^results_dir: .*!results_dir: $W/subtle!" sim.cfg
sed -i 's/ROBUST=2 /ROBUST=2 ROBUST_H2_VERIFY=1 /' sim.gcode
batch subtle
"$PY" - subtle/calibration-*.json <<'PYTHON'
import json
import sys
with open(sys.argv[1]) as f:
    data = json.load(f)
st = data["steppers"]["stepper_x"]
checks = st["robust"]["directions"]
count = 0
for q in checks:
    print("H2 review", q["direction"], q.get("flagged"),
          q.get("h2_review", {}).get("verification", {}).get("status"))
    assert not q["flagged"] and q["decision"] == "unchanged", q
    v = q["h2_review"]["verification"]
    assert v["status"] in ("improved", "unconfirmed"), v
    count += 6 * v["repeats"]
assert sum(x["kind"] == "robust_verify" for x in data["runs"]) == count
assert not any(r.get("robust") for r in st["report"])
assert all(any(p[0] == 52 for p in st["tables"][key])
           for key in ("2-pos", "2-neg"))
PYTHON
