#!/bin/bash
# Offline only. Run with A=~/klipper PY=~/klippy-env/bin/python.
set -euo pipefail
A=${A:-$HOME/klipper}
PY=${PY:-$HOME/klippy-env/bin/python}
T=$(cd "$(dirname "$0")" && pwd)
parent=${W:-${TMPDIR:-/tmp}}
mkdir -p "$parent"
W=$(mktemp -d "$(cd "$parent" && pwd)/pc-high-speed.XXXXXXXX")
echo "CoreXY simulation $W"
tar -C "$A" --exclude=phase_correction --exclude='*.so' --exclude=__pycache__ -cf - klippy | tar -C "$W" -xf -
tar -C "$T/.." --exclude='*.so' --exclude=__pycache__ -cf - phase_correction | tar -C "$W/klippy/extras" -xf -
cp "$T"/{delta_sim,switchsim}.py "$W/klippy/extras/"
cd "$W"
# Synthetic CoreXY, MCU file output only. Never send these commands to hardware.
sed -e 's/kinematics: corexz/kinematics: corexy/' \
    -e 's/^max_velocity: .*/max_velocity: 450/' \
    -e 's/^max_accel: .*/max_accel: 10000/' \
    -e 's/switchsim head/switchsim xy/' "$T/switchwire.cfg" > sim.cfg
cat >> sim.cfg <<CFG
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
batch() {
    "$PY" klippy/klippy.py sim.cfg -i sim.gcode -o "$1.bin" -d "$T/h723.dict" \
        -l "$1.log" > "$1-console.log" 2>&1 || { tail -25 "$1.log"; exit 1; }
    if grep -Eq 'Traceback|Transition to shutdown' "$1.log"; then exit 1; fi
}
cp init.gcode sim.gcode
echo "PHASE_CORRECTION_CALIBRATE SPEEDS=100,150,180,220,280 ACCEL=8000" >> sim.gcode
echo M400 >> sim.gcode
batch train
cp profile.json saved.json
cal=$(basename calibration-*.json)
cp init.gcode sim.gcode
cat >> sim.gcode <<G
PHASE_CORRECTION_REFIT REPORT=$cal MODEL=table EXTRAPOLATION=high_speed H1_HOLD=580 H1_END=640 OUT=h1.json
PHASE_CORRECTION_REFIT REPORT=$cal MODEL=table EXTRAPOLATION=high_speed H1_HOLD=580 H1_END=640 H2_HOLD=410 H2_END=460 OUT=both.json
PHASE_CORRECTION_VERIFY SPEEDS=280,300,400,480,566,600 MAX_SPEED=430 ACCEL=8000 REPEATS=3 ARMS=off,on,file:h1.json,file:both.json
M400
G
batch compare
cmp profile.json saved.json
grep -q '"trial_coefficients"' verify-*.json
"$PY" "$T/high_speed_check.py"
echo "CoreXY 280 to 600 simulation passed"
# Fixed anchors and fractional motor-speed midpoints, in a fresh batch.
mv verify-*.json original-verify.json
cp init.gcode sim.gcode
echo "PHASE_CORRECTION_VERIFY SPEEDS=145,160,175 MIDPOINTS=1 ACCEL=8000 REPEATS=3" >> sim.gcode
echo M400 >> sim.gcode
batch midpoints
cmp profile.json saved.json
"$PY" - <<'PY'
import json
from pathlib import Path
path, = Path.cwd().glob("verify-*.json")
data = json.loads(path.read_text())
assert len(data["rows"]) == 2*5*2*2*3
for motor in ("stepper_x", "stepper_y"):
    assert data["midpoints"][motor] == [152.5, 167.5]
    checks = data["by_arm"]["on"][motor]["disp_harm"]["evidence"]
    assert {(c["speed"], c["direction"]) for c in checks} == {
        (v, d) for v in (145, 152.5, 160, 167.5, 175) for d in (-1, 1)}
    assert len(checks) == 10
    assert all(c["pairs"] == 3 for c in checks)
path.rename("midpoints.json")
Path("original-verify.json").rename(path)
PY
echo "Fractional midpoints and paired evidence passed"
