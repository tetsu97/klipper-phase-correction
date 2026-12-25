#!/bin/bash
# Calibration and verification on a simulated delta (klippy batch mode, no
# hardware; delta_sim.py).  Works on a copy of the firmware tree.
#
#   A=~/klipper tests/run_delta.sh
#
# W is a parent directory. Each invocation gets its own tree and log.
set -euo pipefail
A=${A:-$HOME/klipper}
PY=${PY:-$HOME/klippy-env/bin/python}
T=$(cd "$(dirname "$0")" && pwd)
parent=${W:-${TMPDIR:-/tmp}}
mkdir -p "$parent"
W=$(mktemp -d "$(cd "$parent" && pwd)/pc-delta.XXXXXXXX")
echo "Delta simulation: $W"
D=${DICT:-$T/h723.dict}
CAL=${CAL:-PHASE_CORRECTION_CALIBRATE}
VER=${VER:-PHASE_CORRECTION_VERIFY}
# Keep the C wrapper and klippy build isolated across firmware versions.
mkdir "$W/results" "$W/tree"
tar -C "$A" --exclude=phase_correction --exclude=delta_sim.py \
    --exclude='*.so' --exclude=__pycache__ -cf - klippy | tar -C "$W/tree" -xf -
tar -C "$T/.." --exclude='*.so' --exclude=__pycache__ -cf - phase_correction |
    tar -C "$W/tree/klippy/extras" -xf -
cp "$T/delta_sim.py" "$W/tree/klippy/extras/"
cat "$T/delta.cfg" > "$W/sim.cfg"
cat >> "$W/sim.cfg" <<CFG
[phase_correction]
debug: True
auto_enable: False
accel_chip: delta_sim
profile: $W/profile.json
results_dir: $W/results
CFG
cat > "$W/sim.gcode" <<G
SET_KINEMATIC_POSITION X=0 Y=0 Z=400
PHASE_CORRECTION_REF STEPPER=stepper_a MSCNT=100
PHASE_CORRECTION_REF STEPPER=stepper_b MSCNT=500
PHASE_CORRECTION_REF STEPPER=stepper_c MSCNT=900
$CAL
$VER
DELTA_SIM_REPORT
M400
G
cd "$W/tree"
rc=0
nice "$PY" klippy/klippy.py "$W/sim.cfg" -i "$W/sim.gcode" \
    -o /dev/null -d "$D" -l "$W/klippy.log" > "$W/console.log" 2>&1 || rc=$?
if (( rc )); then
    tail -n 40 "$W/console.log" "$W/klippy.log" >&2 || true
    exit "$rc"
fi
sed -n "/SET_KINEMATIC_POSITION pos/,/Reactor garbage/p" "$W/klippy.log"
# Some batch-mode shutdowns leave a zero exit status.
if grep -nE 'Traceback|Invalid sequence|stepcompress o=|Internal error|Move out of range|Transition to shutdown' "$W/klippy.log" ||
    ! grep -qE 'DELTA_SIM strokes [1-9]' "$W/klippy.log" ||
    ! grep -qE 'DELTA_SIM cruise [1-9]' "$W/klippy.log"; then
    echo "Delta simulation failed or produced no measured strokes" >&2
    exit 1
fi
