#!/bin/bash
# Offline only. Run with A=~/klipper PY=~/klippy-env/bin/python.
set -euo pipefail
A=${A:-$HOME/klipper}
PY=${PY:-$HOME/klippy-env/bin/python}
T=$(cd "$(dirname "$0")" && pwd)
parent=${W:-${TMPDIR:-/tmp}}
mkdir -p "$parent"
W=$(mktemp -d "$(cd "$parent" && pwd)/pc-switchwire.XXXXXXXX")
echo "Switchwire simulation $W"
tar -C "$A" --exclude=phase_correction --exclude='*.so' --exclude=__pycache__ -cf - klippy | tar -C "$W" -xf -
tar -C "$T/.." --exclude='*.so' --exclude=__pycache__ -cf - phase_correction | tar -C "$W/klippy/extras" -xf -
cp "$T"/{delta_sim,switchsim}.py "$W/klippy/extras/"
cd "$W"
for run in default bed first near high shared modes; do
    mkdir "$run"
    cp "$T/switchwire.cfg" sim.cfg
    if [ "$run" = bed ]; then echo '[switchsim bed]' >> sim.cfg; fi
    cat >> sim.cfg <<CFG
[phase_correction]
debug: True
auto_enable: False
accel_chip: switchsim head
profile: $W/$run/profile.json
results_dir: $W/$run
CFG
    cat > sim.gcode <<'G'
SET_KINEMATIC_POSITION X=125 Y=125 Z=100
PHASE_CORRECTION_REF STEPPER=stepper_x MSCNT=100
PHASE_CORRECTION_REF STEPPER=stepper_z MSCNT=100
G
    opts="SPEEDS=40,80,100,120 ACCEL=2000"
    error=""
    case "$run" in
        default) opts="SPEEDS=40,60,80,100,120 ACCEL=2000" ;;
        bed|shared)
            echo "steppers: stepper_x,stepper_z,stepper_y" >> sim.cfg
            echo "PHASE_CORRECTION_REF STEPPER=stepper_y MSCNT=100" >> sim.gcode
            if [ "$run" = bed ]; then
                echo "accel_chip_stepper_y: switchsim bed" >> sim.cfg
                opts="$opts Z_HEIGHT=20"
            else
                error="CoreXZ Y needs a separate bed accelerometer"
            fi ;;
        first) opts="SPEEDS=20,40,60 ACCEL=600 TRAVEL_SPEED=40" ;;
        near) echo "calibration_z_height: 5" >> sim.cfg
              error="CoreXZ Z_HEIGHT must be between" ;;
        high) opts="$opts Z_HEIGHT=239"
              error="not enough CoreXZ travel" ;;
        modes) opts="$opts JOINT=1"
               error="CoreXZ beta supports isolated" ;;
    esac
    echo PHASE_CORRECTION_CHECK >> sim.gcode
    echo "PHASE_CORRECTION_CALIBRATE $opts" >> sim.gcode
    if [ -z "$error" ]; then
        echo "PHASE_CORRECTION_VERIFY $opts REPEATS=3" >> sim.gcode
        echo PHASE_CORRECTION_CHECK >> sim.gcode
    fi
    echo SW_REPORT_HEAD >> sim.gcode
    if [ "$run" = bed ]; then echo SW_REPORT_BED >> sim.gcode; fi
    echo M400 >> sim.gcode
    log=$run/fw.log
    rc=0
    "$PY" klippy/klippy.py sim.cfg -i sim.gcode -o /dev/null -d "$T/h723.dict" \
        -l "$log" > "$run/console.log" 2>&1 || rc=$?
    if grep -Eq 'Traceback|Transition to shutdown' "$log"; then tail -25 "$log"; exit 1; fi
    if [ -n "$error" ]; then
        grep -Fq "$error" "$log"
        grep -q 'SWSIM head cruise 0 ' "$log"
        test ! -f "$run/profile.json"
    else
        if (( rc )); then tail -25 "$log"; exit 1; fi
        for n in x z; do
            if [ "$run" = first ]; then
                grep -q "stepper_$n: motor vibration .*average over 20-60 mm/s" "$log"
            else
                grep -q "stepper_$n: skipping 120 mm/s" "$log"
            fi
            grep -q "stepper_$n: .*attached, verified since restart" "$log"
        done
        grep -Eq 'SWSIM head cruise [1-9][0-9]+ other_max_um 0\.0000' "$log"
        if [ "$run" = bed ]; then
            grep -q 'stepper_y: .*attached, verified since restart' "$log"
            grep -Eq 'SWSIM bed cruise [1-9][0-9]+ other_max_um 0\.0000' "$log"
        else
            grep -q 'centre Z125.0, allowed Z10.0..240.0' "$log"
        fi
    fi
    if [ "$run" = default ]; then
        # A second process can address the first run's timestamped report.
        # The trial must be file-only and leave the saved profile alone.
        cp "$run/profile.json" saved.json
        cal=$(basename "$run"/calibration-*.json)
        cat > sim.gcode <<G
SET_KINEMATIC_POSITION X=125 Y=125 Z=100
PHASE_CORRECTION_REF STEPPER=stepper_x MSCNT=100
PHASE_CORRECTION_REF STEPPER=stepper_z MSCNT=100
PHASE_CORRECTION_REFIT REPORT=$cal MODEL=table MAX_MOTOR_SPEED=100 OUT=base.json
PHASE_CORRECTION_REFIT REPORT=$cal MODEL=table MAX_MOTOR_SPEED=100 EXTRAPOLATION=adaptive OUT=adaptive.json
PHASE_CORRECTION_REFIT REPORT=$cal MODEL=table MAX_MOTOR_SPEED=100 EXTRAPOLATION=long_h2 OUT=combined.json
PHASE_CORRECTION_REFIT REPORT=$cal MODEL=table MAX_MOTOR_SPEED=80 EXTRAPOLATION=high_speed H1_HOLD=120 H1_END=160 H2_HOLD=105 H2_END=130 OUT=trial.json
PHASE_CORRECTION_VERIFY $opts REPEATS=3 ARMS=off,file:base.json,file:adaptive.json,file:combined.json,file:trial.json
M400
G
        "$PY" klippy/klippy.py sim.cfg -i sim.gcode -o /dev/null -d "$T/h723.dict" \
            -l "$run/refit.log" > "$run/refit-console.log" 2>&1 || {
            tail -25 "$run/refit.log"
            exit 1
        }
        cmp saved.json "$run/profile.json"
        grep -q '"extrapolation": "adaptive"' "$run/adaptive.json"
        grep -q 'file:adaptive.json' "$run"/verify-*.json
        grep -q '"protected_speeds"' "$run/$cal"
        grep -q '"extrapolation": "long_h2"' "$run/combined.json"
        grep -q 'file:combined.json' "$run"/verify-*.json
        grep -q '"extrapolation": "high_speed"' "$run/trial.json"
        grep -q '"trial_coefficients"' "$run"/verify-*.json
        echo "REFIT and five-arm comparison passed"
        echo "User-defined H1/H2 holds and verification diagnostics passed"
    fi
    echo "$run passed"
done
