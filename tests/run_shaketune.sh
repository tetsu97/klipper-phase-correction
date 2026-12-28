#!/bin/bash
# Offline vibration files from a trusted v7 checkout, optionally also v6.
set -euo pipefail
A=${A:-$HOME/klipper}
PY=${PY:-$HOME/klippy-env/bin/python}
T=$(cd "$(dirname "$0")" && pwd)
ST=$(cd "${ST:?set ST to a ShakeTune v7 checkout}" && pwd)
A=$(cd "$A" && pwd)
if [ -n "${ST6:-}" ]; then ST6=$(cd "$ST6" && pwd); fi
parent=$(mktemp -d "${TMPDIR:-/tmp}/pc-shaketune.XXXXXXXX")
parent=$(cd "$parent" && pwd)
for plugin in "$ST" "${ST6:-}"; do
    if [ -z "$plugin" ]; then continue; fi
    if [ "$plugin" = "$ST" ]; then
        low=20
        params="MIN_SPEED=20 MAX_SPEED=100"
    else
        low=2
        params="MAX_SPEED=82"
    fi
    mkdir "$parent/$low"
    cd "$parent/$low"
    tar -C "$A" --exclude=shaketune --exclude=virtual_accelerometer.py \
        --exclude='*.so' --exclude=__pycache__ -cf - klippy | tar -xf -
    cp -R "$plugin/shaketune" klippy/extras/
    cp "$ST/tests/host/virtual_accelerometer.py" klippy/extras/
    sed -e '/^\[tmc2209/,$d' -e 's/kinematics: corexz/kinematics: corexy/' \
        "$T/switchwire.cfg" > sim.cfg
    sed -n '/^\[input_shaper\]/,$p' "$ST/tests/host/printer.cfg" | \
        sed "s/@RESONANCE_X@/62/g;s/@RESONANCE_Y@/44/g;s!@RESULTS@!$PWD/results!g" >> sim.cfg
    printf '\n[force_move]\nenable_force_move: True\n' >> sim.cfg
    cat > sim.gcode <<G
SET_KINEMATIC_POSITION X=125 Y=125 Z=20
REPORT_STATE
CREATE_VIBRATIONS_PROFILE $params SPEED_INCREMENT=20
REPORT_STATE
M400
G
    # v6 accesses importlib.util without importing the submodule on Python 3.12.
    echo 'import importlib.util' > sitecustomize.py
    export PYTHONPATH="$PWD:$PWD/klippy/extras:$T"
    "$PY" klippy/klippy.py sim.cfg -i sim.gcode -o /dev/null -d "$T/h723.dict" \
        -l fw.log >output 2>&1 || { tail -18 fw.log; tail -5 output; exit 1; }
    "$PY" - "$low" <<'PY'
from pathlib import Path
import sys
from types import SimpleNamespace
from _pc import load
from shaketune import ShakeTune

low = int(sys.argv[1])
s, c = load("shaketune", "shaketune_compare")
assert s.supports_min_speed(SimpleNamespace(lookup_object=lambda *a: ShakeTune)) == (low == 20)
log = Path("fw.log").read_text()
assert "Traceback" not in log and "Transition to shutdown" not in log
before, after = [line for line in log.splitlines() if line.startswith("STATE ")]
assert before == after, (before, after)
path, = Path("results/vibrations").glob("vibrationsprofile*.stdata")
rows = list(c.read_stdata(str(path)))
assert sorted(c.angle_speed(t) for t, _ in rows) == [
    (a, v) for a in [45, 135] for v in range(low, low+81, 20)]
assert all(d.shape[1] == 4 and len(d) > 0 for _, d in rows)
print(Path.cwd(), "start", low, "records", len(rows), "samples",
      sum(len(d) for _, d in rows), "state restored")
PY
done
