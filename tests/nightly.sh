#!/bin/bash
# Nightly compatibility check against the latest Klipper master and Kalico
# main (no hardware, the running printer is not touched).
#
# The plugin depends on internal C structures and Python APIs of the
# firmware host code; an upstream change can silently break it.  This script
# updates two upstream checkouts in a cache directory, links the plugin into
# both and runs:
#   1. unit tests (tests/test_*.py)
#   2. the import / C wrapper build (klippy loads the plugin in batch mode)
#   3. run_platform.sh: correction ON vs OFF on both trees (step counts kept,
#      correction effective and of the same size, stock == stock)
#   4. history_probe.py: the step history convention of each tree matches
#      what core.history_convention() assumes for it
#
#   tests/nightly.sh                 # run now
#   CACHE=~/pc-nightly tests/nightly.sh
#
# Cron (skips while the printer is printing, low priority):
#   30 3 * * * $HOME/klipper-phase-correction/tests/nightly.sh --cron
#
# Result: $CACHE/last.txt (one line: date, RESULT, upstream commits) and the
# full log $CACHE/last.log; $CACHE/history.txt keeps the result lines.
# Exit 0 = OK, 1 = FAIL, 2 = skipped.  NOTIFY_CMD, if set, is run with the
# result line as its argument when the result changes (e.g. a Moonraker
# notifier or curl to a chat webhook).
set -u
T=$(cd "$(dirname "$0")" && pwd)
SRC=$(cd "$T/.." && pwd)
CACHE=${CACHE:-$HOME/.cache/phase-correction-nightly}
PY=${PY:-$HOME/klippy-env/bin/python}
KLIPPER_URL=${KLIPPER_URL:-https://github.com/Klipper3d/klipper.git}
KLIPPER_REF=${KLIPPER_REF:-master}
KALICO_URL=${KALICO_URL:-https://github.com/KalicoCrew/kalico.git}
KALICO_REF=${KALICO_REF:-main}
MOONRAKER=${MOONRAKER:-http://localhost:7125}
# the cache trees are reset with 'git reset --hard' / 'git clean -fdx':
# never point CACHE at a real checkout
case "$(basename "$CACHE")" in
    *nightly*) ;;
    *) echo "CACHE must be a dedicated directory named *nightly*"; exit 1 ;;
esac
mkdir -p "$CACHE"

printer_idle() {
    # fail closed: only a definite idle state counts (no printer host at
    # all: set NO_PRINTER=1)
    [ -n "${NO_PRINTER:-}" ] && return 0
    local state
    state=$(curl -s --max-time 5 \
        "$MOONRAKER/printer/objects/query?print_stats=state" 2>/dev/null |
        python3 -c 'import sys,json
try: print(json.load(sys.stdin)["result"]["status"]["print_stats"]["state"])
except Exception: print("unknown")')
    case "$state" in
        standby|complete|cancelled|error) return 0 ;;
    esac
    echo "$(date '+%F %T') SKIPPED (printer $state)" >> "$CACHE/history.txt"
    return 1
}

if [ "${1:-}" = "--cron" ]; then
    printer_idle || exit 2
    exec nice -n 19 ionice -c3 "$0" --run > "$CACHE/last.log" 2>&1
fi

update() { # dir url ref -> prints commit
    local d=$1 url=$2 ref=$3
    if [ ! -d "$d/.git" ]; then
        git clone -q --depth 50 --branch "$ref" "$url" "$d" || return 1
    else
        git -C "$d" fetch -q --depth 50 origin "$ref" || return 1
        git -C "$d" reset -q --hard FETCH_HEAD || return 1
        git -C "$d" clean -qfdx -e klippy/plugins/phase_correction \
            -e klippy/extras/phase_correction || return 1
    fi
    git -C "$d" log -1 --format='%h %cs' HEAD
}
link() { # tree copy-name
    # each tree gets its own copy of the plugin: the C wrapper is built
    # against that tree's headers, and the printer's own installation (and
    # its built wrapper) is never touched
    local dest=$1/klippy/extras copy=$CACHE/plugin-$2
    [ -d "$1/klippy/plugins" ] && dest=$1/klippy/plugins
    rm -rf "$copy"; mkdir -p "$copy"
    cp -r "$SRC/phase_correction" "$copy/"
    rm -f "$copy"/phase_correction/phase_sk*.so
    ln -sfnT "$copy/phase_correction" "$dest/phase_correction"
}

FAILED=0
echo "== $(date '+%F %T') plugin $(git -C "$SRC" log -1 --format='%h' 2>/dev/null)"
KL=$(update "$CACHE/klipper" "$KLIPPER_URL" "$KLIPPER_REF") || {
    echo "FAIL: cannot update Klipper"; FAILED=1; }
KA=$(update "$CACHE/kalico" "$KALICO_URL" "$KALICO_REF") || {
    echo "FAIL: cannot update Kalico"; FAILED=1; }
echo "klipper $KLIPPER_REF: $KL"
echo "kalico $KALICO_REF: $KA"

if [ $FAILED -eq 0 ]; then
    link "$CACHE/klipper" klipper
    link "$CACHE/kalico" kalico
    echo "== unit tests"
    ( cd "$SRC" && "$PY" -m unittest discover -s tests -p 'test_*.py' \
          > "$CACHE/unit.txt" 2>&1 ) || FAILED=1
    tail -3 "$CACHE/unit.txt"
    if [ "${1:-}" = "--run" ] && ! printer_idle; then
        echo "printer became busy - stopping"; exit 2
    fi
    echo "== platform (A = Kalico $KALICO_REF, B = Klipper $KLIPPER_REF)"
    A="$CACHE/kalico" B="$CACHE/klipper" W="$CACHE/work" PY="$PY" \
        "$T/run_platform.sh" || FAILED=1
    # surface plugin errors from the batch logs (layout check, API changes)
    grep -h "phase_correction" "$CACHE"/work/*.log 2>/dev/null |
        grep -iE "error|fatal|disabled|mismatch|traceback" | sort -u | head -20
    echo "== step history convention"
    for tree in "$CACHE/klipper" "$CACHE/kalico"; do
        "$PY" "$T/history_probe.py" --check "$tree" || FAILED=1
    done
    echo "== delta first calibration, previous profile and verification"
    for tree in "$CACHE/klipper" "$CACHE/kalico"; do
        log="$CACHE/work/delta-$(basename "$tree").log"
        if ! A="$tree" W="$CACHE/work" PY="$PY" \
            CAL=$'PHASE_CORRECTION_CHECK\nPHASE_CORRECTION_CALIBRATE SPEEDS=60\nPHASE_CORRECTION_CALIBRATE SPEEDS=60,85' \
            VER=$'PHASE_CORRECTION_VERIFY SPEEDS=60,85 ARMS=off,on,previous\nPHASE_CORRECTION_CHECK' \
            "$T/run_delta.sh" > "$log" 2>&1; then
            tail -30 "$log"
            FAILED=1
            continue
        fi
        grep -E 'motor vibration -|DELTA_SIM cruise' "$log"
        # Known synthetic error. Require at least 90% reduction per tower.
        for tower in a b c; do
            if ! grep -qE "stepper_$tower: on vs off: motor vibration -(9[0-9]|100)%" "$log" ||
               ! grep -q "stepper_$tower: previous vs off:" "$log" ||
               ! grep -q "stepper_$tower: missing tables" "$log" ||
               ! grep -q "stepper_$tower: .*attached, verified since restart" "$log"; then
                echo "FAIL $(basename "$tree") delta tower $tower"
                FAILED=1
            fi
        done
    done
fi

RES=$([ $FAILED -eq 0 ] && echo OK || echo FAIL)
LINE="$(date '+%F %T') $RES klipper $KL / kalico $KA"
PREV=$(awk '$3 != "SKIPPED" {r = $3} END {print r}' \
    "$CACHE/history.txt" 2>/dev/null)
echo "$LINE" | tee "$CACHE/last.txt"
echo "$LINE" >> "$CACHE/history.txt"
if [ -n "${NOTIFY_CMD:-}" ] && [ "$PREV" != "$RES" ]; then
    $NOTIFY_CMD "phase_correction nightly: $LINE" || true
fi
[ $FAILED -eq 0 ]
