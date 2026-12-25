#!/bin/bash
# Cross-firmware check (Klipper batch mode, no hardware).  Each test G-code
# runs four times on two firmware trees:
#   on     the plugin with the correction enabled (debug tables)
#   zero   the same with all table magnitudes 0: attached, flushed and
#          compressed like "on", only without a shift
#   off    the same G-code with ENABLE replaced by DISABLE
#   stock  without the [phase_correction] section, the plugin commands
#          replaced by M400
# Checks per tree and stepper: off == stock bit-identical (step clocks and
# directions); on has the same step count and net travel as zero and an
# on-zero delta of the same size on both trees (stock test: no delta).
# (Klipper mainline's step generation depends slightly on where it is
# flushed - a few extra step pairs, net travel the same - so "on" is
# compared with "zero", which flushes at the same points.)
#
#   A=~/kalico-pc-test B=~/klipper-mainline tests/run_platform.sh [tests...]
#   tests: stock skp is dis home (default), fm (FORCE_MOVE), res
#   (TEST_RESONANCES-like back-and-forth).  home and res get only the
#   checks within each run (no step generation error, steps in order):
#   batch mode takes the print time after homing or a long flush from the
#   wall clock (clocksync of a file output estimates the MCU clock from
#   the host's time), so two runs of the same G-code differ in step times
#   and, after homing, in step counts.
#   On and zero may differ by a few step pairs where the correction is
#   finer than a microstep (64/256 microsteps), or where it moves a
#   turnaround across a microstep boundary (the correction applies down to
#   0.5 mm/s since 0.13.1: one step further out and one more back): the net
#   travel and the number of direction changes must agree.  With the same
#   direction changes the delta is taken per stretch between them (paired
#   at the offset where the step times agree best, the extra step of a
#   turnaround left out), otherwise up to the first differing direction
#   change.
#   USTEPS=256: the same with 256 microsteps on X/Y (the decoder keeps
#   every step of all eight runs: several GB for "is", too much for a Pi)
#   MEM_MB: memory limit of the decoder (default 60 % of the RAM), so that
#   a too large test fails instead of making the host swap
#   HP=1: high_precision_step_compress on X/Y (Kalico bleeding-edge, both
#   trees, e.g. A=B=the same checkout) with DICT= the data dictionary of a
#   firmware built with high-precision stepping
#
# Both trees need the plugin linked (klippy/plugins or klippy/extras).
# Kalico and Klipper differ slightly in their own step timing, so the
# on-zero deltas agree closely (within 10 %), not bit-exactly.
set -u
A=${A:-$HOME/kalico-pc-test}
B=${B:-$HOME/klipper-mainline}
PY=${PY:-$HOME/klippy-env/bin/python}
T=$(cd "$(dirname "$0")" && pwd)
W=${W:-/tmp/pc-platform}
D=${DICT:-$T/h723.dict}
mkdir -p $W
if [ -n "${USTEPS:-}" ]; then
  # X/Y only: the [stepper_*] and [tmc5160 stepper_*] sections of X and Y
  awk -v u="$USTEPS" '/^\[/ {xy = ($0 ~ /stepper_[xy]\]/)}
       xy && /^microsteps:/ {$0 = "microsteps: " u} {print}' \
      ${BATCH_CFG:-$T/batch.cfg} > $W/stock.cfg
else
  cat ${BATCH_CFG:-$T/batch.cfg} > $W/stock.cfg
fi
if [ "${HP:-0}" = 1 ]; then
  awk '{print} /^\[stepper_[xy]\]/ {print "high_precision_step_compress: True"}' \
      $W/stock.cfg > $W/stock_hp.cfg && mv $W/stock_hp.cfg $W/stock.cfg
fi
cp $W/stock.cfg $W/plug.cfg
cat >> $W/plug.cfg <<CFG
[phase_correction]
steppers: stepper_x, stepper_y
harmonics: 1,2,4,8
blend_band: 10
fade_start: 0
fade_end: 0
debug: True
auto_enable: False
profile: $W/plug_profile.json
results_dir: $W
CFG
# PC_EXTRA: more [phase_correction] options, e.g. "link_budget: 8000" (the
# link guard then changes the tolerance in batch mode too)
[ -n "${PC_EXTRA:-}" ] && printf "%s\n" "$PC_EXTRA" >> $W/plug.cfg
complete() {
  # Driver SPI traffic also occurs mid-move. For the standard fixture
  # require both active-low XY enables to go high after the last step.
  # Custom configurations may have other pins or no digital enables.
  local dump=$W/last.dump
  ( cd "$A" && "$PY" -m klippy.parsedump "$D" "$1" ) > "$dump" || return 1
  if [ -n "${BATCH_CFG:-}" ] || [ "${HP:-0}" = 1 ] ||
     [[ $2 != stock_* && $2 != skp_* && $2 != is_* && $2 != dis_* ]]; then
    tail -1 "$dump" | grep -qE "queue_digital_out|spi_send|tmcuart_send"
    return
  fi
  awk '
    $1 == "config_digital_out" && $3 == "pin=PC14" { x = $2 }
    $1 == "config_digital_out" && $3 == "pin=PE4" { y = $2 }
    $1 == "queue_step" { moved = 1; offx = offy = 0 }
    $1 == "queue_digital_out" && $2 == x { offx = ($4 == "on_ticks=1") }
    $1 == "queue_digital_out" && $2 == y { offy = ($4 == "on_ticks=1") }
    END { exit !(moved && offx && offy) }
  ' "$dump"
}
run() { # klippy_dir gcode out [cfg]
  # Klipper's batch mode can exit before a large serial output file is fully
  # written (a race in batch mode only); detect that and retry.
  local cfg=${4:-$W/plug.cfg}
  for try in 1 2 3 4 5; do
    ( cd "$1" && "$PY" "$T/batch_klippy.py" "$cfg" -i "$2" -o "$W/$3.serial" \
        -d "$D" -l "$W/$3.log" >"$W/$3.console" 2>&1 )
    local rc=$?; [ $rc -ne 0 ] && { echo "FAIL $3 rc=$rc"; tail -n 20 "$W/$3.console" "$W/$3.log"; FAILED=1; return; }
    # a step compression error (issue #9) shuts klippy down without a
    # non-zero exit in batch mode
    if grep -qE "Invalid sequence|stepcompress o=|Internal error" $W/$3.log; then
      echo "FAIL $3: step generation error"
      grep -m3 -E "Invalid sequence|stepcompress o=|Internal error" $W/$3.log
      FAILED=1; return
    fi
    complete "$W/$3.serial" "$3" && return
    echo "note: $3 output truncated by batch mode, retry $try"
  done
  # home/res only check each run on its own (steps in order): the missing
  # end does not matter there.  Klipper mainline cuts a dense output (res
  # with the correction at 64 microsteps) almost every time.
  case ${3%%_*} in
    home|res) echo "note: $3 output truncated 5x, kept (checks within the run only)"
              return;;
  esac
  echo "FAIL $3: output truncated 5x"
  FAILED=1
}
FAILED=0
tests=${*:-stock skp is dis home}
for t in $tests; do
  cp $T/t_$t.gcode $W/${t}_on.gcode
  LC_ALL=C perl -pe 's/MAGS=([\d.,]+)/"MAGS=" . join(",", map { 0 } split(",", $1))/e' \
      $T/t_$t.gcode > $W/${t}_zero.gcode
  sed 's/^PHASE_CORRECTION_ENABLE.*/PHASE_CORRECTION_DISABLE/' $T/t_$t.gcode > $W/${t}_off.gcode
  sed 's/^PHASE_CORRECTION_.*/M400/' $T/t_$t.gcode > $W/${t}_stock.gcode
  for s in on zero off; do
    run $A $W/${t}_$s.gcode ${t}_a_$s
    run $B $W/${t}_$s.gcode ${t}_b_$s
  done
  run $A $W/${t}_stock.gcode ${t}_a_stock $W/stock.cfg
  run $B $W/${t}_stock.gcode ${t}_b_stock $W/stock.cfg
done
# decode with whichever tree ships parsedump as a module (Kalico); limited
# in memory: a test with too many steps fails instead of making the host
# swap (a 256-microstep run of the long tests took a CM4 down)
MEM_MB=${MEM_MB:-$(awk '/^MemTotal:/ {print int($2 * 0.6 / 1024)}' /proc/meminfo 2>/dev/null)}
( [ -n "$MEM_MB" ] && ulimit -v $(( MEM_MB * 1024 )) 2>/dev/null
TESTS_DIR=$T $PY - "$A" "$D" "$W" $tests <<'PYEOF'
import math, os, subprocess, sys
kdir, dct, wdir = sys.argv[1:4]
tests = sys.argv[4:]
sys.path.insert(0, os.environ.get("TESTS_DIR", "."))
import steps
def load(n):
    out = subprocess.run([sys.executable, "-m", "klippy.parsedump", dct,
                          "%s/%s.serial" % (wdir, n)], capture_output=True,
                         text=True, cwd=kdir).stdout
    return steps.steps(out)       # {pin: [(clock, dir)]}
us = 1e6 / steps.clock_freq(dct)
def stretches(d):
    """[(start, end)] of the stretches of equal direction."""
    out, a = [], 0
    for i in range(1, len(d) + 1):
        if i == len(d) or d[i] != d[a]:
            out.append((a, i))
            a = i
    return out
def align(x, y, c):
    """Pairs of x, y: up to c steps, or per stretch ((sx, sy)).  A stretch
    that is longer has its extra steps at either end (a turnaround moved
    across a microstep boundary: before or after it): it is paired at the
    offset where the step times agree best."""
    if not isinstance(c, tuple):
        return x[:c], y[:c]
    px, py = [], []
    for (a, b), (cc, d) in zip(*c):
        n = min(b - a, d - cc)
        best = None
        for sh in range(abs((b - a) - (d - cc)) + 1):
            ox, oy = (sh, 0) if b - a >= d - cc else (0, sh)
            cost = sum(abs(x[a + ox + k] - y[cc + oy + k]) for k in range(n))
            if best is None or cost < best[0]:
                best = (cost, ox, oy)
        _, ox, oy = best
        px += x[a + ox:a + ox + n]
        py += y[cc + oy:cc + oy + n]
    return px, py
# batch mode: the print time after homing / a long flush follows the wall
# clock, so runs of these tests are not comparable with each other
PER_RUN_ONLY = {"home", "res"}
bad = 0
for t in tests:
    runs = [x + "_" + y for x in "ab" for y in ("on", "zero", "off", "stock")]
    full = {n: load("%s_%s" % (t, n)) for n in runs}
    if t in PER_RUN_ONLY:
        n_steps = 0
        for n in runs:
            if not sum(len(lst) for lst in full[n].values()):
                # every run must decode: an empty corrected stream must
                # not hide behind the steps of the others
                print("FAIL %s %s: no steps decoded" % (t, n))
                bad += 1
            for pin, lst in sorted(full[n].items()):
                n_steps += len(lst)
                lo, _ = steps.min_intervals(lst)
                if lo is not None and lo <= 0:
                    print("FAIL %s %s %s: steps out of order (interval %d "
                          "ticks)" % (t, n, pin, lo))
                    bad += 1
        if not n_steps:
            print("FAIL %s: no steps decoded" % t)
            bad += 1
        print("%-5s checks within each run only (%d steps, in order): batch "
              "mode timing after homing / long flushes follows the wall "
              "clock" % (t, n_steps))
        continue
    # correction off must be the stock step stream, clocks and directions
    for tree in "ab":
        off, stock = full[tree + "_off"], full[tree + "_stock"]
        for pin in sorted(set(off) | set(stock)):
            if off.get(pin) != stock.get(pin):
                a, b = off.get(pin, []), stock.get(pin, [])
                i = next((i for i, (x, y) in enumerate(zip(a, b)) if x != y),
                         min(len(a), len(b)))
                print("FAIL %s %s %s: correction off differs from stock "
                      "(steps %d vs %d, first difference at step %d)"
                      % (t, tree.upper(), pin, len(a), len(b), i))
                bad += 1
    for n in ("a", "b"):
        for pin in full[n + "_on"]:
            net = [sum(1 if d else -1 for _, d in full[n + s].get(pin, []))
                   for s in ("_on", "_zero")]
            if net[0] != net[1]:
                print("FAIL %s %s %s: net travel changed by the correction "
                      "(%d vs %d steps)" % (t, n.upper(), pin, net[0], net[1]))
                bad += 1
    r = {n: {k: [c for c, _ in v] for k, v in full[n].items()}
         for n in ("a_on", "a_zero", "b_on", "b_zero")}
    dirs = {n: {k: [d for _, d in v] for k, v in full[n].items()}
            for n in ("a_on", "a_zero", "b_on", "b_zero")}
    pins = set(r["a_on"])
    if not pins or any(set(v) != pins for v in r.values()):
        print("FAIL %s: decoded step pins differ or are empty: %s" % (
            t, {n: sorted(v) for n, v in r.items()}))
        bad += 1
        continue
    for pin in sorted(r["a_on"]):
        aon, aoff, bon, boff = (r[n].get(pin, []) for n in
                                ("a_on", "a_zero", "b_on", "b_zero"))
        cut = []
        for x, y, nx, ny in ((aon, aoff, "a_on", "a_zero"),
                             (bon, boff, "b_on", "b_zero")):
            if len(x) == len(y):
                cut.append(len(x))
                continue
            sx, sy = stretches(dirs[nx][pin]), stretches(dirs[ny][pin])
            extra = abs(len(x) - len(y))
            if len(sx) == len(sy) and extra <= max(8, len(y) // 50000) \
                    and all(abs((b - a) - (d - c)) <= 2
                            for (a, b), (c, d) in zip(sx, sy)):
                # the same direction changes, each stretch within a step
                # or two: a turnaround moved across a microstep boundary
                moved = sum((b - a) != (d - c)
                            for (a, b), (c, d) in zip(sx, sy))
                print("note: %s %s %s: %d extra steps at %d turnarounds "
                      "(same direction changes), delta per stretch"
                      % (t, nx, pin, len(x) - len(y), moved))
                cut.append((sx, sy))
                continue
            # a few step pairs where the shift is finer than a microstep
            # (the net travel was checked above): compare up to the first
            # differing direction change
            dx, dy = dirs[nx][pin], dirs[ny][pin]
            k = next((i for i, (p, q) in enumerate(zip(dx, dy)) if p != q),
                     min(len(dx), len(dy)))
            extra = abs(len(x) - len(y))
            if extra % 2 or extra > max(8, len(y) // 100000) \
                    or k < len(y) // 2:
                print("FAIL %s %s: step count changed by the correction "
                      "(A %d/%d, B %d/%d)" % (t, pin, len(aon), len(aoff),
                                              len(bon), len(boff)))
                bad += 1
                cut = None
                break
            print("note: %s %s %s: %d extra steps (pairs), delta over the "
                  "first %d steps" % (t, nx, pin, len(x) - len(y), k))
            cut.append(k)
        if cut is None:
            continue
        aon, aoff = align(aon, aoff, cut[0])
        bon, boff = align(bon, boff, cut[1])
        da = [(x - y) * us for x, y in zip(aon, aoff)]
        db = [(x - y) * us for x, y in zip(bon, boff)]
        rms = lambda d: math.sqrt(sum(x * x for x in d) / max(1, len(d)))
        for n in ("a_on", "b_on"):
            lo, lo_same = steps.min_intervals(full[n][pin])
            if lo is not None and lo <= 0:
                print("FAIL %s %s %s: steps out of order (interval %d "
                      "ticks)" % (t, n, pin, lo))
                bad += 1
        ra, rb = rms(da), rms(db)
        print("%-5s %s delta rms A %.3f us, B %.3f us; max A %.1f, B %.1f us"
              % (t, pin, ra, rb, max(map(abs, da), default=0),
                 max(map(abs, db), default=0)))
        if t == "stock":
            if ra or rb or full["a_on"][pin] != full["a_stock"][pin] \
                    or full["b_on"][pin] != full["b_stock"][pin]:
                print("FAIL %s %s: no correction commands, but the step "
                      "times changed" % (t, pin))
                bad += 1
        elif min(ra, rb) < 1.0:
            # the correction did not reach the step stream on one tree
            # (plugin refused to attach, layout check, API change)
            print("FAIL %s %s: correction has no effect on %s"
                  % (t, pin, "A" if ra < 1.0 else "B"))
            bad += 1
        elif not 0.9 <= ra / rb <= 1.1:
            print("FAIL %s %s: correction differs between the trees "
                  "(rms %.1f vs %.1f us)" % (t, pin, ra, rb))
            bad += 1
print("RESULT", "FAIL" if bad else "OK")
sys.exit(1 if bad else 0)
PYEOF
)
[ $? -ne 0 ] && FAILED=1
[ $FAILED -ne 0 ] && echo "RESULT FAIL (see above)"
exit $FAILED
