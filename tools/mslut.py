#!/usr/bin/env python3
# This file may be distributed under the terms of the GNU GPLv3 license.
"""Trinamic microstep table (MSLUT) tool; the encoder itself is
phase_correction/mslut.py.

  tools/mslut.py decode               # the Klipper default table
  tools/mslut.py wave H4=0.008 H8=0   # config lines for an angle offset
                                      # delta(theta) = sum eps*sin(h*theta)

The same tables can be tried without touching printer.cfg:
  PHASE_CORRECTION_VERIFY ARMS=off,lut:h4=0.008,lut:h4=-0.008
"""
import importlib.util
import os
import sys

_spec = importlib.util.spec_from_file_location(
    "mslut", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..",
                          "phase_correction", "mslut.py"))
_m = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_m)
AMP, DEFAULT = _m.AMP, _m.DEFAULT
achieved, config_lines, decode, table, target = (
    _m.achieved, _m.config_lines, _m.decode, _m.table, _m.target)


def main():
    args = sys.argv[1:]
    if not args or args[0] == "decode":
        y = decode(DEFAULT)
        ideal = target()
        err = max(abs(a - b) for a, b in zip(y, ideal))
        print("Klipper default table: START_SIN %d, peak %d, last entry %d "
              "(START_SIN90 %d), deviation from round(%d*sin)-1 = %d LSB"
              % (y[1], max(y), y[-1], DEFAULT["start_sin90"], AMP, err))
        ach = achieved(DEFAULT)
        print("default table angle error: " + ", ".join(
            "H%d sin %+.2f cos %+.2f mrad" % (h, 1000 * s, 1000 * c)
            for h, (s, c) in sorted(ach.items())))
        return
    if args[0] == "wave":
        eps = {}
        for a in " ".join(args[1:]).split():
            k, v = a.split("=")
            eps[int(k.strip("Hh"))] = float(v)
        f, note = table(eps)
        ach, base = achieved(f), achieved(DEFAULT)
        print("# MSLUT for angle offset %s rad (%s)" % (", ".join(
            "H%d %+.4f" % kv for kv in sorted(eps.items())), note))
        print("# achieved vs default table: " + ", ".join(
            "H%d sin %+.1f cos %+.1f mrad" % (
                h, 1000 * (ach[h][0] - base[h][0]),
                1000 * (ach[h][1] - base[h][1])) for h in sorted(ach)))
        print("\n".join(config_lines(f)))
        return
    sys.stderr.write(__doc__)
    sys.exit(2)


if __name__ == "__main__":
    main()
