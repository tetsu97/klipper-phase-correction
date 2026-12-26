#!/usr/bin/env python3
"""Compare the two phase_sk position paths offline. No printer or NumPy needed.

Times are ns per position within one batch. Only unequal results fail the
check, since absolute timings depend heavily on the host and system load.
"""
from array import array
import ctypes
from pathlib import Path
import random
import statistics
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
N = 8192


def build(tmp, name, flags):
    out = Path(tmp) / (name + ".so")
    src = ROOT / "tests" / "csk"
    opts = ["-O2", "-fPIC", "-shared", "-I", str(src)]
    if sys.platform == "linux":
        opts += ["-flto", "-fwhole-program", "-fno-use-linker-plugin"]
    subprocess.run(["gcc", *opts, *flags, str(src / "bench.c"), "-lm",
                    "-o", str(out)], check=True)
    lib = ctypes.CDLL(str(out))
    lib.positions.argtypes = [ctypes.c_int] + [ctypes.c_void_p] * 3
    lib.positions.restype = None
    return lib


def compare(tmp):
    native = build(tmp, "native", [])
    default = native.fixture(3, 14)
    other = build(tmp, "other", ["-DPS_ARM_FAST=%d" % (1 - default)])
    libs = [other, native] if default else [native, other]
    print("Default PS_ARM_FAST=%d" % default)
    rng = random.Random(42)
    x = array('d', (-150. + 300. * i / (N - 1) for i in range(N)))
    cases = {"cruise": array('d', [87.33]) * N,
             "ramp": array('d', (-320. + 640. * i / (N - 1) for i in range(N))),
             "reversal": array('d', (-9. + 18. * i / (N - 1) for i in range(N))),
             "random": array('d', (rng.uniform(-300, 300) for i in range(N)))}
    for nh, length in [(3, 14), (4, 14), (8, 32)]:
        for i, lib in enumerate(libs):
            if lib.fixture(nh, length) != i:
                raise RuntimeError("wrong variant")
        for label, v in cases.items():
            output = [array('d', [0]) * N for _ in libs]
            times = [[], []]
            for j in range(10):
                for i in (j % 2, 1 - j % 2):
                    args = (N, x.buffer_info()[0], v.buffer_info()[0],
                            output[i].buffer_info()[0])
                    start = time.perf_counter_ns()
                    libs[i].positions(*args)
                    times[i].append((time.perf_counter_ns() - start) / N)
            if output[0].tobytes() != output[1].tobytes():
                raise RuntimeError("different positions at %d %s" % (nh, label))
            print(nh, length, label, *(f"{statistics.median(t):.2f}"
                  for t in times), "max", *(f"{max(t):.2f}" for t in times),
                  flush=True)


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as work:
        compare(work)
