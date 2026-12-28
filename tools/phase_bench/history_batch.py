"""Measure live-firmware chelper code in an isolated process, no printer."""
import ctypes as ct
import multiprocessing
import re
from types import SimpleNamespace
import cffi
from pathlib import Path
import statistics
import subprocess
import sys
import tempfile
import time

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / 'tests'))
from history_probe import assumed, sources
from _pc import load

history = load('history')


def adapter(target, t):
    """Use the actual plugin with real chelper packets and a clock stub."""
    root = Path(sys.argv[1]) / 'klippy' / 'chelper'
    struct = re.search(r'struct pull_history_steps\s*\{[^}]+\};',
                       (root/'__init__.py').read_text()).group()
    ffi = cffi.FFI()
    ffi.cdef(struct + """
        int pull(struct pull_history_steps *, int);
        int64_t reference(uint64_t);
        int phase_history_batch(const int64_t *, int, const int64_t *,
                                double *, int);
    """)
    lib = ffi.dlopen(str(target))

    def dump(count, start, end):
        records = ffi.new("struct pull_history_steps[]", count)
        return records, lib.pull(records, count)
    mcu = SimpleNamespace(print_time_to_clock=int)
    stepper = SimpleNamespace(get_mcu=lambda: mcu, dump_steps=dump,
                              get_past_mcu_position=lambda x: lib.reference(int(x)))
    st = SimpleNamespace(ffi=ffi, plib=lib, stepper=stepper)
    return lambda: history.lookup(st, t, 'last-edge')



def ptr(arr):
    return ct.c_void_p(arr.ctypes.data)


def measure(target, micro, direction):
    lib = ct.CDLL(target)
    if lib.generate(micro, direction):
        raise RuntimeError('failed to construct step history')
    lib.reference.restype = ct.c_int64
    lib.reference.argtypes = [ct.c_uint64]
    offsets = (ct.c_int * 7)()
    stride = lib.describe(offsets)
    names = ['first', 'last', 'start', 'interval', 'count', 'add']
    fmt = ['i8', 'i8', 'i8', 'i%d' % offsets[6], 'i4', 'i4']
    dtype = np.dtype(dict(names=names, formats=fmt,
                          offsets=list(offsets)[:6], itemsize=stride))
    a = np.empty(40000, dtype=dtype)
    size = lib.pull(ptr(a), len(a))
    if not 0 < size < len(a):
        raise RuntimeError('empty or truncated history')
    block = a[:size][::-1]
    check = np.concatenate([block[k][::max(1, size//100)] for k in names[:2]])
    t = np.unique(np.concatenate([np.arange(1, 48000000 if direction == 2 else 38000000, 15000),
                                  check, check-1, check+1])).astype(np.int64)
    out = np.empty_like(t)

    def direct():
        return np.array([lib.reference(int(x)) for x in t])

    def batch():
        if lib.sweep(ptr(a), len(a), ptr(t), ptr(out), len(t)):
            raise RuntimeError('invalid sweep')
        return out

    def vector():
        if lib.pull(ptr(a), len(a)) != size:
            raise RuntimeError('history size changed')
        first, last, start, interval, count, add = (
            block[k].astype(np.int64, copy=False) for k in names)
        j = np.maximum(0, np.searchsorted(first, t, side='right')-1)
        lo = np.where(t >= last[j], abs(count[j]), 0)
        hi = abs(count[j])
        for _ in range(int(hi.max()).bit_length()):
            m = (lo+hi+1)//2
            edge = first[j]+(m-1)*interval[j]+m*(m-1)*add[j]//2
            ok = edge <= t
            lo, hi = np.where(ok, m, lo), np.where(ok, hi, m-1)
        return start[j]+np.sign(count[j])*lo

    expected = direct()
    times = []
    for fn in [direct, vector, batch, adapter(target, t)]:
        ms = []
        for _ in range(3):
            start = time.perf_counter()
            result = fn()
            ms.append(1000*(time.perf_counter()-start))
            if not np.array_equal(expected, result):
                raise ValueError('%s: %d mismatches' % (
                    fn.__name__, np.sum(expected != result)))
        times.append(round(statistics.median(ms), 4))
    print(Path(sys.argv[1]).name, micro, direction, size, len(t), *times, flush=True)


if __name__ == '__main__':
    if assumed(sys.argv[1]) != 'last-edge':
        sys.exit('Only standard last-edge histories are supported')
    root = Path(sys.argv[1]) / 'klippy' / 'chelper'
    with tempfile.TemporaryDirectory() as tmp:
        target = tmp+'/bench.so'
        subprocess.run(['gcc', '-O2', '-shared', '-fPIC', '-w', '-I', str(root),
                        '-o', target, str(HERE/'history_batch.c'),
                        str(HERE.parents[1]/'phase_correction'/'phase_sk.c'),
                        *sources(str(root)), '-lm', '-lpthread'], check=True)
        for micro in (16, 32, 64, 256):
            for sign in (0, 1, 2):
                # Isolate all firmware globals, including the message queue.
                proc = multiprocessing.Process(target=measure,
                                               args=(target, micro, sign))
                proc.start()
                proc.join()
                if proc.exitcode:
                    sys.exit('history benchmark failed')
