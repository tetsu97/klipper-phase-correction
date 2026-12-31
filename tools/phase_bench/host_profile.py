"""Offline instrumentation of an isolated firmware reactor on recorded strokes.

This measures analysis, without physical motion, USB, client acquisition or
MCU history lookup. Run in a fresh process for each variant and use a copy
of the firmware (importing reactor may compile chelper). Linux only.
"""
import argparse
import gc
import json
from pathlib import Path
import resource
import sys
import time
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/'tests'), str(ROOT/'tools')]
from _pc import load
import raw_lockin

measure, verify, raw = load('measure', 'verify', 'raw')


def analyze(runner, meta, arrays, samples, store, worker=None):
    start = time.perf_counter()
    v, period = meta['speed'], meta['period_mm']
    m = SimpleNamespace(name=meta['stepper'], period=period, chip_name=meta['chip'])
    rows = runner._sensor_rows(m, samples)
    converted = time.perf_counter()
    u = np.asarray(meta['u'])
    acc = measure.signal_analysis.project_xyz(rows[:, 1:], u)/np.linalg.norm(u)
    cap = measure.CaptureData(rows[:, 0], acc, arrays['theta'], arrays['pos'].astype(float),
                              m.chip_name)
    cap.xyz = rows[:, 1:]
    m.fmax = lambda: measure.sensor_limit(cap.fs, m.chip_name)
    hs = [h for h in (1, 2, 4, 8) if h*v/period <= m.fmax()]
    if store:
        store.add(meta, cap.t, cap.xyz, cap.theta, cap.pos)
    z, noise, idx = runner.lockin(m, cap, v, hs)
    locked = time.perf_counter()
    if worker:
        worker.submit(cap, idx)
        band = None
    else:
        f, disp = runner.disp_spectrum(cap, idx)
        band = runner.band_disp_um(f, disp)
    end = time.perf_counter()
    return [converted-start, locked-converted, end-locked, end-start], (
        sum(abs(a) for a in z.values()), noise, band)


def profile(firmware, path, keep, loops, worker=None):
    sys.path.insert(0, str(firmware.resolve()))
    if (firmware/'klippy/__init__.py').exists():
        from klippy import reactor
    else:
        sys.path.insert(0, str(firmware.resolve()/'klippy'))
        import reactor
    loop = reactor.Reactor(gc_checking=True)
    index, arrays = raw_lockin.load(path)
    if not arrays or index['truncated'] or len(arrays) != len(index['cruises']):
        raise ValueError('expected complete raw captures')
    # Preload input so file IO and fixture creation do not count as reactor work.
    inputs = [(c, a, list(map(tuple, np.column_stack((a['t'], a['acc'])).tolist())))
              for c, a in zip(index['cruises'], arrays)]
    runner = verify.Verification.__new__(verify.Verification)
    runner.gcmd = SimpleNamespace(error=ValueError)
    runner.info = lambda msg: None
    store = raw.RawStore() if keep else None
    times, values, delays, collections = [], [], [], []
    retries = 0
    deadline = loop.monotonic() + .005

    def heartbeat(eventtime):
        nonlocal deadline
        now = loop.monotonic()
        delays.append(max(0., now-deadline))
        deadline = now + .005
        return deadline

    def stroke(eventtime):
        nonlocal retries
        if worker and worker.pending:
            band = worker.poll()
            if band is None:
                retries += 1
                return loop.monotonic() + .001
            values[-1] = (*values[-1][:2], band)
        i = len(times)
        if i >= loops*len(inputs):
            loop.end()
            return loop.NEVER
        dt, value = analyze(runner, *inputs[i % len(inputs)], store, worker)
        times.append(dt)
        values.append(value)
        return loop.monotonic() + .012

    def collection(phase, info):
        if phase == 'start':
            collections.append([info['generation'], time.perf_counter()])
        else:
            collections[-1][1] = time.perf_counter()-collections[-1][1]

    loop.register_timer(heartbeat, deadline)
    loop.register_timer(stroke, deadline + .002)
    gc.collect()
    gc.disable()
    gc.callbacks.append(collection)
    rss0 = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    cpu = time.process_time()
    start = time.perf_counter()
    try:
        loop.run()
    finally:
        wall = time.perf_counter()-start
        cpu = time.process_time()-cpu
        rss = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
        gc.callbacks.remove(collection)
        gc.enable()
        loop.finalize()

    def stats(x):
        return [round(float(v)*1e3, 4) for v in np.percentile(x, [50, 95, 99, 100])]
    return dict(strokes=len(times), raw=keep, cpu_s=round(cpu, 4), wall_s=round(wall, 4),
                child_cpu_s=round(worker.cpu, 4) if worker else None,
                child_peak_kib=worker.peak if worker else None, retries=retries,
                rss_base_kib=rss0, rss_peak_kib=rss, gc_count=len(collections),
                gc_ms=stats([t for _, t in collections] or [0]),
                heartbeat_late_ms=stats(delays), over_20ms=sum(t > .02 for t in delays),
                retained_bytes=store.size if store else 0,
                truncated=store.truncated if store else False,
                totals=np.sum(values, axis=0).tolist(),
                **{name: stats(column) for name, column in zip(
                    ['convert_ms', 'project_lock_ms', 'fft_ms', 'stroke_ms'], zip(*times))})


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('firmware', type=Path)
    ap.add_argument('capture')
    ap.add_argument('--raw', action='store_true')
    ap.add_argument('--worker', action='store_true')
    ap.add_argument('--loops', type=int, default=1)
    args = ap.parse_args()
    if args.loops < 1:
        ap.error('loops must be positive')
    worker = None
    if args.worker:
        from fft_worker import Worker
        worker = Worker()
    try:
        print(json.dumps(profile(args.firmware, args.capture, args.raw, args.loops, worker)))
    finally:
        if worker:
            worker.close()
