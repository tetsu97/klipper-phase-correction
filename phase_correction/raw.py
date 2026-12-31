# Raw accelerometer data of a measurement (RAW=1 / keep_raw: True)
#
# Every stroke's samples are kept in memory and written next to the JSON
# report as raw-<type>-<session>.npz, so a measurement can be analysed again
# later (other formulas, other harmonics) without moving the printer.
#
# File layout (numpy .npz, compressed):
#   index        JSON (utf-8 bytes as uint8): {"format": 1, "type",
#                "session", "meta", "truncated", "cruises": [...]}; each
#                cruise: stepper, speed (motor mm/s), dir (+1/-1), u
#                (toolhead xyz per motor mm), period_mm, chip, fs, optional limit_hz and the
#                caller's tag (calibration: probe corrections; verify: arm,
#                repeat; live: state, stroke)
#   t<i>         float64 sample times [s, print time]
#   acc<i>       float32 (n, 3) acceleration x, y, z [mm/s^2], printer axes
#                (after the accelerometer's axes_map)
#   theta<i>     float64 electrical angle of the motor at each sample [rad]
#   pos<i>       float32 motor position from the first sample [mm]
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import json
import logging
import os
import threading
import zlib

import numpy as np

RAW_FORMAT = 1
RAW_LIMIT = 160 * 1024 * 1024   # bytes kept in memory; later strokes dropped
BYTES_PER_SAMPLE = 8 + 12 + 8 + 4


# High-rate RAW only. Bound the work on the measurement path and the
# expanded size seen by existing readers, even for repetitive traces.
PACK_MIN_HZ = 7500
PACK_MAX_SAMPLES = 32768


class _Packed:
    """Lossless byte planes. np.savez_compressed requests one array at a time."""
    def __init__(self, a):
        self.shape, self.dtype = a.shape, a.dtype
        planes = a.view(np.uint8).reshape(-1, a.dtype.itemsize).T
        self.data = zlib.compress(planes.tobytes(), 1)
        self.nbytes = len(self.data)

    def __array__(self, dtype=None, copy=None):
        if copy is False:
            raise ValueError("unpacking requires a copy")
        flat = np.frombuffer(zlib.decompress(self.data), dtype=np.uint8)
        rows = flat.reshape(self.dtype.itemsize, -1).T.copy()
        return np.asarray(rows.view(self.dtype).reshape(self.shape), dtype=dtype)


def _pack(values, result):
    # Only the worker touches result until it has finished. The originals
    # remain usable for writing even if compression fails or falls behind.
    try:
        for key, a in values.items():
            packed = _Packed(a)
            if packed.nbytes < a.nbytes:
                result[key] = packed
    except Exception:
        logging.warning("phase_correction: RAW packing skipped", exc_info=True)


class RawStore:
    def __init__(self, limit=RAW_LIMIT):
        self.limit = limit
        self.cruises = []
        self.arrays = {}
        self.size = self.expanded = 0
        self.truncated = False
        self.thread = self._packer = None
        self._packed = {}

    def _collect(self):
        if self._packer is None or self._packer.is_alive():
            return
        for key, packed in self._packed.items():
            self.size -= self.arrays[key].nbytes - packed.nbytes
            self.arrays[key] = packed
        self._packed.clear()
        self._packer = None

    def add(self, info, t, acc, theta, pos):
        """Keep one stroke; False (and nothing kept) once the limit is
        reached."""
        self._collect()
        n = len(t)
        amount = n * BYTES_PER_SAMPLE
        if (self.truncated or self.expanded + amount > 2*self.limit
                or self.size + amount > self.limit):
            self.truncated = True
            return False
        # A view of arr[:, 0] would retain the full float64 capture.
        # Own all four arrays, including strided slices of larger buffers.
        values = {}
        columns = (("t", t, np.float64), ("acc", acc, np.float32),
                   ("theta", theta, np.float64), ("pos", pos, np.float32))
        for key, source, dtype in columns:
            values[key + str(len(self.cruises))] = np.array(
                source, dtype=dtype, order="C", copy=True)
        size = sum(a.nbytes for a in values.values())
        if self.size + size > self.limit or self.expanded + size > 2*self.limit:
            self.truncated = True
            return False
        self.arrays.update(values)
        self.cruises.append(dict(info, samples=n))
        self.size += size
        self.expanded += size
        # Never wait or queue additional work on the reactor. One stroke
        # must fit uncompressed before any savings are credited.
        if (self._packer is None and 1024 <= n <= PACK_MAX_SAMPLES
                and (info.get("fs") or 0) >= PACK_MIN_HZ):
            worker = threading.Thread(target=_pack, args=(values, self._packed),
                                      name="phase_raw_pack", daemon=True)
            try:
                worker.start()
            except RuntimeError:
                logging.warning("phase_correction: RAW worker unavailable")
            else:
                self._packer = worker
        return True

    def write(self, path, kind, session, meta, background=False):
        """Write the .npz (atomically); returns the path.

        background: compress and write in a thread.  Compressing a full
        calibration (~50 MB) takes ~8 s on a Raspberry Pi class host; done
        in the reactor it stalls klippy long enough to lose the MCU clock
        sync (a 520 MHz MCU's 32-bit clock wraps every 8.3 s) and shut the
        printer down with "Timer too close".  zlib releases the GIL, so the
        reactor keeps running.  The store must not change afterwards."""
        index = {"format": RAW_FORMAT, "type": kind, "session": session,
                 "meta": meta, "truncated": self.truncated,
                 "cruises": self.cruises}
        blob = np.frombuffer(json.dumps(index).encode("utf-8"),
                             dtype=np.uint8)
        self._collect()
        arrays = dict(self.arrays)

        def save():
            tmp = path + ".tmp"
            try:
                with open(tmp, "wb") as f:
                    np.savez_compressed(f, index=blob, **arrays)
                os.replace(tmp, path)
            except Exception:
                try:
                    os.remove(tmp)
                except OSError:
                    pass
                if not background:
                    raise
                logging.exception("phase_correction: raw data %s NOT "
                                  "written", path)
        if not background:
            save()
            return path
        self.thread = threading.Thread(target=save, name="phase_raw_write",
                                       daemon=True)
        self.thread.start()
        return path


def load(path):
    """-> (index dict, [{"t", "acc", "theta", "pos"} per cruise])."""
    with np.load(path) as z:
        index = json.loads(bytes(z["index"]).decode("utf-8"))
        if index.get("format") != RAW_FORMAT:
            raise ValueError("%s: raw format %r, expected %d"
                             % (path, index.get("format"), RAW_FORMAT))
        data = [{k: z["%s%d" % (k, i)] for k in ("t", "acc", "theta", "pos")}
                for i in range(len(index["cruises"]))]
    return index, data
