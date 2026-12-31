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

import numpy as np

RAW_FORMAT = 1
RAW_LIMIT = 160 * 1024 * 1024   # bytes kept in memory; later strokes dropped
BYTES_PER_SAMPLE = 8 + 12 + 8 + 4


class RawStore:
    def __init__(self, limit=RAW_LIMIT):
        self.limit = limit
        self.cruises = []
        self.arrays = {}
        self.size = 0
        self.truncated = False
        self.thread = None

    def add(self, info, t, acc, theta, pos):
        """Keep one stroke; False (and nothing kept) once the limit is
        reached."""
        n = len(t)
        if self.truncated or self.size + n * BYTES_PER_SAMPLE > self.limit:
            self.truncated = True
            return False
        i = len(self.cruises)
        # Runner.cruise passes arr[:, 0]. A view keeps all four float64
        # columns alive in addition to the float32 acceleration copy.
        self.arrays["t%d" % i] = np.array(t, dtype=np.float64, copy=True)
        self.arrays["acc%d" % i] = np.asarray(acc, dtype=np.float32)
        self.arrays["theta%d" % i] = np.asarray(theta, dtype=np.float64)
        self.arrays["pos%d" % i] = np.asarray(pos, dtype=np.float32)
        self.cruises.append(dict(info, samples=n))
        self.size += n * BYTES_PER_SAMPLE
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
        arrays = dict(self.arrays)

        def save():
            tmp = path + ".tmp"
            try:
                with open(tmp, "wb") as f:
                    np.savez_compressed(f, index=blob, **arrays)
                os.replace(tmp, path)
            except Exception:
                if not background:
                    raise
                logging.exception("phase_correction: raw data %s NOT "
                                  "written", path)
                try:
                    os.remove(tmp)
                except OSError:
                    pass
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
