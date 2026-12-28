"""One outstanding spectrum per process, for offline latency replay only."""
from pathlib import Path
import resource
import socket
import struct
import subprocess
import sys
import time
from types import SimpleNamespace

import numpy as np

HEADER = struct.Struct("!Id")
RESULT = struct.Struct("!ddQ")
MAX_SAMPLES = 131072


def read(sock, size):
    data = bytearray()
    while len(data) < size:
        chunk = sock.recv(size-len(data))
        if not chunk:
            raise EOFError("worker socket closed")
        data.extend(chunk)
    return data


def serve(sock):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]/"tests"))
    from _pc import load
    verify = load("verify").Verification
    sock.sendall(b"R")
    start = time.process_time()
    while True:
        n, fs = HEADER.unpack(read(sock, HEADER.size))
        if n == 0:
            return
        if n > MAX_SAMPLES:
            raise ValueError("stroke too long")
        cap = SimpleNamespace(fs=fs, acc=np.frombuffer(read(sock, 8*n), float))
        band = verify.band_disp_um(*verify.disp_spectrum(cap, (0, n-1)))
        peak = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
        sock.sendall(RESULT.pack(band, time.process_time()-start, peak))


class Worker:
    def __init__(self):
        self.socket, child = socket.socketpair()
        self.pending = False
        self.cpu = self.peak = 0
        with child:
            self.proc = subprocess.Popen(
                [sys.executable, __file__, str(child.fileno())],
                pass_fds=(child.fileno(),), stdin=subprocess.DEVNULL)
        try:
            self.socket.settimeout(15)
            if read(self.socket, 1) != b"R":
                raise RuntimeError("FFT worker did not start")
            self.socket.setblocking(False)
        except BaseException:
            self.close()
            raise

    def submit(self, cap, idx):
        if self.pending:
            raise BufferError("FFT worker already busy")
        a = cap.acc[idx[0]:idx[-1]+1]
        if not 0 < len(a) <= MAX_SAMPLES:
            raise ValueError("invalid stroke length")
        self.request = memoryview(HEADER.pack(len(a), cap.fs)
                                  + np.asarray(a, dtype=float).tobytes())
        self.reply = bytearray()
        self.pending = True
        self.deadline = time.monotonic() + 2.
        self._send()

    def _send(self):
        if self.request:
            try:
                self.request = self.request[self.socket.send(self.request):]
            except BlockingIOError:
                pass

    def poll(self):
        if time.monotonic() > self.deadline:
            raise TimeoutError("FFT worker timed out")
        self._send()
        try:
            data = self.socket.recv(RESULT.size-len(self.reply))
        except BlockingIOError:
            return None
        if not data:
            raise EOFError("FFT worker stopped")
        self.reply.extend(data)
        if len(self.reply) == RESULT.size:
            self.pending = False
            band, self.cpu, self.peak = RESULT.unpack(self.reply)
            return band
        return None

    def close(self):
        with self.socket:
            if not self.pending:
                try:
                    self.socket.settimeout(.2)
                    self.socket.sendall(HEADER.pack(0, 0.))
                except OSError:
                    pass
        try:
            self.proc.wait(timeout=1)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            self.proc.wait()


if __name__ == "__main__":
    with socket.socket(fileno=int(sys.argv[1])) as channel:
        try:
            serve(channel)
        except (EOFError, BrokenPipeError, ConnectionResetError):
            pass
