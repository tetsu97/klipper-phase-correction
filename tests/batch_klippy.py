"""Run klippy -i ... -o ... in a firmware checkout, draining file output.

At EOF klippy disconnects without waiting for the serial writer. In file
mode there are no MCU acknowledgments. Wait for the writer to finish before
disconnect, after all commands (including motor-off) have been queued.
"""
import os
import runpy
import sys
import time


def main():
    if "-i" not in sys.argv or "-o" not in sys.argv:
        sys.exit("batch_klippy.py requires file input and output")
    root = os.getcwd()
    sys.path[0] = os.path.join(root, "klippy")
    if os.path.isfile("klippy/__init__.py"):  # Kalico package
        sys.path.insert(0, root)
        from klippy import serialhdl
    else:
        import serialhdl
    reader = serialhdl.SerialReader
    disconnect = reader.disconnect
    timed_out = []

    def drain(self):
        try:
            deadline = time.monotonic() + 2.
            while self.serialqueue is not None:
                stats = dict(s.split("=", 1) for s in self.stats(
                    time.monotonic()).split() if "=" in s)
                if stats.get("ready_bytes") == stats.get("upcoming_bytes") == "0":
                    break
                if time.monotonic() >= deadline:
                    timed_out.append(stats)
                    break
                time.sleep(.001)
        finally:
            disconnect(self)

    reader.disconnect = drain
    runpy.run_path("klippy/klippy.py", run_name="__main__")
    if timed_out:
        sys.exit("batch serial queue did not drain: %s" % timed_out)


if __name__ == "__main__":
    main()
