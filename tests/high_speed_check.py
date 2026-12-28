"""Check the batch-mode CoreXY fixture and summarize synthetic cruise data."""
from collections import Counter, defaultdict
import csv
import json
import math
from pathlib import Path
from statistics import mean


def check():
    report, = Path.cwd().glob("verify-*.json")
    data = json.loads(report.read_text())
    rows = data["rows"]
    for motor in ("stepper_x", "stepper_y"):
        edge = [r for r in rows if r["speed"] == 480 and r["stepper"] == motor]
        if len({2 in r["out_of_band"] for r in edge}) > 1:
            assert any(n["speed"] == 480 and n["stepper"] == motor
                       and 2 in n["excluded"] for n in data["mixed_band"])
            for r in edge:
                assert math.isclose(r["disp_harm"], r["disp_h"]["1"])
    arms = ["off", "on", "file:h1.json", "file:both.json"]
    speeds = (280, 300, 400, 480, 566, 600)
    expected = {(motor, arm, v, d): 3 for motor in ("stepper_x", "stepper_y")
                for arm in arms for v in speeds for d in (-1, 1)}
    assert Counter((r["stepper"], r["arm"], r["speed"], r["dir"])
                   for r in rows) == expected
    rates = defaultdict(list)
    for line in Path("compare.log").read_text().splitlines():
        if "XYRATE " in line:
            m, arm, speed, direction, rate = line.split("XYRATE ")[1].split()
            rates[m, arm, float(speed), int(direction)].append(float(rate))
    assert {k: len(v) for k, v in rates.items()} == expected
    for r in rows:
        v = r["speed"]
        assert r["period_mm"] == .8
        assert r["trial_cruise"][1] > r["trial_cruise"][0]
        # Exactly at 1200 Hz, measured sample rate can fall either
        # side of the band edge. Check every stroke before averaging.
        if v != 480:
            assert (2 in r["out_of_band"]) == (v > 480)
        assert 1 not in r["out_of_band"]
        if r["arm"].startswith("file:"):
            coeff = r["trial_coefficients"]
            assert coeff["1"]["hz"] == v/.8
            assert abs(complex(*coeff["1"]["c"])) > 0
            active = v <= 300 or (v == 400 and r["arm"] == "file:both.json")
            assert bool(complex(*coeff["2"]["c"])) == active
    with open("summary.csv", "w", newline="") as f:
        out = csv.writer(f)
        out.writerow(["motor_mm_s", "arm", "h1_um", "h2_um", "band_um",
                      "compressed_moves_per_s"])
        for v in speeds:
            for arm in arms:
                sample = [r for r in rows if r["speed"] == v and r["arm"] == arm]
                levels = [mean(r["disp_h"][str(h)] for r in sample)
                          if all(h not in r["out_of_band"] for r in sample) else ""
                          for h in (1, 2)]
                rate = mean(x for (_, a, speed, _), vals in rates.items()
                            if a == arm and speed == v for x in vals)
                out.writerow([v, arm, *levels, mean(r["disp_band"] for r in sample),
                              rate])


if __name__ == "__main__":
    check()
