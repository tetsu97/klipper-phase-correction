# The web panel's "How it works" tab draws the correction with a JavaScript
# port of phase_sk.c ps_shift() (web/index.html, between the "phase_sk port"
# markers).  This runs that block in node against the compiled C helper
# (tests/csk harness): random tables and parameters, both directions, speeds
# below vmin, inside the ramp and the fade, in the direction blend band and
# beyond the table ends; then a profile the way the plugin loads it
# (profiles.parse, stepper.speed_params, push_tables) against the panel's
# hiwModel().  Also: every <script> block of the panel parses.
# Skipped without node or a C compiler.
import ctypes
import json
import math
import os
import random
import shutil
import subprocess
import sys
import tempfile
import types
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
if "chelper" not in sys.modules:              # core imports it (klippy)
    sys.modules["chelper"] = types.ModuleType("chelper")
from _pc import load  # noqa: E402

stepper, profiles = load("stepper", "profiles")

HTML = os.path.join(HERE, "..", "web", "index.html")
CC = shutil.which("cc") or shutil.which("gcc")
NODE = shutil.which("node") or shutil.which("nodejs")
MAXH, NSPD = stepper.MAXH, profiles.NSPD

# reads {"sets": [{"ps": {...} | "model": [tables, hs, period, sign, cfg],
# "q": [[pos, v], ...]}]} on stdin, prints the shifts and the sine table
RUNNER = r"""
const fs = require("fs");
const html = fs.readFileSync(process.argv[2], "utf8");
const m = /\/\/ >>> phase_sk port\n([\s\S]*?)\/\/ <<< phase_sk port/.exec(html);
if (!m) { console.error("port markers not found"); process.exit(2); }
const port = new Function(m[1] + "\nreturn { psShift, psGain, hiwModel, PS_SIN_LUT };")();
const inp = JSON.parse(fs.readFileSync(0, "utf8"));
const out = { lut: Array.from(port.PS_SIN_LUT), sets: [] };
for (const s of inp.sets) {
  const ps = s.model ? port.hiwModel(...s.model) : s.ps;
  const parts = new Float64Array(ps.nh);
  out.sets.push({
    shift: s.q.map(([pos, v]) => port.psShift(ps, pos, v)),
    // the per-harmonic shares the panel draws add up to the shift
    parts: s.q.map(([pos, v]) => { port.psShift(ps, pos, v, parts); return parts.reduce((a, b) => a + b, 0); }),
    params: [ps.k, ps.vmin, ps.vfull, ps.vfade0, ps.vfade1, ps.vband],
    bad: ps.bad || [] });
}
process.stdout.write(JSON.stringify(out));
"""


def build(*flags):
    """The harness without floating point contraction: C as written, so
    the comparison can be exact (clang fuses a * b + c on arm64)."""
    out = os.path.join(tempfile.mkdtemp(), "harness.so")
    base = [CC, "-shared", "-fPIC", "-O2", "-Wall", *flags, "-o", out,
            "-I", os.path.join(HERE, "csk"),
            os.path.join(HERE, "csk", "harness.c"), "-lm"]
    strict = True
    try:
        subprocess.run(base[:5] + ["-ffp-contract=off"] + base[5:],
                       check=True, capture_output=True, text=True)
    except subprocess.CalledProcessError:
        strict = False
        subprocess.run(base, check=True, capture_output=True, text=True)
    lib = ctypes.CDLL(out)
    d = ctypes.c_double
    lib.phase_sk_alloc.restype = ctypes.c_void_p
    lib.phase_sk_free.argtypes = [ctypes.c_void_p]
    lib.phase_sk_set_params.argtypes = [ctypes.c_void_p] + [d] * 8
    lib.phase_sk_set_harmonics.argtypes = [ctypes.c_void_p, ctypes.c_int,
                                           ctypes.POINTER(ctypes.c_int)]
    lib.phase_sk_set_table.argtypes = [ctypes.c_void_p, ctypes.c_int,
                                       ctypes.c_int, ctypes.c_int,
                                       ctypes.POINTER(d), ctypes.POINTER(d),
                                       ctypes.POINTER(d)]
    lib.harness_shift.argtypes = [ctypes.c_void_p, d, d]
    lib.harness_shift.restype = d
    lib.harness_lut.argtypes = [ctypes.c_int]
    lib.harness_lut.restype = d
    return lib, strict


def run_js(sets):
    with tempfile.NamedTemporaryFile("w", suffix=".js", delete=False) as f:
        f.write(RUNNER)
    try:
        r = subprocess.run([NODE, f.name, HTML], input=json.dumps(
            {"sets": sets}), capture_output=True, text=True, timeout=120)
    finally:
        os.remove(f.name)
    if r.returncode:
        raise AssertionError("node: %s" % r.stderr[-2000:])
    return json.loads(r.stdout)


def c_shift(lib, ps, queries):
    """ps: the helper's state as the JS port holds it (t[dir][slot])."""
    sk = lib.phase_sk_alloc()
    try:
        lib.phase_sk_set_params(sk, ps["origin"], ps["angle0"], ps["k"],
                                ps["vmin"], ps["vfull"], ps["vfade0"],
                                ps["vfade1"], ps["vband"])
        hs = (ctypes.c_int * len(ps["h"]))(*ps["h"])
        assert lib.phase_sk_set_harmonics(sk, len(ps["h"]), hs) == 0
        for d in (0, 1):
            for slot, t in enumerate(ps["t"][d]):
                arr = ctypes.c_double * max(1, t["n"])
                assert lib.phase_sk_set_table(
                    sk, d, slot, t["n"], arr(*(t["v"] or [0.0])),
                    arr(*(t["mag"] or [0.0])),
                    arr(*(t["pha"] or [0.0]))) == 0
        return [lib.harness_shift(sk, pos, v) for pos, v in queries]
    finally:
        lib.phase_sk_free(sk)


def random_ps(rng):
    nh = rng.randint(1, MAXH)
    hs = rng.sample(range(1, 17), nh)
    period = rng.choice([0.8, 0.4, 0.64, 1.0, 0.32])
    k = rng.choice([-1, 1]) * 2 * math.pi / period
    tables = [[], []]
    for d in (0, 1):
        for _ in hs:
            n = rng.choice([0, 0, 1, 2, 3, 5, 12, NSPD])
            v = sorted(rng.sample(range(5, 400), n))
            v = [x + rng.choice([0.0, 0.5, 0.25]) for x in v]
            tables[d].append({
                "n": n, "v": v,
                "mag": [rng.choice([0.0, rng.uniform(0, 0.02)])
                        for _ in range(n)],
                "pha": [rng.uniform(-9, 9) for _ in range(n)]})
    vmin = rng.choice([0.0, 2.0, rng.uniform(0.5, 30)])
    vfull = rng.choice([vmin, vmin * 0.5, vmin + rng.uniform(1, 40)])
    f0 = rng.choice([0.0, rng.uniform(150, 420)])
    f1 = rng.choice([0.0, f0, f0 + rng.uniform(1, 80)])
    return {"nh": nh, "h": hs, "origin": rng.uniform(-300, 300),
            "angle0": rng.uniform(-7, 7), "k": k, "vmin": vmin,
            "vfull": vfull, "vfade0": f0, "vfade1": f1,
            "vband": rng.choice([0.0, 0.0, rng.uniform(1, 60)]),
            "t": tables}


def queries(rng, ps):
    """Speeds at and around every limit and table point, both signs."""
    vs = [0.0, 1e-9, ps["vmin"], ps["vmin"] * 0.5, ps["vmin"] + 1e-9,
          (ps["vmin"] + ps["vfull"]) / 2, ps["vfull"], ps["vfull"] + 1e-6,
          ps["vfade0"], (ps["vfade0"] + ps["vfade1"]) / 2, ps["vfade1"],
          ps["vfade1"] * 1.5, ps["vband"], ps["vband"] * 0.3,
          ps["vband"] * 0.999, ps["vband"] * 1.001, 1e6]
    for d in (0, 1):
        for t in ps["t"][d]:
            if t["n"]:
                vs += [t["v"][0], t["v"][0] * 0.5, t["v"][-1],
                       t["v"][-1] * 1.3]
            for a, b in zip(t["v"], t["v"][1:]):
                vs += [b, (a + b) / 2, a + (b - a) * rng.random()]
    vs = rng.sample(vs, min(len(vs), 40)) + [rng.uniform(0, 450)
                                              for _ in range(12)]
    return [[rng.uniform(-400, 400), s * v] for v in vs for s in (1, -1)]


@unittest.skipIf(CC is None, "needs a C compiler")
class ArmLookup(unittest.TestCase):
    def test_exact_fallback_and_knots(self):
        old, _ = build("-DPS_ARM_FAST=0")
        new, _ = build("-DPS_ARM_FAST=1")
        rng = random.Random(104)
        for _ in range(120):
            ps = random_ps(rng)
            q = queries(rng, ps)
            self.assertEqual(c_shift(old, ps, q), c_shift(new, ps, q))
        # Multiple knots in one bin and speeds beyond the last bin.
        ps.update(vfade0=0., vfade1=0., vmin=0., vfull=0.)
        vs = [1., 40., 40.1, 40.2, 41., 511., 512., 513., 800.]
        for d in (0, 1):
            ps["t"][d][0] = dict(n=len(vs), v=vs, mag=[.001] * len(vs),
                                  pha=[i * .17 for i in range(len(vs))])
        q = [(pos, sign * (v + dv)) for pos in (-25., 0., 80., 1.e15)
             for v in vs for sign in (-1, 1) for dv in (-1e-10, 0., 1e-10)]
        self.assertEqual(c_shift(old, ps, q), c_shift(new, ps, q))


@unittest.skipIf(NODE is None, "no node")
class Scripts(unittest.TestCase):
    def test_every_script_block_parses(self):
        check = ("const fs = require('fs');"
                 "const h = fs.readFileSync(process.argv[1], 'utf8');"
                 "const re = /<script\\b[^>]*>([\\s\\S]*?)<\\/script>/g;"
                 "let m, n = 0;"
                 "while ((m = re.exec(h))) { n++; new Function(m[1]); }"
                 "if (!n) process.exit(3);")
        r = subprocess.run([NODE, "-e", check, HTML], capture_output=True,
                           text=True, timeout=60)
        self.assertEqual(r.returncode, 0, r.stderr[-2000:])


@unittest.skipIf(CC is None or NODE is None, "needs a C compiler and node")
class WebShift(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.lib, cls.strict = build()

    def compare(self, sets, js):
        """Bit for bit when the C build keeps the operations as written and
        both sine tables are the same floats; else to 1e-15 mm (a
        microstep is 1e-3 mm or more)."""
        lut = [self.lib.harness_lut(i) for i in range(4097)]
        exact = self.strict and lut == js["lut"]
        worst = 0.0
        for s, r in zip(sets, js["sets"]):
            want = c_shift(self.lib, s["c"], s["q"])
            for q, a, b, p in zip(s["q"], want, r["shift"], r["parts"]):
                worst = max(worst, abs(a - b))
                if exact:
                    self.assertEqual(a, b, msg=(q, s["c"]))
                self.assertAlmostEqual(a, b, delta=1e-15, msg=(q, s["c"]))
                self.assertAlmostEqual(p, b, delta=1e-12)
        return exact, worst

    def test_sine_table(self):
        js = run_js([])
        lut = [self.lib.harness_lut(i) for i in range(4097)]
        self.assertEqual(len(js["lut"]), 4097)
        for a, b in zip(lut, js["lut"]):
            self.assertAlmostEqual(a, b, delta=1e-7)   # one float ulp

    def test_random_tables(self):
        rng = random.Random(20)
        sets = []
        for _ in range(300):
            ps = random_ps(rng)
            sets.append({"ps": ps, "c": ps, "q": queries(rng, ps)})
        js = run_js([{"ps": s["ps"], "q": s["q"]} for s in sets])
        exact, worst = self.compare(sets, js)
        n = sum(len(s["q"]) for s in sets)
        nonzero = sum(1 for r in js["sets"] for x in r["shift"] if x)
        self.assertGreater(nonzero, n // 4)     # not a comparison of zeros
        print("web ps_shift vs C: %d points, %d non-zero, %s, worst "
              "difference %.3g mm" % (n, nonzero, "bit-identical" if exact
                                      else "within 1e-15 mm", worst),
              file=sys.stderr)

    def test_regions(self):
        """One hand-made motor: what each speed region must give."""
        k = 2 * math.pi / 0.8
        tab = lambda mags, phas: {"n": 3, "v": [20.0, 100.0, 200.0],  # noqa: E731
                                  "mag": mags, "pha": phas}
        ps = {"nh": 2, "h": [1, 2], "origin": 3.0, "angle0": 0.4, "k": -k,
              "vmin": 2.0, "vfull": 10.0, "vfade0": 210.0, "vfade1": 250.0,
              "vband": 10.0,
              "t": [[tab([0.004, 0.012, 0.002], [0.3, 1.4, -2.0]),
                     tab([0.001, 0.003, 0.006], [-0.7, 0.2, 2.5])],
                    [tab([0.005, 0.010, 0.003], [-0.3, 1.0, 2.0]),
                     tab([0.002, 0.001, 0.004], [0.7, -0.2, -2.5])]]}
        speeds = [0.0, 1.0, 2.0, 2.5, 6.0, 9.99, 10.0, 15.0, 20.0, 60.0,
                  100.0, 150.0, 200.0, 205.0, 210.0, 230.0, 249.0, 250.0,
                  400.0]
        q = [[p, s * v] for v in speeds for s in (1, -1)
             for p in (0.0, 0.1, 0.37, 12.3456, -7.7)]
        sets = [{"ps": ps, "c": ps, "q": q}]
        js = run_js([{"ps": ps, "q": q}])
        self.compare(sets, js)
        got = dict(zip(((p, v) for p, v in q), js["sets"][0]["shift"]))
        for p in (0.0, 0.37):
            for v in (0.0, 1.0, 2.0, -2.0, 250.0, -400.0):
                self.assertEqual(got[(p, v)], 0.0, msg=v)   # off
            for v in (2.5, 6.0, 60.0, -150.0, 230.0):
                self.assertNotEqual(got[(p, v)], 0.0, msg=v)
        # full strength, outside the band, on a table point: the formula
        for sign, d in ((1, 1), (-1, 0)):
            want = sum(
                ps["t"][d][i]["mag"][1] * math.sin(
                    h * (0.4 - k * (0.37 - 3.0)) + ps["t"][d][i]["pha"][1])
                for i, h in enumerate(ps["h"]))
            self.assertAlmostEqual(got[(0.37, sign * 100.0)], want,
                                   delta=1e-8)
        # inside the band both directions' tables count
        a, b = got[(0.37, 6.0)], got[(0.37, -6.0)]
        self.assertNotEqual(a, b)

    def test_profile_as_the_plugin_loads_it(self):
        """profile.json -> profiles.parse -> speed_params / push_tables
        (stepper.py) -> C, against the panel's hiwModel() -> psShift()."""
        hs = [1, 2, 4, 8]
        prof = {"version": 2, "harmonics": hs, "steppers": {"stepper a0": {
            "tables": {
                # phases a turn apart: made continuous on load
                "pos": {"1": [[20.0, 0.010, 3.0], [40.0, 0.020, -3.1],
                              [90.0, 0.015, 2.9], [280.0, 0.005, -2.0]],
                        "2": [[20.0, 0.03, -0.5], [150.0, 0.0, -0.5]],
                        "4": [], "8": [[64.0, 0.004, 7.5]],
                        "16": [[20.0, 0.001, 0.0]]},     # not configured
                "neg": {"1": [[30.0, 0.012, -2.9], [60.0, 0.02, 3.0]],
                        "2": [[20.0, 0.02, 0.4], [120.0, 0.01, 0.9]],
                        "4": [[20.0, 0.008, 1.0]]}}}}}
        name = "stepper a0"
        parsed, _ = profiles.parse(json.loads(json.dumps(prof)), [name], hs)
        tables = parsed[name]["tables"]
        for period, sign, cfg in (
                (0.8, 1, {}), (0.8, -1, {"speed_min": 5.0,
                                         "speed_full": 30.0}),
                (0.4, 1, {"fade_start": 150.0, "fade_end": 200.0,
                          "blend_band": 25.0}),
                (0.64, -1, {"fade_start": 0.0, "fade_end": 0.0,
                            "blend_band": 0.0, "speed_min": 0.0})):
            pc = types.SimpleNamespace(
                speed_min=cfg.get("speed_min"),
                speed_full=cfg.get("speed_full"),
                blend_band=cfg.get("blend_band"),
                fade_start=cfg.get("fade_start"),
                fade_end=cfg.get("fade_end"), harmonics=hs,
                store=types.SimpleNamespace(tables={name: tables}))
            st = types.SimpleNamespace(pc=pc, name=name,
                                       period=lambda: period)
            vmin, vfull, f0, f1, band = \
                stepper.CorrectedStepper.speed_params(st)
            k = 2.0 * math.pi / period          # k_abs()
            c = {"nh": len(hs), "h": hs, "origin": 0.0, "angle0": 0.0,
                 "k": sign * k, "vmin": vmin, "vfull": vfull, "vfade0": f0,
                 "vfade1": f1, "vband": band,
                 "t": [[{"n": len(tables[d][h]),
                         "v": [p[0] for p in tables[d][h]],
                         "mag": [p[1] / k for p in tables[d][h]],  # push
                         "pha": [p[2] for p in tables[d][h]]}
                        for h in hs] for d in (0, 1)]}
            rng = random.Random(7)
            q = queries(rng, c) + [[p, s * v] for v in (
                3.0, 8.0, 25.0, 33.0, 50.0, 75.0, 180.0, 290.0, 300.0,
                340.0, 360.0) for s in (1, -1) for p in (0.05, 0.31)]
            js = run_js([{"model": [prof["steppers"][name]["tables"], hs,
                                    period, sign, cfg], "q": q}])
            got = js["sets"][0]
            self.assertEqual(got["params"],
                             [sign * k, vmin, vfull, f0, f1, band])
            self.assertEqual(got["bad"], [])
            exact, _ = self.compare([{"c": c, "q": q}], js)
            self.assertTrue(any(got["shift"]))

    def test_table_sizes(self):
        # 16 knots (the table size until 9. 12. 2026), 17 and the full 32
        # are all used; the viewer cut tables at 16 and drew the correction
        # and the fade-out from the cut one.  Without a connected plugin
        # (this harness, a profile opened offline) the capacity is 32
        def table(n):
            return {"pos": {"1": [[10.0 + 5.0 * i, 0.004 + 0.0002 * (i % 5),
                                   0.1 * i] for i in range(n)]}}
        # just below the last knot of each table
        sets = [{"model": [table(n), [1], 0.8, 1, {}],
                 "q": [[0.13, 10.0 + 5.0 * (n - 1) - 2.0]]}
                for n in (16, 17, 32, 33)]
        # the first 16 knots of the 32: its fade-out ends below that speed
        sets.append({"model": [table(16), [1], 0.8, 1, {}],
                     "q": sets[2]["q"]})
        js = run_js(sets)["sets"]
        for i in range(3):
            self.assertEqual(js[i]["bad"], [], i)
            self.assertNotEqual(js[i]["shift"][0], 0.0, i)
        self.assertEqual(js[4]["shift"][0], 0.0)
        self.assertNotEqual(js[2]["params"], js[4]["params"])  # the fade
        self.assertEqual(js[3]["bad"], ["33 speed points in a table (the "
                                        "plugin takes 32)"])
        for n in (16, 17, 32):
            profiles.validate_points(table(n)["pos"]["1"])
        with self.assertRaises(profiles.ProfileError):
            profiles.validate_points(table(33)["pos"]["1"])

    def test_refused_points_are_reported(self):
        tables = {"pos": {"1": [[20.0, 0.01, 0.0], [10.0, 0.01, 0.0],
                                [30.0, -1.0, 0.0], [40.0, 0.01, 0.5]]}}
        js = run_js([{"model": [tables, [1], 0.8, 1, {}], "q": [[0.1, 50]]}])
        self.assertTrue(js["sets"][0]["bad"])
        with self.assertRaises(profiles.ProfileError):
            profiles.validate_points(tables["pos"]["1"])


if __name__ == "__main__":
    unittest.main()
