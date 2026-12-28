"""Opt-in bounded H1 remeasurement on a simulated linear plant."""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load
import test_merge_run as run

if run.np is not None:
    robust, tables = load("robust", "tables")
X = run.X
PLAN = {X: [40., 52., 64.]}


@unittest.skipIf(run.np is None, "numpy needed")
class Robust(run.Base):
    def pc(self):
        pc = run.Pc(self.d, [X])
        pc.fade_start = None
        pc.kin_rows = {X: (1., 1., 0.)}
        return pc

    def test_preflight(self):
        pc = self.pc()
        self.assertFalse(run.construct(pc).robust)
        self.assertTrue(run.construct(pc, ROBUST=1).robust)
        for option in (dict(WARM=1), dict(MERGE=1, SPEEDS="40,52,64"), dict(MODEL="static"),
                       dict(SPLIT=1), dict(AXES="auto"), dict(HARMONICS="1")):
            with self.assertRaisesRegex(run.Err, "ROBUST"):
                run.construct(pc, ROBUST=1, **option)
        pc.kin_rows["other"] = (1., 1., 0.)
        with self.assertRaisesRegex(run.Err, "independent"):
            run.construct(pc, ROBUST=1)
        pc.fade_start = 100
        with self.assertRaisesRegex(run.Err, "default fade"):
            run.construct(pc, ROBUST=1)

    def plant(self, case="good", enabled=True, pc=None):
        cal = run.make(self.d, "sim", pc or self.pc(), names=(X,))
        cal.gaps = False
        cal.robust = enabled
        cal.robust_results = {}
        cal.extra = []

        def stroke(m, v, sgn, length, cs, active, kind=None):
            second = cal.p_total > 6
            verify = kind == "robust_verify"
            if second:
                cal.extra.append((v, sgn, kind))
            if verify and case == "stop":
                cal.pc.stop_request = True
            if verify and case == "drop":
                cal._gap_warned = {X}
            noise = .001
            if second and case == "weak":
                noise = 1000.
            if verify and case == "noise":
                noise = 200.
            # Normal H1 needs 10 mrad. During the first pass only,
            # the middle point looks like 15 mrad with a 1 mrad floor.
            centre = sgn == -1 and v == 52.
            bad = centre and (not second or case == "real")
            if case == "smooth":
                bad = False
            target = .015 if bad else .01
            if verify and case == "flank" and v == 46:
                target = .0125
            out = {}
            for h in run.HS:
                z = cs.get(h, 0j) - (target if h == 1 else .002)
                floor = .001 if bad and h == 1 else .00001
                if abs(z) < floor * 1.1:
                    z = floor
                out[h] = 20000 * z
            return out, noise
        cal.run_at = stroke
        return cal

    def test_passes_then_refits(self):
        cal = self.plant()
        run.run(cal, PLAN)
        data = run.read(cal.pc, "sim")
        st = data["steppers"][X]
        log = st["robust"]
        self.assertEqual(log["decision"], "accepted", log)
        self.assertTrue(all(x["status"] == "improved" for x in log["total"]))
        self.assertLessEqual(len(cal.extra), robust.MAX_STROKES)
        self.assertEqual({d for _, d, _ in cal.extra}, {-1})
        self.assertEqual({v for v, _, k in cal.extra if k == "robust_verify"},
                         {46., 52., 58.})
        self.assertEqual(sum(k == "robust_verify" for _, _, k in cal.extra), 24)
        self.assertAlmostEqual(log["original"]["c"][0], .015)
        self.assertAlmostEqual(cal.pc.store.tables[X][0][1][1][1], .01, delta=.000011)
        ref = tables.refit(cal.pc.store, data, "table", [X])[0][X][0]
        self.assertEqual(ref, cal.pc.store.tables[X])
        self.assertEqual(cal.pc.full_restores, 0)

    def test_inconclusive_or_genuine_feature_keeps_table(self):
        for case in ("weak", "noise", "flank", "real", "drop"):
            self.fresh()
            cal = self.plant(case)
            run.run(cal, PLAN)
            result = cal.robust_results[X]
            self.assertEqual(result["decision"], "unchanged", case)
            self.assertAlmostEqual(cal.pc.store.tables[X][0][1][1][1], .015)
            self.assertLessEqual(len(cal.extra), robust.MAX_STROKES)

    def test_stop_restores_previous_profile(self):
        pc = self.first(names=(X,))
        old = run.state(pc)
        cal = self.plant("stop", pc=pc)
        with self.assertRaisesRegex(run.Err, "stopped"):
            run.run(cal, PLAN)
        self.assertEqual(old, run.state(pc))

    def test_disabled_or_clean_adds_no_motion(self):
        for case, enabled in (("good", False), ("smooth", True)):
            self.fresh()
            cal = self.plant(case, enabled)
            run.run(cal, PLAN)
            self.assertFalse(cal.extra)
            st = run.read(cal.pc, "sim")["steppers"][X]
            self.assertEqual("robust" in st, enabled)
