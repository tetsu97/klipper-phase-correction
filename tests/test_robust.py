"""Opt-in bounded H1 and H2 remeasurement on a simulated linear plant."""
import os
import sys
import unittest
from types import SimpleNamespace as Stub

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load
import test_merge_run as run

if run.np is not None:
    robust, tables, candidates, validation, extrapolate = load(
        "robust", "tables", "robust_candidates", "robust_validation", "extrapolate")
X = run.X
PLAN = {X: [40., 52., 64.]}


@unittest.skipIf(run.np is None, "numpy needed")
class Robust(run.Base):
    def pc(self):
        pc = run.Pc(self.d, [X])
        pc.fade_start = None
        pc.kin_rows = {X: (1., 1., 0.)}
        return pc

    def repair_plant(self, case="good", pc=None):
        cal = self.plant(pc=pc)
        cal.robust, cal.robust_h2, cal.robust_repair = 2, True, True
        cal.repairs = []

        def stroke(m, v, sgn, length, cs, active, kind=None, *, band=False):
            repair = kind.startswith("repair_") if kind else False
            if repair:
                cal.repairs.append((sgn, v, kind))
            outlier = v == 52 and not repair and case != "smooth"
            target = .026 if outlier else .01
            if case == "local" and kind == "repair_verify" and sgn > 0 and v == 46:
                target = .018
            if case == "stop" and sgn < 0 and kind == "repair_verify":
                cal.pc.stop_request = True
            if case == "lost" and sgn < 0 and kind == "repair_screen":
                cal._gap_warned = {X}
            noise = .001
            if kind == "repair_probe" and case == "overshoot":
                noise = 1000.
            out = {}
            for h in run.HS:
                z = cs.get(h, 0j) - (target if h == 2 else .002)
                floor = .001 if outlier and h == 2 else .00001
                out[h] = 20000 * (z if abs(z) > floor else floor)
            if band:
                high = (case == "band" and v == 58 and sgn < 0
                        and abs(cs[2]) < .014)
                return out, noise, 2. if high else 1.
            return out, noise

        cal.run_at = stroke
        return cal

    def test_repair_parameters(self):
        params = dict(ROBUST=2, ROBUST_H2=1, ROBUST_REPAIR=1)
        for option in (dict(ROBUST=1), dict(ROBUST_H2=0), dict(ROBUST_END=1),
                       dict(ROBUST_ADAPTIVE=1), dict(ROBUST_H2_VERIFY=1)):
            with self.assertRaisesRegex(run.Err, "ROBUST_REPAIR"):
                run.construct(self.pc(), **dict(params, **option))
        cal = run.construct(self.pc(), **params)
        self.assertEqual(robust.max_strokes(cal), 204)
        self.assertFalse(run.construct(self.pc(), ROBUST=2, ROBUST_H2=1).robust_repair)

    def test_repair_per_direction_and_refit(self):
        for case, accepted in (("good", {1, -1}), ("local", {-1}),
                               ("band", {1}), ("smooth", set()),
                               ("lost", {1}), ("overshoot", {1, -1})):
            self.fresh()
            cal = self.repair_plant(case)
            run.run(cal, PLAN)
            data = run.read(cal.pc, "sim")
            logs = data["steppers"][X]["robust"]["directions"]
            self.assertEqual({q["direction"] for q in logs
                              if q["decision"] == "accepted"}, accepted,
                             (case, [(q.get("reason"), q["strokes"]) for q in logs]))
            self.assertLessEqual(len(cal.repairs), robust.max_strokes(cal))
            self.assertEqual(sum(r["strokes"] for r in logs), len(cal.repairs))
            if case == "smooth":
                self.assertFalse(cal.repairs)
            if case == "overshoot":
                self.assertTrue(all(len(r["probes"]) == 3 and
                                    r["candidate"] == "interp" for r in logs))
            if case == "good":
                self.assertTrue(all(len(r["probes"]) == 1 for r in logs))
            refit = tables.refit(cal.pc.store, data, "table", [X])[0][X][0]
            self.assertEqual(refit, cal.pc.store.tables[X])

    def test_repair_stop_restores_previous_profile(self):
        pc = self.first(names=(X,))
        before = run.state(pc)
        with self.assertRaisesRegex(run.Err, "stopped"):
            run.run(self.repair_plant("stop", pc), PLAN)
        self.assertEqual(before, run.state(pc))

    def test_end_requires_explicit_h2(self):
        for opts in ({}, {"ROBUST": 1}, {"ROBUST_H2": 1}):
            with self.assertRaisesRegex(run.Err, "ROBUST"):
                run.construct(self.pc(), ROBUST_END=1, **opts)
        cal = run.construct(self.pc(), ROBUST=1, ROBUST_H2=1, ROBUST_END=1)
        self.assertTrue(cal.robust_end)

    def end_plant(self, enabled=True, worse=False, pc=None, both=False):
        cal = self.plant(pc=pc)
        cal.robust_end, cal.robust_h2 = enabled, True
        cal.motors[X].measurable = lambda h, v: h * v <= 920
        def stroke(m, v, sgn, length, cs, active, kind=None):
            if cal.p_total > 8:
                cal.extra.append((v, sgn, kind))
            out = {}
            for h in active:
                ideal = .02 if h == 2 else .002
                if worse and v == 110 and h == 2:
                    ideal = .0066667
                out[h] = 80000 * (cs.get(h, 0j) - ideal) + .001j
            return out, .001
        cal.run_at = stroke
        normal = cal.point_retry
        def point(m, v, sgn, length):
            res = yield from normal(m, v, sgn, length)
            if (both or sgn == -1) and v >= 120:
                r = res[2]
                r.update(ok=False, why="inconsistent probes", resid=r["d"])
            return res
        cal.point_retry = point
        return cal

    def test_both_endpoints_survive_rebuild(self):
        cal = self.end_plant(both=True)
        cal.robust = 2
        run.run(cal, {X: [80., 100., 120., 150.]})
        data = run.read(cal.pc, "sim")
        checks = data["steppers"][X]["robust"]["directions"]
        self.assertEqual([(r["direction"], r["decision"]) for r in checks],
                         [(1, "accepted"), (-1, "accepted")])
        refit = tables.refit(cal.pc.store, data, "table", [X])[0][X][0]
        self.assertEqual(refit, cal.pc.store.tables[X])
        for track in refit.values():
            self.assertIn(120., [p[0] for p in track[2]])

    def test_endpoint_rebuild_and_rejection(self):
        for enabled, worse in ((False, False), (True, False), (True, True)):
            self.fresh()
            cal = self.end_plant(enabled, worse)
            run.run(cal, {X: [80., 100., 120., 150.]})
            data = run.read(cal.pc, "sim")
            st = data["steppers"][X]
            result = st["robust"]
            self.assertEqual(bool(cal.extra), enabled, result)
            if enabled:
                self.assertEqual(result["trigger"], "endpoint")
                self.assertEqual(result["verified_orders"], [1, 2, 4])
                self.assertEqual(result["speed"], 120.)
                self.assertLessEqual(len(cal.extra), robust.max_strokes(cal))
            accepted = enabled and not worse
            self.assertEqual(result["decision"] == "accepted", accepted, result)
            row = next(r for r in st["report"] if r["dir"] < 0 and
                       r["speed"] == 120 and r["h"] == 2)
            self.assertEqual(row["ok"], accepted)
            if accepted:
                self.assertFalse(result["original"]["ok"])
                self.assertAlmostEqual(row["resid_um"], robust.displacement_um(
                    complex(*row["resid"]), 2, 120, run.PERIOD))
            refit = tables.refit(cal.pc.store, data, "table", [X])[0][X][0]
            self.assertEqual(refit, cal.pc.store.tables[X])
            self.assertEqual(refit[0][2][-1][0], 138. if accepted else 115.)

    def test_endpoint_web_stop_lost_sample_and_guard(self):
        from test_homing_mute import plugin_module
        handle_stop = plugin_module().PhaseCorrection._handle_stop
        for case in ("stop", "gap", "link", "failed", "error"):
            self.fresh()
            pc = self.first(names=(X,))
            before = run.state(pc)
            cal = self.end_plant(pc=pc)
            guard = load("linkguard").LinkGuard(pc, None)
            guard.held = True
            link = Stub(failed=None, hold_peak=2., base=2.)
            guard.of_mcu["mcu"] = link
            pc.guard = guard
            pc.steppers[X].stepper = Stub(get_mcu=lambda: Stub(get_name=lambda: "mcu"))
            normal = cal.run_at
            seen = []

            def stroke(*args, **kwargs):
                values = normal(*args, **kwargs)
                if cal.extra and cal.extra[-1][-1] == "robust_verify":
                    if case == "stop":
                        pc.progress = {"mode": "calibration"}
                        handle_stop(pc, Stub(send=seen.append))
                    if case == "gap":
                        cal._gap_warned = {X}
                    if case == "link":
                        link.hold_peak = 5.
                    if case == "failed":
                        link.failed = "error"
                    if case == "error":
                        raise run.Err("missing sample")
                return values
            cal.run_at = stroke
            plan = {X: [80., 100., 120., 150.]}
            if case in ("stop", "error"):
                with self.assertRaisesRegex(run.Err, "stopped|missing sample"):
                    run.run(cal, plan)
                self.assertEqual(before, run.state(pc))
                if case == "stop":
                    self.assertEqual(seen, [dict(mode="calibration", stopping=True)])
            else:
                run.run(cal, plan)
                result = cal.robust_results[X]
                self.assertEqual(result["decision"], "unchanged")
                self.assertEqual(result["reason"], "disturbed" if case == "gap"
                                 else "link guard")
                self.assertEqual(pc.store.tables[X][0][2][-1][0], 115.)

    def test_structural_limits_before_trial(self):
        valid = [(i, .01, 0) for i in range(32)]
        candidates.limits({(2, 0): valid}, [1, 2, 8])
        for bad in (valid + [(32, .01, 0)], valid[:2] * 2,
                    [(10, .25, 0)], [(10, float("nan"), 0)],
                    [(10, .01, 0), (10.01, .02, 0)]):
            with self.assertRaises(robust.profiles.ProfileError):
                candidates.limits({(2, 0): bad}, [1, 2, 8])

    def test_endpoint_restart_warm_merge_refit(self):
        cal = self.end_plant()
        plan = {X: [80., 100., 120., 150.]}
        run.run(cal, plan)
        pc = run.Reload.reloaded(self, cal.pc)
        self.assertEqual(pc.store.tables, cal.pc.store.tables)
        next_run = run.make(self.d, "s2", pc, (X,))
        self.assertIn((120., -1), next_run.load_prior()[X])
        next_run.gaps = False
        run.run(next_run, {X: [90.]}, merge_into=True)
        data = run.read(pc, "s2")
        self.assertEqual(tables.refit(pc.store, data, "table", [X])[0][X][0],
                         pc.store.tables[X])
        self.assertNotIn("robust", data["steppers"][X])

    def test_unrelated_empty_track_does_not_veto_candidate(self):
        for endpoint in (False, True):
            self.fresh()
            cal = self.end_plant() if endpoint else self.plant()
            normal = cal.point_retry

            def point(m, v, sgn, length):
                res = yield from normal(m, v, sgn, length)
                if sgn == 1 and 8 in res:
                    res[8].update(ok=False, why="weak probe response")
                return res
            cal.point_retry = point
            run.run(cal, {X: [80., 100., 120., 150.]} if endpoint else PLAN)
            result = cal.robust_results[X]
            self.assertEqual(result["decision"], "accepted", result)
            self.assertEqual(cal.pc.store.tables[X][1][8], [])
            data = run.read(cal.pc, "sim")
            refit = tables.refit(cal.pc.store, data, "table", [X])[0][X][0]
            self.assertEqual(refit, cal.pc.store.tables[X])

    def test_endpoint_gates(self):
        plan = [80., 100., 120., 150.]
        track = [dict(h=2, dir=1, speed=v, ok=v < 120, c=[.02, 0],
                      d=[1600, 0], G=[80000, 0], noise=1.,
                      why="inconsistent probes") for v in plan]
        def ends(rows):
            return candidates.ends(rows, plan, run.PERIOD)
        self.assertEqual(ends(track)[0]["speed"], 120.)
        self.assertFalse(ends(track + track[:1]))
        self.assertFalse(ends(track[1:]))
        self.assertFalse(candidates.ends(track[:3], plan[:3], run.PERIOD))
        for i, patch in [(0, dict(c=[-.02, 0])), (2, dict(noise=400.)),
                         (2, dict(why="weak probe response")),
                         (2, dict(d=[2000, 0])), (2, dict(G=[1, 0])),
                         (2, dict(retried=True)), (3, dict(ok=True))]:
            rows = list(track)
            rows[i] = dict(rows[i], **patch)
            self.assertFalse(ends(rows), patch)

    def test_directional_endpoint_reserve_gates(self):
        plan = [80., 100., 120., 150.]
        track = [dict(h=2, dir=1, speed=v, ok=v < 120, c=[.02, 0],
                      d=[900, 0], G=[40000, 0], noise=1.,
                      why="inconsistent probes") for v in plan]
        self.assertFalse(candidates.ends(track, plan, run.PERIOD))
        reviews = []
        q, = candidates.ends(track, plan, run.PERIOD, directional=True,
                             reviews=reviews)
        self.assertTrue(q["reserve"])
        self.assertEqual(reviews[0]["priority"], "reserve")
        for i, patch in [(0, dict(c=[.016, 0])), (2, dict(noise=105.)),
                         (2, dict(why="weak probe response")),
                         (2, dict(G=[1, 0])), (2, dict(retried=True)),
                         (2, dict(d=[300, 0])), (2, dict(weak_retry=True)),
                         (2, dict(why="inconsistent probes twice")),
                         (2, dict(noise=float("nan")))]:
            rows = list(track)
            rows[i] = dict(rows[i], **patch)
            self.assertFalse(candidates.ends(rows, plan, run.PERIOD,
                                             directional=True), patch)
        reviews = []
        self.assertFalse(candidates.ends(track, plan[:-1], run.PERIOD,
                                         directional=True, reviews=reviews))
        self.assertIn("no later planned speed", reviews[0]["reasons"])

    def test_reserve_requires_paired_improvement(self):
        for worse in (False, True):
            cal = self.end_plant(worse=worse)
            cal.robust = 2
            point = cal.point_retry

            def weaker(m, v, sign, length):
                res = yield from point(m, v, sign, length)
                if v == 120 and sign == -1:
                    res[2]["G"] *= .5
                return res
            cal.point_retry = weaker
            run.run(cal, {X: [80., 100., 120., 150.]})
            pos, neg = cal.robust_results[X]["directions"]
            self.assertNotIn("endpoint_reviews", pos)
            self.assertEqual(neg["endpoint_reviews"][0]["priority"], "reserve")
            self.assertEqual(neg["decision"], "unchanged" if worse else "accepted")
            self.assertLessEqual(len(cal.extra), robust.max_strokes(cal))

    def test_reserve_does_not_displace_flagged_interior(self):
        cal = self.end_plant()
        cal.robust = 2
        point = cal.point_retry

        def flagged(m, v, sign, length):
            res = yield from point(m, v, sign, length)
            if sign < 0:
                if v == 120:
                    res[2]["G"] *= .5
                if v == 100:
                    res[1]["c"] = .008 + 0j
            return res
        cal.point_retry = flagged
        run.run(cal, {X: [80., 100., 120., 150.]})
        neg = cal.robust_results[X]["directions"][1]
        self.assertEqual((neg["harmonic"], neg["speed"]), (1, 100))
        self.assertEqual(neg["endpoints"], 0)
        self.assertIn("direction reserved for flagged point",
                      neg["endpoint_reviews"][0]["reasons"])

    def test_recheck_progress_does_not_predict_an_ordinary_point(self):
        for cal, plan, order in (
                (self.plant(), PLAN, 1),
                (self.end_plant(), {X: [80., 100., 120., 150.]}, 2)):
            events = []
            cal.pc.set_progress = lambda **kw: events.append(kw)
            run.run(cal, plan)
            checks = [e for e in events if "robust_order" in e]
            self.assertEqual([e["robust_order"] for e in checks], [order])
            self.assertIsNone(checks[0]["eta"])
            self.assertNotIn("eta_source", checks[0])
            self.assertTrue(any("speeds" in e and e["eta"] is not None
                                for e in events))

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

    def plant(self, case="good", enabled=True, pc=None, order=1, centre_speed=52.):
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
            if verify and case in ("extend", "late_stop", "late_drop"):
                noise = 25.
                if sum(k == "robust_verify" for _, _, k in cal.extra) > 24:
                    if case == "late_stop":
                        cal.pc.stop_request = True
                    elif case == "late_drop":
                        cal._gap_warned = {X}
            if verify and case == "noise":
                noise = 200.
            # The selected order needs 10 mrad. During the first pass only,
            # the middle point looks like 15 mrad with a 1 mrad floor.
            centre = sgn == -1 and v == centre_speed
            bad = centre and (not second or case == "real")
            if case == "smooth":
                bad = False
            target = .015 if bad else .01
            if verify and case == "flank" and v == 46:
                target = .0125
            out = {}
            for h in run.HS:
                z = cs.get(h, 0j) - (target if h == order else .002)
                floor = .001 if bad and h == order else .00001
                if abs(z) < floor * 1.1:
                    z = floor
                out[h] = 20000 * z
            return out, noise
        cal.run_at = stroke
        return cal

    def directional(self, keep=(), pc=None, stop=False):
        cal = self.plant(pc=pc, order=2)
        cal.robust, cal.robust_h2 = 2, True
        stroke = cal.run_at

        def both(m, v, sgn, length, cs, active, kind=None):
            # Present the same initial outlier on both sides. Introduce a flank
            # regression in each direction named in keep.
            if stop and sgn < 0 and kind == "robust_verify":
                cal.pc.stop_request = True
            if cal.p_total <= 6:
                return stroke(m, v, -1, length, cs, active, kind)
            if sgn in keep and kind == "robust_verify" and v == 46:
                cs = dict(cs)
                cs[2] -= .0025
            return stroke(m, v, sgn, length, cs, active, kind)
        cal.run_at = both
        return cal

    def test_independent_h2_decisions_and_refit(self):
        for keep in ([-1], [1], [], [-1, 1]):
            self.fresh()
            cal = self.directional(keep)
            run.run(cal, PLAN)
            data = run.read(cal.pc, "sim")
            checks = data["steppers"][X]["robust"]["directions"]
            self.assertEqual([x["direction"] for x in checks], [1, -1])
            for q in checks:
                sign = q["direction"]
                self.assertEqual(q["harmonic"], 2)
                self.assertEqual(q["decision"],
                                 "unchanged" if sign in keep else "accepted", q)
                self.assertTrue(all(c["direction"] == sign for c in q["total"]))
                pts = cal.pc.store.tables[X][int(sign > 0)][2]
                self.assertAlmostEqual(pts[1][1], .015 if sign in keep else .010,
                                       delta=.000011)
            refit = tables.refit(cal.pc.store, data, "table", [X])[0][X][0]
            self.assertEqual(refit, cal.pc.store.tables[X])
            self.assertLessEqual(len(cal.extra), robust.max_strokes(cal))

    def test_directional_stop_in_second_restores_both(self):
        pc = self.first(names=(X,))
        before = run.state(pc)
        with self.assertRaisesRegex(run.Err, "stopped"):
            run.run(self.directional(pc=pc, stop=True), PLAN)
        self.assertEqual(before, run.state(pc))

    def test_directional_budget_and_no_op(self):
        for adaptive, limit in ((0, 74), (1, 122)):
            cal = run.construct(self.pc(), ROBUST=2, ROBUST_ADAPTIVE=adaptive)
            self.assertEqual(cal.robust, 2)
            self.assertEqual(robust.max_strokes(cal), limit)
        cal = self.plant()
        cal.robust = 2
        run.run(cal, PLAN)
        pos, neg = cal.robust_results[X]["directions"]
        self.assertEqual(pos["flagged"], 0)
        self.assertEqual(neg["decision"], "accepted")
        self.assertEqual({d for _, d, _ in cal.extra}, {-1})

    def test_unflagged_h2_review_is_directional_and_report_only(self):
        for mode, h2 in ((2, True), (2, False), (1, True)):
            self.fresh()
            cal = self.plant(case="smooth", order=2)
            cal.robust, cal.robust_h2 = mode, h2
            original = cal.run_at

            def stroke(m, v, sgn, length, cs, active, kind=None):
                out, noise = original(m, v, sgn, length, cs, active, kind)
                if v == 52 and sgn < 0:
                    out[2] = 20000 * (cs.get(2, 0j) - .011)
                    if abs(out[2]) < .2:
                        out[2] = .2
                return out, noise
            cal.run_at = stroke
            run.run(cal, PLAN)
            result = run.read(cal.pc, "sim")["steppers"][X]["robust"]
            self.assertEqual(cal.extra, [])
            self.assertAlmostEqual(cal.pc.store.tables[X][0][2][1][1],
                                   .011, delta=.000011)
            if mode != 2:
                self.assertNotIn("h2_review", result)
                continue
            pos, neg = result["directions"]
            self.assertNotIn("h2_review", pos)
            self.assertEqual(neg["decision"], "unchanged")
            self.assertEqual(neg["flagged"], 0)
            if not h2:
                self.assertNotIn("h2_review", neg)
                continue
            q = neg["h2_review"]
            self.assertEqual((q["speed"], q["dir"], q["neighbours"]),
                             (52., -1, [40., 64.]))
            self.assertGreater(q["score_um"], 2 * q["noise_um"])

    def test_h2_residual_ranks_each_direction_and_uses_noise_floor(self):
        def row(v, sign, base, residual, noise=.01):
            scale = 1. / robust.displacement_um(1., 2, v, .8)
            return dict(speed=v, dir=sign, h=2, ok=True, G=[5000., 0.],
                        noise=noise * scale, d=[0., base * scale],
                        resid=[residual * scale, 0.])

        a, b = row(90, 1, 6., .6), row(100, 1, 2., .8)
        c = row(90, -1, 6., .9)
        rows = [a, b, c, row(80, 1, 2., .9, .6)]
        pos = candidates.h2_residual(rows, 1, .8)
        self.assertEqual(pos["speed"], 100)
        self.assertAlmostEqual(pos["ratio"], 2.)
        self.assertAlmostEqual(pos["threshold_um"], .4)
        neg = candidates.h2_residual(rows, -1, .8)
        self.assertEqual(neg["speed"], 90)
        self.assertAlmostEqual(neg["threshold_um"], .5)
        for kwargs in ({"ok": False}, {"h": 1}, {"noise": 0.},
                       {"G": [0., 0.]}, {"resid": [float("nan"), 0.]},
                       {"weak_retry": True}):
            self.assertIsNone(candidates.h2_residual([dict(b, **kwargs)], 1, .8))
        self.assertIsNone(candidates.h2_residual([row(80, -1, .1, .04)], -1, .8))

    def test_residual_suggestion_never_schedules_a_move(self):
        cal = self.plant(case="smooth", order=2)
        cal.robust, cal.robust_h2 = 2, True
        m = Stub(name=X, period=.8)
        row = dict(h=2, dir=-1, speed=100., ok=True, c=[.02, 0.],
                   noise=10., d=[5000., 0.], resid=[2500., 0.], G=[-2e5, 0.])
        initial = {(2, 0): [(100., .02, 0.)]}
        self.assertIs(robust.recheck(cal, m, [(100., 1)], [row], initial), initial)
        pos, neg = cal.robust_results[X]["directions"]
        self.assertNotIn("h2_residual", pos)
        self.assertEqual(neg["h2_residual"]["speed"], 100.)
        self.assertEqual(neg["decision"], "unchanged")
        self.assertNotIn("h2_review", neg)
        self.assertEqual(cal.extra, [])

    def test_h2_verify_requires_directional_h2(self):
        for opts in ({}, {"ROBUST": 1, "ROBUST_H2": 1}, {"ROBUST": 2}):
            with self.assertRaisesRegex(run.Err, "ROBUST_H2_VERIFY"):
                run.construct(self.pc(), ROBUST_H2_VERIFY=1, **opts)
        cal = run.construct(self.pc(), ROBUST=2, ROBUST_H2=1, ROBUST_H2_VERIFY=1)
        self.assertTrue(cal.robust_h2_verify)

    def verify_plant(self, pc=None, stop=False):
        cal = self.plant(case="smooth", order=2, pc=pc)
        cal.robust, cal.robust_h2, cal.robust_h2_verify = 2, True, True
        original = cal.run_at

        def stroke(m, v, sgn, length, cs, active, kind=None):
            data, noise = original(m, v, sgn, length, cs, active, kind)
            if kind == "robust_verify":
                if stop and sgn < 0:
                    cal.pc.stop_request = True
                # A real bump on + and a spurious one on -.
                if sgn > 0:
                    target = .011 if v == 52 else .0105
                    data[2] = 20000 * (cs.get(2, 0j) - target) + .2j
            elif v == 52:
                data[2] = 20000 * (cs.get(2, 0j) - .011)
                if abs(data[2]) < .2:
                    data[2] = .2
            return data, noise
        cal.run_at = stroke
        return cal

    def test_h2_verify_checks_both_directions_without_installing(self):
        cal = self.verify_plant()
        events = []
        cal.pc.set_progress = lambda **kw: events.append(kw)
        run.run(cal, PLAN)
        strokes = [e for e in events if "h2_stroke" in e]
        self.assertEqual([(e["dir"], e["h2_stroke"]) for e in strokes],
                         [(d, n) for d in (1, -1) for n in range(1, 25)])
        self.assertTrue(all(e["h2_strokes"] == 24 and e["eta"] is None
                            for e in strokes))
        self.assertEqual([e["speed"] for e in strokes],
                         [v for v, _, _ in cal.extra])
        data = run.read(cal.pc, "sim")
        checks = data["steppers"][X]["robust"]["directions"]
        for q in checks:
            sign = q["direction"]
            self.assertEqual((q["decision"], q["flagged"]), ("unchanged", 0))
            result = q["h2_review"]["verification"]
            self.assertEqual(result["status"],
                             "improved" if sign < 0 else "unconfirmed", q)
            self.assertEqual(result["repeats"], 4)
            for key in ("total", "h2"):
                self.assertEqual([(r["direction"], r["speed"])
                                  for r in result[key]],
                                 [(sign, v) for v in (46, 52, 58)])
            self.assertAlmostEqual(cal.pc.store.tables[X][int(sign > 0)][2][1][1],
                                   .011, delta=.000011)
        self.assertEqual(len(cal.extra), 48)
        self.assertTrue(all(k == "robust_verify" for _, _, k in cal.extra))
        refit = tables.refit(cal.pc.store, data, "table", [X])[0][X][0]
        self.assertEqual(refit, cal.pc.store.tables[X])

    def test_h2_verify_abort_restores_profile(self):
        pc = self.first(names=(X,))
        before = run.state(pc)
        with self.assertRaisesRegex(run.Err, "stopped"):
            run.run(self.verify_plant(pc=pc, stop=True), PLAN)
        self.assertEqual(before, run.state(pc))

    def test_h2_verify_never_displaces_flagged_rechecks(self):
        cal = self.directional()
        cal.robust_h2_verify = True
        run.run(cal, PLAN)
        for q in cal.robust_results[X]["directions"]:
            self.assertTrue(q["flagged"])
            self.assertNotIn("h2_review", q)
            self.assertEqual(q["decision"], "accepted")
        self.assertLessEqual(len(cal.extra), robust.max_strokes(cal))

    def test_h2_review_requires_adjacent_and_reliable_measurements(self):
        def review(rows):
            checks = robust.quality.assess(rows, [40, 50, 60], probe_h2=True)
            return candidates.h2_reviews(rows, checks, -1, .8)
        a, b, c = [dict(speed=v, dir=-1, h=2, ok=True, c=[mag, 0.],
                        noise=1., G=[10000., 0.], resid=[5., 0.])
                   for v, mag in [(40, .01), (50, .011), (60, .01)]]
        self.assertEqual(len(review([a, b, c])), 1)
        for other in (dict(resid=[2., 0.]), dict(G=[2000., 0.]),
                      dict(G=[float("nan"), 0.]), dict(noise=0.),
                      dict(noise=float("nan")), dict(weak_retry=True),
                      dict(c=[.016, 0.])):
            self.assertEqual(review([a, dict(b, **other), c]), [], other)
        for rows in ([b, c], [a, b, c, b], [a, b, dict(c, dir=1)],
                     [a, b, dict(c, ok=False)], [a, b, dict(c, h=1)]):
            self.assertEqual(review(rows), [])

    def test_h2_review_ranks_by_displacement_without_crossing_directions(self):
        speeds = [40, 50, 60, 70, 80]
        rows = [dict(speed=v, dir=d, h=2, ok=True, noise=1., G=[10000., 0.],
                     resid=[5. if v in (50, 70) else 0., 0.],
                     c=[.011 if v in (50, 70) else .01, 0.])
                for v in speeds for d in (-1, 1)]
        checks = robust.quality.assess(rows, speeds, probe_h2=True)
        for d in (-1, 1):
            ranked = candidates.h2_reviews(rows[::-1], checks[::-1], d, .8)
            self.assertEqual([(r["dir"], r["speed"]) for r in ranked],
                             [(d, 50), (d, 70)])

    def test_fractional_knots_keep_raw_probe_speeds(self):
        for v in (52.125, 52.127):
            self.fresh()
            cal = self.plant(centre_speed=v)
            run.run(cal, {X: [40.004, v, 64.006]})
            log = cal.robust_results[X]
            self.assertEqual(log["decision"], "accepted", log)
            self.assertEqual(log["speed"], v)
            self.assertIn(v, [x for x, _, k in cal.extra if k == "robust_verify"])
            st = run.read(cal.pc, "sim")
            refit = tables.refit(cal.pc.store, st, "table", [X])[0][X][0]
            self.assertEqual(refit, cal.pc.store.tables[X])
            self.assertEqual(refit[0][1][1][0], round(v, 2))
            trial = extrapolate.omit_h1(
                cal.pc.store, st, X, v, "negative")[0][X][0]
            self.assertNotIn(round(v, 2), [p[0] for p in trial[0][1]])

    def test_fractional_endpoint(self):
        cal = self.end_plant()
        run.run(cal, {X: [80., 100.003, 120.127, 150.]})
        log = cal.robust_results[X]
        self.assertEqual(log["decision"], "accepted", log)
        self.assertIn(120.13, [p[0] for p in cal.pc.store.tables[X][0][2]])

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

    def test_extensions_require_opt_in_and_matching_harmonics(self):
        pc = self.pc()
        for opts in (dict(ROBUST_H2=1), dict(ROBUST_ADAPTIVE=1)):
            with self.assertRaisesRegex(run.Err, "require ROBUST"):
                run.construct(pc, **opts)
        cal = run.construct(pc, ROBUST=1, ROBUST_H2=1, ROBUST_ADAPTIVE=1)
        self.assertTrue(cal.robust_h2 and cal.robust_adaptive)
        self.assertEqual(robust.max_strokes(cal), 61)
        pc.harmonics = [1, 4]
        with self.assertRaisesRegex(run.Err, "needs H2"):
            run.construct(pc, ROBUST=1, ROBUST_H2=1)

    def test_h2_only_changes_target_and_refits(self):
        before = None
        for enabled in (False, True):
            self.fresh()
            cal = self.plant(order=2)
            cal.robust_h2 = enabled
            run.run(cal, PLAN)
            data = run.read(cal.pc, "sim")
            log = data["steppers"][X]["robust"]
            self.assertEqual(bool(cal.extra), enabled)
            self.assertLessEqual(len(cal.extra), 37)
            if enabled:
                self.assertEqual(log["decision"], "accepted", log)
                self.assertEqual(log["harmonic"], 2)
                self.assertEqual(log["original"]["h"], 2)
                row = next(r for r in data["steppers"][X]["report"]
                           if r.get("robust"))
                self.assertAlmostEqual(row["resid_um"], robust.displacement_um(
                    complex(*row["resid"]), 2, row["speed"], run.PERIOD))
                self.assertIn("h2", log)
                self.assertNotIn("h1", log)
            self.assertAlmostEqual(cal.pc.store.tables[X][0][2][1][1],
                                   .01 if enabled else .015, delta=.000011)
            refit = tables.refit(cal.pc.store, data, "table", [X])[0][X][0]
            self.assertEqual(refit, cal.pc.store.tables[X])
            if enabled:
                for d in (0, 1):
                    for h in run.HS:
                        if (d, h) != (0, 2):
                            self.assertEqual(before[d][h], refit[d][h])
            else:
                before = refit

    def test_adaptive_moderate_noise(self):
        for adaptive in (False, True):
            self.fresh()
            cal = self.plant("extend")
            cal.robust_adaptive = adaptive
            run.run(cal, PLAN)
            log = run.read(cal.pc, "sim")["steppers"][X]["robust"]
            self.assertEqual(log["repeats"], 8 if adaptive else 4)
            self.assertEqual(sum(k == "robust_verify" for _, _, k in cal.extra),
                             48 if adaptive else 24)
            self.assertLessEqual(len(cal.extra), robust.max_strokes(cal))
            self.assertEqual(log["decision"],
                             "accepted" if adaptive else "unchanged", log)
            if adaptive:
                self.assertIn("initial", log)
                self.assertTrue(all(c["lower_raw"] == 8 for c in log["total"]))
                self.assertTrue(any("Adding four" in msg for msg in cal.lines))
            else:
                self.assertIn("pairs", log["detail"])

    def test_no_extension_for_clear_results(self):
        for case in ("good", "real", "flank", "drop"):
            self.fresh()
            cal = self.plant(case)
            cal.robust_adaptive = True
            run.run(cal, PLAN)
            log = cal.robust_results[X]
            self.assertEqual(log["repeats"], 4, case)
            self.assertEqual(log["decision"] == "accepted", case == "good")

    def test_very_noisy_or_late_disturbance_cannot_pass(self):
        for case in ("noise", "late_drop"):
            self.fresh()
            cal = self.plant(case)
            cal.robust_adaptive = True
            run.run(cal, PLAN)
            log = cal.robust_results[X]
            self.assertEqual(log["repeats"], 8)
            self.assertEqual(log["decision"], "unchanged")
            self.assertEqual(log["reason"],
                             "disturbed" if case == "late_drop" else "unconfirmed")
            if case == "late_drop":
                self.assertIn("total", log["initial"])
                self.assertNotIn("total", log)
            self.assertAlmostEqual(cal.pc.store.tables[X][0][1][1][1], .015)

    def test_stop_during_extension_rolls_back(self):
        pc = self.first(names=(X,))
        old = run.state(pc)
        cal = self.plant("late_stop", pc=pc)
        cal.robust_adaptive = True
        with self.assertRaisesRegex(run.Err, "stopped"):
            run.run(cal, PLAN)
        self.assertEqual(old, run.state(pc))

    def test_h2_extension_is_for_probe_selection_only(self):
        def rows(resid):
            return [dict(h=2, speed=v, dir=1, c=[z, 0.], d=[1., 0.],
                         resid=[resid, 0.], ok=True)
                    for v, z in ((80, .025), (100, .029), (120, .021))]
        speeds = [80, 100, 120]
        assess = robust.quality.assess
        self.assertEqual(assess(rows(.25), speeds)[1]["status"], "accepted")
        low = assess(rows(.05), speeds, probe_h2=True)
        self.assertEqual(low[1]["status"], "accepted")
        high = assess(rows(.25), speeds, probe_h2=True)
        self.assertEqual(high[1]["trigger"], "h2_residual")
        self.assertEqual(high[1]["status"], "recheck")

    def test_h1_uses_common_band_and_applies_full_table(self):
        for limit in (410, 450):
            cal = self.plant()
            cal.motors[X].measurable = lambda h, v: h*v <= limit
            stroke = cal.run_at
            seen = set()

            def observed(m, v, sgn, length, cs, active, kind=None):
                if cal.p_total > 6:
                    # Even a tapered-out track stays in the applied table.
                    if kind in ("robust_screen", "robust_verify"):
                        self.assertEqual(list(active), [1, 2, 4])
                        seen.add(kind)
                    self.assertIn(8, cs)
                return stroke(m, v, sgn, length, cs, active, kind)
            cal.run_at = observed
            run.run(cal, PLAN)
            log = cal.robust_results[X]
            self.assertEqual(log["decision"], "accepted", log)
            self.assertEqual(log["verified_orders"], [1, 2, 4])
            self.assertEqual(log["excluded_orders"], [8])
            self.assertEqual(seen, {"robust_screen", "robust_verify"})
            refit = tables.refit(cal.pc.store, run.read(cal.pc, "sim"),
                                 "table", [X])[0][X][0]
            self.assertEqual(refit, cal.pc.store.tables[X])

    def test_lost_coverage_after_planning_keeps_the_table(self):
        for kind in ("robust_screen", "robust_verify", "repair_verify"):
            cal = self.repair_plant() if kind == "repair_verify" else self.plant()
            normal = cal.run_at
            seen = []

            def change(m, v, sgn, length, cs, active, stage=None, **kw):
                result = normal(m, v, sgn, length, cs, active, stage, **kw)
                if stage == kind and not seen:
                    seen.append(v)
                    m.measurable = lambda h, speed: h != 8
                return result
            cal.run_at = change
            run.run(cal, PLAN)
            result = cal.robust_results[X]
            log = result["directions"][0] if "directions" in result else result
            self.assertTrue(seen)
            self.assertEqual(log["decision"], "unchanged")
            self.assertIn("coverage", log["reason"])

    def test_skip_before_motion_when_required_band_is_missing(self):
        for order, missing in ((1, 1), (1, 2), (2, 8)):
            cal = self.plant(order=order)
            cal.robust_h2 = order == 2
            cal.motors[X].measurable = lambda h, v: h != missing or v != 58
            run.run(cal, PLAN)
            log = cal.robust_results[X]
            self.assertIn("H%d outside sensor band" % missing, log["reason"])
            self.assertFalse(cal.extra)

    def test_incomplete_pairs_do_not_trigger_more_motion(self):
        rows = [dict(stepper=X, speed=v, rep=rep, dir=-1, arm=a, noise_h={1: .01},
                     disp_h={1: value}, disp_harm=value)
                for v in (46, 52, 58) for rep in range(4)
                for a, value in (("base", 1.), ("candidate", .5))]
        for issue in ("missing", "noise", "zero"):
            samples = [dict(r) for r in rows]
            if issue == "missing":
                samples.pop()
            elif issue == "noise":
                samples[-1]["noise_h"] = {}
            else:
                samples[-1]["disp_harm"] = 0.
            ev = validation.evidence(samples, X, [46, 52, 58], -1, [1], 1, 4)
            self.assertTrue(validation.judge(ev, 1))
            self.assertFalse(validation.promising(ev, 1))

    def mixed_orders(self):
        cal = self.plant()
        cal.robust_h2 = True
        original = cal.run_at

        def stroke(m, v, sgn, length, cs, active, kind=None):
            data, noise = original(m, v, sgn, length, cs, active, kind)
            if sgn == 1 and v == 52 and cal.p_total == 6:
                data[2] = 20000 * (cs.get(2, 0j) - .025)
                if abs(data[2]) < .2:
                    data[2] = .2
            return data, noise

        cal.run_at = stroke
        return cal

    def test_directional_rankings_can_pick_different_orders(self):
        cal = self.mixed_orders()
        cal.robust = 2
        run.run(cal, PLAN)
        pos, neg = cal.robust_results[X]["directions"]
        self.assertEqual((pos["direction"], pos["harmonic"]), (1, 2))
        self.assertEqual((neg["direction"], neg["harmonic"]), (-1, 1))
        self.assertEqual(neg["decision"], "accepted")
        self.assertEqual({d for _, d, k in cal.extra if k == "robust_verify"},
                         {-1, 1})
        data = run.read(cal.pc, "sim")
        refit = tables.refit(cal.pc.store, data, "table", [X])[0][X][0]
        self.assertEqual(refit, cal.pc.store.tables[X])

    def test_h2_search_skips_ineligible_larger_deviation(self):
        cal = self.mixed_orders()
        # Both suspect points have the same speeds, so make only the
        # first plan fail. No motion is spent on that point.
        plan = cal.plan
        calls = []

        def limited(m, v, cruise_s=None):
            calls.append(v)
            if len(calls) == 1:
                return None, "no room"
            return plan(m, v, cruise_s)
        cal.plan = limited
        run.run(cal, PLAN)
        log = cal.robust_results[X]
        self.assertEqual(log["skipped"][0]["harmonic"], 2)
        self.assertEqual(log["harmonic"], 1)
        self.assertEqual(log["decision"], "accepted")
        self.assertLessEqual(len(cal.extra), robust.MAX_STROKES)
