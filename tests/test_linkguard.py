"""linkguard: the tolerance governor that keeps the corrected step stream
within what an MCU link carries (CAN "Timer too close").

    python -m unittest discover tests
"""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load  # noqa: E402

lg = load("linkguard")


class FakeStepper:
    def __init__(self, attached=True):
        self.attached = attached
        self.errors = []

    def set_max_error(self, e):
        self.errors.append(e)


class FakeLink:
    """Serial statistics of a link that generates `rate` bytes per s of
    print time; `backlog` bytes due but unsent."""

    def __init__(self):
        self.sent = 0.0
        self.backlog = 0
        self.upcoming = 300

    def stats(self):
        return {"bytes_write": self.sent, "ready_bytes": self.backlog,
                "upcoming_bytes": self.upcoming}


def run(guard, link, rate_fn, t0, t1, dt=lg.WINDOW):
    """Advance print time, feeding rate_fn(error) bytes/s; returns events."""
    out = []
    t = t0
    while t < t1:
        t += dt
        link.sent += rate_fn(guard.error) * dt
        ch = guard.update(t)
        if ch:
            out.append(ch)
    return out


def traffic(err):
    """Measured shape: 36 KB/s at 2 us, ~error**-1/3."""
    return 36000.0 * (err / 2e-6) ** (-1.0 / 3)


class TestParse(unittest.TestCase):
    def test_stats(self):
        st = lg.parse_stats("bytes_write=123 ready_bytes=4 srtt=0.001 "
                            "freq=520000000 name=foo junk")
        self.assertEqual(st["bytes_write"], 123)
        self.assertEqual(st["ready_bytes"], 4)
        self.assertNotIn("name", st)

    def test_budget(self):
        self.assertIsNone(lg.parse_budget("auto"))
        self.assertIsNone(lg.parse_budget(None))
        self.assertEqual(lg.parse_budget("28000"), 28000.0)
        self.assertEqual(lg.parse_budget("0"), 0.0)
        with self.assertRaises(ValueError):
            lg.parse_budget("-1")
        with self.assertRaises(ValueError):
            lg.parse_budget("fast")

    def test_auto_budget(self):
        self.assertIsNone(lg.auto_budget(False, {"CANBUS_FREQUENCY": 1e6}))
        self.assertAlmostEqual(lg.auto_budget(True,
                               {"CANBUS_FREQUENCY": "1000000"}), 28000.0)
        self.assertAlmostEqual(lg.auto_budget(True,
                               {"CANBUS_FREQUENCY": 500000}), 14000.0)
        # bridge / unknown: assume 1 Mbit/s
        self.assertAlmostEqual(lg.auto_budget(True, {}), 28000.0)


class TestGuard(unittest.TestCase):
    def make(self, budget=28000.0, use_backlog=True, steppers=None):
        self.sts = steppers or [FakeStepper(), FakeStepper()]
        self.link = FakeLink()
        return lg.McuGuard("mcu", self.sts, 2e-6, 25e-6, budget,
                           self.link.stats, use_backlog=use_backlog)

    def test_under_budget_untouched(self):
        g = self.make()
        ev = run(g, self.link, lambda e: 20000.0, 0, 20)
        self.assertEqual(ev, [])
        self.assertEqual(g.error, 2e-6)
        self.assertEqual(self.sts[0].errors, [])

    def test_raises_until_under_budget(self):
        g = self.make()
        ev = run(g, self.link, traffic, 0, 10)
        self.assertTrue(ev)
        self.assertGreater(g.error, 2e-6)
        self.assertLessEqual(g.error, 25e-6)
        self.assertLess(traffic(g.error), 28000.0)
        # applied to every attached stepper
        self.assertEqual(self.sts[0].errors[-1], g.error)
        self.assertEqual(self.sts[1].errors[-1], g.error)
        # converges, does not run away to the stock tolerance
        self.assertLess(g.error, 10e-6)

    def test_never_above_stock(self):
        g = self.make()
        run(g, self.link, lambda e: 200000.0, 0, 30)
        self.assertAlmostEqual(g.error, 25e-6)

    def test_lowers_when_calm(self):
        g = self.make()
        run(g, self.link, traffic, 0, 10)
        raised = g.error
        ev = run(g, self.link, lambda e: 5000.0, 10, 40)
        self.assertTrue(any(r == "calm" for _, _, r in ev))
        self.assertLess(g.error, raised)
        self.assertEqual(g.error, 2e-6)
        self.assertEqual(g.peak_error, raised)

    def test_backlog_raises_without_budget(self):
        g = self.make(budget=None)
        self.link.backlog = 5000
        ev = run(g, self.link, lambda e: 1000.0, 0, 3)
        self.assertTrue(ev)
        self.assertIn("backlog", ev[0][2])
        self.link.backlog = 0
        run(g, self.link, lambda e: 1000.0, 3, 60)
        self.assertEqual(g.error, 2e-6)

    def test_backlog_on_quiet_link_ignored(self):
        """Slow sections showed a standing 2-3 KB queue at 10-15 KB/s that
        did not shrink with a coarser tolerance: with a budget, the backlog
        only counts while the link is busy."""
        g = self.make()
        self.link.backlog = 2500
        self.assertEqual(run(g, self.link, lambda e: 12000.0, 0, 20), [])
        self.assertEqual(g.error, 2e-6)

    def test_backlog_on_busy_link_raises(self):
        """The bed mesh on the printer: 3.3 KB at 18-33 KB/s."""
        g = self.make()
        self.link.backlog = 3300
        ev = run(g, self.link, lambda e: 20000.0, 0, 3)
        self.assertTrue(ev)
        self.assertIn("backlog", ev[0][2])
        self.assertEqual(g.changes, len(ev))

    def test_backlog_ignored_in_batch_mode(self):
        g = self.make(budget=None, use_backlog=False)
        self.link.backlog = 5000
        self.assertEqual(run(g, self.link, lambda e: 1000.0, 0, 5), [])

    def test_noisy_window_bounded(self):
        g = self.make()
        g.update(0.0)
        self.link.sent += 1e6     # one absurd reading
        ch = g.update(lg.WINDOW)
        self.assertIsNotNone(ch)
        self.assertLessEqual(ch[1] / ch[0], lg.MAX_STEP + 1e-9)

    def test_detached_keeps_then_decays(self):
        """A bed mesh detaches at every probe point: the raised tolerance
        must survive until the next travel, and decay only when calm."""
        sts = [FakeStepper(), FakeStepper()]
        g = self.make(steppers=sts)
        run(g, self.link, traffic, 0, 10)
        raised = g.error
        self.assertGreater(raised, 2e-6)
        for st in sts:
            st.attached = False
        # detached, a short probe: still raised; no raise from other data
        run(g, self.link, lambda e: 90000.0, 10, 11)
        self.assertEqual(g.error, raised)
        run(g, self.link, lambda e: 500.0, 11, 13)
        self.assertEqual(g.error, raised)
        # a long idle period brings it back down
        run(g, self.link, lambda e: 500.0, 13, 60)
        self.assertEqual(g.error, 2e-6)

    def test_status(self):
        g = self.make()
        run(g, self.link, traffic, 0, 5)
        st = g.status()
        for k in ("error_us", "base_us", "peak_us", "rate_kbs", "budget_kbs",
                  "backlog", "changes"):
            self.assertIn(k, st)
        self.assertEqual(st["budget_kbs"], 28.0)


if __name__ == "__main__":
    unittest.main()
