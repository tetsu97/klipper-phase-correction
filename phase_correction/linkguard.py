# Link guard: keep the corrected step stream within what each MCU's link
# can carry.
#
# The correction moves each step by a few microseconds and the corrected
# steppers are compressed with a fine tolerance (compression_error, 2 us by
# default, stock Klipper 25 us) so that the shift survives compression.  The
# price is step data: with H4 in the profile, a CoreXY at 150-250 mm/s sends
# 20-40x the stock amount, about 35-45 KB/s per MCU with two corrected
# motors.  A CAN link (an MCP2515 HAT tops out near 33 KB/s at 1 Mbit/s) or a
# slow MCU cannot keep up: the host's send queue grows until a step command
# arrives after its time and the MCU shuts down with "Timer too close".
#
# The guard watches each MCU that drives a corrected stepper, once per
# WINDOW of print time from the motion_queuing flush callback:
#   * the step data generated per second of print time (bytes sent plus
#     bytes still queued, from the serial statistics), against a budget for
#     the link (link_budget; by default only for CAN MCUs, derived from the
#     CAN bus frequency);
#   * the host's send backlog for that MCU (ready_bytes: messages due now
#     but not yet sent), for every MCU: a backlog means the link is full,
#     whatever the budget says.  (upcoming_bytes is not used: it also holds
#     messages kept back on purpose until shortly before their time.)
#     It is read in the flush callback, before the steps of the coming
#     flush are queued: what is still there did not get out during the
#     last flush interval.  Read at any other moment the queue holds the
#     chunk of the current flush, 1-3 KB on a busy healthy link.  On the
#     printer that reported this, slow sections (10-15 KB/s) also showed a
#     standing 2-3 KB queue with a 4-5 ms round trip that did not shrink
#     when the tolerance went from 2 to 10.6 us: not step data, nothing
#     the guard can fix, and no shutdown came from it.  A version that
#     sampled the queue on a timer chased it and ran a whole print at an
#     average of 11.9 us.  So the backlog only counts while the link is
#     also busy (rate over BACKLOG_RATE_FRAC of the budget, if any).
# Over budget or with a growing backlog it raises the compression tolerance
# of the corrected steppers on that MCU (RAISE per window, at most the stock
# tolerance); when the rate is well under budget and the backlog is gone for
# CALM_S it lowers it again towards compression_error.  A coarser tolerance
# keeps most of the correction (at 150 mm/s: 4 us keeps ~90 %, 10 us ~75 %)
# and costs a fraction of the data, instead of a shutdown.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging

WINDOW = 0.5            # s of print time between checks
RAISE = 1.3             # tolerance factor per window when over budget
SETTLE = 1              # windows ignored after a change (the data of the
                        # next window was partly generated before it)
MAX_RATIO = 1.5         # rate/budget ratios above this are treated as 1.5
MAX_STEP = 2.5          # largest tolerance factor in one window
LOWER = 0.85            # tolerance factor per window when calm
LOW_FRAC = 0.7          # "well under budget": rate below this x budget
CALM_S = 4.0            # s of calm before the tolerance comes down again
                        # (2 s made it follow every short slow feature)
BACKLOG_HIGH = 1000     # bytes due but unsent on the host: link full
                        # (healthy: 0-100; the TTC logs: 1.3 KB 2 s before
                        # the shutdown, 13 KB at it)
BACKLOG_LOW = 200       # bytes: link keeping up
BACKLOG_RATE_FRAC = 0.5  # backlog counts above this part of the budget
CAN_BUDGET_PER_BIT = 0.028   # bytes/s of step data per bit/s of CAN
                             # (1 Mbit/s -> 28 KB/s; an MCP2515 HAT carries
                             # ~33 KB/s, USB-CAN adapters more)


def parse_stats(text):
    """key=value pairs of an MCU statistics line, numbers only."""
    out = {}
    for part in text.split():
        k, sep, v = part.partition("=")
        if not sep:
            continue
        try:
            out[k] = float(v)
        except ValueError:
            pass
    return out


def parse_budget(value):
    """link_budget option: 'auto' -> None (decided per MCU at connect),
    else bytes/s (0 = no rate budget, the backlog check stays)."""
    v = (value or "auto").strip().lower()
    if v == "auto":
        return None
    try:
        b = float(v)
    except ValueError:
        raise ValueError("link_budget: 'auto' or bytes per second")
    if b < 0:
        raise ValueError("link_budget must be >= 0")
    return b


def auto_budget(is_can, constants):
    """Default rate budget of an MCU link: CAN only, from the firmware's
    CAN bus frequency; None for USB / UART (backlog check only)."""
    if not is_can:
        return None
    try:
        freq = float((constants or {}).get("CANBUS_FREQUENCY", 0))
    except (TypeError, ValueError):
        freq = 0.0
    if freq <= 0:
        freq = 1000000.0
    return CAN_BUDGET_PER_BIT * freq


class McuGuard:
    """Tolerance governor of the corrected steppers on one MCU."""

    def __init__(self, name, steppers, base_error, max_error, budget,
                 stats_fn, use_backlog=True):
        self.name = name
        self.steppers = steppers        # objects with set_max_error(), attached
        self.base = base_error
        self.max = max_error
        self.budget = budget            # bytes/s or None
        self.stats_fn = stats_fn        # () -> dict of serial statistics
        self.use_backlog = use_backlog  # off in batch mode (file output)
        self.settle = 0
        self.changes = 0
        self.error = base_error
        self.last_t = None
        self.last_total = None
        self.calm_since = None
        self.rate = 0.0
        self.backlog = 0
        self.peak_error = base_error
        self.raised = 0                 # number of windows spent raised
        self.events = []                # (print_time, old, new, reason)

    def raise_factor(self, over_rate):
        """Step data scales roughly with error**-1/3 (measured), so a rate
        r times the budget needs about r**3 more tolerance.  Clamp it so a
        single noisy window cannot jump far."""
        if not over_rate:
            return RAISE
        ratio = min(self.rate / self.budget, MAX_RATIO)
        return min(MAX_STEP, max(RAISE, ratio ** 3))

    def attached(self):
        return [st for st in self.steppers if st.attached]

    def _apply(self, err):
        for st in self.attached():
            st.set_max_error(err)

    def update(self, print_time):
        """One check; returns (old, new, reason) when the tolerance
        changed, else None."""
        if self.last_t is not None and print_time - self.last_t < WINDOW:
            return None
        st = self.stats_fn()
        if st is None or "bytes_write" not in st:
            return None
        backlog = int(st.get("ready_bytes", 0))
        # generated step data: sent + still waiting (due now or later)
        total = st["bytes_write"] + backlog + st.get("upcoming_bytes", 0)
        prev_t, prev_total = self.last_t, self.last_total
        self.last_t, self.last_total = print_time, total
        self.backlog = backlog
        if prev_t is None or print_time <= prev_t or total < prev_total:
            return None
        self.rate = (total - prev_total) / (print_time - prev_t)
        if self.settle > 0:
            self.settle -= 1
            return None
        # Nothing corrected right now (a probing move of a bed mesh, the
        # correction off): keep the tolerance for the next attach - a mesh
        # detaches at every point and would start each travel at the fine
        # tolerance again - and only let it come down when calm.
        active = bool(self.attached())
        over_rate = active and self.budget is not None and self.budget > 0 \
            and self.rate > self.budget
        over_backlog = active and self.use_backlog and \
            backlog > BACKLOG_HIGH and (
                not self.budget or self.rate > BACKLOG_RATE_FRAC * self.budget)
        old = self.error
        reason = None
        if over_rate or over_backlog:
            self.calm_since = None
            new = min(self.max, old * self.raise_factor(over_rate))
            if new > old:
                reason = ("backlog %d B" % backlog) if over_backlog else \
                    ("%.1f KB/s over %.1f KB/s" % (self.rate / 1000.0,
                                                    self.budget / 1000.0))
                self.error = new
        else:
            calm = (not self.use_backlog or backlog < BACKLOG_LOW) and (
                self.budget is None or self.budget <= 0
                or self.rate < LOW_FRAC * self.budget)
            if not calm:
                self.calm_since = None
            elif self.calm_since is None:
                self.calm_since = print_time
            elif old > self.base and print_time - self.calm_since >= CALM_S:
                self.error = max(self.base, old * LOWER)
                if self.error <= self.base * 1.0001:
                    self.error = self.base
                reason = "calm"
        if self.error > self.base:
            self.raised += 1
        if self.error != old:
            self._apply(self.error)
            self.settle = SETTLE
            self.changes += 1
            self.peak_error = max(self.peak_error, self.error)
            self.events.append((print_time, old, self.error, reason))
            del self.events[:-20]
            return old, self.error, reason
        return None

    def status(self):
        return {"error_us": round(self.error * 1e6, 2),
                "base_us": round(self.base * 1e6, 2),
                "peak_us": round(self.peak_error * 1e6, 2),
                "rate_kbs": round(self.rate / 1000.0, 1),
                "budget_kbs": None if not self.budget
                else round(self.budget / 1000.0, 1),
                "backlog": self.backlog,
                "changes": self.changes}


class LinkGuard:
    """One McuGuard per MCU with corrected steppers."""

    def __init__(self, pc, budget_opt):
        self.pc = pc
        self.budget_opt = budget_opt    # None = auto, else bytes/s
        self.guards = {}
        self.warned = set()

    def setup(self):
        """At connect: group the corrected steppers by MCU."""
        by_mcu = {}
        for st in self.pc.steppers.values():
            mcu = st.stepper.get_mcu()
            by_mcu.setdefault(mcu.get_name(), (mcu, []))[1].append(st)
        reactor = self.pc.printer.get_reactor()
        for name, (mcu, sts) in by_mcu.items():
            if self.budget_opt is None:
                budget = auto_budget(self.pc.mcu_is_can(name),
                                     self._constants(mcu))
            else:
                budget = self.budget_opt or None

            def stats_fn(mcu=mcu, failed=[]):
                try:
                    return parse_stats(mcu.stats(reactor.monotonic())[1])
                except Exception:
                    if not failed:      # log once
                        failed.append(True)
                        logging.exception("phase_correction: MCU statistics")
                    return None
            self.guards[name] = McuGuard(name, sts, self.pc.compression_error,
                                         self.pc.max_compression_error,
                                         budget, stats_fn,
                                         use_backlog=not self.batch_mode())

    def batch_mode(self):
        """klippy -o (file output, no MCU): the send queue does not show
        a real link there."""
        try:
            return bool(self.pc.printer.get_start_args().get("debugoutput"))
        except Exception:
            return False

    @staticmethod
    def _constants(mcu):
        try:
            return mcu.get_constants()
        except Exception:
            return {}

    def error_for(self, st):
        """Tolerance a stepper gets when it attaches."""
        g = self.guards.get(st.stepper.get_mcu().get_name())
        return g.error if g is not None else self.pc.compression_error

    def update(self, print_time):
        for name, g in self.guards.items():
            ch = g.update(print_time)
            if ch is None:
                continue
            old, new, reason = ch
            msg = ("phase_correction: MCU '%s' link %s - step compression "
                   "%.1f -> %.1f us" % (name, reason, old * 1e6, new * 1e6))
            logging.info(msg)
            if new > old and name not in self.warned:
                self.warned.add(name)
                self.pc.notify(
                    "phase_correction: the link to MCU '%s' cannot carry the "
                    "full correction (%s); compression coarsened to %.1f us "
                    "instead of a 'Timer too close' shutdown. See "
                    "docs/troubleshooting.md (link guard)."
                    % (name, reason, new * 1e6))

    def reset_warnings(self):
        self.warned.clear()

    def status(self):
        return {n: g.status() for n, g in self.guards.items()}
