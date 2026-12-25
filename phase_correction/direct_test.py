# Experimental: TMC5160 direct mode bench test (debug: True only), research
# for a possible current-based correction; not used by the correction.
#
#   PHASE_CORRECTION_DIRECT_TEST STEPPER=stepper_x CONFIRM=1 [CURRENT=0.5]
#
# Host-only, no firmware change.  One motor, low current, printer idle and
# homed, toolhead in the middle of the bed.  It answers:
#   a) does GCONF.direct_mode + XTARGET (0x2D) hold the motor where the
#      sequencer had it (entry/exit without a jump),
#   b) the coil mapping of XTARGET against MSCURACT (halves swapped?) and
#      the direction of a commanded angle change,
#   c) whether MSCNT keeps counting STEP pulses in direct mode,
#   d) clean exit back to STEP/DIR.
# Sequence (all at standstill):
#   1. SET_TMC_CURRENT to CURRENT with IHOLD = IRUN (direct mode uses IHOLD)
#   2. read MSCURACT at the current MSCNT: which half is sin / cos (abort if
#      neither matches), then move the motor to MSCNT = 128 (mod 512) where
#      both coil currents are equal - a swapped mapping cannot jump there
#   3. XTARGET = MSCURACT with the halves swapped, direct_mode = 1 (ADXL)
#   4. vector jumps +-64 MSCNT counts (22.5 deg) vs the same jumps made with
#      STEP pulses before entry: the sign of the first acceleration peak
#      tells the direction
#   5. G1 of +-64 counts in direct mode: rotor must not move; MSCNT read
#   6. slow rotation one electrical period forward and back
#   7. entry vector again, MSCNT check, direct_mode = 0 (ADXL), current back
# On any error: direct_mode = 0 and the current restored (finally).  The
# position may be off by up to two full steps afterwards: home again.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math
import time

import numpy as np

from .settings import finite_param
from .measure import Runner

JUMP = 64              # MSCNT counts per test jump (22.5 deg electrical)
MAX_CURRENT = 0.7      # A RMS, refuse more
AMP = 248              # direct mode amplitude (spreadCycle safe limit)
MAP_TOL = 12           # LSB, coil current read-back tolerance


def s9(v):
    v &= 0x1FF
    return v - 512 if v & 0x100 else v


class DirectTest(Runner):
    def __init__(self, pc, gcmd):
        Runner.__init__(self, pc, gcmd)
        if gcmd.get("STEPPER", None) is None:
            raise gcmd.error("STEPPER= one motor")
        # one motor, even of a motor group (a driver test, no calibration)
        self.names = [gcmd.get("STEPPER")]
        self.groups = [list(self.names)]
        self.leaders = list(self.names)
        if not gcmd.get_int("CONFIRM", 0):
            raise gcmd.error("experimental driver test: add CONFIRM=1")
        self.current = finite_param(
            gcmd, "CURRENT", 0.5, minval=0.2, maxval=MAX_CURRENT)
        self.name = self.names[0]
        self.st = pc.steppers[self.name]
        self.tmc = self.st.tmc
        if self.st.driver_name() != "tmc5160":
            raise gcmd.error("only tested logic for TMC5160")

    # driver access -------------------------------------------------------
    def reg(self, name):
        return self.tmc.mcu_tmc.get_register(name)

    def mscnt(self):
        return self.reg("MSCNT") & 0x3FF

    def mscuract(self):
        r = self.reg("MSCURACT")
        return s9(r), s9(r >> 16)          # (low half, high half)

    def xtarget_raw(self, val, print_time=None):
        """XTARGET write without the read-back verification (the register
        has another meaning in direct mode)."""
        mt = self.tmc.mcu_tmc
        chain = mt.tmc_spi
        data = [0x2D | 0x80, (val >> 24) & 0xFF, (val >> 16) & 0xFF,
                (val >> 8) & 0xFF, val & 0xFF]
        cmd = chain._build_cmd(data, mt.chain_pos)
        minclock = 0
        if print_time is not None:
            minclock = chain.spi.get_mcu().print_time_to_clock(print_time)
        chain.spi.spi_send(cmd, minclock)

    def set_direct(self, on, print_time=None):
        fields = self.tmc.fields
        val = fields.set_field("direct_mode", 1 if on else 0)
        self.tmc.mcu_tmc.set_register("GCONF", val, print_time)

    def vector(self, k):
        """XTARGET word for MSCNT k from the learned mapping."""
        th = 2.0 * math.pi * k / 1024.0
        sin_v = int(round(AMP * math.sin(th)))
        cos_v = int(round(AMP * math.cos(th)))
        lo, hi = (sin_v, cos_v) if self.lo_is_sin else (cos_v, sin_v)
        return self.pack(lo, hi)

    @staticmethod
    def pack(lo, hi):
        # MSCURACT (lo, hi) -> XTARGET with the halves swapped
        return ((lo & 0x1FF) << 16) | (hi & 0x1FF)

    # motion / capture ----------------------------------------------------
    def motor_move(self, counts, speed=20.0):
        """Move this motor alone by MSCNT counts (toolhead along its
        vector)."""
        m = self.motors[self.name]
        steps = counts * self.st.phases() / 1024.0 / self.st.dir_sign()
        mm = steps * self.st.stepper.get_step_dist()
        if m.arc is not None:         # delta: along the arc, from the centre
            self.at_mm = getattr(self, "at_mm", 0.0) + mm
            self.toolhead.manual_move(self.motor_point(m, self.at_mm), speed)
            return mm
        pos = self.toolhead.get_position()
        self.toolhead.manual_move([pos[0] + m.u[0] * mm, pos[1] + m.u[1] * mm,
                                   None], speed)
        return mm

    def capture(self, actions, duration):
        """Run actions(t0) that schedules things after print time t0, keep
        the ADXL running for duration s; samples projected on the motor's
        toolhead direction (m/s^2... in the chip's units)."""
        m = self.motors[self.name]
        th = self.toolhead
        th.wait_moves()
        client = m.chip.start_internal_client()
        try:
            th.dwell(0.15)
            t0 = th.get_last_move_time()
            actions(t0)
            th.dwell(duration)
            th.wait_moves()
        finally:
            client.finish_measurements()
        s = client.get_samples()
        arr = np.array([(x[0], x[1], x[2], x[3]) for x in s], dtype=float)
        u = np.array(m.u[:3], dtype=float)
        u = u / np.linalg.norm(u)
        a = arr[:, 1:4] @ u
        return t0, arr[:, 0], a - np.median(a)

    @staticmethod
    def first_peak(t, a, t_from, t_to, noise):
        sel = np.flatnonzero((t >= t_from) & (t <= t_to))
        if not len(sel):
            return 0.0, 0.0
        seg = a[sel]
        over = np.flatnonzero(np.abs(seg) > 6.0 * noise)
        if not len(over):
            return 0.0, float(np.max(np.abs(seg)))
        return float(np.sign(seg[over[0]])), float(np.max(np.abs(seg)))

    def jump_signs(self, t, a, times, noise):
        return [self.first_peak(t, a, tk - 0.01, tk + 0.12, noise)
                for tk in times]

    # run -----------------------------------------------------------------
    def run(self):
        self.check_ready()
        pc = self.pc
        gcode = self.printer.lookup_object("gcode")
        # restore the configured currents afterwards (the status values are
        # rounded to the register bits)
        settings = self.printer.lookup_object("configfile").get_status(
            None)["settings"]
        sec = settings.get("%s %s" % (self.st.driver_name(), self.name), {})
        st0 = self.tmc.get_status(None)
        run0 = sec.get("run_current") or st0.get("run_current")
        hold0 = sec.get("hold_current") or run0
        was_enabled = pc.enabled
        direct = False
        out = {"stepper": self.name, "current": self.current}
        say = self.info
        try:
            self.begin()
            if self.name in self.motors:
                self.enter(self.motors[self.name])
            if pc.enabled:
                pc.set_enabled(False)
            gcode.run_script_from_command(
                "SET_TMC_CURRENT STEPPER=%s CURRENT=%.3f HOLDCURRENT=%.3f"
                % (self.name, self.current, self.current))
            self.toolhead.dwell(0.3)
            self.toolhead.wait_moves()
            # 2. mapping check at an asymmetric angle: near 45 deg + n*90
            # both coils carry the same current and the mappings look
            # alike; then step a quarter period away and read again
            for attempt in (0, 1):
                k0 = self.mscnt()
                lo, hi = self.mscuract()
                th0 = 2 * math.pi * k0 / 1024.0
                s_, c_ = AMP * math.sin(th0), AMP * math.cos(th0)
                e1 = abs(lo - s_) + abs(hi - c_)     # lo = sin
                e2 = abs(lo - c_) + abs(hi - s_)     # lo = cos
                if abs(e1 - e2) > 2 * MAP_TOL or attempt:
                    break
                self.motor_move(JUMP)
            out["map_check"] = {"mscnt": k0, "lo": lo, "hi": hi,
                                "err_lo_sin": e1, "err_lo_cos": e2}
            if min(e1, e2) > MAP_TOL or abs(e1 - e2) <= MAP_TOL:
                raise self.gcmd.error(
                    "MSCURACT (%d, %d) at MSCNT %d matches no single sin/cos "
                    "assignment - not entering direct mode" % (lo, hi, k0))
            self.lo_is_sin = e1 < e2
            say("MSCNT %d: MSCURACT low %d high %d -> low half = %s"
                % (k0, lo, hi, "sin" if self.lo_is_sin else "cos"))
            # STEP reference jumps (before entering direct mode)
            _, _, noise_a = self.capture(lambda t0: None, 0.4)
            noise = float(np.std(noise_a)) or 1.0

            st_times = []

            def step_jumps(t0):
                for c in (JUMP, -JUMP, -JUMP, JUMP):
                    st_times.append(self.toolhead.get_last_move_time())
                    self.motor_move(c, 100.0)
                    self.toolhead.dwell(0.4)
            t0, t, a = self.capture(step_jumps, 0.2)
            ref = self.jump_signs(t, a, st_times, noise)
            out["step_ref"] = ref
            # move to MSCNT 128 (mod 512)
            k = self.mscnt()
            d = (128 - k) % 512
            if d > 256:
                d -= 512
            self.motor_move(d)
            self.toolhead.dwell(0.3)
            self.toolhead.wait_moves()
            k1 = self.mscnt()
            lo1, hi1 = self.mscuract()
            out["entry"] = {"mscnt": k1, "lo": lo1, "hi": hi1}
            if abs(((k1 - 128 + 256) % 512) - 256) > 4 or abs(
                    abs(lo1) - abs(hi1)) > 6:
                raise self.gcmd.error("could not reach MSCNT 128 (got %d, "
                                      "coils %d/%d)" % (k1, lo1, hi1))
            entry_word = self.pack(lo1, hi1)
            # 3. enter direct mode
            self.xtarget_raw(entry_word)

            def enter(t0):
                self.set_direct(True, t0 + 0.2)
            direct = True       # from here on cleanup must switch it off
            t0, t, a = self.capture(enter, 0.5)
            out["enter_peak"] = self.first_peak(t, a, t0 + 0.15, t0 + 0.6,
                                                noise)
            gstat = self.reg("GSTAT")
            drv = self.reg("DRV_STATUS")
            out["after_entry"] = {"gstat": gstat, "drv_status": drv,
                                  "mscnt": self.mscnt()}
            say("direct mode on: entry peak %s (noise %.0f), GSTAT %#x "
                "DRV_STATUS %#x" % (out["enter_peak"], noise, gstat, drv))
            # 4. vector jumps +64, back, -64, back
            times = []

            def dm_jumps(t0):
                seq = [k1 + JUMP, k1, k1 - JUMP, k1]
                for i, kk in enumerate(seq):
                    tk = t0 + 0.2 + 0.4 * i
                    self.xtarget_raw(self.vector(kk), tk)
                    times.append(tk)
            t0, t, a = self.capture(dm_jumps, 1.8)
            dm = self.jump_signs(t, a, times, noise)
            out["dm_jumps"] = dm
            expect = [x[0] for x in ref]
            got = [x[0] for x in dm]
            same = sum(1 for e, g in zip(expect, got) if e and g and e == g)
            opp = sum(1 for e, g in zip(expect, got) if e and g and e != g)
            out["direction"] = {"step": expect, "direct": got,
                                "same": same, "opposite": opp}
            say("jumps +64,0,-64,0: STEP signs %s peaks %s | direct signs "
                "%s peaks %s -> %s" % (
                    expect, [round(x[1]) for x in ref], got,
                    [round(x[1]) for x in dm],
                    "SAME direction" if same >= 3 else
                    "OPPOSITE" if opp >= 3 else "unclear"))
            # 5. STEP pulses in direct mode
            kb = self.mscnt()

            def dm_steps(t0):
                self.motor_move(JUMP, 100.0)
            t0, t, a = self.capture(dm_steps, 0.3)
            ka = self.mscnt()
            pk = self.first_peak(t, a, t0, t[-1], noise)
            self.motor_move(-JUMP, 100.0)
            self.toolhead.wait_moves()
            kc = self.mscnt()
            out["steps_in_direct"] = {"before": kb, "after": ka,
                                      "back": kc, "peak": pk}
            say("G1 +64 counts in direct mode: MSCNT %d -> %d -> %d, "
                "motion peak %s (STEP reference %s)"
                % (kb, ka, kc, pk, [round(x[1]) for x in ref]))
            # 6. slow rotation one electrical period forward and back
            def rotate(t0):
                n = 64
                for i in range(1, n + 1):
                    self.xtarget_raw(self.vector(k1 + 1024 * i // n),
                                     t0 + 0.1 + 0.02 * i)
                for i in range(1, n + 1):
                    self.xtarget_raw(self.vector(k1 + 1024 - 1024 * i // n),
                                     t0 + 0.2 + 0.02 * (n + i))
            self.capture(rotate, 3.0)
            out["after_rotation"] = {"gstat": self.reg("GSTAT"),
                                     "drv_status": self.reg("DRV_STATUS"),
                                     "mscnt": self.mscnt()}
            # 7. exit: hold the vector of the sequencer's current MSCNT (a
            # G1 in direct mode may have left MSCNT a microstep away from
            # the entry angle), so leaving does not jump
            k_exit = self.mscnt()
            self.xtarget_raw(self.vector(k_exit))

            def leave(t0):
                self.set_direct(False, t0 + 0.2)
            t0, t, a = self.capture(leave, 0.5)
            direct = False      # GCONF write verified by set_register
            out["exit_peak"] = self.first_peak(t, a, t0 + 0.15, t0 + 0.6,
                                               noise)
            out["exit"] = {"mscnt_before": k_exit, "mscnt_after":
                           self.mscnt(), "mscuract": self.mscuract()}
            say("direct mode off: exit peak %s, MSCNT %d -> %d, MSCURACT %s"
                % (out["exit_peak"], k_exit, out["exit"]["mscnt_after"],
                   out["exit"]["mscuract"]))
        finally:
            try:
                if direct:
                    try:
                        self.xtarget_raw(self.pack(*self.mscuract()))
                    except Exception:
                        pass
                    self.set_direct(False)
            finally:
                try:
                    gcode.run_script_from_command(
                        "SET_TMC_CURRENT STEPPER=%s CURRENT=%.4f "
                        "HOLDCURRENT=%.4f" % (self.name, run0, hold0))
                finally:
                    try:
                        pc.set_enabled(was_enabled)
                    finally:
                        self.end()
        out["time"] = time.strftime("%Y-%m-%d %H:%M:%S")
        path = self.write_json("direct", out)
        self.info("direct mode test done, report %s - home again (G28) "
                  "before printing" % path)
