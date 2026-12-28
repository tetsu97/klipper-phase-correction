# klippy extra for tests/run_delta.sh (batch mode, no hardware): a delta with
# a known motor error on every tower and an accelerometer on its nozzle.
#
# The nozzle position is rebuilt from the steps klippy really generated for
# the three towers (step history), each tower's motor error is added at its
# electrical angle, and the acceleration of the result is what the "chip"
# reports.  So a calibration measures, corrects and verifies through the real
# kinematics, input shaper, look-ahead and step compression.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math

import numpy as np

RATE = 3200.0
SMOOTH_S = 0.00015      # the mechanics (Gauss), keeps step jitter out
NOISE = 40.0            # mm/s^2 rms
# tower -> {harmonic: (um, phase)}
ERRORS = {"stepper_a": {1: (3.0, 0.4), 2: (2.0, 1.1), 4: (1.5, -0.7)},
          "stepper_b": {1: (2.0, -1.4), 2: (3.0, 2.1), 4: (1.0, 0.9)},
          "stepper_c": {1: (4.0, 2.8), 2: (1.0, -0.3), 4: (2.0, 1.9)}}


class Client:
    def __init__(self, sim):
        self.sim = sim
        self.t0 = sim.toolhead.get_last_move_time()
        self.t1 = None

    def finish_measurements(self):
        self.t1 = self.sim.toolhead.get_last_move_time()

    def get_samples(self):
        return self.sim.samples(self.t0, self.t1)


class DeltaSim:
    errors = ERRORS
    command = "DELTA_SIM_REPORT"

    def __init__(self, config):
        self.printer = config.get_printer()
        self.rng = np.random.default_rng(1)
        self.held = {}
        self.cruises = []
        self.printer.register_event_handler("klippy:connect", self.connect)
        self.printer.lookup_object("gcode").register_command(
            self.command, self.cmd_report)

    def connect(self):
        self.toolhead = self.printer.lookup_object("toolhead")

    def start_internal_client(self):
        return Client(self)

    def track(self, stepper, t):
        """Carriage steps (float) at the times t from the step history."""
        mcu = stepper.get_mcu()
        c0, c1 = (mcu.print_time_to_clock(x) for x in (t[0], t[-1]))
        data, count = stepper.dump_steps(65536, max(0, int(c0)), int(c1))
        ts, ps = [], []
        for i in range(count - 1, -1, -1):
            s = data[i]
            n = abs(s.step_count)
            k = np.arange(n, dtype=float)
            sgn = 1.0 if s.step_count > 0 else -1.0
            ck = s.first_clock + s.interval * k + s.add * k * (k + 1) / 2.0
            ts.append(ck)
            ps.append(s.start_position + sgn * (k + 0.5))
        if not ts:
            return np.full(len(t), float(stepper.get_mcu_position()))
        f = mcu.print_time_to_clock(1000.0) / 1000.0
        ts, ps = np.concatenate(ts) / f, np.concatenate(ps)
        o = np.argsort(ts, kind="stable")
        return np.interp(t, ts[o], ps[o])

    def samples(self, t0, t1):
        self.toolhead.flush_step_generation()
        over = 8
        n = int((t1 - t0) * RATE) * over
        t = t0 + np.arange(n) / (RATE * over)
        kin = self.toolhead.get_kinematics()
        pc = self.printer.lookup_object("phase_correction")
        heights = {}
        w = np.arange(-4 * over, 4 * over + 1) / (RATE * over)
        w = np.exp(-0.5 * (w / SMOOTH_S) ** 2)
        w /= w.sum()
        for rail in kin.rails:
            name = rail.get_name()
            st = rail.get_steppers()[0]
            steps = self.track(st, t)
            base = st.get_commanded_position() - st.get_step_dist() * \
                st.get_mcu_position()
            h = base + st.get_step_dist() * steps
            if name not in pc.steppers:
                heights[name] = h
                continue
            ps = pc.steppers[name]
            ref = ps.reference()
            th = ref[1] + ps.dir_sign() * 2.0 * math.pi * (
                steps - ref[0]) / ps.phases()
            h = self.motor_position(name, h, th, t)
            heights[name] = np.convolve(np.pad(h, 4 * over, mode="edge"), w,
                                        mode="valid")
            held = float(np.ptp(base + st.get_step_dist() * steps))
            self.held.setdefault(name, []).append(held)
        self.check_cruise(pc, kin, t[over:-over:over])
        xyz = self.position(kin, heights)
        dt = 1.0 / (RATE * over)
        k = np.arange(over, n - over, over)
        d = over // 2
        acc = (xyz[k + d] - 2.0 * xyz[k] + xyz[k - d]) / (d * dt) ** 2
        return self.sensor_output(t[k], acc)

    def motor_position(self, name, h, th, t):
        for k, (um, phi) in self.errors[name].items():
            h = h + 0.001 * um * np.cos(k * th + phi)
        return h

    def sensor_output(self, t, acc):
        acc = acc + self.rng.normal(0.0, NOISE, acc.shape)
        return [(ti, a[0], a[1], a[2]) for ti, a in zip(t, acc)]

    def check_cruise(self, pc, kin, t):
        # Exclude the sensor preflight. Use the same velocity window and
        # 10% trim as Runner.lockin. Count actual steps on the other rails,
        # since interpolating between sparse edges can smear ramp motion.
        point = pc.progress or {}
        v, name = point.get("speed"), point.get("stepper")
        if not v or name not in pc.steppers:
            return
        st = pc.steppers[name]
        stepper = st.stepper
        pos = np.array([stepper.get_past_mcu_position(x) for x in t])
        pos = pos * stepper.get_step_dist()
        n = max(2, int(max(0.005, 0.5 * st.period() / v)
                       / np.median(np.diff(t))))
        i = np.arange(len(t))
        a, b = np.maximum(0, i - n), np.minimum(len(t) - 1, i + n)
        vel = (pos[b] - pos[a]) / (t[b] - t[a])
        ok = np.flatnonzero(np.abs(np.abs(vel) - v) < 0.02 * v)
        if len(ok) < 40:
            return
        k = len(ok) // 10
        window = t[ok[k]:ok[-1-k] + 1]
        other = [r.get_steppers()[0] for r in kin.rails if r.get_name() != name]
        self.cruises.append(max(
            np.ptp([s.get_past_mcu_position(x) for x in window])
            * s.get_step_dist() for s in other))
        return window

    def position(self, kin, heights):
        p = [np.column_stack([np.full(len(heights[r.get_name()]), tw[0]),
                              np.full(len(heights[r.get_name()]), tw[1]),
                              heights[r.get_name()]])
             for r, tw in zip(kin.rails, kin.towers)]
        r2 = [a for a in kin.arm2]
        s21, s31 = p[1] - p[0], p[2] - p[0]

        def dot(a, b):
            return np.sum(a * b, axis=1)[:, None]
        d = np.sqrt(dot(s21, s21))
        ex = s21 / d
        i = dot(ex, s31)
        ey = s31 - i * ex
        ey = ey / np.sqrt(dot(ey, ey))
        ez = np.cross(ex, ey)
        j = dot(ey, s31)
        x = (r2[0] - r2[1] + d ** 2) / (2.0 * d)
        y = (r2[0] - r2[2] - x ** 2 + (x - i) ** 2 + j ** 2) / (2.0 * j)
        return p[0] + ex * x + ey * y - ez * np.sqrt(r2[0] - x ** 2 - y ** 2)

    def cmd_report(self, gcmd):
        """The largest movement of the towers that should hold, over all
        strokes: per stroke the second largest travel of the three."""
        if not self.held:
            gcmd.respond_info("DELTA_SIM no strokes")
            return
        rows = sorted(max(sorted(v)[:-1]) for v in zip(*self.held.values()))
        gcmd.respond_info("DELTA_SIM strokes %d, held towers moved %.1f um "
                          "(median) %.1f um (worst)" % (
                              len(rows), 1000.0 * rows[len(rows) // 2],
                              1000.0 * rows[-1]))
        gcmd.respond_info("DELTA_SIM cruise %d, held towers sampled travel "
                          "%.1f um (median) %.1f um (worst)" % (
                              len(self.cruises),
                              1000. * np.median(self.cruises or [0.]),
                              1000. * max(self.cruises or [0.])))
        p = self.toolhead.get_position()
        gcmd.respond_info("DELTA_SIM end position %.4f %.4f %.4f" % tuple(
            p[:3]))


def load_config(config):
    return DeltaSim(config)
