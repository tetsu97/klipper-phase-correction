# Offline only. Synthetic toolhead and bed sensors use the same step
# history, sampling and error model as the delta batch test.
import logging

import numpy as np

from . import delta_sim


class SwitchSim(delta_sim.DeltaSim):
    errors = {"stepper_" + axis: delta_sim.ERRORS["stepper_" + rail]
              for axis, rail in zip("xyz", "abc")}

    def __init__(self, config):
        self.sensor = config.get_name().split()[-1]
        self.command = "SW_REPORT_" + self.sensor.upper()
        self.mode = config.getchoice("scenario", ["standard", "stress", "loss",
                                                  "transient", "transient_h2",
                                                  "subtle_h2"],
                                     "standard")
        self.captures = 0
        super().__init__(config)

    def motor_position(self, name, h, th, t):
        if (self.mode in ("transient", "transient_h2", "subtle_h2")
                and name == "stepper_x"):
            # A local H1 or H2 shift on the first pass only. During the
            # independent comparison the simulated motor is stable.
            pc = self.printer.lookup_object("phase_correction")
            point = pc.progress or {}
            if point.get("speed") == 52 and point["index"] <= 6:
                if self.mode == "subtle_h2":
                    # A mild shift during the four probe pairs changes
                    # briefly on the check, leaving a nonzero residual.
                    if not hasattr(self, "shift_start"):
                        self.shift_start = self.captures
                    pair = (self.captures - self.shift_start) // 2
                    shift = .00026 if pair < 4 or pair % 2 else .00014
                    h = h + shift * np.cos(2 * th + 1.1)
                elif self.mode == "transient_h2":
                    h = h + .0013 * np.cos(2 * th + 1.1)
                else:
                    h = h + .002 * np.cos(th + .4)
        if self.mode != "stress":
            return super().motor_position(name, h, th, t)
        # Delay only the injected fourth-order error. Its phase now
        # depends on speed and changes sign with the velocity.
        delayed = np.interp(t - .0005, t, th)
        for k, (um, phi) in self.errors[name].items():
            angle = delayed if k == 4 else th
            h = h + .001 * um * np.cos(k * angle + phi)
        return h

    def sensor_output(self, t, acc):
        self.captures += 1
        if self.mode == "loss" and self.captures >= 5:
            logging.info("SWSIM lost capture %d", self.captures)
            return []
        if self.mode == "stress":
            # A causal damped mode on X (125 Hz, 5% damping) plus a
            # seeded noise floor. Truncate after more than six time constants.
            f = 2*np.pi*125
            time = np.arange(512)/delta_sim.RATE
            impulse = np.exp(-.05*f*time)*np.sin(f*np.sqrt(1-.05**2)*time)
            impulse /= impulse.sum()
            acc[:, 0] += .15*np.convolve(acc[:, 0], impulse)[:len(t)]
            acc += self.rng.normal(0., 80., acc.shape)
        rows = super().sensor_output(t, acc)
        if self.mode == "stress" and self.captures > 1:
            # Missing 25 samples in the middle of a cruise (7.8 ms).
            mid = len(rows)//2
            del rows[mid:mid+25]
        return rows

    def position(self, kin, heights):
        x, y, z = [heights["stepper_" + a] for a in "xyz"]
        zero = np.zeros_like(y)
        if self.sensor == "xy":
            return np.column_stack(((x + y) * .5, (x - y) * .5, zero))
        if self.sensor == "bed":
            return np.column_stack((zero, -y, zero))
        return np.column_stack(((x + z) * .5, zero, (x - z) * .5))

    def check_cruise(self, pc, kin, t):
        window = super().check_cruise(pc, kin, t)
        point = pc.progress or {}
        if self.sensor != "xy" or window is None or not point.get("arm"):
            return
        # One history entry per compressed step move. Count starts inside
        # the trimmed cruise, not bytes, packets or wall-clock throughput.
        st = pc.steppers[point["stepper"]].stepper
        clock = st.get_mcu().print_time_to_clock
        start, end = clock(window[0]), clock(window[-1])
        moves, count = st.dump_steps(65536, start, end)
        if count == 65536:
            raise RuntimeError("step history truncated")
        starts = sum(start <= moves[i].first_clock < end for i in range(count))
        logging.info("XYRATE %s %s %s %s %.6f", point["stepper"], point["arm"],
                     point["speed"], point["dir"], starts/(window[-1]-window[0]))

    def cmd_report(self, gcmd):
        gcmd.respond_info("SWSIM %s cruise %d other_max_um %.4f" % (
            self.sensor, len(self.cruises), 1000. * max(self.cruises or [0.])))


def load_config_prefix(config):
    return SwitchSim(config)
