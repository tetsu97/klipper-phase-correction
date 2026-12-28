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
        super().__init__(config)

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
