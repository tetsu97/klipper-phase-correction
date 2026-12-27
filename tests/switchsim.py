# Offline only. Synthetic toolhead and bed sensors use the same step
# history, sampling and error model as the delta batch test.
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
        if self.sensor == "bed":
            return np.column_stack((zero, -y, zero))
        return np.column_stack(((x + z) * .5, zero, (x - z) * .5))

    def cmd_report(self, gcmd):
        gcmd.respond_info("SWSIM %s cruise %d other_max_um %.4f" % (
            self.sensor, len(self.cruises), 1000. * max(self.cruises or [0.])))


def load_config_prefix(config):
    return SwitchSim(config)
