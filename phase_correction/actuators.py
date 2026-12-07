# Driver capabilities and the microstep table actuator
#
# Calibration, verification and profiles work in electrical radians of
# shift against the electrical angle defined by MSCNT.  The correction
# itself shifts STEP timing through the phase_sk wrapper (tables.py holds
# the tables, stepper.py pushes them).  LutActuator applies a static H4/H8
# angle offset through the driver's microstep table (MSLUT) at run time,
# for the "lut:" verification arms and CALIBRATE_LUT (experimental; nothing
# persistent, a restart restores the config).  The driver adds the new
# table's steps to its present current at once but reloads START_SIN /
# START_SIN90 only at MSCNT 0, so a written motor is marked (lut_unseeded)
# and the next measured stroke first moves it over a whole electrical
# period (measure.Runner.cruise).
#
# Capabilities are detected per motor, listed by PHASE_CORRECTION_STATUS
# (with the reason when missing) and in the status field 'capabilities'.
# The plugin itself only uses lut_static (lut: verification arms,
# CALIBRATE_LUT); the others describe the driver for diagnosis.
#
# This file may be distributed under the terms of the GNU GPLv3 license.

from . import mslut


def has_field(tmc, name):
    """True if the driver has this register field."""
    fields = getattr(tmc, "fields", None)
    return fields is not None and \
        fields.lookup_register(name, None) is not None


def capabilities(ps_stepper):
    """{capability: reason or True} for one CorrectedStepper."""
    tmc = ps_stepper.tmc
    caps = {}
    caps["shift_timing"] = True     # checked at connect, else klippy stops
    caps["phase_ref"] = (True if ps_stepper.ref_ok
                         and not getattr(ps_stepper, "reversed", False)
                         else ps_stepper.ref_problem()
                         or "MSCNT does not match the tracked phase")
    caps["lut_static"] = (True if has_field(tmc, "mslut0")
                          else "driver has no programmable MSLUT")
    if caps["lut_static"] is True and has_field(tmc, "offset_sin90") \
            and int(tmc.fields.get_field("offset_sin90")) != 0:
        # the cosine coil then starts elsewhere in the table: START_SIN90
        # would have to be the entry there, the tables here assume 0
        caps["lut_static"] = ("OFFSET_SIN90 is set (%d); the table tools "
                              "assume 0" % int(tmc.fields.get_field(
                                  "offset_sin90")))
    caps["quadrature_trim"] = (True if has_field(tmc, "offset_sin90")
                               else "driver has no OFFSET_SIN90")
    if not has_field(tmc, "direct_mode"):
        caps["direct"] = "driver has no direct mode (XDIRECT)"
    else:
        caps["direct"] = "needs firmware support (coil current streaming)"
    return caps


class LutActuator:
    """Microstep table in the driver, written at run time.  Remembers each
    driver's table at construction and restores it with restore()."""

    def __init__(self, pc, names):
        self.pc = pc
        self.orig = {}
        self.current = {}
        for n in names:
            fields = pc.steppers[n].tmc.fields
            self.orig[n] = dict((f, int(fields.get_field(f)))
                                for f in mslut.LUT_FIELDS)
            self.current[n] = self.orig[n]

    def write(self, stepper, values):
        """Write {field: value}; caller: flushed standstill."""
        if values == self.current[stepper]:
            return
        tmc = self.pc.steppers[stepper].tmc
        fields = tmc.fields
        # set_field() changes klippy's register cache at once; until every
        # register is written the driver state is unknown, so a failed write
        # makes the next write (restore) send the whole table again
        self.current[stepper] = None
        regs = {}
        for f in mslut.LUT_FIELDS:
            reg = fields.lookup_register(f)
            regs[reg] = fields.set_field(f, values[f])
        toolhead = self.pc.printer.lookup_object("toolhead")
        print_time = toolhead.get_last_move_time()
        for reg, val in regs.items():
            tmc.mcu_tmc.set_register(reg, val, print_time)
        self.current[stepper] = dict(values)
        unseeded = getattr(self.pc, "lut_unseeded", None)
        if unseeded is not None:
            unseeded.add(stepper)

    def apply_offset(self, stepper, eps):
        """Klipper's default table plus a static angle offset {h: rad}
        (absolute, whatever table the driver had); {} = the original
        table.  Returns the H4/H8 offset really written vs the default
        table {h: rad} (rounding to whole LSB)."""
        if not eps:
            f = self.orig[stepper]
        else:
            harm, seeds = mslut.split_seeds(eps)
            f = mslut.with_seeds(mslut.table(harm)[0], seeds)
        self.write(stepper, f)
        return self.offset_of(f)

    @staticmethod
    def offset_of(f):
        ach, base = mslut.achieved(f), mslut.achieved(mslut.DEFAULT)
        return dict((h, ach[h][0] - base[h][0]) for h in ach)

    def restore(self, stepper):
        self.write(stepper, self.orig[stepper])
