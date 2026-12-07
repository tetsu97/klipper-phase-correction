"""VERIFY: disturbed strokes (one harmonic far above the other repeats, the
rest normal) and the host->MCU link estimate.

    python -m unittest discover tests
"""
import os
import random
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load  # noqa: E402

try:
    import importlib.util
    verify = load("verify") if importlib.util.find_spec("numpy") else None
except ImportError:
    verify = None


def rows(spikes=(), repeats=10, seed=1, scale=None):
    """Y at 5 mm/s like black2 on 6. 12. 2026: H1 ~2 um, H2 ~1.5, H4 ~0.5,
    noise H1 ~2.5; spikes: {(rep, dir, arm): (h, um)}."""
    rng = random.Random(seed)
    out = []
    for rep in range(repeats):
        for arm in ("off", "on"):
            for d in (1, -1):
                dh = {1: abs(rng.gauss(2.0, 1.0)), 2: abs(rng.gauss(1.5, .4)),
                      4: abs(rng.gauss(.5, .1))}
                if scale and arm == "on":
                    dh = {h: x * scale for h, x in dh.items()}
                sp = dict(spikes).get((rep, d, arm))
                if sp:
                    dh[sp[0]] = sp[1]
                out.append({"stepper": "stepper_y", "rep": rep, "speed": 5.0,
                            "dir": d, "arm": arm, "disp_h": dh,
                            "noise_h": {1: 2.5, 2: 0.5, 4: 0.2},
                            "disp_harm": sum(x * x for x in dh.values()) ** .5,
                            "disp_band": 1.0, "tx_bytes": 3000 if arm == "off" else 9000})
    return out


@unittest.skipIf(verify is None, "numpy missing")
class Disturbed(unittest.TestCase):
    def test_black2_spikes_found(self):
        # the four H1 spikes of the black2 run, two without and two with
        sp = {(0, -1, "off"): (1, 25.1), (4, -1, "on"): (1, 18.0),
              (2, 1, "off"): (1, 20.1), (8, 1, "on"): (1, 22.6)}
        d = verify.disturbed(rows(sp), "stepper_y", [1, 2, 4])
        self.assertEqual(sorted((r, s, a) for r, v, s, a, h in d),
                         sorted((r, s, a) for (r, s, a) in sp))
        keys, kept = verify.drop_keys(d, 10)
        self.assertEqual(len(keys), 4)
        self.assertEqual(kept, [])

    def test_quiet_run_untouched(self):
        for seed in range(20):
            self.assertEqual(verify.disturbed(rows(seed=seed), "stepper_y",
                                              [1, 2, 4]), [], seed)

    def test_broadband_bump_not_a_single_harmonic(self):
        r = rows()
        for x in r:
            if (x["rep"], x["dir"], x["arm"]) == (3, 1, "on"):
                x["disp_h"] = {1: 20.0, 2: 9.0, 4: 3.0}
        self.assertEqual(verify.disturbed(r, "stepper_y", [1, 2, 4]), [])

    def test_too_many_not_dropped(self):
        sp = {(k, 1, "on"): (1, 30.0) for k in range(4)}
        sp.update({(k, -1, "on"): (1, 30.0) for k in range(4)})
        d = verify.disturbed(rows(sp), "stepper_y", [1, 2, 4])
        keys, kept = verify.drop_keys(d, 10)
        self.assertEqual(kept, [5.0])
        self.assertEqual(keys, set())

    def test_few_repeats_no_detection(self):
        sp = {(0, 1, "off"): (1, 30.0)}
        self.assertEqual(verify.disturbed(rows(sp, repeats=3), "stepper_y",
                                          [1, 2, 4]), [])


@unittest.skipIf(verify is None, "numpy missing")
class Link(unittest.TestCase):
    def test_kind(self):
        self.assertEqual(verify.link_kind({"canbus_uuid": "abc"})[0], "CAN")
        # black2: the main MCU is the USB-CAN bridge itself
        self.assertEqual(verify.link_kind({"canbus_uuid": "d7080b765aa8"},
                                          {"CANBUS_BRIDGE": 1})[0],
                         "USB-CAN bridge")
        self.assertEqual(verify.link_kind(
            {"serial": "/dev/serial/by-id/usb-Klipper_stm32h723xx-if00"})[0],
            "USB")
        self.assertEqual(verify.link_kind({"serial": "/dev/ttyAMA0",
                                           "baud": 250000}),
                         ("UART", 22.5))

    def test_method_reads_settings_with_eventtime(self):
        """#30: configfile.get_status() needs an eventtime; the lookup
        failed silently and every MCU came out as UART at 250000 baud."""
        class Mcu:
            def get_name(self):
                return "mcu"

            def get_constants(self):
                return {}

        class PC:
            def mcu_section(self, name):
                return {"serial": "/dev/serial/by-id/usb-Klipper_"
                                  "stm32h743xx_1-if00"}
        v = verify.Verification.__new__(verify.Verification)
        v.pc = PC()
        self.assertEqual(v.link_kind(Mcu()), ("USB", 500.0))


if __name__ == "__main__":
    unittest.main()
