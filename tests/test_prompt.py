import unittest

from phase_correction import prompt


def run(**kw):
    r = dict(mode="calibration", ok=True, error=None, stopped=False,
             report="calibration-1.json", warnings=[])
    r.update(kw)
    return r


class Prompt(unittest.TestCase):
    def test_calibration_offers_verify(self):
        m = prompt.messages(run(), ["stepper_x: motor vibration -87%"], True)
        self.assertEqual(m[0], "action:prompt_begin Phase correction "
                         "calibration finished")
        self.assertIn("action:prompt_text stepper_x: motor vibration -87%", m)
        self.assertIn("action:prompt_text Report: calibration-1.json", m)
        # the result is the last text: KlipperScreen shows only that one
        texts = [x for x in m if x.startswith("action:prompt_text ")]
        self.assertEqual(texts[-1], "action:prompt_text stepper_x: motor "
                         "vibration -87%")
        self.assertTrue(any(x.startswith("action:prompt_button Verify")
                            and x.endswith("|PHASE_CORRECTION_PROMPT "
                                           "ACTION=verify|primary")
                            for x in m))
        self.assertEqual(m[-2], "action:prompt_footer_button Close|"
                         "PHASE_CORRECTION_PROMPT|secondary")
        self.assertEqual(m[-1], "action:prompt_show")

    def test_verification_offers_disable_only_when_enabled(self):
        m = prompt.messages(run(mode="verification"), ["x"], True)
        self.assertTrue(any("ACTION=disable" in x for x in m))
        m = prompt.messages(run(mode="verification", compare_previous=True),
                            ["current vs previous"], True)
        self.assertFalse(any("ACTION=disable" in x for x in m))
        m = prompt.messages(run(mode="verification"), ["x"], False)
        self.assertFalse(any("prompt_button " in x for x in m))

    def test_failed_and_stopped(self):
        m = prompt.messages(run(ok=False, error="Must home axis first\n"
                                "trace", report=None), [], True)
        self.assertEqual(m[0], "action:prompt_begin Phase correction "
                         "calibration failed")
        self.assertIn("action:prompt_text Must home axis first", m)
        self.assertFalse(any("prompt_button " in x for x in m))
        m = prompt.messages(run(stopped=True), [], True)
        self.assertTrue(m[0].endswith("stopped"))
        self.assertFalse(any("prompt_button " in x for x in m))

    def test_all_motors_in_the_last_line(self):
        lines = ["stepper %s%d: motor vibration -9%d%%, all vibration -4%d%%"
                 % (a, i, i, i) for a in "aby" for i in (0, 1)]
        m = prompt.messages(run(mode="verification", warnings=["w"]), lines,
                            True)
        texts = [x for x in m if x.startswith("action:prompt_text ")]
        self.assertEqual(texts[-1], "action:prompt_text " + "; ".join(lines))
        self.assertIn("action:prompt_text Report: calibration-1.json", texts)
        self.assertIn("action:prompt_text 1 warning - see the console.",
                      texts)
        # a failure: the error is the last line, partial results before it
        m = prompt.messages(run(ok=False, error="Timer too close\ntrace"),
                            ["stepper_x: motor vibration -80%"], True)
        texts = [x for x in m if x.startswith("action:prompt_text ")]
        self.assertEqual(texts[-1], "action:prompt_text Timer too close")
        self.assertIn("action:prompt_text stepper_x: motor vibration -80%",
                      texts)

    def test_text_is_one_safe_line(self):
        m = prompt.messages(run(), ["a|b\nc  d", ""], True)
        self.assertIn("action:prompt_text a/b c d", m)
        self.assertNotIn("action:prompt_text ", m)
        self.assertTrue(all("\n" not in x for x in m))

    def test_warnings_and_empty_lines(self):
        m = prompt.messages(run(warnings=["w1", "w2"]), [], True)
        self.assertIn("action:prompt_text Done - the details are in the "
                      "console.", m)
        self.assertIn("action:prompt_text 2 warnings - see the console.", m)

    def test_other_modes_have_no_dialog(self):
        for mode in ("live", "shaketune", "wobblescope", "lut", "direct"):
            self.assertEqual(prompt.messages(run(mode=mode), [], True), [])


if __name__ == "__main__":
    unittest.main()


PLAN = {"cal_min": 11.6, "verify_min": 6.8,
        "motors": ["stepper_x", "stepper_y"], "kinematics": "corexy"}
READY = [("ok", "numpy installed"), ("ok", "stepper_x: accelerometer adxl345"),
         ("ok", "Axes homed")]
UNHOMED = [("ok", "numpy installed"), ("block", "Axes not homed: X, Y, Z")]
NO_NUMPY = [("block", "numpy missing"), ("block", "Axes not homed: Z")]


class Guide(unittest.TestCase):
    def steps(self, ready):
        return [prompt.guide_messages(k, PLAN, ready)
                for k in range(prompt.GUIDE_STEPS)]

    def test_every_step_is_one_prompt(self):
        for k, m in enumerate(self.steps(READY)):
            self.assertTrue(m[0].startswith("action:prompt_begin Guide "
                                            "%d/5: " % (k + 1)))
            self.assertLessEqual(len(m[0]) - len("action:prompt_begin "), 26)
            self.assertEqual(m[-1], "action:prompt_show")
            self.assertEqual(sum(x.startswith("action:prompt_begin")
                                 for x in m), 1)
            for x in m:
                if "button" in x:
                    # label|command|style, and only guide commands
                    label, cmd, style = x.split(" ", 1)[1].split("|")
                    self.assertTrue(cmd.startswith("PHASE_CORRECTION_GUIDE"),
                                    x)
                    self.assertIn(style, ("primary", "secondary"))
                else:
                    self.assertNotIn("|", x)
            # one text per dialog: KlipperScreen shows only the last
            texts = [x for x in m if x.startswith("action:prompt_text ")]
            self.assertEqual(len(texts), 1, k)
            self.assertLessEqual(len(texts[0]), prompt.ONE_TEXT + 20)

    def test_navigation(self):
        m = self.steps(READY)
        self.assertFalse(any("Back|" in x for x in m[0]))
        self.assertIn("action:prompt_footer_button Next|"
                      "PHASE_CORRECTION_GUIDE STEP=1|primary", m[0])
        self.assertIn("action:prompt_footer_button Back|"
                      "PHASE_CORRECTION_GUIDE STEP=3|secondary", m[4])
        self.assertFalse(any("Next|" in x for x in m[4]))
        for s in m:
            self.assertTrue(any("ACTION=close" in x for x in s))
        # out-of-range steps are clamped
        self.assertEqual(prompt.guide_messages(9, PLAN, READY), m[4])

    def text(self, m):
        return " ".join(x[len("action:prompt_text "):] for x in m
                        if x.startswith("action:prompt_text "))

    def test_plan_and_readiness_shown(self):
        m = self.steps(READY)
        self.assertIn("about 12 min for 2 motors (stepper_x, stepper_y), "
                      "then about 7 min to verify.", self.text(m[2]))
        t = self.text(m[3])
        for item in ("OK: numpy installed.", "OK: stepper_x: accelerometer "
                     "adxl345.", "OK: Axes homed.", "Only you can check"):
            self.assertIn(item, t)

    def test_moves_only_after_a_second_question(self):
        # nothing in the steps runs G28 or CALIBRATE itself
        for ready in (READY, UNHOMED, NO_NUMPY):
            for s in self.steps(ready):
                for x in s:
                    self.assertNotIn("ACTION=home|", x)
                    self.assertNotIn("ACTION=calibrate|", x)
        c = prompt.guide_confirm("calibrate", 4)
        self.assertIn("action:prompt_footer_button Start calibration|"
                      "PHASE_CORRECTION_GUIDE ACTION=calibrate|primary", c)
        self.assertIn("action:prompt_footer_button Back|"
                      "PHASE_CORRECTION_GUIDE STEP=4|secondary", c)
        h = prompt.guide_confirm("home", 3)
        self.assertIn("action:prompt_footer_button Home|"
                      "PHASE_CORRECTION_GUIDE ACTION=home FROM=3|primary", h)

    def test_calibrate_offered_only_when_ready(self):
        cal = lambda r: any("ACTION=calibrate_ask" in x
                            for x in prompt.guide_messages(4, PLAN, r))
        home = lambda r, k: any("ACTION=home_ask" in x
                                for x in prompt.guide_messages(k, PLAN, r))
        self.assertTrue(cal(READY))
        self.assertFalse(cal(UNHOMED) or cal(NO_NUMPY))
        self.assertTrue(home(UNHOMED, 3) and home(UNHOMED, 4))
        # homing would not help: no Home button, the reason instead
        self.assertFalse(home(NO_NUMPY, 3) or home(NO_NUMPY, 4))
        self.assertIn("Not ready to calibrate: numpy missing",
                      self.text(prompt.guide_messages(4, PLAN, NO_NUMPY)))

    def test_long_text_is_split_not_cut(self):
        long = ("First sentence that is fairly long and keeps going for a "
                "while. " * 6).strip()
        lines = prompt._lines(long)
        self.assertGreater(len(lines), 1)
        self.assertTrue(all(len(x) <= 200 for x in lines))
        self.assertEqual(" ".join(lines), long)
        self.assertTrue(all(x.endswith(".") for x in lines))
        self.assertEqual(prompt._lines("a|b"), ["a/b"])
        word = "x" * 450
        self.assertEqual("".join(prompt._lines(word)), word)
        # every guide text arrives whole
        m = prompt.guide_messages(4, PLAN, READY)
        self.assertIn("frame resonances, so the vibration as a whole changes "
                      "less than the motor harmonics.",
                      " ".join(x[len("action:prompt_text "):] for x in m
                               if x.startswith("action:prompt_text ")))
