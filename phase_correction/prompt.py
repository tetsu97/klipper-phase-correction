# End-of-run dialog through Klipper's action:prompt protocol, which
# Mainsail, Fluidd and KlipperScreen show as a pop-up with buttons
# (end_prompt: False in [phase_correction] turns it off).  No numpy here.

TITLES = {"calibration": "Phase correction calibration",
          "verification": "Phase correction verification"}
COMMAND = "PHASE_CORRECTION_PROMPT"


def _clean(text, limit=200):
    # one line per prompt_text; '|' separates button fields
    return " ".join(str(text).replace("|", "/").split())[:limit]


def messages(run, lines, enabled):
    """The action:prompt lines (without the '// ' prefix) for a finished
    measurement, or [] for modes without a dialog.

    run: the last_run dict (mode, ok, error, stopped, report, warnings);
    lines: short result lines from the measurement; enabled: whether the
    correction is on now."""
    title = TITLES.get(run.get("mode"))
    if title is None:
        return []
    done = run.get("ok") and not run.get("stopped")
    if run.get("stopped"):
        title += " stopped"
    elif not run.get("ok"):
        title += " failed"
    else:
        title += " finished"
    # KlipperScreen shows only the last prompt_text of a dialog (and no
    # title): the result - or the error - goes last, in one line
    text = []
    if run.get("report"):
        text.append("Report: %s" % run["report"])
    if run.get("warnings"):
        n = len(run["warnings"])
        text.append("%d warning%s - see the console." % (n, "" if n == 1
                                                         else "s"))
    lines = [_clean(x) for x in lines if _clean(x)]
    if not run.get("ok") and run.get("error"):
        text += lines
        main = str(run["error"]).strip().splitlines()[0]
    elif lines:
        main = "; ".join(lines)
    else:
        main = "Done - the details are in the console." if done else ""
    out = ["action:prompt_begin " + _clean(title)]
    out += ["action:prompt_text " + _clean(t) for t in text if t]
    if main:
        out.append("action:prompt_text " + _clean(main, 600))
    if done and enabled and not run.get("compare_previous"):
        if run["mode"] == "calibration":
            out.append("action:prompt_button Verify: measure on vs off"
                       "|%s ACTION=verify|primary" % COMMAND)
        else:
            out.append("action:prompt_button Disable correction"
                       "|%s ACTION=disable|warning" % COMMAND)
    out.append("action:prompt_footer_button Close|%s|secondary" % COMMAND)
    out.append("action:prompt_show")
    return out


# ---------------------------------------------------------------- guide
# PHASE_CORRECTION_GUIDE: the web panel's first calibration guide as a
# pop-up, for Mainsail, Fluidd and KlipperScreen.  Text only; the page
# (/server/phase-correction/?guide=0) has the animations.  Nothing here moves the
# printer: Home and Calibrate each ask once more before they run.
GUIDE = "PHASE_CORRECTION_GUIDE"
GUIDE_STEPS = 5
WEB = ("With animations: the Phase correction page next to Mainsail or "
       "Fluidd, /server/phase-correction/?guide=0")
LEVEL = {"ok": "OK", "block": "FIX", "warn": "CHECK", "info": "NOTE"}


def _lines(text, limit=200):
    """One text as prompt_text lines of at most limit characters, split
    after a sentence (or else a word) instead of cut off like _clean."""
    words = " ".join(str(text).replace("|", "/").split()).split(" ")
    out, cur = [], ""
    for w in words:
        if cur and len(cur) + 1 + len(w) > limit:
            # back to the last sentence end in this line, if there is one
            cut = cur.rfind(". ")
            if cut > limit // 3:
                out.append(cur[:cut + 1])
                cur = cur[cut + 2:]
            else:
                out.append(cur)
                cur = ""
        cur = (cur + " " + w).strip()
        while len(cur) > limit:          # one word longer than a line
            out.append(cur[:limit])
            cur = cur[limit:]
    if cur:
        out.append(cur)
    return out


# one prompt_text per dialog: KlipperScreen shows only the last one
ONE_TEXT = 1500


def _text(parts, sep=" "):
    """The parts as the dialog's one prompt_text line (Mainsail and Fluidd
    would show several, KlipperScreen only the last)."""
    return ["action:prompt_text " + x
            for x in _lines(sep.join(p for p in parts if p), ONE_TEXT)]


def _minutes(m):
    return "about %d min" % max(1, int(round(m)))


def guide_messages(step, plan, ready):
    """action:prompt lines (without '// ') for one guide step.

    plan: {"cal_min", "verify_min", "motors": [labels], "kinematics"};
    ready: [(level, text)] with level ok/block/warn/info, from
    PhaseCorrection.guide_ready(); a "block" item keeps Calibrate away."""
    step = max(0, min(GUIDE_STEPS - 1, int(step)))
    blocks = [t for lvl, t in ready if lvl == "block"]
    only_homing = blocks and all(t.startswith("Axes not homed")
                                 for t in blocks)
    # short: Mainsail cuts a long title at the dialog width
    title = "Guide %d/%d: " % (step + 1, GUIDE_STEPS)
    buttons = []
    if step == 0:
        title += "motor error"
        text = ["Phase correction, first calibration. A stepper motor should move evenly through each electrical "
                "cycle (4 full steps, 0.8 mm of belt on a typical printer).",
                "In reality it runs a little ahead and a little behind, the "
                "same way in every cycle. The printer turns that into "
                "toolhead vibration, one cause of fine vertical banding "
                "(VFA) on walls.", WEB]
    elif step == 1:
        title += "the fix"
        text = ["The plugin sends every STEP pulse a few microseconds "
                "earlier or later, so that the error cancels.",
                "The motor makes the same steps as before; nothing is "
                "flashed and no driver setting changes.",
                "Each speed has its own correction, measured by the "
                "calibration; above the calibrated speeds it fades out."]
    elif step == 2:
        title += "calibration"
        motors = plan.get("motors") or []
        text = ["%s for %d motor%s (%s), then %s to verify." % (
                    _minutes(plan.get("cal_min", 1)), len(motors),
                    "" if len(motors) == 1 else "s",
                    ", ".join(motors) or "-",
                    _minutes(plan.get("verify_min", 1))),
                "Z moves to the calibration height and the toolhead to the "
                "bed centre. Then, one motor at a time, it runs fast strokes "
                "back and forth through the centre while the accelerometer "
                "records.",
                "It is loud at the top speeds. Stop in the phase correction "
                "panel ends it after the current stroke and keeps the "
                "previous profile.",
                "At the end the profile is saved and the correction is "
                "switched on."]
    elif step == 3:
        title += "ready?"
        text = ["%s: %s." % (LEVEL[lvl], t.rstrip(".")) for lvl, t in ready]
        text.append("Only you can check: the whole bed is clear (no clips, "
                    "dock or parked carriage in the way), nothing loose on "
                    "the toolhead, the accelerometer firmly mounted, cables "
                    "free to follow.")
        if only_homing:
            buttons.append("action:prompt_button Home all axes...|%s "
                           "ACTION=home_ask FROM=3|primary" % GUIDE)
    else:
        title += "the result"
        text = ["After the calibration, Verify runs the speeds again with "
                "the correction off and on, in random order, and prints the "
                "change per motor.",
                "Look at the speeds you print at. Weak harmonics may be "
                "skipped, that is normal. The correction removes the "
                "motor's own error, not frame resonances, so the vibration "
                "as a whole changes less than the motor harmonics.",
                "The pop-up after the calibration offers Verify; the web "
                "panel draws the charts."]
        if not blocks:
            buttons.append("action:prompt_button Calibrate...|%s "
                           "ACTION=calibrate_ask|primary" % GUIDE)
        elif only_homing:
            text.append("Calibrate needs homed axes.")
            buttons.append("action:prompt_button Home all axes...|%s "
                           "ACTION=home_ask FROM=4|primary" % GUIDE)
        else:
            text.append("Not ready to calibrate: %s" % blocks[0])
    out = ["action:prompt_begin " + _clean(title)]
    out += _text(text)
    out += buttons
    if step:
        out.append("action:prompt_footer_button Back|%s STEP=%d|secondary"
                   % (GUIDE, step - 1))
    out.append("action:prompt_footer_button Close|%s ACTION=close|secondary"
               % GUIDE)
    if step < GUIDE_STEPS - 1:
        out.append("action:prompt_footer_button Next|%s STEP=%d|primary"
                   % (GUIDE, step + 1))
    out.append("action:prompt_show")
    return out


def guide_confirm(action, back, corexz=False):
    """The second question before anything moves: action home or
    calibrate; back is the step the Back button returns to."""
    if action == "home":
        title = "Home all axes?"
        text = ["Sends G28: X, Y and Z home the way your printer's homing "
                "does (homing macros and probe included).",
                "Make sure nothing is in the way of the toolhead and the "
                "bed."]
        yes = "Home|%s ACTION=home FROM=%d|primary" % (GUIDE, back)
    else:
        title = "Start calibration?"
        text = ["The toolhead runs fast strokes across the whole bed, one "
                "motor at a time; Z moves to the calibration height first.",
                "Whole bed clear, nothing loose on the toolhead. "
                "Use Stop in the phase correction panel to finish after "
                "the current stroke.",
                "The new profile is saved and enabled when it finishes."]
        if corexz:
            text[0] = ("CoreXZ beta. The head moves up and down along XZ "
                       "diagonals. Clear the full path and check cable slack. "
                       "Y needs a bed sensor.")
        yes = "Start calibration|%s ACTION=calibrate|primary" % GUIDE
    out = ["action:prompt_begin " + _clean(title)]
    out += _text(text)
    out.append("action:prompt_footer_button Back|%s STEP=%d|secondary"
               % (GUIDE, back))
    out.append("action:prompt_footer_button " + yes)
    out.append("action:prompt_show")
    return out
