#!/usr/bin/env python3
# Render PNG graphs for phase correction calibration / verification reports.
# Runs in a separate process (never inside klippy's reactor).
#
#   report.py <calibration-*.json | verify-*.json> [out.png]
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import json
import math
import os
import sys
import traceback

try:
    from . import metrics
except ImportError:          # run as a script: its directory is on sys.path
    import metrics

# palette (validated categorical order, sequential blue, blue<->red diverging)
INK = "#191919"
INK2 = "#666666"
GRID = "#e7e7e7"
AXIS = "#c2c2c2"
SURFACE = "#ffffff"
PLANE = "#f6f6f4"
NO_MPL = 3          # exit code: matplotlib not usable (plots.py)
SERIES = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17",
          "#6a4ce2", "#ec4647"]
OFF_C = "#f47230"     # phase correction off
ON_C = "#257de0"      # phase correction on
SEQ = ["#ffffff", "#cce3fd", "#9dc8f7", "#6aabf1", "#338ced", "#2370cd",
       "#1757ac", "#0e3d7e"]
DIV = ["#1757ac", "#338ced", "#9dc8f7", "#efefef", "#f5a3a3", "#ec4647",
       "#b42324"]
# the same roles for a dark page (plot_theme: dark): own steps, the
# categorical ones validated against the dark surface, not an inverted
# light palette; sequential runs from the surface to bright, diverging
# has a dark neutral midpoint and bright poles
THEMES = {
    "light": dict(INK=INK, INK2=INK2, GRID=GRID, AXIS=AXIS, SURFACE=SURFACE,
                  PLANE=PLANE, SERIES=SERIES, OFF_C=OFF_C, ON_C=ON_C,
                  SEQ=SEQ, DIV=DIV),
    "dark": dict(
        INK="#ececec", INK2="#a6a6a6", GRID="#303030", AXIS="#4a4a4a",
        SURFACE="#1d1d1d", PLANE="#151515",
        SERIES=["#338ced", "#e76624", "#00a884", "#c98900", "#e66da0",
                "#2d9e3a", "#8470ee", "#e8504f"],
        OFF_C="#e76624", ON_C="#338ced",
        SEQ=["#1d1d1d", "#102a4a", "#163f6e", "#1d5596", "#2a6fc2",
             "#4a8fe6", "#86b6f2", "#c4ddfb"],
        DIV=["#86b6f2", "#4a8fe6", "#1f4f8a", "#383838", "#8f2b2b",
             "#e0605f", "#f5a3a3"]),
}


def use_theme(name):
    """Switch the palette (module globals the drawing reads)."""
    globals().update(THEMES.get(name, THEMES["light"]))


def main():
    # report.py [--theme light|dark] REPORT.json [OUT.png]
    #   or      report.py [--theme light|dark] A.json B.json ...
    args = sys.argv[1:]
    theme = "light"
    if len(args) >= 2 and args[0] == "--theme":
        theme, args = args[1], args[2:]
    use_theme(theme)
    if len(args) == 2 and args[1].endswith(".png"):
        jobs = [(args[0], args[1])]
    else:
        jobs = [(p, os.path.splitext(p)[0] + ".png") for p in args]
    try:
        os.nice(10)
    except OSError:
        pass
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot   # noqa: F401 (a broken install fails here)
    except ImportError:
        sys.stderr.write("matplotlib is not installed in Klipper's Python "
                         "(%s); the PNG graphs are optional. Install it "
                         "with: %s install matplotlib\n" % (
                             sys.executable, os.path.join(os.path.dirname(
                                 sys.executable), "pip")))
        return NO_MPL
    except Exception as e:
        sys.stderr.write("%s\nmatplotlib cannot be loaded in %s: %s: %s\n"
                         % (traceback.format_exc(), sys.executable,
                            type(e).__name__, e))
        return NO_MPL
    import matplotlib.pyplot as plt
    plt.rcParams.update({
        "font.family": "DejaVu Sans", "font.size": 9, "text.color": INK,
        "axes.edgecolor": AXIS, "axes.labelcolor": INK2,
        "axes.titlecolor": INK, "axes.titlesize": 10,
        "axes.titleweight": "bold", "axes.titlelocation": "left",
        "axes.spines.top": False, "axes.spines.right": False,
        "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8,
        "xtick.color": INK2, "ytick.color": INK2,
        "xtick.major.size": 0, "ytick.major.size": 0,
        "legend.frameon": False, "legend.fontsize": 8,
        "figure.facecolor": PLANE, "axes.facecolor": SURFACE,
        "lines.linewidth": 2.0, "lines.markersize": 5,
    })
    failed = []
    for path, out in jobs:
        try:
            with open(path) as f:
                data = json.load(f)
            name = os.path.basename(path)
            kind, schema = data.get("type"), data.get("schema")
            if kind not in ("calibration", "verify"):
                continue           # console summary only (lut, direct)
            if not readable(kind, schema):
                sys.stderr.write("%s: report format %r not supported by this "
                                 "version - not plotted\n" % (path, schema))
                failed.append("%s (report format %r not supported)"
                              % (os.path.basename(path), schema))
                continue
            if kind == "verify":
                fig = plot_verify(plt, data, name)
            else:
                fig = plot_calibration(plt, data, name)
            # per process: two drawings of one report never share it
            tmp = "%s.%d.tmp.png" % (out[:-4], os.getpid())
            fig.savefig(tmp, dpi=110, facecolor=PLANE)
            plt.close(fig)
            os.replace(tmp, out)
        except Exception as e:
            # report.log in the results directory (plots.py)
            sys.stderr.write("%s:\n%s" % (path, traceback.format_exc()))
            failed.append("%s (%s: %s)" % (os.path.basename(path),
                                           type(e).__name__, e))
    if failed:
        # the last line of report.log: the panel shows it
        sys.stderr.write("PNG not drawn for %s\n" % "; ".join(failed))
        return 1
    return 0


# helpers -------------------------------------------------------------------
def readable(kind, schema):
    """Report formats this version reads: verify 3, calibration 2..3 (the
    calibration format did not change in 3)."""
    if not isinstance(schema, int):
        return False
    return schema == 3 if kind == "verify" else 2 <= schema <= 3


def cmap(colors, name):
    from matplotlib.colors import LinearSegmentedColormap
    return LinearSegmentedColormap.from_list(name, colors)


def header(fig, title, sub, kpis):
    fig.text(0.012, 0.985, title, ha="left", va="top", fontsize=15,
             fontweight="bold", color=INK)
    # wrap at the " | " separators so the line never runs into the KPIs
    lines, cur = [], ""
    for part in sub.split("  |  "):
        if cur and len(cur) + len(part) + 5 > 125:
            lines.append(cur)
            cur = part
        else:
            cur = part if not cur else cur + "  |  " + part
    lines.append(cur)
    fig.text(0.012, 0.945, "\n".join(lines), ha="left", va="top",
             fontsize=9, color=INK2, linespacing=1.5)
    x = 0.988
    for label, value, note in reversed(kpis):
        fig.text(x, 0.985, value, ha="right", va="top", fontsize=17,
                 fontweight="bold", color=INK)
        fig.text(x, 0.94, label, ha="right", va="top", fontsize=8,
                 color=INK2)
        if note:
            fig.text(x, 0.915, note, ha="right", va="top", fontsize=7.5,
                     color=INK2, linespacing=1.4)
        x -= 0.15


def meta_line(data):
    m = data.get("meta") or {}
    bits = []
    if m.get("firmware") or m.get("software"):
        bits.append(("%s %s" % (m.get("firmware") or "",
                                m.get("software") or "")).strip())
    if m.get("kinematics"):
        bits.append(str(m["kinematics"]).split(".")[-1])
    for n, s in sorted((m.get("steppers") or {}).items()):
        d = [n]
        if s.get("driver"):
            d.append(str(s["driver"]).upper())
        if s.get("mres") is not None:
            try:
                d.append("%d usteps" % (256 >> int(s["mres"])))
            except (TypeError, ValueError):
                pass
        if s.get("run_current"):
            d.append("%.2f A" % s["run_current"])
        bits.append(" ".join(d))
    return "  |  ".join(bits)


def pct(x):
    if x is None or x != x:
        return "n/a"
    return "%+.0f %%" % (100.0 * x)


def stepper_label(ax, text):
    ax.text(-0.01, 1.16, text, transform=ax.transAxes, ha="left",
            va="bottom", fontsize=11, fontweight="bold", color=INK)


# calibration ---------------------------------------------------------------
def plot_calibration(plt, data, title):
    import numpy as np
    steppers = sorted(data["steppers"])
    hs = data["harmonics"]
    nrow = len(steppers)
    H = 1.3 + 4.4 * nrow
    fig = plt.figure(figsize=(15, H))
    gs = fig.add_gridspec(nrow, 4, left=0.05, right=0.985, bottom=0.75 / H,
                          top=1 - 1.75 / H, wspace=0.32, hspace=0.62,
                          width_ratios=[1.05, 1.05, 1.25, 1.25])
    seq = cmap(SEQ, "seq")
    kpis = []
    for row, n in enumerate(steppers):
        st = data["steppers"][n]
        # the motor's own harmonics (harmonics_<stepper>, after 0.15.2)
        hs = st.get("harmonics") or data["harmonics"]
        # a run that kept the previous calibration: what it measured is
        # under rejected_* and is drawn as such
        kept = bool(st.get("kept"))
        rep = (st.get("rejected_report") if kept else None) or st["report"]
        period = st["period_mm"]
        speeds = sorted({r["speed"] for r in rep})
        # the in-run estimate: only rows measured in this run (MERGE=1
        # carries the others over from earlier ones)
        k = metrics.calibration_summary(
            [r for r in rep if not r.get("carried")])
        if kept:
            kpis.append(("%s NOT INSTALLED" % n, "kept",
                         "no usable point: the previous\ncalibration "
                         "stays in use"))
        elif k:
            kpis.append(("%s expected reduction%s" % (
                n, " (this run's speeds)" if st.get("merged") else ""),
                pct(k["change"]),
                         "avg %.2f -> %.2f um, %d/%d points\nweakest "
                         "%g mm/s %s" % (k["off_um"], k["on_um"], k["ok"],
                                         k["n"], k["worst"]["speed"],
                                         pct(k["worst"]["change"]))))
        # heatmaps before / after
        rows_lbl = []
        M0 = np.full((len(hs) * 2, len(speeds)), np.nan)
        M1 = np.full_like(M0, np.nan)
        SK = np.zeros_like(M0, dtype=bool)
        for i, h in enumerate(hs):
            for j, sgn in enumerate((1, -1)):
                rows_lbl.append("H%d %s" % (h, "+" if sgn > 0 else "-"))
                for r in rep:
                    if r["h"] == h and r["dir"] == sgn:
                        k = speeds.index(r["speed"])
                        M0[2 * i + j, k] = r["disp_um"]
                        # a skipped point is not corrected: unchanged
                        # (as the summary and the panel)
                        M1[2 * i + j, k] = r["resid_um"] if r["ok"] \
                            else r["disp_um"]
                        SK[2 * i + j, k] = not r["ok"]
        vmax = np.nanmax(M0) if np.isfinite(M0).any() else 1.0
        for col, (M, ttl) in enumerate(((M0, "Before (no correction)"),
                                        (M1, "After calibration"))):
            ax = fig.add_subplot(gs[row, col])
            ax.grid(False)
            im = ax.imshow(M, aspect="auto", cmap=seq, vmin=0, vmax=vmax,
                           interpolation="nearest")
            for (yy, xx), skip in np.ndenumerate(SK):
                if skip and np.isfinite(M[yy, xx]):
                    ax.text(xx, yy, "·", ha="center", va="center",
                            color=INK2, fontsize=9)
            ax.set_yticks(range(len(rows_lbl)), rows_lbl, fontsize=7.5)
            speed_ticks(ax, range(len(speeds)), speeds, fontsize=7,
                        upright=True)
            ax.set_xlabel("motor speed [mm/s]")
            ax.set_title(ttl)
            for sp in ax.spines.values():
                sp.set_visible(False)
            if col == 0:
                stepper_label(ax, n)
            if col == 1:
                cb = fig.colorbar(im, ax=ax, fraction=0.05, pad=0.03)
                cb.outline.set_visible(False)
                cb.ax.tick_params(labelsize=7, colors=INK2)
                cb.set_label("um", color=INK2, fontsize=8)
        # per-harmonic lines (rms of both directions)
        ax = fig.add_subplot(gs[row, 2])
        for i, h in enumerate(hs):
            c = SERIES[i % len(SERIES)]
            bv, av, vv = [], [], []
            for v in speeds:
                sel = [r for r in rep if r["h"] == h and r["speed"] == v]
                if not sel:
                    continue
                vv.append(v)
                bv.append(math.sqrt(np.mean([r["disp_um"] ** 2
                                             for r in sel])))
                av.append(math.sqrt(np.mean([
                    (r["resid_um"] if r["ok"] else r["disp_um"]) ** 2
                    for r in sel])))
            if not vv:
                continue
            ax.plot(vv, bv, "--", color=c, lw=1.3, alpha=0.75)
            ax.plot(vv, av, "-o", color=c, ms=4, label="H%d" % h,
                    markeredgecolor=SURFACE, markeredgewidth=1)
        ax.set_xscale("log")
        ax.minorticks_off()
        ax.set_ylim(bottom=0)
        speed_ticks(ax, speeds, speeds, fontsize=7, upright=True)
        ax.set_xlabel("motor speed [mm/s]")
        ax.set_ylabel("vibration [um]")
        ax.set_title("Per harmonic (dashed = before)")
        ax.legend(ncol=len(hs), loc="upper right")
        # correction tables
        ax = fig.add_subplot(gs[row, 3])
        tables = (st.get("rejected_tables") if kept else None) \
            or st.get("tables", {})
        for i, h in enumerate(hs):
            c = SERIES[i % len(SERIES)]
            for d, ls in (("pos", "-"), ("neg", ":")):
                t = tables.get("%d-%s" % (h, d)) or []
                if not t:
                    continue
                um = [p[1] * period / (2 * math.pi) * 1000.0 for p in t]
                ax.plot([p[0] for p in t], um, ls, color=c,
                        marker="o" if d == "pos" else None, ms=3,
                        label="H%d" % h if d == "pos" else None)
        ax.set_xlabel("motor speed [mm/s]")
        ax.set_ylabel("correction amplitude [um]")
        ax.set_ylim(bottom=0)
        ax.set_title("Correction NOT INSTALLED (dotted = - direction)"
                     if kept else "Correction (dotted = - direction)")
        ax.legend(ncol=len(hs), loc="upper right")
    bits = ["Calibration %s" % data.get("session", title)]
    chips = sorted({data["steppers"][n].get("accel_chip") for n in steppers}
                   - {None})
    if chips:
        bits.append("accelerometer " + ", ".join(chips))
    if data.get("center"):
        bits.append("centre " + ", ".join("%g" % c for c in data["center"]))
    if meta_line(data):
        bits.append(meta_line(data))
    sub = "  |  ".join(bits)
    header(fig, "Phase correction calibration", sub, kpis[:4])
    return fig


def _nan(x):
    return float("nan") if x is None else float(x)


# verification --------------------------------------------------------------
def verify_total(m):
    """Headline of one verify metric: its 'total' with the weakest and best
    speed, None without valid pairs."""
    t = m["total"]
    if t["change"] is None or "worst" not in m:
        return None
    return dict(t, worst=m["worst"], best=m["best"])


def plot_verify(plt, data, title):
    arms = data["arms"]
    ref_l, arm_l = arms[0], arms[1]
    summary = data["by_arm"][arm_l]
    spectra = data["spectra"]
    steppers = sorted(summary)
    has_spec = any(spectra.get(n) for n in steppers)
    ncol = 4 if has_spec else 2
    nrow = len(steppers)
    H = 1.3 + 4.4 * nrow
    fig = plt.figure(figsize=(16 if has_spec else 13, H))
    gs = fig.add_gridspec(nrow, ncol, left=0.05, right=0.97,
                          bottom=0.75 / H, top=1 - 1.75 / H, wspace=0.34,
                          hspace=0.62)
    kpis = []
    for row, n in enumerate(steppers):
        s = summary[n]
        th, tb = verify_total(s["disp_harm"]), verify_total(s["disp_band"])
        # a motor with its own harmonics (harmonics_<stepper>, after
        # 0.15.2): the figure counts them; "disp_harm_all" the others too
        mine = (data.get("motor_harmonics") or {}).get(n)
        ta = verify_total(s["disp_harm_all"]) \
            if s.get("disp_harm_all") else None
        own = " (%s)" % "+".join("H%d" % h for h in mine) \
            if ta and mine else ""
        if th:
            kpis.append(("%s motor vibration change%s" % (n, own),
                         pct(th["change"]),
                         "per speed %s .. %s\nall vibration %s%s" % (
                             pct(th["worst"]["change"]),
                             pct(th["best"]["change"]),
                             pct(tb["change"] if tb else None),
                             ", all harmonics %s" % pct(ta["change"])
                             if ta else "")))
        # ON/OFF level
        ax = fig.add_subplot(gs[row, 0])
        cells = s["disp_harm"]["cells"]
        v = [c["speed"] for c in cells]
        sw = (data.get("sweep") or {}).get(n)
        many = sw is not None or len(v) > 15
        style = "-" if many else "-o"
        ax.plot(v, [_nan(c["off_um"]) for c in cells], style, color=OFF_C,
                label=ref_l, markeredgecolor=SURFACE, markeredgewidth=1)
        ax.plot(v, [_nan(c["on_um"]) for c in cells], style, color=ON_C,
                label=arm_l, markeredgecolor=SURFACE, markeredgewidth=1)
        ax.fill_between(v, [_nan(c["on_um"]) for c in cells],
                        [_nan(c["off_um"]) for c in cells], color=ON_C, alpha=0.08,
                        lw=0)
        if len(v) > 1 and not many:
            ax.set_xscale("log")
            ax.minorticks_off()
        ax.set_ylim(bottom=0)
        if len(v) > 1 and not many:
            speed_ticks(ax, v, v)
        ax.set_xlabel("motor speed [mm/s]")
        ax.set_ylabel("vibration [um]")
        # a long arm name (file:...json) ran into the next panel's title;
        # the legend keeps the full names
        short = lambda t: t if len(t) <= 14 else t[:12] + ".."
        ax.set_title("Motor harmonics%s, %s vs %s%s" % (
            own, short(ref_l), short(arm_l),
            " (area %s)" % pct(th["change"]) if th else ""))
        ax.legend(loc="upper right")
        stepper_label(ax, n)
        ax = fig.add_subplot(gs[row, 1])
        if sw is not None:
            plot_sweep(ax, sw, ref_l, arm_l)
        else:
            plot_change(ax, s, v)
        sp = spectra.get(n)
        if not sp:
            continue
        plot_spectra(fig, gs, row, sp, cells, ref_l, arm_l)
    bits = ["Verification %s" % data.get("session", title),
            "%s randomized on/off pairs per point" % data["repeats"]]
    if data.get("sweep"):
        bits[1] = "fine sweep, %s repeat%s" % (
            data["repeats"], "s" if data["repeats"] > 1 else "")
    if meta_line(data):
        bits.append(meta_line(data))
    sub = "  |  ".join(bits)
    header(fig, "Phase correction verification", sub, kpis[:4])
    return fig


def plot_sweep(ax, sw, ref_l, arm_l):
    """Fine sweep: each harmonic's residual over speed, the reference
    dashed, the calibration speeds as thin lines."""
    v = sw["speeds"]
    for k in sw.get("knots") or []:
        if v[0] <= k <= v[-1]:
            ax.axvline(k, color=INK2, lw=0.9, ls=":", alpha=0.7, zorder=0)
    for i, h in enumerate(sw["harmonics"]):
        c = SERIES[i % len(SERIES)]
        on = [_nan(x) for x in sw["arms"][arm_l][str(h)]]
        off = [_nan(x) for x in sw["arms"][ref_l][str(h)]]
        ax.plot(v, off, "--", color=c, lw=1, alpha=0.7)
        ax.plot(v, on, "-", color=c, lw=1.8, label="H%d" % h)
    # log: the small residuals of the corrected arm matter here
    ax.set_yscale("log")
    lo, hi = ax.get_ylim()
    ax.set_ylim(max(lo, hi * 1e-3), hi)
    ax.set_xlabel("motor speed [mm/s]  (dotted: calibration speeds)")
    ax.set_ylabel("vibration [um]")
    ax.set_title("Per harmonic: %s solid, %s dashed" % (arm_l, ref_l))
    ax.legend(loc="upper right", ncol=4, fontsize=7)


def plot_change(ax, s, v):
    """Change per speed with its 95 % interval (bars)."""
    import numpy as np
    w = 0.38
    x = np.arange(len(v))
    for k, (metric, label, c) in enumerate((
            ("disp_harm", "motor harmonics", ON_C),
            ("disp_band", "all vibration >=20 Hz", SERIES[2]))):
        cl = s[metric]["cells"]
        # no valid pairs: no bar (NaN), never a 0 % bar
        ch = np.array([100 * _nan(q["change"]) for q in cl])
        lo = np.array([100 * _nan(q["change"] if q["ci"][0] is None
                                  else q["ci"][0]) for q in cl])
        hi = np.array([100 * _nan(q["change"] if q["ci"][1] is None
                                  else q["ci"][1]) for q in cl])
        xx = x + (k - 0.5) * w
        # #18: an interval that includes zero (real CI only) is faded - the
        # repeats do not show which state was lower at that speed
        real = np.array([q["ci"][0] is not None and q["ci"][1] is not None
                         for q in cl])
        unsure = real & (lo <= 0) & (hi >= 0)
        ax.bar(xx[~unsure], ch[~unsure], w * 0.9, color=c, label=label,
               zorder=2)
        if unsure.any():
            ax.bar(xx[unsure], ch[unsure], w * 0.9, color=c, alpha=0.3,
                   zorder=2)
        ax.errorbar(xx, ch, yerr=[ch - lo, hi - ch], fmt="none",
                    ecolor=INK2, elinewidth=1, capsize=2, zorder=3)
    ax.axhline(0, color=AXIS, lw=1)
    lo_, hi_ = ax.get_ylim()
    ax.set_ylim(lo_, max(hi_, 0) + 0.28 * (max(hi_, 0) - lo_))
    speed_ticks(ax, x, v, rotate=True)
    ax.set_xlabel("motor speed [mm/s]")
    ax.set_ylabel("change [%]")
    ax.set_title("Change, 95 % CI (faded: CI includes 0)")
    ax.legend(loc="upper right", ncol=2)
    ax.grid(axis="x", visible=False)


def plot_spectra(fig, gs, row, sp, cells, ref_l, arm_l):
    """Spectrum at the loudest speed and the on/off waterfall."""
    import numpy as np
    edges = np.array(sp["edges"])
    fc = np.sqrt(edges[:-1] * edges[1:])
    speeds = sp["speeds"]
    off = np.array([[np.nan if q is None else q for q in r]
                    for r in sp["arms"][ref_l]], dtype=float)
    on = np.array([[np.nan if q is None else q for q in r]
                   for r in sp["arms"][arm_l]], dtype=float)
    # spectrum at the speed with the largest vibration (not the best
    # result)
    offs = [_nan(c["off_um"]) for c in cells]
    k = int(np.nanargmax(offs)) if cells and not all(
        math.isnan(x) for x in offs) else 0
    ax = fig.add_subplot(gs[row, 2])
    ax.plot(fc, off[k], color=OFF_C, lw=1.4, label=ref_l)
    ax.plot(fc, on[k], color=ON_C, lw=1.4, label=arm_l)
    per = sp["period_mm"]
    for i, h in enumerate(sp["harmonics"]):
        f = h * speeds[k] / per
        if fc[0] <= f <= fc[-1]:
            ax.axvline(f, color=AXIS, lw=0.8, ls="--", zorder=0)
            ax.text(f, 1.0, "H%d" % h, transform=ax.get_xaxis_transform(),
                    ha="center", va="bottom", fontsize=7, color=INK2)
    ax.set_xscale("log")
    ax.set_yscale("log")
    ax.set_xlabel("frequency [Hz]")
    ax.set_ylabel("displacement [um]")
    ax.set_title("Spectrum at %g mm/s (largest vibration)" % speeds[k],
                 pad=12)
    ax.legend(loc="lower left")
    # waterfall: change in dB
    ax = fig.add_subplot(gs[row, 3])
    ax.grid(False)
    with np.errstate(divide="ignore", invalid="ignore"):
        db = 20 * np.log10(on / off)
        big = np.fmax(off, on)
        rowmax = np.nanmax(big, axis=1, keepdims=True)
        db[~(big >= 0.03 * rowmax)] = np.nan    # too small to matter
    lim = 10.0
    # #19: rows on a log speed axis, so each harmonic f = h v / P is a
    # straight line on the log/log plot; #27: each row is a band of equal
    # height around its measured speed, nothing drawn between measurements
    sv = np.asarray(speeds, dtype=float)
    mid = np.sqrt(sv[1:] * sv[:-1])
    first = sv[0] ** 2 / mid[0] if len(sv) > 1 else sv[0] / 1.2
    last = sv[-1] ** 2 / mid[-1] if len(sv) > 1 else sv[0] * 1.2
    yedges = np.concatenate([[first], mid, [last]])
    q = float(np.min(sv[1:] / sv[:-1])) ** 0.3 if len(sv) > 1 else 1.1
    dbm = np.ma.masked_invalid(np.clip(db, -lim, lim))
    im = None
    for i, v in enumerate(sv):
        im = ax.pcolormesh(edges, [v / q, v * q], dbm[i:i + 1],
                           cmap=cmap(DIV, "div"), vmin=-lim, vmax=lim,
                           shading="flat")
    vv = np.array([yedges[0], yedges[-1]])
    for i, h in enumerate(sp.get("harmonics", [])):
        ax.plot(h * vv / per, vv, color=INK, lw=0.6, alpha=0.45)
    ax.set_xscale("log")
    ax.set_yscale("log")
    ax.set_xlim(edges[0], edges[-1])
    ax.set_ylim(yedges[0], yedges[-1])
    ax.yaxis.set_minor_locator(matplotlib_ticker().NullLocator())
    speed_ticks(ax, sv, speeds, axis="y")
    ax.set_xlabel("frequency [Hz]")
    ax.set_ylabel("motor speed [mm/s]")
    ax.set_title("On vs off per speed (blue = quieter)")
    cb = fig.colorbar(im, ax=ax, fraction=0.05, pad=0.03,
                      ticks=[-10, -5, 0, 5, 10])
    cb.outline.set_visible(False)
    cb.ax.tick_params(labelsize=7, colors=INK2)
    cb.set_label("dB", color=INK2, fontsize=8)
    for spn in ax.spines.values():
        spn.set_visible(False)


def speed_ticks(ax, ticks, speeds, axis="x", fontsize=None, rotate=False,
                upright=False):
    """Speed labels at the ticks, none overlapping another.

    With more than about ten speeds the labels at the high end of a log
    axis (and under a bar per speed) ran into one unreadable string. All
    labels if they fit (rotate=True: upright when they fit only that way),
    else from the lowest speed every label that keeps its distance from
    the one before, the highest speed always shown. Call it after the
    axis limits are set."""
    import matplotlib
    from matplotlib.font_manager import FontProperties
    ticks = [float(t) for t in ticks]
    labels = ["%g" % q for q in speeds]
    if fontsize is None:
        fontsize = matplotlib.rcParams["%stick.labelsize" % axis]
    fs = (FontProperties(size=fontsize).get_size_in_points()
          * ax.figure.dpi / 72.0)
    xl, yl = ax.get_xlim(), ax.get_ylim()   # finishes autoscaling
    if axis == "x":
        pos = [ax.transData.transform((t, max(yl)))[0] for t in ticks]
    else:
        pos = [ax.transData.transform((max(xl), t))[1] for t in ticks]

    def size(k, up):        # pixels along the axis
        return fs if (up or axis == "y") else 0.62 * fs * len(labels[k])

    def apart(a, b, up):
        return abs(pos[b] - pos[a]) >= (size(a, up) + size(b, up)) / 2 + 0.4 * fs

    def fit(up):
        return all(apart(k, k + 1, up) for k in range(len(pos) - 1))
    up = upright
    keep = list(range(len(pos)))
    if not fit(up):
        if rotate and not up and fit(True):
            up = True
        else:
            up = up or rotate
            keep = []
            for k in range(len(pos)):
                if not keep or apart(keep[-1], k, up):
                    keep.append(k)
            last = len(pos) - 1
            if keep and keep[-1] != last:
                while keep and not apart(keep[-1], last, up):
                    keep.pop()
                keep.append(last)
    getattr(ax, "set_%sticks" % axis)(
        [ticks[k] for k in keep], [labels[k] for k in keep],
        fontsize=fontsize, rotation=90 if (up and axis == "x") else 0)


def matplotlib_ticker():
    import matplotlib.ticker
    return matplotlib.ticker


if __name__ == "__main__":
    sys.exit(main())
