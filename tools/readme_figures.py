#!/usr/bin/env python3
"""Regenerate the README figures in docs/img/ (dark and light PNG).

  readme_figures.py results verify-*.json --label "line 1 | line 2" [--out docs/img]
      off/on motor-vibration graph from a verification report (schema 2 or 3)
  readme_figures.py sound result.json --label "..." [--out docs/img]
      off/on loudness graph from an audio_ab.py result
  readme_figures.py how-it-works [--out docs/img]
      four-panel schematic infographic

Needs matplotlib (and numpy). Runs on any computer, never talks to the printer.
"""
import argparse, json, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import FixedLocator, NullLocator
from matplotlib.patches import FancyArrowPatch, Rectangle, FancyBboxPatch

# Same palette as the web panel: orange = correction off, blue = on.
PAL = {
    "dark": dict(bg="#121212", card="#1e1e1e", ink="#efefef", ink2="#9c9c9c", grid="#2a2a2a", axis="#474747",
                 off="#e76624", on="#338ced", good="#53c556", neutral="#8a8a8a", frame="#3a3a3a", fill=0.16),
    "light": dict(bg="#ffffff", card="#f6f6f4", ink="#191919", ink2="#666666", grid="#ececec", axis="#c2c2c2",
                  off="#d9581a", on="#257de0", good="#1f8a2e", neutral="#7a7a7a", frame="#d0d0d0", fill=0.10),
}
plt.rcParams.update({"font.family": "DejaVu Sans"})


def results(d, out, label, titles=None):
    summ = d["summary"] if "summary" in d else d["by_arm"][d["arms"][1]]
    steppers = [n for n in summ if "disp_harm" in summ[n]][:2]
    names = list(zip(steppers, titles or steppers))
    ymax = max(c["off_um"] for n, _ in names for c in summ[n]["disp_harm"]["cells"]) * 1.08
    for mode, P in PAL.items():
        fig = plt.figure(figsize=(17.6, 6.9), dpi=100, facecolor=P["bg"])
        for i, (n, title) in enumerate(names):
            m = summ[n]["disp_harm"]; t = m["total"]; cells = m["cells"]
            v = [c["speed"] for c in cells]; off = [c["off_um"] for c in cells]; on = [c["on_um"] for c in cells]
            ax = fig.add_axes([0.05 + i * 0.49, 0.20, 0.43, 0.50], facecolor=P["bg"])
            ax.fill_between(v, on, off, color=P["on"], alpha=P["fill"], lw=0)
            ax.plot(v, off, "-o", color=P["off"], lw=2.6, ms=7, mec=P["bg"], mew=1.5, zorder=3)
            ax.plot(v, on, "-o", color=P["on"], lw=2.6, ms=7, mec=P["bg"], mew=1.5, zorder=3)
            ax.set_xscale("log"); ax.xaxis.set_major_locator(FixedLocator(v)); ax.xaxis.set_minor_locator(NullLocator())
            ax.set_xticklabels(["%g" % x for x in v]); ax.set_xlim(v[0] / 1.08, v[-1] * 1.25); ax.set_ylim(0, ymax)
            for s in ("top", "right"): ax.spines[s].set_visible(False)
            for s in ("left", "bottom"): ax.spines[s].set_color(P["axis"])
            ax.tick_params(colors=P["ink2"], labelsize=13, length=0, pad=6)
            ax.grid(axis="y", color=P["grid"], lw=1); ax.set_axisbelow(True)
            ax.set_xlabel("motor speed [mm/s]", color=P["ink2"], fontsize=13)
            ax.set_ylabel("motor vibration [µm]", color=P["ink2"], fontsize=13)
            # direct labels at the right end
            kmax = off.index(max(off))
            ax.annotate("correction off", (v[kmax], off[kmax]), xytext=(12, 2), textcoords="offset points", color=P["off"], fontsize=14, fontweight="bold", va="center")
            ax.annotate("correction on", (v[3], on[3]), xytext=(0, 16), textcoords="offset points", ha="center", color=P["on"], fontsize=14, fontweight="bold")
            w = m.get("worst")
            if w:
                k = v.index(w["speed"])
                ax.annotate(("weakest: %+.0f %% at %g mm/s" % (100 * w["change"], w["speed"])).replace("-", "−"),
                            (v[k], off[k]), xytext=(0, 58), textcoords="offset points", ha="center", color=P["ink2"], fontsize=12, zorder=5,
                            bbox=dict(boxstyle="round,pad=0.25", fc=P["bg"], ec="none"),
                            arrowprops=dict(arrowstyle="-", color=P["axis"], lw=1))
            x0 = 0.05 + i * 0.49
            fig.text(x0, 0.90, title, color=P["ink"], fontsize=17, fontweight="bold")
            fig.text(x0, 0.775, ("%+.0f %%" % (100 * t["change"])).replace("-", "−"), color=P["good"], fontsize=40, fontweight="bold")
            fig.text(x0 + 0.13, 0.80, "motor vibration removed, averaged over %g–%g mm/s\n95 %% CI %s … %s · all vibration ≥20 Hz %s" % (
                v[0], v[-1], ("%+.0f %%" % (100 * t["ci"][0])).replace("-", "−"), ("%+.0f %%" % (100 * t["ci"][1])).replace("-", "−"),
                ("%+.0f %%" % (100 * summ[n]["disp_band"]["total"]["change"])).replace("-", "−")), color=P["ink2"], fontsize=13, va="center", linespacing=1.5)
        fig.text(0.05, 0.03, label.replace(" | ", "\n"), color=P["ink2"], fontsize=12, linespacing=1.5)
        fig.savefig("%s-%s.png" % (out, mode), facecolor=P["bg"], dpi=100)
        plt.close(fig)


def sound(d, out, label):
    """Loudness over the room noise per speed, from an audio_ab.py result."""
    noise = d["noise_la"]

    def m(x):
        return ("%+.1f" % x).replace("-", "−")

    for mode, P in PAL.items():
        fig = plt.figure(figsize=(17.6, 6.9), dpi=100, facecolor=P["bg"])
        for i, a in enumerate("XY"):
            rs = sorted((r for r in d["rows"] if r["axis"] == a), key=lambda r: r["speed"])
            v = [r["speed"] for r in rs]; off = [r["la_off"] - noise for r in rs]; on = [r["la_on"] - noise for r in rs]
            x0 = 0.05 + i * 0.49
            ax = fig.add_axes([x0, 0.20, 0.43, 0.50], facecolor=P["bg"])
            ax.fill_between(v, on, off, color=P["on"], alpha=P["fill"], lw=0)
            for y, c in ((off, P["off"]), (on, P["on"])):
                ax.plot(v, y, "-o", color=c, lw=2.6, ms=7, mec=P["bg"], mew=1.5, zorder=3)
            ax.axhline(0, color=P["ink2"], lw=1.2, ls=(0, (5, 4)), zorder=1)
            ax.text(v[-1] * 1.17, -0.35, "room noise", color=P["ink2"], fontsize=12, ha="right", va="top")
            best = min(rs, key=lambda r: r["d_la"])
            for x, o, r in zip(v, off, rs):
                sure = abs(r["d_la"]) > r["d_la_ci"]
                ax.annotate(m(r["d_la"]) + ("" if sure else "*"), (x, o), xytext=(0, 13), textcoords="offset points", ha="center",
                            color=P["ink"] if sure else P["ink2"], fontsize=13, fontweight="bold" if r is best else "normal",
                            bbox=dict(boxstyle="round,pad=0.15", fc=P["bg"], ec="none"), zorder=4)
            k = v.index(150.0)
            ax.annotate("off", (v[k], off[k]), xytext=(13, 0), textcoords="offset points", color=P["off"], fontsize=14, fontweight="bold", va="center")
            ax.annotate("on", (v[k], on[k]), xytext=(13, 0), textcoords="offset points", color=P["on"], fontsize=14, fontweight="bold", va="center")
            ax.set_xscale("log"); ax.xaxis.set_major_locator(FixedLocator(v)); ax.xaxis.set_minor_locator(NullLocator())
            ax.set_xticklabels(["%g" % x for x in v]); ax.set_xlim(v[0] / 1.12, v[-1] * 1.18); ax.set_ylim(-2, 18)
            ax.set_yticks([0, 5, 10, 15])
            for s in ("top", "right"): ax.spines[s].set_visible(False)
            for s in ("left", "bottom"): ax.spines[s].set_color(P["axis"])
            ax.tick_params(colors=P["ink2"], labelsize=13, length=0, pad=6)
            ax.grid(axis="y", color=P["grid"], lw=1); ax.set_axisbelow(True)
            ax.set_xlabel("toolhead speed [mm/s]", color=P["ink2"], fontsize=13)
            ax.set_ylabel("loudness [dB(A) over the room]", color=P["ink2"], fontsize=13)
            fig.text(x0, 0.90, "%s moves" % a, color=P["ink"], fontsize=17, fontweight="bold")
            t = fig.text(x0, 0.775, "%s dB(A)" % m(best["d_la"]), color=P["good"], fontsize=40, fontweight="bold")
            fig.canvas.draw(); w = t.get_window_extent().x1 / fig.bbox.width
            fig.text(w + 0.015, 0.80, "at %g mm/s, the largest change\n95 %% CI ±%.1f dB" % (best["speed"], best["d_la_ci"]), color=P["ink2"], fontsize=13, va="center", linespacing=1.5)
        fig.text(0.05, 0.03, label + "\n"
                 "calibrated measurement microphone · 4 randomised ON/OFF pairs per speed · idle moves, not a print · numbers: change in dB(A), * not significant",
                 color=P["ink2"], fontsize=12, linespacing=1.5)
        fig.savefig("%s-%s.png" % (out, mode), facecolor=P["bg"], dpi=100); plt.close(fig)


def how_it_works(out):
    TITLES = ["1  The motor is not perfect", "2  It shakes the toolhead", "3  Measure it", "4  Cancel it with step timing"]
    CAPS = ["The rotor runs a little ahead or behind,\nrepeating every electrical cycle (4 full steps).",
            "Its harmonics are vibration at f = h·v / P;\nnear a frame resonance: one cause of VFA.",
            "One motor at a time, 20–280 mm/s,\nwith the printer's own accelerometer.",
            "The plugin shifts when each STEP pulse\nlands. Nothing is flashed."]
    for mode, P in PAL.items():
        fig = plt.figure(figsize=(17.6, 5.6), dpi=100, facecolor=P["bg"])
        for i in range(4):
            x0 = 0.012 + i * 0.247
            fig.patches.append(FancyBboxPatch((x0, 0.11), 0.232, 0.86, boxstyle="round,pad=0,rounding_size=0.012",
                                              transform=fig.transFigure, fc=P["card"], ec="none", zorder=-5))
            fig.text(x0 + 0.014, 0.895, TITLES[i], color=P["ink"], fontsize=15, fontweight="bold")
            fig.text(x0 + 0.014, 0.17, CAPS[i], color=P["ink2"], fontsize=11.5, linespacing=1.45, va="bottom")
            ax = fig.add_axes([x0 + 0.014, 0.33, 0.204, 0.52]); ax.set_facecolor("none"); ax.axis("off"); ax.set_zorder(3)
            if i < 3 and True:
                fig.patches.append(FancyArrowPatch((x0 + 0.229, 0.58), (x0 + 0.25, 0.58), transform=fig.transFigure,
                                   arrowstyle="-|>", mutation_scale=16, color=P["ink2"], lw=1.6, zorder=5))
            if i == 0:
                th = np.linspace(0, 2, 400)          # two electrical cycles
                err = 0.10 * np.sin(2 * np.pi * th) + 0.06 * np.sin(4 * np.pi * th + 1) + 0.03 * np.sin(8 * np.pi * th + 0.4)
                ax.plot(th, th, color=P["neutral"], lw=2, ls="--")
                ax.plot(th, th + err, color=P["off"], lw=2.6)
                ax.text(1.5, 1.08, "commanded", color=P["neutral"], fontsize=11, ha="center", rotation=31)
                ax.text(0.55, 0.95, "actual", color=P["off"], fontsize=11, fontweight="bold", ha="center", rotation=36)
                for k in range(9):
                    ax.plot([k / 4, k / 4], [-0.42, -0.36], color=P["ink2"], lw=1.2)
                ax.text(1, -0.55, "rotor angle → (full steps)", color=P["ink2"], fontsize=10, ha="center")
                ax.set_xlim(-0.05, 2.05); ax.set_ylim(-0.62, 2.15)
            elif i == 1:
                f = np.linspace(10, 200, 500)
                res = 1 / np.sqrt((1 - (f / 55) ** 2) ** 2 + (2 * 0.12 * f / 55) ** 2)
                ax.fill_between(f, 0, res, color=P["neutral"], alpha=0.18, lw=0)
                ax.plot(f, res, color=P["neutral"], lw=1.6)
                ax.text(70, 3.6, "frame resonance", color=P["neutral"], fontsize=11)
                for h, a in ((1, 3.9), (2, 1.0), (4, 0.45)):
                    fh = h * 50 / 1.0
                    ax.plot([fh, fh], [0, a], color=P["off"], lw=4, solid_capstyle="butt")
                    ax.text(fh - 4 if h == 1 else fh, a + 0.18 if h > 1 else a - 0.3, "H%d" % h, color=P["off"], fontsize=11, fontweight="bold", ha="right" if h == 1 else "center")
                ax.plot([10, 200], [0, 0], color=P["ink2"], lw=1.2)
                ax.text(105, -0.55, "frequency →", color=P["ink2"], fontsize=10, ha="center")
                ax.set_xlim(5, 205); ax.set_ylim(-0.8, 4.8)
            elif i == 2:
                ax.add_patch(Rectangle((0, 0), 10, 10, fill=False, ec=P["ink2"], lw=1.6))
                ax.add_patch(Rectangle((0.3, 0.3), 9.4, 9.4, fill=False, ec=P["frame"], lw=1, ls=":"))
                ax.annotate("", xy=(7.6, 7.6), xytext=(2.4, 2.4), arrowprops=dict(arrowstyle="<|-|>", color=P["on"], lw=2.4, mutation_scale=16))
                ax.add_patch(Rectangle((4.4, 4.4), 1.2, 1.2, fc=P["ink"], ec="none"))
                ax.text(5.9, 4.0, "accelerometer", color=P["ink"], fontsize=10, va="top")
                ax.text(0, 10.6, "one motor's stroke (CoreXY: diagonal)", color=P["ink2"], fontsize=10, ha="left")
                hs = [("H1", 0.8), ("H2", 0.5), ("H4", 0.3), ("H8", 0.12)]
                for k, (lbl, v) in enumerate(hs):
                    ax.add_patch(Rectangle((11.6 + k * 1.15, 0), 0.8, v * 8, fc=P["off"], ec="none"))
                    ax.text(12.0 + k * 1.15, -0.8, lbl, color=P["ink2"], fontsize=10, ha="center")
                ax.set_xlim(-0.3, 16.5); ax.set_ylim(-1.5, 11.5); ax.set_aspect("equal")
            else:
                n = 14
                stock = np.arange(n)
                shift = 0.22 * np.sin(2 * np.pi * stock / 7 + 0.5)
                for k in range(n):
                    ax.plot([stock[k], stock[k]], [2.2, 3.0], color=P["neutral"], lw=2)
                    ax.plot([stock[k] + shift[k], stock[k] + shift[k]], [0.6, 1.4], color=P["on"], lw=2)
                ax.text(-0.6, 3.35, "stock STEP pulses", color=P["neutral"], fontsize=10.5)
                ax.text(-0.6, 1.75, "corrected (shifts exaggerated)", color=P["on"], fontsize=10.5, fontweight="bold")
                xs = np.linspace(-0.5, n - 0.5, 300)
                ax.plot(xs, -0.5 + 0 * xs, color=P["on"], lw=2.6)
                ax.text(n / 2 - 0.5, -1.15, "smooth motion", color=P["on"], fontsize=10.5, ha="center")
                ax.set_xlim(-0.8, n); ax.set_ylim(-1.6, 3.9)
        fig.text(0.5, 0.035, "Schematic, not to scale: the real errors are a few µm. P = 0.8 mm of belt per electrical cycle for a 1.8° motor with 40 mm rotation distance.",
                 color=P["ink2"], fontsize=11, ha="center")
        fig.savefig("%s-%s.png" % (out, mode), facecolor=P["bg"])
        plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    a = sub.add_parser("results", help="off/on graph from a verify-*.json")
    a.add_argument("report")
    a.add_argument("--label", default="", help="footer text, ' | ' starts a new line")
    a.add_argument("--titles", nargs="+", help="panel titles, one per motor (default: stepper names)")
    a.add_argument("--out", default="docs/img")
    c = sub.add_parser("sound", help="off/on loudness graph from an audio_ab.py result.json")
    c.add_argument("report")
    c.add_argument("--label", default="", help="first footer line: printer, plugin version, date")
    c.add_argument("--out", default="docs/img")
    b = sub.add_parser("how-it-works", help="schematic infographic")
    b.add_argument("--out", default="docs/img")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    if args.cmd == "results":
        with open(args.report) as f:
            results(json.load(f), os.path.join(args.out, "results"), args.label, args.titles)
    elif args.cmd == "sound":
        with open(args.report) as f:
            sound(json.load(f), os.path.join(args.out, "sound"), args.label)
    else:
        how_it_works(os.path.join(args.out, "how-it-works"))


if __name__ == "__main__":
    main()
