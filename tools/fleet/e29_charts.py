#!/usr/bin/env python3
"""e29: the before / after charts from e29_pass_bench.py's JSON (simulator only).

    python3 tools/fleet/e29_charts.py BEFORE.json AFTER.json OUT_DIR [--table before-*.json -- after-*.json]

  e29-pass-time-cdf.png      every planner pass's length on the Pi (scaled), before and after, as a share of passes
  e29-driving-over-time.png  the share of robot-time spent driving in each 10 s, before and after

Version / changelog:
  e29-charts-2026-12-10a  first version.
"""
import json
import os
import sys

VERSION = "e29-charts-2026-12-10a"
BLUE, ORANGE, INK, INK2, GRID = "#257de0", "#f47230", "#1f1f1f", "#6b6b6b", "#e6e6e6"


def _style(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(INK2)
    ax.tick_params(colors=INK2, labelsize=8)
    ax.grid(True, color=GRID, linewidth=0.6)
    ax.set_axisbelow(True)


def charts(before, after, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    b, a = json.load(open(before)), json.load(open(after))
    os.makedirs(out, exist_ok=True)
    src = "Source: e29_pass_bench.py, hard simulator (measured profile), 3 robots, %s min, seed %s, Pi factor %.1f" % (
        a["minutes"], a.get("seed", "?"), a["pi_factor"])
    # 1: pass length CDF
    fig, ax = plt.subplots(figsize=(6.4, 4.0), dpi=150)
    for d, col, lab in ((b, ORANGE, "before (main, e28)"), (a, BLUE, "after (e29)")):
        v = sorted(w for _, w in d["pass_list"][20:])
        ys = [100.0 * (i + 1) / len(v) for i in range(len(v))]
        ax.step(v, ys, where="post", color=col, linewidth=2, label="%s: median %.2f s, 95%% %.2f s" % (
            lab, d["pass_med_s"], d["pass_p95_s"]))
    ax.axvline(1.0, color=INK2, linewidth=1, linestyle="--")
    ax.text(1.05, 4, "gate 1.0 s", color=INK2, fontsize=8)
    ax.set_xscale("log")
    ax.set_xlabel("planner pass length on the Pi (s, log scale)", color=INK, fontsize=9)
    ax.set_ylabel("share of passes this short or shorter (%)", color=INK, fontsize=9)
    ax.set_title("Planner pass length, before and after e29", color=INK, fontsize=11, loc="left")
    ax.legend(frameon=False, fontsize=8, loc="upper left")
    _style(ax)
    fig.text(0.01, 0.01, src, fontsize=6.5, color=INK2)
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    p1 = os.path.join(out, "e29-pass-time-cdf.png")
    fig.savefig(p1)
    plt.close(fig)
    # 2: driving share over time
    fig, ax = plt.subplots(figsize=(6.4, 3.6), dpi=150)
    for d, col, lab in ((b, ORANGE, "before (main, e28): %.0f %% driving" % d_pct(b)),
                        (a, BLUE, "after (e29): %.0f %% driving" % d_pct(a))):
        s = d.get("moving_series") or []
        xs = [q[0] / 60.0 for q in s if q[2]]
        ys = [100.0 * q[1] / q[2] for q in s if q[2]]
        ax.plot(xs, ys, color=col, linewidth=1.6, label=lab)
    ax.axhline(60.0, color=INK2, linewidth=1, linestyle="--")
    ax.text(0.1, 62, "target 60 %", color=INK2, fontsize=8)
    ax.set_ylim(0, 100)
    ax.set_xlabel("simulated minutes", color=INK, fontsize=9)
    ax.set_ylabel("robot-time driving, each 10 s (%)", color=INK, fontsize=9)
    ax.set_title("Share of time the robots were driving, before and after e29", color=INK, fontsize=11, loc="left")
    ax.legend(frameon=False, fontsize=8, loc="lower right")
    _style(ax)
    fig.text(0.01, 0.01, src + "; driving = the body moving over 0.3 cm/s", fontsize=6.5, color=INK2)
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    p2 = os.path.join(out, "e29-driving-over-time.png")
    fig.savefig(p2)
    plt.close(fig)
    return p1, p2


def d_pct(d):
    return d["driving_pct"]


def text_png(text, path, title):
    """A terminal-style picture of some text (the gate's output)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    lines = text.rstrip("\n").split("\n")
    fig = plt.figure(figsize=(7.5, 0.28 * len(lines) + 0.6), dpi=150)
    fig.patch.set_facecolor("#111111")
    fig.text(0.02, 0.97, title, color="#9c9c9c", fontsize=8, family="monospace", va="top")
    for i, ln in enumerate(lines):
        fig.text(0.02, 0.97 - (i + 1.3) / (len(lines) + 2.0), ln, color="#efefef", fontsize=8, family="monospace",
                 va="top")
    fig.savefig(path, facecolor=fig.get_facecolor())
    plt.close(fig)
    return path


if __name__ == "__main__":
    print(charts(sys.argv[1], sys.argv[2], sys.argv[3]))
