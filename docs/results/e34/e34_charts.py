#!/usr/bin/env python3
"""e34 charts for the build report and docs/screenshots/2026-12-14/. Each chart says what is measured and where the
data comes from. Changelog: e34-charts-2026-12-14a first version."""
import glob
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt   # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))
OUT = os.path.join(REPO, "docs", "screenshots", "2026-12-14")
NEW, OLD, INK, INK2 = "#257de0", "#f47230", "#191919", "#666666"


def style(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.spines["left"].set_color("#bbbbbb")
    ax.spines["bottom"].set_color("#bbbbbb")
    ax.tick_params(colors=INK2)
    ax.grid(axis="x", color="#eeeeee")
    ax.set_axisbelow(True)


def replay():
    from matplotlib.patches import Patch
    r = json.load(open(os.path.join(HERE, "offplan_replay.json")))
    hours = r["minutes"] / 60.0
    removed = {"off-plan halt": 0, "unsure near an edge / its hold": 0}
    for x in r["rows"]:
        if x.get("pause") is not None and x["verdict"] == "steer":
            removed["off-plan halt" if x["kind"] == "off plan" else "unsure near an edge / its hold"] += 1
    halts = [("off-plan halts", r["offplan_halts_per_h"], r["e34_halts_per_h"]),
             ("'unsure near an edge' halts", r["unsure_halts"] / hours,
              (r["unsure_halts"] - r["unsure_steer"]) / hours)]
    pauses = [(k, v / hours, (v - removed.get(k, 0)) / hours)
              for k, v in sorted(r["pause_causes"].items(), key=lambda q: -q[1])]
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.6), gridspec_kw=dict(width_ratios=[1, 1.5]))
    for ax, rows, xl in ((axs[0], halts, "halts per hour of roaming"),
                         (axs[1], pauses, "pauses per hour (speed under 0.3 cm/s for 0.15-2 s)")):
        ys = list(range(len(rows)))[::-1]
        top = max(a for _, a, _ in rows)
        for y, (k, a, b) in zip(ys, rows):
            ax.barh(y + 0.19, a, height=0.36, color=OLD)
            ax.barh(y - 0.19, b, height=0.36, color=NEW)
            ax.text(a + top * 0.01, y + 0.19, "%.1f" % a, va="center", fontsize=8, color=INK)
            ax.text(b + top * 0.01, y - 0.19, "%.1f" % b, va="center", fontsize=8, color=INK)
        ax.set_yticks(ys)
        ax.set_yticklabels([k for k, _, _ in rows], fontsize=9, color=INK)
        ax.set_xlabel(xl, color=INK2)
        ax.set_xlim(0, top * 1.15)
        style(ax)
    axs[1].set_title("pauses, by what came just before", fontsize=9, color=INK, loc="left")
    axs[0].set_title("halts", fontsize=9, color=INK, loc="left")
    axs[1].legend(handles=[Patch(color=OLD, label="as run (the e33 rule)"),
                           Patch(color=NEW, label="e34's steer rule, replayed")], frameon=False, loc="lower right",
                  fontsize=9)
    fig.suptitle("Off-plan halts and the pauses they cause. Source: the 11 Dec 19:05 run, Right alone, its first 67.6 "
                 "min (events.csv, raw.csv); docs/results/e34/offplan_replay.py", fontsize=9, color=INK, x=0.01,
                 ha="left")
    fig.text(0.01, 0.015, "Replayed on the real log, e34's rule halts 4 of the 155 off-plan stops and 1 of 12 'unsure' "
             "stops; the pauses those caused nearly vanish, but most pauses had other causes.", fontsize=9, color=INK)
    fig.tight_layout(rect=(0, 0.05, 1, 0.94))
    p = os.path.join(OUT, "e34-feature-chart-offplan-replay.png")
    fig.savefig(p, dpi=120)
    print(p)


def gates(sets):
    """sets: [(label, dir, old_tag, new_tag)] -> per-seed driving share and pass p95 for both configs."""
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.4))
    for j, (label, d, ot, nt) in enumerate(sets):
        for tag, col, dy in ((ot, OLD, 0.15), (nt, NEW, -0.15)):
            fs = sorted(glob.glob(os.path.join(d, tag + "-*.json")))
            xs = [json.load(open(f)) for f in fs]
            y = len(sets) - 1 - j + dy
            axs[0].scatter([x["moving_pct"] for x in xs], [y] * len(xs), s=40, color=col, edgecolor="white", lw=1.5,
                           zorder=3)
            axs[1].scatter([x["pass_p95_s"] for x in xs], [y] * len(xs), s=40, color=col, edgecolor="white", lw=1.5,
                           zorder=3)
            fl = sum(x["falls"] for x in xs)
            axs[0].text(101, y, "%d fall%s" % (fl, "" if fl == 1 else "s"), fontsize=8, va="center", color=INK)
    for ax in axs:
        ax.set_yticks(range(len(sets)))
        ax.set_yticklabels([s[0] for s in sets][::-1], fontsize=9, color=INK)
        style(ax)
    axs[1].set_yticklabels([])
    axs[0].set_xlim(0, 112)
    axs[0].set_xlabel("share of time driving, % (one dot = one 20-min seed)", color=INK2)
    axs[1].set_xscale("log")
    axs[1].axvline(1.0, color="#999999", lw=1, ls="--")
    axs[1].text(1.03, len(sets) - 0.6, "1.0 s gate", fontsize=8, color=INK2)
    axs[1].set_xlabel("planner pass, 95th percentile, s (log scale)", color=INK2)
    from matplotlib.lines import Line2D
    axs[0].legend(handles=[Line2D([], [], marker="o", ls="", color=OLD, label="e33's way (e34 code, e34 switches off)"),
                           Line2D([], [], marker="o", ls="", color=NEW, label="e34")], frameon=False, fontsize=8,
                  loc="upper left", bbox_to_anchor=(0.0, -0.17), ncol=2)
    fig.suptitle("Bench gates, 20 simulated minutes each, every real fault on. Source: coord_bench.py (docs/results/"
                 "e34/gates); Pi = pass timed x50, laptop = x1", fontsize=9, color=INK, x=0.01, ha="left")
    fig.text(0.01, 0.01, "At home e34 drives about as much as e33's way; on the 8 x 8 ft table six robots drive about 70 % "
             "of the time at laptop speed, but on the Pi the pass is far over the 1 s gate.", fontsize=9, color=INK)
    fig.tight_layout(rect=(0, 0.06, 1, 0.94))
    p = os.path.join(OUT, "e34-feature-chart-gates.png")
    fig.savefig(p, dpi=120)
    print(p)


if __name__ == "__main__":
    replay()
    if len(sys.argv) > 1:
        gates(json.loads(sys.argv[1]))
