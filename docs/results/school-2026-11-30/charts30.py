#!/usr/bin/env python3
"""The three charts of the 30 Nov school report, from the JSON files the other scripts wrote.
Usage: python3 -I charts30.py <digest 23 .json> <digest 30 .json> <extra30.json> <standin 23 .json> <standin 30 .json> <out folder>
Colours and style as school-2026-11-23/charts23.py (the dataviz reference palette's first categorical slots, blue and
orange, checked with its validator there; grey is context only). One y-scale per panel.
Changelog: 2026-12-03 first version."""
import json, os, sys, statistics as S
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
D23, D30, EX, S23, S30 = (json.load(open(a)) for a in sys.argv[1:6]); OUT = sys.argv[6]
INK, MUTED, GRID, CTX = "#0b0b0b", "#52514e", "#e4e3df", "#d9d8d3"
BLUE, ORANGE = "#2a78d6", "#eb6834"
SURF = "#fcfcfb"
plt.rcParams.update({"font.size": 8.5, "axes.edgecolor": MUTED, "axes.labelcolor": INK, "xtick.color": MUTED, "ytick.color": MUTED,
                     "figure.facecolor": SURF, "axes.facecolor": SURF, "savefig.facecolor": SURF})
def clean(ax, grid="y"):
    for s in ("top", "right"): ax.spines[s].set_visible(False)
    ax.grid(axis=grid, color=GRID, linewidth=0.8, zorder=0); ax.set_axisbelow(True)
def foot(fig, text): fig.text(0.01, 0.008, text, fontsize=7, color=MUTED, wrap=True)

# ------------------------------------------------------------ 1: points asked and credited per run, 23 Nov beside 30 Nov
END23 = {"1210": "two robots; done", "1219": "two robots; done, plate contact", "1233": "not started (naming)", "1237": "two robots; done", "1247": "two robots; every robot out",
         "1405": "two robots; done", "1433": "two robots; done in 1327 s", "1508": "two robots; done", "1519": "two robots; stopped by hand", "1649": "two robots; stopped by hand",
         "1729": "two robots; stopped by hand", "1754": "one robot (AL-E7DC); done", "1813": "one robot; card guard at 92 s", "1823": "not started (card full)", "1825": "not started (card full)",
         "1835": "one robot (AL-EB54); done"}
END30 = {"1424": "AL-E7DC, P40 to P01; done in 709 s", "1441": "AL-EB54, P40 to P01; done in 747 s", "1504": "AL-E7DC, mixed order; stopped by hand at 835 s",
         "1524": "AL-EB54, mixed order; done in 1668 s (planned 1030)", "1613": "AL-EB54, P01 to P40, 30 s stops; every robot out at 847 s"}
def rws(D, END):
    out = []
    for r in D:
        k = r["run"][9:13]; pr = r.get("progress") or {}
        out.append(("%s:%s" % (k[:2], k[2:]), sum(v["asked"] for v in pr.values()), sum(v["credited"] for v in pr.values()), END.get(k, "")))
    return out
fig, axs = plt.subplots(1, 2, figsize=(13.5, 6.0), dpi=110, sharex=True, gridspec_kw={"width_ratios": [1, 1]})
for ax, rows, title in ((axs[0], rws(D23, END23), "23 Nov 2026 (16 starts, two robots in 10)"), (axs[1], rws(D30, END30), "30 Nov 2026 (5 starts, one robot in each)")):
    for i, (lab, a, g, note) in enumerate(rows):
        ax.barh(i, a, height=0.62, color=CTX, zorder=2, label="asked" if i == 0 else None)
        ax.barh(i, g, height=0.34, color=BLUE, zorder=3, label="credited (each stop checked against the camera)" if i == 0 else None)
        ax.text(max(a, 1) + 1, i, ("%d of %d   " % (g, a) if a else "0   ") + note, va="center", fontsize=7.6, color=INK)
    ax.set_yticks(range(len(rows))); ax.set_yticklabels([r[0] for r in rows]); ax.set_ylim(15.6, -0.6)
    ax.set_xlim(0, 100); ax.set_xticks([0, 10, 20, 30, 40]); clean(ax, "x"); ax.set_title(title, loc="left", fontsize=9.5, color=INK)
    ax.set_xlabel("points, all robots of the run together", loc="left")
h, l = axs[0].get_legend_handles_labels(); fig.legend(h, l, loc="upper right", frameon=False, fontsize=8, ncol=2, bbox_to_anchor=(0.99, 0.965))
fig.suptitle("Visit points at the school table, the same code on both days: points asked and points credited, per start", x=0.01, ha="left", fontsize=11, color=INK)
foot(fig, "Measured: stops the run credited (coordinator.jsonl point_confidence), each checked against the camera's position during the stop; lists from each run's VISIT ORDER lines or split.json. "
          "Source: the school Pi's run folders 20261123-* and 20261130-*-visit-robots (digest23.py).")
fig.tight_layout(rect=(0, 0.035, 1, 0.95)); fig.savefig(os.path.join(OUT, "points_23_vs_30.png")); plt.close(fig)

# ------------------------------------------------------------ 2: points credited against run time, with the held stretches
R30 = [r for r in EX["30"] if r.get("drove")]
fig, axs = plt.subplots(len(R30), 1, figsize=(11.5, 8.6), dpi=110, sharex=True, sharey=True)
for ax, r in zip(axs, R30):
    k = r["run"][9:13]
    for j, (a, b) in enumerate(r["hold_spans"]):
        ax.axvspan(a, b, color=ORANGE, alpha=0.28, lw=0, zorder=1, label="robot held (waiting to be checked and let back in)" if j == 0 else None)
    t = [0] + r["credit_t"] + [r["plan_s"]]; n = list(range(len(r["credit_t"]) + 1)) + [len(r["credit_t"])]
    ax.step(t, n, where="post", color=BLUE, lw=2, zorder=3, label="points credited so far")
    ax.plot([r["plan_s"]], [len(r["credit_t"])], "o", color=BLUE, ms=6, zorder=4)
    ax.text(r["plan_s"] + 15, len(r["credit_t"]), "%d of 40" % len(r["credit_t"]), va="center", fontsize=8, color=INK)
    ax.set_title("%s:%s  %s   |   held %d times, %.0f %% of the run" % (k[:2], k[2:], END30[k], len(r["hold_spans"]), r["held_pct"]), loc="left", fontsize=8.6, color=INK)
    ax.set_ylim(0, 44); ax.set_yticks([0, 20, 40]); clean(ax); ax.set_ylabel("points")
axs[-1].set_xlabel("seconds since the plan started", loc="left"); axs[-1].set_xlim(0, 1800)
h, l = axs[2].get_legend_handles_labels(); fig.legend(h, l, loc="upper right", frameon=False, fontsize=8, ncol=2, bbox_to_anchor=(0.99, 0.965))
fig.suptitle("30 Nov 2026: points credited against run time in each run, and when the robot was held", x=0.01, ha="left", fontsize=11, color=INK)
foot(fig, "Measured: each step up is one credited stop (coordinator.jsonl point_confidence); each shaded stretch runs from a robot_out event to the next robot_rejoined (or the run's end). "
          "Source: the five run folders 20261130-*-visit-robots (extra30.py).")
fig.tight_layout(rect=(0, 0.03, 1, 0.94)); fig.savefig(os.path.join(OUT, "progress_and_holds_30.png")); plt.close(fig)

# ------------------------------------------------------------ 3: stop accuracy and re-plan time, both days
def miss(D): return [s["cam_miss"] for R in D for s in R.get("stops", []) if s["credited"] and s["cam_miss"] is not None]
m23, m30 = miss(D23), miss(D30)
fig, axs = plt.subplots(1, 2, figsize=(12.5, 4.9), dpi=110)
ax = axs[0]
bins = [i * 0.5 for i in range(0, 14)]
import numpy as np
h23, _ = np.histogram(m23, bins); h30, _ = np.histogram(m30, bins)
x = np.array(bins[:-1])
ax.bar(x + 0.02, 100.0 * h23 / len(m23), width=0.22, align="edge", color=BLUE, zorder=3, label="23 Nov (%d stops, median %.1f cm)" % (len(m23), S.median(m23)))
ax.bar(x + 0.26, 100.0 * h30 / len(m30), width=0.22, align="edge", color=ORANGE, zorder=3, label="30 Nov (%d stops, median %.1f cm)" % (len(m30), S.median(m30)))
ax.axvline(5.5, color=MUTED, lw=1, ls=(0, (4, 3)), zorder=2); ax.text(5.45, 36, "the run's own limit\nfor a stop, 5.5 cm", ha="right", fontsize=7.6, color=MUTED)
ax.set_xlabel("distance of a credited stop from its point, by the camera (cm; bars are 0.5 cm wide)", loc="left"); ax.set_ylabel("% of that day's credited stops"); clean(ax)
ax.set_ylim(0, 42); ax.legend(frameon=False, loc="upper left", fontsize=8); ax.set_xlim(0, 6.6)
ax.set_title("How far credited stops were from their points", loc="left", fontsize=9.5, color=INK)
ax = axs[1]
r23 = [p for p in S23["replans"] if p[0] is not None]; r30 = [p for p in S30["replans"] if p[0] is not None]
ax.scatter([p[0] for p in r23], [p[1] for p in r23], s=34, color=BLUE, edgecolor=SURF, linewidth=1.0, zorder=3, label="23 Nov (%d re-plans, mostly two robots)" % len(r23))
ax.scatter([p[0] for p in r30], [p[1] for p in r30], s=34, marker="s", color=ORANGE, edgecolor=SURF, linewidth=1.0, zorder=4, label="30 Nov (%d re-plans, one robot)" % len(r30))
ax.axhline(2.0, color=MUTED, lw=1, ls=(0, (4, 3)), zorder=2); ax.text(40, 2.5, "the planner's own budget, 2 s", ha="right", fontsize=7.6, color=MUTED)
ax.set_xlabel("points in the re-plan", loc="left"); ax.set_ylabel("seconds to work out the re-plan on the Pi"); ax.set_ylim(0, 42); ax.set_xlim(-1, 41); clean(ax)
ax.legend(frameon=False, loc="upper left", fontsize=8); ax.set_title("How long each re-plan took", loc="left", fontsize=9.5, color=INK)
fig.suptitle("Stop accuracy and re-plan time at the school table, 23 and 30 Nov 2026 (same code, e23c)", x=0.01, ha="left", fontsize=11, color=INK)
foot(fig, "Measured. Left: the camera's median position during each credited stop against the point's typed place (digest23.py). Right: every re-plan's time and the points it planned "
          "(coordinator.jsonl replan events; standin.py). Source: the run folders 20261123-* and 20261130-*-visit-robots.")
fig.tight_layout(rect=(0, 0.04, 1, 0.94)); fig.savefig(os.path.join(OUT, "stops_and_replans_23_30.png")); plt.close(fig)
print("charts written to", OUT)
