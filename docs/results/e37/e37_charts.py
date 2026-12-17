#!/usr/bin/env python3
"""e37 charts for docs/screenshots/2026-12-17 (python3 docs/results/e37/e37_charts.py). Reads the gate JSONs
(docs/results/e37/gates) and the two real-run classifications (docs/results/e37/real-*.json).
Changelog: e37-charts-2026-12-17a first version."""
import collections, glob, json, os, statistics as st
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
R = os.path.join(REPO, "docs", "results", "e37")
OUT = os.path.join(REPO, "docs", "screenshots", "2026-12-17")
os.makedirs(OUT, exist_ok=True)
BLUE, ORANGE, AQUA, INK, INK2, GRID = "#257de0", "#f47230", "#00b894", "#191919", "#666666", "#e4e4e4"
plt.rcParams.update({"font.size": 9, "axes.edgecolor": GRID, "axes.labelcolor": INK2, "xtick.color": INK2,
                     "ytick.color": INK2, "text.color": INK, "axes.spines.top": False, "axes.spines.right": False})


def load(tag, site, n):
    return [json.load(open(f)) for f in sorted(glob.glob(os.path.join(R, "gates", "%s-%s-r%d-s*.json" % (tag, site, n))))]


def per_h(runs):
    cz, rh = collections.Counter(), 0.0
    for o in runs:
        cz.update(o["causes"])
        rh += o["robot_h"]
    return {k: v / rh for k, v in cz.items()}, rh


def note(fig, text):
    fig.text(0.01, 0.012, text, ha="left", fontsize=8, color=INK2, wrap=True)


SHORT = [("waits for another robot", "waits for another robot"), ("no curve fits: edge", "no piece fits (edge rule)"),
         ("heading check", "heading check / re-set"), ("lost / camera", "lost / waits for a camera fix"),
         ("off-plan", "off-plan halt"), ("no wheel rows", "gap in the robot's reports"),
         ("identity", "identity check"), ("self-rescue", "self-rescue / creep"), ("front stop", "front stop / reflex"),
         ("piece late", "piece ran out (next one late)"), ("edge-uncertainty", "unsure near an edge")]


def short(c):
    for k, v in SHORT:
        if c.startswith(k):
            return v
    return "other"


# 1. stops per robot-hour by cause: simulator before / after (3 robots) and the real 10 Dec run
b3, a3 = load("before", "home", 3), load("after", "home", 3)
real = json.load(open(os.path.join(R, "real-20261210-205757-freeroam.json")))
series = []
for name, runs, col in (("simulator, before e37 (%d runs)" % len(b3), b3, BLUE), ("simulator, e37 (%d runs)" % len(a3), a3, ORANGE),
                        ("real home run 10 Dec 20:57 (e30 code)", [real], AQUA)):
    d, rh = per_h(runs)
    f = collections.Counter()
    for k, v in d.items():
        f[short(k)] += v
    series.append((name, f, col))
order = [k for k, _ in sorted(series[0][1].items(), key=lambda q: -q[1]) if k != "other"] + ["other"]
fig, ax = plt.subplots(figsize=(9.2, 6.2))
h = 0.26
for i, (name, f, col) in enumerate(series):
    ys = np.arange(len(order)) + (i - 1) * (h + 0.02)
    ax.barh(ys, [f.get(k, 0.0) for k in order], height=h, color=col, label=name)
    for y, k in zip(ys, order):
        ax.text(f.get(k, 0.0) + 1.0, y, "%.0f" % f.get(k, 0.0), va="center", fontsize=7, color=INK2)
ax.set_yticks(np.arange(len(order)))
ax.set_yticklabels(order)
ax.invert_yaxis()
ax.set_xlabel("stops per robot-hour (a stop: 0.5 s or more with wheels under 1 cm/s and 4 deg/s)")
ax.xaxis.grid(True, color=GRID)
ax.set_axisbelow(True)
ax.set_title("Why three robots stop: stops per robot-hour by cause", loc="left", fontsize=11)
ax.legend(frameon=False, loc="lower right")
fig.subplots_adjust(left=0.27, bottom=0.16, top=0.93, right=0.97)
note(fig, "Measured: stops in each robot's own wheel readings, each given a cause from the controller's log. Source: "
     "docs/results/e37/gates (simulator, home board,\n3 robots, 20 min a run) and docs/results/e37/real-20261210-205757-freeroam.json. "
     "Robots waiting for each other and pieces refused near an edge are the largest groups.")
fig.savefig(os.path.join(OUT, "e37-stops-by-cause-3-robots.png"), dpi=140)
plt.close(fig)

# 2. every robot of every run: driving share, stops per hour, median unbroken drive
groups = []
for n, site in ((1, "home"), (2, "home"), (3, "home"), (6, "table8")):
    for tag in ("before", "after"):
        runs = load(tag, site, n)
        if runs:
            groups.append(("%d\n%s" % (n, "before" if tag == "before" else "e37"), tag,
                           [v for o in runs for v in o["robots"].values()]))
fig, axs = plt.subplots(1, 3, figsize=(13.5, 5.0))
for ax, (key, lab, log) in zip(axs, (("driving_pct", "time driving (%)", False), ("stops_per_h", "stops per hour", False),
                                     ("median_drive_s", "median unbroken drive (s, log scale)", True))):
    for i, (name, tag, per) in enumerate(groups):
        ys = [max(v[key], 0.5) if log else v[key] for v in per]
        xs = i + np.linspace(-0.22, 0.22, len(ys)) if len(ys) > 1 else [i]
        col = BLUE if tag == "before" else ORANGE
        ax.scatter(xs, sorted(ys), s=22, color=col, edgecolor="white", linewidth=0.8, zorder=3)
        m = st.median(ys)
        ax.plot([i - 0.32, i + 0.32], [m, m], color=INK, lw=1.6, zorder=4)
        ax.text(i + 0.36, m, "%.0f" % m if m >= 10 else "%.1f" % m, fontsize=7.5, color=INK, va="center", ha="left")
    ax.set_xticks(range(len(groups)))
    ax.set_xticklabels([g[0] for g in groups], fontsize=8)
    ax.set_xlabel("robots in the run (6: the 8 x 8 ft table)")
    ax.set_xlim(-0.6, len(groups) - 0.2)
    ax.set_title(lab, loc="left", fontsize=10)
    ax.yaxis.grid(True, color=GRID)
    ax.set_axisbelow(True)
    if log:
        ax.set_yscale("log")
        ax.set_yticks([2, 3, 5, 10, 20])
        ax.set_yticklabels(["2", "3", "5", "10", "20"])
        ax.minorticks_off()
axs[0].scatter([], [], s=22, color=BLUE, label="before e37")
axs[0].scatter([], [], s=22, color=ORANGE, label="e37")
axs[0].plot([], [], color=INK, lw=1.6, label="median of the robots")
axs[0].legend(frameon=False, fontsize=8, loc="lower left")
fig.suptitle("Every robot of every gate run, before e37 and with it", x=0.05, ha="left", fontsize=11)
fig.subplots_adjust(left=0.05, right=0.99, bottom=0.27, top=0.86, wspace=0.2)
note(fig, "Measured: each dot is one robot in one 20-minute simulator run (its own wheel readings; standing = under 1 cm/s and 4 deg/s; a stop = 0.5 s or more). "
     "Source: docs/results/e37/gates\n(1-3 robots: the home board; 6 robots: the 8 x 8 ft table). "
     "The dots show how far apart the robots of the same setting are, and where e37 moved the middle one.")
fig.savefig(os.path.join(OUT, "e37-every-robot-before-after.png"), dpi=140)
plt.close(fig)

# 3. how long the unbroken drives are (share of driving time in drives at least this long)
fig, ax = plt.subplots(figsize=(8.6, 4.8))
r11 = json.load(open(os.path.join(R, "real-20261211-083107-freeroam.json")))
for name, runs, col in (("simulator, 3 robots, before e37", b3, BLUE), ("simulator, 3 robots, e37", a3, ORANGE),
                        ("real 11 Dec 08:31, 2 robots (e31b code)", [r11], AQUA)):
    d = sorted(g for o in runs for v in o["robots"].values() for g in v.get("drives_s", []))
    if not d:
        continue
    d = np.array(d)
    share = 100.0 * (1.0 - np.cumsum(d) / d.sum())
    ax.plot(d, share, color=col, lw=2, label=name)
ax.set_xscale("log")
ax.set_xlim(0.5, 400)
ax.set_xlabel("unbroken drive length (s, log scale)")
ax.set_ylabel("driving time spent in drives longer than this (%)")
ax.grid(True, color=GRID)
ax.set_axisbelow(True)
ax.legend(frameon=False, loc="lower left")
ax.set_title("How long the robots drive between stops", loc="left", fontsize=11)
fig.subplots_adjust(left=0.09, right=0.97, bottom=0.2, top=0.92)
note(fig, "Measured: the stretches between stops in each robot's own wheel readings. Source: docs/results/e37/gates (simulator, runs that kept their drive lengths)\n"
     "and docs/results/e37/real-20261211-083107-freeroam.json. A line further right means more of the driving happens in long unbroken stretches.")
fig.savefig(os.path.join(OUT, "e37-unbroken-drive-lengths.png"), dpi=140)
plt.close(fig)
print("charts in", OUT)
