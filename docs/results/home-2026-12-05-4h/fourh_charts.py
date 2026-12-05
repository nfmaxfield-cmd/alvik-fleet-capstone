#!/usr/bin/env python3
# Home free roam 5 Dec 2026, the 4-hour run 20261205-134837-freeroam (e26d): three charts for the report.
# usage: python3 -I fourh_charts.py RUN_DIR OUT_DIR
# v1 2026-12-05: first version.
#   planner  pi_monitor.csv: each 2-min window's median planner pass, grouped by how many robots started a roaming move
#            (menu, loop, escape, free, off-menu, "unsure: inward"; moves.csv) in that window
#   hangs    the run's believed position (motion.csv) against the camera's (bridge/track.csv, status seen) before and
#            during each hang: distance to the nearest side of the 0-122 cm board by each, and the gap between them;
#            tilted stretches shaded (raw.csv, over 4 deg for 0.3 s, as tilt_episodes.py)
#   map      where each robot drove (camera), where it hung, Center's believed path while lost, the hand moves and the
#            seven "camera objects" (keepouts.csv)
# Run time 0 = 13:53:55.67 (the screen's clock).
import csv, sys, collections, math, bisect, statistics as st
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
D, OUT = sys.argv[1], sys.argv[2]
T0 = 1796496835.67
COL = {"Left": "#257de0", "Center": "#f47230", "Right": "#00b894"}
rd = lambda f: list(csv.DictReader(open(D + "/" + f, newline="")))
SRC = "run 20261205-134837-freeroam; fourh_charts.py v1"


def style(ax):
    ax.tick_params(labelsize=8, colors="#666666"); [sp.set_visible(False) for sp in ax.spines.values()]


# ---------------------------------------------------------------- planner
W = 120; pm = collections.defaultdict(list)
for r in rd("pi_monitor.csv"):
    try: pm[int((float(r["t"]) - T0) // W)].append(float(r["loop_work_ms_p50"]) / 1000)
    except ValueError: pass
roam = collections.defaultdict(set)
for r in rd("moves.csv"):
    k = r["kind"].split("+")[0].split(":")[0]
    if k in ("menu", "loop", "escape", "free", "off-menu", "unsure"): roam[int((float(r["t"]) - T0) // W)].add(r["robot"])
g = collections.defaultdict(list)
for b in pm:
    if 0 <= b and (b + 1) * W <= 14400: g[len(roam[b])].append(st.median(pm[b]))
fig, ax = plt.subplots(figsize=(7.2, 4.4))
import random; random.seed(1)
for k in sorted(g):
    ax.scatter([k + random.uniform(-0.18, 0.18) for _ in g[k]], g[k], s=22, color="#257de0", alpha=0.65, edgecolor="white", linewidth=0.6)
    m = st.median(g[k]); ax.plot([k - 0.3, k + 0.3], [m, m], color="#191919", lw=2)
    ax.text(k + 0.33, m, "%s s (%d windows)" % (("%.2f" % m) if m < 1 else ("%.1f" % m), len(g[k])), va="center", fontsize=8, color="#191919")
ax.axhline(1.5, color="#dc3c3d", ls="-.", lw=0.9); ax.text(-0.45, 1.6, "robots' watchdog 1.5 s", fontsize=7.5, color="#191919")
ax.axhline(0.05, color="#9a9a9a", ls=":", lw=1.0); ax.text(-0.45, 0.054, "aim 0.05 s", fontsize=7.5, color="#191919")
ax.set_yscale("log"); ax.set_xticks(range(4), ["none", "one", "two", "three"]); ax.set_xlim(-0.5, 3.9)
ax.set_xlabel("robots that started a roaming move in the 2-minute window", fontsize=8.5, color="#666666")
ax.set_ylabel("planner pass, median of the window (s)", fontsize=8.5, color="#666666")
ax.set_title("Planner pass on the real Pi by how many robots were roaming (4-hour run, 5 Dec)", fontsize=9.5, loc="left", color="#191919")
ax.grid(axis="y", color="#e6e6e6", lw=0.6); style(ax)
fig.text(0.01, 0.01, "Measured: pi_monitor.csv (every 2 s) and moves.csv; one dot per 2-min window; bar = median. " + SRC, fontsize=6.8, color="#666666")
fig.subplots_adjust(left=0.1, right=0.97, top=0.9, bottom=0.17); fig.savefig(OUT + "/home1205-4h-problem-chart-planner-vs-roaming-robots.png", dpi=90)

# ---------------------------------------------------------------- hangs
cam = collections.defaultdict(list); mo = collections.defaultdict(list)
for r in rd("bridge/track.csv"):
    if r["status"] == "seen": cam[r["robot"]].append((float(r["t"]) - T0, float(r["x"]), float(r["y"])))
for r in rd("motion.csv"): mo[r["robot"]].append((float(r["t"]) - T0, float(r["x"]), float(r["y"])))
ct = {n: [c[0] for c in cam[n]] for n in cam}
edge = lambda x, y: min(x, y, 122 - x, 122 - y)
tilt = {"Center": [(509, 6211.5)], "Right": [(5230.3, 6209.4), (7173.5, 14402.7)]}
panels = [("Center", 420, 560, "Center into its first hang (14:01-14:03): drove blind to the left side, then turned there"),
          ("Center", 3950, 6260, "Center hung, then lost (15:00-15:38): its wheels spun, its believed spot left the board"),
          ("Right", 4700, 5300, "Right frozen by lost Center's bubble (15:12-15:22): 2 cm out-and-backs walk it off the bottom"),
          ("Right", 7110, 7200, "Right into its last hang (15:52-15:54): a wrong own position, the camera held back, a turn at the side")]
fig, axs = plt.subplots(4, 1, figsize=(10.5, 10.5), gridspec_kw={"hspace": 0.62})
for ax, (n, a, b, title) in zip(axs, panels):
    cc = [c for c in cam[n] if a <= c[0] <= b]; mm = [m for m in mo[n] if a <= m[0] <= b]
    ax.plot([c[0] / 60 for c in cc], [edge(c[1], c[2]) for c in cc], color="#191919", lw=1.1, label="camera: middle to the nearest side")
    ax.plot([m[0] / 60 for m in mm], [edge(m[1], m[2]) for m in mm], color=COL[n], lw=1.3, ls="--", label="the run's belief: middle to the nearest side (below 0 = off the board)")
    gp = []
    for m in mm:
        i = bisect.bisect_left(ct[n], m[0])
        if 0 < i < len(cam[n]) and abs(cam[n][i][0] - m[0]) < 2: gp.append((m[0], math.dist(m[1:], cam[n][i][1:])))
    ax.plot([x / 60 for x, y in gp], [y for x, y in gp], color="#9a9a9a", lw=1.0, label="gap between the belief and the camera")
    for s, e in tilt.get(n, []):
        if e > a and s < b: ax.axvspan(max(s, a) / 60, min(e, b) / 60, color="#f2a600", alpha=0.18, lw=0)
    ax.axhline(0, color="#191919", lw=0.6); ax.axhline(4.75, color="#dc3c3d", lw=0.8, ls=":")
    ax.set_xlim(a / 60, b / 60); ax.set_title(title, fontsize=9.2, loc="left", color="#191919")
    ax.set_ylabel("cm", fontsize=8, color="#666666"); ax.grid(axis="y", color="#e6e6e6", lw=0.6); style(ax)
axs[0].axvspan(0, 0, color="#f2a600", alpha=0.18, label="tilted over 4 deg (its own pitch and roll)")
axs[0].plot([], [], color="#dc3c3d", lw=0.8, ls=":", label="half a body (4.75 cm): the body reaches the side")
axs[0].legend(ncol=2, fontsize=7.3, loc="upper right", frameon=False)
axs[-1].set_xlabel("minutes since 13:53:56", fontsize=8.5, color="#666666")
fig.suptitle("Before each hang: where the run believed each robot was, against where the camera saw it", fontsize=10.5, x=0.06, ha="left", color="#191919")
fig.text(0.01, 0.006, "Measured: motion.csv (the run's belief), bridge/track.csv (camera, status seen), raw.csv (tilt). " + SRC, fontsize=6.8, color="#666666")
fig.subplots_adjust(left=0.07, right=0.985, top=0.94, bottom=0.05); fig.savefig(OUT + "/home1205-4h-problem-chart-hangs-belief-vs-camera.png", dpi=90)

# ---------------------------------------------------------------- map
fig, ax = plt.subplots(figsize=(7.4, 7.0))
ax.add_patch(Rectangle((0, 0), 122, 122, fill=False, ec="#191919", lw=1.3))
ax.add_patch(Rectangle((12.7, 12.7), 122 - 25.4, 122 - 25.4, fill=False, ec="#9a9a9a", lw=0.8, ls="--"))
for n in ("Left", "Center", "Right"):
    c = cam[n][::4]
    ax.scatter([p[1] for p in c], [p[2] for p in c], s=1.2, color=COL[n], alpha=0.25, linewidth=0)
    ax.scatter([], [], s=12, color=COL[n], label="%s, driven (camera)" % n)
lost = [m for m in mo["Center"] if 4040 <= m[0] <= 6211]
ax.plot([m[1] for m in lost], [m[2] for m in lost], color=COL["Center"], lw=1.6, ls="--", label="Center's believed spot while lost, 15:01-15:37")
for n, t, lab, dx, dy in (("Center", 520, "Center hung 14:02-15:37", 3, 4), ("Right", 5240, "Right hung 15:21-15:37", 3, 5),
                          ("Right", 7180, "Right hung 15:53-17:54 (to the end)", 3, -9)):
    i = bisect.bisect_left(ct[n], t); p = cam[n][i]
    ax.scatter([p[1]], [p[2]], s=140, marker="X", color="#191919", zorder=5)
    ax.text(p[1] + dx, p[2] + dy, lab, fontsize=8, color="#191919")
for n, a, b in (("Center", 6205, 6216), ("Right", 6203, 6216)):
    p0 = [c for c in cam[n] if a - 5 <= c[0] <= a][-1]; p1 = [c for c in cam[n] if c[0] >= b][0]
    ax.annotate("", xy=(p1[1], p1[2]), xytext=(p0[1], p0[2]), arrowprops=dict(arrowstyle="->", color="#191919", lw=1.2))
ax.plot([], [], color="#191919", lw=1.2, label="Nick's hand moves, 15:37")
ko = [r for r in rd("keepouts.csv") if r["src"].startswith("camera: new object") and r["what"] == "new object seen by the camera"]
ax.scatter([float(r["x"]) for r in ko], [float(r["y"]) for r in ko], marker="s", s=40, facecolor="none", edgecolor="#191919", label="'camera objects' kept out at the start (7)")
ax.set_xlim(-12, 160); ax.set_ylim(-12, 160); ax.set_aspect("equal")
ax.set_xlabel("x (cm)", fontsize=8.5, color="#666666"); ax.set_ylabel("y (cm)", fontsize=8.5, color="#666666")
ax.legend(fontsize=7.3, loc="lower right", frameon=False)
ax.set_title("Where the robots drove and hung, 5 Dec 13:54-17:54 (solid square: the 122 cm board;\ndashed: 12.7 cm in, the edge rule along a path)", fontsize=9.2, loc="left", color="#191919")
style(ax)
fig.text(0.01, 0.01, "Measured: bridge/track.csv (camera), motion.csv (belief), keepouts.csv, events.csv. " + SRC, fontsize=6.8, color="#666666")
fig.subplots_adjust(left=0.09, right=0.98, top=0.9, bottom=0.08); fig.savefig(OUT + "/home1205-4h-problem-chart-map-hangs-and-lost-center.png", dpi=90)
