#!/usr/bin/env python3
# Home free roam 4 Dec 2026: how far the run's own belief of each robot's position was from where the camera bridge
# saw that robot, with the reach of the run's error shape for it. usage: python3 -I belief_chart.py RUN_DIR OUT.png
# v1 2026-12-04: first version.
# Sources: bridge/track.csv (the camera bridge's own named position, every picture it handled) and motion.csv (the
# run's pose x, y and "bubble" = the reach of its error shape, about once a second). Sampled every 20 s (chosen; it
# only thins the lines). The bridge's name for a robot can itself be wrong: see the report, conclusion 3.
import csv, sys, bisect, math, collections
D, OUT = sys.argv[1], sys.argv[2]
NAMES = ["Left", "Center", "Right"]
COL = {"Left": "#257de0", "Center": "#f47230", "Right": "#00b894"}
mo = collections.defaultdict(list)
for r in csv.DictReader(open(D + "/motion.csv", newline="")):
    mo[r["robot"]].append((float(r["t"]), float(r["x"]), float(r["y"]), float(r["bubble"])))
t0 = min(v[0][0] for v in mo.values()); tend = max(v[-1][0] for v in mo.values())
br = collections.defaultdict(list)
with open(D + "/bridge/track.csv", newline="") as f:
    for r in csv.DictReader(f):
        try: br[r["robot"]].append((float(r["t"]), float(r["x"]), float(r["y"]), r["status"]))
        except ValueError: pass
def at(l, t):
    i = min(max(bisect.bisect_left(l, (t,)), 0), len(l) - 1); return l[i]
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
fig, (a, b) = plt.subplots(2, 1, figsize=(11, 5.6), sharex=True, gridspec_kw={"hspace": 0.5})
ts = [t0 + 20 * k for k in range(int((tend - t0) / 20) + 1)]
for n in NAMES:
    xs, gap, bub = [], [], []
    for t in ts:
        q, m = at(br[n], t), at(mo[n], t)
        xs.append((t - t0) / 60); bub.append(m[3])
        gap.append(math.dist(q[1:3], m[1:3]) if q[3] != "lost" and abs(q[0] - t) < 10 else float("nan"))
    a.plot(xs, gap, color=COL[n], lw=2, label=n)
    b.plot(xs, bub, color=COL[n], lw=2, label=n)
    a.text(xs[-1] + 1, [g for g in gap if g == g][-1], n, fontsize=8, color="#191919", va={"Right": "bottom", "Center": "top"}.get(n, "center"))
    b.text(xs[-1] + 1, bub[-1], n, fontsize=8, color="#191919", va="center")
a.axhline(9.5, color="#666666", ls=":", lw=1, label="one robot body (9.5 cm)")
b.axhline(122, color="#666666", ls=":", lw=1, label="the board's side (122 cm)")
for ax in (a, b):
    for x, ls in ((1956.9 / 60, "-"), (2207.6 / 60, "--")):
        ax.axvline(x, color="#191919", lw=0.9, ls=ls)
    ax.grid(axis="y", color="#e6e6e6", lw=0.6); ax.tick_params(labelsize=8, colors="#666666")
    [sp.set_visible(False) for sp in ax.spines.values()]; ax.set_xlim(0, (tend - t0) / 60 + 14)
    ax.legend(ncol=5, fontsize=7.5, loc="upper center", bbox_to_anchor=(0.5, 1.2), frameon=False)
a.set_ylabel("cm", fontsize=8, color="#666666"); b.set_ylabel("cm", fontsize=8, color="#666666")
a.set_title("Distance between the run's believed position and the camera bridge's position for the same name (gap: the bridge had lost it)", fontsize=9, color="#191919", pad=22)
b.set_title("Reach of the run's error shape for each robot (0 = it counts the robot as found)", fontsize=9, color="#191919", pad=22)
b.set_xlabel("minutes since the roam started (06:07:26); solid line: Center tips over (06:40:03); dashed: Nick's hands on the board (06:44:14)", fontsize=8, color="#666666")
fig.text(0.01, 0.008, "Measured: bridge/track.csv (camera bridge) and motion.csv (the run's pose and error-shape reach), every 20 s, run 20261204-060211-freeroam.", fontsize=7, color="#666666")
fig.subplots_adjust(left=0.06, right=0.985, top=0.9, bottom=0.11); fig.savefig(OUT, dpi=120)
