#!/usr/bin/env python3
# Home free roam 5 Dec 2026 (run 20261205-113832-freeroam, e26): where the two roaming robots drove, where Center stood
# parked all run, what the camera bridge saw of it, where Right's front sensor felt it, and Left's closest pass to a
# side. usage: python3 -I map_chart.py RUN_DIR OUT.png
# v1 2026-12-05: first version.
# Sources: camera_track.csv (overhead sightings of Left and Right), screen.txt's L1 line (Center's spot by the camera,
# 89.2, 39.9), bridge/events.jsonl (the brick watch's two objects), keepouts.csv (front-sensor keep-outs).
import csv, sys, json, math
D, OUT = sys.argv[1], sys.argv[2]
T0 = 1796488964.67
CENTER = (89.2, 39.9)          # screen.txt: "Center: failed in 3 s; the camera has it at (89.2, 39.9)"
tr = {"Left": [], "Right": []}
for r in csv.DictReader(open(D + "/camera_track.csv", newline="")):
    if r["cam"] == "overhead" and float(r["t"]) >= T0 and r["robot"] in tr:
        tr[r["robot"]].append((float(r["t"]) - T0, float(r["x_cm"]), float(r["y_cm"])))
obs = []
for line in open(D + "/bridge/events.jsonl"):
    try: e = json.loads(line)
    except ValueError: continue
    if e.get("kind") == "obstacle" or e.get("type") == "obstacle":
        if e.get("points"): obs.append(e["points"])
ko = [r for r in csv.DictReader(open(D + "/keepouts.csv", newline="")) if r["what"] == "found"]
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Polygon
fig, ax = plt.subplots(figsize=(6.6, 6.2))
ax.add_patch(Rectangle((0, 0), 122, 122, fill=False, ec="#191919", lw=1.2))
ax.add_patch(Rectangle((0, 0), 122, 122, fill=False, ec="#9a9a9a", lw=0.6, ls=":"))
ax.add_patch(Rectangle((12.7, 12.7), 122 - 25.4, 122 - 25.4, fill=False, ec="#9a9a9a", lw=0.8, ls="--"))
for n, col in (("Left", "#257de0"), ("Right", "#00b894")):
    p = tr[n]
    ax.plot([q[1] for q in p], [q[2] for q in p], color=col, lw=0.5, alpha=0.55, label="%s's path (overhead camera)" % n)
ax.add_patch(Rectangle((CENTER[0] - 4.75, CENTER[1] - 4.75), 9.5, 9.5, angle=0, fc="#f2a600", ec="#191919", lw=0.8))
ax.plot([], [], marker="s", ls="", color="#f2a600", mec="#191919", ms=8, label="Center, parked all run (calibration failed)")
for i, pts in enumerate(obs):
    ax.add_patch(Polygon(pts, closed=True, fill=False, ec="#dc3c3d", lw=1.0))
ax.plot([], [], color="#dc3c3d", lw=1.0, label="what the camera bridge saw there (2 objects): never kept out")
kx = [float(r["x"]) for r in ko if r["robot"] == "Right"]; ky = [float(r["y"]) for r in ko if r["robot"] == "Right"]
ax.scatter(kx, ky, marker="x", s=22, color="#191919", lw=0.9, label="Right's front sensor: 'something 5.5 cm ahead' (keep-outs)", zorder=5)
lx = [float(r["x"]) for r in ko if r["robot"] == "Left"]; ly = [float(r["y"]) for r in ko if r["robot"] == "Left"]
ax.scatter(lx, ly, marker="+", s=30, color="#257de0", lw=1.0, label="Left's front sensor keep-outs", zorder=5)
L = min(tr["Left"], key=lambda q: min(q[1], q[2], 122 - q[1], 122 - q[2]))
ax.annotate("Left's closest pass: middle %.1f cm\nfrom the y = 0 side (%.0f s)" % (min(L[1], L[2], 122 - L[1], 122 - L[2]), L[0]),
            (L[1], L[2]), xytext=(55, -14), fontsize=7.5, color="#191919", arrowprops=dict(arrowstyle="-", color="#191919", lw=0.6))
ax.annotate("Right stuck here\n725 s to the end", (75.8, 35.2), xytext=(30, 22), fontsize=7.5, color="#191919",
            arrowprops=dict(arrowstyle="-", color="#191919", lw=0.6))
ax.plot([], [], color="#9a9a9a", ls="--", lw=0.8, label="the edge rule along a path (12.7 cm in)")
ax.set_xlim(-6, 128); ax.set_ylim(-22, 128); ax.set_aspect("equal")
ax.set_xlabel("x (cm)", fontsize=8, color="#666666"); ax.set_ylabel("y (cm)", fontsize=8, color="#666666")
ax.tick_params(labelsize=7.5, colors="#666666"); [sp.set_visible(False) for sp in ax.spines.values()]
ax.set_title("Where the robots drove, home roam 5 Dec 2026 (e26), and the robot nobody planned around", fontsize=9.2, color="#191919")
ax.legend(fontsize=6.8, frameon=False, loc="upper center", bbox_to_anchor=(0.5, -0.09), ncol=2)
fig.text(0.01, 0.01, "Measured: camera_track.csv (overhead), keepouts.csv, bridge/events.jsonl, screen.txt; run 20261205-113832-freeroam. map_chart.py.",
         fontsize=6.3, color="#666666")
fig.subplots_adjust(left=0.1, right=0.97, top=0.93, bottom=0.25); fig.savefig(OUT, dpi=90)
