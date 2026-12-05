#!/usr/bin/env python3
# Home free roam, night of 4 Dec 2026: where the run believed an edge was, against the board's real sides.
# usage: python3 -I phantom_edges.py RUN_DIR OUT.png
# v1 2026-12-05: first version.
# Source: edge_judgement.csv. Each row was written when a robot's edge state changed; margin_cm + need_cm is the run's own
# distance from the robot's middle to "the edge" (freeroam_core.edge_watch: edge_dist(rect, ...) - need), where rect is
# the proven workspace: the edge is the nearest ground that is NOT proven table (DROP or unknown cells, saved drops from
# earlier runs included). The board's real distance is min(x, y, 122 - x, 122 - y) from the same x, y.
# Also: the drop marks this run added (workspace.json events), each a 12 cm wide, 30 cm deep strip along its heading
# (proven_workspace.drop_at).
import csv, sys, json, math
D, OUT = sys.argv[1], sys.argv[2]
rows = []
for r in csv.DictReader(open(D + "/edge_judgement.csv", newline="")):
    try: x, y = float(r["x"]), float(r["y"]); d = float(r["margin_cm"]) + float(r["need_cm"])
    except ValueError: continue
    rows.append((x, y, d, min(x, y, 122 - x, 122 - y), r["state"]))
gap = [g - d for x, y, d, g, s in rows]
far = [r for r in rows if r[3] - r[2] > 10]
print("judgements %d; the run's edge more than 10 cm nearer than the board's side in %d (%.0f %%); of those 'unsure' %d" % (
    len(rows), len(far), 100 * len(far) / len(rows), sum(r[4] == "unsure" for r in far)))
print("median run's edge distance %.1f cm, median board distance %.1f cm" % (sorted(r[2] for r in rows)[len(rows) // 2], sorted(r[3] for r in rows)[len(rows) // 2]))
ws = json.load(open(D + "/workspace.json"))
drops = [e[1] for e in ws["events"] if e[0] == "drop"]
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Polygon
fig, ax = plt.subplots(figsize=(6.4, 6.0))
ax.add_patch(Rectangle((0, 0), 122, 122, fill=False, ec="#191919", lw=1.2))
for e in drops:
    h = math.radians(e["heading"]); ux, uy = math.cos(h), math.sin(h); vx, vy = -uy, ux
    x, y = e["x"], e["y"]
    pts = [(x + 6 * vx, y + 6 * vy), (x - 6 * vx, y - 6 * vy), (x - 6 * vx + 30 * ux, y - 6 * vy + 30 * uy), (x + 6 * vx + 30 * ux, y + 6 * vy + 30 * uy)]
    ax.add_patch(Polygon(pts, closed=True, fc="#dc3c3d", alpha=0.18, ec="#dc3c3d", lw=0.6))
ax.plot([], [], color="#dc3c3d", lw=6, alpha=0.3, label="drop marks this run added (12 x 30 cm, along the run's heading)")
sc = ax.scatter([r[0] for r in rows], [r[1] for r in rows], c=[max(0, r[2]) for r in rows], cmap="viridis_r", vmin=0, vmax=40, s=14, lw=0)
cb = fig.colorbar(sc, ax=ax, fraction=0.04, pad=0.02); cb.set_label("the run's distance to 'the edge' (cm)", fontsize=8, color="#666666")
cb.ax.tick_params(labelsize=7, colors="#666666")
ax.set_xlim(-8, 150); ax.set_ylim(-8, 150); ax.set_aspect("equal")
ax.set_xlabel("x (cm)", fontsize=8, color="#666666"); ax.set_ylabel("y (cm)", fontsize=8, color="#666666")
ax.tick_params(labelsize=7.5, colors="#666666"); [sp.set_visible(False) for sp in ax.spines.values()]
ax.set_title("Where the run judged a robot near an edge, night roam 4 Dec 2026\n(black square: the real 122 cm board)", fontsize=9.5, color="#191919")
ax.legend(fontsize=7, frameon=False, loc="upper right")
fig.text(0.01, 0.01, "Measured: edge_judgement.csv (%d judgements) and workspace.json, run 20261204-191242-freeroam. Method: phantom_edges.py." % len(rows), fontsize=6.5, color="#666666")
fig.subplots_adjust(left=0.1, right=0.95, top=0.9, bottom=0.1); fig.savefig(OUT, dpi=100)
