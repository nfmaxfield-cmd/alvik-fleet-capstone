#!/usr/bin/env python3
# Where the run believed an edge was, against the board's real sides: the 4 Dec night (old saved drop map) against
# 5 Dec on e26 (the home site's saved map reset with ws-reset before the run).
# usage: python3 -I phantom_edges.py NIGHT_RUN TODAY_RUN OUT.png
# Copied from docs/results/home-2026-12-04-night/phantom_edges.py (v1 2026-12-05: one run, a map of judgements).
# v2 2026-12-05: two runs on one chart: each edge judgement's distance to "the run's edge" against its distance to the
#   board's real side; plus each run's saved-map line from workspace.json. The measure itself is unchanged.
# Source: edge_judgement.csv. Each row was written when a robot's edge state changed; margin_cm + need_cm is the run's
# own distance from the robot's middle to "the edge" (freeroam_core.edge_watch: edge_dist(rect, ...) - need), where rect
# is the proven workspace (the nearest ground that is NOT proven table: drop or unknown cells, saved drops included).
# The board's real distance is min(x, y, 122 - x, 122 - y) from the same x, y.
import csv, sys, json, statistics as st
NIGHT, TODAY, OUT = sys.argv[1], sys.argv[2], sys.argv[3]


def load(D):
    rows = []
    for r in csv.DictReader(open(D + "/edge_judgement.csv", newline="")):
        try: x, y = float(r["x"]), float(r["y"]); d = float(r["margin_cm"]) + float(r["need_cm"])
        except ValueError: continue
        rows.append((min(x, y, 122 - x, 122 - y), d))
    ws = json.load(open(D + "/workspace.json"))
    saved = [e for e in ws["events"] if e[0] == "saved"]
    return rows, ws, saved


res = {}
for key, D in (("night", NIGHT), ("today", TODAY)):
    rows, ws, saved = load(D)
    far = sum(1 for g, d in rows if g - d > 10)
    res[key] = rows
    print("%s: judgements %d; run's edge > 10 cm nearer than the side in %d (%.0f %%); median run's edge %.1f cm, median"
          " side %.1f cm; board proven %.1f %%; drop cm2 %s; saved map: %s" % (
              key, len(rows), far, 100 * far / len(rows), st.median(d for g, d in rows), st.median(g for g, d in rows),
              ws.get("board_proven_pct", float("nan")), ws.get("drop_cm2"), [str(s[1])[:60] for s in saved][:2]))
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
fig, ax = plt.subplots(figsize=(6.2, 5.4))
ax.plot([0, 65], [0, 65], color="#9a9a9a", lw=0.8, ls="--", label="the run's edge = the board's real side")
for key, col, lab in (("night", "#dc3c3d", "4 Dec night (e25, old saved drop map): %d judgements"),
                      ("today", "#257de0", "5 Dec (e26, map reset): %d judgements")):
    g = [q[0] for q in res[key]]; d = [max(-5, q[1]) for q in res[key]]
    ax.scatter(g, d, s=9 if key == "night" else 18, color=col, alpha=0.35 if key == "night" else 0.8, lw=0, label=lab % len(g))
ax.set_xlim(0, 65); ax.set_ylim(-5, 65)
ax.set_xlabel("robot's middle to the board's real side (cm)", fontsize=8, color="#666666")
ax.set_ylabel("robot's middle to 'the edge' the run believed (cm)", fontsize=8, color="#666666")
ax.tick_params(labelsize=7.5, colors="#666666"); [sp.set_visible(False) for sp in ax.spines.values()]
ax.grid(color="#eeeeee", lw=0.6)
ax.set_title("The edge the run believed in, against the real board: before and after the map reset", fontsize=9.2, color="#191919")
ax.legend(fontsize=7, frameon=False, loc="upper left")
fig.text(0.01, 0.01, "Measured: edge_judgement.csv and workspace.json of runs 20261204-191242-freeroam and 20261205-113832-freeroam. phantom_edges.py v2.",
         fontsize=6.3, color="#666666")
fig.subplots_adjust(left=0.12, right=0.97, top=0.92, bottom=0.13); fig.savefig(OUT, dpi=90)
