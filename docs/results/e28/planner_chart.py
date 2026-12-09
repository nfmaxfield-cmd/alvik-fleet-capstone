#!/usr/bin/env python3
# e28 item 6: the planner's work against the number of roaming robots, simulator, e26d (main) against e28.
# usage: python3 -I planner_chart.py BEFORE.txt AFTER.txt OUT.png   (the lines tools/fleet/e28_planner_profile.py prints)
# v1 2026-12-09: first version.
import json, sys
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
B = [json.loads(l) for l in open(sys.argv[1]) if l.startswith("{")]
A = [json.loads(l) for l in open(sys.argv[2]) if l.startswith("{")]
fig, axs = plt.subplots(1, 2, figsize=(9, 3.6))
for ax, key, lab, f in ((axs[0], "work_total_s", "the planner's work per minute of run (s, Pi-scaled x3.8)", lambda r: r["work_total_s"] / r["sim_minutes"] * 3.8),
                        (axs[1], "pi_p95_s", "the slowest 5 % of passes (s, Pi-scaled x3.8)", lambda r: r["pi_p95_s"])):
    xs = [r["robots"] for r in B]
    ax.plot(xs, [f(r) for r in B], color="#9a9a9a", marker="o", lw=2, label="e26d (main)")
    ax.plot([r["robots"] for r in A], [f(r) for r in A], color="#257de0", marker="o", lw=2, label="e28")
    ax.set_xticks([1, 2, 3]); ax.set_xlabel("robots roaming", fontsize=8, color="#666666")
    ax.set_title(lab, fontsize=8.5, color="#191919", loc="left")
    ax.grid(color="#e6e6e6", lw=0.6); ax.tick_params(labelsize=7.5, colors="#666666"); [s.set_visible(False) for s in ax.spines.values()]
axs[0].legend(fontsize=7.5, frameon=False)
fig.suptitle("Planner work by robots roaming, hard simulator, 4 simulated minutes each (home roam, firmware e28 / e25)", fontsize=9.5, x=0.01, ha="left")
fig.text(0.01, 0.01, "Measured: tools/fleet/e28_planner_profile.py (each pass timed on this machine, x3.8 for the Pi as given). The 5 Dec Pi's 2.3 s passes are NOT reproduced here.", fontsize=6.5, color="#666666")
fig.subplots_adjust(left=0.07, right=0.98, top=0.82, bottom=0.2, wspace=0.25)
fig.savefig(sys.argv[3], dpi=90)
