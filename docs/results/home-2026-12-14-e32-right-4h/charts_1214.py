#!/usr/bin/env python3
# Home run 14 Dec 2026 14:03 (20261214-140334-freeroam, e32, Right alone): the report's charts. Read only (writes PNGs).
# usage: python3 -I charts_1214.py RUN_1214 OUT_DIR    (reads pauses_1214.json, camera_1214.json, faults_1214.json,
#        offplan_replay_1214.json beside this script)
# v1 2026-12-14: first version. Five charts, home1214-*: pauses per hour by cause (3 runs + the e34 estimate);
#   pause lengths (14 Dec vs 11 Dec); camera sightings per second per half hour (both cameras, both runs); the wheel
#   scale learner chasing the false start scale; the battery park drive past the board's edge.
#   Colours: the reference categorical order (blue, orange, aqua, yellow, magenta, green, violet), text in grey inks.
import sys, os, csv, json
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
R, OUT = sys.argv[1], sys.argv[2]
HERE = os.path.dirname(os.path.abspath(__file__))
P = json.load(open(os.path.join(HERE, "pauses_1214.json")))
C = json.load(open(os.path.join(HERE, "camera_1214.json")))
F = json.load(open(os.path.join(HERE, "faults_1214.json")))
E = json.load(open(os.path.join(HERE, "offplan_replay_1214.json")))
S = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2"]
TX, TX2, GR = "#191919", "#666666", "#b5b5b5"
plt.rcParams.update({"font.size": 9, "axes.edgecolor": "#bbbbbb", "axes.labelcolor": TX2, "xtick.color": TX2,
                     "ytick.color": TX2, "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True,
                     "grid.color": "#eeeeee", "axes.axisbelow": True})


def save(fig, name):
    fig.savefig(os.path.join(OUT, name), dpi=110, bbox_inches="tight")
    plt.close(fig)


# 1 ------------------------------------------------------------- pauses per hour by cause
groups = [("off-plan halt", ["off-plan halt"]), ("unsure near an edge", ["unsure near an edge"]),
          ("identity out-and-back", ["identity out-and-back / camera set"]),
          ("false wheels-vs-camera call (stuck, slip, contact)", ["stuck halt", "slip call", "contact (pushing)"]),
          ("start-up (first 2 min)", ["start-up (first 2 min)"]), ("between pieces, no event", ["between pieces (no event)", "lost piece report"]),
          ("other (heading check, creep, dropped piece)", ["heading set / confirmed / re-set", "creep / rescue / back off", "a dropped piece started"])]
runs = [("11 Dec 12:40 (30 min)", "11 Dec 12:40"), ("11 Dec 19:05, smooth 67.6 min", "11 Dec 19:05 first 67.6 min"),
        ("14 Dec 14:03, whole 3.7 h", "14 Dec whole")]
rows = []
for lab, k in runs:
    c = P[k]["causes"]
    rows.append((lab, [sum(c.get(x, {}).get("per_h", 0.0) for x in xs) for _, xs in groups]))
c = P["14 Dec whole"]["causes"]
est = [sum(c.get(x, {}).get("per_h", 0.0) for x in xs) for _, xs in groups]
est[0] = 0.0          # e34's replay: every off-plan halt of this run steers on (464 of 464 judged)
rows.append(("14 Dec under e34's rule (estimate)", est))
fig, ax = plt.subplots(figsize=(8.2, 3.6))
for i, (lab, v) in enumerate(rows[::-1]):
    left = 0.0
    for j, x in enumerate(v):
        if x > 0:
            ax.barh(i, x, left=left, color=S[j], height=0.6, edgecolor="white", linewidth=2,
                    label=groups[j][0] if i == len(rows) - 1 else None)
        left += x
    ax.text(left + 1, i, "%.0f per hour" % left, va="center", color=TX, fontsize=8.5)
ax.set_yticks(range(len(rows)), [r[0] for r in rows[::-1]], color=TX)
ax.set_xlabel("pauses per hour (robot's own wheels under 1 cm/s and under 4 deg/s for 0.15 s or more)")
ax.set_xlim(0, 90)
ax.grid(axis="y", visible=False)
h, l = ax.get_legend_handles_labels()
order = [l.index(g[0]) for g in groups if g[0] in l]
ax.legend([h[i] for i in order], [l[i] for i in order], fontsize=7.5, frameon=False, loc="upper center",
          bbox_to_anchor=(0.45, -0.2), ncol=3)
ax.set_title("Brief pauses per hour by what came just before (source: raw.csv, events.csv; e34 replay)", fontsize=9.5,
             color=TX, loc="left")
save(fig, "home1214-feature-chart-pauses-per-hour-by-cause.png")

# 2 ------------------------------------------------------------- pause lengths
fig, ax = plt.subplots(figsize=(7.2, 3.4))
bins = ["0.1-0.2", "0.2-0.3", "0.3-0.4", "0.4-0.5", "0.5-0.6", "0.6-0.7", "0.7-0.8", "0.8-0.9", "0.9-1.0", "1.0+"]
xl = ["0.15-0.2", "0.2-0.3", "0.3-0.4", "0.4-0.5", "0.5-0.6", "0.6-0.7", "0.7-0.8", "0.8-0.9", "0.9-1.0", "1 s +"]
for j, (lab, k, col) in enumerate([("11 Dec 19:05, smooth 67.6 min", "11 Dec 19:05 first 67.6 min", S[0]),
                                   ("14 Dec 14:03, whole 3.7 h", "14 Dec whole", S[1])]):
    h = P[k]["duration_hist"]
    hr = P[k]["minutes"] / 60
    ax.bar([i + (j - 0.5) * 0.38 for i in range(len(bins))], [h.get(b, 0) / hr for b in bins], width=0.36, color=col,
           label=lab, edgecolor="white", linewidth=1)
ax.set_xticks(range(len(bins)), xl, fontsize=8)
ax.set_xlabel("pause length, s")
ax.set_ylabel("pauses per hour")
ax.legend(frameon=False, fontsize=8)
ax.set_title("How long the brief pauses lasted (source: raw.csv, robot's own clock)", fontsize=9.5, color=TX, loc="left")
save(fig, "home1214-feature-chart-pause-lengths.png")

# 3 ------------------------------------------------------------- camera sightings per second
fig, ax = plt.subplots(figsize=(7.4, 3.6))
for k, lab0 in (("14 Dec whole", "14 Dec"), ("11 Dec 19:05 whole", "11 Dec")):
    W = C[k]["windows_30min"]
    xs = list(range(len(W)))
    for cam, col in (("overhead", S[0]), ("side", S[1])):
        ys = [(W[w][cam] or {}).get("per_s") for w in W]
        ax.plot(xs, ys, color=col, lw=2, ls="-" if lab0 == "14 Dec" else ":", marker="o", ms=4,
                label="%s camera, %s" % (cam, lab0))
ax.set_xticks(range(8), ["%d-%d" % (30 * i, 30 * i + 30) for i in range(8)], fontsize=8)
ax.set_xlabel("minutes into the roam")
ax.set_ylabel("sightings of Right per second")
ax.set_ylim(0, 8)
ax.axvspan(1.75, 7.5, color="#f3f3f3", zorder=0)
ax.text(1.85, 0.3, "11 Dec: stuck after 67.6 min (creeps only)", color=TX2, fontsize=7.5)
ax.legend(frameon=False, fontsize=7.5, ncol=2, loc="upper right")
ax.set_title("Camera sightings of Right per second, per half hour (source: camera_track.csv)", fontsize=9.5,
             color=TX, loc="left")
save(fig, "home1214-problem-chart-overhead-camera-sees-right-less-often.png")

# 4 ------------------------------------------------------------- the learner chasing the start scale
L = F["wheel_scale_learner"]
fig, ax = plt.subplots(figsize=(7.2, 3.4))
ax.plot([z[0] for z in L], [z[1] for z in L], color=S[0], lw=2, label="wheel_scale (straight distance)")
ax.plot([z[0] for z in L], [z[2] for z in L], color=S[1], lw=2, label="arc_d_scale (curve length)")
ax.plot([z[0] for z in L], [z[3] for z in L], color=S[2], lw=2, label="gyro_scale (turning)")
k = F["discovery"]["k_used"]
ax.axhline(1.0368 / k, color=S[0], ls=":", lw=1.2)
ax.text(105, 1.0368 / k + 0.012, "11 Dec's wheel_scale / start scale 1.18 = %.3f" % (1.0368 / k), color=TX2, fontsize=7.5)
ax.set_xlabel("minutes into the roam")
ax.set_ylabel("learned scale factor")
ax.legend(frameon=False, fontsize=8, loc="center right")
ax.set_title("The run's online calibration over time (source: calib_learn.csv)", fontsize=9.5, color=TX, loc="left")
save(fig, "home1214-problem-chart-calibration-chasing-false-start-scale.png")

# 5 ------------------------------------------------------------- the park drive
pk = F["park"][0]
t0 = None
for r in csv.DictReader(open(os.path.join(R, "motion.csv"))):
    t0 = float(r["t"]) if t0 is None else min(t0, float(r["t"]))
xs, ys = [], []
for r in csv.DictReader(open(os.path.join(R, "follow.csv"))):
    try:
        t = float(r["t_recv"])
    except ValueError:
        continue
    if t >= t0 + (pk["min"] - 0.05) * 60 and r["state"] != "nopose":
        xs.append(float(r["x_cm"])); ys.append(float(r["y_cm"]))
fig, ax = plt.subplots(figsize=(5.6, 5.4))
b = pk["board_used"]
ax.add_patch(plt.Rectangle((b[0], b[1]), b[2] - b[0], b[3] - b[1], fill=False, ec=TX, lw=1.5))
ax.add_patch(plt.Rectangle((-20, -20), b[2] + 40, b[3] + 40, fill=False, ec=GR, lw=1, ls="--"))
ax.text(b[2] - 2, b[1] + 2, "the board the run used\n(103.3 x 103.3 after the start scale)", ha="right", color=TX, fontsize=7.5)
ax.text(b[2] + 19, -18, "its search area (board + 20 cm),\nwhich the corner pocket was cut from", ha="right", color=TX2, fontsize=7.5)
ax.plot(xs, ys, color=S[0], lw=2, label="Right's own pose, last 20 s")
tx, ty = pk["target"]
ax.plot([tx], [ty], marker="x", color=S[7 - 1], ms=10, mew=2.5, ls="none", label="park target (%.1f, %.1f)" % (tx, ty))
ax.plot([106.5], [105.2], marker="o", color=S[1], ms=9, ls="none", label="stopped: its line sensors felt the drop")
ax.set_xlim(-25, 130); ax.set_ylim(-25, 130); ax.set_aspect("equal")
ax.set_xlabel("x, cm (run's frame)"); ax.set_ylabel("y, cm (run's frame)")
ax.legend(frameon=False, fontsize=7.5, loc="upper left")
ax.set_title("Battery park drive at 224 min (source: moves.csv, follow.csv, events.csv)", fontsize=9.5, color=TX, loc="left")
save(fig, "home1214-problem-chart-park-target-outside-board.png")
print("ok")
