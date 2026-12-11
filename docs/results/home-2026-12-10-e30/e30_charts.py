#!/usr/bin/env python3
# Home free roam 10 Dec 2026: charts for the e30 evening run report (20261210-193619-freeroam) against the afternoon e29
# run (20261210-131258-freeroam). Read only.
# usage: python3 -I e30_charts.py TOOLS_FLEET E29_RUN E30_RUN ANALYSIS_JSON OUT_DIR
#   ANALYSIS_JSON: e30_analysis.py's --json output (both runs, e29 first)
# v1 2026-12-10: first version.
import csv, sys, os, json, bisect, collections, math, statistics as st
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
FL, E29, E30, AJ, OUT = sys.argv[1:6]
sys.path.insert(0, os.path.abspath(FL))
import coord as CO
INK, MUTED, GRID = "#191919", "#666666", "#e6e6e6"
COLR = {"Left": "#257de0", "Center": "#f47230", "Right": "#00b894"}
RUNC = {"e29": "#9a9a9a", "e30": "#257de0"}
A = json.load(open(AJ))
R29, R30 = A[0], A[1]
BOARD = (0.0, 0.0, 122.0, 122.0)


def style(ax):
    ax.tick_params(labelsize=8, colors=MUTED); [sp.set_visible(False) for sp in ax.spines.values()]
    ax.grid(color=GRID, lw=0.6); ax.set_axisbelow(True)


def save(fig, name, src, sentence):
    fig.text(0.01, 0.012, "Data: " + src + ".   " + sentence, fontsize=7.5, color=MUTED, ha="left", va="bottom", wrap=True)
    fig.savefig(os.path.join(OUT, name), dpi=110); plt.close(fig); print("wrote", name)


# 1 ---- where the bunches were and what started them (e30), with the loop and lanes drawn
CAUSE = [("a fallback (no route piece fitted)", "#d1495b"), ("a robot of the pair standing", "#edae49"),
         ("one merging onto the loop/lane", "#00798c"), ("a full stop (hold)", "#30638e"), ("other / none found", "#9a9a9a")]
fig, axs = plt.subplots(1, 2, figsize=(11, 5.6))
for ax, R, lab in ((axs[0], R29, "e29 run, 13:12, 20 min"), (axs[1], R30, "e30 run, 19:36, 45 min")):
    for i, o in enumerate(CO.TRAIN_LANES):
        rr = CO.Route(CO.rounded_rect(BOARD, CO.INSET + o, max(10.5, CO.LOOP_RC - o)))
        ax.plot(list(rr.x) + [rr.x[0]], list(rr.y) + [rr.y[0]], color=INK if i == 0 else GRID, lw=1.2 if i == 0 else 0.8)
    ax.add_patch(plt.Rectangle((0, 0), 122, 122, fill=False, ec=INK, lw=1.5))
    for e in R["bunch_eps"]:
        if not e["mid"]:
            continue
        c = next((col for k, col in CAUSE if k in e["causes"]), CAUSE[-1][1])
        ax.scatter(e["mid"][0], e["mid"][1], s=8 + 6 * e["dur"], color=c, alpha=0.55, lw=0)
    ax.set_xlim(-3, 125); ax.set_ylim(-3, 125); ax.set_aspect("equal"); style(ax)
    ax.set_title("%s: %d bunches, any pair under 40 cm %.0f %% of the time" % (lab, R["bunch"]["episodes"],
                 R["bunch"]["any_pair_close_pct"]), fontsize=9, color=INK, loc="left")
    ax.set_xlabel("x cm", fontsize=8, color=MUTED); ax.set_ylabel("y cm", fontsize=8, color=MUTED)
for k, c in CAUSE:
    axs[1].scatter([], [], color=c, s=30, label=k)
axs[1].legend(fontsize=7, frameon=False, loc="upper left", bbox_to_anchor=(1.01, 1.0), title="what started it\n(first that applies)", title_fontsize=7)
fig.subplots_adjust(left=0.05, right=0.80, bottom=0.16, top=0.92, wspace=0.12)
save(fig, "home1210c-problem-chart-bunching-map.png",
     "camera_track.csv every 0.5 s, fallbacks.csv, breaks.csv, moves.csv, raw.csv; e30_analysis.py",
     "Each dot is the middle of two robots closer than 40 cm, sized by how long; on e30 most started right after a robot found no route piece and circled in place.")

# 2 ---- the overhead camera's time stamps: distance from the robot's own pose against a time shift, per camera
def shift_curve(D, n, cam, shifts):
    fol = []
    for r in csv.DictReader(open(os.path.join(D, "follow.csv"))):
        if r["robot"] != n or r["state"] == "nopose":
            continue
        try:
            fol.append((float(r["t_recv"]), int(r["ms"]), r["run"], float(r["x_cm"]), float(r["y_cm"])))
        except ValueError:
            pass
    off = {}
    for z in fol:
        off[z[2]] = min(off.get(z[2], 1e18), z[0] - z[1] / 1000)
    S = sorted((z[1] / 1000 + off[z[2]], z[3], z[4]) for z in fol); ts = [s[0] for s in S]
    sp = []
    f = csv.reader(open(os.path.join(D, "raw.csv"))); h = next(f); ix = {k: i for i, k in enumerate(h)}
    for r in f:
        if r[0] == n:
            try:
                sp.append((float(r[1]), abs(float(r[ix["v_cms"]]) / 10.8)))
            except ValueError:
                pass
    sp.sort(); spt = [q[0] for q in sp]
    C = [(float(r["t"]), float(r["x_cm"]), float(r["y_cm"])) for r in csv.DictReader(open(os.path.join(D, "camera_track.csv")))
         if r["robot"] == n and r["cam"] == cam][::2]
    out = []
    for sh in shifts:
        d = []
        for t, x, y in C:
            k = bisect.bisect_left(spt, t)
            if k >= len(spt) or sp[k][1] < 2.0:
                continue
            tt = t + sh; i = bisect.bisect_right(ts, tt)
            if i == 0 or i >= len(ts) or ts[i] - ts[i - 1] > 0.6:
                continue
            a, b = S[i - 1], S[i]; fr = (tt - a[0]) / max(1e-6, b[0] - a[0])
            d.append(math.hypot(a[1] + fr * (b[1] - a[1]) - x, a[2] + fr * (b[2] - a[2]) - y))
        out.append(st.median(d) if d else float("nan"))
    return out


shifts = [x / 10 for x in range(-4, 13)]
fig, axs = plt.subplots(1, 2, figsize=(10, 4.4), sharey=True)
curves = {}
for ax, D, lab in ((axs[0], E29, "e29 run (13:12)"), (axs[1], E30, "e30 run (19:36)")):
    for cam, ls in (("overhead", "-"), ("side", "--")):
        for n in ("Left", "Center", "Right"):
            v = shift_curve(D, n, cam, shifts)
            curves["%s %s %s" % (lab, n, cam)] = v
            ax.plot(shifts, v, ls, color=COLR[n], lw=1.4, label="%s, %s camera" % (n, cam))
    ax.axvline(0, color=MUTED, lw=0.8); style(ax)
    ax.set_title(lab, fontsize=9, color=INK, loc="left")
    ax.set_xlabel("seconds added to the camera's time stamp", fontsize=8, color=MUTED)
axs[0].set_ylabel("median cm from the robot's own pose (while driving)", fontsize=8, color=MUTED)
axs[1].legend(fontsize=6.5, frameon=False, ncol=2)
fig.suptitle("Which time each camera's pictures really belong to: best fit at the curve's lowest point", fontsize=10,
             color=INK, x=0.01, ha="left")
fig.subplots_adjust(left=0.08, right=0.99, bottom=0.2, top=0.86, wspace=0.06)
save(fig, "home1210c-problem-chart-overhead-camera-time-offset.png",
     "camera_track.csv against follow.csv on each robot's own clock, while its wheels drove 2 cm/s or more",
     "In the evening run the overhead camera's pictures fit the robots best 0.5-0.6 s after their time stamps; the side camera's fit at 0, and in the afternoon both did.")
json.dump(dict(shifts=shifts, curves=curves), open(os.path.join(os.path.dirname(AJ), "time_offset_curves.json"), "w"), indent=0)


# 3 ---- edge rule's need against the loop's 20 cm, e29 vs e30 (edge_judgement.csv)
def ej(D):
    return [r for r in csv.DictReader(open(os.path.join(D, "edge_judgement.csv"))) if r["need_cm"]]


fig, axs = plt.subplots(1, 2, figsize=(10, 4.2))
bins = [x / 2 for x in range(20, 60)]
for D, k in ((E29, "e29"), (E30, "e30")):
    rows = ej(D)
    axs[0].hist([float(r["need_cm"]) for r in rows], bins=bins, color=RUNC[k], alpha=0.6, density=True,
                label="%s run (%d judgements)" % (k, len(rows)))
    axs[1].hist([float(r["disagree_cm"]) for r in rows], bins=[x / 2 for x in range(0, 30)], color=RUNC[k], alpha=0.6,
                density=True, label="%s run" % k)
axs[0].axvline(CO.INSET, color="#d1495b", lw=1.5); axs[0].text(CO.INSET + 0.2, axs[0].get_ylim()[1] * 0.9, "the loop: 20 cm in", color="#d1495b", fontsize=8)
axs[1].axvline(3.0, color="#d1495b", lw=1.5); axs[1].text(3.1, axs[1].get_ylim()[1] * 0.9, "'unsure' over 3 cm", color="#d1495b", fontsize=8)
axs[0].set_xlabel("cm from the edge the edge rule needed (turn need)", fontsize=8, color=MUTED)
axs[1].set_xlabel("cm between the robot's own pose and the camera's", fontsize=8, color=MUTED)
for ax in axs:
    style(ax); ax.legend(fontsize=7.5, frameon=False); ax.set_ylabel("share of judgements", fontsize=8, color=MUTED)
fig.suptitle("The edge rule against the shared loop: what it needed, and the own-vs-camera gap that fed it", fontsize=10,
             color=INK, x=0.01, ha="left")
fig.subplots_adjust(left=0.07, right=0.99, bottom=0.2, top=0.88, wspace=0.18)
save(fig, "home1210c-problem-chart-edge-need-vs-loop.png", "edge_judgement.csv (each change of a robot's edge state)",
     "On e30 the edge rule needed more than the loop's 20 cm in 16 % of judgements, and the own-vs-camera gap that widens it was twice e29's.")

# 4 ---- where the robots' driving time went: move kinds (e30) and the geometric share on loop / lanes / off
GR = [("on the loop", ("route",)), ("joining the loop", ("route join",)), ("on / joining a lane", ("route lane", "lane join")),
      ("slow crawl back", ("route crawl",)), ("circling in place (fallback)", ("loop",)), ("escape curve (fallback)", ("escape",)),
      ("creeps", ("creep", "creep back")), ("everything else", None)]
cols = ["#257de0", "#8fbce6", "#00798c", "#9bd3ae", "#d1495b", "#edae49", "#9a9a9a", "#d9d9d9"]
fig, axs = plt.subplots(2, 1, figsize=(10, 4.8))
mk = R30["move_time_by_kind_pct"]
used = set(); left = 0.0
for (lab, ks), c in zip(GR, cols):
    v = sum(mk.get(k, 0) for k in ks) if ks else sum(x for k, x in mk.items() if k not in used)
    if ks:
        used |= set(ks)
    axs[0].barh(0, v, left=left, color=c, label=lab); axs[0].text(left + v / 2, 0, "%.0f" % v if v >= 3 else "", ha="center", va="center", fontsize=7.5, color="white")
    left += v
axs[0].set_yticks([0]); axs[0].set_yticklabels(["e30, all robots"], fontsize=8); axs[0].set_xlim(0, 100)
axs[0].legend(fontsize=7, frameon=False, ncol=4, loc="upper center", bbox_to_anchor=(0.5, -0.25))
axs[0].set_title("Share of move time by what the planner sent (moves.csv)", fontsize=9, color=INK, loc="left")
names = ("Left", "Center", "Right"); gk = ("loop", "lane 6 cm", "lane 12 cm", "lane 18 cm", "off")
gc = ("#257de0", "#00798c", "#4aa3a8", "#9bd3ae", "#d9d9d9")
for i, n in enumerate(names):
    left = 0.0
    for k, c in zip(gk, gc):
        v = R30["share_geom_pct"][n].get(k, 0.0)
        axs[1].barh(i, v, left=left, color=c, label=k if i == 0 else None)
        axs[1].text(left + v / 2, i, "%.0f" % v, ha="center", va="center", fontsize=7, color="white" if k != "off" else INK)
        left += v
axs[1].set_yticks(range(3)); axs[1].set_yticklabels(names, fontsize=8); axs[1].set_xlim(0, 100); axs[1].invert_yaxis()
axs[1].legend(fontsize=7, frameon=False, ncol=5, loc="upper center", bbox_to_anchor=(0.5, -0.32))
axs[1].set_title("Share of time where the camera saw it: within 3 cm of the loop, of an inner lane, or off both", fontsize=9, color=INK, loc="left")
for ax in axs:
    style(ax)
axs[1].set_xlabel("% of time", fontsize=8, color=MUTED)
fig.subplots_adjust(left=0.13, right=0.98, bottom=0.17, top=0.93, hspace=1.05)
save(fig, "home1210c-problem-chart-time-on-loop.png", "moves.csv (dur_s by kind) and camera_track.csv; e30_analysis.py",
     "Only about a fifth of the robots' move time was spent on the loop or a lane piece; circling in place and escape curves took half.")

# 5 ---- the drift rate the late-fix rule used against the measured one
fig, ax = plt.subplots(figsize=(8, 4))
for D, k in ((E29, "e29"), (E30, "e30")):
    v = [float(r["rate"]) for r in csv.DictReader(open(os.path.join(D, "late_fix.csv"))) if r.get("rate")]
    ax.hist(v, bins=[x / 20 for x in range(0, 30)], color=RUNC[k], alpha=0.6, label="%s run (%d late-fix rows)" % (k, len(v)))
ax.axvline(0.113, color="#d1495b", lw=1.5); ax.text(0.125, ax.get_ylim()[1] * 0.9, "measured drift 0.113 cm per cm", color="#d1495b", fontsize=8)
style(ax); ax.legend(fontsize=8, frameon=False)
ax.set_xlabel("drift rate the late-fix rule used (cm of error per cm driven)", fontsize=8, color=MUTED)
ax.set_ylabel("late-fix rows", fontsize=8, color=MUTED)
ax.set_title("The late-fix rule's drift rate: the odometry-trust record, not the measured 0.113", fontsize=10, color=INK, loc="left")
fig.subplots_adjust(left=0.09, right=0.98, bottom=0.2, top=0.9)
save(fig, "home1210c-problem-chart-late-fix-drift-rate.png", "late_fix.csv (rate column)",
     "The rule slowed the robots on a rate of 0.3-1.1 cm per cm, three to ten times the drift measured between camera fixes.")

# 6 ---- nearest pair distance, cumulative, e29 vs e30
fig, ax = plt.subplots(figsize=(8, 4))
for D, k in ((E29, "e29"), (E30, "e30")):
    cam = collections.defaultdict(list)
    for r in csv.DictReader(open(os.path.join(D, "camera_track.csv"))):
        cam[r["robot"]].append((float(r["t"]), float(r["x_cm"]), float(r["y_cm"])))
    for n in cam:
        cam[n].sort()
    ts = {n: [z[0] for z in v] for n, v in cam.items()}
    t0 = max(v[0][0] for v in cam.values()); t1 = min(v[-1][0] for v in cam.values())
    mins = []
    t = t0
    while t < t1:
        P = []
        for n in ("Left", "Center", "Right"):
            i = bisect.bisect_right(ts[n], t) - 1
            if i >= 0 and t - cam[n][i][0] <= 1.0:
                P.append(cam[n][i][1:])
        if len(P) == 3:
            mins.append(min(math.dist(P[a], P[b]) for a, b in ((0, 1), (0, 2), (1, 2))))
        t += 0.5
    mins.sort()
    ax.plot(mins, [100 * (i + 1) / len(mins) for i in range(len(mins))], color=RUNC[k], lw=2, label="%s run" % k)
ax.axvline(40, color="#d1495b", lw=1); ax.text(41, 5, "40 cm", color="#d1495b", fontsize=8)
style(ax); ax.legend(fontsize=8, frameon=False); ax.set_xlim(0, 120)
ax.set_xlabel("distance between the two closest robots' middles (cm)", fontsize=8, color=MUTED)
ax.set_ylabel("% of time at or under", fontsize=8, color=MUTED)
ax.set_title("How close the nearest two robots were, over each run", fontsize=10, color=INK, loc="left")
fig.subplots_adjust(left=0.09, right=0.98, bottom=0.2, top=0.9)
save(fig, "home1210c-problem-chart-nearest-pair-distance.png", "camera_track.csv every 0.5 s (each robot's newest sighting within 1 s)",
     "On e30 the closest two robots were under 40 cm apart 45 % of the time, against 9 % on e29.")
