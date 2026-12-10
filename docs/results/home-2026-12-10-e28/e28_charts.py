#!/usr/bin/env python3
# Home free roam 10 Dec 2026 (run 20261210-090937-freeroam, e28 on the Pi, firmware 2026-12-09e28): the report's charts.
# usage: python3 -I e28_charts.py RUN_DIR STOPS_SCRIPT_DIR OUT_DIR
#   STOPS_SCRIPT_DIR: the folder holding stops_e28.py (its stand rules are reused, not copied).
# v1 2026-12-10: first version. Read only.
#   timeline  each robot's 63 min: wheels moving, or standing coloured by cause (stops_e28.py's rules, grouped); Right's
#             tilt; the 10:17 lift; under it the planner pass (pi_monitor.csv) and how late fixes reach the planner
#             (camera.csv)
#   ranked    robot-seconds standing by cause, stacked by robot (stops_e28.py)
#   profile   pass_profile.txt: where the slow planner passes spent their time, by stage
#   right     Right's chain to the bottom edge: its middle's distance from the bottom side by the camera and by its own
#             pose, its own heading against the camera's motion heading, and what the run did
#   learned   calib_learn.csv: the learned gyro and wheel scales against the in-force values and the 5 Dec history,
#             with the gyro converted to the firmware's units (library yaw = 0.917 x the gyro rate, measured here)
import csv, sys, os, re, json, runpy, collections, bisect
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt

D, SD, OUT = sys.argv[1], sys.argv[2], sys.argv[3]
T0 = 1796912096.1            # the screen's run time 0 (09:14:55.4 local)
LOCAL0 = 9 * 3600 + 14 * 60 + 55.4
SRC = "run 20261210-090937-freeroam; e28_charts.py v1"
INK, MUTED, GRID = "#191919", "#666666", "#e6e6e6"
COLR = {"Left": "#257de0", "Center": "#f47230", "Right": "#00b894"}
rd = lambda f: list(csv.DictReader(open(os.path.join(D, f), newline="")))


def style(ax):
    ax.tick_params(labelsize=8, colors=MUTED); [sp.set_visible(False) for sp in ax.spines.values()]


def hhmm(s):
    s = LOCAL0 + s
    return "%02d:%02d" % (s // 3600, (s % 3600) // 60)


# ---- stands by cause: run stops_e28.py's own code (same rules) and keep its stretches
sys.argv = ["stops_e28.py", D, "-"]
import io, contextlib
buf = io.StringIO()
with contextlib.redirect_stdout(buf):
    G = runpy.run_path(os.path.join(SD, "stops_e28.py"))
GROUP = [  # (label, colour, causes)
    ("waiting for the Pi's next pass (no reason, or the piece ran out)", "#7a52c7",
     ("waiting for the next pass (no reason logged)", "planner horizon ran out (piece ended before the next pass)")),
    ("hazard stop after real moves were counted 'did not move' (0.00 s)", "#dc3c3d",
     ("hazard stop after moves miscounted 'done in 0.00 s'",)),
    ("watchdog cut (a pass longer than the link's grace)", "#f2a600", ("watchdog cut (pass longer than the link's grace)",)),
    ("no curve fits from a stand", "#9a9a9a", ("no curve fits from a stand",)),
    ("hung: tilt recovery and hung tries", "#191919", ("hung: tilt recovery and hung tries",)),
    ("unsure near an edge: holds", "#c98b2e", ("unsure near an edge: holds (belief vs camera)",)),
    ("everything else", "#c9c9c9", ()),
]
cmap = {}
for lab, col, cs in GROUP:
    for c in cs: cmap[c] = (lab, col)

seg = {}
for n in G["NAMES"]:
    s = []
    for a, b in G["stands"][n]:
        c, _ = G["cause"](n, a, b)
        s.append((a, b, cmap.get(c, GROUP[-1][:2])[1]))
    seg[n] = s

# ---- chart 1: timeline
fig, (a, b, c) = plt.subplots(3, 1, figsize=(11.5, 8.4), sharex=True, gridspec_kw={"height_ratios": [2.2, 1.2, 1.1],
                                                                                    "hspace": 0.95})
NAMES = ("Left", "Center", "Right")
t_lo, t_hi = G["T_START"] - T0, G["T_END"] - T0
for i, n in enumerate(NAMES):
    a.barh(i, (t_hi - t_lo) / 60, left=t_lo / 60, color="#257de0", height=0.6, linewidth=0)
    for s_, e_, col in seg[n]:
        a.barh(i, (e_ - s_) / 60, left=(s_ - T0) / 60, color=col, height=0.6, linewidth=0)
    for s_, e_ in G["tilts"][n]:
        a.plot([(s_ - T0) / 60, (e_ - T0) / 60], [i - 0.42, i - 0.42], color=INK, lw=3.2, solid_capstyle="butt")
lift = 3749.0
for ax in (a, b, c): ax.axvline(lift / 60, color=MUTED, lw=0.8, ls="--")
a.text(lift / 60, -0.95, "Nick lifts Right back on (10:17:24)  ", fontsize=7.5, color=INK, ha="right")
a.text(2566.8 / 60, -0.95, " Right tilts (09:57:42)", fontsize=7.5, color=INK, ha="left")
a.axvline(2566.8 / 60, color=MUTED, lw=0.8, ls=":")
a.set_yticks([0, 1, 2], NAMES); a.set_ylim(2.55, -1.2); a.set_xlim(0, t_hi / 60 + 0.5)
a.barh(-9, 0, color="#257de0", label="wheels moving (driving or turning)")
for lab, col, _ in GROUP: a.barh(-9, 0, color=col, label="standing: " + lab)
a.plot([], [], color=INK, lw=3.2, label="tilted over 4 deg (own pitch and roll)")
a.legend(ncol=3, fontsize=6.8, loc="upper center", bbox_to_anchor=(0.5, -0.06), frameon=False)
a.set_title("Each robot's 63 minutes: moving (blue) or standing, coloured by why it stood", fontsize=9.5, loc="left",
            color=INK)
pm = [q for q in rd("pi_monitor.csv") if q["loop_work_ms_p50"] and float(q["t"]) >= T0]
b.plot([(float(q["t"]) - T0) / 60 for q in pm], [float(q["loop_work_ms_p50"]) / 1000 for q in pm], color=INK, lw=0.6,
       label="planner pass (pi_monitor.csv, every 2 s)")
b.axhline(3.0, color="#dc3c3d", ls="-.", lw=0.9, label="link heartbeat grace, 3 s")
b.axhline(0.05, color="#257de0", ls=":", lw=1.0, label="aim 0.05 s")
b.set_yscale("log"); b.set_ylabel("seconds", fontsize=8, color=MUTED)
b.set_title("How long one planner pass took", fontsize=9.5, loc="left", color=INK)
b.legend(ncol=3, fontsize=7, loc="lower right", bbox_to_anchor=(1.0, 1.0), frameon=False)
cam = rd("camera.csv")
c.plot([(float(q["t"]) - T0) / 60 for q in cam], [float(q["delay_med_s"]) for q in cam], color=INK, lw=0.9,
       label="median (camera.csv)")
c.axhline(1.0, color="#dc3c3d", ls="-.", lw=0.9, label="robots refuse a fix older than about 1.0-1.6 s")
c.set_ylabel("seconds", fontsize=8, color=MUTED)
c.set_xlabel("minutes since 09:14:55 (run time 0 on the screen)", fontsize=8, color=MUTED)
c.set_title("How late a camera fix reaches the planner (picture to planner)", fontsize=9.5, loc="left", color=INK)
c.legend(ncol=2, fontsize=7, loc="upper right", frameon=False)
for ax in (a, b, c): style(ax)
for ax in (b, c): ax.grid(axis="y", color=GRID, lw=0.6)
fig.suptitle("Home free roam 10 Dec 09:15-10:18 (e28, three robots on firmware 2026-12-09e28)", fontsize=10.5, x=0.06,
             ha="left", color=INK)
fig.text(0.01, 0.005, "Measured: raw.csv (wheels), follow.csv, step.csv, zeros.csv, breaks.csv, events.csv, "
         "pi_monitor.csv, camera.csv. Stand rules: stops_e28.py v1. " + SRC, fontsize=6.8, color=MUTED)
fig.subplots_adjust(left=0.07, right=0.985, top=0.93, bottom=0.07)
fig.savefig(os.path.join(OUT, "home1210-problem-chart-timeline-stands-by-cause.png"), dpi=90)

# ---- chart 2: ranked causes
res = collections.defaultdict(collections.Counter)
for n in G["NAMES"]:
    for a_, b_ in G["stands"][n]:
        cc, _ = G["cause"](n, a_, b_)
        lab = cmap.get(cc, (None,))[0]
        if lab is None or lab == "everything else":
            lab = {"never-still creep pauses": "never-still creep pauses", "halts (off plan, timed out, bubble)": "halts",
                   "waiting for fixes / identity": "waiting for fixes / identity",
                   "heading checks": "heading checks", "rescue-edge (e28) ladder steps": "rescue-edge (e28) steps"
                   }.get(cc, "other (start, veer, ladder, back-off, reflex)")
        res[lab][n] += b_ - a_
order = sorted(res, key=lambda k: sum(res[k].values()))
fig, ax = plt.subplots(figsize=(9.6, 5.4))
left = [0.0] * len(order)
for n in NAMES:
    vals = [res[k][n] / 60 for k in order]
    ax.barh(range(len(order)), vals, left=left, color=COLR[n], label=n, height=0.62, edgecolor="white", linewidth=0.6)
    left = [l + v for l, v in zip(left, vals)]
for i, k in enumerate(order):
    ax.text(left[i] + 0.4, i, "%.0f min" % left[i], va="center", fontsize=7.5, color=INK)
ax.set_yticks(range(len(order)), order, fontsize=8)
ax.set_xlabel("robot-minutes standing (63 min x 3 robots = 189 robot-minutes in all)", fontsize=8, color=MUTED)
ax.set_title("Why the robots stood still between moves, 10 Dec (e28)", fontsize=9.5, loc="left", color=INK)
ax.legend(fontsize=8, frameon=False, loc="lower right"); ax.grid(axis="x", color=GRID, lw=0.6); style(ax)
fig.text(0.01, 0.01, "Measured: stands from raw.csv (wheels under 1 cm/s and 4 deg/s for 0.5 s or more); cause from "
         "follow.csv, step.csv, breaks.csv, zeros.csv, events.csv (stops_e28.py v1). " + SRC, fontsize=6.5, color=MUTED)
fig.subplots_adjust(left=0.37, right=0.97, top=0.92, bottom=0.13)
fig.savefig(os.path.join(OUT, "home1210-problem-chart-stands-ranked-by-cause.png"), dpi=90)

# ---- chart 3: pass profile
prof = {}
for line in open(os.path.join(D, "pass_profile.txt")):
    m = re.match(r"\s*([0-9.]+) %\s+([0-9.]+) %\s+(\S+) (\S+)", line)
    if m: prof[m.group(3) + " " + m.group(4)] = (float(m.group(1)), float(m.group(2)))
P = lambda k: prof.get(k, (0.0, 0.0))
drain, rawf, drain_own = P("freeroam.py:482 drain")[0], P("freeroam.py:624 raw_to_filter")[0], P("freeroam.py:482 drain")[1]
fixes, fixes_own = P("freeroam.py:705 fixes")[0], P("freeroam.py:705 fixes")[1]
onfix, ctim, tlf = P("freeroam_core.py:1436 on_fix")[0], P("freeroam_core.py:2270 camera_timing")[0], P("tracking_layer.py:531 feed")[0]
tick, pick, edge, dist, traj, spd = (P("freeroam_core.py:10663 tick")[0], P("freeroam_core.py:9360 pick_curve")[0],
                                     P("freeroam_core.py:6169 edge_ok")[0], P("proven_workspace.py:339 dist_v")[1],
                                     P("freeroam_core.py:721 curve_traj")[0], P("freeroam_core.py:9426 speed_limit")[0])
rows = [  # (label, share, stage)
    ("robot rows: each RAW row through the robot's filter (raw_to_filter, EKF)", rawf, "reading the robots"),
    ("robot rows: parsing in the drain loop itself", drain_own, "reading the robots"),
    ("robot rows: everything else in the drain", max(0.0, drain - rawf - drain_own), "reading the robots"),
    ("camera fixes: on_fix (filter fix, steady learner, slip watch)", onfix, "reading the camera"),
    ("camera fixes: camera_timing (medians and percentiles per fix)", ctim, "reading the camera"),
    ("camera fixes: tracking layer and the rest", max(0.0, fixes - onfix - ctim), "reading the camera"),
    ("planning: curve search, edge checks (edge_ok)", edge, "planning"),
    ("planning: curve search, trajectories and speed limits", max(0.0, pick - edge), "planning"),
    ("planning: everything else in the tick", max(0.0, tick - pick), "planning"),
]
scol = {"reading the robots": "#7a52c7", "reading the camera": "#257de0", "planning": "#00b894"}
fig, ax = plt.subplots(figsize=(9.6, 4.8))
for i, (lab, v, stg) in enumerate(rows[::-1]):
    ax.barh(i, v, color=scol[stg], height=0.62)
    ax.text(v + 0.4, i, "%.1f %%" % v, va="center", fontsize=7.5, color=INK)
ax.set_yticks(range(len(rows)), [r[0] for r in rows[::-1]], fontsize=7.6)
for stg, col in scol.items():
    tot = sum(r[1] for r in rows if r[2] == stg)
    ax.barh(-9, 0, color=col, label="%s: %.0f %%" % (stg, tot))
ax.set_ylim(-0.6, len(rows) - 0.4)
ax.legend(fontsize=8, frameon=False, loc="lower right")
ax.set_xlabel("share of the slow passes' stack samples (%)", fontsize=8, color=MUTED)
ax.set_title("Where a slow planner pass spends its time (729 passes over 0.5 s; 69,339 samples)", fontsize=9.5,
             loc="left", color=INK)
ax.grid(axis="x", color=GRID, lw=0.6); style(ax)
fig.text(0.01, 0.01, "Measured: pass_profile.txt (pass-profile-2026-12-09a, the planner thread's stack every 0.05 s); "
         "the rows are its own and child functions, split so they do not overlap. " + SRC, fontsize=6.5, color=MUTED)
fig.subplots_adjust(left=0.42, right=0.97, top=0.92, bottom=0.14)
fig.savefig(os.path.join(OUT, "home1210-problem-chart-pass-profile-stages.png"), dpi=90)

# ---- chart 4: Right's chain to the bottom edge
cam = [(float(r["t"]) - T0, float(r["y"])) for r in rd("bridge/track.csv") if r["robot"] == "Right" and r["status"] == "seen"]
own = [(float(r["t_recv"]) - T0, float(r["y_cm"]), float(r["th_deg"])) for r in rd("follow.csv")
       if r["robot"] == "Right" and r["state"] != "nopose"]
mh = [(float(r["t"]) - T0, float(r["th"]), float(r["err_own"])) for r in rd("motion_heading.csv") if r["robot"] == "Right"]
ev = rd("events.csv")
W0, W1 = 800, 3790
fig, (a, b) = plt.subplots(2, 1, figsize=(11.0, 6.4), sharex=True, gridspec_kw={"hspace": 0.45})
a.plot([t / 60 for t, y in cam if W0 <= t <= W1], [y for t, y in cam if W0 <= t <= W1], ".", ms=1.2, color=INK,
       label="camera: its middle's distance from the bottom side (bridge/track.csv)")
a.plot([t / 60 for t, y, _ in own if W0 <= t <= W1], [y for t, y, _ in own if W0 <= t <= W1], color="#00b894", lw=0.7,
       label="its own pose (follow.csv)")
a.axhline(6.7, color="#dc3c3d", ls="-.", lw=0.8, label="half its diagonal (6.7 cm): a corner can be over")
a.axhline(0, color=MUTED, lw=0.6)
fs = [float(r["t"]) - T0 for r in ev if r["robot"] == "Right" and r["kind"] == "front stop"]
a.plot([t / 60 for t in fs if W0 <= t <= W1], [-6] * len([t for t in fs if W0 <= t <= W1]), "|", color="#f47230", ms=7,
       label="its own edge guard stops a step (35 times)")
cr = [float(r["t"]) - T0 for r in ev if r["robot"] == "Right" and r["kind"] == "creeps"]
a.plot([t / 60 for t in cr if W0 <= t <= W1], [-10] * len([t for t in cr if W0 <= t <= W1]), "|", color="#7a52c7", ms=7,
       label="a never-still creep 'toward the middle' is sent")
a.set_ylim(-13, 60); a.set_ylabel("cm from the bottom side", fontsize=8, color=MUTED)
a.set_title("Right's walk to the bottom side: where it was (camera) against where it believed it was", fontsize=9.5,
            loc="left", color=INK)
a.legend(fontsize=7, frameon=False, loc="upper right", ncol=2)
for t, lab in ((2566.8, "tilted 09:57"), (3749.0, "lifted 10:17")):
    for ax in (a, b): ax.axvline(t / 60, color=MUTED, lw=0.8, ls="--")
    a.text(t / 60, 30, " " + lab, fontsize=7.5, color=INK)
b.plot([t / 60 for t, th, e in mh if W0 <= t <= W1], [abs(((e + 180) % 360) - 180) for t, th, e in mh if W0 <= t <= W1],
       "o", ms=3.5, color="#dc3c3d", label="how far its own heading was from the heading the camera saw it drive "
       "(motion_heading.csv)")
b.axhline(30, color=MUTED, ls=":", lw=0.8, label="30 deg")
b.set_ylim(0, 185); b.set_ylabel("degrees off", fontsize=8, color=MUTED)
b.set_xlabel("minutes since 09:14:55 (run time 0 on the screen)", fontsize=8, color=MUTED)
b.set_title("Its own heading against the camera's (points during the hang are wheel spin and short moves)",
            fontsize=9.5, loc="left", color=INK)
b.legend(fontsize=7, frameon=False, loc="lower right")
for ax in (a, b): style(ax); ax.grid(axis="y", color=GRID, lw=0.6)
fig.text(0.01, 0.005, "Measured: bridge/track.csv, follow.csv, motion_heading.csv, events.csv. " + SRC, fontsize=6.8,
         color=MUTED)
fig.subplots_adjust(left=0.07, right=0.985, top=0.94, bottom=0.1)
fig.savefig(os.path.join(OUT, "home1210-problem-chart-right-walk-to-the-bottom-side.png"), dpi=90)

# ---- chart 5: learned values against in force and history
cl = rd("calib_learn.csv")
YAW_PER_RATE = 0.917     # measured in this run: library yaw / integrated gyro rate, median of 322 turns (report, 6)
fig, (a, b) = plt.subplots(1, 2, figsize=(11.0, 4.6))
for n in NAMES:
    q = [r for r in cl if r["robot"] == n and int(r["n_A"] or 0) >= 1]
    if not q: continue
    ts = [(float(r["t"]) - T0) / 60 for r in q]
    g = [float(r["gyro_scale"]) for r in q]
    a.plot(ts, g, color=COLR[n], lw=1.4, label="%s as learned (gyro-rate units)" % n)
    a.plot(ts, [v / YAW_PER_RATE for v in g], color=COLR[n], lw=1.0, ls="--", label="%s converted to the firmware's units" % n)
    b.plot(ts, [float(r["wheel_scale"]) for r in q], color=COLR[n], lw=1.4, label=n)
    sd = [float(r["wheel_scale_sd"]) for r in q]
    b.fill_between(ts, [float(r["wheel_scale"]) - s for r, s in zip(q, sd)], [float(r["wheel_scale"]) + s for r, s in zip(q, sd)],
                   color=COLR[n], alpha=0.12, linewidth=0)
a.axhspan(1.06, 1.085, color="#9a9a9a", alpha=0.25, label="5 Dec history range (1.06-1.085)")
a.axhline(1.075, color=INK, lw=0.9, ls="-.", label="in force on the robots (1.075)")
b.axhspan(1.00, 1.03, color="#9a9a9a", alpha=0.25, label="5 Dec history range (1.00-1.03)")
b.axhline(0.979, color=INK, lw=0.9, ls="-.", label="in force on the robots (0.979)")
a.set_title("gyro_scale: learned, and converted to what the firmware multiplies", fontsize=9, loc="left", color=INK)
b.set_title("wheel_scale (forward), shading = one standard deviation", fontsize=9, loc="left", color=INK)
for ax in (a, b):
    ax.set_xlabel("minutes since 09:14:55", fontsize=8, color=MUTED); style(ax); ax.grid(axis="y", color=GRID, lw=0.6)
    ax.legend(fontsize=6.6, frameon=False, loc="lower right")
a.set_ylim(0.9, 1.16); b.set_ylim(0.93, 1.07)
a.legend(fontsize=6.6, frameon=False, loc="center right")
fig.text(0.01, 0.01, "Measured: calib_learn.csv (rows with at least one camera leg); conversion factor 0.917 measured from "
         "raw.csv in this run. " + SRC, fontsize=6.6, color=MUTED)
fig.subplots_adjust(left=0.06, right=0.985, top=0.9, bottom=0.16, wspace=0.18)
fig.savefig(os.path.join(OUT, "home1210-problem-chart-learned-values-vs-in-force.png"), dpi=90)
print("charts written to", OUT)
