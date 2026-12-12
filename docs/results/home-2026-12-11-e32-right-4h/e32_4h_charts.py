#!/usr/bin/env python3
# Home free roam 11 Dec 2026 19:05 (e32, Right alone, 4 h): the report's charts. Read only (writes PNGs).
# usage: python3 -I e32_4h_charts.py RUN_DIR OUT_DIR      (reads e32_4h.json beside this script)
# v1 2026-12-11: first version. Four charts, home1211c-*: time by kind of move per half hour; the five STALL calls'
#   wheel speeds; one-wheel stops against the guard's 1.0 s; accuracy and camera clocks per 10 min.
#   Colours: the reference categorical order (blue, orange, aqua, grey), text in grey inks.
import sys, os, csv, json, math, bisect
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
R, OUT = sys.argv[1], sys.argv[2]
HERE = os.path.dirname(os.path.abspath(__file__))
J = json.load(open(os.path.join(HERE, "e32_4h.json")))
t0 = J["t0"]
RUN = J["run"]
B1, O2, A3, TX, TX2, GR = "#257de0", "#f47230", "#00b894", "#191919", "#666666", "#b5b5b5"
plt.rcParams.update({"font.size": 9, "axes.edgecolor": "#bbbbbb", "axes.labelcolor": TX2, "xtick.color": TX2,
                     "ytick.color": TX2, "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True,
                     "grid.color": "#eeeeee"})


def save(fig, name):
    fig.savefig(os.path.join(OUT, name), dpi=110, bbox_inches="tight")
    plt.close(fig)


# 1 ---------------------------------------------------------------- time by kind of move per half hour
W = J["windows_30min"]
lab = [w["window"].replace(" min", "") for w in W]
cats = [("roaming", "roaming pieces (route, lane, join, crawl, loop)", B1), ("escape", "escape curves", A3),
        ("creep/rescue", "heading-check creeps and self-rescue out-and-backs", O2), ("other", "other moves", GR)]
fig, ax = plt.subplots(figsize=(7.4, 4.2))
bot = [0.0] * len(W)
for k, name, col in cats:
    v = [w["moves_pct"].get(k, 0.0) or 0.0 for w in W]
    ax.bar(lab, v, bottom=bot, color=col, label=name, width=0.7, edgecolor="white", linewidth=0.6)
    bot = [a + b for a, b in zip(bot, v)]
ax.plot(lab, [w["driving_pct"] for w in W], color=TX, marker="o", lw=1.4, label="own wheels at 1 cm/s or more")
ax.axvline(1.75, color=TX2, ls="--", lw=1)
ax.text(1.8, 103, "67.6 min: heading check stuck", color=TX2, fontsize=8)
ax.set_ylim(0, 112)
ax.set_ylabel("share of the half hour (%)")
ax.set_xlabel("minutes since the roam started")
ax.legend(frameon=False, fontsize=7.5, loc="lower left")
ax.set_title("What Right did each half hour of the 4-hour run\n(source: %s moves.csv dur_s by kind; raw.csv wheel speed)"
             % RUN, fontsize=9, color=TX)
save(fig, "home1211c-problem-chart-four-hours-roaming-then-stuck.png")

# raw rows for 2 and 3
raw = []
with open(os.path.join(R, "raw.csv")) as f:
    rr = csv.reader(f)
    ix = {k: i for i, k in enumerate(next(rr))}
    for r in rr:
        try:
            raw.append((float(r[1]), float(r[ix["wl_rpm"]]), float(r[ix["wr_rpm"]]), float(r[ix["w_dps"]]) / 1.08))
        except (ValueError, IndexError):
            pass
raw.sort()
rt = [z[0] for z in raw]

# 2 ---------------------------------------------------------------- the five STALL calls
S = J["stalls"]
fig, axs = plt.subplots(1, len(S), figsize=(11, 3.2), sharey=True)
for ax, s in zip(axs, S):
    ts = t0 + s["run_s"]
    lo, hi = bisect.bisect_left(rt, ts - 3.0), bisect.bisect_right(rt, ts + 0.8)
    x = [z[0] - ts for z in raw[lo:hi]]
    ax.plot(x, [z[1] for z in raw[lo:hi]], color=O2, lw=1.5, label="left wheel rpm (called stalled)")
    ax.plot(x, [z[2] for z in raw[lo:hi]], color=B1, lw=1.5, label="right wheel rpm")
    ax.plot(x, [z[3] for z in raw[lo:hi]], color=GR, lw=1.0, ls="--", label="gyro turn rate deg/s")
    ax.axvline(0, color=TX, lw=0.8)
    ax.axvspan(-1.0, 0, color="#f4723022")
    ax.set_title("%.1f min (%s)" % (s["min"], s["move_logged"]), fontsize=8.5, color=TX)
    ax.set_xlabel("s from the STALL call")
axs[0].set_ylabel("rpm / deg per s")
axs[0].legend(frameon=False, fontsize=7, loc="lower left")
fig.suptitle("Every STALL call: the left wheel was the still inner wheel of a pivot, and turned again at once after it\n"
             "(source: %s stalls.csv, raw.csv wl_rpm / wr_rpm / w_dps; shaded: the guard's 1.0 s)" % RUN,
             fontsize=9, color=TX, y=1.06)
save(fig, "home1211c-problem-chart-false-stall-calls-inner-wheel.png")

# 3 ---------------------------------------------------------------- one-wheel stops against the guard
ep, curk, curt = [], None, None
for z in raw:
    if not t0 <= z[0] <= t0 + J["span_s"]:
        continue
    k = "left" if abs(z[1]) < 1.0 and abs(z[2]) >= 3.0 else ("right" if abs(z[2]) < 1.0 and abs(z[1]) >= 3.0 else None)
    if k != curk:
        if curk is not None and z[0] - curt >= 0.2:
            ep.append((curk, z[0] - curt))
        curk, curt = k, z[0]
fig, ax = plt.subplots(figsize=(6.6, 3.8))
bins = [0.2 + 0.1 * i for i in range(15)]
ax.hist([[d for k, d in ep if k == "left"], [d for k, d in ep if k == "right"]], bins=bins, stacked=True,
        color=[O2, B1], label=["left wheel still, right turning", "right wheel still, left turning"])
ax.axvline(1.0, color=TX, ls="--", lw=1)
ax.text(1.02, ax.get_ylim()[1] * 0.9, "e32 guard acts at 1.0 s", color=TX, fontsize=8)
ax.set_yscale("log")
ax.set_xlabel("how long one wheel read under 1 rpm while the other turned 3 rpm or more (s)")
ax.set_ylabel("stretches (log scale)")
ax.legend(frameon=False, fontsize=8)
ax.set_title("One-wheel stops of a healthy robot over 4 h\n(source: %s raw.csv wl_rpm / wr_rpm)" % RUN,
             fontsize=9, color=TX)
save(fig, "home1211c-problem-chart-healthy-one-wheel-stops-vs-guard.png")

# 4 ---------------------------------------------------------------- accuracy and clocks per 10 min
A = J["accuracy_10min"]
C = J["clock_10min"]
ks = list(A.keys())
mid = [int(k.split("-")[0]) + 5 for k in ks]
fig, (a1, a2) = plt.subplots(2, 1, figsize=(7.6, 5.6), sharex=True, gridspec_kw=dict(height_ratios=[1.2, 1]))
a1.plot(mid, [A[k]["overhead"]["within"] for k in ks], color=B1, marker="o", ms=3, label="overhead camera")
a1.plot(mid, [A[k]["side"]["within"] for k in ks], color=O2, marker="o", ms=3, label="side camera")
a1.axhline(99, color=TX2, ls=":", lw=1)
a1.text(2, 96, "99 % target", color=TX2, fontsize=8)
a1.set_ylabel("sightings within half a body\nof its own pose (%)")
a1.legend(frameon=False, fontsize=8, loc="lower left")
a1.set_ylim(40, 101)
kc = list(C.keys())
mc = [int(k.split("-")[0]) + 5 for k in kc]
a2.plot(mc, [C[k]["live_overhead_med"] for k in kc], color=B1, marker="o", ms=3, label="overhead offset applied live (s)")
a2.plot(mc, [C[k]["measured_overhead_minus_side_med"] for k in kc], color=A3, marker="o", ms=3,
        label="overhead offset measured afterwards (s)")
a2.plot(mc, [-C[k]["one_clock_applied"] for k in kc], color=O2, lw=1.6, label="one camera clock applied (s, sign flipped)")
a2.plot(mc, [-(C[k]["one_clock_seen_med"] or 0) for k in kc], color=O2, lw=1, ls=":",
        label="one camera clock fit, not yet applied (s, sign flipped)")
a2.set_ylabel("seconds")
a2.set_xlabel("minutes since the roam started")
a2.legend(frameon=False, fontsize=7, loc="upper left")
a1.set_title("Camera accuracy and the two camera clocks, per 10 minutes\n(source: %s camera_track.csv against follow.csv; "
             "camera.csv; events.csv 'camera clock')" % RUN, fontsize=9, color=TX)
save(fig, "home1211c-problem-chart-camera-clock-jump-accuracy.png")
print("ok")
