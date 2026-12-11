#!/usr/bin/env python3
# Home free roam 10-11 Dec 2026, battery-out run (20261210-214834-freeroam): charts for the report. Read only.
# usage: python3 -I battery_charts.py RUN_DIR HOURS_JSON CAMERAS_JSON OUT_DIR
#   HOURS_JSON: hours.py output; CAMERAS_JSON: cameras.py output (0 to 11792 s)
# v1 2026-12-11: first version. Colours: the repo's robot colours (Left #257de0, Center #f47230, Right #00b894),
#   checked with the dataviz validator (all checks pass; contrast under 3:1 for orange and green, so every line is
#   named at its end and every chart has a plain sentence under it).
import csv, sys, os, json, collections, math, statistics as st
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
D, HJ, CJ, OUT = sys.argv[1:5]
T0 = json.load(open(os.path.join(D, "session.json")))["start_unix"]
INK, MUTED, GRID = "#191919", "#666666", "#e6e6e6"
COLR = {"Left": "#257de0", "Center": "#f47230", "Right": "#00b894"}
NAMES = ("Left", "Center", "Right")
H = json.load(open(HJ)); C = json.load(open(CJ))
os.makedirs(OUT, exist_ok=True)


def style(ax):
    ax.tick_params(labelsize=8, colors=MUTED); [sp.set_visible(False) for sp in ax.spines.values()]
    ax.grid(color=GRID, lw=0.6); ax.set_axisbelow(True)


def save(fig, name, src, sentence):
    fig.text(0.01, 0.012, "Data: " + src + ".   " + sentence, fontsize=7.5, color=MUTED, ha="left", va="bottom", wrap=True)
    fig.savefig(os.path.join(OUT, name), dpi=100); plt.close(fig); print("wrote", name)


def hrs(t):
    return (t - T0) / 3600.0


# 1 ---- battery over the night, with when each robot parked and when it went quiet
bt = collections.defaultdict(list)
for r in csv.DictReader(open(os.path.join(D, "battery.csv"))):
    bt[r["robot"]].append((hrs(float(r["t"])), float(r["pct"])))
fig, ax = plt.subplots(figsize=(10, 4.8)); style(ax)
park = {"Left": 11792, "Right": 12128}
for n in NAMES:
    v = bt[n]
    ax.plot([a for a, b in v], [b for a, b in v], color=COLR[n], lw=2)
    ax.text(v[-1][0] + 0.05, v[-1][1] + (1.5 if n == "Center" else -2.5 if n == "Left" else 0.5), n, color=INK, fontsize=8)
    if n in park:
        ax.plot([park[n] / 3600], [10], "o", ms=8, color=COLR[n], mec="white", mew=2)
ax.axhline(10, ls="--", color=MUTED, lw=1); ax.text(0.05, 11, "battery floor 10 %: park", fontsize=8, color=MUTED)
ax.axvline(2036 / 3600, color=COLR["Center"], lw=1, ls=":")
ax.text(2036 / 3600 + 0.05, 64, "Center's right wheel\nstops turning (22:27)", fontsize=8, color=INK)
ax.text(3.35, 20, "Left and Right park (dots);\nparked, they still drain\nabout 14 % an hour", fontsize=8, color=INK)
ax.text(4.45, 8, "Center never parks", fontsize=8, color=INK)
ax.set_xlabel("hours since the start (21:53)", fontsize=9, color=MUTED); ax.set_ylabel("battery %", fontsize=9, color=MUTED)
ax.set_xlim(0, 4.9); ax.set_ylim(0, 72)
ax.set_title("Battery charge per robot over the night", fontsize=11, color=INK, loc="left")
fig.subplots_adjust(bottom=0.2)
save(fig, "battery-problem-chart-battery-over-the-night.png", "battery.csv (the robots' own battery reports), run "
     "20261210-214834-freeroam", "Left and Right parked at 10 % and then drained to 1-2 % because they never went to sleep; "
     "Center never parked at all.")

# 2 ---- each wheel's activity per 5 minutes: Center's right wheel stops at 22:27
act = collections.defaultdict(lambda: collections.defaultdict(lambda: [0, 0, 0]))
with open(os.path.join(D, "raw.csv")) as f:
    r_ = csv.reader(f); h = next(r_); ix = {k: i for i, k in enumerate(h)}
    for i, r in enumerate(r_):
        if i % 4:
            continue
        try:
            t = float(r[1]); l = abs(float(r[ix["wl_rpm"]])) > 1; rr = abs(float(r[ix["wr_rpm"]])) > 1
        except (ValueError, IndexError):
            continue
        b = act[r[0]][int((t - T0) // 300)]
        b[0] += l; b[1] += rr; b[2] += 1
fig, axs = plt.subplots(1, 3, figsize=(11, 3.8), sharey=True)
for ax, n in zip(axs, NAMES):
    style(ax)
    ks = sorted(k for k in act[n] if act[n][k][2] > 50)
    for j, (lab, ls) in enumerate((("left wheel", "-"), ("right wheel", "--"))):
        ax.plot([k * 300 / 3600 for k in ks], [100 * act[n][k][j] / act[n][k][2] for k in ks], ls, color=COLR[n], lw=1.6)
        k_ = ks[-1]
        ax.text(k_ * 300 / 3600, 100 * act[n][k_][j] / act[n][k_][2] + (4 if j == 0 else -8), lab, fontsize=7.5, color=INK,
                ha="right")
    ax.set_title(n, fontsize=10, color=INK, loc="left"); ax.set_xlabel("hours since the start", fontsize=8, color=MUTED)
axs[0].set_ylabel("% of the time the wheel turns", fontsize=8, color=MUTED)
fig.suptitle("How often each wheel turned, every 5 minutes", fontsize=11, color=INK, x=0.01, ha="left")
fig.subplots_adjust(bottom=0.25, top=0.85)
save(fig, "battery-problem-chart-center-right-wheel-stopped.png", "raw.csv (each robot's own wheel speeds, every 4th row), "
     "run 20261210-214834-freeroam", "Left's and Right's two wheels turn together all night; Center's right wheel (dashed) "
     "never turns again after 34 minutes, while its left wheel keeps trying.")

# 3 ---- over the hours: driving, hard stops, accuracy by camera, pass time, heat
fig, axs = plt.subplots(2, 3, figsize=(12, 6.4)); axs = axs.ravel()
x = [(r["from_min"] + r["to_min"]) / 2 / 60 for r in H]
for ax in axs:
    style(ax)
ax = axs[0]
for n in NAMES:
    ax.plot(x, [r["driving_pct"].get(n) for r in H], "o-", color=COLR[n], lw=1.6, ms=4)
    ax.text(x[-1] + 0.05, H[-1]["driving_pct"].get(n), n, fontsize=7.5, color=INK, va="center")
ax.set_title("driving, % of the time (own wheels)", fontsize=9, color=INK, loc="left"); ax.set_ylim(0, 100)
ax.text(1.4, 8, "Center: one wheel only after 0.6 h", fontsize=7, color=MUTED)
ax = axs[1]; ax.plot(x, [r.get("hard_stops", 0) for r in H], "o-", color=INK, lw=1.6, ms=4)
ax.set_title("hard stops per 30 min (all robots)", fontsize=9, color=INK, loc="left"); ax.set_ylim(0, None)
ax = axs[2]; ax.plot(x, [r.get("left_right_under_40cm_pct") for r in H], "o-", color=INK, lw=1.6, ms=4)
ax.set_title("Left and Right under 40 cm apart, %", fontsize=9, color=INK, loc="left"); ax.set_ylim(0, None)
ax = axs[3]
for c, ls in (("overhead", "-"), ("side", "--")):
    ax.plot(x, [r["accuracy_driving"][c]["within_half_body_pct"] for r in H], "o" + ls, color=INK, lw=1.6, ms=4)
    ax.text(x[-1] + 0.05, H[-1]["accuracy_driving"][c]["within_half_body_pct"], c, fontsize=7.5, color=INK, va="center")
ax.set_title("within half a body of its own pose, % (driving)", fontsize=9, color=INK, loc="left"); ax.set_ylim(70, 100)
ax = axs[4]
for c, ls in (("overhead", "-"), ("side", "--")):
    ax.plot(x, [r["accuracy_driving"][c]["best_shift_s"] for r in H], "o" + ls, color=INK, lw=1.6, ms=4)
    ax.text(x[-1] + 0.05, H[-1]["accuracy_driving"][c]["best_shift_s"], c, fontsize=7.5, color=INK, va="center")
ax.set_title("time shift that fits each camera best, s", fontsize=9, color=INK, loc="left"); ax.set_ylim(0, 1.0)
ax = axs[5]
ax.plot(x, [r["pass_p95_ms_median"] / 1000 for r in H], "o-", color=INK, lw=1.6, ms=4)
ax.text(x[-1] + 0.05, H[-1]["pass_p95_ms_median"] / 1000, "pass 95 %, s", fontsize=7.5, color=INK, va="center")
ax.set_title("planner pass, 95th percentile, s", fontsize=9, color=INK, loc="left"); ax.set_ylim(0, 1.2)
ax.text(0.2, 0.1, "heat: %.0f to %.0f C (median per 30 min)" % (min(r["temp_c_median"] for r in H),
                                                              max(r["temp_c_median"] for r in H)), fontsize=7.5, color=MUTED)
for ax in axs[3:]:
    ax.set_xlabel("hours since the start", fontsize=8, color=MUTED)
fig.suptitle("Over the hours, until the second robot parked (30-minute steps)", fontsize=11, color=INK, x=0.01, ha="left")
fig.subplots_adjust(bottom=0.16, top=0.88, hspace=0.45, wspace=0.3)
save(fig, "battery-chart-performance-over-the-hours.png", "raw.csv, events.csv, camera_track.csv against follow.csv, "
     "pi_monitor.csv, run 20261210-214834-freeroam (hours.py)", "Nothing wore down over the hours: driving, stops, "
     "accuracy and pass time stay in the same band; the overhead camera is off by about 0.4 s more than the side camera "
     "all night.")

# 4 ---- what each camera saw (share of each robot's time)
fig, ax = plt.subplots(figsize=(9, 3.6)); style(ax)
cats = [("both", "#30638e"), ("side only", "#00798c"), ("overhead only", "#edae49"), ("neither", "#c9c9c9")]
for i, n in enumerate(NAMES):
    left = 0
    for c, col in cats:
        v = C["coverage_pct"][n].get(c, 0)
        ax.barh(i, v, left=left, color=col, height=0.55, edgecolor="white", linewidth=2)
        if v >= 4:
            ax.text(left + v / 2, i, "%s %.0f %%" % (c, v), ha="center", va="center", fontsize=7.5,
                    color="white" if c in ("both", "side only") else INK)
        left += v
ax.set_yticks(range(3)); ax.set_yticklabels(NAMES, fontsize=9); ax.set_xlim(0, 100)
ax.set_xlabel("% of the robot's time in the run (the first 3 h 16 min)", fontsize=8, color=MUTED)
ax.set_title("Which camera saw each robot", fontsize=11, color=INK, loc="left")
fig.subplots_adjust(bottom=0.28, left=0.1)
save(fig, "battery-chart-which-camera-saw-each-robot.png", "camera_track.csv (every sighting the planner got, by camera), "
     "0 to 11792 s of run 20261210-214834-freeroam (cameras.py)", "Both cameras saw Left and Right most of the time; Center "
     "was seen by the side camera alone a fifth of the time and by neither almost a fifth.")

# 5 ---- sightings per minute per camera over the whole night: both stop at 04:17
cnt = collections.defaultdict(collections.Counter)
with open(os.path.join(D, "camera_track.csv")) as f:
    for r in csv.DictReader(f):
        if r["cam"] in ("overhead", "side"):
            cnt[r["cam"]][int((float(r["t"]) - T0) // 600)] += 1
fig, ax = plt.subplots(figsize=(10, 4)); style(ax)
end = int(26300 // 600) + 1
for c, ls in (("overhead", "-"), ("side", "--")):
    ys = [cnt[c][k] / 600 for k in range(end)]
    ax.plot([k / 6 for k in range(end)], ys, ls, color=INK, lw=1.6)
    ax.text(0.1, ys[1] + (0.4 if c == "overhead" else -0.9), c, fontsize=8, color=INK)
ax.axvline(23014 / 3600, color=MUTED, ls=":", lw=1)
ax.text(23014 / 3600 + 0.05, 2, "04:17 the recorder\nstops: no pictures\nfrom either camera", fontsize=8, color=INK)
ax.text(2036 / 3600 + 0.05, 0.3, "", fontsize=8)
ax.set_xlabel("hours since the start (21:53)", fontsize=9, color=MUTED)
ax.set_ylabel("robot sightings a second", fontsize=9, color=MUTED)
ax.set_title("Robot sightings from each camera over the night (10-minute steps)", fontsize=11, color=INK, loc="left")
fig.subplots_adjust(bottom=0.2)
save(fig, "battery-problem-chart-cameras-stop-0417.png", "camera_track.csv (sightings of any robot, by camera), run "
     "20261210-214834-freeroam", "Both cameras' sightings end together at 04:17, when the picture recorder stopped; the "
     "overhead's earlier drop near 4 h comes when Left and Right ran flat and stood dark.")
