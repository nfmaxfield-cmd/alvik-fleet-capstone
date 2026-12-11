#!/usr/bin/env python3
# Home free roam 11 Dec 2026 08:31 (e31b): the report's charts. Read only (writes PNGs).
# usage: python3 -I e31b_charts.py RUN_DIR E30_RUN_DIR OUT_DIR   (reads e31b_analysis.json beside this script)
# v1 2026-12-11: first version. Four charts, home1211a-*: Left's wheels in its last minutes, the camera clock (measured
#   against applied), the heading check's noise, and e31b against e30 per roaming robot-hour. Colours: the reference
#   categorical order (blue, orange, aqua), text in grey inks.
import sys, os, csv, json, math, bisect, collections, re
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
R, E, OUT = sys.argv[1], sys.argv[2], sys.argv[3]
HERE = os.path.dirname(os.path.abspath(__file__))
A = json.load(open(os.path.join(HERE, "e31b_analysis.json")))
B1, O2, A3, TX, TX2 = "#257de0", "#f47230", "#00b894", "#191919", "#666666"
plt.rcParams.update({"font.size": 9, "axes.edgecolor": "#bbbbbb", "axes.labelcolor": TX2, "xtick.color": TX2,
                     "ytick.color": TX2, "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True,
                     "grid.color": "#eeeeee"})
T_SCREEN = 1796996174.6      # the run's own clock as on screen ([ 0.0])


def save(fig, name):
    fig.savefig(os.path.join(OUT, name), dpi=110, bbox_inches="tight")
    plt.close(fig)


# 1 ---------------------------------------------------------------- Left's wheels, last minutes
rows = []
with open(R + "/raw.csv") as f:
    rr = csv.reader(f)
    ix = {k: i for i, k in enumerate(next(rr))}
    for r in rr:
        if r[0] == "Left":
            t = float(r[1]) - T_SCREEN
            if 1100 <= t <= 1330:
                rows.append((t, float(r[ix["wl_rpm"]]), float(r[ix["wr_rpm"]]), float(r[ix["gz"]])))
cam = []
for r in csv.DictReader(open(R + "/camera_track.csv")):
    if r["robot"] == "Left" and r["cam"] == "side":
        t = float(r["t"]) + 0.441 - T_SCREEN
        if 1100 <= t <= 1330:
            cam.append((t, math.dist((float(r["x_cm"]), float(r["y_cm"])), (36.0, 54.0))))
fig, ax = plt.subplots(3, 1, figsize=(9, 6.2), sharex=True, gridspec_kw=dict(height_ratios=[1.2, 1, 1]))
ax[0].plot([z[0] for z in rows], [z[2] for z in rows], color=O2, lw=1.2, label="right wheel")
ax[0].plot([z[0] for z in rows], [z[1] for z in rows], color=B1, lw=1.6, label="left wheel")
ax[0].set_ylabel("wheel speed, rpm")
ax[0].legend(loc="upper left", frameon=False)
for a_, b_ in ((1119.4, 1126.6), (1262.0, 1327)):
    for k in ax:
        k.axvspan(a_, b_, color="#f2a600", alpha=0.12, lw=0)
ax[0].text(1263, ax[0].get_ylim()[1] * 0.85, "left wheel at 0 rpm to the end", color=TX, fontsize=8)
ax[1].plot([z[0] for z in rows], [z[3] for z in rows], color=A3, lw=1.2)
ax[1].set_ylabel("gyro turn rate, deg/s")
ax[2].plot([z[0] for z in cam], [z[1] for z in cam], color=B1, lw=1.2)
ax[2].axhline(9.5, color=TX2, lw=1, ls="--")
ax[2].text(1102, 10.5, "bodies touch face to face (9.5 cm)", color=TX2, fontsize=8)
ax[2].set_ylim(0, 60)
ax[2].set_ylabel("Left to parked Center, cm\n(middle to middle)")
ax[2].set_xlabel("run time, s (as on the run's screen)")
fig.suptitle("Left's own wheel speeds and gyro, and its distance to the parked Center, 1100-1330 s\n"
             "(source: 20261211-083107-freeroam raw.csv; distance: side camera, camera_track.csv, Center's camera spot)",
             fontsize=9.5, color=TX, x=0.01, ha="left")
save(fig, "home1211a-problem-chart-left-wheel-stall.png")

# 2 ---------------------------------------------------------------- camera clock
cur = A[0]
ev = [(float(e["t"]) - T_SCREEN, e["text"]) for e in csv.DictReader(open(R + "/events.csv")) if e["kind"] == "camera clock"]
t0m = 1796996178.08 - T_SCREEN
o = s = 0.0
st_t, st_v = [0.0], [0.0]
for t, tx in ev:
    m = re.match(r"the (\w+) camera's pictures are ([+-][0-9.]+) s", tx)
    if not m:
        continue
    v = float(m.group(2)) if "with that shift" in tx else 0.0
    if m.group(1) == "overhead":
        o = v
    else:
        s = v
    if abs(t - st_t[-1]) < 0.5:          # two events in one pass: keep the pair's result
        st_v[-1] = o - s
    else:
        st_t.append(t)
        st_v.append(o - s)
st_t.append(1326)
st_v.append(st_v[-1])
fig, ax = plt.subplots(figsize=(9, 3.6))
ax.step(st_t, st_v, where="post", color=O2, lw=2, label="applied by the run (e31b, overhead minus side)")
for run, col, lab in ((A[0], B1, "measured offline, this run (60 s windows)"), (A[1], A3, "measured offline, e30 run (no correction applied)")):
    w = run["clock_fit"]["overhead_minus_side"]
    x = [int(k) * 60 + 30 + (t0m if run is A[0] else 0) for k in w]
    ax.plot(x, list(w.values()), color=col, lw=1.6, marker="o", ms=4, label=lab)
ax.set_ylabel("overhead's own time offset, s")
ax.set_xlabel("run time, s")
ax.set_xlim(0, 1400)
ax.legend(frameon=False, fontsize=8, loc="lower right")
ax.set_title("How late the overhead camera's pictures are against the side camera's: measured and applied\n"
             "(source: camera_track.csv against follow.csv, driving only; applied: events.csv 'camera clock'; runs 20261211-083107 and 20261210-193619)",
             fontsize=9, color=TX, loc="left")
save(fig, "home1211a-feature-chart-camera-clock.png")

# 3 ---------------------------------------------------------------- heading check noise
txt = open(os.path.join(HERE, "heading_why_output.txt")).read()
live = [abs(float(l.split("|")[2])) for l in txt.splitlines() if l.count("|") == 6 and l.split("|")[0].strip()[0].isdigit()]
sys.path.insert(0, HERE)
import importlib.util
bg = {}
for W in (1.5, 3.0):
    m = re.search(r"background, window %.1f s.*?median ([0-9.]+), 90th pct ([0-9.]+), 95th pct ([0-9.]+), share 15 deg or more ([0-9.]+)" % W, txt)
    bg[W] = [float(v) for v in m.groups()]
fig, ax = plt.subplots(figsize=(8, 3.4))
labels = ["median", "90th percentile", "95th percentile"]
x = range(3)
ax.bar([i - 0.2 for i in x], bg[1.5][:3], width=0.38, color=B1, label="1.5 s of track (the run's check)")
ax.bar([i + 0.2 for i in x], bg[3.0][:3], width=0.38, color=A3, label="3 s of track")
ax.axhline(15, color=O2, lw=1.5, ls="--")
ax.text(2.45, 15.4, "re-set at 15 deg", color=TX, fontsize=8, ha="right")
ax.set_xticks(list(x), labels)
ax.set_ylabel("heading error the check reads, deg")
ax.legend(frameon=False, fontsize=8, loc="upper left")
ax.set_title("The heading check's reading while nothing is wrong: every second of driving, both robots\n"
             "(source: 20261211-083107-freeroam camera_track.csv against follow.csv, rebuilt as freeroam_core.course; heading_why.py)",
             fontsize=9, color=TX, loc="left")
save(fig, "home1211a-problem-chart-heading-check-noise.png")

# 4 ---------------------------------------------------------------- per robot-hour, e31b vs e30
def g(r, *k):
    v = r
    for kk in k:
        v = v[kk]
    return v
items = [("off-plan events", lambda r: g(r, "gates", "offplan_per_robot_hour")),
         ("off-plan halts", lambda r: g(r, "gates", "halts_per_robot_hour")),
         ("'unsure near an edge'", lambda r: g(r, "gates", "unsure_per_robot_hour")),
         ("heading re-sets (off plan)", lambda r: g(r, "heading_resets", "per_robot_hour")),
         ("stall calls", lambda r: g(r, "stall", "per_robot_hour")),
         ("late-fix slow-downs", lambda r: g(r, "late_fix", "per_robot_hour")),
         ("hard stops", lambda r: g(r, "hard_stops", "per_robot_hour"))]
fig, ax = plt.subplots(figsize=(9, 3.8))
y = range(len(items))
ax.barh([i + 0.2 for i in y], [f(A[1]) for _, f in items], height=0.38, color=A3, label="e30 run (3 robots, 45 min)")
ax.barh([i - 0.2 for i in y], [f(A[0]) for _, f in items], height=0.38, color=B1, label="e31b run (2 roaming, 22 min)")
for i, (_, f) in enumerate(items):
    ax.text(f(A[1]) + 1, i + 0.2, "%.0f" % f(A[1]), va="center", fontsize=7.5, color=TX2)
    ax.text(f(A[0]) + 1, i - 0.2, "%.0f" % f(A[0]), va="center", fontsize=7.5, color=TX2)
ax.set_yticks(list(y), [n for n, _ in items])
ax.invert_yaxis()
ax.set_xlabel("events per roaming robot-hour")
ax.legend(frameon=False, fontsize=8, loc="lower right")
ax.set_title("Interruptions per roaming robot-hour, e31b against e30\n"
             "(source: events.csv, breaks.csv, edge_judgement.csv, late_fix.csv of runs 20261211-083107 and 20261210-193619; e31b_analysis.py)",
             fontsize=9, color=TX, loc="left")
save(fig, "home1211a-feature-chart-interruptions-e30-vs-e31b.png")
print("ok")
