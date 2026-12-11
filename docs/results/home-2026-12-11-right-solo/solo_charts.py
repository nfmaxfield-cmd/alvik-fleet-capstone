#!/usr/bin/env python3
# Home free roam 11 Dec 2026 12:40 (Right alone, e31c-2): the report's charts. Read only (writes PNGs).
# usage: python3 -I solo_charts.py RUN_DIR OUT_DIR
#   reads beside this script: solo_analysis.json, slips_check.json, ../home-2026-12-11-e31b/e31b_analysis.json
# v1 2026-12-11: first version. Five charts, home1211b-*: the slip calls against the camera, the camera clock (live
#   against measured, this run and e31b), the heading check's noise (1.5 s against 3 s), the U-turn at 520-531 s, and
#   interruptions per roaming robot-hour (e30, e31b, this run). Colours: the reference categorical order (blue, orange,
#   aqua), text in grey inks.
import sys, os, csv, json, math, bisect, collections, re, runpy, io, contextlib
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
R, OUT = sys.argv[1], sys.argv[2]
HERE = os.path.dirname(os.path.abspath(__file__))
S = json.load(open(os.path.join(HERE, "solo_analysis.json")))[0]
SL = json.load(open(os.path.join(HERE, "slips_check.json")))
E = {r["run"]: r for r in json.load(open(os.path.join(HERE, "../home-2026-12-11-e31b/e31b_analysis.json")))}
B1, O2, A3, TX, TX2, GR = "#257de0", "#f47230", "#00b894", "#191919", "#666666", "#b5b5b5"
plt.rcParams.update({"font.size": 9, "axes.edgecolor": "#bbbbbb", "axes.labelcolor": TX2, "xtick.color": TX2,
                     "ytick.color": TX2, "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True,
                     "grid.color": "#eeeeee"})
mo = list(csv.DictReader(open(R + "/motion.csv")))
t0 = min(float(r["t"]) for r in mo)


def save(fig, name):
    fig.savefig(os.path.join(OUT, name), dpi=110, bbox_inches="tight")
    plt.close(fig)


# 1 ---------------------------------------------------------------- slips: wheels against camera
g = {}
with contextlib.redirect_stdout(io.StringIO()):
    sys_argv = sys.argv
    sys.argv = ["slips_check.py", R]
    g = runpy.run_path(os.path.join(HERE, "slips_check.py"))
    sys.argv = sys_argv
ctrl = g["ctrl"]
fig, ax = plt.subplots(figsize=(6.4, 4.6))
cx = [c["wheels_cm"] for c, _ in ctrl if c["side_cm"] is not None]
cy = [c["side_cm"] for c, _ in ctrl if c["side_cm"] is not None]
ax.scatter(cx, cy, s=14, color=GR, label="random driving moments (control, %d)" % len(cx), zorder=2)
sx = [s["wheels_cm"] for s in SL["calls"] if s["side_cm"] is not None]
sy = [s["side_cm"] for s in SL["calls"] if s["side_cm"] is not None]
ax.scatter(sx, sy, s=22, color=O2, edgecolor="white", linewidth=0.8, label="the run's slip calls (%d)" % len(sx), zorder=3)
m = max(cx + sx) * 1.05
ax.plot([0, m], [0, m], color=TX2, lw=1, ls="--")
ax.plot([0, m], [0, m / 2], color=TX2, lw=1, ls=":")
ax.text(m * 0.98, m * 0.93, "camera = wheels", ha="right", color=TX2, fontsize=8)
ax.text(m * 0.98, m * 0.44, "camera = half the wheels", ha="right", color=TX2, fontsize=8)
ax.set_xlim(0, m)
ax.set_ylim(0, m)
ax.set_xlabel("Right's own wheel travel in the 2 s before (cm)")
ax.set_ylabel("side camera's travel of Right over the same 2 s (cm)")
ax.legend(frameon=False, loc="upper left")
ax.set_title("Slip calls: did the camera really see Right stand?\n(source: 20261211-124014-freeroam events.csv 'slip', "
             "raw.csv, camera_track.csv)", fontsize=9, color=TX)
save(fig, "home1211b-problem-chart-slip-calls-camera-saw-it-drive.png")

# 2 ---------------------------------------------------------------- camera clock, live against measured
fig, ax = plt.subplots(figsize=(7.2, 3.6))


def live_series(run_dir, n_min):
    ap = []
    for e in csv.DictReader(open(run_dir + "/events.csv")):
        if e["kind"] == "camera clock":
            mm = re.match(r"the (\w+) camera's pictures are ([+-][0-9.]+) s", e["text"])
            if mm:
                ap.append((float(e["t"]), mm.group(1), float(mm.group(2)) if "with that shift" in e["text"] else 0.0))
    mo_ = list(csv.DictReader(open(run_dir + "/motion.csv")))
    a0 = min(float(r["t"]) for r in mo_)
    xs, ys = [], []
    for k in range(0, int(n_min * 60), 5):
        o = s_ = 0.0
        for t, c, v in ap:
            if t - a0 <= k:
                if c == "overhead":
                    o = v
                else:
                    s_ = v
        xs.append(k / 60)
        ys.append(o - s_)
    return xs, ys


xs, ys = live_series(R, S["span_s"] / 60)
ax.step(xs, ys, where="post", color=B1, lw=2, label="this run (Right alone): applied live")
mx = [int(w) + 0.5 for w in S["clock_fit"]["overhead_minus_side"]]
ax.plot(mx, list(S["clock_fit"]["overhead_minus_side"].values()), "o", color=B1, ms=5, mfc="white", label="this run: measured afterwards")
eb = E["20261211-083107-freeroam"]
emx = [int(w) + 0.5 for w in eb["clock_fit"]["overhead_minus_side"]]
ax.plot(emx, list(eb["clock_fit"]["overhead_minus_side"].values()), "o", color=O2, ms=5, mfc="white", label="08:31 run (e31b): measured afterwards")
ax.set_xlabel("minutes into the run")
ax.set_ylabel("overhead minus side (s)")
ax.set_ylim(0, 1.0)
ax.legend(frameon=False, fontsize=8, loc="lower right", ncol=1)
ax.set_title("How late the overhead camera's pictures are against the side camera's, per minute\n(source: camera_track.csv "
             "against follow.csv, driving; applied: events.csv 'camera clock')", fontsize=9, color=TX)
save(fig, "home1211b-feature-chart-camera-clock-steady.png")

# 3 ---------------------------------------------------------------- heading check noise, 1.5 s against 3 s
with contextlib.redirect_stdout(io.StringIO()):
    sys.argv = ["heading_why.py", R, "-0.156"]
    h = runpy.run_path(os.path.join(HERE, "heading_why.py"))
    sys.argv = sys_argv
bg = {}
for W in (1.5, 3.0):
    h["course_err"].__globals__["COURSE_S"] = W
    v = []
    n = "Right"
    T = t0 + 5
    t1 = max(float(r["t"]) for r in mo)
    spt, sp = h["spt"], h["sp"]
    while T < t1:
        i, j = bisect.bisect_left(spt[n], T - W), bisect.bisect_left(spt[n], T)
        if j - i > 10 and all(z[1] >= 1.0 for z in sp[n][i:j]):
            e = h["course_err"](n, T, ("overhead", "side"))
            if e is not None:
                v.append(abs(e))
        T += 1.0
    bg[W] = sorted(v)
fig, ax = plt.subplots(figsize=(6.6, 3.8))
for W, col in ((1.5, B1), (3.0, A3)):
    v = bg[W]
    ys = [100 * (1 - (k + 1) / len(v)) for k in range(len(v))]
    ax.plot(v, ys, color=col, lw=2, label="%.1f s of track%s (%d checks)" % (W, " (the run's check)" if W == 1.5 else "", len(v)))
ax.axvline(15, color=TX2, lw=1, ls="--")
ax.text(15.5, 0.15, "15 deg: the run re-sets the heading", color=TX2, fontsize=8)
ax.set_yscale("log")
ax.set_ylim(0.1, 100)
ax.set_xlim(0, 40)
ax.set_xlabel("heading check's reading while nothing is wrong (deg)")
ax.set_ylabel("% of driving seconds above")
ax.legend(frameon=False, loc="upper right")
ax.set_title("Heading check noise on a clean single-robot track\n(source: camera_track.csv against follow.csv, every second "
             "of steady driving)", fontsize=9, color=TX)
save(fig, "home1211b-problem-chart-heading-check-noise-solo.png")

# 4 ---------------------------------------------------------------- the U-turn at 520-531 s
clk = 0.156
cam = collections.defaultdict(list)
for r in csv.DictReader(open(R + "/camera_track.csv")):
    t = float(r["t"]) + clk - t0
    if r["robot"] == "Right" and 515 <= t <= 534:
        cam[r["cam"]].append((t, float(r["x_cm"]), float(r["y_cm"])))
fol = [(float(r["t_recv"]) - t0, float(r["x_cm"]), float(r["y_cm"])) for r in csv.DictReader(open(R + "/follow.csv"))
       if r["robot"] == "Right" and r["state"] != "nopose" and 515 <= float(r["t_recv"]) - t0 <= 534]
fig, ax = plt.subplots(figsize=(6.6, 5.0))
for c, col in (("side", A3), ("overhead", B1)):
    z = sorted(cam[c])
    ax.plot([q[1] for q in z], [q[2] for q in z], ".", color=col, ms=3, label="%s camera" % c)
ax.plot([q[1] for q in fol], [q[2] for q in fol], "-", color=O2, lw=2, label="Right's own pose (what it believed)")
for tt in (521, 528, 531):
    f = min(fol, key=lambda q: abs(q[0] - tt))
    sz = min(sorted(cam["side"]), key=lambda q: abs(q[0] - tt))
    ax.annotate("%d s" % tt, (f[1], f[2]), xytext=(4, 4), textcoords="offset points", fontsize=8, color=O2)
    ax.annotate("%d s" % tt, (sz[1], sz[2]), xytext=(4, -10), textcoords="offset points", fontsize=8, color=TX2)
ax.axhline(0, color=TX, lw=1.5)
ax.text(21, 0.8, "board edge (y = 0)", fontsize=8, color=TX)
ax.set_xlim(20, 60)
ax.set_ylim(-2, 45)
ax.set_aspect("equal")
ax.set_xlabel("x (cm)")
ax.set_ylabel("y (cm)")
ax.legend(frameon=False, fontsize=8, loc="upper right")
ax.set_title("520-531 s: a 154 deg spot turn, then a 24 cm drive that became a U-turn\n(source: camera_track.csv, follow.csv)",
             fontsize=9, color=TX)
save(fig, "home1211b-problem-chart-u-turn-after-spot-turn.png")

# 5 ---------------------------------------------------------------- interruptions per roaming robot-hour, three runs
runs = [("e30, 3 robots\n(10 Dec 19:36)", E["20261210-193619-freeroam"], GR),
        ("e31b, 2 roamers + parked\n(11 Dec 08:31)", E["20261211-083107-freeroam"], O2),
        ("e31c-2, Right alone\n(11 Dec 12:40)", S, B1)]
keys = [("off-plan halts", lambda a: a["gates"]["halts_per_robot_hour"]),
        ("'unsure near an edge'\njudgements", lambda a: a["gates"]["unsure_per_robot_hour"]),
        ("heading re-sets\n(off plan)", lambda a: a["heading_resets"]["per_robot_hour"]),
        ("hard stops", lambda a: a["hard_stops"]["per_robot_hour"]),
        ("stall calls", lambda a: a["stall"]["per_robot_hour"]),
        ("slip calls", lambda a: a["stall"]["slips"] / a["robot_hours"])]
fig, ax = plt.subplots(figsize=(8.4, 3.9))
wd = 0.26
for i, (lab, a, col) in enumerate(runs):
    vals = [f(a) for _, f in keys]
    xs = [k + (i - 1) * wd for k in range(len(keys))]
    ax.bar(xs, vals, width=wd - 0.03, color=col, label=lab.replace("\n", " "))
    for x, v in zip(xs, vals):
        ax.text(x, v + 3, "%.0f" % v, ha="center", fontsize=7, color=TX2)
ax.set_xticks(range(len(keys)))
ax.set_xticklabels([k for k, _ in keys], fontsize=8)
ax.set_ylabel("per roaming robot-hour")
ax.legend(frameon=False, fontsize=8)
ax.set_title("Interruptions per roaming robot-hour, three home runs\n(source: events.csv, breaks.csv, edge_judgement.csv "
             "of each run, via e31b_analysis.py / solo_analysis.py)", fontsize=9, color=TX)
save(fig, "home1211b-feature-chart-interruptions-three-runs.png")
print("written to", OUT)
