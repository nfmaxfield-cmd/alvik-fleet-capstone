#!/usr/bin/env python3
# Home free roam 10 Dec 2026: charts for the e29 run report (20261210-131258-freeroam) against the morning's e28 run
# (20261210-090937-freeroam). Read only.
# usage: python3 -I e29_charts.py E29_RUN E28_RUN RESULTS_DIR OUT_DIR
#   RESULTS_DIR: this folder (stops_e29run.json, stops_e28run.json, refit_factor.json, replay_fails.json, edge_band.json)
# v1 2026-12-10: first version.
import csv, sys, os, json, bisect, collections, math, statistics as st
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
E29, E28, R, OUT = sys.argv[1:5]
INK, MUTED, GRID = "#191919", "#666666", "#e6e6e6"
COLR = {"Left": "#257de0", "Center": "#f47230", "Right": "#00b894"}
RUNC = {"e28": "#9a9a9a", "e29": "#257de0"}
J = lambda f: json.load(open(os.path.join(R, f)))


def style(ax):
    ax.tick_params(labelsize=8, colors=MUTED); [sp.set_visible(False) for sp in ax.spines.values()]
    ax.grid(color=GRID, lw=0.6); ax.set_axisbelow(True)


def save(fig, name, src, sentence):
    fig.text(0.01, 0.012, "Data: " + src + ".   " + sentence, fontsize=7.5, color=MUTED, ha="left", va="bottom", wrap=True)
    fig.savefig(os.path.join(OUT, name), dpi=110); plt.close(fig); print("wrote", name)


# 1 ---- standing by cause, robot-seconds per robot-hour, e28 vs e29
GROUP = [("no curve fits: stands until a never-still creep", ("no curve fits: stands until the never-still creep, then creeps", "no curve fits from a stand", "never-still creep pauses")),
         ("waiting for the Pi's next pass / piece ran out", ("waiting for the next pass (no reason logged)", "planner horizon ran out (piece ended before the next pass)", "unexplained", "unexplained (no reason logged)")),
         ("coast ran out (next piece not queued)", ("coast ran out: the next piece was not queued in time",)),
         ("hazard stops", ("hazard stop after moves miscounted 'done in 0.00 s'", "hazard stop after real failed moves")),
         ("watchdog cuts", ("watchdog cut (pass longer than the link's grace)",)),
         ("hung (tilted)", ("hung: tilt recovery and hung tries",)),
         ("unsure near an edge: holds", ("unsure near an edge: holds (belief vs camera)",))]
fig, ax = plt.subplots(figsize=(9, 5)); labs = [g[0] for g in GROUP] + ["everything else"]
vals = {}
for run, f in (("e28", "stops_e28run.json"), ("e29", "stops_e29run.json")):
    d = J(f); hrs = 3 * (d["t_end"] - d["t_start"]) / 3600.0
    used = set(); v = []
    for lab, cs in GROUP:
        v.append(sum(sum(d["causes"].get(c, {}).values()) for c in cs) / hrs / 60.0); used |= set(cs)
    v.append(sum(sum(x.values()) for c, x in d["causes"].items() if c not in used) / hrs / 60.0)
    vals[run] = v
y = range(len(labs))
ax.barh([i + 0.2 for i in y], vals["e28"], 0.4, color=RUNC["e28"], label="e28 run (09:09, 63 min)")
ax.barh([i - 0.2 for i in y], vals["e29"], 0.4, color=RUNC["e29"], label="e29 run (13:12, 20 min)")
for i in y:
    ax.text(vals["e28"][i] + 0.3, i + 0.2, "%.0f" % vals["e28"][i], va="center", fontsize=7, color=MUTED)
    ax.text(vals["e29"][i] + 0.3, i - 0.2, "%.0f" % vals["e29"][i], va="center", fontsize=7, color=INK)
ax.set_yticks(list(y)); ax.set_yticklabels(labs, fontsize=8); ax.invert_yaxis(); style(ax)
ax.set_xlabel("minutes standing per robot-hour", fontsize=8, color=MUTED); ax.legend(fontsize=8, frameon=False)
ax.set_title("Why the robots stood still: minutes per robot-hour, by cause, e28 run vs e29 run", fontsize=10, color=INK, loc="left")
fig.subplots_adjust(left=0.33, bottom=0.14, top=0.92)
save(fig, "home1210b-problem-chart-standing-by-cause-e28-vs-e29.png", "each robot's wheels (raw.csv), the Pi's reasons (zeros.csv, breaks.csv, step.csv, moves.csv); stops_e29.py",
     "Waiting for the Pi almost disappeared on e29; most standing left is robots with no curve that fits, waiting to creep.")

# 2 ---- driving share per robot, both runs (from stops json: moving share; drive_share for translating)
fig, ax = plt.subplots(figsize=(8, 4.2)); names = ("Left", "Center", "Right"); xs = []
dsh = {"e28": {"Left": 14.3, "Center": 10.1, "Right": 8.9}, "e29": {"Left": 36.9, "Center": 49.1, "Right": 68.3}}
tsh = {"e28": {"Left": 5.1, "Center": 2.8, "Right": 3.0}, "e29": {"Left": 14.7, "Center": 8.8, "Right": 6.6}}
k = 0; ticks = []
for run in ("e28", "e29"):
    for n in names:
        a, b = dsh[run][n], tsh[run][n]
        ax.bar(k, a, 0.7, color=COLR[n]); ax.bar(k, b, 0.7, bottom=a, color=COLR[n], alpha=0.35)
        ax.bar(k, 100 - a - b, 0.7, bottom=a + b, color="#eeeeee")
        ax.text(k, a / 2, "%.0f %%" % a, ha="center", va="center", fontsize=8, color="white")
        ticks.append("%s\n%s" % (n, run)); k += 1
    k += 0.6
ax.axhline(60, color="#dc3c3d", lw=0.8, ls=":"); ax.text(7.2, 61, "target: 60 % driving", fontsize=7, color="#dc3c3d", ha="right")
pos = [0, 1, 2, 3.6, 4.6, 5.6]; ax.set_xticks(pos); ax.set_xticklabels(ticks, fontsize=8); style(ax); ax.set_ylim(0, 100)
ax.set_ylabel("% of the first 20 min of roaming", fontsize=8, color=MUTED)
ax.set_title("Share of time driving (solid), turning on the spot (pale), standing (grey), first 20 min", fontsize=10, color=INK, loc="left")
fig.subplots_adjust(bottom=0.2, top=0.9)
save(fig, "home1210b-feature-chart-time-driving-e28-vs-e29.png", "each robot's own wheels, raw.csv (driving = 1 cm/s or more); drive_share.py",
     "Driving went from about 11 % to 51 % of robot-time; Right passed the 60 % target, Left stayed lowest.")

# 3 ---- the Pi factor refit
d = J("refit_factor.json"); rows = d["bench"]; fs = sorted({r["factor"] for r in rows})
fig, axs = plt.subplots(1, 2, figsize=(10, 4))
for ax, key, lab in ((axs[0], "frac_slow", "% of passes over 0.5 s"), (axs[1], "time_slow", "% of the run's time inside passes over 0.5 s")):
    for r in rows: ax.plot(r["factor"], 100 * r[key], "o", color=RUNC["e29"], alpha=0.5, ms=4)
    ax.plot(fs, [100 * st.mean(r[key] for r in rows if r["factor"] == f) for f in fs], color=RUNC["e29"], lw=1.2, label="simulator bench, e29 code (2 seeds)")
    ax.axhline(100 * d["real"][key], color="#dc3c3d", lw=1, ls="--", label="the real Pi, e29 run")
    ax.axvline(31.35, color=MUTED, lw=0.8, ls=":"); ax.axvline(d["factor"], color=INK, lw=0.8)
    ax.text(31.35, 2, " old x31.35", fontsize=7, color=MUTED); ax.text(d["factor"], 2, " refit x%.0f" % d["factor"], fontsize=7, color=INK)
    ax.set_xlabel("Pi factor (how many times slower the Pi is than this container)", fontsize=8, color=MUTED)
    ax.set_title(lab, fontsize=9, color=INK, loc="left"); style(ax)
axs[0].legend(fontsize=7, frameon=False, loc="upper left")
fig.suptitle("Fitting the simulator's Pi factor to the real e29 pass times", fontsize=10, color=INK, x=0.01, ha="left")
fig.subplots_adjust(bottom=0.2, top=0.85, wspace=0.25)
save(fig, "home1210b-problem-chart-pi-factor-refit.png", "e29_pass_bench.py runs (3 robots, 10 simulated min) and the run's pass_profile.txt; refit_factor.py",
     "The real Pi matches the simulator at about x50, not x31: the bench was about 1.6 times too optimistic.")

# 4 ---- failed curve searches on the board, with the camera's keep-outs
rp = J("replay_fails.json")["rows"]
fig, ax = plt.subplots(figsize=(7.2, 7.6))
ax.add_patch(plt.Rectangle((0, 0), 122, 122, fill=False, ec=INK, lw=1))
tr = collections.defaultdict(list)
for r in csv.DictReader(open(os.path.join(E29, "camera_track.csv"))):
    tr[r["robot"]].append((float(r["x_cm"]), float(r["y_cm"])))
for n, L in tr.items():
    ax.plot([p[0] for p in L[::5]], [p[1] for p in L[::5]], ",", color=COLR[n], alpha=0.25)
for r in csv.DictReader(open(os.path.join(E29, "keepouts.csv"))):
    if r["what"].startswith("new object"):
        ax.add_patch(plt.Circle((float(r["x"]), float(r["y"])), float(r["r"]), color="#7a52c7", alpha=0.35, lw=0))
CC = {"edge allows some; keep-outs refuse the rest": ("#7a52c7", "edges allow some curves; the camera's keep-outs refuse the rest"),
      "edge alone refuses every candidate": ("#dc3c3d", "the edge alone refuses every curve"),
      "edge and keep-outs allow some (refused live by something not modelled)": ("#f2a600", "not explained offline")}
for c, (col, lab) in CC.items():
    pts = [q for q in rp if q["cat"] == c]
    ax.plot([q["x"] for q in pts], [q["y"] for q in pts], "x", color=col, ms=5, label="%s (%d)" % (lab, len(pts)))
ax.plot([], [], "o", color="#7a52c7", alpha=0.35, label="the camera's 'new objects' (46 keep-outs)")
for n in COLR: ax.plot([], [], "s", color=COLR[n], alpha=0.5, label="%s's track" % n)
ax.set_xlim(-3, 125); ax.set_ylim(-3, 125); ax.set_aspect("equal"); style(ax)
ax.legend(fontsize=7, frameon=False, loc="upper right", bbox_to_anchor=(1.0, -0.06), ncol=2)
ax.set_title("Where curve searches found nothing (256), and why, on the 122 cm board", fontsize=10, color=INK, loc="left")
fig.subplots_adjust(bottom=0.24, top=0.95)
save(fig, "home1210b-problem-chart-failed-searches-map.png", "curve_search.csv, keepouts.csv, camera_track.csv of the e29 run; replay_fails.py",
     "Most failed searches sit in Left's strip along the bottom side, inside a cloud of false camera keep-outs.")

# 5 ---- edge band
eb = J("edge_band.json"); dd = eb["d_cm"]
fig, ax = plt.subplots(figsize=(8, 4.3))
HC = {-90: ("straight at the edge", "#dc3c3d"), -45: ("45 deg toward it", "#f2a600"), 0: ("along it", "#7a52c7"),
      45: ("45 deg away", "#257de0"), 90: ("straight away", "#00b894")}
for h, (lab, col) in HC.items():
    ax.plot(dd, [100 * v for v in eb["share"]["u1.8_h%d" % h]], color=col, lw=1.5, label="heading " + lab)
    ax.plot(dd, [100 * v for v in eb["share"]["u3.7_h%d" % h]], color=col, lw=0.8, ls="--")
ax.set_xlabel("robot's middle from the edge (cm)", fontsize=8, color=MUTED); ax.set_ylabel("% of menu curves allowed", fontsize=8, color=MUTED)
ax.legend(fontsize=7, frameon=False, loc="lower right"); style(ax)
ax.set_title("How much of the curve menu the edge rule allows near one edge (solid: doubt 1.8 cm, dashed: 3.7 cm)", fontsize=9.5, color=INK, loc="left")
fig.subplots_adjust(bottom=0.2, top=0.9)
save(fig, "home1210b-feature-chart-edge-band.png", "geometry from the repo's own curve and clearance code, no robots, no keep-outs; edge_band.py",
     "Facing the edge, nothing fits closer than 30 cm; heading along or away, some curve always fits from 15 cm out.")

# 6 ---- fix lag
fig, ax = plt.subplots(figsize=(8, 4.2))
for run, D in (("e28", E28), ("e29", E29)):
    al = sorted(float(r["arrived"]) - float(r["t"]) for r in csv.DictReader(open(os.path.join(D, "camera_track.csv"))) if r["arrived"])
    bl = []
    for l in open(os.path.join(D, "bridge/events.jsonl")):
        try: e = json.loads(l)
        except ValueError: continue
        if e.get("kind") == "status" and "t_frame" in e: bl.append(e["t"] - e["t_frame"])
    bl.sort()
    ax.plot(al, [100 * (i + 1) / len(al) for i in range(len(al))], color=RUNC[run], lw=1.6, label="%s: picture -> planner" % run)
    ax.plot(bl, [100 * (i + 1) / len(bl) for i in range(len(bl))], color=RUNC[run], lw=1, ls="--", label="%s: picture -> camera bridge's answer" % run)
ax.axvline(1.0, color="#dc3c3d", lw=0.8, ls=":"); ax.text(1.02, 5, "1 s", fontsize=7, color="#dc3c3d")
ax.set_xlim(0, 8); ax.set_xlabel("seconds after the picture was taken", fontsize=8, color=MUTED); ax.set_ylabel("% of camera fixes", fontsize=8, color=MUTED)
ax.legend(fontsize=7, frameon=False, loc="lower right"); style(ax)
ax.set_title("How old a camera fix is when it reaches the camera bridge and the planner", fontsize=10, color=INK, loc="left")
fig.subplots_adjust(bottom=0.2, top=0.9)
save(fig, "home1210b-feature-chart-fix-lag-e28-vs-e29.png", "camera_track.csv (arrived - picture time) and bridge/events.jsonl (t - t_frame) of both runs; e29_checks.py",
     "On e29 nearly all the lag is the camera bridge itself (about 0.5 s); the planner adds little, where on e28 it added seconds.")

# 7 ---- accuracy
fig, ax = plt.subplots(figsize=(8, 4.2))
for run, D, ls in (("e28", E28, "--"), ("e29", E29, "-")):
    fo = collections.defaultdict(list)
    for r in csv.DictReader(open(os.path.join(D, "follow.csv"))):
        try:
            if r["state"] != "nopose": fo[r["robot"]].append((float(r["t_recv"]), float(r["x_cm"]), float(r["y_cm"])))
        except ValueError: pass
    for n in fo: fo[n].sort()
    E = collections.defaultdict(list)
    for r in csv.DictReader(open(os.path.join(D, "camera_track.csv"))):
        F_ = fo.get(r["robot"]); t = float(r["t"])
        if not F_: continue
        i = bisect.bisect_left(F_, (t,))
        if i == 0 or i >= len(F_): continue
        a, b = F_[i - 1], F_[i]
        if t - a[0] > 0.3 or b[0] - t > 0.3: continue
        w = (t - a[0]) / max(1e-6, b[0] - a[0])
        E[r["robot"]].append(math.dist((float(r["x_cm"]), float(r["y_cm"])), (a[1] + w * (b[1] - a[1]), a[2] + w * (b[2] - a[2]))))
    for n in ("Left", "Center", "Right"):
        e = sorted(E[n]); ax.plot(e, [100 * (i + 1) / len(e) for i in range(len(e))], color=COLR[n], lw=1.4 if run == "e29" else 0.9, ls=ls,
                                  label="%s %s (%.1f %% within)" % (n, run, 100 * sum(1 for x in e if x <= 4.75) / len(e)))
ax.axvline(4.75, color="#dc3c3d", lw=0.8, ls=":"); ax.text(4.85, 3, "half a body, 4.75 cm", fontsize=7, color="#dc3c3d")
ax.axhline(99, color=MUTED, lw=0.6, ls=":"); ax.set_xlim(0, 15); ax.set_ylim(0, 101)
ax.set_xlabel("distance between the robot's own pose and the camera's sighting (cm)", fontsize=8, color=MUTED)
ax.set_ylabel("% of sightings", fontsize=8, color=MUTED); ax.legend(fontsize=7, frameon=False, loc="lower right", ncol=2); style(ax)
ax.set_title("How close each robot's own position stayed to the camera's, e28 (dashed) vs e29 (solid)", fontsize=10, color=INK, loc="left")
fig.subplots_adjust(bottom=0.2, top=0.9)
save(fig, "home1210b-feature-chart-accuracy-vs-camera.png", "follow.csv (the robot's fused pose) against camera_track.csv at the picture's time, both runs; e29_checks.py",
     "On e29 the robots stayed within half a body of the camera 99.5 % of the time; only Right fell short of 99 %.")
