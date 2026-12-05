#!/usr/bin/env python3
"""e26 planning audit charts. Read only on the run folders and this folder's result files; writes PNGs to OUT_DIR.
Usage: python3 -I charts.py REPO NIGHT_RUN SCHOOL23_PARENT SCHOOL30_PARENT OUT_DIR
Changelog: planaudit-charts-2026-12-05a  first version."""
import bisect, csv, glob, json, os, sys, statistics as st, textwrap, collections as C
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

REPO, NIGHT, S23, S30, OUT = sys.argv[1:6]
HERE = os.path.join(REPO, "docs/audits/e26-planning")
sys.path.insert(0, os.path.join(REPO, "tools"))
import raw_units as RU
T0 = 1796429885.25; TE = T0 + 4 * 3600
BLUE, ORANGE, AQUA, YELLOW, MAG, GREEN, VIOLET, RED = ("#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac",
                                                       "#008a17", "#6a4ce2", "#ec4647")
GREY = "#9a9a9a"
INK, INK2 = "#191919", "#666666"
W = lambda t, n=135: "\n".join(textwrap.wrap(t, n))
plt.rcParams.update({"font.size": 9, "axes.edgecolor": INK2, "axes.labelcolor": INK, "xtick.color": INK2,
                     "ytick.color": INK2, "axes.spines.top": False, "axes.spines.right": False,
                     "axes.grid": True, "grid.color": "#e6e6e6", "grid.linewidth": 0.6})

def rd(f): return list(csv.DictReader(open(f)))

# ---- 1. stoppage ranked, coloured by who owns it ------------------------------------------------------------------
z = [r for r in rd(os.path.join(NIGHT, "zeros.csv")) if T0 <= float(r["t"]) <= TE]
by = C.defaultdict(float)
for r in z: by[r["why"].split(":")[0].split(" (")[0]] += float(r["dur_s"])
br = C.defaultdict(float)
for r in rd(os.path.join(NIGHT, "breaks.csv")):
    try:
        if T0 <= float(r["t"]) <= TE: br[r.get("why", "")[:40]] += float(r.get("dur_s") or 0)
    except ValueError: pass
rows = [("no curve fits from a stand", by["no curve fits from a stand"], "planning (+ edge belief N1)"),
        ("\"unexplained\": robot idle, nothing queued (74 %)", by["unexplained"], "planning loop (decision latency)"),
        ("tilt recovery (Right's hang)", by["tilt recovery"], "tracking / e25b (N3, N4)"),
        ("self-rescue steps", by["self-rescue"], "planning"),
        ("late fixes: waits for the camera", by["late fixes"], "tracking (audit: removed)"),
        ("trophy breaks", by["trophy break"], "planning"),
        ("creeps standing (edge doubt, stood still)", by["creep"], "planning (+ edge belief N1)"),
        ("halt (reflex)", by["halt"], "planning"),
        ("reverse rung", by["reverse"], "planning")]
col = {"planning (+ edge belief N1)": BLUE, "planning loop (decision latency)": VIOLET, "planning": AQUA,
       "tracking / e25b (N3, N4)": ORANGE, "tracking (audit: removed)": YELLOW}
rows.sort(key=lambda q: q[1])
fig, ax = plt.subplots(figsize=(10, 4.2))
for i, (lab, v, own) in enumerate(rows):
    ax.barh(i, v, color=col[own], height=0.62)
    ax.text(v + 150, i, "%s s" % format(int(round(v)), ","), va="center", fontsize=8, color=INK)
ax.set_yticks(range(len(rows))); ax.set_yticklabels([q[0] for q in rows], fontsize=8)
ax.set_xlabel("robot-seconds at speed zero, 3 robots x 4 h = 43,200 robot-s")
for own, c in col.items(): ax.barh([0], [0], color=c, label=own)
ax.legend(loc="lower right", fontsize=7.5, frameon=False, title="who owns it", title_fontsize=7.5)
ax.grid(axis="y", visible=False)
fig.suptitle("Speed-zero time by the run's own reason, night 4 Dec (source: zeros.csv; owner from follow.csv, moves.csv and the code)",
             fontsize=9, color=INK2, x=0.01, ha="left")
fig.text(0.01, 0.01, W("The two largest causes belong to planning: robots standing because no curve fitted, though 91 % of that "
         "time they were 25 cm or more from a real side, and robots idle with nothing queued while the Pi's loop decided."), fontsize=8.5, color=INK)
fig.tight_layout(rect=(0, 0.06, 1, 0.94))
fig.savefig(os.path.join(OUT, "e26planaudit-problem-chart-stoppage-by-owner.png"), dpi=130); plt.close(fig)

# ---- 2. the pass does not depend on what the planner has to do; where the CPU goes offline ------------------------
pm = [(float(r["t"]), float(r["loop_work_ms_p95"]) / 1000) for r in rd(os.path.join(NIGHT, "pi_monitor.csv"))
      if r["loop_work_ms_p95"] and T0 <= float(r["t"]) <= TE]
mo = C.defaultdict(list)
for r in rd(os.path.join(NIGHT, "motion.csv")): mo[r["robot"]].append((float(r["t"]), r))
ks = {k: [q[0] for q in v] for k, v in mo.items()}
grp = C.defaultdict(list)
for t, p in pm:
    rs = []
    for n in mo:
        i = bisect.bisect_right(ks[n], t) - 1
        if i >= 0: rs.append(mo[n][i][1])
    grp[sum(r["mode"] == "idle" for r in rs)].append(p)
off = json.load(open(os.path.join(HERE, "offline_measurements.json")))
dh = off["dry_host_split"]; roam = dh["roam_s"]
fr = off["frame_threads"]; frame_share = (fr["frames_25_and_29_fps_90KB"]["wall_s"] - fr["none"]["wall_s"]) / fr["none"]["wall_s"]
parts = [("robot rows in (drain:\nRAW to filter, FOLLOW)", dh["split_s"]["drain"] / roam),
         ("camera fixes in\n(tracking layer)", dh["split_s"]["fixes"] / roam),
         ("controller tick\n(steering + planning)", dh["split_s"]["tick"] / roam),
         ("odometry record refits\n(linprog, own thread)", dh["odo_refit_thread_s"] / roam),
         ("frame-saving threads\n(2 cameras)", frame_share)]
fig, axs = plt.subplots(1, 2, figsize=(11, 4.2), gridspec_kw={"width_ratios": [1, 1.25]})
ax = axs[0]
keys = sorted(grp)
ax.boxplot([grp[k] for k in keys], positions=keys, widths=0.5, showfliers=False,
           medianprops={"color": BLUE, "lw": 2}, boxprops={"color": INK2}, whiskerprops={"color": INK2}, capprops={"color": INK2})
for k in keys: ax.text(k, 0.15, "n %d" % len(grp[k]), ha="center", fontsize=7.5, color=INK2)
ax.axhline(0.05, color=RED, ls=":", lw=1.2); ax.text(3.35, 0.06, "aim 0.05 s", color=RED, fontsize=7.5, ha="right")
ax.axhline(1.5, color=INK2, ls="--", lw=0.8); ax.text(-0.45, 1.2, "robots' watchdog 1.5 s", color=INK2, fontsize=7.5, ha="left")
ax.set_yscale("log"); ax.set_ylim(0.04, 10)
ax.set_xlabel("robots standing between moves at that moment (motion.csv)"); ax.set_ylabel("loop pass, s (slowest 1 in 20, every 2 s)")
ax.set_title("Night 4 Dec, the Pi (pi_monitor.csv)", fontsize=9.5, loc="left", color=INK)
ax = axs[1]
pi = [100 * 5 * v for _, v in parts]
y = np.arange(len(parts))
ax.barh(y, pi, color=[GREEN, AQUA, BLUE, MAG, GREY], height=0.6)
for i, v in enumerate(pi): ax.text(v + 2, i, "%.0f %%" % v, va="center", fontsize=8)
ax.axvline(100, color=RED, ls=":", lw=1.2); ax.text(101, len(parts) - 0.55, "one Pi core", color=RED, fontsize=7.5)
ax.set_yticks(y); ax.set_yticklabels([p[0] for p in parts], fontsize=7.5); ax.invert_yaxis()
ax.set_xlabel("share of ONE Pi core, estimated (this machine's CPU x 5)")
ax.set_title("The same host code offline (freeroam.py --dry, 3 robots, 3 min)", fontsize=9.5, loc="left", color=INK)
ax.grid(axis="y", visible=False)
fig.suptitle("Why a pass takes 2.46 s (sources: pi_monitor.csv, motion.csv; dry_split.py, gil_test.py, offline_measurements.json)",
             fontsize=9, color=INK2, x=0.01, ha="left")
fig.text(0.01, 0.01, W("On the Pi the pass was about 2.5 s however many robots needed a plan, and offline the free-roam process's "
         "parts add up to more than the one core it is pinned to, so the loop runs flat out and every pass waits for everything else."), fontsize=8.5, color=INK)
fig.tight_layout(rect=(0, 0.06, 1, 0.94))
fig.savefig(os.path.join(OUT, "e26planaudit-problem-chart-pass-time-and-cpu.png"), dpi=130); plt.close(fig)

# ---- 3. speed while moving: home night, school, against the wheels' top --------------------------------------------
def speeds(f, t0=None, t1=None, tcol="t_recv"):
    v = []
    for r in csv.DictReader(open(f)):
        try:
            if t0 is not None and not (t0 <= float(r[tcol]) <= t1): continue
            x = abs(RU.speed_cms(r["v_cms"]))
        except (ValueError, TypeError, KeyError): continue
        if x > 0.5: v.append(x)
    return np.array(v)
home = speeds(os.path.join(NIGHT, "raw.csv"), T0, TE)
sch = np.concatenate([speeds(f) for root in (S23, S30) for f in glob.glob(os.path.join(root, "*-visit-robots", "run", "raw.csv"))])
fig, ax = plt.subplots(figsize=(10, 3.8))
for v, c, lab in ((home, BLUE, "home free roam, night 4 Dec (3 robots, e25 Pi)"), (sch, ORANGE, "school Visit points, 23 + 30 Nov (run_plan, 10 cm/s legs)")):
    s = np.sort(v); ax.plot(s, 100 * np.arange(1, len(s) + 1) / len(s), color=c, lw=2, label=lab + ": median %.1f cm/s" % np.median(v))
pr = [json.loads(l) for l in open(os.path.join(HERE, "proto_results.jsonl"))]
pv = [p["speed_when_driving_cms"] for p in pr if p["mode"] == "roam" and p["e99"] == 4.75]
for x in pv: ax.axvline(x, color=GREEN, lw=1, alpha=0.7)
ax.text(np.mean(pv) + 0.15, 8, "prototype, home free roam:\nmean speed while driving,\none line per seed", color=GREEN, fontsize=7.5)
ax.axvline(12.3, color=INK2, ls="--", lw=0.8); ax.text(12.1, 50, "wheels' top on a straight 12.3 cm/s", rotation=90, fontsize=7.5, color=INK2, ha="right", va="center")
ax.set_xlim(0, 14); ax.set_xlabel("speed while the robot moves (cm/s, its own wheels, RAW rows over 0.5 cm/s)"); ax.set_ylabel("% of moving time at or under")
ax.legend(loc="upper left", bbox_to_anchor=(0.17, 1.0), fontsize=7.5, frameon=False)
fig.suptitle("How fast the robots drove when they drove (source: raw.csv of each run via raw_units; proto_results.jsonl)", fontsize=9, color=INK2, x=0.01, ha="left")
fig.text(0.01, 0.01, W("At home the robots crawled at about 1.6 cm/s, a third of the 5 cm/s they were sent, because every drive was "
         "slowed to fit the stretched watchdog; at school, with the same firmware, legs ran at 9 cm/s."), fontsize=8.5, color=INK)
fig.tight_layout(rect=(0, 0.06, 1, 0.94))
fig.savefig(os.path.join(OUT, "e26planaudit-problem-chart-speed-home-vs-school.png"), dpi=130); plt.close(fig)

# ---- 4. the prototype: driving share and CPU per cycle --------------------------------------------------------------
fig, axs = plt.subplots(1, 2, figsize=(11, 4.0))
ax = axs[0]
groups = [("home night (real,\ne25 Pi)", [0.126], RED), ("e25 simulator\n(1 seed)", [0.64], GREY),
          ("school Visit points\n(real, 18 runs)", [], ORANGE),
          ("prototype home\nroam, 3 robots", [p["driving_share"] for p in pr if p["mode"] == "roam" and p["e99"] == 4.75], GREEN),
          ("prototype school\nvisit, 2 robots", [p["driving_share"] for p in pr if p["mode"] == "visit"], AQUA)]
sm = [json.loads(l) for l in open(os.path.join(HERE, "school_motion.jsonl"))]
groups[2] = (groups[2][0], [q["translating"] for q in sm], ORANGE)
for i, (lab, vals, c) in enumerate(groups):
    xs = i + (np.random.default_rng(i).uniform(-0.13, 0.13, len(vals)) if len(vals) > 1 else np.zeros(len(vals)))
    ax.scatter(xs, 100 * np.array(vals), color=c, s=26, zorder=3)
ax.set_xticks(range(len(groups))); ax.set_xticklabels([g[0] for g in groups], fontsize=7.3)
ax.set_ylim(0, 100); ax.set_ylabel("% of robot-time translating")
ax.set_title("Driving share", fontsize=9.5, loc="left", color=INK)
ax.grid(axis="x", visible=False)
ax = axs[1]
for i, (mode, c) in enumerate((("roam", GREEN), ("visit", AQUA))):
    ps = [p for p in pr if p["mode"] == mode and p["e99"] == 4.75]
    for j, k in enumerate(("cycle_cpu_ms_median", "cycle_cpu_ms_p95", "cycle_cpu_ms_max")):
        xs = j + (0.18 if mode == "visit" else -0.18) + np.random.default_rng(j).uniform(-0.06, 0.06, len(ps))
        ax.scatter(xs, [5 * p[k] for p in ps], color=c, s=24, zorder=3, label=("prototype " + mode) if j == 0 else None)
ax.axhline(250, color=INK2, ls="--", lw=0.8); ax.text(2.45, 260, "one planning cycle (0.25 s)", fontsize=7.5, color=INK2, ha="right")
ax.axhline(1500, color=RED, ls=":", lw=1.2); ax.text(2.45, 1560, "watchdog 1.5 s", fontsize=7.5, color=RED, ha="right")
ax.axhline(2460, color=VIOLET, ls=":", lw=1.2); ax.text(2.45, 2560, "today's pass 2.46 s (median)", fontsize=7.5, color=VIOLET, ha="right")
ax.set_yscale("log"); ax.set_ylim(1, 5000)
ax.set_xticks(range(3)); ax.set_xticklabels(["median cycle", "slowest 1 in 20", "slowest cycle"])
ax.set_ylabel("planner CPU a cycle, ms (Pi est.: x 5)")
ax.legend(loc="upper left", fontsize=7.5, frameon=False)
ax.text(0.18, 1.3, "visit: no planning in\nmost cycles (0 ms)", fontsize=7, color=AQUA)
ax.set_title("Planning cost, all robots, per 0.25 s cycle", fontsize=9.5, loc="left", color=INK)
ax.grid(axis="x", visible=False)
fig.suptitle("The horizon-planner prototype against today (sources: proto_results.jsonl, school_motion.jsonl, night report sec. 1)",
             fontsize=9, color=INK2, x=0.01, ha="left")
fig.text(0.01, 0.01, W("Planned ahead in space and time, the prototype kept robots driving 86-96 % of the time with no conflicts, "
         "and its planning cost per cycle stays far under today's pass at the Pi's estimated speed (its slowest cycles reach about 0.3 s)."), fontsize=8.5, color=INK)
fig.tight_layout(rect=(0, 0.06, 1, 0.94))
fig.savefig(os.path.join(OUT, "e26planaudit-feature-chart-horizon-prototype.png"), dpi=130); plt.close(fig)
print("charts written")
