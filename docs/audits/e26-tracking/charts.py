#!/usr/bin/env python3
"""e26 tracking audit charts. Read only on the run folders; writes PNGs to OUT_DIR.
Usage: python3 -I charts.py MORNING_RUN NIGHT_RUN SCHOOL30_PARENT OUT_DIR"""
import csv, os, sys, collections as C
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import textwrap

MORN, NIGHT, SCHOOL, OUT = sys.argv[1:5]
BLUE, ORANGE, AQUA, YELLOW, MAG, GREEN, VIOLET, RED = ("#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac",
                                                       "#008a17", "#6a4ce2", "#ec4647")
INK, INK2 = "#191919", "#666666"
W = lambda t: "\n".join(textwrap.wrap(t, 130))
plt.rcParams.update({"font.size": 9, "axes.edgecolor": INK2, "axes.labelcolor": INK, "xtick.color": INK2,
                     "ytick.color": INK2, "axes.spines.top": False, "axes.spines.right": False,
                     "axes.grid": True, "grid.color": "#e6e6e6", "grid.linewidth": 0.6})

def batches(run):
    B = C.defaultdict(lambda: C.defaultdict(list))
    with open(os.path.join(run, "camera_track.csv")) as fh:
        for r in csv.DictReader(fh):
            B[float(r["arrived"])][r["robot"]].append(float(r["t"]))
    ks = sorted(B)
    gap = np.diff(ks)
    newest, fwd, last = [], [], {}
    for a in ks:
        for n, ts in B[a].items():
            newest.append(a - max(ts))
            if a - last.get(n, -9) >= 0.1:
                last[n] = a
                fwd.append(a - min(ts))
    return np.array(newest), gap, np.array(fwd)

def cdf(ax, v, color, label, ls="-"):
    v = np.sort(v); y = np.arange(1, len(v) + 1) / len(v)
    ax.plot(v, 100 * y, color=color, lw=2, ls=ls, label=label)

# 1. the latency chain
fig, axs = plt.subplots(1, 2, figsize=(10, 3.8), sharey=True)
for ax, run, title in ((axs[0], MORN, "Morning 4 Dec (e24b Pi)"), (axs[1], NIGHT, "Night 4 Dec (e25 Pi)")):
    nw, gap, fw = batches(run)
    cdf(ax, nw, BLUE, "newest picture's age when the run reads it")
    cdf(ax, gap, AQUA, "time between the run's reads of the camera")
    cdf(ax, fw, ORANGE, "age of the fix the run forwards to the robot")
    for x, lab in ((1.0, "robots' limit now (1.0 s)"), (1.5, "e21 firmware (1.5 s)")):
        ax.axvline(x, color=INK2, lw=0.8, ls="--")
        ax.text(x + 0.05, 4, lab, color=INK2, fontsize=7.5, rotation=90, va="bottom")
    ax.set_xlim(0, 6); ax.set_title(title, fontsize=10, color=INK, loc="left")
    ax.set_xlabel("seconds")
axs[0].set_ylabel("% of reads at or under")
axs[1].legend(loc="lower right", fontsize=7.5, frameon=False)
fig.suptitle("Camera fix delay, split by stage (source: camera_track.csv of each run; replay of freeroam.py's forward rule)",
             fontsize=9, color=INK2, x=0.01, ha="left")
fig.text(0.01, 0.01, W("The camera delivers a picture about 0.35 s old, but the run reads the camera only every 0.5-1.7 s and "
         "then forwards the OLDEST waiting fix, so most fixes reach the robot past its 1 s limit."), fontsize=8.5, color=INK)
fig.tight_layout(rect=(0, 0.05, 1, 0.95))
fig.savefig(os.path.join(OUT, "e26audit-problem-chart-fix-delay-by-stage.png"), dpi=130); plt.close(fig)

# 2. firmware refusals, home against school
def refused(run_dir):
    last = {}
    with open(os.path.join(run_dir, "follow.csv")) as fh:
        for r in csv.DictReader(fh):
            try:
                last[(r["robot"], r["run"])] = (int(float(r["fixes_used"])), int(float(r["fixes_rejected"])))
            except Exception:
                pass
    agg = C.defaultdict(lambda: [0, 0])
    for (n, _), (u, j) in last.items():
        agg[n][0] += u; agg[n][1] += j
    return {n: 100.0 * v[1] / max(1, sum(v)) for n, v in agg.items()}
def predicted(run):
    B = C.defaultdict(lambda: C.defaultdict(list))
    with open(os.path.join(run, "camera_track.csv")) as fh:
        for r in csv.DictReader(fh):
            B[float(r["arrived"])][r["robot"]].append(float(r["t"]))
    out, last = C.defaultdict(list), {}
    for a in sorted(B):
        for n, ts in B[a].items():
            if a - last.get(n, -9) >= 0.1:
                last[n] = a; out[n].append(a - min(ts) > 1.0)
    return {n: 100.0 * sum(v) / len(v) for n, v in out.items()}
labels, meas, pred, cols = [], [], [], []
for d in sorted(os.listdir(SCHOOL)):
    p = os.path.join(SCHOOL, d, "run")
    if os.path.exists(os.path.join(p, "follow.csv")):
        for n, v in refused(p).items():
            labels.append("school %s %s" % (d[9:13], n)); meas.append(v); pred.append(None); cols.append(AQUA)
for run, tag in ((MORN, "home morning"), (NIGHT, "home night")):
    m, pr = refused(run), predicted(run)
    for n in ("Left", "Center", "Right"):
        labels.append("%s %s" % (tag, n)); meas.append(m[n]); pred.append(pr[n]); cols.append(BLUE)
fig, ax = plt.subplots(figsize=(9, 4.2))
y = np.arange(len(labels))[::-1]
ax.hlines(y, 0, meas, color="#d0d0d0", lw=1)
ax.scatter([m for m, c in zip(meas, cols) if c == AQUA], [yy for yy, c in zip(y, cols) if c == AQUA], s=46, color=AQUA, zorder=3, edgecolor="white", linewidth=1.5, label="school, measured (robot's own FOLLOW counters)")
ax.scatter([m for m, c in zip(meas, cols) if c == BLUE], [yy for yy, c in zip(y, cols) if c == BLUE], s=46, color=BLUE, zorder=3, edgecolor="white", linewidth=1.5, label="home, measured")
py = [yy for yy, p in zip(y, pred) if p is not None]; pv = [p for p in pred if p is not None]
ax.scatter(pv, py, s=46, facecolor="none", edgecolor=ORANGE, linewidth=2, zorder=4,
           label="replay: forwarded fix over 1.0 s old")
ax.set_yticks(y); ax.set_yticklabels(labels, fontsize=8); ax.set_xlim(0, 100)
ax.set_xlabel("% of camera fixes the robot refused")
for yy, v in zip(y, meas):
    ax.text(v + 1.5, yy, "%.0f %%" % v if v >= 1 else "%.1f %%" % v, va="center", fontsize=7.5, color=INK)
ax.legend(loc="upper right", fontsize=7.5, frameon=False)
ax.set_title("Camera fixes refused by the robots, same firmware (fix_max_age_ms 1000), school Mission Control vs home free roam\n"
             "(source: follow.csv of the 5 school runs of 30 Nov and the two home runs of 4 Dec)", fontsize=8.5, color=INK2, loc="left")
fig.text(0.01, 0.01, W("At school the robots refused 0.1-2.4 % of fixes; at home 51-83 %, and replaying the home run's forward rule "
         "explains most of that."), fontsize=8.5, color=INK)
fig.tight_layout(rect=(0, 0.05, 1, 1))
fig.savefig(os.path.join(OUT, "e26audit-problem-chart-fix-refusals-home-vs-school.png"), dpi=130); plt.close(fig)

# 3. drift: measured against what the run assumed
d = np.array([1, 3.5, 7.5, 12.5, 17.5, 25, 35, 50, 70])        # Appendix A bin middles of the night report
med = np.array([0.6, 1.3, 1.7, 2.2, 2.5, 3.0, 3.2, 3.5, 4.0])
p90 = np.array([2.5, 3.6, 4.1, 4.3, 4.9, 5.7, 6.9, 7.2, 7.6])
p99 = np.array([3.9, 4.8, 5.8, 6.0, 7.0, 8.8, 10.7, 11.4, 12.4])
xs = np.linspace(0, 80, 200)
fig, ax = plt.subplots(figsize=(8.5, 4.2))
ax.plot(d, med, color=BLUE, lw=2, marker="o", ms=4, label="measured median")
ax.plot(d, p90, color=AQUA, lw=2, marker="o", ms=4, label="measured 90 %")
ax.plot(d, p99, color=VIOLET, lw=2, marker="o", ms=4, label="measured 99 %")
ax.plot(xs, 2.0 + 0.07 * xs, color=INK2, lw=1.5, ls=":", label="the run's prior (2 cm + 0.07 cm per cm)")
ax.plot(xs, 2.0 + 1.0 * xs, color=RED, lw=2, ls="--", label="the run's late-fix estimate (2 cm + 1.00 cm per cm)")
ax.axhline(4.75, color=ORANGE, lw=1.2)
ax.text(79, 4.95, "half a body (4.75 cm)", ha="right", fontsize=7.5, color=INK)
ax.set_ylim(0, 25); ax.set_xlim(0, 80)
ax.set_xlabel("cm the wheels drove since the camera's last position (blind)")
ax.set_ylabel("position error, cm")
ax.legend(loc="upper left", fontsize=7.5, frameon=False)
ax.set_title("Wheels-and-gyro error against the camera, 1,133 virtual dropouts, home night 4 Dec\n"
             "(source: blind_reckoning.py, night report Appendix A; the run's own estimate from late_fix.csv and freeroam_core.drift_rate)",
             fontsize=8.5, color=INK2, loc="left")
fig.text(0.01, 0.01, W("The real drift grows about 0.1 cm per cm on top of the camera's own 4 cm noise; the run assumed 1 cm per cm, "
         "so it slowed or stopped robots that were well inside their margins."), fontsize=8.5, color=INK)
fig.tight_layout(rect=(0, 0.05, 1, 1))
fig.savefig(os.path.join(OUT, "e26audit-problem-chart-drift-assumed-vs-measured.png"), dpi=130); plt.close(fig)

# 4. ranking of loss and confusion modes by measured robot-time
items = [
    ("Names confused after a hand move (morning, e24b; F3 class; upper bound)", 23640, RED),
    ("Heading ~100 deg wrong, unseen (N3) -> 42 min hang", 2541, ORANGE),
    ("Late-fix waits: speed zero for the camera (N10 + delay)", 1443, YELLOW),
    ("Hand-moved robot unfound in plain view (N2)", 593, MAG),
    ("Real camera dropouts, 27 in 4 h (lost.csv)", 223, AQUA),
]
fig, ax = plt.subplots(figsize=(9.5, 3.8))
y = np.arange(len(items))[::-1]
ax.hlines(y, 100, [v for _, v, _ in items], color="#d0d0d0", lw=1)
ax.scatter([v for _, v, _ in items], y, s=60, color=BLUE, zorder=3, edgecolor="white", linewidth=1.5)
for yy, (lab, v, _) in zip(y, items):
    ax.text(v * 1.08, yy, "{:,} s".format(v), va="center", fontsize=8, color=INK)
ax.set_xscale("log"); ax.set_xlim(100, 80000)
ax.set_yticks(y); ax.set_yticklabels([l for l, *_ in items], fontsize=8)
ax.set_xlabel("robot-seconds lost (log scale: each grid step is 10 times the last)")
ax.set_title("Where tracking lost or confused a robot, by measured robot-time\n(sources: home morning and night reports of 4 Dec, "
             "zeros.csv, lost.csv)", fontsize=8.5, color=INK2, loc="left")
fig.text(0.01, 0.01, W("A name confusion after a hand move cost the most by far; the wrong heading came next. Refused fixes and "
         "'unexplained' stops are left out: their cost cannot be separated from the others."), fontsize=8.5, color=INK)
fig.tight_layout(rect=(0, 0.06, 1, 1))
fig.savefig(os.path.join(OUT, "e26audit-problem-chart-loss-ranking.png"), dpi=130); plt.close(fig)
print("ok")
