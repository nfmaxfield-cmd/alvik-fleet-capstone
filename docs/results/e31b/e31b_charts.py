#!/usr/bin/env python3
# Build e31b charts: the failed-wheel check replayed on the battery-out run's own wheel rows, and the gate runs per seed.
# Read only (the simulator's JSON outputs and the test fixture).
# usage: python3 -I e31b_charts.py TOOLS_FLEET GATE_DIR OUT_DIR TAG[,TAG...]   (TAG files: GATE_DIR/TAG-s<seed>.json)
# v1 2026-12-11: first version. Colours: the repo's (Left #257de0, Center #f47230, Right #00b894; main grey).
import csv, json, glob, os, sys
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
FL, GD, OUT, TAGS = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4].split(",")
sys.path.insert(0, os.path.abspath(FL))
import freeroam_core as FC
INK, MUTED, GRID = "#191919", "#666666", "#e6e6e6"
os.makedirs(OUT, exist_ok=True)


def style(ax):
    ax.tick_params(labelsize=8, colors=MUTED); [sp.set_visible(False) for sp in ax.spines.values()]
    ax.grid(color=GRID, lw=0.6); ax.set_axisbelow(True)


def save(fig, name, src, sentence):
    fig.text(0.01, 0.012, "Data: " + src + ".   " + sentence, fontsize=7.5, color=MUTED, ha="left", va="bottom", wrap=True)
    fig.savefig(os.path.join(OUT, name), dpi=100); plt.close(fig); print("wrote", name)


# 1 ---- the failed-wheel check on the real rows
data = os.path.join(FL, "tests", "data", "battery_run_wheels.csv")
rows = {}
with open(data) as f:
    for r in csv.DictReader(l for l in f if not l.startswith("#")):
        rows.setdefault(r["robot"], []).append((float(r["t_s"]), float(r["wl_rpm"]), float(r["wr_rpm"]),
                                                 r["step_on"] == "1"))
fig, ax = plt.subplots(figsize=(10, 4.2)); style(ax)
for n, col, off in (("Center", "#f47230", 0.0), ("Left", "#257de0", -1150.0)):
    logs = []
    c = FC.Controller([n], (0, 0, 122, 122), lambda *a: None, lambda tb, r: logs.append((tb, r)), pose_source="blend")
    c.quiet_push = True
    c.R[n].mode = "idle"
    for t, wl, wr, on in rows[n]:
        c.t = t
        c.on_wheels(n, t, wl, wr, on)
        if c.R[n].__dict__.get("wheel_strikes_due"):
            c.wheel_judge(c.R[n])
    w = [r for tb, r in logs if tb == "wheels"]
    xs = [(r["t"] + off) / 60.0 for r in w]
    ax.plot(xs, [r["ratio"] for r in w], "o-", color=col, lw=1.6, ms=4)
    lab = "Center (minutes 31-40)" if n == "Center" else "Left (minutes 50-59, shifted to share the axis)"
    ax.text(xs[-1] + 0.1, w[-1]["ratio"], lab, fontsize=8, color=INK, va="center")
    ev = [r for tb, r in logs if tb == "events" and r.get("kind") == "WHEEL FAILED"] if False else []
ax.axhline(FC.WHEEL_DEAD_RATIO, ls="--", color=MUTED, lw=1)
ax.text(30.9, FC.WHEEL_DEAD_RATIO + 0.03, "failed below %.2f (derived), two windows in a row" % FC.WHEEL_DEAD_RATIO,
        fontsize=8, color=MUTED)
ax.axvline(2036 / 60.0, color="#f47230", ls=":", lw=1)
ax.text(2036 / 60.0 - 0.1, 0.55, "Center's right wheel\nstops (22:27)", ha="right", fontsize=8, color=INK)
ax.set_ylim(-0.05, 1.1); ax.set_xlim(30.5, 42)
ax.set_xlabel("minutes since the start of the battery-out run", fontsize=9, color=MUTED)
ax.set_ylabel("slower wheel's turning share / faster's", fontsize=9, color=MUTED)
ax.set_title("The failed-wheel check replayed on the real run, one point per 30 s of driving", fontsize=11, color=INK,
             loc="left")
fig.subplots_adjust(bottom=0.22)
save(fig, "e31b-feature-chart-failed-wheel-check-replay.png", "the battery-out run's raw.csv wheel rows (test fixture "
     "battery_run_wheels.csv) through freeroam_core.on_wheels / wheel_judge", "Healthy wheels stay near 1; Center's drops "
     "to 0 when its right wheel stops, and the second window under the line flags the failed wheel about a minute later.")

# 2 ---- the gates per seed
names = {"main": "main (e30)", "h0": "e31b, hold off", "ne": "e31b, no escape on the loop", "hd": "e31b, hold"}
cols = {"main": "#9a9a9a", "h0": "#30638e", "ne": "#00798c", "hd": "#edae49"}
R = {t: [json.load(open(f)) for f in sorted(glob.glob(os.path.join(GD, "%s-s*.json" % t)))] for t in TAGS}
fig, axs = plt.subplots(1, 3, figsize=(12, 4.4))
for ax, (k, lab) in zip(axs, (("moving_pct", "driving, % of the time"), ("hard_stops", "hard stops per run"),
                              ("bunch_pct", "two robots under 40 cm, % of the time"))):
    style(ax)
    for i, t in enumerate(TAGS):
        v = [r[k] for r in R[t]]
        ax.plot([i] * len(v), v, "o", color=cols.get(t, INK), ms=7, alpha=0.8, mec="white")
        ax.plot([i - 0.25, i + 0.25], [sum(v) / len(v)] * 2, color=INK, lw=2)
    ax.set_xticks(range(len(TAGS))); ax.set_xticklabels([names.get(t, t) for t in TAGS], fontsize=7.5, rotation=15)
    ax.set_title(lab, fontsize=9, color=INK, loc="left")
    if k == "moving_pct":
        ax.axhline(65, ls="--", color=MUTED, lw=1); ax.text(-0.4, 66, "gate 65 %", fontsize=7.5, color=MUTED)
fig.suptitle("Gate runs: 20 simulated minutes per seed, 3 robots, every fault on", fontsize=11, color=INK, x=0.01,
             ha="left")
fig.subplots_adjust(bottom=0.27, top=0.85, wspace=0.3)
save(fig, "e31b-chart-gate-runs-per-seed.png", "coord_bench.py JSON per seed (faults, false camera objects, the 0.55 s "
     "overhead lag, an 18 s dead camera, front-sensor floor readings; Pi x50)", "Each dot is one seed and each bar the "
     "mean; the dashed line is the 65 % driving gate.")
