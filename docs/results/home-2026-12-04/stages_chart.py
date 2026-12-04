#!/usr/bin/env python3
# Home free roam 4 Dec 2026 (run 20261204-060211-freeroam): what each robot was doing over the 4 h, the stage table,
# and the planner's pass time. Mirrors docs/results/home-2026-11-13/stages_chart.py.
# usage: python3 -I stages_chart.py RUN_DIR OUT.png [OUT_TABLE.md]
# v1 2026-12-04: first version.
#
# Each motion.csv sample (about one a second) is put in ONE class, in this order:
#   self-rescue  inside a run of ladder / search / tilt-recovery steps (rescue.csv, recovery.csv, and moves.csv rows of
#                kind rescue*, search turn, recover:*, wiggle, outback) no more than GAP_S apart; wheels turning or not
#   driving      translating = 1 (its own wheels show 1 cm/s or more)
#   turning      any = 1 and translating = 0, outside a self-rescue run (a roaming turn on the spot)
#   held         standing and (lost = 1, or inside a full stop of breaks.csv)
#   idle         standing, not lost, no full stop (between moves, waiting for a plan)
# GAP_S = 30 s is CHOSEN (the ladder's own step spacing was 6-8 s for Left and Center; Right's was about 137 s, so
# Right's waits between its steps count as held). DOE: no (it only sorts rows; the table shows any-motion and driving
# shares that do not depend on it).
import csv, sys, bisect, collections, datetime
D, OUT = sys.argv[1], sys.argv[2]
TAB = sys.argv[3] if len(sys.argv) > 3 else None
GAP_S = 30.0
NAMES = ["Left", "Center", "Right"]
CLS = ["driving", "turning", "self-rescue", "held", "idle"]
COL = {"driving": "#257de0", "turning": "#f47230", "self-rescue": "#00b894", "held": "#f2a600", "idle": "#c9c9c9"}
LAB = {"driving": "driving", "turning": "turning on the spot (roaming)", "self-rescue": "self-rescue (ladder, search, tilt recovery)",
       "held": "held (lost or in a full stop, standing)", "idle": "idle (standing between moves)"}

def rd(f):
    return list(csv.DictReader(open(D + "/" + f, newline="")))
mo = rd("motion.csv")
t0 = min(float(r["t"]) for r in mo); tend = max(float(r["t"]) for r in mo)
RK = ("rescue", "search turn", "recover:", "wiggle", "outback")
marks = collections.defaultdict(list)
for r in rd("rescue.csv") + rd("recovery.csv"):
    marks[r["robot"]].append(float(r["t"]))
for r in rd("moves.csv"):
    if r["kind"].startswith(RK):
        marks[r["robot"]].append(float(r["t"]))
        try: marks[r["robot"]].append(float(r["t"]) + float(r["dur_s"] or 0))
        except ValueError: pass
epi = {}
for n in NAMES:
    ms = sorted(marks[n]); ep = []
    for t in ms:
        if ep and t - ep[-1][1] <= GAP_S: ep[-1][1] = t
        else: ep.append([t, t])
    epi[n] = ep
brk = collections.defaultdict(list)
for r in rd("breaks.csv"):
    try: brk[r["robot"]].append((float(r["t"]), float(r["t"]) + float(r["dur_s"] or 0)))
    except ValueError: pass
def inside(iv, t):
    i = bisect.bisect_right(iv, [t, 1e18]) - 1 if iv and isinstance(iv[0], list) else bisect.bisect_right(iv, (t, 1e18)) - 1
    return i >= 0 and iv[i][0] <= t <= iv[i][1]
seg = {}; tot = {}; anyw = {}; rowany = {}
for n in NAMES:
    rows = [r for r in mo if r["robot"] == n]
    brk[n].sort(); s = []; c = collections.Counter(); a = 0.0
    for r, nx in zip(rows, rows[1:] + [None]):
        t = float(r["t"]); e = float(nx["t"]) if nx else tend
        if inside(epi[n], t): k = "self-rescue"
        elif r["translating"] == "1": k = "driving"
        elif r["any"] == "1": k = "turning"
        elif r["lost"] == "1" or inside(brk[n], t): k = "held"
        else: k = "idle"
        c[k] += e - t
        if r["any"] == "1": a += e - t
        if s and s[-1][2] == k: s[-1][1] = e
        else: s.append([t, e, k])
    seg[n] = s; tot[n] = c; anyw[n] = a
    rowany[n] = 100.0 * sum(r["any"] == "1" for r in rows) / len(rows)
span = tend - t0
lines = ["| robot | driving | turning on the spot (roaming) | self-rescue | held | idle | wheels turning, by time | wheels turning, by rows (the 13 Nov way) |",
         "|---|---|---|---|---|---|---|---|"]
for n in NAMES:
    lines.append("| %s | %s | %.1f %% | %.1f %% |" % (n, " | ".join("%.1f %%" % (100 * tot[n][k] / span) for k in CLS),
                                                  100 * anyw[n] / span, rowany[n]))
print("\n".join(lines))
print("run time 0 = %s local; span %.0f s" % (datetime.datetime.fromtimestamp(t0, datetime.timezone(datetime.timedelta(hours=-5))).strftime("%H:%M:%S"), span))
if TAB: open(TAB, "w").write("\n".join(lines) + "\n")

import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
def h(t): return (float(t) - t0) / 60.0
fig, (a, b) = plt.subplots(2, 1, figsize=(11, 5.4), sharex=True, gridspec_kw={"height_ratios": [2.2, 1.2], "hspace": 0.62})
for i, n in enumerate(NAMES):
    for s, e, k in seg[n]:
        a.barh(i, h(e) - h(s), left=h(s), color=COL[k], height=0.62, linewidth=0)
for k in CLS: a.barh(-5, 0, color=COL[k], label=LAB[k])
a.set_yticks([0, 1, 2], NAMES); a.set_ylim(2.6, -0.6); a.set_xlim(0, span / 60.0)
for x, ls, lb in ((1956.9 / 60, "-", "Center tips over the left edge (06:40:03)"), (2207.6 / 60, "--", "Nick lifts Center, moves Left and Right (06:44:14)")):
    a.axvline(x, color="#191919", lw=1.0, ls=ls, label=lb)
a.legend(ncol=3, fontsize=7.5, loc="upper center", bbox_to_anchor=(0.5, -0.07), frameon=False)
a.set_title("What each robot was doing, home free roam 4 Dec 2026, 06:07-10:07 (Pi code 670e2ef, robots on firmware 2026-11-05d)", fontsize=9.5, color="#191919")
a.tick_params(labelsize=8.5, colors="#666666"); [sp.set_visible(False) for sp in a.spines.values()]
pm = rd("pi_monitor.csv")
xs = [h(r["t"]) for r in pm if r["loop_work_ms_p95"] not in ("", None) and float(r["t"]) >= t0]
ys = [float(r["loop_work_ms_p95"]) / 1000 for r in pm if r["loop_work_ms_p95"] not in ("", None) and float(r["t"]) >= t0]
b.plot(xs, ys, color="#666666", lw=0.7, label="planner pass (slowest 1 in 20, every 2 s)")
b.axhline(0.05, color="#dc3c3d", ls=":", lw=1.2, label="aim: one pass every 0.05 s")
b.axhline(1.5, color="#191919", ls="-.", lw=0.9, label="robots' watchdog: stop after 1.5 s without the Pi")
b.set_yscale("log"); b.set_ylabel("planner pass (s)", fontsize=8, color="#666666"); b.set_xlabel("minutes since the roam started (06:07:26)", fontsize=8, color="#666666")
b.legend(ncol=3, fontsize=7.5, loc="upper center", bbox_to_anchor=(0.5, 1.33), frameon=False)
b.tick_params(labelsize=8, colors="#666666"); b.grid(axis="y", color="#e6e6e6", lw=0.6); [sp.set_visible(False) for sp in b.spines.values()]
fig.text(0.01, 0.008, "Measured: motion.csv, moves.csv, rescue.csv, recovery.csv, breaks.csv (the run's own logs) and pi_monitor.csv (planner loop), run 20261204-060211-freeroam. Classes: see stages_chart.py.", fontsize=7, color="#666666")
fig.subplots_adjust(left=0.07, right=0.985, top=0.93, bottom=0.11); fig.savefig(OUT, dpi=120)
