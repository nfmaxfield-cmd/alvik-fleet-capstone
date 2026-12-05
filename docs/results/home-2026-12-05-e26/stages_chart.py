#!/usr/bin/env python3
# Home free roam 5 Dec 2026 (e26 Pi code, firmware 2026-12-04e25, run 20261205-113832-freeroam) against the first
# 20 minutes and the whole of the 4 Dec night (e25 Pi code, firmware 2026-11-05d, run 20261204-191242-freeroam): what
# each robot was doing, the stage table, and the planner's pass time.
# usage: python3 -I stages_chart.py NIGHT_RUN TODAY_RUN OUT.png [OUT_TABLE.md]
# Copied from docs/results/home-2026-12-04-night/stages_chart.py (v1 2026-12-05, morning against night).
# v2 2026-12-05: night against today; the night is also cut to its first WINDOW_S seconds (today's length) so the
#   comparison is like for like in time; a robot that never joined the roam (today: Center, calibration failed) is drawn
#   as "not in the roam" and counted both ways (share of the robots that roamed, and of all three); recovery.csv may be
#   missing (e26 writes none when nothing tilted). The classes are UNCHANGED from v1.
#
# Each motion.csv sample is put in ONE class, in this order (v1's rules, unchanged):
#   self-rescue  inside a run of ladder / search / tilt-recovery steps (rescue.csv, recovery.csv, and moves.csv rows of
#                kind rescue*, search turn, recover:*, wiggle, outback) no more than GAP_S apart
#   driving      translating = 1 and the move under way is not a creep
#   creeping     translating = 1 and the move under way is a creep or creep back (the "never still" 4-5 cm moves)
#   turning      any = 1 and translating = 0, outside a self-rescue run
#   held         standing and (lost = 1, or inside a full stop of breaks.csv)
#   idle         standing, not lost, no full stop
# GAP_S = 30 s is CHOSEN (as in v1). DOE: no (it only sorts rows).
import csv, sys, bisect, collections, os
N_RUN, T_RUN, OUT = sys.argv[1], sys.argv[2], sys.argv[3]
TAB = sys.argv[4] if len(sys.argv) > 4 else None
GAP_S = 30.0
NAMES = ["Left", "Center", "Right"]
CLS = ["driving", "creeping", "turning", "self-rescue", "held", "idle"]
COL = {"driving": "#257de0", "creeping": "#9ec5f4", "turning": "#f47230", "self-rescue": "#00b894", "held": "#f2a600",
       "idle": "#c9c9c9", "out": "#ffffff"}
LAB = {"driving": "driving (roaming moves)", "creeping": "creeping (3-6 cm 'never still' moves)",
       "turning": "turning on the spot (roaming)", "self-rescue": "self-rescue (ladder, search, tilt recovery)",
       "held": "held (lost or in a full stop, standing)", "idle": "idle (standing between moves)"}
RK = ("rescue", "search turn", "recover:", "wiggle", "outback")
CK = ("creep",)


def rd(D, f):
    p = os.path.join(D, f)
    return list(csv.DictReader(open(p, newline=""))) if os.path.exists(p) else []


def classify(D, window=None):
    mo = rd(D, "motion.csv")
    t0 = min(float(r["t"]) for r in mo)
    tend = max(float(r["t"]) for r in mo)
    if window:
        tend = min(tend, t0 + window)
        mo = [r for r in mo if float(r["t"]) <= tend]
    marks = collections.defaultdict(list); creeps = collections.defaultdict(list)
    for r in rd(D, "rescue.csv") + rd(D, "recovery.csv"):
        marks[r["robot"]].append(float(r["t"]))
    for r in rd(D, "moves.csv"):
        t = float(r["t"])
        try: e = t + float(r["dur_s"] or 0)
        except ValueError: e = t
        if r["kind"].startswith(RK):
            marks[r["robot"]] += [t, e]
        elif r["kind"].startswith(CK):
            creeps[r["robot"]].append((t, e + 0.6))
    epi = {}
    for n in NAMES:
        ep = []
        for t in sorted(marks[n]):
            if ep and t - ep[-1][1] <= GAP_S: ep[-1][1] = t
            else: ep.append([t, t])
        epi[n] = ep
    brk = collections.defaultdict(list)
    for r in rd(D, "breaks.csv"):
        try: brk[r["robot"]].append((float(r["t"]), float(r["t"]) + float(r["dur_s"] or 0)))
        except ValueError: pass

    def inside(iv, t):
        i = bisect.bisect_right(iv, (t, 1e18)) - 1
        return i >= 0 and iv[i][0] <= t <= iv[i][1]
    seg, tot, roamed = {}, {}, []
    for n in NAMES:
        rows = [r for r in mo if r["robot"] == n]
        if not rows:
            seg[n] = [[t0, tend, "out"]]; tot[n] = collections.Counter(); continue
        roamed.append(n)
        brk[n].sort(); creeps[n].sort(); ep = [tuple(x) for x in epi[n]]
        s = []; c = collections.Counter()
        for r, nx in zip(rows, rows[1:] + [None]):
            t = float(r["t"]); e = float(nx["t"]) if nx else tend
            if inside(ep, t): k = "self-rescue"
            elif r["translating"] == "1": k = "creeping" if inside(creeps[n], t) else "driving"
            elif r["any"] == "1": k = "turning"
            elif r["lost"] == "1" or inside(brk[n], t): k = "held"
            else: k = "idle"
            c[k] += e - t
            if s and s[-1][2] == k: s[-1][1] = e
            else: s.append([t, e, k])
        seg[n] = s; tot[n] = c
    return dict(t0=t0, tend=tend, seg=seg, tot=tot, roamed=roamed, pm=rd(D, "pi_monitor.csv"))


T = classify(T_RUN)
W = T["tend"] - T["t0"]
R = {"night": classify(N_RUN), "night20": classify(N_RUN, W), "today": T}
LABS = {"night": "night, all 4 h (e25 Pi, old firmware)", "night20": "night, first 20 min (e25 Pi, old firmware)",
        "today": "today, 20 min (e26 Pi, firmware e25)"}
lines = ["| run | robot | driving | creeping | turning on the spot | self-rescue | held | idle | driving + creeping |",
         "|---|---|---|---|---|---|---|---|---|"]
for key in ("night", "night20", "today"):
    r = R[key]; span = r["tend"] - r["t0"]; allc = collections.Counter()
    for n in NAMES:
        if n not in r["roamed"]:
            lines.append("| %s | %s | not in the roam (calibration failed) |  |  |  |  |  |  |" % (LABS[key], n)); continue
        allc.update(r["tot"][n])
        lines.append("| %s | %s | %s | %.1f %% |" % (LABS[key], n, " | ".join("%.1f %%" % (100 * r["tot"][n][k] / span) for k in CLS),
                                                   100 * (r["tot"][n]["driving"] + r["tot"][n]["creeping"]) / span))
    k_ = len(r["roamed"])
    lines.append("| %s | **the %d that roamed** | %s | **%.1f %%** |" % (
        LABS[key], k_, " | ".join("**%.1f %%**" % (100 * allc[k] / (k_ * span)) for k in CLS),
        100 * (allc["driving"] + allc["creeping"]) / (k_ * span)))
    if k_ < 3:
        lines.append("| %s | all three (the one out counted as standing) | %s | %.1f %% |" % (
            LABS[key], " | ".join("%.1f %%" % (100 * allc[k] / (3 * span)) for k in CLS),
            100 * (allc["driving"] + allc["creeping"]) / (3 * span)))
print("\n".join(lines))
print("today: run time 0 = %.2f, span %.0f s" % (T["t0"], W))
if TAB:
    open(TAB, "w").write("\n".join(lines) + "\n")

import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
fig, (a1, a2, b) = plt.subplots(3, 1, figsize=(11, 7.6), sharex=True, gridspec_kw={"height_ratios": [2.0, 2.0, 1.5], "hspace": 0.75})
for ax, key, title in ((a1, "night20", "4 Dec night, its first 20 min (19:18-19:38): Pi code e25, robots on firmware 2026-11-05d"),
                       (a2, "today", "5 Dec, 20 min (11:42-12:02): Pi code e26 (3f31a52), robots on firmware 2026-12-04e25")):
    r = R[key]
    for i, n in enumerate(NAMES):
        for s, e, k in r["seg"][n]:
            if k == "out":
                ax.barh(i, (e - s) / 60, left=(s - r["t0"]) / 60, color="#ffffff", edgecolor="#9a9a9a", hatch="///",
                        height=0.62, linewidth=0.6)
                ax.text(10, i, "Center: not in the roam (its calibration stopped: 'tilted 88.7 deg' while standing level)",
                        ha="center", va="center", fontsize=7.5, color="#191919")
            else:
                ax.barh(i, (e - s) / 60, left=(s - r["t0"]) / 60, color=COL[k], height=0.62, linewidth=0)
    ax.set_yticks([0, 1, 2], NAMES); ax.set_ylim(2.6, -0.6); ax.set_xlim(0, W / 60 + 0.1)
    ax.set_title(title, fontsize=9.5, color="#191919", loc="left")
    ax.tick_params(labelsize=8.5, colors="#666666"); [sp.set_visible(False) for sp in ax.spines.values()]
a2.axvline(725.2 / 60, color="#191919", lw=1.0, ls="--", label="today: Right's front sensor finds parked Center (11:54:50)")
for k in CLS: a2.barh(-5, 0, color=COL[k], label=LAB[k])
h2, l2 = a2.get_legend_handles_labels()
a2.legend(h2, l2, ncol=3, fontsize=7.3, loc="upper center", bbox_to_anchor=(0.5, -0.1), frameon=False)
for key, col, lab in (("night20", "#9a9a9a", "night planner pass (slowest 1 in 20, every 2 s)"), ("today", "#191919", "today's planner pass")):
    r = R[key]; pm = [q for q in r["pm"] if q["loop_work_ms_p95"] not in ("", None) and r["t0"] <= float(q["t"]) <= r["tend"]]
    b.plot([(float(q["t"]) - r["t0"]) / 60 for q in pm], [max(float(q["loop_work_ms_p95"]) / 1000, 1e-3) for q in pm], color=col, lw=0.7, label=lab)
b.axhline(0.05, color="#dc3c3d", ls=":", lw=1.2, label="aim: one pass every 0.05 s")
b.axhline(0.51, color="#257de0", ls="--", lw=0.9, label="e26 simulator's prediction (0.51 s)")
b.axhline(1.5, color="#191919", ls="-.", lw=0.9, label="robots' watchdog (1.5 s)")
b.set_yscale("log"); b.set_ylabel("planner pass (s)", fontsize=8, color="#666666"); b.set_xlabel("minutes since each roam started", fontsize=8, color="#666666")
b.legend(ncol=3, fontsize=7.3, loc="upper center", bbox_to_anchor=(0.5, 1.32), frameon=False)
b.tick_params(labelsize=8, colors="#666666"); b.grid(axis="y", color="#e6e6e6", lw=0.6); [sp.set_visible(False) for sp in b.spines.values()]
fig.suptitle("What each robot was doing, home free roam: 4 Dec night (first 20 min) against 5 Dec on e26", fontsize=10.5, color="#191919", x=0.07, ha="left")
fig.text(0.01, 0.006, "Measured: motion.csv, moves.csv, rescue.csv, breaks.csv and pi_monitor.csv of runs 20261204-191242-freeroam and 20261205-113832-freeroam. Classes: stages_chart.py v2.", fontsize=7, color="#666666")
fig.subplots_adjust(left=0.07, right=0.985, top=0.92, bottom=0.07); fig.savefig(OUT, dpi=90)
