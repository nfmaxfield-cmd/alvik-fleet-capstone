#!/usr/bin/env python3
# Home free roam 4 Dec 2026, morning (e24b, 20261204-060211) against night (e25, 20261204-191242): what each robot was
# doing over the 4 h, the stage table, and the planner's pass time. Mirrors docs/results/home-2026-12-04/stages_chart.py.
# usage: python3 -I stages_chart.py MORNING_RUN NIGHT_RUN OUT.png [OUT_TABLE.md]
# v1 2026-12-05: first version (the morning's classes, plus "creeping" split out of driving).
#
# Each motion.csv sample is put in ONE class, in this order (the morning's rules, unchanged, except the creep split):
#   self-rescue  inside a run of ladder / search / tilt-recovery steps (rescue.csv, recovery.csv, and moves.csv rows of
#                kind rescue*, search turn, recover:*, wiggle, outback) no more than GAP_S apart
#   driving      translating = 1 and the move under way is a roaming move (menu, loop, escape, free, off-menu, reverse,
#                back off, veer step, unsure: inward)
#   creeping     translating = 1 and the move under way is a creep or creep back (the "never still" 4-5 cm moves of a
#                robot that stood, or is unsure at an edge); the morning chart counted these as driving
#   turning      any = 1 and translating = 0, outside a self-rescue run
#   held         standing and (lost = 1, or inside a full stop of breaks.csv)
#   idle         standing, not lost, no full stop
# A translating row with no move under way (the move's logged duration ended) is counted as driving.
# GAP_S = 30 s is CHOSEN (as in the morning). DOE: no (it only sorts rows).
import csv, sys, bisect, collections, datetime
M, N, OUT = sys.argv[1], sys.argv[2], sys.argv[3]
TAB = sys.argv[4] if len(sys.argv) > 4 else None
GAP_S = 30.0
NAMES = ["Left", "Center", "Right"]
CLS = ["driving", "creeping", "turning", "self-rescue", "held", "idle"]
COL = {"driving": "#257de0", "creeping": "#9ec5f4", "turning": "#f47230", "self-rescue": "#00b894", "held": "#f2a600", "idle": "#c9c9c9"}
LAB = {"driving": "driving (roaming moves)", "creeping": "creeping (4-5 cm 'never still' moves)", "turning": "turning on the spot (roaming)",
       "self-rescue": "self-rescue (ladder, search, tilt recovery)", "held": "held (lost or in a full stop, standing)", "idle": "idle (standing between moves)"}
RK = ("rescue", "search turn", "recover:", "wiggle", "outback")
CK = ("creep",)

def rd(D, f):
    return list(csv.DictReader(open(D + "/" + f, newline="")))

def classify(D):
    mo = rd(D, "motion.csv")
    t0 = min(float(r["t"]) for r in mo); tend = max(float(r["t"]) for r in mo)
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
    seg, tot, anyw, rowany = {}, {}, {}, {}
    for n in NAMES:
        rows = [r for r in mo if r["robot"] == n]
        brk[n].sort(); creeps[n].sort(); ep = [tuple(x) for x in epi[n]]
        s = []; c = collections.Counter(); a = 0.0
        for r, nx in zip(rows, rows[1:] + [None]):
            t = float(r["t"]); e = float(nx["t"]) if nx else tend
            if inside(ep, t): k = "self-rescue"
            elif r["translating"] == "1": k = "creeping" if inside(creeps[n], t) else "driving"
            elif r["any"] == "1": k = "turning"
            elif r["lost"] == "1" or inside(brk[n], t): k = "held"
            else: k = "idle"
            c[k] += e - t
            if r["any"] == "1": a += e - t
            if s and s[-1][2] == k: s[-1][1] = e
            else: s.append([t, e, k])
        seg[n] = s; tot[n] = c; anyw[n] = a
        rowany[n] = 100.0 * sum(r["any"] == "1" for r in rows) / len(rows)
    return dict(t0=t0, tend=tend, seg=seg, tot=tot, anyw=anyw, rowany=rowany, pm=rd(D, "pi_monitor.csv"))

R = {"morning": classify(M), "night": classify(N)}
lines = ["| run | robot | driving | creeping | turning on the spot | self-rescue | held | idle | driving + creeping (the morning chart's 'driving') | wheels turning, by time |",
         "|---|---|---|---|---|---|---|---|---|---|"]
for key, lab in (("morning", "morning (e24b)"), ("night", "night (e25 Pi)")):
    r = R[key]; span = r["tend"] - r["t0"]; allc = collections.Counter()
    for n in NAMES:
        allc.update(r["tot"][n])
        lines.append("| %s | %s | %s | %.1f %% | %.1f %% |" % (lab, n, " | ".join("%.1f %%" % (100 * r["tot"][n][k] / span) for k in CLS),
                     100 * (r["tot"][n]["driving"] + r["tot"][n]["creeping"]) / span, 100 * r["anyw"][n] / span))
    lines.append("| %s | **all three** | %s | %.1f %% | %.1f %% |" % (lab, " | ".join("**%.1f %%**" % (100 * allc[k] / (3 * span)) for k in CLS),
                 100 * (allc["driving"] + allc["creeping"]) / (3 * span), 100 * sum(r["anyw"].values()) / (3 * span)))
print("\n".join(lines))
for key in R:
    print(key, "run time 0 =", datetime.datetime.fromtimestamp(R[key]["t0"], datetime.timezone(datetime.timedelta(hours=-5))).strftime("%H:%M:%S"),
          "span %.0f s" % (R[key]["tend"] - R[key]["t0"]))
if TAB: open(TAB, "w").write("\n".join(lines) + "\n")

import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
fig, (a1, a2, b) = plt.subplots(3, 1, figsize=(11, 8.2), sharex=True, gridspec_kw={"height_ratios": [2.0, 2.0, 1.5], "hspace": 0.75})
for ax, key, title in ((a1, "morning", "Morning 06:07-10:07: Pi code e24b (670e2ef), robots on firmware 2026-11-05d"),
                       (a2, "night", "Night 19:18-23:18: Pi code e25 (de7c1bf), robots still on firmware 2026-11-05d")):
    r = R[key]
    for i, n in enumerate(NAMES):
        for s, e, k in r["seg"][n]:
            ax.barh(i, (e - s) / 60, left=(s - r["t0"]) / 60, color=COL[k], height=0.62, linewidth=0)
    ax.set_yticks([0, 1, 2], NAMES); ax.set_ylim(2.6, -0.6); ax.set_xlim(0, 240.5)
    ax.set_title(title, fontsize=9.5, color="#191919", loc="left")
    ax.tick_params(labelsize=8.5, colors="#666666"); [sp.set_visible(False) for sp in ax.spines.values()]
for x, ls, lb in ((1956.9 / 60, "-", "morning: Center tips over (06:40)"), (2207.6 / 60, "--", "morning: Nick's hands on the board (06:44)")):
    a1.axvline(x, color="#191919", lw=1.0, ls=ls, label=lb)
HM = float(sys.argv[5]) if len(sys.argv) > 5 else None
if HM: a2.axvline(HM / 60, color="#191919", lw=1.0, ls="--", label="night: Right put down mid-board by hand (21:36:10)")
for k in CLS: a2.barh(-5, 0, color=COL[k], label=LAB[k])
h1, l1 = a1.get_legend_handles_labels(); h2, l2 = a2.get_legend_handles_labels()
a2.legend(h2 + h1, l2 + l1, ncol=3, fontsize=7.3, loc="upper center", bbox_to_anchor=(0.5, -0.1), frameon=False)
for key, col, lab in (("morning", "#9a9a9a", "morning planner pass (slowest 1 in 20, every 2 s)"), ("night", "#191919", "night planner pass")):
    r = R[key]; pm = [q for q in r["pm"] if q["loop_work_ms_p95"] not in ("", None) and float(q["t"]) >= r["t0"]]
    b.plot([(float(q["t"]) - r["t0"]) / 60 for q in pm], [max(float(q["loop_work_ms_p95"]) / 1000, 1e-3) for q in pm], color=col, lw=0.6, label=lab)
b.axhline(0.05, color="#dc3c3d", ls=":", lw=1.2, label="aim: one pass every 0.05 s")
b.axhline(1.5, color="#191919", ls="-.", lw=0.9, label="robots' watchdog (1.5 s, unstretched)")
b.set_yscale("log"); b.set_ylabel("planner pass (s)", fontsize=8, color="#666666"); b.set_xlabel("minutes since each roam started", fontsize=8, color="#666666")
b.legend(ncol=4, fontsize=7.3, loc="upper center", bbox_to_anchor=(0.5, 1.2), frameon=False)
b.tick_params(labelsize=8, colors="#666666"); b.grid(axis="y", color="#e6e6e6", lw=0.6); [sp.set_visible(False) for sp in b.spines.values()]
fig.suptitle("What each robot was doing, home free roam 4 Dec 2026, morning against night", fontsize=10.5, color="#191919", x=0.07, ha="left")
fig.text(0.01, 0.006, "Measured: motion.csv, moves.csv, rescue.csv, recovery.csv, breaks.csv and pi_monitor.csv of runs 20261204-060211-freeroam and 20261204-191242-freeroam. Classes: stages_chart.py.", fontsize=7, color="#666666")
fig.subplots_adjust(left=0.07, right=0.985, top=0.92, bottom=0.07); fig.savefig(OUT, dpi=100)
