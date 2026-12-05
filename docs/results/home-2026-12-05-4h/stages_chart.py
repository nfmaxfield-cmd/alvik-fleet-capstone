#!/usr/bin/env python3
# Home free roam 5 Dec 2026, the 4-hour run 20261205-134837-freeroam (Pi main 34528d0 = e26d, firmware 2026-12-04e25,
# three robots) against the 4 Dec night (e25 Pi, firmware 2026-11-05d, 3 robots, 4 h) and the 5 Dec morning run on e26
# (20 min, 2 robots): what each robot was doing, the stage tables, and a 4-hour chart.
# usage: python3 -I stages_chart.py NIGHT_RUN MORNING_RUN FOURH_RUN OUT.png [OUT_TABLE.md]
# Copied from docs/results/home-2026-12-05-e26/stages_chart.py (v2 2026-12-05).
# v3 2026-12-05: three runs; the 4-hour run is also cut into its first 20 min and into hours; the chart shows the
#   4-hour run only, with each robot's tilted stretches (raw.csv, over 4 deg for 0.3 s, as tilt_episodes.py) drawn as
#   a black bar above its strip, Nick's two hand moves and his two status checks, and underneath the planner's pass
#   (pi_monitor.csv) and the picture-to-planner delay (camera.csv). The classes are UNCHANGED from v1.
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
import csv, sys, bisect, collections, os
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




def tot_in(r, n, a, b):
    """class totals of robot n between run-time offsets a and b (s from r's t0)"""
    c = collections.Counter()
    for s, e, k in r["seg"][n]:
        lo, hi = max(s, r["t0"] + a), min(e, r["t0"] + b)
        if hi > lo: c[k] += hi - lo
    return c


def tilts(D, t0, lim=4.0):
    """tilted stretches per robot (tilt_episodes.py's rule: pitch or roll over lim deg from the level, 0.3 s or more)"""
    lvl, buf, cur, eps = {}, collections.defaultdict(list), {}, collections.defaultdict(list)
    with open(D + "/raw.csv", newline="") as f:
        rd_ = csv.reader(f); h = next(rd_); ix = {k: i for i, k in enumerate(h)}
        for q in rd_:
            try: n = q[0]; t = float(q[1]); p = float(q[ix["pitch_deg"]]); ro = float(q[ix["roll_deg"]])
            except (ValueError, IndexError): continue
            if n not in lvl:
                buf[n].append((p, ro))
                if len(buf[n]) >= 200:
                    ps = sorted(x[0] for x in buf[n]); rs = sorted(x[1] for x in buf[n]); lvl[n] = (ps[100], rs[100])
                continue
            dev = max(abs(p - lvl[n][0]), abs(ro - lvl[n][1]))
            if dev > lim:
                if n not in cur: cur[n] = [t, t]
                else: cur[n][1] = t
            elif n in cur:
                if cur[n][1] - cur[n][0] >= 0.3: eps[n].append(tuple(cur[n]))
                del cur[n]
    for n, c in cur.items():
        if c[1] - c[0] >= 0.3: eps[n].append(tuple(c))
    return eps


N_RUN, M_RUN, F_RUN, OUT = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4]
TAB = sys.argv[5] if len(sys.argv) > 5 else None
R = {"night": classify(N_RUN), "morning": classify(M_RUN), "fourh": classify(F_RUN)}
F = R["fourh"]; W = F["tend"] - F["t0"]
rows = [("night, 4 h, 3 robots (e25 Pi, old firmware)", R["night"], 0, R["night"]["tend"] - R["night"]["t0"]),
        ("5 Dec morning, 20 min, 2 robots that roamed (e26)", R["morning"], 0, R["morning"]["tend"] - R["morning"]["t0"]),
        ("**this run, 4 h, 3 robots (e26d)**", F, 0, W), ("this run, first 20 min", F, 0, 1200)]
for h in range(4):
    rows.append(("this run, hour %d" % (h + 1), F, 3600 * h, min(W, 3600 * (h + 1))))
lines = ["| run | %s | driving + creeping |" % " | ".join(CLS), "|---|" + "---|" * (len(CLS) + 1)]
per = ["| run | robot | %s | driving + creeping |" % " | ".join(CLS), "|---|---|" + "---|" * (len(CLS) + 1)]
for lab, r, a, b in rows:
    allc = collections.Counter(); k_ = len(r["roamed"])
    for n in r["roamed"]:
        c = tot_in(r, n, a, b); allc.update(c)
        per.append("| %s | %s | %s | %.1f %% |" % (lab, n, " | ".join("%.1f %%" % (100 * c[k] / (b - a)) for k in CLS),
                                                  100 * (c["driving"] + c["creeping"]) / (b - a)))
    lines.append("| %s | %s | %.1f %% |" % (lab, " | ".join("%.1f %%" % (100 * allc[k] / (k_ * (b - a))) for k in CLS),
                                         100 * (allc["driving"] + allc["creeping"]) / (k_ * (b - a))))
print("\n".join(lines)); print(); print("\n".join(per))
print("4 h run: classify t0 = %.2f (first motion row), span %.0f s" % (F["t0"], W))
if TAB:
    open(TAB, "w").write("\n".join(lines) + "\n\nPer robot:\n\n" + "\n".join(per) + "\n")

T0S = 1796496835.67      # the screen's run time 0 (13:53:55.7), Nick's status checks use it
ti = tilts(F_RUN, F["t0"])
cam = [q for q in csv.DictReader(open(F_RUN + "/camera.csv"))]
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
fig, (a, b, c) = plt.subplots(3, 1, figsize=(11.5, 7.8), sharex=True, gridspec_kw={"height_ratios": [2.3, 1.3, 1.1], "hspace": 0.55})
for i, n in enumerate(NAMES):
    for s, e, k in F["seg"][n]:
        a.barh(i, (e - s) / 60, left=(s - T0S) / 60, color=COL[k], height=0.6, linewidth=0)
    for s, e in ti[n]:
        a.plot([(s - T0S) / 60, (e - T0S) / 60], [i - 0.42, i - 0.42], color="#191919", lw=3.2, solid_capstyle="butt")
a.plot([], [], color="#191919", lw=3.2, label="tilted over 4 deg (a hang): the robot's own pitch and roll")
for t, lab, y, ha in ((1876, "Nick's check 1 (31 min)", -0.95, "left"), (6000, "Nick's check 2 ", -0.95, "right"),
                      (6211.5, " hand moves (15:37)", -0.95, "left")):
    for ax in (a, b, c): ax.axvline(t / 60, color="#666666", lw=0.8, ls="--")
    a.text(t / 60, y, lab, fontsize=7.5, color="#191919", ha=ha)
a.set_yticks([0, 1, 2], NAMES); a.set_ylim(2.55, -1.15); a.set_xlim(0, W / 60 + 1)
for k in CLS: a.barh(-9, 0, color=COL[k], label=LAB[k])
a.legend(ncol=4, fontsize=7.2, loc="upper center", bbox_to_anchor=(0.5, -0.04), frameon=False)
a.set_title("What each robot was doing (stage classes as in the earlier reports)", fontsize=9.5, loc="left", color="#191919")
pm = [q for q in F["pm"] if q["loop_work_ms_p50"] not in ("", None) and float(q["t"]) >= T0S]
b.plot([(float(q["t"]) - T0S) / 60 for q in pm], [max(float(q["loop_work_ms_p50"]) / 1000, 1e-3) for q in pm], color="#191919", lw=0.6, label="planner pass, median of each 2 s reading")
b.axhline(1.5, color="#dc3c3d", ls="-.", lw=0.9, label="robots' watchdog (1.5 s)")
b.axhline(0.05, color="#257de0", ls=":", lw=1.0, label="aim: 0.05 s")
b.set_yscale("log"); b.set_ylabel("seconds", fontsize=8, color="#666666")
b.set_title("Planner pass (pi_monitor.csv)", fontsize=9.5, loc="left", color="#191919")
b.legend(ncol=3, fontsize=7.2, loc="lower right", bbox_to_anchor=(1.0, 1.0), frameon=False)
c.plot([(float(q["t"]) - T0S) / 60 for q in cam], [float(q["delay_med_s"]) for q in cam], color="#191919", lw=0.9, label="median")
c.plot([(float(q["t"]) - T0S) / 60 for q in cam], [float(q["delay_p90_s"]) for q in cam], color="#9a9a9a", lw=0.9, label="90 % of fixes within (its largest logged value is 2.9 s)")
c.set_ylabel("seconds", fontsize=8, color="#666666"); c.set_xlabel("minutes since 13:53:56 (run time 0 on the screen)", fontsize=8, color="#666666")
c.set_title("Picture to planner: how late camera fixes reach the planner (camera.csv)", fontsize=9.5, loc="left", color="#191919")
c.legend(ncol=2, fontsize=7.2, loc="upper right", frameon=False)
for ax in (a, b, c):
    ax.tick_params(labelsize=8, colors="#666666"); [sp.set_visible(False) for sp in ax.spines.values()]
for ax in (b, c): ax.grid(axis="y", color="#e6e6e6", lw=0.6)
fig.suptitle("Home 4-hour free roam, 5 Dec 13:54-17:54 (e26d, three robots on firmware 2026-12-04e25)", fontsize=10.5, x=0.06, ha="left", color="#191919")
fig.text(0.01, 0.005, "Measured: motion.csv, moves.csv, rescue.csv, recovery.csv, breaks.csv, raw.csv, pi_monitor.csv, camera.csv of run 20261205-134837-freeroam. stages_chart.py v3.", fontsize=7, color="#666666")
fig.subplots_adjust(left=0.07, right=0.985, top=0.92, bottom=0.07); fig.savefig(OUT, dpi=90)
