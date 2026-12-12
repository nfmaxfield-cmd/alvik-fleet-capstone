#!/usr/bin/env python3
# (copied unchanged from docs/results/home-2026-12-11-right-solo on 2026-12-11 and run on 20261211-190551-freeroam, e32, Right alone 4 h)
# (copied unchanged from docs/results/home-2026-12-11-e31b on 2026-12-11 and run on 20261211-124014-freeroam, Right alone)
# (copied unchanged from docs/results/home-2026-12-10-e30 on 2026-12-11 and run on 20261211-083107-freeroam)
# (copied unchanged from docs/results/home-2026-12-10-e29 on 2026-12-10 and run on the e30 run 20261210-193619-freeroam)
# Home free roam 10 Dec 2026: every stand between moves, by cause, in robot-seconds, for the e28 run (09:09, main
# 34424cc) and the e29 run (13:12, main a5764c8, firmware still 2026-12-09e28). Read only.
# usage: python3 -I stops_e29.py RUN_DIR [OUT.json|-] [WINDOW_S]
# v1 2026-12-10: stops_e28.py (home-2026-12-10-e28) first version.
# v2 2026-12-10 (e29 run analysis): (a) a stand the Pi logs as "unexplained" or "creep" that ENDS with a never-still
#   creep starting (moves.csv kind creep / creep back, within 1 s of its end) is "no curve fits: stands until the
#   never-still creep (still_pause), then creeps" -- on e29 that is what "unexplained" mostly was (the e28 rule called
#   every idle "unexplained" stand "planner horizon ran out"); (b) e29's "coast ran out (the next piece was late)" has
#   its own row; (c) the longest stretch of driving without a stand, per robot; (d) the e28 categories are unchanged.
#
# Method:
#  1. Stands come from each robot's OWN wheels (raw.csv, about 35 rows a second): it stands when its true speed is under
#     1 cm/s and its true turn rate under 4 deg/s (the run's own motion_row thresholds; raw_units' mm/s and 1.08).
#     A stand is a stretch of standing rows of MIN_STAND_S or more; moving blips under BLIP_S inside it are merged.
#     MIN_STAND_S 0.5 s and BLIP_S 0.3 s are CHOSEN (they only sort rows; DOE: no).
#  2. What the ROBOT was doing while it stood: follow.csv (its own report, 10 a second): "idle" with nothing queued =
#     it had no step to run, i.e. it was waiting for the Pi.
#  3. Why the PI had nothing for it (first rule that applies):
#       hung            inside its tilt episode (raw.csv, over 4 deg for 0.3 s, as tilt_episodes.py)
#       watchdog        a step ended "failed: watchdog" within 1 s of the stand's start (step.csv)
#       full stop       a breaks.csv full stop overlapping the stand (hazard / unsure near an edge / lost near an edge /
#                       reflex), by its reason
#       zero reason     the run's own speed-zero reason (zeros.csv) whose start lies in [start - 1 s, start + LAG_S]
#                       (the Pi stamps it at its own pass time, up to a pass late; LAG_S 10 s covers the run's 95 %
#                       pass); "unexplained" with the robot idle and its queue empty for at least 80 % of the stand
#                       = "planner horizon ran out" (its piece ended before the next pass sent one)
#       none            no reason found: with the robot idle and its queue empty for at least 80 % of the stand =
#                       "waiting for the next pass (no reason logged)", else "unexplained (no reason logged)"
#  Also: for every stand, the wait from its start to the Pi's next step reaching the robot (step.csv "queued").
#  Each stand counts whole in one cause. Robot-seconds are summed per cause and robot.
import csv, sys, os, json, bisect, collections, statistics as st

D = sys.argv[1]
OUT = sys.argv[2] if len(sys.argv) > 2 and sys.argv[2] not in ("", "-") else None
WIN = float(sys.argv[3]) if len(sys.argv) > 3 else None     # only the first WIN seconds (the 5 Dec runs, like for like)
MIN_STAND_S, BLIP_S, LAG_S = 0.5, 0.3, 10.0
NAMES = ("Left", "Center", "Right")
rd = lambda f: list(csv.DictReader(open(os.path.join(D, f), newline="")))

mo = rd("motion.csv")
T_START = min(float(r["t"]) for r in mo)
T_END = max(float(r["t"]) for r in mo)
if WIN: T_END = min(T_END, T_START + WIN)

# ---- 1. stands from the wheels
rows = collections.defaultdict(list)
with open(os.path.join(D, "raw.csv"), newline="") as f:
    rr = csv.reader(f); h = next(rr); ix = {k: i for i, k in enumerate(h)}
    for q in rr:
        try:
            t = float(q[1]); v = float(q[ix["v_cms"]]) / 10.8; w = float(q[ix["w_dps"]]) / 1.08
            p = float(q[ix["pitch_deg"]]); ro = float(q[ix["roll_deg"]])
        except (ValueError, IndexError):
            continue
        if T_START <= t <= T_END:
            rows[q[0]].append((t, abs(v) >= 1.0 or abs(w) >= 4.0, p, ro))
for n in rows:
    rows[n].sort()
NAMES = tuple(n for n in NAMES if len(rows[n]) >= 200)     # robots that roamed in this run


def tilt_eps(L, lim=4.0):
    lv = (sorted(x[2] for x in L[:200])[100], sorted(x[3] for x in L[:200])[100])
    eps, cur = [], None
    for t, _, p, ro in L:
        if max(abs(p - lv[0]), abs(ro - lv[1])) > lim:
            if cur is None: cur = [t, t]
            else: cur[1] = t
        elif cur is not None and t - cur[1] > 1.0:
            if cur[1] - cur[0] >= 0.3: eps.append(tuple(cur))
            cur = None
    if cur is not None and cur[1] - cur[0] >= 0.3: eps.append(tuple(cur))
    return eps


stands, moving_s, total_s, tilts = {}, {}, {}, {}
for n in NAMES:
    L = rows[n]; tilts[n] = tilt_eps(L)
    out, cur, mv_s = [], None, 0.0
    last_move = None
    for (t, m, _, _), nx in zip(L, L[1:] + [None]):
        dt = min(0.5, (nx[0] - t)) if nx else 0.0
        if m:
            mv_s += dt
            if cur is not None:
                if last_move is None: last_move = t
                if t - last_move > BLIP_S:
                    if cur[1] - cur[0] >= MIN_STAND_S: out.append(cur)
                    cur = None; last_move = None
        else:
            last_move = None
            if cur is None: cur = [t, t + dt]
            else: cur[1] = t + dt
    if cur is not None and cur[1] - cur[0] >= MIN_STAND_S: out.append(cur)
    stands[n] = out; moving_s[n] = mv_s; total_s[n] = T_END - T_START

# ---- 2. robot state while standing
fol = collections.defaultdict(list)
for r in rd("follow.csv"):
    fol[r["robot"]].append((float(r["t_recv"]), r["state"] == "idle" and r["queued"] in ("0", "")))
for n in fol: fol[n].sort()


def idle_frac(n, a, b):
    L = fol[n]; ts = [q[0] for q in L]
    i, j = bisect.bisect_left(ts, a), bisect.bisect_right(ts, b)
    s = L[i:j]
    return sum(1 for q in s if q[1]) / len(s) if s else 0.0

# ---- 3. the Pi's reason
wd = collections.defaultdict(list)
for r in rd("step.csv"):
    if r["state"] == "failed" and r["info"] == "watchdog": wd[r["robot"]].append(float(r["t_recv"]))
brk = collections.defaultdict(list)
for r in rd("breaks.csv"):
    try: brk[r["robot"]].append((float(r["t"]), float(r["t"]) + float(r["dur_s"] or 0), r["why"]))
    except ValueError: pass
zer = collections.defaultdict(list)
for r in rd("zeros.csv"):
    zer[r["robot"]].append((float(r["t"]), r["why"]))
for n in zer: zer[n].sort()
fails = collections.defaultdict(list)          # "did not move" verdicts: (t, zero-time verdict?)
for r in rd("events.csv"):
    if r["kind"] == "did not move":
        fails[r["robot"]].append((float(r["t"]), " in 0.00 s" in r["text"]))


mvs = collections.defaultdict(list)            # (v2) moves started: (t, kind)
for r in rd("moves.csv"):
    try: mvs[r["robot"]].append((float(r["t"]), r["kind"]))
    except ValueError: pass
for n in mvs: mvs[n].sort()


def ends_in_creep(n, b):
    L = mvs[n]; i = bisect.bisect_left(L, (b - 1.0,))
    return i < len(L) and L[i][0] <= b + 1.0 and L[i][1].startswith("creep")


def zero_cat(why, idle):
    w = why.lower()
    if w.startswith("coast ran out"): return "coast ran out: the next piece was not queued in time"
    if w.startswith("unexplained"):
        return "planner horizon ran out (piece ended before the next pass)" if idle >= 0.8 else "unexplained"
    if w.startswith("no curve fits from a stand"): return "no curve fits from a stand"
    if "check its heading" in w: return "heading checks"
    if w.startswith("tilt recovery"): return "hung: tilt recovery and hung tries"
    if w.startswith("self-rescue"):
        if "corner could reach" in w or "walked it" in w or "inward by both" in w: return "rescue-edge (e28) ladder steps"
        return "self-rescue ladder (other rungs)"
    if w.startswith("late fixes") or w.startswith("its identity light") or w.startswith("search") or "identity" in w:
        return "waiting for fixes / identity"
    if w.startswith("trophy break: unsure near an edge") or "clear of the edge" in w:
        return "unsure near an edge: holds (belief vs camera)"
    if w.startswith("creep"): return "never-still creep pauses"
    if w.startswith("halt"): return "halts (off plan, timed out, bubble)"
    return "other (" + why.split(":")[0][:30] + ")"


def cause(n, a, b):
    idle = idle_frac(n, a, b)
    if any(s - 1 <= a <= e + 1 or s - 1 <= b <= e + 1 or (a <= s and e <= b) for s, e in tilts[n]):
        return "hung: tilt recovery and hung tries", idle
    if any(a - 1.0 <= t <= a + 1.0 for t in wd[n]):
        return "watchdog cut (pass longer than the link's grace)", idle
    for s, e, why in brk[n]:
        if s < b and e > a and min(e, b) - max(s, a) >= 0.5 * (b - a):
            if why.startswith("hazard"):
                fl = [z for t, z in fails[n] if s - 120 <= t <= s + 1]
                return ("hazard stop after moves miscounted 'done in 0.00 s'" if sum(fl) >= 2 else
                        "hazard stop after real failed moves"), idle
            if why.startswith("unsure near an edge"): return "unsure near an edge: holds (belief vs camera)", idle
            if why.startswith("lost near"): return "waiting for fixes / identity", idle
            return "other full stops (" + why.split(":")[0][:25] + ")", idle
    Z = zer[n]; ts = [q[0] for q in Z]
    i = bisect.bisect_left(ts, a - 1.0)
    zc = zero_cat(Z[i][1], idle) if (i < len(Z) and Z[i][0] <= min(a + LAG_S, b + 1.0)) else None
    if zc in (None, "unexplained", "never-still creep pauses",
              "planner horizon ran out (piece ended before the next pass)") and ends_in_creep(n, b):
        return "no curve fits: stands until the never-still creep, then creeps", idle
    if zc is not None:
        return zc, idle
    return ("waiting for the next pass (no reason logged)" if idle >= 0.8 else "unexplained (no reason logged)"), idle


res = collections.defaultdict(lambda: collections.Counter())
cnt = collections.defaultdict(lambda: collections.Counter())
lens = collections.defaultdict(list)
idle_s = collections.Counter()
for n in NAMES:
    for a, b in stands[n]:
        c, idle = cause(n, a, b)
        res[c][n] += b - a; cnt[c][n] += 1; lens[c].append(b - a); idle_s[n] += idle * (b - a)
qd = collections.defaultdict(list)
for r in rd("step.csv"):
    if r["state"] == "queued": qd[r["robot"]].append(float(r["t_recv"]))
waits = []
for n in NAMES:
    qd[n].sort()
    for a, b in stands[n]:
        i = bisect.bisect_left(qd[n], a)
        if i < len(qd[n]) and qd[n][i] <= b + 1.0: waits.append(qd[n][i] - a)
pm = [float(r["loop_work_ms_p50"]) / 1000 for r in rd("pi_monitor.csv") if r["loop_work_ms_p50"] and
      T_START <= float(r["t"]) <= T_END]
order = sorted(res, key=lambda k: -sum(res[k].values()))
tot_stand = {n: sum(b - a for a, b in stands[n]) for n in NAMES}
print("run span %.0f s (%.1f min) from %.2f" % (T_END - T_START, (T_END - T_START) / 60, T_START))
for n in NAMES:
    print("%s: moving %.0f s (%.1f %%), standing in stands >= %.1f s: %.0f s (%.1f %%), %d stands, median %.1f s; "
          "idle with an empty queue %.0f s of the standing" % (
              n, moving_s[n], 100 * moving_s[n] / total_s[n], MIN_STAND_S, tot_stand[n], 100 * tot_stand[n] / total_s[n],
              len(stands[n]), st.median([b - a for a, b in stands[n]]), idle_s[n]))
for n in NAMES:                                     # (v2) longest stretch with no stand in it
    L = rows[n]; gaps = [(T_START, T_START)] + stands[n] + [(T_END, T_END)]
    lg = max(((b0 - a1), a1) for (a0, a1), (b0, b1) in zip(gaps, gaps[1:]))
    print("%s: longest stretch without a stand %.1f s (from run s %.0f)" % (n, lg[0], lg[1] - T_START))
allst = sum(tot_stand.values())
print("\n| cause | Left | Center | Right | robot-s | share of standing | stands | median stand s |")
print("|---|---|---|---|---|---|---|---|")
for k in order:
    s = sum(res[k].values())
    print("| %s | %.0f | %.0f | %.0f | %.0f | %.1f %% | %d | %.1f |" % (k, res[k].get("Left", 0), res[k].get("Center", 0), res[k].get("Right", 0),
                                                               s, 100 * s / allst, sum(cnt[k].values()),
                                                               st.median(lens[k])))
print("| all | %.0f | %.0f | %.0f | %.0f | 100 %% | %d | %.1f |" % (tot_stand.get("Left", 0), tot_stand.get("Center", 0),
                                                              tot_stand.get("Right", 0), allst,
                                                              sum(len(stands[n]) for n in NAMES),
                                                              st.median([b - a for n in NAMES for a, b in stands[n]])))
print("\nstand start to the next step queued on the robot: median %.1f s, 90 %% %.1f s (%d stands); planner pass "
      "median %.1f s, 90 %% %.1f s (pi_monitor.csv)" % (st.median(waits), sorted(waits)[int(0.9 * len(waits))], len(waits),
                                                       st.median(pm), sorted(pm)[int(0.9 * len(pm))]))
fz = {n: (sum(1 for _, z in fails[n] if z), len(fails[n])) for n in NAMES}
print("\n'did not move' verdicts: 'done in 0.00 s' / all:", fz)
print("tilt episodes (run s from T_START):", {n: [(round(a - T_START, 1), round(b - T_START, 1)) for a, b in tilts[n]]
                                              for n in NAMES})
if OUT:
    json.dump(dict(version="stops_e29 v2", t_start=T_START, t_end=T_END, moving_s=moving_s, standing_s=tot_stand,
                   n_stands={n: len(stands[n]) for n in NAMES},
                   causes={k: dict(res[k]) for k in order}, counts={k: dict(cnt[k]) for k in order},
                   median_s={k: st.median(lens[k]) for k in order}, idle_empty_queue_s=dict(idle_s),
                   did_not_move=fz, wait_to_next_step_median_s=st.median(waits), pass_median_s=st.median(pm)), open(OUT, "w"), indent=1)
