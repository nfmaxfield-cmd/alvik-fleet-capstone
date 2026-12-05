#!/usr/bin/env python3
# Home free roam 5 Dec 2026, the 4-hour run 20261205-134837-freeroam (e26d, three robots, firmware 2026-12-04e25): the
# numbers behind the report's hang, edge, lost, reflex, planner and hand-move sections. Read only.
# usage: python3 -I fourh_metrics.py RUN_DIR
# v1 2026-12-05: first version (new: the earlier scripts measure stages, speeds and fixes; run_metrics.py and
#   stages_chart.py are reused for those).
# Run time 0 = 13:53:55.67 local (1796496835.67), the screen's clock, so times match Nick's status checks.
# Measures (each says its file):
#   hangs        raw.csv: pitch or roll over 4 deg from the level (median of the first 200 rows) for 0.3 s or more
#                (tilt_episodes.py's rule); at each onset the camera's position (bridge/track.csv, status seen) against the
#                run's believed one (motion.csv), the largest gap in the 30 s before, and the identity guard's refusals
#                ("not its sighting", "camera disagrees", events.csv) in those 30 s; the last move sent (moves.csv)
#   edge passes  bridge/track.csv: the robot's middle under HALF_DIAG (6.7 cm, half its diagonal) from a side of the
#                0-122 cm board; stretches joined when under 10 s apart (chosen, only groups rows)
#   lost/bubble  motion.csv lost and bubble; lost.csv episodes
#   reflex       reflex.csv kinds by robot pair; events.csv "reflex: ... from <robot>" halts
#   planner      pi_monitor.csv loop_work_ms_p50 in 2-min windows against how many robots started a roaming move
#   hand moves   events.csv "lifted" and raw.csv line sensors
#   counts at Nick's checks  breaks.csv and reflex.csv rows up to run time 1876 s and 6000 s
import csv, sys, collections, math, re, bisect, statistics as st
D = sys.argv[1]; T0 = 1796496835.67; HALF_DIAG = 6.7; NAMES = ["Left", "Center", "Right"]
rd = lambda f: list(csv.DictReader(open(D + "/" + f, newline="")))
q = lambda xs, p: sorted(xs)[min(len(xs) - 1, int(p * len(xs)))] if xs else float("nan")
cam = collections.defaultdict(list)
for r in rd("bridge/track.csv"):
    if r["status"] == "seen": cam[r["robot"]].append((float(r["t"]) - T0, float(r["x"]), float(r["y"])))
camt = {n: [c[0] for c in cam[n]] for n in cam}
mo = collections.defaultdict(list)
for r in rd("motion.csv"): mo[r["robot"]].append((float(r["t"]) - T0, float(r["x"]), float(r["y"]), r["lost"] == "1", float(r["bubble"]), r["mode"]))
ev = rd("events.csv"); mv = rd("moves.csv")


def cam_at(n, t):
    i = bisect.bisect_left(camt[n], t); best = None
    for j in (i - 1, i):
        if 0 <= j < len(cam[n]) and abs(cam[n][j][0] - t) < 2 and (best is None or abs(cam[n][j][0] - t) < abs(best[0] - t)): best = cam[n][j]
    return best


edge = lambda x, y: min(x, y, 122 - x, 122 - y)

# ---- hangs
lvl, buf, cur, eps = {}, collections.defaultdict(list), {}, collections.defaultdict(list)
for r in rd("raw.csv"):
    n = r["robot"]
    try: t = float(r["t_recv"]) - T0; p = float(r["pitch_deg"]); ro = float(r["roll_deg"])
    except ValueError: continue
    if n not in lvl:
        buf[n].append((p, ro))
        if len(buf[n]) >= 200: lvl[n] = (sorted(x[0] for x in buf[n])[100], sorted(x[1] for x in buf[n])[100])
        continue
    if max(abs(p - lvl[n][0]), abs(ro - lvl[n][1])) > 4.0:
        cur.setdefault(n, [t, t, p - lvl[n][0], ro - lvl[n][1]]); cur[n][1] = t
    elif n in cur:
        if cur[n][1] - cur[n][0] >= 0.3: eps[n].append(cur[n])
        del cur[n]
for n, c in cur.items():
    if c[1] - c[0] >= 0.3: eps[n].append(c)
print("== hangs (tilt over 4 deg for 0.3 s), at onset")
tot = 0
for n in NAMES:
    for a, b, p0, r0 in eps[n]:
        tot += b - a
        c = cam_at(n, a); m = [x for x in mo[n] if a - 30 <= x[0] <= a]
        gaps = [math.dist(x[1:3], cam_at(n, x[0])[1:3]) for x in m if cam_at(n, x[0])]
        g = [e for e in ev if e["robot"] == n and a - 30 <= float(e["t"]) - T0 <= a + 2 and e["kind"] in ("not its sighting", "camera disagrees")]
        last = [x for x in mv if x["robot"] == n and float(x["t"]) - T0 <= a][-3:]
        bel = m[-1] if m else None
        print("  %s %.0f-%.0f s (%.0f s): camera (%.1f, %.1f) %.1f cm from a side; believed (%.1f, %.1f); believed-camera gap "
              "max %.1f cm in the 30 s before (median %.1f); identity-guard refusals in those 30 s: %d; last moves: %s" % (
                  n, a, b, b - a, c[1], c[2], edge(c[1], c[2]), bel[1], bel[2], max(gaps or [0]), st.median(gaps or [0]), len(g),
                  "; ".join("%s %s" % (x["kind"], x["result"][:28]) for x in last)))
print("  hung robot-time: %.0f s of %.0f (%.1f %%)" % (tot, 3 * 14400, 100 * tot / (3 * 14400)))

# ---- edge passes
print("\n== edge passes (camera: middle under %.1f cm from a side)" % HALF_DIAG)
for n in NAMES:
    st_ = []
    for t, x, y in cam[n]:
        if edge(x, y) < HALF_DIAG:
            if st_ and t - st_[-1][1] < 10: st_[-1][1] = t; st_[-1][2] = min(st_[-1][2], edge(x, y))
            else: st_.append([t, t, edge(x, y), x, y])
    for a, b, d, x, y in st_:
        side = min((("x = 0", x), ("y = 0", y), ("x = 122", 122 - x), ("y = 122", 122 - y)), key=lambda s: s[1])[0]
        m = [z for z in mo[n] if a - 20 <= z[0] <= a]
        gaps = [math.dist(z[1:3], cam_at(n, z[0])[1:3]) for z in m if cam_at(n, z[0])]
        hung = any(e[0] - 60 <= a <= e[1] + 5 or a <= e[0] <= b for e in eps[n])
        print("  %s %.0f-%.0f s (%.0f s) at (%.0f, %.0f) side %s, closest %.1f cm; believed-camera gap max %.1f cm in the 20 s "
              "before; %s" % (n, a, b, b - a, x, y, side, d, max(gaps or [0]), "part of a hang" if hung else "no hang"))

# ---- lost and bubble
print("\n== lost (motion.csv) and bubble")
for n in NAMES:
    rows = mo[n]; dt = [(rows[i + 1][0] - rows[i][0]) for i in range(len(rows) - 1)]
    lost = sum(d for d, r in zip(dt, rows) if r[3]); mb = max(rows, key=lambda r: r[4])
    print("  %s lost %.0f s (%.1f %%); largest bubble %.1f cm at %.0f s, believed (%.1f, %.1f)" % (
        n, lost, 100 * lost / 14400, mb[4], mb[0], mb[1], mb[2]))
lo = rd("lost.csv")
print("  lost.csv: %d episodes, %.0f s; jumps median %.1f cm, max %.1f; inside the bubble %d" % (
    len(lo), sum(float(r["dur_s"]) for r in lo), st.median(float(r["jump_cm"]) for r in lo), max(float(r["jump_cm"]) for r in lo),
    sum(r["within"] == "1" for r in lo)))
n = "Center"; w = [z for z in mo[n] if 4000 <= z[0] <= 6211]
off = [z for z in w if not (0 <= z[1] <= 122 and 0 <= z[2] <= 122)]
cw = [c for c in cam[n] if 4040 <= c[0] <= 6211]
print("  Center 4000-6211 s: believed off the board %.0f %% of rows; believed went to (%.0f, %.0f); camera stayed in "
      "x %.1f-%.1f, y %.1f-%.1f" % (100 * len(off) / len(w), w[-1][1], w[-1][2], min(c[1] for c in cw), max(c[1] for c in cw),
                                     min(c[2] for c in cw), max(c[2] for c in cw)))
for tt in (4100, 4500, 5000, 5500, 6000, 6200):
    z = min(w, key=lambda z: abs(z[0] - tt)); c = cam_at(n, z[0])
    print("    %5.0f s believed (%.0f, %.0f) bubble %.1f; camera (%.1f, %.1f); gap %.0f cm" % (z[0], z[1], z[2], z[4], c[1], c[2], math.dist(z[1:3], c[1:3])))
wh = 0.0; prev = None
for r in rd("raw.csv"):
    if r["robot"] != "Center": continue
    t = float(r["t_recv"]) - T0
    if not 4040 <= t <= 6211: prev = None; continue
    wl, wr = float(r["wl_deg"]), float(r["wr_deg"])
    if prev: wh += (abs(wl - prev[0]) + abs(wr - prev[1])) / 2 * 0.02976
    prev = (wl, wr)
print("  Center's wheels turned %.0f cm (mean of both, 0.02976 cm per deg) in 4040-6211 s" % wh)

# ---- reflex
print("\n== reflex (reflex.csv) and the reflex's halts naming a robot (events.csv)")
rf = rd("reflex.csv")
print("  kinds:", collections.Counter(r["kind"] for r in rf).most_common())
print("  by pair:", collections.Counter((r["actor"], r["other"]) for r in rf).most_common())
for a, b in ((0, 4040), (4040, 6212), (6212, 14400)):
    s = [r for r in rf if a <= float(r["t"]) - T0 < b]
    print("  %5d-%5d s: %d rows, %s; closest seen median %.1f cm, min %.1f" % (a, b, len(s), collections.Counter((r["actor"], r["other"]) for r in s).most_common(4),
          st.median(float(r["actual_min_cc"]) for r in s if r["actual_min_cc"]) if s else 0, min((float(r["actual_min_cc"]) for r in s if r["actual_min_cc"]), default=0)))
h = collections.Counter()
for e in ev:
    m_ = re.search(r"from (Left|Center|Right)", e["text"])
    if "reflex" in e["text"] and m_:
        t = float(e["t"]) - T0; h[(e["robot"], m_.group(1), "Center lost 4040-6211" if 4040 <= t <= 6211 else "other times")] += 1
print("  reflex halts/hard stops naming a robot:", sorted(h.items()))
br = rd("breaks.csv")
for tt in (1876, 6000):
    print("  up to %d s: breaks.csv %d rows, reflex.csv %d rows (replan %d)" % (tt, sum(float(r["t"]) - T0 <= tt for r in br),
          sum(float(r["t"]) - T0 <= tt for r in rf), sum(float(r["t"]) - T0 <= tt and r["kind"] == "replan" for r in rf)))
print("  breaks by why:", [(k, v) for k, v in collections.Counter((r["robot"], re.sub(r"-?\d+(\.\d+)?", "#", r["why"])[:70]) for r in br).most_common(8)])

# ---- planner against roaming robots
print("\n== planner pass (pi_monitor.csv p50) by robots that started a roaming move in each 2-min window")
W = 120; pm = collections.defaultdict(list)
for r in rd("pi_monitor.csv"):
    try: pm[int((float(r["t"]) - T0) // W)].append(float(r["loop_work_ms_p50"]))
    except ValueError: pass
roam = collections.defaultdict(set)
for r in mv:
    k = r["kind"].split("+")[0].split(":")[0]
    if k in ("menu", "loop", "escape", "free", "off-menu", "unsure"): roam[int((float(r["t"]) - T0) // W)].add(r["robot"])
g = collections.defaultdict(list)
for b in pm:
    if 0 <= b and (b + 1) * W <= 14400: g[len(roam[b])].append(st.median(pm[b]))
for k in sorted(g): print("  %d roaming: %d windows, median %.0f ms (25-75 %%: %.0f-%.0f)" % (k, len(g[k]), st.median(g[k]), q(g[k], .25), q(g[k], .75)))
lf = rd("late_fix.csv")
for a, b in ((0, 2700), (2700, 6212), (6212, 14400)):
    s = [r for r in lf if a <= float(r["t"]) - T0 < b]
    print("  late_fix.csv %5d-%5d s: %d slow-downs, delay median %.2f s, speed scale median %.2f" % (a, b, len(s), st.median(float(r["delay_s"]) for r in s), st.median(float(r["rate"]) for r in s)))

# ---- hand moves
print("\n== hand moves (events.csv 'lifted')")
for e in ev:
    if e["kind"] == "lifted": print("  %.1f s %s: %s" % (float(e["t"]) - T0, e["robot"], e["text"]))
for n, t in (("Center", 6211.5), ("Right", 6212.9)):
    b4 = [c for c in cam[n] if t - 10 <= c[0] <= t - 1.5]; af = [c for c in cam[n] if t + 2 <= c[0] <= t + 6]
    print("  %s: camera before (%.1f, %.1f), after (%.1f, %.1f)" % (n, b4[-1][1], b4[-1][2], af[0][1], af[0][2]))
