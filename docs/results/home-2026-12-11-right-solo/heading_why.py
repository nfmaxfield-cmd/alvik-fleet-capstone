#!/usr/bin/env python3
# (copied unchanged from docs/results/home-2026-12-11-e31b on 2026-12-11 and run on 20261211-124014-freeroam, Right alone)
# Home free roam 11 Dec 2026 08:31 (e31b): why the off-plan heading re-sets (16-24 deg seen live). Read only.
# usage: python3 -I heading_why.py RUN_DIR CLOCK_S [--percam]
#   CLOCK_S: the run's one camera clock (camera.csv clock_applied_s; the sightings are read at stamp - CLOCK_S)
# v1 2026-12-11: first version. For every "off plan ... heading re-set" event, the run's own course check is rebuilt from
#   the logs (freeroam_core.course: the camera's chord over the last COURSE_S = 1.5 s, each end the mean of two fixes,
#   against the robot's own pose's chord at the same moments; own pose = follow.csv interpolated on t_recv), four ways:
#   (a) both cameras, each read with the offset the run applied at that moment (the run's own way, as near as the logs
#   allow); (b) side camera alone; (c) overhead alone, with the run's applied offset; (d) both cameras, overhead read
#   with the 0.6 s measured over the whole run (e31b_analysis.py clock_fit). The live value is in the event text.
import sys, csv, re, math, bisect, collections, statistics as st
D, CLOCK = sys.argv[1], float(sys.argv[2])
COURSE_S = 1.5


def wrap(a):
    return (a + 180) % 360 - 180


ev = list(csv.DictReader(open(D + "/events.csv")))
mo = list(csv.DictReader(open(D + "/motion.csv")))
t0 = min(float(r["t"]) for r in mo)
applied = []
for e in ev:
    if e["kind"] == "camera clock":
        m = re.match(r"the (\w+) camera's pictures are ([+-][0-9.]+) s", e["text"])
        if m:
            applied.append((float(e["t"]), m.group(1), float(m.group(2)) if "with that shift" in e["text"] else 0.0))


def off_at(cam, t):
    v = 0.0
    for ta, c, s in applied:
        if ta > t:
            break
        if c == cam:
            v = s
    return v


fol = collections.defaultdict(list)
for r in csv.DictReader(open(D + "/follow.csv")):
    if r["state"] != "nopose":
        try:
            fol[r["robot"]].append((float(r["t_recv"]), float(r["x_cm"]), float(r["y_cm"])))
        except ValueError:
            pass
for n in fol:
    fol[n].sort()
ft = {n: [z[0] for z in v] for n, v in fol.items()}


def own_at(n, t):
    i = bisect.bisect_right(ft[n], t)
    if i == 0 or i >= len(ft[n]):
        return None
    a, b = fol[n][i - 1], fol[n][i]
    f = (t - a[0]) / max(1e-6, b[0] - a[0])
    return a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2])


cam = collections.defaultdict(list)
for r in csv.DictReader(open(D + "/camera_track.csv")):
    if r["cam"] in ("overhead", "side"):
        cam[r["robot"]].append((float(r["t"]), r["cam"], float(r["x_cm"]), float(r["y_cm"])))


def course_err(n, T, use, ov_fixed=None):
    h = []
    for ts, c, x, y in cam[n]:
        if c not in use:
            continue
        tt = ts - CLOCK + (ov_fixed if (ov_fixed is not None and c == "overhead") else off_at(c, T))
        if T - COURSE_S <= tt <= T:
            h.append((tt, x, y))
    h.sort()
    if len(h) < 4 or math.dist(h[0][1:], h[-1][1:]) < 3.0:
        return None
    a = ((h[0][1] + h[1][1]) / 2, (h[0][2] + h[1][2]) / 2, (h[0][0] + h[1][0]) / 2)
    b = ((h[-1][1] + h[-2][1]) / 2, (h[-1][2] + h[-2][2]) / 2, (h[-1][0] + h[-2][0]) / 2)
    oa, ob = own_at(n, a[2]), own_at(n, b[2])
    if not oa or not ob:
        return None
    dc = (b[0] - a[0], b[1] - a[1])
    do = (ob[0] - oa[0], ob[1] - oa[1])
    return round(wrap(math.degrees(math.atan2(dc[1], dc[0]) - math.atan2(do[1], do[0]))), 1)


rows = []
print("run s | robot | live err | (a) both, run's offsets | (b) side alone | (c) overhead alone | (d) both, overhead 0.6 s")
for e in ev:
    m = re.search(r"its own heading (-?\d+) deg, the camera sees it go (-?\d+)", e["text"]) if e["kind"] == "off plan" else None
    if not m:
        continue
    T, n = float(e["t"]), e["robot"]
    live = wrap(float(m.group(2)) - float(m.group(1)))
    a = course_err(n, T, ("overhead", "side"))
    b = course_err(n, T, ("side",))
    c = course_err(n, T, ("overhead",))
    d = course_err(n, T, ("overhead", "side"), ov_fixed=0.6)
    rows.append((live, a, b, c, d))
    print("%.1f | %s | %+.0f | %s | %s | %s | %s" % (T - t0, n, live, a, b, c, d))


def summ(i, lab):
    v = [abs(r[i]) for r in rows if r[i] is not None]
    if v:
        print("%-32s n %d, |err| median %.1f deg, under 10 deg (no re-set possible): %d, 15 deg or more: %d" % (
            lab, len(v), st.median(v), sum(1 for x in v if x < 10), sum(1 for x in v if x >= 15)))


print()
for i, lab in enumerate(("live (the event text)", "(a) both, run's offsets", "(b) side alone", "(c) overhead alone",
                         "(d) both, overhead 0.6 s")):
    summ(i, lab)

# v1 (same day) background: the same check every 1 s while the robot drives (own wheels 1 cm/s or more over the
# window), with the run's 1.5 s window and a 3 s window, to see how big the course error is when nothing is wrong
# (most of the time). raw.csv speeds as raw_units (v_cms is mm/s and 1.08 high).
sp = collections.defaultdict(list)
with open(D + "/raw.csv") as f:
    rr = csv.reader(f)
    ix = {k: i for i, k in enumerate(next(rr))}
    for r in rr:
        try:
            sp[r[0]].append((float(r[1]), abs(float(r[ix["v_cms"]]) / 10.8)))
        except (ValueError, IndexError):
            pass
for n in sp:
    sp[n].sort()
spt = {n: [z[0] for z in v] for n, v in sp.items()}
t1 = max(float(r["t"]) for r in mo)
for W in (1.5, 3.0):
    COURSE_S = W
    v = collections.defaultdict(list)
    for n in cam:
        if n not in spt:
            continue
        T = t0 + 5
        while T < t1:
            i, j = bisect.bisect_left(spt[n], T - W), bisect.bisect_left(spt[n], T)
            if j - i > 10 and all(z[1] >= 1.0 for z in sp[n][i:j]):
                e = course_err(n, T, ("overhead", "side"))
                if e is not None:
                    v[n].append(abs(e))
            T += 1.0
    allv = [x for vv in v.values() for x in vv]
    if allv:
        allv.sort()
        print("background, window %.1f s, while driving: n %d, |err| median %.1f, 90th pct %.1f, 95th pct %.1f, share 15 deg or more %.1f %%"
              % (W, len(allv), st.median(allv), allv[int(0.9 * (len(allv) - 1))], allv[int(0.95 * (len(allv) - 1))],
                 100 * sum(1 for x in allv if x >= 15) / len(allv)),
              {n: round(st.median(x), 1) for n, x in v.items()})
