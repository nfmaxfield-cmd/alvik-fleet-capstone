#!/usr/bin/env python3
# (copied unchanged from docs/results/home-2026-12-11-right-solo on 2026-12-11 and run on 20261211-190551-freeroam, e32, Right alone 4 h)
# (copied unchanged from docs/results/home-2026-12-11-e31b on 2026-12-11 and run on 20261211-124014-freeroam, Right alone)
# Home free roam 11 Dec 2026 08:31 (e31b): the overhead camera's accuracy before and after the run's own per-camera clock
# correction kicked in, and during the 60 s when the reference camera flipped. Read only.
# usage: python3 -I clock_phases.py RUN_DIR
# v1 2026-12-11: first version. A sighting counts when the robot drives (own wheels 1 cm/s or more for 80 % of +-0.5 s);
#   it is read as the run read it (stamp minus the one camera clock, camera.csv, plus the camera's own offset the run had
#   applied at that moment, events.csv "camera clock") and, for comparison, with no own offset and with a fixed 0.6 s;
#   within half a body = 4.75 cm of the robot's own fused pose (follow.csv on t_recv).
import sys, csv, re, math, bisect, collections, statistics as st
D = sys.argv[1]
mo = list(csv.DictReader(open(D + "/motion.csv")))
t0, t1 = min(float(r["t"]) for r in mo), max(float(r["t"]) for r in mo)
clk = -float(next(csv.DictReader(open(D + "/camera.csv")))["clock_applied_s"])
ap = []
for e in csv.DictReader(open(D + "/events.csv")):
    if e["kind"] == "camera clock":
        m = re.match(r"the (\w+) camera's pictures are ([+-][0-9.]+) s", e["text"])
        if m:
            ap.append((float(e["t"]), m.group(1), float(m.group(2)) if "with that shift" in e["text"] else 0.0))


def off(c, t):
    v = [s for ta, cc, s in ap if cc == c and ta <= t]
    return v[-1] if v else 0.0


fol = collections.defaultdict(list)
for r in csv.DictReader(open(D + "/follow.csv")):
    if r["state"] != "nopose":
        fol[r["robot"]].append((float(r["t_recv"]), float(r["x_cm"]), float(r["y_cm"])))
for n in fol:
    fol[n].sort()
ft = {n: [z[0] for z in v] for n, v in fol.items()}
sp = collections.defaultdict(list)
with open(D + "/raw.csv") as f:
    rr = csv.reader(f)
    ix = {k: i for i, k in enumerate(next(rr))}
    for r in rr:
        try:
            sp[r[0]].append((float(r[1]), abs(float(r[ix["v_cms"]]) / 10.8)))
        except (ValueError, IndexError):
            pass
spt = {n: [z[0] for z in v] for n, v in sp.items()}


def drv(n, t):
    i, j = bisect.bisect_left(spt[n], t - 0.5), bisect.bisect_right(spt[n], t + 0.5)
    return j - i >= 3 and sum(1 for z in sp[n][i:j] if z[1] >= 1) / (j - i) >= 0.8


def own(n, t):
    i = bisect.bisect_right(ft[n], t)
    if i == 0 or i >= len(ft[n]) or ft[n][i] - ft[n][i - 1] > 0.6:
        return None
    a, b = fol[n][i - 1], fol[n][i]
    f = (t - a[0]) / max(1e-6, b[0] - a[0])
    return a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2])


flip = [t for t, c, s in ap if c == "side" and s != 0.0]
back = [t for t, c, s in ap if c == "side" and s == 0.0 and flips_ok] if (flips_ok := bool(flip)) else []
first = ap[0][0] if ap else t1
P = [("1 before the first correction", t0, first)]
if flip:
    P += [("2 corrected, before the flip", first, flip[0]), ("3 the flip (overhead 0, side -0.55)", flip[0], back[0]),
          ("4 corrected, after the flip", back[0], t1)]
else:
    P += [("2 corrected", first, t1)]
res = collections.defaultdict(lambda: collections.defaultdict(list))
for r in csv.DictReader(open(D + "/camera_track.csv")):
    c, n = r["cam"], r["robot"]
    if c not in ("overhead", "side") or n not in fol:
        continue
    t = float(r["t"])
    tt = t + clk
    if not t0 <= tt <= t1 or not drv(n, tt):
        continue
    ph = [lab for lab, a, b in P if a <= tt < b]
    if not ph:
        continue
    for lab, L in (("as the run read it", clk + off(c, tt)), ("no own offset", clk), ("fixed 0.6 s overhead", clk + (0.6 if c == "overhead" else 0))):
        p = own(n, t + L)
        if p:
            res[(ph[0], c)][lab].append(math.dist(p, (float(r["x_cm"]), float(r["y_cm"]))))
print("phase | camera | run s | sightings | within half a body: as the run read it / no own offset / fixed 0.6 s | median cm (as read)")
for lab, a, b in P:
    for c in ("overhead", "side"):
        d = res[(lab, c)]
        if not d:
            continue
        w = lambda v: 100 * sum(1 for x in v if x <= 4.75) / len(v)
        print("%s | %s | %.0f-%.0f | %d | %.1f / %.1f / %.1f %% | %.2f" % (lab, c, a - t0, b - t0, len(d["as the run read it"]),
              w(d["as the run read it"]), w(d["no own offset"]), w(d["fixed 0.6 s overhead"]), st.median(d["as the run read it"])))
