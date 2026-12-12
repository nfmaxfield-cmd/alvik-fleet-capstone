#!/usr/bin/env python3
# (copied unchanged from docs/results/home-2026-12-11-right-solo on 2026-12-11 and run on 20261211-190551-freeroam, e32, Right alone 4 h)
# Home free roam 11 Dec 2026 12:40 (Right alone, e31c-2): how much of each camera's miss against Right's own pose is a
# fixed position bias that learning could remove? Read only.
# usage: python3 -I cam_bias.py RUN_DIR [--json OUT.json]
# v1 2026-12-11: first version. Each sighting while driving (own wheels 1 cm/s or more for 80 % of +-0.5 s) against the
#   robot's own fused pose (follow.csv on t_recv) at the camera's measured best shift (solo_analysis.py clock fit: side
#   0.25 s, overhead 0.50 s, on top of the one camera clock). Residual = camera minus own pose. Within half a body =
#   4.75 cm. Then the same with (a) the camera's median residual over the whole run removed, (b) a median residual per
#   30 cm square removed (the camera-trust squares), learned on the even minutes and scored on the odd minutes, so the
#   score is not on the data it was learned from.
import sys, csv, math, bisect, json, collections, statistics as st

D = sys.argv[1]
OUT = sys.argv[sys.argv.index("--json") + 1] if "--json" in sys.argv else None
HALF, SQ = 4.75, 30.0
SHIFT = {"side": 0.25, "overhead": 0.50}
mo = list(csv.DictReader(open(D + "/motion.csv")))
t0, t1 = min(float(r["t"]) for r in mo), max(float(r["t"]) for r in mo)
N = mo[0]["robot"]
clk = -float(next(csv.DictReader(open(D + "/camera.csv")))["clock_applied_s"])
sp = []
with open(D + "/raw.csv") as f:
    rr = csv.reader(f)
    ix = {k: i for i, k in enumerate(next(rr))}
    for r in rr:
        if r[0] == N:
            try:
                sp.append((float(r[1]), abs(float(r[ix["v_cms"]])) / 10.8))
            except (ValueError, IndexError):
                pass
sp.sort()
spt = [z[0] for z in sp]


def drv(t):
    i, j = bisect.bisect_left(spt, t - 0.5), bisect.bisect_right(spt, t + 0.5)
    return j - i >= 3 and sum(1 for z in sp[i:j] if z[1] >= 1) / (j - i) >= 0.8


fol = sorted((float(r["t_recv"]), float(r["x_cm"]), float(r["y_cm"])) for r in csv.DictReader(open(D + "/follow.csv"))
             if r["robot"] == N and r["state"] != "nopose")
ft = [z[0] for z in fol]


def own(t):
    i = bisect.bisect_right(ft, t)
    if i == 0 or i >= len(ft) or ft[i] - ft[i - 1] > 0.6:
        return None
    a, b = fol[i - 1], fol[i]
    f = (t - a[0]) / max(1e-6, b[0] - a[0])
    return a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2])


res = collections.defaultdict(list)
for r in csv.DictReader(open(D + "/camera_track.csv")):
    c = r["cam"]
    if r["robot"] != N or c not in SHIFT:
        continue
    t = float(r["t"]) + clk
    if not t0 <= t <= t1 or not drv(t):
        continue
    p = own(t + SHIFT[c])
    if p:
        x, y = float(r["x_cm"]), float(r["y_cm"])
        res[c].append((t, x, y, x - p[0], y - p[1]))


def within(v):
    return round(100 * sum(1 for d in v if d <= HALF) / len(v), 2) if v else None


R = {}
for c, v in res.items():
    dx, dy = st.median(z[3] for z in v), st.median(z[4] for z in v)
    raw_d = [math.hypot(z[3], z[4]) for z in v]
    glob = [math.hypot(z[3] - dx, z[4] - dy) for z in v]
    learn = collections.defaultdict(list)
    for z in v:
        if int((z[0] - t0) // 60) % 2 == 0:
            learn[(int(z[1] // SQ), int(z[2] // SQ))].append(z[3:5])
    bias = {k: (st.median(a for a, _ in w), st.median(b for _, b in w)) for k, w in learn.items() if len(w) >= 30}
    test_raw, test_sq = [], []
    for z in v:
        if int((z[0] - t0) // 60) % 2 == 1:
            b = bias.get((int(z[1] // SQ), int(z[2] // SQ)), (dx, dy))
            test_raw.append(math.hypot(z[3], z[4]))
            test_sq.append(math.hypot(z[3] - b[0], z[4] - b[1]))
    R[c] = dict(n=len(v), median_bias_cm=[round(dx, 2), round(dy, 2)], bias_size_cm=round(math.hypot(dx, dy), 2),
                within_as_is=within(raw_d), median_miss_as_is=round(st.median(raw_d), 2),
                within_whole_run_bias_removed=within(glob), median_miss_bias_removed=round(st.median(glob), 2),
                odd_minutes_within_as_is=within(test_raw), odd_minutes_within_square_bias_learned_on_even=within(test_sq),
                squares_learned=len(bias),
                square_bias_cm={"%d,%d" % k: [round(a, 1), round(b, 1)] for k, (a, b) in sorted(bias.items())})
for c, v in R.items():
    print(c, json.dumps(v))
if OUT:
    json.dump(R, open(OUT, "w"), indent=1)
