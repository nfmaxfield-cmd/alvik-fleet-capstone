#!/usr/bin/env python3
# Home free roam 10-11 Dec 2026, battery-out run (20261210-214834-freeroam): what each camera saw, and how much of
# the picture stream the Pi processed. Read only.
# usage: python3 -I cameras.py RUN_DIR T_FROM_S T_TO_S [OUT.json]   (seconds from the session start, session.json)
# v1 2026-12-11: first version.
#   coverage  camera_track.csv: per robot, the share of its time with an overhead / side sighting no older than
#             GAP_S (0.5 s: about 3 of the bridge's picture intervals; CHOSEN to bridge skipped pictures, DOE: no),
#             both, neither. Board map: 10 cm squares; per square, of the instants an overhead sighting puts a robot
#             there, the share with a side sighting of the same robot within GAP_S.
#   side_vs_overhead  the two cameras' positions for the same robot within 0.1 s: median distance, per robot.
#   load      perf.csv (pictures handled a second, overhead and side), bridge_summary.json (frames processed,
#             skipped because the bridge was behind), pi_monitor.csv (core loads)
#   used      sources.csv: which kind of fix the planner used per robot (motion / lights / lock / ...)
import csv, sys, os, json, bisect, collections, math, statistics as st
D, A, B = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
OUT = sys.argv[4] if len(sys.argv) > 4 else None
T0 = json.load(open(os.path.join(D, "session.json")))["start_unix"]
GAP_S = 0.5
R = {"window_s": [A, B]}
cam = collections.defaultdict(lambda: collections.defaultdict(list))
with open(os.path.join(D, "camera_track.csv")) as f:
    for r in csv.DictReader(f):
        t = float(r["t"]) - T0
        if A <= t <= B:
            cam[r["robot"]][r["cam"]].append((t, float(r["x_cm"]), float(r["y_cm"])))
cov, grid = {}, collections.defaultdict(lambda: [0, 0])
sv = {}
for n, d in cam.items():
    for k in d:
        d[k].sort()
    ts = {k: [z[0] for z in d[k]] for k in d}

    def near(k, t, w=GAP_S):
        a = ts.get(k, [])
        i = bisect.bisect_right(a, t) - 1
        return i >= 0 and t - a[i] <= w
    c = collections.Counter()
    tot = 0
    t = A
    while t <= B:
        o, s = near("overhead", t), near("side", t)
        c["both" if o and s else "overhead only" if o else "side only" if s else "neither"] += 1
        tot += 1
        t += 0.5
    cov[n] = {k: round(100 * v / tot, 1) for k, v in c.items()}
    for (t, x, y) in d.get("overhead", [])[::3]:
        g = grid[(int(x // 10), int(y // 10))]
        g[0] += 1
        g[1] += near("side", t)
    ds = []
    for (t, x, y) in d.get("side", [])[::3]:
        a = ts.get("overhead", [])
        i = bisect.bisect_left(a, t)
        for j in (i - 1, i):
            if 0 <= j < len(a) and abs(a[j] - t) <= 0.1:
                ds.append(math.dist((x, y), d["overhead"][j][1:]))
                break
    sv[n] = dict(n=len(ds), median_cm=round(st.median(ds), 2) if ds else None,
                 p90_cm=round(sorted(ds)[int(0.9 * (len(ds) - 1))], 2) if ds else None)
R["coverage_pct"] = cov
R["side_vs_overhead"] = sv
R["side_share_by_square"] = {"%d,%d" % k: [v[0], round(v[1] / v[0], 3)] for k, v in sorted(grid.items()) if v[0] >= 20}
sq = [v[1] / v[0] for v in grid.values() if v[0] >= 20]
R["squares_side_sees_over_half"] = "%d of %d" % (sum(1 for v in sq if v > 0.5), len(sq))
pf = [r for r in csv.DictReader(open(os.path.join(D, "perf.csv"))) if A <= float(r["t"]) - T0 <= B]
num = lambda rows, k: [float(r[k]) for r in rows if r.get(k) not in ("", None)]
fo, fs = num(pf, "fps_handled"), num(pf, "side_fps")
R["perf"] = dict(overhead_fps_median=st.median(fo) if fo else None, side_fps_median=st.median(fs) if fs else None)
bs = json.load(open(os.path.join(D, "bridge", "bridge_summary.json")))
R["bridge_whole_run"] = dict(frames=bs.get("frames"), skipped_behind=bs.get("skipped_behind"),
                             skipped_share_pct=round(100 * bs["skipped_behind"] / (bs["frames"] + bs["skipped_behind"]), 1),
                             duration_s=bs.get("duration_s"),
                             frames_per_s=round(bs["frames"] / bs["duration_s"], 2),
                             two_camera=bs.get("two_camera", {}).get("robots"))
pm = [r for r in csv.DictReader(open(os.path.join(D, "pi_monitor.csv"))) if A <= float(r["t"]) - T0 <= B]
R["cores_median"] = {k: st.median(num(pm, k)) for k in ("core0", "core1", "core2", "core3") if num(pm, k)}
used = collections.defaultdict(collections.Counter)
for r in csv.DictReader(open(os.path.join(D, "sources.csv"))):
    if A <= float(r["t"]) - T0 <= B:
        for k in ("tags", "lock", "motion", "lights", "ml", "other", "odometry_only"):
            used[r["robot"]][k] += int(float(r[k] or 0))
R["fix_kinds_used"] = {n: dict(c) for n, c in used.items()}
print(json.dumps(R, indent=1)[:6000])
if OUT:
    json.dump(R, open(OUT, "w"), indent=1)
