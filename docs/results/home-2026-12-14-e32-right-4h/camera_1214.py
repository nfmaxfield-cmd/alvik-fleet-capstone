#!/usr/bin/env python3
# Home run 14 Dec 2026 14:03 (20261214-140334-freeroam, e32, Right alone): camera accuracy, scatter, sighting rate,
# gaps and the lighting check, against the 11 Dec 19:05 e32 run (and the lighting check of 11 Dec 12:40). Read only.
# usage: python3 -I camera_1214.py RUN_1214 RUN_1211_1905 RUN_1211_1240 [--json OUT.json]
# v1 2026-12-14: first version. Sightings read as the run read them (as e32_4h.py v1: stamp minus the one camera
#   clock in force, camera.csv clock_applied_s, plus the camera's own offset in force, events.csv "camera clock"),
#   against the robot's own fused pose (follow.csv on t_recv, interpolated, gaps over 0.6 s skipped).
#   Within half a body = 4.75 cm of the fused pose. 14 Dec only: the start discovery shrank every camera position by
#   its scale k (discovery.json k_used 1.18; start_discovery.fix: board origin + (camera - origin) / k), so its
#   distances are in that shrunk frame. Both are given: 4.75 in the run's frame (what the run itself used) and
#   4.75 / k in the run's frame (= 4.75 cm in the camera's own calibrated units, the like-for-like comparison).
#   Gaps: stretches with no sighting from a camera (or from either) longer than the run's own "lost" limit
#   (camera.csv lost_after_s median), counted per hour while roaming.
import sys, os, csv, json, math, bisect, re, statistics as st, collections

HALF_BODY, WIN = 4.75, 1800.0


def rd(D, f):
    p = os.path.join(D, f)
    return list(csv.DictReader(open(p))) if os.path.exists(p) else []


def q(v, p):
    v = sorted(v)
    return v[min(len(v) - 1, int(p * (len(v) - 1)))] if v else None


def analyse(D, t_len=None):
    mo = rd(D, "motion.csv")
    t0 = min(float(r["t"]) for r in mo)
    t1 = max(float(r["t"]) for r in mo)
    if t_len:
        t1 = min(t1, t0 + t_len)
    disc = json.load(open(os.path.join(D, "discovery.json"))) if os.path.exists(os.path.join(D, "discovery.json")) else {}
    k = float(disc.get("k_used", 1.0) or 1.0)
    cam_rows = [(float(r["t"]), float(r["clock_applied_s"])) for r in rd(D, "camera.csv")]
    lost_after = st.median([float(r["lost_after_s"]) for r in rd(D, "camera.csv") if r.get("lost_after_s")])
    ck_t = [z[0] for z in cam_rows]

    def clk_at(t):
        i = bisect.bisect_right(ck_t, t) - 1
        return cam_rows[max(0, i)][1]
    ev = rd(D, "events.csv")
    applied = []
    for e in ev:
        if e["kind"] == "camera clock":
            m = re.match(r"the (\w+) camera's pictures are ([+-][0-9.]+) s", e["text"])
            if m:
                applied.append((float(e["t"]), m.group(1), float(m.group(2))))

    def own_off(c, t):
        v = [s for ta, cc, s in applied if cc == c and ta <= t]
        return v[-1] if v else 0.0
    fol = []
    for r in rd(D, "follow.csv"):
        if r["state"] == "nopose":
            continue
        try:
            fol.append((float(r["t_recv"]), float(r["x_cm"]), float(r["y_cm"])))
        except ValueError:
            pass
    fol.sort()
    ft = [z[0] for z in fol]

    def own_at(t):
        i = bisect.bisect_right(ft, t)
        if i == 0 or i >= len(ft) or ft[i] - ft[i - 1] > 0.6:
            return None
        a, b = fol[i - 1], fol[i]
        f_ = (t - a[0]) / max(1e-6, b[0] - a[0])
        return a[1] + f_ * (b[1] - a[1]), a[2] + f_ * (b[2] - a[2])
    nw = int(math.ceil((t1 - t0) / WIN))
    dist = collections.defaultdict(lambda: collections.defaultdict(list))
    arr = collections.defaultdict(list)
    for r in rd(D, "camera_track.csv"):
        c = r["cam"]
        if c not in ("overhead", "side"):
            continue
        t, ta = float(r["t"]), float(r["arrived"])
        if not t0 <= ta <= t1:
            continue
        arr[c].append(t)
        arr["either"].append(t)
        p = own_at(t - clk_at(ta) + own_off(c, ta))
        if p:
            dist[int((ta - t0) // WIN)][c].append(math.dist(p, (float(r["x_cm"]), float(r["y_cm"]))))

    def summ(v, span):
        if not v:
            return None
        return dict(n=len(v), per_s=round(len(v) / span, 2),
                    within_run_frame_pct=round(100 * sum(1 for d in v if d <= HALF_BODY) / len(v), 1),
                    within_camera_units_pct=round(100 * sum(1 for d in v if d <= HALF_BODY / k) / len(v), 1),
                    med_cm_run_frame=round(st.median(v), 2), p90_cm_run_frame=round(q(v, 0.9), 2),
                    p99_cm_run_frame=round(q(v, 0.99), 2), med_cm_camera_units=round(st.median(v) * k, 2),
                    p90_cm_camera_units=round(q(v, 0.9) * k, 2))
    win = {}
    for i in range(nw):
        a, b = t0 + i * WIN, min(t1, t0 + (i + 1) * WIN)
        win["%d-%d min" % (30 * i, 30 * i + 30)] = {c: summ(dist[i][c], b - a) for c in ("overhead", "side")}
    whole = {c: summ([d for i in range(nw) for d in dist[i][c]], t1 - t0) for c in ("overhead", "side")}
    gaps = {}
    for c in ("overhead", "side", "either"):
        ts = sorted(arr[c])
        g = [b - a for a, b in zip(ts, ts[1:]) if b - a > lost_after]
        gaps[c] = dict(lost_after_s=round(lost_after, 2), n=len(g), per_h=round(len(g) * 3600 / (t1 - t0), 1),
                       longest_s=round(max(g), 1) if g else 0.0, total_s=round(sum(g), 1))
    lost = rd(D, "lost.csv")
    light = []
    for sub in sorted(os.listdir(D)):
        p = os.path.join(D, sub, "lighting.json")
        if sub.endswith("-L0") and os.path.exists(p):
            for c in json.load(open(p)):
                light.append(dict(camera=c["camera"], board_grey=c["board"], min_contrast=c["min_contrast"],
                                  found=c["found"], expected=c["expected"], verdict=c["verdict"]))
    return dict(run=os.path.basename(D.rstrip("/")), minutes=round((t1 - t0) / 60, 1), scale_k=k, whole=whole,
                windows_30min=win, gaps=gaps, lost_episodes=len(lost), lighting_L0=light)


if __name__ == "__main__":
    A = [a for a in sys.argv[1:] if not a.startswith("--")]
    OUT = sys.argv[sys.argv.index("--json") + 1] if "--json" in sys.argv else None
    res = {"14 Dec whole": analyse(A[0]), "14 Dec first 67.6 min": analyse(A[0], 67.6 * 60),
           "11 Dec 19:05 first 67.6 min": analyse(A[1], 67.6 * 60), "11 Dec 19:05 whole": analyse(A[1]),
           "11 Dec 12:40": analyse(A[2])}
    if OUT:
        json.dump(res, open(OUT, "w"), indent=1)
    for k_, v in res.items():
        print("==", k_, v["run"], v["minutes"], "min, scale k", v["scale_k"], "lost episodes", v["lost_episodes"])
        print("  lighting L0", v["lighting_L0"])
        print("  whole", json.dumps(v["whole"]))
        print("  gaps", json.dumps(v["gaps"]))
        for w, x in v["windows_30min"].items():
            print("   ", w, json.dumps(x))
