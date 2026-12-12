#!/usr/bin/env python3
# (copied unchanged from docs/results/home-2026-12-11-right-solo on 2026-12-11 and run on 20261211-190551-freeroam, e32, Right alone 4 h)
# Home free roam 11 Dec 2026 12:40 (20261211-124014-freeroam, Right alone, e31c-2): were the run's "slip: its wheels
# drove 4-6 cm while the camera saw it stand (tilted)" calls real? Read only.
# usage: python3 -I slips_check.py RUN_DIR [--json OUT.json] [--robot NAME]   (default: the first robot in motion.csv)
# v1 2026-12-11: first version.
#   1. Tilt sign: the run's own TiltWatch (observe.py) rebuilt from raw.csv: level = median roll / pitch of the first 25
#      standing rows (raw v_cms under 1, as on_raw feeds it), deviation = max(|roll - level|, |pitch - level|); "tilted"
#      = over 2.5 deg (stand_tilt_deg). Share of DRIVING rows (true speed 1 cm/s or more) that read tilted, overall and
#      in the 1 s before each slip call.
#   2. Did it move? For each slip call (events.csv kind slip): over the 2 s before the call, the robot's own wheel travel
#      (raw.csv |v|, true units) against each camera's own straight-line travel (camera_track.csv; each camera on its own
#      clock, so no camera offset enters) and the side camera's path length. Moved = the camera saw at least half the
#      wheel travel. The same at 300 random driving moments as a control.
#   3. Replay of the rule (freeroam_core.slip_watch) on every sighting of the run, as the run read the sightings
#      (stamp + the one camera clock + the overhead's applied offset at that moment, events.csv "camera clock"), in
#      arrival order: the run of sightings standing within the camera's noise of this one (noise = 2.45 sd x sqrt 2 + 1;
#      sd = the cameras' measured standing scatter here), 3 or more, while its own pose (follow.csv) went at least
#      max(3 cm, noise): how often the camera "saw it stand" while it drove, with and without the tilt gate, and the
#      same with the overhead read with its measured 0.5 s (solo_analysis.py clock fit) instead.
#   4. Clock: the overhead offset the run had applied at each call.
import sys, csv, re, math, bisect, random, json, collections, statistics as st

D = sys.argv[1]
OUT = sys.argv[sys.argv.index("--json") + 1] if "--json" in sys.argv else None
STAND_TILT, LEVEL_N, MIN_N = 2.5, 25, 3
mo = list(csv.DictReader(open(D + "/motion.csv")))
t0, t1 = min(float(r["t"]) for r in mo), max(float(r["t"]) for r in mo)
N = sys.argv[sys.argv.index("--robot") + 1] if "--robot" in sys.argv else mo[0]["robot"]
mo = [r for r in mo if r["robot"] == N] or mo
raw = []
with open(D + "/raw.csv") as f:
    rr = csv.reader(f)
    ix = {k: i for i, k in enumerate(next(rr))}
    for r in rr:
        if r[0] != N:
            continue
        try:
            raw.append((float(r[1]), float(r[ix["v_cms"]]), float(r[ix["roll_deg"]]), float(r[ix["pitch_deg"]])))
        except (ValueError, IndexError):
            pass
raw.sort()
rt = [z[0] for z in raw]
lv = [z for z in raw if abs(z[1]) < 1.0][:LEVEL_N]
level = (st.median(z[2] for z in lv), st.median(z[3] for z in lv))
dev = [(z[0], max(abs(z[2] - level[0]), abs(z[3] - level[1])), abs(z[1]) / 10.8) for z in raw]
drv = [d for d in dev if t0 <= d[0] <= t1 and d[2] >= 1.0]
R = dict(level_roll_pitch=[round(level[0], 2), round(level[1], 2)],
         driving_rows=len(drv), driving_tilted_pct=round(100 * sum(1 for d in drv if d[1] > STAND_TILT) / len(drv), 1),
         driving_dev_median=round(st.median(d[1] for d in drv), 2), driving_dev_p90=round(sorted(d[1] for d in drv)[int(0.9 * len(drv))], 2))
stand = [d for d in dev if t0 <= d[0] <= t1 and d[2] < 0.3]
R["standing_dev_median"] = round(st.median(d[1] for d in stand), 2) if stand else None


def wheel_cm(a, b):
    i, j = bisect.bisect_left(rt, a), bisect.bisect_right(rt, b)
    s = 0.0
    for p, q in zip(raw[i:j], raw[i + 1:j]):
        s += abs(p[1]) / 10.8 * min(0.5, q[0] - p[0])
    return s


cam = collections.defaultdict(list)
for r in csv.DictReader(open(D + "/camera_track.csv")):
    if r["robot"] == N and r["cam"] in ("overhead", "side"):
        cam[r["cam"]].append((float(r["t"]), float(r["x_cm"]), float(r["y_cm"]), float(r["arrived"])))
for c in cam:
    cam[c].sort()
ct = {c: [z[0] for z in v] for c, v in cam.items()}
clk = -float(next(csv.DictReader(open(D + "/camera.csv")))["clock_applied_s"])


def cam_moved(c, a, b):
    """straight-line travel and path length of camera c's sightings with stamps in [a, b] (its own clock)"""
    i, j = bisect.bisect_left(ct[c], a), bisect.bisect_right(ct[c], b)
    z = cam[c][i:j]
    if len(z) < 4:
        return None, None
    k = max(1, len(z) // 5)                       # each end the mean of a fifth of the sightings (noise)
    p0 = (st.mean(q[1] for q in z[:k]), st.mean(q[2] for q in z[:k]))
    p1 = (st.mean(q[1] for q in z[-k:]), st.mean(q[2] for q in z[-k:]))
    return math.dist(p0, p1), None


ev = list(csv.DictReader(open(D + "/events.csv")))
applied = []
for e in ev:
    if e["kind"] == "camera clock":
        m = re.match(r"the (\w+) camera's pictures are ([+-][0-9.]+) s", e["text"])
        if m:
            applied.append((float(e["t"]), m.group(1), float(m.group(2)) if "with that shift" in e["text"] else 0.0))


def off(c, t):
    v = [s for ta, cc, s in applied if cc == c and ta <= t]
    return v[-1] if v else 0.0


def judge(t, W=2.0):
    w = wheel_cm(t - W, t)
    res = {"wheels_cm": round(w, 1)}
    for c in ("side", "overhead"):
        # camera stamps are on the camera's clock: the Pi time t is stamp + clk (+ the overhead's own offset)
        L = clk + (0.5 if c == "overhead" else 0.25)
        m, _ = cam_moved(c, t - W - L, t - L)
        res[c + "_cm"] = None if m is None else round(m, 1)
    tl = [d[1] for d in dev if t - 1 <= d[0] <= t]
    res["tilt_dev_max_1s"] = round(max(tl), 2) if tl else None
    return res


slips = []
for e in ev:
    if e["kind"] != "slip":
        continue
    t = float(e["t"])
    m = re.search(r"drove (\d+) cm", e["text"])
    j = judge(t)
    j.update(t=round(t - t0, 1), says_cm=int(m.group(1)), overhead_offset_applied=off("overhead", t))
    cs = [j[c + "_cm"] for c in ("side", "overhead") if j[c + "_cm"] is not None]
    j["camera_saw_move"] = bool(cs) and j["wheels_cm"] >= 1 and max(cs) >= 0.5 * j["wheels_cm"]
    slips.append(j)
random.seed(1)
ctrl = []
drv_t = [d[0] for d in drv]
for _ in range(300):
    t = random.choice(drv_t)
    if t - t0 < 3:
        continue
    j = judge(t)
    cs = [j[c + "_cm"] for c in ("side", "overhead") if j[c + "_cm"] is not None]
    if j["wheels_cm"] >= 3:
        ctrl.append((j, bool(cs) and max(cs) >= 0.5 * j["wheels_cm"]))


def ratio(rows, c):
    v = [r[c + "_cm"] / r["wheels_cm"] for r in rows if r[c + "_cm"] is not None and r["wheels_cm"] >= 1]
    return round(st.median(v), 2) if v else None


R["slip_calls"] = len(slips)
R["slip_calls_per_minute"] = round(len(slips) / ((t1 - t0) / 60), 2)
R["slips_by_minute"] = dict(sorted(collections.Counter(int(s["t"] // 60) for s in slips).items()))
R["slips_camera_saw_it_move"] = sum(1 for s in slips if s["camera_saw_move"])
R["slips_median_camera_over_wheels"] = dict(side=ratio(slips, "side"), overhead=ratio(slips, "overhead"))
R["control_median_camera_over_wheels"] = dict(side=ratio([c for c, _ in ctrl], "side"), overhead=ratio([c for c, _ in ctrl], "overhead"))
R["control_moments"] = len(ctrl)
R["slips_tilt_over_limit_in_1s"] = sum(1 for s in slips if (s["tilt_dev_max_1s"] or 0) > STAND_TILT)
R["slips_by_overhead_offset_applied"] = dict(collections.Counter(s["overhead_offset_applied"] for s in slips))
R["first_minute"] = [s for s in slips if s["t"] < 70]
# ---------------------------------------------------------------- 3. replay of the rule
# camera noise: the standing scatter of each camera (sightings while the robot's wheels stood for 1 s or more)
sd = {}
for c in cam:
    devs = []
    for z in cam[c]:
        tp = z[0] + clk
        if wheel_cm(tp - 1.0, tp + 1.0) < 0.2:
            devs.append(z)
    # scatter = sd of the difference between consecutive standing sightings / sqrt 2
    dd = [math.dist(a[1:3], b[1:3]) for a, b in zip(devs, devs[1:]) if b[0] - a[0] < 0.5]
    # two sightings each with sd s per axis: E[d^2] = 4 s^2 (2 axes x 2 s^2)
    sd[c] = round(math.sqrt(st.mean(d * d for d in dd) / 4), 2) if dd else None
R["camera_standing_sd_cm"] = sd
fol = []
for r in csv.DictReader(open(D + "/follow.csv")):
    if r["robot"] == N and r["state"] != "nopose":
        fol.append((float(r["t_recv"]), float(r["x_cm"]), float(r["y_cm"])))
fol.sort()
ftt = [z[0] for z in fol]


def own_path(a, b):
    i, j = bisect.bisect_left(ftt, a), bisect.bisect_right(ftt, b)
    return sum(math.dist(p[1:], q[1:]) for p, q in zip(fol[i - 1 if i else 0:j], fol[i if i else 1:j]))


def tilted(t):
    i = bisect.bisect_right(rt, t) - 1
    return i >= 0 and dev[i][1] > STAND_TILT


def replay(sg, over_L):
    noise = 2.45 * sg * math.sqrt(2) + 1.0
    s = []
    for c in cam:
        for z in cam[c]:
            L = clk + (over_L(z[0] + clk) if c == "overhead" else 0.0)
            s.append((z[3], z[0] + L, z[1], z[2]))
    s.sort()
    h, calls, calls_t, last = [], 0, 0, -9
    drive_n = 0
    for arr, t, x, y in s:
        if not t0 <= t <= t1:
            continue
        h.append((t, x, y))
        del h[:-80]
        k = len(h) - 1
        while k > 0 and math.hypot(h[k - 1][1] - x, h[k - 1][2] - y) <= noise:
            k -= 1
        still = h[k:]
        if len(still) < MIN_N:
            continue
        w = own_path(still[0][0], t)
        if w >= max(3.0, noise) and t - last > 1.0:
            calls += 1
            calls_t += tilted(t)
            last = t
    return dict(noise_cm=round(noise, 2), calls_without_tilt_gate=calls, calls_with_tilt_gate=calls_t,
                per_driving_minute=round(calls / DRIVE_MIN, 2))


DRIVE_MIN = sum(min(0.5, b[0] - a[0]) for a, b in zip(drv, drv[1:])) / 60
R["driving_minutes"] = round(DRIVE_MIN, 1)
R["replay"] = {}
for sg in sorted({v for v in sd.values() if v} | {1.0}):
    R["replay"]["sd %.2f, overhead as the run read it" % sg] = replay(sg, lambda t: off("overhead", t))
    R["replay"]["sd %.2f, overhead with its measured 0.5 s - 0.25 s side" % sg] = replay(sg, lambda t: 0.25)
for k, v in R.items():
    if k == "first_minute":
        print(k)
        for z in v:
            print("   ", z)
    elif k == "replay":
        print(k)
        for kk, vv in v.items():
            print("   ", kk, vv)
    else:
        print(k, json.dumps(v))
print("per call (t, says, wheels 2 s, side cm, overhead cm, tilt max 1 s, overhead offset applied, camera saw it move):")
for s in slips:
    print("  %.1f %d %.1f %s %s %s %.2f %s" % (s["t"], s["says_cm"], s["wheels_cm"], s["side_cm"], s["overhead_cm"],
                                             s["tilt_dev_max_1s"], s["overhead_offset_applied"], s["camera_saw_move"]))
if OUT:
    R["calls"] = slips
    json.dump(R, open(OUT, "w"), indent=1)
