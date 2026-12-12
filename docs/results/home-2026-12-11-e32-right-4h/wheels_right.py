#!/usr/bin/env python3
# (copied unchanged from docs/results/home-2026-12-11-right-solo on 2026-12-11 and run on 20261211-190551-freeroam, e32, Right alone 4 h)
# Home free roam 11 Dec 2026 12:40 (Right alone, e31c-2): is Right's drive healthy? Read only.
# usage: python3 -I wheels_right.py RUN_DIR [--json OUT.json]
# v1 2026-12-11: first version.
#   1. Frozen-encoder windows: one wheel's encoder (raw.csv wl_deg / wr_deg) moves under 0.5 deg row to row while the
#      other turns 3 rpm or more, for 0.5 s or more (as e31b_analysis.py "single_wheel"). For each: the other wheel's
#      travel, the gyro turn rate against what a pivot on the frozen wheel gives (track 9.6 cm, wheel 3.4 cm: CHOSEN from
#      the Alvik drawing; DOE: no, measure them), what the planner sent then (moves.csv kind, curvature; a planned pivot
#      on one wheel is curvature 1 / (track / 2) = 0.21 per cm), and whether the camera saw the robot move.
#   2. Balance: left against right wheel speed (raw.csv wl_rpm / wr_rpm) while driving nearly straight (true speed 1 cm/s
#      or more, true turn rate under 5 deg/s), per 5 minutes: median of (|left| - |right|) / mean; and the run's own
#      wheel check (wheels.csv ratio).
#   3. The run's health check (health.csv) and the "stuck" / "contact" / "did not move" events.
import sys, csv, math, bisect, json, collections, statistics as st

D = sys.argv[1]
OUT = sys.argv[sys.argv.index("--json") + 1] if "--json" in sys.argv else None
TRACK, WD = 9.6, 3.4
mo = list(csv.DictReader(open(D + "/motion.csv")))
t0, t1 = min(float(r["t"]) for r in mo), max(float(r["t"]) for r in mo)
N = mo[0]["robot"]
raw = []
with open(D + "/raw.csv") as f:
    rr = csv.reader(f)
    ix = {k: i for i, k in enumerate(next(rr))}
    for r in rr:
        if r[0] != N:
            continue
        try:
            raw.append(tuple(float(r[ix[k]]) for k in ("t_recv", "wl_deg", "wr_deg", "wl_rpm", "wr_rpm", "v_cms", "w_dps", "gz")))
        except (ValueError, IndexError):
            pass
raw = sorted(z for z in raw if t0 <= z[0] <= t1)
moves = sorted((float(r["t"]), float(r["t"]) + float(r["dur_s"] or 0), r["kind"], float(r["curvature"] or 0))
               for r in csv.DictReader(open(D + "/moves.csv")) if r["robot"] == N)
cam = sorted((float(r["t"]), float(r["x_cm"]), float(r["y_cm"])) for r in csv.DictReader(open(D + "/camera_track.csv"))
             if r["robot"] == N and r["cam"] == "side")
clk = -float(next(csv.DictReader(open(D + "/camera.csv")))["clock_applied_s"])
cts = [z[0] + clk + 0.25 for z in cam]          # side camera on the Pi clock + its measured 0.25 s (solo_analysis.py)


def cam_at(t):
    i = min(max(bisect.bisect_left(cts, t), 0), len(cts) - 1)
    return cam[i][1:]


def move_at(t):
    for a, b, k, c in moves:
        if a - 0.2 <= t <= b + 0.2:
            return k, c
    return None, None


R = {"robot": N, "span_s": round(t1 - t0, 1)}
win = []
for side, ei, oi, orpm in (("left", 1, 2, 4), ("right", 2, 1, 3)):
    s = None
    for a, b in zip(raw, raw[1:]):
        if abs(b[ei] - a[ei]) < 0.5 and abs(b[orpm]) >= 3:
            s = s or [a, b, []]
            s[1] = b
            s[2].append(b[7])
        elif s is not None:
            dur = s[1][0] - s[0][0]
            if dur >= 0.5:
                other = abs(s[1][oi] - s[0][oi])
                piv = (other / 360 * math.pi * WD) / TRACK * 180 / math.pi / dur
                k, c = move_at(s[0][0])
                win.append(dict(wheel=side, t=round(s[0][0] - t0, 1), dur_s=round(dur, 2), other_wheel_deg=round(other),
                                gyro_dps=round(st.mean(abs(g) for g in s[2]), 1), pivot_dps=round(piv, 1),
                                camera_moved_cm=round(math.dist(cam_at(s[0][0]), cam_at(s[1][0])), 1),
                                move=k, curvature=c, planned_pivot=c is not None and abs(c) >= 0.15))
            s = None
R["frozen_windows"] = win
R["frozen_total_s"] = {w: round(sum(z["dur_s"] for z in win if z["wheel"] == w), 1) for w in ("left", "right")}
R["frozen_longest_s"] = max([z["dur_s"] for z in win] or [0])
R["frozen_in_planned_pivots"] = sum(1 for z in win if z["planned_pivot"])
bal = collections.defaultdict(list)
allb = []
for z in raw:
    v, w = abs(z[5]) / 10.8, abs(z[6]) / 1.08
    if v >= 1.0 and w < 5.0 and abs(z[3]) + abs(z[4]) > 2:
        d = (abs(z[3]) - abs(z[4])) / ((abs(z[3]) + abs(z[4])) / 2)
        bal[int((z[0] - t0) // 300)].append(d)
        allb.append(d)
R["straight_balance_left_minus_right_pct_by_5min"] = {"%d-%d min" % (5 * k, 5 * k + 5): round(100 * st.median(v), 2)
                                                      for k, v in sorted(bal.items())}
R["straight_balance_overall_pct"] = round(100 * st.median(allb), 2)
R["straight_rows"] = len(allb)
drv = [z for z in raw if abs(z[5]) / 10.8 >= 1.0]
R["mean_abs_rpm_driving"] = dict(left=round(st.mean(abs(z[3]) for z in drv), 2), right=round(st.mean(abs(z[4]) for z in drv), 2))
R["encoder_total_deg"] = dict(left=round(sum(abs(b[1] - a[1]) for a, b in zip(raw, raw[1:]))),
                              right=round(sum(abs(b[2] - a[2]) for a, b in zip(raw, raw[1:]))))
wh = [r for r in csv.DictReader(open(D + "/wheels.csv")) if r["robot"] == N]
R["run_wheel_check_ratio"] = dict(n=len(wh), min=min(float(r["ratio"]) for r in wh), median=st.median(float(r["ratio"]) for r in wh),
                                  max=max(float(r["ratio"]) for r in wh)) if wh else None
R["health"] = [dict(t=round(float(r["t"]) - t0, 1), wheels=r["wheels"], problems=r["problems"], ok=r["ok"])
               for r in csv.DictReader(open(D + "/health.csv"))]
ev = list(csv.DictReader(open(D + "/events.csv")))
R["events"] = [dict(t=round(float(e["t"]) - t0, 1), kind=e["kind"], text=e["text"][:140]) for e in ev
               if e["kind"] in ("stuck", "side stall", "contact", "did not move", "wheel failed")]
for k, v in R.items():
    if k == "frozen_windows":
        print(k, len(v))
        for z in v:
            print("   ", z)
    else:
        print(k, json.dumps(v))
if OUT:
    json.dump(R, open(OUT, "w"), indent=1)
