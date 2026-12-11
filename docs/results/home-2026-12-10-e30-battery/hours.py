#!/usr/bin/env python3
# Home free roam 10-11 Dec 2026, battery-out run (20261210-214834-freeroam): does anything degrade over the hours?
# Every BIN_S (30 min) from the session start to T_TO: driving share per robot, hard stops, Left-Right closeness,
# accuracy of each camera against the robot's own pose, each camera's time offset, pass time, heat, battery. Read only.
# usage: python3 -I hours.py RUN_DIR T_TO_S [OUT.json]
# v1 2026-12-11: first version.
#   driving    raw.csv, each robot's own wheels: true speed 1 cm/s or more (raw_units: v_cms is mm/s and 1.08 high),
#              row weights capped at 0.5 s (as drive_share.py)
#   stops      events.csv "trophy break" (the run's hard stops), all robots
#   close      camera_track.csv every 0.5 s, each robot's newest sighting no older than 1 s: the share of instants with
#              Left and Right under 40 cm centre to centre (BUNCH_CM, as e30_analysis.py; CHOSEN, DOE: no)
#   accuracy   per camera: each sighting (every 4th, to keep it quick) against the robot's own fused pose (follow.csv,
#              interpolated on its arrival clock t_recv; pairs whose follow rows are over 0.6 s apart skipped):
#              median distance at shift 0 and the shift in SHIFTS that gives the smallest median (the camera's time
#              offset; SHIFTS -0.8 to +0.8 s; own pose looked up at the sighting's time + shift, on the arrival
#              clock, so a common Wi-Fi delay shows in both cameras alike: compare the two). Driving only (the robot's own wheels 1 cm/s or more at the sighting), where a time offset shows.
#   pass, heat pi_monitor.csv: median of the 2 s rows' loop_work_ms_p95 (an estimate of the 95th percentile pass),
#              temp_c median
#   battery    battery.csv, the mean per robot in the bin
import csv, sys, os, json, bisect, collections, math, statistics as st
D, TO = sys.argv[1], float(sys.argv[2])
OUT = sys.argv[3] if len(sys.argv) > 3 else None
T0 = json.load(open(os.path.join(D, "session.json")))["start_unix"]
BIN_S, BUNCH_CM = 1800.0, 40.0
SHIFTS = [round(0.1 * k, 1) for k in range(-8, 9)]
NAMES = ("Left", "Center", "Right")
nb = int(math.ceil(TO / BIN_S))
B = lambda t: int((t - T0) // BIN_S)
res = [dict(bin=i, from_min=i * 30, to_min=min(TO / 60, (i + 1) * 30)) for i in range(nb)]
# ---- driving (own wheels)
sp = collections.defaultdict(list)
with open(os.path.join(D, "raw.csv")) as f:
    r_ = csv.reader(f); h = next(r_); ix = {k: i for i, k in enumerate(h)}
    for r in r_:
        try:
            t = float(r[1]); v = abs(float(r[ix["v_cms"]]) / 10.8)
        except (ValueError, IndexError):
            continue
        if 0 <= t - T0 < TO:
            sp[r[0]].append((t, v))
for n in sp:
    sp[n].sort()
    tr = collections.defaultdict(float); tot = collections.defaultdict(float)
    for a, b in zip(sp[n], sp[n][1:]):
        dt = min(0.5, b[0] - a[0]); k = B(a[0])
        tot[k] += dt
        if a[1] >= 1.0:
            tr[k] += dt
    for k in tot:
        if k < nb:
            res[k].setdefault("driving_pct", {})[n] = round(100 * tr[k] / BIN_S, 1)
spt = {n: [z[0] for z in sp[n]] for n in sp}


def speed_at(n, t):
    a = spt.get(n, [])
    i = bisect.bisect_left(a, t)
    vs = [sp[n][j][1] for j in range(max(0, i - 3), min(len(a), i + 3))]
    return max(vs) if vs else None
# ---- hard stops
for r in csv.DictReader(open(os.path.join(D, "events.csv"))):
    t = float(r["t"])
    if r["kind"] == "trophy break" and 0 <= t - T0 < TO:
        res[B(t)]["hard_stops"] = res[B(t)].get("hard_stops", 0) + 1
# ---- camera track
cam = collections.defaultdict(lambda: collections.defaultdict(list))
with open(os.path.join(D, "camera_track.csv")) as f:
    for r in csv.DictReader(f):
        t = float(r["t"])
        if 0 <= t - T0 < TO and r["cam"] in ("overhead", "side"):
            cam[r["robot"]][r["cam"]].append((t, float(r["x_cm"]), float(r["y_cm"])))
anyc = {n: sorted(cam[n]["overhead"] + cam[n]["side"]) for n in cam}
anyt = {n: [z[0] for z in anyc[n]] for n in anyc}


def at(n, t):
    a = anyt.get(n, [])
    i = bisect.bisect_right(a, t) - 1
    return anyc[n][i][1:] if i >= 0 and t - a[i] <= 1.0 else None
cl = collections.Counter(); seen = collections.Counter()
t = T0
while t < T0 + TO:
    p, q = at("Left", t), at("Right", t)
    if p and q:
        seen[B(t)] += 1
        cl[B(t)] += math.dist(p, q) < BUNCH_CM
    t += 0.5
for k in seen:
    res[k]["left_right_under_40cm_pct"] = round(100 * cl[k] / seen[k], 1)
# ---- accuracy per camera
fol = collections.defaultdict(list)
with open(os.path.join(D, "follow.csv")) as f:
    for r in csv.DictReader(f):
        if r["state"] == "nopose":
            continue
        try:
            fol[r["robot"]].append((float(r["t_recv"]), float(r["x_cm"]), float(r["y_cm"])))
        except ValueError:
            pass
for n in fol:
    fol[n].sort()
ft = {n: [z[0] for z in fol[n]] for n in fol}


def own(n, t):
    a = ft.get(n, [])
    i = bisect.bisect_right(a, t)
    if i == 0 or i >= len(a) or a[i] - a[i - 1] > 0.6:
        return None
    p, q = fol[n][i - 1], fol[n][i]
    f_ = (t - p[0]) / max(1e-6, q[0] - p[0])
    return p[1] + f_ * (q[1] - p[1]), p[2] + f_ * (q[2] - p[2])
for c in ("overhead", "side"):
    errs = collections.defaultdict(lambda: collections.defaultdict(list))
    for n in NAMES:
        if n == "Center":
            continue                      # Center's right wheel stopped at 2036 s: its own pose is not a reference
        for (t, x, y) in cam[n][c][::4]:
            v = speed_at(n, t)
            if v is None or v < 1.0:
                continue
            for s in SHIFTS:
                o = own(n, t + s)
                if o is not None:
                    errs[B(t)][s].append(math.dist(o, (x, y)))
    for k, d in errs.items():
        if k >= nb or not d.get(0.0):
            continue
        med = {s: st.median(v) for s, v in d.items() if len(v) >= 30}
        best = min(med, key=med.get) if med else None
        res[k].setdefault("accuracy_driving", {})[c] = dict(n=len(d[0.0]), median_cm_at_0=round(med.get(0.0, float("nan")), 2),
                                                           within_half_body_pct=round(100 * sum(1 for e in d[0.0] if e <= 4.75) / len(d[0.0]), 1),
                                                           best_shift_s=best, median_cm_at_best=round(med[best], 2) if best is not None else None)
# ---- pass, heat
pm = collections.defaultdict(lambda: ([], []))
for r in csv.DictReader(open(os.path.join(D, "pi_monitor.csv"))):
    t = float(r["t"])
    if 0 <= t - T0 < TO:
        if r["loop_work_ms_p95"]:
            pm[B(t)][0].append(float(r["loop_work_ms_p95"]))
        if r["temp_c"]:
            pm[B(t)][1].append(float(r["temp_c"]))
for k, (a, b) in pm.items():
    res[k]["pass_p95_ms_median"] = round(st.median(a)) if a else None
    res[k]["temp_c_median"] = round(st.median(b), 1) if b else None
# ---- battery
bt = collections.defaultdict(lambda: collections.defaultdict(list))
for r in csv.DictReader(open(os.path.join(D, "battery.csv"))):
    t = float(r["t"])
    if 0 <= t - T0 < TO:
        bt[B(t)][r["robot"]].append(float(r["pct"]))
for k, d in bt.items():
    res[k]["battery_mean"] = {n: round(st.mean(v)) for n, v in d.items()}
for r in res:
    print(json.dumps(r))
if OUT:
    json.dump(res, open(OUT, "w"), indent=1)
