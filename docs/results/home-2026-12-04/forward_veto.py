#!/usr/bin/env python3
# Center's tip-over, 4 Dec: replays the Pi's keep-out check (freeroam_core.keepout_ok's arithmetic, constants imported
# from the repo) for the straight "forward" tilt-recovery try of every round, with the keep-outs alive at that moment
# (keepouts.csv). Says which keep-out refused it. The run's heading is not logged: the robot's own heading at the
# tilt (step.csv th_deg 3.2-3.9 deg) is used, and a sweep of -20..40 deg shows how much the answer depends on it.
# usage: python3 forward_veto.py REPO_DIR RUN_DIR
import sys, math, csv, collections
import numpy as np
sys.path.insert(0, sys.argv[1] + "/tools/fleet")
import freeroam_core as FC
import safety_rules as SR
D = sys.argv[2]
T0 = 1796382446.53
ko = list(csv.DictReader(open(D + "/keepouts.csv", newline="")))
rec = [r for r in csv.DictReader(open(D + "/recovery.csv", newline="")) if r["robot"] == "Center" and
       r["attempt"] == "forward" and 1950 < float(r["t"]) - T0 < 2210]
mv = {round(float(r["t"]), 1): r for r in csv.DictReader(open(D + "/moves.csv", newline="")) if r["robot"] == "Center"}
dis = [float(r["own_vs_cam_cm"]) for r in csv.DictReader(open(D + "/moves.csv", newline=""))
       if r["robot"] == "Center" and 1956 < float(r["t"]) - T0 < 2208 and r["own_vs_cam_cm"]]
print("rounds with a forward try listed:", len(rec), "; own pose against camera in the window: %.1f-%.1f cm" % (min(dis), max(dis)))

def alive(t):
    """keep-outs alive at Unix time t that are not Center's own 'tilted robot' disc (the only kind with an owner)."""
    live = {}
    for q in ko:
        tq = float(q["t"])
        if tq > t:
            continue
        key = (q["x"], q["y"], q["t"], q["src"])
        w = q["what"]
        if w.startswith("found") or w.startswith("hazard") or w.startswith("tilted robot kept") or w.startswith("new object"):
            live[key] = q
        elif w.startswith("confirmed"):
            pass
        else:                      # cleared by a camera track, faded, left its tilt spot
            live.pop(key, None)
    return [q for q in live.values() if q["src"] != "tilted robot"]
# keepouts.csv logs a removal with the keep-out's own (found) time, so a removal is applied as soon as the row
# appears in file order; rebuild in file order with a running clock instead
def alive_fileorder(t):
    live = {}
    clock = 0.0
    for q in ko:
        key = (q["x"], q["y"], q["t"], q["src"])
        w = q["what"]
        add = w.startswith("found") or w.startswith("hazard") or w.startswith("tilted robot kept") or w.startswith("new object")
        if add:
            clock = max(clock, float(q["t"]))
            if clock > t:
                break
            live[key] = q
        elif not w.startswith("confirmed"):
            live.pop(key, None)
    return [q for q in live.values() if q["src"] != "tilted robot"]

def check(p, h, L, m0, kos):
    ex, ey = p[0] + L * math.cos(math.radians(h)), p[1] + L * math.sin(math.radians(h))
    e0, e1 = FC.edge_dist((0, 0, 122, 122), *p), FC.edge_dist((0, 0, 122, 122), ex, ey)
    if e1 < e0 + 1.0 or e1 < FC.HALF + 1.0:
        return ["ends no further in"]
    tr = FC.Traj.move(0.2, p, h, 0.0, L, FC.BACK_V, m0=m0)
    bad = []
    for q in kos:
        d = np.hypot(tr.x - float(q["x"]), tr.y - float(q["y"])) - float(q["r"]) - tr.m - FC.HALF - FC.KEEP_GAP + FC.PLAN_M0
        if not ((d >= 0).all() or (d[-1] >= 0 and (d >= np.minimum(0.0, d[0] - 0.5)).all())):
            bad.append(q["src"])
    return bad
H = 3.9
out = collections.Counter(); by = collections.Counter(); firstfree = None
rows = []
for r in rec:
    t = float(r["t"]); n = int(r["n"]); sc = SR.recover_scale(n); L = 8.0 * sc
    p = (float(r["x"]), float(r["y"]))
    kos = alive_fileorder(t)
    bad = check(p, H, L, FC.PLAN_M0 + 3.0, kos)
    out["refused by a keep-out" if bad else "NOT explained by keep-outs"] += 1
    for b in set(bad): by[b] += 1
    rows.append((t - T0, n, L, len(kos), sorted(set(bad))))
print("heading %.1f deg, margin PLAN_M0 + 3.0 cm:" % H, dict(out)); print("which kinds refused (rounds):", dict(by))
for x in rows[:6] + rows[-3:]: print("  t %.1f round %d forward %.0f cm, %d keep-outs alive, refused by %s" % x)
print("sweep of the heading (rounds the keep-outs refuse, of %d):" % len(rec))
for h in (-20, -10, 0, 3.9, 10, 20, 30, 40):
    k = sum(1 for r in rec if check((float(r["x"]), float(r["y"])), h, 8.0 * SR.recover_scale(int(r["n"])), FC.PLAN_M0 + 3.0, alive_fileorder(float(r["t"]))))
    print("  heading %5.1f: %d" % (h, k))
if len(sys.argv) > 3:
    t = T0 + float(sys.argv[3])
    for q in alive_fileorder(t): print("   alive at %s: %s (%s, %s) r %s  found t %.1f" % (sys.argv[3], q["src"], q["x"], q["y"], q["r"], float(q["t"]) - T0))
