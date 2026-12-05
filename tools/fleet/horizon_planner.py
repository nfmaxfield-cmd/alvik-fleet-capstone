#!/usr/bin/env python3
"""e26 receding-horizon planner (step 4 of docs/build-plans/e26-plan.md): the planning audit's prototype
(docs/audits/e26-planning/proto_horizon.py) made the fleet's standalone executor and its simulator. The free roam's
controller takes the same rules in place (freeroam_core: MIRLT_PLANNER=horizon, MIRLT_SPEED_RULE, MIRLT_PLAN_ORDER,
MIRLT_CREEP_RESERVED); this module is the School Visit executor (MIRLT_VISIT_EXEC=horizon: built and simulated here,
NOT yet wired into run_plan, so off) and the planning gates' simulator (P2, P3, P6, P8, P10 and the Pi-stall test).

Receding-horizon, prioritized space-time planning for 2-3 robots, so the cost and the behaviour can be measured offline:
  - every robot owns a COMMITTED trajectory (samples every DT s: x, y, heading, speed) that always ends in a safe stop;
    the stop spot is reserved from then on (a robot that hears nothing more stops there, inside every margin);
  - a robot whose committed time ahead falls under HORIZON_S is extended at its tip: a beam search over continuous-
    curvature pieces (curvature changes by at most DK_MAX per piece: a stand-in for clothoid joins), speed per piece
    from the edge-clearance rule below, scored by progress to its goal and by speed;
  - every candidate is checked against (a) the edges: centre >= HALF + e99 + margin + its stopping distance at that
    speed, and (b) every other robot's reserved samples AT THE SAME TIME (space-time: paths may cross, never at once):
    centre distance >= 2 HALF + GAP + e_a + e_b;
  - order: lost / held robots first (they are the least able to dodge), then the robot with the least time committed;
  - a robot that finds nothing keeps its reserved stop and tries again next cycle at lower speeds and shorter pieces
    (never-still is the controller's creep on top; here it is counted as standing).
Goals: "roam" (free roam: the least-visited reachable cell, re-drawn on arrival) or "visit" (school Visit points:
the site's point list in order, a DWELL_S stop at each, reserved).

    python3 -I proto_horizon.py --mode roam --robots 3 --minutes 20 --seed 1
    python3 -I proto_horizon.py --mode visit --robots 2 --minutes 20 --seed 1 --points PATH/school-conference-points.csv

Prints one JSON line: CPU per extension and per cycle (this machine; the report scales to the Pi), driving share,
speed, closest approach, conflicts (must be 0), edge clearance.

Changelog:
  proto-horizon-2026-12-05a  first version (e26 planning audit).
  horizon-planner-2026-12-05e26  (e26 build) the separation is checked between samples too (the audit's sweep: closest
      centres 26.7 against 26.9 cm from sampling every 0.1 s); the accuracy speed cap V_ACC (a DOE); the site margin
      derived from the tracker's 99.9 % bound (--site-margin derived: school); a point inside the margin approached to
      the nearest allowed spot (--inside nearest, Nick's open question) or skipped and retried (default, as before);
      --stall T0,S: the planner silent S seconds from T0 (every robot runs out its committed path to its reserved stop);
      re-plan time measured per cycle (P6).
"""
import argparse
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import csv
import heapq
import json
import math
import random
import time

import numpy as np

VERSION = "horizon-planner-2026-12-05e26"
DT = 0.1                   # reservation sample step, s
HALF = 6.72                # half diagonal of the 9.5 cm body (as freeroam_core.HALF)
GAP = 4.0                  # as freeroam_core.PLAN_GAP (chosen there)
WHEEL_TOP = 12.3           # as freeroam_core.WHEEL_TOP
HALF_TRACK = 4.45
A_BRAKE = 20.0             # cm/s^2: the firmware's drive_accel (fastsim's model); measured stop distance replaces it
T_REACT = 0.05             # s: the robot's own loop + a step change (chosen for the prototype)
K_SET = (-1 / 12.0, -1 / 25.0, -1 / 50.0, 0.0, 1 / 50.0, 1 / 25.0, 1 / 12.0)   # the menu's curvatures (1/cm)
L_SET = (12.0, 24.0)       # piece lengths, cm (chosen for the prototype)
DK_MAX = 1 / 20.0          # largest curvature change between pieces (chosen: continuous-curvature stand-in)
SPEED_SCALES = (1.0, 0.6, 0.35)
TURN_DPS = 90.0            # turn on the spot from a stand (the robots do up to 92 deg/s)
HORIZON_S = 3.0            # committed time kept ahead of every robot (chosen; > watchdog 1.5 s + one slow pass)
CYCLE_S = 0.25             # how often the planner looks (chosen)
DWELL_S = 0.5              # visit: (e26, Nick 5 Dec: the only deliberate stops are brief ones to mark arrival) CHOSEN;
                           # DOE: no (the camera's arrival check needs ~2 pictures; was 2 s)
ARRIVE_CM = 4.0            # visit: no more pieces once the tip is this close; it stops on its reserved tail (chosen)
MAKE_ROOM_N = 8            # cycles blocked before a side goal (2 s; chosen for the prototype)
V_ACC = 10.0               # (e26) the accuracy speed cap (freeroam_core.V_ACC_CMS): CHOSEN, DOE yes
K99, K999 = 3.035, 3.717   # 2-D radial 99 % and 99.9 % of a round normal error, in sigmas (sqrt(-2 ln p)): not chosen


def v_cap(k):
    return min(V_ACC, WHEEL_TOP / (1.0 + HALF_TRACK * abs(k)))


def stop_cm(v):
    return v * T_REACT + v * v / (2 * A_BRAKE)


class World:
    def __init__(self, W, H, margin, e99, e99_blind=None):
        self.W, self.H, self.margin, self.e99 = W, H, margin, e99

    def edge(self, x, y):
        return np.minimum(np.minimum(x, self.W - x), np.minimum(y, self.H - y))

    def v_edge(self, d):
        """Fastest speed whose stop still keeps the centre HALF + e99 + margin inside: solve stop_cm(v) <= room."""
        room = d - HALF - self.e99 - self.margin
        if room <= 0:
            return 0.0
        a, b, c = 1 / (2 * A_BRAKE), T_REACT, -room
        return (-b + math.sqrt(b * b - 4 * a * c)) / (2 * a)


def piece(x, y, h, k, L, v0, v1, t0):
    """Samples of one constant-curvature piece driven from speed v0 toward v1 (accel limited), every DT s."""
    xs, ys, hs, vs, ts = [], [], [], [], []
    s, v, t = 0.0, v0, t0
    while s < L - 1e-6:
        dv = v1 - v
        v = v + max(-A_BRAKE * DT, min(A_BRAKE * DT, dv))
        v = max(v, 0.5)
        ds = min(v * DT, L - s)
        if abs(k) < 1e-9:
            x, y = x + ds * math.cos(h), y + ds * math.sin(h)
        else:
            h2 = h + k * ds
            x += (math.sin(h2) - math.sin(h)) / k
            y -= (math.cos(h2) - math.cos(h)) / k
            h = h2
        s += ds
        t += DT
        xs.append(x); ys.append(y); hs.append(h); vs.append(v); ts.append(t)
    return xs, ys, hs, vs, ts


def brake_tail(x, y, h, k, v, t0):
    """The stop at the end of the committed trajectory, along its last curvature."""
    xs, ys, hs, vs, ts = [], [], [], [], []
    t = t0
    while v > 0.05:
        v = max(0.0, v - A_BRAKE * DT)
        ds = v * DT
        if abs(k) < 1e-9:
            x, y = x + ds * math.cos(h), y + ds * math.sin(h)
        else:
            h2 = h + k * ds
            x += (math.sin(h2) - math.sin(h)) / k
            y -= (math.cos(h2) - math.cos(h)) / k
            h = h2
        t += DT
        xs.append(x); ys.append(y); hs.append(h); vs.append(v); ts.append(t)
    return xs, ys, hs, vs, ts


class Robot:
    def __init__(self, name, x, y, h, e99):
        self.name, self.e99 = name, e99
        # committed samples (t, x, y, h, v, k): row 0 = now
        self.T = np.array([0.0]); self.X = np.array([x]); self.Y = np.array([y])
        self.Hh = np.array([h]); self.V = np.array([0.0]); self.K = np.array([0.0])
        self.goal = None
        self.dwell_until = -1.0
        self.held = False
        self.visit_i = 0
        self.side_goal = None
        self.fails = 0
        self.arriving = False

    def tip(self):
        """The last DRIVING sample (before the brake tail): extensions start there."""
        i = int(self.drive_end)
        return self.T[i], self.X[i], self.Y[i], self.Hh[i], self.V[i], self.K[i], i

    def stop_spot(self):
        return self.X[-1], self.Y[-1], self.T[-1]


def others_at(rs, me, ts):
    """Every other robot's reserved centre at times ts (beyond its committed end: its stop spot, standing)."""
    out = []
    for o in rs:
        if o is me:
            continue
        ox = np.interp(ts, o.T, o.X, right=o.X[-1])
        oy = np.interp(ts, o.T, o.Y, right=o.Y[-1])
        out.append((ox, oy, o.e99))
    return out


def feasible(world, rs, me, xs, ys, ts, vs):
    xs, ys, ts, vs = np.asarray(xs), np.asarray(ys), np.asarray(ts), np.asarray(vs)
    d = world.edge(xs, ys)
    need = HALF + world.e99 + world.margin + np.array([stop_cm(v) for v in vs]) * 0.0   # stop checked by v_edge
    if (d < HALF + world.e99 + world.margin).any():
        return False
    for ox, oy, oe in others_at(rs, me, ts):
        sep = 2 * HALF + GAP + me.e99 + oe
        if ((xs - ox) ** 2 + (ys - oy) ** 2 < sep * sep).any():
            return False
        if len(xs) > 1:   # (e26) between samples: the midpoints of both (closest approach inside a 0.1 s step)
            mx, my = 0.5 * (xs[1:] + xs[:-1]), 0.5 * (ys[1:] + ys[:-1])
            omx, omy = 0.5 * (ox[1:] + ox[:-1]), 0.5 * (oy[1:] + oy[:-1])
            if ((mx - omx) ** 2 + (my - omy) ** 2 < sep * sep).any():
                return False
    return True


def stop_clear(rs, me, sx, sy, te):
    for o in rs:
        if o is me:
            continue
        m = o.T >= te
        xs = np.r_[o.X[m], o.X[-1]]
        ys = np.r_[o.Y[m], o.Y[-1]]
        sep = 2 * HALF + GAP + me.e99 + o.e99
        if ((xs - sx) ** 2 + (ys - sy) ** 2 < sep * sep).any():
            return False
    return True


def extend(world, rs, me, goal, stats, beam=6):
    """One extension at the tip: depth-2 beam over pieces, then the brake tail; returns True if committed."""
    t0, x0, y0, h0, v0, k0, i0 = me.tip()
    best = None
    cpu0 = time.process_time()
    nchk = 0
    standing = v0 < 0.6
    # from a stand the robot may first turn on the spot (its body circle covers every heading: no new ground), at
    # TURN_DPS; while rolling, the curvature may change by at most DK_MAX a piece (continuous-curvature stand-in)
    turns = (0.0, 45.0, -45.0, 90.0, -90.0, 135.0, -135.0, 180.0) if standing else (0.0,)
    for sc in SPEED_SCALES:
        cands = []
        for dth in turns:
            ht = h0 + math.radians(dth)
            nt = int(round(abs(dth) / TURN_DPS / DT))
            tt = [t0 + DT * (j + 1) for j in range(nt)]
            tx, ty, th_, tv = [x0] * nt, [y0] * nt, [ht] * nt, [0.0] * nt
            ts0 = t0 + DT * nt
            for k1 in K_SET:
                if not standing and abs(k1 - k0) > DK_MAX + 1e-9:
                    continue
                for L1 in L_SET:
                    v1 = min(v_cap(k1), world.v_edge(float(world.edge(np.array([x0]), np.array([y0]))[0]))) * sc
                    if getattr(me, "stop_at_goal", False):     # visit: slow down so its planned stop is the point
                        v1 = min(v1, max(1.0, math.sqrt(2 * A_BRAKE * max(0.0, math.hypot(goal[0] - x0, goal[1] - y0) - L1))))
                    if v1 < 1.0:
                        continue
                    p1 = piece(x0, y0, ht, k1, L1, v0, v1, ts0)
                    # speed along the piece capped by the edge at every sample
                    ve = min(world.v_edge(float(d)) for d in world.edge(np.array(p1[0]), np.array(p1[1])))
                    if ve * sc < 1.0:
                        continue
                    if ve * sc < v1:
                        p1 = piece(x0, y0, ht, k1, L1, v0, ve * sc, ts0)
                    if nt:
                        p1 = (tx + p1[0], ty + p1[1], th_ + p1[2], tv + p1[3], tt + p1[4])
                    nchk += 1
                    if not feasible(world, rs, me, *(p1[0], p1[1], p1[4], p1[3])):
                        continue
                    gx, gy = goal
                    dist = math.hypot(gx - p1[0][-1], gy - p1[1][-1])
                    cands.append((dist - 0.5 * (p1[3][-1]) + 0.02 * abs(dth), k1, L1, p1))
        cands.sort(key=lambda q: q[0])
        for _, k1, L1, p1 in cands[:beam]:
            x1, y1, h1, v1e, t1 = p1[0][-1], p1[1][-1], p1[2][-1], p1[3][-1], p1[4][-1]
            tail = brake_tail(x1, y1, h1, k1, v1e, t1)
            nchk += 1
            if tail[0] and not feasible(world, rs, me, tail[0], tail[1], tail[4], tail[3]):
                continue
            # the stop spot is reserved from then on: it must stay clear of every other robot's reserved samples after
            # it (their later driving and their own stop spots)
            sx, sy = (tail[0][-1], tail[1][-1]) if tail[0] else (x1, y1)
            te = tail[4][-1] if tail[0] else t1
            if not stop_clear(rs, me, sx, sy, te):
                continue
            score = math.hypot(goal[0] - x1, goal[1] - y1) - 0.5 * v1e
            if best is None or score < best[0]:
                best = (score, k1, p1, tail)
        if best is not None:
            break
    stats["ext_cpu"].append(time.process_time() - cpu0)
    stats["checks"].append(nchk)
    if best is None:
        stats["ext_fail"] += 1
        return False
    _, k1, p1, tail = best
    keep = int(me.drive_end) + 1
    T = np.r_[me.T[:keep], p1[4], tail[4]]; X = np.r_[me.X[:keep], p1[0], tail[0]]
    Y = np.r_[me.Y[:keep], p1[1], tail[1]]; Hh = np.r_[me.Hh[:keep], p1[2], tail[2]]
    V = np.r_[me.V[:keep], p1[3], tail[3]]; K = np.r_[me.K[:keep], [k1] * len(p1[0]), [k1] * len(tail[0])]
    me.T, me.X, me.Y, me.Hh, me.V, me.K = T, X, Y, Hh, V, K
    me.drive_end = keep + len(p1[0]) - 1
    return True


def advance(me, t):
    """The robot moves along its committed samples to time t (perfect following; the tracking error is inside e99)."""
    i = int(np.searchsorted(me.T, t, side="right")) - 1
    i = max(0, min(i, len(me.T) - 1))
    if i > 0:
        me.T, me.X, me.Y, me.Hh, me.V, me.K = me.T[i:], me.X[i:], me.Y[i:], me.Hh[i:], me.V[i:], me.K[i:]
        me.drive_end = max(0, me.drive_end - i)
    if me.T[-1] < t:          # standing at its stop spot
        me.T = np.array([t]); me.X = me.X[-1:]; me.Y = me.Y[-1:]; me.Hh = me.Hh[-1:]; me.V = np.array([0.0])
        me.K = np.array([0.0]); me.drive_end = 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", default="roam", choices=("roam", "visit"))
    ap.add_argument("--robots", type=int, default=3)
    ap.add_argument("--minutes", type=float, default=20.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--e99", type=float, default=4.75, help="the tracker's 99%% bound while seen (cm)")
    ap.add_argument("--margin", type=float, default=0.0, help="the site's extra edge margin (school > home)")
    ap.add_argument("--points", default="")
    ap.add_argument("--board", default="", help="W,H cm (default home 122.24,121.92; visit: school 396,168)")
    ap.add_argument("--site-margin", default="0", help="cm, or 'derived': the tracker's 99.9 %% bound less its 99 %%")
    ap.add_argument("--inside", default="nearest", choices=("skip", "nearest"))   # (Nick 5 Dec: nearest, counted)
    ap.add_argument("--risk", type=float, default=0.001, help="accepted fall risk per edge move (derived margin)")
    ap.add_argument("--stall", default="", help="T0,S: the planner silent for S s from T0 (s)")
    ap.add_argument("--json-out", default="")
    a = ap.parse_args()
    if a.site_margin == "derived":
        import tracker_service as TSV_
        a.margin = max(0.0, TSV_.edge_margin_cm(a.risk, V_ACC) - HALF - a.e99)   # (e26, Nick's answer 1)
    elif float(a.site_margin) > 0:
        a.margin = float(a.site_margin)
    stall = tuple(float(v) for v in a.stall.split(",")) if a.stall else None
    rng = random.Random(a.seed)
    if a.board:
        W, H = (float(v) for v in a.board.split(","))
    else:
        W, H = (396.24, 167.64) if a.mode == "visit" else (122.24, 121.92)
    world = World(W, H, a.margin, a.e99)
    pts = []
    if a.mode == "visit":
        for r in csv.DictReader(open(a.points)):
            pts.append((float(r["x_cm"]), float(r["y_cm"])))
    rs = []
    while len(rs) < a.robots:
        x, y = rng.uniform(30, W - 30), rng.uniform(30, H - 30)
        if all(math.hypot(x - o.X[0], y - o.Y[0]) > 40 for o in rs):
            r = Robot("R%d" % len(rs), x, y, rng.uniform(-math.pi, math.pi), a.e99)
            r.drive_end = 0
            rs.append(r)
    if a.mode == "visit":       # each robot its own half of the list (as the school's table share), in order
        for k, r in enumerate(rs):
            r.plist = pts[k::len(rs)]
    cell = 10.0
    visits = np.zeros((int(W // cell) + 1, int(H // cell) + 1))

    def new_goal(r):
        if a.mode == "visit":
            for _ in range(len(r.plist) + 1):
                if r.visit_i >= len(r.plist):
                    r.visit_i = 0
                g = r.plist[r.visit_i]
                need = HALF + world.e99 + world.margin
                if float(world.edge(np.array([g[0]]), np.array([g[1]]))[0]) >= need:
                    return g
                if a.inside == "nearest":     # the nearest allowed spot (credited only if Jay-Sun agrees)
                    stats["moved_points"] = stats.get("moved_points", 0) + 1
                    q_ = (min(W - need, max(need, g[0])), min(H - need, max(need, g[1])))
                    stats.setdefault("moved_log", []).append((r.name, g, q_, round(math.dist(g, q_), 2)))
                    return (min(W - need, max(need, g[0])), min(H - need, max(need, g[1])))
                stats["refused_points"] = stats.get("refused_points", 0) + 1     # inside the edge rule: said, skipped
                r.visit_i += 1
            return r.plist[0]
        best, bv = None, None
        for _ in range(30):
            gx, gy = rng.uniform(HALF + 8, W - HALF - 8), rng.uniform(HALF + 8, H - HALF - 8)
            v = visits[int(gx // cell), int(gy // cell)] + 0.01 * rng.random()
            if bv is None or v < bv:
                best, bv = (gx, gy), v
        return best

    stats = dict(ext_cpu=[], checks=[], ext_fail=0, cycle_cpu=[], reached=0)
    for r in rs:
        r.goal = new_goal(r)
    t, tend = 0.0, a.minutes * 60.0
    min_cc, min_edge, conflicts = 1e9, 1e9, 0
    drive_t = {r.name: 0.0 for r in rs}
    dist_t = {r.name: 0.0 for r in rs}
    step = 0
    while t < tend:
        # planning cycle
        c0 = time.process_time()
        order = sorted(rs, key=lambda r: (not r.held, r.T[int(r.drive_end)] - t))
        if stall and stall[0] <= t < stall[0] + stall[1]:
            order = []                  # (e26) the planner is silent: every robot runs out what is committed
            stats["stall_cycles"] = stats.get("stall_cycles", 0) + 1
        for r in order:
            if t < r.dwell_until:
                continue
            if a.mode == "visit" and getattr(r, "arriving", False):
                if r.V[0] < 0.05 and len(r.T) == 1:
                    stats["reached"] += 1
                    stats.setdefault("stop_err", []).append(math.hypot(r.goal[0] - r.X[0], r.goal[1] - r.Y[0]))
                    r.arriving = False
                    r.visit_i += 1
                    r.dwell_until = t + DWELL_S
                    r.goal = new_goal(r)
                continue
            if a.mode == "visit":
                tt_, tx_, ty_ = r.tip()[:3]
                if math.hypot(r.goal[0] - tx_, r.goal[1] - ty_) < ARRIVE_CM:
                    r.arriving = True          # no more pieces: it stops on its reserved tail, at the point
                    continue
            if getattr(r, "fails", 0) > MAKE_ROOM_N and getattr(r, "side_goal", None) is None:
                # blocked for MAKE_ROOM_N cycles: a side goal nearby (the make-room rung), then back to its goal
                r.side_goal = (min(W - 20, max(20, r.X[0] + rng.uniform(-40, 40))), min(H - 20, max(20, r.Y[0] + rng.uniform(-40, 40))))
                stats["side_steps"] = stats.get("side_steps", 0) + 1
            g_ = r.side_goal or r.goal
            r.stop_at_goal = a.mode == "visit" and r.side_goal is None
            if r.T[int(r.drive_end)] - t < HORIZON_S:
                ok_ = True
                for _ in range(4):       # fill the horizon (at most 4 pieces a cycle)
                    if r.T[int(r.drive_end)] - t >= HORIZON_S:
                        break
                    ok_ = extend(world, rs, r, g_, stats)
                    if not ok_:
                        break
                r.fails = 0 if ok_ else getattr(r, "fails", 0) + 1
            if r.side_goal and math.hypot(r.side_goal[0] - r.X[0], r.side_goal[1] - r.Y[0]) < 8.0:
                r.side_goal = None
        stats["cycle_cpu"].append(time.process_time() - c0)
        # move for one cycle, measure
        for sub in range(int(round(CYCLE_S / DT))):
            t += DT
            for r in rs:
                x0, y0 = r.X[0], r.Y[0]
                advance(r, t)
                d = math.hypot(r.X[0] - x0, r.Y[0] - y0)
                if d > 0.05:
                    drive_t[r.name] += DT
                    dist_t[r.name] += d
                visits[min(visits.shape[0] - 1, max(0, int(r.X[0] // cell))), min(visits.shape[1] - 1, max(0, int(r.Y[0] // cell)))] += DT
                min_edge = min(min_edge, float(world.edge(np.array([r.X[0]]), np.array([r.Y[0]]))[0]))
                if a.mode == "roam" and math.hypot(r.goal[0] - r.X[0], r.goal[1] - r.Y[0]) < 8.0:
                    stats["reached"] += 1
                    r.goal = new_goal(r)
            for i in range(len(rs)):
                for j in range(i + 1, len(rs)):
                    cc = math.hypot(rs[i].X[0] - rs[j].X[0], rs[i].Y[0] - rs[j].Y[0])
                    min_cc = min(min_cc, cc)
                    if cc < 2 * HALF:      # the circles round the bodies overlap: counted as a conflict
                        conflicts += 1
        step += 1
    ec = sorted(stats["ext_cpu"]); cc = sorted(stats["cycle_cpu"])
    n = len(ec)
    tot_cpu = sum(cc)
    se = sorted(stats.get("stop_err") or [0.0])
    out = (dict(
        version=VERSION, mode=a.mode, robots=a.robots, minutes=a.minutes, seed=a.seed, e99=a.e99, margin=a.margin,
        extensions=n, ext_failed=stats["ext_fail"], checks_median=int(np.median(stats["checks"])) if n else 0,
        ext_cpu_ms_median=round(1000 * ec[n // 2], 2), ext_cpu_ms_p95=round(1000 * ec[int(.95 * n)], 2),
        ext_cpu_ms_max=round(1000 * ec[-1], 2),
        cycle_cpu_ms_median=round(1000 * cc[len(cc) // 2], 2), cycle_cpu_ms_p95=round(1000 * cc[int(.95 * len(cc))], 2),
        cycle_cpu_ms_max=round(1000 * cc[-1], 2),
        cpu_share_of_one_core=round(tot_cpu / (a.minutes * 60.0), 4),
        driving_share=round(sum(drive_t.values()) / (len(rs) * a.minutes * 60.0), 3),
        mean_speed_cms=round(sum(dist_t.values()) / (len(rs) * a.minutes * 60.0), 2),
        speed_when_driving_cms=round(sum(dist_t.values()) / max(1e-9, sum(drive_t.values())), 2),
        goals_reached=stats["reached"], refused_points=stats.get("refused_points", 0), side_steps=stats.get("side_steps", 0),
        stop_err_cm_median=round(float(np.median(stats["stop_err"])), 2) if stats.get("stop_err") else None, closest_centres_cm=round(min_cc, 2), conflicts=conflicts,
        min_edge_centre_cm=round(min_edge, 2), margin_cm=round(world.margin, 2), inside=a.inside,
        moved_points=stats.get("moved_points", 0), moved_log=stats.get("moved_log", [])[:20], stall=a.stall, stall_cycles=stats.get("stall_cycles", 0),
        cycle_cpu_ms_p99=round(1000 * cc[int(.99 * (len(cc) - 1))], 2),
        stop_err_cm_p99=round(se[int(.99 * (len(se) - 1))], 2)))
    print(json.dumps(out), flush=True)
    if a.json_out:
        with open(a.json_out, "w") as f:
            json.dump(out, f)


if __name__ == "__main__":
    main()
