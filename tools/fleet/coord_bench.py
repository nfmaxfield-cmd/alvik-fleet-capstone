#!/usr/bin/env python3
"""Coord analysis bench (10 Dec): the coordination strategies (MIRLT_COORD, tools/fleet/coord.py) compared on the SAME
simulator: e29's Pi-loop bench (e29_pass_bench.make: the hard simulator with the measured realism profile, the camera's
real lag and sightings, edge physics, three robots, firmware 2026-12-10e29, every planner pass timed and scaled x31.35
to the Pi), plus a fixed set of injected faults to test hands-off rejoin. Simulator only: nothing here touches a robot,
a Pi or a camera.

Injected faults (each once a run, at a share of the run's length; on top of the profile's measured slips, bumps and
camera dropouts):
  objects   46 false camera "new objects" (wood grain, measured on the e29 home run) in the first 5 minutes
  slip      Left  at 25 %: wheels spin, body still, 4 s
  cam_loss  Right at 40 %: the camera does not see it for 20 s
  bump      Center at 55 %: pushed 8 cm (its wheels and own pose do not know)
  hand      Left  at 70 %: slid by a hand to the free spot furthest from the others and the edges, turned 90 deg
  restart   Right at 85 %: silent 10 s, queue lost, heading from a fresh gyro (anywhere)

Measures (truth, every 0.05 s step): moving = body speed > 0.3 cm/s; a stop = under that for 0.25 s or more (a shorter
dip is not counted); at-speed = body speed >= 80 % of what the running piece allows (min(10 cm/s accuracy cap, the
curve's limit)); longest moving stretch; body-to-edge distance (the nearest corner); on route (route strategies): the
middle within 5 cm of its route. Rejoin after a fault: from the fault's end to the start of the first 5 s window in
which the robot moves at least 80 % of the time (0 if it kept going); "hands" when that takes over 2 minutes.

    python3 tools/fleet/coord_bench.py run --coord train --seed 1 --minutes 20 --json out.json
    python3 tools/fleet/coord_bench.py run --coord train --set coord.INSET=20 ...

Version / changelog:
  coord-bench-2026-12-10a  first version (coord analysis).
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
VERSION = "coord-bench-2026-12-10a"
MOVE_CMS = 0.3          # the task's "moving" threshold (the e29 report's too)
STOP_MIN_S = 0.25       # chosen: a dip shorter than this is not a stop (one camera frame at 4 Hz). DOE: no
REJOIN_WIN_S = 5.0      # chosen: rejoined = the first 5 s window after the fault's end with the robot moving in at
REJOIN_SHARE = 0.8      # least 80 % of it (a robot that stops briefly between pieces still counts). DOE: no (a definition)
HANDS_S = 120.0         # chosen: not rejoined within 2 minutes = would have needed a hand. DOE: no (a definition)
ON_ROUTE_CM = 5.0       # chosen: on route = middle within 5 cm of the route line. DOE: no (a definition)
PI_FACTOR = 50.0        # the e29 home run's refit (docs/results/home-2026-12-10-e29: at x50 the bench predicts 52 %
                        # driving, the run drove 51 %); e29_pass_bench's 31.35 was main's code on 10 Dec morning. Measured
FALSE_OBJECTS = (46, 300.0, 1.5, 4.0)   # MEASURED (e29 home run): 46 false camera "new objects" (wood grain, 3-8 cm
                        # across) in the first ~5 minutes, all over the board; (count, over s, radius cm lo, hi)
FAULTS = (("slip", "Left", 0.25), ("cam_loss", "Right", 0.40), ("bump", "Center", 0.55), ("hand", "Left", 0.70),
          ("restart", "Right", 0.85))


def inject(s, T, faults=FAULTS):
    """Put the fault schedule into a hard-simulator run s of T seconds. Returns [(kind, robot, t_start, t_end)]."""
    out = []
    for kind, n, frac in faults:
        if n not in s.bots:
            continue
        t0 = frac * T
        if kind == "slip":
            s.slip.setdefault(n, []).append((t0, t0 + 4.0, 0.0))
            out.append((kind, n, t0, t0 + 4.0))
        elif kind == "cam_loss":
            s.gaps[n].append((t0, t0 + 20.0))
            out.append((kind, n, t0, t0 + 20.0))
        elif kind == "bump":
            a = 1.1
            s.bumps.setdefault(n, []).append([t0, 8.0 * math.cos(a), 8.0 * math.sin(a), False])
            out.append((kind, n, t0, t0))
        elif kind == "hand":
            s._hand_due = (n, t0)
            out.append((kind, n, t0, t0))
        elif kind == "restart":
            s.restart = dict(name=n, t=t0, dur=10.0, done=False)
            out.append((kind, n, t0, t0 + 10.0))
    return out


def body_edge(rect, x, y, th):
    c, s_ = math.cos(math.radians(th)), math.sin(math.radians(th))
    h = 4.75
    x0, y0, x1, y1 = rect
    m = 1e9
    for a, b in ((h, h), (-h, h), (-h, -h), (h, -h)):
        px, py = x + c * a - s_ * b, y + s_ * a + c * b
        m = min(m, px - x0, x1 - px, py - y0, y1 - py)
    return m


def false_objects(s, spec=FALSE_OBJECTS, seed=0):
    """The camera's false 'new objects' (wood grain): spec[0] keep-outs at random times in the first spec[1] s, at random
    spots on the board, through the controller's own on_obstacle (as the bridge's brick watch sends them)."""
    import random
    rng = random.Random(seed * 991 + 5)
    x0, y0, x1, y1 = s.board
    due = sorted((rng.uniform(5.0, spec[1]), rng.uniform(x0 + 5, x1 - 5), rng.uniform(y0 + 5, y1 - 5),
                  rng.uniform(spec[2], spec[3])) for _ in range(int(spec[0])))
    return due


class Recorder:
    def __init__(self, s):
        self.s = s
        self.prev = {}
        self.series = {n: [] for n in s.names}     # (moving, at_speed, edge_body, route_err or -1)
        import freeroam_core as FC
        self.FC = FC

    def step(self):
        s, FC = self.s, self.FC
        dt = 0.05
        cz = s.ctrl.__dict__.get("coord")
        fo = getattr(s, "_fobj", None)
        while fo and fo[0][0] <= s.t:
            t_, x_, y_, r_ = fo.pop(0)
            s.ctrl.on_obstacle(dict(x=x_, y=y_, r=r_, src="camera: new object (sim: wood grain)"))
        hd = getattr(s, "_hand_due", None)
        if hd and s.t >= hd[1]:
            s._hand_due = None
            self.hand(hd[0])
        for n, b in s.bots.items():
            p = self.prev.get(n)
            self.prev[n] = (b.x, b.y)
            if p is None:
                continue
            d = math.hypot(b.x - p[0], b.y - p[1])
            v = d / dt if d < 3.0 else 0.0              # a hand jump is not driving
            mv = v > MOVE_CMS and not b.dead and not getattr(b, "mute", False)
            allow = FC.V_ACC_CMS
            if b.cur and b.cur.get("type") == "R":
                allow = min(allow, FC.v_cap(b.cur["k"]))
            ats = mv and v >= 0.8 * allow
            eb = body_edge(s.board, b.x, b.y, b.th)
            re = -1.0
            if cz is not None and n in cz.routes:
                re = cz.routes[n].project(b.x, b.y)[3]
            self.series[n].append((mv, ats, round(eb, 2), round(re, 2)))

    def hand(self, n):
        """A person slides n to the free spot furthest from the others and the edges, turned 90 deg."""
        s = self.s
        b = s.bots[n]
        x0, y0, x1, y1 = s.board
        best = None
        for gx in range(30, 95, 8):
            for gy in range(30, 95, 8):
                dmin = min([math.hypot(gx - o.x, gy - o.y) for o in s.bots.values() if o is not b] or [99])
                if math.hypot(gx - b.x, gy - b.y) < 25:
                    continue
                sc = min(dmin, 50) + 0.3 * min(gx - x0, x1 - gx, gy - y0, y1 - gy)
                if best is None or sc > best[0]:
                    best = (sc, gx, gy)
        s.hand.append((n, s.t + 0.06, float(best[1]), float(best[2]), (b.th + 90.0) % 360.0, "slide"))


def rle(flags):
    """[(value, count)] runs of a list of booleans (the moving series, 0.05 s a sample)."""
    out = []
    for f in flags:
        f = int(bool(f))
        if out and out[-1][0] == f:
            out[-1][1] += 1
        else:
            out.append([f, 1])
    return out


def analyse(series, faults, T, dt=0.05):
    rob = {}
    for n, ser in series.items():
        N = len(ser)
        if not N:
            continue
        mv = [q[0] for q in ser]
        # stops: runs of not-moving >= STOP_MIN_S
        stops, longest, cur, still = 0, 0.0, 0.0, 0
        for m in mv:
            if m:
                if still and still * dt >= STOP_MIN_S:
                    stops += 1
                    cur = 0.0
                still = 0
                cur += dt
                longest = max(longest, cur)
            else:
                still += 1
                if still * dt >= STOP_MIN_S:
                    cur = 0.0
        eb = sorted(q[2] for q in ser)
        re = [q[3] for q in ser if q[3] >= 0]
        rob[n] = dict(moving_pct=round(100.0 * sum(mv) / N, 1), at_speed_pct=round(100.0 * sum(q[1] for q in ser) / N, 1),
                      longest_s=round(longest, 1), stops=stops, stops_per_h=round(stops / (N * dt / 3600.0), 1),
                      edge_body_min=eb[0], edge_body_p1=eb[int(0.01 * (N - 1))],
                      on_route_pct=(round(100.0 * sum(1 for e in re if e <= ON_ROUTE_CM) / len(re), 1) if re else None),
                      route_err_p50=(round(sorted(re)[len(re) // 2], 1) if re else None),
                      route_err_p99=(round(sorted(re)[int(0.99 * (len(re) - 1))], 1) if re else None))
    rj = []
    k_win = int(REJOIN_WIN_S / dt)
    for kind, n, t0, t1 in faults:
        ser = series.get(n) or []
        i0 = int(t1 / dt)
        res = None
        if len(ser) > i0:
            mv = np.array([q[0] for q in ser[i0:]], dtype=float)
            if len(mv) >= k_win:
                c = np.convolve(mv, np.ones(k_win), "valid") / k_win      # moving share of each window from i
                ok = np.nonzero(c >= REJOIN_SHARE)[0]
                if len(ok):
                    res = round(float(ok[0]) * dt, 1)
        rr = None
        for i in range(i0, len(ser)):
            if 0 <= ser[i][3] <= ON_ROUTE_CM:
                rr = round((i - i0) * dt, 1)
                break
        hands = res is None or res > HANDS_S
        rj.append(dict(fault=kind, robot=n, t=round(t0, 1), rejoin_s=res, route_s=rr, hands=hands))
    return rob, rj


def run(coord, seed, minutes, factor=None, sets=(), faults=True, env=None, fobj=True):
    os.environ["MIRLT_COORD"] = coord
    for k, v in (env or {}).items():
        os.environ[k] = v
    import e29_pass_bench as PB
    s = PB.make(seed, minutes, factor or PI_FACTOR, fw="2026-12-10e29", sets=sets)
    T = minutes * 60.0
    fl = inject(s, T) if faults else []
    s._fobj = false_objects(s, seed=seed) if fobj else []
    rec = Recorder(s)
    t0 = s.truth

    def truth():
        t0()
        rec.step()
    s.truth = truth
    w0 = time.time()
    s.run()
    out = PB.stats(s)
    rob, rj = analyse(rec.series, fl, T)
    c = s.ctrl
    sm = s.summary()
    n_ = len(rob) or 1
    out.update(coord=coord, sets=list(sets), env=dict(env or {}), false_objects=bool(fobj),
               camera_objects=c.counts.get("camera_objects", 0), camera_objects_ignored=c.counts.get("camera_objects_ignored", 0),
               keepouts_end=len(c.keepouts), wall_s=round(time.time() - w0, 1), bench=VERSION,
               moving_pct=round(sum(v["moving_pct"] for v in rob.values()) / n_, 1),
               at_speed_pct=round(sum(v["at_speed_pct"] for v in rob.values()) / n_, 1),
               longest_s=max(v["longest_s"] for v in rob.values()),
               longest_min_robot_s=min(v["longest_s"] for v in rob.values()),
               my_stops_per_robot_h=round(sum(v["stops_per_h"] for v in rob.values()) / n_, 1),
               hard_stops=sm["trophy_breaks"], edge_min_body_cm=sm["edge_min_body_cm"],
               edge_body_p1=min(v["edge_body_p1"] for v in rob.values()),
               robots=rob, rejoin=rj, moving_rle={n: rle([q[0] for q in v]) for n, v in rec.series.items()},
               edge_hist={n: np.histogram([q[2] for q in v], bins=np.arange(-10, 62, 2))[0].tolist()
                          for n, v in rec.series.items()}, coord_pieces=c.counts.get("coord_pieces", 0),
               coord_miss=c.counts.get("coord_miss", 0), pieces=c.counts.get("pieces", 0),
               fallbacks=sm["fallbacks"], break_why=sm["break_why"], min_gap_cm=sm["min_gap_cm"],
               on_route_pct=(round(sum(v["on_route_pct"] for v in rob.values() if v["on_route_pct"] is not None) / n_, 1)
                             if any(v["on_route_pct"] is not None for v in rob.values()) else None),
               route_err_p99=max([v["route_err_p99"] for v in rob.values() if v["route_err_p99"] is not None],
                                 default=None))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=("run",))
    ap.add_argument("--coord", default="menu")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--minutes", type=float, default=20.0)
    ap.add_argument("--factor", type=float, default=None)
    ap.add_argument("--set", nargs="*", default=[])
    ap.add_argument("--env", nargs="*", default=[])
    ap.add_argument("--no-faults", action="store_true")
    ap.add_argument("--no-false-objects", action="store_true")
    ap.add_argument("--json", default=None)
    a = ap.parse_args(argv)
    out = run(a.coord, a.seed, a.minutes, a.factor, a.set, not a.no_faults, dict(e.split("=", 1) for e in a.env),
              not a.no_false_objects)
    short = {k: out[k] for k in ("coord", "seed", "moving_pct", "at_speed_pct", "longest_s", "my_stops_per_robot_h",
                                 "hard_stops", "falls", "edge_min_body_cm", "pass_med_s", "pass_p95_s", "coord_pieces",
                                 "coord_miss", "on_route_pct", "wall_s")}
    short["rejoin"] = [(q["fault"], q["rejoin_s"]) for q in out["rejoin"]]
    print(json.dumps(short), flush=True)
    if a.json:
        with open(a.json, "w") as f:
            json.dump(out, f, indent=1, default=str)
    return 0


if __name__ == "__main__":
    sys.exit(main())
