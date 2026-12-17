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
  coord-bench-2026-12-14e34  (e34, the new 8 x 8 ft table) --site NAME: the site's typed table and its first --robots
                           robots (table8: 244 x 244 cm, six robots; the home faults on Left / Right / Center, each
                           extra robot a slip, a camera loss and a bump shifted by 3 % of the run per robot), the site's
                           edge policy; halts counted by their reason (halt_why, halts, offplan_halts), the off-plan
                           steering counts (offplan_steered, offplan_handover).
  coord-bench-2026-12-12e33  (e33, the 4-hour run of 11 Dec 19:05) --robots 1 (Right alone) or 3; --case hdc@FRAC: the
                           67.6 min heading-check deadlock replayed (an off-plan heading re-set, then a dropped piece's
                           "started" as soon as the check's crawl is sent; up to 3 times, 2 min apart); --tight R: the
                           firmware's path follower tightens tight pieces to a near pivot (inner wheel commanded under
                           4 rpm, reads 0, 1.0-1.5 s; R per robot-minute); --e33-cases: both (the 215.7 min clock trap is
                           replayed on the real logs instead: docs/results/e33/clock_trap_replay.py). Measures: roam_gap_max_s
                           (the longest time without a roaming piece, per robot, open at the end too), roam_n_s, roam_alarms,
                           stall_calls_pi_single (Pi single-wheel stall calls), slip_calls, offplan, neg_delay_applied.
  coord-bench-2026-12-11e32  (e32, 11 Dec: wheels failing after long stalls) the pass timed by the MODELLED cost by default
                           (--timing model, e29_pass_bench.MODEL_COST_MS: the same seed gives the same run on any machine;
                           --timing cpu: this machine's CPU x PI_FACTOR as before); --fw: the robots' firmware (default
                           2026-12-10e29; 2026-12-11e32 has the stall cut); --wheel-jam NAME@FRAC:SIDE:ON:OFF (a wheel
                           that jams for ON s and frees for OFF s from FRAC of the run: Left's of 11 Dec 08:31);
                           --body-block (bodies cannot drive into each other: they stall); --cam-bias DX,DY (the overhead
                           camera's sightings that many cm off: the 30 Oct floor calibrations' 2.2 cm); --e32-faults: all
                           three (Left's jam at 0.15 R... see E32_FAULTS) on top of every e31b fault. Measures: stall_s and
                           stall_s_per_robot_h (truth: a wheel commanded 3 rpm or more turning under 1 rpm, each episode
                           less 0.3 s, tools/analysis/stall_seconds.py's definition), stall_cuts (firmware), stall_cuts_pi,
                           robot contacts (body overlap, new touches), wheel_failed.
  coord-bench-2026-12-11e31b (e31b, the 10-11 Dec battery-out run) --dead-wheel NAME@FRAC[:SIDE]: that robot's wheel
                           (R default) never turns again from FRAC of the run (Center's right wheel at 22:27);
                           --dead-camera FRAC:SECONDS: the recorder dies, no picture from any camera for SECONDS (the
                           04:17 recorder death; with MIRLT_REC_RESTART the launcher's restart brings it back in about
                           18 s: 10 s to notice + 8 s to start); --battery LO: every robot starts at LO %% and drains
                           at the real run's 17.5 %%/h driving, 14 %%/h awake standing, so the floor, the park and the
                           sleep happen inside a 20-minute run (it parks at the floor, sleeps). Measures: wheel_failed
                           (who, when, how long after the fault), parked / slept counts, holds on the loop, lost-frame
                           rows, each robot's moving share and the moving share of the robots still in the run.
                           --floor-fault LO,HI,SHARE: SHARE of the 2 s spells read the floor (e31: 0.2). The gates use
                           0.01: about 18 spells per driving robot-hour, ten times the battery-out run's ~1.5 floor-like
                           front stops per robot-hour (43 front stops in 3.3 h, 33 of them another robot); chosen as a
                           stress, DOE: no (a fault rate measured on the board, times ten).
  coord-bench-2026-12-10e31  (e31) bunching measures from the truth every 0.5 s: the share of time any two robots' middles
                           are under BUNCH_CM apart (bunch_pct), all three within 60 cm of each other (bunch3_pct), the
                           median nearest pair, and the smallest gap between two robots along the shared loop as a share
                           of the even spacing (loop_gap_med); --cam-lag S: the overhead camera's pictures stamped S
                           seconds early (the e30 home run: 0.55 s), its fixes sent as "overhead" (the rest as before);
                           each robot's own pose against its true middle every 0.5 s (own_cam_gap_med / _p99,
                           within_half_body_pct), the camera offsets learned and the loop's inset at the end;
                           --floor-fault LO,HI: the front sensor reads its own floor (the 10 Dec evening 8-h run), with
                           the firmware's follow_look_cm 12; front stops, front-sensor keep-outs kept, wheel stalls.
  coord-bench-2026-12-10e30  (e30) every fall's chain written (fall_chains: the robot's last 40 events with its true pose,
                           its believed pose and heading), the 5 slowest passes with their simulated time (slow_passes),
                           the run's controller counts (counts); default strategy the safety group's (train); the e25
                           hang model by default (--hang e25: a hung robot reads WHICH end is low, as firmware
                           2026-12-04e25 and later report it; the coord analysis ran the e08 model, in which every hang
                           reads as roll only, so its tilt-ranked tries could not tell forward from back: the e30 gate's
                           first fall was that). --hang e08: as the coord analysis.
  coord-bench-2026-12-10a  first version (coord analysis); --real-objects: tall and low real objects (bodies stop at
                           them, the front sensor sees the tall ones) for the phantom check, its truth and its measures.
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
VERSION = "coord-bench-2026-12-14e34"
MOVE_CMS = 0.3          # the task's "moving" threshold (the e29 report's too)
STOP_MIN_S = 0.25       # chosen: a dip shorter than this is not a stop (one camera frame at 4 Hz). DOE: no
REJOIN_WIN_S = 5.0      # chosen: rejoined = the first 5 s window after the fault's end with the robot moving in at
REJOIN_SHARE = 0.8      # least 80 % of it (a robot that stops briefly between pieces still counts). DOE: no (a definition)
HANDS_S = 120.0         # chosen: not rejoined within 2 minutes = would have needed a hand. DOE: no (a definition)
BUNCH_CM = 40.0         # chosen (the e30 home-run analysis): two bodies' circles 13.4 cm + the train's 26 cm spacing
                        # floor. DOE: no (a definition)
ON_ROUTE_CM = 5.0       # chosen: on route = middle within 5 cm of the route line. DOE: no (a definition)
PI_FACTOR = 50.0        # the e29 home run's refit (docs/results/home-2026-12-10-e29: at x50 the bench predicts 52 %
                        # driving, the run drove 51 %); e29_pass_bench's 31.35 was main's code on 10 Dec morning. Measured
FALSE_OBJECTS = (46, 300.0, 1.5, 4.0)   # MEASURED (e29 home run): 46 false camera "new objects" (wood grain, 3-8 cm
                        # across) in the first ~5 minutes, all over the board; (count, over s, radius cm lo, hi)
FAULTS = (("slip", "Left", 0.25), ("cam_loss", "Right", 0.40), ("bump", "Center", 0.55), ("hand", "Left", 0.70),
          ("restart", "Right", 0.85))


def site_board(site):
    """(e34) A site's table outline (0, 0, length, width cm) and robot names, from tools/fleet/sites/<site>.json."""
    import sites as ST
    d = ST.load(site)
    tb = d.get("table") or {}
    if not tb.get("length_cm") or not tb.get("width_cm"):
        raise SystemExit("site %s has no typed table size" % site)
    return (0.0, 0.0, float(tb["length_cm"]), float(tb["width_cm"])), [r["name"] for r in d["robots"]]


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


ROAM_KINDS = ("route", "lane", "loop", "menu", "free", "unbunch", "escape", "join", "veer step")   # (e33) the
                        # planner's roaming pieces (freeroam_core.ROAM_KINDS; kept here so the bench runs on older code)


def body_edge(rect, x, y, th):
    c, s_ = math.cos(math.radians(th)), math.sin(math.radians(th))
    h = 4.75
    x0, y0, x1, y1 = rect
    m = 1e9
    for a, b in ((h, h), (-h, h), (-h, -h), (h, -h)):
        px, py = x + c * a - s_ * b, y + s_ * a + c * b
        m = min(m, px - x0, x1 - px, py - y0, y1 - py)
    return m


REAL_OBJECTS = (2, 2, 4.0, 60.0, 240.0)   # chosen: (tall, low, radius cm, from s, to s): real objects put on the board,
                        # the camera reports each; tall ones the front sensor sees, low ones only a bump finds. DOE: no


def real_objects(s, spec=REAL_OBJECTS, seed=0):
    """Real objects for the phantom check: [(t, x, y, r, kind)] at random spots 20 cm or more from the edges."""
    import random
    rng = random.Random(seed * 577 + 11)
    x0, y0, x1, y1 = s.board
    out = []
    for kind, n in (("tall", spec[0]), ("low", spec[1])):
        for _ in range(int(n)):
            out.append((rng.uniform(spec[3], spec[4]), rng.uniform(x0 + 20, x1 - 20), rng.uniform(y0 + 20, y1 - 20),
                        float(spec[2]), kind))
    return sorted(out)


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
        self.real = []                              # real objects on the board: (x, y, r, "tall" | "low")
        self.obj_truth = []                         # every object the camera reported: (x, y, kind)
        self.ok_pos = {}                            # each body's last spot clear of every real object
        self.touching = {}
        self.contacts = 0
        self.contact_s = 0.0
        f0 = s.front_cm

        def front_cm(b, lat_max=6.0 + 4.75):
            """The sim's front sensor, plus the TALL real objects ahead (the low ones are under its beam)."""
            best = f0(b, lat_max)
            c, sn = math.cos(math.radians(b.th)), math.sin(math.radians(b.th))
            for (x_, y_, r_, k_) in self.real:
                if k_ != "tall":
                    continue
                dx, dy = x_ - b.x, y_ - b.y
                fwd, lat = dx * c + dy * sn, -dx * sn + dy * c
                if fwd > 0 and abs(lat) < r_ + 4.0:
                    best = min(best, fwd - r_ - 4.75)
            return best
        s.front_cm = front_cm
        import freeroam_core as FC
        self.FC = FC
        import collections
        self.evq = {n: collections.deque(maxlen=40) for n in s.names}
        self.fall_chains = []
        self.evlog = []                             # (e31b) (t, robot, kind) of the health events
        self.bunch = []                             # every 0.5 s: (min pair cm, max pair cm, min loop gap share)
        self.kind_s = {}                            # (e31) move time by kind (moves rows' dur_s)
        lg0 = s.ctrl.log

        def log(table, row, *a_, **k_):
            if table == "moves":
                try:
                    kd = str(row.get("kind", "")).split("+offplan")[0]
                    self.kind_s[kd] = self.kind_s.get(kd, 0.0) + float(row.get("dur_s") or 0.0)
                except (TypeError, ValueError):
                    pass
            return lg0(table, row, *a_, **k_)
        s.ctrl.log = log
        self.why = {}                               # (e31) every refused candidate's first reason (curve_ok)
        w0_ = s.ctrl._why

        def why(what):
            k_ = "robot" if str(what).startswith("robot ") else str(what)
            ck_ = s.ctrl.__dict__.get("_coord_kind")
            k_ = "%s: %s" % (ck_ or "other searches", k_)
            self.why[k_] = self.why.get(k_, 0) + 1
            return w0_(what)
        s.ctrl._why = why
        self.k_step = 0
        self.roam_last, self.roam_gap, self.roam_gaps = {}, {}, {}     # (e33)
        ev0 = s.ctrl.event

        self.ev_counts = {}
        self.halt_why = {}

        def event(r, kind, text, *a, **k):
            n = getattr(r, "name", None)
            self.ev_counts[kind] = self.ev_counts.get(kind, 0) + 1          # (e33)
            if kind == "halt":
                # (e34) halts by their reason's first words (off plan, a dropped piece started, unsure, ...)
                w_ = str(text).split(":")[0].split(" (")[0][:40]
                self.halt_why[w_] = self.halt_why.get(w_, 0) + 1
            if n in self.evq:
                b = s.bots[n]
                c_ = s.ctrl
                p_ = c_.pos(r)
                self.evq[n].append((round(s.t, 1), kind, str(text)[:200], (round(b.x, 1), round(b.y, 1), round(b.th)),
                                    (round(p_[0], 1), round(p_[1], 1), round(c_.heading(r) or 0.0)) if p_ else None,
                                    str((r.move or {}).get("kind"))))
                if kind in ("WHEEL FAILED", "asleep", "parking", "out"):
                    self.evlog.append((round(s.t, 1), n, kind))
                if kind == "fell (sim)":
                    self.fall_chains.append(dict(robot=n, t=round(s.t, 1), chain=list(self.evq[n])))
            return ev0(r, kind, text, *a, **k)
        s.ctrl.event = event

    def step(self):
        s, FC = self.s, self.FC
        dt = 0.05
        cz = s.ctrl.__dict__.get("coord")
        fo = getattr(s, "_fobj", None)
        while fo and fo[0][0] <= s.t:
            t_, x_, y_, r_ = fo.pop(0)
            self.obj_truth.append((x_, y_, "phantom"))
            s.ctrl.on_obstacle(dict(x=x_, y=y_, r=r_, src="camera: new object (sim: wood grain)"))
        ro = getattr(s, "_robj", None)
        while ro and ro[0][0] <= s.t:
            t_, x_, y_, r_, k_ = ro.pop(0)
            self.real.append((x_, y_, r_, k_))
            self.obj_truth.append((x_, y_, k_))
            s.ctrl.on_obstacle(dict(x=x_, y=y_, r=r_, src="camera: new object (sim: a real %s object)" % k_))
        if self.real:
            self.block()
        if getattr(s, "_case_hdc", None):
            self.case_hdc()
        hd = getattr(s, "_hand_due", None)
        if hd and s.t >= hd[1]:
            s._hand_due = None
            self.hand(hd[0])
        self.k_step += 1
        for n_, r_ in s.ctrl.R.items():                 # (e33) time since each robot's last roaming piece (truth of
            if r_.mode in ("out", "gone") or r_.__dict__.get("wheel_failed"):   # the controller's own pieces)
                self.roam_last[n_] = s.t
                continue
            mv_ = r_.move
            if mv_ is not None and str(mv_.get("kind", "")).startswith(ROAM_KINDS):
                g_ = s.t - self.roam_last.get(n_, 0.0)
                self.roam_gap[n_] = max(self.roam_gap.get(n_, 0.0), g_)
                if g_ > 0.5:
                    self.roam_gaps.setdefault(n_, []).append(round(g_, 2))
                self.roam_last[n_] = s.t
        if self.k_step % 10 == 0 and len(s.bots) >= 2:
            bs = [b for b in s.bots.values() if not b.dead]
            ds = [math.hypot(a.x - b.x, a.y - b.y) for i, a in enumerate(bs) for b in bs[i + 1:]]
            gs = None
            if cz is not None and cz.routes and len(bs) >= 2:
                lp = next(iter(cz.routes.values()))
                ss = sorted(lp.project(b.x, b.y)[0] for b in bs)
                gs = min((ss[(i + 1) % len(ss)] - ss[i]) % lp.L for i in range(len(ss))) / (lp.L / len(ss))
            if ds:
                self.bunch.append((min(ds), max(ds), gs))
            acc = s.__dict__.setdefault("_acc", [])
            for b in bs:              # (e31) the robot's own pose against its true middle
                acc.append(math.hypot(b.ox - b.x, b.oy - b.y))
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

    def case_hdc(self):
        """(e33) The 19:05 deadlock replayed (67.6 min of the 4-hour run): while the robot roams, an off-plan heading
        re-set (44 deg) stops it and asks for a heading check; as soon as the check's crawl is sent, a piece the
        controller had dropped reports "started" (the cross-timed dropped piece 2808): halt, end_move. Repeated every
        `every` s while armed (each time the robot roams again) so a seed tests it several times."""
        s, c = self.s, self.s.ctrl
        cs = s._case_hdc
        r = c.R.get(cs["robot"])
        if r is None or s.t < cs["t"]:
            return
        if cs["stage"] == "arm":
            mv = r.move
            if mv is None or r.mode != "move" or not str(mv.get("kind", "")).startswith(ROAM_KINDS):
                return
            r.hd_confirm = dict(t=c.t, why="off-plan heading re-set (44 deg) (bench: the 19:05 case)", tries=0, stage=None)
            c.event(r, "off plan", "(bench case) its own heading 14 deg, the camera sees it go 58: heading re-set, stopped")
            c.halt(r, "off plan: heading re-set")
            c.end_move(r)
            sid = r.next_id
            r.next_id += 1
            r.steps[sid] = dict(text="fs %d (bench: a queued piece dropped)" % sid, status="dropped", t_sent=c.t)
            cs.update(stage="wait_crawl", sid=sid, t_reset=s.t)
            cs["n"] += 1
        elif cs["stage"] == "wait_crawl":
            mv = r.move
            if mv is not None and mv.get("kind") == "hdconfirm":
                c.on_step(r.name, cs["sid"], "started")          # the cross-timed dropped piece: halt, end_move
                cs.update(stage="done", t_cut=s.t)
                cs["cuts"] += 1
            elif s.t - cs["t_reset"] > 60.0 or r.__dict__.get("hd_confirm") is None:
                cs.update(stage="done")                         # settled without a crawl (motion heading, no room)
        elif cs["stage"] == "done" and cs["n"] < cs["times"] and s.t - cs.get("t_cut", cs["t_reset"]) > cs["every"]:
            cs["stage"] = "arm"

    def block(self):
        """A body never enters a real object: it stays where it last was clear (its wheels turn on: the camera sees no
        progress); contacts counted (a new touch) and timed."""
        s = self.s
        for n, b in s.bots.items():
            hit = any(math.hypot(b.x - x_, b.y - y_) < r_ + 5.2 for (x_, y_, r_, k_) in self.real)
            if hit:
                q = self.ok_pos.get(n)
                if q is not None:
                    b.x, b.y = q
                if not self.touching.get(n):
                    self.contacts += 1
                self.touching[n] = True
                self.contact_s += 0.05
            else:
                self.touching[n] = False
                self.ok_pos[n] = (b.x, b.y)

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


E32_FAULTS = dict(wheel_jam="Left@0.3:L:6:45", body_block=True, cam_bias=(1.6, 1.5))   # (e32) CHOSEN to mirror the
                        # 11 Dec failures: Left's left wheel jams 6 s in every 51 s from 30 % of the run (it froze 7 s, then
                        # for good); the bodies stall against each other (8 robot-against-robot tilts on 10-11 Dec); the
                        # overhead camera 2.2 cm off the side camera (the 08:31 run). DOE: no (fault rates, not settings)


def run(coord, seed, minutes, factor=None, sets=(), faults=True, env=None, fobj=True, robj=False, hang=None, cam_lag=0.0,
        floor=None, dead_wheel=None, dead_camera=None, battery=None, timing="model", fw="2026-12-10e29", wheel_jam=None,
        body_block=False, cam_bias=None, robots=3, case=None, tight=None, clock_trap=None, site=None):
    os.environ["MIRLT_COORD"] = coord
    if body_block:
        os.environ["MIRLT_SIM_BODY_BLOCK"] = "1"
    if hang is not None:
        os.environ["MIRLT_SIM_HANG_MODEL"] = "e25" if hang == "e25" else ""
    for k, v in (env or {}).items():
        os.environ[k] = v
    import e29_pass_bench as PB
    names = PB.NAMES if int(robots) >= 3 else (("Right",) if int(robots) == 1 else ("Left", "Right"))
    board = None
    if site:
        # (e34) a site's table and robot list (table8: 244 x 244 cm, 6 robots): its first ROBOTS robots
        board, snames = site_board(site)
        names = tuple(snames[:max(1, int(robots))])
    s = PB.make(seed, minutes, factor or PI_FACTOR, fw=fw, sets=sets, timing=timing, names=names, board=board)
    if site:
        s._site = site
        import safety_rules as SR_
        import sites as ST_
        s.ctrl.edge_policy = SR_.edge_policy_for(ST_.load(site))    # (e34) table8: between
    if cam_bias:
        s.cam_bias = {"overhead": tuple(float(v) for v in cam_bias)}   # (e32) the overhead camera's sightings off
    s.cam_lag_s = float(cam_lag or 0.0)          # (e31) the overhead camera's stamps that much early
    if floor:
        s.floor_fault = tuple(floor)             # (e31) the front sensor reads its own floor (lo, hi) in spells
        for b_ in s.bots.values():
            b_.follow_look = 12.0                # the firmware's follow_look_cm default (params.h)
    T = minutes * 60.0
    fl = inject(s, T, FAULTS if len(s.bots) > 1 else tuple((k_, s.names[0], f_) for k_, _n, f_ in FAULTS)) \
        if faults else []
    if faults and len(s.bots) > 3:
        # (e34) more robots: the home faults on Left / Right / Center as before, and each extra robot gets the same
        # schedule shifted by 3 % of the run per robot (a slip, a camera loss, a bump, a hand, a restart each)
        for j_, n_ in enumerate(s.names[3:]):
            for k_, _n, f_ in FAULTS:
                if k_ in ("hand", "restart"):
                    continue          # one hand and one restart at a time (the simulator holds one of each)
                fl += inject(s, T, ((k_, n_, min(0.95, f_ + 0.03 * (j_ + 1))),))            # (e33) one robot: every fault on it
    dw_t = None
    if dead_wheel:
        # (e31b) NAME@FRAC[:SIDE]: that wheel never turns again from FRAC of the run
        n_, rest = dead_wheel.split("@")
        frac, _, side = rest.partition(":")
        dw_t = float(frac) * T
        s.bots[n_].dead_wheel = ((side or "R").upper(), dw_t)
    jam_t = None
    if case:
        # (e33) hdc[@FRAC[:ROBOT[:TIMES]]]: the 19:05 heading-check deadlock replayed from FRAC of the run
        kind_, _, rest_ = case.partition("@")
        if kind_ == "hdc":
            q_ = (rest_.split(":") if rest_ else []) + [None] * 3
            rob_ = q_[1] or ("Right" if "Right" in s.bots else s.names[0])
            s._case_hdc = dict(robot=rob_, t=float(q_[0] or 0.3) * T, times=int(q_[2] or 3), every=120.0, stage="arm",
                               n=0, cuts=0)
    if tight:
        # (e33) TIGHT: the firmware's path follower tightens tight pieces to a near pivot: their inner wheel is
        # commanded under 4 rpm (reads 0) for 1.0-1.5 s, TIGHT times a robot-minute at most (the 19:05 run's escape and
        # loop turns, pieces planned at an inner 10-16 rpm)
        s.tight = float(tight)
    if wheel_jam and wheel_jam.split("@")[0] in s.bots:
        # (e32) NAME@FRAC:SIDE:ON:OFF
        n_, rest = wheel_jam.split("@")
        frac, side, on_, off_ = (rest.split(":") + ["L", "6", "45"])[:4]
        jam_t = float(frac) * T
        s.bots[n_].wheel_jam = (side.upper(), jam_t, float(on_), float(off_))
    if dead_camera:
        # (e31b) FRAC:SECONDS: the recorder dies, no picture from any camera
        frac, _, dur = dead_camera.partition(":")
        t0_, d_ = float(frac) * T, float(dur or 60.0)
        s.nopic, s.nopic_said = (t0_, d_), 0
        for n_ in s.names:
            s.gaps[n_].append((t0_, t0_ + d_))
        for n_ in s.names:
            fl.append(("dead_camera", n_, t0_, t0_ + d_))     # each robot's rejoin after the pictures come back
    if battery is not None:
        # (e31b) a low start so the floor, the park and the sleep fall inside the run; the real run's drain rates
        for b_ in s.bots.values():
            b_.battery = float(battery)
        s.drain = (17.5, 14.0)
    s._fobj = false_objects(s, seed=seed) if fobj else []
    s._robj = real_objects(s, seed=seed) if robj else []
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
    pc = c.__dict__.get("phantom")
    if pc is not None:
        tr = {}
        for sp in pc.sus:
            best = min(rec.obj_truth, key=lambda q: math.hypot(q[0] - sp.x, q[1] - sp.y)) if rec.obj_truth else None
            tr[sp.id] = best[2] if best is not None and math.hypot(best[0] - sp.x, best[1] - sp.y) < 3.0 else "?"
        ph = pc.summary(tr)
        rs = [sp.t_res - sp.t for sp in pc.sus if sp.t_res is not None]
        ph["resolve_med_s"] = round(sorted(rs)[len(rs) // 2], 1) if rs else None
        ph["by_truth"] = {k: dict(n=sum(1 for sp in pc.sus if tr[sp.id] == k),
                                  confirmed=sum(1 for sp in pc.sus if tr[sp.id] == k and sp.state == "confirmed"),
                                  phantom=sum(1 for sp in pc.sus if tr[sp.id] == k and sp.state == "phantom"),
                                  open=sum(1 for sp in pc.sus if tr[sp.id] == k and sp.state in ("suspect", "touch")))
                          for k in ("phantom", "tall", "low")}
        ph["resolve_s"] = ph["resolve_s"][:80]
        # a false confirm beside a real object (its shadow: within 10 cm) or out in the open
        ph["false_confirm_near_real"] = sum(1 for sp in pc.sus if sp.state == "confirmed" and tr[sp.id] == "phantom" and
                                            any(math.hypot(sp.x - q[0], sp.y - q[1]) < 10.0 for q in rec.real))
        ph["touch_open"] = sum(1 for sp in pc.sus if sp.state == "touch")
    else:
        ph = None
    sp_ = sorted(((w * s.pi_factor, t_) for t_, w, _ in s.passes), reverse=True)[:5]
    out.update(fall_chains=rec.fall_chains, slow_passes=[(round(t_, 1), round(w_, 2)) for w_, t_ in sp_],
               counts={k: v for k, v in c.counts.items() if isinstance(v, (int, float))})
    out.update(phantom=ph, real_objects=len(rec.real), object_contacts=rec.contacts,
               object_contact_s=round(rec.contact_s, 1), touch_pieces=c.counts.get("phantom_touch_pieces", 0))
    acc = sorted(getattr(s, "_acc", []) or [])
    tk = sum(rec.kind_s.values()) or 1.0
    out.update(move_time_by_kind_pct={k: round(100.0 * v / tk, 1) for k, v in sorted(rec.kind_s.items(), key=lambda q: -q[1])})
    out.update(refused_by=dict(rec.why))
    kos = [q for q in c.keepouts if q.get("src") == "front sensor"]
    out.update(floor_fault=list(floor) if floor else None, sim_front_stops=s.stats.get("front_stops", 0),
               front_keepouts_end=len(kos), front_keepouts_kept=sum(1 for q in kos if q.get("confirmed", True)),
               floor_stops=c.counts.get("floor_stops", 0), floor_look_pushed=c.counts.get("floor_look_pushed", 0),
               wheel_stalls=c.counts.get("wheel_stalls", 0), stall_felt=c.counts.get("stall_felt", 0))
    out.update(cam_lag_s=float(cam_lag or 0.0), cam_offsets=dict(c.__dict__.get("cam_off", {})),
               loop_inset=getattr(c.__dict__.get("coord"), "inset", None),
               inset_log=getattr(c.__dict__.get("coord"), "inset_log", None),
               own_cam_gap_med=(round(acc[len(acc) // 2], 2) if acc else None),
               own_cam_gap_p99=(round(acc[int(0.99 * (len(acc) - 1))], 2) if acc else None),
               within_half_body_pct=(round(100.0 * sum(1 for g in acc if g <= 4.75) / len(acc), 2) if acc else None))
    wf = [(e_[0], e_[1]) for e_ in getattr(rec, "evlog", []) if e_[2] == "WHEEL FAILED"]
    still_in = [n for n in rob if c.R[n].mode not in ("out", "gone")]
    out.update(dead_wheel=dead_wheel, dead_camera=dead_camera, battery_start=battery,
               wheel_failed=[(n, round(t_, 1), round(t_ - dw_t, 1) if dw_t is not None else None) for t_, n in wf],
               parked=c.counts.get("park_pocket", 0), parks=sum(1 for r_ in c.R.values() if r_.mode == "out"),
               slept=c.counts.get("slept", 0), sleep_busy=c.counts.get("sleep_busy", 0),
               train_holds=c.counts.get("train_holds", 0), lost_frames=c.counts.get("lost_frames", 0),
               out_why={n: c.R[n].out_why for n in c.R if c.R[n].mode == "out"},
               moving_pct_robot={n: v["moving_pct"] for n, v in rob.items()},
               moving_pct_in_run=(round(sum(rob[n]["moving_pct"] for n in still_in) / len(still_in), 1)
                                  if still_in else None))
    # (e32) stall truth: open episodes closed at the end
    st_s = {}
    for nm_, b_ in s.bots.items():
        v_ = getattr(b_, "stall_truth_s", 0.0)
        ep_ = getattr(b_, "stall_ep", None)
        if ep_ is not None:
            v_ += max(0.0, ep_[1] - ep_[0] - 0.3)
        st_s[nm_] = round(v_, 1)
    rh_ = max(1e-6, len(s.bots) * T / 3600.0)
    out.update(timing=timing, fw=fw, wheel_jam=wheel_jam, body_block=bool(body_block), cam_bias=cam_bias,
               stall_s=st_s, stall_s_total=round(sum(st_s.values()), 1),
               stall_s_per_robot_h=round(sum(st_s.values()) / rh_, 1),
               stall_eps={nm_: getattr(b_, "stall_eps", 0) for nm_, b_ in s.bots.items()},
               stall_cuts_fw=s.stats.get("stall_cuts", 0), stall_cuts_pi=c.counts.get("stall_cuts_pi", 0),
               stall_cuts_pi_seen=c.counts.get("stall_cuts", 0), stall_s_seenm_pi=c.counts.get("stall_s", 0.0),
               robot_contacts=s.stats.get("contacts", 0), robot_contact_s=round(s.stats.get("contact_s", 0.0), 1),
               cam_bias_learned=dict(c.__dict__.get("cam_bias") or {}))
    # (e33) no permanent loss of roaming: the longest time each robot went without a roaming piece (open at the end too)
    for nm_, r_ in c.R.items():
        if r_.mode not in ("out", "gone") and not r_.__dict__.get("wheel_failed"):
            rec.roam_gap[nm_] = max(rec.roam_gap.get(nm_, 0.0), s.t - rec.roam_last.get(nm_, 0.0))
    rn_ = getattr(c, "roam_n_s", None)
    out.update(robots_n=len(s.bots), case=case, tight=tight, clock_trap=clock_trap,
               case_hdc={k: v for k, v in (getattr(s, "_case_hdc", None) or {}).items() if k in ("robot", "n", "cuts")},
               roam_gap_max_s={nm_: round(v, 1) for nm_, v in rec.roam_gap.items()},
               roam_n_s={nm_: round(rn_(c.R[nm_]), 1) if rn_ else 130.0 for nm_ in c.R},
               roam_alarms=c.counts.get("roam_alarms", 0), hdc_unstuck=c.counts.get("hd_confirm_unstuck", 0),
               hdc_timeboxed=c.counts.get("hd_confirm_timeboxed", 0),
               tight_spells=s.stats.get("tight_spells", 0),
               stall_calls_pi_single=c.counts.get("stall_cuts_pi_single", 0),
               slip_calls=rec.ev_counts.get("slip", 0), offplan=rec.ev_counts.get("off plan", 0),
               stall_events=rec.ev_counts.get("STALL", 0), not_roaming_events=rec.ev_counts.get("NOT ROAMING", 0),
               ev_counts=dict(rec.ev_counts),
               neg_delay_applied=c.counts.get("neg_delay_s", 0),
               halt_why=dict(rec.halt_why), halts=sum(rec.halt_why.values()),
               offplan_halts=sum(v for k, v in rec.halt_why.items() if k.startswith("off plan")),
               offplan_steered=c.counts.get("offplan_steered", 0), offplan_handover=c.counts.get("offplan_handover", 0),
               offplan_edge=c.counts.get("offplan_edge", 0), edge_policy=c.__dict__.get("edge_policy"),
               clock_applied=round(getattr(c, "clock", 0.0), 3))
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
               bunch_pct=round(100.0 * sum(1 for q in rec.bunch if q[0] < BUNCH_CM) / max(1, len(rec.bunch)), 1),
               bunch3_pct=round(100.0 * sum(1 for q in rec.bunch if q[1] < 60.0) / max(1, len(rec.bunch)), 1),
               nearest_pair_med_cm=(round(float(np.median([q[0] for q in rec.bunch])), 1) if rec.bunch else None),
               loop_gap_med=(round(float(np.median([q[2] for q in rec.bunch if q[2] is not None])), 3)
                             if any(q[2] is not None for q in rec.bunch) else None),
               route_err_p99=max([v["route_err_p99"] for v in rob.values() if v["route_err_p99"] is not None],
                                 default=None))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=("run",))
    ap.add_argument("--coord", default=None, help="the strategy (default: the safety group's MIRLT_COORD)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--minutes", type=float, default=20.0)
    ap.add_argument("--factor", type=float, default=None)
    ap.add_argument("--set", nargs="*", default=[])
    ap.add_argument("--env", nargs="*", default=[])
    ap.add_argument("--no-faults", action="store_true")
    ap.add_argument("--no-false-objects", action="store_true")
    ap.add_argument("--real-objects", action="store_true", help="2 tall + 2 low real objects (the phantom check)")
    ap.add_argument("--hang", default="e25", choices=("e25", "e08"), help="the simulator's hang model (default e25)")
    ap.add_argument("--cam-lag", type=float, default=0.0, help="(e31) the overhead camera's pictures stamped this many s early")
    ap.add_argument("--floor-fault", default=None, help="(e31) LO,HI: the front sensor reads its own floor in spells")
    ap.add_argument("--dead-wheel", default=None, help="(e31b) NAME@FRAC[:SIDE]: that wheel never turns from FRAC")
    ap.add_argument("--dead-camera", default=None, help="(e31b) FRAC:SECONDS: no picture from any camera")
    ap.add_argument("--battery", type=float, default=None, help="(e31b) every robot starts at this %%")
    ap.add_argument("--timing", default="model", choices=("model", "cpu"), help="(e32) the pass's time: modelled or CPU")
    ap.add_argument("--fw", default="2026-12-10e29", help="(e32) the simulated robots' firmware")
    ap.add_argument("--wheel-jam", default=None, help="(e32) NAME@FRAC:SIDE:ON:OFF")
    ap.add_argument("--body-block", action="store_true", help="(e32) bodies stall against each other")
    ap.add_argument("--cam-bias", default=None, help="(e32) DX,DY: the overhead camera's sightings that far off")
    ap.add_argument("--e32-faults", action="store_true", help="(e32) E32_FAULTS on top of the others")
    ap.add_argument("--robots", type=int, default=3, help="(e33) 3 (Left, Right, Center) or 1 (Right alone); (e34) with "
                    "--site: the site's first N robots")
    ap.add_argument("--site", default=None, help="(e34) a site's table and robots (e.g. table8: 244 x 244 cm, 6 robots)")
    ap.add_argument("--case", default=None, help="(e33) hdc[@FRAC[:ROBOT[:TIMES]]]: the 19:05 heading-check deadlock")
    ap.add_argument("--tight", type=float, default=None, help="(e33) near-pivot spells per robot-minute in tight pieces")
    ap.add_argument("--e33-cases", action="store_true", help="(e33) hdc@0.3 + tight 3.0")
    ap.add_argument("--json", default=None)
    a = ap.parse_args(argv)
    if a.coord is None:
        import safety_group as SG
        a.coord = SG.value("MIRLT_COORD")
    out = run(a.coord, a.seed, a.minutes, a.factor, a.set, not a.no_faults, dict(e.split("=", 1) for e in a.env),
              not a.no_false_objects, a.real_objects, a.hang, a.cam_lag,
              tuple(float(v) for v in a.floor_fault.split(",")) if a.floor_fault else None,
              a.dead_wheel, a.dead_camera, a.battery, timing=a.timing, fw=a.fw,
              wheel_jam=a.wheel_jam or (E32_FAULTS["wheel_jam"] if a.e32_faults else None),
              body_block=a.body_block or (E32_FAULTS["body_block"] if a.e32_faults else False),
              cam_bias=(tuple(float(v) for v in a.cam_bias.split(",")) if a.cam_bias else
                        (E32_FAULTS["cam_bias"] if a.e32_faults else None)),
              robots=a.robots, case=a.case or ("hdc@0.3" if a.e33_cases else None),
              tight=a.tight if a.tight is not None else (3.0 if a.e33_cases else None), site=a.site)
    short = {k: out[k] for k in ("coord", "seed", "moving_pct", "at_speed_pct", "longest_s", "my_stops_per_robot_h",
                                 "hard_stops", "falls", "edge_min_body_cm", "pass_med_s", "pass_p95_s", "coord_pieces",
                                 "coord_miss", "on_route_pct", "bunch_pct", "bunch3_pct", "loop_gap_med", "own_cam_gap_med", "within_half_body_pct", "loop_inset",
                                 "wall_s")}
    short["cam_offsets"] = out["cam_offsets"]
    for k_ in ("sim_front_stops", "front_keepouts_kept", "floor_stops", "wheel_stalls", "stall_felt"):
        short[k_] = out[k_]
    short["rejoin"] = [(q["fault"], q["rejoin_s"]) for q in out["rejoin"]]
    for k_ in ("wheel_failed", "parks", "parked", "slept", "sleep_busy", "train_holds", "lost_frames", "out_why",
               "moving_pct_robot", "moving_pct_in_run", "stall_s", "stall_s_per_robot_h", "stall_cuts_fw",
               "stall_cuts_pi", "robot_contacts", "cam_bias_learned", "case_hdc", "roam_gap_max_s", "roam_n_s",
               "roam_alarms", "hdc_unstuck", "tight_spells", "stall_calls_pi_single", "slip_calls", "offplan",
               "neg_delay_applied", "clock_applied", "halts", "offplan_halts", "offplan_steered", "offplan_handover",
               "pass_p95_s", "edge_policy"):
        short[k_] = out.get(k_)
    if out.get("real_objects"):
        short["object_contacts"] = out["object_contacts"]
        short["phantom"] = {k: out["phantom"][k] for k in ("by_truth", "resolve_med_s")} if out["phantom"] else None
    print(json.dumps(short), flush=True)
    if a.json:
        with open(a.json, "w") as f:
            json.dump(out, f, indent=1, default=str)
    return 0


if __name__ == "__main__":
    sys.exit(main())
