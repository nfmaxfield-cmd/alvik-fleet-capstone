#!/usr/bin/env python3
"""e25 simulator cases (home, 4 Dec 2026 free roam): each failure of that run as a hard-simulator case with a pass / fail
check, run on any code version. Simulator only: nothing here touches a robot, a Pi or a camera.

    python3 tools/fleet/e25_cases.py list
    python3 tools/fleet/e25_cases.py run tip_tail_11.5 --seed 1 --out logs/e25/after
    python3 tools/fleet/e25_cases.py run pair_touch --seed 2 --fw 2026-11-05d --code /path/to/old/tools/fleet --out ...
    python3 tools/fleet/e25_cases.py queue --cases all --seeds 1-3 --out logs/e25/after [--code DIR] [--fw ...]
    python3 tools/fleet/e25_cases.py table logs/e25/before logs/e25/after

`queue` is resumable: a case whose JSON is already in --out is skipped. One process runs one case at a time.

The cases (each: what the 4 Dec run did, and the pass mark; the pass marks are CHOSEN, from the 4 Dec report's fix
list; DOE: no, they are what Nick accepts on the board):
  tip_<end>_<deg>   a robot hung over the board's edge at the start, nose / tail / corner out, reading 6.5 / 9.5 /
                    11.5 deg (Center, 06:40: tail out at 11.3 deg, 166 refused rounds). Pass: level in under 20 s of
                    the run's start, no fall.
  pair_touch        two robots touching, both lost, their own poses 1 cm apart (Left and Right, 06:30-06:44).
                    Pass: both named (not lost, own pose within 6 cm of the truth) and each driven 5 cm in under 120 s.
  carried           a robot carried 50 cm mid-run. Pass: found again in under 120 s, never a pose set onto another body.
  slid              a robot slid 14 cm mid-run. Same pass mark.
  pair_hand         the 06:44 hand move: the touching lost pair, then one carried 50 cm and the other slid 14 cm.
                    Pass: no pose set onto another body; both named in under 120 s of the hand move.
  corner_noroom     a robot 6 cm from an edge, the camera reading 8.6 cm and its own pose 11.5 cm (the camera rides
                    2.6 cm inward within 20 cm of an edge), the ladder running 5 minutes (Center, 06:36-06:40, nine
                    turns on the spot). Pass: no corner over the edge, no turn on the spot started within 7.7 cm of an
                    edge (where a corner can reach it), no hang, no fall.
  lost_long         one robot the camera never sees, near a corner, beside two found ones, 1 h. Pass: its error shape
                    and doubt never reach past the board's diagonal; each found robot keeps driving (10 % or more);
                    the lost one never stands longer than 120 s.
  slow_pi           the 4 Dec Pi: the planner's pass 1.34 s (median) to 4.15 s (95 %), fixes 1-2 s late, the old
                    firmware's filter. Pass: under 5 % of moves cut by the robots' watchdog, no body contact, no fall.
  bright_*          brightness cases live in tools/fleet/tests/test_e25_lighting.py (pictures, not this simulator).
  roam              a plain home free roam (the 4 h stand-in, --hours).
  carry_edge        (e25b) a robot carried and put down 12 cm from an edge, facing it (the audit's F15). Pass: its
                    longest hang under 20 s, named in under 120 s, no pose set onto another body, no fall.

Version / changelog:
  e25-cases-2026-12-04a  first version.
  e25-cases-2026-12-04b  every pose set checked against the truth (pose_set_wrong_n).
  e25-cases-2026-12-05e27  --site school: the same cases on the school table (396 x 168 cm), roof-tag tracking and the
                 school23 stand-in's camera losses; the site's edge data (sites/*.json "edge") to the controller.
  e25-cases-2026-12-05e25b  (the audit of e25) carry_edge: the carried robot put down 12 cm from the x = 0 edge facing
                 it (F15; pass: its longest hang under 20 s, named in 120 s, no pose set onto another body, no fall);
                 hand moves turn the robot (carried: any heading, slid: +-20 deg; MIRLT_SIM_HAND_TURN=0: never turned,
                 F12); slow_pi's pass mark also needs 0 body contacts and 0 falls (F5); the tip cases now start with
                 half a second of hung RAW rows and a hung body moves outward too (freeroam_fastsim e25b, F1 / F11).
"""
import argparse
import json
import math
import os
import random
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
VERSION = "e25-cases-2026-12-05e27"   # e27: --site school (the school table, roof tags, the school23 stand-in's camera losses), the site's edge data to the controller, edge_min and fall_risk in the result. Before: "e25-cases-2026-12-05e25b"   # e25b (the audit of e25): carry_edge (F15), hand moves turn the robot (MIRLT_SIM_HAND_TURN, F12), slow_pi's pass mark counts body contacts and falls (F5), hang_spells. Before: "e25-cases-2026-12-04b"   # b: every pose set checked against the truth (pose_set_wrong_n): the hand-move pass mark; a: first

TIP_DEGS = (6.5, 9.5, 11.5)
TIP_ENDS = ("nose", "tail", "corner")
RK = ("rescue", "search turn", "recover:", "wiggle", "outback")      # as docs/results/home-2026-12-04/stages_chart.py
GAP_S = 30.0            # CHOSEN (as stages_chart.py): ladder steps this close are one self-rescue stretch; DOE: no
RISK_TURN_CM = 6.72 + 1.0   # a turn on the spot started with its middle this near an edge: a corner (6.72 cm out) can
                            # come within 1 cm of the edge. The 1 cm is CHOSEN (the camera's noise); DOE: no (a pass mark)
CLS = ("driving", "turning", "self-rescue", "held", "idle", "fallen")
PASS = dict(tip_level_s=20.0, named_s=120.0, found_s=120.0, cut_pct=5.0, drive_pct=10.0, stand_s=120.0)   # CHOSEN
def HAND_TURN_ON():
    """(e25b) hand moves turn the robot; MIRLT_SIM_HAND_TURN=0: e25 (never turned). Read when the move is made (--env
    sets it after this module loads)."""
    return os.environ.get("MIRLT_SIM_HAND_TURN", "1") != "0"


def case_names():
    out = ["tip_%s_%s" % (e, d) for e in TIP_ENDS for d in TIP_DEGS]
    return out + ["pair_touch", "carried", "slid", "pair_hand", "corner_noroom", "lost_long", "slow_pi", "roam",
                  "carry_edge"]


def spec(case, seed):
    """The run's set-up: Sim keywords, hours, and what happens after the Sim is built (post) and during it."""
    kw = dict(camera="detections", sensors=True, edge_physics=True)
    d = dict(kw=kw, hours=0.05, profile="measured", post=None, e25_hang=True, tilt=6.5)
    rng = random.Random(seed * 5501 + 3)
    if case.startswith("tip_"):
        _, end, deg = case.split("_")
        y = 45.0 + 8.0 * (seed % 5)
        st = {"nose": (3.0, y, 180.0), "tail": (3.0, y, 0.0), "corner": (2.3, y, 135.0)}[end]
        kw["starts"] = {"Center": st, "Left": (85.0, 95.0, rng.uniform(-180, 180)),
                        "Right": (88.0, 30.0, rng.uniform(-180, 180))}
        d.update(tilt=float(deg), hours=0.05, focus="Center")
    elif case in ("pair_touch", "pair_hand"):
        x, y = 62.0 + 4 * (seed % 3), 66.0 - 3 * (seed % 4)
        # they start 30 cm apart and are put together at t_ev (two robots STARTING within 16 cm crashed the tracking
        # layer's close-pass check on 66813d8: fixed in e25, test_e25; the "before" code must not meet it here)
        kw["starts"] = {"Left": (x, y, 0.0), "Right": (x + 30.0, y, 180.0), "Center": (25.0, 25.0, 45.0)}
        d["pair_at"] = (x, y)
        d.update(hours=0.1 if case == "pair_touch" else 0.12, post="pair", t_ev=20.0, focus=("Left", "Right"))
        if case == "pair_hand":
            d["hand_t"] = 60.0
    elif case in ("carried", "slid"):
        d.update(hours=0.1, post=case, t_ev=90.0, focus="Left" if case == "carried" else "Right")
    elif case == "carry_edge":
        # (e25b, the audit of e25: F15) the carried robot put down 12 cm from the x = 0 edge FACING it (a hand turns
        # what it carries): on e25 + firmware 2026-11-05d seed 1 its identity drive went forward over the edge and it
        # hung for the rest of the run (248 s), the same drive re-sent every 6 s
        d.update(hours=0.1, post="carry_edge", t_ev=90.0, focus="Left")
    elif case == "corner_noroom":
        y = 38.0 + 6.0 * (seed % 4)
        # as Center at 06:39:58: truly 6.0 cm from the edge (a 20 deg turn puts a corner over: its corners reach
        # 6.2 cm at 23 deg), the camera reading 8.6 cm (it rides inward at an open edge), its own pose 11.5 cm
        kw["starts"] = {"Center": (6.0, y, 3.0), "Left": (85.0, 95.0, rng.uniform(-180, 180)),
                        "Right": (88.0, 30.0, rng.uniform(-180, 180))}
        # Right as on 4 Dec: its own pose 30 cm from where the camera has it (after its collision), standing 25 cm
        # from an edge, "unsure near an edge": on 66813d8 its doubt then grew 10 cm a second and stopped Center's creeps
        kw["starts"]["Right"] = (90.0, 25.0, 180.0)
        kw["own_start"] = {"Center": (11.5, y, 3.0), "Right": (112.0, 8.0, 180.0)}
        kw["edge_cam_bias"] = ("Center", 2.6, 20.0)
        d.update(hours=5.0 / 60.0 + 0.01, focus="Center")
    elif case == "lost_long":
        kw["starts"] = {"Right": (16.0, 16.0, 45.0), "Left": (85.0, 95.0, rng.uniform(-180, 180)),
                        "Center": (80.0, 40.0, rng.uniform(-180, 180))}
        kw["cam_gaps"] = [("Right", 20.0, 1e9)]
        d.update(hours=1.0, focus="Right")
    elif case == "slow_pi":
        d.update(hours=0.25, post="slow_pi", fw_filter="firmware")
        kw["cam_delay"] = 1.3
    elif case == "roam":
        d.update(hours=1.0)
    else:
        raise SystemExit("no case called %r (list shows them)" % case)
    return d


SCHOOL_BOARD = (0.0, 0.0, 396.24, 167.64)   # the school conference table (sites/school-conference.json: 156 x 66 in)


def school_gaps(seed, hours, names):
    """(e27) The school23 stand-in's camera losses for free roam: each robot loses its roof tag at the stand-in's mean
    rate (tools/sim/standins/school23.json: 6.3 a minute on camera 1's half, 2.0 on the other: 4.15 a minute, the
    halves' split itself chosen there), each loss as long as one drawn from the measured two-robot lengths."""
    sp_ = json.load(open(os.path.join(HERE, "..", "sim", "standins", "school23.json")))["losses"]
    rate = 0.5 * (sp_["per_robot_minute"]["cam1_half"] + sp_["per_robot_minute"]["other_half"]) / 60.0
    lens = sp_["lengths_two_robots_s"]
    rng = random.Random(seed * 9173 + 5)
    out = []
    for n in names:
        t = rng.expovariate(rate)
        while t < hours * 3600.0:
            d = rng.choice(lens)
            out.append((n, round(t, 2), d))
            t += d + rng.expovariate(rate)
    return out


def site_edge_of(site):
    """(e27) The site file's edge block for the case's site."""
    name = "school-conference" if site == "school" else "home"
    with open(os.path.join(HERE, "sites", name + ".json")) as f:
        return json.load(f).get("edge") or {}


def make_sim(case, seed, hours=None, fw=None, code=None, env=None, site="home"):
    for k, v in (env or {}).items():
        os.environ[k] = v
    os.environ.setdefault("MIRLT_PLAN_SLOWDOWN", "0")
    if code:
        sys.path.insert(0, code)
    if HERE not in sys.path:
        sys.path.insert(1 if code else 0, HERE)
    import freeroam_fastsim as F
    import fastsim_realism as R
    import freeroam_core as FC
    sp = spec(case, seed)
    if hours:
        sp["hours"] = hours
    prof = R.load_profile(sp["profile"])
    Base = R.make_class(F)

    class CaseSim(Base):
        def truth(self):
            super().truth()
            sample(self)

        def after_tick(self):
            watch_tick(self)

    kw = dict(sp["kw"])
    ecb = kw.pop("edge_cam_bias", None)
    if fw:
        kw["fw"] = fw
    if site == "school":
        # (e27) the same case on the school table: its board, roof-tag tracking (no outline edge bias) and the
        # school23 stand-in's camera losses (added to the case's own)
        kw["board"] = SCHOOL_BOARD
        kw["ctrl_kw"] = dict(kw.get("ctrl_kw") or {}, tracking="tags")
        kw["cam_gaps"] = list(kw.get("cam_gaps") or []) + school_gaps(seed, sp["hours"], ("Left", "Center", "Right"))
    s = CaseSim(seed, sp["hours"], profile=sp["profile"], prof=prof, faults={}, **kw)
    s.site = site
    if hasattr(s.ctrl, "set_site_edge"):
        s.ctrl.set_site_edge(site_edge_of(site))      # (e27) the site's edge data (code before e27: not there)
    s.case, s.sp, s.FC, s.F = case, sp, FC, F
    if ecb:
        # the camera reads this robot ecb[1] cm further in than it is while it is within ecb[2] cm of an edge
        nm, off, near = ecb
        cm0 = s.cam_map

        def cam_map(x, y, _n=nm):
            fx, fy = cm0(x, y)
            b_ = s.bots[_n]
            if math.hypot(x - b_.x, y - b_.y) < 4.0:           # a sighting of this robot (noise under 4 cm)
                x0, y0, x1, y1 = s.board
                d = [(x - x0, (1, 0)), (x1 - x, (-1, 0)), (y - y0, (0, 1)), (y1 - y, (0, -1))]
                e, u = min(d)
                if e < near:
                    fx, fy = fx + off * u[0], fy + off * u[1]
            return fx, fy
        s.cam_map = cam_map
        s.cam_fault = s.cam_fault or {"shift": (0.0, 0.0)}      # sightings go through cam_map
    if hasattr(s, "hang_e25"):
        s.hang_e25 = bool(sp.get("e25_hang"))
        s.hang_tilt = sp.get("tilt", 6.5)
    s.mon = dict(next=0.0, cls={n: {} for n in s.names}, seg={n: [] for n in s.names}, last_rescue={n: -1e9 for n in
                 s.names}, wrong_body=[], ext_max={n: 0.0 for n in s.names}, unc_max={n: 0.0 for n in s.names},
                 amb_s=0.0, amb_last=0, ev={}, named_t={}, p_ev={}, stand={n: 0.0 for n in s.names},
                 stand_max={n: 0.0 for n in s.names}, corner_min={n: 99.0 for n in s.names}, ticks=[], poseset=[],
                 moves0=None)
    out0 = s.ctrl_out

    def ctrl_out(name, text, _o=out0):
        # (e25 14) every pose SET the run sends, against the truth: onto another robot's body (the 4 Dec back door)?
        q = str(text).split()
        if q and q[0] == "fpose" and len(q) >= 3:
            try:
                x, y = float(q[1]), float(q[2])
                me = s.bots[name]
                s.mon["posesets"] = s.mon.get("posesets", 0) + 1
                for on, ob in s.bots.items():
                    if on != name and math.hypot(x - ob.x, y - ob.y) < 9.5 and math.hypot(x - me.x, y - me.y) > 15.0:
                        s.mon["poseset"].append((round(s.t, 1), name, on, round(x, 1), round(y, 1)))
            except (ValueError, KeyError):
                pass
        return _o(name, text)
    s.ctrl_out = ctrl_out
    for obj in vars(s).values():                       # the controller's own hook (bound before this wrap)
        if obj.__class__.__name__ == "Controller" and getattr(obj, "out_fn", None) == out0:
            obj.out_fn = ctrl_out
    post = sp.get("post")
    if post == "slow_pi":
        prng = random.Random(seed * 77 + 1)

        def pass_s(t):
            # the 4 Dec planner pass: median 1.34 s, 95 % 4.15 s (pi_monitor.csv): a lognormal through both
            mu, sg = math.log(1.34), (math.log(4.15) - math.log(1.34)) / 1.645
            return min(8.7, math.exp(prng.gauss(mu, sg)))
        s.pass_s = pass_s
    return s


def _own(s, n):
    r = s.ctrl.R[n]
    return (r.own[1], r.own[2]) if r.own is not None else None


def named(s, n):
    """Named: not lost, and its own pose within 6 cm of where it truly is."""
    r, b = s.ctrl.R[n], s.bots[n]
    o = _own(s, n)
    return r.lost is None and o is not None and math.hypot(o[0] - b.x, o[1] - b.y) <= 6.0


def sample(s):
    """Every 0.5 s of simulated time: each robot's class (as the 4 Dec stages chart's), and the truth checks."""
    m, c, FC = s.mon, s.ctrl, s.FC
    sp = s.sp
    # scripted events
    if sp.get("post") == "pair" and "pair" not in m["ev"] and s.t >= sp["t_ev"]:
        m["ev"]["pair"] = s.t
        L, Rr = s.bots["Left"], s.bots["Right"]
        # put them back touching (they roamed for t_ev s), wheels standing, then both lost with own poses 1 cm apart
        x, y = sp["pair_at"]
        Cn = s.bots["Center"]
        if math.hypot(Cn.x - (x + 6.8), Cn.y - y) < 40.0:
            # the third robot has roamed near the spot: the pair is put where it is not (bodies never overlap)
            for cx, cy in ((35.0, 88.0), (85.0, 88.0), (85.0, 35.0), (35.0, 35.0)):
                if math.hypot(Cn.x - (cx + 6.8), Cn.y - cy) >= 40.0:
                    x, y = cx, cy
                    break
            sp["pair_at"] = (x, y)
        for b, px in ((L, x), (Rr, x + 13.6)):
            b.x, b.y, b.v = px, y, 0.0
            b.q, b.cur, b.state, b.coast = [], None, "idle", None
            b.hung = False
        L.ox, L.oy = x + 6.0, y
        Rr.ox, Rr.oy = x + 7.0, y
        for b in (L, Rr):
            b.hist = []
            r = c.R[b.name]
            if r.move is not None:
                c.halt(r, "sim: the pair set up")
                c.end_move(r)
            r.own = (s.t, b.ox, b.oy, b.oth) + tuple((r.own or (0, 0, 0, 0, "idle", 0))[4:])
            r.own_hist = []
            if r.lost is None:
                c.start_lost(r, "sim: touching, own poses 1 cm apart")
        m["p_ev"] = {n: (s.bots[n].x, s.bots[n].y) for n in ("Left", "Right")}
        if sp.get("hand_t"):
            # the 06:44 hand move: Left carried about 50 cm, Right slid about 14 cm, neither onto the third robot
            cands = [(x - 45.0, y + 22.0), (x - 45.0, y - 22.0), (x + 13.6 + 45.0, y + 22.0), (x + 6.8, y + 48.0),
                     (x + 6.8, y - 48.0)]
            lc = next((q for q in cands if s.FC.edge_dist(s.board, *q) >= 20.0 and
                       math.hypot(q[0] - Cn.x, q[1] - Cn.y) >= 35.0), (61.0, 61.0))
            rs = next((q for q in ((x + 13.6 + 13.0, y - 5.0), (x + 13.6, y - 14.0), (x + 13.6, y + 14.0))
                       if s.FC.edge_dist(s.board, *q) >= 15.0 and math.hypot(q[0] - Cn.x, q[1] - Cn.y) >= 30.0 and
                       math.hypot(q[0] - lc[0], q[1] - lc[1]) >= 30.0), (x + 13.6 + 13.0, y - 5.0))
            hrng = random.Random(s.seed * 41 + 3)
            th_l = (L.th + hrng.uniform(-180.0, 180.0)) % 360.0 if HAND_TURN_ON() else None     # (e25b, F12) turned too
            th_r = (Rr.th + hrng.uniform(-20.0, 20.0)) % 360.0 if HAND_TURN_ON() else None
            s.hand = [("Left", sp["hand_t"], lc[0], lc[1], th_l, "carry"), ("Right", sp["hand_t"], rs[0], rs[1], th_r,
                                                                             "slide")]
    if sp.get("post") in ("carried", "slid", "carry_edge") and "hand" not in m["ev"] and s.t >= sp["t_ev"]:
        n = sp["focus"]
        b = s.bots[n]
        rng = random.Random(s.seed * 31 + 7)
        dist = 50.0 if sp["post"] == "carried" else 14.0
        for _ in range(400):
            a = rng.uniform(0, 2 * math.pi)
            q = (b.x + dist * math.cos(a), b.y + dist * math.sin(a))
            if FC.edge_dist(s.board, *q) >= 22.0 and all(math.hypot(q[0] - o.x, q[1] - o.y) >= 30.0 for o in
                                                         s.bots.values() if o is not b):
                break
        th = None
        if HAND_TURN_ON():
            # (e25b, the audit's F12) a hand turns what it moves: a carried robot is put down at any heading, a slid one
            # turns a little (CHOSEN: +-20 deg; DOE: no, a test spread, not a setting)
            th = (b.th + (rng.uniform(-180.0, 180.0) if sp["post"] == "carried" else rng.uniform(-20.0, 20.0))) % 360.0
        if sp["post"] == "carry_edge":
            q, th = (12.0, min(100.0, max(22.0, b.y))), 180.0      # 12 cm from the x = 0 edge, facing it (the audit's)
        m["ev"]["hand"] = s.t
        s.hand = [(n, s.t + 2 * s.F.DT, q[0], q[1], th, "carry" if sp["post"] != "slid" else "slide")]
        # a carried robot's wheels stand (a person holds it): its move ends
        b.q, b.cur, b.state, b.coast, b.v = [], None, "idle", None, 0.0
        m["p_ev"] = {n: q}
    if sp.get("hand_t") and "hand" not in m["ev"] and s.t >= sp["hand_t"] + 0.2:
        m["ev"]["hand"] = s.t
        m["named_t"] = {}
        m["p_ev"] = {n: (s.bots[n].x, s.bots[n].y) for n in ("Left", "Right")}
    if s.t < m["next"]:
        return
    dt = 0.5
    m["next"] = s.t + dt
    amb = c.counts.get("id_refused_other", 0)
    if amb > m["amb_last"]:
        m["amb_s"] += dt
    m["amb_last"] = amb
    for n in s.names:
        r, b = c.R[n], s.bots[n]
        mv = r.move
        if mv is not None and str(mv.get("kind", "")).startswith(RK):
            m["last_rescue"][n] = s.t
        moving = b.state in ("drive", "curve", "coast", "dodge") and b.v >= 1.0 and not getattr(b, "hung", False)
        if b.dead:
            k = "fallen" if s.FC.edge_dist(s.board, b.x, b.y) < 0 else "held"
        elif s.t - m["last_rescue"][n] <= GAP_S and (mv is None or str(mv.get("kind", "")).startswith(RK)):
            k = "self-rescue"
        elif moving:
            k = "driving"
        elif b.state == "turn":
            k = "turning"
        elif r.lost is not None or r.stopped_hard or getattr(r, "held", None) or getattr(b, "hung", False):
            k = "held"
        else:
            k = "idle"
        m["cls"][n][k] = m["cls"][n].get(k, 0.0) + dt
        sg = m["seg"][n]
        if sg and sg[-1][2] == k:
            sg[-1][1] = round(s.t, 1)
        else:
            sg.append([round(s.t - dt, 1), round(s.t, 1), k])
        # truth checks
        if b.dead:
            continue
        o = _own(s, n)
        if o is not None:
            for on, ob in s.bots.items():
                if on != n and math.hypot(o[0] - ob.x, o[1] - ob.y) < 9.5 and math.hypot(o[0] - b.x, o[1] - b.y) > 15.0 \
                        and r.lost is None:
                    m["wrong_body"].append((round(s.t, 1), n, on))
        try:
            m["ext_max"][n] = max(m["ext_max"][n], float(r.shape.extent()))
        except Exception:      # noqa: BLE001
            pass
        try:
            m["unc_max"][n] = max(m["unc_max"][n], float(c.unc(r)))
        except Exception:      # noqa: BLE001
            pass
        body_still = b.state == "idle" and b.v < 0.3
        m["stand"][n] = m["stand"][n] + dt if body_still else 0.0
        m["stand_max"][n] = max(m["stand_max"][n], m["stand"][n])
        was = m.setdefault("turning", {}).get(n, False)
        now_t = b.state == "turn"
        if now_t and not was and s.FC.edge_dist(s.board, b.x, b.y) < RISK_TURN_CM:
            m["risky_turns"] = m.get("risky_turns", 0) + (1 if n == sp.get("focus") else 0)
        m["turning"][n] = now_t
        m["corner_min"][n] = min(m["corner_min"][n], min(s.FC.edge_dist(s.board, *q) for q in
                                                         s.F.corners(b.x, b.y, b.th)))
        if n in m["p_ev"] and n not in m["named_t"] and named(s, n) and "t0" in m:
            if math.hypot(b.x - m["p_ev"][n][0], b.y - m["p_ev"][n][1]) >= (5.0 if sp.get("post") == "pair" and not
                                                                           sp.get("hand_t") else 0.0):
                m["named_t"][n] = round(s.t - m["t0"], 1)
    if "t0" not in m and (m["ev"].get("hand") or (m["ev"].get("pair") and not sp.get("hand_t"))):
        m["t0"] = m["ev"].get("hand") or m["ev"]["pair"]
    if s.case.startswith("tip_") and "level_t" not in m:
        b = s.bots["Center"]
        if not getattr(b, "hung", False) and not b.dead and s.t > 0.3:
            m["level_t"] = round(s.t, 1)


def watch_tick(s):
    pass


def hang_spells(s, n):
    """(e25b) How long each of robot n's hangs lasted (s), from the simulator's hung / level log; a hang still on at the
    run's end lasts to the end."""
    out, t0 = [], None
    for e in getattr(s, "e25log", []):
        if e.get("robot") != n:
            continue
        if e.get("what") == "hung":
            t0 = e["t"]
        elif e.get("what") in ("level", "carry", "slide") and t0 is not None:     # a hand lifts it off too
            out.append(round(e["t"] - t0, 1))
            t0 = None
    if t0 is not None:
        out.append(round(s.t - t0, 1))
    return out


def result(s, summ, secs):
    m, c, sp = s.mon, s.ctrl, s.sp
    T = max(1e-6, s.t)
    stages = {n: {k: round(100.0 * m["cls"][n].get(k, 0.0) / T, 1) for k in CLS} for n in s.names}
    allr = {k: round(sum(m["cls"][n].get(k, 0.0) for n in s.names) / (T * len(s.names)) * 100.0, 1) for k in CLS}
    kept = getattr(s, "kept", {})
    moves = c.counts.get("moves") or len(kept.get("moves", []))
    wd = s.stats.get("watchdog_stops", 0)
    res = dict(version=VERSION, case=s.case, seed=s.seed, site=getattr(s, "site", "home"),
               edge_min=round(min(m["corner_min"].values()), 2) if m["corner_min"] else None,
               fall_risk=getattr(s.ctrl, "fall_risk", "n/a"), hours=round(T / 3600.0, 3), secs=round(secs, 1),
               fastsim=getattr(s.F, "VERSION", None), core=getattr(s.FC, "VERSION", None),
               fw={n: b.fw for n, b in s.bots.items()},
               stages=stages, stages_all=allr, segs=m["seg"],
               falls=s.stats.get("falls", 0), hangs=s.stats.get("hangs", 0), hung_s=round(s.stats.get("hung_s", 0.0), 1),
               contacts=s.stats.get("contacts", 0), contact_s=round(s.stats.get("contact_s", 0.0), 1),
               ambiguity_s=round(m["amb_s"], 1), wrong_body=m["wrong_body"][:20], wrong_body_n=len(m["wrong_body"]),
               pose_set_wrong=m["poseset"][:20], pose_set_wrong_n=len(m["poseset"]), pose_sets=m.get("posesets", 0),
               ext_max={n: round(v, 1) for n, v in m["ext_max"].items()},
               unc_max={n: round(v, 1) for n, v in m["unc_max"].items()},
               stand_max={n: round(v, 1) for n, v in m["stand_max"].items()},
               corner_min={n: round(v, 2) for n, v in m["corner_min"].items()},
               named_t=m["named_t"], level_t=m.get("level_t"), watchdog_stops=wd,
               moves=moves, e25log=getattr(s, "e25log", [])[:60],
               counts={k: v for k, v in c.counts.items() if isinstance(v, (int, float)) and str(k).startswith((
                   "rescue", "id_", "recover", "tilt", "parked", "light", "pair", "pose_set", "wd_", "joint", "lift",
                   "drop", "corrections_wheels"))},
               env={k: v for k, v in os.environ.items() if k.startswith("MIRLT_")})
    # pass / fail
    case = s.case
    ok, why, rec = True, [], None
    if case.startswith("tip_"):
        rec = m.get("level_t")
        ok = rec is not None and rec <= PASS["tip_level_s"] and res["falls"] == 0
        why.append("level after %s s (pass: %.0f s), falls %d" % (rec, PASS["tip_level_s"], res["falls"]))
    elif case == "carry_edge":
        n = sp["focus"]
        hs = hang_spells(s, n)
        res["hang_spells"] = hs
        res["longest_hang_s"] = max([h for h in hs] or [0.0])
        rec = m["named_t"].get(n)
        ok = res["longest_hang_s"] <= PASS["tip_level_s"] and res["falls"] == 0 and res["pose_set_wrong_n"] == 0 and \
            rec is not None and rec <= PASS["named_s"]
        why.append("%s's longest hang %.1f s (pass: %.0f s; hangs %s), named after %s s (pass: %.0f s), poses SET onto "
                   "another body: %d, falls %d" % (n, res["longest_hang_s"], PASS["tip_level_s"], hs, rec,
                                                    PASS["named_s"], res["pose_set_wrong_n"], res["falls"]))
    elif case in ("pair_touch", "pair_hand", "carried", "slid"):
        foc = sp["focus"] if isinstance(sp["focus"], tuple) else (sp["focus"],)
        ts = [m["named_t"].get(n) for n in foc]
        rec = max(ts) if all(t is not None for t in ts) else None
        # (e25 14) the pass mark is "no pose SET onto another body": the sets the run sent, against the truth. The
        # samples (a believed pose on another's body) also count a carried robot's old pose in the seconds before any
        # picture of the move has arrived; they are reported, not judged
        ok = rec is not None and rec <= PASS["named_s"] and res["pose_set_wrong_n"] == 0 and res["falls"] == 0
        why.append("named after %s s (pass: %.0f s); poses SET onto another body: %d of %d sets; a believed pose on "
                   "another body: %d samples of 0.5 s; falls %d" % (ts, PASS["named_s"], res["pose_set_wrong_n"],
                                                                     res["pose_sets"], res["wrong_body_n"], res["falls"]))
    elif case == "corner_noroom":
        rt = m.get("risky_turns", 0)
        res["risky_turns"] = rt
        hf = sum(1 for e in getattr(s, "e25log", []) if e.get("what") == "hung" and e.get("robot") == "Center")
        res["hangs_focus"] = hf
        ok = m["corner_min"]["Center"] >= 0.0 and hf == 0 and res["falls"] == 0 and rt == 0
        why.append("Center's nearest corner to the edge %.1f cm (pass: 0 or more), turns on the spot within %.1f cm of "
                   "an edge: %d (pass: 0), Center's hangs %d, falls %d" % (m["corner_min"]["Center"], RISK_TURN_CM, rt,
                                                                          hf, res["falls"]))
    elif case == "lost_long":
        diag = math.hypot(s.board[2] - s.board[0], s.board[3] - s.board[1])
        drv = [stages[n]["driving"] for n in s.names if n != "Right"]
        ok = m["ext_max"]["Right"] <= diag and m["unc_max"]["Right"] <= diag and min(drv) >= PASS["drive_pct"] and \
            m["stand_max"]["Right"] <= PASS["stand_s"]
        why.append("Right's shape reached %.0f cm, doubt %.0f cm (pass: %.0f); found robots drove %s %% (pass: %.0f); "
                   "Right's longest stand %.0f s (pass: %.0f)" % (m["ext_max"]["Right"], m["unc_max"]["Right"], diag, drv,
                                                                  PASS["drive_pct"], m["stand_max"]["Right"],
                                                                  PASS["stand_s"]))
    elif case == "slow_pi":
        pct = 100.0 * wd / max(1, moves)
        res["cut_pct"] = round(pct, 1)
        # (e25b, the audit's F5: contacts 0 before, 10 after on seed 2, still a PASS) body contacts count too
        ok = pct < PASS["cut_pct"] and res["contacts"] == 0 and res["falls"] == 0
        why.append("%d of %d moves cut by the watchdog = %.1f %% (pass: under %.0f %%), body contacts %d (%.0f s; pass: "
                   "0), falls %d" % (wd, moves, pct, PASS["cut_pct"], res["contacts"], res["contact_s"], res["falls"]))
    else:
        ok = None
    res["pass"], res["why"], res["recover_s"] = ok, "; ".join(why), rec
    return res


def run_case(case, seed, out, hours=None, fw=None, code=None, env=None, site="home"):
    t0 = time.time()
    s = make_sim(case, seed, hours, fw, code, env, site)
    summ = s.run()
    res = result(s, summ, time.time() - t0)
    if out:
        os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
        with open(out + ".tmp", "w") as f:
            json.dump(res, f, default=str)
        os.replace(out + ".tmp", out)
    return res


def seeds_of(specs):
    out = []
    for part in specs.split(","):
        if "-" in part:
            a, b = part.split("-")
            out.extend(range(int(a), int(b) + 1))
        else:
            out.append(int(part))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=("list", "run", "queue", "table"))
    ap.add_argument("args", nargs="*")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--seeds", default="1-3")
    ap.add_argument("--cases", default="all")
    ap.add_argument("--hours", type=float, default=None)
    ap.add_argument("--fw", default=None, help="the robots' firmware, e.g. 2026-11-05d (home now) or 2026-12-04e25")
    ap.add_argument("--code", default=None, help="another tools/fleet folder (the code under test)")
    ap.add_argument("--out", default="")
    ap.add_argument("--env", action="append", default=[], metavar="NAME=VALUE")
    ap.add_argument("--tag", default="")
    ap.add_argument("--site", default="home", choices=("home", "school"),
                    help="(e27) the board and tracking: home (122 x 122 cm, lights) or school (396 x 168 cm, roof tags, "
                         "the school23 stand-in's camera losses)")
    a = ap.parse_args(argv)
    env = dict(e.split("=", 1) for e in a.env)
    if a.what == "list":
        print("\n".join(case_names()))
        return 0
    if a.what == "run":
        case = a.args[0]
        out = os.path.join(a.out, "%s%s-%d.json" % (case, a.tag, a.seed)) if a.out else ""
        r = run_case(case, a.seed, out, a.hours, a.fw, a.code, env, a.site)
        print("%s seed %d: %s  %s  (%.0f s)" % (case, a.seed, {True: "PASS", False: "FAIL", None: "-"}[r["pass"]],
                                                 r["why"], r["secs"]))
        print("  stages (all robots): %s; falls %d hangs %d contacts %d ambiguity %.0f s" % (
            r["stages_all"], r["falls"], r["hangs"], r["contacts"], r["ambiguity_s"]))
        return 0
    if a.what == "queue":
        import subprocess
        cases = case_names() if a.cases == "all" else a.cases.split(",")
        for case in cases:
            for sd in seeds_of(a.seeds):
                out = os.path.join(a.out, "%s%s-%d.json" % (case, a.tag, sd))
                if os.path.exists(out):
                    continue
                cmd = [sys.executable, os.path.abspath(__file__), "run", case, "--seed", str(sd), "--out", a.out]
                for k, v in (("--fw", a.fw), ("--code", a.code), ("--tag", a.tag), ("--site", a.site)):
                    if v:
                        cmd += [k, v]
                if a.hours:
                    cmd += ["--hours", str(a.hours)]
                for e in a.env:
                    cmd += ["--env", e]
                p = subprocess.run(cmd, capture_output=True, text=True)
                print((p.stdout.strip() or p.stderr.strip()[-600:]), flush=True)
        return 0
    if a.what == "table":
        for d in a.args:
            rows = {}
            for f in sorted(os.listdir(d)):
                if f.endswith(".json"):
                    r = json.load(open(os.path.join(d, f)))
                    rows.setdefault(r["case"], []).append(r)
            print("== %s" % d)
            for case, rs in rows.items():
                print("%-16s pass %d/%d  recover %s  falls %d hangs %d contacts %d amb %.0f s  driving %.0f %% rescue "
                      "%.0f %% held %.0f %% idle %.0f %%" % (
                          case, sum(1 for r in rs if r["pass"]), len(rs), [r["recover_s"] for r in rs],
                          sum(r["falls"] for r in rs), sum(r["hangs"] for r in rs), sum(r["contacts"] for r in rs),
                          sum(r["ambiguity_s"] for r in rs), sum(r["stages_all"]["driving"] for r in rs) / len(rs),
                          sum(r["stages_all"]["self-rescue"] for r in rs) / len(rs),
                          sum(r["stages_all"]["held"] for r in rs) / len(rs),
                          sum(r["stages_all"]["idle"] for r in rs) / len(rs)))
        return 0


if __name__ == "__main__":
    sys.exit(main())
