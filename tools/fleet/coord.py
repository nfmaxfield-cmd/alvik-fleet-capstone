#!/usr/bin/env python3
"""Coordination strategies for free roam (coord analysis, Nick 10 Dec: "If we can get continuous full speed movement
over a period of time, that's a win. Continuous is more important than speed.").

The planner (freeroam_core) books each robot's next constant-curvature piece as a space-time reservation and checks it
against the edge rule and everyone else's reservations (curve_ok). This module only decides WHICH pieces a robot tries
first; everything under it (the edge rule, the reservations, the fallbacks, the reflex, never still, rejoin) is the
same code. A candidate that does not fit is skipped; when none fits, the planner's own menu takes over for that piece
(that is also how a robot knocked off its route gets back: its next pieces aim back at the route from where it is).

Strategies (switch MIRLT_COORD, read through safety_group):
  menu    the planner's balanced menu (before this build; the default)
  spread  free but coordinated: a fan of pieces scored by the room their end leaves to the others' booked ends and the
          edges, and by how rarely that part of the board was visited; tried best first
  train   one shared loop (a rounded square INSET cm in from the edges, 20 cm), every robot the same way round; spacing kept by
          speed alone: a robot closer than GAP_OK of the even share to the one ahead slows, never stops
  lanes   each robot its own small circle (LANE_R) in its own corner: no shared ground at all
  pvd     path-velocity decomposition: each robot its own route (three ellipses turned 60 deg apart: they cross), the
          paths are fixed and the robots coordinate by speed along them only (full speed first, then slower, as the
          others' reservations allow)

Pieces follow a route by pursuit: the arc from where the piece starts through the route point LOOK_CM ahead (further
ahead when it is off the route, so it merges back smoothly), at most PIECE_CM long; a target behind it turns it round on
a TURN_R arc first.

Version / changelog:
  coord-2026-12-10e31 (e31; the e30 home run of 10 Dec evening) train: (MIRLT_LOOP_INSET) the loop and its lanes sit as
                     far in as the edge rule needs for a loop piece at the robots' measured doubt (reinset: the 90th
                     percentile of the planner's need_cm over the last 2 minutes, between INSET and INSET_MAX);
                     (MIRLT_TRAIN_SLOTS) clock-hand slots (slot_err): evenly spaced slots carried round by the robots
                     that drive, a robot ahead of its slot slowed, a joining one aiming further along toward its slot,
                     and a robot that stands neither holds the slots back nor slows the one behind it.
  coord-2026-12-10e30 (e30) train lanes (MIRLT_TRAIN_LANES): the shared loop has inner lanes (TRAIN_LANES cm further
                     in); a robot whose loop piece is refused (the edge rule at its doubt, or a robot standing or slow
                     ahead) takes the same pursuit on the nearest inner lane that fits (a way round, kept inside the
                     inset), and back on the loop as soon as the loop piece fits again; last, a short slow pursuit that
                     never gets nearer an edge or a robot (relaxed like the planner's escape) instead of the menu's search.
  coord-2026-12-10b  the train loop 20 cm in (was 24: the inset sweep).
  coord-2026-12-10a  first version (coord analysis, branch coord); spread scores a piece that ends looking at a
                     camera suspect (MIRLT_PHANTOM_CHECK) higher.
"""
import math

import numpy as np

VERSION = "coord-2026-12-10e31"
STRATEGIES = ("menu", "spread", "train", "lanes", "pvd")

INSET = 20.0        # chosen from the coord analysis' sweep (train, fixes on, 16-32 cm, 3 seeds x 20 min each): 20 cm drove
                    # most (60.5 %) with no fall in its runs; 24 (the first guess) 50.4 %. DOE: yes, a longer one (the
                    # seeds vary +-8 points; falls are too rare in 1 h to set the margin from them)
LOOP_RC = 30.0      # chosen: the loop's corner radius (v_cap at r=30 is 10.6 cm/s, over the 10 cm/s accuracy cap,
                    # so the corners cost no speed). DOE: no (any radius over ~27 cm is full speed)
LANE_R = 13.0       # chosen: each lane circle's radius (the most the 4 ft board allows three apart). DOE: no (geometry)
LANE_INSET = 20.0   # chosen: lane circles' outer side this far in. DOE: with INSET
PVD_A, PVD_B = 38.0, 22.0   # chosen: the pvd ellipses' half axes (tip radius B^2/A = 12.7 cm). DOE: no (geometry)
LOOK_CM = 16.0      # chosen: pursuit look-ahead on the route. DOE: yes (tracking error against wobble), small effect
PIECE_CM = 14.0     # chosen: longest route piece (about 1.4 s at 10 cm/s; the horizon queues 2-4). DOE: yes, with
                    # the horizon (Pi cost per second against how fast a robot reacts to a new reservation)
TURN_R = 12.0       # chosen: the turn-round arc's radius when the route point is behind. DOE: no
K_MAX = 1.0 / 10.0  # the tightest pursuit curvature (the loop-away radius LOOP_R = 10). Not chosen
GAP_OK = 0.85       # chosen (train): full speed while the gap ahead is at least this share of the even spacing.
                    # DOE: yes (spacing wobble against speed)
GAP_MIN_CM = 26.0   # chosen (train): the speed factor reaches its floor at this gap (PLAN_CC 17.4 + 2 piece margins).
SPEED_LADDER = (1.0, 0.7, 0.45, 0.25)   # chosen: speeds tried when the full-speed piece meets a reservation
SPREAD_K = (0.0, 1 / 60.0, -1 / 60.0, 1 / 30.0, -1 / 30.0, 1 / 18.0, -1 / 18.0, 1 / 12.0, -1 / 12.0)
SPREAD_L = (20.0, 32.0)
SPREAD_TRY = 8      # chosen: best-scored spread pieces checked before the menu. DOE: no (Pi cost cap)
CELL_CM = 15.0      # spread's visit grid
TRAIN_LANES = (0.0, 6.0, 12.0, 18.0)   # (e30) chosen: the train's lanes, cm inside the loop. 18 cm = PLAN_CC (17.4)
                    # + a little: on the innermost lane a robot passes one standing on the loop. 6 and 12: the room a doubt
                    # of 6-12 cm more needs (the edge rule's refusals on the loop came at a doubt of 3-8 cm). DOE: yes,
                    # with INSET (lane spacing against passes and edge refusals)
INSET_MAX = 30.0    # (e31) chosen: the derived loop never further in than this (the inner lane 18 cm further still
                    # leaves a 26 cm middle). DOE: no (a bound)
INSET_Q = 0.9       # (e31) chosen: the loop clears the edge rule's need at this share of the robots' doubt. DOE: yes
                    # (with INSET: driving share against edge refusals and falls)
INSET_WIN_S = 120.0  # (e31) chosen: the need samples the inset is set from (2 minutes). DOE: no
INSET_EVERY_S = 10.0  # (e31) how often the inset is looked at; it moves only by 1 cm or more (no wobble). Not chosen
SLOT_MIN_F = 0.4    # (e31) chosen: a robot ahead of its slot is never slowed under this share (never still). DOE: yes
                    # (spacing against driving share)
SLOT_LOOK_MAX = 30.0  # (e31) chosen: a joining robot aims at most this much further along toward its slot. DOE: no
UNBUNCH_CM = 40.0   # (e31) chosen: another robot's middle nearer than this = bunched (the analysis' 40 cm). DOE: yes
UNBUNCH_TRY = 6     # (e31) chosen: unbunching pieces tried (Pi cost). DOE: no
UNBUNCH_V = 6.0     # (e31) chosen: their speed (a short, sure step apart). DOE: no
CRAWL_L, CRAWL_V = 6.0, 3.0   # (e30) chosen: the last-resort pursuit piece (6 cm at 3 cm/s, two seconds). DOE: no
LOOK_BONUS = 12.0   # chosen (spread, MIRLT_PHANTOM_CHECK): score for a piece that ends with a suspect in front. DOE: no


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


class Route:
    """A closed route sampled about every cm: points, arc length, heading (deg) and curvature (1/cm, + = left)."""

    def __init__(self, xy, name=""):
        xy = np.asarray(xy, float)
        self.name = name
        d = np.hypot(*(np.roll(xy, -1, axis=0) - xy).T)
        self.x, self.y = xy[:, 0], xy[:, 1]
        self.s = np.concatenate([[0.0], np.cumsum(d)[:-1]])
        self.L = float(d.sum())
        nx, ny = np.roll(self.x, -1), np.roll(self.y, -1)
        px, py = np.roll(self.x, 1), np.roll(self.y, 1)
        self.h = np.degrees(np.arctan2(ny - py, nx - px))
        dh = np.radians(((np.roll(self.h, -1) - np.roll(self.h, 1)) + 180.0) % 360.0 - 180.0)
        ds = np.roll(self.s, -1) - np.roll(self.s, 1)
        ds = np.where(ds <= 0, ds + self.L, ds)
        self.k = dh / ds

    def idx(self, s):
        return int(np.searchsorted(self.s, s % self.L, side="right") - 1) % len(self.s)

    def at(self, s):
        i = self.idx(s)
        return float(self.x[i]), float(self.y[i]), float(self.h[i]), float(self.k[i])

    def project(self, x, y, h=None, s_hint=None):
        """(s, signed cross error (+ = left of the route), heading error deg or None, distance)."""
        d = np.hypot(self.x - x, self.y - y)
        cost = d.copy()
        if h is not None:
            cost += 0.12 * np.abs((self.h - h + 180.0) % 360.0 - 180.0)   # a crossing (figure 8, pvd): the branch it faces
        if s_hint is not None:
            ds = np.abs((self.s - s_hint + self.L / 2) % self.L - self.L / 2)
            cost += 0.02 * ds
        i = int(np.argmin(cost))
        hr = math.radians(self.h[i])
        e = -math.sin(hr) * (x - self.x[i]) + math.cos(hr) * (y - self.y[i])
        dh = None if h is None else wrap180(h - self.h[i])
        return float(self.s[i]), e, dh, float(d[i])

    def min_edge(self, rect):
        x0, y0, x1, y1 = rect
        return float(np.min(np.minimum.reduce([self.x - x0, x1 - self.x, self.y - y0, y1 - self.y])))


def rounded_rect(rect, inset, rc, ccw=True, step=1.0):
    x0, y0, x1, y1 = rect
    a0, b0, a1, b1 = x0 + inset, y0 + inset, x1 - inset, y1 - inset
    rc = min(rc, (a1 - a0) / 2 - 0.5, (b1 - b0) / 2 - 0.5)
    pts = []
    # counter-clockwise from the bottom side's start
    corners = [(a1 - rc, b0 + rc, -90.0), (a1 - rc, b1 - rc, 0.0), (a0 + rc, b1 - rc, 90.0), (a0 + rc, b0 + rc, 180.0)]
    starts = [(a0 + rc, b0), (a1, b0 + rc), (a1 - rc, b1), (a0, b1 - rc)]
    for (sx, sy), (cx, cy, ang0) in zip(starts, corners):
        ex, ey = cx + rc * math.cos(math.radians(ang0)), cy + rc * math.sin(math.radians(ang0))
        n = max(1, int(math.hypot(ex - sx, ey - sy) / step))
        pts += [(sx + (ex - sx) * j / n, sy + (ey - sy) * j / n) for j in range(n)]
        m = max(4, int(rc * math.pi / 2 / step))
        pts += [(cx + rc * math.cos(math.radians(ang0 + 90.0 * j / m)), cy + rc * math.sin(math.radians(ang0 + 90.0 * j / m)))
                for j in range(m)]
    if not ccw:
        pts = pts[::-1]
    return pts


def ellipse(cx, cy, a, b, rot_deg=0.0, ccw=True, step=1.0):
    n = int(2 * math.pi * max(a, b) / step) + 8
    t = np.linspace(0, 2 * math.pi, n, endpoint=False)
    if not ccw:
        t = -t
    c, s = math.cos(math.radians(rot_deg)), math.sin(math.radians(rot_deg))
    ex, ey = a * np.cos(t), b * np.sin(t)
    return np.column_stack([cx + c * ex - s * ey, cy + s * ex + c * ey])


def routes_for(strategy, rect, names):
    """{robot name: Route} for a route strategy (names in the run's order)."""
    x0, y0, x1, y1 = rect
    W, H = x1 - x0, y1 - y0
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    if strategy == "train":
        r = Route(rounded_rect(rect, INSET, LOOP_RC), "loop")
        return {n: r for n in names}
    if strategy == "lanes":
        ic = LANE_INSET + LANE_R
        cs = [(x0 + ic, y0 + ic), (x1 - ic, y0 + ic), (cx, y1 - ic)]
        return {n: Route(ellipse(*cs[i % 3], LANE_R, LANE_R), "lane%d" % i) for i, n in enumerate(names)}
    if strategy == "pvd":
        return {n: Route(ellipse(cx, cy, PVD_A, PVD_B, 60.0 * i, ccw=(i % 2 == 0)), "ellipse%d" % i)
                for i, n in enumerate(names)}
    return {}


class Coordinator:
    """One per controller: the strategy's routes and the candidate pieces for a robot."""

    def __init__(self, strategy, rect, names, lanes=False, inset_derived=False, slots=False):
        self.strategy = strategy
        self.rect = tuple(float(v) for v in getattr(rect, "board", rect)[:4])   # a proven workspace: its board outline
        self.names = list(names)
        self.routes = routes_for(strategy, self.rect, self.names)
        self.lanes_on = lanes
        self.inset = INSET          # (e31, MIRLT_LOOP_INSET) the train loop's inset now
        self.inset_derived = bool(inset_derived) and strategy == "train"
        self.slots = bool(slots) and strategy == "train"
        self.need_rec = []          # (e31) (t, the edge rule's need for a loop piece) of robots not lost
        self.t_inset = None
        self.inset_log = []         # (e31) (t, inset) each change
        self.lanes = []             # (e30, MIRLT_TRAIN_LANES) the loop's inner lanes, the loop itself first
        if strategy == "train" and lanes:
            self.lanes = [Route(rounded_rect(self.rect, INSET + o, max(10.5, LOOP_RC - o)), "loop+%g" % o)
                          for o in TRAIN_LANES]
        self.s_hint = {}
        self.visits = {}
        self.counts = {}

    def _c(self, k):
        self.counts[k] = self.counts.get(k, 0) + 1

    # -- (e31, MIRLT_LOOP_INSET) the loop as far in as the edge rule needs ---------------------------------------------
    def note_need_val(self, t, need):
        """(the controller, for each loop piece it checks) what the edge rule needs at that piece's loop disc."""
        if not self.inset_derived:
            return
        self.need_rec.append((t, float(need)))
        if len(self.need_rec) > 3000:
            del self.need_rec[:1000]

    def reinset(self, ctl):
        """Every INSET_EVERY_S: the loop's inset = the INSET_Q quantile of the need samples of the last INSET_WIN_S
        (at least 30), rounded up to 0.5 cm, between INSET and INSET_MAX; rebuilt (loop and lanes) when it moves 1 cm or
        more."""
        if not self.inset_derived:
            return
        t = ctl.t
        if self.t_inset is not None and t - self.t_inset < INSET_EVERY_S:
            return
        self.t_inset = t
        v = sorted(n for (tt, n) in self.need_rec if t - tt <= INSET_WIN_S)
        if len(v) < 30:
            return
        q = v[min(len(v) - 1, int(INSET_Q * (len(v) - 1)))]
        new = min(INSET_MAX, max(INSET, math.ceil(2.0 * q) / 2.0))
        if abs(new - self.inset) < 1.0:
            return
        self.inset = new
        self.routes = {n: Route(rounded_rect(self.rect, new, LOOP_RC), "loop") for n in self.names}
        if self.lanes_on:
            self.lanes = [Route(rounded_rect(self.rect, new + o, max(10.5, LOOP_RC - o)), "loop+%g" % o)
                          for o in TRAIN_LANES]
        self.s_hint = {}
        self.inset_log.append((round(t, 1), new))
        self._c("reinset")
        ev = getattr(ctl, "event", None)
        if ev is not None:
            try:
                ev(None, "loop inset", "the shared loop now %.1f cm in (the edge rule's need for a loop piece at the "
                   "robots' doubt, %d%% of the last %.0f s: %.1f cm)" % (new, int(100 * INSET_Q), INSET_WIN_S, q))
            except Exception:      # noqa: BLE001
                pass

    # -- (e31, MIRLT_TRAIN_SLOTS) clock-hand slots -----------------------------------------------------------------
    @staticmethod
    def _driving(o):
        return o.mode == "move" and o.lost is None and o.__dict__.get("unsure") is None

    def slot_err(self, ctl, r, route):
        """(cm along the loop from r to its slot: > 0 its slot is ahead, the even spacing) or None. The robots in the
        run are taken in their order round the loop; slot k sits k even spacings after a phase that is the circular
        mean of the DRIVING robots' own phases (a robot standing does not hold the slots back)."""
        L = route.L
        sp = {}
        for o in ctl.R.values():
            if o.mode in ("out", "gone"):
                continue
            q = ctl.pos(o)
            if q is None:
                continue
            so, _, _, do = route.project(q[0], q[1], None, self.s_hint.get(o.name))
            sp[o.name] = (so, do, o)
        if r.name not in sp or len(sp) < 2:
            return None
        even = L / len(sp)
        order = sorted(sp, key=lambda n: sp[n][0])
        k = {n: i for i, n in enumerate(order)}
        movers = [n for n in sp if self._driving(sp[n][2]) and sp[n][1] <= 25.0] or list(sp)
        a = [2.0 * math.pi * ((sp[n][0] - k[n] * even) % L) / L for n in movers]
        phi = (math.atan2(sum(math.sin(x) for x in a), sum(math.cos(x) for x in a)) * L / (2.0 * math.pi)) % L
        slot = (phi + k[r.name] * even) % L
        e = (slot - sp[r.name][0] + L / 2.0) % L - L / 2.0
        return e, even

    def slot_factor(self, ctl, r, route):
        se = self.slot_err(ctl, r, route)
        if se is None:
            return 1.0, 0.0
        e, even = se
        if e >= -2.0:
            return 1.0, e
        self._c("slot_slowed")
        return max(SLOT_MIN_F, 1.0 + (e + 2.0) / (0.5 * even)), e

    # -- route strategies ------------------------------------------------------------------------------------------
    def pursuit(self, route, x, y, h, name):
        s, e, dh, d = route.project(x, y, h, self.s_hint.get(name))
        self.s_hint[name] = s
        return self._pursue(route, x, y, h, s, d)

    def _pursue(self, route, x, y, h, s, d, extra=0.0):
        look = LOOK_CM if d < 4.0 else min(45.0, LOOK_CM + 1.0 * d) + extra
        tx, ty, _, _ = route.at(s + look)
        D = math.hypot(tx - x, ty - y)
        al = math.radians(wrap180(math.degrees(math.atan2(ty - y, tx - x)) - h))
        if abs(al) > math.radians(100):
            k = math.copysign(1.0 / TURN_R, al)
            L = min(abs(al) * TURN_R, PIECE_CM)
            return k, L, s, d
        k = 2.0 * math.sin(al) / max(1e-6, D)
        if abs(k) > K_MAX:
            k = math.copysign(K_MAX, k)
        La = D if abs(al) < 1e-4 else abs(al * D / math.sin(al))
        return k, max(4.0, min(PIECE_CM, La)), s, d

    def train_factor(self, ctl, r, route):
        """Spacing by speed: the share of full speed for r from the gap to the robot ahead on the shared loop."""
        p = ctl.pos(r)
        if p is None:
            return 1.0
        s_me, _, _, d_me = route.project(p[0], p[1], ctl.heading(r), self.s_hint.get(r.name))
        ahead = []
        n_on = 1
        for o in ctl.R.values():
            if o is r or o.mode in ("out", "gone"):
                continue
            q = ctl.pos(o)
            if q is None:
                continue
            so, _, _, do = route.project(q[0], q[1], None, self.s_hint.get(o.name))
            if do > 25.0:
                continue
            n_on += 1
            if self.slots and not self._driving(o):
                continue            # (e31) a robot that stands is passed on a lane, not followed at a crawl
            ahead.append((so - s_me) % route.L)
        fs = self.slot_factor(ctl, r, route)[0] if self.slots else 1.0
        if not ahead:
            return fs
        gap = min(ahead)
        even = route.L / n_on
        if gap >= GAP_OK * even:
            return fs
        f = (gap - GAP_MIN_CM) / max(1.0, GAP_OK * even - GAP_MIN_CM)
        return min(fs, max(0.25, min(1.0, f)))

    # -- spread -------------------------------------------------------------------------------------------------
    def visit(self, x, y):
        key = (int(x // CELL_CM), int(y // CELL_CM))
        self.visits[key] = self.visits.get(key, 0) + 1

    def spread_cands(self, ctl, r, x, y, h, arc_at, edge_dist):
        ends = []
        for o in ctl.R.values():
            if o is r or o.mode in ("out", "gone"):
                continue
            q = ctl.pos(o)
            if q is not None:
                ends.append(q)
            tr = getattr(o, "traj", None)
            if tr is not None and getattr(tr, "end", None) is not None:
                ends.append(tr.end)
        pc = ctl.__dict__.get("phantom") if hasattr(ctl, "__dict__") else None
        sus = [q for q in pc.open() if q.state == "suspect"] if pc is not None else []
        sc = []
        for k in SPREAD_K:
            for L in SPREAD_L:
                ex, ey, eh = arc_at(x, y, h, k, L)
                ex, ey = float(ex), float(ey)
                look = 0.0
                if sus:             # (MIRLT_PHANTOM_CHECK) a piece that ends looking at a suspect checks it on the way
                    c_, s_ = math.cos(math.radians(float(eh))), math.sin(math.radians(float(eh)))
                    for q in sus:
                        f_, l_ = (q.x - ex) * c_ + (q.y - ey) * s_, -(q.x - ex) * s_ + (q.y - ey) * c_
                        if 10.0 < f_ < 35.0 and abs(l_) < 5.0:
                            look = LOOK_BONUS
                            break
                room = min([math.hypot(ex - a, ey - b) for a, b in ends] or [80.0])
                ed = edge_dist(ctl.rect, ex, ey)
                v = self.visits.get((int(ex // CELL_CM), int(ey // CELL_CM)), 0)
                score = min(room, 60.0) + 0.6 * min(ed, 35.0) - 2.0 * math.log1p(v) + 0.05 * L + look
                sc.append((score, k, L))
        sc.sort(key=lambda q: -q[0])
        return [(k, L) for _, k, L in sc[:SPREAD_TRY]]

    # -- the candidates ---------------------------------------------------------------------------------------------
    def candidates(self, ctl, r, x, y, h, vfun, arc_at, edge_dist):
        """[(kind, k, L, v, side or None)] to try in order. vfun(k, L): the fastest speed the planner allows there."""
        st = self.strategy
        out = []
        if st == "spread":
            self.visit(x, y)
            for k, L in self.spread_cands(ctl, r, x, y, h, arc_at, edge_dist):
                out.append(("spread", k, L, vfun(k, L), None))
            return out
        if st == "train":
            self.reinset(ctl)
        route = self.routes.get(r.name)
        if route is None:
            return out
        if self.lanes:
            return self.train_lanes(ctl, r, x, y, h, vfun)
        k, L, s, d = self.pursuit(route, x, y, h, r.name)
        v = vfun(k, L)
        f = self.train_factor(ctl, r, route) if st == "train" else 1.0
        _, _, _, k_end = route.at(s + LOOK_CM)
        side = (1 if k_end >= 0 else -1) if (d < 6.0 and abs(k_end) > 1e-3) else None
        kind = "route" if d < 6.0 else "route join"
        for m in SPEED_LADDER:
            vv = v * min(f, m) if m < 1.0 else v * f
            if out and vv >= out[-1][3] - 0.05:
                continue
            out.append((kind, k, L, max(2.0, vv), side))
        out.append((kind, k, max(4.0, L / 2), max(2.0, v * 0.25), side))
        return out

    def train_lanes(self, ctl, r, x, y, h, vfun):
        """(e30, MIRLT_TRAIN_LANES) The train's candidates: the loop piece at the spacing speed; the same pursuit on each
        inner lane (a way round a robot standing or slow ahead, or room for a larger doubt near the edge); the loop piece
        slower; last, a short slow crawl on each lane that may be taken like the planner's escape (relaxed: never nearer
        an edge or a robot, ends clear). [(kind, k, L, v, side, relaxed)]."""
        loop = self.lanes[0]
        f = self.train_factor(ctl, r, loop)
        extra = 0.0
        if self.slots:
            se = self.slot_err(ctl, r, loop)
            extra = max(0.0, min(SLOT_LOOK_MAX, se[0])) if se is not None else 0.0
        out = []
        first = []
        for i, lane in enumerate(self.lanes):
            s, _, _, d = lane.project(x, y, h, self.s_hint.get((r.name, i)))
            self.s_hint[(r.name, i)] = s
            if i == 0:
                self.s_hint[r.name] = s
            # (e31, MIRLT_TRAIN_SLOTS) a joining robot aims further along, toward its slot
            k, L, s, d = self._pursue(lane, x, y, h, s, d, extra if d >= 6.0 else 0.0)
            _, _, _, k_end = lane.at(s + LOOK_CM)
            side = (1 if k_end >= 0 else -1) if (d < 6.0 and abs(k_end) > 1e-3) else None
            v = vfun(k, L)
            kind = ("route" if i == 0 else "route lane") if d < 6.0 else ("route join" if i == 0 else "lane join")
            first.append((kind, k, L, v, side))
            out.append((kind, k, L, max(2.0, v * f), side, False))
        lk, lL, lv, ls = first[0][1], first[0][2], first[0][3], first[0][4]
        for m in SPEED_LADDER[1:]:
            vv = lv * min(f, m)
            if vv < out[0][3] - 0.05:
                out.append((first[0][0], lk, lL, max(2.0, vv), ls, False))
        if self.slots:
            # (e31, MIRLT_TRAIN_SLOTS; the e30 run and the simulator: bunched pairs were in the board's middle, half of
            # them standing while every piece was refused for the other robot) a robot near another one first takes a
            # piece that opens the gap (taken like the escape: never nearer anyone, ends clear), aimed toward the loop
            dn = min([math.hypot(q[0] - x, q[1] - y) for q in (ctl.pos(o) for o in ctl.R.values()
                                                                 if o is not r and o.mode not in ("out", "gone"))
                      if q is not None] or [1e9])
            if dn < UNBUNCH_CM:
                for k, L in self.unbunch_cands(ctl, r, x, y, h):
                    out.append(("unbunch", k, L, max(2.0, min(UNBUNCH_V, vfun(k, L))), None, True))
                self._c("unbunch_tried")
        for kind, k, L, v, side in first:
            out.append(("route crawl", k, min(CRAWL_L, L), min(CRAWL_V, max(2.0, v)), side, True))
        return out

    def unbunch_cands(self, ctl, r, x, y, h):
        """(e31) The fan of pieces (SPREAD_K x SPREAD_L) scored by how far their end is from every other robot (its
        position and its booked end) and how near the loop it is; the best UNBUNCH_TRY."""
        import freeroam_core as FC
        loop = self.lanes[0] if self.lanes else self.routes.get(r.name)
        pts = []
        for o in ctl.R.values():
            if o is r or o.mode in ("out", "gone"):
                continue
            q = ctl.pos(o)
            if q is not None:
                pts.append(q)
            tr = getattr(o, "traj", None)
            if tr is not None and getattr(tr, "end", None) is not None:
                pts.append(tr.end)
        sc = []
        for k in SPREAD_K:
            for L in (12.0, 20.0):
                ex, ey, _ = FC.arc_at(x, y, h, k, L)
                ex, ey = float(ex), float(ey)
                room = min([math.hypot(ex - a, ey - b) for a, b in pts] or [80.0])
                dl = loop.project(ex, ey)[3] if loop is not None else 0.0
                sc.append((min(room, 60.0) - 0.5 * min(dl, 40.0), k, L))
        sc.sort(key=lambda q: -q[0])
        return [(k, L) for _, k, L in sc[:UNBUNCH_TRY]]
