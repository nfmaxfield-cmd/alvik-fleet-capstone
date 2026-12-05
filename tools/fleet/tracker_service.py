#!/usr/bin/env python3
"""e26 tracking (the tracking audit's design B): the parts the free-roam controller calls for every fix and every robot
row. Each is behind its Safety-group switch (the old way one value away):

  IdentityAuthority  (MIRLT_ID_AUTHORITY=one; F3: nine correction paths each trusted the tracking layer's name) ONE
                     gate every pose set and every fix forwarded passes. A name is PROVEN by the robot's own motion: every
                     WINDOW_S the camera track the layer names n is compared with robot n's own wheels over the same
                     moments (how far each moved: rotation-free, so a wrong own heading does not matter). The camera
                     track moving while n's wheels say otherwise counts against the name; both moving alike counts for
                     it; a still camera track while the wheels turn is a slip or a hang, not identity evidence. A hand
                     move, a lift, a restart or a jump while the wheels stood (a kidnap) RESETS the name: unproven until
                     its own motion (or a light, a click) proves it again. Two tracks whose motion fits the OTHER robot's
                     wheels are a swap: both names are re-seeded on the right tracks (the layer's name_proven).
  blind_err          (MIRLT_DRIFT_MODEL=record; N10) the 99 % error a robot's own pose may have after d cm driven since
                     its last fix: its own measured odometry record (odo_trust: base + per_cm x d, x k_cal), not the
                     correction sizes the e25b drift rate learned from (15-20 x too high on 4 Dec).
  path_clear         (MIRLT_BLIND_PATH=path) the safe blind distance along the planned path: at every sample of the
                     rest of its committed path, blind_err(driven blind so far + along the path) + half the diagonal +
                     the stopping distance stays inside the room to the edge and to every other robot. While it does, a
                     late fix or a dropout changes nothing.
  HeadingLegCheck    (MIRLT_HEADING_LEG_CHECK=1; N3, school yaw jumps) the camera's track over the last LEG_CM of a
                     drive gives the way the robot really goes; its own heading further off it than the track's own noise
                     allows (3 sds of a line through the camera's noise over that length, at least HEAD_MIN_DEG) is
                     re-set from the track, while it keeps driving.

The tracking audit's separate tracking PROCESS (fixes read at camera rate, forwarded as they arrive) is modelled in the
simulator (e26_sim layout tracker="separate") but not built: after e26's loop fixes the planner's pass is about 0.05 s
(simulator; estimate until the Pi bench), so fixes forwarded from the loop are 0.4 s old (see the e26 report).

Version / changelog:
  tracker-service-2026-12-05e26  first version.
"""
import math
from collections import deque

VERSION = "tracker-service-2026-12-05e26"

WINDOW_S = 2.0       # the motion compared over this long (CHOSEN: a 5 cm/s robot moves 10 cm, 2.5 x the camera's 99 %
                     # noise; DOE: yes, with MOVE_CM: swaps caught against unproven time)
STEP_S = 0.5         # a comparison this often (CHOSEN; no DOE: sets only how quickly evidence adds up)
MOVE_CM = 4.0        # a track "moved" over a window when the median spots moved this far: the camera's 99 % noise of one
                     # fix is 3.9 cm (tracking audit), the median of a window's fixes is steadier. DERIVED
MATCH_FRAC = 0.35    # two movements agree when their lengths differ by under max(MATCH_MIN_CM, this x the longer):
MATCH_MIN_CM = 2.5   # the wheels' scale error (+-3 %) and slips (a third of a move at most, 4 Dec slips.csv) inside it.
                     # CHOSEN; DOE: yes (with WINDOW_S)
SCORE_MAX = 4        # evidence kept (windows): a proven name needs two net matches after a reset, and two net
PROVE_AT = 2         # mismatches unprove it. CHOSEN; DOE: yes (the tracking audit's "identity confidence 0.99 with a
UNPROVE_AT = -2      # margin": swaps caught against waits per hour)
KIDNAP_CM = 12.0     # the camera track this far from where it stood 2 s before, while its wheels stood (twice in a
                     # row): moved by a hand, or the name went to another body. 3 x the camera's 99 % noise of one fix
                     # (3.9 cm). DERIVED
STILL_CM = 1.0       # its own pose moved under this in the last WINDOW_S: standing (freeroam_core.STAND_CM)
V_TOP_CMS = 14.0     # the wheels' top speed (12.5 cm/s, freeroam_fastsim.V_TOP) and a margin: faster own-pose steps are sets
SWAP_N = 2           # a swap pattern seen in this many comparisons (of an unproven name) before the names are swapped.
                     # CHOSEN; DOE: yes (with WINDOW_S)


class IdentityAuthority:
    def __init__(self, names, log=None, seed=None):
        self.names = list(names)
        self.fx = {n: deque() for n in names}     # (t, x, y) fixes the layer named n
        self.own = {n: deque() for n in names}    # (t, x, y) robot n's own pose
        self.score = {n: SCORE_MAX for n in names}
        self.proven = {n: True for n in names}    # the start named them (lights / tags / the start's find)
        self.why = {n: "named at the start" for n in names}
        self.next_t = {n: 0.0 for n in names}
        self.far = {n: 0 for n in names}
        self.log = log
        self.seed = seed                          # seed(name, t, x, y, why): the tracking layer's name_proven
        self.raw_last = {}
        self.swap_ev = {}
        self.counts = dict(resets=0, unproven=0, proven=0, swaps=0, kidnaps=0, refused=0, matches=0, mismatches=0)
        self.last = {}

    # -- inputs -------------------------------------------------------------------------------------------------------
    def own_pose(self, n, t, x, y):
        """Robot n's own pose: kept as an ODOMETER track (its wheels' motion only): a step larger than its wheels could
        drive in the time (V_TOP_CMS x max(dt, 0.3 s) + 0.5 cm: rows of one pass may share a time) is a pose set or a fix blended in, not motion, and is left out."""
        q = self.own.get(n)
        if q is None:
            return
        raw = self.raw_last.get(n)
        self.raw_last[n] = (t, x, y)
        if q and raw is not None:
            dx, dy, dt = x - raw[1], y - raw[2], max(0.0, t - raw[0])
            if math.hypot(dx, dy) > V_TOP_CMS * max(dt, 0.3) + 0.5:     # rows can arrive together, one time
                dx = dy = 0.0
            x, y = q[-1][1] + dx, q[-1][2] + dy
        q.append((t, x, y))
        while q and q[0][0] < t - 3 * WINDOW_S:
            q.popleft()

    def fix(self, n, t, x, y):
        q = self.fx.get(n)
        if q is None:
            return None
        q.append((t, x, y))
        while q and q[0][0] < t - 3 * WINDOW_S:
            q.popleft()
        # a kidnap: the camera track jumped from where it stood a moment ago, twice in a row, while its wheels stood
        o = self._cam_at(n, t - 2.0, half=0.5) if len([1 for q in self.fx[n] if q[0] <= t - 1.5]) >= 2 else None
        if o is not None and self._still(n, t):
            if math.hypot(x - o[0], y - o[1]) > KIDNAP_CM:
                self.far[n] += 1
                if self.far[n] == 2:
                    self.counts["kidnaps"] += 1
                    self.reset(n, t, "a jump of %.0f cm while its wheels stood (a hand)" % math.hypot(x - o[0], y - o[1]))
                    return "kidnap"
            else:
                self.far[n] = 0
        else:
            self.far[n] = 0
        if t >= self.next_t[n]:
            self.next_t[n] = t + STEP_S
            self._compare(n, t)
        return None

    def reset(self, n, t, why):
        """A hand move, a lift, a restart: the evidence so far no longer counts (score 0). The name is not BLOCKED by a
        reset alone (the e25b body checks and proofs still name it, as before); it is blocked once its own motion
        disagrees with its camera track (the score falls to UNPROVE_AT), and proven again by agreeing motion or a
        physical proof. (e26: blocking every reset name until motion proved it left carried robots unnamed in the
        simulator: carry_edge 3 / 8, pair_hand 2 / 8, against e25b's 5 / 8 and 6 / 8.)"""
        if n not in self.score:
            return
        self.counts["resets"] += 1
        self.score[n] = 0
        self.why[n] = "reset: " + why
        self._log(n, t, "name reset to evidence", why)

    def prove(self, n, t, why):
        """A physical proof (light, click, a drive the camera saw): proven now."""
        if n not in self.score:
            return
        if not self.proven[n]:
            self.counts["proven"] += 1
            self._log(n, t, "name proven", why)
        self.proven[n] = True
        self.score[n] = max(self.score[n], PROVE_AT)
        self.why[n] = why

    def ok(self, n):
        return self.proven.get(n, True)

    # -- the comparison -----------------------------------------------------------------------------------------------
    def _own_at(self, n, t):
        q = self.own.get(n)
        if not q:
            return None
        if t <= q[0][0]:
            return q[0][1:] if q[0][0] - t < 0.3 else None
        if t >= q[-1][0]:
            return q[-1][1:] if t - q[-1][0] < 0.6 else None
        prev = q[0]
        for e in q:
            if e[0] >= t:
                f = (t - prev[0]) / max(1e-6, e[0] - prev[0])
                return (prev[1] + f * (e[1] - prev[1]), prev[2] + f * (e[2] - prev[2]))
            prev = e
        return None

    def _still(self, n, t):
        a, b = self._own_at(n, t - WINDOW_S), self._own_at(n, t)
        return a is not None and b is not None and math.hypot(b[0] - a[0], b[1] - a[1]) < STILL_CM

    def _cam_at(self, n, t, half=0.4):
        xs = [(x, y) for (tt, x, y) in self.fx[n] if abs(tt - t) <= half]
        if len(xs) < 1:
            return None
        xs_ = sorted(p[0] for p in xs)
        ys_ = sorted(p[1] for p in xs)
        return xs_[len(xs_) // 2], ys_[len(ys_) // 2]

    def _moves(self, n, t):
        """(camera track's movement, robot n's own movement) over the last WINDOW_S, cm; None where unknown."""
        t0 = t - WINDOW_S
        c0, c1 = self._cam_at(n, t0), self._cam_at(n, t)
        o0, o1 = self._own_at(n, t0), self._own_at(n, t)
        dc = math.hypot(c1[0] - c0[0], c1[1] - c0[1]) if (c0 and c1) else None
        dw = math.hypot(o1[0] - o0[0], o1[1] - o0[1]) if (o0 and o1) else None
        return dc, dw

    @staticmethod
    def _agree(a, b):
        return abs(a - b) <= max(MATCH_MIN_CM, MATCH_FRAC * max(a, b))

    def _compare(self, n, t):
        dc, dw = self._moves(n, t)
        if dc is None or dw is None:
            return
        self.last[n] = (round(t, 2), round(dc, 1), round(dw, 1))
        if dc < MOVE_CM and dw < MOVE_CM:
            return                                   # nothing moved: no evidence
        if dc < MOVE_CM <= dw:
            return                                   # wheels turned, the body did not: a slip or a hang, not identity
        if self._agree(dc, dw):
            self.counts["matches"] += 1
            self.score[n] = min(SCORE_MAX, self.score[n] + 1)
            if not self.proven[n] and self.score[n] >= PROVE_AT:
                self.prove(n, t, "its camera track moved as its wheels did (%.1f / %.1f cm)" % (dc, dw))
            return
        self.counts["mismatches"] += 1
        self.score[n] = max(-SCORE_MAX, self.score[n] - 1)
        if self.proven[n] and self.score[n] <= UNPROVE_AT:
            self.counts["unproven"] += 1
            self.proven[n] = False
            self.why[n] = "its camera track moved %.1f cm while its wheels moved %.1f cm" % (dc, dw)
            self._log(n, t, "name unproven", self.why[n])
        # a swap: does this track move as another robot's wheels did, and that robot's track as these wheels?
        if self.proven[n]:
            return
        for m in self.names:
            if m == n:
                continue
            dcm, dwm = self._moves(m, t)
            if dcm is None or dwm is None or dwm < MOVE_CM:
                continue
            if self._agree(dc, dwm) and (dcm is not None and (dw < MOVE_CM and dcm < MOVE_CM or self._agree(dcm, dw))):
                cn, cm = self._cam_at(n, t), self._cam_at(m, t)
                if cn is None or cm is None:
                    continue
                k_ = tuple(sorted((n, m)))
                self.swap_ev[k_] = self.swap_ev.get(k_, 0) + 1
                if self.swap_ev[k_] < SWAP_N:
                    continue
                self.swap_ev[k_] = 0
                self.counts["swaps"] += 1
                self._log(n, t, "swap with %s" % m, "track %s moved %.1f cm as %s's wheels %.1f cm" % (n, dc, m, dwm))
                if self.seed is not None:
                    try:
                        self.seed(m, t, cn[0], cn[1], "identity authority: its own motion (swap)")
                        self.seed(n, t, cm[0], cm[1], "identity authority: its own motion (swap)")
                    except Exception:      # noqa: BLE001
                        pass
                for k, nm in ((n, m), (m, n)):
                    self.fx[k].clear()
                    self.score[k] = 0
                    self.proven[k] = False
                    self.why[k] = "swapped with %s: proving again" % nm
                return

    def _log(self, n, t, what, why):
        if self.log is not None:
            try:
                self.log(n, t, what, why)
            except Exception:      # noqa: BLE001
                pass

    def summary(self):
        return dict(version=VERSION, counts=dict(self.counts), proven=dict(self.proven), why=dict(self.why))


# -- the drift record and the safe blind distance -----------------------------------------------------------------------
def blind_err(trust, d_cm):
    """99 % error (cm) of a robot's own pose after d_cm driven since its last fix, from its odometry record (odo_trust:
    the 95th-percentile model x k_cal, the model's own coverage check)."""
    try:
        base, per, _ps, _pc, _n = trust.fit()
        k = max(1.0, float(getattr(trust, "k_cal", 1.0)))
        return k * (base + per * max(0.0, d_cm))
    except Exception:      # noqa: BLE001
        return 2.0 + 0.07 * max(0.0, d_cm)        # odo_trust's prior (calibration-run data)


def stop_cm(v, accel=20.0, react=0.05):
    """Stopping distance at v cm/s: the firmware's drive_accel (20 cm/s per s, freeroam_core.ACCEL) plus one reaction
    step. ESTIMATE until the stop-distance bench (planning audit: measure per speed)."""
    v = max(0.0, v)
    return v * react + v * v / (2.0 * accel)


def path_clear(points, d0, err_fn, room_fn, v, half):
    """points: [(x, y, s_along)] of the rest of the committed path; d0: cm driven blind so far. True when at every
    point err_fn(d0 + s) + half + stop_cm(v) <= room_fn(x, y)."""
    sc = stop_cm(v)
    for x, y, s in points:
        if err_fn(d0 + s) + half + sc > room_fn(x, y):
            return False
    return True


# -- the site margin from an accepted fall risk (Nick, 5 Dec 05:50, answer 1) ---------------------------------------
CAM_MIX = ((0.92, 0.45), (0.08, 1.9))   # the camera's measured error per coordinate as a two-part normal mixture:
                                        # median 0.6 cm, 99 % 3.9 cm from the true middle (tracking audit; e26_sim S2)


def _tail(m, mix=CAM_MIX):
    """P(the error toward the edge > m cm), one-sided, for the mixture."""
    return sum(w * 0.5 * math.erfc(m / (sd * math.sqrt(2.0))) for w, sd in mix)


def edge_margin_cm(risk=0.001, v=5.0, half=6.72, extra_sd=0.0):
    """The distance a robot's middle keeps from a drop edge so that, per approach, the chance its true body passes the
    edge is about `risk`: half its diagonal + the error toward the edge exceeded with probability `risk` (the camera's
    measured mixture, widened by extra_sd: its blind growth, combined as independent) + its stopping distance at v
    (stop_cm: an ESTIMATE until the stop bench)."""
    mix = tuple((w, math.hypot(sd, extra_sd)) for w, sd in CAM_MIX)
    lo, hi = 0.0, 60.0
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if _tail(mid, mix) > risk:
            lo = mid
        else:
            hi = mid
    return half + hi + stop_cm(v)


# -- the heading check from the camera's track -----------------------------------------------------------------------
LEG_CM = 6.0          # the track over the last this many cm of a drive (the tracking audit: "the first 5-10 cm of the
                      # next leg"). DERIVED from the noise: over 6 cm, ~5 fixes, the line's heading sd is about 4-5 deg
HEAD_MIN_DEG = 8.0    # never re-set for less (the gyro's own error after a 90 deg turn is ~1.3 deg, the camera's line
                      # over 8 cm ~3.5 deg sd). CHOSEN as about 2 x the line's sd; DOE: no (a noise floor)


def track_heading(pts):
    """Least-squares direction (deg) of a list of (x, y) in time order and its sd (deg) from the residuals; None when
    the points span under 0.75 x LEG_CM."""
    n = len(pts)
    if n < 3:
        return None
    mx = sum(p[0] for p in pts) / n
    my = sum(p[1] for p in pts) / n
    sxx = sum((p[0] - mx) ** 2 for p in pts)
    syy = sum((p[1] - my) ** 2 for p in pts)
    sxy = sum((p[0] - mx) * (p[1] - my) for p in pts)
    ang = 0.5 * math.atan2(2 * sxy, sxx - syy)
    ux, uy = math.cos(ang), math.sin(ang)
    if (pts[-1][0] - pts[0][0]) * ux + (pts[-1][1] - pts[0][1]) * uy < 0:
        ux, uy, ang = -ux, -uy, ang + math.pi
    span = (pts[-1][0] - pts[0][0]) * ux + (pts[-1][1] - pts[0][1]) * uy
    if span < 0.75 * LEG_CM:
        return None
    res = [-(p[0] - mx) * uy + (p[1] - my) * ux for p in pts]
    s_res = math.sqrt(sum(r * r for r in res) / max(1, n - 2))
    sd = math.degrees(math.atan2(s_res * math.sqrt(12.0 / n), span))
    return (math.degrees(ang) + 180.0) % 360.0 - 180.0, sd
