#!/usr/bin/env python3
"""Phantom-object elimination (coord analysis, Nick 10 Dec 14:22): the camera's brick watch reports "new objects" that
are often wood grain (46 in 5 minutes on the e29 home run, 83 % of the failed curve searches). Robots are allowed to
bump objects, so an object the camera reports is checked by the robots instead of being believed:

  1 SUSPECT  a camera object is an unconfirmed suspect: never a keep-out, no cost to the plans while it is unchecked
  2 LOOK     a robot driving with the suspect in front of it (within LOOK_CM, its middle inside the front sensor's
             beam) compares its front reading with where the suspect would be: something there (LOOK_HITS readings)
             = CONFIRMED (a keep-out for every robot, as before); clear (LOOK_CLEARS readings from LOOK_MIN_CM or
             further) = it passed the look; in an area where the camera's objects have been phantoms (AREA_TRUST) the
             look alone dismisses it, elsewhere it goes on to the touch
  3 TOUCH    a robot whose path passes over a suspect that passed the look drives that piece at TOUCH_V; the wheels
             turning while the camera sees no progress (the slip watch), or the wheels' path over TOUCH_S far ahead
             of the camera's, beside the suspect = CONFIRMED (a low object the front sensor sees under); a clean pass
             over its middle = PHANTOM, deleted
  4 LEARN    each AREA_CM square counts its phantoms and real objects; a square whose share of phantoms is high
             (a Beta(1, 1) prior, AREA_TRUST at AREA_MIN resolved) dismisses on the look alone
A dismissed object that is real is bumped again later: the touch rule confirms it then (a false dismissal heals).

Version / changelog:
  phantom-2026-12-10a  first version (coord analysis; MIRLT_PHANTOM_CHECK).
"""
import math

VERSION = "phantom-2026-12-10a"
LOOK_CM = 32.0      # chosen (Nick: "within ~30 cm"; the Alvik's 8x8 ToF reads reliably to ~40 cm on plywood). DOE: yes
LOOK_MIN_CM = 10.0  # chosen: a clear reading counts only from this far (closer, a low object is under the beam anyway)
LOOK_LAT_CM = 5.0   # chosen: the suspect's middle within this of the robot's centre line (the beam's half-width at
                    # 20 cm is ~8 cm, less the robot's pose doubt). DOE: no (geometry)
LOOK_TOL_CM = 5.0   # chosen: a front reading under expected + this = something there. DOE: yes, with LOOK_HITS
LOOK_HITS = 2       # chosen: readings that see something before it is confirmed (one noisy reading is not enough)
LOOK_CLEARS = 3     # chosen: clear readings, at least 0.2 s apart, before it passes the look. DOE: yes
TOUCH_V = 4.0       # chosen: the touch pass's speed (cm/s): a bump at 4 cm/s moves nothing and is felt. DOE: yes
TOUCH_PASS_CM = 3.0 # a pass: its middle within the suspect's radius + this of the suspect's middle. Not chosen (geometry)
TOUCH_S = 1.5       # the window the wheels' and the camera's progress are compared over (s). Chosen; DOE: no
BUMPS_N = 3         # chosen: blocked at this many checks (0.25 s apart) within BUMPS_S before a touch confirms (a
BUMPS_S = 2.0       # measured wheel slip is shorter than a robot pushing on an object). DOE: yes (false confirms)
TOUCH_RATIO = 0.4   # camera progress under this share of the wheels' = blocked. Chosen; DOE: yes (slip noise)
AREA_CM = 30.0      # the learning squares. Chosen; DOE: no
AREA_TRUST = 0.8    # a square whose phantom share (Beta(1,1) mean) reaches this dismisses on the look alone. DOE: yes
AREA_MIN = 4        # ... with at least this many resolved there. Chosen


class Suspect:
    __slots__ = ("id", "x", "y", "r", "t", "state", "hits", "clears", "last_look", "t_res", "how", "src", "bumps")

    def __init__(self, i, x, y, r, t, src=""):
        self.id, self.x, self.y, self.r, self.t, self.src = i, x, y, r, t, src
        self.state = "suspect"          # suspect -> touch -> confirmed | phantom
        self.hits = self.clears = 0
        self.bumps = []                 # times a robot was blocked beside it (BUMPS_N within BUMPS_S confirm it)
        self.last_look = -1e9
        self.t_res = None
        self.how = ""


class Checker:
    def __init__(self):
        self.sus = []
        self.n = 0
        self.area = {}                  # (i, j): [phantoms, real]
        self.log = []                   # (t, id, what)

    def add(self, x, y, r, t, src=""):
        for s in self.sus:
            if s.state in ("suspect", "touch") and math.hypot(s.x - x, s.y - y) < max(s.r, r) + 2.0:
                return s                # the same object seen again
        self.n += 1
        s = Suspect(self.n, float(x), float(y), float(r), float(t), src)
        self.sus.append(s)
        self.log.append((t, s.id, "suspect"))
        return s

    def open(self):
        return [s for s in self.sus if s.state in ("suspect", "touch")]

    def cell(self, x, y):
        return int(x // AREA_CM), int(y // AREA_CM)

    def area_phantom_share(self, x, y):
        ph, re = self.area.get(self.cell(x, y), (0, 0))
        return (ph + 1.0) / (ph + re + 2.0), ph + re

    def resolve(self, s, state, t, how):
        s.state, s.t_res, s.how = state, t, how
        c = self.area.setdefault(self.cell(s.x, s.y), [0, 0])
        c[0 if state == "phantom" else 1] += 1
        self.log.append((t, s.id, state + ": " + how))

    # -- LOOK --------------------------------------------------------------------------------------------------------
    def look(self, t, x, y, h, front_cm, unc=0.0, others=()):
        """One robot's front reading at pose (x, y, h). others: the other robots' middles (a reading that another
        robot in the beam explains says nothing about the suspect). Returns the suspects it decided."""
        out = []
        if front_cm is None:
            return out
        c, sn = math.cos(math.radians(h)), math.sin(math.radians(h))
        rob = None                          # the nearest other robot in the beam: its front face distance
        for ox, oy in others:
            f_, l_ = (ox - x) * c + (oy - y) * sn, -(ox - x) * sn + (oy - y) * c
            if f_ > 0 and abs(l_) < 6.0 + 4.75 + unc:
                rob = f_ - 9.5 if rob is None else min(rob, f_ - 9.5)
        for s in self.sus:
            if s.state != "suspect":
                continue
            dx, dy = s.x - x, s.y - y
            if dx * dx + dy * dy > (LOOK_CM + s.r) ** 2:
                continue                                  # (cheap first: most suspects are far)
            fwd, lat = dx * c + dy * sn, -dx * sn + dy * c
            if fwd <= 0 or fwd > LOOK_CM + s.r or abs(lat) > LOOK_LAT_CM:
                continue
            if t - s.last_look < 0.2:
                continue
            s.last_look = t
            expect = fwd - s.r - 4.75                     # its front face to the suspect's near side
            if rob is not None and rob < expect + LOOK_TOL_CM + unc:
                continue                                  # another robot is in the beam first: no look
            if front_cm < expect - LOOK_TOL_CM - unc:
                continue                                  # something nearer than the suspect: says nothing about it
            if front_cm < expect + LOOK_TOL_CM + unc:
                s.hits += 1
                if s.hits >= LOOK_HITS:
                    self.resolve(s, "confirmed", t, "front sensor saw it (%.0f cm, expected %.0f)" % (front_cm, expect))
                    out.append((s, "confirmed"))
            elif expect >= LOOK_MIN_CM:
                s.clears += 1
                if s.clears >= LOOK_CLEARS:
                    share, n = self.area_phantom_share(s.x, s.y)
                    if n >= AREA_MIN and share >= AREA_TRUST:
                        self.resolve(s, "phantom", t, "front sensor clear; area %.0f %% phantoms" % (100 * share))
                        out.append((s, "phantom"))
                    else:
                        s.state = "touch"
                        self.log.append((t, s.id, "touch"))
                        out.append((s, "touch"))
        return out

    # -- TOUCH -------------------------------------------------------------------------------------------------------
    def touch(self, t, x, y, wheels_cm, camera_cm, slipping=False, h=None, others=()):
        """A robot at (x, y) heading h (camera / fused) whose wheels went wheels_cm and the camera camera_cm over the
        last TOUCH_S. Blocked counts only with the suspect AHEAD of it (its front against it) and no other robot within
        reach (a robot it pushes against is not an object). Returns [(suspect, state)] decided."""
        out = []
        crowd = any(math.hypot(ox - x, oy - y) < 2 * 6.72 + 4.0 for ox, oy in others)
        for s in self.sus:
            if s.state == "confirmed" or abs(s.x - x) > 20.0 or abs(s.y - y) > 20.0:
                continue
            d = math.hypot(s.x - x, s.y - y)
            if d > s.r + 4.75 + 3.0:
                continue
            ahead = True
            if h is not None:
                c, sn = math.cos(math.radians(h)), math.sin(math.radians(h))
                ahead = (s.x - x) * c + (s.y - y) * sn > 0
            blocked = (not crowd) and ahead and (slipping or (wheels_cm >= 3.0 and camera_cm < TOUCH_RATIO * wheels_cm))
            if blocked:
                s.bumps = [q for q in s.bumps if t - q <= BUMPS_S] + [t]
                if len(s.bumps) < BUMPS_N:
                    continue                      # one blocked moment can be a wheel slip: it must last
                if s.state == "phantom":          # dismissed, but something is there: the false dismissal heals
                    c = self.area.get(self.cell(s.x, s.y))
                    if c:
                        c[0] = max(0, c[0] - 1)
                    s.how = "re-confirmed after a dismissal"
                    self.log.append((t, s.id, "re-confirmed"))
                self.resolve(s, "confirmed", t, "bumped: wheels %.1f cm, camera %.1f cm" % (wheels_cm, camera_cm))
                out.append((s, "confirmed"))
            elif s.state == "touch" and d <= s.r + TOUCH_PASS_CM and wheels_cm >= 2.0:
                self.resolve(s, "phantom", t, "drove over it cleanly")
                out.append((s, "phantom"))
        return out

    def near_touch(self, xs, ys, pad=TOUCH_PASS_CM):
        """True when a path (arrays of middles) passes over a suspect waiting for its touch (numpy: this runs for every
        candidate piece the planner checks)."""
        ts = [s for s in self.sus if s.state == "touch"]
        if not ts:
            return False
        import numpy as np
        xs, ys = np.asarray(xs, float), np.asarray(ys, float)
        for s in ts:
            if float(np.min((xs - s.x) ** 2 + (ys - s.y) ** 2)) <= (s.r + pad) ** 2:
                return True
        return False

    def summary(self, truth=None):
        """Counts, and with truth ({id: "phantom" | "tall" | "low"}) the false confirms / dismissals."""
        out = dict(suspects=len(self.sus), confirmed=sum(1 for s in self.sus if s.state == "confirmed"),
                   phantom=sum(1 for s in self.sus if s.state == "phantom"),
                   open=len(self.open()), touch_open=sum(1 for s in self.sus if s.state == "touch"),
                   resolve_s=sorted(round(s.t_res - s.t, 1) for s in self.sus if s.t_res is not None))
        if truth:
            out["false_confirms"] = sum(1 for s in self.sus if s.state == "confirmed" and truth.get(s.id) == "phantom")
            out["false_dismissals"] = sum(1 for s in self.sus if s.state == "phantom" and truth.get(s.id) in
                                          ("tall", "low"))
            out["real_confirmed"] = sum(1 for s in self.sus if s.state == "confirmed" and truth.get(s.id) in
                                        ("tall", "low"))
        return out
