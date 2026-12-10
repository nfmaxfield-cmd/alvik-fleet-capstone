"""Copy of firmware look.h and runCalib() (home_lab.ino, 2026-10-18c): the calibration run looks
around while it spins, then rolls where there is room. Kept line for line with the firmware so
the simulator's calibration runs (and their RAW logs and CALIB_LOOK records) match the robot's.

Changelog: 2026-12-10rf (rollfix) the robot's own floor: learn_floor / in_floor / live_front / floor_summary, the spins
teach the bands, the live check after the turn leaves them out (calib_floor_mask), CALIB_LOOK's live_raw_cm and floor.
"""
import math

NB = 120                 # directions, 3 deg apart; bin 0 = straight ahead
BIN = 3.0
ZONE_HALF = 5.5
SEEN_HALF = 24.0
NOTHING = 999.0
ZONE_DEG = (22.0, 11.0, 0.0, -11.0, -22.0)
NK = 20                  # (2026-12-04e25) near readings counted in KCM steps out to 40 cm
KCM = 2.0
REP_W = 2
MAXCAP = 8
CAP_HALF = 22.5
NSEC = 8                 # (2026-12-10rf) look.h: heading sectors of 45 deg for the robot's own floor
FLOOR_NK = 15
FLOOR_SECTORS = 6        # chosen (look.h)
FLOOR_SEC_SHARE = 0.2    # chosen (look.h)
FLOOR_SHARE = 0.15       # chosen (look.h)
DEG2RAD = math.pi / 180.0


def wrap180(a):
    while a > 180.0:
        a -= 360.0
    while a <= -180.0:
        a += 360.0
    return a


def bin_of(rel):
    a = math.fmod(rel, 360.0)
    if a < 0:
        a += 360.0
    return int(math.floor(a / BIN + 0.5)) % NB


class Look:
    """look.h: the map of what the front sensor saw around the turning centre, and the choice."""

    def __init__(self, rb):
        self.rb = rb
        self.min_r = [0.0] * NB
        self.seen = [False] * NB
        self.near_n = [[0] * NK for _ in range(NB)]     # (e25) look.h nearN / allN / farMin
        self.all_n = [0] * NB
        self.far_min = [0.0] * NB
        self.h0 = 0.0
        self.active = False
        self.near_now = 0.0
        self.caps = []           # [(deg, cm)], `set calib_dir_limits ...`
        self._floor_reset()

    def _floor_reset(self):
        """(2026-12-10rf) look.h: spinning, flN, flSec, floorLo / floorHi."""
        self.spinning = False
        self.fl_n = [[[0] * FLOOR_NK for _ in range(NSEC)] for _ in range(5)]
        self.fl_sec = [0] * NSEC
        self.floor_lo = [0.0] * 5
        self.floor_hi = [0.0] * 5

    def reset(self):
        self.min_r = [0.0] * NB
        self.seen = [False] * NB
        self.near_n = [[0] * NK for _ in range(NB)]
        self.all_n = [0] * NB
        self.far_min = [0.0] * NB
        self.h0 = self.rb.heading()
        self.near_now = 0.0
        self._floor_reset()

    def add_point(self, rel, z, d, top=False):
        x = -ZONE_HALF
        while x <= ZONE_HALF + 0.01:
            self.seen[bin_of(rel + z + x)] = True
            x += BIN
        self.seen[bin_of(rel + z + ZONE_HALF)] = True
        if d <= 0 or d < self.rb.P("tof_min_cm"):
            if not top:
                self.all_n[bin_of(rel + z)] = min(255, self.all_n[bin_of(rel + z)] + 1)
            return
        s = self.rb.P("tof_ahead_cm")
        zr = z * DEG2RAD
        px, py = s + d * math.cos(zr), d * math.sin(zr)
        r = math.hypot(px, py)
        b = bin_of(rel + math.degrees(math.atan2(py, px)))
        if self.min_r[b] == 0 or r < self.min_r[b]:
            self.min_r[b] = r
        if self.near_now == 0 or r < self.near_now:
            self.near_now = r
        self.all_n[b] = min(255, self.all_n[b] + 1)
        k = int(r / KCM)
        if k < NK:
            self.near_n[b][k] = min(255, self.near_n[b][k] + 1)
        elif self.far_min[b] == 0 or r < self.far_min[b]:
            self.far_min[b] = r

    def rep_r(self, b, share):
        """look.h repR (2026-12-04e25): the range direction b is blocked at by REPEATED readings (share 0: the
        nearest single reading, the rule before)."""
        if share <= 0:
            return self.min_r[b]
        al = sum(self.all_n[(b + w) % NB] for w in range(-REP_W, REP_W + 1))
        if al == 0:
            return 0.0
        cum = own = 0
        for k in range(NK):
            cum += sum(self.near_n[(b + w) % NB][k] for w in range(-REP_W, REP_W + 1))
            own += self.near_n[b][k]
            if own > 0 and cum >= share * al:
                return max(k * KCM, self.min_r[b])
        return self.far_min[b]

    def share_at(self, h):
        return self.rb.P("calib_look_share_cam") if self.cap_at(h) >= 0 else self.rb.P("calib_look_share")

    def sample(self):
        rb = self.rb
        d = rb.tof()
        rel = wrap180(rb.heading() - self.h0)
        for k in range(5):
            self.add_point(rel, ZONE_DEG[k], d[k])
        self.add_point(rel, 0.0, rb.tof_top(), True)
        if self.spinning:                         # (2026-12-10rf) the floor: every zone's reading by heading sector
            a = math.fmod(rel, 360.0)
            if a < 0:
                a += 360.0
            sec = int(a / 45.0) % NSEC
            self.fl_sec[sec] += 1
            for z in range(5):
                k = int(d[z] / KCM) if d[z] > 0 else FLOOR_NK
                if k < FLOOR_NK:
                    self.fl_n[z][sec][k] += 1

    def learn_floor(self):
        """(2026-12-10rf) look.h learnFloor(): each zone's own floor band; returns how many zones have one."""
        al = sum(self.fl_sec)
        nz = 0
        for z in range(5):
            self.floor_lo[z] = self.floor_hi[z] = 0.0
            if al == 0:
                continue
            best, best_n = -1, 0
            for k in range(FLOOR_NK):
                n = sum(self.fl_n[z][sec][k] for sec in range(NSEC))
                if n > best_n:
                    best_n, best = n, k
            if best < 0:
                continue
            k0, k1 = max(0, best - 1), min(FLOOR_NK - 1, best + 1)
            inn = secs = 0
            for sec in range(NSEC):
                ns = sum(self.fl_n[z][sec][k] for k in range(k0, k1 + 1))
                inn += ns
                if self.fl_sec[sec] > 0 and ns >= FLOOR_SEC_SHARE * self.fl_sec[sec]:
                    secs += 1
            if secs >= FLOOR_SECTORS and inn >= FLOOR_SHARE * al:
                self.floor_lo[z], self.floor_hi[z] = k0 * KCM, (k1 + 1) * KCM
                nz += 1
        return nz

    def in_floor(self, z, d):
        return self.floor_hi[z] > 0 and self.floor_lo[z] <= d < self.floor_hi[z]

    def live_front(self, mask):
        """(2026-12-10rf) look.h liveFront(): frontInPath() with each zone's reading inside its own band left out."""
        d = self.rb.tof()
        half, best = self.rb.P("path_half_cm"), 0.0
        for z in range(5):
            if d[z] <= 0 or (mask and self.in_floor(z, d[z])):
                continue
            a = ZONE_DEG[z] * DEG2RAD
            lat, fwd = d[z] * math.sin(a), d[z] * math.cos(a)
            if abs(lat) <= half and (best == 0 or fwd < best):
                best = fwd
        return best

    def floor_summary(self):
        return ";".join("%s:%s" % (nm, ("%.0f-%.0f" % (self.floor_lo[z], self.floor_hi[z])) if self.floor_hi[z] > 0
                                     else "-") for z, nm in enumerate(("L", "CL", "C", "CR", "R")))

    def tick_hook(self):
        if self.active:
            self.sample()

    def room_at(self, h, share=-1.0):
        half, s, best = self.rb.P("path_half_cm"), self.rb.P("tof_ahead_cm"), NOTHING
        if share < 0:
            share = self.share_at(h)
        for b in range(NB):
            r = self.rep_r(b, share)
            if r <= 0:
                continue
            a = (b * BIN - h) * DEG2RAD
            fwd, lat = r * math.cos(a), r * math.sin(a)
            if fwd > 0 and abs(lat) <= half and fwd - s < best:
                best = fwd - s
        return best

    def seen_around(self, h):
        x = -SEEN_HALF
        while x <= SEEN_HALF + 0.01:
            if not self.seen[bin_of(h + x)]:
                return False
            x += BIN
        return True

    def cap_at(self, h):
        c = -1.0
        for deg, cm in self.caps:
            if abs(wrap180(h - deg)) <= CAP_HALF and (c < 0 or cm < c):
                c = cm
        return c

    def roll_at(self, h):
        if not self.seen_around(h):
            return -1.0
        P = self.rb.P
        r = min(P("calib_roll_cm"), self.room_at(h) - P("safe_front_cm") - P("calib_margin_cm") - P("bumper_cm"))
        c = self.cap_at(h)
        if c >= 0:
            r = min(r, c)
        return r

    def choose(self):
        """(heading, room, cap, roll, full): see look.h choose()."""
        want = self.rb.P("calib_roll_cm")
        full = [self.roll_at(b * BIN) >= want - 0.01 for b in range(NB)]
        n_full = sum(full)
        h = 0.0
        if 0 < n_full < NB:
            best_len, best_mid = 0, 0.0
            for b in range(NB):
                if not full[b] or full[(b + NB - 1) % NB]:
                    continue
                n = 0
                while n < NB and full[(b + n) % NB]:
                    n += 1
                mid = wrap180((b + (n - 1) / 2.0) * BIN)
                if n > best_len or (n == best_len and abs(mid) < abs(best_mid)):
                    best_len, best_mid = n, mid
            h = best_mid
        elif n_full == 0:
            best = -1e9
            for b in range(NB):
                hb = wrap180(b * BIN)
                r = self.roll_at(hb)
                if r > best + 0.01 or (abs(r - best) <= 0.01 and abs(hb) < abs(h)):
                    best, h = r, hb
        return h, self.room_at(h), self.cap_at(h), self.roll_at(h), n_full > 0

    def room_summary(self):
        return ";".join("%.1f" % (self.room_at(k * 45.0) if self.seen_around(k * 45.0) else -1.0) for k in range(8))

    def set_limits(self, rest):
        """`set calib_dir_limits <deg> <cm> [...]` / `set calib_dir_limits off`."""
        rest = rest.strip()
        self.caps = []
        if not rest or rest.lower() == "off":
            self.rb.send("M,calib_dir_limits off")
            return
        vals = [v for v in rest.replace(",", " ").replace(":", " ").split()]
        try:
            vals = [float(v) for v in vals]
        except ValueError:
            self.rb.send("M,calib_dir_limits: '%s' is not a number (none set)" % rest)
            return
        if len(vals) % 2 or len(vals) > 2 * MAXCAP:
            self.rb.send("M,usage: set calib_dir_limits <deg> <cm> [<deg> <cm> ...] (at most 8 pairs) or off")
            return
        self.caps = [(wrap180(vals[2 * k]), vals[2 * k + 1]) for k in range(len(vals) // 2)]
        self.rb.send("M,calib_dir_limits%s (deg:cm, relative to where the robot faces; next calibration only)"
                     % "".join(" %.0f:%.1f" % c for c in self.caps))

    def caps_text(self):
        return ";".join("%.0f:%.1f" % c for c in self.caps)


def rep_value(vals, share):
    """look.h Rep::value (2026-12-04e25): the nearest range at or inside which `share` of the readings lie (share 0:
    the nearest one), 0 = nothing near."""
    pos = [f for f in vals if f > 0]
    if share <= 0:
        return min(pos) if pos else 0.0
    h = [0] * NK
    far = 0.0
    for f in pos:
        k = int(f / KCM)
        if k < NK:
            h[k] = min(255, h[k] + 1)
        elif far == 0 or f < far:
            far = f
    cum = 0
    for k in range(NK):
        cum += h[k]
        if h[k] > 0 and cum >= share * len(vals):
            return max(k * KCM, min(pos))
    return far


def calib_steps(rb, lk):
    """home_lab.ino calibSteps(). Returns nothing; rb.abort_reason / rb.fail say why it stopped."""
    P = rb.P
    spin = P("calib_spin_deg")
    rb.calib_spin = "done" if spin != 0 else "off"     # gCalibSpin / gCalibRoll / gCalibNoRoom
    rb.calib_roll = "skipped"
    rb.calib_no_room = rb.calib_edge = False
    still = int(max(300.0, P("calib_still_ms")))
    rb.send("M,%s calibration: blinking code %d, a small wiggle%s, then a roll of up to %.0f cm forward and back "
            "where it finds room" % (rb.name, rb.blink_code_for(), ", a slow spin each way" if spin != 0 else "",
                                     max(3.0, P("calib_roll_cm"))))
    rb.step = 1
    lk.reset()
    lk.active = True
    if not rb.wait_ms(int(P("calib_blink_ms"))):
        return
    near_start = lk.near_now
    lk.active = False
    rb.step = 2
    if not rb.calibrate_yaw_sign(True):
        return
    rb.step = 3
    lk.reset()
    lk.active = True
    if not rb.wait_ms(still):
        return
    nearest = lk.near_now
    if near_start > 0 and (nearest <= 0 or near_start < nearest):
        nearest = near_start
    spun = False
    spin_r = P("calib_spin_r_cm") + P("bumper_cm")          # a nose bumper's corners sweep further out
    if spin != 0 and 0 < nearest < spin_r:
        rb.calib_spin = "skipped"
        rb.calib_no_room = True
        rb.send("M,%s: something is %.1f cm from its middle, inside the %.0f cm circle it needs to spin: no spin "
                "(no gyro scale or light offset this time); it can only look straight ahead"
                % (rb.name, nearest, 2 * spin_r))
    elif spin != 0:
        rb.step = 4
        lk.spinning = True              # (2026-12-10rf) the spins' frames teach each zone's own floor band
        ok = rb.spin_by(abs(spin), P("calib_spin_rpm"))
        lk.spinning = False
        if not ok:
            return
        rb.step = 5
        if not rb.wait_ms(still):
            return
        rb.step = 6
        lk.spinning = True
        ok = rb.spin_by(-abs(spin), P("calib_spin_rpm"))
        lk.spinning = False
        if not ok:
            return
        rb.step = 7
        if not rb.wait_ms(still):
            return
        spun = True
    lk.active = False
    floor_mask = spun and P("calib_floor_mask") > 0          # (2026-12-10rf)
    floor_zones = lk.learn_floor() if spun else 0
    if spun:
        rb.send("M,%s: its own floor (front zones reading one range in nearly every direction while spinning): %s cm%s"
                % (rb.name, lk.floor_summary(), " (none)" if not floor_zones else
                   "; left out of the live check after the turn" if floor_mask else "; NOT left out (calib_floor_mask 0)"))
    ch, room, cap, roll_len, full = lk.choose()
    roll_min = max(1.0, P("calib_roll_min_cm"))
    roll = roll_len >= roll_min
    st = dict(target=wrap180(lk.h0 + ch), turn=0.0, live=0.0, live_raw=0.0, floor_mask=floor_mask,
              L=roll_len if roll else 0.0,
              result="no_room" if not roll else ("roll" if full else "short"))
    _turn_and_roll(rb, lk, st, ch, room, cap, roll, roll_min, still)
    reason = calib_reason(rb)
    rb.send("H,CALIB_LOOK,run,spun,near_cm,heading_deg,turn_deg,room_cm,cap_cm,live_cm,roll_cm,result,room8,caps,"
            "spin,roll,reason,live_raw_cm,floor")
    rb.send("D,CALIB_LOOK,%s,%d,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%s,%s,%s,%s,%s,%s,%.1f,%s" % (
        rb.run_id, 1 if spun else 0, nearest, ch, st["turn"], room, cap, st["live"], st["L"], st["result"],
        lk.room_summary(), lk.caps_text(), rb.calib_spin, rb.calib_roll, reason, st["live_raw"], lk.floor_summary()))
    rb.calib_look = dict(spun=spun, near_cm=nearest, heading_deg=ch, turn_deg=st["turn"], room_cm=room, cap_cm=cap,
                         live_cm=st["live"], roll_cm=st["L"], result=st["result"], h0=lk.h0, spin=rb.calib_spin,
                         roll=rb.calib_roll, reason=reason, live_raw_cm=st["live_raw"], floor=lk.floor_summary())


def calib_reason(rb):
    """home_lab.ino calibReason()."""
    if rb.calib_no_room and rb.calib_edge:
        return "no room; plywood edge"
    return "no room" if rb.calib_no_room else ("plywood edge" if rb.calib_edge else "")


def _turn_and_roll(rb, lk, st, ch, room, cap, roll, roll_min, still):
    """The turnAndRoll lambda in calibSteps(): turn, look again, roll; fills st."""
    P = rb.P
    rb.step = 8
    if roll:
        st["turn"] = wrap180(st["target"] - rb.heading())
        if abs(st["turn"]) > P("turn_tol_deg") and not rb.imu_turn_to(st["target"]):
            return
    t0 = rb.millis()
    live_rep, live_raw_rep = [], []
    while rb.millis() - t0 < still:
        if rb.should_abort():
            return
        f = rb.front_in_path()
        live_raw_rep.append(f)
        # (2026-12-04e25) look.h Rep: repeated readings; (2026-12-10rf) its own floor band left out
        live_rep.append(lk.live_front(True) if st["floor_mask"] else f)
        rb.loop_delay(5)
    st["live"] = rep_value(live_rep, lk.share_at(ch))
    st["live_raw"] = rep_value(live_raw_rep, lk.share_at(ch))
    if roll and st["live"] > 0:
        fit = st["live"] - P("safe_front_cm") - P("calib_margin_cm")
        if fit < st["L"]:
            st["L"] = fit
            st["result"] = "short" if fit >= roll_min else "no_room_after_turn"
            if fit < roll_min:
                st["L"] = 0.0
    L = st["L"]
    rb.calib_roll = "skipped" if L <= 0 else ("full" if st["result"] == "roll" else "short")
    if L <= 0:
        rb.calib_no_room = True
        rb.send("M,%s: no room to roll (best direction %.0f deg from where it faced: %.0f cm clear ahead%s, a %.0f cm "
                "roll needs %.0f): no heading or wheel scale this time. Give it 13 in (33 cm) of clear floor in some "
                "direction and calibrate again for those." % (
                    rb.name, ch, room, ", capped by the laptop" if cap >= 0 else "", roll_min,
                    roll_min + P("safe_front_cm") + P("calib_margin_cm")))
        return
    if abs(ch) > 2:
        rb.send("M,%s: rolling %.1f cm towards %.0f deg (left positive) from where it faced" % (rb.name, L, ch))
    rb.front_limit = -1.0
    rb.step = 9
    x0, y0 = rb.odo_x, rb.odo_y
    if not rb.library_move(L):
        if rb.abort_reason != "plywood edge ahead":
            return
        # the edge guard refused to roll on: not a failure; keep the roll if long enough, retrace it
        rb.abort_reason = ""
        rb.calib_edge = True
        planned = L
        rb.calib_roll, st["result"], st["L"] = "skipped", "edge", 0.0    # until it knows how far it went
        if not rb.wait_ms(still):
            return
        went = math.hypot(rb.odo_x - x0, rb.odo_y - y0)
        keep = went >= roll_min
        rb.send("M,%s: stopped at a plywood edge after %.1f cm of a %.1f cm roll; %s" % (
            rb.name, went, planned, "keeping that roll, rolling back" if keep else "too short to measure, rolling back"))
        rb.calib_roll = "edge" if keep else "skipped"
        st["L"] = went if keep else 0.0
        rb.step = 10
        if went >= 0.5 and (not rb.library_move(-went) or not rb.wait_ms(still)):
            return
        rb.front_limit = 0.0
        return
    if not rb.wait_ms(still):
        return
    rb.step = 10
    if not rb.library_move(-L) or not rb.wait_ms(still):
        return
    rb.front_limit = 0.0


def run_calib(rb):
    """home_lab.ino runCalib()."""
    lk = rb.look
    saved_hook = rb.tick_hook
    rb.front_limit = 0.0
    rb.tick_hook = lk.tick_hook
    rb.calib_look = None
    calib_steps(rb, lk)
    lk.active = False
    lk.caps = []
    rb.tick_hook = saved_hook
    rb.front_limit = -1.0              # back to the usual front stop for the next run
    if rb.abort_reason or rb.fail:
        return
    if rb.calib_no_room or rb.calib_edge:      # not a failure: it did what the space allowed (RUNEND done; "limited")
        if rb.calib_edge:
            r = " roll cut short at a plywood edge;" if rb.calib_roll == "edge" else \
                " no roll (stopped at a plywood edge too soon);"
        else:
            r = " no roll (no room in any direction);" if rb.calib_roll == "skipped" else ""
        rb.send("M,calibrated, limited (%s):%s%s the rest is kept. Now place the robot on its start mark" % (
            calib_reason(rb), " no spin (something inside its spin circle);" if rb.calib_spin == "skipped" else "", r))
    else:
        rb.send("M,calibrated: now place the robot on its start mark")
