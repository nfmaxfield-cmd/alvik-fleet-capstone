#!/usr/bin/env python3
"""e26 simulator: the 4 Dec overnight home run reproduced (the tracking audit's S1-S6 and the planning audit's SP1-SP6),
and every e26 gate (tracking G1-G11, planning P1-P11) as a case with a pass mark. Simulator only: nothing here touches a
robot, a Pi or a camera. Built on the hard simulator (e25_cases.make_sim: freeroam_fastsim + fastsim_realism, the
measured profile), with the night's numbers on top:

  S1 / SP1  the delay chain and the Pi's loop. The camera side: one sighting a robot a picture, 4.5 pictures a second a
            robot (the bridge's two cameras, 2.3 a second each: camera_track.csv, 4 Dec night), each picture's age when
            the run could read it drawn from the night's (median 0.35 s, 90 % 0.60 s: latency_split.py). The Pi side
            depends on the code's process layout (read from its Safety group, so the same simulator runs e25b and e26):
              in-loop (e25b and e26; layout override tracker="separate" models the tracking audit's separate process, not built): robot rows AND fixes reach the controller only
                between its passes; each pass forwards ONE fix per robot to the firmware, the OLDEST of the batch
                (freeroam.py:819-835; e26 MIRLT_FIX_FORWARD=newest: the newest), at most FIX_HZ a second;
              separate (e26): the tracking service forwards the newest fix per robot at most every 0.2 s as it arrives;
                the controller still reads the fixes once a pass.
            The pass: the CPU model (e26_timing.CpuModel) from the measured per-part costs x the Pi factor (5: an
            ESTIMATE, never measured on a Pi). One core that carries more than one core's work is saturated and its
            pass is the night's measured one (median 2.46 s, 95 % 4.91 s: pi_monitor.csv); an unsaturated core's pass is
            its own work over the share of the core it gets.
            Heartbeats: in-loop, the controller's (every pass, 0.5 s); with MIRLT_LINK_PROCESS=separate, the link
            process's (5 a second, while the planner is alive), independent of the pass.
  S2        camera noise heavy-tailed: 92 % N(0.45 cm), 8 % N(1.9 cm) a coordinate: a median of 0.6 cm and a 99 % of
            3.9 cm from the true middle (the audit's measured median 0.6 / 99 % 3.9 cm); the side camera's residual
            offset 1 cm (as fastsim_realism; side minus overhead measured -0.25..0.77 cm, 4 Dec night); at an open edge
            the outline rides up to EDGE_RIDE_CM onto the nose (cam_bridge.py:66, E02 notes: 5-9 cm; here CHOSEN 0-5 cm
            within 10 cm of the edge, the milder end: DOE no, a simulator stress)
  S3        dead reckoning drift per robot: its heading wanders DRIFT_DEG_SQRT_CM deg per sqrt(cm) driven (a random
            walk) on top of the wheel (+-3 %) and gyro (measured ratio) scale errors, set so the simulated 99 % blind
            error follows the night's curve (99 %: 5.8 cm at 5-10 cm, 12.4 cm at 60-80 cm, camera noise included)
  S4        gyro yaw jumps: at the start of a turn, YAW_JUMPS_PER_H a robot-hour of turning, 19-26 deg (school 23 Nov:
            four in 13 runs); cases add a 100 deg wrong heading while driving (N3)
  S5        hand moves: HAND_PER_ROBOT_H (the night: one lift in 12 robot-hours), carried to anywhere in view at any
            heading (including 20 cm from an edge), put down 0.8 s later (line sensors off the floor meanwhile)
  SP3       (off unless a case asks) a saved drop map's phantom edges

The validity gate (S6 / P11): the e25b code on this simulator must give the night's driving share (18.6 %, +-5 points),
speed when moving (1.6 cm/s, +-30 %) and pass (2.46 s, +-30 %); refusals by the firmware 80-83 % (+-10 points).

    python3 tools/fleet/e26_sim.py validate --code /path/to/e25b/tools/fleet --seeds 1-2 --out logs/e26/valid-e25b
    python3 tools/fleet/e26_sim.py run night --seed 1 --out logs/e26/after
    python3 tools/fleet/e26_sim.py gates --out logs/e26/gates       # every gate case, one at a time
    python3 tools/fleet/e26_sim.py table logs/e26/before logs/e26/after

One simulator run at a time (a second one slows the first; on the Pi it kills the camera reader).

Version / changelog:
  e26-sim-2026-12-05a  first version (e26 step 0): the night profile S1-S5, SP1, the validity measures.
  e26-sim-2026-12-05b  the night case with the night's drop map (SP3), the yaw25 / hdg100 heading cases (G8), the
                       seen accuracy (G2), the blind bound's coverage (G3), stands, watchdog cuts and the speed-zero
                       reasons in the measures; the Pi monitor's "slowest pass per 2 s" measure.
"""
import argparse
import json
import math
import os
import random
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

VERSION = "e26-sim-2026-12-05b"

# -- the night's numbers (measured unless marked) --------------------------------------------------------------------
NIGHT = dict(
    driving_pct=18.6,         # stages_table.md: driving + creeping, all three robots (motion.csv)
    speed_moving_cms=1.6,     # RAW own wheels when moving, median 1.59 (planning audit Appendix A)
    pass_med_s=2.46,          # pi_monitor.csv loop_work_ms: the SLOWEST pass in each 2 s reading, median
    pass_p95_s=4.91,          # ... 95 %
    pass_max_s=8.7,           # e25_cases slow_pi's cap (4 Dec morning's longest)
    refused_pct=(80.0, 83.0),  # firmware refusals, per robot (tracking audit Appendix A)
    pic_rate=4.5,             # sightings a robot a second, both cameras (camera_track.csv: 33,187 side + 32,416 overhead
                              # for Left in 4 h = 4.5 / s)
    pic_age_med=0.35,         # newest picture's age when the run reads it (latency_split.py), median
    pic_age_p90=0.60,         # ... 90 %
)
CAM_MAIN_SD, CAM_TAIL_SD, CAM_TAIL_P = 0.45, 1.9, 0.08   # S2: see the docstring (fit to median 0.6, 99 % 3.9 cm)
SIDE_BIAS_CM = 1.0           # as fastsim_realism (the residual after the bridge's correction)
EDGE_RIDE_CM = 5.0           # CHOSEN (S2): see the docstring
EDGE_RIDE_NEAR = 10.0        # CHOSEN: within this of an edge
DRIFT_DEG_SQRT_CM = 0.8      # S3: FITTED to the night's 99 % blind curve (a Monte Carlo of this model with the camera noise
                             # at both ends: 0.8 gives 99 % 4.7 cm at 7.5 cm and 12.4 cm at 70 cm; the night 5.8 / 12.4)
YAW_JUMPS_PER_H = 1.0        # S4: school 23 Nov N1: 4 jumps in 13 runs of about 20 min (~1 a robot-hour). MEASURED
YAW_JUMP_DEG = (19.0, 26.0)  # ... their sizes. MEASURED
HAND_PER_ROBOT_H = 1.0 / 12  # S5: the night, 1 lift in 12 robot-hours. MEASURED (one event: rate very uncertain)
FIX_HZ_LOOP = 10.0           # freeroam.FIX_HZ (in-loop forwarding at most this often)
FWD_EVERY_S = 0.2            # (e26) the tracking service forwards at most this often: the tracking audit's design 1
HB_EVERY_S = 0.5             # (e26) the link process's heartbeats: link_process.HEARTBEAT_S


def lognorm(rng, med, p_hi, z_hi):
    s = (math.log(p_hi) - math.log(med)) / z_hi
    return math.exp(rng.gauss(math.log(med), s))


def code_layout(FC):
    """The process layout the code under test asks for (its Safety group; e25b has none of these switches)."""
    SG = getattr(FC, "SG", None)

    def val(name, default):
        try:
            return SG.value(name) if SG is not None and name in getattr(SG, "DEFAULT", {}) else default
        except Exception:     # noqa: BLE001
            return default
    return dict(tracker=val("MIRLT_TRACKER_SERVICE", "in-loop"), link=val("MIRLT_LINK_PROCESS", "in-loop"),
                forward=val("MIRLT_FIX_FORWARD", "oldest"), refit=val("MIRLT_REFIT", "every-5-fleet"),
                frames=val("MIRLT_FRAMES_IN", "planner"), planner=val("MIRLT_PLANNER", "menu"))


# -- the night profile on a built case simulator ---------------------------------------------------------------------
def attach_night(s, layout=None, opts=None):
    """Put the night's delay chain, noise, drift, yaw jumps, hand moves and the Pi's loop on simulator s (a CaseSim from
    e25_cases.make_sim, measured profile). layout: override code_layout's answer (dict)."""
    import e26_timing as ET
    opts = dict(opts or {})
    F, FC = s.F, s.FC
    lay = dict(code_layout(FC), **(layout or {}))
    s.night = dict(layout=lay, opts=opts, passes=[], fwd_age=[], fwd_n=0, hb=0, yaw_jumps=[], hands=[],
                   own_speed=[], trans=0.0, alive=0.0, driving=0.0, pic_ages=[], read_age=[])
    rng = random.Random(s.seed * 1009 + 26)
    s.nrng = rng
    src = s.src
    # no replayed Pi stalls: the pass model IS the Pi's loop here
    s.stalls, s._stall_t0 = [], []
    s.wifi = {n: [] for n in s.names}
    cpu = ET.CpuModel(lay, factor=opts.get("pi_factor", ET.PI_FACTOR), rng=random.Random(s.seed * 31337 + 1))
    s.cpu = cpu
    s._nt = 0.0                                       # the next pass's time

    slow0 = s.pass_s if (callable(getattr(s, "pass_s", None)) and s.sp.get("post") == "slow_pi") else None

    def pass_s(t):
        # slow_pi keeps the 4 Dec morning's measured slow passes (the case's own), to test the link process (P7)
        p = slow0(t) if slow0 is not None else cpu.pass_s(t, s)
        s.night["passes"].append(p)
        s._nt = t + max(F.TICK, p)
        return p
    s.pass_s = pass_s

    def at_pass(t=None):
        return (s.t if t is None else t) >= s._nt - 1e-9

    # S1: pictures at the night's rate, their age drawn from the night's
    def frame():
        before = src.next_t
        src._frame0()
        if src.next_t != before:
            s.m_pics.append(s.t)
            src.next_t = s.t + rng.uniform(0.6, 1.4) / NIGHT["pic_rate"]
            d = max(0.12, min(3.0, lognorm(rng, NIGHT["pic_age_med"], NIGHT["pic_age_p90"], 1.2816)))
            src.q = [(s.t + d, tf, fx) if tf == s.t else (due, tf, fx) for due, tf, fx in src.q]
    src.frame = frame

    # S2: one sighting a robot a picture, heavy-tailed noise, the side camera's residual, the edge ride
    a = rng.uniform(0, 2 * math.pi)
    side_bias = (SIDE_BIAS_CM * math.cos(a), SIDE_BIAS_CM * math.sin(a))
    import tracking_layer as TL

    def feed(t, dets):
        keep = [d for d in dets if getattr(d, "src", "") == "tags" or d.name is not None and d.src != "lock"]
        alive = [b for b in s.bots.values() if not b.dead]
        merged = set()
        for i in range(len(alive)):
            for j in range(i + 1, len(alive)):
                p, q = alive[i], alive[j]
                if math.hypot(p.x - q.x, p.y - q.y) - FC.BODY < 3.0:
                    merged.update((p.name, q.name))
        out = []
        for b in alive:
            if s.cam_gap(b.name, t) or not s.in_cover(b.x, b.y) or b.name in merged:
                continue
            if t < getattr(b, "lift_until", -1.0):
                continue                               # in a hand: not on the floor
            if rng.random() > 0.97:                    # the night: 97-100 % seen (bridge statuses)
                continue
            cam = "side" if rng.random() < 0.5 else "overhead"
            sd = CAM_TAIL_SD if rng.random() < CAM_TAIL_P else CAM_MAIN_SD
            x, y = b.x + rng.gauss(0, sd), b.y + rng.gauss(0, sd)
            if cam == "side":
                x, y = x + side_bias[0], y + side_bias[1]
            ed = FC.edge_dist(s.board, b.x, b.y)
            if ed < EDGE_RIDE_NEAR + FC.HALF:
                nx, ny = math.cos(math.radians(b.th)), math.sin(math.radians(b.th))
                ride = EDGE_RIDE_CM * max(0.0, 1.0 - max(0.0, ed - FC.HALF) / EDGE_RIDE_NEAR) * rng.random()
                x, y = x + ride * nx, y + ride * ny
            if s.cam_fault or s.cam_correct is not None:
                x, y = s.cam_map(x, y)
            out.append(TL.Det("motion", t, x, y, cam=cam, light=None))
            s.m_seen.setdefault(b.name, []).append(t)
            s.m_lastdet[b.name] = (t, x, y)
        return src.layer._feed0(t, keep + out)
    src.layer.feed = feed

    # S1: deliveries. Fixes reach the controller once a pass; forwarding by the layout's rule
    fwd_last = {n: -1e9 for n in s.names}
    pend = []                                          # fixes delivered to the controller at the next pass

    def forward(n, tf, x, y, th):
        c = s.ctrl
        if s.t < s.frozen_until or c.R[n].lost is not None or not getattr(c.R[n], "fix_used", True):
            return
        if hasattr(c, "fix_gate_ok") and not c.fix_gate_ok(n):
            return                                     # (e26) the identity authority: no proven name, no fix
        c.sent(n)
        fx, fy = c.fix_out(n, tf + s.cam_clock, x, y) if hasattr(c, "fix_out") else (x, y)
        fth = th
        if fth is None and hasattr(c, "mh_for_fix"):
            mh = c.mh_for_fix(n)
            if mh is not None:
                fth = mh[0]
        s.night["fwd_age"].append(s.t - tf)
        s.night["fwd_n"] += 1
        s.down.send(s.t, s.fuse, n, fx, fy, fth, tf)

    def deliver():
        c = s.ctrl
        due = [e for e in src.q if e[0] <= s.t]
        if due:
            src.q = [e for e in src.q if e[0] > s.t]
            for arr, tf, fixes in sorted(due, key=lambda e: e[0]):
                for f in fixes:
                    pend.append((arr, tf, f))
                    if lay["tracker"] == "separate" and "robot" in f and not f.get("how"):
                        n = f["robot"]
                        if s.t - fwd_last[n] >= FWD_EVERY_S - 1e-9:
                            fwd_last[n] = s.t
                            forward(n, tf, f["x"], f["y"], f["th"])
        if not at_pass() or s.t < s.frozen_until or not pend:
            return
        batch = sorted(pend, key=lambda e: e[1])
        pend[:] = []
        chosen = {}
        if lay["tracker"] != "separate":
            # freeroam.py's rule: the first fix of the batch (oldest picture first) that passes FIX_HZ; "newest": the
            # last one of the batch
            for i, (arr, tf, f) in enumerate(batch):
                if "robot" not in f or f.get("how"):
                    continue
                n = f["robot"]
                if lay["forward"] == "newest":
                    chosen[n] = i
                elif n not in chosen:
                    chosen[n] = i
        for i, (arr, tf, f) in enumerate(batch):
            if "obstacle" in f:
                c.on_obstacle(f["obstacle"])
                continue
            if "parked" in f:
                c.on_parked_moved(f["parked"])
                continue
            if "revoked" in f:
                c.on_elim_revoked(f["revoked"])
                continue
            n = f["robot"]
            kw = dict(cam=f["cam"], light=f.get("light")) if f.get("cam") is not None else {}
            s.night["read_age"].append(s.t - tf)
            if f.get("how"):
                c.on_fix(n, tf + s.cam_clock, f["x"], f["y"], f["th"], arrival=s.t, sigma=f["sigma"], src=f["src"],
                         how=f["how"], **kw)
                continue
            c.on_fix(n, tf + s.cam_clock, f["x"], f["y"], f["th"], arrival=s.t, sigma=f["sigma"], src=f["src"], **kw)
            if chosen.get(n) == i and s.t - fwd_last[n] >= 1.0 / FIX_HZ_LOOP - 1e-9:
                fwd_last[n] = s.t
                forward(n, tf, f["x"], f["y"], f["th"])
    src._deliver = deliver

    # robot rows reach the controller once a pass (in both layouts the planner reads them at its pass)
    def up_due(t):
        if not at_pass(t) or t < s.frozen_until:
            return []
        return s.upn._due0(t)
    s.upn.due = up_due

    # heartbeats: the link process (separate) keeps each robot's watchdog fed while the planner is alive
    hb_next = [0.0]
    if lay["link"] == "separate":
        s.ctrl.link_separate = True                    # the controller sends no heartbeats of its own
    tb0 = s.truth

    def truth():
        tb0()
        night_step(s)
        if lay["link"] == "separate" and s.t >= hb_next[0]:
            hb_next[0] = s.t + HB_EVERY_S
            if s.t >= s.frozen_until:
                for n, b in s.bots.items():
                    if not b.dead:
                        s.night["hb"] += 1
                        s.down.send(s.t, _hb, s, n)
    s.truth = truth

    # S3 / S4: drift and yaw jumps on top of the robot model
    bs0 = s.bot_step
    for b in s.bots.values():
        b._nprev = (b.x, b.y, b.state)

    def bot_step(b):
        px, py, pst = b._nprev
        bs0(b)
        ds = math.hypot(b.x - px, b.y - py)
        if ds > 1e-6 and not getattr(b, "hung", False):
            b.th = F.wrap180(b.th + rng.gauss(0.0, DRIFT_DEG_SQRT_CM * math.sqrt(ds)))
        if b.state == "turn" and pst != "turn" and rng.random() < opts.get("yaw_jump_p", _yaw_p()):
            j = rng.uniform(*YAW_JUMP_DEG) * rng.choice((-1, 1))
            b.oth = F.wrap180(b.oth + j)               # the library yaw jumps: its own heading is off by j
            s.night["yaw_jumps"].append((round(s.t, 1), b.name, round(j, 1)))
        b._nprev = (b.x, b.y, b.state)
    s.bot_step = bot_step

    # S5: hand moves at the night's rate (cases add their own)
    if opts.get("hands", True) and not s.hand:
        T = s.hours * 3600.0
        for n in s.names:
            t = rng.expovariate(HAND_PER_ROBOT_H / 3600.0)
            while t < T:
                s.night["hands"].append((t, n))
                t += rng.expovariate(HAND_PER_ROBOT_H / 3600.0)
        s.night["hands"].sort()
    return s


def _yaw_p():
    # one turn start in ~6 s of turning a minute (the home robots turn ~10 % of the time, a turn ~1.5 s): a robot-hour
    # of running has ~240 turn starts; YAW_JUMPS_PER_H of them jump
    return YAW_JUMPS_PER_H / 240.0


def _hb(s, n):
    b = s.bots[n]
    if b.dead or getattr(b, "mute", False):
        return
    b.last_rx = s.t


def night_step(s):
    """Every step: the hand moves due, the heading injection (G8), and the validity measures every 0.5 s."""
    N = s.night
    inj = s.sp.get("inject") if hasattr(s, "sp") else None
    if inj:
        b = s.bots[inj[0]]
        st = N.setdefault("inj", {})
        if "t" not in st and s.t >= inj[1] and b.state in ("drive", "curve") and b.v > 1.0:
            st["base"] = s.F.wrap180(b.oth - b.th)
            b.oth = s.F.wrap180(b.oth + inj[2] * s.nrng.choice((-1, 1)))
            st.update(t=round(s.t, 2), deg=inj[2], d=0.0, last=(b.x, b.y), caught_cm=None)
        elif "t" in st and st.get("caught_cm") is None:
            st["d"] += math.hypot(b.x - st["last"][0], b.y - st["last"][1])
            st["last"] = (b.x, b.y)
            if abs(s.F.wrap180(b.oth - b.th - st["base"])) < 8.0:
                st["caught_cm"] = round(st["d"], 1)
                st["caught_s"] = round(s.t - st["t"], 2)
    while N["hands"] and N["hands"][0][0] <= s.t:
        t, n = N["hands"].pop(0)
        b = s.bots[n]
        if b.dead:
            continue
        rng = s.nrng
        for _ in range(200):
            q = (rng.uniform(s.board[0] + 20, s.board[2] - 20), rng.uniform(s.board[1] + 20, s.board[3] - 20))
            if all(math.hypot(q[0] - o.x, q[1] - o.y) >= 25.0 for o in s.bots.values() if o is not b):
                break
        th = rng.uniform(-180, 180)
        b.q, b.cur, b.state, b.coast, b.v = [], None, "idle", None, 0.0
        s.hand = list(s.hand) + [(n, s.t + 2 * s.F.DT, q[0], q[1], th, "carry")]
        N.setdefault("hand_log", []).append((round(s.t, 1), n, round(q[0], 1), round(q[1], 1)))
    if s.t < N.get("next_m", 0.0):
        return
    dt = 0.5
    N["next_m"] = s.t + dt
    for n, b in s.bots.items():
        if b.dead:
            continue
        N["alive"] += dt
        pv = N.setdefault("prev", {}).get(n)
        N["prev"][n] = (b.x, b.y, b.ox, b.oy)
        if pv is None:
            continue
        v_true = math.hypot(b.x - pv[0], b.y - pv[1]) / dt
        v_own = math.hypot(b.ox - pv[2], b.oy - pv[3]) / dt
        if v_true >= 0.5 and not getattr(b, "hung", False):
            N["trans"] += dt
        if v_own >= 0.3:
            N["own_speed"].append(v_own)
        # (G2) the planner's position against the truth while a camera sees it (a fix under 0.5 s old), 10 cm or more
        # inside the open edges
        r = s.ctrl.R[n]
        fresh = (s.t - s.m_lastdet[n][0] <= 0.5) if n in s.m_lastdet else False
        if fresh and r.lost is None and s.FC.edge_dist(s.board, b.x, b.y) >= 10.0 + s.FC.HALF:
            p = s.ctrl.pos(r)
            if p is not None:
                N.setdefault("seen_err", []).append(math.hypot(p[0] - b.x, p[1] - b.y))


def measures(s):
    """The validity measures (the night's own definitions where the simulator has them)."""
    N = s.night
    ps = sorted(N["passes"]) or [0.0]
    sp = sorted(N["own_speed"]) or [0.0]
    used = s.stats.get("fw_used", 0)
    rej = sum(v for k, v in s.stats.items() if k.startswith("fw_rej_"))
    fa = sorted(N["fwd_age"]) or [0.0]
    ra = sorted(N["read_age"]) or [0.0]

    def q(v, p):
        return round(v[min(len(v) - 1, int(p * (len(v) - 1)))], 3)
    drv = None
    try:
        T = max(1e-6, s.t)
        drv = round(sum(s.mon["cls"][n].get("driving", 0.0) for n in s.names) / (T * len(s.names)) * 100.0, 1)
    except Exception:    # noqa: BLE001
        pass
    # the Pi monitor's measure: the slowest pass in each 2 s reading (a pass longer than 2 s is its own reading)
    slow, t_, w_ = [], 0.0, []
    for p in N["passes"]:
        w_.append(p)
        t_ += max(0.05, p)
        if t_ >= 2.0:
            slow.append(max(w_))
            t_, w_ = 0.0, []
    slow.sort()
    slow = slow or [0.0]
    se = sorted(N.get("seen_err") or [0.0])
    legs = getattr(s, "m_blind_legs", [])
    br = getattr(s, "m_breach", [])
    stands = getattr(s, "m_stands", [])
    kept = getattr(s, "kept", {})
    moves = s.ctrl.counts.get("moves") or len(kept.get("moves", [])) or 1
    return dict(seen_err_p99_cm=q(se, 0.99), seen_err_med_cm=q(se, 0.5), seen_n=len(N.get("seen_err") or []),
                blind_legs=len(legs), blind_inside_pct=round(100.0 * (1 - len(br) / max(1, len(legs))), 1),
                stands_over_5s=len(stands), longest_stand_s=max([q_[2] for q_ in stands] + [0.0]),
                stands_free=sum(1 for q_ in stands if not q_[5]),
                wd_cut_pct=round(100.0 * s.stats.get("watchdog_stops", 0) / moves, 2),
                late_waited=s.ctrl.counts.get("late_waited", 0), late_slowed=s.ctrl.counts.get("late_slowed", 0),
                smooth_steps=s.ctrl.counts.get("smooth_steps", 0), heading_leg=s.ctrl.counts.get("heading_leg", 0),
                speed_limited=s.ctrl.counts.get("speed_limited", 0),
                creep_reservation_refused=s.ctrl.counts.get("creep_reservation_refused", 0),
                min_gap_cm=round(s.stats.get("min_gap", 99.0), 2), contacts=s.stats.get("contacts", 0),
                inject=N.get("inj"),
                zero_why=_zero_why(s),
                layout=N["layout"], pass_slowest2s_med_s=q(slow, 0.5), pass_slowest2s_p95_s=q(slow, 0.95),
                pass_med_s=q(ps, 0.5), pass_p95_s=q(ps, 0.95), passes=len(N["passes"]),
                driving_pct=drv, translating_pct=round(100.0 * N["trans"] / max(1e-6, N["alive"]), 1),
                speed_moving_med_cms=q(sp, 0.5), speed_moving_p90_cms=q(sp, 0.9),
                fw_used=used, fw_refused=rej, refused_pct=round(100.0 * rej / max(1, used + rej), 1),
                fw_refused_by={k[7:]: v for k, v in s.stats.items() if k.startswith("fw_rej_")},
                fwd_age_med_s=q(fa, 0.5), fwd_age_p99_s=q(fa, 0.99), fwd_n=N["fwd_n"],
                read_age_med_s=q(ra, 0.5), read_age_p90_s=q(ra, 0.9),
                heartbeats=N["hb"], yaw_jumps=N["yaw_jumps"][:20], hands=N.get("hand_log", [])[:20],
                wd_scale=getattr(s.ctrl, "wd_scale", 1.0), wd_ms=getattr(s.ctrl, "wd_ms", None),
                cpu=s.cpu.summary())


PHANTOM_SCALE = float(os.environ.get("MIRLT_SIM_PHANTOM_SCALE", "1.0"))   # 1.0: the measured drop area (see load_drops)
NIGHT_DROPS = os.path.join(HERE, "sim_profiles", "night-2026-12-04-drops.json")


def _patch_cases(EC):
    """The e26 cases on top of e25_cases.spec: "night" = the roam with the proven workspace on (as the Pi ran) and the
    night's own drop marks loaded (SP3: phantom edges)."""
    if getattr(EC, "_e26_patched", False):
        return
    spec0 = EC.spec

    def spec(case, seed):
        if case in ("night", "night_clean"):
            d = spec0("roam", seed)
            d["kw"]["workspace"] = True
            d["phantoms"] = case == "night"
            d["hours"] = 0.5
            return d
        if case in ("yaw25", "hdg100"):
            # (G8) the night's set-up without its hand moves; at the first moment after 40 s that Left drives, its own
            # heading jumps 25 deg (a gyro yaw jump) or 100 deg (N3's wrong heading)
            d = spec0("roam", seed)
            d["kw"]["workspace"] = True
            d["hours"] = 0.04
            d["inject"] = ("Left", 40.0, 25.0 if case == "yaw25" else 100.0)
            return d
        return spec0(case, seed)
    EC.spec = spec
    EC._e26_patched = True


def load_drops(s):
    try:
        dj = json.load(open(NIGHT_DROPS))
    except (OSError, ValueError):
        return 0
    ws = getattr(s.ctrl, "ws", None) or s.ws
    if ws is None:
        return 0
    n = 0
    for e in dj["drops"]:
        ws.drop_at(float(e["x"]), float(e["y"]), float(e["heading"]))
        n += 1
    # the 594 cells the night loaded from earlier runs' saved map are not in its folder: reconstructed as strips put at
    # random along the sides, each starting 4-16 cm inside the real side, facing out, until the map holds the night's
    # 4,700 cm2 of drop (workspace.json drop_cm2). A CHOSEN reconstruction (where they lay is unknown); DOE: no
    import proven_workspace as PW
    rng = random.Random(s.seed * 733 + 9)
    B = s.board
    target = float(dj.get("drop_cm2_total_in_run") or 0.0) * PHANTOM_SCALE
    for _ in range(200):
        area = float((ws.g == PW.DROP).sum()) * ws.cell * ws.cell
        if area >= target:
            break
        side = rng.randrange(4)
        u = rng.uniform(0.1, 0.9)
        inset = rng.uniform(4.0, 16.0)
        x, y, h = [(B[0] + inset, B[1] + u * (B[3] - B[1]), 180.0), (B[2] - inset, B[1] + u * (B[3] - B[1]), 0.0),
                   (B[0] + u * (B[2] - B[0]), B[1] + inset, -90.0), (B[0] + u * (B[2] - B[0]), B[3] - inset, 90.0)][side]
        ws.drop_at(x, y, h)
        n += 1
    return n


def _zero_why(s):
    """Speed-zero moments by the controller's own reason (freeroam_fastsim's speed record), all robots."""
    out = {}
    for v in getattr(s, "speed", {}).values():
        for k, n in (v.get("why") or {}).items():
            out[k] = out.get(k, 0) + n
    return dict(sorted(out.items(), key=lambda kv: -kv[1])[:25])


def run_night(case, seed, out, hours=None, fw=None, code=None, env=None, layout=None, opts=None):
    import e25_cases as EC
    _patch_cases(EC)
    t0 = time.time()
    s = EC.make_sim(case, seed, hours, fw, code, env)
    attach_night(s, layout, opts)
    if s.sp.get("phantoms"):
        s.night["drops_loaded"] = load_drops(s)
    summ = s.run()
    res = EC.result(s, summ, time.time() - t0)
    res["night"] = measures(s)
    res["e26_sim"] = VERSION
    if out:
        os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
        with open(out + ".tmp", "w") as f:
            json.dump(res, f, default=str)
        os.replace(out + ".tmp", out)
    return res


def validity(res_list):
    """S6 / P11: the night reproduced? (driving +-5 points, speed and pass +-30 %, refusals +-10 points)."""
    def mean(k):
        v = [r["night"][k] for r in res_list if r["night"].get(k) is not None]
        return sum(v) / len(v) if v else None
    d, sp, ps, rf = mean("driving_pct"), mean("speed_moving_med_cms"), mean("pass_slowest2s_med_s"), \
        mean("refused_pct")
    ok = dict(driving=d is not None and abs(d - NIGHT["driving_pct"]) <= 5.0,
              speed=sp is not None and abs(sp - NIGHT["speed_moving_cms"]) <= 0.3 * NIGHT["speed_moving_cms"],
              pass_=ps is not None and abs(ps - NIGHT["pass_med_s"]) <= 0.3 * NIGHT["pass_med_s"],
              refused=rf is not None and NIGHT["refused_pct"][0] - 10 <= rf <= NIGHT["refused_pct"][1] + 10)
    return dict(driving_pct=d, speed_cms=sp, pass_s=ps, refused_pct=rf, ok=ok, all=all(ok.values()))


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=("run", "validate", "table"))
    ap.add_argument("args", nargs="*")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--seeds", default="1-2")
    ap.add_argument("--hours", type=float, default=None)
    ap.add_argument("--fw", default=None)
    ap.add_argument("--code", default=None)
    ap.add_argument("--out", default="")
    ap.add_argument("--env", action="append", default=[])
    ap.add_argument("--tag", default="")
    a = ap.parse_args(argv)
    env = dict(e.split("=", 1) for e in a.env)
    import e25_cases as EC
    if a.what == "run":
        case = a.args[0] if a.args else "roam"
        out = os.path.join(a.out, "%s%s-%d.json" % (case, a.tag, a.seed)) if a.out else ""
        r = run_night(case, a.seed, out, a.hours, a.fw, a.code, env)
        print(json.dumps(dict(case=case, seed=a.seed, secs=r["secs"], pass_=r["pass"], why=r["why"],
                              night={k: v for k, v in r["night"].items() if k not in ("yaw_jumps", "hands")}),
                         default=str))
        return 0
    if a.what == "validate":
        import subprocess
        res = []
        for sd in EC.seeds_of(a.seeds):
            out = os.path.join(a.out, "night%s-%d.json" % (a.tag, sd))
            if not os.path.exists(out):
                cmd = [sys.executable, os.path.abspath(__file__), "run", "night", "--seed", str(sd), "--out", a.out,
                       "--tag", a.tag or "", "--hours", str(a.hours or 0.5)]
                for k, v in (("--fw", a.fw), ("--code", a.code)):
                    if v:
                        cmd += [k, v]
                for e in a.env:
                    cmd += ["--env", e]
                p = subprocess.run(cmd, capture_output=True, text=True)
                print((p.stdout.strip() or p.stderr.strip()[-1500:]), flush=True)
            if os.path.exists(out):
                res.append(json.load(open(out)))
        v = validity(res)
        print(json.dumps(v))
        return 0 if v["all"] else 1
    if a.what == "table":
        for d in a.args:
            for f in sorted(os.listdir(d)):
                if f.endswith(".json"):
                    r = json.load(open(os.path.join(d, f)))
                    nn = r.get("night", {})
                    print("%-28s pass %-5s driving %5s %% trans %5s %% speed %5s cm/s pass %5s s refused %5s %%" % (
                        f, r.get("pass"), nn.get("driving_pct"), nn.get("translating_pct"),
                        nn.get("speed_moving_med_cms"), nn.get("pass_med_s"), nn.get("refused_pct")))
        return 0


if __name__ == "__main__":
    sys.exit(main())
