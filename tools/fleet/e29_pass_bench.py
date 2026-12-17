#!/usr/bin/env python3
"""e29: the planner's pass under the 10 Dec home run's real input rate, offline, closed loop. Simulator only: nothing
here touches a robot, a Pi or a camera.

The 10 Dec run (docs/results/home-2026-12-10-e28): the pass took 6.9 s (median) with three robots roaming, so the
receding horizon ran out before the next piece was booked and the robots stopped after every move. e28's planner
profile (e28_planner_profile.py) timed only Controller.tick in the fast simulator, where the robots' rows go straight
into the controller 10 times a second: it never saw the drain (46 % of the Pi's slow passes) and read ~1 ms a pass.

This bench runs the hard simulator (fastsim_realism, the measured profile, edge physics, the camera's sightings
through the tracking layer, three robots roaming) with the Pi's loop put back in:
  input     every robot message (RAW at the 10 Dec rates, FOLLOW, STEP, status) reaches the planner as the link's
            line does (rtype + its comma values, the robot's own ms), queued until the next pass, and is read there by
            the REAL freeroam.Runner.drain (a Runner with no link or sockets: only the queue); camera fixes are held
            until the next pass too, as freeroam.Runner.fixes reads them
  pass      drain, fixes, tick, timed on this thread's CPU clock (time.thread_time: other programs on this machine do
            not count), scaled by PI_FACTOR to the Pi, and the next pass starts that much later in simulated time
            (closed loop: a slow pass leaves more rows for the next one, as on the Pi). Each command the pass sends goes
            out at the pass's start plus the work done so far (x PI_FACTOR): the robots see it when the Pi would send it
  link      the link process's heartbeats every 0.5 s while the last pass started within ALIVE_S (3 s), as on the Pi
            (link_process.py): a pass longer than that lets the robots' watchdogs cut their moves, as on 10 Dec
  clock     the code under test reads the Pi's clock through the Runner's AC.now(): here the simulated time of the pass's
            start plus the work done so far (x PI_FACTOR)

PI_FACTOR: DERIVED (`factor`): the 10 Dec run's own pass profile says how much of the Pi's slow-pass time was spent in
drain (46.4 % of 3715 s) over the rows it drained (raw.csv + follow.csv + step.csv rows of the run); the same rows
replayed through the same drain on this machine (thread CPU time, main's code) give this machine's cost per row; the
factor is the ratio. ASSUMPTIONS (flagged in the e29 report): the slow passes covered nearly the whole run (729 of the
run's ~1000 passes; their 3715 s ~ the 63 min roam), and per-row cost does not depend on the backlog.

    python3 tools/fleet/e29_pass_bench.py factor --run RUNDIR [--code DIR]
    python3 tools/fleet/e29_pass_bench.py run --minutes 10 --seed 1 [--code DIR] [--factor F] [--env K=V ...] [--json]
    python3 tools/fleet/e29_pass_bench.py gate --minutes 3 [--code DIR]      exit 0: median pass on the Pi <= GATE_S

Version / changelog:
  e29-pass-bench-2026-12-10a  first version (e29).
"""
import argparse
import json
import math
import os
import queue
import statistics
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
VERSION = "e29-pass-bench-2026-12-14e34"   # e34: another table and robot names (make(board=...), starts_for: a grid 30 cm in for robots not in STARTS); the simulated robots deliver RAW rows at the raw_hz the controller sets (MIRLT_RAW_RATE), the controller told the modelled row cost (row_cost_s). Before: "e29-pass-bench-2026-12-12e33"   # e33: firmware 2026-12-12e33 and later send cl_rpm / cr_rpm (the commanded wheel rpm, the sim's cmd_now; nan when nothing was commanded for 250 ms) appended to each RAW row. Before: "e29-pass-bench-2026-12-11e32"   # e32: timing="model" (the coord bench's default): the pass is timed by a MODELLED cost (each drained row, edge test, pose read, tracking feed and camera-clock fit counted at its fitted cost, MODEL_COST_MS) instead of this machine's CPU clock, and the planner's own budgets read the same count (Controller.cpu_clock): a seed gives the same run on any machine and under any load; timing="cpu" as before. Before: "e29-pass-bench-2026-12-11e31b"   # e31b: each RAW row carries the two wheels' rpm from the simulator (a dead wheel at 0) and the step running; RUNEND rows and the robots' "busy" / "sleeping" lines reach the runner as on the Pi. Before: "e29-pass-bench-2026-12-10a"
GATE_S = 1.0           # the e29 gate: median pass on the Pi with three robots roaming. CHOSEN by the coordinator (10 Dec);
                       # DOE: yes (horizon length against pass time; e29 sizes the horizon from the measured pass anyway)
PI_FACTOR = 31.35      # DERIVED by `factor` (e29, 10 Dec, this container, main's code): the Pi's 3.11 ms a drained row / 0.099 ms here; it reproduces the 10 Dec pass (8.7 s median here, 6.9 s real). See the module text
RAW_HZ = {"Left": 48.0, "Right": 34.7, "Center": 34.6}   # MEASURED: raw.csv of the 10 Dec run (rows / s per robot)
ALIVE_S = 3.0          # link_process.ALIVE_S (not chosen here)
HB_S = 0.5             # link_process.HEARTBEAT_S
NAMES = ("Left", "Right", "Center")
STARTS = {"Left": (85.0, 95.0, -120.0), "Right": (88.0, 30.0, 150.0), "Center": (30.0, 60.0, 20.0)}   # e28 profile's
RAW_COLS = ("run,ms,step,wl_deg,wr_deg,wl_rpm,wr_rpm,v_cms,w_dps,x_cm,y_cm,th_deg,ax,ay,az,gx,gy,gz,roll_deg,"
            "pitch_deg,yaw_deg,dL_cm,dCL_cm,dC_cm,dCR_cm,dR_cm,dtop_cm,dbot_cm,lineL,lineC,lineR,battery,charging,"
            "lifted,swL,swR,raw_n").split(",")
RAW_COLS_E33 = RAW_COLS + ["cl_rpm", "cr_rpm"]   # (e33) firmware 2026-12-12e33 appends the commanded wheel rpm
E33_FW = "2026-12-12e33"
# the 10 Dec pass profile (pass_profile.txt): drain's inclusive share of the slow passes' 3715.0 s
PI_PROFILE = dict(work_s=3715.0, drain_share=0.464, slow=729, passes=1000)


def _paths(code):
    if code:
        sys.path.insert(0, os.path.abspath(code))
        sys.path.insert(1, os.path.join(os.path.dirname(os.path.abspath(code)), ""))
    if HERE not in sys.path:
        sys.path.insert(1 if code else 0, HERE)
    os.environ.setdefault("MIRLT_PLAN_SLOWDOWN", "0")


class _Q:
    """The Runner's queue (get_nowait / put), a plain list underneath."""

    def __init__(self):
        self.d = []
        self.i = 0

    def put(self, v):
        self.d.append(v)

    def get_nowait(self):
        if self.i >= len(self.d):
            self.d, self.i = [], 0
            raise queue.Empty
        v = self.d[self.i]
        self.i += 1
        return v

    def qsize(self):
        return len(self.d) - self.i


# (e32) the modelled pass cost, ms on the machine the bench was fitted on (x PI_FACTOR = the Pi). DERIVED: a
# non-negative least-squares fit of 2,100 passes' measured thread time (coord bench, 8 min, seeds 1 and 3, every fault
# on, e31 code) on the counts of these calls (R2 0.56; median and 95th percentile of the modelled pass within 0.1-0.2 s
# of the measured on the Pi's scale). Calls with no weight in the fit (curve tests, lane projections, own-pose lookups)
# are not counted. Refit: docs/results/e32/model_costfit.py (then nnls on the counts). CHOSEN as a model, not a
# DOE: it only has to rank builds on the same work, the same way every time.
MODEL_COST_MS = dict(row=0.0508, edge=0.0045, pos=0.0563, feed=0.0844, align=6.99)


class _Sess:
    def __init__(self):
        self.headers = {"RAW": RAW_COLS}


class _Link:
    def __init__(self, sim):
        self.session = _Sess()
        self.sim = sim

    def send_name(self, name, text):
        self.sim.ctrl_out(name, text)


def stub_runner(FR, ctrl, sim, clock):
    """A freeroam.Runner with only what drain / fixes / the pass need: no link, no sockets, no files."""
    R = object.__new__(FR.Runner)

    class AC:
        @staticmethod
        def now():
            return clock()
    R.AC = AC
    R.ctrl = ctrl
    R.q = _Q()
    R.link = _Link(sim)
    R.offsets = {}
    R.disc_drv = None
    R.pose_sock = None
    R.fw, R.run_exp, R.boots, R.params_read = {}, {}, {}, {}
    R.restarts = {n: 0 for n in ctrl.R}
    R.names = list(ctrl.R)
    R.frames = None
    R.t0 = None
    return R


def starts_for(names, board):
    """(e34) Start poses for robots not in STARTS (a bigger table, other names): on a grid over the board, 30 cm in and
    at least 40 cm apart (the free roam's own start rule), headings turning round the grid. Deterministic."""
    out = {}
    x0, y0, x1, y1 = board
    n = len(names)
    cols = max(1, int(math.ceil(math.sqrt(n))))
    rows = int(math.ceil(n / float(cols)))
    for k, nm in enumerate(names):
        if nm in STARTS and board[2] - board[0] < 130.0:
            out[nm] = STARTS[nm]
            continue
        i, j = k % cols, k // cols
        x = x0 + 30.0 + (x1 - x0 - 60.0) * (i + 0.5) / cols
        y = y0 + 30.0 + (y1 - y0 - 60.0) * (j + 0.5) / rows
        out[nm] = (round(x, 1), round(y, 1), float((k * 137) % 360 - 180))
    return out


def make(seed, minutes, factor, code=None, env=None, fw="2026-12-09e28", names=NAMES, closed=True, sets=(),
         timing="cpu", board=None):
    for k, v in (env or {}).items():
        os.environ[k] = v
    _paths(code)
    import freeroam_fastsim as F
    for kv in sets or ():                 # --set MODULE.NAME=VALUE: a constant tried (DOE runs)
        k_, v_ = kv.split("=", 1)
        m_, n_ = k_.rsplit(".", 1)
        setattr(__import__(m_), n_, type(getattr(__import__(m_), n_))(v_))
    import fastsim_realism as R_
    import freeroam as FR
    prof_ = R_.load_profile("measured")
    Base = R_.make_class(F)

    class PiSim(Base):
        """The hard simulator with the Pi's loop (see the module text)."""
        wheels_in_raw = True           # (e31b) the wheels reach the runner inside the RAW rows, as on the robots

        def setup_pi(self):
            self.pi_factor = float(factor)
            self.timing = timing
            self.W = [0.0]              # (e32) modelled work so far, ms on the fitted machine
            self.W_feed = 0.0           # ... done by the tracking layer between passes
            self.closed = closed
            self.in_pass = False
            self.pass_t0 = 0.0          # simulated time the pass started
            self.pass_c0 = 0.0          # thread CPU time when it started
            self.feed_cpu = 0.0         # tracking layer work between passes (the Pi does it in the pass)
            self.passes = []            # (t, work_s on this machine, rows drained)
            self.alive_t = 0.0
            self.hb_next = 0.0
            self.raw_acc = {}
            self.raw_last = {}
            self.rclk = {n: 1000.0 + 137.0 * k for k, n in enumerate(self.names)}   # each robot's own clock
            self.fwd = 0
            self.zero_verdicts = 0
            c = self.ctrl
            c.link_separate = True                       # the 10 Dec run: heartbeats from the link process
            # the Pi's planning pace (e22 plan_slot; e29 search_over): on the Pi plan_slowdown is 1 and its clock is
            # the Pi's; here this machine's clock x PI_FACTOR (the simulators' 0 turns the pacing off)
            c.plan_slowdown = self.pi_factor
            c.work_clock = lambda: time.thread_time() * self.pi_factor
            if self.timing == "model":
                self.model_hooks(c)
            self.runner = stub_runner(FR, c, self, self.pi_clock)
            self.raw_set = {}                            # (e34) each robot's raw_hz as set by the controller
            # (e34, MIRLT_RAW_RATE) the cost of one RAW row on "this computer": the model's row cost x the Pi factor
            c.row_cost_s = MODEL_COST_MS["row"] * self.pi_factor / 1000.0 if self.timing == "model" else None
            rc0 = self.robot_cmd

            def robot_cmd(name, text):
                if text.startswith("set raw_hz "):
                    try:
                        self.raw_set[name] = float(text.split()[2])
                    except (IndexError, ValueError):
                        pass
                return rc0(name, text)
            self.robot_cmd = robot_cmd
            self._tick0 = c.tick
            c.tick = self._tick_stub
            self.pass_s = self._pass
            d0 = self.down.send

            def down_send(t, fn, *a):
                if self.in_pass:
                    t = self.pi_clock()                  # sent when the Pi would send it: part-way through the pass
                if fn == self.fuse:
                    self.fwd += 1
                d0(t, fn, *a)
            self.down.send = down_send
            if self.src is not None:
                lay = self.src.layer
                f0 = lay.feed

                def feed(*a, **k):
                    q = time.thread_time()
                    w_ = self.W[0]
                    if self.timing == "model":
                        self.W[0] += MODEL_COST_MS["feed"]
                    try:
                        return f0(*a, **k)
                    finally:
                        if not self.in_pass:
                            self.feed_cpu += time.thread_time() - q
                            self.W_feed += self.W[0] - w_
                lay.feed = feed
            ev0 = c.event

            def event(r, kind, text, *a, **k):
                if kind == "did not move" and "not physically possible" in str(text) and (
                    " in 0.0" in str(text) or " in -" in str(text)):
                    self.zero_verdicts += 1
                return ev0(r, kind, text, *a, **k)
            c.event = event

        def model_hooks(self, c):
            """(e32) Count the calls the cost model weighs (MODEL_COST_MS); the planner's budgets read the count."""
            W, M = self.W, MODEL_COST_MS
            import freeroam_core as FC_
            ed0 = FC_.edge_dist

            def edge_dist(*a, **k):
                W[0] += M["edge"]
                return ed0(*a, **k)
            FC_.edge_dist = edge_dist
            pos0 = c.pos

            def pos(*a, **k):
                W[0] += M["pos"]
                return pos0(*a, **k)
            c.pos = pos
            al0 = c.align_cams

            def align_cams(*a, **k):
                # (e32) with the camera clock's fit moved off the planner's pass (MIRLT_CAM_CLOCK_SMOOTH) it is not
                # the pass's work
                if not getattr(FC_, "CAM_SMOOTH", False):
                    W[0] += M["align"]
                return al0(*a, **k)
            c.align_cams = align_cams
            c.cpu_clock = lambda: W[0] / 1000.0
            c.work_clock = lambda: W[0] / 1000.0 * self.pi_factor

        def pi_clock(self):
            if not self.in_pass:
                return self.t
            if self.timing == "model":
                return self.pass_t0 + (self.W[0] - self.pass_w0) / 1000.0 * self.pi_factor
            return self.pass_t0 + (time.thread_time() - self.pass_c0) * self.pi_factor

        # -- robot -> Pi: every message as the link's line, queued for the next pass's drain -----------------------
        def up(self, b, kind, *args):
            if b.dead or getattr(b, "mute", False):
                return
            ms = int(round((self.t + self.rclk[b.name]) * 1000.0))
            self.upn.send(self.t, self._arrive, b.name, kind, args, ms)

        def _arrive(self, name, kind, args, ms):
            q, run = self.runner.q, "SIM-1"
            if kind == "rawfull":
                t_, v, ww, gz, still, ax, front, line = args[:8]
                rr, pp, _ = self.raw_last.get(name, (0.0, 0.0, 0.0))
                vals = dict.fromkeys(self.raw_cols, "0")
                self.wheels_in_raw = True              # (e31b) the wheels go in the RAW rows, as on the robots
                wh = getattr(self.bots[name], "wheels_now", None)
                vals.update(run=run, ms=str(ms), v_cms="%.1f" % (v * 10.0 * 1.08), w_dps="%.2f" % (ww * 1.08),
                            wl_rpm="0.00" if still else ("%.2f" % abs(wh[0]) if wh else "%.2f" % (10.0 + abs(v))),
                            wr_rpm="0.00" if still else ("%.2f" % abs(wh[1]) if wh else "%.2f" % (10.0 + abs(v))),
                            step="1" if (wh and wh[2]) else "0",
                            cl_rpm=self.cmd_col(name, 0), cr_rpm=self.cmd_col(name, 1),
                            ax="%.4f" % ax, ay="0.0000", az="-0.9800", gz="%.3f" % gz, roll_deg="%.2f" % rr,
                            pitch_deg="%.2f" % pp, dC_cm="%.1f" % (front if front is not None else 200.0),
                            lineL="%d" % line[0], lineC="%d" % line[1], lineR="%d" % line[2], lifted="0")
                hz_ = RAW_HZ.get(name, 35.0) * min(1.0, self.raw_set.get(name, 50.0) / 50.0)   # (e34) set raw_hz
                self.raw_acc[name] = self.raw_acc.get(name, 0.0) + hz_ * F.DT
                k = int(self.raw_acc[name])
                self.raw_acc[name] -= k
                for j in range(k):
                    vals["ms"] = str(ms - int(round(1000.0 * (k - 1 - j) / hz_)))
                    q.put((self.t, name, "D", "RAW", [vals[c_] for c_ in self.raw_cols]))
            elif kind == "raw":
                self.raw_last[name] = (args[0], args[1], args[2])
            elif kind == "wheels":
                self.__dict__.setdefault("wheels_last", {})[name] = (args[0], args[1], args[2])   # (e31b)
            elif kind == "runend":
                q.put((self.t, name, "D", "RUNEND", [run, str(args[0] if args else "stopped")]))      # (e31b)
            elif kind == "msg":
                q.put((self.t, name, "M", None, "%s: %s" % (name, args[0])))                         # (e31b)
            elif kind == "step":
                sid, st = args[0], args[1]
                info = args[2] if len(args) > 2 else ""
                b = self.bots[name]
                q.put((self.t, name, "D", "STEP", [run, str(sid), st, str(ms), "%.2f" % b.ox, "%.2f" % b.oy,
                                                    "%.2f" % b.oth, "100.0", str(info)]))
            elif kind == "follow":
                st, x, y, th, cur, ld, lf = args[:7]
                q.put((self.t, name, "D", "FOLLOW", [run, str(ms), str(cur), st, "0", str(ld), str(lf), "%.2f" % x,
                                                      "%.2f" % y, "%.2f" % th]))
            elif kind == "status":
                q.put((self.t, name, "M", None, "status (firmware %s) battery %d%%" % (args[0], int(args[1]))))
            elif kind == "fspd":
                q.put((self.t, name, "D", "FSPD", [run]))
            else:
                self.ctrl_in(name, kind, args)

        def cmd_col(self, name, i):
            """(e33) Firmware 2026-12-12e33's cl_rpm / cr_rpm: what setDrive last commanded (nan when nothing for 250 ms)."""
            b = self.bots[name]
            c = getattr(b, "cmd_now", None)
            if c is None or self.t - c[2] > 0.25 or b.cur is None and b.coast is None:
                return "nan"
            return "%.1f" % c[i]

        def raw(self):
            """A base row every simulated step (20 a second); _arrive sends each as many times as the 10 Dec robots
            sent theirs (RAW_HZ), its ms spread: the drain's work per second as on the Pi."""
            for n in self.names:
                self.next_raw[n] = 0.0
            Base.raw(self)

        # -- the link process: heartbeats while the planner's last pass started within ALIVE_S ----------------------
        def follow_records(self):
            super().follow_records()
            if self.t >= self.hb_next:
                self.hb_next = self.t + HB_S
                c_ = self.ctrl
                alive_s = max(ALIVE_S, c_.h_s()) if (getattr(F.FC, "HORIZON_MEASURED", False) and
                                                       hasattr(c_, "h_s")) else ALIVE_S   # link_process.set_alive_s
                if self.t - self.alive_t <= alive_s:
                    for n in self.names:
                        self.down._send_raw(self.t, self.robot_cmd, n, "status")

        # -- the camera's fixes wait for the pass (freeroam.Runner.fixes reads them there) ---------------------------
        def _deliver(self):
            if self.in_pass:
                super()._deliver()

        # -- the pass -------------------------------------------------------------------------------------------
        def _tick_stub(self, t):
            if getattr(self, "_ticked", False):
                self._ticked = False
                return
            return self._tick0(t)

        def _pass(self, t):
            """One pass at simulated time t: the Runner's drain, the fixes, the tick; returns its length on the Pi."""
            c = self.ctrl
            self.alive_t = t
            self.in_pass, self.pass_t0, self.pass_c0 = True, t, time.thread_time()
            nrows = self.runner.q.qsize()
            self.pass_w0 = self.W[0]
            if self.timing == "model":
                self.W[0] += MODEL_COST_MS["row"] * nrows
            try:
                R = self.runner
                if hasattr(R, "pass_work"):
                    R.fixes = self._fixes
                    R.pass_work(t)
                else:
                    R.drain()
                    self._fixes()
                    self._tick0(t)
            finally:
                work = time.thread_time() - self.pass_c0 + self.feed_cpu
                if self.timing == "model":
                    work = (self.W[0] - self.pass_w0 + self.W_feed) / 1000.0
                self.feed_cpu = 0.0
                self.W_feed = 0.0
                self.in_pass = False
            self._ticked = True
            self.passes.append((round(t, 2), work, nrows))
            if not self.closed:
                return None
            return work * self.pi_factor

        def _fixes(self):
            self._deliver()

        def truth(self):
            super().truth()
            k = int(self.t // 10.0)                 # each 10 s: the share of robot-time spent driving (truth speed)
            ser = self.__dict__.setdefault("mv_series", [])
            if not ser or ser[-1][0] != k * 10:
                ser.append([k * 10, 0, 0])
            for b in self.bots.values():
                ser[-1][2] += 1
                ser[-1][1] += 1 if abs(b.v) > 0.3 else 0

    import fastsim_realism as _R
    kw = dict(camera="detections", sensors=True, edge_physics=True, workspace=True, names=tuple(names),
              starts=starts_for(names, board or F.BOARD), fw=fw)
    if board:
        kw["board"] = tuple(board)      # (e34) another table (table8: 244 x 244 cm)
    s = PiSim(seed, minutes / 60.0, profile="measured", prof=prof_, faults={}, **kw)
    s._timing = timing
    # the link process's heartbeats are not lost with the planner's packets: a plain send
    import types
    s.down._send_raw = types.MethodType(lambda self_, t, fn, *a: self_.q.append((t + 0.01, fn, a)), s.down)
    s.raw_cols = RAW_COLS_E33 if str(fw) >= E33_FW else RAW_COLS      # (e33) the commanded rpm columns
    s.setup_pi()
    try:
        s.runner.link.session.headers["RAW"] = list(s.raw_cols)
    except AttributeError:
        pass
    return s


def stats(s):
    """The run's measures: pass time on the Pi, time driving, stops after a move, watchdog cuts, fix refusals."""
    sm = s.summary()
    pw = sorted(w * s.pi_factor for _, w, _ in s.passes[20:]) or [0.0]
    # the time-weighted median: the pass length that half of the run's time was spent in (what a robot meets at a
    # random moment; the count median is pulled down by the many short passes between two long ones)
    tot, acc, tmed = sum(pw), 0.0, pw[-1]
    for w in pw:
        acc += w
        if acc >= 0.5 * tot:
            tmed = w
            break
    sp = sm["speed"]["robot"]
    rej = sum(v for k, v in s.stats.items() if k.startswith("fw_rej_"))
    out = dict(version=VERSION, minutes=round(s.t / 60.0, 2), robots=list(s.names), pi_factor=s.pi_factor,
               fw=s.bots[s.names[0]].fw, seed=s.seed,
               passes=len(s.passes), pass_med_s=round(statistics.median(pw), 3),
               pass_p95_s=round(pw[int(0.95 * (len(pw) - 1))], 3), pass_max_s=round(pw[-1], 3),
               pass_tmed_s=round(tmed, 3),
               rows_per_pass_med=statistics.median([n for *_, n in s.passes[20:]] or [0]),
               driving_pct=round(sum(v["moving_pct"] for v in sp.values()) / max(1, len(sp)), 1),
               driving_pct_robot={n: v["moving_pct"] for n, v in sp.items()},
               stops=sm["speed"]["zeros"], stops_per_robot_h=round(sm["speed"]["zeros"] / max(1e-6, s.t / 3600.0) /
                                                                   max(1, len(sp)), 1),
               stop_why=sm["speed"]["why"],
               watchdog_cuts=s.stats["watchdog_stops"], fixes_forwarded=s.fwd, fixes_refused=rej,
               fix_refused_pct=round(100.0 * rej / max(1, s.fwd), 1),
               refused_by={k[7:]: v for k, v in s.stats.items() if k.startswith("fw_rej_")},
               zero_s_verdicts=s.zero_verdicts, moves=sm["moves"], falls=sm["falls"], hangs=sm["hangs"],
               contacts=sm["contacts"])
    try:
        import freeroam_core as FC
        out["core"] = FC.VERSION.split('"')[0][:40]
    except Exception:  # noqa: BLE001
        pass
    return out


def run(seed, minutes, factor, code=None, env=None, closed=True, prof=None, fw="2026-12-09e28", sets=()):
    s = make(seed, minutes, factor, code, env, fw=fw, closed=closed, sets=sets)
    if prof:
        import cProfile
        import pstats
        pr = cProfile.Profile(time.thread_time)
        p0 = s._pass

        def _pass(t):
            pr.enable()
            try:
                return p0(t)
            finally:
                pr.disable()
        s.pass_s = _pass
    s.run()
    if prof:
        with open(prof, "w") as f:
            pstats.Stats(pr, stream=f).sort_stats("cumulative").print_stats(70)
            pstats.Stats(pr, stream=f).sort_stats("tottime").print_stats(40)
    out = stats(s)
    out["cpu_per_sim_s_ms"] = round(1e3 * sum(w for _, w, _ in s.passes) / max(1e-6, s.t), 2)
    out["pass_list"] = [(t, round(w * s.pi_factor, 4)) for t, w, _ in s.passes]       # (sim time, the Pi's pass s)
    out["moving_series"] = getattr(s, "mv_series", [])
    return out


def factor_from_run(run_dir, code=None, n_rows=60000):
    """PI_FACTOR from the 10 Dec run: the Pi's drain cost per row (its pass profile over the run's rows) against the
    same rows' drain cost on this machine (thread CPU time)."""
    import csv
    _paths(code)
    rows = {}
    for tbl in ("raw", "follow", "step"):
        p = os.path.join(run_dir, tbl + ".csv")
        with open(p) as f:
            rows[tbl] = sum(1 for _ in f) - 1
    total = sum(rows.values())
    pi_per_row = PI_PROFILE["work_s"] * PI_PROFILE["drain_share"] / total
    # this machine: a simulated three-robot roam brought to a running state, then the real rows through drain
    s = make(1, 0.5, 1.0, code=code, closed=False)
    s.run()
    R = s.runner
    c = s.ctrl
    while True:
        try:
            R.q.get_nowait()
        except queue.Empty:
            break
    hdr = {}
    lines = []
    for tbl, rt in (("raw", "RAW"), ("follow", "FOLLOW"), ("step", "STEP")):
        with open(os.path.join(run_dir, tbl + ".csv")) as f:
            rd = csv.reader(f)
            h = next(rd)
            hdr[rt] = h[2:]
            for k, row in enumerate(rd):
                if k >= n_rows * rows[tbl] // total:
                    break
                lines.append((float(row[1]), row[0], rt, row[2:]))
    lines.sort()
    R.link.session.headers = {"RAW": hdr["RAW"]}
    t_off = s.t - lines[0][0]
    work = 0.0
    k = 0
    while k < len(lines):
        blk = lines[k:k + 200]
        k += 200
        for t, n, rt, vals in blk:
            if n in c.R:
                R.q.put((t + t_off, n, "D", rt, vals))
        c.t = blk[-1][0] + t_off
        q0 = time.thread_time()
        R.drain()
        work += time.thread_time() - q0
    here = work / max(1, len(lines))
    return dict(rows_run=rows, pi_s_per_row=round(pi_per_row * 1e3, 4), here_s_per_row=round(here * 1e3, 4),
                factor=round(pi_per_row / here, 2), rows_replayed=len(lines), unit="ms per row")


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=("run", "gate", "factor"))
    ap.add_argument("--minutes", type=float, default=10.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--code", default=None, help="another tools/fleet (e.g. main's) first on the path")
    ap.add_argument("--factor", type=float, default=None)
    ap.add_argument("--env", nargs="*", default=[])
    ap.add_argument("--run", default=None, help="factor: the 10 Dec run folder")
    ap.add_argument("--open", action="store_true", help="open loop: every pass 50 ms (pass time only measured)")
    ap.add_argument("--json", default=None, help="write the result here too")
    ap.add_argument("--prof", default=None, help="cProfile of the passes (thread CPU) into this file")
    ap.add_argument("--set", nargs="*", default=[], help="MODULE.NAME=VALUE constants (e.g. freeroam_core.H_PASS_K=3)")
    ap.add_argument("--fw", default="2026-12-09e28", help="the simulated robots' firmware (e29: 2026-12-10e29)")
    a = ap.parse_args(argv)
    env = dict(e.split("=", 1) for e in a.env)
    if a.cmd == "factor":
        out = factor_from_run(a.run, a.code)
    else:
        out = run(a.seed, a.minutes, a.factor or PI_FACTOR, a.code, env, closed=not a.open, prof=a.prof, fw=a.fw, sets=a.set)
        out["gate_s"] = GATE_S
        # the gate: both the median pass and the time-weighted median at or under GATE_S
        out["gate"] = "PASS" if max(out["pass_med_s"], out["pass_tmed_s"]) <= GATE_S else "FAIL"
    print(json.dumps({k: v for k, v in out.items() if k not in ("pass_list", "moving_series")}), flush=True)
    if a.json:
        with open(a.json, "w") as f:
            json.dump(out, f, indent=1)
    if a.cmd == "gate":
        return 0 if out["gate"] == "PASS" else 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
