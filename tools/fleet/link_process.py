#!/usr/bin/env python3
"""(e26, MIRLT_LINK_PROCESS=separate; the planning audit's design 1a and 9) The robots' heartbeats from a small process of
its own, so a slow planner pass no longer lets the robots' 1.5 s watchdog brake a committed move, and the watchdog is
never stretched (e25's pass_watch) nor the drives scaled down for it.

It sends `status` (what the planner sent as its heartbeat before; every robot firmware answers it) to each robot every
HEARTBEAT_S, but ONLY while the planner is alive: the planner stamps a shared clock at every pass (alive()), and once that
stamp is older than ALIVE_S the heartbeats stop, so a planner that has really stalled or died still lets every robot's
watchdog brake it (old firmware) exactly as before. ALIVE_S is the committed time the planner keeps on every robot
(the horizon), so a robot never drives past what was planned and reserved for it.

    lp = LinkProcess({"Left": "192.168.1.31", ...});  lp.alive() every pass;  lp.ips({...}) when they change;  lp.close()

Version / changelog:
  link-process-2026-12-05e26  first version.
  link-process-2026-12-05e26a (the e26 audit) Ctrl+C (stopall, freeroam-stop) no longer prints a traceback from this
                              process (it ignores SIGINT and ends on the planner's stop flag), and it ends by itself
                              when the planner's process is gone (killed outright: no idle process left behind).
  link-process-2026-12-05e26d (home 5 Dec: 2 watchdog cuts at 0.0 and 1.3 s while the first planner pass took 5.4 s)
                              MIRLT_LINK_START=start: heartbeats from the process's own start. The planner sends them
                              itself while the process starts (spawn re-imports the planner's modules: seconds on the Pi)
                              and the process says when it is up; then they go on through the planner's FIRST pass for at
                              most FIRST_PASS_S, and after it only while the planner stamps passes (ALIVE_S), as before.
                              The watchdog keeps its meaning: a planner process that is gone ends this one (no more
                              heartbeats); a planner hung in its first pass is cut off after FIRST_PASS_S; a link process
                              that dies hands the heartbeats back to the planner's pass (freeroam.py, the e26 audit).
                              first-pass: e26's way exactly.
"""
import multiprocessing as mp
import os
import signal
import socket
import time

VERSION = "link-process-2026-12-10e29"   # e29: the heartbeats go on for the planner's measured horizon (set_alive_s, MIRLT_HORIZON), never under ALIVE_S. Before: "link-process-2026-12-05e26d"
CMD_PORT = 5006          # alvik_console.CMD_PORT (laptop -> robot)
HEARTBEAT_S = 0.5        # freeroam_core.HEARTBEAT_S (not chosen anew)
ALIVE_S = 3.0            # CHOSEN = the planning horizon H (planning audit: 3 s, over the 1.5 s watchdog plus one slow pass);
                         # DOE: yes, with H (standing after a Pi stall against re-plan freedom)
FIRST_PASS_S = 8.7       # (e26d) DERIVED: the longest planner pass measured on the Pi (4 Dec morning, pi_monitor.csv; the
                         # e25 simulator's slow_pi cap); 5 Dec's first pass took 5.4 s. A first pass longer than this is a
                         # hung planner: the heartbeats stop and the watchdogs brake. DOE: no; re-derive from the passes
UP_WAIT_S = 20.0         # (e26d) CHOSEN: how long the planner waits for the process to say it is up, sending the
                         # heartbeats itself meanwhile; on no answer it keeps the in-loop heartbeats. DOE: no (a timeout
                         # for a failure; the start normally takes 1-3 s)


def _serve(ips, alive, on, q, ppid=None, up=None, passes=None, alive_s=ALIVE_S, first_s=0.0, hb_s=HEARTBEAT_S,
           port=CMD_PORT):
    try:
        signal.signal(signal.SIGINT, signal.SIG_IGN)   # (e26 audit) the planner ends it (on = 0), not Ctrl+C
    except (ValueError, OSError):
        pass
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    ips = dict(ips)
    sent = 0
    t_up = time.time()
    if up is not None:
        up.value = 1                                   # (e26d) the planner stops sending them itself
    while on.value:
        if ppid is not None and os.getppid() != ppid:
            break                                      # (e26 audit) the planner's process is gone
        t = time.time()
        try:
            while not q.empty():
                ips = dict(q.get_nowait())
        except Exception:      # noqa: BLE001
            pass
        first = passes is not None and first_s > 0 and passes.value < 2 and t - t_up <= first_s
        a_s = alive_s.value if hasattr(alive_s, "value") else alive_s    # (e29) the planner's horizon, as it changes
        if t - alive.value <= a_s or first:
            for ip in ips.values():
                try:
                    tx.sendto(b"status", (ip, port))
                    sent += 1
                except OSError:
                    pass
        time.sleep(hb_s)


def start_mode():
    try:
        import safety_group as SG
        return SG.value("MIRLT_LINK_START")
    except Exception:          # noqa: BLE001
        return "start"


class LinkProcess:
    def __init__(self, ips, mode=None, alive_s=ALIVE_S, first_s=FIRST_PASS_S, hb_s=HEARTBEAT_S, up_wait_s=UP_WAIT_S,
                 port=CMD_PORT):
        """mode: MIRLT_LINK_START (start | first-pass); the times are the module's unless a test shrinks them."""
        self.mode = mode or start_mode()
        ctx = mp.get_context("spawn")
        self._alive = ctx.Value("d", time.time())
        self._on = ctx.Value("b", 1)
        self._up = ctx.Value("b", 0)
        self._passes = ctx.Value("i", 0)
        self._alive_s = ctx.Value("d", float(alive_s))   # (e29) the horizon the planner keeps (set_alive_s)
        self._q = ctx.Queue()
        start = self.mode == "start"
        self.p = ctx.Process(target=_serve, args=(dict(ips), self._alive, self._on, self._q, os.getpid()), daemon=True,
                             kwargs=dict(up=self._up, passes=self._passes, alive_s=self._alive_s,
                                         first_s=first_s if start else 0.0, hb_s=hb_s, port=port), name="link")
        self.p.start()
        self.parent_sent = 0
        if start:
            # (e26d) until the process says it is up, the planner feeds the watchdogs itself
            tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            t_end = time.time() + up_wait_s
            last = 0.0
            try:
                while not self._up.value and self.p.is_alive() and time.time() < t_end:
                    if time.time() - last >= hb_s:
                        last = time.time()
                        for ip in dict(ips).values():
                            try:
                                tx.sendto(b"status", (ip, port))
                                self.parent_sent += 1
                            except OSError:
                                pass
                    time.sleep(0.02)
            finally:
                tx.close()
            self._alive.value = time.time()

    @property
    def up(self):
        return bool(self._up.value)

    def alive(self):
        """The planner finished a pass: heartbeats go on for ALIVE_S from now. (e26d) The first call is the start of the
        first pass; from the second on, the first-pass allowance is over."""
        self._alive.value = time.time()
        with self._passes.get_lock():
            self._passes.value += 1

    def set_alive_s(self, s):
        """(e29, MIRLT_HORIZON) Heartbeats go on this long after a pass started: the horizon the planner keeps booked
        (a pass longer than its 95th percentile no longer lets the watchdogs cut moves the planner already booked)."""
        try:
            self._alive_s.value = max(ALIVE_S, float(s))
        except Exception:      # noqa: BLE001
            pass

    def ips(self, ips):
        try:
            self._q.put(dict(ips))
        except Exception:      # noqa: BLE001
            pass

    def close(self):
        self._on.value = 0
        try:
            self.p.join(timeout=2.0)
        except Exception:      # noqa: BLE001
            pass
