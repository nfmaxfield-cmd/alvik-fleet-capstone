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
"""
import multiprocessing as mp
import os
import signal
import socket
import time

VERSION = "link-process-2026-12-05e26a"
CMD_PORT = 5006          # alvik_console.CMD_PORT (laptop -> robot)
HEARTBEAT_S = 0.5        # freeroam_core.HEARTBEAT_S (not chosen anew)
ALIVE_S = 3.0            # CHOSEN = the planning horizon H (planning audit: 3 s, over the 1.5 s watchdog plus one slow pass);
                         # DOE: yes, with H (standing after a Pi stall against re-plan freedom)


def _serve(ips, alive, on, q, ppid=None):
    try:
        signal.signal(signal.SIGINT, signal.SIG_IGN)   # (e26 audit) the planner ends it (on = 0), not Ctrl+C
    except (ValueError, OSError):
        pass
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    ips = dict(ips)
    sent = 0
    while on.value:
        if ppid is not None and os.getppid() != ppid:
            break                                      # (e26 audit) the planner's process is gone
        t = time.time()
        try:
            while not q.empty():
                ips = dict(q.get_nowait())
        except Exception:      # noqa: BLE001
            pass
        if t - alive.value <= ALIVE_S:
            for ip in ips.values():
                try:
                    tx.sendto(b"status", (ip, CMD_PORT))
                    sent += 1
                except OSError:
                    pass
        time.sleep(HEARTBEAT_S)


class LinkProcess:
    def __init__(self, ips):
        ctx = mp.get_context("spawn")
        self._alive = ctx.Value("d", time.time())
        self._on = ctx.Value("b", 1)
        self._q = ctx.Queue()
        self.p = ctx.Process(target=_serve, args=(dict(ips), self._alive, self._on, self._q, os.getpid()), daemon=True,
                             name="link")
        self.p.start()

    def alive(self):
        """The planner finished a pass: heartbeats go on for ALIVE_S from now."""
        self._alive.value = time.time()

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
