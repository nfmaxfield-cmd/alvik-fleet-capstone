#!/usr/bin/env python3
"""(e28) Where a slow planner pass spends its time, on the Pi, during a real run (MIRLT_PASS_PROFILE, the Safety group).

The 5 Dec 4-hour run: the free roam's pass took 2.3-3.1 s whenever two robots were roaming, the planner's process at 99 %
of its core; the same code on the simulator takes about a millisecond a pass (tools/fleet/e28_planner_profile.py). The
cause could not be found offline, so the run measures it itself:

  a sampler thread looks at the planner thread's stack every SAMPLE_S (sys._current_frames: no tracing, nothing added to
  the pass itself); the samples of each pass are kept only when that pass turns out slower than SLOW_S (0.5 s, the e28
  gate's mark for a pass on the Pi); every FLUSH_S the counts are written
  to pass_profile.txt in the run folder: per function (file:line name), the share of slow-pass samples in which it was
  on the stack (inclusive) and on top (its own time), with the slow passes counted.

Costs: one sleeping thread, 20 stack looks a second; a fast pass's samples are dropped. MIRLT_PASS_PROFILE=off: not
started.

Version / changelog:
  pass-profile-2026-12-09a  first version (e28).
"""
import collections
import os
import sys
import threading
import time

VERSION = "pass-profile-2026-12-09a"
SLOW_S = 0.5         # a pass this slow is profiled: the e28 gate's own mark for the Pi (the median pass with two robots
                     # roaming at or under 0.5 s); 10 x the loop's 50 ms aim. Not tuned; DOE: no
SAMPLE_S = 0.05      # CHOSEN: 20 looks a second (a 2 s pass gives 40 samples). DOE: no (a measurement setting)
FLUSH_S = 60.0       # written every minute (a crash loses at most that)
TOP_N = 60


class PassProfiler:
    def __init__(self, out_dir, limit_s, thread_id=None):
        self.path = os.path.join(out_dir, "pass_profile.txt") if out_dir else None
        self.limit_s = float(limit_s)
        self.tid = thread_id or threading.get_ident()
        self.buf = []                       # this pass's samples: tuples of (file:line func) from the bottom up
        self.incl = collections.Counter()
        self.own = collections.Counter()
        self.slow_n = 0
        self.slow_s = 0.0
        self.samples = 0
        self.passes = 0
        self.lock = threading.Lock()
        self.stop_ev = threading.Event()
        self.t_flush = time.time()
        self.th = threading.Thread(target=self._run, name="pass-profile", daemon=True)
        self.th.start()

    def _run(self):
        while not self.stop_ev.wait(SAMPLE_S):
            fr = sys._current_frames().get(self.tid)
            if fr is None:
                continue
            st = []
            while fr is not None and len(st) < 80:
                co = fr.f_code
                st.append("%s:%d %s" % (os.path.basename(co.co_filename), co.co_firstlineno, co.co_name))
                fr = fr.f_back
            with self.lock:
                self.buf.append(tuple(st))

    def pass_done(self, work_s):
        """Call at the end of every pass with its work time: its samples count only when it was slow."""
        with self.lock:
            buf, self.buf = self.buf, []
            self.passes += 1
            if work_s >= self.limit_s:
                self.slow_n += 1
                self.slow_s += work_s
                for st in buf:
                    self.samples += 1
                    if st:
                        self.own[st[0]] += 1
                    for f in set(st):
                        self.incl[f] += 1
        if self.path and time.time() - self.t_flush >= FLUSH_S:
            self.flush()

    def flush(self):
        self.t_flush = time.time()
        if not self.path:
            return
        with self.lock:
            n = max(1, self.samples)
            lines = ["pass profile (%s): %d of %d passes were slower than %.2f s (%.1f s of work in them); %d stack "
                     "samples from them, every %.2f s" % (VERSION, self.slow_n, self.passes, self.limit_s, self.slow_s,
                                                           self.samples, SAMPLE_S),
                     "", "on the stack (inclusive)  own (on top)  function"]
            for f, k in self.incl.most_common(TOP_N):
                lines.append("%6.1f %%  %6.1f %%  %s" % (100.0 * k / n, 100.0 * self.own.get(f, 0) / n, f))
        try:
            with open(self.path + ".tmp", "w") as fh:
                fh.write("\n".join(lines) + "\n")
            os.replace(self.path + ".tmp", self.path)
        except OSError:
            pass

    def close(self):
        self.stop_ev.set()
        self.flush()
