#!/usr/bin/env python3
"""e28: the planner's pass against the number of roaming robots, offline (home 5 Dec 4 h run: 0.11 s a pass with one
robot roaming, 2.3 s with two, on the Pi). Simulator only: nothing here touches a robot, a Pi or a camera.

    python3 tools/fleet/e28_planner_profile.py --robots 1,2,3 --minutes 4 [--code DIR] [--env K=V ...] [--prof out.txt]

Each run is the hard simulator's home roam (the e25 cases' "roam" set-up, the night's proven workspace on) with only
the first N robots on the board, all roaming. Every controller pass (Controller.tick) is timed on this machine's clock;
the report gives the median and 95th percentile of the pass, and the same scaled by PI_FACTOR for the Pi.

PI_FACTOR 3.8 is the coordinator's scaling for this machine against the Pi 4 (given for the e28 gate; not measured
here). The gate: median pass with two roaming robots at or under 0.5 s on the Pi (0.13 s here).

Version / changelog:
  e28-planner-profile-2026-12-09a  first version.
"""
import argparse
import cProfile
import io
import json
import os
import pstats
import statistics
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
VERSION = "e28-planner-profile-2026-12-09a"
PI_FACTOR = 3.8        # given (coordinator, e28): this machine's pass x 3.8 = the Pi's. Not measured here; DOE: no
NAMES = ("Left", "Right", "Center")


def run(n, minutes, seed, code=None, env=None, prof=None, fw=None, case=None, pass_s=None):
    for k, v in (env or {}).items():
        os.environ[k] = v
    os.environ.setdefault("MIRLT_PLAN_SLOWDOWN", "0")
    if code:
        sys.path.insert(0, code)
    if HERE not in sys.path:
        sys.path.insert(1 if code else 0, HERE)
    import freeroam_fastsim as F
    import fastsim_realism as R
    prof_ = R.load_profile("measured")
    Base = R.make_class(F)
    starts = {"Left": (85.0, 95.0, -120.0), "Right": (88.0, 30.0, 150.0), "Center": (30.0, 60.0, 20.0)}
    names = NAMES[:n]
    kw = dict(camera="detections", sensors=True, edge_physics=True, workspace=True, names=names,
              starts={k: starts[k] for k in names})
    if fw:
        kw["fw"] = fw
    if case:
        # an e25 case's set-up (e.g. tip_tail_11.5: Center hung tail-out at the start, Left and Right roaming, as the
        # first 45 min of the 5 Dec run), run for the asked minutes
        import e25_cases as EC
        s = EC.make_sim(case, seed, minutes / 60.0, fw, None, None)
    else:
        s = Base(seed, minutes / 60.0, profile="measured", prof=prof_, faults={}, **kw)
    if pass_s:
        s.pass_s = float(pass_s)     # the planner's pass this long (the Pi's: does the work per pass grow with it?)
    c = s.ctrl
    times, tick_only = [], []
    tick0 = c.tick
    pr = cProfile.Profile() if prof else None
    # a pass's work as freeroam.py's loop does it: the robots' rows and the camera's fixes that arrived since the last
    # pass (the tracking layer, on_fix) plus the planner's tick. The simulator's own physics (bot_step), truth sampling
    # and its loop are not the Pi's work: timed and taken off
    st = dict(last=None, sim=0.0)
    for nm in ("bot_step", "truth", "visit"):
        f0 = getattr(s, nm)

        def wrap(*a, _f=f0, **k):
            q = time.perf_counter()
            try:
                return _f(*a, **k)
            finally:
                st["sim"] += time.perf_counter() - q
        setattr(s, nm, wrap)

    def tick(t, _t0=tick0):
        a = time.perf_counter()
        try:
            return _t0(t)
        finally:
            b = time.perf_counter()
            tick_only.append(b - a)
            if st["last"] is not None:
                times.append(max(0.0, (b - st["last"]) - st["sim"]))
            st["last"], st["sim"] = b, 0.0
    c.tick = tick
    if pr is not None:
        pr.enable()
    s.run()
    if pr is not None:
        pr.disable()
    roaming = sum(1 for r in c.R.values() if r.mode not in ("out", "gone"))
    times.sort()
    out = dict(robots=n, roaming_at_end=roaming, passes=len(times),
               med_s=round(statistics.median(times), 4) if times else None,
               p95_s=round(times[int(0.95 * (len(times) - 1))], 4) if times else None,
               max_s=round(times[-1], 4) if times else None,
               tick_med_s=round(statistics.median(tick_only), 5) if tick_only else None,
               work_total_s=round(sum(times), 2), sim_minutes=minutes)
    out["pi_med_s"] = round(out["med_s"] * PI_FACTOR, 3) if times else None
    out["pi_p95_s"] = round(out["p95_s"] * PI_FACTOR, 3) if times else None
    if pr is not None:
        buf = io.StringIO()
        pstats.Stats(pr, stream=buf).sort_stats("cumulative").print_stats(45)
        with open(prof, "w") as f:
            f.write(buf.getvalue())
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--robots", default="1,2,3")
    ap.add_argument("--minutes", type=float, default=4.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--code", default=None)
    ap.add_argument("--fw", default=None)
    ap.add_argument("--env", nargs="*", default=[])
    ap.add_argument("--prof", default=None, help="cProfile of the passes (one robot count only)")
    ap.add_argument("--pass-s", type=float, default=None, help="each pass this long in simulated time")
    ap.add_argument("--case", default=None, help="an e25 case's set-up instead of N robots roaming")
    ap.add_argument("--one", type=int, default=None, help=argparse.SUPPRESS)
    a = ap.parse_args(argv)
    env = dict(e.split("=", 1) for e in a.env)
    if a.one is not None:
        print(json.dumps(run(a.one, a.minutes, a.seed, a.code, env, a.prof, a.fw, a.case, a.pass_s)))
        return 0
    import subprocess
    rows = []
    for n in [int(v) for v in a.robots.split(",")]:
        cmd = [sys.executable, os.path.abspath(__file__), "--one", str(n), "--minutes", str(a.minutes), "--seed",
               str(a.seed)] + (["--code", a.code] if a.code else []) + (["--fw", a.fw] if a.fw else []) + \
            (["--env"] + a.env if a.env else []) + (["--prof", a.prof] if a.prof else []) + \
            (["--case", a.case] if a.case else []) + \
            (["--pass-s", str(a.pass_s)] if a.pass_s else [])
        out = subprocess.run(cmd, capture_output=True, text=True)
        line = [q for q in out.stdout.splitlines() if q.startswith("{")]
        rows.append(json.loads(line[-1]) if line else dict(robots=n, error=out.stderr[-400:]))
        print(json.dumps(rows[-1]), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
