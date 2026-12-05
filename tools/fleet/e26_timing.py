#!/usr/bin/env python3
"""e26 timing bench and the Pi CPU model (e26 step 0; the planning audit's SP1).

Two things:
  bench   runs the same small pieces of work the planning audit timed on the build machine (a plain Python loop, the
          odometry record's quantile fit by linprog at 50 / 150 / 450 rows, a rank test, a tracking-layer picture, a
          free-roam controller tick in the fast simulator) and prints how much slower this machine is than the build
          machine: the "Pi factor". Run it on the Pi with no robots (Nick's step 1b); until then every Pi figure in
          the e26 report is the build machine's x 5, the earlier reports' ESTIMATE.
  model   the CPU model the e26 simulator uses for the Pi's loop (CpuModel): each process's demand on its core from the
          measured parts (planning audit, dry_split.py / gil_test.py, build machine) x the Pi factor. A core whose demand
          is over one core is SATURATED: its pass cannot be worked out from the parts (a saturated loop's pass is set by
          its backlog), so the simulator uses the night's measured pass (median 2.46 s, 95 % 4.91 s). An unsaturated
          core's pass is its own work over the share of the core it gets, never under the 50 ms tick.

    python3 tools/fleet/e26_timing.py bench [--out pi_bench.json]          # on the Pi: no robots, ~1 minute
    python3 tools/fleet/e26_timing.py model                                 # the two layouts' predicted passes

Version / changelog:
  e26-timing-2026-12-05a  first version.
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
VERSION = "e26-timing-2026-12-05a"

PI_FACTOR = 5.0   # ESTIMATE (the e16-e25 reports' factor, never measured on a Pi). `bench` on the Pi measures it.
# The build machine's own numbers (docs/audits/e26-planning/offline_measurements.json): share of one core over the
# free roam's wall time, the dry run (freeroam.py run --dry, 3 robots, 180 s)
BUILD = dict(drain=7.97 / 180, fixes=7.83 / 180, tick=7.58 / 180, refit=25.94 / 180, frames=0.054,
             tick_med_ms=0.62, tick_p95_ms=1.36, refit_ms=43.3, refits_per_s=599 / 180.0,
             loop3m_s=0.15, linprog_ms={50: 1.95, 150: 3.4, 450: 13.66}, mwu_ms=0.351)
NIGHT_PASS = dict(med=1.67, p90=3.80, cap=8.7)       # the run's reads of the camera, 4 Dec night (MEASURED: the tracking
                          # audit's latency_split.py, time between the loop's reads: median 1.67 s, 90 % 3.80 s). The
                          # Pi monitor's 2.46 s is the SLOWEST pass in each 2 s reading (pi_monitor.csv loop_work_ms):
                          # the simulator reports that same measure (e26_sim.measures: pass_slowest2s_med_s)
REFIT_RATIO = 69 / 830.0   # MEASURED (e26): refits with MIRLT_REFIT=own-samples against every-5-fleet, the same 6-minute
                          # fast-simulator run (3 robots): 69 against 830
TICK_S = 0.05                                        # freeroam.TICK_S
SEARCH_SPIKE_P = 0.05     # CHOSEN (sim): one cycle in 20 runs a full curve search (cProfile: pick_curve 692 calls in
                          # 900 sim-s of 3 robots, ~1 in 25 ticks); DOE: no (a model of a measured rate)
SEARCH_SPIKE_S = (0.10, 0.35)   # the horizon prototype's slowest cycles x 5 (planning audit design 11). ESTIMATE


def demands(layout, factor=PI_FACTOR, refit_share=None):
    """Each process's demand (share of one Pi core) for a code layout (e26_sim.code_layout's dict)."""
    k = factor
    b = BUILD
    planner = dict(tick=b["tick"] * k)
    tracker = {}
    if layout.get("tracker") == "separate":
        # the tracking service takes the filter's RAW rows (half the drain: the record and FOLLOW stay) and the fixes'
        # filter work; the layer's naming stays in the planner's loop (its pass reads the bridge's fixes) - ESTIMATE
        tracker.update(drain=0.5 * b["drain"] * k, fixes=0.5 * b["fixes"] * k)
        planner.update(drain=0.5 * b["drain"] * k, fixes=0.5 * b["fixes"] * k)
    else:
        planner.update(drain=b["drain"] * k, fixes=b["fixes"] * k)
    if layout.get("refit", "every-5-fleet") == "every-5-fleet":
        planner["refit"] = b["refit"] * k
    else:
        planner["refit"] = (refit_share if refit_share is not None else REFIT_RATIO * b["refit"]) * k
    if layout.get("frames", "planner") == "planner":
        planner["frames"] = b["frames"] * k
    return dict(planner=planner, tracker=tracker, link=dict(link=0.01))


class CpuModel:
    """The planner's pass for the simulator (see the module text)."""

    def __init__(self, layout, factor=PI_FACTOR, rng=None, refit_share=None):
        self.layout, self.factor = dict(layout), float(factor)
        self.rng = rng or random.Random(1)
        self.d = demands(layout, factor, refit_share)
        self.planner_total = sum(self.d["planner"].values())
        self.saturated = self.planner_total >= 1.0
        self.bg = self.planner_total - self.d["planner"]["tick"]      # the core's other work (threads, intake)
        self.n = 0

    def pass_s(self, t=None, sim=None):
        self.n += 1
        r = self.rng
        if self.saturated:
            s = (math.log(NIGHT_PASS["p90"]) - math.log(NIGHT_PASS["med"])) / 1.2816
            return min(NIGHT_PASS["cap"], math.exp(r.gauss(math.log(NIGHT_PASS["med"]), s)))
        s = (math.log(BUILD["tick_p95_ms"]) - math.log(BUILD["tick_med_ms"])) / 1.645
        work = math.exp(r.gauss(math.log(BUILD["tick_med_ms"]), s)) / 1000.0 * self.factor
        if r.random() < SEARCH_SPIKE_P:
            work += r.uniform(*SEARCH_SPIKE_S)
        share = max(0.05, 1.0 - min(0.95, self.bg))
        return max(TICK_S, work / share)

    def summary(self):
        return dict(layout=self.layout, factor=self.factor, saturated=self.saturated,
                    planner_core={k: round(v, 3) for k, v in self.d["planner"].items()},
                    planner_total=round(self.planner_total, 3),
                    tracker_core={k: round(v, 3) for k, v in self.d["tracker"].items()})


# -- the bench ---------------------------------------------------------------------------------------------------------
def _loop3m():
    t0 = time.perf_counter()
    x = 0
    for i in range(3000000):
        x += i & 7
    return time.perf_counter() - t0


def _linprog_ms(n, reps=5):
    import numpy as np
    from scipy.optimize import linprog
    rng = np.random.default_rng(1)
    d = rng.uniform(0, 80, n)
    e = 1.0 + 0.1 * d + rng.normal(0, 1, n)
    X = np.column_stack([np.ones(n), np.sqrt(d)])
    q = 0.99
    p = X.shape[1]
    c = np.concatenate([np.zeros(p), q * np.ones(n), (1 - q) * np.ones(n)])
    A = np.hstack([X, np.eye(n), -np.eye(n)])
    bnds = [(None, None)] * p + [(0, None)] * (2 * n)
    ts = []
    for _ in range(reps):
        t0 = time.perf_counter()
        linprog(c, A_eq=A, b_eq=e, bounds=bnds, method="highs")
        ts.append(time.perf_counter() - t0)
    return 1000.0 * sorted(ts)[len(ts) // 2]


def _mwu_ms(reps=50):
    from scipy.stats import mannwhitneyu
    rng = random.Random(2)
    a = [rng.random() for _ in range(150)]
    b = [rng.random() for _ in range(300)]
    t0 = time.perf_counter()
    for _ in range(reps):
        mannwhitneyu(a, b)
    return 1000.0 * (time.perf_counter() - t0) / reps


def _tick_ms(seconds=60.0):
    """The free-roam controller's tick in the fast simulator (easy profile, 3 robots, 60 s): median and 95 % in ms."""
    os.environ.setdefault("MIRLT_PLAN_SLOWDOWN", "0")
    import freeroam_fastsim as F
    s = F.Sim(5, seconds / 3600.0, dead_robot=False, pi_freeze=False, dropouts=False)
    c = s.ctrl
    ts = []
    t0 = c.tick

    def tick(t):
        a = time.perf_counter()
        t0(t)
        ts.append(time.perf_counter() - a)
    c.tick = tick
    s.run()
    ts.sort()
    return 1000.0 * ts[len(ts) // 2], 1000.0 * ts[int(0.95 * (len(ts) - 1))]


def bench(out=None):
    res = dict(version=VERSION, host=os.uname().nodename if hasattr(os, "uname") else "", python=sys.version.split()[0])
    res["loop3m_s"] = round(min(_loop3m() for _ in range(3)), 4)
    res["linprog_ms"] = {n: round(_linprog_ms(n), 3) for n in (50, 150, 450)}
    res["mwu_ms"] = round(_mwu_ms(), 4)
    try:
        med, p95 = _tick_ms()
        res["tick_med_ms"], res["tick_p95_ms"] = round(med, 3), round(p95, 3)
    except Exception as e:      # noqa: BLE001
        res["tick_error"] = str(e)[:200]
    ratios = [res["loop3m_s"] / BUILD["loop3m_s"]] + [res["linprog_ms"][n] / BUILD["linprog_ms"][n] for n in
                                                       (50, 150, 450)] + [res["mwu_ms"] / BUILD["mwu_ms"]]
    if "tick_med_ms" in res:
        ratios.append(res["tick_med_ms"] / BUILD["tick_med_ms"])
    ratios.sort()
    res["ratios"] = [round(r, 2) for r in ratios]
    res["pi_factor"] = round(ratios[len(ratios) // 2], 2)
    for name, lay in (("e25b (one loop)", dict(tracker="in-loop", refit="every-5-fleet", frames="planner")),
                      ("e26 (split)", dict(tracker="separate", refit="own-samples", frames="recorder"))):
        m = CpuModel(lay, res["pi_factor"])
        res.setdefault("model", {})[name] = m.summary()
    if out:
        with open(out, "w") as f:
            json.dump(res, f, indent=1)
    return res


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=("bench", "model"))
    ap.add_argument("--out", default=None)
    ap.add_argument("--factor", type=float, default=PI_FACTOR)
    a = ap.parse_args(argv)
    if a.what == "bench":
        r = bench(a.out)
        print("This machine is %.1f x slower than the build machine (the Pi factor; the reports assumed 5)." %
              r["pi_factor"])
        print("Ratios of the pieces: %s" % r["ratios"])
        for k, v in r["model"].items():
            print("%s: planner core %.0f %% busy%s" % (k, 100 * v["planner_total"], " (SATURATED)" if v["saturated"]
                                                         else ""))
        if a.out:
            print("Saved: %s" % a.out)
        return 0
    for name, lay in (("e25b", dict(tracker="in-loop", refit="every-5-fleet", frames="planner")),
                      ("e26", dict(tracker="separate", refit="own-samples", frames="recorder"))):
        m = CpuModel(lay, a.factor)
        ps = sorted(m.pass_s() for _ in range(2000))
        print(name, json.dumps(m.summary()), "pass median %.3f s, 95 %% %.3f s" % (ps[1000], ps[1900]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
