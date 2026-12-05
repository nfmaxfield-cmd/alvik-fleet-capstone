"""Simulator ticks with each robot's odometry trust record pre-filled as a real run loads it from the Pi's store
(150 samples a robot, pooled 360+), against the empty record the simulator normally starts with. Offline only.
Usage: prof_prefill.py REPO HOURS SEED MODE(empty|filled) [OUT.prof]"""
import sys, os, time, json, random, cProfile
repo, hours, seed, mode = sys.argv[1], float(sys.argv[2]), int(sys.argv[3]), sys.argv[4]
sys.path.insert(0, os.path.join(repo, "tools/fleet"))
import freeroam_fastsim as S, freeroam_core as FC, odo_trust as OT
from scipy.optimize import _linprog
calls = {"linprog": 0, "linprog_s": 0.0, "mwu": 0, "mwu_s": 0.0}
import scipy.optimize as so, scipy.stats as ss
_lp = so.linprog
def lp(*a, **k):
    t0 = time.perf_counter(); r = _lp(*a, **k); calls["linprog"] += 1; calls["linprog_s"] += time.perf_counter() - t0; return r
so.linprog = lp
_mw = ss.mannwhitneyu
def mw(*a, **k):
    t0 = time.perf_counter(); r = _mw(*a, **k); calls["mwu"] += 1; calls["mwu_s"] += time.perf_counter() - t0; return r
ss.mannwhitneyu = mw
work = []
orig = FC.Controller.tick
def tick(self, t):
    t0 = time.perf_counter(); orig(self, t); work.append(time.perf_counter() - t0)
FC.Controller.tick = tick
s = S.Sim(seed, hours, fw="2026-11-05d", motion="curves", ctrl_kw={})
if mode == "filled":
    rng = random.Random(seed)
    for n, tr in s.ctrl.trust.items():
        for i in range(150):
            sl = rng.choice(OT.STRETCHES_CM)
            tr.add_sample(sl, max(0.3, rng.gammavariate(2.0, 0.8 + 0.03 * sl)), ws=rng.uniform(0, 300), wc=rng.uniform(0, 400),
                          hold=(i % 5 == 4), run="stored")
w0 = time.perf_counter(); r = s.run(); wall = time.perf_counter() - w0
work.sort(); n = len(work); simt = hours * 3600
print(json.dumps(dict(mode=mode, seed=seed, ticks=n, tick_med_ms=round(1000 * work[n // 2], 2), tick_p95_ms=round(1000 * work[int(.95 * n)], 2),
      tick_sum_s=round(sum(work), 1), linprog_calls_per_sim_s=round(calls["linprog"] / simt, 2), linprog_s=round(calls["linprog_s"], 1),
      linprog_ms_each=round(1000 * calls["linprog_s"] / max(1, calls["linprog"]), 2), mwu_calls_per_sim_s=round(calls["mwu"] / simt, 2),
      mwu_s=round(calls["mwu_s"], 2), share_of_tick_in_fits=round((calls["linprog_s"] + calls["mwu_s"]) / sum(work), 3),
      moving=[v.get("moving_pct") for v in (r.get("speed", {}).get("robot") or {}).values()])), flush=True)
