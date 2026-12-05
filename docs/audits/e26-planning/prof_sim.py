"""Profile the free-roam controller inside freeroam_fastsim (offline). Usage: prof_sim.py REPO HOURS SEED OUT.prof [fw]"""
import cProfile, pstats, sys, time, os, json
repo, hours, seed, out = sys.argv[1], float(sys.argv[2]), int(sys.argv[3]), sys.argv[4]
fw = sys.argv[5] if len(sys.argv) > 5 else "2026-11-05d"
sys.path.insert(0, os.path.join(repo, "tools/fleet"))
import freeroam_fastsim as S
import freeroam_core as FC
ticks = []
orig = FC.Controller.tick
def tick(self, t):
    t0 = time.perf_counter(); orig(self, t); ticks.append(time.perf_counter() - t0)
FC.Controller.tick = tick
s = S.Sim(seed, hours, fw=fw, motion="curves", ctrl_kw={})
pr = cProfile.Profile(); pr.enable(); r = s.run(); pr.disable()
pr.dump_stats(out)
ticks.sort()
n = len(ticks)
print(json.dumps(dict(ticks=n, tick_med_ms=1000*ticks[n//2], tick_p95_ms=1000*ticks[int(.95*n)], tick_max_ms=1000*ticks[-1],
     tick_sum_s=sum(ticks), moving=r.get("speed",{}).get("robot"), pieces=r.get("pieces"))))
