"""The full free-roam host (freeroam.py run --dry, the simulator, no robots) with its loop split by stage: drain (robot
rows: RAW to the filter, FOLLOW, odometry record), fixes (camera fixes, tracking layer), tick (the controller: steering
and planning), pictures, and the rest. Offline only. Usage: dry_split.py REPO OUTDIR HOURS"""
import sys, os, time, json, threading
repo, outdir, hours = sys.argv[1], sys.argv[2], sys.argv[3]
sys.path.insert(0, os.path.join(repo, "tools/fleet"))
import freeroam as F, freeroam_core as FC
acc = {k: 0.0 for k in ("drain", "fixes", "tick", "pictures")}
cnt = {"loops": 0}
fits = {"s": 0.0, "n": 0}
def wrap(cls, name, key):
    f = getattr(cls, name)
    def g(*a, **k):
        if threading.current_thread() is not threading.main_thread():
            return f(*a, **k)
        t0 = time.thread_time(); r = f(*a, **k); acc[key] += time.thread_time() - t0
        if key == "tick": cnt["loops"] += 1
        return r
    setattr(cls, name, g)
wrap(F.Runner, "drain", "drain"); wrap(F.Runner, "fixes", "fixes"); wrap(F.Runner, "pictures", "pictures"); wrap(FC.Controller, "tick", "tick")
import odo_trust as OT, error_shape as ES
for mod, nm in ((OT.Trust, "_compute"),):
    f0 = getattr(mod, nm)
    def g(*a, _f=f0, **k):
        t0 = time.thread_time(); r = _f(*a, **k); fits["s"] += time.thread_time() - t0; fits["n"] += 1; return r
    setattr(mod, nm, g)
w0 = time.time(); c0 = time.thread_time()
try:
    F.main(["run", "--dry", "--hours", hours, "--dir", outdir])
except SystemExit:
    pass
wall = time.time() - w0; cpu = time.thread_time() - c0
tot = sum(acc.values())
print(json.dumps(dict(wall_s=round(wall, 1), main_thread_cpu_s=round(cpu, 1), loops=cnt["loops"],
      split_s={k: round(v, 2) for k, v in acc.items()}, split_share={k: round(v / tot, 3) for k, v in acc.items()},
      odo_refit_s=round(fits["s"], 2), odo_refits=fits["n"])), flush=True)
os._exit(0)
