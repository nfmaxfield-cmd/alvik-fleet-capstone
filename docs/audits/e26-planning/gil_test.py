"""Controller ticks (freeroam_fastsim, the same code as the Pi) in the main thread, with and without the frame-saving
threads freeroam.py runs on the Pi (doe_loop.CamFrames: two MJPEG readers + FrameSaver rings). Usage: REPO SECONDS MODE"""
import sys, os, time, json, threading
repo, secs, mode = sys.argv[1], float(sys.argv[2]), sys.argv[3]
sys.path.insert(0, os.path.join(repo, "tools/fleet")); sys.path.insert(0, os.path.join(repo, "tools/live")); sys.path.insert(0, os.path.join(repo, "tools/experiment"))
import freeroam_fastsim as S, freeroam_core as FC
cams = []
if mode == "frames":
    import doe_loop as DL
    os.makedirs("/tmp/pa/gil/frames", exist_ok=True)
    fr = DL.Frames("/tmp/pa/gil/frames", [("overhead", "127.0.0.1:18001/live", 4.0), ("side", "127.0.0.1:18002/live", 4.0)])
    for c in fr.cams: c.set_active(True, "test")
    time.sleep(3)
work = []
orig = FC.Controller.tick
def tick(self, t):
    t0 = time.perf_counter(); orig(self, t); work.append(time.perf_counter() - t0)
FC.Controller.tick = tick
s = S.Sim(1, 0.3, fw="2026-11-05d", motion="curves", ctrl_kw={})
cpu0 = time.thread_time(); w0 = time.perf_counter()
# run the sim step by step for `secs` wall seconds
import itertools
end = time.time() + secs
s_run = s.run
# Sim.run is monolithic: run it in this thread with a time guard via the hours limit instead
r = s.run()
wall = time.perf_counter() - w0; cpu = time.thread_time() - cpu0
work.sort(); n = len(work)
out = dict(mode=mode, ticks=n, wall_s=round(wall, 1), main_thread_cpu_s=round(cpu, 1), cpu_share_of_wall=round(cpu / wall, 3),
           tick_med_ms=round(1000 * work[n // 2], 2), tick_p95_ms=round(1000 * work[int(.95 * n)], 2), tick_sum_s=round(sum(work), 1))
if mode == "frames":
    out["pictures_in"] = {c.cam: c.n_in for c in fr.cams}
print(json.dumps(out), flush=True)
os._exit(0)
