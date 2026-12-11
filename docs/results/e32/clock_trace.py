# (e32) The overhead camera's applied clock offset over a simulated 20-minute run, e31's way against e32's smoothed way
# (coord bench, every fault on, the overhead camera's pictures stamped 0.55 s early). Writes clock_trace_<tag>.json.
# usage: python3 -I docs/results/e32/clock_trace.py REPO TAG [K=V ...]   (K=V: safety switches, e.g. MIRLT_CAM_CLOCK_SMOOTH=0)
# v1 2026-12-11: first version.
import json, os, sys
REPO, TAG = sys.argv[1], sys.argv[2]
for kv in sys.argv[3:]:
    k, v = kv.split("=", 1)
    os.environ[k] = v
sys.path.insert(0, os.path.join(REPO, "tools", "fleet"))
import coord_bench as CB      # noqa: E402
import freeroam_core as FC    # noqa: E402
trace = []
t0 = FC.Controller.camera_timing


def ct(self):
    r = t0(self)
    v = self.cam_off.get("overhead", 0.0)
    if not trace or trace[-1][1] != v or self.t - trace[-1][0] >= 5.0:
        trace.append((round(self.t, 1), round(v, 3)))
    return r


FC.Controller.camera_timing = ct
fw = "2026-12-11e32" if TAG == "e32" else "2026-12-10e29"
o = CB.run("train", 1, 20, cam_lag=0.55, floor=(10.5, 16.0, 0.01), dead_camera="0.6:18", fw=fw,
           wheel_jam=CB.E32_FAULTS["wheel_jam"], body_block=True, cam_bias=(1.6, 1.5))
json.dump(dict(tag=TAG, trace=trace, true_lag=0.55, within=o["within_half_body_pct"]),
          open(os.path.join(REPO, "docs", "results", "e32", "clock_trace_%s.json" % TAG), "w"))
print(TAG, len(trace), o["cam_offsets"], o["within_half_body_pct"])
