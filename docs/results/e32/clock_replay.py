# (e32) The 11 Dec 08:31 run's camera clock replayed: the robots' own poses (follow.csv) and each camera's sightings
# (camera_track.csv) fed every 5 s into the controller's camera-clock code, e31's align_cams against e32's smoothed
# align_cams_smooth (both on the same fits). Writes clock_replay.json. Logs only.
# usage: python3 -I docs/results/e32/clock_replay.py REPO RUN_DIR
# v1 2026-12-11: first version. Assumption: a FOLLOW row's arrival time stands for the robot's own-pose time (the link's
# ~0.02-0.1 s is in both cameras alike, so it cancels in the camera-to-camera offset).
import json, os, sys
import numpy as np
import pandas as pd
REPO, RUN = sys.argv[1], sys.argv[2]
sys.path.insert(0, os.path.join(REPO, "tools", "fleet"))
import freeroam_core as FC   # noqa: E402
fol = pd.read_csv(os.path.join(RUN, "follow.csv"), usecols=["robot", "t_recv", "state", "x_cm", "y_cm", "th_deg"])
fol = fol[fol.state != "nopose"]
cam = pd.read_csv(os.path.join(RUN, "camera_track.csv"))
cam = cam[cam.cam.isin(["overhead", "side"])]
names = sorted(set(fol.robot) & set(cam.robot))
out = {}
for tag in ("e31", "e32"):
    c = FC.Controller(names, (0.0, 0.0, 122.0, 122.0), lambda n, t: None, lambda tb, r: None, pose_source="blend")
    c.quiet_push = True
    t0, t1 = float(fol.t_recv.min()) + 30.0, float(fol.t_recv.max())
    trace, T = [], t0
    while T < t1:
        c.t = T
        for n in names:
            r = c.R[n]
            f = fol[(fol.robot == n) & (fol.t_recv > T - 20.0) & (fol.t_recv <= T)]
            r.own_hist = list(zip(f.t_recv.astype(float), f.x_cm.astype(float), f.y_cm.astype(float), f.th_deg.astype(float)))
            k = cam[(cam.robot == n) & (cam.t > T - 35.0) & (cam.t <= T)]
            r.cam_raw_c = {ck: list(zip(g.t.astype(float), g.x_cm.astype(float), g.y_cm.astype(float)))
                           for ck, g in k.groupby("cam")}
        if tag == "e31":
            c.align_cams()
        else:
            c.align_cams_smooth()
        trace.append((round(T - t0 + 30.0, 1), round(float(c.cam_off.get("overhead", 0.0)), 3),
                      round(float(c.cam_off.get("side", 0.0)), 3)))
        T += FC.CLOCK_EVERY_S
    out[tag] = dict(trace=trace, ref=c.__dict__.get("cam_ref"), events=None)
    v = [q[1] - q[2] for q in trace if q[0] > 180]
    print(tag, "overhead-minus-side after 3 min: min %.2f max %.2f, changes %d" % (
        min(v), max(v), sum(1 for a, b in zip(v, v[1:]) if abs(a - b) > 1e-6)))
json.dump(out, open(os.path.join(REPO, "docs", "results", "e32", "clock_replay.json"), "w"))
