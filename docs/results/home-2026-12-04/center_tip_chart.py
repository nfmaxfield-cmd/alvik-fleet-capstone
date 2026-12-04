#!/usr/bin/env python3
# Home free roam 4 Dec 2026: Center's tip over the left (x = 0) edge. Top: how far its middle was from the edge by the
# camera and by its own pose. Bottom: its own tilt against the three limits that decided what it was allowed to do.
# usage: python3 -I center_tip_chart.py RUN_DIR OUT.png      (streams raw.csv, about 400 MB, and follow.csv)
# v1 2026-12-04: first version.
import csv, sys
D, OUT = sys.argv[1], sys.argv[2]
T0 = 1796382446.53            # the roam's first motion.csv row (06:07:26 local)
A, B = 1760.0, 2230.0         # run seconds shown (06:36:46 to 06:44:36)
cam = [(float(r["t"]) - T0, float(r["x_cm"])) for r in csv.DictReader(open(D + "/camera_track.csv", newline=""))
       if r["robot"] == "Center" and A <= float(r["t"]) - T0 <= B]
own, tilt = [], []
lvl = None; buf = []; last = -9
with open(D + "/raw.csv", newline="") as f:
    rd = csv.reader(f); h = next(rd); ix = {k: i for i, k in enumerate(h)}
    for r in rd:
        if r[0] != "Center": continue
        try: t = float(r[1]) - T0; p = float(r[ix["pitch_deg"]]); ro = float(r[ix["roll_deg"]]); x = float(r[ix["x_cm"]])
        except (ValueError, IndexError): continue
        if lvl is None:
            buf.append((p, ro))
            if len(buf) >= 200: lvl = (sorted(q[0] for q in buf)[100], sorted(q[1] for q in buf)[100])
            continue
        if t > B: break
        if t >= A and t - last >= 0.25:
            last = t; tilt.append((t, max(abs(p - lvl[0]), abs(ro - lvl[1]))))
lastf = -9
with open(D + "/follow.csv", newline="") as f:          # its own pose in the board's frame (the follower's pose)
    rd = csv.reader(f); h = next(rd); ix = {k: i for i, k in enumerate(h)}
    for r in rd:
        if r[0] != "Center": continue
        try: t = float(r[1]) - T0; x = float(r[ix["x_cm"]])
        except (ValueError, IndexError): continue
        if A <= t <= B and t - lastf >= 0.25 and r[ix["state"]] != "nopose":
            lastf = t; own.append((t, x))
turns = [float(r["t"]) - T0 for r in csv.DictReader(open(D + "/moves.csv", newline=""))
         if r["robot"] == "Center" and r["kind"] == "rescue turn" and A <= float(r["t"]) - T0 <= 1957.5]
ref = [float(r["t"]) - T0 for r in csv.DictReader(open(D + "/moves.csv", newline=""))
       if r["robot"] == "Center" and "only a backward drive" in r["result"]]
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
fig, (a, b) = plt.subplots(2, 1, figsize=(11, 5.6), sharex=True, gridspec_kw={"hspace": 0.5})
a.plot([t for t, _ in cam], [x for _, x in cam], color="#257de0", lw=1.2, label="by the camera (accepted fixes)")
a.plot([t for t, _ in own], [x for _, x in own], color="#f47230", lw=1.2, label="by its own pose (wheels and gyro, as corrected)")
a.axhline(6.72, color="#666666", ls=":", lw=1.1, label="a corner reaches the edge when it turns (6.7 cm)")
a.plot(turns, [1.0] * len(turns), "v", color="#191919", ms=7, ls="none", label="a self-rescue turn on the spot starts")
a.set_ylim(0, 30); a.set_ylabel("cm from the x = 0 edge", fontsize=8, color="#666666")
a.set_title("Center's middle: distance from the left edge", fontsize=9.5, color="#191919", pad=22)
b.plot([t for t, _ in tilt], [d for _, d in tilt], color="#257de0", lw=1.4, label="its tilt from level (its own record)")
b.axhline(4.0, color="#00b894", ls="--", lw=1.2, label="tilt stop 4 deg: above it the firmware allows only a straight reverse")
b.axhline(9.0, color="#f2a600", ls="-.", lw=1.2, label="9 deg: the most the Pi may raise that stop to for one recovery step")
b.plot(ref, [13.5] * len(ref), "|", color="#191919", ms=6, ls="none", label="a recovery turn the robot refused (%d)" % len(ref))
b.set_ylim(0, 15); b.set_ylabel("degrees", fontsize=8, color="#666666")
b.set_title("Center's tilt (the spike past 15 at the end is Nick lifting it)", fontsize=9.5, color="#191919", pad=22)
b.set_xlabel("run time, s (1957 = 06:40:03 local; 2208 = 06:44:14)", fontsize=8, color="#666666")
for ax in (a, b):
    ax.set_xlim(A, B); ax.grid(axis="y", color="#e6e6e6", lw=0.6); ax.tick_params(labelsize=8, colors="#666666")
    [sp.set_visible(False) for sp in ax.spines.values()]
    ax.legend(ncol=2, fontsize=7.5, loc="upper center", bbox_to_anchor=(0.5, 1.21), frameon=False)
fig.text(0.01, 0.008, "Measured: camera_track.csv (camera), follow.csv (the robot's own pose), raw.csv (its pitch and roll), moves.csv (turns and refusals), run 20261204-060211-freeroam.", fontsize=7, color="#666666")
fig.subplots_adjust(left=0.06, right=0.985, top=0.89, bottom=0.11); fig.savefig(OUT, dpi=120)
