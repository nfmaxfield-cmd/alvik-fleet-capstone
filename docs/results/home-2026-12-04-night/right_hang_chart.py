#!/usr/bin/env python3
# Home free roam, night of 4 Dec 2026: Right's hang at the y = 122 edge (20:53-21:36), Nick's hand move and the 586 s
# after it in which the run still believed Right was at the edge. usage: python3 -I right_hang_chart.py RUN_DIR OUT.png
# v1 2026-12-05: first version.
# Sources: bridge/track.csv (camera bridge position, status), motion.csv (the run's believed y), raw.csv (Right's own
# pitch and roll, level = median of its first 200 rows), recovery.csv (each tilt-recovery try and why it was skipped).
import csv, sys, collections
D, OUT = sys.argv[1], sys.argv[2]
T0 = 1796429885.25; A, B = 5550, 9000
cam = []; camlost = []
for r in csv.DictReader(open(D + "/bridge/track.csv", newline="")):
    if r["robot"] != "Right": continue
    t = float(r["t"]) - T0
    if A <= t <= B:
        if r["status"] == "seen": cam.append((t, 122 - float(r["y"])))
        else: camlost.append(t)
bel = [(float(r["t"]) - T0, 122 - float(r["y"])) for r in csv.DictReader(open(D + "/motion.csv", newline="")) if r["robot"] == "Right" and A <= float(r["t"]) - T0 <= B]
tilt = []; lvl = []; last = -1
with open(D + "/raw.csv", newline="") as f:
    rd = csv.reader(f); h = next(rd); ix = {k: i for i, k in enumerate(h)}
    for r in rd:
        if r[0] != "Right": continue
        try: t = float(r[1]) - T0; p = float(r[ix["pitch_deg"]]); ro = float(r[ix["roll_deg"]])
        except ValueError: continue
        if len(lvl) < 200: lvl.append((p, ro)); continue
        if A <= t <= B and t - last >= 0.5:
            last = t; lp = sorted(q[0] for q in lvl)[100]; lr = sorted(q[1] for q in lvl)[100]
            tilt.append((t, max(abs(p - lp), abs(ro - lr))))
rec = collections.defaultdict(list)
for r in csv.DictReader(open(D + "/recovery.csv", newline="")):
    if r["robot"] != "Right": continue
    t = float(r["t"]) - T0
    if not A <= t <= B: continue
    res = r["result"]
    if r["attempt"] == "low_end" and "keep-out" in res: rec["low-end drive (backward) skipped: a keep-out behind it"].append(t)
    elif r["attempt"] == "low_end" and "camera" in res: rec["low-end drive skipped: camera and own pose say backward is outward"].append(t)
    elif "timed out" in res: rec["pivot sent, turn timed out"].append(t)
    elif r["attempt"] == "forward" and "nose" in res: rec["forward skipped: its pitch says the nose is low"].append(t)
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
fig, (a, b) = plt.subplots(2, 1, figsize=(11, 5.6), sharex=True, gridspec_kw={"hspace": 0.75})
a.plot([x / 60 for x, _ in cam], [y for _, y in cam], ".", ms=1.2, color="#00b894", label="camera bridge (Right named, seen)")
a.plot([x / 60 for x, _ in bel], [y for _, y in bel], color="#191919", lw=0.9, label="the run's believed position")
if camlost: a.plot([x / 60 for x in camlost], [-6] * len(camlost), "|", ms=6, color="#f2a600", label="bridge: Right lost")
a.axhline(0, color="#dc3c3d", ls=":", lw=1, label="the board's y = 122 edge")
a.set_ylabel("cm inside the edge", fontsize=8, color="#666666"); a.set_ylim(-10, 60)
b.plot([x / 60 for x, _ in tilt], [y for _, y in tilt], color="#666666", lw=0.7, label="Right's tilt from level (own pitch / roll)")
b.axhline(4.0, color="#dc3c3d", ls=":", lw=1, label="tilt stop (4 deg)")
ys = {"forward skipped: its pitch says the nose is low": 13, "low-end drive (backward) skipped: a keep-out behind it": 11.5,
      "low-end drive skipped: camera and own pose say backward is outward": 10, "pivot sent, turn timed out": 8.5}
cols = {"forward skipped: its pitch says the nose is low": "#257de0", "low-end drive (backward) skipped: a keep-out behind it": "#dc3c3d",
        "low-end drive skipped: camera and own pose say backward is outward": "#f47230", "pivot sent, turn timed out": "#191919"}
for k, ts in rec.items():
    b.plot([t / 60 for t in ts], [ys[k]] * len(ts), "|", ms=7, color=cols[k], label="%s (%d)" % (k, len(ts)))
b.set_ylabel("deg", fontsize=8, color="#666666"); b.set_ylim(0, 14.5)
for ax in (a, b):
    for x, lb in ((8285.2, "hand move 21:36:10"), (8878.9, "camera has Right again 21:46:04")):
        ax.axvline(x / 60, color="#191919", ls="--", lw=0.9)
    ax.grid(axis="y", color="#e6e6e6", lw=0.6); ax.tick_params(labelsize=8, colors="#666666"); [sp.set_visible(False) for sp in ax.spines.values()]
    ax.legend(ncol=3, fontsize=7, frameon=False, loc="upper center", bbox_to_anchor=(0.5, 1.30))
a.set_title("Right's distance inside the y = 122 edge (dashed lines: the hand move, 21:36:10, and the camera naming Right again, 21:46:04)", fontsize=9, color="#191919", pad=40)
b.set_title("Right's tilt and every tilt-recovery try", fontsize=9, color="#191919", pad=40)
b.set_xlabel("minutes since the roam started (19:18:05)", fontsize=8, color="#666666")
fig.text(0.01, 0.008, "Measured: bridge/track.csv, motion.csv, raw.csv, recovery.csv, run 20261204-191242-freeroam. Method: right_hang_chart.py.", fontsize=7, color="#666666")
fig.subplots_adjust(left=0.07, right=0.985, top=0.84, bottom=0.1); fig.savefig(OUT, dpi=100)
print({k: len(v) for k, v in rec.items()})
