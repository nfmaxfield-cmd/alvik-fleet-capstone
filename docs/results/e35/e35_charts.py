#!/usr/bin/env python3
"""e35 charts and pictures for docs/screenshots/2026-12-15 (python3 docs/results/e35/e35_charts.py).
Changelog: e35-charts-2026-12-15a first version."""
import csv, json, math, os, re, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
F = os.path.join(REPO, "tools", "fleet")
for p in (F, os.path.join(REPO, "tools", "sim"), os.path.join(REPO, "tools", "recognition"), os.path.join(F, "tests")):
    sys.path.insert(0, p)
OUT = os.path.join(REPO, "docs", "screenshots", "2026-12-15")
R = os.path.join(REPO, "docs", "results", "e35")
os.makedirs(OUT, exist_ok=True)
C1, C2, GREY = "#2a6f97", "#e07a5f", "#8d99ae"


def note(fig, text):
    fig.text(0.5, 0.01, text, ha="center", fontsize=8, wrap=True)


# 1. tag read rate by printed size, resolution and family
rows = json.load(open(os.path.join(R, "tag_size.json")))
fig, ax = plt.subplots(figsize=(7.5, 4.2))
labels, k = [], 0
for res, col in (("640x480", C2), ("1280x720", C1)):
    for fam, hatch in (("tag36h11", ""), ("tag25h9", "//")):
        xs = [r["tag_cm"] for r in rows if r["res"] == res and r["family"] == fam]
        ys = [100 * r["read_window"] for r in rows if r["res"] == res and r["family"] == fam]
        ax.bar(np.arange(len(xs)) * 5 + k, ys, width=0.9, color=col, hatch=hatch, edgecolor="white",
               label="%s, %s" % (res, fam))
        k += 1
ax.set_xticks(np.arange(3) * 5 + 1.5)
ax.set_xticklabels(["6 cm tag", "8 cm tag", "9 cm tag"])
ax.set_ylabel("tags read (% of simulated pictures)")
ax.set_ylim(0, 105)
ax.set_title("AprilTag reads at the far corner of each camera's half (split layout, 2 m up)")
ax.legend(fontsize=8, ncol=4, loc="upper center", bbox_to_anchor=(0.5, -0.1), frameon=False)
note(fig, "Measured: share of 24 simulated webcam pictures (blur, noise, 10 cm/s motion) read by the real detector; "
     "source: docs/results/e35/tag_size.json (tag_sizing.read_case).")
fig.tight_layout(rect=(0, 0.07, 1, 1))
fig.savefig(os.path.join(OUT, "e35-problem-chart-tag-reads-need-1280x720.png"), dpi=110)
plt.close(fig)

# 2. coverage map of the split layout (simulated cameras 198 cm up, 1280x720)
import test_e35 as T
import camera_coverage as CC
a, b = T._split_cams(res=(1280, 720), H=198.0, hfov=70.0)
rep = CC.report({"camera 1": a.true_model(), "camera 2": b.true_model()}, T.TABLE8)
CC.coverage_png(rep, T.TABLE8, os.path.join(OUT, "e35-feature-chart-camera-coverage-split-198cm.png"),
                title="What each camera sees: split layout, both 198 cm (6.5 ft) up, 1280 x 720")
a2, b2 = T._split_cams(res=(640, 480), H=183.0, hfov=66.0)
rep2 = CC.report({"camera 1": a2.true_model(), "camera 2": b2.true_model()}, T.TABLE8)
CC.coverage_png(rep2, T.TABLE8, os.path.join(OUT, "e35-problem-chart-camera-coverage-gap-640x480-183cm.png"),
                title="A gap: 640 x 480 cameras only 183 cm (6 ft) up")

# 3. the 14 Dec stuck halts: camera travel against wheel travel, with the veto line
d = "/home/claude/work/run13/20261214-140334-freeroam"
ev = [r for r in csv.reader(open(d + "/events.csv")) if len(r) > 3 and r[2] == "stuck"]
w = [float(re.findall(r"([0-9.]+) cm", r[3])[0]) for r in ev]
c = [float(re.findall(r"([0-9.]+) cm", r[3])[1]) for r in ev]
fig, ax = plt.subplots(figsize=(6.4, 4.6))
ax.scatter(w, c, color=C2, s=28, label="the 36 stuck halts of 14 Dec (all false)")
xx = np.linspace(0, 20, 50)
ax.plot(xx, 0.25 * xx, color=C1, lw=2, label="e35: stuck only below this line (a quarter of the wheels' path)")
ax.fill_between(xx, 0, 0.25 * xx, color=C1, alpha=0.12)
ax.set_xlim(0, 20); ax.set_ylim(0, 20)
ax.set_xlabel("its wheels' travel in the 3 s before the halt (cm)")
ax.set_ylabel("the camera's travel over the same 3 s (cm)")
ax.set_title("Every 14 Dec stuck halt had the camera seeing the robot move")
ax.legend(fontsize=8, loc="upper left")
note(fig, "Measured: each halt's own numbers as the controller logged them; source: the 14 Dec run's events.csv.")
fig.tight_layout(rect=(0, 0.05, 1, 1))
fig.savefig(os.path.join(OUT, "e35-feature-chart-stuck-halts-vetoed.png"), dpi=110)
plt.close(fig)

# 4. the board-scale guard: board found per case, e34 against e35
old = {}
for ln in open("/home/claude/work/wed-sim-out/disc_probe.txt").read().splitlines()[1:]:
    m = re.match(r"(\d) robots, (\d) short: .* board ([0-9.]+) x", ln)
    old[(m.group(1), m.group(2))] = float(m.group(3))
new = {}
for ln in open(os.path.join(R, "discovery_probe_e35.txt")).read().splitlines()[1:]:
    m = re.match(r"(\d) robots, (\d) short: .* board ([0-9.]+) x", ln)
    new[(m.group(1), m.group(2))] = float(m.group(3))
keys = list(old)
fig, ax = plt.subplots(figsize=(8, 4.2))
x = np.arange(len(keys))
ax.bar(x - 0.2, [old[k] for k in keys], 0.4, color=C2, label="e34")
ax.bar(x + 0.2, [new[k] for k in keys], 0.4, color=C1, label="e35 (gyro referees the scale)")
ax.axhline(244, color=GREY, ls="--", lw=1)
ax.set_xticks(x)
ax.set_xticklabels(["%s rob.\n%s short" % k for k in keys], fontsize=7)
ax.set_ylabel("board size the start discovery uses (cm)")
ax.set_ylim(180, 250)
ax.set_title("Robots whose drive reports come back 18 % short no longer shrink the 244 cm board")
ax.legend(fontsize=8, loc="lower left")
note(fig, "Measured: start_discovery.analyse on synthetic proof drives (some robots' reports 18 % short, camera exact); "
     "source: wed-sim probe (e34) and docs/results/e35/discovery_probe_e35.txt.")
fig.tight_layout(rect=(0, 0.05, 1, 1))
fig.savefig(os.path.join(OUT, "e35-feature-chart-board-scale-guard.png"), dpi=110)
plt.close(fig)

# 5. the park pocket on table8: e34's targets past the board against e35's
fig, ax = plt.subplots(figsize=(5.6, 5.6))
ax.add_patch(plt.Rectangle((0, 0), 244, 244, fill=False, lw=2, color="black"))
ax.add_patch(plt.Rectangle((-20, -20), 284, 284, fill=False, lw=1, ls=":", color=GREY))
for q in ((-9.3, -9.3), (-9.3, 253.3), (253.3, -9.3), (253.3, 253.3)):
    ax.plot(*q, "x", color=C2, ms=10, mew=2)
ax.plot([], [], "x", color=C2, ms=10, mew=2, label="e34 pocket targets (9.3 cm past the board)")
import freeroam_core as FC
import coord as CO
CO.INSET = 32.0
FC.COORD = "train"
FC.PARK_ON_BOARD = True
for cx, cy in ((30, 30), (214, 214), (30, 214), (214, 30)):
    cc, _ = T.ctl(("Left",), T.TABLE8)
    r = cc.R["Left"]
    r.own, r.cam = (0.0, cx, cy, 45.0, "x"), (0.0, cx, cy, 45.0)
    r.mode = "idle"
    sp = cc.pocket_spot(r)
    if sp is not None:
        ax.plot(*sp[2].end, "o", color=C1, ms=8)
ax.plot([], [], "o", color=C1, ms=8, label="e35 pocket targets (edge rule kept)")
ax.set_xlim(-30, 274); ax.set_ylim(-30, 274); ax.set_aspect("equal")
ax.set_xlabel("x (cm)"); ax.set_ylabel("y (cm)")
ax.set_title("Battery park targets on the 8 x 8 ft table")
ax.legend(fontsize=8, loc="center")
note(fig, "Measured: freeroam_core.pocket_spot for a robot near each corner (loop inset 32 cm); dotted: the workspace's "
     "outer search area. Source: the e35 code, docs/results/e35/park_probe_table8.txt.")
fig.tight_layout(rect=(0, 0.05, 1, 1))
fig.savefig(os.path.join(OUT, "e35-feature-chart-park-targets-on-the-board.png"), dpi=110)
plt.close(fig)

# 6. a simulated camera picture: tags found, the robot that turned paired with its tag, a landmark
import cv2
import tagcore as TC
import tag_discover as TD
robots = [T._robot(80, 50, 30, 7), T._robot(160, 70, -60, 12), T._robot(130, 30, 120, 3)]
lm = T._robot(200, 20, 0, 40, z=0.0)
img0 = a.render(robots + [lm])
turned = [dict(q, th=q["th"] + math.radians(90)) if q["id"] == 12 else q for q in robots]
img1 = a.render(turned + [lm])
det = TC.TagDetector("tag36h11", upscale=2.0)
b0 = TD.summary({d_.id: [d_] for d_ in det.detect_full(img0)})
d1 = det.detect_full(img1)
b1 = TD.summary({d_.id: [d_] for d_ in d1})
tid, why = TD.pair_by_turn(b0, b1, px_per_cm=a.px_per_cm(160, 70, 6.5))
vis = cv2.cvtColor(img1, cv2.COLOR_GRAY2BGR)
for d_ in d1:
    p = d_.corners.astype(int)
    col = (0, 200, 0) if d_.id == tid else ((0, 140, 255) if d_.id == 40 else (255, 160, 0))
    cv2.polylines(vis, [p.reshape(-1, 1, 2)], True, col, 2)
    lab = ("tag %d = AL-B2 (turned with it)" % d_.id) if d_.id == tid else (
        "tag %d: never turns -> landmark" % d_.id if d_.id == 40 else "tag %d" % d_.id)
    cv2.putText(vis, lab, (int(p[:, 0].max()) + 6, int(p[:, 1].min()) + 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
cv2.putText(vis, "Simulated camera 1 (1280x720, 198 cm up): AL-B2 asked to turn 90 deg", (210, 24),
            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
cv2.putText(vis, why[:75], (210, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
y0, x0 = 0, 0
crop = vis[0:520, 200:1180]
cv2.imwrite(os.path.join(OUT, "e35-feature-tag-pairing-simulated.png"), crop)
print("charts written")
