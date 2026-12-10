#!/usr/bin/env python3
# The steady-history charts, from steady_history.json (steady_history.py). Read only; run with python3 -I.
# usage: python3 -I steady_history_charts.py STEADY_HISTORY_JSON OUT_DIR
# v1 2026-12-10: first version (three charts: the values by run, what moves them, the blind-error floor). The floor line
#   starts from each robot's lowest line (20-80 cm 99 % mark) and from 10 cm (under it the camera's noise is the error).
import json
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

D = json.load(open(sys.argv[1]))
OUT = sys.argv[2]
os.makedirs(OUT, exist_ok=True)
NAMES = ("Left", "Center", "Right")
COL = {"Left": "#257de0", "Center": "#f47230", "Right": "#00b894"}       # the e28 charts' robot colours (validated)
MK = {"Left": "o", "Center": "s", "Right": "^"}
INK, MUTED, GRID = "#191919", "#666666", "#e6e6e6"
MIN_LEGS = 8
RUNS = list(D["runs"])
LAB = {"20261111-082651-freeroam": "11 Nov\n08:26", "20261111-085837-freeroam": "11 Nov\n08:58 (4 h)",
       "20261113-084020-freeroam": "13 Nov\n(4 h)", "20261204-060211-freeroam": "4 Dec\nmorning (4 h)",
       "20261204-191242-freeroam": "4 Dec\nnight (4 h)", "20261205-113832-freeroam": "5 Dec\n11:38",
       "20261205-134837-freeroam": "5 Dec\n(4 h)"}


def style(ax):
    ax.grid(color=GRID, lw=0.6)
    ax.tick_params(labelsize=7.5, colors=MUTED)
    for sp in ax.spines.values():
        sp.set_visible(False)


# 1. The values by run ------------------------------------------------------------------------------------------------
fig, axs = plt.subplots(3, 1, figsize=(11, 8.2), sharex=True)
rows = (("gyro_scale", "gyro_scale (true turn / gyro's count)", 1.075, "in force on all three: 1.075"),
        ("wheel_scale", "wheel_scale, forward (true cm / counted cm)", 0.979, "in force on all three: 0.979"),
        ("cam_lag_s", "camera's lag (s)", None, None))
for ax, (p, lab, inforce, il) in zip(axs, rows):
    for k, n in enumerate(NAMES):
        off = (k - 1) * 0.22
        for i, rn in enumerate(RUNS):
            r = D["runs"][rn]["robots"].get(n)
            if r is None:
                continue
            W = [w for w in r["windows"] if w["legs"] >= MIN_LEGS]
            for j, w in enumerate(W):
                x = i + off + (j - (len(W) - 1) / 2) * 0.02
                ax.plot(x, w[p][0], MK[n], color=COL[n], ms=3.2, alpha=0.35, mec="none")
            if r["legs"] >= MIN_LEGS:
                v, s = r["values"][p]
                ax.errorbar(i + off, v, yerr=s, fmt=MK[n], color=COL[n], ms=6.5, mec="white", mew=1.0, lw=1.2,
                            capsize=2, label=n if (i == 1 and p == "gyro_scale") else None)
    if inforce is not None:
        ax.axhline(inforce, color=INK, ls="--", lw=1)
        ax.text(len(RUNS) - 0.55, inforce, il, fontsize=7, color=INK, va="bottom", ha="right")
    ax.set_ylabel(lab, fontsize=8, color=MUTED)
    style(ax)
axs[1].set_ylim(0.965, 1.045)
axs[0].set_ylim(1.045, 1.10)
axs[2].set_ylim(-0.1, 0.45)
axs[0].legend(fontsize=7.5, frameon=False, loc="lower left", ncol=3)
axs[2].set_xticks(range(len(RUNS)))
axs[2].set_xticklabels([LAB.get(r, r) for r in RUNS], fontsize=7.5)
fig.suptitle("Each robot's steady odometry values, every home free-roam run since 11 Nov 2026", fontsize=10.5,
             color=INK, x=0.01, ha="left")
fig.text(0.01, 0.01, "Measured: raw.csv (wheel angles, raw gyro yaw) against bridge/track.csv (camera), learned by "
         "steady_learn.py (steady_history.py v1). Big marks: the whole run (+- one sd; runs under %d legs left out); "
         "small: 30-minute windows. In force: param.csv." % MIN_LEGS, fontsize=6.6, color=MUTED)
fig.subplots_adjust(left=0.08, right=0.99, top=0.94, bottom=0.1, hspace=0.12)
fig.savefig(os.path.join(OUT, "steady-history-chart-values-by-run.png"), dpi=90)
plt.close(fig)

# 2. What moves them: gyro_scale against driving speed; wheel_scale against the camera's lag (30-minute windows) --------
fig, axs = plt.subplots(1, 2, figsize=(11, 4.0))
for n in NAMES:
    W = [(w, rn) for rn in RUNS for w in (D["runs"][rn]["robots"].get(n) or {}).get("windows", [])
         if w["legs"] >= MIN_LEGS and w.get("speed")]
    if not W:
        continue
    axs[0].errorbar([w["speed"] for w, _ in W], [w["gyro_scale"][0] for w, _ in W],
                    yerr=[w["gyro_scale"][1] for w, _ in W], fmt=MK[n], color=COL[n], ms=5, mec="white", mew=0.8,
                    lw=0.8, alpha=0.85, label=n)
    axs[1].errorbar([w["cam_lag_s"][0] for w, _ in W], [w["wheel_scale"][0] for w, _ in W],
                    yerr=[w["wheel_scale"][1] for w, _ in W], fmt=MK[n], color=COL[n], ms=5, mec="white", mew=0.8,
                    lw=0.8, alpha=0.85, label=n)
cg = D["covariates"]["gyro_scale"]["pooled"]["per_cms"]
xs = np.array([1.2, 8.5])
allw = [w for rn in RUNS for r in D["runs"][rn]["robots"].values() for w in r["windows"]
        if w["legs"] >= MIN_LEGS and w.get("speed")]
mx, my = np.mean([w["speed"] for w in allw]), np.mean([w["gyro_scale"][0] for w in allw])
axs[0].plot(xs, my + cg["slope"] * (xs - mx), color=INK, lw=1, ls="--")
axs[0].text(8.4, my + cg["slope"] * (8.4 - mx), "+%.2f %% per cm/s\n(p = %.3f)" % (100 * cg["slope"], cg["p"]),
            fontsize=7, color=INK, ha="right", va="bottom")
axs[0].set_xlabel("median driving speed in the window (cm/s, wheels)", fontsize=8, color=MUTED)
axs[0].set_ylabel("gyro_scale", fontsize=8, color=MUTED)
axs[1].set_xlabel("camera's lag learned in the window (s)", fontsize=8, color=MUTED)
axs[1].set_ylabel("wheel_scale, forward (firmware units)", fontsize=8, color=MUTED)
axs[1].axhline(0.979, color=INK, ls="--", lw=1)
axs[1].text(0.0, 0.9795, "in force 0.979", fontsize=7, color=INK, va="bottom")
for ax in axs:
    style(ax)
axs[0].legend(fontsize=7.5, frameon=False, loc="upper left")
axs[0].set_title("gyro_scale against driving speed", fontsize=9, color=INK, loc="left")
axs[1].set_title("wheel_scale against the camera's lag", fontsize=9, color=INK, loc="left")
fig.suptitle("What the steady values move with: 30-minute windows of the seven home runs", fontsize=10.5, color=INK,
             x=0.01, ha="left")
fig.text(0.01, 0.01, "Measured: each window learned from the wide prior on its own camera chains (steady_history.py v1; "
         "raw.csv, bridge/track.csv); windows with %d or more legs; bars: one sd. Line: robot-adjusted fit with "
         "battery, Pi temperature and firmware held." % MIN_LEGS, fontsize=6.6, color=MUTED)
fig.subplots_adjust(left=0.07, right=0.99, top=0.84, bottom=0.18, wspace=0.18)
fig.savefig(os.path.join(OUT, "steady-history-chart-what-moves-the-values.png"), dpi=90)
plt.close(fig)

# 3. The floor -------------------------------------------------------------------------------------------------------
fig, axs = plt.subplots(1, 3, figsize=(11, 4.1), sharey=True)
BK = ["5-10", "10-20", "20-30", "30-40", "40-60", "60-80"]
MID = [7.5, 15, 25, 35, 50, 70]
VAR = (("nominal", "out of the box (1.0 everywhere)", ":", 1.0, 0.6),
       ("inforce", "as the robots ran (1.075 / 0.979)", "-", 1.8, 1.0),
       ("e28load", "+ e28's learned wheel and gyro", "--", 1.3, 0.8),
       ("e28load_lag", "+ the camera's lag known", "-.", 1.3, 0.8),
       ("best", "best found (in-sample)", "-", 1.0, 0.45))
for ax, n in zip(axs, NAMES):
    f = D["floor"].get(n)
    if not f:
        continue
    sd = f["cam_sd_per_axis_two_cams"]
    for key, lab, ls, lw, al in VAR:
        v = f["variants"].get(key)
        if not v:
            continue
        ys = [v["bins"][b]["p99"] for b in BK]
        ax.plot(MID, ys, ls=ls, lw=lw, color=COL[n], alpha=al, marker=MK[n] if key == "inforce" else None, ms=4,
                label=lab)
    low = min((k for k, *_ in VAR if k in f["variants"]), key=lambda k: f["variants"][k]["bins"]["20-80"]["p99"])
    v = f["variants"][low]
    ys = [v["bins"][b]["p99"] * math.sqrt(max(0.0, 1 - 2 * sd * sd / v["bins"][b]["rms"] ** 2)) for b in BK[1:]]
    ax.plot(MID[1:], ys, color=INK, lw=1.4, label="the lowest line, the end sighting's camera noise taken off")
    ax.axhline(4.75, color=MUTED, ls=":", lw=1)
    ax.set_title("%s (%d runs)" % (n, f["runs_pooled"]), fontsize=9.5, color=INK, loc="left")
    ax.set_xlabel("distance the wheels drove blind (cm)", fontsize=8, color=MUTED)
    style(ax)
axs[0].set_ylabel("99 % mark of the blind error (cm)", fontsize=8, color=MUTED)
axs[0].legend(fontsize=6.4, frameon=False, loc="upper left")
axs[0].text(69, 4.85, "half a body", fontsize=6.5, color=MUTED, ha="right")
fig.suptitle("Blind dead-reckoning error against the camera, by distance driven, home runs 11 Nov-5 Dec 2026",
             fontsize=10.5, color=INK, x=0.01, ha="left")
fig.text(0.01, 0.01, "Measured: virtual dropouts (blind_reckoning v3's method) on raw.csv and bridge/track.csv, the same "
         "starts in every line, every later sighting compared at the measured camera lag; robot-runs whose two halves "
         "both had %d+ legs (steady_history.py v1)." % MIN_LEGS, fontsize=6.6, color=MUTED)
fig.subplots_adjust(left=0.06, right=0.99, top=0.86, bottom=0.17, wspace=0.07)
fig.savefig(os.path.join(OUT, "steady-history-chart-blind-error-floor.png"), dpi=90)
plt.close(fig)
print("written", OUT)
