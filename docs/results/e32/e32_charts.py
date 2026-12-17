# e32 charts (build e32: stall protection, health dance, clocks, headings, camera bias, deterministic bench).
# usage: python3 -I docs/results/e32/e32_charts.py REPO RUN9_DIR   (writes docs/screenshots/2026-12-11/e32-*.png)
# v1 2026-12-11: first version.
import glob
import json
import os
import statistics as st
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt   # noqa: E402
import numpy as np                # noqa: E402

REPO = sys.argv[1]
RUN9 = sys.argv[2] if len(sys.argv) > 2 else None
OUT = os.path.join(REPO, "docs", "screenshots", "2026-12-11")
G = os.path.join(REPO, "docs", "results", "e32", "gates")
os.makedirs(OUT, exist_ok=True)
C31, C32, CPI = "#8a8f98", "#2a6fdb", "#e08a1e"


def load(tag):
    R = {}
    for f in sorted(glob.glob(os.path.join(G, "%s-s*.json" % tag))):
        s = int(f.rsplit("-s", 1)[1].split(".")[0])
        R[s] = json.load(open(f))
    return R


def foot(fig, text):
    fig.text(0.01, 0.01, text, fontsize=8, color="#444", ha="left", va="bottom")


# 1. real logs: stall-seconds per robot-hour, as run and in the e32 replay
rr = json.load(open(os.path.join(REPO, "docs", "results", "e32", "real_stall_replay.json")))
rows = []
for d, robots in rr["runs"].items():
    run = os.path.basename(d.rstrip("/")).split("-freeroam")[0]
    lab = {"20261210-193619": "10 Dec 19:36 (e30)", "20261211-083107": "11 Dec 08:31 (e31b)",
           "20261210-214834": "10-11 Dec battery run"}.get(run, run)
    for n, v in robots.items():
        h = max(1e-6, v["hours"])
        rows.append(("%s  %s" % (lab, n), v["stall_s_per_h"], v["e32_pi_s"] / h, v["e32_fw_s"] / h))
fig, ax = plt.subplots(figsize=(9, 5))
y = np.arange(len(rows))
for k, (lab, col) in enumerate((("as run", C31), ("e32: the Pi's guard only (firmware e29)", CPI),
                                 ("e32: firmware stall cut + the Pi's guard", C32))):
    ax.barh(y + (k - 1) * 0.27, [max(0.1, r[k + 1]) for r in rows], 0.27, color=col, label=lab)
ax.set_yticks(y)
ax.set_yticklabels([r[0] for r in rows], fontsize=8)
ax.invert_yaxis()
ax.set_xscale("log")
ax.set_xlabel("stall-seconds per robot-hour (log scale)")
ax.set_title("Wheel stall time in three real runs, as run and replayed through e32's stall protection")
ax.legend(fontsize=8, loc="lower right")
foot(fig, "Measured: time a wheel was commanded to drive but read under 1 rpm (each stall less its first 0.3 s). "
          "Source: raw.csv + follow.csv of each run; tools/analysis/stall_seconds.py.")
fig.tight_layout(rect=(0, 0.04, 1, 1))
fig.savefig(os.path.join(OUT, "e32-feature-chart-real-stall-replay.png"), dpi=110)
plt.close(fig)

# 2 and 3. gates: stall-seconds and driving per seed
sets = [("e31", "e31 (e32 switches off, firmware e29)", C31), ("e32", "e32 (firmware e32)", C32)]
R = {t: load(t) for t, _, _ in sets}
R.update({t + "nj": load(t + "nj") for t, _, _ in sets})
seeds = sorted(set(R["e31"]) & set(R["e32"]))
if seeds:
    fig, axs = plt.subplots(1, 2, figsize=(10, 4.2))
    for ax, key, title in ((axs[0], "stall_s_per_robot_h", "Stall-seconds per robot-hour"),
                           (axs[1], "robot_contacts", "Robot-against-robot contacts")):
        for k, (t, lab, col) in enumerate(sets):
            ax.bar(np.array(seeds) + (k - 0.5) * 0.38, [R[t][s].get(key) or 0 for s in seeds], 0.38, color=col, label=lab)
        ax.set_xticks(seeds)
        ax.set_xlabel("seed")
        ax.set_title(title, fontsize=10)
    axs[0].legend(fontsize=8)
    fig.suptitle("Simulator gates, 3 robots x 20 min, every real fault on (Left's wheel jams 6 s in every 51 s)", fontsize=10)
    foot(fig, "Measured: the simulator's truth (a wheel commanded 3 rpm or more turning under 1 rpm; bodies touching). "
              "Source: coord_bench.py --e32-faults, docs/results/e32/gates.")
    fig.tight_layout(rect=(0, 0.05, 1, 0.94))
    fig.savefig(os.path.join(OUT, "e32-feature-chart-gate-stalls-and-contacts.png"), dpi=110)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(10, 4.2))
    groups = [("e31", "moving_pct", "e31, all robots", C31, "o"), ("e32", "moving_pct", "e32, all robots", C32, "o"),
              ("e32", "moving_pct_in_run", "e32, robots not parked", C32, "^"),
              ("e31nj", "moving_pct", "no jam: e31", C31, "s"), ("e32nj", "moving_pct", "no jam: e32", C32, "s")]
    for k, (t, key, lab, col, mk) in enumerate(groups):
        ss = sorted(R.get(t, {}))
        if not ss:
            continue
        ax.scatter(np.array(ss) + (k - 2) * 0.12, [R[t][s].get(key) for s in ss], color=col, marker=mk, s=40,
                   label=lab, facecolors=col if mk != "s" else "none")
    ax.set_xticks(seeds)
    ax.set_xlabel("seed")
    ax.set_ylabel("% of robot-time driving")
    ax.set_title("Driving share per seed (simulator, 3 robots x 20 min, every real fault on)", fontsize=10)
    ax.legend(fontsize=8, ncol=3)
    foot(fig, "Measured: body speed over 0.3 cm/s in the simulator's truth. Source: coord_bench.py, docs/results/e32/gates "
              "(no jam: body block and camera bias only).")
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    fig.savefig(os.path.join(OUT, "e32-feature-chart-gate-driving.png"), dpi=110)
    plt.close(fig)

# 4. Left's real stall (11 Dec 08:31): its wheels and where e32 would have cut
if RUN9 and os.path.isdir(RUN9):
    import pandas as pd
    sys.path.insert(0, os.path.join(REPO, "tools", "analysis"))
    import stall_seconds as SS
    raw = pd.read_csv(os.path.join(RUN9, "raw.csv"), usecols=["robot", "t_recv", "wl_rpm", "wr_rpm"])
    fol = pd.read_csv(os.path.join(RUN9, "follow.csv"), usecols=["robot", "t_recv"])
    t0 = float(min(raw.t_recv.min(), fol.t_recv.min()))
    L = raw[raw.robot == "Left"]
    tt = L.t_recv.values - t0
    m = (tt >= 1100) & (tt <= 1330)
    eps, _ = SS.episodes(RUN9)
    fig, ax = plt.subplots(figsize=(10, 4))
    ax.plot(tt[m], L.wl_rpm.values[m], lw=0.6, color="#c0392b", label="left wheel (rpm)")
    ax.plot(tt[m], L.wr_rpm.values[m], lw=0.6, color="#7f8c8d", label="right wheel (rpm)", alpha=0.8)
    first = True
    for n, t, ln, k in eps:
        if n == "Left" and 1100 <= t <= 1330 and ln >= SS.PI_CUT[0]:
            ax.axvspan(t, t + ln, color="#f5b041", alpha=0.35, lw=0, label="a stall of 1 s or more" if first else None)
            ax.axvline(t + SS.FW_CUT[0], color=C32, lw=0.8, label="e32 firmware cut (0.7 s)" if first else None)
            first = False
    ax.set_xlabel("seconds from the 11 Dec 08:31 run's first logged row")
    ax.set_ylabel("wheel speed, rpm")
    ax.set_title("Left's own wheel speeds, 1100-1330 s: the left wheel stops while the right one turns", fontsize=10)
    ax.legend(fontsize=8, loc="upper left", ncol=2)
    foot(fig, "Measured: Left's RAW wheel speeds (signed rpm). Source: raw.csv of run 20261211-083107; stalls from "
              "tools/analysis/stall_seconds.py.")
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    fig.savefig(os.path.join(OUT, "e32-problem-chart-left-wheel-stalls-0831.png"), dpi=110)
    plt.close(fig)
print("charts written to", OUT)

# 5. the camera clock: the 08:31 run replayed through e31's and e32's camera-clock code (clock_replay.py)
cr = os.path.join(REPO, "docs", "results", "e32", "clock_replay.json")
if os.path.exists(cr):
    d = json.load(open(cr))
    fig, ax = plt.subplots(figsize=(10, 3.8))
    for t, col, lab in (("e31", C31, "e31: fitted every 5 s, applied once 5 fits agree"),
                        ("e32", C32, "e32: median of 3 minutes, one reference, steps of 0.05 s")):
        tr = d[t]["trace"]
        ax.step([q[0] / 60.0 for q in tr], [q[1] - q[2] for q in tr], where="post", color=col, label=lab, lw=1.4)
    ax.axhline(0.65, color="#c0392b", ls="--", lw=1, label="the offset measured afterwards (0.65 s, e31b report)")
    ax.set_xlabel("minutes into the 11 Dec 08:31 run")
    ax.set_ylabel("overhead minus side, s")
    ax.set_title("How late the overhead camera's pictures are, as each version would have applied it (real logs replayed)",
                 fontsize=10)
    ax.legend(fontsize=8, loc="lower right")
    foot(fig, "Measured: the camera-clock offset each version applies. Source: follow.csv and camera_track.csv of "
              "20261211-083107, replayed by docs/results/e32/clock_replay.py.")
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    fig.savefig(os.path.join(OUT, "e32-feature-chart-camera-clock-replay-0831.png"), dpi=110)
    plt.close(fig)
print("clock chart done")
