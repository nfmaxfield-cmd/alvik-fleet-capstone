# e33 charts (build e33: the 4-hour run's deadlock, false stall calls, the old clock, headings, slips).
# usage: python3 -I docs/results/e33/e33_charts.py REPO   (writes docs/screenshots/2026-12-12/e33-*.png)
# v1 2026-12-12: first version.
import glob
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt   # noqa: E402
import numpy as np                # noqa: E402

REPO = sys.argv[1]
OUT = os.path.join(REPO, "docs", "screenshots", "2026-12-12")
D = os.path.join(REPO, "docs", "results", "e33")
G = os.path.join(D, "gates")
os.makedirs(OUT, exist_ok=True)
C32, C33, GREY, INK = "#f47230", "#257de0", "#8a8f98", "#333333"


def load(tag, rob):
    R = {}
    for f in sorted(glob.glob(os.path.join(G, "%s-r%d-s*.json" % (tag, rob)))):
        R[int(f.rsplit("-s", 1)[1].split(".")[0])] = json.load(open(f))
    return R


def style(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.grid(axis="y", color="#e6e6e6", lw=0.8)
    ax.set_axisbelow(True)


def foot(fig, text):
    fig.text(0.01, 0.015, text, fontsize=8.5, color="#444", ha="left", va="bottom", wrap=True)


def dots(ax, xs, vals, color, label, off):
    ax.scatter(np.array(xs) + off, vals, s=46, color=color, label=label, zorder=3, edgecolor="white", lw=1.5)


# 1. the longest time without a roaming piece, per robot, per seed
def chart_roam():
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.6), sharey=True)
    for ax, rob in zip(axs, (1, 3)):
        for tag, col, lab, off in (("e32w", C32, "e32's way", -0.12), ("e33", C33, "e33", 0.12)):
            R = load(tag, rob)
            xs, ys = [], []
            for s, d in R.items():
                for n, g in d["roam_gap_max_s"].items():
                    xs.append(s)
                    ys.append(g / 60.0)
            dots(ax, xs, ys, col, lab, off)
        ax.axhline(130 / 60.0, color=INK, lw=1, ls="--")
        ax.text(6.45, 130 / 60.0, " N = 130 s", va="center", fontsize=8.5, color=INK)
        ax.set_title("%s" % ("Right alone" if rob == 1 else "three robots"), fontsize=10, loc="left")
        ax.set_xlabel("bench seed")
        ax.set_xticks(range(1, 7))
        style(ax)
    axs[0].set_ylabel("longest time without a roaming piece (min)")
    axs[0].legend(frameon=False, fontsize=9)
    fig.suptitle("Longest stretch without a roaming piece, each robot in each 20-min bench run (source: coord_bench "
                 "roam_gap_max_s, every fault on, the 67.6-min deadlock replayed)", fontsize=9.5, x=0.01, ha="left")
    foot(fig, "On e32's way the replayed heading-check deadlock left Right without roaming for up to 12 minutes; "
              "on e33 the check restarts and the long gaps left are robots pinned beside a parked one.")
    fig.tight_layout(rect=(0, 0.06, 1, 0.94))
    fig.savefig(os.path.join(OUT, "e33-feature-chart-roaming-gaps-deadlock-replay.png"), dpi=110)


# 2. Pi single-wheel stall calls per run, healthy and jammed
def chart_stalls():
    fig, ax = plt.subplots(figsize=(10, 4.4))
    labs, a, b = [], [], []
    for rob in (1, 3):
        e32, e33 = load("e32w", rob), load("e33", rob)
        for s in sorted(set(e32) | set(e33)):
            labs.append("%s s%d" % ("1 robot" if rob == 1 else "3 robots", s))
            a.append(e32.get(s, {}).get("stall_calls_pi_single", np.nan))
            b.append(e33.get(s, {}).get("stall_calls_pi_single", np.nan))
    x = np.arange(len(labs))
    ax.bar(x - 0.2, a, 0.38, color=C32, label="e32's way (judged from the planned piece)")
    ax.bar(x + 0.2, b, 0.38, color=C33, label="e33 (judged only when commanded >= 5 rpm)")
    ax.set_xticks(x)
    ax.set_xticklabels(labs, rotation=45, ha="right", fontsize=8)
    ax.set_ylabel("Pi single-wheel stall calls")
    style(ax)
    ax.legend(frameon=False, fontsize=9)
    ax.set_title("Pi single-wheel stall calls per 20-min bench run, tight turns' inner wheel commanded under 3 rpm "
                 "(source: coord_bench, --tight 3)", fontsize=9.5, loc="left")
    foot(fig, "e33 makes no single-wheel call the firmware did not command; jammed wheels are still found by the "
              "firmware's own cut (Left parked in every 3-robot run).")
    fig.tight_layout(rect=(0, 0.06, 1, 1))
    fig.savefig(os.path.join(OUT, "e33-feature-chart-stall-calls-commanded-rpm.png"), dpi=110)


# 3. the old clock's clear fits on the real run
def chart_clock():
    res = json.load(open(os.path.join(D, "clock_trap_replay.json")))
    fig, ax = plt.subplots(figsize=(10, 4.2))
    bins = np.arange(-3.0, 3.01, 0.25)
    for k, col, lab in (("fits_roaming_10_60min", C33, "roaming, 10-60 min"),
                        ("fits_stuck_200_220min", C32, "out-and-backs and creeps, 200-220 min")):
        v = res[k]["clear_bests"]
        ax.hist(v, bins=bins, color=col, alpha=0.85, label="%s (%d clear fits)" % (lab, len(v)), edgecolor="white")
    ax.axvline(-0.227, color=INK, lw=1, ls="--")
    ax.text(-0.2, ax.get_ylim()[1] * 0.9, " the start's value -0.23 s", fontsize=8.5, color=INK)
    ax.axvspan(-3.0, -2.9, color="#f2a600", alpha=0.25, lw=0)
    ax.text(-2.98, ax.get_ylim()[1] * 0.75, "search\nedge", fontsize=8, color=INK)
    ax.set_xlabel("the one camera clock's best fit (s)")
    ax.set_ylabel("windows")
    style(ax)
    ax.legend(frameon=False, fontsize=9)
    ax.set_title("The old one-camera clock's clear fits, replayed on the 19:05 run's logs (source: camera_track.csv, "
                 "follow.csv, moves.csv; clock_trap_replay.py)", fontsize=9.5, loc="left")
    foot(fig, "Not one clear fit landed within 0.3 s of the start's value; most pile up at the search's edge, so e33 holds "
              "the start's value while the per-camera smoothing runs.")
    fig.tight_layout(rect=(0, 0.06, 1, 1))
    fig.savefig(os.path.join(OUT, "e33-feature-chart-old-clock-fits-real-run.png"), dpi=110)


# 4. the slip calls of two real runs under e33's tilt line
def chart_slip():
    res = json.load(open(os.path.join(D, "slip_replay.json")))
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.4), sharey=True)
    for ax, (run, name) in zip(axs, (("20261211-124014-freeroam", "12:40 run (30 min)"),
                                     ("20261211-190551-freeroam", "19:05 run (4 h)"))):
        rows = res[run]["Right"]["rows"]
        t = np.array([q["t"] / 60.0 for q in rows])
        tl = np.array([q["tilt"] for q in rows])
        k = np.array([q["e33"] for q in rows])
        ax.scatter(t[~k], tl[~k], s=12, color=GREY, label="refused by e33 (%d)" % (~k).sum())
        ax.scatter(t[k], tl[k], s=16, color=C33, label="kept by e33 (%d)" % k.sum())
        ax.axhline(2.5, color=C32, lw=1, ls="--")
        ax.text(t.max(), 2.5, " e32's 2.5 deg line", va="bottom", ha="right", fontsize=8, color=C32)
        ax.set_title("%s: %d slip calls" % (name, len(rows)), fontsize=10, loc="left")
        ax.set_xlabel("minutes into the run")
        style(ax)
        ax.legend(frameon=False, fontsize=8.5, loc="upper left")
    axs[0].set_ylabel("tilt at the call (deg, its RAW roll/pitch)")
    fig.suptitle("Every slip call of two real runs, by the robot's tilt when it was made (source: events.csv, raw.csv; "
                 "slip_replay.py)", fontsize=9.5, x=0.01, ha="left")
    foot(fig, "e33 counts a tilt only past the robot's own driving tilt noise unless it is standing or slow, which "
              "refuses 87-96 % of these calls.")
    fig.tight_layout(rect=(0, 0.06, 1, 0.94))
    fig.savefig(os.path.join(OUT, "e33-feature-chart-slip-calls-own-tilt-line.png"), dpi=110)


# 5. driving share per run
def chart_driving():
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.4), sharey=True)
    for ax, rob in zip(axs, (1, 3)):
        for tag, col, lab, off in (("e32w", C32, "e32's way", -0.12), ("e33", C33, "e33", 0.12)):
            R = load(tag, rob)
            xs = sorted(R)
            dots(ax, xs, [R[s]["moving_pct_in_run"] for s in xs], col, lab, off)
        ax.set_title("Right alone" if rob == 1 else "three robots (robots not parked)", fontsize=10, loc="left")
        ax.set_xlabel("bench seed")
        ax.set_xticks(range(1, 7))
        style(ax)
    axs[0].set_ylabel("share of time driving (%)")
    axs[0].legend(frameon=False, fontsize=9)
    fig.suptitle("Share of time each run's robots drove, 20-min bench runs with every fault on (source: coord_bench "
                 "moving_pct_in_run, truth speed > 0.3 cm/s)", fontsize=9.5, x=0.01, ha="left")
    foot(fig, "e33 drives at least as much as e32's way in every run shown; the largest gains are the runs the "
              "replayed deadlock stopped.")
    fig.tight_layout(rect=(0, 0.06, 1, 0.94))
    fig.savefig(os.path.join(OUT, "e33-feature-chart-driving-share-gates.png"), dpi=110)


if __name__ == "__main__":
    for f in (chart_clock, chart_slip, chart_roam, chart_stalls, chart_driving):
        try:
            f()
            print("ok", f.__name__)
        except Exception as e:  # noqa: BLE001
            print("FAILED", f.__name__, e)
