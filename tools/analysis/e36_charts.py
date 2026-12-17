#!/usr/bin/env python3
"""e36 charts from the school runs of 16 Dec (logs only).

Version 2026-12-17e36. Changelog: 2026-12-17e36 first version (two charts).

Usage: python3 e36_charts.py <folder holding the run folders> <lag.json of the runs' analysis> <out folder>
  1. e36-problem-chart-runs-ended-at-the-rejoin-cap.png: each long run's rejoins counted up over the run's minutes.
  2. e36-problem-chart-camera-vs-pose-now-and-at-picture-time.png: per run, the robot's own pose minus the camera's
     along its heading: at the picture's own time (lag.json) and as the camera guard compared them (pose now).
"""
import glob, json, math, os, sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

BLUE, ORANGE, INK, SUB, GRID = "#257de0", "#f47230", "#191919", "#666666", "#e6e6e6"


def style(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color("#bbbbbb")
    ax.tick_params(colors=SUB, labelsize=9)
    ax.grid(True, color=GRID, lw=0.8)
    ax.set_axisbelow(True)


def main(base, lagp, out):
    runs = {}
    for d in sorted(glob.glob(os.path.join(base, "2026*-visit-robots"))):
        p = os.path.join(d, "run", "coordinator.jsonl")
        if not os.path.exists(p):
            continue
        rid = os.path.basename(d)[9:15]
        rej, resets, t0, t1 = [], [], None, None
        for line in open(p, errors="replace"):
            try:
                e = json.loads(line)
            except ValueError:
                continue
            t0 = t0 or e["t"]
            t1 = e["t"]
            if e.get("event") == "robot_rejoined":
                rej.append((e["t"] - t0) / 60.0)
            if e.get("event") == "keep_going" and e.get("kind") == "cam_guard" and e.get("cam") and e.get("own"):
                c, o = e["cam"], e["own"]
                if c[2] is None:
                    continue
                h = math.radians(o[2])
                resets.append((o[0] - c[0]) * math.cos(h) + (o[1] - c[1]) * math.sin(h))
        try:
            res = json.load(open(os.path.join(d, "mission_summary.json"))).get("result", "")
        except (OSError, ValueError):
            res = "stopped by hand"
        if (t1 - t0) > 300:
            runs[rid] = dict(rej=rej, resets=resets, mins=(t1 - t0) / 60.0, res=res)
    # ---- chart 1
    fig, ax = plt.subplots(figsize=(9.5, 5.2), dpi=130)
    style(ax)
    ends = []
    for rid, r in runs.items():
        capped = r["res"].startswith("every robot is out")
        xs, ys = [0.0], [0]
        for k, t in enumerate(r["rej"]):
            xs += [t, t]; ys += [k, k + 1]
        xs.append(r["mins"]); ys.append(len(r["rej"]))
        ax.plot(xs, ys, color=ORANGE if capped else BLUE, lw=2, solid_capstyle="round")
        ax.plot([r["mins"]], [len(r["rej"])], "o", ms=7, color=ORANGE if capped else BLUE, mec="white", mew=1.5)
        ends.append((r["mins"], len(r["rej"]), rid, capped))
    used = []
    for x, y, rid, capped in sorted(ends, key=lambda q: (q[1], q[0])):
        yy = y + 0.25
        while any(abs(yy - u[1]) < 0.55 and abs(x - u[0]) < 3.2 for u in used):
            yy += 0.55
        used.append((x, yy))
        ax.annotate("%s:%s" % (rid[:2], rid[2:4]), (x, y), (x + 0.4, yy), fontsize=8.5, color=INK, va="center")
    ax.axhline(10, color=SUB, lw=1, ls=(0, (4, 3)))
    ax.text(0.2, 10.25, "the 19 Nov build's cap: the 10th rejoin is the last", fontsize=9, color=SUB)
    ax.plot([], [], color=ORANGE, lw=2, label="ended 'every robot is out (none heard again within 90 s)'")
    ax.plot([], [], color=BLUE, lw=2, label="ended another way (done, or stopped by hand)")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.13), ncol=2, frameon=False, fontsize=9)
    ax.set_xlabel("minutes into the run", color=SUB, fontsize=10)
    ax.set_ylabel("times the robot was held and rejoined (count)", color=SUB, fontsize=10)
    ax.set_title("Rejoins counted through each school run of 16 Dec (one robot, Visit points loops)", fontsize=11.5,
                 color=INK, loc="left")
    ax.set_ylim(-0.4, 11.6)
    fig.text(0.01, 0.01, "Measured: robot_rejoined events over run time. Source: run/coordinator.jsonl of the %d runs "
             "over 5 min, school conference table, 16 Dec 2026 (label = start time)." % len(runs), fontsize=8, color=SUB)
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    fig.savefig(os.path.join(out, "e36-problem-chart-runs-ended-at-the-rejoin-cap.png"))
    plt.close(fig)
    # ---- chart 2
    lag = json.load(open(lagp))
    ids = [r for r in runs if r in lag]
    fig, ax = plt.subplots(figsize=(9.5, 5.2), dpi=130)
    style(ax)
    for k, rid in enumerate(ids):
        L = lag[rid]
        ax.plot([L["p5"], L["p95"]], [k + 0.15, k + 0.15], color=BLUE, lw=5, solid_capstyle="round", alpha=0.45)
        ax.plot([L["own_minus_cam_along_at_picture_time_med"]], [k + 0.15], "o", ms=8, color=BLUE, mec="white", mew=1.5)
        rs = runs[rid]["resets"]
        ax.plot(rs, [k - 0.15] * len(rs), "o", ms=6, color=ORANGE, mec="white", mew=1.0, alpha=0.9)
    for v in (-6, 6):
        ax.axvline(v, color=SUB, lw=1, ls=(0, (4, 3)))
    ax.text(6.15, len(ids) - 0.45, "guard limit 6 cm", fontsize=9, color=SUB)
    ax.set_yticks(range(len(ids)))
    ax.set_yticklabels(["%s:%s" % (r[:2], r[2:4]) for r in ids])
    ax.set_xlim(-13, 13)
    ax.set_ylim(-0.6, len(ids) - 0.2)
    ax.plot([], [], "o", color=BLUE, label="at the picture's own time: median, bar = 5th to 95th percentile")
    ax.plot([], [], "o", color=ORANGE, label="as the guard compared them (pose now): each pose reset")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.13), ncol=2, frameon=False, fontsize=9)
    ax.set_xlabel("robot's own pose minus the camera's, along its heading (cm; + = own pose ahead)", color=SUB,
                  fontsize=10)
    ax.set_ylabel("run (start time)", color=SUB, fontsize=10)
    ax.set_title("Camera against the robot's own pose at 15 cm/s, school runs of 16 Dec", fontsize=11.5, color=INK,
                 loc="left")
    fig.text(0.01, 0.01, "Measured: own pose minus camera, along the heading. Sources: resets from run/coordinator.jsonl "
             "(keep_going cam_guard);\npicture-time values from the 16 Dec analysis (lag.json, from pose_timeline.csv).",
             fontsize=8, color=SUB)
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    fig.savefig(os.path.join(out, "e36-problem-chart-camera-vs-pose-now-and-at-picture-time.png"))
    plt.close(fig)
    print({r: (len(v["rej"]), len(v["resets"]), v["res"][:30]) for r, v in runs.items()})


if __name__ == "__main__":
    main(*sys.argv[1:4])
