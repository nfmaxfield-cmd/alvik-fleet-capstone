#!/usr/bin/env python3
"""e30 charts and terminal pictures for the build report (docs/screenshots/2026-12-10/e30-*). Reads the bench's JSON
outputs; draws nothing it did not read. Simulator and logs only.

    python3 tools/fleet/e30_charts.py --main DIR --coord DIR --e30 DIR --drift JSON [--drift-e29 JSON]
                                      --cases DIR --out docs/screenshots/2026-12-10

Version / changelog:
  e30-charts-2026-12-10a  first version (e30).
"""
import argparse
import glob
import json
import os
import sys

VERSION = "e30-charts-2026-12-10a"
C = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]   # fixed order
INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"
CONDS = (("main", "main's defaults (menu)"), ("coord", "coord decision only"), ("e30", "e30"))


def load(d):
    out = {}
    for f in sorted(glob.glob(os.path.join(d, "*.json"))):
        j = json.load(open(f))
        out[int(j["seed"])] = j
    return out


def _ax(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.spines["left"].set_color(INK2)
    ax.spines["bottom"].set_color(INK2)
    ax.tick_params(colors=INK2, labelsize=8)
    ax.grid(axis="y", color=GRID, lw=0.8)
    ax.set_axisbelow(True)


def foot(fig, what, plain):
    fig.text(0.01, 0.045, what, fontsize=7.5, color=INK2)
    fig.text(0.01, 0.012, plain, fontsize=8.5, color=INK)


def driving_per_seed(runs, out):
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(1, 2, figsize=(9.6, 4.4))
    for ci, (k, lab) in enumerate(CONDS):
        R = runs[k]
        sd = sorted(R)
        axs[0].plot(sd, [R[s]["moving_pct"] for s in sd], "o-", color=C[ci], lw=2, ms=7, label=lab)
        axs[1].plot(sd, [R[s]["pass_p95_s"] for s in sd], "o-", color=C[ci], lw=2, ms=7, label=lab)
    axs[0].axhline(60, color=INK2, lw=1, ls="--")
    axs[0].text(0.6, 61, "gate: 60 % on every seed", fontsize=7.5, color=INK2)
    axs[1].axhline(1.0, color=INK2, lw=1, ls="--")
    axs[1].text(0.6, 1.03, "gate: 1.0 s", fontsize=7.5, color=INK2)
    axs[0].set_ylabel("share of robot-time driving (%)", fontsize=8.5)
    axs[1].set_ylabel("planner pass on the Pi, 95th percentile (s)", fontsize=8.5)
    for a in axs:
        _ax(a)
        a.set_xlabel("simulator seed", fontsize=8.5)
        a.set_xticks(sorted(set(s for R in runs.values() for s in R)))
    axs[0].set_ylim(0, 100)
    axs[1].set_ylim(0, max(1.6, max(R[s]["pass_p95_s"] for R in runs.values() for s in R) + 0.1))
    axs[0].legend(fontsize=7.5, loc="lower left", frameon=False)
    fig.suptitle("Driving share and planner pass time per seed: main, the coord decision alone, e30", fontsize=10.5,
                 color=INK)
    foot(fig, "Measured: truth body speed over 0.3 cm/s, 3 robots, 20 simulated min, faults and 46 false objects on, "
              "Pi x50, e25 hang model. Source: coord_bench.py.",
         "e30 drives 67-77 % on seeds 1-4 (main 42-49 %) with every pass's 95th percentile under 0.65 s; seed 7 is the "
         "one weak seed.")
    fig.tight_layout(rect=(0, 0.08, 1, 0.94))
    fig.savefig(out, dpi=110)
    plt.close(fig)


def stops_by_cause(runs, out):
    import matplotlib.pyplot as plt
    import numpy as np
    keys = ("creep", "late fixes", "halt", "unexplained", "coast ran out", "self-rescue", "no curve fits from a stand")
    lab = ("never-still creep", "late-fix wait", "halt", "unexplained", "booked pieces ran out", "self-rescue ladder",
           "no curve fits")
    fig, ax = plt.subplots(figsize=(9.6, 4.4))
    x = np.arange(len(keys))
    w = 0.26
    for ci, (k, lb) in enumerate(CONDS):
        R = runs[k]
        sd = [s for s in sorted(R) if s <= 4]
        hrs = [R[s]["minutes"] / 60.0 * len(R[s]["robots"]) for s in sd]
        v = [sum(R[s]["stop_why"].get(kk, 0) for s in sd) / sum(hrs) for kk in keys]
        ax.bar(x + (ci - 1) * w, v, w - 0.02, color=C[ci], label=lb)
    ax.set_xticks(x)
    ax.set_xticklabels(lab, fontsize=8)
    ax.set_ylabel("stops per robot-hour", fontsize=8.5)
    _ax(ax)
    ax.legend(fontsize=7.5, frameon=False)
    ax.set_title("Stops per robot-hour by what the planner said ended the stand (seeds 1-4)", fontsize=10.5, color=INK)
    foot(fig, "Measured: a stop = body under 0.3 cm/s for 0.25 s or more; its cause = the planner's last reason within "
              "3 s. Simulator as the gates. Source: coord_bench.py (stop_why).",
         "e30 cuts the creeps after a stand from about 270 to 30-40 an hour; late-fix waits are now the largest cause.")
    fig.tight_layout(rect=(0, 0.08, 1, 1))
    fig.savefig(out, dpi=110)
    plt.close(fig)


def drift(d_all, d_e29, out):
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(9.6, 4.6))
    for ci, (d, lab) in enumerate(((d_e29, "firmware e29 runs (13:12, 14:00)"), (d_all, "all three runs (+ e28, 09:09)"))):
        if d is None:
            continue
        bx = [b["path_mid_cm"] for b in d["bins"]]
        ax.plot(bx, [b["p95_cm"] for b in d["bins"]], "o-", color=C[ci], lw=2, ms=7,
                label="%s: 95th percentile (%d windows)" % (lab, d["windows"]))
        X = max(bx)
        ax.plot([0, X], [d["intercept_cm"], d["intercept_cm"] + d["slope_cm_per_cm"] * X], color=C[ci], lw=1, ls=":",
                label="fit: %.1f cm + %.3f cm per cm" % (d["intercept_cm"], d["slope_cm_per_cm"]))
    X = 60
    ax.plot([0, X], [2.0, 2.0 + 0.07 * X], color=C[2], lw=1.5, ls="--", label="29 Oct record: 2.0 + 0.07 cm per cm")
    ax.plot([0, X], [2.0, 2.0 + 0.48 * X], color=C[3], lw=1.5, ls="--",
            label="late-fix rate used: 2.0 + 0.41-0.55 cm per cm")
    ax.set_xlabel("distance driven between the two camera pictures (cm, the robot's own odometry)", fontsize=8.5)
    ax.set_ylabel("own odometry against the camera (cm)", fontsize=8.5)
    ax.set_ylim(0, 25)
    _ax(ax)
    ax.legend(fontsize=7.5, frameon=False, loc="upper left")
    ax.set_title("Drift of the robots' own position between camera fixes, real home runs of 10 Dec", fontsize=10.5,
                 color=INK)
    foot(fig, "Measured: pure odometry (raw.csv) turned onto the board, against bridge/track.csv sightings; slips (wheels "
              "3 cm+, camera under 30 %) left out. Source: tools/analysis/drift_rate.py.",
         "On the current firmware the error grows about 0.11 cm per cm driven: near the old 0.07, far from the 0.41-0.55 "
         "the late-fix rule used.")
    fig.tight_layout(rect=(0, 0.08, 1, 1))
    fig.savefig(out, dpi=110)
    plt.close(fig)


def cases(cdir, out):
    import matplotlib.pyplot as plt
    rows = {}
    for f in glob.glob(os.path.join(cdir, "*.txt")):
        try:
            j = json.loads(open(f).read().strip().splitlines()[-1])
        except (ValueError, IndexError):
            continue
        sw = "after" if j["env"].get("MIRLT_SIDE_STALL") == "1" else "before"
        rows.setdefault((j["case"], sw), {})[j["seed"]] = j
    fig, ax = plt.subplots(figsize=(9.6, 4.2))
    for ci, sw in enumerate(("before", "after")):
        R = rows.get(("stubborn_hang", sw), {})
        sd = sorted(R)
        ax.plot(sd, [R[s]["hung_s"] for s in sd], "o-", color=C[ci], lw=2, ms=7,
                label="MIRLT_SIDE_STALL=%s (%s)" % ("1" if sw == "after" else "0", "e30" if sw == "after" else "e29 way"))
    ax.set_xlabel("simulator seed", fontsize=8.5)
    ax.set_ylabel("seconds hung until level", fontsize=8.5)
    ax.set_xticks(sorted({s for (c, _), R in rows.items() if c == "stubborn_hang" for s in R}))
    _ax(ax)
    ax.legend(fontsize=7.5, frameon=False)
    ax.set_title("Stubborn tail-low hang at the right side: time hung until level, per seed", fontsize=10.5, color=INK)
    foot(fig, "Measured: truth hung time of Center (e25 hang model, freed only after a pivot or rock), 3 simulated min. "
              "Source: e30_cases.py stubborn_hang.",
         "Both ways free it within 20 s in the simulator, because the e29 ladder also pivots in its first round; the real "
         "robot's tries were stopped by its own edge guard instead.")
    fig.tight_layout(rect=(0, 0.08, 1, 1))
    fig.savefig(out, dpi=110)
    plt.close(fig)


def terminal(lines, title, out):
    import matplotlib.pyplot as plt
    h = 0.22 * (len(lines) + 3)
    fig = plt.figure(figsize=(11.5, h), facecolor="#1e1e1e")
    fig.text(0.01, 1 - 0.18 / h, title, color="#9c9c9c", fontsize=8, family="monospace", va="top")
    for i, ln in enumerate(lines):
        fig.text(0.01, 1 - (0.22 * (i + 1.6)) / h, ln, color="#efefef", fontsize=8, family="monospace", va="top")
    fig.savefig(out, dpi=110, facecolor=fig.get_facecolor())
    plt.close(fig)


def gate_lines(runs):
    L = ["%-24s %-5s %7s %8s %8s %6s %6s %8s %s" % ("condition", "seed", "drive%", "minRob%", "longest", "hard", "falls",
                                                     "p95 s", "rejoin s (slip/cam/bump/restart; H = needed a hand)")]
    for k, lab in CONDS:
        R = runs[k]
        for s in sorted(R):
            j = R[s]
            rj = {q["fault"]: q for q in j["rejoin"]}
            rs = "/".join(("%s%s" % ("-" if rj[f]["rejoin_s"] is None else "%.0f" % rj[f]["rejoin_s"],
                                      "H" if rj[f]["hands"] else "")) if f in rj else "?"
                          for f in ("slip", "cam_loss", "bump", "restart"))
            L.append("%-24s %-5d %7.1f %8.1f %7.0fs %6d %6d %8.2f %s" % (
                lab[:24], s, j["moving_pct"], min(v["moving_pct"] for v in j["robots"].values()), j["longest_s"],
                j["hard_stops"], j["falls"], j["pass_p95_s"], rs))
    return L


def main(argv=None):
    import matplotlib
    matplotlib.use("Agg")
    ap = argparse.ArgumentParser()
    for k in ("main", "coord", "e30", "drift", "drift_e29", "cases", "out"):
        ap.add_argument("--" + k.replace("_", "-"), dest=k, default=None)
    a = ap.parse_args(argv)
    runs = {k: load(getattr(a, k)) for k, _ in CONDS}
    os.makedirs(a.out, exist_ok=True)
    driving_per_seed(runs, os.path.join(a.out, "e30-driving-and-pass-time-per-seed.png"))
    stops_by_cause(runs, os.path.join(a.out, "e30-stops-by-cause.png"))
    if a.drift:
        drift(json.load(open(a.drift)), json.load(open(a.drift_e29)) if a.drift_e29 else None,
              os.path.join(a.out, "e30-drift-between-fixes.png"))
    if a.cases:
        cases(a.cases, os.path.join(a.out, "e30-stubborn-hang-case.png"))
    terminal(gate_lines(runs), "$ python3 tools/fleet/coord_bench.py run --seed N --minutes 20   (3 robots, faults + 46 "
             "false objects, Pi x50, e25 hang model)", os.path.join(a.out, "e30-gate-table-terminal.png"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
