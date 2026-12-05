#!/usr/bin/env python3
"""e25 acceptance: the table and the charts from the simulator case results (tools/fleet/e25_cases.py).

    python3 docs/results/e25-dec04/accept.py            # reads before/, after-fw1105d/, after-fwe25/ beside this file
Writes acceptance.md, cases_stages.png, cases_recover.png, stages_roam_before_after.png (when both roam runs exist) and
lighting_cases.png (from lighting_cases.json).

v1 2026-12-04: first version (e25).
v2 2026-12-04: the last column shows the poses SET onto another body (pose_set_wrong_n, e25_cases b) beside the samples.
"""
import json
import os
import statistics
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
CLS = ["driving", "turning", "self-rescue", "held", "idle", "fallen"]
COL = {"driving": "#257de0", "turning": "#f47230", "self-rescue": "#00b894", "held": "#f2a600", "idle": "#c9c9c9",
       "fallen": "#dc3c3d"}
LAB = {"driving": "driving", "turning": "turning on the spot (roaming)", "self-rescue": "self-rescue (ladder, search, "
       "tilt recovery)", "held": "held (lost, hung or in a full stop, standing)", "idle": "idle (standing between moves)",
       "fallen": "off the board"}
SETS = [("before", "before (66813d8), firmware 2026-11-05d"), ("after-fw1105d", "e25, firmware 2026-11-05d (home now)"),
        ("after-fwe25", "e25, firmware 2026-12-04e25 (after the flash)")]
GROUPS = [("tip nose-out", ["tip_nose_6.5", "tip_nose_9.5", "tip_nose_11.5"]),
          ("tip tail-out", ["tip_tail_6.5", "tip_tail_9.5", "tip_tail_11.5"]),
          ("tip corner-out", ["tip_corner_6.5", "tip_corner_9.5", "tip_corner_11.5"]),
          ("two touching lost robots", ["pair_touch"]), ("the 06:44 hand move", ["pair_hand"]),
          ("a robot carried", ["carried"]), ("a robot slid", ["slid"]), ("the no-room corner", ["corner_noroom"]),
          ("the slow Pi", ["slow_pi"]), ("a robot unseen for an hour", ["lost_long"])]


def load(d):
    out = {}
    p = os.path.join(HERE, d)
    if not os.path.isdir(p):
        return out
    for f in sorted(os.listdir(p)):
        if f.endswith(".json"):
            r = json.load(open(os.path.join(p, f)))
            out.setdefault(r["case"], []).append(r)
    return out


def med(v):
    v = [x for x in v if x is not None]
    return statistics.median(v) if v else None


def row(rs):
    """One table cell set for a list of runs."""
    if not rs:
        return None
    n = len(rs)
    st = {k: sum(r["stages_all"].get(k, 0.0) for r in rs) / n for k in CLS}
    rec = [r.get("recover_s") for r in rs]
    return dict(n=n, passed=sum(1 for r in rs if r["pass"]), st=st, falls=sum(r["falls"] for r in rs),
                hangs=sum(r["hangs"] for r in rs), contacts=sum(r["contacts"] for r in rs),
                amb=sum(r["ambiguity_s"] for r in rs) / n, rec=med(rec), rec_n=sum(1 for x in rec if x is not None),
                wrong=sum(r.get("wrong_body_n", 0) for r in rs), wset=sum(r.get("pose_set_wrong_n", 0) for r in rs),
                has_set=all("pose_set_wrong_n" in r for r in rs), cut=med([r.get("cut_pct") for r in rs]),
                hung_s=sum(r.get("hung_s", 0.0) for r in rs) / n)


def main():
    data = {k: load(k) for k, _ in SETS}
    L = ["# e25 acceptance: the simulator cases, before and after", "",
         "Source: `tools/fleet/e25_cases.py` on the home hard simulator (the measured home profile), the same simulator "
         "files for both codes. Each cell is all seeds of the cases in its row. Stages are the share of robot-time "
         "(all three robots), classed as in the 4 Dec stages chart. \\\"Recovered\\\" is the median time to the case's "
         "pass event (level again / named) over the seeds that got there, with how many did.", ""]
    L += ["| Case | Code | Pass | driving | self-rescue | held | idle | turning | falls | hangs (s hung, mean) | "
          "contacts | ambiguity (s, mean) | recovered (s, median; n) | poses SET onto another body; believed pose on another body (samples of 0.5 s) |",
          "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    summ = {}
    for title, cases in GROUPS:
        for key, lab in SETS:
            rs = [r for c in cases for r in data[key].get(c, [])]
            x = row(rs)
            if x is None:
                continue
            summ[(title, key)] = x
            extra = " (moves cut %.1f %%)" % x["cut"] if x["cut"] is not None else ""
            L.append("| %s | %s | **%d / %d**%s | %.0f %% | %.0f %% | %.0f %% | %.0f %% | %.0f %% | %d | %d (%.0f) | %d | "
                     "%.0f | %s | %s; %d |" % (
                         title, lab.split(",")[0] if key == "before" else lab.replace("e25, ", ""), x["passed"], x["n"],
                         extra, x["st"]["driving"], x["st"]["self-rescue"], x["st"]["held"], x["st"]["idle"],
                         x["st"]["turning"], x["falls"], x["hangs"], x["hung_s"], x["contacts"], x["amb"],
                         ("%.1f; %d of %d" % (x["rec"], x["rec_n"], x["n"])) if x["rec"] is not None else
                         ("never; 0 of %d" % x["n"] if any(c.startswith(("tip", "pair", "carried", "slid")) for c in
                                                            cases) else "-"), ("%d" % x["wset"]) if x["has_set"] else "not recorded",
                         x["wrong"]))
    tot = {}
    for key, lab in SETS:
        rs = [r for c in data[key] for r in data[key][c] if r["pass"] is not None]
        if rs:
            tot[key] = (sum(1 for r in rs if r["pass"]), len(rs))
    L += ["", "Totals: " + "; ".join("%s: %d of %d runs pass" % (lab, tot[k][0], tot[k][1]) for k, lab in SETS if k in
                                      tot) + "."]
    open(os.path.join(HERE, "acceptance.md"), "w").write("\n".join(L) + "\n")
    print("\n".join(L[4:]))

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    # 1. stages by case, before / after
    keys = [k for k, _ in SETS if any((t, k) in summ for t, _ in GROUPS)]
    fig, ax = plt.subplots(figsize=(11, 5.6))
    ys, labs = [], []
    y = 0.0
    for title, _ in GROUPS:
        for key in keys:
            x = summ.get((title, key))
            if x is None:
                continue
            left = 0.0
            for k in CLS:
                ax.barh(y, x["st"][k], left=left, color=COL[k], height=0.7, linewidth=0)
                left += x["st"][k]
            ax.text(101, y, "%d / %d pass" % (x["passed"], x["n"]), va="center", fontsize=7, color="#191919")
            ys.append(y)
            labs.append("%s  |  %s" % (title, {"before": "before", "after-fw1105d": "e25, old firmware",
                                               "after-fwe25": "e25, new firmware"}[key]))
            y += 0.85
        y += 0.5
    for k in CLS:
        ax.barh(-9, 0, color=COL[k], label=LAB[k])
    ax.set_yticks(ys, labs, fontsize=7)
    ax.set_ylim(y, -0.8)
    ax.set_xlim(0, 113)
    ax.set_xlabel("share of robot-time in the case's runs (%), all three robots", fontsize=8, color="#666666")
    ax.set_title("What the robots were doing in each simulator case, before (66813d8) and after (e25)", fontsize=10,
                 color="#191919")
    ax.legend(ncol=3, fontsize=7, loc="upper center", bbox_to_anchor=(0.45, -0.09), frameon=False)
    ax.tick_params(colors="#666666")
    [sp.set_visible(False) for sp in ax.spines.values()]
    fig.text(0.01, 0.005, "Measured: tools/fleet/e25_cases.py on the home hard simulator, all seeds of each case; "
             "classes as docs/results/home-2026-12-04/stages_chart.py. Simulator, not robots.", fontsize=6.5,
             color="#666666")
    fig.subplots_adjust(left=0.27, right=0.985, top=0.94, bottom=0.17)
    fig.savefig(os.path.join(HERE, "cases_stages.png"), dpi=120)
    plt.close(fig)
    # 2. time to recover, by case and seed
    rc = [("tip nose-out", ["tip_nose_6.5", "tip_nose_9.5", "tip_nose_11.5"]),
          ("tip tail-out", ["tip_tail_6.5", "tip_tail_9.5", "tip_tail_11.5"]),
          ("tip corner-out", ["tip_corner_6.5", "tip_corner_9.5", "tip_corner_11.5"]),
          ("touching pair", ["pair_touch"]), ("hand move", ["pair_hand"]), ("carried", ["carried"]), ("slid", ["slid"])]
    fig, ax = plt.subplots(figsize=(11, 4.6))
    mk = {"before": ("#dc3c3d", "x", "before (66813d8)"), "after-fw1105d": ("#257de0", "o", "e25, firmware 2026-11-05d"),
          "after-fwe25": ("#00b894", "^", "e25, firmware 2026-12-04e25")}
    CEIL = 200.0
    for i, (title, cases) in enumerate(rc):
        for j, key in enumerate(keys):
            rs = [r for c in cases for r in data[key].get(c, [])]
            for q, r in enumerate(rs):
                v = r.get("recover_s")
                xx = i + (j - 1) * 0.22 + ((q % 7) - 3) * 0.012
                ax.plot(xx, CEIL if v is None else max(0.5, v), mk[key][1], color=mk[key][0], ms=5, mew=1.2,
                        alpha=0.85, fillstyle="none" if v is None else "full")
    for key in keys:
        ax.plot([], [], mk[key][1], color=mk[key][0], label=mk[key][2])
    ax.axhline(CEIL, color="#999999", lw=0.8, ls=":")
    ax.text(len(rc) - 0.45, CEIL * 1.08, "never, in the run", fontsize=7, color="#666666", ha="right")
    ax.axhline(20, color="#191919", lw=0.7, ls="--")
    ax.text(-0.45, 21.5, "pass mark, tip cases: 20 s", fontsize=7, color="#666666")
    ax.axhline(120, color="#191919", lw=0.7, ls="-.")
    ax.text(len(rc) - 0.45, 128, "pass mark, identity cases: 120 s", fontsize=7, color="#666666", ha="right")
    ax.set_yscale("log")
    ax.set_ylim(0.4, CEIL * 1.5)
    ax.set_xticks(range(len(rc)), [t for t, _ in rc], fontsize=8)
    ax.set_ylabel("time to recover (s): level again, or named", fontsize=8, color="#666666")
    ax.set_title("Time to recover in each simulator run: one mark a run", fontsize=10, color="#191919")
    ax.legend(ncol=3, fontsize=7.5, loc="upper center", bbox_to_anchor=(0.5, -0.1), frameon=False)
    ax.grid(axis="y", color="#e6e6e6", lw=0.6)
    ax.tick_params(colors="#666666")
    [sp.set_visible(False) for sp in ax.spines.values()]
    fig.text(0.01, 0.005, "Measured: tools/fleet/e25_cases.py (home hard simulator), every seed; the simulator's truth "
             "(a robot level again; a robot not lost with its own pose within 6 cm of where it is). Simulator, not "
             "robots.", fontsize=6.5, color="#666666")
    fig.subplots_adjust(left=0.07, right=0.985, top=0.93, bottom=0.17)
    fig.savefig(os.path.join(HERE, "cases_recover.png"), dpi=120)
    plt.close(fig)
    # 3. the 4 h stand-in, before / after
    ro = {"before": (data["before"].get("roam") or [None])[0]}
    hb = ro["before"]["hours"] if ro["before"] else None     # the after roam of the same length as the before one
    ro["after-fw1105d"] = next((r for r in data["after-fw1105d"].get("roam", []) if hb and abs(r["hours"] - hb) < 0.01),
                               None)
    if all(ro.values()):
        fig, axs = plt.subplots(2, 1, figsize=(11, 5.2), sharex=True, gridspec_kw={"hspace": 0.45})
        for a, (k, t) in zip(axs, (("before", "Before (66813d8)"), ("after-fw1105d", "After (e25)"))):
            r = ro[k]
            names = list(r["segs"].keys())
            for i, n in enumerate(names):
                for s0, s1, c in r["segs"][n]:
                    a.barh(i, (s1 - s0) / 60.0, left=s0 / 60.0, color=COL[c], height=0.62, linewidth=0)
            a.set_yticks(range(len(names)), names)
            a.set_ylim(len(names) - 0.4, -0.6)
            a.set_xlim(0, r["hours"] * 60.0)
            a.set_title("%s: driving %s %%, self-rescue %s %%, held %s %%, idle %s %% of robot-time; falls %d, hangs %d, "
                        "contacts %d" % (t, r["stages_all"]["driving"], r["stages_all"]["self-rescue"],
                                         r["stages_all"]["held"], r["stages_all"]["idle"], r["falls"], r["hangs"],
                                         r["contacts"]), fontsize=8.5, color="#191919", loc="left")
            a.tick_params(labelsize=8.5, colors="#666666")
            [sp.set_visible(False) for sp in a.spines.values()]
        for k in CLS:
            axs[1].barh(-5, 0, color=COL[k], label=LAB[k])
        axs[1].set_xlabel("minutes of the simulated free roam (%.0f h, three robots, firmware 2026-11-05d, seed 1)" %
                          ro["before"]["hours"], fontsize=8, color="#666666")
        axs[1].legend(ncol=3, fontsize=7.5, loc="upper center", bbox_to_anchor=(0.5, -0.32), frameon=False)
        fig.suptitle("What each robot was doing: the simulated home free roam, before and after e25", fontsize=10,
                     color="#191919")
        fig.text(0.01, 0.005, "Measured: tools/fleet/e25_cases.py roam (home hard simulator, the measured home "
                 "profile); classes as the 4 Dec chart (stages_chart.py). A simulator stand-in, not the board.",
                 fontsize=6.5, color="#666666")
        fig.subplots_adjust(left=0.07, right=0.985, top=0.88, bottom=0.2)
        fig.savefig(os.path.join(HERE, "stages_roam_before_after.png"), dpi=120)
        plt.close(fig)
    # 4. lighting cases
    lj = os.path.join(HERE, "lighting_cases.json")
    if os.path.exists(lj):
        J = json.load(open(lj))
        names = ["Left", "Center", "Right"]
        cases = []
        for r in J["rows"]:
            if r["case"] not in cases:
                cases.append(r["case"])
        fig, ax = plt.subplots(figsize=(10, 4.2))
        for i, c in enumerate(cases):
            for r in J["rows"]:
                if r["case"] != c:
                    continue
                for q, n in enumerate(names):
                    ax.plot(i + (0.14 if r["adapt"] else -0.14) + (q - 1) * 0.045, r["seen_pct"][n],
                            "o" if r["adapt"] else "x", color="#257de0" if r["adapt"] else "#dc3c3d", ms=6, mew=1.4)
        ax.plot([], [], "x", color="#dc3c3d", label="the tracker before e25 (one mark a robot)")
        ax.plot([], [], "o", color="#257de0", label="the room's light re-learned (e25)")
        ax.axhline(J["pass_seen_pct"], color="#191919", lw=0.7, ls="--")
        ax.text(len(cases) - 0.5, J["pass_seen_pct"] - 5, "pass mark: followed in %.0f %% of the pictures" %
                J["pass_seen_pct"], fontsize=7, color="#666666", ha="right")
        ax.set_xticks(range(len(cases)), [{"flat": "no change", "drift_global": "whole room slowly\n2.5 x brighter",
                                           "jump_global": "whole room 2 x brighter\nat once, and back",
                                           "drift_patch": "a patch slowly\n1.67 x brighter",
                                           "jump_patch": "a patch 1.67 x brighter\nat once, and gone"}.get(c, c)
                                          for c in cases], fontsize=8)
        ax.set_ylim(0, 105)
        ax.set_ylabel("pictures in which the robot was followed (%)", fontsize=8, color="#666666")
        ax.set_title("Camera tracking through changes of the room's light: rendered pictures, three robots driving",
                     fontsize=10, color="#191919")
        ax.legend(ncol=2, fontsize=7.5, loc="upper center", bbox_to_anchor=(0.5, -0.2), frameon=False)
        ax.grid(axis="y", color="#e6e6e6", lw=0.6)
        ax.tick_params(colors="#666666")
        [sp.set_visible(False) for sp in ax.spines.values()]
        fig.text(0.01, 0.005, "Measured: tools/fleet/lighting_cases.py (the E02 simulator's overhead camera, 40 s at 15 "
                 "pictures a second, the overhead motion tracker). Rendered pictures, not the home camera.",
                 fontsize=6.5, color="#666666")
        fig.subplots_adjust(left=0.08, right=0.985, top=0.92, bottom=0.26)
        fig.savefig(os.path.join(HERE, "lighting_cases.png"), dpi=120)
        plt.close(fig)
    return 0


if __name__ == "__main__":
    sys.exit(main())
