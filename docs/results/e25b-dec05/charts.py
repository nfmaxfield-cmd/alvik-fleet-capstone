#!/usr/bin/env python3
"""e25b charts and tables from the simulator case JSONs (e25_cases.py). Usage: charts.py <out3 folder> <charts folder>
Changelog: e25b-charts-2026-12-05a first version."""
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt   # noqa: E402

VERSION = "e25b-charts-2026-12-05a"
OUT, DST = sys.argv[1], sys.argv[2]
BEFORE, AFTER = "#f47230", "#257de0"     # e25 (before), e25b (after): categorical slots 2 and 1
FW = (("2026-11-05d", "firmware 2026-11-05d (home now)"), ("2026-12-04e25", "firmware 2026-12-04e25 (after the flash)"))


def load(d):
    rows = {}
    if not os.path.isdir(d):
        return rows
    for f in sorted(os.listdir(d)):
        if f.endswith(".json"):
            r = json.load(open(os.path.join(d, f)))
            rows[(r["case"], r["seed"])] = r
    return rows


def style(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.grid(axis="y", color="#e6e6e6", lw=0.8)
    ax.set_axisbelow(True)


def dots(ax, xs, ys, col, lab, dx):
    ax.scatter([x + dx for x in xs], ys, s=46, color=col, edgecolor="white", linewidth=1.5, label=lab, zorder=3)


def chart_carry():
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.2), sharey=True)
    for ax, (fw, fwname) in zip(axs, FW):
        for tag, col, lab, dx in (("before", BEFORE, "e25 (before)", -0.12), ("after", AFTER, "e25b (after)", 0.12)):
            R = load(os.path.join(OUT, "A", "%s-%s" % (tag, fw)))
            xs = sorted(s for (c, s) in R)
            dots(ax, xs, [R[("carry_edge", s)].get("longest_hang_s", 0.0) for s in xs], col, lab, dx)
        ax.axhline(20, color="#9c9c9c", ls="--", lw=1)
        ax.text(4.45, 21, "pass mark 20 s", ha="right", va="bottom", fontsize=8, color="#6b6b6b")
        ax.set_title(fwname, fontsize=10)
        ax.set_xlabel("seed")
        ax.set_xticks([1, 2, 3, 4])
        style(ax)
    axs[0].set_ylabel("longest hang of the carried robot (s)")
    axs[0].legend(frameon=False, fontsize=9, loc="upper right")
    fig.suptitle("A robot carried and put down 12 cm from the edge, facing it: its longest hang\n"
                 "(simulator case carry_edge, 6 simulated minutes per run; docs/results/e25b-dec05)", fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(DST, "carry_edge_longest_hang.png"), dpi=110)


def chart_pairhand():
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.2), sharey=True)
    for ax, (fw, fwname) in zip(axs, FW):
        for tag, col, lab, dx in (("before", BEFORE, "e25 (before)", -0.12), ("after", AFTER, "e25b (after)", 0.12)):
            R = load(os.path.join(OUT, "B", "%s-%s" % (tag, fw)))
            xs = sorted(s for (c, s) in R)
            dots(ax, xs, [R[("pair_hand", s)]["pose_set_wrong_n"] for s in xs], col, lab, dx)
        ax.set_title(fwname, fontsize=10)
        ax.set_xlabel("seed")
        ax.set_xticks(range(1, 9))
        style(ax)
    axs[0].set_ylabel("pose sets onto another robot's true body")
    axs[0].legend(frameon=False, fontsize=9, loc="upper left")
    fig.suptitle("The 06:44 hand move: pose sets the Pi sent onto another robot's body, checked against the truth\n"
                 "(simulator case pair_hand, hand moves without a turn as the audit ran them; docs/results/e25b-dec05)",
                 fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(DST, "pair_hand_wrong_pose_sets.png"), dpi=110)


def table():
    lines = []
    for grp, cases in (("A", ["carry_edge"]), ("B", ["pair_hand"]), ("B2", ["pair_hand"]), ("C", None), ("D", None),
                       ("E", None), ("F", None)):
        base = os.path.join(OUT, grp)
        if not os.path.isdir(base):
            continue
        for sub in sorted(os.listdir(base)):
            R = load(os.path.join(base, sub))
            by = {}
            for (c, s), r in R.items():
                by.setdefault(c, []).append(r)
            for c, rs in sorted(by.items()):
                lines.append("| %s | %s | %s | %d / %d | %s | %d | %d | %d | %d | %s |" % (
                    grp, sub, c, sum(1 for r in rs if r["pass"]), len(rs),
                    ", ".join(str(r["recover_s"]) for r in sorted(rs, key=lambda r: r["seed"])),
                    sum(r["falls"] for r in rs), sum(r["hangs"] for r in rs), sum(r["contacts"] for r in rs),
                    sum(r["pose_set_wrong_n"] for r in rs),
                    ", ".join(str(r["counts"].get("tilt_low_end", 0)) for r in sorted(rs, key=lambda r: r["seed"]))))
    hdr = ("| Group | Code and firmware | Case | Pass | Recovered / named after (s), per seed | Falls | Hangs | Contacts | "
           "Pose sets onto another body | Low-end drives per seed |\n|---|---|---|---|---|---|---|---|---|---|")
    open(os.path.join(DST, "acceptance.md"), "w").write(hdr + "\n" + "\n".join(lines) + "\n")
    print(hdr)
    print("\n".join(lines))


if __name__ == "__main__":
    os.makedirs(DST, exist_ok=True)
    table()
    chart_carry()
    chart_pairhand()
