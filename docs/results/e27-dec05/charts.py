#!/usr/bin/env python3
"""e27 charts (docs/build-reports/e27-one-margin-every-site.md): the margin per site and speed, its sensitivity to the
accepted risk, and (charts.py gates GATES.json) the gate results. Changelog: e27-charts-2026-12-05a first version."""
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))
sys.path.insert(0, os.path.join(REPO, "tools", "fleet"))
SHOTS = os.path.join(REPO, "docs", "screenshots", "2026-12-05")
BLUE, ORANGE, INK, INK2 = "#257de0", "#f47230", "#191919", "#666666"
SITE_C = {"home": BLUE, "school-conference": ORANGE}
SITE_W = {"home": "home (lights, a step)", "school-conference": "school (roof tags, a drop)"}


def style(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color("#bbbbbb")
    ax.tick_params(colors=INK2, labelsize=9)
    ax.grid(axis="y", color="#e6e6e6", lw=0.8)
    ax.set_axisbelow(True)


def margin_chart():
    import fall_margin as FMG
    d = FMG.derivation()
    fig, ax = plt.subplots(figsize=(7.6, 4.4), dpi=130)
    for site in ("home", "school-conference"):
        rows = [r for r in d["rows"] if r["site"] == site]
        v = [r["v"] for r in rows]
        ax.plot(v, [r["margin"] for r in rows], color=SITE_C[site], lw=2, marker="o", ms=6,
                label="%s, e27 (1 in 1,000)" % SITE_W[site])
        ax.plot(v, [r["old"] for r in rows], color=SITE_C[site], lw=2, ls="--", marker="s", ms=6, mfc="white",
                label="%s, before (e08 rule)" % SITE_W[site])
    style(ax)
    ax.set_xlabel("planned speed (cm/s)", color=INK2)
    ax.set_ylabel("cm from the robot's middle to the edge", color=INK2)
    ax.set_ylim(0, 22)
    ax.set_title("Edge margin where a move stops, by speed and site", color=INK, fontsize=11, loc="left")
    ax.legend(fontsize=8, frameon=False, loc="lower right")
    fig.text(0.01, 0.01, "Computed by fall_margin.py from measured errors: the camera's (4 Dec home night), the cross-track and "
             "stop overrun\n(5 Nov home run, 2,176 drives), and each site's tracking. Not a run.",
             fontsize=7, color=INK2)
    fig.tight_layout(rect=(0, 0.07, 1, 1))
    p = os.path.join(SHOTS, "e27-feature-chart-margin-by-speed-and-site.png")
    fig.savefig(p)
    return p


def sens_chart():
    import fall_margin as FMG
    import sites as SI
    risks = [0.03, 0.01, 0.003, 0.001, 0.0003, 0.0001, 0.00003, 0.00001]
    fig, ax = plt.subplots(figsize=(7.6, 4.2), dpi=130)
    for site in ("home", "school-conference"):
        tr = SI.load(site).get("tracking")
        ms = [FMG.margin_cm(p, 10.0, tr, True) for p in risks]
        ax.plot([1 / p for p in risks], ms, color=SITE_C[site], lw=2, marker="o", ms=6, label=SITE_W[site])
        old = FMG.old_margin_cm(10.0, tr, True)
        ax.axhline(old, color=SITE_C[site], lw=1.2, ls="--")
        ax.annotate("before e27: %.1f cm" % old, (1 / risks[0], old), textcoords="offset points", xytext=(2, -11),
                    fontsize=8, color=INK2)
    ax.axvline(1000, color="#999999", lw=1, ls=":")
    ax.annotate("Nick's 1 in 1,000", (1000, 3), textcoords="offset points", xytext=(4, 0), fontsize=8, color=INK2)
    ax.set_xscale("log")
    style(ax)
    ax.set_xlabel("accepted risk per edge move: 1 fall in N moves (N, log scale)", color=INK2)
    ax.set_ylabel("margin at 10 cm/s (cm)", color=INK2)
    ax.set_ylim(0, 24)
    ax.set_title("How the margin grows as the accepted risk falls", color=INK, fontsize=11, loc="left")
    ax.legend(fontsize=8, frameon=False, loc="lower right")
    fig.text(0.01, 0.01, "Computed by fall_margin.py from the same measured errors; 10 cm/s, a move that stops. "
             "Dashed: the margin before e27 at each site.", fontsize=7, color=INK2)
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    p = os.path.join(SHOTS, "e27-feature-chart-margin-sensitivity-to-risk.png")
    fig.savefig(p)
    return p


def gates_chart(path):
    g = json.load(open(path))
    rows = [r for r in g["rows"] if r["home"]["after"].get("pass") is not None]
    cases = [r["case"] for r in rows]
    fig, ax = plt.subplots(figsize=(8.2, 0.42 * len(cases) + 1.6), dpi=130)
    y = list(range(len(cases)))[::-1]
    off = {("home", "before"): 0.27, ("home", "after"): 0.09, ("school", "before"): -0.09, ("school", "after"): -0.27}
    for (site, tag), dy in off.items():
        xs = [100.0 * r[site][tag]["pass"] / max(1, r[site][tag]["n"]) if r[site][tag]["n"] else None for r in rows]
        # (a small vertical offset per series, so equal values do not hide each other)
        ax.scatter([x for x in xs if x is not None], [yy + dy for yy, x in zip(y, xs) if x is not None],
                   s=46, color=BLUE if site == "home" else ORANGE, marker="o" if tag == "after" else "s",
                   facecolors=(BLUE if site == "home" else ORANGE) if tag == "after" else "white", lw=1.6,
                   label="%s, %s" % (site, "e27" if tag == "after" else "before (main 3f31a52)"), zorder=3)
    ax.set_yticks(y)
    ax.set_yticklabels(cases, fontsize=9, color=INK)
    ax.set_xlim(-5, 105)
    style(ax)
    ax.grid(axis="x", color="#e6e6e6", lw=0.8)
    ax.set_xlabel("runs that met the case's pass mark (%)", color=INK2)
    ax.set_title("Free-roam gate cases, both sites, before and after e27", color=INK, fontsize=11, loc="left")
    ax.legend(fontsize=8, frameon=False, loc="upper center", bbox_to_anchor=(0.5, -0.12 - 0.3 / len(cases)), ncol=2)
    fig.text(0.01, 0.005, "Simulator (e25_cases.py, firmware 2026-12-04e25): home 122 x 122 cm, lights; school "
             "396 x 168 cm, roof tags, school23 camera losses.", fontsize=7, color=INK2)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    p = os.path.join(SHOTS, "e27-feature-chart-gates-both-sites.png")
    fig.savefig(p)
    return p


if __name__ == "__main__":
    if sys.argv[1:2] == ["gates"]:
        print(gates_chart(sys.argv[2]))
    else:
        print(margin_chart())
        print(sens_chart())
