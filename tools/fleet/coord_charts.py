#!/usr/bin/env python3
"""Coord analysis (10 Dec): the comparison table and charts from coord_bench.py's JSON results. Simulator results only.

    python3 tools/fleet/coord_charts.py DIR [--png-dir docs/screenshots/2026-12-10] [--md table.md]

DIR holds A_<strategy>_f<0|1>_s<seed>.json (A: false camera objects on, f0 = before (kept out), f1 = MIRLT_FLOW_FIXES=1
with MIRLT_STALE_DOUBT=odo and the objects ignored), B_<strategy>_f0_s<seed>.json (B: no false objects, before),
C_train_i<inset>_s<seed>.json (the margin sweep, fixes on), D_* (fixes on, MIRLT_LATE_FIX=0), E_<strategy>_h<keep|log|
check>_s<seed>.json (46 phantoms + 4 real objects, fixes on, the three object handlings) and F_<strategy>_hcheck_* (the
phantom check with phantoms only).

Version / changelog:
  coord-charts-2026-12-10a  first version (coord analysis).
"""
import argparse
import glob
import json
import os
import re
import statistics as st
import sys

VERSION = "coord-charts-2026-12-10a"
STRATS = ("menu", "spread", "train", "lanes", "pvd")
NAMES = {"menu": "menu (now)", "spread": "spread", "train": "train (shared loop)", "lanes": "lanes", "pvd": "pvd"}
COND = {"B_f0": "before, no false objects", "A_f0": "before, false objects", "A_f1": "fixes on",
        "D_f1": "fixes on, no late-fix slowing", "C_i16": "fixes on, loop 16 cm in", "C_i20": "fixes on, loop 20 cm in",
        "C_i28": "fixes on, loop 28 cm in", "C_i32": "fixes on, loop 32 cm in",
        "E_hkeep": "objects kept out (before e29c)", "E_hlog": "objects logged (e29c)",
        "E_hcheck": "objects checked (phantom check)", "F_hcheck": "fixes on, phantoms checked (no real objects)"}
COLORS = ("#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2")
FAULTS = ("slip", "cam_loss", "bump", "hand", "restart")
SRC = "simulator: coord_bench.py (hard simulator, measured realism, Pi pass x50, firmware e29), 3 robots, 20 min"


def load(d):
    runs = []
    for p in sorted(glob.glob(os.path.join(d, "*.json"))):
        m = re.match(r"([ABCDEF])_(\w+?)_(f\d|i\d+|h[a-z]+)_s(\d+)\.json", os.path.basename(p))
        if not m:
            continue
        with open(p) as f:
            r = json.load(f)
        r["_set"], r["_strat"], r["_cond"], r["_seed"] = m.group(1), m.group(2), m.group(3), int(m.group(4))
        runs.append(r)
    return runs


def mean(xs):
    xs = [x for x in xs if x is not None]
    return round(st.mean(xs), 1) if xs else None


def table(runs):
    rows = []
    for key in ("B_f0", "A_f0", "A_f1", "F_hcheck", "D_f1", "C_i20"):
        s_, c_ = key.split("_")
        for strat in STRATS:
            rs = [r for r in runs if r["_set"] == s_ and r["_cond"] == c_ and r["_strat"] == strat]
            if not rs:
                continue
            rj = [q for r in rs for q in r["rejoin"]]
            rjs = [q["rejoin_s"] for q in rj if q["rejoin_s"] is not None and not q["hands"]]
            rows.append(dict(cond=key, strat=strat, n=len(rs),
                             moving=mean(r["moving_pct"] for r in rs),
                             moving_lo=min(r["moving_pct"] for r in rs), moving_hi=max(r["moving_pct"] for r in rs),
                             at_speed=mean(r["at_speed_pct"] for r in rs),
                             longest=mean(r["longest_s"] for r in rs),
                             longest_min=mean(r["longest_min_robot_s"] for r in rs),
                             stops=mean(r["my_stops_per_robot_h"] for r in rs),
                             hard=mean(r["hard_stops"] for r in rs), falls=sum(r["falls"] for r in rs),
                             contacts=sum(r["contacts"] for r in rs),
                             edge_min=min(r["edge_min_body_cm"] for r in rs),
                             edge_p1=mean(r["edge_body_p1"] for r in rs),
                             pass_med=round(st.mean(r["pass_med_s"] for r in rs), 2),
                             pass_p95=round(st.mean(r["pass_p95_s"] for r in rs), 2),
                             rejoin_med=(round(st.median(rjs), 1) if rjs else None),
                             rejoin_max=(round(max(rjs), 1) if rjs else None),
                             hands=sum(1 for q in rj if q["hands"]), faults=len(rj),
                             on_route=mean(r.get("on_route_pct") for r in rs),
                             route_share=mean(100.0 * r["coord_pieces"] / max(1, r["pieces"]) for r in rs)
                             if strat != "menu" else None))
    return rows


def md(rows):
    h = ("| condition | strategy | driving % (range) | at >=80 % of allowed speed % | longest stretch s (mean of runs; "
         "worst robot) | stops / robot-h | hard stops / run | falls | contacts | body-edge min cm | pass median / 95 % s "
         "| rejoin median s (worst) | needed hands | strategy's own pieces % |")
    out = [h, "|" + "---|" * 14]
    for r in rows:
        out.append("| %s | %s | **%s** (%s-%s) | %s | %s; %s | %s | %s | %s | %s | %s | %s / %s | %s (%s) | %d of %d | %s |" % (
            COND[r["cond"]], NAMES[r["strat"]], r["moving"], r["moving_lo"], r["moving_hi"], r["at_speed"], r["longest"],
            r["longest_min"], r["stops"], r["hard"], r["falls"], r["contacts"], r["edge_min"], r["pass_med"],
            r["pass_p95"], r["rejoin_med"], r["rejoin_max"], r["hands"], r["faults"],
            "-" if r["route_share"] is None else r["route_share"]))
    return "\n".join(out)


def sweep(runs):
    out = []
    for r in runs:
        if r["_set"] == "C" or (r["_set"] == "A" and r["_cond"] == "f1" and r["_strat"] == "train"):
            ins = int(r["_cond"][1:]) if r["_set"] == "C" else 24
            out.append(dict(inset=ins, seed=r["_seed"], moving=r["moving_pct"], falls=r["falls"],
                            edge_min=r["edge_min_body_cm"], edge_p1=r["edge_body_p1"], on_route=r.get("on_route_pct"),
                            route_share=100.0 * r["coord_pieces"] / max(1, r["pieces"]), hangs=r.get("hangs", 0),
                            at_speed=r["at_speed_pct"]))
    return sorted(out, key=lambda q: (q["inset"], q["seed"]))


def _plt():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False,
                         "axes.edgecolor": "#999999", "axes.labelcolor": "#191919", "xtick.color": "#666666",
                         "ytick.color": "#666666", "axes.grid": True, "grid.color": "#e6e6e6", "grid.linewidth": 0.6})
    return plt


def chart_driving(runs, png):
    """Each run's share of robot-time driving, per strategy, for the three conditions (dots = seeds, line = mean)."""
    plt = _plt()
    fig, ax = plt.subplots(figsize=(7.6, 3.9), dpi=130)
    keys = ("B_f0", "A_f0", "A_f1", "D_f1")
    w = 0.2
    for j, key in enumerate(keys):
        s_, c_ = key.split("_")
        for i, strat in enumerate(STRATS):
            vs = [r["moving_pct"] for r in runs if r["_set"] == s_ and r["_cond"] == c_ and r["_strat"] == strat]
            if not vs:
                continue
            x = i + (j - 1.5) * w
            ax.scatter([x] * len(vs), vs, s=22, color=COLORS[j], zorder=3, edgecolor="white", linewidth=0.8,
                       label=COND[key] if i == 0 else None)
            ax.plot([x - 0.1, x + 0.1], [st.mean(vs)] * 2, color=COLORS[j], linewidth=2.2, zorder=4)
    ax.axhline(60, color="#666666", linestyle="--", linewidth=0.9)
    ax.text(4.45, 61, "60 % target", ha="right", va="bottom", fontsize=8, color="#666666")
    ax.set_xticks(range(len(STRATS)))
    ax.set_xticklabels([NAMES[s] for s in STRATS])
    ax.set_ylabel("robot-time driving (%)")
    ax.set_ylim(0, 100)
    ax.set_title("Share of robot-time driving (body > 0.3 cm/s), by strategy and condition", fontsize=10, loc="left")
    ax.legend(frameon=False, fontsize=7.5, loc="upper left", ncol=2)
    fig.text(0.01, 0.01, "Source: " + SRC + "; dot = one seed, bar = mean.", fontsize=7, color="#666666")
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    fig.savefig(png)
    plt.close(fig)


def chart_stops(runs, png):
    """Stops per robot-hour against the longest unbroken drive, every run, fixes on vs before (false objects on)."""
    plt = _plt()
    fig, axs = plt.subplots(1, 2, figsize=(7.6, 3.5), dpi=130, sharey=True)
    for ax, (key, ttl) in zip(axs, (("A_f0", "before (false objects on)"), ("A_f1", "fixes on"))):
        s_, c_ = key.split("_")
        for i, strat in enumerate(STRATS):
            rs = [r for r in runs if r["_set"] == s_ and r["_cond"] == c_ and r["_strat"] == strat]
            ax.scatter([r["my_stops_per_robot_h"] for r in rs], [r["longest_s"] for r in rs], s=30, color=COLORS[i],
                       edgecolor="white", linewidth=0.8, label=NAMES[strat], zorder=3)
        ax.set_title(ttl, fontsize=9, loc="left")
        ax.set_xlabel("stops per robot-hour (still >= 0.25 s)")
    axs[0].set_ylabel("longest unbroken drive in the run (s)")
    axs[1].legend(frameon=False, fontsize=7, loc="upper left", bbox_to_anchor=(1.0, 1.0))
    fig.suptitle("Stops against the longest unbroken drive, every run", fontsize=10, x=0.01, ha="left")
    fig.text(0.01, 0.01, "Source: " + SRC + "; each dot is one 20-min run.", fontsize=7, color="#666666")
    fig.tight_layout(rect=(0, 0.04, 1, 0.95))
    fig.savefig(png)
    plt.close(fig)


def chart_rejoin(runs, png):
    """Rejoin time after each injected fault, per strategy, fixes on (dots = seeds; X = needed a hand)."""
    plt = _plt()
    fig, ax = plt.subplots(figsize=(7.6, 3.6), dpi=130)
    w = 0.15
    for i, strat in enumerate(STRATS):
        rs = [r for r in runs if r["_set"] == "A" and r["_cond"] == "f1" and r["_strat"] == strat]
        for j, fk in enumerate(FAULTS):
            x = j + (i - 2) * w
            for r in rs:
                for q in r["rejoin"]:
                    if q["fault"] != fk:
                        continue
                    if q["hands"]:
                        ax.scatter([x], [130], marker="x", s=30, color=COLORS[i], zorder=3)
                    else:
                        ax.scatter([x], [q["rejoin_s"]], s=20, color=COLORS[i], edgecolor="white", linewidth=0.6,
                                   zorder=3, label=NAMES[strat] if (j == 0 and r is rs[0]) else None)
    ax.axhline(120, color="#666666", linestyle="--", linewidth=0.8)
    ax.text(4.6, 121, "2 min: would need a hand (x above)", ha="right", va="bottom", fontsize=7.5, color="#666666")
    ax.set_xticks(range(len(FAULTS)))
    ax.set_xticklabels(["wheel slip 4 s", "camera loss 20 s", "bump 8 cm", "hand move + 90 deg", "restart 10 s"])
    ax.set_ylabel("seconds to drive 80 % of a 5 s window")
    ax.set_ylim(-3, 150)
    ax.set_title("Time to get going again after each injected fault (fixes on)", fontsize=10, loc="left")
    ax.legend(frameon=False, fontsize=7.5, loc="upper left", ncol=5, bbox_to_anchor=(0, 1.0))
    fig.text(0.01, 0.01, "Source: " + SRC + "; one fault of each kind per run, 3 seeds.", fontsize=7, color="#666666")
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    fig.savefig(png)
    plt.close(fig)


def chart_sweep(sw, png):
    """The train loop's inset from the edges against driving share, nearest body-to-edge approach and falls."""
    plt = _plt()
    fig, axs = plt.subplots(1, 3, figsize=(7.6, 3.2), dpi=130)
    ins = sorted(set(q["inset"] for q in sw))
    for ax, key, lab in ((axs[0], "moving", "robot-time driving (%)"), (axs[1], "edge_min", "closest body corner to an edge (cm)"),
                         (axs[2], "route_share", "pieces from the loop (%)")):
        for q in sw:
            ax.scatter([q["inset"]], [q[key]], s=18, color=COLORS[0], edgecolor="white", linewidth=0.6, zorder=3)
        ax.plot(ins, [st.mean(q[key] for q in sw if q["inset"] == i) for i in ins], color=COLORS[0], linewidth=1.8)
        for q in sw:
            if q["falls"]:
                ax.scatter([q["inset"]], [q[key]], s=60, facecolor="none", edgecolor=COLORS[1], linewidth=1.4, zorder=4)
        ax.set_xlabel("loop inset from the edges (cm)")
        ax.set_title(lab, fontsize=8.5, loc="left")
        ax.set_xticks(ins)
    axs[1].axhline(0, color="#666666", linewidth=0.8)
    fig.suptitle("Train loop: how far in to drive (orange ring = a run with a fall)", fontsize=10, x=0.01, ha="left")
    fig.text(0.01, 0.01, "Source: coord_bench.py simulator (x50 Pi, firmware e29), train, fixes on, 3 seeds x 20 min per inset; line = mean.", fontsize=7,
             color="#666666")
    fig.tight_layout(rect=(0, 0.05, 1, 0.93))
    fig.savefig(png)
    plt.close(fig)


def chart_timeline(runs, png, picks=(("A", "f0", "menu"), ("A", "f1", "menu"), ("A", "f1", "train"), ("A", "f1", "spread"))):
    """Share of the three robots' time driving in each 30 s, seed 1, for a few strategy / condition pairs."""
    plt = _plt()
    fig, ax = plt.subplots(figsize=(7.6, 3.9), dpi=130)
    for i, (s_, c_, strat) in enumerate(picks):
        r = next((r for r in runs if r["_set"] == s_ and r["_cond"] == c_ and r["_strat"] == strat and r["_seed"] == 1),
                 None)
        if r is None or "moving_rle" not in r:
            continue
        per = 600                                  # 30 s of 0.05 s samples
        tot = None
        for n, rl in r["moving_rle"].items():
            flags = []
            for v, k in rl:
                flags.extend([v] * k)
            b = [sum(flags[j:j + per]) / per for j in range(0, len(flags) - per + 1, per)]
            tot = b if tot is None else [a + c for a, c in zip(tot, b)]
        n_ = len(r["moving_rle"])
        xs = [0.5 * (j + 1) for j in range(len(tot))]
        ax.plot(xs, [100.0 * v / n_ for v in tot], color=COLORS[i], linewidth=1.8,
                label="%s, %s" % (NAMES[strat], COND[s_ + "_" + c_]))
    ax.set_ylim(0, 100)
    ax.set_xlabel("simulated minutes")
    ax.set_ylabel("robot-time driving (%)")
    ax.set_title("Share of robot-time driving in each 30 s (seed 1)", fontsize=10, loc="left")
    ax.legend(frameon=False, fontsize=7.5, loc="upper center", ncol=2, bbox_to_anchor=(0.5, -0.2))
    fig.text(0.01, 0.01, "Source: " + SRC + "; faults injected at 5, 8, 11, 14 and 17 min.", fontsize=7,
             color="#666666")
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    fig.savefig(png)
    plt.close(fig)


def chart_routes(png):
    """The routes the prototypes drive, on the 4 ft board."""
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import coord as CO
    plt = _plt()
    B = (0.0, 0.0, 122.24, 121.92)
    fig, axs = plt.subplots(1, 3, figsize=(7.6, 2.9), dpi=130)
    for ax, strat in zip(axs, ("train", "lanes", "pvd")):
        rs = CO.routes_for(strat, B, ["Left", "Right", "Center"])
        seen = []
        for i, (n, r) in enumerate(rs.items()):
            if any(r is q for q in seen):
                continue
            seen.append(r)
            ax.plot(list(r.x) + [r.x[0]], list(r.y) + [r.y[0]], color=COLORS[i], linewidth=1.8,
                    label=n if strat != "train" else "all three")
            j = len(r.x) // 8
            ax.annotate("", xy=(r.x[j + 3], r.y[j + 3]), xytext=(r.x[j], r.y[j]),
                        arrowprops=dict(arrowstyle="->", color=COLORS[i], lw=1.4))
        ax.add_patch(plt.Rectangle((0, 0), B[2], B[3], fill=False, edgecolor="#191919", linewidth=1.2))
        ax.set_xlim(-5, 127)
        ax.set_ylim(-5, 127)
        ax.set_aspect("equal")
        ax.set_xticks([0, 61, 122])
        ax.set_yticks([0, 61, 122])
        ax.set_title(NAMES[strat], fontsize=9, loc="left")
        ax.legend(frameon=False, fontsize=6.5, loc="center")
    fig.suptitle("Routes the route prototypes drive on the 122 x 122 cm board (cm)", fontsize=10, x=0.01, ha="left")
    fig.text(0.01, 0.01, "Source: tools/fleet/coord.py geometry (train inset 20 cm, lanes r 13 cm, pvd ellipses 38 x 22 "
             "cm turned 60 deg).", fontsize=7, color="#666666")
    fig.tight_layout(rect=(0, 0.08, 1, 0.92))
    fig.savefig(png)
    plt.close(fig)


def phantom_table(runs):
    """The phantom check runs (E): per strategy and object handling."""
    out = ["| strategy | camera objects | driving % (range) | bumps into real objects / run | real objects found "
           "(of 4 a run) | phantoms dismissed / reported | false confirms (beside a real object) | false dismissals | "
           "time to resolve, median s | still open at the end |", "|" + "---|" * 10]
    for strat in STRATS:
        for h in ("keep", "log", "check"):
            rs = [r for r in runs if r["_set"] == "E" and r["_strat"] == strat and r["_cond"] == "h" + h]
            if not rs:
                continue
            ph = [r["phantom"] for r in rs if r.get("phantom")]
            if ph:
                bt = lambda k, f: sum(p["by_truth"][k][f] for p in ph)
                found = "%d of %d" % (bt("tall", "confirmed") + bt("low", "confirmed"), bt("tall", "n") + bt("low", "n"))
                dism = "%d of %d" % (bt("phantom", "phantom"), bt("phantom", "n"))
                fc = "%d (%d)" % (sum(p["false_confirms"] for p in ph), sum(p["false_confirm_near_real"] for p in ph))
                fd = str(sum(p["false_dismissals"] for p in ph))
                rv = [p["resolve_med_s"] for p in ph if p["resolve_med_s"] is not None]
                res = str(round(st.median(rv), 1)) if rv else "-"
                op = str(sum(p["open"] for p in ph))
            else:
                found = "all kept out" if h == "keep" else "none (not kept out)"
                dism, fc, fd, res, op = ("0 (all kept out)" if h == "keep" else "-"), "-", "-", "-", "-"
            out.append("| %s | %s | **%s** (%s-%s) | %s | %s | %s | %s | %s | %s | %s |" % (
                NAMES[strat], COND["E_h" + h], mean(r["moving_pct"] for r in rs), min(r["moving_pct"] for r in rs),
                max(r["moving_pct"] for r in rs), mean(r["object_contacts"] for r in rs), found, dism, fc, fd, res, op))
    return "\n".join(out)


def chart_phantom(runs, png):
    """Driving share and bumps into real objects for the three ways of handling the camera's objects."""
    plt = _plt()
    fig, axs = plt.subplots(1, 2, figsize=(7.6, 3.4), dpi=130)
    hs = ("keep", "log", "check")
    for ax, key, lab in ((axs[0], "moving_pct", "robot-time driving (%)"),
                         (axs[1], "object_contacts", "bumps into the 4 real objects per run")):
        for i, strat in enumerate(STRATS):
            for j, h in enumerate(hs):
                vs = [r[key] for r in runs if r["_set"] == "E" and r["_strat"] == strat and r["_cond"] == "h" + h]
                if not vs:
                    continue
                x = j + (i - 1) * 0.12
                ax.scatter([x] * len(vs), vs, s=20, color=COLORS[i], edgecolor="white", linewidth=0.6, zorder=3,
                           label=NAMES[strat] if j == 0 else None)
                ax.plot([x - 0.05, x + 0.05], [st.mean(vs)] * 2, color=COLORS[i], linewidth=2)
        ax.set_xticks(range(3))
        ax.set_xticklabels(["kept out\n(before e29c)", "logged\n(e29c)", "checked\n(phantom check)"])
        ax.set_title(lab, fontsize=9, loc="left")
    axs[0].set_ylim(0, 80)
    axs[0].legend(frameon=False, fontsize=7.5, loc="upper left")
    fig.suptitle("Camera objects: 46 phantoms + 2 tall + 2 low real objects a run", fontsize=10, x=0.01, ha="left")
    fig.text(0.01, 0.01, "Source: " + SRC + ", fixes on; dot = one seed, bar = mean.", fontsize=7, color="#666666")
    fig.tight_layout(rect=(0, 0.05, 1, 0.93))
    fig.savefig(png)
    plt.close(fig)


def chart_table_png(text, png):
    plt = _plt()
    lines = text.split("\n")
    fig = plt.figure(figsize=(10.5, 0.135 * len(lines) + 0.3), dpi=120)
    fig.patch.set_facecolor("#191919")
    fig.text(0.01, 0.98, "\n".join(lines), family="monospace", fontsize=7.2, color="#efefef", va="top")
    fig.savefig(png, facecolor="#191919")
    plt.close(fig)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("dir")
    ap.add_argument("--png-dir", default=None)
    ap.add_argument("--md", default=None)
    a = ap.parse_args(argv)
    runs = load(a.dir)
    rows = table(runs)
    t = md(rows)
    print(t)
    sw = sweep(runs)
    print("\ninset sweep (train, fixes on):")
    for q in sw:
        print(q)
    pt = phantom_table(runs)
    print("\n" + pt)
    if a.md:
        with open(a.md, "w") as f:
            f.write(t + "\n\n" + pt + "\n")
    if a.png_dir:
        d = a.png_dir
        chart_driving(runs, os.path.join(d, "coord-driving-by-strategy.png"))
        chart_stops(runs, os.path.join(d, "coord-stops-vs-longest-drive.png"))
        chart_rejoin(runs, os.path.join(d, "coord-rejoin-after-faults.png"))
        if sw:
            chart_sweep(sw, os.path.join(d, "coord-train-inset-sweep.png"))
        chart_timeline(runs, os.path.join(d, "coord-driving-over-time.png"))
        chart_routes(os.path.join(d, "coord-routes.png"))
        if any(r["_set"] == "E" for r in runs):
            chart_phantom(runs, os.path.join(d, "coord-phantom-check.png"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
