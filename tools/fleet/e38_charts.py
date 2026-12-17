#!/usr/bin/env python3
"""e38 charts and gate numbers (docs/build-reports/e38-derived-speed.md). Logs only: nothing is driven.

Version 2026-12-17e38. Changelog: 2026-12-17e38 first version.

    python3 tools/fleet/e38_charts.py real  <stops_true.json> <out.png>      # the 16 Dec school stops, re-measured
    python3 tools/fleet/e38_charts.py gate  <out.png> NAME=<run folder> ...  # simulator tours: stop miss and tour time
    python3 tools/fleet/e38_charts.py term  <out.png> <run output .txt> WORD ...   # the terminal lines with those words
    python3 tools/fleet/e38_charts.py stats NAME=<run folder> ...            # the same numbers as JSON
"""
import json
import math
import os
import statistics
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import speed_ladder as SL      # noqa: E402

COL = ["#8a8f98", "#2a78d6", "#d9622b", "#3a9a5c"]


def ecdf(ax, vals, label, color):
    s = sorted(vals)
    ax.step(s, [(i + 1) / len(s) for i in range(len(s))], where="post", label=label, color=color, lw=1.8)


def r1_lines(ax):
    ax.axvline(SL.R1["median_cm"], color="#555", ls=":", lw=1)
    ax.axvline(SL.R1["p95_cm"], color="#555", ls=":", lw=1)
    ax.axhline(0.5, color="#bbb", lw=0.8)
    ax.axhline(0.95, color="#bbb", lw=0.8)
    ax.text(SL.R1["median_cm"] + 0.05, 0.03, "R1 median\n2 cm", fontsize=7, color="#555")
    ax.text(SL.R1["p95_cm"] + 0.05, 0.03, "R1 95 %\n3 cm", fontsize=7, color="#555")


def real_rows(path):
    with open(path) as f:
        d = json.load(f)
    rows = [r for r in d["rows"] if r.get("miss") is not None and r["run"] != "204345"]
    by = {}
    for r in rows:
        by.setdefault((r["robot"], r["point"]), []).append(r)
    res = []
    for v in by.values():
        if len(v) < 4:
            continue        # [chosen] a point with under 4 stops has no usual offset to take off. DOE: no (a record)
        for i, r in enumerate(v):
            o = [x for j, x in enumerate(v) if j != i]
            mx, my = statistics.median(x["dx"] for x in o), statistics.median(x["dy"] for x in o)
            res.append(math.hypot(r["dx"] - mx, r["dy"] - my))
    return [r["miss"] for r in rows], res


def real(path, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    raw, res = real_rows(path)
    fig, ax = plt.subplots(figsize=(7.6, 5.4))
    ecdf(ax, raw, "as driven on 16 Dec (%d stops): median %.1f cm, 95th %.1f cm" % (
        len(raw), statistics.median(raw), SL.quantile(raw, 0.95)), COL[2])
    ecdf(ax, res, "the same stops with each robot's usual offset at that point taken off (%d): median %.1f cm, "
         "95th %.1f cm" % (len(res), statistics.median(res), SL.quantile(res, 0.95)), COL[1])
    r1_lines(ax)
    ax.set_xlabel("distance from the commanded point after the wheels stopped, cm")
    ax.set_ylabel("share of stops within that distance")
    ax.set_title("School, 16 Dec 2026: stops typed at 15 cm/s", fontsize=11)
    ax.legend(fontsize=7.5, loc="upper center", bbox_to_anchor=(0.5, -0.16), frameon=False)
    ax.grid(alpha=0.25)
    fig.text(0.01, 0.01, "Measured: camera position of the robot after its wheels read under 1 cm/s, against the "
             "commanded point.\nData: stops_true.json (logs of the 16 Dec school Visit points runs, 204345 left "
             "out).", fontsize=7)
    fig.tight_layout(rect=(0, 0.06, 1, 1))
    fig.savefig(out, dpi=110)
    return dict(n=len(raw), median=statistics.median(raw), p95=SL.quantile(raw, 0.95), n_res=len(res),
                res_median=statistics.median(res), res_p95=SL.quantile(res, 0.95))


def run_stats(folder):
    """One simulated tour: its stops' misses, the speeds, the driving time from the first to the last stop."""
    p = os.path.join(folder, "run", "coordinator.jsonl")
    miss, ts, v = [], [], []
    with open(p, errors="replace") as f:
        for line in f:
            if '"point_confidence"' not in line and '"point_not_reached"' not in line:
                continue
            e = json.loads(line)
            if e.get("miss_cm") is None or e.get("same_stop"):
                continue
            miss.append(float(e["miss_cm"]))
            ts.append(float(e["t"]))
            if e.get("approach_cms") is not None:
                v.append(float(e["approach_cms"]))
    out = dict(n=len(miss))
    if miss:
        out.update(median_cm=round(statistics.median(miss), 2), p95_cm=round(SL.quantile(miss, 0.95), 2),
                   max_cm=round(max(miss), 2), tour_s=round(max(ts) - min(ts), 1),
                   s_per_stop=round((max(ts) - min(ts)) / max(1, len(miss) - 1), 1),
                   speeds=sorted(set(v)), r1_met=bool(statistics.median(miss) <= SL.R1["median_cm"]
                                                      and SL.quantile(miss, 0.95) <= SL.R1["p95_cm"]))
    out["miss"] = miss
    return out


def gate(out, specs, title="", source=""):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(7.6, 5.6))
    res = {}
    for k, sp in enumerate(specs):
        name, _, folder = sp.partition("=")
        s = run_stats(folder)
        res[name] = {a: b for a, b in s.items() if a != "miss"}
        if s["n"]:
            ecdf(ax, s["miss"], "%s: %d stops, median %.1f cm, 95th %.1f cm, %.0f s a stop" % (
                name, s["n"], s["median_cm"], s["p95_cm"], s["s_per_stop"]), COL[k % len(COL)])
    r1_lines(ax)
    ax.set_xlabel("distance from the commanded point at the stop, cm")
    ax.set_ylabel("share of stops within that distance")
    ax.set_title(title or "Simulator: the same tour, typed speed against derived speed", fontsize=11)
    ax.legend(fontsize=7.5, loc="upper center", bbox_to_anchor=(0.5, -0.16), frameon=False)
    ax.grid(alpha=0.25)
    fig.text(0.01, 0.01, "Measured: the run's own stop miss (camera pictures carried to the stop, e36) against the "
             "commanded point.\nData: %s" % (source or "simulator runs (fleet_sim, --stop-coast *=0.25,0.3)"), fontsize=7)
    fig.tight_layout(rect=(0, 0.06, 1, 1))
    fig.savefig(out, dpi=110)
    return res


def term(out, path, pats, title=""):
    """A picture of the terminal lines of a run's output that contain any of pats (wrapped at 118 characters)."""
    import textwrap
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    lines = []
    with open(path, errors="replace") as f:
        for ln in f:
            if any(p_ in ln for p_ in pats):
                lines += textwrap.wrap(ln.rstrip(), 118, subsequent_indent="      ") or [""]
    lines = lines[:46]
    fig = plt.figure(figsize=(11.5, 0.6 + 0.21 * len(lines)))
    fig.patch.set_facecolor("#15181d")
    fig.text(0.01, 1 - 0.25 / fig.get_figheight(), title or os.path.basename(path), color="#9aa3ad", fontsize=8,
             va="top")
    for k, ln in enumerate(lines):
        fig.text(0.01, 1 - (0.5 + 0.21 * k) / fig.get_figheight(), ln, family="monospace", fontsize=7.5, va="top",
                 color="#f0b35a" if "WARNING" in ln else "#7fd18b" if "SPEED" in ln else "#e6e6e6")
    fig.savefig(out, dpi=110, facecolor=fig.get_facecolor())
    return out


def main(argv=None):
    a = list(sys.argv[1:] if argv is None else argv)
    if not a:
        print(__doc__)
        return 1
    if a[0] == "real":
        print(json.dumps(real(a[1], a[2]), indent=1))
    elif a[0] == "gate":
        print(json.dumps(gate(a[1], [x for x in a[2:] if "=" in x and not x.startswith("--")],
                              title=next((x[8:] for x in a if x.startswith("--title=")), ""),
                              source=next((x[9:] for x in a if x.startswith("--source=")), "")), indent=1))
    elif a[0] == "term":
        print(term(a[1], a[2], [x for x in a[3:] if not x.startswith("--title=")],
                   next((x[8:] for x in a if x.startswith("--title=")), "")))
    elif a[0] == "stats":
        print(json.dumps({x.partition("=")[0]: {k: v for k, v in run_stats(x.partition("=")[2]).items() if k != "miss"}
                          for x in a[1:]}, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
