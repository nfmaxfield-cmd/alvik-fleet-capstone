#!/usr/bin/env python3
"""e33: gaps between a robot's roaming pieces in real runs (moves.csv; freeroam_core.ROAM_KINDS), the data behind
ROAM_N_FLOOR_S. A run may be cut at a minute (the 19:05 run before its 67.6-min deadlock).
    python3 docs/results/e33/roam_gaps.py RUN_DIR[@MINUTES] ...
Changelog: e33-roam-gaps-2026-12-12a first version."""
import csv, json, os, sys
ROAM = ("route", "lane", "loop", "menu", "free", "unbunch", "escape", "join", "veer step")
out = {}
for a in sys.argv[1:]:
    d, _, lim = a.partition("@")
    t0 = float(next(csv.DictReader(open(os.path.join(d, "events.csv"))))["t"])
    by = {}
    for r in csv.DictReader(open(os.path.join(d, "moves.csv"))):
        t = float(r["t"]) - t0
        if r["kind"].startswith(ROAM) and (not lim or t < float(lim) * 60):
            by.setdefault(r["robot"], []).append(t)
    res = {}
    for n, ts in by.items():
        ts.sort()
        g = sorted(b - a_ for a_, b in zip(ts, ts[1:]))
        if g:
            res[n] = dict(n=len(g), p50=round(g[len(g) // 2], 1), p99=round(g[int(.99 * (len(g) - 1))], 1),
                          p999=round(g[int(.999 * (len(g) - 1))], 1), max=round(g[-1], 1))
    out[os.path.basename(d.rstrip("/")) + ("@%smin" % lim if lim else "")] = res
    print(a, res)
json.dump(out, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "roam_gaps.json"), "w"), indent=1)
