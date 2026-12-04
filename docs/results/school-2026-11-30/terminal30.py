#!/usr/bin/env python3
"""A picture of the run's own terminal lines round one hold (for docs/screenshots). Read-only.
Usage: python3 -I terminal30.py <run folder> <from run s> <to run s> <out.png> <title>
Lines are the run's own (run_plan_stdout.txt), cut to 170 characters; progress counters and empty lines left out.
Changelog: 2026-12-03 first version."""
import os, re, sys, textwrap
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
d, a, b, out, title = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), sys.argv[4], sys.argv[5]
L = []
for l in open(os.path.join(d, "run_plan_stdout.txt"), errors="replace"):
    m = re.match(r"\[ *([0-9.]+)\] (.*)", l.rstrip())
    if not m or not (a <= float(m.group(1)) <= b): continue
    if not m.group(2).strip() or re.match(r"\s+\w+ \d+/\d+$", m.group(2)): continue
    L.append(l.rstrip().replace("$", "\\$")[:170] + ("..." if len(l.rstrip()) > 170 else ""))
fig = plt.figure(figsize=(13.5, 0.6 + 0.19 * len(L)), dpi=110, facecolor="#101418")
fig.text(0.01, 1 - 0.25 / fig.get_figheight(), title, color="#e8e6e0", fontsize=9.5, va="top", family="DejaVu Sans")
y = 1 - 0.55 / fig.get_figheight()
for l in L:
    col = "#f0a35e" if ("held" in l or "nothing moved on" in l or "NEEDS A HAND" in l) else "#c9d1d9"
    fig.text(0.01, y, l, color=col, fontsize=7.4, va="top", family="DejaVu Sans Mono"); y -= 0.19 / fig.get_figheight()
fig.savefig(out, facecolor=fig.get_facecolor()); print(len(L), "lines ->", out)
