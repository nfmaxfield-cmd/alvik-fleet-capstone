#!/usr/bin/env python3
"""(e24b) A picture of terminal text for docs/screenshots: terminal_text.py <text file> <out.png> <title> [grep words...]
Lines cut to 165 characters; with grep words, only lines holding one of them. Changelog: 2026-12-04e24b first version."""
import sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
src, out, title, words = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4:]
L = [l.rstrip().replace("$", "\\$") for l in open(src, errors="replace") if l.strip() and (not words or any(w in l for w in words))]
L = [l[:165] + ("..." if len(l) > 165 else "") for l in L][:60]
fig = plt.figure(figsize=(13.5, 0.6 + 0.19 * len(L)), dpi=110, facecolor="#101418")
fig.text(0.01, 1 - 0.25 / fig.get_figheight(), title, color="#e8e6e0", fontsize=9.5, va="top", family="DejaVu Sans")
y = 1 - 0.55 / fig.get_figheight()
for l in L:
    col = "#7ee787" if l.startswith(("PASS", "HEAD ==", "backup branch")) or ": yes" in l else "#f0a35e" if ("FAIL" in l or "interrupted" in l or "cut off" in l) else "#c9d1d9"
    fig.text(0.01, y, l, color=col, fontsize=7.4, va="top", family="DejaVu Sans Mono"); y -= 0.19 / fig.get_figheight()
fig.savefig(out, facecolor=fig.get_facecolor()); print(len(L), "lines ->", out)
