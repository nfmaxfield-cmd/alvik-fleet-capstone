#!/usr/bin/env python3
"""What the robots were doing during the run's "unexplained" speed-zero stretches (zeros.csv): motion.csv's mode at
the stretch's middle, and whether a camera fix batch arrived inside it. Read only.
Usage: python3 -I unexplained.py RUN_FOLDER"""
import csv, sys, os, bisect, collections as C
run = sys.argv[1]
def rows(f):
    with open(os.path.join(run, f), newline="") as fh:
        return list(csv.DictReader(fh))
def q(v, p):
    v = sorted(v); return v[min(len(v) - 1, int(p * len(v)))] if v else float("nan")
ze = [r for r in rows("zeros.csv") if r["why"].startswith("unexplained")]
mo = C.defaultdict(list)
for r in rows("motion.csv"):
    mo[r["robot"]].append((float(r["t"]), r["mode"], r["lost"], float(r["bubble"] or 0)))
ev = C.defaultdict(list)
for r in rows("events.csv"):
    try:
        ev[r.get("robot", "")].append((float(r["t"]), r.get("kind", r.get("what", ""))))
    except Exception:
        pass
mode = C.Counter(); dur = []
for r in ze:
    t, d = float(r["t"]), float(r["dur_s"]); dur.append(d)
    L = mo[r["robot"]]; i = bisect.bisect_left(L, (t + d / 2,))
    if 0 < i <= len(L):
        mode[L[i - 1][1]] += d
print("stretches", len(ze), "total s", round(sum(dur)), "median", q(dur, .5), "p90", q(dur, .9))
print("mode at the middle (robot-seconds):", dict(mode.most_common()))
print("why texts:", C.Counter(r["why"] for r in ze).most_common(5))
