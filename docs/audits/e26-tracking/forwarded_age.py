#!/usr/bin/env python3
"""Which fix the run forwards to the robot: freeroam.py sends the first fix of each robot in a batch (the batch is
sorted oldest picture first) and skips the rest (FIX_HZ). This replays that rule on camera_track.csv and gives the
forwarded fix's age at the Pi, against the newest fix's age, and the share over the old firmware's 1.0 s limit
(fix_max_age_ms) and the new firmware's 1.5 s. Read only. Usage: python3 -I forwarded_age.py RUN_FOLDER"""
import csv, sys, os, collections as C
run = sys.argv[1]
def q(v, p):
    v = sorted(v); return v[min(len(v) - 1, int(p * len(v)))] if v else float("nan")
B = C.defaultdict(lambda: C.defaultdict(list))
with open(os.path.join(run, "camera_track.csv")) as fh:
    for r in csv.DictReader(fh):
        B[float(r["arrived"])][r["robot"]].append(float(r["t"]))
fw, nw = C.defaultdict(list), C.defaultdict(list)
last = {}
for a in sorted(B):
    for n, ts in B[a].items():
        if a - last.get(n, -9) < 0.1:
            continue
        last[n] = a
        fw[n].append(a - min(ts)); nw[n].append(a - max(ts))
print("%-7s %8s %8s %10s %10s %10s %10s" % ("robot", "fwd med", "new med", "fwd>1.0s", "new>1.0s", "fwd>1.5s", "new>1.5s"))
for n in sorted(fw):
    f, w = fw[n], nw[n]
    s = lambda v, x: "%.1f %%" % (100.0 * sum(1 for y in v if y > x) / len(v))
    print("%-7s %8.2f %8.2f %10s %10s %10s %10s" % (n, q(f, .5), q(w, .5), s(f, 1.0), s(w, 1.0), s(f, 1.5), s(w, 1.5)))
