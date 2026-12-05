#!/usr/bin/env python3
"""Split the picture-to-planner delay: the main loop's batches (camera_track.csv 'arrived' groups) against the newest
picture in each batch. Read only. Usage: python3 -I latency_split.py RUN_FOLDER"""
import csv, sys, os, collections as C
run = sys.argv[1]
def q(v, p):
    v = sorted(v); return v[min(len(v) - 1, int(p * len(v)))] if v else float("nan")
B = C.defaultdict(list)
with open(os.path.join(run, "camera_track.csv")) as fh:
    for r in csv.DictReader(fh):
        B[float(r["arrived"])].append(float(r["t"]))
ks = sorted(B)
gap = [b - a for a, b in zip(ks, ks[1:])]
newest = [a - max(B[a]) for a in ks]
oldest = [a - min(B[a]) for a in ks]
pics = [len(set(B[a])) for a in ks]
print("batches", len(ks))
for name, v in (("loop gap between fix batches", gap), ("arrival - newest picture", newest),
                ("arrival - oldest picture", oldest), ("distinct pictures per batch", pics)):
    print("%-34s med %.2f  p90 %.2f  p99 %.2f  max %.2f" % (name, q(v, .5), q(v, .9), q(v, .99), max(v)))
