#!/usr/bin/env python3
# Home free roam 10-11 Dec 2026, battery-out run (20261210-214834-freeroam): a time-window copy of a session folder,
# so the e30 analysis scripts (copied unchanged here) can be run on one phase of the 7 h run. Read only on the source.
# usage: python3 -I trim_run.py SRC_DIR DST_DIR T_FROM_UNIX T_TO_UNIX
# v1 2026-12-11: first version. Every .csv at the top of SRC_DIR is copied keeping only rows whose time (column "t",
#   else "t_recv", else the second column for raw.csv) lies in [T_FROM, T_TO]; files with no time column, and the
#   bridge/ folder (track.csv, events.jsonl, bridge_summary.json), are copied whole: the scripts that read them use
#   them for whole-run figures. Other files (json, txt; pass_profile.txt is whole-run) are copied as they are.
import csv, os, shutil, sys
S, D, A, B = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
os.makedirs(D, exist_ok=True)
for f in sorted(os.listdir(S)):
    p = os.path.join(S, f)
    if os.path.isdir(p):
        if f == "bridge" and not os.path.exists(os.path.join(D, f)):
            shutil.copytree(p, os.path.join(D, f))
        continue
    if not f.endswith(".csv"):
        shutil.copy(p, os.path.join(D, f))
        continue
    with open(p, newline="") as fi, open(os.path.join(D, f), "w", newline="") as fo:
        r, w = csv.reader(fi), csv.writer(fo)
        try:
            h = next(r)
        except StopIteration:
            continue
        w.writerow(h)
        k = h.index("t") if "t" in h else h.index("t_recv") if "t_recv" in h else None
        for row in r:
            if k is None:
                w.writerow(row)
                continue
            try:
                t = float(row[k])
            except (ValueError, IndexError):
                continue
            if A <= t <= B:
                w.writerow(row)
print("wrote", D)
