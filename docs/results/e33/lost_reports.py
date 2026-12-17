#!/usr/bin/env python3
"""e33: are a run's lost piece / step reports ("lost report" events) the link losing packets? Compares their times with
the RAW rows' raw_n gaps (rows the robot sent that never arrived) and with chance (the share of the run within the
same window of a gap). python3 docs/results/e33/lost_reports.py RUN_DIR
Changelog: e33-lost-reports-2026-12-12a first version."""
import csv, json, os, sys
import numpy as np
run = sys.argv[1]
ev = list(csv.DictReader(open(os.path.join(run, "events.csv"))))
t0, T = float(ev[0]["t"]), float(ev[-1]["t"]) - float(ev[0]["t"])
lost = [float(e["t"]) - t0 for e in ev if e["kind"] == "lost report"]
gaps, prev, n, lr = [], None, 0, 0
with open(os.path.join(run, "raw.csv")) as f:
    for r in csv.DictReader(f):
        k = int(r["raw_n"])
        if prev is not None and k > prev + 1:
            gaps.append(float(r["t_recv"]) - t0)
            lr += k - prev - 1
        prev, n = k, n + 1
g = np.array(sorted(gaps))
near = lambda t: len(g) and np.min(np.abs(g - t)) < 1.5
grid = np.arange(0, T, 0.1)
cov = float(np.mean([near(t) for t in grid[::10]]))
out = dict(lost_reports=len(lost), within_1_5s_of_a_row_gap=int(sum(near(t) for t in lost)), chance_share=round(cov, 3),
           raw_rows=n, raw_rows_lost=lr, raw_lost_share=round(lr / (n + lr), 4), gap_events=len(gaps))
print(out)
json.dump(out, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "lost_reports.json"), "w"), indent=1)
