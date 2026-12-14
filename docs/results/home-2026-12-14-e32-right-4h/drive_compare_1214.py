#!/usr/bin/env python3
# Home run 14 Dec 2026 14:03 (20261214-140334-freeroam, e32, Right alone): continuous vs stop-start driving, against
# the 11 Dec runs. Read only.
# usage: python3 -I drive_compare_1214.py RUN_1214 RUN_1211_1905 RUN_1211_1240 [--json OUT.json]
# v1 2026-12-14: copied from /home/claude/work/weekly/drive_compare.py v2 (12 Dec weekly summary; not in the repo),
#   same method and thresholds, unchanged: robot's OWN wheels (raw.csv), true speed v_cms/10.8, turn w_dps/1.08;
#   standing = speed < 1 cm/s and turn < 4 deg/s; a stand = 0.5 s or more of standing (moving blips under 0.3 s
#   merged; a gap of over 1 s with no raw rows counts as standing); a drive = the stretch between two stands.
#   Both 0.5 s and 0.3 s are CHOSEN sorting thresholds (DOE: no, they only sort rows). Added: the run paths as
#   arguments (not hard-coded), the Nov runs left out (not on this machine), and per-30-min windows of each run.
import csv, sys, json, statistics as st, collections

def run(D, t_from=0.0, t_len=None):
    mo = list(csv.DictReader(open(D + "/motion.csv")))
    t0 = min(float(r["t"]) for r in mo); t1 = max(float(r["t"]) for r in mo)
    t0 = t0 + t_from
    if t_len: t1 = min(t1, t0 + t_len)
    rows = collections.defaultdict(list)
    with open(D + "/raw.csv") as f:
        rr = csv.reader(f); ix = {k: i for i, k in enumerate(next(rr))}
        for q in rr:
            try:
                t = float(q[1])
                if not (t0 <= t <= t1): continue
                rows[q[0]].append((t, float(q[ix["v_cms"]]) / 10.8, float(q[ix["w_dps"]]) / 1.08, float(q[ix["wl_rpm"]]), float(q[ix["wr_rpm"]])))
            except (ValueError, IndexError): pass
    out = {}
    for rob, R in rows.items():
        R.sort()
        if len(R) < 100: continue
        span = R[-1][0] - R[0][0]
        drv = mov = rpm = tot = 0.0
        stands, cur, mvs = [], None, None
        for a, b in zip(R, R[1:]):
            dt = min(b[0] - a[0], 0.5); tot += dt
            if abs(a[1]) >= 1: drv += dt
            if abs(a[1]) >= 1 or abs(a[2]) >= 4: mov += dt
            if max(abs(a[3]), abs(a[4])) >= 5: rpm += dt
            still = abs(a[1]) < 1 and abs(a[2]) < 4 or (b[0] - a[0]) > 1.0
            if still:
                cur = [a[0], b[0]] if cur is None else [cur[0], b[0]]; mvs = None
            elif cur is not None:
                mvs = a[0] if mvs is None else mvs
                if b[0] - mvs >= 0.3:
                    if cur[1] - cur[0] >= 0.5: stands.append(tuple(cur))
                    cur, mvs = None, None
        if cur and cur[1] - cur[0] >= 0.5: stands.append(tuple(cur))
        edges = [R[0][0]] + [x for s in stands for x in s] + [R[-1][0]]
        gaps = [edges[i + 1] - edges[i] for i in range(0, len(edges) - 1, 2)]
        gaps = [g for g in gaps if g > 0.3]
        rowgap = sum(b[0] - a[0] for a, b in zip(R, R[1:]) if b[0] - a[0] > 1.0)
        out[rob] = dict(rowgap_min=round(rowgap / 60, 1), span_min=round(span / 60, 1), driving_pct=round(100 * drv / tot, 1),
                        moving_pct=round(100 * mov / tot, 1), rpm_moving_pct=round(100 * rpm / tot, 1),
                        stands=len(stands), stands_per_h=round(len(stands) * 3600 / span, 1),
                        longest_drive_s=round(max(gaps), 1) if gaps else 0, median_drive_s=round(st.median(gaps), 1) if gaps else 0)
    return out

def span_s(D):
    mo = list(csv.DictReader(open(D + "/motion.csv")))
    return max(float(r["t"]) for r in mo) - min(float(r["t"]) for r in mo)

if __name__ == "__main__":
    A = [a for a in sys.argv[1:] if not a.startswith("--")]
    OUT = sys.argv[sys.argv.index("--json") + 1] if "--json" in sys.argv else None
    d14, d11, d10 = A[0], A[1], A[2]
    RUNS = {"14 Dec 14:03 whole run (e32)": (d14, 0, None),
            "14 Dec 14:03 first 67.6 min (e32)": (d14, 0, 67.6 * 60),
            "11 Dec 19:05 first 67.6 min (e32)": (d11, 0, 67.6 * 60),
            "11 Dec 19:05 whole 4 h (e32)": (d11, 0, None),
            "11 Dec 12:40 (30 min, e31c-2)": (d10, 0, None)}
    res = {k: run(*v) for k, v in RUNS.items()}
    for lab, d in (("14 Dec", d14), ("11 Dec 19:05", d11)):
        n = int(span_s(d) // 1800 + (1 if span_s(d) % 1800 > 60 else 0))
        res[lab + " per 30 min"] = {"%d-%d min" % (30 * i, 30 * i + 30): run(d, 1800 * i, 1800) for i in range(n)}
    if OUT:
        json.dump(res, open(OUT, "w"), indent=1)
    for k, v in res.items():
        print(k)
        for r, d in v.items():
            print("  ", r, d)
