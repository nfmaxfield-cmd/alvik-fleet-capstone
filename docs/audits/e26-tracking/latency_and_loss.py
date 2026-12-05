#!/usr/bin/env python3
"""e26 tracking audit: latency chain, fix refusals, drift estimate, corrections, losses and zero-speed reasons,
read from one free-roam run folder. Read only. Usage: python3 -I latency_and_loss.py RUN_FOLDER [T_EXCL_FROM T_EXCL_TO]"""
import csv, sys, os, statistics as st, collections as C, json

run = sys.argv[1]
def rows(f):
    p = os.path.join(run, f)
    if not os.path.exists(p):
        return []
    with open(p, newline="") as fh:
        return list(csv.DictReader(fh))
def q(v, p):
    v = sorted(v)
    return v[min(len(v) - 1, int(p * len(v)))] if v else float("nan")
def fl(x):
    try: return float(x)
    except Exception: return None
out = {}
# 1. picture -> bridge arrival (camera_track: t = picture time, arrived = at freeroam)
ct = rows("camera_track.csv")
lat = [fl(r["arrived"]) - fl(r["t"]) for r in ct if fl(r["arrived"]) and fl(r["t"])]
out["picture_to_planner_s"] = dict(n=len(lat), med=q(lat, .5), p90=q(lat, .9), p99=q(lat, .99))
by_src = C.Counter((r["cam"], r["src"]) for r in ct)
out["fix_sources"] = {"%s/%s" % k: v for k, v in by_src.most_common()}
# per robot fix rate
t0 = min(fl(r["t"]) for r in ct); t1 = max(fl(r["t"]) for r in ct)
per = C.Counter(r["robot"] for r in ct)
out["fixes_per_s"] = {k: round(v / (t1 - t0), 2) for k, v in per.items()}
cam = rows("camera.csv")
out["camera_csv_delay_med"] = dict(med=q([fl(r["delay_med_s"]) for r in cam], .5),
                                    p90_of_p90=q([fl(r["delay_p90_s"]) for r in cam], .5))
# 2. bridge statuses
bt = rows("bridge/track.csv")
sc = C.defaultdict(C.Counter)
for r in bt:
    sc[r["robot"]][r["status"]] += 1
out["bridge_status_share"] = {k: {s: round(100 * n / sum(v.values()), 1) for s, n in v.most_common()} for k, v in sc.items()}
bts = sorted(set(fl(r["t"]) for r in bt))
gaps = [b - a for a, b in zip(bts, bts[1:])]
out["bridge_picture_interval_s"] = dict(med=q(gaps, .5), p90=q(gaps, .9), p99=q(gaps, .99))
# 3. firmware fix refusals (follow.csv cumulative counters per boot)
fo = rows("follow.csv")
last = {}
for r in fo:
    last[(r["robot"], r["run"])] = (int(float(r["fixes_used"])), int(float(r["fixes_rejected"])))
agg = C.defaultdict(lambda: [0, 0])
for (rb, _), (u, j) in last.items():
    agg[rb][0] += u; agg[rb][1] += j
out["fw_fixes_used_rejected"] = {k: dict(used=v[0], rejected=v[1], refused_pct=round(100 * v[1] / max(1, sum(v)), 1)) for k, v in agg.items()}
# follow rate
fr = C.Counter(r["robot"] for r in fo)
ft = [fl(r["t_recv"]) for r in fo]
out["follow_rows_per_s"] = {k: round(v / (max(ft) - min(ft)), 2) for k, v in fr.items()}
# fw pose sd reported
sd = [fl(r["pos_sd_cm"]) for r in fo if r["state"] not in ("nopose",) and fl(r["pos_sd_cm"])]
out["fw_pos_sd_cm"] = dict(med=q(sd, .5), p90=q(sd, .9), p99=q(sd, .99))
# 4. late fix drift rates
lf = rows("late_fix.csv")
rates = [fl(r["rate"]) for r in lf if fl(r["rate"]) is not None]
out["late_fix"] = dict(rows=len(lf), rate_eq_1=sum(1 for x in rates if x >= 0.999), rate_med=q(rates, .5),
                       scale0=sum(1 for r in lf if r["what"] == "scale 0.00"),
                       delay_med=q([fl(r["delay_s"]) for r in lf], .5))
# 5. corrections: size against travel
co = rows("corrections.csv")
d = [fl(r["d_cm"]) for r in co]; tr = [fl(r["travel_cm"]) for r in co]
ratio = [a / b for a, b in zip(d, tr) if b and b >= 5]
out["corrections"] = dict(n=len(co), how=dict(C.Counter(r["how"] for r in co).most_common()), d_med=q(d, .5),
                          d_p90=q(d, .9), travel_med=q(tr, .5), ratio_d_per_travel_ge5_med=q(ratio, .5),
                          ratio_p90=q(ratio, .9), n_ratio=len(ratio))
# 6. lost
lo = rows("lost.csv")
out["lost"] = dict(n=len(lo), dur_med=q([fl(r["dur_s"]) for r in lo], .5), dur_max=max([fl(r["dur_s"]) for r in lo] or [0]),
                   blind_cm_max=max([fl(r["blind_cm"]) for r in lo] or [0]), within=sum(int(r["within"]) for r in lo))
bc = rows("blind_checks.csv")
out["blind_checks"] = [dict(robot=r["robot"], blind=r["blind_cm"], pred=r["pred_cm"], act=r["act_cm"], within=r["within"]) for r in bc]
# 7. identity whats
idr = rows("identity.csv")
out["identity_what"] = dict(C.Counter(r["what"].split(" ")[0] + " " + " ".join(r["what"].split(" ")[1:3]) for r in idr).most_common(15))
# 8. zero-speed reasons
ze = rows("zeros.csv")
zc = C.Counter()
for r in ze:
    w = r["why"].split(":")[0]
    zc[w] += fl(r["dur_s"]) or 0
out["zero_speed_s"] = {k: round(v) for k, v in zc.most_common(14)}
# 9. motion heading vs own heading disagreement
mh = rows("motion_heading.csv")
if mh:
    out["motion_heading_cols"] = list(mh[0].keys())
json.dump(out, sys.stdout, indent=1, default=str)
