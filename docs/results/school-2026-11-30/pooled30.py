#!/usr/bin/env python3
"""Pooled 23 + 30 Nov 2026 numbers for the semester report, from the JSON files the other scripts wrote.
Usage: python3 -I pooled30.py <digest 23 Nov .json> <digest 30 Nov .json> <extra30.json> [out.json]
  stop accuracy   every credited stop's distance from its point's typed place, by the camera's median position during
                  the dwell (digest23.py 'cam_miss'); stops with no camera read in the dwell are counted apart
  points per run  credited / asked for every run that drove, split by robots and list length
  contacts        from the two reports' closest-approach tables (a middle under 4.75 cm from a keep-out rectangle)
Median: the middle value. 95 %: 95 of 100 values were at or under it. Changelog: 2026-12-03 first version."""
import json, sys, statistics as S
D23, D30, EX = (json.load(open(a)) for a in sys.argv[1:4])
def q(v, p): v = sorted(v); return v[int(p * (len(v) - 1))] if v else None
def stops(D):
    c = [s for R in D for s in R.get("stops", []) if s["credited"]]
    return [s["cam_miss"] for s in c if s["cam_miss"] is not None], sum(1 for s in c if s["cam_miss"] is None), [s["pm"] for s in c if s.get("pm") is not None]
out = {}
for k, D in (("23", D23), ("30", D30), ("both", D23 + D30)):
    m, nocam, pm = stops(D)
    out["stops_" + k] = {"credited_with_camera": len(m), "credited_no_camera_in_dwell": nocam, "median_cm": round(S.median(m), 2), "p95_cm": round(q(m, 0.95), 2), "max_cm": max(m),
                         "share_within_5cm": round(sum(x <= 5.0 for x in m) / len(m), 3), "plus_minus_median_cm": round(S.median(pm), 2), "refused": sum(len(R.get("refused", [])) for R in D)}
runs = []
for day, D in (("23", D23), ("30", D30)):
    for R in D:
        pr = R.get("progress") or {}
        if not pr or R.get("ran_s") is None: continue
        asked = sum(v["asked"] for v in pr.values()); got = sum(v["credited"] for v in pr.values())
        runs.append({"day": day, "start": R["start"], "robots": len(pr), "asked": asked, "credited": got, "result": R.get("result"), "interrupt": R.get("interrupt"), "ran_s": R["ran_s"], "planned_s": R.get("planned_s")})
out["runs"] = runs
def grp(sel):
    v = [r for r in runs if sel(r)]
    if not v: return None
    return {"runs": len(v), "credited": [r["credited"] for r in v], "asked": [r["asked"] for r in v], "median": S.median(r["credited"] for r in v), "min": min(r["credited"] for r in v),
            "max": max(r["credited"] for r in v), "total": "%d of %d" % (sum(r["credited"] for r in v), sum(r["asked"] for r in v)),
            "ended_done": sum(1 for r in v if r["result"] == "done"), "all_points": sum(1 for r in v if r["credited"] == r["asked"])}
out["two_robot_40"] = grp(lambda r: r["robots"] == 2 and r["asked"] == 40)
out["two_robot_short"] = grp(lambda r: r["robots"] == 2 and r["asked"] < 40)
out["one_robot_40_23"] = grp(lambda r: r["robots"] == 1 and r["asked"] == 40 and r["day"] == "23")
out["one_robot_40_30"] = grp(lambda r: r["robots"] == 1 and r["asked"] == 40 and r["day"] == "30")
out["one_robot_40_both"] = grp(lambda r: r["robots"] == 1 and r["asked"] == 40)
out["all_runs"] = grp(lambda r: True)
out["pool"] = EX["pool"]
print(json.dumps({k: v for k, v in out.items() if k != "runs"}, indent=1))
for r in runs: print(r)
if len(sys.argv) > 4: json.dump(out, open(sys.argv[4], "w"), indent=1)
