#!/usr/bin/env python3
"""e27: the gate runs (gates.sh, night.sh) as one table with a column per site, before and after, and gates.json for
charts.py. gates_table.py GATES_DIR NIGHT_DIR OUT_DIR. Changelog: e27-gates-table-2026-12-05a first version."""
import json
import os
import sys

G, N, OUT = sys.argv[1], sys.argv[2], sys.argv[3]
CASES = ["pair_hand", "carry_edge", "pair_touch", "carried", "slid", "corner_noroom", "tip_nose_11.5", "tip_tail_11.5",
         "tip_corner_11.5", "slow_pi", "roam"]


def load(d):
    out = {}
    if not os.path.isdir(d):
        return out
    for f in sorted(os.listdir(d)):
        if f.endswith(".json"):
            try:
                r = json.load(open(os.path.join(d, f)))
            except ValueError:
                continue
            out.setdefault(r["case"], []).append(r)
    return out


def agg(rs):
    if not rs:
        return dict(n=0)
    return dict(n=len(rs), **{"pass": None if all(r.get("pass") is None for r in rs) else
                              sum(1 for r in rs if r.get("pass")),
                              "falls": sum(r["falls"] for r in rs), "hangs": sum(r["hangs"] for r in rs),
                              "hung_s": round(sum(r.get("hung_s", 0.0) for r in rs), 1),
                              "contacts": sum(r["contacts"] for r in rs),
                              "drive": round(sum(r["stages_all"]["driving"] for r in rs) / len(rs), 1),
                              "held": round(sum(r["stages_all"]["held"] for r in rs) / len(rs), 1),
                              "edge_min": round(min(min(r["corner_min"].values()) for r in rs), 1),
                              "wrong_sets": sum(r.get("pose_set_wrong_n", 0) for r in rs)})


data = {(s, t): load(os.path.join(G, "%s-%s" % (s, t))) for s in ("home", "school") for t in ("before", "after")}
rows = []
for c in CASES:
    row = {"case": c}
    for s in ("home", "school"):
        row[s] = {t: agg(data[(s, t)].get(c, [])) for t in ("before", "after")}
    rows.append(row)


def cell(a):
    if not a["n"]:
        return "-"
    pm = "%d / %d" % (a["pass"], a["n"]) if a.get("pass") is not None else "%d runs" % a["n"]
    return "%s; falls %d, hangs %d (%.0f s), contacts %d; driving %.0f %%; nearest corner %.1f cm" % (
        pm, a["falls"], a["hangs"], a["hung_s"], a["contacts"], a["drive"], a["edge_min"])


lines = ["| Case | Home, before | Home, e27 | School, before | School, e27 |", "|---|---|---|---|---|"]
for r in rows:
    lines.append("| %s | %s | %s | %s | %s |" % (r["case"], cell(r["home"]["before"]), cell(r["home"]["after"]),
                                                cell(r["school"]["before"]), cell(r["school"]["after"])))
tot = {}
for s in ("home", "school"):
    for t in ("before", "after"):
        a = [r[s][t] for r in rows if r[s][t]["n"] and r[s][t].get("pass") is not None]
        tot[(s, t)] = dict(pass_=sum(x["pass"] for x in a), n=sum(x["n"] for x in a), falls=sum(x["falls"] for x in a),
                           hangs=sum(x["hangs"] for x in a), hung_s=round(sum(x["hung_s"] for x in a), 1),
                           contacts=sum(x["contacts"] for x in a), wrong=sum(x["wrong_sets"] for x in a))
lines.append("| **All pass-mark cases** | %s | %s | %s | %s |" % tuple(
    "**%d / %d**; falls %d, hangs %d (%.0f s), contacts %d, wrong pose sets %d" % (
        v["pass_"], v["n"], v["falls"], v["hangs"], v["hung_s"], v["contacts"], v["wrong"])
    for v in (tot[("home", "before")], tot[("home", "after")], tot[("school", "before")], tot[("school", "after")])))
night = {}
for t in ("before", "after"):
    d = os.path.join(N, t)
    rs = [json.load(open(os.path.join(d, f))) for f in sorted(os.listdir(d)) if f.endswith(".json")] if os.path.isdir(d) else []
    night[t] = rs
# (compact, for the report) one cell per site and version: passes; falls / hangs (s) / contacts / wrong pose sets
def cc(a):
    if not a["n"]:
        return "-"
    pm = ("%d / %d" % (a["pass"], a["n"])) if a.get("pass") is not None else ("%d run%s" % (a["n"], "s" * (a["n"] > 1)))
    return "%s; %d / %d (%.0f s) / %d / %d; %.0f %%; %.1f" % (pm, a["falls"], a["hangs"], a["hung_s"], a["contacts"],
                                                         a["wrong_sets"], a["drive"], a["edge_min"])


comp = ["| Case | Home, before | Home, e27 | School, before | School, e27 |", "|---|---|---|---|---|"]
for r in rows:
    comp.append("| %s | %s | %s | %s | %s |" % (r["case"], cc(r["home"]["before"]), cc(r["home"]["after"]),
                                               cc(r["school"]["before"]), cc(r["school"]["after"])))
comp.append("| **All cases with a pass mark** | %s | %s | %s | %s |" % tuple(
    "**%d / %d**; %d / %d (%.0f s) / %d / %d" % (v["pass_"], v["n"], v["falls"], v["hangs"], v["hung_s"], v["contacts"],
                                                 v["wrong"])
    for v in (tot[("home", "before")], tot[("home", "after")], tot[("school", "before")], tot[("school", "after")])))
nl = ["| Night simulator (home, 4 seeds x 30 min) | Before | e27 |", "|---|---|---|"]
def nm(rs, k, f="%.1f"):
    v = [r["night"].get(k) for r in rs if r.get("night") and r["night"].get(k) is not None]
    return (f % (sum(v) / len(v))) if v else "-"
def tsum(rs, k):
    return "%d" % sum(r.get(k, 0) for r in rs) if rs else "-"
for lab, k, f in (("Driving share (%)", "driving_pct", "%.1f"), ("Speed when moving, median (cm/s)", "speed_moving_med_cms", "%.2f"),
                  ("Seen error 99 % (cm)", "seen_err_p99_cm", "%.2f"), ("Late-fix waits / slow-downs", "late_waited", "%.0f"),
                  ("Speed limited (pieces)", "speed_limited", "%.0f"), ("Stands over 5 s", "stands_over_5s", "%.1f"),
                  ("Closest gap between bodies (cm)", "min_gap_cm", "%.1f")):
    nl.append("| %s | %s | %s |" % (lab, nm(night["before"], k, f), nm(night["after"], k, f)))
nl.append("| Nearest corner to an edge (cm, lowest of the seeds) | %s | %s |" % tuple(
    ("%.1f" % min(r["edge_min"] for r in night[t])) if night[t] else "-" for t in ("before", "after")))
nl.append("| Falls / hangs / contacts (all seeds) | %s | %s |" % tuple(
    ("%s / %s / %s" % (tsum(night[t], "falls"), tsum(night[t], "hangs"), tsum(night[t], "contacts"))) for t in ("before", "after")))
nl.append("| Seeds | %d | %d |" % (len(night["before"]), len(night["after"])))
open(os.path.join(OUT, "gates_compact.md"), "w").write("\n".join(comp) + "\n\n" + "\n".join(nl) + "\n")
open(os.path.join(OUT, "gates_table.md"), "w").write("\n".join(lines) + "\n")
json.dump(dict(rows=rows, totals={"%s-%s" % k: v for k, v in tot.items()},
               night={t: [{k: r.get(k) for k in r if not isinstance(r.get(k), (list, dict)) or k in ("gates",)} for r in rs]
                      for t, rs in night.items()}),
          open(os.path.join(OUT, "gates.json"), "w"), indent=1, default=str)
print("\n".join(lines))
