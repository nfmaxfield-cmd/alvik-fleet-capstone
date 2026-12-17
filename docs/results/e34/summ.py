#!/usr/bin/env python3
"""e34 gate summary: python3 summ.py GATES_DIR -> one line per config x site x robots (means / totals over seeds).
Changelog: e34-summ-2026-12-14a first version."""
import collections
import glob
import json
import os
import sys

d = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "gates")
G = collections.defaultdict(list)
for f in sorted(glob.glob(os.path.join(d, "*.json"))):
    cfg, site, rob, seed = os.path.basename(f)[:-5].split("-")
    G[(site, rob, cfg)].append(json.load(open(f)))
out = {}
for (site, rob, cfg), L in sorted(G.items()):
    n = len(L)
    rh = sum(len(x["robots"]) * x["minutes"] / 60.0 for x in L) or 1.0
    over = sum(1 for x in L for nm, g in (x.get("roam_gap_max_s") or {}).items() if g > (x.get("roam_n_s") or {}).get(nm, 130.0))
    rr = sum(len(x.get("roam_gap_max_s") or {}) for x in L)
    row = dict(seeds=n, moving_pct=round(sum(x["moving_pct"] for x in L) / n, 1),
               falls=sum(x["falls"] for x in L), falls_by_seed=[x["falls"] for x in L],
               halts_per_robot_h=round(sum(x.get("halts", 0) for x in L) / rh, 1),
               offplan_halts_per_robot_h=round(sum(x.get("offplan_halts", 0) for x in L) / rh, 1),
               stops_per_robot_h=round(sum(x["my_stops_per_robot_h"] for x in L) / n, 1),
               roam_over_n="%d of %d" % (over, rr), roam_gap_max=max(max((x.get("roam_gap_max_s") or {0: 0}).values()) for x in L),
               false_stall=sum(x.get("stall_calls_pi_single", 0) or 0 for x in L),
               pass_p95_max=max(x["pass_p95_s"] for x in L), pass_p95_med=sorted(x["pass_p95_s"] for x in L)[n // 2],
               pass_med=round(sum(x["pass_med_s"] for x in L) / n, 3),
               contacts=sum(x.get("robot_contacts", 0) for x in L),
               edge_min_body=min(x["edge_min_body_cm"] for x in L))
    out["%s r%s %s" % (site, rob, cfg)] = row
    print("%-6s r%-2s %-5s %s" % (site, rob, cfg, json.dumps(row)))
json.dump(out, open(os.path.join(os.path.dirname(d.rstrip("/")), "gate_summary_%s.json" % os.path.basename(d.rstrip("/"))), "w"), indent=1)
