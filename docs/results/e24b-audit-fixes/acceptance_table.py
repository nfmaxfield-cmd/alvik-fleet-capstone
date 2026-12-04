#!/usr/bin/env python3
"""(e24b, simulator only) The acceptance table: every run of run_case.py in ACC_DIR (B-<case>-s<seed>: the code
before, e24 453e81c; A-<case>-s<seed>: e24b), one line per run in OUT_DIR/runs.jsonl and OUT_DIR/table.md.

    acceptance_table.py ACC_DIR OUT_DIR

Every number is read from the run's own files: run_plan_summary.json, coordinator.jsonl, and the simulator's truth
(analyse_run.py of e23, which run_case.py runs after each case).
Changelog
  2026-12-04e24b  first version (after ../e24-school-usability/acceptance_table.py).
"""
import glob, json, os, re, sys
ACC, OUT = sys.argv[1], sys.argv[2]
ORDER = ["four", "twenty", "crossed", "nr", "n9", "n11", "yaw"]
WORDS = {"four": "4 + 4 points, a list per robot", "twenty": "20 + 20 points, a list per robot",
         "crossed": "20 + 20, each list in the other robot's half",
         "nr": "4 + 4, stops pushed 9 cm off their points (not reached), no re-plan after",
         "n9": "Alpha restarts 30 s in, then drives 150 to 350 cm legs (the 30 Nov pattern)",
         "n11": "3 + 3 with 30 s stops, Alpha restarts 30 s in (a hold in the middle of stops)",
         "yaw": "4 + 4, a 25 degree gyro jump at Alpha's turn (40 s in)"}
rows = []
for jp in sorted(glob.glob(os.path.join(ACC, "[AB]-*-s*.json"))):
    name = os.path.basename(jp)[:-5]
    m = re.match(r"([AB])-(\w+?)-s(\d+)$", name)
    if not m:
        continue
    d = json.load(open(jp))
    folder = os.path.join(ACC, name)
    s = {}
    try:
        s = json.load(open(os.path.join(folder, "run", "run_plan_summary.json")))
    except Exception:  # noqa: BLE001
        pass
    ev = {}
    stall, cut_made_again = 0, 0
    try:
        for ln in open(os.path.join(folder, "run", "coordinator.jsonl"), errors="replace"):
            try:
                e = json.loads(ln)
            except ValueError:
                continue
            k = e.get("event")
            ev[k] = ev.get(k, 0) + 1
            if k == "rejoin_undone" and "nothing moved on" in str(e.get("why")):
                stall += 1
    except OSError:
        pass
    th, vr = s.get("turn_heading") or {}, s.get("visit_result") or {}
    tr = d.get("truth") or {}
    pts = s.get("points") or []
    asked_stop = None
    try:
        asked_stop = float(json.load(open(os.path.join(folder, "case.json")))["options"].get("dwell", 5))
    except Exception:  # noqa: BLE001
        asked_stop = 5.0
    short = [p for p in pts if p.get("dwell_s") is not None and float(p["dwell_s"]) < asked_stop - 0.3]
    asked = d.get("asked_total") or sum((d.get("asked") or {}).values())
    lines = [q for o in (vr.get("robots") or {}).values() for q in (o.get("missed") or [])]
    rows.append(dict(
        code="after" if m.group(1) == "A" else "before", case=m.group(2), seed=int(m.group(3)),
        result=d.get("result"), capped=os.path.exists(os.path.join(folder, "CAPPED.txt")), asked=asked,
        reached=d.get("reached_by_anyone"), false_credits=len(d.get("false_credits") or []),
        headline=vr.get("headline"), duration_s=d.get("duration_s"), planned_s=d.get("planned_s"),
        replans=d.get("replans"), robots_out=d.get("robots_out"), rejoins=d.get("rejoins"),
        held_again_nothing_moved_on=stall,
        stops_not_at_point=len(d.get("not_reached_stops") or []), retried=len(vr.get("retried") or []),
        missed_lines=len(lines), never_reached=len(d.get("never_reached") or []),
        short_stops_credited=len(short), stops_cut_written=len(s.get("stops_cut") or []) if "stops_cut" in s else None,
        heading_checks=th.get("checks"), heading_waited=th.get("waited"),
        heading_longest_wait_s=th.get("longest_wait_s"), heading_corrected=len(th.get("corrected") or []),
        yaw_jumps=len(th.get("yaw_jumps") or []),
        blind_recoveries=ev.get("recover_start", 0), blind_stops=ev.get("blind_stop", 0),
        closest_keepout_cm=tr.get("closest_middle_to_keepout_cm"), closest_edge_cm=tr.get("closest_middle_to_edge_cm"),
        closest_robots_cm=tr.get("closest_middles_cm"), contact=(d.get("sim") or {}).get("contact")
        if isinstance(d.get("sim"), dict) else None,
        time_limit_s=next((None for _ in []), None)))
os.makedirs(OUT, exist_ok=True)
with open(os.path.join(OUT, "runs.jsonl"), "w") as f:
    for r in rows:
        f.write(json.dumps(r) + "\n")


def fmt(v, nd=0):
    if v is None:
        return "-"
    if isinstance(v, bool):
        return "yes" if v else "no"
    if isinstance(v, float):
        return ("%." + str(nd) + "f") % v
    return str(v)


head = ["Case", "Seed", "Code", "Points reached of asked", "Last line", "Run time (s)", "Re-plans", "Times held out",
        "Held again for \"nothing moved on\"", "Stops not at the point / tried again", "Short stops credited",
        "Heading checks: waited / corrected", "Nearest keep-out / edge (cm)"]
out = ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
for case in ORDER:
    for seed in sorted({r["seed"] for r in rows if r["case"] == case}):
        for code in ("before", "after"):
            for r in [x for x in rows if x["case"] == case and x["seed"] == seed and x["code"] == code]:
                last = "done" if (r["headline"] or "").startswith("Done") or (r["headline"] is None and r["result"] == "done") \
                    else (r["headline"] or str(r["result"]))
                if r["capped"]:
                    last = "stopped by the runner (%s)" % last
                out.append("| %s | %d | %s | %s of %s | %s | %s | %s | %s | %s | %s / %s | %s | %s: %s / %s | %s / %s |" % (
                    WORDS.get(case, case), seed, code, fmt(r["reached"]), fmt(r["asked"]), last, fmt(r["duration_s"]),
                    fmt(r["replans"]), fmt(r["robots_out"]), fmt(r["held_again_nothing_moved_on"]),
                    fmt(r["stops_not_at_point"]), fmt(r["retried"]), fmt(r["short_stops_credited"]),
                    fmt(r["heading_checks"]), fmt(r["heading_waited"]), fmt(r["heading_corrected"]),
                    fmt(r["closest_keepout_cm"], 1), fmt(r["closest_edge_cm"], 1)))
open(os.path.join(OUT, "table.md"), "w").write("\n".join(out) + "\n")
print("\n".join(out))
