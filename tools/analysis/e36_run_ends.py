#!/usr/bin/env python3
"""e36: what happened at the end of each Visit points run (logs only).

Version 2026-12-17e36. Changelog:
  2026-12-17e36  first version: for each run folder, the result, the robot's battery (raw.csv), its longest silence
                 (gap between records heard), its restarts (boot IDs), WiFi strength, the Pi's heat and picture lag,
                 how often the robot was held and rejoined, and which build's wording the run printed.

Usage: python3 e36_run_ends.py <run folder> [<run folder> ...] [--json out.json]
Reads only; writes the optional JSON.
"""
import csv, json, os, re, sys

VERSION = "2026-12-17e36"


def run_row(d):
    row = {"run": os.path.basename(d.rstrip("/"))[9:15]}
    try:
        s = json.load(open(os.path.join(d, "mission_summary.json")))
    except (OSError, ValueError):
        s = {}
    row["result"] = s.get("result", "(no summary: the start did not finish)")
    row["duration_s"] = s.get("duration_s")
    row["points_reached"] = len(s.get("reached") or []) if isinstance(s.get("reached"), list) else None
    # robot records heard
    ts, bat, boots = [], [], []
    p = os.path.join(d, "run", "raw.csv")
    if os.path.exists(p):
        with open(p, newline="") as f:
            r = csv.reader(f)
            h = next(r, None) or []
            it, ib, irun = h.index("t_recv"), h.index("battery"), h.index("run")
            for q in r:
                try:
                    ts.append(float(q[it])); bat.append(int(float(q[ib])))
                except (ValueError, IndexError):
                    continue
                b = q[irun].split("-")[0]
                if not boots or boots[-1] != b:
                    boots.append(b)
    if ts:
        gaps = [(ts[i + 1] - ts[i], ts[i]) for i in range(len(ts) - 1)]
        g = max(gaps) if gaps else (0.0, ts[0])
        row.update(battery_start=bat[0], battery_end=bat[-1], battery_min=min(bat), raw_rows=len(ts),
                   longest_silence_s=round(g[0], 1), longest_silence_at_s=round(g[1] - ts[0]),
                   silence_last_120s=round(max([x for x, t in gaps if t >= ts[-1] - 120.0] or [0.0]), 1),
                   boots=boots)
    # every record source: the last time anything was heard before the run's end
    wifi = []
    p = os.path.join(d, "run", "messages.csv")
    if os.path.exists(p):
        for line in open(p, errors="replace"):
            m = re.search(r"WiFi (-?\d+) dBm", line)
            if m:
                wifi.append(int(m.group(1)))
    if wifi:
        row.update(wifi_dbm_median=sorted(wifi)[len(wifi) // 2], wifi_dbm_worst=min(wifi))
    ev = {}
    t_end = t0 = None
    p = os.path.join(d, "run", "coordinator.jsonl")
    if os.path.exists(p):
        for line in open(p, errors="replace"):
            try:
                e = json.loads(line)
            except ValueError:
                continue
            t0 = t0 or e.get("t")
            t_end = e.get("t") or t_end
            k = e.get("event")
            ev[k] = ev.get(k, 0) + 1
            if k == "robot_out":
                row.setdefault("outs", []).append((round(e["t"] - t0), e.get("why")))
            if k == "rejoin_undone":
                row["stall_rule"] = e.get("rule") or "fixed 20 s (no rule field: before e24b)"
    row.update(held=ev.get("robot_out", 0), rejoined=ev.get("robot_rejoined", 0), stall_holds=ev.get("rejoin_undone", 0),
               cam_guard=ev.get("cam_guard_start", 0), replans=ev.get("replan", 0))
    if ts and t_end:
        row["last_heard_before_end_s"] = round(t_end - ts[-1], 1)
    temp, lag, thr = [], [], 0
    p = os.path.join(d, "pi_monitor.csv")
    if os.path.exists(p):
        for q in csv.DictReader(open(p, newline="")):
            try:
                temp.append(float(q["temp_c"]))
                if float(q["lag_overhead_s"]) < 600:
                    lag.append(float(q["lag_overhead_s"]))
            except (ValueError, KeyError, TypeError):
                continue
            thr += 1 if (q.get("throttle_now") or "").strip() else 0
    if temp:
        temp.sort(); lag.sort()
        row.update(pi_temp_median=temp[len(temp) // 2], pi_temp_max=temp[-1], pi_rows=len(temp), pi_throttled_rows=thr,
                   lag_median_s=round(lag[len(lag) // 2], 2) if lag else None,
                   lag_p95_s=round(lag[int(0.95 * (len(lag) - 1))], 2) if lag else None)
    p = os.path.join(d, "run_plan_stdout.txt")
    if os.path.exists(p):
        txt = open(p, errors="replace").read()
        row["prints_ended_line"] = "Ended:" in txt          # e24's points ledger line
        m = re.search(r"Pi's card: ([\d.]+) GB free", txt)
        row["card_free_gb"] = float(m.group(1)) if m else None
    return row


def main(argv):
    out = None
    if "--json" in argv:
        i = argv.index("--json"); out = argv[i + 1]; argv = argv[:i] + argv[i + 2:]
    rows = [run_row(d) for d in argv]
    cols = ["run", "duration_s", "held", "rejoined", "stall_holds", "battery_start", "battery_end", "longest_silence_s",
            "silence_last_120s", "last_heard_before_end_s", "boots", "wifi_dbm_worst", "pi_temp_median", "lag_p95_s",
            "card_free_gb", "prints_ended_line", "result"]
    print(" | ".join(cols))
    for r in rows:
        print(" | ".join(str(r.get(c, "")) for c in cols))
    if out:
        json.dump(dict(version=VERSION, rows=rows), open(out, "w"), indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
