#!/usr/bin/env python3
# 16 Dec 2026 school runs (Jay-Sun's loop experiment): per-run metrics. Read only. v1 2026-12-17.
# Driving metric as /home/claude/work/weekly/drive_compare.py v2: robot's OWN wheels (raw.csv), speed v_cms/10.8, turn w_dps/1.08;
# standing = speed < 1 cm/s and turn < 4 deg/s; stand = >= 0.5 s standing (blips < 0.3 s merged); raw-row gap > 1 s = a stand.
import csv, json, glob, os, math, statistics as st, collections, sys
B = "/home/claude/work/jay16"
def pct(v, p):
    v = sorted(v); 
    if not v: return None
    k = (len(v) - 1) * p / 100.0; f = int(k); c = min(f + 1, len(v) - 1)
    return v[f] + (v[c] - v[f]) * (k - f)
OUT = {}
for d in sorted(glob.glob(B + "/2026*")):
    n = os.path.basename(d)[9:15]; R = d + "/run"
    if not os.path.exists(R + "/raw.csv"): continue
    o = OUT[n] = {}
    ev = [json.loads(l) for l in open(R + "/coordinator.jsonl") if l.startswith("{")]
    ls = [e for e in ev if e["event"] == "labelled_step"]
    t0 = (ls[0]["t"] - ls[0]["t_run"]) if ls else None
    t_end = max(e["t"] for e in ev)
    o["t0"] = t0
    # ---- raw rows
    rows = []
    with open(R + "/raw.csv") as f:
        rr = csv.reader(f); ix = {k: i for i, k in enumerate(next(rr))}
        for q in rr:
            try:
                rows.append((float(q[1]), float(q[ix["v_cms"]]) / 10.8, float(q[ix["w_dps"]]) / 1.08, float(q[ix["roll_deg"]]),
                             float(q[ix["pitch_deg"]]), int(float(q[ix["battery"]])), int(float(q[ix["lifted"]])), q[2],
                             float(q[ix["dbot_cm"]]), float(q[ix["az"]])))
            except (ValueError, IndexError): pass
    rows.sort()
    o["raw_rows"] = len(rows)
    if t0 is None or len(rows) < 100:
        o["battery"] = (rows[0][5], rows[-1][5]) if rows else None; continue
    Rr = [r for r in rows if r[0] >= t0]
    o["battery"] = (Rr[0][5], Rr[-1][5]); o["span_s"] = round(Rr[-1][0] - Rr[0][0])
    gaps = [(b[0] - a[0], a[0] - t0) for a, b in zip(Rr, Rr[1:]) if b[0] - a[0] > 1.0]
    o["rowgaps_gt1s"] = len(gaps); o["rowgap_max_s"] = round(max([g[0] for g in gaps] or [0]), 1); o["rowgap_total_s"] = round(sum(g[0] for g in gaps), 1)
    o["rowgaps_list"] = [(round(g[1]), round(g[0], 1)) for g in gaps][:60]
    o["lifted_rows"] = sum(r[6] for r in Rr)
    # tilt: deviation of roll/pitch from the run median, > 4 deg, lasting >= 0.3 s
    rm = st.median(r[3] for r in Rr); pm = st.median(r[4] for r in Rr)
    tilt = []; cur = None
    for r in Rr:
        dv = max(abs(((r[3] - rm + 180) % 360) - 180), abs(((r[4] - pm + 180) % 360) - 180))
        if dv > 4:
            cur = [r[0], r[0], dv] if cur is None else [cur[0], r[0], max(cur[2], dv)]
        elif cur is not None:
            if r[0] - cur[1] > 0.3:
                if cur[1] - cur[0] >= 0.3: tilt.append((round(cur[0] - t0, 1), round(cur[1] - cur[0], 2), round(cur[2], 1)))
                cur = None
    o["tilt_events_gt4deg_0.3s"] = tilt[:10]; o["tilt_max_dev_deg"] = round(max(max(abs(((r[3]-rm+180)%360)-180), abs(((r[4]-pm+180)%360)-180)) for r in Rr), 1)
    o["dbot_max_cm"] = max(r[8] for r in Rr)
    # ---- driving continuity
    drv = mov = tot = 0.0; stands = []; cur = None; mvs = None
    for a, b in zip(Rr, Rr[1:]):
        dt = min(b[0] - a[0], 0.5); tot += dt
        if abs(a[1]) >= 1: drv += dt
        if abs(a[1]) >= 1 or abs(a[2]) >= 4: mov += dt
        still = abs(a[1]) < 1 and abs(a[2]) < 4 or (b[0] - a[0]) > 1.0
        if still:
            cur = [a[0], b[0]] if cur is None else [cur[0], b[0]]; mvs = None
        elif cur is not None:
            mvs = a[0] if mvs is None else mvs
            if b[0] - mvs >= 0.3:
                if cur[1] - cur[0] >= 0.5: stands.append(tuple(cur))
                cur, mvs = None, None
    if cur and cur[1] - cur[0] >= 0.5: stands.append(tuple(cur))
    edges = [Rr[0][0]] + [x for s in stands for x in s] + [Rr[-1][0]]
    drives = [edges[i + 1] - edges[i] for i in range(0, len(edges) - 1, 2)]; drives = [g for g in drives if g > 0.3]
    span = Rr[-1][0] - Rr[0][0]
    # classify each stand: planned (a visit-point arrival, stops.csv, inside it or within 1 s), held (inside out..rejoin), other
    arr = []
    if os.path.exists(R + "/stops.csv"):
        for r in csv.DictReader(open(R + "/stops.csv")):
            arr.append((float(r["arrive_unix"]), float(r["dwell_end_unix"])))
    outs = []; cur_o = None
    for e in ev:
        if e["event"] == "robot_out": cur_o = e["t"] if cur_o is None else cur_o
        elif e["event"] == "robot_rejoined" and cur_o is not None: outs.append((cur_o, e["t"])); cur_o = None
    if cur_o is not None: outs.append((cur_o, t_end))
    turns = [(e["t"] - e.get("added_s", 0) - 1, e["t"] + 0.5) for e in ev if e["event"] == "turn_pause"]
    repl = [(e["t"] - e.get("cpu_s", 0) - 1.0, e["t"] + 1.0) for e in ev if e["event"] == "replan"]
    def hit(s, L): return any(s[0] <= b and s[1] >= a for a, b in L)
    cls = collections.Counter(); clst = collections.Counter()
    for s in stands:
        k = ("held" if hit(s, outs) else "planned point stop" if hit(s, [(a - 1, b + 1) for a, b in arr]) else
             "re-plan wait" if hit(s, repl) else "after-turn camera wait" if hit(s, turns) else "other")
        cls[k] += 1; clst[k] += s[1] - s[0]
    o["drive"] = dict(driving_pct=round(100 * drv / tot, 1), moving_pct=round(100 * mov / tot, 1), stands=len(stands),
                      stands_per_h=round(len(stands) * 3600 / span, 1), median_drive_s=round(st.median(drives), 1) if drives else 0,
                      longest_drive_s=round(max(drives), 1) if drives else 0, stand_s_median=round(st.median([s[1]-s[0] for s in stands]),1) if stands else 0,
                      stand_s_max=round(max([s[1]-s[0] for s in stands] or [0]),1))
    o["stand_kinds"] = {k: (cls[k], round(clst[k])) for k in cls}
    o["held_total_s"] = round(sum(b - a for a, b in outs)); o["held_n"] = len(outs)
    o["unplanned_stands_per_h"] = round((len(stands) - cls["planned point stop"]) * 3600 / span, 1)
    # ---- cam guard: own minus camera, along the robot's heading and across
    al = []; 
    for e in ev:
        if e["event"] == "cam_guard_reset" and e["d_cm"] > 2:
            dx, dy = e["own"][0] - e["cam"][0], e["own"][1] - e["cam"][1]; th = math.radians(e["own"][2])
            al.append((round(e["t"] - t0), round(dx * math.cos(th) + dy * math.sin(th), 1), round(-dx * math.sin(th) + dy * math.cos(th), 1),
                       round(e["cam"][0]), round(e["cam"][1])))
    o["camguard_along_cross"] = al
    # ---- pi
    P = list(csv.DictReader(open(d + "/pi_monitor.csv")))
    def col(k):
        v = []
        for r in P:
            try:
                if float(r["t"]) >= t0: v.append(float(r[k]))
            except (ValueError, KeyError, TypeError): pass
        return v
    o["pi"] = dict(temp_med=pct(col("temp_c"), 50), temp_max=max(col("temp_c") or [0]),
                   throttled_now_pct=round(100 * sum(1 for r in P if (r.get("throttle_now") or "").strip()) / max(1, len(P))),
                   core_med=[pct(col("core%d" % i), 50) for i in range(4)], load1_med=pct(col("load1"), 50),
                   lag_over_med=pct(col("lag_overhead_s"), 50), lag_over_p95=pct(col("lag_overhead_s"), 95),
                   lag_side_med=pct(col("lag_side_s"), 50), lag_side_p95=pct(col("lag_side_s"), 95),
                   det_ms_p50=pct(col("det_ms_p50"), 50), det_ms_p95=pct(col("det_ms_p95"), 50), loop_period_ms=pct(col("loop_period_ms"), 50),
                   loop_work_p95=pct(col("loop_work_ms_p95"), 50), disk_free_min=min(col("disk_free_gb") or [0]), mem_min=min(col("mem_avail_mb") or [0]))
    # ---- clock sync
    C = list(csv.DictReader(open(R + "/clock_sync.csv")))
    try:
        rtt = [float(r["rtt_ms"]) for r in C]; off = [float(r["offset_s"]) for r in C if r["boot"] == C[-1]["boot"]]
        o["clock"] = dict(n=len(C), rtt_med=pct(rtt, 50), rtt_p95=pct(rtt, 95), rtt_max=max(rtt), offset_spread_ms=round(1000 * (max(off) - min(off)), 1))
    except Exception as e: o["clock"] = str(e)
    wd = [int(r["wifi_dbm"]) for r in csv.DictReader(open(R + "/runinfo.csv"))]; o["wifi_dbm"] = (min(wd), max(wd)) if wd else None
    # ---- stop accuracy
    msf = d + "/mission_summary.json"
    if os.path.exists(msf):
        ms = json.load(open(msf)); pts = ms["points"] + ms["points_not_reached"]
        cam = [p for p in pts if p.get("miss_cm") is not None and "odometry only" not in (p.get("source") or "")]
        mi = [p["miss_cm"] for p in cam]; mr = [p["miss_cm"] for p in cam if p.get("reached")]
        o["stops"] = dict(n_all=len(pts), n_cam=len(mi), med=pct(mi, 50), p95=pct(mi, 95), max=max(mi or [0]),
                          n_reached=len(mr), med_reached=pct(mr, 50), p95_reached=pct(mr, 95),
                          not_reached=len(ms["points_not_reached"]), odo_only=len(pts) - len(cam),
                          by_point={k: (len(v), round(pct(v, 50), 1), round(pct(v, 95), 1)) for k, v in
                                    ((k, [p["miss_cm"] for p in cam if p["point"] == k]) for k in sorted(set(p["point"] for p in cam)))})
        o["miss_list"] = [(p["point"][-3:], p["miss_cm"], bool(p.get("reached")), (p.get("source") or "")[:22]) for p in cam]
        o["line_check"] = ms.get("line_check"); o["camera"] = ms.get("camera")
json.dump(OUT, open(B + "/analysis/metrics.json", "w"), indent=1, default=str)
for n, o in OUT.items():
    print("=====", n)
    for k, v in o.items():
        if k in ("miss_list", "rowgaps_list"): continue
        print("  ", k, json.dumps(v, default=str)[:900])
