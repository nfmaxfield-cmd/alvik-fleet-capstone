#!/usr/bin/env python3
"""What the 23 Nov scripts do not cover, for the 30 Nov 2026 school runs (and the same counts on 23 Nov for comparison).
Read-only on the data. Usage: python3 -I extra30.py <jayruns30 folder> <jayruns23 folder> <points.csv> [out.json]
Per run folder:
  rfid          any file named *rfid* (folder and its raw zip), any 'rfid' / 'jay-requested' word in the run's command
                line, and the sum of sources.csv 'other' (a position source beyond tags, lock, motion, lights, ml)
  holds         every 'robot_out' (why) with the time until the next 'robot_rejoined'; seconds held; rejoins
  rejoin_undone every "nothing moved on for N s after it rejoined": seconds since the rejoin, the step the robot was on
                (from step_sent / step_report), that step's own length and planned time, and whether the robot's own
                pose was moving (run/follow.csv, 0.6 s round the moment, over 3 cm/s [the 23 Nov report's number])
  tilt          every tilt trip: where (camera), the raw pitch in the 0.6 s before against the robot's standing pitch
                in that run (run/raw.csv), nearest listed point, keep-out and edge
  lost points   a dwell that started ('at point X' pause started) with no verdict after it (no point_confidence,
                point_not_reached, failure or skip for X before the next step): the camera's median place in the dwell
  words         counts of lines: "disagree by 0.0 cm", "nothing from the laptop", "THE PICTURE WENT DARK", the 900 s
                time limit, a second traceback after Ctrl+C; card space at the first and last pi_monitor.csv row
Pooled (both days): credited stops' distance from their point by camera (from the two digest JSON files made by
digest23.py), every re-plan's time, the Pi's temperature in every cpu.csv row while a plan ran.
  guard         every 'cam_guard_reset' (the run set a robot's pose from the camera after 1 s of disagreement): by place
                (over the 6 cm limit) or by heading only, and how far its own heading turned in the second before
Changelog: 2026-12-03 first version."""
import bisect, csv, json, math, os, re, sys, zipfile, collections, statistics as S

R30, R23, PTSF = sys.argv[1], sys.argv[2], sys.argv[3]
IN = 2.54
PTS = {r["id"]: (float(r["x_cm"]), float(r["y_cm"])) for r in csv.DictReader(open(PTSF))}
PTS["P09"] = (17 * IN, 57.5 * IN); PTS["P10"] = (33 * IN, 37.5 * IN)   # the site file's overrides (as digest23.py)
TABLE = (396.2, 167.6)
KEEP = {"middle outlet box": ((78.03, 32.97), (6.44, 6.94)), "zone 1 outlet plate": ((25.22, 33.0), (2.44, 6.62)),
        "zone 4 outlet plate": ((130.625, 33.0), (2.25, 6.62))}
RECT = {k: ((c[0] - s[0] / 2) * IN, (c[1] - s[1] / 2) * IN, (c[0] + s[0] / 2) * IN, (c[1] + s[1] / 2) * IN) for k, (c, s) in KEEP.items()}
MOVING = 3.0

def q(v, p):
    v = sorted(v); return v[int(p * (len(v) - 1))] if v else None
def rect_dist(x, y, r): return math.hypot(max(r[0] - x, 0, x - r[2]), max(r[1] - y, 0, y - r[3]))
def rows(p):
    if not os.path.exists(p): return []
    with open(p, newline="") as f: return list(csv.DictReader(f))
def jl(p):
    out = []
    if os.path.exists(p):
        for l in open(p, errors="replace"):
            try: out.append(json.loads(l))
            except ValueError: pass
    return out

def one(root, d):
    p = os.path.join(root, d); L = jl(os.path.join(p, "run", "coordinator.jsonl"))
    so = open(os.path.join(p, "run_plan_stdout.txt"), errors="replace").read() if os.path.exists(os.path.join(p, "run_plan_stdout.txt")) else ""
    R = {"run": d[:15], "clock": d[9:11] + ":" + d[11:13]}
    # ---- rfid
    names = [os.path.join(a, f) for a, _, fs in os.walk(p) for f in fs]
    zn = []
    for f in names:
        if f.endswith(".zip"):
            try: zn += zipfile.ZipFile(f).namelist()
            except Exception: pass
    cmd = {}
    try: cmd = json.load(open(os.path.join(p, "mission_cmd.json")))
    except Exception: pass
    argv = " ".join(str(x) for x in cmd.get("argv", []))
    other = 0
    for r in rows(os.path.join(p, "run", "sources.csv")):
        try: other += int(r["other"])
        except (ValueError, KeyError): pass
    R["rfid"] = {"files_named_rfid": [f for f in names + zn if "rfid" in os.path.basename(f).lower()],
                 "argv_has_rfid_or_jay_requested": bool(re.search(r"(?i)rfid|jay-requested", argv)),
                 "stdout_rfid_lines": len(re.findall(r"(?im)^.*\brfid\b.*(input|fix|source).*$", so)),
                 "sources_other_sum": other, "sources_rows": len(rows(os.path.join(p, "run", "sources.csv")))}
    t0 = next((e["t"] for e in L if e.get("event") == "message" and "plan plan-" in e.get("text", "") and "started" in e["text"]), None)
    R["drove"] = t0 is not None
    if t0 is None: return R
    t1 = L[-1]["t"]; R["plan_s"] = round(t1 - t0, 1)
    # ---- holds
    outs = [e for e in L if e.get("event") == "robot_out"]; rej = [e for e in L if e.get("event") == "robot_rejoined"]
    H = []; held = 0.0
    for o in outs:
        nx = next((r for r in rej if r["t"] > o["t"] and r["robot"] == o["robot"]), None)
        dur = (nx["t"] if nx else t1) - o["t"]; held += dur
        H.append({"t_run": round(o["t"] - t0, 1), "robot": o["robot"], "why": re.sub(r"\s+", " ", o["why"])[:110], "held_s": round(dur, 1), "rejoined": bool(nx)})
    R["holds"] = H; R["held_s"] = round(held, 1); R["held_pct"] = round(100 * held / (t1 - t0), 1); R["rejoins"] = len(rej)
    R["first_hold"] = H[0] if H else None
    # ---- rejoin_undone context
    sent = {}
    for e in L:
        if e.get("event") == "step_sent": sent[(e["robot"], e["id"])] = e["text"]
    own = collections.defaultdict(list)
    for r in rows(os.path.join(p, "run", "follow.csv")):
        try:
            if r["state"] != "nopose": own[r["robot"]].append((float(r["t_recv"]), float(r["x_cm"]), float(r["y_cm"])))
        except ValueError: pass
    ots = {k: [x[0] for x in v] for k, v in own.items()}
    def speed(rb, t):
        v = own.get(rb)
        if not v: return None
        a = v[min(max(bisect.bisect_left(ots[rb], t - 0.6), 0), len(v) - 1)]; b = v[min(max(bisect.bisect_left(ots[rb], t), 0), len(v) - 1)]
        return 0.0 if b[0] <= a[0] else math.hypot(b[1] - a[1], b[2] - a[2]) / (b[0] - a[0])
    U = []
    for u in [e for e in L if e.get("event") == "rejoin_undone"]:
        rb = u["robot"]; rj = max((r["t"] for r in rej if r["t"] < u["t"] and r["robot"] == rb), default=None)
        last_done = max((e["t"] for e in L if e.get("event") == "step_report" and e.get("state") == "done" and e["t"] < u["t"]), default=None)
        cur = None
        for e in L:
            if e["t"] >= u["t"]: break
            if e.get("event") == "step_report" and e["robot"] == rb:
                if e["state"] == "started": cur = e
                elif e["state"] in ("done", "failed", "halted") and cur and e["id"] == cur["id"]: cur = None
        txt = sent.get((rb, cur["id"])) if cur else None
        ln = tm = None; kind = None
        if txt:
            f = txt.split(); kind = f[2]
            if kind == "D":
                ln = math.hypot(float(f[5]) - float(f[3]), float(f[6]) - float(f[4])); tm = ln / float(f[8])
            elif kind == "W": tm = float(f[3]) / 1000.0
        replanning = [e for e in L if e.get("event") == "replan" and u["t"] - 25 < e["t"] <= u["t"]]
        sp = speed(rb, u["t"])
        U.append({"t_run": round(u["t"] - t0, 1), "since_rejoin_s": round(u["t"] - rj, 1) if rj else None,
                  "since_last_step_done_s": round(u["t"] - last_done, 1) if last_done else None,
                  "step_on": txt, "step_kind": kind, "step_len_cm": round(ln, 1) if ln else None, "step_planned_s": round(tm, 1) if tm else None,
                  "step_started_before_s": round(u["t"] - cur["t"], 1) if cur else None,
                  "own_speed_cms": round(sp, 1) if sp is not None else None, "moving": (sp or 0) > MOVING,
                  "replan_in_last_25s_cpu": [round(e["cpu_s"], 1) for e in replanning]})
    R["rejoin_undone"] = U
    # ---- tilt trips
    ct = collections.defaultdict(list)
    for r in rows(os.path.join(p, "run", "camera_track.csv")):
        try: ct[r["robot"]].append((float(r["t"]), float(r["x_cm"]), float(r["y_cm"])))
        except ValueError: pass
    raw = collections.defaultdict(list)
    trips = [e for e in L if e.get("event") == "trip"]
    if trips or True:
        for r in rows(os.path.join(p, "run", "raw.csv")):
            try: raw[r["robot"]].append((float(r["t_recv"]), float(r["pitch_deg"]), float(r["roll_deg"]), float(r["v_cms"]), float(r["w_dps"])))
            except (ValueError, KeyError): pass
    base = {}; R["tilt_rows"] = {}
    for rb, v in raw.items():
        st = [x for x in v if x[3] == 0 and x[4] == 0 and x[0] >= t0]
        if st:
            base[rb] = (S.median(x[1] for x in st), S.median(x[2] for x in st))
            rel = [math.hypot(x[1] - base[rb][0], x[2] - base[rb][1]) for x in v if x[0] >= t0]
            R["tilt_rows"][rb] = {"standing_pitch": round(base[rb][0], 2), "standing_roll": round(base[rb][1], 2), "rows": len(rel),
                                  "from_standing_p99": round(q(rel, 0.99), 2), "from_standing_max": round(max(rel), 2),
                                  "rows_3deg_or_more_from_standing": sum(x >= 3.0 for x in rel)}
    T = []
    for e in trips:
        rb = e["robot"]; c = e["obstacle"]["center"]
        fr = next((x for x in L if x.get("event") == "step_report" and x.get("state") == "failed" and abs(x["t"] - e["t"]) < 0.5), None)
        x, y = (fr["x"], fr["y"]) if fr else (c[0], c[1])
        cam = [k for k in ct.get(rb, []) if abs(k[0] - e["t"]) <= 0.5]
        if cam: x, y = S.median(k[1] for k in cam), S.median(k[2] for k in cam)
        w = [k for k in raw.get(rb, []) if e["t"] - 0.6 <= k[0] <= e["t"] + 0.1]
        pk = max((k[1] for k in w), default=None)
        npt = min(PTS, key=lambda k: math.hypot(PTS[k][0] - x, PTS[k][1] - y))
        T.append({"t_run": round(e["t"] - t0, 1), "robot": rb, "info": e.get("info"), "kind": e.get("kind"), "at": [round(x, 1), round(y, 1)], "by_camera": bool(cam),
                  "raw_pitch_peak": pk, "standing_pitch": round(base.get(rb, (0, 0))[0], 2), "rise_deg": round(pk - base[rb][0], 2) if pk is not None and rb in base else None,
                  "speed_cms_before": round(S.median(k[3] for k in w) / 10.0, 1) if w else None, "turn_dps_before": round(S.median(k[4] for k in w), 0) if w else None,
                  "nearest_point": npt, "nearest_point_cm": round(math.hypot(PTS[npt][0] - x, PTS[npt][1] - y), 1),
                  "nearest_keepout_cm": round(min(rect_dist(x, y, r) for r in RECT.values()), 1),
                  "nearest_edge_cm": round(min(x, y, TABLE[0] - x, TABLE[1] - y), 1), "kept_out_circle": [round(c[0], 1), round(c[1], 1), e["obstacle"].get("radius")]})
    R["tilt_trips"] = T
    # ---- lost points: a dwell started, no verdict
    LP = []
    try: dwell = float((cmd.get("args") or {}).get("visit_dwell_s") or 5.0)
    except (TypeError, ValueError): dwell = 5.0
    R["dwell_s"] = dwell
    for i, e in enumerate(L):
        if e.get("event") == "labelled_step" and e.get("phase") == "pause" and e.get("state") == "started" and e.get("label", "").startswith("at point "):
            pt = e["label"].replace("at point ", ""); verdict = None
            for x in L[i + 1:]:
                if x["t"] > e["t"] + dwell + 10: break
                if x.get("event") in ("point_confidence", "point_not_reached") and x.get("point", "").endswith(pt): verdict = x["event"]; break
                if x.get("event") == "labelled_step" and x.get("label") == e["label"] and x.get("state") in ("done", "failed"): verdict = "step " + x["state"]; break
                if x.get("event") in ("point_skipped", "point_deferred") and pt in json.dumps(x): verdict = x["event"]; break
                if x.get("event") in ("robot_out", "replan", "trip", "veer", "pause"): verdict = "cut by " + x["event"]; break
            if verdict is None:
                w = [(k[1], k[2]) for k in ct.get(e["robot"], []) if e["t"] <= k[0] <= e["t"] + dwell]
                cam = round(math.hypot(S.median(a for a, b in w) - PTS[pt][0], S.median(b for a, b in w) - PTS[pt][1]), 1) if w and pt in PTS else None
                later = any(x.get("event") == "point_confidence" and x.get("point", "").endswith(pt) and x.get("reached", True) for x in L[i + 1:])
                LP.append({"t_run": round(e["t"] - t0, 1), "robot": e["robot"], "point": pt, "camera_cm_from_point_in_dwell": cam, "camera_reads": len(w), "credited_later": later})
    R["lost_points"] = LP
    # ---- camera guard resets: was it the place or the heading, and was the robot turning?
    th = collections.defaultdict(list)
    for r in rows(os.path.join(p, "run", "follow.csv")):
        try:
            if r["state"] != "nopose": th[r["robot"]].append((float(r["t_recv"]), float(r["th_deg"]), r["state"]))
        except ValueError: pass
    tts = {k: [x[0] for x in v] for k, v in th.items()}
    G = []
    for e in L:
        if e.get("event") != "cam_guard_reset": continue
        rb = e["robot"]; v = th.get(rb) or []
        i0 = bisect.bisect_left(tts.get(rb, []), e["t"] - 1.0); i1 = bisect.bisect_left(tts.get(rb, []), e["t"])
        w = v[i0:i1]
        turned = abs(((w[-1][1] - w[0][1] + 180) % 360) - 180) if len(w) > 1 else None
        dh = abs(((e["cam"][2] - e["own"][2] + 180) % 360) - 180) if e["cam"][2] is not None else None
        last_pt = max((x["t"] for x in L if x.get("event") == "point_confidence" and x["t"] <= e["t"]), default=None)
        G.append({"t_run": round(e["t"] - t0, 1), "robot": rb, "d_cm": e["d_cm"], "by": "heading" if e["d_cm"] <= 6.0 else "place",
                  "cam_minus_own_heading_deg": round(dh, 1) if dh is not None else None, "own_heading_turned_in_last_s_deg": round(turned, 0) if turned is not None else None,
                  "s_after_a_point_credit": round(e["t"] - last_pt, 1) if last_pt else None, "n_in_minute": e.get("n")})
    R["cam_guard_resets"] = G
    R["cam_guard_starts"] = sum(1 for e in L if e.get("event") == "cam_guard_start")
    R["cam_guard_starts_heading_only"] = sum(1 for e in L if e.get("event") == "cam_guard_start" and e["d_cm"] <= 6.0)
    # ---- words and card
    live = so.split("plan plan-")[1] if "plan plan-" in so else ""
    R["words"] = {"disagree_by_0.0_cm": len(re.findall(r"disagree by 0\.0 cm", live)), "disagree_lines": len(re.findall(r"WARNING: \w+: camera and its own pose disagree", live)),
                  "nothing_from_the_laptop": len(re.findall(r"nothing from the laptop", live)), "picture_went_dark": len(re.findall(r"THE PICTURE WENT DARK", live)),
                  "time_limit_line": len(re.findall(r"the time limit \(", live)), "keyboard_interrupt_tracebacks": so.count("KeyboardInterrupt"),
                  "no_github_token": "No GitHub token" in so, "refit_started": "refit started in the background" in so,
                  "no_room_to_turn": len(re.findall(r"no room to turn", live)), "boxed_in": len(re.findall(r"boxed in", live))}
    R["exports"] = {f: os.path.exists(os.path.join(p, f)) for f in ("run/stops.csv", "run/camera_track.csv", "mission_summary.json", "pose_timeline.csv", "line_check.png")}
    pm = rows(os.path.join(p, "pi_monitor.csv"))
    def fl(r, k):
        try: return float(r[k])
        except (ValueError, KeyError, TypeError): return None
    R["card_gb"] = [fl(pm[0], "disk_free_gb"), fl(pm[-1], "disk_free_gb")] if pm else None
    R["temps"] = [fl(r, "temp_c") for r in rows(os.path.join(p, "cpu.csv")) if fl(r, "temp_c") is not None and t0 <= (fl(r, "t") or 0) <= t1]
    R["replans"] = [(e.get("points_planned"), round(e["cpu_s"], 2)) for e in L if e.get("event") == "replan"]
    R["first_plan_s"] = (lambda m: float(m.group(1)) if m else None)(re.search(r"planned in ([0-9.]+) s", so))
    R["robots"] = len(set(e["robot"] for e in L if e.get("event") == "step_sent"))
    # cumulative credited points against run time, and the held stretches (for the chart)
    R["credit_t"] = [round(e["t"] - t0, 1) for e in L if e.get("event") == "point_confidence" and e.get("reached", True)]
    R["hold_spans"] = [[h["t_run"], round(h["t_run"] + h["held_s"], 1)] for h in H]
    return R

out = {"30": [], "23": []}
for key, root in (("30", R30), ("23", R23)):
    for d in sorted(os.listdir(root)):
        if os.path.isdir(os.path.join(root, d)): out[key].append(one(root, d))

def show(R):
    print("==", R["run"], "drove" if R["drove"] else "did not drive", "| rfid:", R["rfid"])
    if not R["drove"]: return
    print("   plan %s s | held %s s (%s %%), %d holds, %d rejoins | first hold: %s" % (R["plan_s"], R["held_s"], R["held_pct"], len(R["holds"]), R["rejoins"], R["first_hold"]))
    for h in R["holds"]: print("      hold", h)
    for u in R["rejoin_undone"]: print("      undone", u)
    for t in R["tilt_trips"]: print("      trip", t)
    for g in R["cam_guard_resets"]: print("      guard", g)
    print("   guard starts", R["cam_guard_starts"], "heading only", R["cam_guard_starts_heading_only"])
    print("   tilt rows:", R["tilt_rows"]); print("   lost points:", R["lost_points"]); print("   words:", R["words"]); print("   exports:", R["exports"], "card", R["card_gb"])
for R in out["30"]: show(R)
print("\n---- 23 Nov, the same counts")
for R in out["23"]:
    if R["drove"]:
        print(R["clock"], "robots", R["robots"], "holds", len(R["holds"]), "held %", R["held_pct"], "rejoin_undone", len(R["rejoin_undone"]),
              [(u["since_last_step_done_s"], u["step_kind"], u["step_len_cm"], u["moving"]) for u in R["rejoin_undone"]], "tilt trips", [(t["info"], t["at"], t["rise_deg"]) for t in R["tilt_trips"]],
              "lost", [(l["point"], l["camera_cm_from_point_in_dwell"]) for l in R["lost_points"]], "guard resets by heading/place", (sum(g["by"] == "heading" for g in R["cam_guard_resets"]), sum(g["by"] == "place" for g in R["cam_guard_resets"])), "of them turning", sum(1 for g in R["cam_guard_resets"] if g["by"] == "heading" and (g["own_heading_turned_in_last_s_deg"] or 0) >= 20), "0.0 cm", R["words"]["disagree_by_0.0_cm"], "watchdog", R["words"]["nothing_from_the_laptop"], "card", R["card_gb"])
    else: print(R["clock"], "did not drive; rfid", R["rfid"]["files_named_rfid"], R["rfid"]["argv_has_rfid_or_jay_requested"])
# ---- pooled
pool = {}
for key in ("30", "23"):
    v = [R for R in out[key] if R["drove"]]
    temps = [t for R in v for t in R["temps"]]; rp = [c for R in v for _, c in R["replans"]]
    pool[key] = {"runs_drove": len(v), "plan_min": round(sum(R["plan_s"] for R in v) / 60, 1), "temp_rows": len(temps), "temp_median": S.median(temps), "temp_p95": q(temps, 0.95), "temp_max": max(temps), "temp_min": min(temps),
                 "replans": len(rp), "replan_median": round(S.median(rp), 2), "replan_p95": round(q(rp, 0.95), 2), "replan_max": max(rp), "replans_over_2s": sum(x > 2.0 for x in rp),
                 "first_plans": [R["first_plan_s"] for R in v], "tilt_trips": sum(len(R["tilt_trips"]) for R in v), "rejoin_undone": sum(len(R["rejoin_undone"]) for R in v),
                 "lost_points": sum(len(R["lost_points"]) for R in v), "guard_resets_heading": sum(g["by"] == "heading" for R in v for g in R["cam_guard_resets"]), "guard_resets_place": sum(g["by"] == "place" for R in v for g in R["cam_guard_resets"]),
                 "guard_resets_heading_turning": sum(1 for R in v for g in R["cam_guard_resets"] if g["by"] == "heading" and (g["own_heading_turned_in_last_s_deg"] or 0) >= 20),
                 "held_min": round(sum(R["held_s"] for R in v) / 60, 1), "rfid_files": sum(len(R["rfid"]["files_named_rfid"]) for R in out[key]),
                 "rfid_argv": sum(R["rfid"]["argv_has_rfid_or_jay_requested"] for R in out[key]), "sources_other": sum(R["rfid"]["sources_other_sum"] for R in out[key])}
temps = [t for key in ("30", "23") for R in out[key] if R["drove"] for t in R["temps"]]
rp = [c for key in ("30", "23") for R in out[key] if R["drove"] for _, c in R["replans"]]
pool["both"] = {"temp_rows": len(temps), "temp_median": S.median(temps), "temp_p95": q(temps, 0.95), "temp_max": max(temps), "replans": len(rp), "replan_median": round(S.median(rp), 2),
                "replan_p95": round(q(rp, 0.95), 2), "replan_max": max(rp), "replans_over_2s": sum(x > 2.0 for x in rp)}
out["pool"] = pool
print("\n---- pooled"); print(json.dumps(pool, indent=1))
for R in out["30"] + out["23"]: R.pop("temps", None)
if len(sys.argv) > 4: json.dump(out, open(sys.argv[4], "w"), indent=1)
