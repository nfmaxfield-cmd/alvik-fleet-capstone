#!/usr/bin/env python3
# Home run 14 Dec 2026 14:03 (20261214-140334-freeroam, e32, Right alone): software faults. Read only.
# usage: python3 -I faults_1214.py RUN_DIR [--json OUT.json]
# v1 2026-12-14: first version. Sections:
#   deadlock     the e32 heading-check deadlock: creeps that "wait for room to check its heading" (creep.csv), heading
#                re-sets / checks (events.csv), stages.csv rows at "crawl".
#   stall        Pi STALL calls (stalls.csv, events "STALL"), hard stops (breaks.csv).
#   stuck        each "stuck" halt (events.csv: wheels against camera over 3 s): the robot's own wheel travel over the
#                3 s before (raw.csv |v_cms| / 10.8, its own units) against each camera's net travel (camera_track.csv,
#                picture times), and the camera/wheel ratio at 300 random driving moments as a control (the camera
#                frame here is shrunk by the discovery's k, so the control ratio, not 1.0, is "it moved normally").
#                Moved = the camera ratio is at least half the control's.
#   identity     each identity out-and-back: the gap between its belief and the camera spot it doubted, the age of the
#                newest sighting from each camera at that moment, and the robot's own speed: the distance it drives in
#                that age; and what the test found (CORRECTED: how far its own pose was off).
#   contact      each contact halt and the time since the last identity correction.
#   discovery    the start discovery's scale, board, fits; the calibration saved at the start and logged at the end.
#   park         the battery park move: its target against the board the run used, and how it ended.
# Thresholds: 3 s = the run's STUCK_S; "half the control" CHOSEN (DOE: no, it only sorts the calls).
import sys, os, csv, json, math, bisect, random, re, statistics as st, collections

D = [a for a in sys.argv[1:] if not a.startswith("--")][0]
OUT = sys.argv[sys.argv.index("--json") + 1] if "--json" in sys.argv else None


def rd(f):
    p = os.path.join(D, f)
    return list(csv.DictReader(open(p))) if os.path.exists(p) else []


mo = rd("motion.csv")
t0 = min(float(r["t"]) for r in mo)
t1 = max(float(r["t"]) for r in mo)
ev = rd("events.csv")
for e in ev:
    e["t"] = float(e["t"])
O = {}
# ------------------------------------------------------------------ deadlock
cr = rd("creep.csv")
O["deadlock"] = dict(creeps=len(cr), creeps_waiting_for_heading_check=sum(1 for r in cr if r["why"].startswith("waits for room")),
                     heading_events=sum(1 for e in ev if "heading" in e["text"].lower() and e["kind"] not in ("discovery",)),
                     heading_resets=sum(1 for e in ev if e["kind"] == "off plan" and "heading re-set" in e["text"]),
                     stages_crawl=sum(1 for r in rd("stages.csv") if r["stage"] == "crawl"),
                     stages=[(round((float(r["t"]) - t0) / 60, 2), r["stage"], r["was"]) for r in rd("stages.csv")])
# ------------------------------------------------------------------ stall
O["stall"] = dict(stalls_csv=len(rd("stalls.csv")), stall_events=sum(1 for e in ev if e["kind"] == "STALL"),
                  hard_stops_breaks_csv=len(rd("breaks.csv")),
                  wheel_failed_events=sum(1 for e in ev if "WHEEL FAILED" in e["kind"]))
# ------------------------------------------------------------------ stuck
raw = []
with open(os.path.join(D, "raw.csv")) as f:
    for r in csv.DictReader(f):
        try:
            raw.append((float(r["t_recv"]), abs(float(r["v_cms"])) / 10.8))
        except ValueError:
            pass
raw.sort()
rt = [z[0] for z in raw]
cam = collections.defaultdict(list)
for r in rd("camera_track.csv"):
    cam[r["cam"]].append((float(r["t"]), float(r["x_cm"]), float(r["y_cm"])))
for c in cam:
    cam[c].sort()
ct = {c: [z[0] for z in v] for c, v in cam.items()}


def wheels(a, b):
    lo, hi = bisect.bisect_left(rt, a), bisect.bisect_right(rt, b)
    return sum(z[1] * min(0.2, z2[0] - z[0]) for z, z2 in zip(raw[lo:hi], raw[lo + 1:hi]))


def cam_net(c, a, b):
    lo, hi = bisect.bisect_left(ct[c], a), bisect.bisect_right(ct[c], b)
    s = cam[c][lo:hi]
    if len(s) < 2:
        return None
    return math.dist(s[0][1:], s[-1][1:]) / max(1e-3, (s[-1][0] - s[0][0])) * (b - a)


random.seed(1)
ctrl = collections.defaultdict(list)
for _ in range(300):
    t = random.uniform(t0 + 60, t1 - 60)
    w = wheels(t - 3, t)
    if w < 15:
        continue
    for c in ("side", "overhead"):
        n = cam_net(c, t - 3, t)
        if n is not None:
            ctrl[c].append(n / w)
cr_ = {c: st.median(v) for c, v in ctrl.items()}
stuck = []
for e in ev:
    if e["kind"] != "stuck":
        continue
    te = e["t"]
    w = wheels(te - 3, te)
    row = dict(min=round((te - t0) / 60, 2), says=e["text"][:90], wheels_cm=round(w, 1))
    mv = []
    for c in ("side", "overhead"):
        n = cam_net(c, te - 3.25, te - 0.25)
        row[c + "_cm"] = None if n is None else round(n, 1)
        if n is not None and w > 0:
            mv.append(n / w >= 0.5 * cr_[c])
    row["camera_saw_it_move"] = any(mv)
    stuck.append(row)
O["stuck"] = dict(n=len(stuck), camera_saw_it_move=sum(1 for s in stuck if s["camera_saw_it_move"]),
                  control_camera_over_wheels={c: round(v, 2) for c, v in cr_.items()}, calls=stuck)
# ------------------------------------------------------------------ identity drives
fol = [(float(r["t_recv"]), r) for r in rd("follow.csv") if r["state"] != "nopose"]
fot = [z[0] for z in fol]
ids = []
corr = [e for e in ev if e["kind"] == "CORRECTED"]
for e in ev:
    if e["kind"] != "identity drive":
        continue
    te = e["t"]
    m = re.findall(r"([0-9.]+), ([0-9.]+)", e["text"])
    gap = math.dist(tuple(map(float, m[0])), tuple(map(float, m[1])))
    lo, hi = bisect.bisect_left(rt, te - 1.0), bisect.bisect_right(rt, te)
    sp = st.median([z[1] for z in raw[lo:hi]]) if hi > lo else None
    ages = {}
    for c in ("side", "overhead"):
        lo = bisect.bisect_right(ct[c], te) - 1
        ages[c] = round(te - cam[c][lo][0], 2) if lo >= 0 else None
    nxt = [c for c in corr if te <= c["t"] <= te + 30]
    off = re.search(r"its own pose was ([0-9.]+) cm off", nxt[0]["text"]) if nxt else None
    ids.append(dict(min=round((te - t0) / 60, 2), gap_cm=round(gap, 1), at=m[0], speed_cms=round(sp, 1) if sp else None,
                    newest_sighting_age_s=ages,
                    drive_in_newest_side_age_cm=round(sp * ages["side"], 1) if sp and ages["side"] is not None else None,
                    found_own_pose_off_cm=float(off.group(1)) if off else None,
                    took_s=round(nxt[0]["t"] - te, 1) if nxt else None))
O["identity_drives"] = ids
# ------------------------------------------------------------------ contacts
cont = []
for e in ev:
    if e["kind"] == "contact":
        prev = [c["t"] for c in corr if c["t"] <= e["t"]]
        cont.append(dict(min=round((e["t"] - t0) / 60, 2), text=e["text"][:80],
                         s_since_identity_correction=round(e["t"] - prev[-1], 1) if prev else None))
O["contacts"] = cont
# ------------------------------------------------------------------ discovery, calibration
dj = json.load(open(os.path.join(D, "discovery.json")))
O["discovery"] = {k: dj.get(k) for k in ("scale", "scale_se", "k_used", "board", "board_found", "fits", "say", "clock_s")}
O["discovery"]["robot_turn_cam_vs_own"] = {n: (r.get("cam_turn"), r.get("own_turn")) for n, r in dj["robots"].items()}
O["calibration_events"] = [(round((e["t"] - t0) / 60, 2), e["kind"], e["text"][:200]) for e in ev
                           if e["kind"] in ("calibration saved", "calibration", "arc calibration")]
O["calibration_end"] = [{k: r[k] for k in ("param", "new", "sd", "now", "n")} for r in rd("calibration_end.csv")]
cl = rd("calib_learn.csv")
O["wheel_scale_learner"] = [(round((float(r["t"]) - t0) / 60, 1), float(r["wheel_scale"]), float(r["arc_d_scale"]),
                             float(r["gyro_scale"])) for r in cl[::max(1, len(cl) // 25)]]
# ------------------------------------------------------------------ park
pk = [m for m in rd("moves.csv") if m["kind"] == "park"]
bf = dj.get("board_found") if float(dj.get("k_used", 1) or 1) != 1 else dj.get("board")
O["park"] = []
for m in pk:
    x1, y1 = float(m["x1"]), float(m["y1"])
    O["park"].append(dict(min=round((float(m["t"]) - t0) / 60, 2), start=(m["x0"], m["y0"]), target=(x1, y1),
                          length_cm=m["length_cm"], result=m["result"], board_used=bf,
                          target_past_board_cm=round(max(x1 - bf[2], y1 - bf[3], bf[0] - x1, bf[1] - y1), 1),
                          ended_at_camera=(m["cam_x"], m["cam_y"])))
O["edge_events"] = [(round((e["t"] - t0) / 60, 2), e["kind"], e["text"][:160]) for e in ev
                    if e["kind"] in ("front stop", "drop felt", "keep-out", "out", "parking")]
O["edge_csv"] = rd("edge.csv")
O["other_counts"] = dict(collections.Counter(e["kind"] for e in ev if e["kind"] in (
    "lost report", "lost", "seen again", "not where it stood", "re-measure", "dodge", "floor, not an obstacle")))
O["identity_csv"] = rd("identity.csv")
if OUT:
    json.dump(O, open(OUT, "w"), indent=1)
for k, v in O.items():
    if isinstance(v, dict) and "calls" in v:
        print(k, json.dumps({a: b for a, b in v.items() if a != "calls"}))
        for c in v["calls"]:
            print("   ", c)
    elif isinstance(v, list):
        print(k)
        for c in v:
            print("   ", c)
    else:
        print(k, json.dumps(v))
