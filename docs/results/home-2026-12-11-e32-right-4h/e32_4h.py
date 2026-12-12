#!/usr/bin/env python3
# Home free roam 11 Dec 2026 19:05 (20261211-190551-freeroam): software e32 (branch e32, 1d45c2b), firmware 2026-12-11e32,
# Right alone for 4 h (time cap). What changes over the hours, and what each e32 feature did on the real board. Read only.
# usage: python3 -I e32_4h.py RUN_DIR [--json OUT.json] [--clockfit solo_analysis.json]
# v1 2026-12-11: first version.
#   windows   per 30 min from the first motion.csv row (the roam start):
#             driving / turning on the spot from the robot's OWN wheels (raw.csv, ~35 rows/s: true speed = v_cms / 10.8,
#             turn = w_dps / 1.08; driving = 1 cm/s or more, turning = under 1 cm/s and 4 deg/s or more: the run's own
#             motion_row thresholds); stands = standing stretches of 0.5 s or more with moving blips under 0.3 s merged
#             (as stops_e29.py; both CHOSEN, DOE: no, they only sort rows); longest drive = longest stretch between stands;
#             time by kind of move (moves.csv dur_s): roaming (route / lane / join / crawl / loop / menu pieces), escape,
#             heading-check creeps and self-rescue (creep, creep back, rescue *), other;
#             events per window (slip, off plan, STALL, hard stops = breaks.csv, heading re-sets);
#             Pi: temperature median / max, planner pass p95 median, throttled rows (pi_monitor.csv);
#             battery %/h (battery.csv first and last reading in the window);
#             wheel balance on straight driving rows (true speed 3 cm/s or more, turn under 3 deg/s): median of
#             (left rpm - right rpm) / mean, %; and the run's own wheel check ratio (wheels.csv) median / min.
#   accuracy  per 10 min, each camera's sightings (camera_track.csv) read as the run read them (stamp minus the ONE
#             camera clock in force then, camera.csv clock_applied_s, plus the camera's own offset in force then,
#             events.csv "camera clock"), against the robot's own fused pose (follow.csv on t_recv): share within half
#             a body (4.75 cm), all sightings.
#   clock     per 10 min: the overhead offset the run applied (median over the window, events.csv) against the measured
#             overhead-minus-side shift (solo_analysis.json clock_fit, per 60 s window, median over the window); the one
#             camera clock (camera.csv clock_applied_s and clock_seen_s).
#   stalls    each STALL (stalls.csv): both wheels' rpm, the gyro's turn rate and what a pivot on the stopped wheel would
#             give (track 8.9 cm, firmware setDrive; wheel 3.4 cm: Alvik drawing, CHOSEN, DOE: no), how long the
#             stopped wheel read 0 before the call, whether it had turned backwards first, and what the planned piece
#             commanded for that wheel (curvature x half track): the firmware's own commanded wheel speed is not logged.
#   phase     the first heading-check deadlock: from the off-plan heading re-set after which every creep says "waits
#             for room to check its heading" to the end.
import sys, os, csv, json, math, bisect, re, collections, statistics as st

D = [a for a in sys.argv[1:] if not a.startswith("--")][0]
OUT = sys.argv[sys.argv.index("--json") + 1] if "--json" in sys.argv else None
CF = sys.argv[sys.argv.index("--clockfit") + 1] if "--clockfit" in sys.argv else None
HALF_BODY, WIN, AWIN = 4.75, 1800.0, 600.0
TRACK, WHEEL_D = 8.9, 3.4
ROAM = ("route", "lane join", "loop", "menu")


def rd(f):
    p = os.path.join(D, f)
    return list(csv.DictReader(open(p))) if os.path.exists(p) else []


def q(v, p):
    v = sorted(v)
    return v[min(len(v) - 1, int(p * (len(v) - 1)))] if v else None


def r1(x, n=1):
    return None if x is None else round(x, n)


mo = rd("motion.csv")
t0 = min(float(r["t"]) for r in mo)
t1 = max(float(r["t"]) for r in mo)
NW = int(math.ceil((t1 - t0) / WIN))
OUTD = {"run": os.path.basename(D.rstrip("/")), "t0": t0, "span_s": round(t1 - t0, 1)}

# ---------------------------------------------------------------- raw rows
raw = []
with open(os.path.join(D, "raw.csv")) as f:
    rr = csv.reader(f)
    ix = {k: i for i, k in enumerate(next(rr))}
    for r in rr:
        try:
            raw.append((float(r[1]), float(r[ix["v_cms"]]) / 10.8, float(r[ix["w_dps"]]) / 1.08,
                        float(r[ix["wl_rpm"]]), float(r[ix["wr_rpm"]])))
        except (ValueError, IndexError):
            pass
raw.sort()
raw = [z for z in raw if t0 <= z[0] <= t1]
rt = [z[0] for z in raw]

# stands over the whole run (stretches of standing rows >= 0.5 s, blips < 0.3 s merged)
stands, cur, last_still = [], None, None
mv_since = None
for a, b in zip(raw, raw[1:]):
    still = abs(a[1]) < 1.0 and abs(a[2]) < 4.0
    if still:
        if cur is None:
            cur = [a[0], b[0]]
        else:
            cur[1] = b[0]
        mv_since = None
    else:
        if cur is not None:
            if mv_since is None:
                mv_since = a[0]
            if b[0] - mv_since >= 0.3:
                if cur[1] - cur[0] >= 0.5:
                    stands.append(tuple(cur))
                cur, mv_since = None, None
if cur is not None and cur[1] - cur[0] >= 0.5:
    stands.append(tuple(cur))


def win_of(t, w=WIN):
    return int((t - t0) // w)


W = [dict(window="%d-%d min" % (i * 30, i * 30 + 30)) for i in range(NW)]
for i in range(NW):
    a, b = t0 + i * WIN, min(t1, t0 + (i + 1) * WIN)
    lo, hi = bisect.bisect_left(rt, a), bisect.bisect_right(rt, b)
    dr = tu = 0.0
    sp, bal = [], []
    for z, z2 in zip(raw[lo:hi], raw[lo + 1:hi]):
        dt = min(0.5, z2[0] - z[0])
        if abs(z[1]) >= 1.0:
            dr += dt
            sp.append(abs(z[1]))
        elif abs(z[2]) >= 4.0:
            tu += dt
        if abs(z[1]) >= 3.0 and abs(z[2]) < 3.0 and abs(z[3]) + abs(z[4]) > 10:
            bal.append(100.0 * (abs(z[3]) - abs(z[4])) / (0.5 * (abs(z[3]) + abs(z[4]))))
    span = b - a
    ss = [s for s in stands if a <= s[0] < b]
    # longest drive between stands, starting in this window
    edges = [a] + [x for s in ss for x in s] + [b]
    gaps = [edges[k + 1] - edges[k] for k in range(0, len(edges) - 1, 2)]
    W[i].update(span_s=round(span), driving_pct=r1(100 * dr / span), turning_pct=r1(100 * tu / span),
                speed_med=r1(st.median(sp)) if sp else None, stands=len(ss),
                stands_per_h=r1(len(ss) * 3600 / span), stand_s=r1(sum(s[1] - s[0] for s in ss)),
                longest_drive_s=r1(max(gaps)) if gaps else None,
                straight_balance_pct=r1(st.median(bal), 2) if bal else None, straight_rows=len(bal))
whole = []
edges = [t0] + [x for s in stands for x in s] + [t1]
gl = [(edges[k + 1] - edges[k], edges[k]) for k in range(0, len(edges) - 1, 2)]
gl.sort(reverse=True)
OUTD["longest_drives"] = [dict(s=round(g), from_min=round((s - t0) / 60, 1)) for g, s in gl[:5]]
OUTD["stands_total"] = len(stands)

# ---------------------------------------------------------------- moves by kind
mvs = rd("moves.csv")


def group(k):
    k = k.split("+")[0]
    if k.startswith("escape"):
        return "escape"
    if k.startswith(("creep", "rescue")):
        return "creep/rescue"
    if k.startswith(ROAM):
        return "roaming"
    return "other"


for i in range(NW):
    W[i]["moves_s"] = collections.Counter()
for m in mvs:
    t = float(m["t"])
    if not t0 <= t <= t1:
        continue
    try:
        d = float(m["dur_s"] or 0)
    except ValueError:
        d = 0.0
    W[min(NW - 1, win_of(t))]["moves_s"][group(m["kind"])] += d
for w in W:
    tot = sum(w["moves_s"].values()) or 1.0
    w["moves_pct"] = {k: r1(100 * v / w["span_s"]) for k, v in sorted(w["moves_s"].items())}
    del w["moves_s"]

# ---------------------------------------------------------------- events per window
ev = rd("events.csv")
for e in ev:
    e["t"] = float(e["t"])
kinds = {"slip": "slip", "off plan": "off_plan", "STALL": "stall", "heading set": "heading_set",
         "heading confirmed": "heading_confirmed", "did not move": "did_not_move", "hazard": "hazard", "stuck": "stuck",
         "unsure near an edge": "unsure", "creeps": "creeps", "camera clock": "clock_changes"}
for w in W:
    w["events"] = collections.Counter()
for e in ev:
    if t0 <= e["t"] <= t1 + 30 and e["kind"] in kinds:
        W[min(NW - 1, win_of(e["t"]))]["events"][kinds[e["kind"]]] += 1
    if t0 <= e["t"] <= t1 + 30 and e["kind"] == "off plan" and "heading re-set" in e["text"]:
        W[min(NW - 1, win_of(e["t"]))]["events"]["heading_reset"] += 1
for b in rd("breaks.csv"):
    t = float(b["t"])
    if t0 - 5 <= t <= t1 + 5:
        W[min(NW - 1, max(0, win_of(t)))]["events"]["hard_stop"] += 1
for w in W:
    w["events"] = dict(sorted(w["events"].items()))

# ---------------------------------------------------------------- Pi, battery, wheels
pm = rd("pi_monitor.csv")
for i, w in enumerate(W):
    a, b = t0 + i * WIN, t0 + (i + 1) * WIN
    rows = [r for r in pm if a <= float(r["t"]) < b]
    tc = [float(r["temp_c"]) for r in rows if r["temp_c"]]
    pp = [float(r["loop_work_ms_p95"]) for r in rows if r["loop_work_ms_p95"]]
    w["temp_med"], w["temp_max"] = (r1(st.median(tc)), r1(max(tc))) if tc else (None, None)
    w["pass_p95_ms_med"] = r1(st.median(pp)) if pp else None
    w["throttled_rows"] = sum(1 for r in rows if r["throttled"] not in ("", "0x0"))
    bt = [(float(r["t"]), float(r["pct"])) for r in rd("battery.csv") if a <= float(r["t"]) < b]
    if len(bt) >= 2 and bt[-1][0] - bt[0][0] > 600:
        w["battery_first"], w["battery_last"] = bt[0][1], bt[-1][1]
        w["battery_pct_per_h"] = r1((bt[0][1] - bt[-1][1]) * 3600 / (bt[-1][0] - bt[0][0]))
    wh = [float(r["ratio"]) for r in rd("wheels.csv") if a <= float(r["t"]) < b and r["ratio"]]
    w["wheel_check_ratio_med"], w["wheel_check_ratio_min"] = (r1(st.median(wh), 3), r1(min(wh), 3)) if wh else (None, None)

# ---------------------------------------------------------------- accuracy per 10 min, as the run read the sightings
cam_rows = [(float(r["t"]), float(r["clock_applied_s"])) for r in rd("camera.csv")]
ck_t = [z[0] for z in cam_rows]


def clk_at(t):                      # the one camera clock in force at arrival time t (camera.csv, every 30 s)
    i = bisect.bisect_right(ck_t, t) - 1
    return cam_rows[max(0, i)][1]


applied = []
for e in ev:
    if e["kind"] == "camera clock":
        m = re.match(r"the (\w+) camera's pictures are ([+-][0-9.]+) s", e["text"])
        if m:
            applied.append((e["t"], m.group(1), float(m.group(2))))


def own_off(c, t):
    v = [s for ta, cc, s in applied if cc == c and ta <= t]
    return v[-1] if v else 0.0


fol, ft = [], []
for r in rd("follow.csv"):
    if r["state"] == "nopose":
        continue
    try:
        fol.append((float(r["t_recv"]), float(r["x_cm"]), float(r["y_cm"])))
    except ValueError:
        pass
fol.sort()
ft = [z[0] for z in fol]


def own_at(t):
    i = bisect.bisect_right(ft, t)
    if i == 0 or i >= len(ft) or ft[i] - ft[i - 1] > 0.6:
        return None
    a, b = fol[i - 1], fol[i]
    f_ = (t - a[0]) / max(1e-6, b[0] - a[0])
    return a[1] + f_ * (b[1] - a[1]), a[2] + f_ * (b[2] - a[2])


acc = collections.defaultdict(lambda: collections.defaultdict(list))
for r in rd("camera_track.csv"):
    c = r["cam"]
    if c not in ("overhead", "side"):
        continue
    t, ta = float(r["t"]), float(r["arrived"])
    if not t0 <= ta <= t1:
        continue
    L = -clk_at(ta) + own_off(c, ta)
    p = own_at(t + L)
    if p:
        acc[win_of(ta, AWIN)][c].append(math.dist(p, (float(r["x_cm"]), float(r["y_cm"]))))
OUTD["accuracy_10min"] = {
    "%d-%d" % (k * 10, k * 10 + 10): {c: dict(n=len(v), within=r1(100 * sum(1 for d in v if d <= HALF_BODY) / len(v), 1),
                                              med=r1(st.median(v), 2)) for c, v in sorted(cs.items())}
    for k, cs in sorted(acc.items())}
for i, w in enumerate(W):
    for c in ("overhead", "side"):
        v = [d for k in (3 * i, 3 * i + 1, 3 * i + 2) for d in acc.get(k, {}).get(c, [])]
        w["%s_within_pct" % c] = r1(100 * sum(1 for d in v if d <= HALF_BODY) / len(v), 1) if v else None

# ---------------------------------------------------------------- clock per 10 min
clock10 = {}
fit = None
if CF:
    J = json.load(open(CF))
    J = J[0] if isinstance(J, list) else J
    fit = {int(k): v for k, v in J["clock_fit"]["overhead_minus_side"].items()}
for k in range(int(math.ceil((t1 - t0) / AWIN))):
    a, b = t0 + k * AWIN, t0 + (k + 1) * AWIN
    live = [own_off("overhead", a + s) for s in range(0, int(AWIN), 10)]
    meas = [v for m, v in (fit or {}).items() if a <= t0 + 60 * m < b]
    seen = [float(r["clock_seen_s"]) for r in rd("camera.csv") if a <= float(r["t"]) < b and r["clock_seen_s"]]
    clock10["%d-%d" % (k * 10, k * 10 + 10)] = dict(
        live_overhead_med=r1(st.median(live), 2), live_overhead_min=min(live), live_overhead_max=max(live),
        measured_overhead_minus_side_med=r1(st.median(meas), 2) if meas else None, measured_n=len(meas),
        changes=sum(1 for ta, c, s in applied if c == "overhead" and a <= ta < b),
        one_clock_applied=clk_at(b - 1), one_clock_seen_med=r1(st.median(seen), 2) if seen else None)
OUTD["clock_10min"] = clock10
OUTD["one_clock_changes"] = [dict(min=round((t - t0) / 60, 1), applied_s=v) for (t, v), (t_, v_) in
                             zip(cam_rows[1:], cam_rows[:-1]) if v != v_]

# ---------------------------------------------------------------- stalls
stl = []
mv_rows = [(float(m["t"]), m) for m in mvs]
for s in rd("stalls.csv"):
    ts = float(s["t"])
    lo, hi = bisect.bisect_left(rt, ts - 3.0), bisect.bisect_right(rt, ts + 0.6)
    rows = raw[lo:hi]
    wheel = s["kind"]
    wi, wo = (3, 4) if wheel == "left" else (4, 3)
    before = [z for z in rows if z[0] <= ts]
    # how long the stalled wheel read under 1 rpm right before the call
    k = len(before) - 1
    while k >= 0 and abs(before[k][wi]) < 1.0:
        k -= 1
    zero_from = before[k + 1][0] if k + 1 < len(before) else ts
    zs = [z for z in before if z[0] >= zero_from]
    back = [z for z in rows if ts - 3.0 <= z[0] < zero_from and z[wi] < -3.0]
    other = st.median([abs(z[wo]) for z in zs]) if zs else None
    gyro = st.median([abs(z[2]) for z in zs]) if zs else None
    pivot = (other / 60 * math.pi * WHEEL_D) / TRACK * 180 / math.pi if other is not None else None
    after = [z for z in rows if ts + 0.3 <= z[0] <= ts + 0.6]
    pl = [m for t_, m in mv_rows if t_ <= ts and t_ >= ts - 15]
    pk = pl[-1] if pl else None
    try:
        kk = float(pk["curvature"] or 0) * TRACK / 2 if pk else None
        v = float(pk["speed"]) if pk else None
    except ValueError:
        kk, v = None, None
    inner = None
    if kk is not None and v is not None:
        vin = v * (1 - kk) if wheel == "left" else v * (1 + kk)
        inner = vin / (math.pi * WHEEL_D) * 60
    stl.append(dict(min=round((ts - t0) / 60, 1), run_s=round(ts - t0, 1), wheel=wheel, move_logged=s["move"],
                    stalled_wheel_zero_s=round(ts - zero_from, 2), went_backwards_first=bool(back),
                    min_rpm_before=r1(min([z[wi] for z in rows if z[0] <= ts]), 1),
                    other_rpm=r1(other), gyro_dps=r1(gyro), pivot_on_stopped_wheel_dps=r1(pivot),
                    stalled_wheel_rpm_after_halt=r1(max([abs(z[wi]) for z in after]) if after else None),
                    last_planned_piece=(pk["kind"] if pk else None), planned_k_half_track=r1(kk, 2),
                    planned_inner_rpm=r1(inner), n_recent=s["n_recent"], front_cm=s["front_cm"]))
OUTD["stalls"] = stl
# every inner-wheel stop of 0.5 s or more while the other wheel turns 3 rpm or more, how long (as wheels_right.py),
# by whether it reached the guard's 1.0 s
ep, curk, curt = [], None, None
for z in raw:
    k = "left" if abs(z[3]) < 1.0 and abs(z[4]) >= 3.0 else ("right" if abs(z[4]) < 1.0 and abs(z[3]) >= 3.0 else None)
    if k != curk:
        if curk is not None and z[0] - curt >= 0.5:
            ep.append((curk, round(z[0] - curt, 2), curt))
        curk, curt = k, z[0]
OUTD["one_wheel_stops"] = dict(n=len(ep), over_1s=sum(1 for e in ep if e[1] >= 1.0),
                               by_wheel=dict(collections.Counter(e[0] for e in ep)),
                               longest_s=max([e[1] for e in ep]) if ep else None,
                               p99_s=q([e[1] for e in ep], 0.99),
                               over_1s_list=[dict(min=round((e[2] - t0) / 60, 1), wheel=e[0], s=e[1]) for e in ep if e[1] >= 1.0])

# ---------------------------------------------------------------- the heading-check deadlock
cr = [(float(r["t"]), r["why"]) for r in rd("creep.csv")]
hcw = [t for t, w in cr if w.startswith("waits for room to check its heading")]
if hcw:
    first = hcw[0]
    rs = [e for e in ev if e["kind"] == "off plan" and "heading re-set" in e["text"] and e["t"] <= first]
    start = rs[-1]["t"] if rs else first
    after = [m for t, m in mv_rows if t >= start]
    roam_after = [m for m in after if group(m["kind"]) == "roaming"]
    OUTD["deadlock"] = dict(start_min=round((start - t0) / 60, 1), start_run_s=round(start - t0, 1),
                            reset_text=rs[-1]["text"] if rs else None,
                            creeps_waiting_for_heading_check=len(hcw), last_creep_min=round((hcw[-1] - t0) / 60, 1),
                            moves_after=dict(collections.Counter(m["kind"] for m in after).most_common()),
                            roaming_moves_after=len(roam_after),
                            last_roaming_move_min=round((float(roam_after[-1]["t"]) - t0) / 60, 1) if roam_after else None,
                            hours=round((t1 - start) / 3600, 2))
    # the two phases side by side
    for lab, a, b in (("roaming phase", t0, start), ("deadlock phase", start, t1)):
        lo, hi = bisect.bisect_left(rt, a), bisect.bisect_right(rt, b)
        dr = 0.0
        sp = []
        for z, z2 in zip(raw[lo:hi], raw[lo + 1:hi]):
            if abs(z[1]) >= 1.0:
                dr += min(0.5, z2[0] - z[0])
                sp.append(abs(z[1]))
        ss = [s for s in stands if a <= s[0] < b]
        h = (b - a) / 3600
        ec = collections.Counter(e["kind"] for e in ev if a <= e["t"] < b)
        rm = sum(float(m["dur_s"] or 0) for t, m in mv_rows if a <= t < b and group(m["kind"]) == "roaming")
        accs = {}
        for c in ("overhead", "side"):
            v = [d for k, cs in acc.items() if a <= t0 + k * AWIN + 300 < b for d in cs.get(c, [])]
            accs[c] = r1(100 * sum(1 for d in v if d <= HALF_BODY) / len(v), 1) if v else None
        OUTD[lab] = dict(minutes=round((b - a) / 60, 1), driving_pct=r1(100 * dr / (b - a)),
                         speed_med=r1(st.median(sp)) if sp else None, stands_per_h=r1(len(ss) / h),
                         roaming_moves_pct_of_time=r1(100 * rm / (b - a)),
                         slips_per_h=r1(ec["slip"] / h), off_plan_per_h=r1(ec["off plan"] / h),
                         stall_calls=ec["STALL"], hard_stops=sum(1 for x in rd("breaks.csv") if a <= float(x["t"]) < b),
                         within_half_body_10min_windows=accs)
OUTD["windows_30min"] = W

# ---------------------------------------------------------------- print
print("run", OUTD["run"], "span %.0f s" % (t1 - t0))
for k in ("roaming phase", "deadlock phase", "deadlock"):
    if k in OUTD:
        print(k, json.dumps(OUTD[k]))
print("longest drives", OUTD["longest_drives"])
print()
cols = ["window", "driving_pct", "turning_pct", "speed_med", "stands_per_h", "longest_drive_s", "moves_pct",
        "overhead_within_pct", "side_within_pct", "events", "temp_med", "temp_max", "pass_p95_ms_med", "throttled_rows",
        "battery_first", "battery_last", "battery_pct_per_h", "straight_balance_pct", "wheel_check_ratio_med",
        "wheel_check_ratio_min"]
for w in W:
    print(" | ".join("%s=%s" % (c, w.get(c)) for c in cols))
print()
print("accuracy per 10 min (as the run read them)")
for k, v in OUTD["accuracy_10min"].items():
    print(" ", k, v)
print("clock per 10 min")
for k, v in clock10.items():
    print(" ", k, v)
print("one-clock changes", OUTD["one_clock_changes"])
print("stalls")
for s in stl:
    print(" ", s)
print("one-wheel stops", json.dumps(OUTD["one_wheel_stops"]))
if OUT:
    json.dump(OUTD, open(OUT, "w"), indent=1)
