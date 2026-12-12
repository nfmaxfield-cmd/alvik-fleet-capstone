#!/usr/bin/env python3
# (copied unchanged from docs/results/home-2026-12-11-right-solo on 2026-12-11 and run on 20261211-190551-freeroam, e32, Right alone 4 h)
# (copied from docs/results/home-2026-12-11-e31b/e31b_analysis.py on 2026-12-11 as solo_analysis.py and run on
#  20261211-124014-freeroam, Right alone; v2 below is the only change)
# Home free roam 11 Dec 2026 08:31 (20261211-083107-freeroam): software e31b (branch e31, 8f8aecf), firmware 2026-12-10e29,
# Left and Right roaming 22 min, Center parked from the start (calibration failed; its right wheel is dead). Side by side
# with the e30 evening run (20261210-193619-freeroam, 45 min, 3 robots). Read only.
# usage: python3 -I e31b_analysis.py RUN_DIR [RUN_DIR ...] [--json OUT.json]
# v1 2026-12-11: first version. (same day: shifts tried up to +2.0 s; accuracy also as the run read the sightings
#   (its one camera clock plus the camera offset it applied at that moment) and with a fixed 0.6 s overhead offset) Sections (every count also per robot-hour of ROAMING robots, so 2 roamers for 22 min and
#   3 for 45 min compare):
#   stops    hard stops (breaks.csv) by cause
#   clock    (a) the run's own camera-clock events (events.csv "camera clock"); (b) for each camera, per 60 s window, the
#            time shift L (-1.5..+1.0 s, 0.05 steps) that brings its sightings (camera_track.csv, raw stamps) nearest the
#            robot's own fused pose (follow.csv, interpolated on its arrival time t_recv) while driving (own wheels 1 cm/s
#            or more); overhead minus side is the part that is each camera's own; (c) accuracy: a sighting within half a
#            body (4.75 cm) of the fused pose, per camera, as stamped (L = 0, like the e30 report's 94.8 %) and at each
#            window's best L; (d) overhead against side at the same picture time (bridge/track.csv cams field), driving
#   gates    off-plan events and "unsure near an edge" judgements and holds: counts, sizes at the trigger
#   floor    front stops and front-sensor keep-outs, and whether a robot (or the parked robot) was within 20 cm ahead
#   stall    "stuck" and "side stall" events
#   bunch    pairs of roaming robots under 40 cm (as e30); each roaming robot against the parked robot (Center's spot from
#            bridge/track.csv, overhead camera): closest centre-to-centre distance, time under 20 / 13.4 / 9.5 cm; the
#            parked keep-out's centre against Center's camera spot
#   heading  off-plan heading re-sets: the error (own heading minus the camera's direction of travel), the robot's turn rate
#            in the 1.5 s before (gyro: raw.csv w_dps / 1.08), and what the overhead camera's applied offset times that
#            turn rate would give
#   wheel    single-wheel stretches: one encoder frozen (wl_deg / wr_deg unchanged) while the other turns 3 rpm or more for
#            0.5 s or more, with the gyro's turn rate against a pivot on the frozen wheel (track 9.6 cm, CHOSEN from the
#            Alvik's drawing; DOE: no), and the distance to the parked robot
#   pi       pass time (pi_monitor loop_work_ms_p95), picture lag, temperature, throttle; battery per hour
# v2 2026-12-11 (Right-solo run): one roaming robot: the pair loop skips a moment with no pair (min() of nothing).
import sys, os, csv, math, json, bisect, collections, statistics as st, re

args = [a for a in sys.argv[1:] if not a.startswith("--")]
OUT = sys.argv[sys.argv.index("--json") + 1] if "--json" in sys.argv else None
if OUT in args:
    args.remove(OUT)
HALF_BODY, BUNCH_CM, BODY, DIAG = 4.75, 40.0, 9.5, 13.4
WHEEL_TRACK_CM, WHEEL_D_CM = 9.6, 3.4     # CHOSEN (Alvik drawing); only used to check a pivot's turn rate


def rd(D, f):
    p = os.path.join(D, f)
    return list(csv.DictReader(open(p, newline=""))) if os.path.exists(p) else []


def q(v, p):
    v = sorted(v)
    return v[min(len(v) - 1, int(p * (len(v) - 1)))] if v else float("nan")


def r1(v, n=1):
    return None if v is None or (isinstance(v, float) and math.isnan(v)) else round(v, n)


def wrap(a):
    return (a + 180) % 360 - 180


def analyse(D):
    R = {"run": os.path.basename(D.rstrip("/"))}
    mo = rd(D, "motion.csv")
    t0 = min(float(r["t"]) for r in mo)
    t1 = max(float(r["t"]) for r in mo)
    roam = sorted({r["robot"] for r in mo})
    R["span_s"], R["roaming"] = round(t1 - t0, 1), roam
    rh = len(roam) * (t1 - t0) / 3600.0            # roaming robot-hours
    R["robot_hours"] = round(rh, 3)
    ev = rd(D, "events.csv")
    for e in ev:
        e["t"] = float(e["t"])
    ev = [e for e in ev if t0 - 5 <= e["t"] <= t1 + 30]
    # own wheels, gyro, encoders
    raw = collections.defaultdict(list)
    with open(os.path.join(D, "raw.csv")) as f:
        rr = csv.reader(f)
        ix = {k: i for i, k in enumerate(next(rr))}
        for r in rr:
            try:
                raw[r[0]].append((float(r[1]), abs(float(r[ix["v_cms"]]) / 10.8), float(r[ix["w_dps"]]) / 1.08,
                                  float(r[ix["wl_deg"]]), float(r[ix["wr_deg"]]), float(r[ix["wl_rpm"]]),
                                  float(r[ix["wr_rpm"]]), float(r[ix["gz"]])))
            except (ValueError, IndexError, KeyError):
                pass
    for n in raw:
        raw[n].sort()
    rt = {n: [z[0] for z in v] for n, v in raw.items()}

    def moving(n, t, half=0.5):
        if n not in rt:
            return None
        i, j = bisect.bisect_left(rt[n], t - half), bisect.bisect_right(rt[n], t + half)
        if j - i < 3:
            return None
        return sum(1 for z in raw[n][i:j] if z[1] >= 1.0) / (j - i) >= 0.8

    # ------------------------------------------------------------------ hard stops
    brk = [b for b in rd(D, "breaks.csv") if t0 - 5 <= float(b["t"]) <= t1 + 5]
    bc = collections.Counter(b["why"].split(":")[0].split(" and ")[0] for b in brk)
    R["hard_stops"] = dict(n=len(brk), per_robot_hour=r1(len(brk) / rh), by_cause=dict(bc.most_common()),
                           seconds=r1(sum(float(b["dur_s"] or 0) for b in brk)))
    # ------------------------------------------------------------------ camera clock
    ck = [(e["t"] - t0, e["text"]) for e in ev if e["kind"] == "camera clock"]
    applied = []                                           # (t, cam, shift applied)
    for t, tx in ck:
        m = re.match(r"the (\w+) camera's pictures are ([+-][0-9.]+) s", tx)
        if m:
            applied.append((t, m.group(1), float(m.group(2)) if "with that shift" in tx else 0.0))
    R["clock_events"] = dict(n=len(ck), first_s=r1(ck[0][0]) if ck else None,
                             overhead_values=[v for _, c, v in applied if c == "overhead"],
                             side_values=[v for _, c, v in applied if c == "side"],
                             reference_flips=[r1(t) for t, c, v in applied if c == "side" and v != 0.0])
    fol = collections.defaultdict(list)
    for r in rd(D, "follow.csv"):
        try:
            if r["state"] == "nopose":
                continue
            fol[r["robot"]].append((float(r["t_recv"]), float(r["x_cm"]), float(r["y_cm"])))
        except ValueError:
            pass
    for n in fol:
        fol[n].sort()
    ft = {n: [z[0] for z in v] for n, v in fol.items()}

    def own_at(n, t):
        ts = ft.get(n)
        if not ts:
            return None
        i = bisect.bisect_right(ts, t)
        if i == 0 or i >= len(ts) or ts[i] - ts[i - 1] > 0.6:
            return None
        a, b = fol[n][i - 1], fol[n][i]
        f_ = (t - a[0]) / max(1e-6, b[0] - a[0])
        return a[1] + f_ * (b[1] - a[1]), a[2] + f_ * (b[2] - a[2])

    cams = collections.defaultdict(list)                   # (robot, cam) -> [(t, x, y, driving)]
    for r in rd(D, "camera_track.csv"):
        if r["robot"] not in roam or r["cam"] not in ("overhead", "side"):
            continue
        t = float(r["t"])
        if t0 <= t <= t1:
            cams[r["cam"]].append((t, r["robot"], float(r["x_cm"]), float(r["y_cm"])))
    for c in cams:
        cams[c] = [(t, n, x, y, moving(n, t)) for t, n, x, y in cams[c]]
    LAGS = [round(-1.5 + 0.05 * i, 2) for i in range(71)]   # -1.5 .. +2.0 s
    WIN = 60.0
    win_fit = collections.defaultdict(dict)                # cam -> {window start: best L}
    for c, rows in cams.items():
        byw = collections.defaultdict(list)
        for z in rows:
            if z[4]:
                byw[int((z[0] - t0) // WIN)].append(z)
        for w, zs in sorted(byw.items()):
            if len(zs) < 40:
                continue
            best = None
            for L in LAGS:
                ds = [math.dist(p, (x, y)) for t, n, x, y, _ in zs for p in [own_at(n, t + L)] if p]
                if len(ds) >= 30:
                    m = st.median(ds)
                    if best is None or m < best[1]:
                        best = (L, m)
            if best:
                win_fit[c][w] = best[0]
    rel = {w: round(win_fit["overhead"][w] - win_fit["side"][w], 2) for w in win_fit.get("overhead", {})
           if w in win_fit.get("side", {})}
    R["clock_fit"] = dict(window_s=WIN, overhead_best_L=dict(sorted(win_fit.get("overhead", {}).items())),
                          side_best_L=dict(sorted(win_fit.get("side", {}).items())), overhead_minus_side=dict(sorted(rel.items())),
                          overhead_minus_side_median=r1(st.median(rel.values()), 2) if rel else None)

    def applied_rel(t_run):                                # overhead minus side as applied by the run at that moment
        o = s = 0.0
        for t, c, v in applied:
            if t > t_run:
                break
            if c == "overhead":
                o = v
            else:
                s = v
        return o - s

    acc = {}
    for c, rows in cams.items():
        out = {}
        cr = rd(D, "camera.csv")
        clk = -float(cr[0]["clock_applied_s"]) if cr and cr[0].get("clock_applied_s") else 0.0
        run_L = lambda tt, c=c: clk + sum([v for ta, cc, v in applied if cc == c and ta <= tt - t0][-1:])
        for lab, Lf in (("as stamped", lambda w, tt: 0.0), ("best shift per window", lambda w, tt: win_fit[c].get(w)),
                        ("as the run read them (one clock + its own camera offset then)", lambda w, tt: run_L(tt)),
                        ("one clock + a fixed 0.6 s for the overhead", lambda w, tt: clk + (0.6 if c == "overhead" else 0.0))):
            for part, sel in (("all", lambda z: True), ("driving", lambda z: z[4])):
                ds = []
                for z in rows:
                    if not sel(z):
                        continue
                    L = Lf(int((z[0] - t0) // WIN), z[0])
                    if L is None:
                        continue
                    p = own_at(z[1], z[0] + L)
                    if p:
                        ds.append(math.dist(p, z[2:4]))
                if ds:
                    out["%s, %s" % (lab, part)] = dict(n=len(ds), within=r1(100 * sum(1 for d in ds if d <= HALF_BODY) / len(ds), 2),
                                                      med=r1(st.median(ds), 2), p95=r1(q(ds, 0.95), 2), p99=r1(q(ds, 0.99), 2))
        acc[c] = out
    # both cameras together as stamped, by phase of the run's own correction
    phases = [("before the first correction", 0, applied[0][0] if applied else 1e9)]
    if applied:
        flips = [t for t, c, v in applied if c == "side" and v != 0.0]
        back = [t for t, c, v in applied if c == "side" and v == 0.0 and flips and t > flips[0]]
        if flips:
            phases += [("corrected, before the flip", applied[0][0], flips[0]),
                       ("flip (side shifted, overhead not)", flips[0], back[0] if back else 1e9),
                       ("corrected, after the flip", back[0] if back else 1e9, 1e9)]
        else:
            phases += [("corrected", applied[0][0], 1e9)]
    ph = {}
    for lab, a, b in phases:
        ds = collections.defaultdict(list)
        for c, rows in cams.items():
            for z in rows:
                if a <= z[0] - t0 < b and z[4]:
                    p = own_at(z[1], z[0])
                    if p:
                        ds[c].append(math.dist(p, z[2:4]))
        ph[lab] = {c: dict(n=len(v), within=r1(100 * sum(1 for d in v if d <= HALF_BODY) / len(v), 1), med=r1(st.median(v), 2))
                   for c, v in ds.items() if v}
        ph[lab]["applied overhead minus side (s)"] = r1(applied_rel(a + 1), 2) if applied else 0.0
    R["accuracy"], R["accuracy_by_phase_driving_as_stamped"] = acc, ph
    # overhead against side at the same picture time (bridge)
    gap = collections.defaultdict(list)
    last = {}
    for r in rd(D, "bridge/track.csv"):
        if r["robot"] not in roam or not r["cams"] or "overhead" not in r["cams"] or "side" not in r["cams"]:
            continue
        t = float(r["t"])
        if not t0 <= t <= t1:
            continue
        cc = dict((k, (float(a), float(b))) for k, a, b in (s.split(":") for s in r["cams"].split(";")))
        mv = moving(r["robot"], t)
        gap["driving" if mv else "standing"].append(math.dist(cc["overhead"], cc["side"]))
    R["overhead_vs_side_cm"] = {k: dict(n=len(v), med=r1(st.median(v), 2), p95=r1(q(v, 0.95), 2)) for k, v in gap.items()}
    # ------------------------------------------------------------------ noise gates
    op = [e for e in ev if e["kind"] == "off plan" and t0 <= e["t"] <= t1]
    sizes = [float(m.group(1)) for e in op for m in [re.search(r"off its piece by ([0-9.]+) cm", e["text"])] if m]
    how = collections.Counter("heading re-set + stop" if "heading re-set" in e["text"] else
                              "re-aimed, no stop" if "no stop" in e["text"] else "stopped, re-planned" for e in op)
    what = collections.Counter("off its piece" if "off its piece" in e["text"] else "rest of piece breaks the edge rule" for e in op)
    ej = [r for r in rd(D, "edge_judgement.csv") if t0 <= float(r["t"]) <= t1]
    uns = [r for r in ej if r["state"] == "unsure"]
    holds = [b for b in brk if b["why"].startswith("unsure near an edge")]
    R["gates"] = dict(offplan=len(op), offplan_per_robot_hour=r1(len(op) / rh), how=dict(how), what=dict(what),
                      trigger_cm_min=r1(min(sizes)) if sizes else None, trigger_cm_median=r1(st.median(sizes)) if sizes else None,
                      trigger_cm_p90=r1(q(sizes, 0.9)) if sizes else None,
                      halts_per_robot_hour=r1(sum(v for k, v in how.items() if k != "re-aimed, no stop") / rh),
                      unsure_judgements=len(uns), unsure_per_robot_hour=r1(len(uns) / rh),
                      unsure_disagree_cm_min=r1(min(float(r["disagree_cm"]) for r in uns)) if uns else None,
                      unsure_disagree_cm_median=r1(st.median(float(r["disagree_cm"]) for r in uns)) if uns else None,
                      holds=len(holds), holds_per_robot_hour=r1(len(holds) / rh),
                      disagree_all_median=r1(st.median(float(r["disagree_cm"]) for r in ej if r["disagree_cm"])),
                      disagree_all_p99=r1(q([float(r["disagree_cm"]) for r in ej if r["disagree_cm"]], 0.99)))
    # ------------------------------------------------------------------ camera tracks for distance checks
    ctr = collections.defaultdict(list)
    for t, n, x, y, _ in sorted(cams.get("overhead", []) + cams.get("side", [])):
        ctr[n].append((t, x, y))
    cts = {n: [z[0] for z in v] for n, v in ctr.items()}

    def cam_at(n, t, age=1.0):
        ts = cts.get(n)
        if not ts:
            return None
        i = bisect.bisect_right(ts, t) - 1
        if i < 0 or t - ts[i] > age:
            return None
        return ctr[n][i][1:]
    parked = [r for r in rd(D, "bridge/track.csv") if r["robot"] not in roam and r["cams"]]
    pk = collections.defaultdict(list)
    for r in parked:
        cc = dict((k, (float(a), float(b))) for k, a, b in (s.split(":") for s in r["cams"].split(";")))
        if "overhead" in cc:
            pk[r["robot"]].append(cc["overhead"])
    pspot = {n: (st.median(x for x, _ in v), st.median(y for _, y in v), q([math.dist(p, (st.median(x for x, _ in v), st.median(y for _, y in v))) for p in v], 0.95))
             for n, v in pk.items() if len(v) > 50}
    # ------------------------------------------------------------------ front floor
    fs = [e for e in ev if e["kind"] in ("front stop", "dodge") and t0 <= e["t"] <= t1]
    ko = [r for r in rd(D, "keepouts.csv") if r["src"] == "front sensor" and r["what"] == "found"]

    def near_thing(n, t, x=None, y=None):
        p = cam_at(n, t) if x is None else (x, y)
        if not p:
            return None
        ds = [math.dist(p, cam_at(m, t)) for m in roam if m != n and cam_at(m, t)] + [math.dist(p, s[:2]) for s in pspot.values()]
        return min(ds) if ds else None
    fl = []
    for e in fs:
        d = near_thing(e["robot"], e["t"])
        fl.append(dict(t=r1(e["t"] - t0), robot=e["robot"], kind=e["kind"], nearest_body_cm=r1(d), text=e["text"][:90]))
    kol = []
    for r in ko:
        d = near_thing(r["robot"], float(r["t"]), float(r["x"]), float(r["y"]))
        kol.append(dict(t=r1(float(r["t"]) - t0), robot=r["robot"], x=r["x"], y=r["y"], keepout_to_nearest_body_middle_cm=r1(d)))
    R["floor"] = dict(front_stops_and_dodges=len(fs), per_robot_hour=r1(len(fs) / rh), detail=fl,
                      front_sensor_keepouts=len(ko), keepouts_per_robot_hour=r1(len(ko) / rh), keepouts=kol,
                      kept_for_run=sum(1 for r in rd(D, "keepouts.csv") if r["src"] == "front sensor" and "kept" in r["what"]),
                      own_floor_events=sum(1 for e in ev if e["kind"] == "own floor"))
    # ------------------------------------------------------------------ stall
    stuck = [e for e in ev if e["kind"] in ("stuck", "side stall")]
    R["stall"] = dict(stuck=sum(1 for e in stuck if e["kind"] == "stuck"), side_stall=sum(1 for e in stuck if e["kind"] == "side stall"),
                      per_robot_hour=r1(len(stuck) / rh), slips=sum(1 for e in ev if e["kind"] == "slip"),
                      did_not_move=sum(1 for e in ev if e["kind"] == "did not move"),
                      step_failed=dict(collections.Counter(e["robot"] + ": " + e["text"][:30] for e in ev if e["kind"] == "step failed")))
    # ------------------------------------------------------------------ bunching
    grid = [t0 + 0.5 * i for i in range(int((t1 - t0) / 0.5))]
    pairs = [(a, b) for i, a in enumerate(roam) for b in roam[i + 1:]]
    close, nearest = {p: 0 for p in pairs}, []
    seen = 0
    for t in grid:
        P = {n: cam_at(n, t) for n in roam}
        if all(P.values()):
            seen += 1
            ds = [math.dist(P[a], P[b]) for a, b in pairs]
            if ds:
                nearest.append(min(ds))
            for (a, b), d in zip(pairs, ds):
                close[(a, b)] += d < BUNCH_CM
    R["bunch"] = dict(pair_close_pct={"%s-%s" % p: r1(100 * v / max(1, seen)) for p, v in close.items()},
                      any_pair_close_pct=r1(100 * sum(1 for d in nearest if d < BUNCH_CM) / max(1, seen)),
                      nearest_pair_median_cm=r1(st.median(nearest)) if nearest else None,
                      closest_cm=r1(min(nearest)) if nearest else None)
    pkr = {}
    ko_all = rd(D, "keepouts.csv")
    for pn, (px, py, p95) in pspot.items():
        kp = [(float(r["x"]), float(r["y"]), float(r["r"]), r["what"]) for r in ko_all if r["robot"] == pn]
        per = {}
        for n in roam:
            ds = []
            for t in grid:
                p = cam_at(n, t)
                if p:
                    ds.append((math.dist(p, (px, py)), t))
            if not ds:
                continue
            dm = min(ds)
            per[n] = dict(closest_cm=r1(dm[0]), at_s=r1(dm[1] - t0), under_20_s=0.5 * sum(1 for d, _ in ds if d < 20),
                          under_diag_13p4_s=0.5 * sum(1 for d, _ in ds if d < DIAG), under_body_9p5_s=0.5 * sum(1 for d, _ in ds if d < BODY))
        pkr[pn] = dict(camera_spot=[r1(px), r1(py)], camera_spot_p95_spread_cm=r1(p95, 2),
                       keepouts=[dict(x=x, y=y, r=r_, off_from_camera_spot_cm=r1(math.dist((x, y), (px, py)), 2), what=w[:40]) for x, y, r_, w in kp],
                       roamers=per)
    R["parked"] = pkr
    # ------------------------------------------------------------------ heading re-sets
    hs = []
    for e in op:
        m = re.search(r"its own heading (-?\d+) deg, the camera sees it go (-?\d+)", e["text"])
        if not m:
            continue
        err = wrap(float(m.group(1)) - float(m.group(2)))
        n = e["robot"]
        i, j = bisect.bisect_left(rt[n], e["t"] - 1.5), bisect.bisect_left(rt[n], e["t"])
        w = st.mean(z[2] for z in raw[n][i:j]) if j > i else float("nan")
        L = applied_rel(e["t"] - t0)
        hs.append(dict(t=r1(e["t"] - t0), robot=n, err_deg=err, turn_dps=r1(w), lag_x_turn_deg=r1(w * L),
                       same_sign=(err * w > 0) if abs(w) > 1 else None,
                       kind="edge rule" if "would break" in e["text"] else "off its piece"))
    errs = [abs(h["err_deg"]) for h in hs]
    R["heading_resets"] = dict(n=len(hs), per_robot_hour=r1(len(hs) / rh), err_abs_median=r1(st.median(errs)) if errs else None,
                               err_abs_min=min(errs) if errs else None, err_abs_max=max(errs) if errs else None,
                               turning_over_5dps=sum(1 for h in hs if abs(h["turn_dps"] or 0) > 5),
                               sign_agrees_with_turn=sum(1 for h in hs if h["same_sign"]),
                               sign_against_turn=sum(1 for h in hs if h["same_sign"] is False), detail=hs,
                               other_heading_resets=sum(1 for e in ev if e["kind"] == "heading reset"),
                               heading_set=sum(1 for e in ev if e["kind"] == "heading set"))
    # ------------------------------------------------------------------ single-wheel (frozen encoder) stretches
    sw = []
    for n in roam:
        v = raw.get(n, [])
        for side, ei, oi, orpm in (("left", 3, 4, 6), ("right", 4, 3, 5)):
            s = None
            for a, b in zip(v, v[1:]):
                frozen = abs(b[ei] - a[ei]) < 0.5 and abs(b[orpm]) >= 3
                if frozen:
                    s = s or [a[0], a[0], [], a[oi]]
                    s[1] = b[0]
                    s[2].append(b[7])
                elif s is not None:
                    if s[1] - s[0] >= 0.5:
                        dur = s[1] - s[0]
                        other_deg = abs(b[oi] - s[3])
                        pivot_dps = (other_deg / 360 * math.pi * WHEEL_D_CM) / WHEEL_TRACK_CM * 180 / math.pi / dur
                        gz = st.mean(abs(g) for g in s[2])
                        pk_d = min([math.dist(cam_at(n, s[0], 2) or (999, 999), p[:2]) for p in pspot.values()] or [None])
                        sw.append(dict(robot=n, wheel=side, t=r1(s[0] - t0), dur_s=r1(dur, 2), gyro_dps=r1(gz),
                                       pivot_dps_from_other_wheel=r1(pivot_dps), to_parked_cm=r1(pk_d)))
                    s = None
            if s is not None and s[1] - s[0] >= 0.5:
                sw.append(dict(robot=n, wheel=side, t=r1(s[0] - t0), dur_s=r1(s[1] - s[0], 2), open_at_end=True,
                               gyro_dps=r1(st.mean(abs(g) for g in s[2]))))
    R["single_wheel"] = dict(n=len(sw), over_5s=[z for z in sw if z["dur_s"] >= 5],
                             total_s={"%s %s" % k: r1(sum(z["dur_s"] for z in sw if (z["robot"], z["wheel"]) == k))
                                      for k in sorted({(z["robot"], z["wheel"]) for z in sw})})
    # ------------------------------------------------------------------ Pi, battery
    pm = [r for r in rd(D, "pi_monitor.csv") if t0 <= float(r["t"]) <= t1]

    def col(k):
        return [float(r[k]) for r in pm if r.get(k) not in (None, "")]
    p95 = col("loop_work_ms_p95")
    R["pi"] = dict(rows=len(pm), pass_p95_ms_median=r1(st.median(p95)) if p95 else None, pass_p95_ms_p90=r1(q(p95, 0.9)) if p95 else None,
                   pass_max_ms=r1(max(col("loop_work_ms_max"))) if p95 else None,
                   lag_overhead_med=r1(st.median(col("lag_overhead_s")), 3), lag_overhead_p95=r1(q(col("lag_overhead_s"), 0.95), 3),
                   lag_side_med=r1(st.median(col("lag_side_s")), 3), lag_side_p95=r1(q(col("lag_side_s"), 0.95), 3),
                   temp_med=r1(st.median(col("temp_c"))), temp_max=r1(max(col("temp_c"))),
                   min_at_80=r1(2 * sum(1 for v in col("temp_c") if v >= 80) / 60),
                   throttled_rows=sum(1 for r in pm if r["throttled"] not in ("", "0x0")),
                   core0_med=r1(st.median(col("core0"))), core1_med=r1(st.median(col("core1"))))
    cam_rows = [r for r in rd(D, "camera.csv") if t0 <= float(r["t"]) <= t1]
    R["fix_delay"] = dict(median_of_30s_medians=r1(st.median(float(r["delay_med_s"]) for r in cam_rows), 3) if cam_rows else None,
                          p90_of_30s_p90=r1(q([float(r["delay_p90_s"]) for r in cam_rows], 0.9), 3) if cam_rows else None)
    lf = [r for r in rd(D, "late_fix.csv") if t0 <= float(r["t"]) <= t1]
    R["late_fix"] = dict(rows=len(lf), per_robot_hour=r1(len(lf) / rh), waits=sum(1 for r in lf if r["what"] == "scale 0.00"))
    bt = collections.defaultdict(list)
    for r in rd(D, "battery.csv"):
        bt[r["robot"]].append((float(r["t"]), float(r["pct"])))
    R["battery"] = {n: dict(first=v[0][1], last=v[-1][1], hours=r1((v[-1][0] - v[0][0]) / 3600, 3),
                            per_hour=r1((v[0][1] - v[-1][1]) / ((v[-1][0] - v[0][0]) / 3600)))
                    for n, v in bt.items() if len(v) > 1 and v[-1][0] > v[0][0] and n in roam}
    return R


ALL = [analyse(D) for D in args]
for R in ALL:
    print("=" * 110)
    print(R["run"], "span", R["span_s"], "s, roaming", R["roaming"], "robot-hours", R["robot_hours"])
    for k, v in R.items():
        if k in ("run", "span_s", "roaming", "robot_hours"):
            continue
        if k in ("floor", "heading_resets", "accuracy", "single_wheel"):
            print(" ", k)
            for kk, vv in v.items():
                if isinstance(vv, list):
                    print("    ", kk, len(vv))
                    for z in vv[:40]:
                        print("       ", z)
                else:
                    print("    ", kk, json.dumps(vv))
            continue
        print(" ", k, json.dumps(v))
if OUT:
    json.dump(ALL, open(OUT, "w"), indent=1)
