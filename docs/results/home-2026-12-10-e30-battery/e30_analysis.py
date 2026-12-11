#!/usr/bin/env python3
# (copied unchanged from docs/results/home-2026-12-10-e30 on 2026-12-11 and run on the battery-out run 20261210-214834-freeroam, on time-window copies made by trim_run.py: phase0 0-2030 s, phase1 0-11792 s, phase2 11792-13700 s)
# Home free roam 10 Dec 2026, evening e30 run (20261210-193619-freeroam, 45 min, main b336423, firmware 2026-12-10e29),
# side by side with the afternoon e29 run (20261210-131258-freeroam). Read only.
# usage: python3 -I e30_analysis.py REPO_TOOLS_FLEET_DIR RUN_DIR [RUN_DIR ...] [--json OUT.json]
# v1 2026-12-10: first version. Sections:
#   share    time on the shared loop / an inner lane / off both, from the camera track (camera_track.csv, every sighting
#            weighted by the time to the robot's next sighting, capped at 0.5 s): a sighting within LANE_TOL_CM of the
#            loop (coord.INSET 20 cm, LOOP_RC 30 cm) counts on the loop, within LANE_TOL_CM of an inner lane (6 / 12 /
#            18 cm further in) on that lane. LANE_TOL_CM = 3 cm: half the lanes' spacing (geometry, not chosen). And the
#            time in each move kind (moves.csv dur_s).
#   bunch    the camera track resampled every 0.5 s (each robot's newest sighting not older than 1 s): pairs closer
#            than BUNCH_CM centre to centre (40 cm: 2 bodies' circles 13.4 cm + the 26 cm the train's spacing floor
#            GAP_MIN_CM; CHOSEN for the analysis, DOE: no), episodes (gaps under 1 s merged), where (the pair's middle,
#            distance from the nearest side) and what was going on in the 5 s before each episode began: a robot of the
#            pair standing (its own wheels under 1 cm/s for 2 s of the 3 s before), a full stop (breaks.csv), both
#            merging (moves of kind *join*), a fallback (fallbacks.csv). Also the loop spacing: every robot projected
#            on the loop, the smallest arc gap between two robots as a share of the even spacing (L / 3).
#   edge     edge_judgement.csv need / unc / disagreement; how often the turn need passed the loop's 20 cm; holds
#            (breaks.csv "unsure near an edge"), back-outs, unsure events, and what share happened within 5 cm of the loop
#   offplan  events.csv "off plan" by kind and size; what each cost (halts and the stand after them, raw.csv)
#   late     late_fix.csv rows: the drift rate used, how many slow-downs and waits, the time under a slowed speed
#   acc      camera sighting against the robot's own (fused) pose: (a) follow.csv interpolated on t_recv (as e29_checks),
#            (b) on the robot's own clock (ms mapped to the Pi clock by the lower envelope of t_recv - ms per run id),
#            split by standing / driving, and the time shift that minimises the median error
#   batt     battery.csv: % per hour per robot (first to last reading)
import sys, os, csv, math, json, bisect, collections, statistics as st

args = [a for a in sys.argv[1:] if not a.startswith("--")]
OUT = sys.argv[sys.argv.index("--json") + 1] if "--json" in sys.argv else None
if OUT in args:
    args.remove(OUT)
sys.path.insert(0, os.path.abspath(args[0]))
import coord as CO
RUNS = args[1:]
BOARD = (0.0, 0.0, 122.0, 122.0)
LANE_TOL_CM, BUNCH_CM, HALF_BODY = 3.0, 40.0, 4.75
NAMES = ("Left", "Center", "Right")
LANES = [CO.Route(CO.rounded_rect(BOARD, CO.INSET + o, max(10.5, CO.LOOP_RC - o)), "loop+%g" % o)
         for o in CO.TRAIN_LANES]
LOOP = LANES[0]


def rd(D, f):
    p = os.path.join(D, f)
    return list(csv.DictReader(open(p, newline=""))) if os.path.exists(p) else []


def q(v, p):
    v = sorted(v)
    return v[min(len(v) - 1, int(p * (len(v) - 1)))] if v else float("nan")


def edist(x, y):
    return min(x - BOARD[0], y - BOARD[1], BOARD[2] - x, BOARD[3] - y)


def side_of(x, y):
    return min((x, "x=0"), (y, "y=0"), (122 - x, "x=122"), (122 - y, "y=122"))[1]


def load_speed(D):
    """{robot: ([t], [|v| cm/s])} from raw.csv (v_cms is mm/s and 1.08 high: raw_units)."""
    out = collections.defaultdict(lambda: ([], []))
    with open(os.path.join(D, "raw.csv")) as f:
        r_ = csv.reader(f)
        h = next(r_)
        ix = {k: i for i, k in enumerate(h)}
        rows = []
        for r in r_:
            try:
                rows.append((r[0], float(r[1]), abs(float(r[ix["v_cms"]]) / 10.8)))
            except (ValueError, IndexError):
                pass
    rows.sort(key=lambda z: z[1])
    for n, t, v in rows:
        out[n][0].append(t)
        out[n][1].append(v)
    return out


def standing_share(sp, n, t0, t1):
    ts, vs = sp.get(n, ([], []))
    i, j = bisect.bisect_left(ts, t0), bisect.bisect_right(ts, t1)
    if j - i < 5:
        return None
    return sum(1 for v in vs[i:j] if v < 1.0) / (j - i)


def analyse(D):
    R = {"run": os.path.basename(D.rstrip("/"))}
    cam = collections.defaultdict(list)
    for r in rd(D, "camera_track.csv"):
        cam[r["robot"]].append((float(r["t"]), float(r["x_cm"]), float(r["y_cm"])))
    for n in cam:
        cam[n].sort()
    mo = rd(D, "motion.csv")
    t0 = min(float(r["t"]) for r in mo)
    t1 = max(float(r["t"]) for r in mo)
    R["span_s"] = round(t1 - t0, 1)
    sp = load_speed(D)
    # ---------------------------------------------------------------- share on the loop / lanes / off
    share = {}
    for n in NAMES:
        tw = collections.Counter()
        c = [z for z in cam[n] if t0 <= z[0] <= t1]
        for a, b in zip(c, c[1:]):
            w = min(0.5, b[0] - a[0])
            ds = [lane.project(a[1], a[2])[3] for lane in LANES]
            k = min(range(len(ds)), key=lambda i: ds[i])
            tw["loop" if (k == 0 and ds[0] <= LANE_TOL_CM) else ("lane %g cm" % CO.TRAIN_LANES[k] if ds[k] <= LANE_TOL_CM
                                                               else "off")] += w
        tot = sum(tw.values()) or 1
        share[n] = {k: round(100 * v / tot, 1) for k, v in sorted(tw.items())}
    R["share_geom_pct"] = share
    kinds = collections.defaultdict(float)
    for m in rd(D, "moves.csv"):
        try:
            kinds[m["kind"].split("+offplan")[0]] += float(m["dur_s"] or 0)
        except ValueError:
            pass
    tot = sum(kinds.values()) or 1
    R["move_time_by_kind_pct"] = {k: round(100 * v / tot, 1) for k, v in sorted(kinds.items(), key=lambda z: -z[1])}
    R["moves_per_robot"] = dict(collections.Counter(m["robot"] for m in rd(D, "moves.csv")))
    # ---------------------------------------------------------------- bunching
    grid = [t0 + 0.5 * i for i in range(int((t1 - t0) / 0.5))]
    ct = {n: [z[0] for z in cam[n]] for n in NAMES}

    def at(n, t):
        i = bisect.bisect_right(ct[n], t) - 1
        if i < 0 or t - cam[n][i][0] > 1.0:
            return None
        return cam[n][i][1:]
    pairs = [("Left", "Center"), ("Left", "Right"), ("Center", "Right")]
    close = {p: [] for p in pairs}
    trip, gaps, mind = [], [], []
    for t in grid:
        P = {n: at(n, t) for n in NAMES}
        ds = []
        for a, b in pairs:
            if P[a] is not None and P[b] is not None:
                d = math.dist(P[a], P[b])
                ds.append(d)
                if d < BUNCH_CM:
                    close[(a, b)].append(t)
        if len(ds) == 3:
            mind.append(min(ds))
            trip.append(max(ds) < 2 * BUNCH_CM * 0.75)
            ss = sorted(LOOP.project(*P[n])[0] for n in NAMES)
            g = [(ss[(i + 1) % 3] - ss[i]) % LOOP.L for i in range(3)]
            gaps.append(min(g) / (LOOP.L / 3))
    seen = len(mind) or 1
    R["bunch"] = dict(pair_close_pct={"%s-%s" % p: round(100 * len(v) / seen, 1) for p, v in close.items()},
                      any_pair_close_pct=round(100 * sum(1 for d in mind if d < BUNCH_CM) / seen, 1),
                      all_three_within_60_pct=round(100 * sum(trip) / seen, 1),
                      nearest_pair_median_cm=round(st.median(mind), 1) if mind else None,
                      loop_gap_min_share_median=round(st.median(gaps), 3) if gaps else None,
                      loop_gap_under_third_pct=round(100 * sum(1 for g in gaps if g < 1 / 3) / max(1, len(gaps)), 1))
    brk = [(float(b["t"]), float(b["dur_s"] or 0), b["robot"], b["why"]) for b in rd(D, "breaks.csv")]
    fb = [(float(f["t"]), f["robot"], f["kind"]) for f in rd(D, "fallbacks.csv")]
    mv = [(float(m["t"]), float(m["t"]) + float(m["dur_s"] or 0), m["robot"], m["kind"]) for m in rd(D, "moves.csv")
          if m["dur_s"]]
    eps, starts = [], collections.Counter()
    where = collections.Counter()
    for (a, b), ts in close.items():
        if not ts:
            continue
        s = e = ts[0]
        segs = []
        for t in ts[1:]:
            if t - e <= 1.0:
                e = t
            else:
                segs.append((s, e)); s = e = t
        segs.append((s, e))
        for s, e in segs:
            dur = e - s + 0.5
            Pa, Pb = at(a, s), at(b, s)
            mid = ((Pa[0] + Pb[0]) / 2, (Pa[1] + Pb[1]) / 2) if Pa and Pb else None
            causes = []
            for n in (a, b):
                sh = standing_share(sp, n, s - 3.0, s)
                if sh is not None and sh >= 0.66:
                    causes.append("a robot of the pair standing")
                    break
            if any(s - 5 <= bt <= s + 1 and br in (a, b) for bt, _, br, _ in brk):
                causes.append("a full stop (hold)")
            mk = {n: [k for (ms, me, mr, k) in mv if mr == n and ms <= s <= me + 0.5] for n in (a, b)}
            if all(any("join" in k for k in mk[n]) for n in (a, b)):
                causes.append("both merging onto the loop/lane")
            elif any(any("join" in k for k in mk[n]) for n in (a, b)):
                causes.append("one merging onto the loop/lane")
            if any(s - 5 <= ft <= s and fr in (a, b) for ft, fr, _ in fb):
                causes.append("a fallback (no route piece fitted)")
            if any(any(k in ("route", "route lane") for k in mk[n]) for n in (a, b)) and not causes:
                causes.append("both following (spacing by speed)")
            starts[" + ".join(causes) or "no cause found"] += 1
            if mid:
                where["%s side, %s" % (side_of(*mid), "corner" if sorted([mid[0], 122 - mid[0], mid[1], 122 - mid[1]])[1] < 40 else "straight")] += 1
            eps.append(dict(pair="%s-%s" % (a, b), t=round(s - t0, 1), dur=dur,
                            mid=[round(mid[0], 1), round(mid[1], 1)] if mid else None,
                            edge=round(edist(*mid), 1) if mid else None, causes=causes))
    durs = [e["dur"] for e in eps]
    R["bunch"].update(episodes=len(eps), per_robot_hour=round(len(eps) / (3 * (t1 - t0) / 3600), 1),
                      dur_median_s=round(st.median(durs), 1) if durs else None, dur_p90_s=round(q(durs, 0.9), 1) if durs else None,
                      dur_max_s=max(durs) if durs else None, long_over_10s=sum(1 for d in durs if d >= 10),
                      what_was_going_on=dict(starts.most_common()), where=dict(where.most_common()),
                      edge_median_cm=round(st.median([e["edge"] for e in eps if e["edge"] is not None]), 1) if eps else None)
    R["bunch_eps"] = eps
    # ---------------------------------------------------------------- edge rule vs the loop
    ej = rd(D, "edge_judgement.csv")
    need = [float(r["need_cm"]) for r in ej if r["need_cm"]]
    unc = [float(r["unc_cm"]) for r in ej if r["unc_cm"]]
    dis = [float(r["disagree_cm"]) for r in ej if r["disagree_cm"]]
    uns = [r for r in ej if r["state"] == "unsure"]
    on_loop_unsure = sum(1 for r in uns if r["x"] and abs(edist(float(r["x"]), float(r["y"])) - CO.INSET) <= 5.0)
    cs = rd(D, "curve_search.csv")
    cu = [float(r["unc_cm"]) for r in cs if r["unc_cm"]]
    holds = [b for b in brk if b[3].startswith("unsure near an edge")]
    ev = rd(D, "events.csv")
    R["edge"] = dict(need_median=round(st.median(need), 2) if need else None, need_p90=round(q(need, 0.9), 2) if need else None,
                     need_over_loop_pct=round(100 * sum(1 for v in need if v > CO.INSET) / max(1, len(need)), 1),
                     unc_median=round(st.median(unc), 2) if unc else None, unc_p90=round(q(unc, 0.9), 2) if unc else None,
                     disagree_median=round(st.median(dis), 2) if dis else None, disagree_p90=round(q(dis, 0.9), 2) if dis else None,
                     unsure_judgements=len(uns), unsure_on_loop_band=on_loop_unsure,
                     unsure_why=dict(collections.Counter(("disagree" if "camera's" in r["why"] else "stale camera" if "fresh" in r["why"] else r["why"][:30]) for r in uns)),
                     unsure_disagree_median=round(st.median([float(r["disagree_cm"]) for r in uns if r["disagree_cm"]]), 2) if uns else None,
                     search_unc_median=round(st.median(cu), 2) if cu else None,
                     holds=len(holds), hold_s=round(sum(b[1] for b in holds), 1),
                     backouts=sum(1 for e in ev if e["kind"] == "backs out along its track"),
                     unsure_events=sum(1 for e in ev if e["kind"] == "unsure near an edge"))
    # turn need a robot ON the loop would have had: 6.72 + unc + 5 (camera edge bias); unc read from curve_search rows
    # made within 3 cm of the loop
    on = [float(r["unc_cm"]) for r in cs if r["unc_cm"] and abs(edist(float(r["x"]), float(r["y"])) - CO.INSET) <= 3.0]
    R["edge"]["searches_near_loop"] = len(on)
    R["edge"]["unc_on_loop_median"] = round(st.median(on), 2) if on else None
    # ---------------------------------------------------------------- off plan
    op = [e for e in ev if e["kind"] == "off plan"]
    import re
    kinds_ = collections.Counter()
    sizes = collections.defaultdict(list)
    for e in op:
        m = re.search(r"off its piece by ([0-9.]+) cm", e["text"])
        how = "re-aimed, no stop" if "no stop" in e["text"] else ("heading re-set + stop" if "heading re-set" in e["text"]
                                                                  else "stopped, re-planned")
        what = "off its piece" if m else "rest of piece breaks the edge rule"
        kinds_[(e["robot"], what, how)] += 1
        if m:
            sizes[e["robot"]].append(float(m.group(1)))
    halts = [e for e in op if "no stop" not in e["text"]]
    cost = []
    for e in halts:
        t = float(e["t"])
        ts, vs = sp.get(e["robot"], ([], []))
        i = bisect.bisect_left(ts, t)
        j = i
        while j < len(ts) and vs[j] < 1.0 or (j < len(ts) and ts[j] - t < 0.3):
            j += 1
        k = j
        while k < len(ts) and vs[k] < 1.0:
            k += 1
        cost.append(min(30.0, (ts[k] - t) if k < len(ts) else 0.0))
    R["offplan"] = dict(n=len(op), by=dict(("%s | %s | %s" % k, v) for k, v in sorted(kinds_.items())),
                        size_median={n: round(st.median(v), 2) for n, v in sizes.items() if v},
                        size_p90={n: round(q(v, 0.9), 2) for n, v in sizes.items() if v},
                        halts=len(halts), halt_cost_s=round(sum(cost), 1),
                        halt_cost_median_s=round(st.median(cost), 2) if cost else None)
    # ---------------------------------------------------------------- late fixes
    lf = rd(D, "late_fix.csv")
    rates = [float(r["rate"]) for r in lf if r.get("rate")]
    ev_lf = [e for e in ev if e["kind"] == "late fixes"]
    prior = sum(1 for e in ev_lf if "(prior)" in e["text"])
    slow_t = collections.defaultdict(float)
    last = {}
    for r in sorted(lf, key=lambda z: float(z["t"])):
        n, t = r["robot"], float(r["t"])
        if n in last and last[n][1] < 1.0:
            slow_t[n] += min(10.0, t - last[n][0])
        sc = 1.0 if r["what"] == "full speed" else float(r["what"].split()[-1]) if r["what"].startswith("scale") else 1.0
        last[n] = (t, sc)
    R["late"] = dict(rows=len(lf), what=dict(collections.Counter(r["what"].split()[0] + (" 0" if r["what"] == "scale 0.00" else "")
                                                               for r in lf)),
                     rate_median=round(st.median(rates), 3) if rates else None, rate_p90=round(q(rates, 0.9), 3) if rates else None,
                     rate_over_0p5_pct=round(100 * sum(1 for v in rates if v > 0.5) / max(1, len(rates)), 1),
                     events=len(ev_lf), events_saying_prior=prior,
                     slowed_s={n: round(v, 1) for n, v in slow_t.items()}, slowed_s_total=round(sum(slow_t.values()), 1),
                     waits=sum(1 for r in lf if r["what"] == "scale 0.00"),
                     delay_median=round(st.median([float(r["delay_s"]) for r in lf]), 2) if lf else None)
    # ---------------------------------------------------------------- accuracy
    fol = collections.defaultdict(list)
    for r in rd(D, "follow.csv"):
        try:
            if r["state"] == "nopose":
                continue
            fol[r["robot"]].append((float(r["t_recv"]), int(r["ms"]), r["run"], float(r["x_cm"]), float(r["y_cm"])))
        except ValueError:
            pass
    acc = {}
    for n in NAMES:
        F = sorted(fol[n])
        off = {}
        for tr, ms, run, x, y in F:
            off[run] = min(off.get(run, 1e18), tr - ms / 1000.0)
        A = sorted((ms / 1000.0 + off[run], x, y) for tr, ms, run, x, y in F)       # robot's own clock
        B = [(tr, x, y) for tr, ms, run, x, y in F]                                # arrival clock
        res = {}
        for lab, S in (("arrival", B), ("own clock", A)):
            ts = [z[0] for z in S]
            for shift in (0.0, -0.1, -0.2, -0.3, 0.1, 0.2):
                errs, errs_m, errs_s = [], [], []
                for t, cx, cy in cam[n]:
                    tt = t + shift
                    i = bisect.bisect_right(ts, tt)
                    if i == 0 or i >= len(ts) or ts[i] - ts[i - 1] > 0.6:
                        continue
                    a_, b_ = S[i - 1], S[i]
                    f = (tt - a_[0]) / max(1e-6, b_[0] - a_[0])
                    ex, ey = a_[1] + f * (b_[1] - a_[1]), a_[2] + f * (b_[2] - a_[2])
                    d = math.hypot(ex - cx, ey - cy)
                    errs.append(d)
                    ssh = standing_share(sp, n, t - 0.5, t + 0.5)
                    (errs_s if (ssh is not None and ssh > 0.8) else errs_m).append(d)
                if errs:
                    res["%s %+.1f s" % (lab, shift)] = dict(n=len(errs), within=round(100 * sum(1 for d in errs if d <= HALF_BODY) / len(errs), 2),
                                                          med=round(st.median(errs), 2), p95=round(q(errs, 0.95), 2), p99=round(q(errs, 0.99), 2),
                                                          standing_med=round(st.median(errs_s), 2) if errs_s else None,
                                                          driving_med=round(st.median(errs_m), 2) if errs_m else None,
                                                          driving_within=round(100 * sum(1 for d in errs_m if d <= HALF_BODY) / max(1, len(errs_m)), 2))
        acc[n] = res
    R["accuracy"] = acc
    # ---------------------------------------------------------------- battery
    bt = collections.defaultdict(list)
    for r in rd(D, "battery.csv"):
        bt[r["robot"]].append((float(r["t"]), float(r["pct"])))
    R["battery"] = {n: dict(first=v[0][1], last=v[-1][1], per_hour=round((v[0][1] - v[-1][1]) / ((v[-1][0] - v[0][0]) / 3600), 1))
                    for n, v in bt.items() if len(v) > 1 and v[-1][0] > v[0][0]}
    return R


ALL = [analyse(D) for D in RUNS]
for R in ALL:
    print("=" * 100)
    print(R["run"], "span", R["span_s"], "s")
    for k, v in R.items():
        if k in ("run", "span_s", "bunch_eps"):
            continue
        if k == "accuracy":
            for n, res in v.items():
                for lab, z in res.items():
                    if lab.endswith(("+0.0 s", "-0.2 s", "-0.3 s", "-0.1 s")):
                        print("  acc", n, lab, z)
            continue
        print(" ", k, json.dumps(v))
    print("  bunch episodes >= 10 s:")
    for e in sorted(R["bunch_eps"], key=lambda z: -z["dur"])[:12]:
        print("   ", e)
if OUT:
    json.dump(ALL, open(OUT, "w"), indent=1)
