#!/usr/bin/env python3
"""e37 fleet-continuity bench (17 Dec): the coord bench (coord_bench.run: the hard simulator, measured realism, the
Pi's modelled pass time) with every stop measured the way the home runs are measured and given a cause. Simulator and
logs only: nothing here touches a robot, a Pi or a camera.

Metric (Nick's definitions, the robots' OWN wheel readings, the RAW rows as the controller receives them; the same
arithmetic as /weekly/drive_compare.py and docs/results/home-2026-12-14-e32-right-4h/drive_compare_1214.py):
  standing   speed under 1 cm/s and turn under 4 deg/s
  a stop     0.5 s or more standing, moving blips under 0.3 s merged; a gap of over 1 s with no RAW row is a stop
  driving %  share of time with speed 1 cm/s or more
  median unbroken drive  the median stretch between stops

Cause of a stop (first that applies; from the controller's own words at the time: its events, its "why at zero" note,
the piece it was on, and what refused its candidates):
  see CAUSES below. The same classifier runs on a real run folder (events.csv, raw.csv, moves.csv): `real`.

    python3 tools/fleet/e37_bench.py run --robots 3 --seed 1 --minutes 20 --json out.json
    python3 tools/fleet/e37_bench.py run --robots 2 --seed 1 --gate          # the e34 gate's fault set
    python3 tools/fleet/e37_bench.py real /path/to/20261211-083107-freeroam --json out.json
    python3 tools/fleet/e37_bench.py summarize a.json b.json ...

Version / changelog:
  e37-bench-2026-12-17a  first version.
"""
import argparse
import bisect
import collections
import csv
import json
import os
import statistics as st
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
VERSION = "e37-bench-2026-12-17a"

V_STAND, W_STAND = 1.0, 4.0     # Nick's definition (not chosen here)
STOP_S, BLIP_S, GAP_S = 0.5, 0.3, 1.0
LOOK_BACK_S = 1.5   # chosen: an event up to this long before a stop's start can be its cause (the halt -> wheels at
                    # zero lag: STOP_LAG 0.3 s + the firmware's ramp + one pass). DOE: no (a reading aid, not a control)

# (label, test on the stop's evidence). ev: list of (kind, text) lower-cased; zw: list of why-zero notes; mv: move
# kinds; ref: Counter of refusal reasons; first match wins.
CAUSES = (
    "tilt / hang recovery",
    "contact or wheel stall (pushing, stall cut, back off)",
    "off-plan halt",
    "heading check / heading re-set",
    "identity (out-and-back, light, camera set)",
    "lost / camera fix wait",
    "edge-uncertainty hold (unsure near an edge, veer, edge rescue)",
    "front stop / reflex (collision yield)",
    "waits for another robot (holds on the loop, no room, reservation)",
    "no curve fits: edge rule",
    "no curve fits: other",
    "self-rescue ladder / creep",
    "piece late (coast ran out, horizon ran out, replan pause)",
    "slip call",
    "other halt",
    "start-up (first 30 s)",
    "between pieces (no reason logged)",
    "no wheel rows for over 1 s (a gap in the robot's own reports)",
)


def classify(ev, zw, mv, ref, t_run):
    txt = " | ".join("%s: %s" % (k, t) for k, t in ev).lower()
    z = " | ".join(zw).lower()
    m = " ".join(mv).lower()
    al = txt + " || " + z
    if "tilt" in al or "hung" in al or "hang" in al:
        return CAUSES[0]
    if "stall" in al or "contact" in al or "pushing" in al or "wheel failed" in al:
        return CAUSES[1]
    if "off plan" in al:
        return CAUSES[2]
    if "heading" in al and ("check" in al or "re-set" in al or "confirm" in al or "in doubt" in al or "unknown" in al):
        return CAUSES[3]
    if ("identity" in al or "its identity light" in z) and "self-rescue" not in z:
        return CAUSES[4]
    lostw = ("lost: " in z or "late fixes" in z or "find-me" in z or "find me" in txt or "waits for the camera" in al
             or "no pictures" in al or "search:" in z)
    nofit0 = "no curve fits" in z or "stop-turn" in z or "coast ran out" in z
    if lostw and not nofit0:
        return CAUSES[5]
    if "unsure" in al or "veer" in al or "rescue-edge" in al or "edge hold" in al or "its shape near an edge" in al:
        return CAUSES[6]
    if "front stop" in al or "reflex" in al or "trophy" in al or "its own" in z:
        return CAUSES[7]
    rob = sum(v for k, v in ref.items() if k.startswith("robot"))
    edg = sum(v for k, v in ref.items() if "edge" in k or "loop disc" in k)
    if "holds its place" in al or "waits for room" in al or "train hold" in al:
        return CAUSES[8]
    nofit = "no curve fits" in al or "stop-turn" in al or "back onto the loop" in z or (
        "coast ran out" in z and (rob + edg) >= 20)
    if nofit or "creep" in al or "self-rescue" in al:
        if rob > 0 and rob >= edg:
            return CAUSES[8]
        if nofit and edg > 0:
            return CAUSES[9]
        if nofit:
            return CAUSES[10]
        return CAUSES[11]
    if lostw:
        return CAUSES[5]
    if "coast ran out" in al or "horizon" in al or "piece was late" in al:
        return CAUSES[12]
    if "slip" in txt:
        return CAUSES[13]
    if "halt" in al:
        return CAUSES[14]
    if rob > 0 and rob >= edg:
        return CAUSES[8]
    if t_run < 30.0:
        return CAUSES[15]
    return CAUSES[16]


def stops_of(R):
    """R: sorted (t, v_cms, w_dps). Returns (stands [(t0, t1)], dict of the metric). drive_compare.py's arithmetic."""
    drv = tot = 0.0
    stands, cur, mvs = [], None, None
    for a, b in zip(R, R[1:]):
        dt = min(b[0] - a[0], 0.5)
        tot += dt
        if abs(a[1]) >= V_STAND:
            drv += dt
        still = abs(a[1]) < V_STAND and abs(a[2]) < W_STAND or (b[0] - a[0]) > GAP_S
        if still:
            cur = [a[0], b[0]] if cur is None else [cur[0], b[0]]
            mvs = None
        elif cur is not None:
            mvs = a[0] if mvs is None else mvs
            if b[0] - mvs >= BLIP_S:
                if cur[1] - cur[0] >= STOP_S:
                    stands.append(tuple(cur))
                cur, mvs = None, None
    if cur and cur[1] - cur[0] >= STOP_S:
        stands.append(tuple(cur))
    span = R[-1][0] - R[0][0]
    edges = [R[0][0]] + [x for s_ in stands for x in s_] + [R[-1][0]]
    gaps = [edges[i + 1] - edges[i] for i in range(0, len(edges) - 1, 2)]
    gaps = [g for g in gaps if g > BLIP_S]
    return stands, dict(span_min=round(span / 60.0, 1), driving_pct=round(100.0 * drv / max(tot, 1e-9), 1),
                        stops_per_h=round(len(stands) * 3600.0 / max(span, 1e-9), 1), stops=len(stands),
                        stand_s=round(sum(b - a for a, b in stands), 1),
                        drives_s=[round(g, 1) for g in gaps], stands_s=[round(b - a, 2) for a, b in stands],
                        median_drive_s=round(st.median(gaps), 1) if gaps else 0.0,
                        longest_drive_s=round(max(gaps), 1) if gaps else 0.0)


def window(rows, t0, t1):
    """rows sorted by t (first field)."""
    i = bisect.bisect_left(rows, (t0,))
    out = []
    while i < len(rows) and rows[i][0] <= t1:
        out.append(rows[i])
        i += 1
    return out


def causes_for(raw, events, zeros, moves, refs, t_start):
    """Per robot: the metric, and each stop with its cause."""
    res, by = {}, collections.Counter()
    by_s = collections.Counter()
    stops_all = []
    for n, R in raw.items():
        R.sort()
        if len(R) < 100:
            continue
        stands, m = stops_of(R)
        cz = collections.Counter()
        for (a, b) in stands:
            ev = [(q[1], q[2]) for q in window(events.get(n, []), a - LOOK_BACK_S, b)]
            zw = [q[1] for q in window(zeros.get(n, []), a - LOOK_BACK_S, b)]
            zq = zeros.get(n, [])
            i = bisect.bisect_left(zq, (a - LOOK_BACK_S,)) - 1
            if i >= 0 and a - zq[i][0] < 6.0:
                zw.insert(0, zq[i][1])          # the note standing when the stop began
            mv = [q[1] for q in window(moves.get(n, []), a - LOOK_BACK_S, b)]
            ref = collections.Counter()
            for q in window(refs.get(n, []), a - LOOK_BACK_S, b):
                ref[q[1]] += 1
            c = classify(ev, zw, mv, ref, a - t_start)
            rw = window(R, a, b)
            gp = max([y[0] - x[0] for x, y in zip(rw, rw[1:])] or [0.0])
            if gp > GAP_S and c in (CAUSES[15], CAUSES[16]):
                c = CAUSES[17]
            cz[c] += 1
            by[c] += 1
            by_s[c] += b - a
            stops_all.append(dict(robot=n, t=round(a - t_start, 2), dur=round(b - a, 2), cause=c, rows=len(rw),
                                  max_row_gap=round(gp, 2),
                                  ev=[("%s: %s" % e)[:90] for e in ev][:6], zero=[z[:70] for z in zw][:4],
                                  ref=dict(ref.most_common(4)), mv=mv[-3:]))
        m["causes"] = dict(cz)
        res[n] = m
    return res, dict(by), {k: round(v, 1) for k, v in by_s.items()}, stops_all


# ---------------------------------------------------------------------------------------------------------------
def run_sim(a):
    os.environ.setdefault("MIRLT_PLAN_SLOWDOWN", "0")
    for kv in a.env or []:
        k, _, v = kv.partition("=")
        os.environ[k] = v
    import coord_bench as CB
    raw, events, zeros, moves, refs = ({}, {}, {}, {}, {})
    hold = {}
    Base = CB.Recorder

    class Rec(Base):
        def __init__(self, s):
            Base.__init__(self, s)
            c = s.ctrl
            hold["s"] = s
            f_raw, f_ev, f_wz, f_ok, f_why = c.on_raw_full, c.event, c.why_zero, c.curve_ok, c._why
            cur = [None]

            def on_raw_full(name, t, v_cms, w_dps, *x, **k):
                if v_cms is not None:
                    raw.setdefault(name, []).append((float(t), float(v_cms), float(w_dps or 0.0)))
                return f_raw(name, t, v_cms, w_dps, *x, **k)

            def event(r, kind, text, *x, **k):
                n = getattr(r, "name", None)
                if n:
                    events.setdefault(n, []).append((s.t, str(kind), str(text)[:160]))
                return f_ev(r, kind, text, *x, **k)

            def why_zero(r, why):
                q = zeros.setdefault(r.name, [])
                if not q or q[-1][1] != why or s.t - q[-1][0] > 0.5:
                    q.append((s.t, str(why)))
                return f_wz(r, why)

            def curve_ok(r, tr, *x, **k):
                cur[0] = r.name
                return f_ok(r, tr, *x, **k)

            def why(what):
                if cur[0]:
                    w_ = "robot" if str(what).startswith("robot ") else str(what)
                    refs.setdefault(cur[0], []).append((s.t, w_))
                return f_why(what)
            c.on_raw_full, c.event, c.why_zero, c.curve_ok, c._why = on_raw_full, event, why_zero, curve_ok, why
            self._mk = {}

        def step(self):
            Base.step(self)
            s = self.s
            for n, r in s.ctrl.R.items():
                k = "%s/%s" % (r.mode, (r.move or {}).get("kind"))
                if self._mk.get(n) != k:
                    self._mk[n] = k
                    moves.setdefault(n, []).append((s.t, k))
    CB.Recorder = Rec
    kw = dict(faults=not a.no_faults, fobj=not a.no_faults, fw=a.fw, robots=a.robots, site=a.site, factor=a.factor)
    if a.gate:
        # the e34 / e35 gate's set (docs/results/e34/gate.sh): every real fault on
        kw.update(cam_lag=0.55, floor=(10.5, 16.0, 0.01), dead_camera="0.6:18", tight=3.0, case="hdc@0.3",
                  wheel_jam=CB.E32_FAULTS["wheel_jam"], body_block=CB.E32_FAULTS["body_block"],
                  cam_bias=CB.E32_FAULTS["cam_bias"])
    else:
        kw.update(cam_lag=0.55, body_block=True)
    out = CB.run(a.coord or os.environ.get("MIRLT_COORD") or "train", a.seed, a.minutes, **kw)
    res, by, by_s, stops = causes_for(raw, events, zeros, moves, refs, 0.0)
    rh = sum(v["span_min"] for v in res.values()) / 60.0
    keep = ("moving_pct", "falls", "robot_contacts", "robot_contact_s", "hard_stops", "pass_med_s", "pass_p95_s",
            "min_gap_cm", "edge_min_body_cm", "halts", "offplan_halts", "offplan_steered", "wheel_failed",
            "stall_s_per_robot_h", "roam_alarms", "wall_s", "halt_why", "coord", "env", "sim_front_stops")
    o = dict(version=VERSION, kind="sim", robots_n=a.robots, site=a.site or "home", seed=a.seed, minutes=a.minutes,
             gate=bool(a.gate), faults=not a.no_faults, env_set=list(a.env or []), robots=res, causes=by, causes_s=by_s,
             robot_h=round(rh, 3), bench={k: out.get(k) for k in keep}, stops=stops if a.stops else stops[:0])
    if a.json:
        with open(a.json, "w") as f:
            json.dump(o, f, default=str)
    show(o)
    return o


def run_real(a):
    D = a.dir
    raw, events, zeros, moves, refs = ({}, {}, {}, {}, {})
    mo = list(csv.DictReader(open(os.path.join(D, "motion.csv"))))
    t0 = min(float(r["t"]) for r in mo)
    t1 = max(float(r["t"]) for r in mo)
    if a.minutes:
        t1 = min(t1, t0 + a.minutes * 60.0)
    with open(os.path.join(D, "raw.csv")) as f:
        rr = csv.reader(f)
        ix = {k: i for i, k in enumerate(next(rr))}
        for q in rr:
            try:
                t = float(q[1])
                if t0 <= t <= t1:
                    raw.setdefault(q[0], []).append((t, float(q[ix["v_cms"]]) / 10.8, float(q[ix["w_dps"]]) / 1.08))
            except (ValueError, IndexError):
                pass
    ev_t0 = None
    for r in csv.DictReader(open(os.path.join(D, "events.csv"))):
        try:
            t = float(r["t"])
        except (ValueError, KeyError, TypeError):
            continue
        ev_t0 = t if ev_t0 is None else ev_t0
        events.setdefault(r.get("robot", "-"), []).append((t, str(r.get("kind")), str(r.get("text"))[:160]))
    # events.csv's clock: the controller's (run seconds or epoch). Put it on raw.csv's clock by the first rows.
    off = 0.0
    if ev_t0 is not None and abs(ev_t0 - t0) > 3600.0:
        off = t0 - ev_t0 if ev_t0 < 1e6 else 0.0
    if off:
        events = {n: [(t + off, k, x) for t, k, x in v] for n, v in events.items()}
    for n in events:
        events[n].sort()
    p = os.path.join(D, "zeros.csv")
    if os.path.exists(p):
        for r in csv.DictReader(open(p)):
            try:
                t = float(r["t"]) + off
            except (ValueError, KeyError, TypeError):
                continue
            zeros.setdefault(r.get("robot", "-"), []).append((t, str(r.get("why") or r.get("text") or "")))
        for n in zeros:
            zeros[n].sort()
    p = os.path.join(D, "curve_search.csv")
    if os.path.exists(p) and a.refs:
        for r in csv.DictReader(open(p)):
            try:
                t = float(r["t"]) + off
            except (ValueError, KeyError, TypeError):
                continue
            w_ = str(r.get("why") or r.get("refused") or "")
            for part in w_.replace(";", ",").split(","):
                q_ = part.strip().rsplit(" ", 1)
                if not q_[0]:
                    continue
                k_ = "robot" if q_[0].startswith("robot") else q_[0]
                n_ = int(q_[1]) if len(q_) > 1 and q_[1].isdigit() else 1
                refs.setdefault(r.get("robot", "-"), []).extend([(t, k_)] * min(n_, 50))
        for n in refs:
            refs[n].sort()
    res, by, by_s, stops = causes_for(raw, events, zeros, moves, refs, t0)
    rh = sum(v["span_min"] for v in res.values()) / 60.0
    o = dict(version=VERSION, kind="real", dir=os.path.basename(D.rstrip("/")), robots_n=len(res), robots=res, causes=by,
             causes_s=by_s, robot_h=round(rh, 3), stops=stops if a.stops else [])
    if a.json:
        with open(a.json, "w") as f:
            json.dump(o, f, default=str)
    show(o)
    return o


def show(o):
    print("%s %s robots=%s %s" % (o["kind"], o.get("dir") or ("seed %s %s min" % (o.get("seed"), o.get("minutes"))),
                                  o["robots_n"], " ".join(o.get("env_set") or [])))
    for n, v in sorted(o["robots"].items()):
        print("  %-7s driving %5.1f %%  stops/h %6.1f  median drive %6.1f s  longest %6.1f s  (%s min)" % (
            n, v["driving_pct"], v["stops_per_h"], v["median_drive_s"], v["longest_drive_s"], v["span_min"]))
    tot = sum(o["causes"].values()) or 1
    for k, v in sorted(o["causes"].items(), key=lambda q: -q[1]):
        print("    %5.1f %%  %4d  %6.1f /robot-h  %6.1f s  %s" % (100.0 * v / tot, v, v / max(o["robot_h"], 1e-9),
                                                              o["causes_s"].get(k, 0.0), k))
    if o.get("bench"):
        b = o["bench"]
        print("  falls %s  robot contacts %s (%s s)  min gap %s cm  pass p95 %s s  halts %s (off-plan %s)" % (
            b.get("falls"), b.get("robot_contacts"), b.get("robot_contact_s"), b.get("min_gap_cm"), b.get("pass_p95_s"),
            b.get("halts"), b.get("offplan_halts")))


def summarize(a):
    rows = [json.load(open(p)) for p in a.files]
    groups = collections.OrderedDict()
    for o in rows:
        k = (o.get("tag") or "", o["kind"], o.get("site", ""), o["robots_n"], " ".join(o.get("env_set") or []),
             o.get("gate"))
        groups.setdefault(k, []).append(o)
    out = []
    for k, g in groups.items():
        per = [v for o in g for v in o["robots"].values()]
        rh = sum(o["robot_h"] for o in g)
        cz = collections.Counter()
        for o in g:
            cz.update(o["causes"])
        d = dict(group=list(k), runs=len(g), robot_h=round(rh, 2),
                 driving_pct=round(st.mean(v["driving_pct"] for v in per), 1),
                 stops_per_h=round(sum(v["stops"] for v in per) / max(rh, 1e-9), 1),
                 median_drive_s=round(st.median(v["median_drive_s"] for v in per), 1),
                 median_drive_min_max=[min(v["median_drive_s"] for v in per), max(v["median_drive_s"] for v in per)],
                 falls=sum((o.get("bench") or {}).get("falls") or 0 for o in g),
                 contacts=sum((o.get("bench") or {}).get("robot_contacts") or 0 for o in g),
                 pass_p95_s=max(((o.get("bench") or {}).get("pass_p95_s") or 0) for o in g),
                 causes_per_robot_h={c: round(v / max(rh, 1e-9), 1) for c, v in cz.most_common()})
        out.append(d)
        print(json.dumps(d))
    if a.json:
        json.dump(out, open(a.json, "w"), indent=1)


def main(argv=None):
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd")
    r = sub.add_parser("run")
    r.add_argument("--robots", type=int, default=3)
    r.add_argument("--seed", type=int, default=1)
    r.add_argument("--minutes", type=float, default=20.0)
    r.add_argument("--site", default=None)
    r.add_argument("--coord", default=None)
    r.add_argument("--factor", type=float, default=None)
    r.add_argument("--fw", default="2026-12-12e33")
    r.add_argument("--gate", action="store_true", help="the e34 gate's fault set on top")
    r.add_argument("--no-faults", action="store_true")
    r.add_argument("--env", nargs="*", default=[])
    r.add_argument("--stops", action="store_true", help="keep every stop's evidence in the JSON")
    r.add_argument("--json", default=None)
    q = sub.add_parser("real")
    q.add_argument("dir")
    q.add_argument("--minutes", type=float, default=None)
    q.add_argument("--refs", action="store_true")
    q.add_argument("--stops", action="store_true")
    q.add_argument("--json", default=None)
    z = sub.add_parser("summarize")
    z.add_argument("files", nargs="+")
    z.add_argument("--json", default=None)
    a = ap.parse_args(argv)
    if a.cmd == "run":
        run_sim(a)
    elif a.cmd == "real":
        run_real(a)
    elif a.cmd == "summarize":
        summarize(a)
    else:
        ap.print_help()


if __name__ == "__main__":
    main()
