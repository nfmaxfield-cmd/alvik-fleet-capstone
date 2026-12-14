#!/usr/bin/env python3
# Home run 14 Dec 2026 14:03 (20261214-140334-freeroam, e32, Right alone): the brief pauses Nick saw ("very short
# stops occasionally"), what came just before each, and the off-plan / slip / camera counts per hour, against the
# smooth first 67.6 min of 11 Dec 19:05 and the 11 Dec 12:40 run. Read only.
# usage: python3 -I pauses_1214.py RUN_1214 RUN_1211_1905 RUN_1211_1240 [--json OUT.json]
# v1 2026-12-14: first version.
#   pause (the task's definition)  a stretch of the robot's OWN raw rows (raw.csv) with true speed under 1 cm/s AND
#             turn under 4 deg/s (true speed = v_cms / 10.8, turn = w_dps / 1.08, as e32_4h.py) lasting 0.15 s or
#             more, timed on the robot's own clock (raw ms: first still row to first moving row). Split by length:
#             0.15-0.5 s (what Nick saw as "very short stops"), 0.5-2 s, 2 s and over. 0.15 s is the task's figure
#             (e33's); 0.5 s and 2 s are the stand and e34 limits. Sorting only: DOE no.
#   pause (e34's definition)       |v_cms| under 3 (0.3 cm/s), 0.15 s to under 2 s, as e34/offplan_replay.py, given
#             so today's numbers sit beside e34's 32 per hour.
#   cause     the events (events.csv) from 1.2 s before the pause starts to 1.0 s after (e34's match window, CHOSEN,
#             DOE no) or, for a pause longer than 0.5 s, to 0.5 s after it ends (an out-and-back's "CORRECTED" comes at
#             the end of its stand), first match in this order: start-up (first 2 min of the roam); identity out-and-back drive or
#             camera CORRECTED set; contact / pushing; off-plan halt ("halt: off plan" / "stopped, re-planned");
#             unsure near an edge; stuck halt (wheels against camera: "new move"); a dropped piece started;
#             heading set / confirmed / re-set; creep / rescue / back off; slip call; lost piece report; else
#             "between pieces (no event)" - for these, whether a piece (moves.csv end time) finished within 0.3 s.
#   per hour  off-plan events, off-plan halts (stopped), re-aims (no stop), slip calls, stuck halts, identity drives.
import sys, os, csv, json, bisect, statistics as st, collections

ORDER = ["start-up (first 2 min)", "identity out-and-back / camera set", "contact (pushing)", "off-plan halt",
         "unsure near an edge", "stuck halt", "a dropped piece started", "heading set / confirmed / re-set",
         "creep / rescue / back off", "slip call", "lost piece report", "between pieces (no event)"]


def rd(D, f):
    p = os.path.join(D, f)
    return list(csv.DictReader(open(p))) if os.path.exists(p) else []


def classify(txts, tp, t0):
    j = " | ".join(txts)
    if tp - t0 < 120:
        return ORDER[0]
    if "identity drive" in j or "CORRECTED" in j or "identity is checked" in j:
        return ORDER[1]
    if "contact" in j:
        return ORDER[2]
    if "halt: off plan" in j or "stopped, re-planned" in j:
        return ORDER[3]
    if "unsure near an edge" in j:
        return ORDER[4]
    if "halt: stuck" in j:
        return ORDER[5]
    if "dropped piece" in j:
        return ORDER[6]
    if "heading" in j:
        return ORDER[7]
    if "creep" in j or "rescue" in j or "back off" in j or "backs out" in j:
        return ORDER[8]
    if j.startswith("slip") or "| slip" in j:
        return ORDER[9]
    if "lost report" in j:
        return ORDER[10]
    return ORDER[11]


def analyse(D, t_len=None):
    mo = rd(D, "motion.csv")
    t0 = min(float(r["t"]) for r in mo)
    t1 = max(float(r["t"]) for r in mo)
    if t_len:
        t1 = min(t1, t0 + t_len)
    hours = (t1 - t0) / 3600
    ev = [e for e in rd(D, "events.csv") if e["kind"] not in ("camera object", "camera trust", "own floor")]
    for e in ev:
        e["t"] = float(e["t"])
    et = [e["t"] for e in ev]
    ends = sorted(float(m["t"]) for m in rd(D, "moves.csv"))
    P = {"task": [], "e34": []}
    cur = {"task": None, "e34": None}
    with open(os.path.join(D, "raw.csv")) as f:
        for r in csv.DictReader(f):
            try:
                t, ms = float(r["t_recv"]), float(r["ms"]) / 1000.0
                v, w = float(r["v_cms"]), float(r["w_dps"])
            except (ValueError, KeyError):
                continue
            if t < t0 or t > t1:
                continue
            still = {"task": abs(v) / 10.8 < 1.0 and abs(w) / 1.08 < 4.0, "e34": abs(v) < 3.0}
            for k in P:
                if still[k]:
                    if cur[k] is None:
                        cur[k] = (ms, t)
                elif cur[k] is not None:
                    d = ms - cur[k][0]
                    if d >= 0.15:
                        P[k].append((cur[k][1], d))
                    cur[k] = None
    out = dict(run=os.path.basename(D.rstrip("/")), minutes=round((t1 - t0) / 60, 1))
    tp_ = P["task"]
    short = [p for p in tp_ if p[1] < 0.5]
    mid = [p for p in tp_ if 0.5 <= p[1] < 2.0]
    long_ = [p for p in tp_ if p[1] >= 2.0]
    e34 = [p for p in P["e34"] if p[1] < 2.0]
    out["pauses"] = dict(all_n=len(tp_), all_per_h=round(len(tp_) / hours, 1),
                         short_015_05_n=len(short), short_per_h=round(len(short) / hours, 1),
                         mid_05_2_n=len(mid), mid_per_h=round(len(mid) / hours, 1),
                         long_2plus_n=len(long_), long_per_h=round(len(long_) / hours, 1),
                         median_s=round(st.median([p[1] for p in tp_]), 2) if tp_ else None,
                         short_median_s=round(st.median([p[1] for p in short]), 2) if short else None,
                         share_02_04_pct=round(100 * sum(1 for p in tp_ if 0.2 <= p[1] <= 0.4) / len(tp_), 1) if tp_ else None,
                         longest_s=round(max(p[1] for p in tp_), 2) if tp_ else None,
                         e34_def_n=len(e34), e34_def_per_h=round(len(e34) / hours, 1))
    hist = collections.Counter()
    for p in tp_:
        b = min(10, int(p[1] / 0.1))
        hist["%.1f-%.1f" % (b * 0.1, b * 0.1 + 0.1) if b < 10 else "1.0+"] += 1
    out["duration_hist"] = dict(sorted(hist.items()))
    cats, near_end, rows = collections.Counter(), 0, []
    cats_short = collections.Counter()
    for tp, d in tp_:
        lo, hi = bisect.bisect_left(et, tp - 1.2), bisect.bisect_right(et, tp + max(1.0, d + 0.5))
        txts = ["%s: %s" % (e["kind"], e["text"]) for e in ev[lo:hi]]
        c = classify(txts, tp, t0)
        cats[c] += 1
        if d < 0.5:
            cats_short[c] += 1
        if c == ORDER[-1]:
            i = bisect.bisect_left(ends, tp - 0.3)
            if i < len(ends) and ends[i] <= tp + 0.3:
                near_end += 1
        rows.append(dict(min=round((tp - t0) / 60, 2), s=round(d, 2), cause=c))
    out["causes"] = {c: dict(n=cats[c], per_h=round(cats[c] / hours, 1)) for c in ORDER if cats[c]}
    out["causes_short_only"] = {c: cats_short[c] for c in ORDER if cats_short[c]}
    out["between_pieces_at_a_piece_end"] = near_end
    win = collections.defaultdict(collections.Counter)
    for r in rows:
        win[int(r["min"] // 30)]["all"] += 1
        win[int(r["min"] // 30)][r["cause"]] += 1
    out["per_30min"] = {"%d-%d min" % (30 * k, 30 * k + 30): dict(v) for k, v in sorted(win.items())}
    evall = [e for e in rd(D, "events.csv") if t0 <= float(e["t"]) <= t1]
    off = [e for e in evall if e["kind"] == "off plan"]
    out["per_h"] = dict(off_plan_events=round(len(off) / hours, 1),
                        off_plan_halts=round(sum(1 for e in off if "stopped, re-planned" in e["text"]) / hours, 1),
                        re_aims=round(sum(1 for e in off if "re-aimed" in e["text"]) / hours, 1),
                        heading_resets=round(sum(1 for e in off if "heading re-set" in e["text"]) / hours, 1),
                        unsure_halts=round(sum(1 for e in evall if e["kind"] == "halt" and "unsure" in e["text"]) / hours, 1),
                        slip_calls=round(sum(1 for e in evall if e["kind"] == "slip") / hours, 1),
                        stuck_halts=round(sum(1 for e in evall if e["kind"] == "stuck") / hours, 1),
                        identity_drives=round(sum(1 for e in evall if e["kind"] == "identity drive") / hours, 1),
                        contacts=round(sum(1 for e in evall if e["kind"] == "contact") / hours, 1))
    out["off_plan_halts_n"] = sum(1 for e in off if "stopped, re-planned" in e["text"])
    out["pause_list"] = rows
    return out


if __name__ == "__main__":
    A = [a for a in sys.argv[1:] if not a.startswith("--")]
    OUT = sys.argv[sys.argv.index("--json") + 1] if "--json" in sys.argv else None
    res = {"14 Dec whole": analyse(A[0]), "14 Dec first 67.6 min": analyse(A[0], 67.6 * 60),
           "11 Dec 19:05 first 67.6 min": analyse(A[1], 67.6 * 60), "11 Dec 12:40": analyse(A[2])}
    if OUT:
        json.dump(res, open(OUT, "w"), indent=1)
    for k, v in res.items():
        print("==", k, v["run"], v["minutes"], "min")
        for f in ("pauses", "duration_hist", "causes", "causes_short_only", "between_pieces_at_a_piece_end", "per_h",
                  "off_plan_halts_n", "per_30min"):
            print("  ", f, json.dumps(v[f]))
