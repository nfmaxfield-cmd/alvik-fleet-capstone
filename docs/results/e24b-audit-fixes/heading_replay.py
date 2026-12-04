#!/usr/bin/env python3
"""heading_replay.py <repo> <run folders...> [--out heading_replay.json]   (e24b, audit finding 3)
The heading check after a turn (run_plan.Coordinator.turn_heading_judge: the code the robots run) replayed on every
turn of the real school runs, and every heading disagreement that STOOD in those logs.

For each turn step that finished (coordinator.jsonl; its size from plan_<n>.json):
  check  = what the check reads the first moment it has its two pictures: camera minus own heading, the tolerance,
           agreed / disagree / stale, with the check's own rules. Pictures: bridge/fixes.csv (taken at t), each given
           the time it was READ on the Pi from bridge/detect_times.csv (t_done of the same picture).
  truth  = the median of camera minus own heading over the pictures TAKEN from 0.3 s after the turn's end until the
           robot's next turn or pose reset (at most 8 s, at least 3 pictures), each against its own heading at the
           picture's own time. The robot stands or drives straight then, so timing cannot fake a difference.
  A correction is TRUE when the truth is beyond the tolerance too (same sign), FALSE when the truth is inside it.
Standing disagreements: every stretch of 1 s or more where both headings were steady and 10 deg or more apart.
Run twice: MIRLT_HEAD_BOUND=jump (e24's numbers) and the default (e24b). Read-only; `python3 -I` from outside the data.

Changelog
  2026-12-04e24b  first version.
"""
import bisect
import csv
import glob
import json
import math
import os
import sys

VERSION = "heading-replay-2026-12-04e24b"


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def med(v):
    v = sorted(v)
    return v[len(v) // 2] if v else None


def load(folder):
    run, br = os.path.join(folder, "run"), os.path.join(folder, "bridge")
    plans = {}
    for f in glob.glob(os.path.join(run, "plan_[0-9]*.json")):
        try:
            plans[int(os.path.basename(f)[5:-5])] = json.load(open(f))
        except Exception:  # noqa: BLE001
            pass
    sent, turns, resets, t0 = {}, [], [], None
    for line in open(os.path.join(run, "coordinator.jsonl"), errors="replace"):
        try:
            d = json.loads(line)
        except ValueError:
            continue
        e = d.get("event")
        if t0 is None and d.get("t"):
            t0 = float(d["t"])
        if e == "step_sent":
            try:
                stp = plans[d["plan"]]["robots"][d["robot"]]["steps"][d["i"]]
            except Exception:  # noqa: BLE001
                stp = None
            sent[(d["robot"], d["id"])] = dict(robot=d["robot"], stp=stp, t_sent=float(d["t"]))
        elif e == "step_report" and (d["robot"], d["id"]) in sent:
            q = sent[(d["robot"], d["id"])]
            if d["state"] == "started":
                q.setdefault("t_started", float(d["t"]))
                q.setdefault("pose_started", (d.get("x"), d.get("y"), d.get("th")))
            elif d["state"] == "done" and q.get("stp") and q["stp"].get("type") == "turn" and "t_started" in q:
                q["t_done"] = float(d["t"])
                turns.append(q)
        elif e in ("cam_guard_reset", "robot_rejoined", "turn_heading"):
            if e != "turn_heading" or d.get("result") == "corrected":
                resets.append((float(d["t"]), d["robot"], e, d.get("dth_deg"), d.get("d_cm"), d.get("cam"),
                               d.get("own")))
    own, cam = {}, {}
    p = os.path.join(run, "follow.csv")
    if os.path.isfile(p):
        for r in csv.DictReader(open(p, errors="replace")):
            try:
                if r["state"] != "nopose":
                    own.setdefault(r["robot"], []).append((float(r["t_recv"]), float(r["x_cm"]), float(r["y_cm"]),
                                                           float(r["th_deg"]), 0))
            except (ValueError, KeyError, TypeError):
                pass
    det = []
    p = os.path.join(br, "detect_times.csv")
    if os.path.isfile(p):
        for r in csv.DictReader(open(p, errors="replace")):
            try:
                det.append((float(r["t"]), float(r["t_done"])))
            except (ValueError, KeyError, TypeError):
                pass
    det.sort()
    dts = [x[0] for x in det]
    ages = []
    p = os.path.join(br, "fixes.csv")
    if os.path.isfile(p):
        rows = []
        for r in csv.DictReader(open(p, errors="replace")):
            try:
                rows.append((float(r["t"]), r["robot"], float(r["x"]), float(r["y"]),
                             float(r["heading"]) if r.get("heading") not in (None, "", "None") else None,
                             float(r["sigma_deg"]) if r.get("sigma_deg") not in (None, "") else None))
            except (ValueError, KeyError, TypeError):
                pass
        for t, n, x, y, th, sg in rows:
            i = bisect.bisect_left(dts, t - 0.002)
            m = [x_[1] for x_ in det[max(0, i - 2):i + 3] if abs(x_[0] - t) < 0.02]
            arr = max(m) if m else None
            if arr is not None:
                ages.append(arr - t)
            cam.setdefault(n, []).append([t, arr, x, y, "both", th, sg])
        a50 = med(ages) or 0.3
        for n in cam:
            for f in cam[n]:
                if f[1] is None:
                    f[1] = f[0] + a50
            cam[n].sort(key=lambda f: f[1])
    for n in own:
        own[n].sort()
    return turns, resets, own, cam, ages, t0


def own_at(o, ts, t):
    i = bisect.bisect_left(ts, t)
    if i <= 0:
        return o[0][3]
    if i >= len(o):
        return o[-1][3]
    a, b = o[i - 1], o[i]
    u = (t - a[0]) / max(1e-6, b[0] - a[0])
    return a[3] + wrap(b[3] - a[3]) * u


def replay(RP, folder):
    turns, resets, own, cam, ages, t0 = load(folder)
    name = os.path.basename(folder)
    out_turns, standing = [], []
    c = RP.Coordinator.__new__(RP.Coordinator)
    clock = [0.0]
    RP.now = lambda: clock[0]
    for n in sorted(own):
        o, cm = own[n], cam.get(n, [])
        ots = [q[0] for q in o]
        arr = [f[1] for f in cm]
        ft = sorted((f[0], f[5]) for f in cm if f[5] is not None)
        fts = [q[0] for q in ft]
        tr = sorted([q for q in turns if q["robot"] == n], key=lambda q: q["t_done"])
        rs = sorted(r[0] for r in resets if r[1] == n)
        # ---- standing disagreements: both headings steady, 10 deg or more apart, for 1 s or more
        ev = None
        for k, (t, th) in enumerate(ft):
            i0, i1 = bisect.bisect_left(ots, t - 0.6), bisect.bisect_right(ots, t + 0.3)
            seg = [q[3] for q in o[i0:i1]]
            if len(seg) < 3:
                continue
            steady = max(abs(wrap(x - seg[0])) for x in seg) <= 1.5
            d = wrap(th - own_at(o, ots, t))
            if steady and abs(d) >= 10.0:
                if ev is not None and t - ev["t1"] <= 1.5 and abs(wrap(d - ev["ds"][-1])) <= 6.0:
                    ev["t1"] = t
                    ev["ds"].append(d)
                else:
                    if ev is not None and ev["t1"] - ev["t0"] >= 1.0:
                        standing.append(ev)
                    ev = dict(run=name, robot=n, t0=t, t1=t, ds=[d])
            elif ev is not None and t - ev["t1"] > 1.5:
                if ev["t1"] - ev["t0"] >= 1.0:
                    standing.append(ev)
                ev = None
        if ev is not None and ev["t1"] - ev["t0"] >= 1.0:
            standing.append(ev)
        # ---- every finished turn
        for k, q in enumerate(tr):
            t_done = q["t_done"]
            nxt = next((x["t_started"] for x in tr[k + 1:] if x["t_started"] > t_done), t_done + 8.0)
            nrs = next((x for x in rs if x > t_done), t_done + 8.0)
            end = min(nxt, nrs, t_done + 8.0)
            a, b_ = bisect.bisect_left(fts, t_done + 0.3), bisect.bisect_left(fts, end)
            dd = [wrap(th - own_at(o, ots, t)) for t, th in ft[a:b_]]
            truth = med(dd) if len(dd) >= 3 else None
            # the check, as the run would have made it: tick until it has its pictures (or the next turn starts)
            b = RP.Bot(n)
            b.out = None
            b.stat = [dict(status="done", t_sent=q["t_sent"], t_started=q["t_started"], t_done=t_done,
                           pose_started=q.get("pose_started"))]
            res = None
            t = t_done
            i_lo = bisect.bisect_left(arr, t_done - 6.0)
            while t <= min(nxt, t_done + 8.0):
                clock[0] = t
                i_hi = bisect.bisect_right(arr, t)
                b.cam_hist = [tuple(f[:6]) for f in cm[max(i_lo, i_hi - 40):i_hi]]
                j0, j1 = bisect.bisect_left(ots, t - 8.0), bisect.bisect_right(ots, t)
                b.pose_hist = o[j0:j1]
                if b.pose_hist:
                    b.pose = b.pose_hist[-1][1:4]
                    use, d, tol, verdict = RP.Coordinator.turn_heading_judge(c, b, 0, t_done, None)
                    if verdict in ("agreed", "disagree"):
                        res = dict(d=round(d, 1), tol=round(tol, 1), verdict=verdict, waited_s=round(t - t_done, 2),
                                   pic_age_s=round(t - max(f[0] for f in use), 2))
                        break
                    if verdict == "stale":
                        res = dict(d=round(d, 1), tol=round(tol, 1), verdict="stale", waited_s=round(t - t_done, 2))
                t += 0.1
            row = dict(run=name, robot=n, t_run=round(t_done - (t0 or t_done), 1),
                       turn_deg=q["stp"].get("turn_deg"), truth_deg=None if truth is None else round(truth, 1),
                       truth_n=len(dd), check=res)
            out_turns.append(row)
    # ---- the camera guard's resets: would e24b's rule (no heading judged while its own heading has moved by more
    # than half the limit within the 4.1 s a picture can be old) have let the reset happen?
    guard = []
    C = RP.Coordinator
    for r in resets:
        if r[2] != "cam_guard_reset" or not r[5] or not r[6] or r[5][2] is None:
            continue
        dth = abs(wrap(r[5][2] - r[6][2]))
        o = own.get(r[1], [])
        ots = [q[0] for q in o]

        def moved(tt):
            seg = [q[3] for q in o[bisect.bisect_left(ots, tt - C.TURN_HEAD_OLDEST_S):bisect.bisect_right(ots, tt)]]
            return len(seg) >= 2 and max(abs(wrap(h - seg[-1])) for h in seg) > 0.5 * C.HEAD_GUARD_DEG
        seg1 = [q[3] for q in o[bisect.bisect_left(ots, r[0] - 2.0):bisect.bisect_right(ots, r[0] - 1.0)]]
        guard.append(dict(run=name, robot=r[1], t_run=round(r[0] - (t0 or r[0]), 1), d_cm=r[4], dth_deg=round(dth, 1),
                          heading_only=bool((r[4] or 0.0) <= 6.0 and dth > C.HEAD_GUARD_DEG),
                          own_turned_in_1s_before_deg=round(max([abs(wrap(h - seg1[0])) for h in seg1] or [0.0]), 1),
                          e24b_would_not_judge_heading=bool(moved(r[0] - C.CAM_GUARD_S) or moved(r[0]))))
    for ev in standing:
        ev.update(deg=round(med([abs(x) for x in ev["ds"]]), 1), s=round(ev["t1"] - ev["t0"], 1),
                  t_run=round(ev["t0"] - (t0 or ev["t0"]), 1), n=len(ev["ds"]))
        del ev["ds"], ev["t0"], ev["t1"]
    return out_turns, standing, ages, guard


def summarize(rows):
    chk = [r for r in rows if r["check"] and r["check"]["verdict"] in ("agreed", "disagree")]
    cor = [r for r in chk if r["check"]["verdict"] == "disagree"]
    tru = [r for r in cor if r["truth_deg"] is not None and abs(r["truth_deg"]) > r["check"]["tol"]
           and r["truth_deg"] * r["check"]["d"] > 0]
    fal = [r for r in cor if r["truth_deg"] is not None and r not in tru]
    unk = [r for r in cor if r["truth_deg"] is None]
    missed = [r for r in chk if r["check"]["verdict"] == "agreed" and r["truth_deg"] is not None
              and abs(r["truth_deg"]) > r["check"]["tol"]]
    return dict(turns=len(rows), checked=len(chk), corrections=len(cor), true=len(tru), false=len(fal),
                unknown=len(unk), stale_seen=sum(1 for r in rows if r["check"] and r["check"]["verdict"] == "stale"),
                agreed_but_truth_over_tol=len(missed),
                tol_deg=chk[0]["check"]["tol"] if chk else None,
                false_list=[(r["run"][9:15], r["robot"], r["t_run"], r["turn_deg"], r["check"]["d"], r["truth_deg"])
                            for r in fal],
                true_list=[(r["run"][9:15], r["robot"], r["t_run"], r["turn_deg"], r["check"]["d"], r["truth_deg"])
                           for r in tru],
                waited_s_median=med([r["check"]["waited_s"] for r in chk]),
                waited_s_p95=(sorted(r["check"]["waited_s"] for r in chk)[int(0.95 * len(chk))] if chk else None))


def main(argv):
    out = "heading_replay.json"
    if "--out" in argv:
        out = argv[argv.index("--out") + 1]
        argv = [a for a in argv if a not in ("--out", out)]
    repo, folders = argv[0], argv[1:]
    sys.path.insert(0, os.path.join(repo, "tools", "fleet"))
    import run_plan as RP
    res = dict(version=VERSION, run_plan=RP.VERSION.split()[0])
    for label, flag in (("before_e24", False), ("after_e24b", True)):
        RP.HEAD_MEASURED = flag
        rows, standing, ages, guard = [], [], [], []
        for f in folders:
            try:
                a, b, c_, g_ = replay(RP, f)
            except FileNotFoundError:
                continue
            rows += a
            standing += b
            ages += c_
            guard += g_
        res[label] = summarize(rows)
        res[label + "_rows"] = rows
        chk = [r["check"]["d"] for r in rows if r["check"] and r["check"]["verdict"] != "stale"
               and r["truth_deg"] is not None and abs(r["truth_deg"]) <= 10.0]
        cm_ = med(chk)
        res[label]["check_robust_sigma_deg"] = round(1.4826 * med([abs(x - cm_) for x in chk]), 2)
        res[label]["check_pairs_n"] = len(chk)
    # the measured numbers (the same in both passes)
    tr = [r["truth_deg"] for r in rows if r["truth_deg"] is not None]
    m = med(tr)
    mad = med([abs(x - m) for x in tr])
    ages.sort()
    res["measured"] = dict(
        turns_with_truth=len(tr), truth_median_deg=m, truth_robust_sigma_deg=round(1.4826 * mad, 2),
        truth_abs_p95_deg=sorted(abs(x) for x in tr)[int(0.95 * len(tr))], truth_abs_max_deg=max(abs(x) for x in tr),
        before_check_robust_sigma_deg=res["before_e24"]["check_robust_sigma_deg"],
        after_check_robust_sigma_deg=res["after_e24b"]["check_robust_sigma_deg"],
        guard_resets=guard,
        guard_resets_heading_only=sum(1 for g in guard if g["heading_only"]),
        guard_resets_heading_only_not_made_by_e24b=sum(1 for g in guard if g["heading_only"]
                                                       and g["e24b_would_not_judge_heading"]),
        picture_age_s=dict(n=len(ages), median=round(ages[len(ages) // 2], 2), p95=round(ages[int(0.95 * len(ages))], 2),
                           max=round(ages[-1], 2)) if ages else None,
        standing_disagreements=sorted(standing, key=lambda e: -e["deg"]),
        largest_standing_deg=max([e["deg"] for e in standing] or [0.0]))
    json.dump(res, open(out, "w"), indent=1)
    for k in ("before_e24", "after_e24b"):
        print(k, json.dumps(res[k]))
    print(json.dumps({k: v for k, v in res["measured"].items() if k not in ("standing_disagreements", "guard_resets")},
                     indent=1))
    for g in res["measured"]["guard_resets"]:
        print(g)
    for e in res["measured"]["standing_disagreements"][:25]:
        print(e)


if __name__ == "__main__":
    main(sys.argv[1:])
