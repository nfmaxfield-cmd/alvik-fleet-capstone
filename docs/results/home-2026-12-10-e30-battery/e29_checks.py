#!/usr/bin/env python3
# (copied unchanged from docs/results/home-2026-12-10-e30 on 2026-12-11 and run on the battery-out run 20261210-214834-freeroam, on time-window copies made by trim_run.py: phase0 0-2030 s, phase1 0-11792 s, phase2 11792-13700 s)
# (copied unchanged from docs/results/home-2026-12-10-e29 on 2026-12-10 and run on the e30 run 20261210-193619-freeroam)
# Home free roam 10 Dec 2026: the e29 run (20261210-131258-freeroam) set against the e28 run (20261210-090937-freeroam):
# pass time, fix lag and refusals, watchdog cuts, "did not move" verdicts, hard stops, accuracy against the camera,
# heading resets, track creeps, late-fix holds. Read only.
# usage: python3 -I e29_checks.py RUN_DIR [RUN_DIR ...]
# v1 2026-12-10: first version.
#   pass      pass_profile.txt (every pass counted; slow = over 0.5 s, their total work) and pi_monitor.csv (one row per
#             2 s: the passes in it, median / 95 % / max work, mean period). Count-weighted estimates weight each row by
#             its passes (2 s / mean period); time-weighted by its 2 s. They are ESTIMATES from 2 s summaries: no
#             per-pass list is logged on the Pi.
#   lag       picture -> bridge decision (bridge/events.jsonl t - t_frame), picture -> planner (camera_track.csv
#             arrived - t), the planner's measured fix delay (camera.csv), the frame saver's picture age (perf.csv)
#   refusals  follow.csv: the firmware's own counters (fixes used, refused by reason), summed by increments per run id
#   accuracy  each camera sighting (camera_track.csv) against the robot's own fused pose (follow.csv x_cm, y_cm,
#             interpolated to the picture's time on t_recv): within half a body (4.75 cm) and the 99th percentile.
#             Pairs with no follow row within 0.3 s either side are skipped.
import csv, sys, os, json, bisect, collections, math, re, statistics as st
HALF_BODY = 4.75


def q(v, p):
    v = sorted(v); return v[min(len(v) - 1, int(p * (len(v) - 1)))] if v else float("nan")


def wq(pairs, p):
    pairs = sorted(pairs); tot = sum(w for _, w in pairs); acc = 0
    for x, w in pairs:
        acc += w
        if acc >= p * tot: return x
    return pairs[-1][0]


for D in sys.argv[1:]:
    rd = lambda f: list(csv.DictReader(open(os.path.join(D, f), newline="")))
    print("=" * 100); print(os.path.basename(D.rstrip("/")))
    mo = rd("motion.csv"); T0 = min(float(r["t"]) for r in mo); T1 = max(float(r["t"]) for r in mo)
    print("roam span %.0f s" % (T1 - T0))
    # ---- pass
    head = open(os.path.join(D, "pass_profile.txt")).readline().strip()
    m = re.search(r"(\d+) of (\d+) passes were slower than ([0-9.]+) s \(([0-9.]+) s of work", head)
    if m:
        ns, na, lim, ws = int(m.group(1)), int(m.group(2)), float(m.group(3)), float(m.group(4))
        print("pass_profile: %d passes, %.1f %% slower than %.1f s; %.0f s of work in them = %.0f %% of the roam span; "
              "mean period %.2f s" % (na, 100 * ns / na, lim, ws, 100 * ws / (T1 - T0), (T1 - T0) / na))
    pm = [r for r in rd("pi_monitor.csv") if r["loop_work_ms_p50"] and T0 <= float(r["t"]) <= T1]
    cw = [(float(r["loop_work_ms_p50"]) / 1e3, 2000.0 / max(1.0, float(r["loop_period_ms"]))) for r in pm]
    tw = [(float(r["loop_work_ms_p50"]) / 1e3, 1.0) for r in pm]
    p95 = [(float(r["loop_work_ms_p95"]) / 1e3, 2000.0 / max(1.0, float(r["loop_period_ms"]))) for r in pm]
    print("pi_monitor (%d rows): pass median est. %.2f s (count-weighted), %.2f s (time-weighted); 95 %% est. %.2f s; "
          "slowest pass %.2f s" % (len(pm), wq(cw, 0.5), wq(tw, 0.5), wq(p95, 0.95),
                                   max(float(r["loop_work_ms_max"]) for r in pm) / 1e3))
    cores = {k: st.median(float(r[k]) for r in pm if r[k]) for k in ("core0", "core1", "core2", "core3", "temp_c")}
    print("cores busy (median %%) / temp: %s" % cores)
    # ---- lag
    bl = []
    for l in open(os.path.join(D, "bridge/events.jsonl")):
        try: e = json.loads(l)
        except ValueError: continue
        if e.get("kind") == "status" and "t_frame" in e: bl.append(e["t"] - e["t_frame"])
    ct = rd("camera_track.csv")
    al = [float(r["arrived"]) - float(r["t"]) for r in ct if r["arrived"]]
    bs = json.load(open(os.path.join(D, "bridge/bridge_summary.json")))
    print("picture -> bridge decision: median %.2f, 90 %% %.2f s; picture -> planner: median %.2f, 90 %% %.2f, 99 %% %.2f s"
          % (st.median(bl), q(bl, .9), st.median(al), q(al, .9), q(al, .99)))
    print("bridge: %d pictures handled in %.0f s (%.1f a second), %d skipped as behind (%.0f %% of those offered)" % (
        bs["frames"], bs["duration_s"], bs["frames"] / bs["duration_s"], bs["skipped_behind"],
        100 * bs["skipped_behind"] / (bs["frames"] + bs["skipped_behind"])))
    cam = rd("camera.csv")
    print("planner's measured fix delay (camera.csv): median of medians %.2f s, median of 90 %% %.2f s; lost after "
          "median %.2f s" % (st.median(float(r["delay_med_s"]) for r in cam), st.median(float(r["delay_p90_s"]) for r in cam),
                             st.median(float(r["lost_after_s"]) for r in cam)))
    try:
        pf = rd("perf.csv")
        print("frame saver's picture age (perf.csv, not the fix path): median %.2f s" % st.median(float(r["age_mean_s"]) for r in pf if r["age_mean_s"]))
    except FileNotFoundError:
        pass
    # ---- refusals, watchdog
    L = collections.defaultdict(list)
    for r in rd("follow.csv"):
        try: L[r["robot"]].append((float(r["t_recv"]), r["run"], *[int(r[k]) for k in ("fixes_used", "fixes_rejected", "rej_old", "rej_far", "rej_hist", "rej_future")]))
        except ValueError: pass
    tot = collections.Counter()
    for n, v in L.items():
        v.sort()
        for a, b in zip(v, v[1:]):
            if a[1] == b[1]:
                for i, k in enumerate(("used", "refused", "old", "far", "history", "future")):
                    if b[2 + i] > a[2 + i]: tot[k] += b[2 + i] - a[2 + i]
    print("fixes reaching the robots: %d used, %d refused (%.1f %%): too old %d, too far %d, history %d" % (
        tot["used"], tot["refused"], 100 * tot["refused"] / max(1, tot["used"] + tot["refused"]), tot["old"], tot["far"], tot["history"]))
    sf = collections.Counter(r["info"].split(";")[0][:24] for r in rd("step.csv") if r["state"] == "failed")
    print("steps failed: watchdog %d; all %s" % (sf.get("watchdog", 0), dict(sf.most_common(6))))
    ev = rd("events.csv")
    dn = collections.Counter()
    for e in ev:
        if e["kind"] != "did not move": continue
        t = e["text"]
        dn["'done in 0.00 s' (stale clock)" if " in 0.00 s" in t else
           "done in ~0.02 s: a robot-side refusal" if "not physically possible" in t else
           "ran its time, sensors say it did not move" if "did NOT move" in t else "other"] += 1
    print("'did not move' verdicts: %s" % dict(dn))
    # ---- hard stops
    tb = [e for e in ev if e["kind"] == "trophy break"]
    print("hard stops (trophy breaks): %d: %s" % (len(tb), dict(collections.Counter((e["robot"], e["text"].split(":")[0][:28]) for e in tb))))
    for e in tb:
        print("   %7.0f s %-6s %s" % (float(e["t"]) - T0, e["robot"], e["text"][:90]))
    # ---- accuracy against the camera
    fo = collections.defaultdict(list)
    for r in rd("follow.csv"):
        try:
            if r["state"] in ("nopose",): continue
            fo[r["robot"]].append((float(r["t_recv"]), float(r["x_cm"]), float(r["y_cm"])))
        except ValueError: pass
    for n in fo: fo[n].sort()
    errs = collections.defaultdict(list)
    for r in ct:
        n = r["robot"]; t = float(r["t"]); F_ = fo.get(n)
        if not F_: continue
        i = bisect.bisect_left(F_, (t,))
        if i == 0 or i >= len(F_): continue
        a, b = F_[i - 1], F_[i]
        if t - a[0] > 0.3 or b[0] - t > 0.3: continue
        w = (t - a[0]) / max(1e-6, b[0] - a[0])
        errs[n].append(math.dist((float(r["x_cm"]), float(r["y_cm"])), (a[1] + w * (b[1] - a[1]), a[2] + w * (b[2] - a[2]))))
    for n in sorted(errs):
        e = errs[n]
        print("accuracy %-6s: %d sightings, within half a body %.2f %%, median %.1f, 95 %% %.1f, 99 %% %.1f cm" % (
            n, len(e), 100 * sum(1 for x in e if x <= HALF_BODY) / len(e), st.median(e), q(e, .95), q(e, .99)))
    allE = [x for v in errs.values() for x in v]
    print("accuracy all   : within half a body %.2f %%, 99 %% %.1f cm" % (100 * sum(1 for x in allE if x <= HALF_BODY) / len(allE), q(allE, .99)))
    # ---- heading, creeps, late fixes, other events
    kinds = collections.Counter(e["kind"] for e in ev)
    print("events: heading reset %d, heading set %d, heading confirmed %d, backs out along its track %d, slip %d, "
          "contact %d, hazard %d, camera object %d, keep-out cleared %d, re-measure %d / re-measured %d, late fixes %d" % tuple(
              kinds.get(k, 0) for k in ("heading reset", "heading set", "heading confirmed", "backs out along its track", "slip",
                                        "contact", "hazard", "camera object", "keep-out cleared", "re-measure", "re-measured", "late fixes")))
    tcr = sum(1 for e in ev if e["kind"] == "creeps" and "back along the camera's track" in e["text"])
    print("creep streaks back along the camera's track (e29 MIRLT_CREEP_TRACK): %d" % tcr)
    try:
        lf = rd("late_fix.csv")
        sc = collections.Counter("no slowdown (scale 1.00)" if r["what"] == "scale 1.00" else r["what"].split()[0] for r in lf)
        print("late_fix.csv: %d rows: %s; delay median %.2f s (%.2f-%.2f)" % (len(lf), dict(sc), st.median(float(r["delay_s"]) for r in lf),
              min(float(r["delay_s"]) for r in lf), max(float(r["delay_s"]) for r in lf)))
    except FileNotFoundError:
        pass
    try:
        s_ = json.load(open(os.path.join(D, "state.json")))["counts"]
        print("counts: edge_refused %s, invariant_refused %s, curve_search_failed %s, curve_search_paused %s, late_slowed %s, "
              "late_resumed %s, track_creeps %s, heading_resets %s, coast_set %s" % tuple(s_.get(k) for k in (
                  "edge_refused", "invariant_refused", "curve_search_failed", "curve_search_paused", "late_slowed", "late_resumed",
                  "track_creeps", "heading_resets", "coast_set")))
    except (FileNotFoundError, KeyError):
        pass
