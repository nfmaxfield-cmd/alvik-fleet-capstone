#!/usr/bin/env python3
"""e33: the 19:05 run's old one-camera clock (align_clock) replayed on the real logs, e32's way and e33's.

Feeds the controller's own align_clock, every CLOCK_EVERY_S, with what it saw in the run: the camera's sightings as
stamped (camera_track.csv: t, x, y), Right's own pose on the Pi's clock (follow.csv, robot ms + clock_sync's offset),
the move kinds (moves.csv) and the fixes' arrival delays. Starts from the run's start value (-0.227 s). Prints and writes
(clock_trap_replay.json) the applied clock, the fixes' median delay on it and the refusals, per minute.
    python3 docs/results/e33/clock_trap_replay.py RUN_DIR [FROM_MIN TO_MIN]
Changelog: e33-clock-replay-2026-12-12a first version.
"""
import bisect, csv, json, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "tools", "fleet"))
import numpy as np            # noqa: E402
import freeroam_core as FC    # noqa: E402

VERSION = "e33-clock-replay-2026-12-12a"


def load(run):
    cam = [(float(r["t"]), float(r["x_cm"]), float(r["y_cm"]), float(r["arrived"]))
           for r in csv.DictReader(open(os.path.join(run, "camera_track.csv"))) if r["robot"] == "Right"]
    off = [float(r["offset_s"]) for r in csv.DictReader(open(os.path.join(run, "clock_sync.csv"))) if r["robot"] == "Right"]
    o_s = float(np.median(off))
    own = []
    for r in csv.DictReader(open(os.path.join(run, "follow.csv"))):
        if r["robot"] != "Right" or r["state"] in ("nopose",):
            continue
        own.append((o_s + float(r["ms"]) / 1000.0, float(r["x_cm"]), float(r["y_cm"]), float(r["th_deg"])))
    own.sort()
    mv = sorted((float(r["t"]), r["kind"]) for r in csv.DictReader(open(os.path.join(run, "moves.csv")))
                if r["robot"] == "Right")
    t0 = float(next(csv.DictReader(open(os.path.join(run, "events.csv"))))["t"])
    return cam, own, mv, t0


def replay(run, mode, a_min, b_min, clock0=-0.227):
    FC.OLD_CLOCK = mode
    cam, own, mv, t0 = load(run)
    c = FC.Controller(["Right"], (0.0, 0.0, 122.0, 122.0), lambda n, t: None, lambda tb, r: None, pose_source="blend")
    c.quiet_push = True
    c.event = lambda r, k, txt, *a, **kw: evs.append((round((c.t - t0) / 60.0, 2), k, txt[:120]))
    evs = []
    r = c.R["Right"]
    c.clock = clock0
    ct = [q[0] for q in cam]
    ot = [q[0] for q in own]
    rows = []
    t = t0 + a_min * 60.0
    while t < t0 + b_min * 60.0:
        c.t = t
        i0, i1 = bisect.bisect_left(ct, t - 12.0), bisect.bisect_right(ct, t)
        # the stamps are fed raw; a fix "arrives" when it arrived
        r.cam_raw = [(q[0], q[1], q[2]) for q in cam[i0:i1] if q[3] <= t]
        j0, j1 = bisect.bisect_left(ot, t - 20.0), bisect.bisect_right(ot, t)
        r.own_hist = list(own[j0:j1])
        r.kind_hist = [(q[0], q[1]) for q in mv if t - 30.0 <= q[0] <= t]
        r.curve = None
        c.delays = [q[3] - (q[0] - c.clock) for q in cam[max(0, i1 - 150):i1] if q[3] <= t]
        if r.cam_raw and len(r.own_hist) > 10:
            c.align_clock()
        d = float(np.median(c.delays)) if c.delays else None
        rows.append(dict(min=round((t - t0) / 60.0, 2), clock=round(c.clock, 3), seen=c.clock_seen,
                         delay_med=round(d - (c.clock - clock0) * 0 if d is not None else 0, 3)))
        t += FC.CLOCK_EVERY_S
    neg = sum(1 for q in rows if q["delay_med"] is not None and
              np.median([x[3] - (x[0] - q["clock"]) for x in cam[:1]]) is not None and False)
    return rows, evs, dict(c.counts)


def clear_fits(cam, own, mv, t0, a, b):
    """Every window's best shift, as align_clock searches it (+-3 s, 0.02 s steps, speeds over ~0.5 s), and whether it
    is a "clear best" (under half the median error) and at the search's edge; with what Right was running."""
    ct = [q[0] for q in cam]
    ot = [q[0] for q in own]
    lags = np.arange(-3.0, 3.001, 0.02)
    out = []
    for m in np.arange(a, b, FC.CLOCK_EVERY_S / 60.0):
        t = t0 + m * 60.0
        i0, i1 = bisect.bisect_left(ct, t - 12.0), bisect.bisect_right(ct, t)
        c = np.array([(q[0], q[1], q[2]) for q in cam[i0:i1] if q[3] <= t])
        j0, j1 = bisect.bisect_left(ot, t - 20.0), bisect.bisect_right(ot, t)
        o = np.array(own[j0:j1])
        if len(c) < 20 or len(o) < 10:
            continue
        c = c[c[:, 0] > c[-1, 0] - 10.0]
        i = np.arange(0, len(c) - 6, 2)
        j = i + 5
        dt = np.maximum(0.05, c[j, 0] - c[i, 0])
        sc = np.hypot(*(c[j, 1:3] - c[i, 1:3]).T) / dt
        if sc.max() - sc.min() < 4.0:
            continue
        errs = []
        for L in lags:
            ts = c[:, 0] - L
            ok = (ts >= o[0, 0]) & (ts <= o[-1, 0])
            mm = ok[i] & ok[j]
            if mm.sum() < 8:
                errs.append(np.inf)
                continue
            ox, oy = np.interp(ts, o[:, 0], o[:, 1]), np.interp(ts, o[:, 0], o[:, 2])
            so = np.hypot(ox[j] - ox[i], oy[j] - oy[i]) / dt
            errs.append(float(np.mean(np.abs(sc - so)[mm])))
        e = np.array(errs)
        fin = e[np.isfinite(e)]
        if len(fin) <= 20:
            continue
        best = float(lags[int(np.argmin(e))])
        small = any(k.startswith(FC.Controller.SMALL_MOVES) for tt, k in mv if t - 10.0 <= tt <= t)
        out.append(dict(min=round(float(m), 2), best=round(best, 2), clear=bool(fin.min() < 0.5 * np.median(fin)),
                        edge=abs(best) >= 3.0 - FC.CLOCK_EDGE_S, small_moves=small))
    return out


def main():
    run = sys.argv[1]
    a, b = (float(sys.argv[2]), float(sys.argv[3])) if len(sys.argv) > 3 else (200.0, 240.0)
    out = {}
    cam, own, mv, t0 = load(run)
    for mode in ("e32", "guard", "hold"):
        FC.CAM_SMOOTH, FC.CAM_CLOCK = True, "percam"
        rows, evs, counts = replay(run, mode, a, b)
        # the fixes' delay on the applied clock, per row: arrival - (stamp - clock), median over the last 150 fixes
        for q in rows:
            tt = t0 + q["min"] * 60.0
            i1 = bisect.bisect_right([x[0] for x in cam], tt)
            d = [x[3] - (x[0] - q["clock"]) for x in cam[max(0, i1 - 150):i1] if x[3] <= tt]
            q["delay_med"] = round(float(np.median(d)), 3) if d else None
        neg = [q["min"] for q in rows if q["delay_med"] is not None and q["delay_med"] < -0.05]
        out[mode] = dict(final_clock=rows[-1]["clock"], clocks=sorted({q["clock"] for q in rows}),
                         minutes_negative_delay=round(len(neg) * FC.CLOCK_EVERY_S / 60.0, 1),
                         first_negative_min=neg[0] if neg else None,
                         counts={k: v for k, v in counts.items() if "clock" in k}, events=evs[:12], rows=rows)
        print(mode, "final", rows[-1]["clock"], "values", out[mode]["clocks"][:6], "negative-delay minutes",
              out[mode]["minutes_negative_delay"], {k: v for k, v in counts.items() if "clock" in k})
    for nm, (a_, b_) in (("roaming_10_60min", (10.0, 60.0)), ("stuck_200_220min", (200.0, 220.0))):
        f = clear_fits(cam, own, mv, t0, a_, b_)
        cl = [q for q in f if q["clear"]]
        out["fits_" + nm] = dict(windows=len(f), clear=len(cl), clear_at_edge=sum(1 for q in cl if q["edge"]),
                                 clear_near_0_3=sum(1 for q in cl if abs(q["best"] + 0.227) <= 0.3),
                                 clear_in_small_moves=sum(1 for q in cl if q["small_moves"]),
                                 clear_bests=[q["best"] for q in cl])
        print(nm, {k: v for k, v in out["fits_" + nm].items() if k != "clear_bests"}, "clear bests:", sorted(
            out["fits_" + nm]["clear_bests"])[:30])
    out["version"] = VERSION
    json.dump(out, open(os.path.join(HERE, "clock_trap_replay.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
