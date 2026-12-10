#!/usr/bin/env python3
"""(e30, item 4) How far a robot's own pose drifts from the camera between camera fixes, per cm driven, from a real
free-roam run's logs. Logs only: nothing here touches a robot, a Pi or a camera.

The question (coord analysis, 10 Dec): the planner's late-fix doubt used 0.41-0.55 cm of error per cm driven (the 90th
percentile of correction size / distance since the last fix, freeroam_core.drift_rate), while the 29 Oct record of
22,000 straight drives gave 0.07 cm per cm (BLIND_PER_CM, with a 2.0 cm floor). A ratio of one correction to the few cm
driven since the last fix is mostly the camera's own noise divided by a short distance, so this script measures the
drift the other way: as the SLOPE of the error against the distance driven, over windows of many lengths.

Method
  own     raw.csv (35-48 rows a second): the robot's pure odometry (x_cm, y_cm, th_deg in its own frame, never corrected
          by a camera fix), turned onto the board by phi, the angle between that frame and the board at the window's
          start (follow.csv's fused heading minus raw.csv's odometry heading at the same robot ms): the robot's own
          belief of its heading when the window starts, as the planner's doubt assumes.
  camera  bridge/track.csv, status "seen": the camera's spot at the picture's time.
  clock   the robot's ms mapped to the Pi's clock per (robot, run): the lower envelope of t_recv - ms/1000 (the fastest
          arrival); then a per-robot shift (-1.0 .. +1.0 s, 0.02 s steps) that makes the 1 s windows agree best (the
          camera's picture time and the robot's clock differ by the bridge's lag).
  windows from every camera sighting while the robot moved, to the sighting nearest 0.5, 1, 2, 3, 5, 8 s later (within
          0.15 s): error = |own displacement - camera displacement|, distance = the own path's length in between.
          A window with an error over OUTLIER_CM (a hand move, a hang, a swap) is left out and counted.
  slips   a window whose wheels drove 3 cm or more while the camera saw under 30 % of it (wheels spinning on a hang or a
          slip: the slip watch's case, not drift) is counted apart, not fitted.
  fit     the 50th and 95th percentile of the error in distance bins; the drift is the slope of a straight line through
          the bins' 95th percentiles (intercept = the camera's own noise and the clock's), and its 95 % range from a
          bootstrap over the windows.

    python3 tools/analysis/drift_rate.py RUN_FOLDER [RUN_FOLDER ...] [--json OUT] [--chart OUT.png]

Version / changelog:
  drift-rate-2026-12-10a  first version (e30).
"""
import argparse
import bisect
import csv
import json
import math
import os
import random
import sys

VERSION = "drift-rate-2026-12-10a"
HORIZONS_S = (0.5, 1.0, 2.0, 3.0, 5.0, 8.0)   # chosen: window lengths (a fix every 0.25-1 s at home; 8 s = a long gap)
MATCH_S = 0.15          # chosen: a camera sighting this close to the horizon ends the window. DOE: no (one frame at 4 Hz)
OUTLIER_CM = 25.0       # chosen: an error over this is a hand move, a hang or a swap, not drift. DOE: no (counted)
JUMP_CM = 0.4           # chosen: x10 = 4 cm in one raw row (~25 ms) is a reset of its odometry frame. DOE: no
BINS = ((1.0, 3.0), (3.0, 6.0), (6.0, 10.0), (10.0, 15.0), (15.0, 25.0), (25.0, 40.0), (40.0, 80.0))
SLIP_MIN_CM, SLIP_SHARE = 3.0, 0.3   # chosen: wheels drove 3 cm or more and the camera saw under 30 % of it = a slip
                        # or a hang (the body stayed: slip watch's case, not drift); counted apart. DOE: no (a definition)
MOVE_CMS = 1.0          # a window counts only when the robot drove at least this fast on average


def _f(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def load_own(folder):
    """{robot: dict(seq=[(t_pi, x, y, path_cm)], fol=[(t_pi, phi_deg)])}: the robot's pure odometry (raw.csv x_cm, y_cm:
    its own frame, never corrected by a fix) on the Pi's clock (before the shift), and the angle phi between its odometry
    frame and the board (follow.csv's fused heading on the board minus raw.csv's odometry heading at the same robot ms)."""
    rows, fol = {}, {}
    with open(os.path.join(folder, "raw.csv")) as fh:
        for r in csv.DictReader(fh):
            t, ms = _f(r.get("t_recv")), _f(r.get("ms"))
            x, y, th = _f(r.get("x_cm")), _f(r.get("y_cm")), _f(r.get("th_deg"))
            if None in (t, ms, x, y, th):
                continue
            rows.setdefault(r["robot"], []).append((r.get("run", ""), ms, t, x, y, th))
    with open(os.path.join(folder, "follow.csv")) as fh:
        for r in csv.DictReader(fh):
            if r.get("state") == "nopose":
                continue
            ms, th = _f(r.get("ms")), _f(r.get("th_deg"))
            if None in (ms, th):
                continue
            fol.setdefault((r["robot"], r.get("run", "")), []).append((ms, th))
    out = {}
    for n, rr in rows.items():
        off = {}
        for run, ms, t, *_ in rr:
            off[run] = min(off.get(run, 1e18), t - ms / 1000.0)
        rr.sort(key=lambda q: (q[2], q[1]))
        seq, phis = [], []
        P = 0.0
        prev = None
        resets = 0
        for run, ms, t, x, y, th in rr:
            tp = ms / 1000.0 + off[run]
            if prev is not None and prev[0] == run and 0.0 < ms - prev[1] < 500.0:
                d = math.hypot(x - prev[2], y - prev[3])
                if d > JUMP_CM * 10:            # a reset of its odometry frame (an fpose on old firmware): a break
                    resets += 1
                    seq.append(None)
                else:
                    P += d
            elif prev is not None:
                seq.append(None)                # a restart or a gap: windows never cross it
            seq.append((tp, x, y, P, th))
            prev = (run, ms, x, y)
        for (rob, run), fr in fol.items():
            if rob != n or run not in off:
                continue
            raw_ms = sorted((ms, th) for rn, ms, t, x, y, th in rr if rn == run)
            rms = [q[0] for q in raw_ms]
            for ms, thf in fr:
                i = bisect.bisect_left(rms, ms)
                if 0 < i < len(rms) and rms[i] - rms[i - 1] < 300:
                    phis.append((ms / 1000.0 + off[run], (thf - raw_ms[i][1] + 180.0) % 360.0 - 180.0))
        phis.sort()
        out[n] = dict(seq=seq, phi=phis, jumps=resets)
    return out


def load_cam(folder):
    cam = {}
    with open(os.path.join(folder, "bridge", "track.csv")) as fh:
        for r in csv.DictReader(fh):
            if r.get("status") != "seen":
                continue
            t, x, y = _f(r.get("t")), _f(r.get("x")), _f(r.get("y"))
            if None in (t, x, y):
                continue
            cam.setdefault(r["robot"], []).append((t, x, y))
    for v in cam.values():
        v.sort()
    return cam


def own_at(seq, ts, t):
    i = bisect.bisect_left(ts, t)
    if i <= 0 or i >= len(seq) or seq[i] is None or seq[i - 1] is None:
        return None
    a, b = seq[i - 1], seq[i]
    if b[0] - a[0] > 0.5:
        return None
    f = (t - a[0]) / max(1e-9, b[0] - a[0])
    return tuple(a[k] + f * (b[k] - a[k]) for k in (1, 2, 3)) + (i,)


def phi_at(phis, pt, t):
    i = bisect.bisect_left(pt, t)
    if i >= len(phis):
        i = len(phis) - 1
    if i < 0 or abs(phis[i][0] - t) > 1.0:
        return None
    return phis[i][1]


def windows(own, cam, shift, horizons=HORIZONS_S):
    """[(H, path_cm, error_cm)]: the odometry's displacement (turned onto the board by phi at the window's start) against
    the camera's, for every window that its own path covers without a break."""
    seq = [None if q is None else (q[0] + shift,) + tuple(q[1:]) for q in own["seq"]]
    ts = []
    last = -1e18
    for q in seq:
        last = q[0] if q is not None else last + 1e-9
        ts.append(last)
    phis = [(t + shift, v) for t, v in own["phi"]]
    pt = [q[0] for q in phis]
    ct = [q[0] for q in cam]
    out = []
    for i, (t0, x0, y0) in enumerate(cam):
        a = own_at(seq, ts, t0)
        if a is None:
            continue
        ph = phi_at(phis, pt, t0)
        if ph is None:
            continue
        c, s_ = math.cos(math.radians(ph)), math.sin(math.radians(ph))
        for H in horizons:
            j = bisect.bisect_left(ct, t0 + H)
            best = None
            for jj in (j - 1, j):
                if 0 <= jj < len(cam) and jj != i and abs(cam[jj][0] - (t0 + H)) <= MATCH_S:
                    if best is None or abs(cam[jj][0] - (t0 + H)) < abs(cam[best][0] - (t0 + H)):
                        best = jj
            if best is None:
                continue
            t1, x1, y1 = cam[best]
            b = own_at(seq, ts, t1)
            if b is None or any(seq[k] is None for k in range(a[3], b[3])):
                continue
            path = b[2] - a[2]
            if path < MOVE_CMS * (t1 - t0):
                continue
            dx, dy = b[0] - a[0], b[1] - a[1]
            ox, oy = c * dx - s_ * dy, s_ * dx + c * dy
            err = math.hypot(ox - (x1 - x0), oy - (y1 - y0))
            slip = path >= SLIP_MIN_CM and math.hypot(x1 - x0, y1 - y0) < SLIP_SHARE * path
            out.append((H, path, err) if not slip else (H, path, err, "slip"))
    return out


def best_shift(own, cam):
    best = (1e9, 0.0)
    for k in range(-50, 51):
        s = 0.02 * k
        w = [q[2] for q in windows(own, cam, s, (1.0,)) if q[2] < OUTLIER_CM and len(q) == 3]
        if len(w) < 30:
            continue
        w.sort()
        med = w[len(w) // 2]
        if med < best[0]:
            best = (med, s)
    return best[1]


def pct(v, q):
    if not v:
        return None
    v = sorted(v)
    return v[min(len(v) - 1, int(q * (len(v) - 1)))]


def fit(ws):
    """(slope, intercept) of a straight line through the bins' 95th percentiles (least squares, weighted by count)."""
    pts = []
    for lo, hi in BINS:
        e = [q[2] for q in ws if lo <= q[1] < hi]
        if len(e) >= 20:
            pts.append((0.5 * (lo + hi), pct(e, 0.95), len(e)))
    if len(pts) < 2:
        return None, None, pts
    W = sum(n for *_, n in pts)
    mx = sum(x * n for x, _, n in pts) / W
    my = sum(y * n for _, y, n in pts) / W
    sxx = sum(n * (x - mx) ** 2 for x, _, n in pts)
    sxy = sum(n * (x - mx) * (y - my) for x, y, n in pts)
    b = sxy / sxx if sxx > 0 else None
    return b, (my - b * mx) if b is not None else None, pts


def analyse(folders, boot=200, seed=1):
    allw, per = [], {}
    meta = []
    for fd in folders:
        own, cam = load_own(fd), load_cam(fd)
        for n in sorted(own):
            if n not in cam:
                continue
            s = best_shift(own[n], cam[n])
            ws = windows(own[n], cam[n], s)
            slips = [q for q in ws if len(q) > 3]
            keep = [q for q in ws if q[2] < OUTLIER_CM and len(q) == 3]
            b_, a_, _ = fit(keep)
            meta.append(dict(run=os.path.basename(fd.rstrip("/")), robot=n, shift_s=round(s, 2), windows=len(ws),
                             slips=len(slips), outliers=len(ws) - len(keep) - len(slips),
                             odometry_resets=own[n]["jumps"], slope=round(b_, 3) if b_ is not None else None,
                             intercept=round(a_, 2) if a_ is not None else None))
            per.setdefault(n, []).extend(keep)
            allw.extend(keep)
    b, a, pts = fit(allw)
    rng = random.Random(seed)
    bs = []
    for _ in range(boot):
        smp = [allw[rng.randrange(len(allw))] for _ in range(len(allw))]
        bb, _, _ = fit(smp)
        if bb is not None:
            bs.append(bb)
    bs.sort()
    # the old way: one correction's error / the distance since the last fix (0.5 s windows, path 5 cm or more), p90
    old = sorted(e / p for H, p, e in allw if H == 0.5 and p >= 5.0)
    res = dict(version=VERSION, runs=[os.path.basename(f.rstrip("/")) for f in folders], windows=len(allw),
               slope_cm_per_cm=round(b, 4) if b is not None else None,
               intercept_cm=round(a, 2) if a is not None else None,
               slope_ci95=[round(pct(bs, 0.025), 4), round(pct(bs, 0.975), 4)] if bs else None,
               bins=[dict(path_mid_cm=x, p95_cm=round(y, 2), n=n,
                          p50_cm=round(pct([q[2] for q in allw if lo <= q[1] < hi], 0.5), 2))
                     for (x, y, n), (lo, hi) in zip(pts, [bn for bn in BINS if
                                                         sum(1 for q in allw if bn[0] <= q[1] < bn[1]) >= 20])],
               old_ratio_p90=round(pct(old, 0.9), 3) if old else None, old_ratio_n=len(old),
               per_robot={n: dict(zip(("slope", "intercept"), [round(v, 3) if v is not None else None
                                                                for v in fit(w)[:2]]), windows=len(w))
                          for n, w in per.items()},
               meta=meta)
    return res, allw


def chart(res, allw, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(8.5, 5.2))
    xs = [q[1] for q in allw]
    ys = [q[2] for q in allw]
    ax.scatter(xs, ys, s=3, alpha=0.15, color="#7a8ca3", label="one window (own pose vs camera)")
    bx = [b["path_mid_cm"] for b in res["bins"]]
    ax.plot(bx, [b["p95_cm"] for b in res["bins"]], "o-", color="#1f4e79", label="95th percentile per distance bin")
    ax.plot(bx, [b["p50_cm"] for b in res["bins"]], "s--", color="#4f8fc0", label="median per distance bin")
    X = max(bx) if bx else 40
    a, b = res["intercept_cm"] or 0, res["slope_cm_per_cm"] or 0
    ax.plot([0, X], [a, a + b * X], color="#c0392b", lw=2, label="fit: %.1f cm + %.3f cm per cm" % (a, b))
    ax.plot([0, X], [2.0, 2.0 + 0.07 * X], color="#2e8b57", lw=1.5, ls=":", label="old record: 2.0 + 0.07 cm per cm")
    ax.plot([0, X], [2.0, 2.0 + 0.48 * X], color="#e67e22", lw=1.5, ls=":", label="late-fix rate: 2.0 + 0.48 cm per cm")
    ax.set_xlim(0, X * 1.05)
    ax.set_ylim(0, max(12.0, a + b * X + 6))
    ax.set_xlabel("distance the robot drove between the two camera pictures (cm, its own odometry)")
    ax.set_ylabel("own-pose error against the camera (cm)")
    ax.set_title("Drift between camera fixes, %d windows, home runs of 10 Dec\n(source: raw.csv + bridge/track.csv; "
                 "tools/analysis/drift_rate.py)" % res["windows"], fontsize=10)
    ax.legend(fontsize=8, loc="upper left")
    fig.text(0.01, 0.01, "The error grows by about %.2f cm for every cm driven, close to the old 0.07 record and far "
             "under the 0.41-0.55 the late-fix rule used." % b if b < 0.2 else
             "The error grows by about %.2f cm for every cm driven." % b, fontsize=8.5)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.savefig(out, dpi=110)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("folders", nargs="+")
    ap.add_argument("--json", default=None)
    ap.add_argument("--chart", default=None)
    a = ap.parse_args(argv)
    res, allw = analyse(a.folders)
    print(json.dumps({k: v for k, v in res.items() if k != "meta"}, indent=1))
    for m in res["meta"]:
        print(m)
    if a.json:
        with open(a.json, "w") as f:
            json.dump(res, f, indent=1)
    if a.chart:
        chart(res, allw, a.chart)
    return 0


if __name__ == "__main__":
    sys.exit(main())
