#!/usr/bin/env python3
# e28 C: the logs-only baseline of the robots' STEADY (systematic) odometry error, the "before" number for Nick's goal of
# 9 Dec 14:18 ("steady error as close to 0 as possible"). Runs the e28 learner (tools/fleet/steady_learn.py, the same code
# the Pi runs) offline on real runs' logs. Read only; run with python3 -I.
#
# usage: python3 -I steady_baseline.py REPO OUT_DIR RUN:T0[:EXCL] [RUN:T0[:EXCL] ...]
#   RUN   a run folder (raw.csv, bridge/track.csv); T0 the run's screen 0 (unix s); EXCL robot@a-b/... (run seconds) left out
#   (the hangs, as the 4 h report's blind_reckoning.py); writes OUT_DIR/steady_baseline.json, steady_baseline.md and the
#   chart OUT_DIR/e28-steady-chart-dead-reckoning-before-after.png
#
# Method (each robot, each run):
#  1. Pure odometry from raw.csv at 10 rows a second: counted distance = the mean wheel angle change x WHEEL_CM_PER_DEG
#     (0.02976, the 5 Dec nights' own; the firmware's wheel_scale multiplies this), raw yaw from the gyro (yaw_deg,
#     unwrapped, no gyro_scale in it), the wheels' own turn (right minus left wheel, cm). The robot's own x, y, th are
#     NOT used (the firmware fuses camera fixes into them). Time: the robot's ms + its clock offset (the lower envelope
#     of arrival minus ms, per boot).
#  2. Left out: the given windows (hangs), any row tilted over TILT_DEG from that robot's median (a hang), lifted rows,
#     and a margin of GAP_S round each.
#  3. Legs: the camera bridge's "seen" positions (bridge/track.csv); from each, the next sighting after the wheels drove
#     20-80 cm (steady_learn.LEG_MIN_CM / LEG_MAX_CM), not crossing a left-out row. Each leg updates the learner (its
#     heading at the start is a linearisation point only: the leg's own heading error is eliminated). Standing rows
#     (both wheels under STILL_RPM for STILL_S) update the gyro drift.
#  4. Systematic against random: two-fold. The learner fitted on one half of the run (by time) corrects the odometry of
#     the OTHER half; the virtual dropouts (blind_reckoning.py v3's method: the odometry-to-board rotation fitted on the
#     20 cm before each start, then carried blind to every later sighting up to 80 cm) are measured with the nominal
#     values (before) and the held-out correction (after). What the correction removes is the systematic part; what is
#     left is random (plus the camera's own noise, in both).
# Chosen numbers (DOE: no; they shape the measurement, not the robots): TILT_DEG 4 (the run's hang mark), GAP_S 3,
# STILL_RPM 0.5, STILL_S 1, and blind_reckoning's STEP_S 5, BASE_CM 20, FIT_CM 4, MAX_CM 80, MAX_S 240.
# v1 2026-12-09 (e28): first version. v2: the camera's own lag learned with the rest (steady_learn's lag), odometry a second
#   either side of each chain (the dropouts are unchanged: the lag is learned, not applied to them).
import bisect
import collections
import csv
import json
import math
import os
import sys

REPO, OUT = sys.argv[1], sys.argv[2]
sys.path.insert(0, os.path.join(REPO, "tools", "fleet"))
import numpy as np                      # noqa: E402
import steady_learn as SL              # noqa: E402

WHEEL_CM_PER_DEG = 0.02976
TILT_DEG, GAP_S, STILL_RPM, STILL_S = 4.0, 3.0, 0.5, 1.0
STEP_S, BASE_CM, FIT_CM, MAX_CM, MAX_S = 5.0, 20.0, 4.0, 80.0, 240.0
NAMES = ("Left", "Center", "Right")
WAYPOINT_CM = 10.0    # a camera waypoint every 10 cm of wheel travel along a chain (the turn between waypoints measures
                      # the gyro scale). Chosen; DOE: no (a measurement setting)
CAM_SD = 0.9          # the camera's sd per coordinate on these runs (the tracking audit: median 0.6 / 99 % 3.9 cm from the
                      # true middle; 0.9 is the heavy-tailed mixture's sd). Measured elsewhere; not tuned here


def read_odo(run):
    """Per robot: arrays t, path (counted cm, signed sum), x/y in the odometry frame (nominal), yaw_raw (unwrapped),
    wheel turn (cm), still flag, bad flag (tilt / lifted)."""
    rows = collections.defaultdict(list)
    off = {}
    with open(os.path.join(run, "raw.csv"), newline="") as f:
        rd = csv.reader(f)
        h = next(rd)
        ix = {k: i for i, k in enumerate(h)}
        for r in rd:
            try:
                n, tr, boot, ms = r[0], float(r[1]), r[ix["run"]], float(r[ix["ms"]])
                rows[n].append((ms, tr, boot, float(r[ix["wl_deg"]]), float(r[ix["wr_deg"]]), float(r[ix["yaw_deg"]]),
                                float(r[ix["roll_deg"]]), float(r[ix["pitch_deg"]]), float(r[ix["wl_rpm"]] or 0),
                                float(r[ix["wr_rpm"]] or 0), r[ix["lifted"]] in ("1", "1.0", "True")))
                k = (n, boot)
                o = tr - ms / 1000.0
                if k not in off or o < off[k]:
                    off[k] = o
            except (ValueError, IndexError, KeyError):
                continue
    out = {}
    for n, R in rows.items():
        R.sort(key=lambda q: (q[2], q[0]))
        # its level: the median roll and pitch of its first standing rows of each boot (a robot hung for hours has its
        # hang as the run's median: 5 Dec Right)
        rm, pm = {}, {}
        for bt in set(q[2] for q in R):
            q0 = [q for q in R if q[2] == bt and abs(q[8]) < STILL_RPM and abs(q[9]) < STILL_RPM][:400]
            q0 = q0 or [q for q in R if q[2] == bt][:400]
            rm[bt], pm[bt] = float(np.median([q[6] for q in q0])), float(np.median([q[7] for q in q0]))
        T, D, Y, WT, ST, BAD = [], [], [], [], [], []
        last = None
        for q in R:
            t = q[0] / 1000.0 + off[(n, q[2])]
            if last is not None and q[2] == last[2] and t - last_t < 0.1:
                continue
            if last is None or q[2] != last[2]:
                ds, dy, wt = 0.0, 0.0, 0.0
            else:
                ds = WHEEL_CM_PER_DEG * ((q[3] - last[3]) + (q[4] - last[4])) / 2.0
                wt = WHEEL_CM_PER_DEG * ((q[4] - last[4]) - (q[3] - last[3]))
                dy = (q[5] - last[5] + 180.0) % 360.0 - 180.0
                if abs(ds) > 30:
                    ds, wt = 0.0, 0.0
            T.append(t)
            D.append(ds)
            Y.append(dy)
            WT.append(wt)
            ST.append(abs(q[8]) < STILL_RPM and abs(q[9]) < STILL_RPM)
            BAD.append(max(abs(q[6] - rm[q[2]]), abs(q[7] - pm[q[2]])) > TILT_DEG or q[10])
            last, last_t = q, t
        out[n] = dict(t=np.array(T), ds=np.array(D), dyaw=np.array(Y), wt=np.array(WT), still=np.array(ST),
                      bad=np.array(BAD))
    return out


def read_cam(run):
    cam = collections.defaultdict(list)
    with open(os.path.join(run, "bridge", "track.csv"), newline="") as f:
        for r in csv.DictReader(f):
            if r.get("status") != "seen":
                continue
            try:
                cam[r["robot"]].append((float(r["t"]), float(r["x"]), float(r["y"])))
            except (ValueError, KeyError):
                pass
    return {n: sorted(v) for n, v in cam.items()}


def badmask(o, excl, t0):
    """Rows left out: tilted / lifted rows and the given windows, each grown by GAP_S."""
    t = o["t"]
    bad = o["bad"].copy()
    for a, b in excl:
        bad |= (t >= t0 + a) & (t <= t0 + b)
    # grow by GAP_S
    idx = np.where(bad)[0]
    out = bad.copy()
    if len(idx):
        lo = np.searchsorted(t, t[idx] - GAP_S)
        hi = np.searchsorted(t, t[idx] + GAP_S)
        diff = np.zeros(len(t) + 1, int)
        np.add.at(diff, lo, 1)
        np.add.at(diff, hi, -1)
        out = np.cumsum(diff)[:-1] > 0
    return out


def learn(o, cam, bad, tlo, thi, name):
    L = SL.Learner(name, "home")
    t = o["t"]
    path = np.cumsum(np.abs(o["ds"]))
    cb = np.cumsum(bad.astype(int))
    C = [c for c in cam if tlo <= c[0] <= thi]
    ct = [c[0] for c in C]
    i = 0
    nlegs = 0
    while i < len(C) - 1:
        a = C[i]
        ia = np.searchsorted(t, a[0])
        if ia >= len(t) - 2:
            break
        # waypoints: a sighting every WAYPOINT_CM of wheel travel, up to LEG_MAX_CM, never across a left-out row
        fx, j, ib = [a], i + 1, ia
        while j < len(C):
            q = C[j]
            iq = min(len(t) - 1, np.searchsorted(t, q[0]))
            if cb[iq] - cb[ia] > 0 or q[0] - fx[-1][0] > 10.0 or path[iq] - path[ia] > SL.LEG_MAX_CM:
                break
            if path[iq] - path[np.searchsorted(t, fx[-1][0])] >= WAYPOINT_CM:
                fx.append(q)
                ib = iq
            j += 1
        if len(fx) < 2 or path[ib] - path[ia] < SL.LEG_MIN_CM:
            i = max(i + 1, j - 1) if len(fx) < 2 else C.index(fx[-1])
            continue
        b = fx[-1]
        s = [(float(t[k]), float(o["ds"][k]), float(o["dyaw"][k])) for k in range(ia + 1, ib + 1)]
        lo_, hi_ = np.searchsorted(t, a[0] - 1.0), np.searchsorted(t, b[0] + 1.0)      # a second either side (lag)
        s_m = [(float(t[k]), float(o["ds"][k]), float(o["dyaw"][k])) for k in range(max(1, lo_), min(len(t), hi_))]
        # the heading at a: the camera chord's direction less the nominal odometry chord's (a linearisation point)
        ox, oy = SL.integrate(s, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 0.0, float(t[ia]))
        h0 = math.degrees(math.atan2(b[2] - a[2], b[1] - a[1]) - math.atan2(oy, ox)) if math.hypot(ox, oy) > 5 else 0.0
        L.chain(b[0], s_m, [(float(a[0]), a[1], a[2])] + [(float(q[0]), q[1], q[2]) for q in fx[1:]], h0, CAM_SD)
        # wheels' own turn against the gyro's over the same stretch (track width, asymmetry)
        g, d = L.A.val("gyro_scale"), L.A.val("gyro_drift_dps")
        mt = float(np.sum(np.diff(t[ia:ib + 1]) * (np.abs(o["ds"][ia + 1:ib + 1]) > 1e-6)))
        true_turn = math.radians(g * float(np.sum(o["dyaw"][ia + 1:ib + 1])) - d * mt)
        L.track(b[0], float(np.sum(o["wt"][ia + 1:ib + 1])), true_turn, float(np.sum(o["ds"][ia + 1:ib + 1])))
        nlegs += 1
        i = C.index(b)
    # standing stretches are NOT used for the drift: the library's yaw does not move while both wheels stand (its rate
    # is 0 there in all three runs), so they say nothing about the drift while driving, which the chains measure
    st = o["still"] & ~bad & (t >= tlo) & (t <= thi) & False
    k = 0
    n = len(t)
    while k < n:
        if not st[k]:
            k += 1
            continue
        e = k
        while e + 1 < n and st[e + 1] and t[e + 1] - t[e] < 0.5:
            e += 1
        if t[e] - t[k] >= STILL_S and e - k >= 5:
            rates = o["dyaw"][k + 1:e + 1] / np.maximum(1e-3, np.diff(t[k:e + 1]))
            L.still(float(t[e]), float(np.mean(rates)), e - k, float(np.std(rates)) + 0.02)
        k = e + 1
    return L, nlegs


def odo_track(o, params):
    """The odometry path (x, y, pathlen, heading) with the given parameters (s_f, s_r, g, d)."""
    s_f, s_r, g, d = params
    t, ds, dy = o["t"], o["ds"], o["dyaw"]
    k = np.where(ds >= 0, s_f, s_r)
    dt = np.diff(t, prepend=t[0]) * (np.abs(ds) > 1e-6)     # the drift counts while it drives (steady_learn)
    dh = g * dy - d * dt
    h = np.cumsum(dh)
    hm = np.radians(h - 0.5 * dh)
    X = np.cumsum(k * ds * np.cos(hm))
    Y = np.cumsum(k * ds * np.sin(hm))
    P = np.cumsum(np.abs(k * ds))
    return X, Y, P, h


def dropouts(o, cam, bad, tlo, thi, params):
    """blind_reckoning.py v3's virtual dropouts on [tlo, thi], odometry built with params. [(driven_cm, err_cm)]."""
    X, Y, P, H = odo_track(o, params)
    t = o["t"]
    cb = np.cumsum(bad.astype(int))
    C = [c for c in cam if tlo <= c[0] <= thi]
    ct = [c[0] for c in C]
    out = []

    def at(tt):
        i = np.searchsorted(t, tt)
        if i <= 0 or i >= len(t) or t[i] - t[i - 1] > 1.0:
            return None
        w = (tt - t[i - 1]) / (t[i] - t[i - 1])
        return (X[i - 1] + w * (X[i] - X[i - 1]), Y[i - 1] + w * (Y[i] - Y[i - 1]), P[i - 1] + w * (P[i] - P[i - 1]),
                i)
    if not C:
        return out
    tt = C[0][0] + 60
    while tt < C[-1][0]:
        tt += STEP_S
        o0 = at(tt)
        i0 = bisect.bisect_left(ct, tt)
        if o0 is None or i0 >= len(C) or abs(C[i0][0] - tt) > 0.3 or bad[o0[3]]:
            continue
        c0 = C[i0]
        j = o0[3] - 1
        while j > 0 and o0[2] - P[j] < BASE_CM and tt - t[j] < 90:
            j -= 1
        if o0[2] - P[j] < BASE_CM or cb[o0[3]] - cb[j] > 0:
            continue
        tb = t[j]
        ib = bisect.bisect_left(ct, tb)
        if ib >= len(C) or abs(C[ib][0] - tb) > 0.5:
            continue
        cdx, cdy = c0[1] - C[ib][1], c0[2] - C[ib][2]
        odx, ody = o0[0] - X[j], o0[1] - Y[j]
        if math.hypot(cdx, cdy) < 0.6 * BASE_CM or math.hypot(odx, ody) < 0.6 * BASE_CM:
            continue
        phi = math.atan2(cdy, cdx) - math.atan2(ody, odx)
        cp, sp = math.cos(phi), math.sin(phi)

        def pred(q):
            dx, dy = q[0] - o0[0], q[1] - o0[1]
            return c0[1] + cp * dx - sp * dy, c0[2] + sp * dx + cp * dy
        okk = True
        for c in C[ib:i0:5]:
            q = at(c[0])
            if q is None:
                continue
            px, py = pred(q)
            if math.hypot(px - c[1], py - c[2]) > FIT_CM:
                okk = False
                break
        if not okk:
            continue
        for c in C[i0 + 1:]:
            if c[0] - tt > MAX_S:
                break
            q = at(c[0])
            if q is None:
                continue
            if cb[q[3]] - cb[o0[3]] > 0:
                break
            s = q[2] - o0[2]
            if s > MAX_CM:
                break
            px, py = pred(q)
            out.append((s, math.hypot(px - c[1], py - c[2])))
    return out


def pq(xs, p):
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(p * len(xs)))] if xs else float("nan")


BINS = [(5, 10), (10, 20), (20, 30), (30, 40), (40, 60), (60, 80)]
res = dict(version="steady-baseline-v1", learner=SL.VERSION, runs={})
pooled = collections.defaultdict(lambda: dict(before=[], after=[]))
for arg in sys.argv[3:]:
    parts = arg.split(":")
    run, t0 = parts[0], float(parts[1])
    excl = collections.defaultdict(list)
    if len(parts) > 2 and parts[2]:
        for e in parts[2].split("/"):
            n, ab = e.split("@")
            a, b = ab.split("-")
            excl[n].append((float(a), float(b)))
    rn = os.path.basename(run.rstrip("/"))
    print("== %s" % rn, flush=True)
    odo = read_odo(run)
    cam = read_cam(run)
    R = res["runs"][rn] = {}
    for n in NAMES:
        if n not in odo or n not in cam:
            continue
        o, C = odo[n], cam[n]
        bad = badmask(o, excl[n], t0)
        tlo, thi = max(o["t"][0], C[0][0]), min(o["t"][-1], C[-1][0])
        mid = 0.5 * (tlo + thi)
        full, nl = learn(o, C, bad, tlo, thi, n)
        L1, _ = learn(o, C, bad, tlo, mid, n)
        L2, _ = learn(o, C, bad, mid, thi, n)
        nom = (1.0, 1.0, 1.0, 0.0)

        def par(L):
            return (L.A.val("wheel_scale"), L.A.val("wheel_scale_rev"), L.A.val("gyro_scale"),
                    L.A.val("gyro_drift_dps"))
        before = dropouts(o, C, bad, tlo, mid, nom) + dropouts(o, C, bad, mid, thi, nom)
        after = dropouts(o, C, bad, tlo, mid, par(L2)) + dropouts(o, C, bad, mid, thi, par(L1))
        # the fitted curve pieces of the run (arcfit.csv: k ratio, length ratio over the scales in use; the robots ran
        # 1.0 / 1.0 "out of the box" on these runs, the 5 Dec report)
        try:
            fits = [r_ for r_ in csv.DictReader(open(os.path.join(run, "arcfit.csv"))) if r_.get("robot") == n and
                    r_.get("k") not in ("median", "")]
            kr = [float(r_["k_ratio"]) for r_ in fits]
            dr = [float(r_["length_ratio"]) for r_ in fits]
            if len(kr) >= 5:
                sd_ = max(0.01, float(np.median(np.abs(np.array(kr) - np.median(kr)))) * 1.4826)
                for k_, d_, r_ in zip(kr, dr, fits):
                    full.arc_piece(float(r_["t"]), k_, d_, 1.0, 1.0, sd_)
        except (OSError, ValueError, KeyError):
            pass
        v = full.values()
        R[n] = dict(legs=nl, refused=full.A.refused, q_rand=full.q_rand,
                    values={k: [round(a, 5), round(b, 5)] for k, (a, b) in v.items()},
                    half1={k: round(x, 5) for k, x in zip(SL.PARAMS, par(L1))},
                    half2={k: round(x, 5) for k, x in zip(SL.PARAMS, par(L2))},
                    half_sd1={k: round(L1.A.sd(k), 5) for k in SL.PARAMS},
                    half_sd2={k: round(L2.A.sd(k), 5) for k in SL.PARAMS},
                    bins={})
        for a, b in BINS:
            eb = [e for s, e in before if a <= s < b]
            ea = [e for s, e in after if a <= s < b]
            R[n]["bins"]["%d-%d" % (a, b)] = dict(n_before=len(eb), med_before=round(pq(eb, .5), 2),
                                                  p90_before=round(pq(eb, .9), 2), p99_before=round(pq(eb, .99), 2),
                                                  n_after=len(ea), med_after=round(pq(ea, .5), 2),
                                                  p90_after=round(pq(ea, .9), 2), p99_after=round(pq(ea, .99), 2))
        pooled[n]["before"] += before
        pooled[n]["after"] += after
        print("  %s: %d legs; wheel %.4f +- %.4f (rev %.4f), gyro %.4f +- %.4f, drift %.3f deg/s, arc k %.3f d %.3f (%d); 20-80 cm 99 %%: "
              "%.1f -> %.1f cm" % (n, nl, v["wheel_scale"][0], v["wheel_scale"][1], v["wheel_scale_rev"][0],
                                   v["gyro_scale"][0], v["gyro_scale"][1], v["gyro_drift_dps"][0],
                                   v["arc_k_scale"][0], v["arc_d_scale"][0], full.arc.n,
                                   pq([e for s, e in before if 20 <= s < 80], .99),
                                   pq([e for s, e in after if 20 <= s < 80], .99)), flush=True)
# systematic against random, pooled over runs: in each bin, var(random) = var(after); var(systematic) = var(before) -
# var(after), on the squared 99 % marks as a proxy for the tail (the marks are not normal)
res["pooled"] = {}
for n, d in pooled.items():
    res["pooled"][n] = {}
    for a, b in BINS + [(20, 80)]:
        eb = [e for s, e in d["before"] if a <= s < b]
        ea = [e for s, e in d["after"] if a <= s < b]
        if not eb or not ea:
            continue
        rb, ra = float(np.sqrt(np.mean(np.square(eb)))), float(np.sqrt(np.mean(np.square(ea))))
        res["pooled"][n]["%d-%d" % (a, b)] = dict(n=len(eb), rms_before=round(rb, 2), rms_after=round(ra, 2),
                                                  sys_share=round(max(0.0, 1 - ra * ra / (rb * rb)), 3) if rb else None,
                                                  p99_before=round(pq(eb, .99), 2), p99_after=round(pq(ea, .99), 2),
                                                  p90_before=round(pq(eb, .9), 2), p90_after=round(pq(ea, .9), 2),
                                                  med_before=round(pq(eb, .5), 2), med_after=round(pq(ea, .5), 2))
os.makedirs(OUT, exist_ok=True)
with open(os.path.join(OUT, "steady_baseline.json"), "w") as f:
    json.dump(res, f, indent=1)
# the chart
import matplotlib  # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
COL = {"Left": "#257de0", "Center": "#f47230", "Right": "#00b894"}
fig, axs = plt.subplots(1, 3, figsize=(11, 3.9), sharey=True)
for ax, n in zip(axs, NAMES):
    d = pooled.get(n)
    if not d:
        continue
    for key, ls, lab in (("before", "-", "as counted (nominal values)"), ("after", "--", "steady part removed")):
        mids, p99, med = [], [], []
        for a, b in BINS:
            e = [x for s, x in d[key] if a <= s < b]
            if len(e) >= 20:
                mids.append((a + b) / 2)
                p99.append(pq(e, .99))
                med.append(pq(e, .5))
        ax.plot(mids, p99, color=COL[n], lw=2.0 if key == "before" else 1.6, ls=ls, marker="o", ms=3.5,
                label="99 % mark, " + lab)
        ax.plot(mids, med, color=COL[n], lw=1.0, ls=ls, alpha=0.55, label="median, " + lab)
    ax.axhline(4.75, color="#191919", ls=":", lw=1)
    ax.set_title(n, fontsize=9.5, color="#191919", loc="left")
    ax.set_xlabel("distance the wheels drove blind (cm)", fontsize=8, color="#666666")
    ax.grid(color="#e6e6e6", lw=0.6)
    ax.tick_params(labelsize=7.5, colors="#666666")
    [sp.set_visible(False) for sp in ax.spines.values()]
axs[0].set_ylabel("dead-reckoning error against the camera (cm)", fontsize=8, color="#666666")
axs[0].legend(fontsize=6.6, frameon=False, loc="upper left")
fig.suptitle("Dead reckoning before and after removing each robot's steady error, three home runs (4-5 Dec 2026)",
             fontsize=10, color="#191919", x=0.01, ha="left")
fig.text(0.01, 0.01, "Measured: raw.csv (wheel angles, gyro yaw) and bridge/track.csv (camera); the steady part learned on one "
         "half of each run and removed from the other half (steady_baseline.py v1, steady_learn.py). Dotted: half a "
         "body (4.75 cm).", fontsize=6.5, color="#666666")
fig.subplots_adjust(left=0.07, right=0.99, top=0.86, bottom=0.2, wspace=0.08)
fig.savefig(os.path.join(OUT, "e28-steady-chart-dead-reckoning-before-after.png"), dpi=90)
print("written", OUT)
