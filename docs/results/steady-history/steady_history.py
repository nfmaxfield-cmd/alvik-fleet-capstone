#!/usr/bin/env python3
# Steady (systematic) odometry error over every home free-roam run since 11 Nov 2026, for Nick's goal (9 Dec 14:18: "steady
# error as close to 0 as possible"). Logs only; read only; run with python3 -I. Copied from
# docs/results/e28-steady/steady_baseline.py (v2): its odometry reader, leg builder and virtual dropouts are the same.
#
# usage: python3 -I steady_history.py REPO OUT_DIR RUN:T0[:EXCL] [RUN:T0[:EXCL] ...]
#   RUN   a run folder (raw.csv, bridge/track.csv, param.csv, step.csv, arcfit.csv, cpu.csv, events.csv, contact.csv)
#   T0    the zero of EXCL's times (unix s; 0 = EXCL in unix time)
#   EXCL  robot@a-b/... windows left out (hangs and hand moves from each run's report); robot "*" = all robots
#   writes OUT_DIR/steady_history.json and three charts (steady-history-*.png)
#
# What it adds to steady_baseline v2:
#  1. Every run, per robot, learned (a) over the whole run, (b) in WIN_S windows (each from the wide prior, so the windows
#     are independent estimates), (c) on each half (two-fold, as v2), (d) with the camera lag held at 0 and at the fleet's
#     median (does the lag explain the wheel-scale differences?). Window covariates: battery % (raw.csv), Pi temperature
#     (cpu.csv), firmware (events.csv), hours since the run's start.
#  2. The values IN FORCE on each robot (param.csv: the robot's own PARAM records of the values in use) are read and
#     used as a third "before": the dead reckoning the robots actually had.
#  3. Random-walk process noise Q from the data: within a run, from successive windows (Var(difference) = Q x dt + both
#     windows' own variances); between runs, the spread of the per-run estimates less their own variances (a jump at
#     each start).
#  4. Curve length (arc_d): three measures of the same curve pieces: (C) the camera's circle fit (arcfit.csv),
#     (A) e28b's MIRLT_STEADY_PIECE=follow (the robot's own pose at the step's start and stop, chord over sinc, / wheel
#     scale in force x learned), (B) the wheels' count over the same span x the learned wheel scale.
#  5. The floor: the camera's own noise from standing stretches (both wheels still >= STILL_S2) and from the two
#     cameras' disagreement (track.csv cams), and the blind error split into along-track and cross-track parts, each
#     fitted as a + b s + c s^2 in the squared error (a: fixes, b: random walk per cm, c: heading / scale).
# Units: wheel scales are reported in FIRMWARE units (true cm per library cm, the library's 34 mm wheels: 0.029671 cm
# per wheel degree), the units of `corr save wheel_scale` and of the online learner (it integrates the RAW v_cms, the
# library's speed). v2's own units are per 0.02976 cm/deg; x 0.02976 / 0.029671 converts.
# Chosen numbers (DOE: no; they shape the measurement, not the robots): v2's (TILT_DEG 4, GAP_S 3, STILL_RPM 0.5,
# STILL_S 1, STEP_S 5, BASE_CM 20, FIT_CM 4, MAX_CM 80, MAX_S 240, WAYPOINT_CM 10), WIN_S 1800, MIN_LEGS 8, STILL_S2 3,
# CONTACT_S 3.
# v1e: every later sighting compared at the run's measured camera lag; the variants differ only in what the robot
#   knows at the start (its values, and the lag or not).
# v1d: variants e28load, e28load_lag, best (in-sample, no drift) replace wheelonly, heldout_nolag, insample_nodrift.
# v1c: window driving speed as a covariate; along / cross means in every bin; variant insample_nodrift.
# v1 2026-12-10: first version. v1b: the same starts in every variant; held-out only where both halves have
#   MIN_LEGS legs; variants wheelonly and heldout_nolag; Q upper bounds and z_rms; the curve's own factor kappa.
import bisect
import collections
import csv
import json
import math
import os
import re
import sys

REPO, OUT = sys.argv[1], sys.argv[2]
sys.path.insert(0, os.path.join(REPO, "tools", "fleet"))
import numpy as np                      # noqa: E402
import steady_learn as SL              # noqa: E402

VERSION = "steady-history-v1"
WHEEL_CM_PER_DEG = 0.02976              # v2's unit (the 4 Dec night's own library-pose factor)
LIB_CM_PER_DEG = math.pi * 3.4 / 360.0  # the library's 34 mm wheels (firmware pose.h)
TO_FW = WHEEL_CM_PER_DEG / LIB_CM_PER_DEG
TILT_DEG, GAP_S, STILL_RPM, STILL_S = 4.0, 3.0, 0.5, 1.0
STEP_S, BASE_CM, FIT_CM, MAX_CM, MAX_S = 5.0, 20.0, 4.0, 80.0, 240.0
NAMES = ("Left", "Center", "Right")
WAYPOINT_CM = 10.0
CAM_SD = 0.9
WIN_S = 1800.0
MIN_LEGS = 8
STILL_S2 = 3.0
CONTACT_S = 3.0
BINS = [(0, 5), (5, 10), (10, 20), (20, 30), (30, 40), (40, 60), (60, 80)]
AIM = {"20": (15, 25), "50": (45, 55), "80": (70, 80)}


def read_odo(run):
    """v2's reader, plus the battery % on every kept row."""
    rows = collections.defaultdict(list)
    off = {}
    with open(os.path.join(run, "raw.csv"), newline="") as f:
        rd = csv.reader(f)
        h = next(rd)
        ix = {k: i for i, k in enumerate(h)}
        for r in rd:
            try:
                n, tr, boot, ms = r[0], float(r[1]), r[ix["run"]], float(r[ix["ms"]])
                bt = r[ix["battery"]]
                rows[n].append((ms, tr, boot, float(r[ix["wl_deg"]]), float(r[ix["wr_deg"]]), float(r[ix["yaw_deg"]]),
                                float(r[ix["roll_deg"]]), float(r[ix["pitch_deg"]]), float(r[ix["wl_rpm"]] or 0),
                                float(r[ix["wr_rpm"]] or 0), r[ix["lifted"]] in ("1", "1.0", "True"),
                                float(bt) if bt else float("nan")))
                k = (n, boot)
                o = tr - ms / 1000.0
                if k not in off or o < off[k]:
                    off[k] = o
            except (ValueError, IndexError, KeyError):
                continue
    out = {}
    for n, R in rows.items():
        R.sort(key=lambda q: (q[2], q[0]))
        rm, pm = {}, {}
        for bt in set(q[2] for q in R):
            q0 = [q for q in R if q[2] == bt and abs(q[8]) < STILL_RPM and abs(q[9]) < STILL_RPM][:400]
            q0 = q0 or [q for q in R if q[2] == bt][:400]
            rm[bt], pm[bt] = float(np.median([q[6] for q in q0])), float(np.median([q[7] for q in q0]))
        T, D, Y, WT, ST, BAD, BAT, WD = [], [], [], [], [], [], [], []
        last = None
        for q in R:
            t = q[0] / 1000.0 + off[(n, q[2])]
            if last is not None and q[2] == last[2] and t - last_t < 0.1:
                continue
            if last is None or q[2] != last[2]:
                ds, dy, wt, wd = 0.0, 0.0, 0.0, 0.0
            else:
                wd = ((q[3] - last[3]) + (q[4] - last[4])) / 2.0
                ds = WHEEL_CM_PER_DEG * wd
                wt = WHEEL_CM_PER_DEG * ((q[4] - last[4]) - (q[3] - last[3]))
                dy = (q[5] - last[5] + 180.0) % 360.0 - 180.0
                if abs(ds) > 30:
                    ds, wt, wd = 0.0, 0.0, 0.0
            T.append(t)
            D.append(ds)
            Y.append(dy)
            WT.append(wt)
            WD.append(wd)
            ST.append(abs(q[8]) < STILL_RPM and abs(q[9]) < STILL_RPM)
            BAD.append(max(abs(q[6] - rm[q[2]]), abs(q[7] - pm[q[2]])) > TILT_DEG or q[10])
            BAT.append(q[11])
            last, last_t = q, t
        o = dict(t=np.array(T), ds=np.array(D), dyaw=np.array(Y), wt=np.array(WT), still=np.array(ST),
                 bad=np.array(BAD), bat=np.array(BAT), wdeg=np.array(WD))
        # per boot: (boot, ms -> unix offset) for step.csv
        o["off"] = {b: v for (nn, b), v in off.items() if nn == n}
        out[n] = o
    return out


def read_cam(run):
    cam = collections.defaultdict(list)
    two = collections.defaultdict(list)
    with open(os.path.join(run, "bridge", "track.csv"), newline="") as f:
        for r in csv.DictReader(f):
            if r.get("status") != "seen":
                continue
            try:
                cam[r["robot"]].append((float(r["t"]), float(r["x"]), float(r["y"])))
            except (ValueError, KeyError):
                continue
            cs = r.get("cams") or ""
            if "overhead:" in cs and "side:" in cs:
                try:
                    d = {p.split(":")[0]: (float(p.split(":")[1]), float(p.split(":")[2])) for p in cs.split(";")}
                    two[r["robot"]].append((float(r["t"]), d["overhead"][0] - d["side"][0],
                                            d["overhead"][1] - d["side"][1]))
                except (ValueError, KeyError, IndexError):
                    pass
    return {n: sorted(v) for n, v in cam.items()}, two


def read_params(run):
    """The values in use on each robot (its PARAM records), plus this session's live curve sets (events.csv)."""
    out = collections.defaultdict(dict)
    p = os.path.join(run, "param.csv")
    if os.path.exists(p):
        for r in csv.DictReader(open(p, newline="")):
            if r.get("name") in ("wheel_scale", "gyro_scale", "gyro_drift_dps", "arc_k_scale", "arc_d_scale"):
                try:
                    out[r["robot"]].setdefault(r["name"], float(r["value"]))
                except ValueError:
                    pass
    live = collections.defaultdict(list)
    fw = {}
    p = os.path.join(run, "events.csv")
    if os.path.exists(p):
        for r in csv.DictReader(open(p, newline="")):
            tx = r.get("text") or ""
            m = re.search(r"arc_k_scale [\d.]+ -> ([\d.]+), arc_d_scale [\d.]+ -> ([\d.]+), set for this run", tx)
            if m and r.get("kind") == "curves live":
                live[r["robot"]].append((float(r["t"]), float(m.group(1)), float(m.group(2))))
            m = re.search(r"firmware (20\d\d-\d\d-\d\d[a-z0-9]*)", tx)
            if m and r.get("robot") in NAMES and r["robot"] not in fw:
                fw[r["robot"]] = m.group(1)
    return out, live, fw


def read_temp(run):
    T = []
    p = os.path.join(run, "cpu.csv")
    if os.path.exists(p):
        for r in csv.DictReader(open(p, newline="")):
            try:
                T.append((float(r["t"]), float(r["temp_c"])))
            except (ValueError, KeyError):
                pass
    return np.array(T) if T else np.zeros((0, 2))


def read_contacts(run):
    out = collections.defaultdict(list)
    p = os.path.join(run, "contact.csv")
    if os.path.exists(p):
        for r in csv.DictReader(open(p, newline="")):
            try:
                t = float(r["t"])
            except (ValueError, KeyError):
                continue
            for n in (r.get("robot"), r.get("near"), r.get("stopped")):
                if n in NAMES:
                    out[n].append((t - CONTACT_S, t + CONTACT_S))
    return out


def badmask(o, excl, t0, extra=()):
    t = o["t"]
    bad = o["bad"].copy()
    for a, b in excl:
        bad |= (t >= t0 + a) & (t <= t0 + b)
    for a, b in extra:
        bad |= (t >= a) & (t <= b)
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


def build_chains(o, cam, bad):
    """v2's chains (a camera waypoint every WAYPOINT_CM, 20-80 cm, never across a left-out row), built once."""
    t = o["t"]
    path = np.cumsum(np.abs(o["ds"]))
    cb = np.cumsum(bad.astype(int))
    C = cam
    pos = {c[0]: i for i, c in enumerate(C)}
    i = 0
    out = []
    while i < len(C) - 1:
        a = C[i]
        ia = np.searchsorted(t, a[0])
        if ia >= len(t) - 2:
            break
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
            i = max(i + 1, j - 1) if len(fx) < 2 else pos[fx[-1][0]]
            continue
        b = fx[-1]
        s = [(float(t[k]), float(o["ds"][k]), float(o["dyaw"][k])) for k in range(ia + 1, ib + 1)]
        lo_, hi_ = np.searchsorted(t, a[0] - 1.0), np.searchsorted(t, b[0] + 1.0)
        s_m = [(float(t[k]), float(o["ds"][k]), float(o["dyaw"][k])) for k in range(max(1, lo_), min(len(t), hi_))]
        ox, oy = SL.integrate(s, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 0.0, float(t[ia]))
        h0 = math.degrees(math.atan2(b[2] - a[2], b[1] - a[1]) - math.atan2(oy, ox)) if math.hypot(ox, oy) > 5 else 0.0
        mt = float(np.sum(np.diff(t[ia:ib + 1]) * (np.abs(o["ds"][ia + 1:ib + 1]) > 1e-6)))
        out.append(dict(t0=float(a[0]), t1=float(b[0]), s_m=s_m,
                        fixes=[(float(a[0]), a[1], a[2])] + [(float(q[0]), q[1], q[2]) for q in fx[1:]], h0=h0,
                        wt=float(np.sum(o["wt"][ia + 1:ib + 1])), dyaw=float(np.sum(o["dyaw"][ia + 1:ib + 1])),
                        ds=float(np.sum(o["ds"][ia + 1:ib + 1])), mt=mt, ia=int(ia), ib=int(ib)))
        i = pos[b[0]]
    return out


def learn(chains, tlo, thi, name, lag_fix=None):
    L = SL.Learner(name, "home")
    if lag_fix is not None:
        k = L.A.names.index("cam_lag_s")
        L.A.x[k] = lag_fix
        L.A.P[k, :] = 0.0
        L.A.P[:, k] = 0.0
        L.A.P[k, k] = 1e-12
    n = 0
    for c in chains:
        if c["t0"] < tlo or c["t1"] > thi:
            continue
        if lag_fix is not None:
            L.A.P[k, k] = 1e-12        # no random walk on a held lag
        L.chain(c["t1"], c["s_m"], c["fixes"], c["h0"], CAM_SD)
        g, d = L.A.val("gyro_scale"), L.A.val("gyro_drift_dps")
        L.track(c["t1"], c["wt"], math.radians(g * c["dyaw"] - d * c["mt"]), c["ds"])
        n += 1
    return L, n


def par(L):
    return (L.A.val("wheel_scale"), L.A.val("wheel_scale_rev"), L.A.val("gyro_scale"), L.A.val("gyro_drift_dps"),
            L.A.val("cam_lag_s"))


def odo_track(o, params):
    s_f, s_r, g, d = params[:4]
    t, ds, dy = o["t"], o["ds"], o["dyaw"]
    k = np.where(ds >= 0, s_f, s_r)
    dt = np.diff(t, prepend=t[0]) * (np.abs(ds) > 1e-6)
    dh = g * dy - d * dt
    h = np.cumsum(dh)
    hm = np.radians(h - 0.5 * dh)
    X = np.cumsum(k * ds * np.cos(hm))
    Y = np.cumsum(k * ds * np.sin(hm))
    P = np.cumsum(np.abs(k * ds))
    return X, Y, P, h


def dropouts(o, cam, bad, tlo, thi, params, sid0=0, meas_lag=0.0):
    """v2's virtual dropouts; each sample (driven cm, error cm, along cm, cross cm, start id). The start (its fix and
    the 20 cm the heading is fitted on) is read with the lag the ROBOT knows (params[4]: 0 when it does not know it);
    every later sighting is compared at the camera's MEASURED lag (meas_lag, the run's learned value), so the
    comparison itself is timed right in every variant."""
    lag = params[4] if len(params) > 4 else 0.0
    X, Y, P, H = odo_track(o, params)
    t = o["t"]
    cb = np.cumsum(bad.astype(int))
    C = [c for c in cam if tlo <= c[0] <= thi]
    ct = [c[0] for c in C]
    out = []

    def at(tt, lg=None):
        tt = tt + (lag if lg is None else lg)
        i = np.searchsorted(t, tt)
        if i <= 0 or i >= len(t) or t[i] - t[i - 1] > 1.0:
            return None
        w = (tt - t[i - 1]) / (t[i] - t[i - 1])
        return (X[i - 1] + w * (X[i] - X[i - 1]), Y[i - 1] + w * (Y[i] - Y[i - 1]), P[i - 1] + w * (P[i] - P[i - 1]),
                i)
    if not C:
        return out
    tt = C[0][0] + 60
    sid = sid0
    while tt < C[-1][0]:
        tt += STEP_S
        i0 = bisect.bisect_left(ct, tt)
        if i0 >= len(C) or abs(C[i0][0] - tt) > 0.3:
            continue
        c0 = C[i0]
        o0 = at(c0[0])
        if o0 is None or bad[o0[3]]:
            continue
        j = o0[3] - 1
        while j > 0 and o0[2] - P[j] < BASE_CM and c0[0] + lag - t[j] < 90:
            j -= 1
        if o0[2] - P[j] < BASE_CM or cb[o0[3]] - cb[j] > 0:
            continue
        tb = t[j] - lag
        ib = bisect.bisect_left(ct, tb)
        if ib >= len(C) or abs(C[ib][0] - tb) > 0.5:
            continue
        ob = at(C[ib][0])
        if ob is None:
            continue
        cdx, cdy = c0[1] - C[ib][1], c0[2] - C[ib][2]
        odx, ody = o0[0] - ob[0], o0[1] - ob[1]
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
        sid = round(c0[0], 2)
        for c in C[i0 + 1:]:
            if c[0] - tt > MAX_S:
                break
            q = at(c[0], meas_lag)
            if q is None:
                continue
            if cb[q[3]] - cb[o0[3]] > 0:
                break
            s = q[2] - o0[2]
            if s > MAX_CM:
                break
            px, py = pred(q)
            ex, ey = c[1] - px, c[2] - py
            ux, uy = px - c0[1], py - c0[2]
            nu = math.hypot(ux, uy)
            if nu > 1.0:
                al = (ex * ux + ey * uy) / nu
                cr = (-ex * uy + ey * ux) / nu
            else:
                al, cr = float("nan"), float("nan")
            out.append((s, math.hypot(ex, ey), al, cr, sid))
    return out


def pq(xs, p):
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(p * len(xs)))] if xs else float("nan")


def binstats(samples):
    out = {}
    for a, b in BINS + [(20, 80)] + [AIM[k] for k in AIM]:
        e = [x[1] for x in samples if a <= x[0] < b]
        if not e:
            continue
        al = np.array([x[2] for x in samples if a <= x[0] < b and x[2] == x[2]])
        cr = np.array([x[3] for x in samples if a <= x[0] < b and x[3] == x[3]])
        out["%d-%d" % (a, b)] = dict(n=len(e), along_mean=round(float(np.mean(al)), 3) if len(al) else None,
                                     along_rms=round(float(np.sqrt(np.mean(al ** 2))), 3) if len(al) else None,
                                     cross_mean=round(float(np.mean(cr)), 3) if len(cr) else None,
                                     cross_rms=round(float(np.sqrt(np.mean(cr ** 2))), 3) if len(cr) else None, starts=len(set(x[4] for x in samples if a <= x[0] < b)),
                                     med=round(pq(e, .5), 2), p90=round(pq(e, .9), 2), p99=round(pq(e, .99), 2),
                                     rms=round(float(np.sqrt(np.mean(np.square(e)))), 3))
    return out


def still_noise(o, cam, bad):
    """The camera's own scatter at a standing robot: stretches with both wheels still for >= STILL_S2, its seen spots'
    deviations from the stretch's median (x and y, cm)."""
    t, st = o["t"], o["still"] & ~bad
    ct = np.array([c[0] for c in cam]) if cam else np.zeros(0)
    dev = []
    k, n = 0, len(t)
    while k < n:
        if not st[k]:
            k += 1
            continue
        e = k
        while e + 1 < n and st[e + 1] and t[e + 1] - t[e] < 0.5:
            e += 1
        if t[e] - t[k] >= STILL_S2:
            lo, hi = np.searchsorted(ct, t[k] + 0.5), np.searchsorted(ct, t[e] - 0.5)
            if hi - lo >= 10:
                P = np.array([(c[1], c[2]) for c in cam[lo:hi]])
                dev += (P - np.median(P, axis=0)).tolist()
        k = e + 1
    return np.array(dev) if dev else np.zeros((0, 2))


def arc_pieces(run, n, o, ws_learn, inforce, live, bad):
    """Curve length measured three ways on the camera-fitted pieces of robot n (see the header, 4)."""
    p_step, p_arc = os.path.join(run, "step.csv"), os.path.join(run, "arcfit.csv")
    if not (os.path.exists(p_step) and os.path.exists(p_arc)):
        return []
    spans = {}
    for r in csv.DictReader(open(p_step, newline="")):
        if r.get("robot") != n or r.get("state") not in ("started", "done"):
            continue
        try:
            off = o["off"].get(r["run"])
            if off is None:
                continue
            tt = float(r["ms"]) / 1000.0 + off
            key = (r["run"], r["id"])
            sp = spans.setdefault(key, {})
            sp[r["state"]] = (tt, float(r["x_cm"]), float(r["y_cm"]), float(r["th_deg"]), float(r["t_recv"]))
        except (ValueError, KeyError):
            continue
    done = sorted([(v["done"][4], v) for v in spans.values() if "done" in v and "started" in v], key=lambda q: q[0])
    dts = [d[0] for d in done]
    t = o["t"]
    wcum = np.cumsum(o["wdeg"])
    out = []
    for r in csv.DictReader(open(p_arc, newline="")):
        if r.get("robot") != n or r.get("k") in ("median", ""):
            continue
        try:
            ta, L, kr, dr = float(r["t"]), float(r["L"]), float(r["k_ratio"]), float(r["length_ratio"])
        except (ValueError, KeyError):
            continue
        j = bisect.bisect_right(dts, ta + 0.2) - 1
        if j < 0 or ta - dts[j] > 3.0:
            continue
        sp = done[j][1]
        a, b = sp["started"], sp["done"]
        if not (0.5 < b[0] - a[0] < 60):
            continue
        ia, ib = np.searchsorted(t, a[0]), np.searchsorted(t, b[0])
        if ia <= 0 or ib >= len(t) or bad[ia:ib + 1].any():
            continue
        ch = math.hypot(b[1] - a[1], b[2] - a[2])
        dth = math.radians(abs((b[3] - a[3] + 180) % 360 - 180))
        own_arc = ch * (0.5 * dth / math.sin(0.5 * dth)) if dth > 1e-3 else ch
        cur_k, cur_d = inforce.get("arc_k_scale", 1.0), inforce.get("arc_d_scale", 1.0)
        for (tl, kk, dd) in live:
            if tl <= ta:
                cur_k, cur_d = kk, dd
        ws_fw = inforce.get("wheel_scale", 1.0)
        cnt_fw = abs(float(wcum[ib] - wcum[ia])) * LIB_CM_PER_DEG
        out.append(dict(t=ta, L=L, k=float(r["k"]), v=float(r["v"] or 0), cam_ratio=dr, k_ratio=kr,
                        own_ratio=ws_learn * own_arc / ws_fw / L,          # e28b (A), ws_learn in firmware units
                        wheel_ratio=ws_learn * cnt_fw / L,                 # (B)
                        own_vs_asked=own_arc / (L * cur_d),                # what the firmware drove in its own pose
                        kappa=dr * ws_fw / (cur_d * ws_learn),             # the curve's own factor (wheel scale removed)
                        cur_k=cur_k, cur_d=cur_d, dur=b[0] - a[0]))
    return out


def ols(X, y):
    X, y = np.asarray(X, float), np.asarray(y, float)
    b, *_ = np.linalg.lstsq(X, y, rcond=None)
    r = y - X @ b
    dof = max(1, len(y) - X.shape[1])
    s2 = float(r @ r) / dof
    try:
        cov = s2 * np.linalg.inv(X.T @ X)
    except np.linalg.LinAlgError:
        cov = np.full((X.shape[1], X.shape[1]), np.nan)
    return b, np.sqrt(np.maximum(0, np.diag(cov))), dof


def tp(tval, dof):
    try:
        from scipy.stats import t as T
        return float(2 * T.sf(abs(tval), dof))
    except Exception:  # noqa: BLE001
        return float("nan")


# ---------------------------------------------------------------------------------------------------------------------
res = dict(version=VERSION, learner=SL.VERSION, units="wheel scales in firmware units (true cm per library cm); "
           "x %.5f = v2's units" % (1 / TO_FW), to_fw=TO_FW, runs={})
store = {}
for arg in sys.argv[3:]:
    parts = arg.split(":")
    run, t0 = parts[0], float(parts[1])
    excl = collections.defaultdict(list)
    if len(parts) > 2 and parts[2]:
        for e in parts[2].split("/"):
            n, ab = e.split("@")
            a, b = ab.split("-")
            for nn in (NAMES if n == "*" else (n,)):
                excl[nn].append((float(a), float(b)))
    rn = os.path.basename(run.rstrip("/"))
    print("== %s" % rn, flush=True)
    odo = read_odo(run)
    cam, two = read_cam(run)
    inf, live, fw = read_params(run)
    temp = read_temp(run)
    cont = read_contacts(run)
    R = res["runs"][rn] = dict(robots={}, firmware=fw, inforce={k: v for k, v in inf.items()},
                               temp_c_median=round(float(np.median(temp[:, 1])), 1) if len(temp) else None)
    for n in NAMES:
        if n not in odo or n not in cam:
            continue
        o, C = odo[n], cam[n]
        bad = badmask(o, excl[n], t0, cont.get(n, []))
        tlo, thi = max(o["t"][0], C[0][0]), min(o["t"][-1], C[-1][0])
        chains = build_chains(o, C, bad)
        full, nl = learn(chains, tlo, thi, n)
        mid = 0.5 * (tlo + thi)
        L1, n1 = learn(chains, tlo, mid, n)
        L2, n2 = learn(chains, mid, thi, n)
        ho_ok = n1 >= MIN_LEGS and n2 >= MIN_LEGS
        L0, _ = learn(chains, tlo, thi, n, lag_fix=0.0)
        v = full.values()
        P = full.A.P
        nm = full.A.names
        cw = P[nm.index("wheel_scale"), nm.index("cam_lag_s")] / math.sqrt(
            P[nm.index("wheel_scale"), nm.index("wheel_scale")] * P[nm.index("cam_lag_s"), nm.index("cam_lag_s")])
        # windows
        wins = []
        nw = max(1, int(round((thi - tlo) / WIN_S)))
        edges = np.linspace(tlo, thi, nw + 1)
        for a, b in zip(edges[:-1], edges[1:]):
            Lw, k = learn(chains, a, b, n)
            m = (o["t"] >= a) & (o["t"] <= b)
            tm = temp[(temp[:, 0] >= a) & (temp[:, 0] <= b), 1] if len(temp) else []
            vw = Lw.values()
            mv = m & (np.abs(o["ds"]) > 0.05)
            dtt = np.diff(o["t"], prepend=o["t"][0])
            spd = np.abs(o["ds"][mv]) / np.maximum(0.05, dtt[mv])
            wins.append(dict(t0=round(a, 1), t1=round(b, 1), h=round((0.5 * (a + b) - tlo) / 3600, 3), legs=k,
                             speed=round(float(np.median(spd)), 2) if mv.sum() > 20 else None,
                             battery=round(float(np.nanmean(o["bat"][m])), 1) if m.any() else None,
                             temp_c=round(float(np.mean(tm)), 1) if len(tm) else None,
                             driven_m=round(float(np.sum(np.abs(o["ds"][m]))) / 100, 1),
                             **{kk: [round(x, 5), round(s, 5)] for kk, (x, s) in vw.items()
                                if kk in SL.PARAMS + ("track_cm", "asym")}))
            for kk in ("wheel_scale", "wheel_scale_rev"):
                wins[-1][kk] = [round(wins[-1][kk][0] * TO_FW, 5), round(wins[-1][kk][1] * TO_FW, 5)]
        # the curve pieces with the arc scales in force (param.csv; live sets from events.csv)
        ifc = inf.get(n, {})
        fits = []
        p_arc = os.path.join(run, "arcfit.csv")
        if os.path.exists(p_arc):
            fits = [r_ for r_ in csv.DictReader(open(p_arc)) if r_.get("robot") == n and r_.get("k") not in ("median", "")]
        kr = [float(r_["k_ratio"]) for r_ in fits]
        if len(kr) >= 5:
            sd_ = max(0.01, float(np.median(np.abs(np.array(kr) - np.median(kr)))) * 1.4826)
            for r_ in fits:
                ck, cd = ifc.get("arc_k_scale", 1.0), ifc.get("arc_d_scale", 1.0)
                for (tl, kk, dd) in live.get(n, []):
                    if tl <= float(r_["t"]):
                        ck, cd = kk, dd
                full.arc_piece(float(r_["t"]), float(r_["k_ratio"]), float(r_["length_ratio"]), ck, cd, sd_)
        v = full.values()
        ws_fw_learn = v["wheel_scale"][0] * TO_FW
        pieces = arc_pieces(run, n, o, ws_fw_learn, ifc, live.get(n, []), bad)
        # dead reckoning: nominal (1, 1, 1, 0), as the robots ran (in force), steady part removed (held-out, the
        # other half's values incl. its lag), and in-sample (the whole run's values incl. lag: the optimistic floor)
        ws_if = ifc.get("wheel_scale", 1.0) / TO_FW
        g_if = ifc.get("gyro_scale", 1.0)
        variants = dict(nominal=[(1.0, 1.0, 1.0, 0.0, 0.0)] * 2, inforce=[(ws_if, ws_if, g_if, 0.0, 0.0)] * 2,
                        insample=[par(full)] * 2, best=[par(full)[:3] + (0.0, par(full)[4])] * 2)
        if ho_ok:
            # e28load: what e28's commands put on the robot (one wheel_scale, the forward one; gyro_scale; no drift),
            # learned on the other half; e28load_lag: and the camera's fixes taken at their right time (the lag);
            # heldout: every learned value (both wheel scales, drift, lag)
            e28 = [(q[0], q[0], q[2], 0.0, 0.0) for q in (par(L2), par(L1))]
            variants.update(e28load=e28, e28load_lag=[e[:4] + (q[4],) for e, q in zip(e28, (par(L2), par(L1)))],
                            heldout=[par(L2), par(L1)])
        drops = {}
        for key, (pa, pb) in variants.items():
            drops[key] = dropouts(o, C, bad, tlo, mid, pa, 0, par(full)[4]) + \
                dropouts(o, C, bad, mid, thi, pb, 100000, par(full)[4])
        # the same starts in every variant (each variant's own alignment check would keep a different set)
        common = set.intersection(*[set(q[4] for q in d) for d in drops.values()])
        drops = {k: [q for q in d if q[4] in common] for k, d in drops.items()}
        sn = still_noise(o, C, bad)
        tw = np.array([(q[1], q[2]) for q in two.get(n, [])]) if two.get(n) else np.zeros((0, 2))
        R["robots"][n] = dict(
            legs=nl, half_legs=[n1, n2], heldout_valid=ho_ok, starts=len(common), refused=full.A.refused, q_rand=round(full.q_rand, 5), corr_wheel_lag=round(float(cw), 3),
            values={k: [round(a * (TO_FW if k in ("wheel_scale", "wheel_scale_rev", "wheel_l", "wheel_r") else 1), 5),
                        round(b * (TO_FW if k in ("wheel_scale", "wheel_scale_rev", "wheel_l", "wheel_r") else 1), 5)]
                    for k, (a, b) in v.items()},
            lag0_wheel=[round(L0.A.val("wheel_scale") * TO_FW, 5), round(L0.A.sd("wheel_scale") * TO_FW, 5)],
            lag0_gyro=[round(L0.A.val("gyro_scale"), 5), round(L0.A.sd("gyro_scale"), 5)],
            half=[{k: round(x * (TO_FW if k.startswith("wheel") else 1), 5) for k, x in zip(SL.PARAMS, par(Lh))}
                  for Lh in (L1, L2)],
            windows=wins, battery=[round(float(np.nanmax(o["bat"])), 1), round(float(np.nanmin(o["bat"])), 1)],
            inforce=ifc, arc_live=live.get(n, []),
            drop={k: binstats(d) for k, d in drops.items()},
            still=dict(n=len(sn), sd_x=round(float(np.std(sn[:, 0])), 3) if len(sn) else None,
                       sd_y=round(float(np.std(sn[:, 1])), 3) if len(sn) else None,
                       mad_sd=round(float(np.median(np.abs(sn)) * 1.4826), 3) if len(sn) else None,
                       r_p99=round(float(np.percentile(np.hypot(sn[:, 0], sn[:, 1]), 99)), 2) if len(sn) else None),
            two_cams=dict(n=len(tw), mean=[round(float(x), 2) for x in np.mean(tw, axis=0)] if len(tw) else None,
                          sd=[round(float(x), 2) for x in np.std(tw, axis=0)] if len(tw) else None),
            pieces=len(pieces))
        store[(rn, n)] = dict(ho_ok=ho_ok, drops=drops, pieces=pieces, still=sn, two=tw, chains=chains, tlo=tlo, thi=thi)
        print("  %s: %d legs, wheel %.4f+-%.4f (fw units; in force %.3f), gyro %.4f+-%.4f (in force %.3f), lag %.2f s, "
              "arc k %.3f d %.3f; %d windows; 20-80 cm 99 %%: nominal %.1f, in force %.1f, held-out %.1f, in-sample %.1f"
              % (n, nl, v["wheel_scale"][0] * TO_FW, v["wheel_scale"][1] * TO_FW, ifc.get("wheel_scale", 1),
                 v["gyro_scale"][0], v["gyro_scale"][1], g_if, v["cam_lag_s"][0], v["arc_k_scale"][0],
                 v["arc_d_scale"][0], len(wins),
                 *[R["robots"][n]["drop"].get(k, {}).get("20-80", {}).get("p99", float("nan"))
                   for k in ("nominal", "inforce", "heldout", "insample")]), flush=True)

# --- the lag held at the fleet's median: does the lag explain the wheel's run-to-run spread? ------------------------
lags = [r["values"]["cam_lag_s"][0] for R in res["runs"].values() for r in R["robots"].values() if r["legs"] >= MIN_LEGS]
lag_med = float(np.median(lags))
for (rn, n), S in store.items():
    Lm, _ = learn(S["chains"], S["tlo"], S["thi"], n, lag_fix=lag_med)
    res["runs"][rn]["robots"][n]["lagmed_wheel"] = [round(Lm.A.val("wheel_scale") * TO_FW, 5),
                                                    round(Lm.A.sd("wheel_scale") * TO_FW, 5)]
lagx = dict(fleet_median_lag_s=round(lag_med, 3), robots={})
for n in NAMES:
    rr = [R["robots"][n] for R in res["runs"].values() if n in R["robots"] and R["robots"][n]["legs"] >= MIN_LEGS]
    if len(rr) < 2:
        continue
    d = {}
    for key, get in (("lag_learned", lambda r: r["values"]["wheel_scale"]), ("lag_0", lambda r: r["lag0_wheel"]),
                     ("lag_fleet_median", lambda r: r["lagmed_wheel"])):
        x = np.array([get(r)[0] for r in rr])
        s = np.array([get(r)[1] for r in rr])
        d[key] = dict(values=[round(float(a), 4) for a in x], sd_between=round(float(np.std(x, ddof=1)), 4),
                      mean_own_sd=round(float(np.sqrt(np.mean(s ** 2))), 4))
    wl = [(w["wheel_scale"][0], w["cam_lag_s"][0]) for r in rr for w in r["windows"] if w["legs"] >= MIN_LEGS]
    if len(wl) >= 4:
        a = np.array(wl)
        d["windows_corr_wheel_lag"] = round(float(np.corrcoef(a[:, 0], a[:, 1])[0, 1]), 3)
        d["windows_n"] = len(wl)
    d["run_corr_wheel_lag"] = round(float(np.corrcoef([r["values"]["wheel_scale"][0] for r in rr],
                                                      [r["values"]["cam_lag_s"][0] for r in rr])[0, 1]), 3)
    d["kf_corr_wheel_lag"] = [r["corr_wheel_lag"] for r in rr]
    lagx["robots"][n] = d
res["lag_vs_wheel"] = lagx

# --- Q from the data -------------------------------------------------------------------------------------------------
QP = ("wheel_scale", "wheel_scale_rev", "gyro_scale", "gyro_drift_dps", "cam_lag_s", "track_cm", "asym")
qres = {}
for p in QP:
    qres[p] = {}
    for n in NAMES:
        diffs, between, sums, zs = [], [], [], []
        for R in res["runs"].values():
            r = R["robots"].get(n)
            if r is None:
                continue
            W = [w for w in r["windows"] if w["legs"] >= MIN_LEGS]
            for w1, w2 in zip(W[:-1], W[1:]):
                dt_h = (w2["t0"] + w2["t1"] - w1["t0"] - w1["t1"]) / 2 / 3600
                diffs.append(((w2[p][0] - w1[p][0]) ** 2 - w1[p][1] ** 2 - w2[p][1] ** 2, dt_h))
                sums.append(w1[p][1] ** 2 + w2[p][1] ** 2)
                zs.append((w2[p][0] - w1[p][0]) ** 2 / max(1e-12, sums[-1]))
            if r["legs"] >= MIN_LEGS:
                val = r["values"][p]
                between.append(val)
        q_h = None
        if len(diffs) >= 3:
            num = float(np.mean([d for d, _ in diffs]))
            q_h = num / float(np.mean([h for _, h in diffs]))
        q_s = None
        if len(between) >= 3:
            x = np.array([b[0] for b in between])
            s = np.array([b[1] for b in between])
            q_s = float(np.var(x, ddof=1) - np.mean(s ** 2))
        zz = [d + 0.0 for d, _ in diffs]
        qres[p][n] = dict(pairs=len(diffs),
                          q_per_h_upper=float(np.mean([d_ + s_ for (d_, _), s_ in zip(diffs, sums)]) /
                                              np.mean([h for _, h in diffs])) if diffs else None,
                          z_rms=float(np.sqrt(np.mean(zs))) if zs else None,
                          q_per_start_upper=float(np.var([b[0] for b in between], ddof=1)) if len(between) >= 2 else None, q_per_h=q_h, sd_per_sqrt_h=math.copysign(math.sqrt(abs(q_h)), q_h)
                          if q_h is not None else None, runs=len(between), q_per_start=q_s,
                          sd_per_start=math.copysign(math.sqrt(abs(q_s)), q_s) if q_s is not None else None)
    qh = [v["q_per_h"] for v in qres[p].values() if v["q_per_h"] is not None]
    qs = [v["q_per_start"] for v in qres[p].values() if v["q_per_start"] is not None]
    unit = TO_FW ** 2 if p.startswith("wheel") else 1.0
    qres[p]["fleet"] = dict(q_per_h=float(np.mean(qh)) if qh else None, q_per_start=float(np.mean(qs)) if qs else None,
                            code_now=SL.Q_PER_H.get(p), code_now_fw_units=SL.Q_PER_H.get(p, 0) * unit)
res["process_noise"] = qres

# --- covariates: battery, Pi temperature, firmware ------------------------------------------------------------------
cov = {}
for p in ("wheel_scale", "wheel_scale_rev", "gyro_scale", "cam_lag_s", "gyro_drift_dps"):
    rows = []
    for rn, R in res["runs"].items():
        fwv = 1.0 if any("e25" in str(x) for x in R["firmware"].values()) else 0.0
        for n, r in R["robots"].items():
            for w in r["windows"]:
                if w["legs"] >= MIN_LEGS and w["battery"] is not None and w["temp_c"] is not None and w["speed"]:
                    rows.append((rn, n, w[p][0], w["battery"], w["temp_c"], fwv, w["h"], w["speed"]))
    if len(rows) < 8:
        continue
    out = {}
    names = sorted(set(r[1] for r in rows))
    groups = sorted(set((r[0], r[1]) for r in rows))
    # within a run (run x robot fixed effects): battery (it falls with the hours: the two are one slope)
    X = [[1.0 if (r[0], r[1]) == g else 0.0 for g in groups] + [r[3] / 10.0] for r in rows]
    b, se, dof = ols(X, [r[2] for r in rows])
    out["within_run_per_10pct_battery"] = dict(slope=float(b[-1]), se=float(se[-1]), p=tp(b[-1] / se[-1], dof) if se[-1] else None,
                                               n=len(rows), groups=len(groups))
    X = [[1.0 if (r[0], r[1]) == g else 0.0 for g in groups] + [r[4] / 10.0] for r in rows]
    b, se, dof = ols(X, [r[2] for r in rows])
    out["within_run_per_10C"] = dict(slope=float(b[-1]), se=float(se[-1]), p=tp(b[-1] / se[-1], dof) if se[-1] else None)
    X = [[1.0 if (r[0], r[1]) == g else 0.0 for g in groups] + [r[7]] for r in rows]
    b, se, dof = ols(X, [r[2] for r in rows])
    out["within_run_per_cms"] = dict(slope=float(b[-1]), se=float(se[-1]), p=tp(b[-1] / se[-1], dof) if se[-1] else None)
    # between runs: robot fixed effects + battery + temperature + firmware
    X = [[1.0 if r[1] == m else 0.0 for m in names] + [r[3] / 10.0, r[4] / 10.0, r[5], r[7]] for r in rows]
    b, se, dof = ols(X, [r[2] for r in rows])
    out["pooled"] = {k: dict(slope=float(b[len(names) + i]), se=float(se[len(names) + i]),
                             p=tp(b[len(names) + i] / se[len(names) + i], dof) if se[len(names) + i] else None)
                     for i, k in enumerate(("per_10pct_battery", "per_10C", "firmware_e25", "per_cms"))}
    out["n"] = len(rows)
    cov[p] = out
res["covariates"] = cov

# --- curve length: the three measures, per robot ---------------------------------------------------------------------
arcres = {}
for n in NAMES:
    P_ = [q for (rn, nn), S in store.items() if nn == n for q in S["pieces"]]
    if len(P_) < 5:
        continue
    a = {k: np.array([q[k] for q in P_]) for k in ("cam_ratio", "own_ratio", "wheel_ratio", "own_vs_asked", "cur_d",
                                                  "kappa")}
    ok = np.isfinite(a["own_ratio"]) & (a["own_ratio"] > 0.5) & (a["own_ratio"] < 1.6)
    d = dict(n=int(ok.sum()))
    for k in ("cam_ratio", "own_ratio", "wheel_ratio", "own_vs_asked", "kappa"):
        x = a[k][ok]
        d[k] = dict(median=round(float(np.median(x)), 4), se=round(float(1.2533 * np.std(x) / math.sqrt(len(x))), 4))
    # arc_d_scale each measure would set (in force / ratio), and the method's gap to the camera's
    for k in ("cam_ratio", "own_ratio", "wheel_ratio"):
        d["arc_d_" + k] = round(float(np.median(a["cur_d"][ok] / a[k][ok])), 4)
    for k in ("own_ratio", "wheel_ratio"):
        x = a[k][ok] / a["cam_ratio"][ok] - 1
        d["gap_" + k + "_vs_cam"] = dict(median=round(float(np.median(x)), 4),
                                         se=round(float(1.2533 * np.std(x) / math.sqrt(len(x))), 4))
    d["by_run"] = {}
    for (rn, nn), S in store.items():
        if nn != n or len(S["pieces"]) < 5:
            continue
        x = np.array([[q["cam_ratio"], q["own_ratio"], q["wheel_ratio"], q["cur_d"], q["kappa"]] for q in S["pieces"]])
        d["by_run"][rn] = dict(n=len(x), cam=round(float(np.median(x[:, 0])), 4), own=round(float(np.median(x[:, 1])), 4),
                               wheel=round(float(np.median(x[:, 2])), 4),
                               arc_d_cam=round(float(np.median(x[:, 3] / x[:, 0])), 4),
                               kappa=round(float(np.median(x[:, 4])), 4))
    arcres[n] = d
res["arc_d"] = arcres

# --- the floor ---------------------------------------------------------------------------------------------------------
floor = {}
for n in NAMES:
    SS = [S for (rn, nn), S in store.items() if nn == n and S["ho_ok"]]
    if not SS:
        continue
    sn = np.concatenate([S["still"] for S in SS if len(S["still"])]) if any(len(S["still"]) for S in SS) else np.zeros((0, 2))
    tw = np.concatenate([S["two"] for S in SS if len(S["two"])]) if any(len(S["two"]) for S in SS) else np.zeros((0, 2))
    cam_var2d = float(np.mean(np.sum(sn ** 2, axis=1))) if len(sn) else 2 * CAM_SD ** 2
    f = dict(still_n=len(sn), still_sd_per_axis=round(math.sqrt(cam_var2d / 2), 3),
             still_r_p99=round(float(np.percentile(np.hypot(sn[:, 0], sn[:, 1]), 99)), 2) if len(sn) else None,
             two_cam_n=len(tw), two_cam_sd=[round(float(x), 2) for x in np.std(tw, axis=0)] if len(tw) else None,
             two_cam_bias=[round(float(x), 2) for x in np.mean(tw, axis=0)] if len(tw) else None, variants={})
    cam_var2d_hi = float(np.sum(np.var(tw, axis=0))) / 2 if len(tw) else 2 * CAM_SD ** 2   # one camera's, x2 axes
    f["cam_sd_per_axis_two_cams"] = round(math.sqrt(cam_var2d_hi / 2), 3)
    for key in ("nominal", "inforce", "e28load", "e28load_lag", "heldout", "insample", "best"):
        D = np.array([q[:4] for S in SS for q in S["drops"].get(key, [])])
        if len(D) < 50:
            continue
        g = np.isfinite(D[:, 2])
        s = D[g, 0]
        fit = {}
        for ci, comp in ((2, "along"), (3, "cross")):
            X = np.c_[np.ones(len(s)), s, s * s]
            b, se, _ = ols(X, D[g, ci] ** 2)
            fit[comp] = dict(a_cm2=round(float(b[0]), 3), b_cm2_per_cm=round(float(b[1]), 5),
                             c_per_cm2=round(float(b[2]), 7), se=[round(float(x), 7) for x in se])
        v = dict(fit=fit, at={}, bins=binstats([q for S in SS for q in S["drops"].get(key, [])]))
        for lab, (a_, b_) in AIM.items():
            e = D[(D[:, 0] >= a_) & (D[:, 0] < b_), 1]
            if len(e) < 20:
                continue
            ms = float(np.mean(e ** 2))
            p99 = float(np.percentile(e, 99))
            # the end sighting's own noise is not the robot's error: shrink by the share of the mean square it makes
            shrink = math.sqrt(max(0.0, 1 - cam_var2d_hi / ms)) if ms > 0 else float("nan")
            fixed = fit["along"]["a_cm2"] + fit["cross"]["a_cm2"]          # both fixes' share (the constant term)
            shrink2 = math.sqrt(max(0.0, 1 - max(fixed, cam_var2d_hi) / ms)) if ms > 0 else float("nan")
            sm = 0.5 * (a_ + b_)
            rnd = sum(fit[c]["b_cm2_per_cm"] for c in fit) * sm          # random walk only (both components)
            tail = p99 / math.sqrt(ms)
            v["at"][lab] = dict(n=len(e), starts=None, p99=round(p99, 2), rms=round(math.sqrt(ms), 2),
                                p99_less_end_camera=round(p99 * shrink, 2), p99_less_both_fixes=round(p99 * shrink2, 2),
                                med=round(float(np.median(e)), 2),
                                p99_random_walk_only=round(tail * math.sqrt(max(0.0, rnd)), 2), tail_ratio=round(tail, 2))
        f["variants"][key] = v
    f["runs_pooled"] = len(SS)
    f["q_rand_cm2_per_cm"] = [round(float(res["runs"][rn]["robots"][nn]["q_rand"]), 5) for (rn, nn), S in store.items()
                              if nn == n and S["ho_ok"]]
    floor[n] = f
res["floor"] = floor

os.makedirs(OUT, exist_ok=True)
with open(os.path.join(OUT, "steady_history.json"), "w") as f:
    json.dump(res, f, indent=1, default=lambda x: float(x) if isinstance(x, (np.floating,)) else str(x))
print("written", os.path.join(OUT, "steady_history.json"))
