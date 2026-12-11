#!/usr/bin/env python3
# The 10 Dec evening 8-hour run's first 14 minutes (20261210-205757-freeroam, stopped by hand; nothing on the board):
# Center's false stalls and front stops replayed through e31's rules (MIRLT_STALL_NET, MIRLT_FRONT_FLOOR). Read only.
# usage: python3 -I replay_stall_floor.py RUN_DIR
# v1 2026-12-10 (e31): first version.
#   stalls   every "stuck: its wheels drove ..." event: the camera's sightings of that robot whose pictures lie in the
#            3 s before it, and its own pose (follow.csv on its own clock, mapped by the lower envelope of t_recv - ms)
#            at the first and last picture times. e30: own PATH (sum of steps) >= 3 cm and camera net (first to last)
#            < 1 cm. e31: own NET >= max(3, 4 x the camera's noise sd, 1 cm assumed) and the camera's net (medians of
#            the first and last three sightings) under a quarter of it, and never during a creep / reverse / back off /
#            rescue / unsure / loop / escape / yield piece (moves.csv: the piece running at the time).
#   floor    every front stop ("front stop" events with "zones"): the band each robot's own front readings (follow.csv
#            front_cm under 25 cm, no other robot within 35 cm by the camera) gave BEFORE that stop (p5-1 .. p95+1 cm,
#            from 30 readings in 4 or more 15 cm cells), and the zones-alike rule (4 of 5 zones 8-20 cm within 6 cm).
import csv, sys, os, bisect, math, collections, statistics as st
D = sys.argv[1]
rd = lambda f: list(csv.DictReader(open(os.path.join(D, f))))
own = collections.defaultdict(list)
off = {}
F = [r for r in rd("follow.csv") if r["state"] != "nopose"]
for r in F:
    k = (r["robot"], r["run"])
    off[k] = min(off.get(k, 1e18), float(r["t_recv"]) - int(r["ms"]) / 1000.0)
for r in F:
    try:
        own[r["robot"]].append((int(r["ms"]) / 1000.0 + off[(r["robot"], r["run"])], float(r["x_cm"]), float(r["y_cm"]),
                                float(r["front_cm"]), float(r["t_recv"])))
    except ValueError:
        pass
for n in own:
    own[n].sort()
cam = collections.defaultdict(list)
for r in rd("camera_track.csv"):
    cam[r["robot"]].append((float(r["t"]), float(r["x_cm"]), float(r["y_cm"]), float(r["arrived"])))
for n in cam:
    cam[n].sort()


def own_at(n, t):
    O = own[n]; ts = [q[0] for q in O]; i = bisect.bisect_left(ts, t)
    if i <= 0 or i >= len(O):
        return None
    a, b = O[i - 1], O[i]; f = (t - a[0]) / max(1e-6, b[0] - a[0])
    return a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2])


def own_path(n, t0, t1):
    O = [q for q in own[n] if t0 <= q[0] <= t1]
    return sum(math.dist(a[1:3], b[1:3]) for a, b in zip(O, O[1:]))


moves = collections.defaultdict(list)
for m in rd("moves.csv"):
    try:
        moves[m["robot"]].append((float(m["t"]), float(m["t"]) + float(m["dur_s"] or 0), m["kind"]))
    except ValueError:
        pass
EXCL = ("creep", "reverse", "back off", "rescue", "unsure", "loop", "escape", "yield")
ev = rd("events.csv")
rows = []
for e in ev:
    if e["kind"] != "stuck" or "wheels drove" not in e["text"]:
        continue
    n, t = e["robot"], float(e["t"])
    h = [q for q in cam[n] if q[3] <= t and q[0] > t - 3.0 - 0.5]
    if len(h) < 5:
        rows.append((n, t, None)); continue
    a, b = own_at(n, h[0][0]), own_at(n, h[-1][0])
    kind = next((k for s_, e_, k in moves[n] if s_ <= t <= e_ + 0.3), "-")
    path = own_path(n, h[0][0], h[-1][0])
    net_c_old = math.dist(h[0][1:3], h[-1][1:3])
    med = lambda q: (st.median(z[1] for z in q), st.median(z[2] for z in q))
    net_c = math.dist(med(h[:3]), med(h[-3:]))
    net_o = math.dist(a, b) if a and b else 0.0
    old = net_c_old < 1.0 and path >= 3.0
    new = (not kind.startswith(EXCL)) and net_o >= 4.0 and net_c < 0.25 * net_o
    rows.append((n, t, dict(kind=kind, own_path=round(path, 1), own_net=round(net_o, 1), cam_net=round(net_c, 1),
                            e30=old, e31=new)))
print("stall events:", len(rows))
c = collections.Counter((r[0], "e31 stall" if r[2] and r[2]["e31"] else "e31 no stall") for r in rows)
print(dict(c))
for r in rows:
    print("  %s %.1f %s" % (r[0], r[1] - rows[0][1], r[2]))
# floor
print()
stops = [e for e in ev if e["kind"] == "front stop" and "zones" in e["text"]]
res = collections.Counter()
for e in stops:
    n, t = e["robot"], float(e["t"])
    import re
    d = float(re.search(r"obstacle ([0-9.]+)", e["text"]).group(1))
    z = [float(x) for x in re.search(r"zones ([-0-9. ]+)", e["text"]).group(1).split()]
    samp = []
    for q in own[n]:
        if q[4] >= t:
            break
        if 0 < q[3] < 25.0:
            near = False
            for o in cam:
                if o == n:
                    continue
                ts_ = [c_[0] for c_ in cam[o]]; i = bisect.bisect_left(ts_, q[0])
                if 0 < i < len(ts_) and math.dist(cam[o][i][1:3], q[1:3]) < 35.0:
                    near = True
            if not near:
                samp.append((q[3], (int(q[1] // 15), int(q[2] // 15))))
    band = None
    if len(samp) >= 30 and len({c_ for _, c_ in samp}) >= 4:
        v = sorted(x for x, _ in samp[-400:])
        band = (v[int(0.05 * (len(v) - 1))] - 1.0, v[int(0.95 * (len(v) - 1))] + 1.0)
    zz = sorted(x for x in z if 8.0 <= x <= 20.0)
    alike = len(zz) >= 4 and any(zz[i + 3] - zz[i] <= 6.0 for i in range(len(zz) - 3))
    inband = band is not None and band[0] - 1.0 <= d <= band[1] + 1.0
    look = None if band is None else max(7.0, min(12.0, band[0] - 1.0))
    trips_e31 = look is None or d < look
    res[(n, "floor (band)" if inband else "floor (zones alike)" if alike else "obstacle")] += 1
    print("  %s %.1f stop at %.1f cm zones %s band %s alike %s -> follow_look_cm pushed %s: the firmware %s" % (
        n, t - rows[0][1], d, z, None if band is None else (round(band[0], 1), round(band[1], 1)), alike,
        look, "still stops" if trips_e31 else "does not stop"))
print("front stops:", dict(res))
