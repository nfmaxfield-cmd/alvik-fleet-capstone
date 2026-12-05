#!/usr/bin/env python3
# v2 2026-12-05: run time 0 as the third argument (night run: 1796429885.25).
# Falls and hangs over the whole run, from each robot's own record (raw.csv): every stretch where its pitch or roll
# was more than LIM deg from its level for 0.3 s or more. usage: python3 -I tilt_episodes.py RUN_DIR [LIM]
import csv, sys, collections
D = sys.argv[1]; LIM = float(sys.argv[2]) if len(sys.argv) > 2 else 4.0
T0 = float(sys.argv[3]) if len(sys.argv) > 3 else 1796382446.53
lvl = {}; cur = {}; eps = collections.defaultdict(list); buf = collections.defaultdict(list)
with open(D + "/raw.csv", newline="") as f:
    rd = csv.reader(f); h = next(rd); ix = {k: i for i, k in enumerate(h)}
    for r in rd:
        try:
            n = r[0]; t = float(r[1]) - T0; p = float(r[ix["pitch_deg"]]); ro = float(r[ix["roll_deg"]])
            db = float(r[ix["dbot_cm"]]); ln = max(float(r[ix["lineL"]]), float(r[ix["lineC"]]), float(r[ix["lineR"]]))
        except (ValueError, IndexError):
            continue
        if n not in lvl:
            buf[n].append((p, ro))
            if len(buf[n]) >= 200:
                ps = sorted(q[0] for q in buf[n]); rs = sorted(q[1] for q in buf[n]); lvl[n] = (ps[100], rs[100])
            continue
        dev = max(abs(p - lvl[n][0]), abs(ro - lvl[n][1]))
        c = cur.get(n)
        if dev > LIM:
            if c is None:
                cur[n] = dict(t0=t, t1=t, mx=dev, p=p, r=ro, db=db, ln=ln)
            else:
                c["t1"] = t
                if dev > c["mx"]: c["mx"] = dev; c["p"] = p; c["r"] = ro
                c["db"] = max(c["db"], db); c["ln"] = max(c["ln"], ln)
        elif c is not None and t - c["t1"] > 1.0:
            if c["t1"] - c["t0"] >= 0.3: eps[n].append(c)
            cur[n] = None
for n, c in cur.items():
    if c is not None and c["t1"] - c["t0"] >= 0.3: eps[n].append(c)
for n in ("Left", "Center", "Right"):
    print(n, "level pitch %.1f roll %.1f;" % lvl[n], len(eps[n]), "stretches over %.1f deg" % LIM)
    for c in eps[n]:
        print("   run time %7.1f-%7.1f s (%.1f s): most %.1f deg (pitch %.1f, roll %.1f); bottom range up to %.0f cm, line sensors up to %.0f"
              % (c["t0"], c["t1"], c["t1"] - c["t0"], c["mx"], c["p"], c["r"], c["db"], c["ln"]))
