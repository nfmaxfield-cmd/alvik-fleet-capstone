#!/usr/bin/env python3
# Home free roam 10 Dec 2026 (run 20261210-090937-freeroam, e28): the report's smaller checks. Read only.
# usage: python3 -I e28_checks.py RUN_DIR
# v1 2026-12-10: first version.
#   units      library yaw against the integrated gyro rate, per turn (|gz| over 8 deg/s, at least 30 deg); library
#              distance against the integrated speed (v_cms / 10.8), per drive (over 5 cm): which units the steady
#              learner's values are in (it integrates gz and v_cms; the firmware multiplies the library's yaw and pose)
#   escape     firmware tilt-escape condition from the robot's own rows: driving forward (over 0.5 cm/s) with the tail
#              low by more than 4.1 deg (tilt_escape_min_deg; MIRLT_PITCH_SIGN -1: tail low = pitch below its level)
#              (the run folder holds no firmware M lines, so this is the condition, not the line)
#   parked     "moved while parked" events against the robot's own wheels in the 15 s before to 9 s after the Pi's
#              stamp (the Pi stamps at its pass time, up to a pass late); 15 / 9 s are CHOSEN (DOE: no)
#   lifts      all three line sensors over 650 (off the floor)
#   corrected  each CORRECTED position against every robot's camera track (bridge/track.csv) within 8 s
#   L0 roll    Left's calibration look (090937-L0/calib_look.csv) and its front zones after the turn
import csv, sys, os, re, bisect, collections, math, statistics as st
D = sys.argv[1]; T0 = 1796912096.1
rows = collections.defaultdict(list)
f = open(os.path.join(D, "raw.csv"), newline=""); rd = csv.reader(f); h = next(rd); ix = {k: i for i, k in enumerate(h)}
for r in rd:
    try:
        rows[r[0]].append((float(r[1]), float(r[ix["ms"]]), float(r[ix["gz"]]), float(r[ix["yaw_deg"]]),
                           float(r[ix["v_cms"]]) / 10.8, float(r[ix["x_cm"]]), float(r[ix["y_cm"]]),
                           float(r[ix["pitch_deg"]]), min(float(r[ix["lineL"]]), float(r[ix["lineC"]]), float(r[ix["lineR"]]))))
    except (ValueError, IndexError):
        pass
print("== units (library yaw per integrated gyro-rate degree; library path per integrated-speed cm)")
for n in ("Left", "Center", "Right"):
    L = sorted(rows[n]); turns, drives, sg, sd = [], [], None, None
    for p, q in zip(L, L[1:]):
        dt = (q[1] - p[1]) / 1000
        if not 0 < dt < 0.1: sg = sd = None; continue
        if abs(q[2]) > 8:
            sg = sg or [0.0, 0.0]; sg[0] += (q[2] + p[2]) / 2 * dt; sg[1] += (q[3] - p[3] + 180) % 360 - 180
        elif sg is not None:
            if abs(sg[0]) > 30: turns.append(sg[1] / sg[0])
            sg = None
        if abs(q[4]) > 0.5:
            sd = sd or [0.0, 0.0]; sd[0] += abs(q[4] + p[4]) / 2 * dt; sd[1] += math.hypot(q[5] - p[5], q[6] - p[6])
        elif sd is not None:
            if sd[0] > 5: drives.append(sd[1] / sd[0])
            sd = None
    print("  %s: yaw/gyro-rate median %.4f over %d turns; path/speed median %.4f over %d drives" % (
        n, st.median(turns), len(turns), st.median(drives), len(drives)))
print("== tilt-escape condition (forward over 0.5 cm/s, tail low over 4.1 deg)")
for n in ("Left", "Center", "Right"):
    L = sorted(rows[n]); lv = sorted(x[7] for x in L[:200])[100]
    hits = [x[0] - T0 for x in L if x[4] > 0.5 and -(x[7] - lv) > 4.1]
    print("  %s: level pitch %.1f, most tail-low %.1f deg, rows meeting the condition %d" % (
        n, lv, max(-(x[7] - lv) for x in L), len(hits)))
print("== lifts (all three line sensors over 650)")
for n in ("Left", "Center", "Right"):
    eps = []
    for x in sorted(rows[n]):
        if x[8] > 650:
            t = x[0] - T0
            if eps and t - eps[-1][1] < 2: eps[-1][1] = t
            else: eps.append([t, t])
    print("  %s: %d stretches %s" % (n, len(eps), [(round(a, 1), round(b - a, 1)) for a, b in eps]))
print("== moved while parked")
mv = {n: sorted((x[0], abs(x[4]) > 0.5) for x in rows[n]) for n in rows}
res = collections.Counter(); dd = []
for e in csv.DictReader(open(os.path.join(D, "events.csv"))):
    if e["kind"] != "moved while parked": continue
    t = float(e["t"]); L = mv[e["robot"]]; i = bisect.bisect_left(L, (t - 15,)); j = bisect.bisect_right(L, (t + 9, True))
    res[(e["robot"], any(q[1] for q in L[i:j]))] += 1
    m = re.search(r"move ([0-9.]+) cm", e["text"])
    if m: dd.append(float(m.group(1)))
print("  (robot, wheels moved within -15..+9 s):", dict(res), "; distance median %.1f cm, %d of %d under 5 cm" % (
    st.median(dd), sum(1 for x in dd if x < 5), len(dd)))
print("== CORRECTED against the camera tracks")
tr = collections.defaultdict(list)
for r in csv.DictReader(open(os.path.join(D, "bridge/track.csv"))):
    if r["status"] == "seen": tr[r["robot"]].append((float(r["t"]), float(r["x"]), float(r["y"])))
def at(n, t):
    L = tr[n]; i = bisect.bisect_left(L, (t,)); c = L[max(0, i - 3):i + 3]
    return min(c, key=lambda q: abs(q[0] - t)) if c else None
tot = 0; odd = []
for e in csv.DictReader(open(os.path.join(D, "events.csv"))):
    if e["kind"] != "CORRECTED": continue
    m = re.search(r"standing at ([0-9.-]+), ([0-9.-]+)", e["text"])
    if not m: continue
    x, y, t = float(m.group(1)), float(m.group(2)), float(e["t"]); tot += 1
    ds = {n: math.dist((x, y), at(n, t)[1:]) for n in tr if at(n, t) and abs(at(n, t)[0] - t) < 8}
    own = ds.get(e["robot"], 99); oth = min([v for k, v in ds.items() if k != e["robot"]] or [99])
    if oth < own: odd.append((e["robot"], round(t - T0), round(own, 1), round(oth, 1)))
print("  %d corrections; nearer another robot's track than its own: %d %s" % (tot, len(odd), odd))
print("== L0: Left's calibration look")
for r in csv.DictReader(open(os.path.join(D, "090937-L0/calib_look.csv"))):
    print("  %s: room by camera %s cm, live front check %s cm, roll %s cm: %s (%s)" % (
        r["robot"], r["room_cm"], r["live_cm"], r["roll_cm"], r["result"], r["reason"]))
z = []
for r in csv.DictReader(open(os.path.join(D, "090937-L0/raw.csv"))):
    if r["robot"] == "Left" and 1796911913.5 < float(r["t_recv"]) < 1796911915.0:
        z.append(float(r["dC_cm"]))
print("  Left's middle front zone in the 1.5 s after its turn: %d frames, %d under 20 cm (median %.1f), %d over 50 cm" % (
    len(z), sum(1 for v in z if v < 20), st.median([v for v in z if v < 20]), sum(1 for v in z if v > 50)))
