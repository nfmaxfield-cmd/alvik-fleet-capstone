#!/usr/bin/env python3
# (copied unchanged from docs/results/home-2026-12-11-e31b on 2026-12-11 and run on 20261211-124014-freeroam, Right alone)
# Home free roam 11 Dec 2026 08:31 (e31b): was Left's "WHEEL FAILED (left)" real? Read only.
# usage: python3 -I wheel_stall.py RUN_DIR [PARKED_X PARKED_Y]
# v1 2026-12-11: first version. For each roaming robot and wheel: stretches of 3 s or more (CHOSEN to skip planned pivots,
#   which last under 2 s here; DOE: no) in which that wheel's encoder (raw.csv wl_deg / wr_deg) moved under 1 deg while
#   the other wheel turned 90 deg or more. For each: the other wheel's travel, the gyro's turn (gz integrated, deg) against
#   the turn a pivot on the frozen wheel would give (other wheel's travel x pi x 3.4 cm wheel / 9.6 cm track, both CHOSEN
#   from the Alvik drawing), the camera's travel of the robot's middle (camera_track.csv) against a pivot's chord, and the
#   distance from the robot's middle to the parked robot (its camera spot, given on the command line).
import sys, csv, math, bisect, collections
D = sys.argv[1]
PK = (float(sys.argv[2]), float(sys.argv[3])) if len(sys.argv) > 3 else None
WD, TRACK = 3.4, 9.6
mo = list(csv.DictReader(open(D + "/motion.csv")))
t0 = min(float(r["t"]) for r in mo)
roam = sorted({r["robot"] for r in mo})
raw = collections.defaultdict(list)
with open(D + "/raw.csv") as f:
    rr = csv.reader(f)
    ix = {k: i for i, k in enumerate(next(rr))}
    for r in rr:
        try:
            raw[r[0]].append((float(r[1]), float(r[ix["wl_deg"]]), float(r[ix["wr_deg"]]), float(r[ix["gz"]]), int(r[ix["step"]])))
        except (ValueError, IndexError):
            pass
cam = collections.defaultdict(list)
for r in csv.DictReader(open(D + "/camera_track.csv")):
    if r["cam"] == "overhead":
        cam[r["robot"]].append((float(r["t"]), float(r["x_cm"]), float(r["y_cm"])))
clk = -float(next(csv.DictReader(open(D + "/camera.csv")))["clock_applied_s"])


def cam_at(n, t):
    ts = [z[0] + clk + 0.6 for z in cam[n]]     # overhead read with the one clock + 0.6 s (clock_phases.py)
    i = bisect.bisect_left(ts, t)
    i = min(max(i, 0), len(ts) - 1)
    return cam[n][i][1:]


print("robot | frozen wheel | run s | s | steps | other wheel deg | gyro turn deg | pivot turn deg | camera moved cm | pivot chord cm | to parked cm")
for n in roam:
    v = sorted(raw[n])
    for a_i, b_i, lab in ((1, 2, "left"), (2, 1, "right")):
        s = None
        segs = []
        for p, q in zip(v, v[1:]):
            if abs(q[a_i] - p[a_i]) < 0.5:
                s = s or [p, q]
                s[1] = q
            else:
                if s:
                    segs.append(s)
                s = None
        if s:
            segs.append(s)
        for p, q in segs:
            dur = q[0] - p[0]
            other = abs(q[b_i] - p[b_i])
            if dur < 3 or other < 90:
                continue
            rows = [z for z in v if p[0] <= z[0] <= q[0]]
            gyro = sum(abs(b[3]) * (b[0] - a[0]) for a, b in zip(rows, rows[1:]) if b[0] - a[0] < 0.5)
            piv = other / 360 * math.pi * WD / TRACK * 360 / (2 * math.pi) * 2 * math.pi / math.pi  # deg of body turn
            piv = (other / 360 * math.pi * WD) / TRACK * 180 / math.pi
            c0, c1 = cam_at(n, p[0]), cam_at(n, q[0])
            moved = math.dist(c0, c1)
            chord = 2 * (TRACK / 2) * math.sin(math.radians(min(piv, 360)) / 2)
            steps = sorted({z[4] for z in rows if z[4]})
            pk = round(min(math.dist(cam_at(n, z[0]), PK) for z in rows[::20]), 1) if PK else ""
            print("%s | %s | %.1f | %.1f | %d | %.0f | %.0f | %.0f | %.1f | %.1f | %s" % (n, lab, p[0] - t0, dur, len(steps), other, gyro, piv, moved, chord, pk))
