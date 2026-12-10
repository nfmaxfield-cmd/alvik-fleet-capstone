"""calib_zones.py: what the front ToF zones read during each calibration (rollfix, 2026-12-10).

Read-only. For every <run>/<hhmmss>-L0/raw.csv given, per robot and calibration step:
 - each zone's readings (dL, dCL, dC, dCR, dR, dtop, dbot), as quantiles;
 - during the spins (steps 4, 6): how much of each zone's near (< 20 cm) readings stay put while the robot
   turns 720 deg (a reading tied to the robot, not to the room, does not change with heading);
 - at step 8 (standing after the turn, the 'live' check): the firmware's frontInPath() per row and the live value
   with the camera share 0.9 (look.h Rep.value), and which zone supplied the nearest in-path reading.
Usage: python -I calib_zones.py <raw.csv> [...]  (prints a table; --csv out.csv writes per-row step 8 data)
"""
import csv, math, sys, statistics as st

Z = ["dL_cm", "dCL_cm", "dC_cm", "dCR_cm", "dR_cm"]
ZD = [22.0, 11.0, 0.0, -11.0, -22.0]
HALF = 5.25


def q(v, p):
    v = sorted(v)
    return v[min(len(v) - 1, int(p * len(v)))] if v else float("nan")


def in_path(row):
    best, zone = 0.0, ""
    for z, a in zip(Z, ZD):
        d = float(row[z])
        if d <= 0:
            continue
        lat, fwd = d * math.sin(math.radians(a)), d * math.cos(math.radians(a))
        if abs(lat) <= HALF and (best == 0 or fwd < best):
            best, zone = fwd, z
    return best, zone


def rep_value(vals, share, kcm=2.0, nk=20):
    n = len(vals); h = [0] * nk; nearest = 0; far = 0
    for f in vals:
        if f <= 0:
            continue
        nearest = f if nearest == 0 or f < nearest else nearest
        k = int(f / kcm)
        if k < nk:
            h[k] += 1
        elif far == 0 or f < far:
            far = f
    cum = 0
    for k in range(nk):
        cum += h[k]
        if h[k] > 0 and cum >= share * n:
            return max(k * kcm, nearest)
    return far


def main(paths):
    out = None
    if "--csv" in paths:
        i = paths.index("--csv"); out = paths[i + 1]; paths = paths[:i] + paths[i + 2:]
    rows8 = []
    for p in paths:
        rows = list(csv.DictReader(open(p)))
        for robot in sorted({r["robot"] for r in rows}):
            rr = [r for r in rows if r["robot"] == robot]
            print(f"\n=== {p.split('/')[-3]} {robot}")
            for step in ("1", "3", "4", "6", "8", "9"):
                s = [r for r in rr if r["step"] == step]
                if not s:
                    continue
                line = f" step {step:>2} n={len(s):4d} "
                for z in Z + ["dtop_cm", "dbot_cm"]:
                    v = [float(r[z]) for r in s if float(r[z]) > 0]
                    line += f"{z[1:-3]:>4}:{q(v, .1):5.1f}/{q(v, .5):5.1f} "
                print(line)
                if step in ("4", "6"):
                    th = [float(r["yaw_deg"]) for r in s]
                    span = sum(abs(((b - a + 180) % 360) - 180) for a, b in zip(th, th[1:]))
                    near = {z: [float(r[z]) for r in s if 0 < float(r[z]) < 20] for z in Z}
                    print(f"   spin {span:.0f} deg; share of readings < 20 cm (median of those): " +
                          " ".join(f"{z[1:-3]} {len(near[z]) / len(s):.0%}({q(near[z], .5):.1f})" for z in Z))
                if step == "8":
                    ip = [in_path(r) for r in s]
                    vals = [b for b, _ in ip]
                    zones = {}
                    for b, z in ip:
                        if b > 0:
                            zones[z] = zones.get(z, 0) + 1
                    print(f"   live: frontInPath median {q([v for v in vals if v > 0], .5):.1f}, "
                          f"Rep(0.9) {rep_value(vals, .9):.1f}, Rep(0.5) {rep_value(vals, .5):.1f}; "
                          f"nearest in-path zone counts {zones}")
                    for r, (b, z) in zip(s, ip):
                        rows8.append([p.split('/')[-3], robot, r["ms"], b, z] + [r[k] for k in Z + ["dtop_cm", "dbot_cm"]])
    if out:
        with open(out, "w", newline="") as f:
            w = csv.writer(f); w.writerow(["run", "robot", "ms", "in_path", "zone"] + Z + ["dtop_cm", "dbot_cm"]); w.writerows(rows8)


if __name__ == "__main__":
    main(sys.argv[1:])
