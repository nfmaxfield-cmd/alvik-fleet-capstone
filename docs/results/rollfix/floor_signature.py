"""floor_signature.py: is a front zone's near reading tied to the robot (the floor / its own body) or to the room?
(rollfix, 2026-12-10). Read-only. Run with python -I.

For each calibration (raw.csv of a *-L0 folder) and robot, during the two 720-deg spins (steps 4, 6):
  per front zone, the 2-cm range step under 30 cm holding most readings (its "band", +-1 step), the share of the
  zone's spin readings in it, and in how many of 8 heading sectors (45 deg each, by the IMU yaw) at least
  min_sector_share of the readings fall in the band. A thing in the room stays at one range only over a narrow arc;
  the floor in front of a tilted sensor reads the same range in every direction.
Then, at step 8 standing still after the turn (|w| < 1 deg/s), the live value the firmware computes (look.h Rep at
share 0.9 over frontInPath) with every zone, and with each zone's reading ignored when it lies in its learned band.
Usage: python -I floor_signature.py <calib_look.csv> ... (each next to its raw.csv) [--csv out.csv]
"""
import csv, math, os, sys

Z = ["dL_cm", "dCL_cm", "dC_cm", "dCR_cm", "dR_cm"]
ZD = [22.0, 11.0, 0.0, -11.0, -22.0]
HALF, KCM, NK = 5.25, 2.0, 20
MIN_SECTORS = 6          # chosen (rollfix): a band seen in >= 6 of 8 sectors is the robot's own
MIN_SECTOR_SHARE = 0.2   # chosen: a sector counts if >= 20 % of its readings fall in the band
MIN_SHARE = 0.15         # chosen: and >= 15 % of all the zone's spin readings


def learn(rows):
    out = {}
    for z in Z:
        h = [0] * 15
        for r in rows:
            d = float(r[z])
            if 0 < d < 30:
                h[int(d / KCM)] += 1
        k = max(range(15), key=lambda i: h[i])
        lo, hi = max(0, (k - 1)) * KCM, (k + 2) * KCM
        sec_n, sec_in = [0] * 8, [0] * 8
        for r in rows:
            s = int(((float(r["yaw_deg"]) % 360) // 45)) % 8
            sec_n[s] += 1
            d = float(r[z])
            if lo <= d < hi:
                sec_in[s] += 1
        sectors = sum(1 for n, i in zip(sec_n, sec_in) if n and i / n >= MIN_SECTOR_SHARE)
        share = sum(sec_in) / max(1, len(rows))
        out[z] = dict(lo=lo, hi=hi, share=share, sectors=sectors,
                      floor=sectors >= MIN_SECTORS and share >= MIN_SHARE)
    return out


def in_path(r, band=None):
    best = 0.0
    for z, a in zip(Z, ZD):
        d = float(r[z])
        if d <= 0:
            continue
        if band and band[z]["floor"] and band[z]["lo"] <= d < band[z]["hi"]:
            continue
        lat, fwd = d * math.sin(math.radians(a)), d * math.cos(math.radians(a))
        if abs(lat) <= HALF and (best == 0 or fwd < best):
            best = fwd
    return best


def rep(vals, share):
    h = [0] * NK; nearest = far = 0
    for f in vals:
        if f <= 0:
            continue
        nearest = f if not nearest or f < nearest else nearest
        k = int(f / KCM)
        if k < NK:
            h[k] += 1
        elif not far or f < far:
            far = f
    cum = 0
    for k in range(NK):
        cum += h[k]
        if h[k] and cum >= share * len(vals):
            return max(k * KCM, nearest)
    return far


def main(args):
    out = None
    if "--csv" in args:
        i = args.index("--csv"); out = args[i + 1]; args = args[:i] + args[i + 2:]
    res = []
    for p in args:
        raw = list(csv.DictReader(open(os.path.join(os.path.dirname(p), "raw.csv"))))
        session = p.split("/")[-3]
        for lk in csv.DictReader(open(p)):
            n = lk["robot"]
            rr = [r for r in raw if r["robot"] == n]
            spin = [r for r in rr if r["step"] in ("4", "6")]
            if not spin:
                continue
            band = learn(spin)
            st = [r for r in rr if r["step"] == "8" and abs(float(r["w_dps"])) < 1.0]
            st = st[len(st) // 3:]            # the still second after the turn (the turn's tail settles first)
            live_all = rep([in_path(r) for r in st], 0.9)
            live_mask = rep([in_path(r, band) for r in st], 0.9)
            fz = ["%s %.0f-%.0f cm (%.0f %%, %d/8)" % (z[1:-3], b["lo"], b["hi"], 100 * b["share"], b["sectors"])
                  for z, b in band.items() if b["floor"]]
            fit = lambda v: (v - 10.0) if v > 0 else 99
            print("%s %-6s logged live %5s -> recomputed %5.1f (fit %5.1f); floor bands ignored: %5.1f (fit %5.1f) "
                  "room %s, result %s\n    learned floor: %s" % (
                      session, n, lk["live_cm"], live_all, fit(live_all), live_mask, fit(live_mask), lk["room_cm"],
                      lk["result"], "; ".join(fz) or "none"))
            res.append([session, n, lk["live_cm"], round(live_all, 1), round(live_mask, 1), lk["room_cm"],
                        lk["result"]] + ["%.0f-%.0f|%.2f|%d|%d" % (b["lo"], b["hi"], b["share"], b["sectors"],
                                                                     b["floor"]) for b in band.values()])
    if out:
        with open(out, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["session", "robot", "live_logged", "live_recomputed", "live_floor_ignored", "room_cm",
                        "result"] + ["band_" + z for z in Z])
            w.writerows(res)


if __name__ == "__main__":
    main(sys.argv[1:])
