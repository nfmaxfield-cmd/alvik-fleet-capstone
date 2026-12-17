"""Start discovery's board rescale on table8 (244 cm): synthetic proof drives, some robots' own reports cut short
(own legs and own turn x SHORT, as on 14 Dec: 18 % short, gyro 72.7 vs 89.9). Camera exact (0.5 cm noise)."""
import sys, math, random
sys.path.insert(0, "/home/claude/work/e31repo/tools/fleet")
import start_discovery as D
B = (0.0, 0.0, 244.0, 244.0)
def drive(x, y, h, short, rng):
    # three stands: start, after T45+12 cm, after T90+12 cm; own reports scaled about the start by `short`
    pts = [(x, y, h)]
    h1 = h + 45; x1, y1 = x + 12 * math.cos(math.radians(h1)), y + 12 * math.sin(math.radians(h1))
    h2 = h1 + 90; x2, y2 = x1 + 12 * math.cos(math.radians(h2)), y1 + 12 * math.sin(math.radians(h2))
    true = [(x, y, h), (x1, y1, h1), (x2, y2, h2)]
    # own: legs short by `short`, the second turn short too (the gyro's 72.7 vs 89.9)
    oh1 = h + 45 * short; ox1, oy1 = x + 12 * short * math.cos(math.radians(oh1)), y + 12 * short * math.sin(math.radians(oh1))
    oh2 = oh1 + 90 * short; ox2, oy2 = ox1 + 12 * short * math.cos(math.radians(oh2)), oy1 + 12 * short * math.sin(math.radians(oh2))
    own = [(x, y, h), (ox1, oy1, oh1), (ox2, oy2, oh2)]
    d = dict(own=[], cam=[], marks=[], failed=None, last_id=7, at_edge=None)
    t = 0.0
    for k in range(3):
        d["marks"].append(dict(phase=k, t0=t, t1=t + 1.5))
        for i in range(30):
            tt = t + 0.05 * i
            d["own"].append((tt, own[k][0], own[k][1], own[k][2], ""))
            d["cam"].append((tt, true[k][0] + rng.gauss(0, .5), true[k][1] + rng.gauss(0, .5), None, "camera"))
        t += 6.0
    return d
def case(n_rob, n_short, short=1/1.18, seed=0):
    rng = random.Random(seed)
    starts = [(60 + 60 * (i % 3), 60 + 120 * (i // 3), rng.uniform(-180, 180)) for i in range(n_rob)]
    data = {"R%d" % i: drive(*starts[i], short if i < n_short else rng.uniform(0.98, 1.02), rng) for i in range(n_rob)}
    r = D.analyse(data, B)
    gy = [f["gyro"] for f in r["fits"].values() if f.get("gyro")]
    return r["scale"], r.get("k_used"), r["board_found"], gy
print("robots short_reports -> scale k_used board_found gyro_fits")
for n_rob, n_short in ((1, 1), (2, 1), (2, 2), (3, 1), (3, 2), (6, 1), (6, 2), (6, 3), (6, 4), (6, 6)):
    k, ku, bf, gy = case(n_rob, n_short)
    print(f"{n_rob} robots, {n_short} short: scale {k:.3f} used {ku:.3f} board {bf[2]:.1f} x {bf[3]:.1f}  gyro fits {[round(g,2) for g in gy]}")
