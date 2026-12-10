#!/usr/bin/env python3
# Home free roam, night of 4 Dec 2026: how far a robot's own wheels and gyro carry it before its dead-reckoned position
# is off by more than half a body, measured against the camera bridge. For the e26 tracking audit.
# usage: python3 -I blind_reckoning.py RUN_DIR OUT.png [T0] [EXCLUDE robot:a-b,...]
# (5 Dec: python3 -I blind_reckoning.py RUN out.png 1796488964.67 Right:720-1190)
# v1 2026-12-05: first version.
# v2 2026-12-05 (copied to docs/results/home-2026-12-05-e26/ from docs/results/home-2026-12-04-night/): for the 5 Dec e26
#   run; robots not in the run are skipped; the chart draws the 4 Dec night's all-robot 99 % mark (night report,
#   Appendix A) as a grey reference line; title and source line name this run. The method and chosen numbers are
#   unchanged (WHEEL_CM_PER_DEG is still the night's measured value).
# v3 2026-12-05 (copied to docs/results/home-2026-12-05-4h/): for the 4-hour run 20261210-090937-freeroam; title and
#   source line name that run and its left-out hangs; the method and chosen numbers are unchanged.
#   (python3 -I blind_reckoning.py RUN out.png 1796496835.67 Center:460-6260,Right:5150-6260,Right:7140-14500)
# v4 2026-12-10 (copied to docs/results/home-2026-12-10-e28/): for the e28 run 20261210-090937-freeroam; title and source
#   line name that run and its left-out hang (Right 2550-3770 s); method and chosen numbers unchanged.
#   (python3 -I blind_reckoning.py RUN out.png 1796912096.1 Right:2550-3770)
#
# Method ("virtual dropouts"; the run itself had too few real ones, see lost.csv):
#  1. Pure dead reckoning from raw.csv: distance from the mean wheel angle change x WHEEL_CM_PER_DEG (0.02976, measured
#     in this run: wheel-angle path against the robot's own x, y path over fix-free stretches), heading from the gyro
#     yaw (yaw_deg, unwrapped). The robot's own x, y, th are NOT used: old firmware fuses camera fixes into them.
#  2. Every STEP_S seconds a start time t0 where the camera bridge has the robot (status seen). The rotation from the
#     odometry frame to the board is fitted on the stretch BEFORE t0 in which the wheels drove at least BASE_CM, from
#     the camera's and the odometry's net displacement over it (both at least 0.6 x BASE_CM), and kept only if the
#     aligned paths stay within FIT_CM of each other along that stretch.
#  3. From t0 on, the position is carried by odometry alone and compared with every later camera sighting until the
#     wheels have driven MAX_CM or MAX_S passed. Error = distance between the two; "driven" = wheel path length.
# Each start is one virtual dropout; nearby starts overlap, so samples are not independent.
# Camera noise is in every error (floor: the 0-2 cm bin). The alignment's own error grows the error with distance, so
# these numbers are an UPPER bound on what a robot whose heading the camera knows well would see.
# Chosen numbers (DOE: no; they shape the measurement, not the robots): STEP_S 5, BASE_CM 20, FIT_CM 4, MAX_CM 80, MAX_S 240.
import csv, sys, math, bisect, collections
D, OUT = sys.argv[1], sys.argv[2]
T0 = float(sys.argv[3]) if len(sys.argv) > 3 else 1796429885.25
EXC = collections.defaultdict(list)
if len(sys.argv) > 4:
    for part in sys.argv[4].split(","):
        n, ab = part.split(":"); a, b = ab.split("-"); EXC[n].append((float(a), float(b)))
WHEEL_CM_PER_DEG = 0.02976
STEP_S, BASE_CM, FIT_CM, MAX_CM, MAX_S = 5.0, 20.0, 4.0, 80.0, 240.0
NAMES = ["Left", "Center", "Right"]

odo = collections.defaultdict(list)          # t, X, Y, path, yaw
last = {}
with open(D + "/raw.csv", newline="") as f:
    rd = csv.reader(f); h = next(rd); ix = {k: i for i, k in enumerate(h)}
    for r in rd:
        try:
            n = r[0]; t = float(r[1]); wl = float(r[ix["wl_deg"]]); wr = float(r[ix["wr_deg"]]); yw = float(r[ix["yaw_deg"]])
        except (ValueError, IndexError):
            continue
        L = last.get(n)
        if L is None:
            last[n] = [t, wl, wr, yw, 0.0, 0.0, 0.0, 0.0, yw]; odo[n].append((t, 0.0, 0.0, 0.0, yw)); continue
        if t - L[0] < 0.1: continue
        dy = (yw - L[3] + 180) % 360 - 180; yaw = L[8] + dy
        ds = WHEEL_CM_PER_DEG * ((wl - L[1]) + (wr - L[2])) / 2
        if abs(ds) > 30: ds = 0.0                     # a wheel counter reset (robot restart)
        hm = math.radians(L[8] + dy / 2)
        X = L[4] + ds * math.cos(hm); Y = L[5] + ds * math.sin(hm); P = L[6] + abs(ds)
        last[n] = [t, wl, wr, yw, X, Y, P, 0.0, yaw]; odo[n].append((t, X, Y, P, yaw))
cam = collections.defaultdict(list)
with open(D + "/bridge/track.csv", newline="") as f:
    for r in csv.DictReader(f):
        if r["status"] != "seen": continue
        try: cam[r["robot"]].append((float(r["t"]), float(r["x"]), float(r["y"])))
        except ValueError: pass

def at(l, ts, t):
    i = bisect.bisect_left(ts, t)
    if i <= 0 or i >= len(l): return None
    a, b = l[i - 1], l[i]
    if b[0] - a[0] > 1.0: return None
    w = (t - a[0]) / (b[0] - a[0]); return tuple(a[k] + w * (b[k] - a[k]) for k in range(1, len(a)))
BINS = [0, 2, 5, 10, 15, 20, 30, 40, 60, 80]
samples = collections.defaultdict(list)       # (robot) -> (s, err, turned)
starts = collections.Counter()
for n in NAMES:
    O = odo[n]; ot = [o[0] for o in O]; C = cam[n]; ct = [c[0] for c in C]
    if not C: continue
    t = C[0][0] + 60
    while t < C[-1][0]:
        t += STEP_S
        if any(a <= t - T0 <= b for a, b in EXC[n]): continue
        o0 = at(O, ot, t); i0 = bisect.bisect_left(ct, t)
        if o0 is None or i0 >= len(C) or abs(C[i0][0] - t) > 0.3: continue
        c0 = C[i0]
        # the alignment stretch before t0
        j = bisect.bisect_left(ot, t) - 1
        while j > 0 and o0[2] - O[j][3] < BASE_CM and t - O[j][0] < 90: j -= 1
        if o0[2] - O[j][3] < BASE_CM: continue
        tb = O[j][0]; ib = bisect.bisect_left(ct, tb)
        if ib >= len(C) or abs(C[ib][0] - tb) > 0.5: continue
        if any(a <= tb - T0 <= b for a, b in EXC[n]): continue
        cdx, cdy = c0[1] - C[ib][1], c0[2] - C[ib][2]; odx, ody = o0[0] - O[j][1], o0[1] - O[j][2]
        if math.hypot(cdx, cdy) < 0.6 * BASE_CM or math.hypot(odx, ody) < 0.6 * BASE_CM: continue
        phi = math.atan2(cdy, cdx) - math.atan2(ody, odx); cp, sp = math.cos(phi), math.sin(phi)
        def pred(o):
            dx, dy = o[0] - o0[0], o[1] - o0[1]; return c0[1] + cp * dx - sp * dy, c0[2] + sp * dx + cp * dy
        ok = True
        for c in C[ib:i0:5]:
            o = at(O, ot, c[0])
            if o is None: continue
            px, py = pred(o)
            if math.hypot(px - c[1], py - c[2]) > FIT_CM: ok = False; break
        if not ok: continue
        starts[n] += 1
        for c in C[i0 + 1:]:
            if c[0] - t > MAX_S: break
            if any(a <= c[0] - T0 <= b for a, b in EXC[n]): break
            o = at(O, ot, c[0])
            if o is None: continue
            s = o[2] - o0[2]
            if s > MAX_CM: break
            px, py = pred(o)
            samples[n].append((s, math.hypot(px - c[1], py - c[2]), abs(o[3] - o0[3])))
def q(xs, p):
    xs = sorted(xs); return xs[min(len(xs) - 1, int(p * len(xs)))] if xs else float("nan")
print("starts (virtual dropouts):", dict(starts))
allS = [x for n in NAMES for x in samples[n]]
print("| wheels drove blind | samples | median error | 90 % | 99 % | share over 4.75 cm (half a body) |")
print("|---|---|---|---|---|---|")
rows = []
for a, b in zip(BINS, BINS[1:]):
    e = [x[1] for x in allS if a <= x[0] < b]
    if not e: continue
    rows.append((a, b, len(e), q(e, .5), q(e, .9), q(e, .99), 100 * sum(x > 4.75 for x in e) / len(e)))
    print("| %d-%d cm | %d | %.1f cm | %.1f cm | %.1f cm | %.0f %% |" % rows[-1])
for n in NAMES:
    for a, b in ((0, 2), (10, 15), (20, 30), (40, 60)):
        e = [x[1] for x in samples[n] if a <= x[0] < b]
        if e: print("  %s %d-%d cm: n %d, median %.1f, 99%% %.1f" % (n, a, b, len(e), q(e, .5), q(e, .99)))
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
fig, ax = plt.subplots(figsize=(9, 4.2))
COL = {"Left": "#257de0", "Center": "#f47230", "Right": "#00b894"}
NIGHT99 = [(1, 3.9), (3.5, 4.8), (7.5, 5.8), (12.5, 6.0), (17.5, 7.0), (25, 8.8), (35, 10.7), (50, 11.4), (70, 12.4)]
ax.plot([a for a, b in NIGHT99], [b for a, b in NIGHT99], color="#9a9a9a", lw=1.6, ls="--", label="4 Dec night, all robots: 99 % mark")
for n in [k for k in NAMES if samples[k]]:
    mids, med, p99 = [], [], []
    for a, b in zip(BINS, BINS[1:]):
        e = [x[1] for x in samples[n] if a <= x[0] < b]
        if len(e) >= 20: mids.append((a + b) / 2); med.append(q(e, .5)); p99.append(q(e, .99))
    ax.plot(mids, med, color=COL[n], lw=2, marker="o", ms=4, label=n + ": median")
    ax.plot(mids, p99, color=COL[n], lw=1.2, ls="--", label=n + ": 99 % mark")
ax.axhline(4.75, color="#191919", ls=":", lw=1, label="half a body (4.75 cm): the e26 target")
ax.set_xlabel("distance the wheels drove since the camera's last position (cm)", fontsize=8.5, color="#666666")
ax.set_ylabel("dead-reckoning error against the camera (cm)", fontsize=8.5, color="#666666")
ax.set_title("Dead reckoning on wheels and gyro alone, against the camera, home roam 10 Dec 2026 (e28, 63 min)", fontsize=9.5, color="#191919")
ax.grid(color="#e6e6e6", lw=0.6); ax.tick_params(labelsize=8, colors="#666666"); [sp.set_visible(False) for sp in ax.spines.values()]
ax.legend(fontsize=7.2, ncol=2, frameon=False, loc="upper left")
fig.text(0.01, 0.01, "Measured: raw.csv (wheel angles, gyro yaw) and bridge/track.csv (camera), run 20261210-090937-freeroam; %d virtual dropouts,\n"
         "Right's hang left out. Grey: the 4 Dec night report, Appendix A. Method: blind_reckoning.py v4." % sum(starts.values()), fontsize=6.8, color="#666666")
fig.subplots_adjust(left=0.08, right=0.98, top=0.9, bottom=0.2); fig.savefig(OUT, dpi=90)
