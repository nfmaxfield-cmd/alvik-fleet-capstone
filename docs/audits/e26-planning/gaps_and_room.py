"""Night run, read only. (1) The gap between one move's end and the robot's next move (moves.csv), summed: the time a
robot waits for the Pi's next decision. (2) During "no curve fits from a stand" stretches (zeros.csv), how far the robot
really was from the board's sides (camera position in motion.csv against the board rectangle) and from the nearest other
robot. (3) Speed asked against speed planned. Usage: gaps_and_room.py RUN T0"""
import csv, sys, bisect, statistics as st, json, math
from collections import defaultdict, Counter
d = sys.argv[1]; T0 = float(sys.argv[2]); TE = T0 + 4 * 3600
rect = json.load(open(d + "/run.json")).get("rect") or [0, 0, 122.24, 121.92]
mv = [r for r in csv.DictReader(open(d + "/moves.csv")) if T0 <= float(r["t"]) <= TE]
per = defaultdict(list)
for r in mv: per[r["robot"]].append(r)
gaps = []; gk = Counter(); gsum = defaultdict(float)
for rob, L in per.items():
    L.sort(key=lambda r: float(r["t"]))
    for a, b in zip(L, L[1:]):
        try: end = float(a["t"]) + float(a["dur_s"] or 0)
        except ValueError: continue
        g = float(b["t"]) - end
        if 0 <= g <= 120:
            gaps.append(g); k = a["kind"].split(":")[0]; gsum[k] += g; gk[k] += 1
gaps.sort()
print("== gap from a move's end to the same robot's next move: n %d, median %.2f s, 90%% %.2f s, sum %.0f robot-s (gaps under 120 s)" % (
    len(gaps), st.median(gaps), gaps[int(.9 * len(gaps))], sum(gaps)))
for k, v in sorted(gsum.items(), key=lambda q: -q[1])[:8]: print("   after %-22s %6.0f s  (%d gaps, mean %.1f s)" % (k, v, gk[k], v / gk[k]))
# speeds planned vs moves: speed column
sp = [float(r["speed"]) for r in mv if r["speed"] and r["style"] == "curve"]
if sp: print("== curve pieces: speed asked median %.1f cm/s (n %d)" % (st.median(sp), len(sp)))
# room during no-curve stretches
mo = defaultdict(list)
for r in csv.DictReader(open(d + "/motion.csv")):
    mo[r["robot"]].append((float(r["t"]), float(r["x"]), float(r["y"])))
ks = {k: [q[0] for q in v] for k, v in mo.items()}
def at(rob, t):
    i = bisect.bisect_right(ks[rob], t) - 1
    return mo[rob][max(0, i)]
z = [r for r in csv.DictReader(open(d + "/zeros.csv")) if T0 <= float(r["t"]) <= TE]
for why in ("no curve fits from a stand", "unexplained"):
    ed, od, w = [], [], []
    for r in z:
        if not r["why"].startswith(why): continue
        t = float(r["t"]); p = at(r["robot"], t)
        e = min(p[1] - rect[0], rect[2] - p[1], p[2] - rect[1], rect[3] - p[2])
        o = min(math.dist(p[1:], at(n, t)[1:]) for n in mo if n != r["robot"])
        ed.append(e); od.append(o); w.append(float(r["dur_s"]))
    tot = sum(w)
    def share(c): return 100 * sum(wi for wi, ci in zip(w, c) if ci) / tot
    print("== %s (%.0f robot-s): weighted by time" % (why, tot))
    for lim in (15, 20, 25, 30):
        print("   real distance to the board's nearest side >= %d cm: %.0f %% of the time" % (lim, share([e >= lim for e in ed])))
    print("   nearest other robot (centres) < 25 cm: %.0f %%; < 40 cm: %.0f %%" % (share([o < 25 for o in od]), share([o < 40 for o in od])))
    print("   median real side distance %.1f cm" % st.median(ed))
