"""Night run: the loop's pass time (pi_monitor) against what the robots were doing (motion.csv). Read only."""
import csv, sys, bisect, statistics as st
d = sys.argv[1]; T0 = float(sys.argv[2]); TE = T0 + 4 * 3600
pm = [(float(r["t"]), float(r["loop_work_ms_p95"]) / 1000) for r in csv.DictReader(open(d + "/pi_monitor.csv"))
      if r["loop_work_ms_p95"] and T0 <= float(r["t"]) <= TE]
mo = {}
for r in csv.DictReader(open(d + "/motion.csv")):
    mo.setdefault(r["robot"], []).append((float(r["t"]), r))
for k in mo: mo[k].sort(key=lambda q: q[0])
def at(n, t):
    L = mo[n]; i = bisect.bisect_right([q[0] for q in L], t) - 1
    return L[i][1] if i >= 0 else None
keys = {n: [q[0] for q in mo[n]] for n in mo}
def at2(n, t):
    i = bisect.bisect_right(keys[n], t) - 1
    return mo[n][i][1] if i >= 0 else None
by_idle, by_lost, by_mov = {}, {}, {}
for t, p in pm:
    rs = [at2(n, t) for n in mo]
    rs = [r for r in rs if r]
    idle = sum(r["mode"] == "idle" for r in rs)
    lost = sum(r["lost"] == "1" for r in rs)
    mov = sum(r["translating"] == "1" for r in rs)
    by_idle.setdefault(idle, []).append(p); by_lost.setdefault(lost, []).append(p); by_mov.setdefault(mov, []).append(p)
for name, b in (("robots idle (standing between moves)", by_idle), ("robots lost", by_lost), ("robots translating", by_mov)):
    print(name)
    for k in sorted(b):
        xs = sorted(b[k]); print("  %d: n %5d  pass median %.2f s  90%% %.2f s" % (k, len(xs), st.median(xs), xs[int(.9 * len(xs))]))
