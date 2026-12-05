"""Night run: robot-seconds at speed zero by the run's own reason (zeros.csv), and for the "unexplained" ones what the
robot itself reported (follow.csv state, queue length, quiet_ms) and what the run had under way (moves.csv). Read only.
Usage: stoppage.py RUN T0 [HOURS]"""
import csv, sys, bisect, statistics as st, json
from collections import defaultdict, Counter
d = sys.argv[1]; T0 = float(sys.argv[2]); TE = T0 + 3600 * float(sys.argv[3] if len(sys.argv) > 3 else 4)
z = [r for r in csv.DictReader(open(d + "/zeros.csv")) if T0 <= float(r["t"]) <= TE]
by = defaultdict(float); n = Counter()
for r in z:
    by[r["why"].split(":")[0]] += float(r["dur_s"]); n[r["why"].split(":")[0]] += 1
print("== speed-zero robot-seconds by reason (zeros.csv)")
for k, v in sorted(by.items(), key=lambda q: -q[1])[:25]:
    print("  %-60s %8.0f s  %5d stretches" % (k[:60], v, n[k]))
print("  total %.0f" % sum(by.values()))
fo = defaultdict(list)
for r in csv.DictReader(open(d + "/follow.csv")):
    try: fo[r["robot"]].append((float(r["t_recv"]), r["state"], int(r["queued"] or 0), float(r["quiet_ms"] or 0)))
    except ValueError: pass
keys = {k: [q[0] for q in v] for k, v in fo.items()}
res = defaultdict(lambda: Counter()); qms = defaultdict(list)
for r in z:
    why = r["why"].split(":")[0]
    if why not in ("unexplained", "no curve fits from a stand"): continue
    rob = r["robot"]; t0 = float(r["t"]); t1 = t0 + float(r["dur_s"])
    i0 = bisect.bisect_left(keys[rob], t0); i1 = bisect.bisect_right(keys[rob], t1)
    rows = fo[rob][i0:i1]
    if not rows: res[why]["(no FOLLOW rows)"] += float(r["dur_s"]); continue
    dt = float(r["dur_s"]) / len(rows)
    for q in rows:
        res[why][q[1] + (" +queued" if q[2] else "")] += dt
        qms[why].append(q[3])
for why in res:
    tot = sum(res[why].values())
    print("== %s: the robot's own state during it (FOLLOW rows, robot-s)" % why)
    for k, v in res[why].most_common(8): print("  %-20s %7.0f s  %4.1f %%" % (k, v, 100 * v / tot))
    xs = sorted(qms[why]); print("  robot's quiet_ms (time since it last heard the Pi): median %.0f, 90%% %.0f" % (st.median(xs), xs[int(.9 * len(xs))]))
