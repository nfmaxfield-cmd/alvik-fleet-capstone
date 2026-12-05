import csv,sys,statistics as st
d=sys.argv[1]
def rd(f): return list(csv.DictReader(open(d+"/"+f)))
def fl(x):
    try: return float(x)
    except: return None
T0=1796429885.25
pm=[r for r in rd("pi_monitor.csv") if float(r["t"])>=T0]
for k in ("loop_work_ms_p50","loop_work_ms_p95","loop_work_ms_max","loop_period_ms","det_ms_p50","det_share_pct","det_calls"):
    xs=sorted(fl(r[k]) for r in pm if fl(r[k]) is not None)
    if xs: print(k,"n",len(xs),"med",st.median(xs),"p90",xs[int(.9*len(xs))],"p95",xs[int(.95*len(xs))])
cpu=[r for r in rd("cpu.csv") if float(r["t"])>=T0]
for k in ("freeroam_cpu","bridge_cpu","recorder_cpu","load1","freeroam_cores","bridge_cores"):
    xs=[fl(r[k]) for r in cpu if fl(r[k]) is not None]
    if xs: xs.sort(); print(k,"med",st.median(xs),"p90",xs[int(.9*len(xs))])
from collections import Counter
print(Counter(r["freeroam_cores"] for r in cpu).most_common(4))
print(Counter(r["bridge_cores"] for r in cpu).most_common(4))
