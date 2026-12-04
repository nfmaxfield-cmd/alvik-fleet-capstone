# Calibration look: what each front-sensor zone read during the two spins (steps 4 and 6) of the 4 Dec start.
# usage: python3 -I calib_tof.py RUN_DIR
import csv,sys,statistics,collections
D=sys.argv[1]
rows=list(csv.DictReader(open(D+"/060211-L0/raw.csv",newline="")))
Z=["dL_cm","dCL_cm","dC_cm","dCR_cm","dR_cm","dtop_cm"]
for n in ["Left","Right","Center"]:
    rr=[r for r in rows if r["robot"]==n and r["step"] in ("4","6")]
    print(n,"spin rows",len(rr))
    for z in Z:
        v=sorted(float(r[z]) for r in rr)
        lt20=sum(1 for x in v if 0<x<20)
        print("  %-8s min %.1f p5 %.1f med %.1f  share under 20 cm %.1f %%  zero/none %d"%(z,min(v),v[len(v)//20],statistics.median(v),100*lt20/len(v),sum(1 for x in v if x<=0)))
    # by heading bin 45 deg: min of each zone
    b=collections.defaultdict(lambda: collections.defaultdict(list))
    for r in rr:
        k=int(((float(r["th_deg"])%360)+22.5)//45)%8
        for z in Z: b[k][z].append(float(r[z]))
    for k in sorted(b):
        print("   heading bin %d: "%(k*45)+"  ".join("%s min %.1f (n<20: %d/%d)"%(z[1:-3],min(b[k][z]),sum(1 for x in b[k][z] if x<20),len(b[k][z])) for z in Z))
