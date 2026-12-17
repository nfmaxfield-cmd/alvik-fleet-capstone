#!/usr/bin/env python3
# Camera picture age and own-vs-camera along-track difference while driving. Read only. v1 2026-12-17.
import csv, bisect, math, sys, json, glob, os
B="/home/claude/work/jay16"
def pct(v,p):
    v=sorted(v); k=(len(v)-1)*p/100; f=int(k); c=min(f+1,len(v)-1); return v[f]+(v[c]-v[f])*(k-f)
res={}
for d in sorted(glob.glob(B+"/2026*")):
    n=os.path.basename(d)[9:15]
    if not os.path.exists(d+"/bridge/detect_times.csv") or not os.path.exists(d+"/run/follow.csv"): continue
    age={"overhead":[], "side":[]}
    for r in csv.DictReader(open(d+"/bridge/detect_times.csv")):
        try:
            if r["found"] not in ("0",""): age[r["cam"]].append(float(r["t_done"])-float(r["t"]))
        except (ValueError,KeyError): pass
    F=[]
    for r in csv.DictReader(open(d+"/run/follow.csv")):
        try:
            if r["state"]!="nopose": F.append((float(r["t_recv"]),float(r["x_cm"]),float(r["y_cm"]),float(r["th_deg"])))
        except ValueError: pass
    F.sort(); ft=[f[0] for f in F]
    def own(t):
        i=bisect.bisect(ft,t)
        if i<=0 or i>=len(F) or F[i][0]-F[i-1][0]>0.5: return None
        a,b=F[i-1],F[i]; w=(t-a[0])/(b[0]-a[0]) if b[0]>a[0] else 0
        return (a[1]+w*(b[1]-a[1]), a[2]+w*(b[2]-a[2]), a[3])
    al0=[];lags=[]
    for r in csv.DictReader(open(d+"/run/camera_track.csv")):
        t=float(r["t"]); o=own(t); o2=own(t+0.5); o1=own(t-0.5)
        if not o or not o2 or not o1: continue
        v=math.hypot(o2[0]-o1[0],o2[1]-o1[1])           # cm/s over 1 s
        if v<12 or abs(((o2[2]-o1[2]+180)%360)-180)>3: continue
        th=math.radians(o[2]); dx,dy=o[0]-float(r["x_cm"]),o[1]-float(r["y_cm"])
        a=dx*math.cos(th)+dy*math.sin(th); al0.append(a); lags.append(a/v)
    res[n]=dict(age_over_med=round(pct(age["overhead"],50),2) if age["overhead"] else None, age_over_p95=round(pct(age["overhead"],95),2) if age["overhead"] else None,
                age_side_med=round(pct(age["side"],50),2) if age["side"] else None, age_side_p95=round(pct(age["side"],95),2) if age["side"] else None,
                n_drive=len(al0), own_minus_cam_along_at_picture_time_med=round(pct(al0,50),2) if al0 else None,
                p5=round(pct(al0,5),2) if al0 else None, p95=round(pct(al0,95),2) if al0 else None)
    print(n,res[n])
json.dump(res,open(B+"/analysis/lag.json","w"),indent=1)
