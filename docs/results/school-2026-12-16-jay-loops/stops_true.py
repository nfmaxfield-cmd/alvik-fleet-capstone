#!/usr/bin/env python3
# Stop accuracy at visit points, 16 Dec 2026 school runs. Read only. v1 2026-12-17.
# The dwell was 0.1 s, so the run's own "miss" used a picture taken before the robot had stopped. Here the stop position is
# the median camera position (run/camera_track.csv) over pictures TAKEN while the robot's own wheels read under 1 cm/s
# (raw.csv), from the arrival up to 4 s later or until it drives off: it turns on the spot there and the roof tag sits over the turn centre.
import csv, json, glob, os, bisect, math, statistics as st, collections
B="/home/claude/work/jay16"
def pct(v,p):
    v=sorted(v); k=(len(v)-1)*p/100; f=int(k); c=min(f+1,len(v)-1); return v[f]+(v[c]-v[f])*(k-f)
ALL=[]; out={}
for d in sorted(glob.glob(B+"/2026*")):
    n=os.path.basename(d)[9:15]; R=d+"/run"
    if not os.path.exists(R+"/stops.csv"): continue
    spots=json.load(open(d+"/mission.json"))["spots"]
    raw=[]
    with open(R+"/raw.csv") as f:
        rr=csv.reader(f); ix={k:i for i,k in enumerate(next(rr))}
        for q in rr:
            try: raw.append((float(q[1]),abs(float(q[ix["v_cms"]]))/10.8))
            except (ValueError,IndexError): pass
    raw.sort(); rt=[r[0] for r in raw]
    cam=[(float(r["t"]),float(r["x_cm"]),float(r["y_cm"]),r["cams"]) for r in csv.DictReader(open(R+"/camera_track.csv"))]
    ct=[c[0] for c in cam]
    wifi=None
    rows=[]
    for s in csv.DictReader(open(R+"/stops.csv")):
        ta=float(s["arrive_unix"]); tgt=spots[s["point"]]; wifi=s["robot_wifi"]
        # standing window: from 0.3 s after arrival while v<1, at most 4 s
        i=bisect.bisect(rt,ta+0.3); te=ta+0.3
        while i<len(raw) and raw[i][0]<ta+4.0 and raw[i][1]<1.0 and (raw[i][0]-raw[i-1][0])<0.5: te=raw[i][0]; i+=1
        px=[c for c in cam[bisect.bisect(ct,ta+0.3):bisect.bisect(ct,te)]]
        try: m0=math.hypot(float(s["cam_x_cm"])-tgt[0],float(s["cam_y_cm"])-tgt[1]) if s["source"]!="odometry only" else None
        except ValueError: m0=None
        own=math.hypot(float(s["own_x_cm"])-tgt[0],float(s["own_y_cm"])-tgt[1])
        if len(px)>=2:
            x=st.median(p[1] for p in px); y=st.median(p[2] for p in px)
            rows.append(dict(run=n,robot=wifi,point=s["point"],t=ta,miss=math.hypot(x-tgt[0],y-tgt[1]),dx=x-tgt[0],dy=y-tgt[1],n=len(px),run_miss=m0,own_miss=own,stood_s=te-ta))
        else:
            rows.append(dict(run=n,robot=wifi,point=s["point"],t=ta,miss=None,n=len(px),run_miss=m0,own_miss=own,stood_s=te-ta))
    ok=[r["miss"] for r in rows if r["miss"] is not None]
    rm=[r["run_miss"] for r in rows if r["run_miss"] is not None]
    out[n]=dict(robot=wifi,stops=len(rows),measured=len(ok),med=round(pct(ok,50),1) if ok else None,p95=round(pct(ok,95),1) if ok else None,max=round(max(ok),1) if ok else None,
                over_5_5=sum(1 for m in ok if m>5.5), run_own_med=round(pct(rm,50),1) if rm else None,run_own_p95=round(pct(rm,95),1) if rm else None)
    ALL+=rows
    print(n,out[n])
for rob in sorted(set(r["robot"] for r in ALL)):
    ok=[r["miss"] for r in ALL if r["robot"]==rob and r["miss"] is not None]
    print(rob,"n",len(ok),"med %.1f p95 %.1f max %.1f"%(pct(ok,50),pct(ok,95),max(ok)))
    out["robot "+rob]=dict(n=len(ok),med=round(pct(ok,50),1),p95=round(pct(ok,95),1),max=round(max(ok),1))
ok=[r["miss"] for r in ALL if r["miss"] is not None]; print("all n",len(ok),"med %.1f p95 %.1f"%(pct(ok,50),pct(ok,95)))
ok2=[r["miss"] for r in ALL if r["miss"] is not None and r["run"]!="204345"]; print("all without 204345 n",len(ok2),"med %.1f p95 %.1f"%(pct(ok2,50),pct(ok2,95)))
out["all"]=dict(n=len(ok),med=round(pct(ok,50),1),p95=round(pct(ok,95),1)); out["all_without_204345"]=dict(n=len(ok2),med=round(pct(ok2,50),1),p95=round(pct(ok2,95),1))
bp=collections.defaultdict(list)
for r in ALL:
    if r["miss"] is not None and r["run"]!="204345": bp[r["point"]].append(r)
for k in sorted(bp): print(k,len(bp[k]),"med %.1f p95 %.1f  dx %.1f dy %.1f"%(pct([r["miss"] for r in bp[k]],50),pct([r["miss"] for r in bp[k]],95),st.median(r["dx"] for r in bp[k]),st.median(r["dy"] for r in bp[k])))
big=[(r["run"],r["point"],round(r["t"]),round(r["miss"],1)) for r in ALL if r["miss"] is not None and r["miss"]>8]; print("over 8 cm:",big)
json.dump(dict(summary=out,rows=ALL),open(B+"/analysis/stops_true.json","w"),indent=1)
