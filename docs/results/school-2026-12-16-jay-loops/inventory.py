#!/usr/bin/env python3
# Inventory of the 16 Dec school runs. Read only.
import json, os, glob, csv, sys, re, collections
B="/home/claude/work/jay16"
for d in sorted(glob.glob(B+"/2026*")):
    n=os.path.basename(d); o={"folder":n[9:15]}
    def J(p):
        try: return json.load(open(os.path.join(d,p)))
        except Exception as e: return None
    ms=J("mission_summary.json"); vo=J("visit_order.json"); bd=J("bind/binding.json"); mc=J("mission_cmd.json")
    if bd: o["robots"]=[(r["slot"],r["wifi_name"],r["tag_id"]) for r in bd["robots"]]
    if vo:
        for r,l in vo["lists"].items():
            # find loop period
            per=None
            for p in range(1,len(l)):
                if all(l[i]==l[i%p] for i in range(len(l))): per=p;break
            o.setdefault("loops",{})[r]=(l[:per] if per else l[:6], len(l), (len(l)/per if per else None))
    if mc:
        a=mc["argv"]; 
        for k in ("--visit-speed-cms","--visit-dwell-s","--timeout-s","--motion","--on-problem","--visit-chunk-cm"):
            if k in a: o[k]=a[a.index(k)+1]
    st=os.path.join(d,"run/stops.csv")
    if os.path.exists(st):
        R=list(csv.DictReader(open(st))); c=collections.Counter(r["robot"] for r in R); o["stops_rows"]=dict(c)
        if R: o["stops_span_s"]=round(float(R[-1]["arrive_unix"])-float(R[0]["arrive_unix"]))
    rw=os.path.join(d,"run/raw.csv")
    if os.path.exists(rw):
        t0=t1=None;b0=b1=None; runs=collections.OrderedDict()
        with open(rw) as f:
            rr=csv.reader(f); ix={k:i for i,k in enumerate(next(rr))}
            for q in rr:
                try: t=float(q[1]); b=q[ix["battery"]]
                except: continue
                if t0 is None: t0=t;b0=b
                t1=t;b1=b; runs.setdefault((q[0],q[2]),t)
        o["raw_span_s"]=round(t1-t0); o["batt"]=(b0,b1); o["boots"]=[k[0]+":"+k[1] for k in runs]
    if ms:
        o["result"]=ms["result"]; o["dur"]=ms["duration_s"]; o["planned_s"]=ms["planned_s"]; o["replans"]=ms["replans"]
        o["out_n"]=len(ms["robots_out"]); o["not_reached"]=len(ms["points_not_reached"]); o["skipped"]=len(ms.get("points_skipped") or [])
        o["kept_going"]=ms.get("kept_going") if not isinstance(ms.get("kept_going"),list) else len(ms["kept_going"])
        o["reached"]=ms.get("reached") if not isinstance(ms.get("reached"),(list,dict)) else str(ms["reached"])[:200]
    so=open(os.path.join(d,"run_plan_stdout.txt"),errors="replace").read().splitlines()
    o["stdout_last_ts"]=[l[:8] for l in so if re.match(r"\d\d:\d\d:\d\d",l)][-1] if so else None
    print(json.dumps(o))
