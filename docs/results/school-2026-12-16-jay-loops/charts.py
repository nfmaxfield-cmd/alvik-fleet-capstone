#!/usr/bin/env python3
# Charts for the 16 Dec 2026 school runs. Read only. v1 2026-12-17.
import csv, json, glob, os, math, bisect
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
from matplotlib.lines import Line2D
B="/home/claude/work/jay16"; M=json.load(open(B+"/analysis/metrics.json"))
BLUE,ORANGE,AQUA,GREY,TXT,SEC="#257de0","#f47230","#00b894","#d9d9d9","#191919","#666666"
plt.rcParams.update({"font.size":9,"axes.edgecolor":"#bbbbbb","axes.labelcolor":SEC,"xtick.color":SEC,"ytick.color":TXT})
# ---- 1: timeline strips
runs=[n for n in sorted(M) if M[n].get("t0")]
lab={"145714":"14:57 rectangle (trial)","161245":"16:12 rectangle","171214":"17:12 rectangle","174942":"17:49 back-and-forth","182428":"18:24 rectangle",
     "184907":"18:49 rectangle","192439":"19:24 back-and-forth","201216":"20:12 rectangle","204345":"20:43 back-and-forth","205641":"20:56 back-and-forth"}
fig,ax=plt.subplots(figsize=(11,5.2))
for k,n in enumerate(runs):
    d=glob.glob(B+"/2026*-%s-*"%n)[0]; t0=M[n]["t0"]; y=len(runs)-1-k
    rows=[]
    with open(d+"/run/raw.csv") as f:
        rr=csv.reader(f); ix={c:i for i,c in enumerate(next(rr))}
        for q in rr:
            try:
                t=float(q[1])-t0
                if t>=0: rows.append((t,abs(float(q[ix["v_cms"]]))/10.8>=1 or abs(float(q[ix["w_dps"]]))/1.08>=4))
            except (ValueError,IndexError): pass
    seg=[]; s=None
    for (t,m),(t2,_) in zip(rows,rows[1:]):
        if m and t2-t<1.0:
            s=[t,t2] if s is None else [s[0],t2]
        elif s: seg.append((s[0],s[1]-s[0])); s=None
    if s: seg.append((s[0],s[1]-s[0]))
    ax.broken_barh([(0,rows[-1][0])],(y-0.3,0.6),facecolors=GREY,linewidth=0)
    ax.broken_barh(seg,(y-0.3,0.6),facecolors=BLUE,linewidth=0)
    ev=[json.loads(l) for l in open(d+"/run/coordinator.jsonl") if l.startswith("{")]
    held=[];c=None
    for e in ev:
        if e["event"]=="robot_out" and c is None: c=e["t"]-t0
        elif e["event"]=="robot_rejoined" and c is not None: held.append((c,e["t"]-t0-c)); c=None
    if c is not None: held.append((c,rows[-1][0]-c))
    ax.broken_barh(held,(y+0.32,0.12),facecolors=ORANGE,linewidth=0)
    cg=[e["t"]-t0 for e in ev if e["event"]=="cam_guard_reset" and e["d_cm"]>2]
    ax.plot(cg,[y-0.42]*len(cg),"|",color=TXT,ms=5,mew=1)
    ax.text(rows[-1][0]+15,y,{"145714":"done (18 visits)","161245":"done (80 of 80 visits)","171214":"ended by code: 11th hold","174942":"ended by code: 11th hold","182428":"stuck held (battery 20 %), Stop pressed",
        "184907":"Stop pressed (70 visits)","192439":"done (65 of 65 visits)","201216":"ended by code: 11th hold","204345":"done early: P02 dropped","205641":"ended by code: 11th hold"}[n],va="center",fontsize=8,color=TXT)
ax.set_yticks(range(len(runs))); ax.set_yticklabels([lab[n]+"  "+("AL-EB54" if n<"184000" else "AL-E7DC") for n in runs][::-1])
ax.set_xlabel("seconds since the run's first step"); ax.set_xlim(0,2350); ax.spines[["top","right"]].set_visible(False)
ax.legend(handles=[Patch(color=BLUE,label="moving (wheels: 1 cm/s or 4 deg/s and over)"),Patch(color=GREY,label="standing or no rows"),Patch(color=ORANGE,label="held out of the run"),
    Line2D([],[],marker="|",ls="",color=TXT,label="pose reset: camera and own pose over 6 cm apart")],loc="upper center",bbox_to_anchor=(0.5,-0.13),ncol=4,frameon=False,fontsize=8)
ax.set_title("When the robot moved, stood and was held in each run, 16 Dec 2026, school conference table",loc="left",fontsize=11,color=TXT)
fig.text(0.01,0.005,"Measured: the robot's own wheel speed and turn rate (run/raw.csv), holds and pose resets (run/coordinator.jsonl), 10 runs with driving.\n"
 "The four runs the code ended each stop at their 11th orange bar; the two clean runs have one hold between them.",fontsize=8,color=SEC)
fig.tight_layout(rect=(0,0.06,1,1)); fig.savefig(B+"/analysis/timeline_runs.png",dpi=140); plt.close(fig)
# ---- 2: own minus camera along the driving direction at each reset, against the reset before it
fig,ax=plt.subplots(figsize=(8.5,4.6))
first=[];second=[]
for n in runs:
    prev=None
    for t,al,cr,x,y in M[n]["camguard_along_cross"]:
        (second if (prev is not None and t-prev<=8) else first).append((al,cr)); prev=t
ax.axhline(0,color="#bbbbbb",lw=0.8); ax.axvline(0,color="#bbbbbb",lw=0.8)
ax.scatter([a for a,c in first],[c for a,c in first],s=46,color=BLUE,edgecolor="white",linewidth=1,label="first reset (%d)"%len(first),zorder=3)
ax.scatter([a for a,c in second],[c for a,c in second],s=46,color=ORANGE,marker="s",edgecolor="white",linewidth=1,label="reset within 8 s of the one before (%d)"%len(second),zorder=3)
th=[i*math.pi/50 for i in range(101)]; ax.plot([6*math.cos(a) for a in th],[6*math.sin(a) for a in th],color=SEC,lw=1,ls="--"); ax.text(0.3,6.4,"6 cm limit",color=SEC,fontsize=8)
ax.set_xlabel("own pose minus camera, along the robot's heading (cm): right = own pose ahead of the picture"); ax.set_ylabel("across the heading (cm)",color=SEC)
ax.set_aspect("equal"); ax.set_xlim(-20,16); ax.set_ylim(-9,12); ax.spines[["top","right"]].set_visible(False); ax.legend(frameon=False,fontsize=8,loc="upper left")
ax.set_title("Where the robot's own pose sat against the camera at each pose reset",loc="left",fontsize=11,color=TXT)
fig.text(0.01,0.005,"Measured: cam_guard_reset records over 2 cm (run/coordinator.jsonl), 10 runs, 16 Dec 2026. The own pose is ahead of the picture along the\n"
 "drive at a first reset and behind it at the reset that follows: the picture is older than the pose it is compared with.",fontsize=8,color=SEC)
fig.tight_layout(rect=(0,0.06,1,1)); fig.savefig(B+"/analysis/pose_reset_offsets.png",dpi=140); plt.close(fig)
print(len(first),len(second), sum(1 for a,c in first if a>0), sum(1 for a,c in second if a<0))
