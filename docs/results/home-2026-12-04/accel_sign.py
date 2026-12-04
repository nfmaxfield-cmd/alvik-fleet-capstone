# Which way does the accelerometer's x axis point? Correlate ax with the wheel speed's change (forward speeding up).
# usage: python3 -I accel_sign.py RUN_DIR   (reads raw.csv, streaming)
import csv,sys,collections
D=sys.argv[1]
S=collections.defaultdict(lambda:[0,0.0,0.0,0.0,0.0,0.0]) # n, sx, sy, sxx, syy, sxy
prev={}
pit=collections.defaultdict(lambda:[0,0.0,0.0,0.0,0.0,0.0])
with open(D+"/raw.csv",newline="") as f:
    rd=csv.reader(f); h=next(rd); ix={k:i for i,k in enumerate(h)}
    for r in rd:
        try:
            n=r[0]; ms=float(r[ix["ms"]]); v=float(r[ix["v_cms"]]); ax=float(r[ix["ax"]]); p=float(r[ix["pitch_deg"]]); w=float(r[ix["w_dps"]])
        except (ValueError,IndexError): continue
        q=prev.get(n); prev[n]=(ms,v)
        s=pit[n]; s[0]+=1; s[1]+=ax; s[2]+=p; s[3]+=ax*ax; s[4]+=p*p; s[5]+=ax*p
        if q is None or not (5<ms-q[0]<60) or abs(w)>3: continue
        dv=(v-q[1])/(ms-q[0])*1000.0
        if abs(dv)<20: continue
        s=S[n]; s[0]+=1; s[1]+=dv; s[2]+=ax; s[3]+=dv*dv; s[4]+=ax*ax; s[5]+=dv*ax
def corr(s):
    n,sx,sy,sxx,syy,sxy=s
    cx=sxx/n-(sx/n)**2; cy=syy/n-(sy/n)**2; c=sxy/n-(sx/n)*(sy/n)
    return n, c/(cx*cy)**0.5, c/cx
for n in S: print(n,"dv/dt vs ax: n %d r %.3f slope %.5f"%corr(S[n]))
for n in pit: print(n,"ax vs pitch: n %d r %.3f slope(pitch per g) %.1f"%corr(pit[n]))
