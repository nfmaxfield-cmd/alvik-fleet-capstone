#!/usr/bin/env python3
# (copied unchanged from docs/results/home-2026-12-11-right-solo on 2026-12-11 and run on 20261211-190551-freeroam, e32, Right alone 4 h)
# (copied unchanged from docs/results/home-2026-12-11-e31b on 2026-12-11 and run on 20261211-124014-freeroam, Right alone)
# (copied unchanged from docs/results/home-2026-12-10-e30 on 2026-12-11 and run on 20261211-083107-freeroam)
# (copied unchanged from docs/results/home-2026-12-10-e29 on 2026-12-10 and run on the e30 run 20261210-193619-freeroam)
# Home free roam 10 Dec 2026 (e28): driving share and speed from each robot's OWN wheels (raw.csv, about 35 rows a
# second), the same way for every run, so this run can be set against the 5 Dec runs like for like (the 10 Dec
# motion.csv has one row per planner pass, about every 5 s, too coarse for shares). Read only.
# usage: python3 -I drive_share.py RUN_DIR WINDOW_S      (the first WINDOW_S seconds from the first motion.csv row)
# v1 2026-12-10: first version. Driving = true speed 1 cm/s or more (raw_units: v_cms is mm/s and 1.08 high);
#   turning on the spot = under 1 cm/s with the wheels' turn rate 4 deg/s or more (the run's own motion_row thresholds).
#   Row weights capped at 0.5 s (CHOSEN; DOE: no, it only bridges gaps in the record).
import csv,sys,collections,statistics as st
D=sys.argv[1]; W=float(sys.argv[2])
mo=list(csv.DictReader(open(D+'/motion.csv'))); t0=min(float(r['t']) for r in mo); t1=min(max(float(r['t']) for r in mo),t0+W)
f=open(D+'/raw.csv'); rd=csv.reader(f); h=next(rd); ix={k:i for i,k in enumerate(h)}
L=collections.defaultdict(list)
for r in rd:
  try: t=float(r[1]); v=float(r[ix['v_cms']])/10.8; w=float(r[ix['w_dps']])/1.08
  except: continue
  if t0<=t<=t1: L[r[0]].append((t,v,w))
for n,x in sorted(L.items()):
  if len(x)<200: continue
  x.sort(); tr=tu=0; sp=[]
  for a,b in zip(x,x[1:]):
    dt=min(0.5,b[0]-a[0])
    if abs(a[1])>=1: tr+=dt; sp.append(abs(a[1]))
    elif abs(a[2])>=4: tu+=dt
  print(D[-25:],n,'driving %.1f%% turning-on-spot %.1f%% speed while driving median %.1f cm/s'%(100*tr/(t1-t0),100*tu/(t1-t0),st.median(sp)))
