import json,glob,sys,statistics as st
# Gate summary for build e31b (copied from the build workspace): usage python3 -I gate_summary.py GATE_DIR TAG[,TAG]; prints per-seed driving, falls, hard stops, bunching, pass p95, hands, accuracy.
# v1 2026-12-11: first version.
D=sys.argv[1]; tags=sys.argv[2].split(',')
for tag in tags:
    R=[]
    for f in sorted(glob.glob(f'{D}/{tag}-s*.json')):
        try: R.append(json.load(open(f)))
        except Exception: pass
    if not R: continue
    f=lambda k:[r.get(k) for r in R]
    hands=[sum(1 for q in r['rejoin'] if q.get('hands')) for r in R]
    print(f"{tag:6} n={len(R)} drive {f('moving_pct')} min {min(f('moving_pct'))} mean {st.mean(f('moving_pct')):.1f}")
    print(f"       falls {f('falls')} hard {f('hard_stops')} sum {sum(f('hard_stops'))} bunch {f('bunch_pct')} mean {st.mean(f('bunch_pct')):.1f}")
    print(f"       p95 {f('pass_p95_s')} hands {hands} within {f('within_half_body_pct')} holds {f('train_holds')}")
