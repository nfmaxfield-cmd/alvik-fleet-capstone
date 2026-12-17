# e31 WIP: the gate table from coord_bench JSONs (main d445258 vs e31 9bd4028, 8 seeds, 20 sim min, faults on, x50, --cam-lag 0 and 0.55). Read only.
# v1 2026-12-10: first version.
import json,glob,sys,statistics as st
def load(tag,lag):
    out=[]
    for s in range(1,9):
        try: out.append(json.load(open(f'/home/claude/work/e31out/G/{tag}-lag{lag}-s{s}.json')))
        except Exception: pass
    return out
for lag in ('0','0.55'):
  for tag in ('main','e31'):
    R=load(tag,lag)
    if not R: continue
    f=lambda k:[r.get(k) for r in R]
    rj=[max([q['rejoin_s'] or 999 for q in r['rejoin']]) for r in R]
    hands=[sum(1 for q in r['rejoin'] if q['hands']) for r in R]
    print(f"{tag:5} lag{lag:4} n={len(R)} drive {f('moving_pct')} min {min(f('moving_pct'))}")
    print(f"      falls {f('falls')} hard {f('hard_stops')} sum {sum(f('hard_stops'))}")
    print(f"      bunch {f('bunch_pct')} mean {st.mean(f('bunch_pct')):.1f}  bunch3 mean {st.mean(f('bunch3_pct')):.1f} gap {st.mean(f('loop_gap_med')):.3f}")
    print(f"      p95 {f('pass_p95_s')} hands {hands} worst rejoin {rj}")
    print(f"      within {f('within_half_body_pct')} owngap {f('own_cam_gap_med')} offs {[r.get('cam_offsets') for r in R][:3]}")
