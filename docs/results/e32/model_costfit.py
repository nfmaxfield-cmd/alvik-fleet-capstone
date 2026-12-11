# (e32) How the coord bench's modelled pass cost (e29_pass_bench.MODEL_COST_MS) was fitted: one coord-bench run with
# --timing cpu (e31 code), each pass's measured thread time and the counts of the calls it made; then a non-negative
# least-squares fit (see the build report). Usage: python3 -I model_costfit.py SEED MINUTES -> /tmp/cost_SEED.json
# v1 2026-12-11: first version. Run from any folder; it adds tools/fleet to the path.
import sys, os, time, json, math
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'tools', 'fleet'))
import numpy as np
import coord_bench as CB, e29_pass_bench as PB, freeroam_core as FC, coord as CO
seed = int(sys.argv[1]); minutes = float(sys.argv[2])
C = dict(curve_ok=0, edge=0, proj=0, feed=0, align=0, ownat=0, pos=0, unc=0)
def wrapm(obj, name, key):
    f = getattr(obj, name)
    def w(*a, **k):
        C[key] += 1
        return f(*a, **k)
    setattr(obj, name, w)
ed0 = FC.edge_dist
def ed(*a, **k):
    C['edge'] += 1; return ed0(*a, **k)
FC.edge_dist = ed
pj0 = CO.Route.project
def pj(self, *a, **k):
    C['proj'] += 1; return pj0(self, *a, **k)
CO.Route.project = pj
mk0 = PB.make
rows = []
def make(*a, **k):
    s = mk0(*a, **k)
    c = s.ctrl
    for n, key in (('curve_ok','curve_ok'), ('align_cams','align'), ('own_at','ownat'), ('pos','pos'), ('unc','unc')):
        wrapm(c, n, key)
    if s.src is not None:
        wrapm(s.src.layer, 'feed', 'feed')
    p0 = s._pass
    last = [dict(C)]
    def P(t):
        c0 = last[0]; n = s.runner.q.qsize()
        r = p0(t)
        w = s.passes[-1][1]
        rows.append([w, n] + [C[k]-c0[k] for k in C]); last[0] = dict(C)
        return r
    s._pass = P; s.pass_s = P
    return s
PB.make = make
o = CB.run('train', seed, minutes, timing='cpu', cam_lag=0.55, floor=(10.5,16.0,0.01), dead_camera='0.6:18')
json.dump(rows, open(os.path.join('/tmp', 'cost_%d.json' % seed), 'w'))
print(seed, o['moving_pct'], o['pass_p95_s'], len(rows))
