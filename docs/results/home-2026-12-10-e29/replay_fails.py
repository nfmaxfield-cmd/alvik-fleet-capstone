#!/usr/bin/env python3
# e29 home run: the 256 failed curve searches replayed offline, to split what curve_search.csv calls "edge rule" into
# the board's edge itself and the keep-outs that the edge rule's own invariant check (observe.path_ok inside
# Controller.edge_ok_one -> invariant_ok) also refuses for. In the live code both are logged as "edge rule"; state.json's
# counters show invariant_refused 41,293 next to edge_refused 92,832 over the run.
# Each failed search: the robot's logged spot, heading and doubt (curve_search.csv); the keep-outs alive at that moment
# (keepouts.csv: added at t, gone at its "cleared" row); every menu cell at 3 lengths (bin ends and middle), both loop
# sides, through (A) the edge margins only (edge_band.py's model of edge_ok_one), (B) A + the invariant's keep-out
# circles (observe.path_ok, the real function), (C) B + keepout_ok's rule (re-implemented from freeroam_core).
# A search "fails on the edge alone" when no candidate passes A. Other robots are not modelled (curve_ok checks them
# last; see curve_why.py). Read only.
# usage: python3 -I replay_fails.py REPO_TOOLS_FLEET_DIR RUN_DIR [OUT.json]
# v1 2026-12-10: first version.
import sys, os, csv, json, math, collections
sys.path.insert(0, os.path.abspath(sys.argv[1])); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
os.environ.setdefault("MIRLT_PLAN_SLOWDOWN", "0")
import numpy as np
import freeroam_core as F
import observe as OB
import edge_band as EB            # its model of the edge margins (runs its own table on import: output suppressed)
D = sys.argv[2]; OUT = sys.argv[3] if len(sys.argv) > 3 else None
ko_add, ko_gone = [], collections.defaultdict(list)
for r in csv.DictReader(open(os.path.join(D, "keepouts.csv"))):
    key = (r["x"], r["y"], r["r"])
    if r["what"].startswith("cleared"):
        ko_gone[key].append(None)
    else:
        ko_add.append((float(r["t"]), key, float(r["x"]), float(r["y"]), float(r["r"]), r["owner"]))
# the cleared rows carry no time of their own (keepouts.csv keeps the add time): their clearing time comes from
# events.csv "keep-out cleared ... at X, Y" (nearest add at that spot)
clear_t = {}
for e in csv.DictReader(open(os.path.join(D, "events.csv"))):
    if e["kind"] == "keep-out cleared":
        import re
        m = re.search(r"at ([0-9.-]+), ([0-9.-]+)", e["text"])
        if m:
            x, y = float(m.group(1)), float(m.group(2))
            c = [k for k in ko_add if math.dist((x, y), (k[2], k[3])) < 1.0 and k[1] not in clear_t]
            if c:
                clear_t[c[0][1]] = float(e["t"])


def alive(t, name):
    return [(x, y, rr) for (t0, key, x, y, rr, own) in ko_add if t0 <= t < clear_t.get(key, 1e18) and own != name]


def keep_ok(tr, kos):
    if not kos:
        return True
    k = np.array(kos)
    d = np.hypot(tr.x[:, None] - k[None, :, 0], tr.y[:, None] - k[None, :, 1]) - k[None, :, 2] - tr.m[:, None] \
        - F.HALF - F.KEEP_GAP + F.PLAN_M0
    dm = d.min(axis=1)
    return bool((dm >= 0).all() or (dm[-1] >= 0 and (dm >= np.minimum(0.0, dm[0] - 0.5)).all()))


res = collections.Counter(); per = collections.defaultdict(collections.Counter); rows = []
for r in csv.DictReader(open(os.path.join(D, "curve_search.csv"))):
    x, y, h, u, t, n = float(r["x"]), float(r["y"]), float(r["h"]), float(r["unc_cm"]), float(r["t"]), r["robot"]
    kos = alive(t, n)
    a = b = c = tot = 0
    for k in F.K_BINS:
        for (l0, l1) in F.ARC_LEN_BINS:
            for L in (l0, (l0 + l1) / 2.0, l1):
                for side in (1, -1):
                    tot += 1
                    if not EB.ok(x, y, h, k, L, side, u):
                        continue
                    a += 1
                    v = EB.speed(x, y, h, k, L, u)
                    tr = F.curve_traj(0.0, [(x, y, h, k, L, v)], side)
                    pts = [(x, y)] + [(float(p), float(q)) for p, q in zip(tr.x, tr.y)]
                    if not OB.path_ok(pts, u, (-1e6, -1e6, 1e6, 1e6), kos, 0.0)[0]:
                        continue
                    b += 1
                    if keep_ok(tr, kos):
                        c += 1
    cat = ("edge alone refuses every candidate" if a == 0 else
           "edge allows some; keep-outs refuse the rest" if c == 0 else
           "edge and keep-outs allow some (refused live by something not modelled)")
    res[cat] += 1; per[n][cat] += 1
    rows.append(dict(t=t, robot=n, x=x, y=y, h=h, unc=u, keepouts_alive=len(kos), pass_edge=a, pass_edge_inv=b,
                     pass_all=c, of=tot, cat=cat))
print("failed curve searches replayed: %d" % len(rows))
for k, v in res.most_common():
    print("  %-70s %3d (%.0f %%)" % (k, v, 100 * v / len(rows)))
for n in ("Left", "Center", "Right"):
    print("  %-6s %s" % (n, dict(per[n])))
ka = [q["keepouts_alive"] for q in rows]
print("keep-outs alive at a failed search: median %d, max %d" % (sorted(ka)[len(ka) // 2], max(ka)))
if OUT:
    json.dump(dict(version="replay_fails v1", summary=dict(res), per_robot={n: dict(per[n]) for n in per}, rows=rows),
              open(OUT, "w"), indent=1)
