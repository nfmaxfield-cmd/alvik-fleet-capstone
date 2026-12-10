#!/usr/bin/env python3
# The edge band: how much of the curve menu the e29 edge rule allows at each distance from one edge, by heading, with
# NO other robot and NO keep-out on the board. Geometry only, from the repo's own code (freeroam_core.curve_traj,
# arc_at, the menu bins, safety_rules.clearance_cm): the non-lost branch of Controller.edge_ok_one for a curve piece
# (its samples keep the half diagonal + the camera's edge bias + its doubt grown along the piece; the loop disc's rim
# keeps that plus the stop) and pick_curve's speed rule (ROAM_FAST: the fastest the limits allow). Not modelled:
# EDGE_WORSE's second check at the camera's spot (only when camera and belief disagree), blind legs, keep-outs, robots.
# Read only; no robot, Pi or camera.
# usage: python3 -I edge_band.py REPO_TOOLS_FLEET_DIR [OUT.json]
# v1 2026-12-10: first version (e29 home run analysis).
import sys, os, json, math
if __name__ == "__main__":
    sys.path.insert(0, os.path.abspath(sys.argv[1]))
os.environ.setdefault("MIRLT_PLAN_SLOWDOWN", "0")
import numpy as np
import freeroam_core as F
import safety_rules as SR
OUT = sys.argv[2] if (__name__ == "__main__" and len(sys.argv) > 2) else None
B = 122.0; RECT = (0.0, 0.0, B, B); TRACK = "lights"
ed = lambda x, y: np.minimum(np.minimum(x, y), np.minimum(B - x, B - y))


def need(u, v, stops):
    return SR.clearance_cm(u, v, TRACK, stops)


def speed(x, y, h, k, L, u):
    xs, ys, _ = F.arc_at(x, y, h, k, np.linspace(0.0, L, max(2, int(L / 3.0))))
    room = float(np.min(ed(np.atleast_1d(xs), np.atleast_1d(ys)))) - F.HALF - u
    ve = 0.0
    if room > 0:
        a_, b_ = 1.0 / (2.0 * F.ACCEL), 0.05
        ve = (-b_ + math.sqrt(b_ * b_ + 4.0 * a_ * room)) / (2.0 * a_)
    return max(F.CREEP_V_MIN, min(F.v_cap(k), F.V_ACC_CMS, ve))


def ok(x, y, h, k, L, side, u):
    v = speed(x, y, h, k, L, u)
    tr = F.curve_traj(0.0, [(x, y, h, k, L, v)], side)
    xs, ys, ms = tr.x[:-1], tr.y[:-1], tr.m[:-1]
    grow = ms - ms[0]
    mar = [float(ed(x, y)) - need(u, None, False)]
    mar += (ed(xs, ys) - need(0.0, v, False) - np.maximum(0.0, u + np.maximum(0.0, grow))).tolist()
    c = tr.loop_c
    mar.append(float(ed(*c)) - F.LOOP_R - need(u + max(0.0, float(tr.m[-1] - F.LOOP_R - ms[0])), v, True))
    away = float(ed(x, y)) < need(u, None, False) + 3.0          # pick_curve's edge_away start
    m0 = mar[0]
    if not away and m0 >= 0:
        return min(mar) >= 0
    return all(m >= min(0.0, m0) - 0.5 for m in mar) and (mar[-1] >= 0 or mar[-1] > m0 + 0.5)


def share(d, hdeg, u):
    """Robot d cm from the y=0 edge, in the middle across (x = 61), heading hdeg (0 = along the edge, -90 = straight
    at it, +90 = straight away). Share of menu cells (7 curvatures x 3 lengths, bin middles; both loop sides) with at
    least one side passing."""
    n = good = 0
    for k in F.K_BINS:
        for (a, b) in F.ARC_LEN_BINS:
            for L in (a, (a + b) / 2.0, b):
                n += 1
                good += any(ok(61.0, d, hdeg, k, L, s, u) for s in (1, -1))
    return good / n


def main():
    res = {}
    for u in (1.8, 3.7):                     # the doubt at the failed searches: median and 90 % (curve_search.csv unc_cm)
        print("doubt %.1f cm: share of the menu (7 curvatures x 9 lengths) the edge rule allows, one edge only" % u)
        print("  edge cm " + " ".join("%5d" % d for d in range(15, 66, 5)))
        for hd in (-90, -45, 0, 45, 90):
            row = [share(float(d), float(hd), u) for d in range(15, 66, 5)]
            res["u%.1f_h%d" % (u, hd)] = row
            print("  h %+4d  " % hd + " ".join("%4.0f%%" % (100 * s) for s in row))
        first = {}
        for hd in (-90, -45, 0, 45, 90):
            dd = [d for d, s in zip(range(15, 66, 5), res["u%.1f_h%d" % (u, hd)]) if s > 0]
            first[hd] = dd[0] if dd else None
        print("  nearest distance (5 cm steps) where anything fits:", first)
    print("\nbound for a full board: the band where a heading along or toward the edge fits nothing is a ring; the middle "
          "square left is (122 - 2 x band)^2 of 122^2")
    if OUT:
        json.dump(dict(version="edge_band v1", d_cm=list(range(15, 66, 5)), share=res), open(OUT, "w"), indent=1)


if __name__ == "__main__":
    main()
