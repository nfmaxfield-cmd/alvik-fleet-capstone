#!/usr/bin/env python3
"""(e32, item 1) Stall-seconds per robot-hour from a real free-roam run's logs, and how much of it e32's stall
protection would have cut. Logs only: nothing here touches a robot, a Pi or a camera.

The question (11 Dec): two robots developed intermittent single-wheel failures (Center's right wheel after hours of
pivoting on 10-11 Dec; Left's left wheel at 1262 s of the 11 Dec 08:31 run). The likely cause (unproven): long stalls
and pushing against resistance damage the small geared motors. This counts how long each robot's wheels were commanded
to turn but did not.

Method
  rows    raw.csv (35-50 rows a second per robot): each wheel's measured rpm (wl_rpm, wr_rpm, signed).
  driving follow.csv's state at that moment (merge by arrival time, 0.6 s tolerance): drive, curve, turn, dodge or coast
          = the firmware is commanding its wheels. fspd.csv: a running piece slowed to scale 0 ("stand on the line")
          is NOT commanded.
  stall   a row while driving where one wheel reads under STALL_RPM while the other turns at OTHER_RPM or more (a
          one-wheel stall: a jammed or failing wheel, or one wheel pressed against something), or both wheels read under
          STALL_RPM (both held: pushing against something, or both jammed).
  episode consecutive stall rows; its stall-seconds are its length less STALL_GRACE_S (the healthy robots' brief
          zero crossings when a turn reverses or a piece starts: their median episode is 0.1 s).
  replay  e32's stall protection on the same episodes: an episode is detected and stopped by the firmware's stall cut (FW_CUT) when the
          robot runs firmware 2026-12-11e32, else by the Pi's guard (PI_CUT); the same wheel stalling STALL_FAIL_N
          times within STALL_FAIL_WIN_S parks the robot (no later stall time). Remaining = what would still have been
          stalled; prevented = the rest.

    python3 tools/analysis/stall_seconds.py RUN_FOLDER [RUN_FOLDER ...] [--json OUT] [--healthy-limits]

--healthy-limits prints the episode-length percentiles of the robots given (run it on healthy robots: it is how the
Pi guard's STALL_GUARD_S was derived). (e33) --commanded: only stretches where the wheel was commanded >= 5 rpm (firmware
2026-12-12e33 logs it): with --healthy-limits on the next real run, the way to re-derive STALL_GUARD_S from commanded
stretches.

Version / changelog:
  stall-seconds-2026-12-12e33  (e33) --commanded: a one-wheel stall only while the wheel was commanded >= 5 rpm.
  stall-seconds-2026-12-11e32  first version (e32).
"""
import argparse
import json
import os
import sys

import numpy as np
import pandas as pd

VERSION = "stall-seconds-2026-12-12e33"
STALL_RPM = 1.0         # a wheel under this reads as not turning (the RAW rows' resolution is 0.67 rpm). Not chosen
OTHER_RPM = 3.0         # ... while the other turns at least this (well over the 0.67 rpm resolution). Chosen; DOE: no
STALL_GRACE_S = 0.3     # chosen: each episode's first 0.3 s is not counted (3x the healthy median episode, 0.1 s).
                        # DOE: no (a definition; the gate compares builds on the same definition)
MOVING = ("drive", "curve", "turn", "dodge", "coast")
FW_CUT = (0.7, 0.1)     # e32 firmware's stall cut: detected after stall_cut_ms 700 (params.h), the wheels braked within one
                        # 0.1 s motor-board read. Not chosen here
PI_CUT = (1.0, 0.4)     # the Pi's guard: detected after STALL_GUARD_S 1.0 s (freeroam_core), stopped after the RAW rows'
                        # arrival (~0.1 s) and one planner pass (~0.3 s)
STALL_FAIL_N = 3        # freeroam_core.STALL_FAIL_N (the Pi guard's own 1 s stalls)
STALL_FAIL_N_FW = 5     # freeroam_core.STALL_FAIL_N_FW (the firmware's cuts: it cuts sooner, so a healthy wheel's brief
                        # zero readings reach it more often; 5 = the smallest count at which this replay parked no healthy
                        # robot of the e30 run, and Right / Left of the battery run)
STALL_FAIL_WIN_S = 120.0   # freeroam_core.STALL_FAIL_WIN_S


def episodes(d, commanded=False):
    """[(robot, t_start (s from the run's first row), length s, kind 'L' | 'R' | 'both')] of one run folder, and
    {robot: hours driving-capable (its rows' span)}. (e33) commanded: with firmware 2026-12-12e33's cl_rpm / cr_rpm in
    raw.csv, a one-wheel row counts only while that wheel was commanded >= CMD_RPM (rows without them: none count)."""
    cols = ["robot", "t_recv", "wl_rpm", "wr_rpm"]
    hdr = pd.read_csv(os.path.join(d, "raw.csv"), nrows=0).columns
    has_cmd = commanded and "cl_rpm" in hdr and "cr_rpm" in hdr
    raw = pd.read_csv(os.path.join(d, "raw.csv"), usecols=cols + (["cl_rpm", "cr_rpm"] if has_cmd else []))
    fol = pd.read_csv(os.path.join(d, "follow.csv"), usecols=["robot", "t_recv", "state"])
    fsp = None
    if os.path.exists(os.path.join(d, "fspd.csv")):
        fsp = pd.read_csv(os.path.join(d, "fspd.csv"), usecols=["robot", "t_recv", "verb", "scale"])
        fsp = fsp[fsp.verb == "fspd"]
    t0 = float(min(raw.t_recv.min(), fol.t_recv.min()))
    out, hours = [], {}
    for n, g in raw.groupby("robot"):
        g = g.sort_values("t_recv")
        f = fol[fol.robot == n].sort_values("t_recv")[["t_recv", "state"]]
        m = pd.merge_asof(g, f, on="t_recv", direction="backward", tolerance=0.6)
        if fsp is not None and len(fsp[fsp.robot == n]):
            s = fsp[fsp.robot == n].sort_values("t_recv")[["t_recv", "scale"]]
            m = pd.merge_asof(m, s, on="t_recv", direction="backward")
            m["scale"] = m["scale"].fillna(1.0)
        else:
            m["scale"] = 1.0
        mv = m.state.isin(MOVING) & (m.scale > 0.05)
        a, b = m.wl_rpm.abs(), m.wr_rpm.abs()
        if commanded:
            ca = m.cl_rpm.abs().fillna(0.0) if has_cmd else 0.0 * a
            cb = m.cr_rpm.abs().fillna(0.0) if has_cmd else 0.0 * b
            okl, okr = ca >= CMD_RPM, cb >= CMD_RPM
        else:
            okl = okr = True
        kind = np.where(mv & (a < STALL_RPM) & (b < STALL_RPM), "both",
                        np.where(mv & (a < STALL_RPM) & (b >= OTHER_RPM) & okl, "L",
                                 np.where(mv & (b < STALL_RPM) & (a >= OTHER_RPM) & okr, "R", "")))
        tt = m.t_recv.values
        hours[n] = (tt[-1] - tt[0]) / 3600.0 if len(tt) > 1 else 0.0
        st, k0 = None, ""
        for i in range(len(tt)):
            k = kind[i]
            if st is not None and k != k0:
                out.append((n, st - t0, tt[i] - st, k0))
                st = None
            if k and st is None:
                st, k0 = tt[i], k
        if st is not None:
            out.append((n, st - t0, tt[-1] - st, k0))
    return out, hours


CMD_RPM = 5.0           # (e33) the firmware's stall_min_rpm: a wheel commanded under it is not judged (not chosen here)


def stall_s(length):
    return max(0.0, length - STALL_GRACE_S)


def replay(eps, cut, fail_n=None):
    """e32 on the same episodes: an episode of cut[0] s or longer is detected and stopped cut[1] s later; the same wheel STALL_FAIL_N times within STALL_FAIL_WIN_S parks the
    robot (nothing after). Returns {robot: (remaining s, parked at t or None)}."""
    res = {}
    for n in sorted({e[0] for e in eps}):
        rem, hist, parked = 0.0, [], None
        fail_n = fail_n or STALL_FAIL_N
        for _, t, L, k in sorted((e for e in eps if e[0] == n), key=lambda q: q[1]):
            if parked is not None:
                break
            rem += stall_s(min(L, cut[0] + cut[1]))
            if L >= cut[0]:             # a cut (the guard acted): counted towards a failed wheel
                hist = [q for q in hist if t - q[0] <= STALL_FAIL_WIN_S] + [(t, k)]
                if k in ("L", "R") and sum(1 for q in hist if q[1] == k) >= fail_n:
                    parked = t
        res[n] = (rem, parked)
    return res


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--json", default=None)
    ap.add_argument("--healthy-limits", action="store_true")
    ap.add_argument("--commanded", action="store_true", help="(e33) judge a wheel only while commanded >= 5 rpm "
                    "(firmware 2026-12-12e33's cl_rpm / cr_rpm; older logs: one-wheel episodes not counted)")
    a = ap.parse_args(argv)
    allres = dict(version=VERSION, grace_s=STALL_GRACE_S, fw_cut=FW_CUT, pi_cut=PI_CUT, runs={})
    lens = []
    for d in a.runs:
        eps, hours = episodes(d, a.commanded)
        lens += [e[2] for e in eps]
        fw = replay(eps, FW_CUT, STALL_FAIL_N_FW)
        pi = replay(eps, PI_CUT)
        rr = {}
        for n in sorted(hours):
            mine = [e for e in eps if e[0] == n]
            tot = sum(stall_s(e[2]) for e in mine)
            h = max(1e-6, hours[n])
            rr[n] = dict(hours=round(hours[n], 2), episodes=len(mine),
                         over_1s=sum(1 for e in mine if e[2] >= 1.0),
                         stall_s=round(tot, 1), stall_s_per_h=round(tot / h, 1),
                         by_kind={k: round(sum(stall_s(e[2]) for e in mine if e[3] == k), 1) for k in ("L", "R", "both")},
                         e32_fw_s=round(fw[n][0], 1), e32_fw_parked_at=fw[n][1] and round(fw[n][1], 1),
                         e32_pi_s=round(pi[n][0], 1), e32_pi_parked_at=pi[n][1] and round(pi[n][1], 1),
                         prevented_fw_pct=round(100.0 * (1 - fw[n][0] / tot), 1) if tot > 0 else None,
                         prevented_pi_pct=round(100.0 * (1 - pi[n][0] / tot), 1) if tot > 0 else None,
                         longest=[(round(e[1], 1), round(e[2], 1), e[3]) for e in sorted(mine, key=lambda q: -q[2])[:5]])
            print("%s %-6s %.2f h: %4d episodes (%d over 1 s), %.0f stall-s (%.0f per robot-hour; L %.0f R %.0f both "
                  "%.0f); e32 firmware cut: %.0f s left (%s); Pi guard only: %.0f s left (%s)" % (
                      os.path.basename(d.rstrip("/")), n, hours[n], len(mine), rr[n]["over_1s"], tot, tot / h,
                      rr[n]["by_kind"]["L"], rr[n]["by_kind"]["R"], rr[n]["by_kind"]["both"], fw[n][0],
                      "parked at %.0f s" % fw[n][1] if fw[n][1] is not None else "not parked", pi[n][0],
                      "parked at %.0f s" % pi[n][1] if pi[n][1] is not None else "not parked"))
        allres["runs"][d] = rr
    if a.healthy_limits and lens:
        L = np.array(lens)
        print("episode length percentiles (s): 50 %.2f, 90 %.2f, 99 %.2f, 99.9 %.2f, max %.2f (n %d)" % (
            *np.percentile(L, [50, 90, 99, 99.9]), L.max(), len(L)))
        allres["healthy_pct"] = {p: round(float(np.percentile(L, p)), 3) for p in (50, 90, 99, 99.9)}
    if a.json:
        with open(a.json, "w") as f:
            json.dump(allres, f, indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
