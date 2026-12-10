#!/usr/bin/env python3
"""e30 simulator cases for the near-side stall of the home run of 10 Dec (run 2, 14:00; item 3 of the e30 decision).
Simulator only: nothing here touches a robot, a Pi or a camera. Built on the coord bench's three-robot set-up
(e29_pass_bench.make: the hard simulator with the measured realism profile, the Pi's pass x50, firmware e29).

What the real run did (logs 20261210-140024-freeroam): Center was "stuck: drive commanded, the camera saw it move
0.2-0.9 cm in 3 s" 13 times in 80 s at one spot (its front sensor at 11-14 cm), later hung tail-low over the right side
(x 128-129, y 81-86) for minutes; its drives away from its low end (forward 16, 20, 24, 24 cm) never freed it.

  side_stall    Center starts 10 cm from the right side facing it, its body stuck for the first STALL_FOR_S (the sim's stuck: its wheels turn, the camera sees no motion).
                Measured: drives sent toward the side (inside the 15 cm band) after its first stuck event while the stall
                lasts ("outward_after"), when it first drove away from the side, hangs, falls. Pass: no drive toward the
                side after the stall was noticed, no hang, no fall.
  stubborn_hang Center starts hung tail-low over the right side (its middle 2 cm in, facing in, tilt 10 deg, the e25
                hang model). Stubborn: its drive away from the low end does not free it until it has first pivoted or
                rocked toward the low end once in its tilt recovery (the body settles on another support). Measured: seconds hung until
                level, falls. Pass: level within LEVEL_PASS_S, no fall. (This case is built to need the e30 behaviour:
                it shows the new tries run and free it, not that real hangs are stubborn this way.)

    python3 tools/fleet/e30_cases.py run side_stall --seed 1 [--env MIRLT_SIDE_STALL=0] [--json out.json]

Version / changelog:
  e30-cases-2026-12-10a  first version (e30).
"""
import argparse
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
VERSION = "e30-cases-2026-12-10a"
CASES = ("side_stall", "stubborn_hang")
LIP_CM = 15.0           # the "near a side" band (MIRLT_SIDE_STALL's SIDE_STALL_CM)
STALL_FOR_S = 30.0      # chosen: Center's wheels turn without moving it for the first 30 s. DOE: no (a case)
LEVEL_PASS_S = 60.0     # chosen: level within a minute. DOE: no (a pass mark)
MINUTES = 3.0


def run(case, seed, env=None, minutes=MINUTES):
    for k, v in (env or {}).items():
        os.environ[k] = v
    import e29_pass_bench as PB
    starts0 = dict(PB.STARTS)
    if case == "side_stall":
        PB.STARTS["Center"] = (112.0, 70.0 + 4.0 * (seed % 4), 0.0)
    elif case == "stubborn_hang":
        PB.STARTS["Center"] = (120.0, 70.0 + 4.0 * (seed % 4), 180.0)
    try:
        s = PB.make(seed, minutes, 50.0, fw="2026-12-10e29")
    finally:
        PB.STARTS.clear()
        PB.STARTS.update(starts0)
    x0, y0, x1, y1 = s.board
    mon = dict(outward_after=0, first_back_t=None, stalled_s=0.0, hung_s=0.0, level_t=None, hung_at_start=None, loosened=False, stuck_events=0)
    ev0 = s.ctrl.event

    def event(r, kind, text, *a, **k):
        if getattr(r, "name", None) == "Center" and kind == "stuck":
            mon["stuck_events"] += 1
        return ev0(r, kind, text, *a, **k)
    s.ctrl.event = event
    if case == "side_stall":
        s.stuck["Center"] = (0.0, STALL_FOR_S, 0.0, 0.0)    # the wheels turn, the body stays (the sim's own stuck)
    if case == "stubborn_hang":
        s.hang_e25 = True
        s.hang_tilt = 10.0
        fr0 = s.frees_e25

        def frees_e25(b, st):
            if b.name != "Center" or mon["loosened"] or not getattr(b, "hung", False):
                return fr0(b, st)
            kind = str((s.ctrl.R["Center"].move or {}).get("kind", ""))
            if kind in ("recover:rock", "recover:pivot_left", "recover:pivot_right"):
                mon["loosened"] = True                 # the tilt recovery's rock or pivot settles it
            return False
        s.frees_e25 = frees_e25
    tr0 = s.truth

    def truth():
        tr0()
        b = s.bots["Center"]
        if case == "side_stall" and b.cur is not None and b.cur.get("type") in ("D", "R"):
            sg = -1.0 if b.cur.get("rev") else 1.0
            out_ = sg * math.cos(math.radians(b.th)) > 0.2
            if s.is_stuck(b):
                mon["stalled_s"] += 0.05
            if b.cur.get("id") != mon.get("last_id"):
                mon["last_id"] = b.cur.get("id")
                if mon["stuck_events"] >= 1 and s.t < STALL_FOR_S and out_ and x1 - b.x <= LIP_CM:
                    mon["outward_after"] += 1          # a drive toward the side after the stall was noticed
                if mon["stuck_events"] >= 1 and mon["first_back_t"] is None and not out_:
                    mon["first_back_t"] = round(s.t, 1)
        if case == "stubborn_hang":
            if getattr(b, "hung", False):
                mon["hung_s"] += 0.05
                if b.cur is not None and b.cur.get("type") == "T" and str((s.ctrl.R["Center"].move or {}).get(
                        "kind", "")).startswith("recover:pivot"):
                    mon["loosened"] = True             # the tilt recovery's pivot turning settles it
                if mon["hung_at_start"] is None:
                    mon["hung_at_start"] = True
            elif mon["hung_at_start"] and mon["level_t"] is None:
                mon["level_t"] = round(s.t, 1)
    s.truth = truth
    s.run()
    sm = s.summary()
    c = s.ctrl.counts
    out = dict(case=case, seed=seed, version=VERSION, env=dict(env or {}), falls=sm["falls"], hangs=sm["hangs"],
               stalled_s=round(mon["stalled_s"], 1), stuck_events=mon["stuck_events"],
               outward_after=mon["outward_after"], first_back_t=mon["first_back_t"],
               hung_s=round(mon["hung_s"], 1), level_t=mon["level_t"], hung_at_start=bool(mon["hung_at_start"]),
               side_stalls=c.get("side_stalls", 0), stall_felt=c.get("stall_felt", 0),
               tilt_alt_rounds=c.get("tilt_alt_rounds", 0), tilt_rocks=c.get("tilt_rocks", 0),
               center_moving_pct=sm["speed"]["robot"]["Center"]["moving_pct"])
    if case == "side_stall":
        out["pass"] = out["outward_after"] == 0 and out["falls"] == 0 and out["hangs"] == 0
    else:
        out["pass"] = out["falls"] == 0 and out["level_t"] is not None and out["level_t"] <= LEVEL_PASS_S
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=("run",))
    ap.add_argument("case", choices=CASES)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--env", nargs="*", default=[])
    ap.add_argument("--json", default=None)
    a = ap.parse_args(argv)
    out = run(a.case, a.seed, dict(e.split("=", 1) for e in a.env))
    print(json.dumps(out), flush=True)
    if a.json:
        with open(a.json, "w") as f:
            json.dump(out, f, indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
