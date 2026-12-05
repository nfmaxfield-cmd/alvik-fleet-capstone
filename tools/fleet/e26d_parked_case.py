#!/usr/bin/env python3
"""e26d simulator case: one robot kept out at the start and left parked mid-board (home 5 Dec: Center at (89, 40),
nothing planned round it, Right stuck nose to it for 464 s). Simulator only: nothing here touches a robot, a Pi or a
camera. Built on the hard simulator (fastsim_realism over freeroam_fastsim, the measured profile, camera detections,
sensors and edge physics) with TWO roaming robots (Left, Right) and a third body (the parked robot) that only the
physics knows: every roaming robot's front sensor sees it, the planner hears of it only as the runner hands it over
(Controller.on_parked, MIRLT_PARKED_KEEPOUT).

Pass (both): (1) no roaming robot's front sensor finds the parked body (it reads under safe_front_cm, 7 cm, the
firmware's front stop, with the parked body nearest ahead); (2) no roaming robot stands longer than the never-still
limit of the e25 cases (e25_cases.PASS["stand_s"], 120 s, CHOSEN there). Left starts 20 cm from the parked robot
facing it, as Right stood on 5 Dec.

    python3 tools/fleet/e26d_parked_case.py --seed 1 --minutes 4            # e26d (the parked robot kept out)
    MIRLT_PARKED_KEEPOUT=off python3 tools/fleet/e26d_parked_case.py --seed 1 --minutes 4    # e26c, for comparison

One simulator run at a time.

Version / changelog:
  e26d-parked-2026-12-05a  first version.
"""
import argparse
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

VERSION = "e26d-parked-2026-12-05a"
FRONT_STOP_CM = 7.0      # the firmware's safe_front_cm (params.h), as freeroam_fastsim's front stop
LAT_CM = 6.0 + 4.75      # freeroam_fastsim.front_cm's default lane (not chosen here)
BODY = 9.5               # a body's side (cm)


def run(seed, minutes, parked=(61.0, 61.0), out=None):
    os.environ.setdefault("MIRLT_PLAN_SLOWDOWN", "0")
    import freeroam_fastsim as F
    import fastsim_realism as R
    import freeroam_core as FC
    import e25_cases as EC
    Base = R.make_class(F)
    px, py = parked
    mon = dict(front_finds=[], overlap=0, last_find={}, stand={}, stand_max={}, last={}, handed=False)

    class ParkedSim(Base):
        def front_cm(self, b, lat_max=LAT_CM):
            d = super().front_cm(b, lat_max)
            c_, s_ = math.cos(math.radians(b.th)), math.sin(math.radians(b.th))
            dx, dy = px - b.x, py - b.y
            fwd, lat = dx * c_ + dy * s_, -dx * s_ + dy * c_
            if fwd > 0 and abs(lat) < lat_max:
                dp = fwd - BODY
                if dp < d:
                    if dp < FRONT_STOP_CM and self.t - mon["last_find"].get(b.name, -1e9) > 2.0:
                        mon["front_finds"].append((round(self.t, 1), b.name, round(dp, 1)))
                    if dp < FRONT_STOP_CM:
                        mon["last_find"][b.name] = self.t
                    d = dp
            return d

        def after_tick(self):
            for n, b in self.bots.items():
                if math.hypot(b.x - px, b.y - py) < BODY:
                    mon["overlap"] += 1

        def truth(self):
            super().truth()
            k = int(self.t * 2)
            if k == mon.get("k"):
                return
            mon["k"] = k
            for n, b in self.bots.items():
                last = mon["last"].get(n)
                if last is not None and math.hypot(b.x - last[0], b.y - last[1]) < 0.25 and \
                        abs((b.th - last[2] + 180) % 360 - 180) < 1.0:
                    mon["stand"][n] = mon["stand"].get(n, 0.0) + 0.5
                else:
                    mon["stand"][n] = 0.0
                mon["stand_max"][n] = max(mon["stand_max"].get(n, 0.0), mon["stand"][n])
                mon["last"][n] = (b.x, b.y, b.th)

    starts = {"Left": (px + 20.0, py, 180.0), "Right": (30.0, 95.0, 0.0)}
    s = ParkedSim(seed, minutes / 60.0, profile="measured", names=("Left", "Right"), starts=starts,
                  camera="detections", sensors=True, edge_physics=True, faults={}, out_dir=out)
    # handed over before the roam's first pass, as the runner does (freeroam.py: after the robots join, before roam())
    s.ctrl.on_parked("Center", px, py, "kept out at the start (simulated)")
    mon["handed"] = True
    summ = s.run()
    limit = EC.PASS["stand_s"]
    res = dict(version=VERSION, seed=seed, minutes=minutes, parked=list(parked),
               switch=os.environ.get("MIRLT_PARKED_KEEPOUT", "") or FC.SG.value("MIRLT_PARKED_KEEPOUT"),
               front_finds_parked=len(mon["front_finds"]), front_finds=mon["front_finds"][:20],
               body_overlap_ticks=mon["overlap"], stand_max_s=round(max(mon["stand_max"].values() or [0.0]), 1),
               stand_max_by_robot={n: round(v, 1) for n, v in mon["stand_max"].items()},
               never_still_limit_s=limit, moves=summ.get("moves") if isinstance(summ, dict) else None,
               keepouts_parked=[q for q in s.ctrl.keepouts if q.get("parked")])
    res["passed"] = res["front_finds_parked"] == 0 and res["stand_max_s"] <= limit
    return res


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--minutes", type=float, default=4.0)
    ap.add_argument("--at", default="61,61", help="the parked robot's spot, x,y cm")
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args(argv)
    res = run(a.seed, a.minutes, tuple(float(v) for v in a.at.split(",")))
    if not a.json:
        print("parked robot at %s, seed %d, %.0f min (MIRLT_PARKED_KEEPOUT %s): front sensor found it %d times; longest "
              "stand %.1f s (limit %.0f s): %s" % (res["parked"], a.seed, a.minutes, res["switch"],
                                                   res["front_finds_parked"], res["stand_max_s"],
                                                   res["never_still_limit_s"], "PASS" if res["passed"] else "FAIL"))
    print(json.dumps(res, default=str))
    return 0


if __name__ == "__main__":
    sys.exit(main())
