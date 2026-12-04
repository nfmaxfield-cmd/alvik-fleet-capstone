#!/usr/bin/env python3
"""Brightness cases for the camera tracking (e25, Nick 4 Dec: "the home lightbulb is constant, but a small basement
window sometimes lets light in, and the system must adapt to much bigger brightness shifts than that").

Pictures, not the fast simulator: the E02 simulator's rendered overhead camera (tools/experiment/e02_sim.SimCamera)
with three robots driving, and the room's light changed on top of every picture:

    drift_global   the whole picture slowly 2.5 times brighter over the run (0.4 to 1.0 of the simulator's light)
    jump_global    the whole picture twice as bright from one picture to the next (and back, later)
    drift_patch    a patch of the board (a window's light, 45 x 35 cm) slowly 1.67 times brighter
    jump_patch     the same patch at once, then gone at once
    flat           no change (the reference)

Each case's pass mark: every robot is followed (status "seen") in at least PASS_SEEN_PCT of the pictures and is never
unseen for longer than PASS_UNSEEN_S in a row. Both CHOSEN (the 28 Oct overhead-contrast report's own marks: a robot
lost under 1 % of the time on a good board; 3 s is two of the tracker's own lost limits). DOE: no (pass marks).

    python3 tools/fleet/lighting_cases.py            # every case, the adaptive tracker and the tracker before e25

Version / changelog:
  lighting-cases-2026-12-04a  first version (e25).
"""
import math

import numpy as np

VERSION = "lighting-cases-2026-12-04a"
CASES = ("flat", "drift_global", "jump_global", "drift_patch", "jump_patch")
PASS_SEEN_PCT = 95.0
PASS_UNSEEN_S = 3.0
SECONDS, FPS = 40.0, 15.0
BASE = 0.6                            # the light every case starts from (the patch cases: all the board but the patch)
PATCH = (20.0, 30.0, 65.0, 65.0)      # cm on the board: where the window's light falls


def light(name, img, t, px):
    """The picture as the camera would give it with the room's light changed at time t (grey, uint8). Light
    multiplies what a surface reflects. The simulator's robots are near the camera's white already (their tops read
    231 of 255), so every case starts dim (BASE) and never saturates: a saturated picture has lost the contrast, and
    no threshold brings it back (that is the camera's exposure, camera_exposure.py, not the tracker)."""
    g = img.astype(np.float32)
    u = t / SECONDS
    k = BASE
    if name == "drift_global":
        k = 0.4 + 0.6 * u                              # 0.4 -> 1.0: 2.5 times brighter over the run
    elif name == "jump_global":
        k = 1.0 if 0.3 <= u < 0.7 else 0.5             # twice as bright at once, and back
    g *= k
    if name in ("drift_patch", "jump_patch"):
        kp = (1.0 + 0.67 * min(1.0, u / 0.6)) if name == "drift_patch" else (1.67 if 0.3 <= u < 0.7 else 1.0)
        x0, y0, x1, y1 = px
        g[y0:y1, x0:x1] *= kp                          # the window's light: that part of the board 1.67 times brighter
    return np.clip(g, 0, 255).astype(np.uint8)


def run_case(name, w, sc, cam, MT, FakeRobot, adapt=True, seconds=SECONDS, fps=FPS):
    # three robots that never come within 20 cm of one another: Left drives into the patch, Center inside it, Right
    # never in it
    robots = {"Left": FakeRobot(25.0, 95.0, 0.0), "Center": FakeRobot(60.0, 35.0, 90.0),
              "Right": FakeRobot(100.0, 60.0, 180.0)}
    legs = {"Left": (0.8, -1.2), "Center": (-0.9, 0.1), "Right": (-0.6, -0.6)}
    w.robots[:] = []
    tr = MT.MultiTracker(cam, board_rect=(0.0, 0.0, 122.15, 121.9))
    if hasattr(tr, "LIGHT_ADAPT"):
        tr.LIGHT_ADAPT = bool(adapt)
    corners = [cam.project((x, y, 0.0)) for x in (PATCH[0], PATCH[2]) for y in (PATCH[1], PATCH[3])]
    us, vs = [int(c[0]) for c in corners], [int(c[1]) for c in corners]
    px = (max(0, min(us)), max(0, min(vs)), max(us), max(vs))
    tr.set_background([light(name, sc.render(), 0.0, px) for _ in range(3)])
    w.robots[:] = list(robots.values())
    for n, r in robots.items():
        tr.add(n, r.x, r.y, heading=r.th, t=0.0)
    for n, (vx, vy) in legs.items():
        tr.command(n, "go", math.hypot(vx, vy) * seconds, 0.0, seconds, heading=math.degrees(math.atan2(vy, vx)),
                   ramp=0.01)
    seen = {n: 0 for n in robots}
    run_ = {n: 0.0 for n in robots}
    worst = {n: 0.0 for n in robots}
    errs = {n: [] for n in robots}
    t, N = 0.0, int(seconds * fps)
    for _ in range(N):
        t += 1.0 / fps
        for n, (vx, vy) in legs.items():
            robots[n].x += vx / fps
            robots[n].y += vy / fps
        tr.push(light(name, sc.render(), t, px), t)
        for n, r in robots.items():
            s = tr.state(n)
            if s["status"] == "seen":
                seen[n] += 1
                run_[n] = 0.0
                errs[n].append(math.hypot(s["x"] - r.x, s["y"] - r.y))
            else:
                run_[n] += 1.0 / fps
                worst[n] = max(worst[n], run_[n])
    w.robots[:] = []
    sp = {n: round(100.0 * seen[n] / N, 1) for n in robots}
    e95 = {n: (round(sorted(v)[int(0.95 * (len(v) - 1))], 1) if v else None) for n, v in errs.items()}
    ok = all(v >= PASS_SEEN_PCT for v in sp.values()) and all(v <= PASS_UNSEEN_S for v in worst.values())
    return dict(case=name, adapt=bool(adapt), seen_pct=sp, longest_unseen_s={n: round(v, 1) for n, v in worst.items()},
                err95_cm=e95, thr_end=round(float(tr.thr), 1), passed=bool(ok),
                light=dict(getattr(tr, "light_log", {})))


def setup():
    """The E02 simulator's overhead camera and its true camera model (tools/experiment)."""
    import os
    import sys
    import tempfile
    here = os.path.dirname(os.path.abspath(__file__))
    for p in (os.path.join(here, "..", "experiment", "tests"), os.path.join(here, "..", "experiment")):
        if os.path.abspath(p) not in sys.path:
            sys.path.insert(0, os.path.abspath(p))
    import e02_testkit  # noqa: F401  (sets the import paths)
    import e02_camera as CAM
    import e02_multitrack as MT
    from test_e02_runner import FakeRobot, FakeWorld, sim_camera
    w = FakeWorld()
    sc = sim_camera(w)
    cam = CAM.load_camera(sc.true_camera_model(os.path.join(tempfile.mkdtemp(), "true.json")))
    return w, sc, cam, MT, FakeRobot


def main(argv=None):
    import json
    import sys
    argv = sys.argv[1:] if argv is None else argv
    out = argv[0] if argv else ""
    w, sc, cam, MT, FakeRobot = setup()
    rows = []
    for name in CASES:
        for adapt in (False, True):
            r = run_case(name, w, sc, cam, MT, FakeRobot, adapt=adapt)
            rows.append(r)
            print("%-13s %-22s seen %s %%  longest unseen %s s  %s" % (
                name, "light re-learned (e25)" if adapt else "before e25", r["seen_pct"], r["longest_unseen_s"],
                "PASS" if r["passed"] else "FAIL"), flush=True)
    if out:
        with open(out, "w") as f:
            json.dump(dict(version=VERSION, pass_seen_pct=PASS_SEEN_PCT, pass_unseen_s=PASS_UNSEEN_S, rows=rows), f,
                      indent=1)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
