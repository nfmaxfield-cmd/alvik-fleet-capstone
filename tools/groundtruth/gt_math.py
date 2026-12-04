#!/usr/bin/env python3
"""Ground-truth tests, the arithmetic (MIRLT, 2026-12-04): where the tape goes, what the three tape readings mean,
and Borenstein and Feng's UMBmark results. No robots, no camera, no files: gt_run.py and gt_analyze.py use it.

Version / changelog
  gt_math-2026-12-04a   first version (tape layout from the board and the measured stopping and blind-drift numbers;
                        corner readings <-> pose; UMBmark: centres of gravity, E_max,syst, alpha, beta, E_b, E_d, and
                        their reading when the turns are made on the gyro)

Frames. The MARK frame is the robot's own start: origin at the robot's middle as it stands on the start mark, x the way
it faces, y to its left, heading 0, turning left positive (the firmware's follow frame after `fpose 0 0 0`).

Reference: J. Borenstein and L. Feng, "Measurement and correction of systematic odometry errors in mobile robots",
IEEE Trans. Robotics and Automation 12(6), 1996 (UMBmark).
"""
import math
import os
import sys

VERSION = "gt_math-2026-12-04a"

HERE = os.path.dirname(os.path.abspath(__file__))
FLEET = os.path.join(os.path.dirname(HERE), "fleet")

# ------------------------------------------------------------------------------------------------ numbers
BODY_L_CM = 9.5           # the robot's body, front face to back face (tools/fleet maps: robot length_cm). Assumed, not
BODY_W_CM = 9.5           # re-measured for this test: --body L,W on the runner if a tape says otherwise
WHEELBASE_CM = 8.9        # nominal distance between the wheels (Arduino's Alvik data sheet: 89 mm). E_b is a ratio and
                          # does not depend on it; E_d does, weakly
BOARD_CM = 122.0          # the home plywood, 4 x 4 ft (--board on the runner when a tape says otherwise)
BLIND_BASE_CM = 2.0       # MEASURED elsewhere (29 Oct logs; run_plan / freeroam_core): a robot driving on wheels and
BLIND_PER_CM = 0.07       # gyro alone is off by up to 2 cm + 0.07 cm per cm driven. Used as measured, not chosen here
SIDE_STEP_CM = 5.0        # [chosen] the square's side is rounded DOWN to a multiple of this. DOE: no (a rounding)
TAPE100_CM = 100.0        # the straight test's length (the instructor's 100 cm)
DEFAULT_SPEED_CMS = 10.0  # [chosen] the speed of every drive in these tests: the middle of the fleet's 5-13 cm/s and a
                          # speed the stopping distance was measured at. DOE: yes, if the report wants wheel error
                          # against speed by tape (5 / 10 / 13 cm/s x 5 runs); one speed answers the instructor today
DEFAULT_RUNS = 3          # [chosen] square runs each way per robot (Borenstein used 5). DOE: no; the analysis prints
                          # each cluster's standard error and says when more runs would change the answer


def _stop_numbers():
    """(half diagonal cm, stop-distance function) from tools/fleet/safety_rules.py, the fleet's one measured set;
    the same numbers typed here if that file cannot be loaded (so the arithmetic still runs anywhere)."""
    try:
        if FLEET not in sys.path:
            sys.path.append(FLEET)
        import safety_rules as SR
        return float(SR.HALF_DIAG_CM), SR.stop_cm
    except Exception:  # noqa: BLE001
        table = {5.0: 1.4, 7.5: 2.1, 10.0: 2.0, 13.0: 2.4}
        return 6.72, lambda v=None, leads=None: table.get(float(v or 13.0), 2.4)


def clearance_cm(path_cm, speed=DEFAULT_SPEED_CMS):
    """How far the robot's MIDDLE must stay from a plywood edge after driving path_cm with no camera: its half
    diagonal + the measured stopping distance at this speed + the measured blind error (2 cm + 0.07 cm per cm)."""
    half, stop = _stop_numbers()
    return half + float(stop(speed)) + BLIND_BASE_CM + BLIND_PER_CM * max(0.0, path_cm)


def square_side_cm(board=BOARD_CM, speed=DEFAULT_SPEED_CMS):
    """The largest square side (a multiple of SIDE_STEP_CM) that keeps the clearance on this board. The start is at
    the middle of the board's width; the square goes left for one direction and right for the other, so the tightest
    place is the far side leg, driven after 2 sides, ending after 3: (board - 2 S) / 2 >= clearance(3 S)."""
    s = SIDE_STEP_CM * math.floor(board / 2.0 / SIDE_STEP_CM)
    while s > 0 and (board - 2 * s) / 2.0 < clearance_cm(3 * s, speed):
        s -= SIDE_STEP_CM
    return max(0.0, s)


def layout(board=BOARD_CM, side=None, speed=DEFAULT_SPEED_CMS, body_l=BODY_L_CM, body_w=BODY_W_CM):
    """Where the two tape strips go, in cm on the board, and the room each path keeps. Board frame: Nick stands at
    the NEAR edge looking across the board; u runs along the near edge from its left end, v away from him.
      square mark: a strip parallel to the near edge; the robot stands in front of it facing away from Nick.
      straight mark: a strip square across the diagonal from the near-left corner; the robot faces the far-right one."""
    side = square_side_cm(board, speed) if side is None else float(side)
    hl, hw = body_l / 2.0, body_w / 2.0
    cu, cv = board / 2.0, (board - side) / 2.0                 # the robot's middle on the square mark
    sq_room = min((board - 2 * side) / 2.0, cv)
    diag = board * math.sqrt(2.0)
    d0 = (diag - TAPE100_CM) / 2.0                             # the robot's middle, along the diagonal from the corner
    back = d0 - hl                                             # the strip's robot-side edge, along the diagonal
    return dict(
        board=board, side=side, speed=speed,
        square=dict(strip_from_near_edge=cv - hl, left_tick_from_left_edge=cu - hw, right_tick_from_left_edge=cu + hw,
                    centre=(cu, cv), heading_deg=90.0, room_cm=sq_room, need_cm=clearance_cm(3 * side, speed)),
        straight=dict(along_diagonal_to_strip=back, along_each_edge=back * math.sqrt(2.0),
                      centre=(d0 / math.sqrt(2.0),) * 2, heading_deg=45.0, room_cm=d0 / math.sqrt(2.0),
                      need_cm=clearance_cm(TAPE100_CM, speed)))


def square_steps(side, direction):
    """The square in the mark frame: [(kind, ...)] with ("D", x0, y0, x1, y1, heading) and ("T", heading).
    direction "ccw" = left turns (the square lies to the robot's left), "cw" = right turns."""
    s = 1.0 if direction == "ccw" else -1.0
    pts = [(0.0, 0.0), (side, 0.0), (side, s * side), (0.0, s * side), (0.0, 0.0)]
    heads = [0.0, s * 90.0, 180.0, -s * 90.0]
    steps = []
    for k in range(4):
        steps.append(("D", pts[k][0], pts[k][1], pts[k + 1][0], pts[k + 1][1], heads[k]))
        steps.append(("T", heads[(k + 1) % 4]))
    return steps


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


# ------------------------------------------------------------------------------------------------ tape readings
def pose_from_corners(a, b, c, body_l=BODY_L_CM, body_w=BODY_W_CM):
    """The robot's middle (x forward, y left, cm) and heading (deg, left +) in the mark frame from the three readings:
    a = LEFT back corner, cm in front of the tape's edge (behind it: minus)
    b = RIGHT back corner, cm in front of the tape's edge
    c = LEFT back corner, cm to the RIGHT of its pen mark (to the left: minus)."""
    hl, hw = body_l / 2.0, body_w / 2.0
    th = math.asin(max(-1.0, min(1.0, (b - a) / body_w)))
    x = -hl + a + hl * math.cos(th) + hw * math.sin(th)
    y = hw - c + hl * math.sin(th) - hw * math.cos(th)
    return x, y, math.degrees(th)


def corners_from_pose(x, y, th_deg, body_l=BODY_L_CM, body_w=BODY_W_CM):
    """The three readings a tape would give for this pose (the inverse of pose_from_corners; the simulator's Nick)."""
    hl, hw = body_l / 2.0, body_w / 2.0
    th = math.radians(th_deg)
    lx = x - hl * math.cos(th) - hw * math.sin(th)             # left back corner
    ly = y - hl * math.sin(th) + hw * math.cos(th)
    rx = x - hl * math.cos(th) + hw * math.sin(th)             # right back corner
    return lx + hl, rx + hl, hw - ly


def straight_from_ticks(d_left, d_right, body_l=BODY_L_CM, body_w=BODY_W_CM):
    """The straight test: d_left = from the LEFT pen mark to the LEFT back corner, d_right the same on the right
    (straight-line tape distances). Returns (distance the robot's middle travelled, heading change deg). Sideways
    drift is not measured: 3 cm of it changes the distance by 0.05 cm."""
    th = math.asin(max(-1.0, min(1.0, (d_right - d_left) / body_w)))
    d = (d_left + d_right) / 2.0 + (body_l / 2.0) * (math.cos(th) - 1.0)
    return d, math.degrees(th)


def ticks_from_pose(x, y, th_deg, body_l=BODY_L_CM, body_w=BODY_W_CM):
    """The two straight-line tape distances for this pose (the simulator's Nick)."""
    hl, hw = body_l / 2.0, body_w / 2.0
    th = math.radians(th_deg)
    lx, ly = x - hl * math.cos(th) - hw * math.sin(th), y - hl * math.sin(th) + hw * math.cos(th)
    rx, ry = x - hl * math.cos(th) + hw * math.sin(th), y - hl * math.sin(th) - hw * math.cos(th)
    return math.hypot(lx + hl, ly - hw), math.hypot(rx + hl, ry + hw)


def to_mark_frame(start, pose):
    """A board pose (x, y, heading deg) seen from a start pose on the same board (the simulator's truth -> mark frame)."""
    dx, dy = pose[0] - start[0], pose[1] - start[1]
    t = math.radians(start[2])
    return (dx * math.cos(t) + dy * math.sin(t), -dx * math.sin(t) + dy * math.cos(t), wrap180(pose[2] - start[2]))


# ------------------------------------------------------------------------------------------------ UMBmark
def _mean(v):
    return sum(v) / len(v) if v else float("nan")


def _sd(v):
    if len(v) < 2:
        return float("nan")
    m = _mean(v)
    return math.sqrt(sum((q - m) ** 2 for q in v) / (len(v) - 1))


def cluster(points):
    """Centre of gravity and spread of a cluster of return-position errors [(x, y), ...] (cm)."""
    xs, ys = [p[0] for p in points], [p[1] for p in points]
    cx, cy = _mean(xs), _mean(ys)
    n = len(points)
    dists = [math.hypot(p[0] - cx, p[1] - cy) for p in points]
    sdx, sdy = _sd(xs), _sd(ys)
    return dict(n=n, x=cx, y=cy, r=math.hypot(cx, cy) if n else float("nan"), sd_x=sdx, sd_y=sdy,
                spread=max(dists) if dists else float("nan"),
                se=(math.hypot(sdx, sdy) / math.sqrt(n)) if n >= 2 else float("nan"))


def umbmark(cw, ccw, side, wheelbase=WHEELBASE_CM):
    """Borenstein and Feng's results from the return-position errors of the clockwise and counter-clockwise runs.

    cw, ccw: [(ex, ey), ...] cm in the mark frame, each = where the tape found the robot MINUS where the robot's own
    odometry said it was (Borenstein's epsilon = x_abs - x_calc). side: the square's side L, cm.

    Returns the two centres of gravity, E_max,syst (the larger of their distances from zero), and
      alpha (deg): the heading error made at EVERY corner the same way relative to the turn ("Type A": the robot turns
                   too little, alpha > 0, or too much, alpha < 0, in both directions): wheelbase error, or, when the
                   turns are made on the gyro, gyro scale error;
      beta (deg):  the heading error picked up along EVERY side in the same rotational sense whichever way the square
                   is driven ("Type B"; beta > 0 = the path bends to the LEFT): unequal wheel diameters, or, when
                   the heading is held on the gyro, gyro drift;
      E_b = 90 / (90 - alpha): real wheelbase / nominal wheelbase (wheel-turn squares), which is also
            commanded turn / real turn, so a gyro's scale needs multiplying by 1 / E_b (gyro squares);
      E_d = (R + b/2) / (R - b/2) with R = (L/2) / sin(beta/2): right wheel diameter / left wheel diameter.
    alpha and beta are each worked out twice, from the x and from the y coordinates; the two should agree, and their
    difference is reported (a large one says the two-error model does not fit the data).
    With the square on the robot's left for ccw and on its right for cw, for small angles (Borenstein's equations, and
    checked in tests/test_gt_math.py against model_return below, a wheel-by-wheel model with known E_b and E_d):
        x_cw = -2L(alpha + beta)   x_ccw = -2L(alpha - beta)   y_cw = -2L(alpha + beta)   y_ccw = 2L(alpha - beta)"""
    c1, c2 = cluster(cw), cluster(ccw)
    out = dict(cw=c1, ccw=c2, side=side, wheelbase=wheelbase)
    if not (c1["n"] and c2["n"]):
        return out
    L = float(side)
    ax = (c1["x"] + c2["x"]) / (-4.0 * L)
    bx = (c1["x"] - c2["x"]) / (-4.0 * L)
    ay = (c1["y"] - c2["y"]) / (-4.0 * L)
    by = (c1["y"] + c2["y"]) / (-4.0 * L)
    alpha, beta = ax, bx                       # Borenstein uses the x pair; the y pair is the cross-check
    e_b = (math.pi / 2) / (math.pi / 2 - alpha)
    if abs(beta) > 1e-9:
        R = (L / 2.0) / math.sin(beta / 2.0)
        e_d = (R + wheelbase / 2.0) / (R - wheelbase / 2.0)
    else:
        e_d = 1.0
    out.update(e_max_syst=max(c1["r"], c2["r"]), alpha_deg=math.degrees(alpha), beta_deg=math.degrees(beta),
               alpha_y_deg=math.degrees(ay), beta_y_deg=math.degrees(by), e_b=e_b, e_d=e_d,
               wheelbase_real=e_b * wheelbase, gyro_scale_factor=1.0 / e_b)
    return out


def model_return(side, direction, e_b=1.0, e_d=1.0, wheelbase=WHEELBASE_CM, turn_gain=None, drift_deg_per_side=0.0):
    """Where a robot really ends after one open-loop square, in the mark frame, when its odometry believes it is back
    at (0, 0, 0): a wheel-by-wheel model (no small-angle shortcuts) for the tests and the how-to's worked example.
    e_b = real / nominal wheelbase, e_d = right / left wheel diameter (average diameter as nominal).
    turn_gain (gyro squares): real turn / commanded turn instead of the wheels' (straight sides then stay straight
    apart from drift_deg_per_side, a heading creep per side, positive = to the left)."""
    s = 1.0 if direction == "ccw" else -1.0
    cl, cr = 2.0 / (e_d + 1.0), 2.0 / (1.0 / e_d + 1.0)          # each wheel's real travel per nominal cm
    b_real = e_b * wheelbase
    x = y = th = 0.0
    for _ in range(4):
        if turn_gain is None:
            dl, dr = side * cl, side * cr
            dth = (dr - dl) / b_real
        else:
            dl = dr = side
            dth = math.radians(drift_deg_per_side)
        d = (dl + dr) / 2.0
        n = 200
        for _k in range(n):                                      # the curved side in small pieces
            th += dth / n / 2
            x += d / n * math.cos(th)
            y += d / n * math.sin(th)
            th += dth / n / 2
        if turn_gain is None:
            arc = (math.pi / 2) * wheelbase / 2.0                # each wheel's nominal arc for 90 deg
            th += s * (arc * cr + arc * cl) / b_real
        else:
            th += s * (math.pi / 2) * turn_gain
    return x, y, wrap180(math.degrees(th) - s * 360.0)
