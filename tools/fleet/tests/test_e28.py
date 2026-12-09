"""e28 (the home 4-hour run of 5 Dec; Nick 9 Dec 14:10 and 14:18): each fix with a unit test. Offline only (no robot, Pi or
camera). The simulator cases are tools/fleet/e28_cases.py (test_e28_cases.py runs short versions).

  1  slip: wheels that turn while the camera sees the robot stand do not move its belief; a lost robot the camera keeps
     seeing is small for the others' reflex (MIRLT_SLIP_WATCH)
  2  near an edge: plan with the worse of belief and camera; settle it with a tiny test move (MIRLT_EDGE_WORSE,
     MIRLT_EDGE_SETTLE)
  3  rescue moves never end nearer a side within the margin (MIRLT_RESCUE_EDGE)
  4  a hung robot keeps making small tries, side-low hangs included (MIRLT_HUNG_TRIES)
  5  the firmware's tilt escape past its front edge guard is sent and derived (MIRLT_TILT_ESCAPE_EDGE)
  6  the planner's pass profiler (MIRLT_PASS_PROFILE)
  7  the heading check through hazard stops (MIRLT_HEADING_HAZARD)
  A/B the steady-error learner (MIRLT_STEADY_LEARN, MIRLT_STEADY_SAVE)

Changelog: e28-2026-12-09a first version.
"""
import math
import os
import sys

import pytest

FLEET = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.dirname(os.path.dirname(FLEET))
sys.path.insert(0, FLEET)

import freeroam_core as FC       # noqa: E402
import safety_group as SG        # noqa: E402

BOARD = (0.0, 0.0, 122.0, 122.0)
NEW = ["MIRLT_SLIP_WATCH", "MIRLT_EDGE_WORSE", "MIRLT_EDGE_SETTLE", "MIRLT_RESCUE_EDGE", "MIRLT_HUNG_TRIES",
       "MIRLT_TILT_ESCAPE_EDGE", "MIRLT_HEADING_HAZARD", "MIRLT_PASS_PROFILE", "MIRLT_STEADY_LEARN",
       "MIRLT_STEADY_SAVE"]


def _ctrl(names=("Left", "Right")):
    out, logs = [], []
    c = FC.Controller(list(names), BOARD, lambda n, t: out.append((n, t)), lambda tb, row: logs.append((tb, row)))
    c.t = 1.0
    for r in c.R.values():
        r.mode = "idle"                     # started (the free roam's own start sets this)
    return c, out, logs


FC.OB_LEVEL_N = lambda: __import__("observe").LEVEL_N


def _own(c, name, t, x, y, th):
    c.t = t
    c.on_follow(name, t, "idle", x, y, th)


def test_switches_in_the_safety_group_with_the_old_way_one_value_away():
    doc = open(os.path.join(REPO, "docs", "how-to", "safety-group.md")).read()
    for k in NEW:
        assert k in SG.DEFAULT and SG.OLD[k] != SG.DEFAULT[k], k
        assert k in doc, "regenerate docs/how-to/safety-group.md"


# -- 1: slip --------------------------------------------------------------------------------------------------------
def _hung_and_seen(c, name="Left", spot=(5.0, 92.0), wheels_cm_s=5.0, secs=3.0, tilt=True):
    """r stands at spot (camera), its own pose there too; then its wheels drive +x at wheels_cm_s while the camera keeps
    seeing it at spot, tilted (its RAW rows) when tilt."""
    r = c.R[name]
    _own(c, name, 1.0, spot[0], spot[1], 0.0)
    c.on_fix(name, 1.0, spot[0], spot[1])
    if tilt:
        r.__dict__.pop("twatch", None)
        for k in range(FC.OB_LEVEL_N() + 2):
            c.on_raw(name, 0.4 + 0.02 * k, 0.4, -0.6, 0.0)         # its level (50 rows a second)
    t = 1.2
    x = spot[0]
    while t < 1.2 + secs:
        t += 0.1
        x += wheels_cm_s * 0.1
        if tilt:
            c.on_raw(name, t, 0.4 - 6.4, -0.6 - 12.3, wheels_cm_s)  # tail low (pitch -12.3 from level)
        _own(c, name, t, x, spot[1], 0.0)
        if int(round(t * 10)) % 3 == 0:
            c.on_fix(name, t, spot[0] + 0.2, spot[1] - 0.1)
    return r, x


def test_slip_wheels_turning_while_seen_standing_do_not_move_the_belief():
    c, out, logs = _ctrl()
    r, x_own = _hung_and_seen(c)
    assert r.__dict__.get("slip") is not None, "a slip should be seen"
    p = c.pos(r)
    assert math.hypot(p[0] - 5.2, p[1] - 91.9) < 1.5, p           # the belief stays at the camera's spot
    assert any(t_.startswith("fpose 5.20 91.90") for _, t_ in out)   # its pose set to the camera's spot as it is
    assert r.lost is None
    assert c.counts.get("slips_seen", 0) == 1


def test_slip_off_is_e26d(monkeypatch):
    monkeypatch.setattr(FC, "SLIP_WATCH", False)
    c, out, logs = _ctrl()
    r, x_own = _hung_and_seen(c)
    assert r.__dict__.get("slip") is None


def test_no_slip_without_a_sign_of_its_own():
    c, out, logs = _ctrl()
    r, _ = _hung_and_seen(c, tilt=False)
    assert r.__dict__.get("slip") is None                      # an identity question, as before (not a slip)


def test_slip_finds_a_lost_robot_where_the_camera_has_it():
    c, out, logs = _ctrl()
    r = c.R["Left"]
    _own(c, "Left", 1.0, 5.0, 92.0, 0.0)
    c.on_fix("Left", 1.0, 5.0, 92.0)
    for k in range(FC.OB_LEVEL_N() + 2):
        c.on_raw("Left", 0.4 + 0.02 * k, 0.4, -0.6, 0.0)
    c.start_lost(r, "test: the camera's spot jumped")
    r.bubble = 97.0
    t, x = 1.2, 5.0
    while t < 4.5:
        t += 0.1
        x += 0.5
        c.on_raw("Left", t, 0.4 - 6.4, -0.6 - 12.3, 5.0)
        _own(c, "Left", t, x, 92.0, 0.0)
        if int(round(t * 10)) % 3 == 0:
            c.on_fix("Left", t, 5.1, 92.1)
    assert r.lost is None and r.bubble == 0.0
    assert any(tb == "lost" for tb, _ in logs)


def test_a_lost_robot_the_camera_keeps_seeing_is_small_for_the_reflex():
    c, out, logs = _ctrl(("Left", "Right", "Center"))
    ce = c.R["Center"]
    _own(c, "Center", 1.0, 145.0, 155.0, 0.0)
    _own(c, "Left", 1.0, 60.0, 60.0, 0.0)
    c.on_fix("Left", 1.0, 60.0, 60.0)
    _own(c, "Right", 1.0, 100.0, 30.0, 0.0)
    c.on_fix("Right", 1.0, 100.0, 30.0)
    c.start_lost(ce, "test")
    ce.bubble = 97.0
    assert c.reflex_bubble(ce) == 97.0                          # nothing seen yet: its whole bubble
    ce.idh = [(1.0 + 0.2 * k, 5.0 + 0.1 * (k % 2), 90.0, None, None) for k in range(5)]
    c.t = 2.0
    assert c.seen_spot(ce) is not None
    assert c.reflex_bubble(ce) <= FC.REACQUIRE_MAX_CM
    assert c.need(c.R["Left"], ce) < 30.0


def test_seen_spot_refused_beside_another_robot():
    c, out, logs = _ctrl(("Left", "Right"))
    _own(c, "Right", 1.0, 8.0, 90.0, 0.0)
    c.on_fix("Right", 1.0, 8.0, 90.0)
    le = c.R["Left"]
    le.idh = [(1.0 + 0.2 * k, 5.0, 90.0, None, None) for k in range(5)]
    c.t = 2.0
    assert c.seen_spot(le) is None
