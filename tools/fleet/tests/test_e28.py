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
       "MIRLT_STEADY_SAVE", "MIRLT_TILT_HEADING", "MIRLT_STEADY_PIECE", "MIRLT_ID_SIG_TURNED", "MIRLT_MOTION_SIGN"]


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


# -- 2: the worse of belief and camera near an edge ---------------------------------------------------------------------
def _wrong_own(c, name="Left", belief=(30.0, 60.0), cam=(10.0, 60.0), th=180.0):
    """r believes it is at belief (its accepted fix and own pose there); the camera's last two sightings (refused: the
    identity guard holds them back beyond 15 cm) put it at cam."""
    r = c.R[name]
    _own(c, name, 1.0, belief[0], belief[1], th)
    c.on_fix(name, 1.0, belief[0], belief[1])
    _own(c, name, 1.5, belief[0], belief[1], th)
    r.idh = [(1.3, cam[0], cam[1], belief[0], belief[1]), (1.45, cam[0] + 0.2, cam[1], belief[0], belief[1])]
    c.t = 1.5
    return r


def test_alt_spot_is_the_cameras_refused_sighting():
    c, out, logs = _ctrl()
    r = _wrong_own(c)
    q = c.alt_spot(r)
    assert q is not None and abs(q[0] - 10.2) < 0.5 and abs(q[1] - 60.0) < 0.5


def test_a_move_toward_the_side_safe_by_belief_but_not_by_the_camera_is_refused(monkeypatch):
    c, out, logs = _ctrl()
    r = _wrong_own(c)
    tr = FC.Traj.move(c.t, (30.0, 60.0), 180.0, 0.0, 12.0, 5.0)
    assert c.edge_ok_one(r, tr, 5.0)                       # by its belief alone: fine (ends 18 cm from the side)
    assert not c.edge_ok(r, tr, 5.0)                       # at the camera's spot it would end 2 cm OVER the side
    assert c.counts.get("edge_worse_refused") == 1
    tr_in = FC.Traj.move(c.t, (30.0, 60.0), 0.0, 0.0, 12.0, 5.0)
    assert c.edge_ok(r, tr_in, 5.0)                        # inward: fine at both
    monkeypatch.setattr(FC, "EDGE_WORSE", False)
    assert c.edge_ok(r, tr, 5.0)                           # belief: e26d


def test_far_from_every_edge_the_camera_spot_changes_nothing():
    c, out, logs = _ctrl()
    r = _wrong_own(c, belief=(60.0, 60.0), cam=(70.0, 60.0))
    tr = FC.Traj.move(c.t, (60.0, 60.0), 0.0, 0.0, 10.0, 5.0)
    assert c.edge_ok(r, tr, 5.0) and not c.counts.get("edge_worse_refused")


def test_settle_test_move_near_an_edge_goes_inward_at_both_places():
    c, out, logs = _ctrl()
    r = _wrong_own(c, belief=(30.0, 60.0), cam=(10.0, 60.0), th=0.0)     # facing inward (+x)
    q = c.settle_due(r)
    assert q is not None
    out.clear()
    assert c.settle_start(r, q)
    drives = [t_ for _, t_ in out if " D " in t_]
    assert drives and r.move is not None and r.move["kind"] == "outback"   # out (sent), back (queued on the Pi)
    a = drives[0].split()
    x0, x1 = float(a[3]), float(a[5])
    # the out leg goes inward (+x): further from x = 0 at its belief and at the camera's spot alike
    assert x1 > x0
    assert r.proof is not None and r.proof.get("settle")


def test_settle_proof_that_does_not_move_with_it_rejects_the_camera_spot():
    c, out, logs = _ctrl()
    r = _wrong_own(c, belief=(30.0, 60.0), cam=(10.0, 60.0), th=0.0)
    q = c.settle_due(r)
    c.settle_start(r, q)
    pf = r.proof
    # its own pose goes out 3 cm and back; the camera's spot stays at (10, 60)
    for k in range(40):
        t = pf["t0"] + 0.1 * (k + 1)
        dx = 3.0 * (1 - abs(1 - k / 20.0))
        _own(c, "Left", t, 30.0 + dx, 60.0, 0.0)
        r.proof = pf if r.__dict__.get("proof") is not None else None
        if r.proof is None:
            break
        c.proof_watch(r, t, 10.0, 60.0)
    c.t = pf["t0"] + pf["win"] + 1.0
    if r.__dict__.get("proof") is not None:
        c.proof_watch(r, c.t, 10.0, 60.0)
    assert r.__dict__.get("alt_reject") is not None
    assert c.alt_spot(r) is None


# -- 3: rescue moves never end nearer a side within the margin ---------------------------------------------------------
def test_rescue_loss_counts_the_worst_estimate_within_the_margin():
    c, out, logs = _ctrl()
    r = _wrong_own(c, belief=(30.0, 60.0), cam=(8.0, 60.0), th=180.0)
    # 3 cm toward x = 0: 3 cm nearer at the camera's spot (8 cm from the side, inside the margin)
    assert abs(c.rescue_loss(r, -3.0, 0.0) - 3.0) < 1e-6
    assert c.rescue_loss(r, 3.0, 0.0) < 0.0                   # inward: further in at every estimate
    assert c.rescue_loss(r, 0.0, 3.0) <= 0.0                  # along the side: no nearer


def test_rescue_out_and_back_goes_out_inward_near_a_side():
    c, out, logs = _ctrl()
    r = _wrong_own(c, belief=(10.0, 60.0), cam=(10.0, 60.0), th=180.0)    # facing the x = 0 side, 10 cm from it
    r.idh = []
    r.lost = None
    out.clear()
    rung = c.rescue_nudge(r, c.pos(r), 180.0, dict(n=1))
    assert rung is not None
    d = [t_ for _, t_ in out if " D " in t_][0].split()
    x0, x1, rev = float(d[3]), float(d[5]), d[9] == "1"
    assert x1 > x0 and rev                                    # the out leg backs away from the side


def test_rescue_walk_adds_up_and_the_next_rung_steps_back_inward():
    c, out, logs = _ctrl()
    r = c.R["Left"]
    _own(c, "Left", 1.0, 30.0, 10.0, 0.0)
    c.on_fix("Left", 1.0, 30.0, 10.0)
    mv = dict(kind="rescue out-and-back", t0=1.0)
    for k in range(6):                                        # each one ends 0.6 cm nearer the y = 0 side (camera)
        t = 2.0 + k
        _own(c, "Left", t, 30.0, 10.0 - 0.6 * (k + 1), 0.0)
        c.on_fix("Left", t, 30.0, 10.0 - 0.6 * (k + 1))
        mv["t0"] = t - 0.5
        c.rescue_walk(r, mv)
    assert r.walk_cm > 3.0
    out.clear()
    rung = c.rescue_unwalk(r, c.pos(r), 90.0)                 # facing +y (inward)
    assert rung is not None and rung.startswith("w:")
    d = [t_ for _, t_ in out if " D " in t_][0].split()
    assert float(d[6]) > float(d[4])                          # it ends further from y = 0
    assert r.walk_cm == 0.0


def test_rescue_edge_old_way_switch(monkeypatch):
    monkeypatch.setattr(FC, "RESCUE_EDGE", False)
    c, out, logs = _ctrl()
    r = c.R["Left"]
    _own(c, "Left", 1.0, 30.0, 10.0, 0.0)
    c.on_fix("Left", 1.0, 30.0, 10.0)
    c.rescue_walk(r, dict(kind="rescue out-and-back", t0=0.5))
    assert r.__dict__.get("walk_cm") is None


# -- 4: a hung robot keeps making small tries --------------------------------------------------------------------------
def test_side_low_hang_ranks_the_line_toward_the_board_first():
    c, out, logs = _ctrl()
    r = c.R["Left"]
    for k in range(60):
        c.on_raw("Left", 0.02 * k, 0.0, 0.0, 0.0)
    for k in range(10):
        c.on_raw("Left", 1.3 + 0.05 * k, 10.0, 3.5, 0.0)     # 5 Dec Right: roll 10, pitch 3-4: its LEFT side low
    c.t = 1.8
    ranked = c.hung_tries_ranked(r)
    best = ranked[0][1]
    assert best.endswith("_right"), ranked                    # the board is to its right: a line that works that side
    assert ranked[-1][1].endswith("_left")


def test_just_tilted_ranks_by_its_tilted_rows_not_the_level_ones_before():
    # (e28 b; carry_edge seed 1) a forward drive tilted it nose-low; 0.15 s later its last second is mostly level rows:
    # low_end is None, but the small tries must not go forward (the no-reading order sent it over the edge)
    c, out, logs = _ctrl()
    r = c.R["Left"]
    for k in range(60):
        c.on_raw("Left", 0.02 * k, 0.0, 0.0, 0.0)
    for k in range(4):
        c.on_raw("Left", 1.3 + 0.1 * k, 0.0, 0.0, 0.0)
    c.on_raw("Left", 1.75, 0.5, 5.0 / FC.PITCH_NOSE_UP * -1.0, 0.0)     # its nose 5 deg low
    c.t = 1.8
    assert c.low_end(r) is None                     # diluted by the level rows
    ranked = c.hung_tries_ranked(r)
    assert ranked[0][1].startswith("reverse"), ranked
    assert all(not q[1].startswith("forward") for q in ranked[:3]), ranked


def test_side_low_with_no_real_pitch_takes_fore_aft_from_what_tilted_it():
    # (e28 b; carry_edge seed 3) right side low, pitch 0.2 deg (jitter): a forward drive tilted it, so its front is over
    c, out, logs = _ctrl()
    r = c.R["Left"]
    for k in range(60):
        c.on_raw("Left", 0.02 * k, 0.0, 0.0, 0.0)
    for k in range(10):
        c.on_raw("Left", 1.3 + 0.05 * k, -6.6 / FC.ROLL_LEFT_LOW, -0.2 / FC.PITCH_NOSE_UP, 0.0)
    c.t = 1.8
    r.tilt_cause = "forward"
    assert c.hung_tries_ranked(r)[0][1] == "reverse_left", c.hung_tries_ranked(r)


def test_no_tilt_reading_ranks_away_from_what_tilted_it():
    c, out, logs = _ctrl()
    r = c.R["Left"]
    c.t = 5.0
    r.tilt_cause = "forward"
    assert c.hung_tries_ranked(r)[0][1].startswith("reverse")
    r.tilt_cause = "reverse"
    assert c.hung_tries_ranked(r)[0][1].startswith("forward")


def test_hung_robot_with_no_safe_try_still_sends_one_small_try():
    c, out, logs = _ctrl()
    r = c.R["Left"]
    _own(c, "Left", 1.0, 3.0, 60.0, 90.0)
    c.on_fix("Left", 1.0, 3.0, 60.0)
    for k in range(60):
        c.on_raw("Left", 0.02 * k, 0.0, 0.0, 0.0)
    for k in range(10):
        c.on_raw("Left", 1.3 + 0.05 * k, 10.0, 3.5, 0.0)
    c.t = 1.8
    r.mode = "idle"
    rc = dict(n=1)
    out.clear()
    assert c.hung_small_try(r, rc)
    assert any(t_.startswith("set tilt_stop_deg") for _, t_ in out)
    assert r.move is not None and r.move["kind"].startswith("recover:small:")
    assert rc["small_tried"] == [r.move["kind"].split(":")[-1]]


def test_hung_tries_off_is_the_hold(monkeypatch):
    src = open(os.path.join(FLEET, "freeroam_core.py")).read()
    assert "if HUNG_TRIES and self.hung_small_try(r, rc):" in src
    monkeypatch.setattr(FC, "HUNG_TRIES", False)
    assert not FC.HUNG_TRIES


# -- 5: the tilt escape's settings are sent at every start ---------------------------------------------------------------
def test_tilt_escape_sent_with_a_derived_cap():
    import observe as OB
    cmds = OB.tilt_param_commands()
    assert "set tilt_escape_edge 1" in cmds
    cap = OB.tilt_escape_cm()
    assert 6.0 < cap < 8.5 and ("set tilt_escape_cm %.1f" % cap) in cmds
    fw = open(os.path.join(REPO, "firmware", "home_lab", "home_lab.ino")).read().split("\n")
    assert fw[44].startswith('#define FW_VERSION "2026-12-')                 # line 45 (Nick's check)
    assert fw[44].split('"')[1] >= "2026-12-09e28"                           # (e29) e28 or newer (2026-12-10e29)


# -- 7: the heading check through a hung neighbour -------------------------------------------------------------------
def test_heading_check_runs_beside_a_standing_neighbour_with_a_shorter_crawl():
    c, out, logs = _ctrl(("Left", "Center"))
    _own(c, "Center", 1.0, 80.0, 97.0, 0.0)
    c.on_fix("Center", 1.0, 80.0, 97.0)
    le = c.R["Left"]
    for k in range(6):
        _own(c, "Left", 1.0 + 0.2 * k, 60.0, 97.0, 0.0)
        c.on_fix("Left", 1.0 + 0.2 * k, 60.0, 97.0)
        _own(c, "Center", 1.0 + 0.2 * k, 80.0, 97.0, 0.0)
        c.on_fix("Center", 1.0 + 0.2 * k, 80.0, 97.0)
    le.hd_confirm = dict(t=1.0, why="test: heading in doubt", tries=0, stage=None, t_idle=1.0)
    c.t = 2.2
    out.clear()
    c.heading_confirm_step(le)
    assert le.hd_confirm.get("stage") == "crawl", le.hd_confirm
    assert c.counts.get("hd_confirm_short") == 1


# -- 6: the planner's reservations built as arrays give the same numbers -----------------------------------------------
def test_curve_traj_vectorised_equals_the_row_loop():
    import random
    rng = random.Random(3)
    for _ in range(50):
        segs = [(rng.uniform(10, 100), rng.uniform(10, 100), rng.uniform(-180, 180), rng.choice([0.0, 0.03, -0.05]),
                 rng.uniform(3, 30), rng.uniform(2, 11)) for _ in range(rng.randint(1, 4))]
        for tail in (True, False):
            a = FC.curve_traj(5.0, segs, rng.choice([1, -1]), 2.0, 0.1, 0.3, tail)
            b = FC.curve_traj_rows(5.0, segs, a.side, 2.0, 0.1, 0.3, tail)
            for k in ("lo", "hi", "x", "y", "m", "sl"):
                assert len(getattr(a, k)) == len(getattr(b, k))
                assert max(abs(float(p) - float(q)) for p, q in zip(getattr(a, k), getattr(b, k))) < 1e-9
            assert a.end == b.end and a.h_end == b.h_end and a.t_end == b.t_end


def test_counted_wheels_between_two_times_prorate_the_straddling_rows():
    buf = [(0.0, 0.0, 0, 0), (0.1, 1.0, 0, 0), (0.2, 1.0, 0, 0), (0.3, 1.0, 0, 0), (0.45, 3.0, 0, 0)]
    assert abs(FC.Controller.steady_counted(buf, 0.05, 0.3) - 2.5) < 1e-9
    assert abs(FC.Controller.steady_counted(buf, 0.0, 0.35) - 4.0) < 1e-9


def test_a_piece_is_measured_on_its_own_pose_between_its_own_follow_rows(monkeypatch):
    monkeypatch.setattr(FC, "STEADY_LEARN", True)
    monkeypatch.setattr(FC, "STEADY_PIECE_FOLLOW", True)
    c, out, logs = _ctrl()
    r = c.R["Left"]
    seen = []
    monkeypatch.setattr(c, "steady_piece_ratio", lambda r_, L, cnt: seen.append((L, cnt)))
    monkeypatch.setattr(c, "steady_gate", lambda r_: None)
    for k in range(30):           # FOLLOW 10 a second, 10 cm/s straight along x; step 7 runs from 1.0 to 2.0 s
        t = 0.1 * k
        c.t = t
        c.on_follow("Left", t, "drive", 20.0 + 10.0 * t, 50.0, 0.0, 7 if 1.0 <= t < 1.95 else 0)
    c.steady_piece(r, dict(kind="curve", L=10.0, drive_id=7))       # its report after its span closed
    assert seen and abs(seen[0][1] - 10.0) < 0.6, seen
    seen.clear()
    for k in range(30, 50):       # a report before its span closes waits for it; a quarter circle of radius 10
        t = 0.1 * k
        c.t = t
        if k == 41:
            c.steady_piece(r, dict(kind="curve", L=5.0, drive_id=8))
            assert not seen
        u = min(max(t - 3.45, 0.0), 0.9) / 0.9 * math.pi / 2       # 3.45-4.35 s: 90 deg, arc 15.7 cm
        c.on_follow("Left", t, "drive", 60.0 + 10.0 * math.sin(u), 60.0 - 10.0 * math.cos(u), math.degrees(u),
                    8 if 3.5 <= t < 4.35 else 0)
    assert seen and seen[0][0] == 5.0 and abs(seen[0][1] - 15.7) < 1.0, seen

def test_a_hang_beside_an_edge_doubts_a_heading_its_low_end_contradicts(monkeypatch):
    monkeypatch.setattr(FC, "TILT_HEADING", True)
    # (e28 b; carry_edge seed 2) hung 2 cm from the y = 0 edge, right side low: its heading must be about 0 deg; its own
    # says 45: unknown, so the heading-judged tries wait and the tilt decides
    c, out, logs = _ctrl()
    r = c.R["Left"]
    _own(c, "Left", 1.0, 50.0, 2.0, 45.0)
    for k in range(60):
        c.on_raw("Left", 0.02 * k, 0.0, 0.0, 0.0)
    for k in range(10):
        c.on_raw("Left", 1.3 + 0.05 * k, -6.6 / FC.ROLL_LEFT_LOW, 0.0, 0.0)
    c.t = 1.8
    h = c.tilt_heading_check(r, (50.0, 2.0))
    assert h is not None and abs(FC.wrap180(h)) < 1.0
    assert r.head_unknown is not None
    r.head_unknown = None
    _own(c, "Left", 1.9, 50.0, 2.0, 10.0)                           # within the tolerance: believed
    c.t = 2.0
    c.tilt_heading_check(r, (50.0, 2.0))
    assert r.head_unknown is None
    assert c.tilt_heading_check(r, (50.0, 40.0)) is None            # far from every edge: a hang says nothing


def test_the_leg_it_is_on_comes_from_its_own_track():
    c, out, logs = _ctrl()
    r = c.R["Left"]
    for k in range(6):                                  # heading 90, its own pose going DOWN in y: a back leg
        _own(c, "Left", 1.0 + 0.1 * k, 50.0, 60.0 - 0.5 * k, 90.0)
    assert c.own_sign(r, 1) == -1
    for k in range(6):
        _own(c, "Left", 2.0 + 0.1 * k, 50.0, 57.5, 90.0)   # standing: the move's flag
    assert c.own_sign(r, 1) == 1
