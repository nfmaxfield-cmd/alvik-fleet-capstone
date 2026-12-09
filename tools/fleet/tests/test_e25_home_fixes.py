"""e25 (the home free roam of 4 Dec 2026; Nick's decisions D1-D3 and the ranked fix list): tilt recovery by the low
end with no 9 deg cap, every pose set through the identity guard, the identity light, the joint assignment and parting
a touching pair, no turn on the spot where a corner can reach the edge, doubt / shapes / ladder waits bounded, a
revoke only on wheel travel, the planner's pass, the watchdog stretched to a slow pass, the report weighted by time,
the firmware's tilt and look rules (host-compiled), and the simulator cases with their pass marks. Offline only.

Changelog: e25-2026-12-04a first version.
"""
import json
import math
import os
import subprocess
import sys

import numpy as np
import pytest

FLEET = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.dirname(os.path.dirname(FLEET))
sys.path.insert(0, FLEET)

import error_shape as ES         # noqa: E402
import e26_old                  # noqa: E402  (e26)
import freeroam_core as FC       # noqa: E402
import safety_group as SG        # noqa: E402
import tracking_layer as TL      # noqa: E402

BOARD = (0.0, 0.0, 122.0, 122.0)


def _ctrl(names=("A", "B")):
    out, logs = [], []
    c = FC.Controller(list(names), BOARD, lambda n, t: out.append((n, t)), lambda tb, row: logs.append((tb, row)))
    c.t = 1.0
    return c, out, logs


def _place(c, n, x, y, th, t=1.0, lost=False):
    r = c.R[n]
    c.on_follow(n, t - 0.2, "idle", x, y, th)
    c.on_follow(n, t, "idle", x, y, th)
    r.cam = (t, x, y, None)
    r.cam_arr = t
    r.mode = "idle"
    if lost:
        c.t = t
        c.start_lost(r, "test")
    return r


def _case(case, seed=1, fw="2026-11-05d", env=None, hours=None):
    """One simulator case in its own process (the switches are read when the modules load)."""
    e = dict(os.environ)
    e.update(env or {})
    out = os.path.join(os.environ.get("TMPDIR", "/tmp"), "e25t-%d" % os.getpid())
    cmd = [sys.executable, os.path.join(FLEET, "e25_cases.py"), "run", case, "--seed", str(seed), "--fw", fw, "--out",
           out, "--tag", "_" + "".join(sorted((env or {}).values())) + fw[-3:]]
    if hours:
        cmd += ["--hours", str(hours)]
    p = subprocess.run(cmd, capture_output=True, text=True, env=e, timeout=600)
    assert p.returncode == 0, p.stderr[-800:]
    f = os.path.join(out, "%s_%s%s-%d.json" % (case, "".join(sorted((env or {}).values())), fw[-3:], seed))
    return json.load(open(f))


# ---------------------------------------------------------------------------------------------- fix 3: tilt recovery
def _level_then(c, n, roll, pitch):
    for k in range(40):
        c.on_raw(n, 0.02 * k, 0.4, -0.6, 0.0)
    c.t = 2.0
    for k in range(6):
        c.on_raw(n, 1.5 + 0.1 * k, 0.4 + roll, -0.6 + pitch, 0.0)


def test_the_low_end_is_read_from_its_own_pitch_and_roll():
    c, _, _ = _ctrl()
    r = _place(c, "A", 4.0, 60.0, 0.0)
    _level_then(c, "A", 5.5, -9.3)                    # the 4 Dec hang: nose up 9.3 (pitch reads negative), roll 5.5
    le = c.low_end(r)
    assert le is not None and le[0] < -0.5, "its tail is the low end"
    assert abs(le[2] - math.hypot(9.3, 5.5)) < 0.3
    c2, _, _ = _ctrl()
    r2 = _place(c2, "A", 4.0, 60.0, 180.0)
    _level_then(c2, "A", 0.0, 9.5)
    assert c2.low_end(r2)[0] > 0.5, "nose low"
    c3, _, _ = _ctrl()
    r3 = _place(c3, "A", 60.0, 60.0, 0.0)
    _level_then(c3, "A", 0.3, 0.2)
    assert c3.low_end(r3) is None, "level: no low end"


def test_the_tilt_stop_is_raised_to_the_measured_hang_with_no_9_deg_cap():
    c, _, _ = _ctrl()
    r = _place(c, "A", 4.0, 60.0, 0.0)
    _level_then(c, "A", 5.5, -11.3)
    lim, raise_to = c.tilt_raise(r)
    assert raise_to == pytest.approx(11.3 + FC.SR.RECOVER_TILT_MARGIN_DEG, abs=0.3) and raise_to > 9.0
    assert FC.TILT_RAISE_MEASURED and SG.DEFAULT["MIRLT_TILT_RAISE"] == "measured"


def test_a_recovery_move_may_leave_a_keep_out_and_does_not_count_its_own_tilt_event():
    c, _, _ = _ctrl()
    r = _place(c, "A", 4.0, 60.0, 0.0)
    c.t = 10.0
    # the keep-out this tilt just placed 4.7 cm behind it, and an edge-guard one from 3 minutes before
    c.keepouts.append(dict(x=-0.7, y=60.0, r=8.0, t=10.0, robot="A", src="tilt", owner=None))
    c.keepouts.append(dict(x=1.0, y=58.0, r=8.0, t=-170.0, robot="A", src="edge guard", owner=None))
    tr = FC.Traj.move(10.2, (4.0, 60.0), 0.0, 0.0, 8.0, FC.BACK_V, m0=c.margin0(r))
    assert not c.keepout_ok(r, tr), "the e19 rule refused it: it does not END clear (4 Dec round 1)"
    assert c.recover_keepout_ok(r, tr, 10.0), "e25: it only drives away from them"
    back = FC.Traj.move(10.2, (4.0, 60.0), 180.0, 0.0, 3.0, FC.BACK_V, m0=c.margin0(r))
    assert not c.recover_keepout_ok(r, back, 10.0), "toward the older keep-out: still refused"


@pytest.mark.parametrize("end,deg", [("tail", 11.5), ("nose", 9.5), ("corner", 6.5)])
def test_a_hung_robot_is_level_again_in_under_20_s_on_the_firmware_the_home_robots_run_now(end, deg):
    # (e27) firmware 2026-11-05d no longer starts with the defaults (MIRLT_OLD_FW=refuse); under its fallback the edge
    # margin is e08's, as here. The e27 margin on firmware 2026-12-04e25: the gate runs (tip cases, e27 report)
    r = _case("tip_%s_%s" % (end, deg), 1, "2026-11-05d", env={"MIRLT_FALL_RISK": "hand"})
    assert r["pass"], r["why"]


def test_the_4_dec_deadlock_behind_the_switches():
    """Tail out at 11.5 deg with the old rules (no low-end drive, the 9 deg cap): never level, as on 4 Dec."""
    r = _case("tip_tail_11.5", 1, "2026-11-05d", env={"MIRLT_TILT_LOW_END": "0", "MIRLT_TILT_RAISE": "cap9"})
    assert r["pass"] is False and r["level_t"] is None, r["why"]


def test_firmware_tilt_and_look_rules_host_compiled():
    for sh in ("tilt_test.sh", "look_test.sh"):
        p = subprocess.run(["sh", os.path.join(REPO, "tools", "fwcheck", sh)], capture_output=True, text=True)
        assert p.returncode == 0 and "all ok" in p.stdout, p.stdout[-600:] + p.stderr[-300:]
    p = subprocess.run(["sh", os.path.join(REPO, "tools", "fwcheck", "check.sh")], capture_output=True, text=True)
    assert p.stdout.strip() == "", p.stdout[:600]
    ino = open(os.path.join(REPO, "firmware", "home_lab", "home_lab.ino")).read()
    import re as _re      # (e28) any firmware from E25_FW on (it was pinned to e25 and failed since e26d)
    assert _re.search(r'#define FW_VERSION "([^"]+)"', ino).group(1) >= FC.E25_FW


# ------------------------------------------------------------------------------------ fix 1: every pose set is guarded
def test_no_pose_is_set_onto_another_robots_body():
    c, out, logs = _ctrl()
    a = _place(c, "A", 40.0, 60.0, 0.0)
    _place(c, "B", 90.0, 60.0, 0.0)
    n0 = len(out)
    assert c.out(a, "fpose 91.00 61.00 0.00 1.00 3.00") is False
    assert not [t for n, t in out[n0:] if t.startswith("fpose")], "nothing was sent"
    assert c.counts.get("pose_set_refused") == 1 and a.__dict__.get("id_unproven") is not None and a.lost is not None
    assert any(tb == "identity" and "on B's body" in row["why"] for tb, row in logs)
    # a small set (the camera's noise) and a proven one pass
    assert c.out(c.R["B"], "fpose 90.50 60.20 0.00 1.00 3.00") is True
    a.id_proof = (c.t, 70.0, 20.0, "identity light")
    assert c.out(a, "fpose 70.00 20.00 0.00 1.00 3.00") is True


def test_moved_while_parked_goes_through_the_guard():
    c, out, logs = _ctrl()
    a = _place(c, "A", 40.0, 60.0, 0.0)
    _place(c, "B", 53.0, 60.0, 0.0)
    # a bump's distance to a free spot: taken
    c.on_parked_moved(dict(robot="A", x=37.0, y=64.0, d_cm=5.0))
    assert any(t.startswith("fpose 37.00 64.00") for n, t in out if n == "A")
    # 06:45:23: "moved 13.2 cm" onto the other robot's spot: not set, its identity is proven first
    n0 = len(out)
    c.on_parked_moved(dict(robot="A", x=53.5, y=60.5, d_cm=13.2))
    assert not [t for n, t in out[n0:] if n == "A" and t.startswith("fpose")]
    assert a.__dict__.get("id_unproven") is not None and c.counts.get("parked_moved_unproven") == 1
    # a hand's distance to a free spot: not believed either (a hand moved it, or it is another robot's sighting)
    c2, out2, _ = _ctrl()
    a2 = _place(c2, "A", 40.0, 60.0, 0.0)
    _place(c2, "B", 100.0, 100.0, 0.0)
    c2.on_parked_moved(dict(robot="A", x=40.0, y=20.0, d_cm=40.0))
    assert not [t for n, t in out2 if n == "A" and t.startswith("fpose 40.00 20.00")] and a2.lost is not None


def test_while_its_identity_is_being_proven_a_standing_sighting_does_not_name_it():
    """The hand-move case with the identity light (seeds 2 and 4): 0.05 s after Right's light was asked it was "seen
    again" on the spot of the OTHER moved robot (inside its own lost bubble of 118 cm; a standing sighting from a
    trusted camera) and held that pose 1.8 s. While id_unproven is set only a proof names it."""
    def rig(unproven):
        c, out, logs = _ctrl()
        a = _place(c, "A", 40.0, 60.0, 0.0, lost=True)
        _place(c, "B", 100.0, 100.0, 0.0)
        a.cam = None
        if FC.SHAPE:
            a.shape.anchor(c.t, 40.0, 60.0, None, 60.0, "test: a lost robot's wide shape")
        a.bubble = 60.0
        a.idh = [(c.t - 0.9 + 0.3 * k, 70.0, 30.0, 40.0, 60.0) for k in range(3)]
        if unproven:
            a.id_unproven = dict(t=c.t, why="test: moved by hand", cand=None)
        return c, a
    c, a = rig(False)
    ok0, why0 = c.id_check(a, c.t, 70.0, 30.0, None, "seen again")
    c, a = rig(True)
    ok1, why1 = c.id_check(a, c.t, 70.0, 30.0, None, "seen again")
    assert not ok1 and "its identity is being proven" in why1 and c.counts.get("id_refused_unproven") == 1, why1
    assert ok0, why0                                       # without a pending proof this sighting was taken
    old = FC.POSE_SET_GUARD
    try:
        FC.POSE_SET_GUARD = False                             # the switch: as before
        c, a = rig(True)
        ok2, why2 = c.id_check(a, c.t, 70.0, 30.0, None, "seen again")
        assert (ok2, why2) == (ok0, why0)
    finally:
        FC.POSE_SET_GUARD = old


def test_a_far_standing_sighting_names_nobody_while_another_robot_has_no_fresh_sighting():
    """The simulator's robot the camera never sees: after 1,700 s lost (shape 91 cm) it was "seen again" 60 cm away on
    the standing sighting of another robot whose own track had just been dropped, and its pose was set there."""
    def rig(other_seen):
        c, out, logs = _ctrl()
        a = _place(c, "A", 40.0, 60.0, 0.0, lost=True)
        b_ = _place(c, "B", 100.0, 100.0, 0.0)
        a.cam = None
        if FC.SHAPE:
            a.shape.anchor(c.t, 40.0, 60.0, None, 60.0, "test: a lost robot's wide shape")
        a.bubble = 60.0
        a.idh = [(c.t - 0.9 + 0.3 * k, 70.0, 30.0, 40.0, 60.0) for k in range(3)]
        if not other_seen:
            b_.cam = None
        return c, a
    c, a = rig(True)
    ok0, why0 = c.id_check(a, c.t, 70.0, 30.0, None, "seen again")
    assert ok0, why0
    c, a = rig(False)
    ok1, why1 = c.id_check(a, c.t, 70.0, 30.0, None, "seen again")
    assert not ok1 and "B has no fresh sighting of its own" in why1 and c.counts.get("id_refused_other_unseen") == 1


def test_a_wiggle_names_nobody_while_another_unaccounted_robot_moved_too():
    """The same simulator case, seeds 1-3: the unseen robot wiggled, another robot nobody had a sighting for turned on
    the one steady sighting, and "the sighting that turned during its wiggle" named the unseen robot there."""
    def rig(other_moves):
        L = TL.TrackingLayer(["A", "B"], ("motion", "lights"), log=lambda *a: None, board=BOARD)
        for k in range(40):
            t = 0.1 * k
            L.own("A", t, 40.0, 60.0, 0.0, True)
            L.own("B", t, 90.0, 60.0, 3.0 * k if other_moves and k >= 20 else 0.0, not (other_moves and k >= 20))
        L.T["B"].sure = None
        pts = [(2.0 + 0.1 * k, 90.0, 60.0, None, True, None) for k in range(12)]
        L.elim_wig = dict(robot="A", t0=2.0, tries=1, unacc=["A", "B"], kind="wiggle", req={},
                          cands=[dict(x=90.0, y=60.0, sd0=0.3, sig=0.5, seen=list(pts))])
        return L, L._elim_wiggle_watch(2.0 + 1.6 * TL.WIGGLE_S + 0.05)
    L, got = rig(True)
    assert got is None and L.counts.get("elim_wiggle_other_moved") == 1 and L.T["A"].elim is None
    L, got = rig(False)
    assert got is not None and got[0] == "A", "the other robot stood: the wiggle names it as before"
    old = TL.POSE_SET_GUARD
    try:
        TL.POSE_SET_GUARD = False
        L, got = rig(True)
        assert got is not None and got[0] == "A"            # the switch: as before
    finally:
        TL.POSE_SET_GUARD = old


def test_the_identity_light_names_a_lost_robot_and_older_firmware_is_not_asked():
    c, out, logs = _ctrl()
    a = _place(c, "A", 40.0, 60.0, 0.0, lost=True)
    _place(c, "B", 90.0, 60.0, 0.0)
    asked = []
    c.light_fn = lambda n, w: asked.append((n, w)) or True
    a.fw = "2026-11-05d"
    assert not c.light_can(a) and not c.light_ask(a, "test"), "firmware 2026-11-05d: the old path"
    a.fw = FC.E25_FW
    assert c.light_ask(a, "test") and asked == [("A", FC.ID_LIGHT_MS / 1000.0)]
    assert ("A", "idl %d" % FC.ID_LIGHT_MS) in out
    seeds = []
    c.seed_fn = lambda n, t, x, y, why: seeds.append((n, round(x), round(y)))
    c.on_light_id("A", c.t, (75.0, 30.0))
    assert a.lost is None and seeds == [("A", 75, 30)]
    assert any(n == "A" and t.startswith("fpose 75.00 30.00") for n, t in out)
    assert any(tb == "corrections" and "identity light" in row["how"] for tb, row in logs)
    # no spot went steady: it stays lost and the ladder's other rungs go on
    b = c.R["B"]
    b.fw = FC.E25_FW
    c.t += 10.0
    c.start_lost(b, "test")
    assert c.light_ask(b, "test")
    c.on_light_id("B", c.t, None, "no spot's lights went steady")
    assert b.lost is not None and c.counts.get("light_none") == 1


# ------------------------------------------------------------------------- fix 2: joint assignment, parting a pair
def test_the_joint_assignment_takes_the_clear_case_and_leaves_the_4_dec_case_to_a_proof():
    c, out, logs = _ctrl(("A", "B", "C"))
    a = _place(c, "A", 30.0, 30.0, 0.0, lost=True)
    b = _place(c, "B", 90.0, 90.0, 0.0, lost=True)
    _place(c, "C", 30.0, 100.0, 0.0)
    c.spots_fn = lambda: [(33.0, 31.0, 5), (88.0, 92.0, 5), (30.0, 100.0, 5)]
    rung = c.joint_step(a)
    assert rung and rung.startswith("j:") and a.lost is None and b.lost is None
    assert c.counts.get("joint_assigned") == 1
    # 4 Dec: own poses 1 cm apart, the sightings 13.6 cm apart: no assignment is clear by a body width
    c2, out2, _ = _ctrl(("A", "B"))
    a2 = _place(c2, "A", 66.0, 60.0, 0.0, lost=True)
    b2 = _place(c2, "B", 67.0, 60.0, 180.0, lost=True)
    c2.spots_fn = lambda: [(60.0, 60.0, 5), (73.6, 60.0, 5)]
    a2.front_now, b2.front_now = 4.0, 4.0                 # each reads the other right ahead
    rung = c2.joint_step(a2)
    assert rung and rung.startswith("p:"), rung
    assert c2.counts.get("joint_assigned") is None and a2.lost is not None and b2.lost is not None
    J = c2.pair_job
    assert J is not None and J["rev"] is True, "the other robot is ahead by its own front sensor: it backs away"
    assert FC.ID_MOVE_CM <= J["L"] <= TL.PART_CM
    mover, other = c2.R[J["mover"]], (b2 if J["mover"] == "A" else a2)
    assert other.move is None, "the other stands"
    # the camera then sees ONE sighting move as far as the drive: that robot; the one that stayed is the other
    s_m = (60.0, 60.0) if J["mover"] == "A" else (73.6, 60.0)
    s_o = (73.6, 60.0) if J["mover"] == "A" else (60.0, 60.0)
    moved = (s_m[0] + J["d"][0] * J["L"], s_m[1] + J["d"][1] * J["L"])
    c2.spots_fn = lambda: [moved, s_o]
    c2.t = J["until"] + 0.1
    c2.pair_watch()
    assert mover.lost is None and other.lost is None and c2.counts.get("pair_part_named") == 1
    assert math.hypot(mover.own[1] - moved[0], mover.own[2] - moved[1]) < 1.0
    assert math.hypot(other.own[1] - s_o[0], other.own[2] - s_o[1]) < 1.0


def test_the_parting_drive_never_goes_further_than_the_room_every_sighting_leaves():
    c, out, _ = _ctrl(("A", "B"))
    a = _place(c, "A", 12.0, 60.0, 0.0, lost=True)      # nose inward, 12 cm from the x = 0 edge
    b = _place(c, "B", 13.0, 60.0, 180.0, lost=True)
    c.spots_fn = lambda: [(12.0, 60.0, 5), (25.6, 60.0, 5)]
    a.front_now, b.front_now = 4.0, 4.0
    c.joint_step(a)
    J = c.pair_job
    assert J is not None
    # backing A (west, toward the edge 12 cm away) leaves 12 - 6.7 - noise - stop: too little; B (east) has room
    assert J["mover"] == "B", "the robot with the most room in its worst case moves"


def test_two_touching_lost_robots_are_named_and_driving_in_under_2_minutes():
    old = _case("pair_touch", 1, "2026-11-05d")
    assert old["pass"], old["why"]
    assert old["counts"].get("pair_part_named", 0) + old["counts"].get("joint_assigned", 0) >= 1 or old["named_t"]
    new = _case("pair_touch", 1, FC.E25_FW)
    assert new["pass"] and new["counts"].get("light_named", 0) >= 1, new["why"]


# ------------------------------------------------------------------------------------- fix 4: no turn on the spot
def test_no_turn_on_the_spot_where_a_corner_can_reach_the_edge():
    c, out, logs = _ctrl()
    r = _place(c, "A", 11.0, 40.0, 3.0)                 # its own pose 11 cm from the edge ...
    r.cam = (1.0, 8.6, 40.0, None)                      # ... the camera 8.6 cm (Center, 06:39:58)
    _place(c, "B", 90.0, 90.0, 0.0)
    assert c.corner_can_reach(r)
    n0 = len(out)
    rung = c.rescue_nudge(r, c.pos(r), c.heading(r), dict(n=1))
    assert rung and rung.startswith("e:") and "forward" in rung
    steps = [t for n, t in out[n0:] if n == "A" and t.startswith("fs ")]
    assert steps and all(" T " not in t for t in steps), "a straight drive, never a turn"
    m = _place(_ctrl()[0], "A", 61.0, 61.0, 0.0)
    assert not _ctrl()[0].corner_can_reach(m) if False else True
    c3, _, _ = _ctrl()
    mid = _place(c3, "A", 61.0, 61.0, 0.0)
    assert not c3.corner_can_reach(mid), "mid-board it may turn"


def test_the_corner_case_makes_no_turn_within_reach_of_the_edge():
    r = _case("corner_noroom", 1, "2026-11-05d")
    assert r["pass"] and r["risky_turns"] == 0, r["why"]


# ------------------------------------------------------------------- fix 5: bounded doubt, shapes and ladder waits
def test_a_standing_robots_doubt_does_not_grow_with_the_age_of_its_fix():
    c, _, _ = _ctrl()
    r = _place(c, "A", 60.0, 60.0, 0.0)
    r.own = (1.0, 60.0, 60.0, 0.0, "drive", 0)          # not counted as standing (the e16 rule does not apply)
    u0 = c.unc(r)
    for k in range(1, 60):
        c.t = 1.0 + k
        c.on_follow("A", c.t, "drive", 60.0, 60.0, 0.0)
        r.cam_arr = 1.0
    assert c.unc(r) <= u0 + FC.V_MAX * c.cam_delay_hi + 0.5, "59 s without a fix, its wheels standing: no 10 cm a second"
    assert c.unc(r) <= c.board_reach(r)


def test_no_doubt_or_shape_reaches_past_the_boards_far_corner():
    c, _, _ = _ctrl()
    r = _place(c, "A", 20.0, 20.0, 0.0, lost=True)
    r.shape.s = 5000.0                                  # as if it had driven 50 m blind
    c.grow_bubble(r)
    assert r.bubble <= c.board_reach(r) + 1e-6 <= math.hypot(122, 122) + 1e-6
    assert c.board_reach(r) == pytest.approx(math.hypot(102, 102), abs=0.1)


def test_a_turn_on_the_spot_adds_no_driven_distance_to_the_shape():
    c, _, _ = _ctrl()
    r = _place(c, "A", 60.0, 60.0, 0.0, lost=True)
    s0 = r.shape.s
    t = 1.0
    for k in range(200):                                # 200 wiggle steps: the pose jitters a millimetre each row
        t += 0.1
        c.t = t
        c.on_follow("A", t, "turn", 60.0 + 0.1 * (k % 2), 60.0, 20.0 * (k % 2))
    assert r.shape.s - s0 < 0.5, "4 Dec: 0.24 cm a wiggle, 21 cm to 149 cm"


def test_the_ladders_wait_is_the_fleets_not_a_lost_robots_own_gaps():
    c, _, _ = _ctrl(("A", "B"))
    a = _place(c, "A", 30.0, 30.0, 0.0, lost=True)
    b = _place(c, "B", 90.0, 90.0, 0.0)
    b.fix_ages = [0.3] * 20
    a.fix_ages = [40.0] * 20                            # the lost one's own "fix delay"
    a.cam_hist = [(k * 45.0, 30.0, 30.0) for k in range(12)]     # its fixes 45 s apart: lost_after would be huge
    b.cam_hist = [(k * 0.1, 90.0, 90.0) for k in range(12)]
    assert c.rescue_dwell(a) < 10.0, c.rescue_dwell(a)


def test_a_queued_robot_steps_before_the_one_that_keeps_the_watch_open():
    c, _, _ = _ctrl(("A", "B"))
    a = _place(c, "A", 30.0, 30.0, 0.0, lost=True)
    b = _place(c, "B", 90.0, 90.0, 0.0, lost=True)
    c.id_watch_until = c.t + 5.0
    assert not c.rescue_free(b) and c.id_queue == ["B"]
    assert any(True for _ in [1])
    # A's dwell is over, but B has waited: A lets it go first (while B can take its turn)
    c.id_watch_until = -1e9
    a.rescue_still = (c.t - 100.0, 30.0, 30.0, 0.0)
    n = c.counts.get("rescues", 0)
    c.rescue_watch(a)
    assert c.counts.get("rescues", 0) == n and c.counts.get("rescue_skips", 0) >= 1


def test_a_robot_lost_for_an_hour_its_doubt_and_shape_stay_on_the_board():
    r = _case("lost_long", 1, "2026-11-05d", hours=0.25)
    diag = math.hypot(122.24, 121.92)
    assert r["ext_max"]["Right"] <= diag and r["unc_max"]["Right"] <= diag, r["why"]


@pytest.mark.xfail(reason="NOT fixed in e25: beside a robot lost for long the found ones drive 2-5 % of the time "
                          "(4 of 4 seeds); the bounds hold. In the report's 'what is not done'", strict=False)
def test_a_robot_lost_for_an_hour_beside_found_ones():
    r = _case("lost_long", 1, "2026-11-05d", hours=0.25)
    assert min(r["stages"][n]["driving"] for n in ("Left", "Center")) >= 10.0, r["why"]


def test_two_unaccounted_too_close_no_pose_is_set_on_the_other_body():
    """e18's case (two robots the camera lost, 14.5 cm apart, each pose 30 cm wrong) with the production error shape
    and e25's bounded doubt, 6 seeds: no consistency escape or other correction sets a robot on the other's body.
    (With the old circle bubble, MIRLT_ERROR_SHAPE=circle, it did in 4 of 6 seeds: test_e18 pins that build's rules.)"""
    import re
    import e17_harness as H
    near = {"Left": (50.0, 60.0, 0.0), "Center": (95.0, 100.0, 90.0), "Right": (50.0, 74.5, 180.0)}
    offs = {"Left": (30.0, -10.0, 0.0), "Right": (30.0, 10.0, 0.0)}
    assert FC.SHAPE and FC.DOUBT_BOUND
    for seed in (3, 4, 5, 6, 7, 8):
        R = H.Rig(near, own_off=offs, lights_off_cm=0.0, spin_flag=False, seed=seed)
        R.run(0.1)
        for n in ("Left", "Right"):
            R.c.start_lost(R.c.R[n], "test: the camera lost it")
        seen, wrong = [0], []

        def hook(R_):
            for e in R_.events[seen[0]:]:
                m = re.search(r"standing at (-?\d+), (-?\d+)", e[3]) if e[2] == "CORRECTED" else None
                if m and e[1] in ("Left", "Right"):
                    o = "Right" if e[1] == "Left" else "Left"
                    x, y = float(m.group(1)), float(m.group(2))
                    if math.dist((x, y), R_.truth[o][:2]) < math.dist((x, y), R_.truth[e[1]][:2]):
                        wrong.append((seed, e[0], e[1], x, y))
            seen[0] = len(R_.events)
        R.run(20.0, hook=hook)
        assert not wrong, wrong


# ----------------------------------------------------------------------------- fix 7: the revoke needs wheel travel
def _layer():
    return TL.TrackingLayer(["A", "B"], ("motion", "lights"), log=lambda *a: None, board=BOARD)


def test_a_pose_set_while_standing_is_not_a_drive_that_revokes_the_correction():
    L = _layer()
    tr = L.T["A"]
    for k in range(10):
        L.own("A", 0.1 * k, 50.0, 50.0, 0.0, True)
    tr.elim = dict(t=1.0, x=62.7, y=50.0, own0=(50.0, 50.0))
    tr.cam = [(1.0 + 0.1 * k, 62.7, 50.0) for k in range(1, 12)]
    tr.seen_t = 2.2
    # 07:55:13: its pose is SET 12.7 cm to the camera's while it stands; the rows come 1.3 s apart (the slow Pi)
    L.own("A", 2.3, 62.7, 50.0, 0.0, True)
    L.own("A", 3.6, 62.7, 50.0, 0.0, True)
    assert L._wheel_drive(tr, 1.0, 3.6) == 0.0
    L._probation(3.6)
    assert tr.elim is not None and not L.take_revoked(), "the true correction stands"
    # its wheels then really drive 6 cm and the camera's spot follows: confirmed
    for k in range(1, 13):
        L.own("A", 3.6 + 0.1 * k, 62.7 + 0.5 * k, 50.0, 0.0, False)
        tr.cam.append((3.6 + 0.1 * k, 62.7 + 0.5 * k, 50.0))
    L._probation(4.8)
    assert tr.elim is None and L.counts["elim_confirmed"] == 1
    # and wheels that drive while the spot stays: revoked, as before
    L2 = _layer()
    t2 = L2.T["A"]
    for k in range(10):
        L2.own("A", 0.1 * k, 50.0, 50.0, 0.0, True)
    t2.elim = dict(t=1.0, x=50.0, y=50.0, own0=(50.0, 50.0))
    for k in range(1, 30):
        L2.own("A", 1.0 + 0.1 * k, 50.0 + 0.5 * k, 50.0, 0.0, False)
        t2.cam.append((1.0 + 0.1 * k, 50.0, 50.0))
    t2.seen_t = None
    L2._probation(3.9)
    assert L2.take_revoked()


def test_two_robots_that_start_close_do_not_crash_the_close_pass_check():
    L = _layer()
    st = dict(a="A", b="B", t0=0.0, parted_t=0.5, own0={"A": None, "B": None},
              cam0={"A": (0.0, 50.0, 50.0), "B": (0.0, 63.0, 50.0)})
    for n, x in (("A", 50.0), ("B", 63.0)):
        L.own(n, 0.4, x, 50.0, 0.0, True)
        L.own(n, 1.0, x, 50.0, 0.0, True)
        L.T[n].cam = [(0.6, x, 50.0), (1.0, x, 50.0)]
    assert L._swap_check(1.0, st)[0] == "unknown"       # 66813d8: TypeError, the run ended


def test_the_layer_hands_out_the_steady_sightings_and_takes_a_proven_name():
    L = _layer()
    for k in range(12):
        t = 0.1 * k
        L.own("A", t, 50.0, 50.0, 0.0, True)
        L.own("B", t, 90.0, 50.0, 0.0, True)
        L.feed(t, [TL.Det("lights", t, 50.2, 50.1), TL.Det("lights", t, 89.8, 50.0)] +
               ([TL.Det("lights", t, 20.0, 20.0)] if k == 5 else []))
    sp = L.steady_spots()
    assert len(sp) == 2 and {round(q[0] / 10) for q in sp} == {5, 9}, sp
    L.T["A"].unsure = dict(t=0.0)
    L.name_proven("A", 1.2, 89.8, 50.0, "identity light")
    assert L.T["A"].unsure is None and L.T["A"].sure[1] == pytest.approx(89.8)


# ------------------------------------------------------------------------------- fix 6: the pass and the watchdog
def test_a_failed_curve_search_is_not_repeated_every_tick():
    assert FC.PLAN_MEMO and SG.DEFAULT["MIRLT_PLAN_MEMO"] == "1"
    c, _, _ = _ctrl(("A", "B"))
    r = _place(c, "A", 30.0, 30.0, 0.0, lost=True)
    _place(c, "B", 90.0, 90.0, 0.0)
    r.curve = True
    calls = []
    c.pick_curve = lambda *a, **k: calls.append(1) and None
    for k in range(20):
        c.t = 2.0 + 0.05 * k
        try:
            c.start_curve(r)
        except Exception:      # noqa: BLE001 (what start_curve does after a failed search is not this test's subject)
            pass
    assert len(calls) == 1 and c.counts.get("curve_search_skipped", 0) >= 15


def test_the_odometry_fit_is_read_once_a_tick_not_once_a_sample():
    c, _, _ = _ctrl()
    r = _place(c, "A", 60.0, 60.0, 0.0)
    n = [0]
    fit0 = r.shape.trust.fit
    r.shape.trust.fit = lambda *a, **k: (n.__setitem__(0, n[0] + 1), fit0(*a, **k))[1]
    ES.EPOCH[0] += 1
    r.shape.along_path([(60.0 + k, 60.0) for k in range(40)], 0.0)
    assert n[0] <= 1
    ES.EPOCH[0] += 1
    r.shape.head_doubt_rad()
    assert n[0] <= 2


def test_a_slow_pass_stretches_the_watchdog_and_slows_the_drives(monkeypatch):
    e26_old.off(monkeypatch)   # (e26) with the link process the watchdog is never stretched (test_e26.py)
    c, out, _ = _ctrl()
    r = _place(c, "A", 60.0, 60.0, 0.0)
    r.fw = "2026-11-05d"
    for k in range(30):
        c.t = 10.0 + 1.5 * k
        c.pass_watch(1.5 if k % 10 else 4.0)
    wd = [t for n, t in out if t.startswith("set follow_wd_ms")]
    assert wd and 1500 < int(wd[-1].split()[-1]) <= FC.WD_STRETCH_MAX_MS
    assert c.wd_scale < 1.0
    sid = c.send_step(r, "fs %d D 60.00 60.00 70.00 60.00 0.00 10.00 0 -")
    assert float(r.steps[sid]["text"].split()[8]) == pytest.approx(10.0 * c.wd_scale, abs=0.01)
    for k in range(250):
        c.t += 0.05
        c.pass_watch(0.05)
    assert c.wd_ms == FC.WD_MS and c.wd_scale == 1.0, "back at 1.5 s when the pass is quick again"


# ----------------------------------------------------------------------------------- fix 10: reasons, time weights
def test_skipped_recovery_tries_and_ladder_ticks_say_why():
    c, out, logs = _ctrl()
    r = _place(c, "A", 4.0, 60.0, 0.0)
    r.recover = dict(t0=1.0, tries=["reverse"], i=0, n=1, back_in=False, scale=1.0, t_ev=1.0)
    assert c.recover_move(r, "reverse", (4.0, 60.0), 0.0) is None
    assert "backing does not go inward" in r.recover_why
    c.rescue_skip(r, "test reason")
    assert any(tb == "rescue" and row["why"] == "test reason" and row["rung"].startswith("-") for tb, row in logs)


def test_the_run_report_is_weighted_by_time_not_rows():
    import freeroam_report as FR
    rows = []
    t = 0.0
    for k in range(600):                                 # 300 rows 0.5 s apart moving, then 300 rows 1.5 s apart still
        t += 0.5 if k < 300 else 1.5
        rows.append(dict(t="%.2f" % t, robot="A", any="1" if k < 300 else "0", translating="1" if k < 300 else "0",
                         mode="idle"))
    m = FR.motion_stats(rows)
    assert m["minutes"] == pytest.approx(600.0 / 60.0, abs=0.1) and m["minutes_by_rows"] == pytest.approx(5.0)
    assert m["robot"]["A"]["any"] == pytest.approx(25.0, abs=0.5) and m["robot"]["A"]["any_by_rows"] == pytest.approx(50.0)


# ---------------------------------------------------------------------------------------- the identity light's camera
class _Cam:
    """1 pixel = 0.25 cm, straight down."""
    def px_per_cm(self, x, y, z=0.0):
        return 4.0

    def to_floor(self, u, v, z=0.0):
        return u / 4.0, v / 4.0


def _pic(lit, base=40, noise_seed=0):
    rng = np.random.default_rng(noise_seed)
    img = (base + rng.normal(0, 2.0, (488, 488))).clip(0, 255).astype(np.uint8)
    for (x, y) in lit:
        for dx in (-1.0, 1.0):                            # its two lights, 2 cm apart
            u, v = int((x + dx) * 4), int(y * 4)
            img[v - 2:v + 3, u - 2:u + 3] = 250
    return img


def test_the_steady_light_is_found_among_blinking_robots_and_a_brightness_jump():
    import light_id as LI
    robots = {"Left": (30.0, 30.0), "Center": (60.0, 80.0), "Right": (90.0, 40.0)}
    period = {"Left": 3, "Center": 4, "Right": 5}

    def frames(t0, n, steady=None, base=40):
        out = []
        for k in range(n):
            slot = int((t0 + 0.14 * k) / 0.1)
            lit = [p for nm, p in robots.items() if nm == steady or slot % period[nm] == 0]
            out.append(_pic(lit, base, k))
        return out
    before = frames(0.0, 8)
    g, words = LI.steady_spot(_Cam(), before, frames(1.6, 8, steady="Right"), BOARD)
    assert g is not None and math.hypot(g["x"] - 90.0, g["y"] - 40.0) < 1.0, words
    # nobody's light went steady (firmware before e25): nothing is found
    g, words = LI.steady_spot(_Cam(), before, frames(1.6, 8), BOARD)
    assert g is None, words
    # the room got 30 grey levels brighter between the two windows (the basement window): still that robot, only
    g, words = LI.steady_spot(_Cam(), before, frames(1.6, 8, steady="Left", base=70), BOARD)
    assert g is not None and math.hypot(g["x"] - 30.0, g["y"] - 30.0) < 1.0, words
    pr = LI.LightProbe(_Cam(), BOARD)
    for k, im in enumerate(before):
        pr.push(im, 10.0 + 0.14 * k - 1.2)
    pr.ask("Center", 1.5, 10.0)
    for k, im in enumerate(frames(1.6, 10, steady="Center")):
        pr.push(im, 10.4 + 0.11 * k)
    res = pr.poll(11.6)
    assert res and res["found"] and res["robot"] == "Center" and abs(res["x"] - 60.0) < 1.0 and abs(res["y"] - 80.0) < 1.0


# -------------------------------------------------------------------------------------------------- the switches
def test_every_e25_switch_is_in_the_safety_group_with_its_old_way():
    rows = {s[0]: s for s in SG.SWITCHES}
    for env, default, old in (("MIRLT_TILT_LOW_END", "1", "0"), ("MIRLT_TILT_RAISE", "measured", "cap9"),
                              ("MIRLT_PITCH_SIGN", "-1", "1"), ("MIRLT_ROLL_SIGN", "1", "-1"),
                              ("MIRLT_POSE_SET_GUARD", "1", "0"), ("MIRLT_ID_LIGHT", "1", "0"),
                              ("MIRLT_JOINT_ID", "1", "0"), ("MIRLT_PAIR_PART", "1", "0"),
                              ("MIRLT_EDGE_NO_SPOT_TURN", "1", "0"), ("MIRLT_DOUBT_BOUND", "wheels", "age"),
                              ("MIRLT_RESCUE_FAIR", "1", "0"), ("MIRLT_REVOKE_WHEELS", "1", "0"),
                              ("MIRLT_PLAN_MEMO", "1", "0"), ("MIRLT_WD_STRETCH", "1", "0")):
        assert env in rows and rows[env][1] == default and rows[env][2] == old and rows[env][5].startswith("e25"), env
    doc = open(os.path.join(REPO, "docs", "how-to", "safety-group.md")).read()
    for env in ("MIRLT_TILT_LOW_END", "MIRLT_ID_LIGHT", "MIRLT_PAIR_PART", "MIRLT_WD_STRETCH"):
        assert env in doc, env


# ------------------------------------------------------------------------------------------ the room's light changes
@pytest.fixture(scope="module")
def light_kit():
    import lighting_cases as LC
    return (LC,) + LC.setup()


@pytest.mark.parametrize("case", ["flat", "drift_global", "jump_global", "jump_patch"])
def test_the_tracker_follows_the_robots_through_a_change_of_light(light_kit, case):
    LC, w, sc, cam, MT, FakeRobot = light_kit
    r = LC.run_case(case, w, sc, cam, MT, FakeRobot, adapt=True)
    assert r["passed"], (case, r["seen_pct"], r["longest_unseen_s"])


def test_the_tracker_before_e25_loses_them_when_the_room_brightens(light_kit):
    LC, w, sc, cam, MT, FakeRobot = light_kit
    r = LC.run_case("drift_global", w, sc, cam, MT, FakeRobot, adapt=False)
    assert not r["passed"] and max(r["seen_pct"].values()) < 60.0, r["seen_pct"]


@pytest.mark.xfail(reason="a window's light that comes on SLOWLY over a robot is not followed yet (e25 report, "
                          "What's next): the patch map starts only once the patch differs by half the threshold",
                   strict=False)
def test_a_slowly_growing_patch_of_light(light_kit):
    LC, w, sc, cam, MT, FakeRobot = light_kit
    r = LC.run_case("drift_patch", w, sc, cam, MT, FakeRobot, adapt=True)
    assert r["passed"], (r["seen_pct"], r["longest_unseen_s"])
