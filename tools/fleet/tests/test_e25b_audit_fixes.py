"""e25b (the independent audit of e25, 4-5 Dec 2026): each finding fixed, each with a test that fails on e25's way
(the switch at its old value, or the e25 code path) and passes now. Offline only: the controller, the simulator cases.

  F15  a hand-moved robot hung at an edge: tilt recovery before any rescue / identity rung (MIRLT_TILT_FIRST), the
       identity drive's room over its heading-doubt cone (MIRLT_ID_DRIVE_CONE), a drive refused for tilt not re-sent
       (MIRLT_ID_DRIVE_REFUSED); the carry_edge case.
  F8   the tilt settings sent at every run start (MIRLT_TILT_PARAMS_PUSH, MIRLT_TILT_RECOVER, MIRLT_PITCH_SIGN).
  F3   pose sets: bodies first, lost robots' too (MIRLT_POSE_SET_BODY_FIRST); refusals honoured (MIRLT_POSE_REFUSAL_
       HONOURED); pair_hand seed 6.
  minor: slow_pi counts contacts; the tip cases exercise the low-end drive; hand moves turn the robot.

Changelog: e25b-2026-12-05a first version.
"""
import json
import math
import os
import subprocess
import sys

import pytest

FLEET = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.dirname(os.path.dirname(FLEET))
sys.path.insert(0, FLEET)

import freeroam_core as FC       # noqa: E402
import safety_group as SG        # noqa: E402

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
    tag = "_" + "".join("%s%s" % (k[6:12], v) for k, v in sorted((env or {}).items())) + fw[-3:]
    out = os.path.join(os.environ.get("TMPDIR", "/tmp"), "e25bt-%d" % os.getpid())
    cmd = [sys.executable, os.path.join(FLEET, "e25_cases.py"), "run", case, "--seed", str(seed), "--fw", fw, "--out",
           out, "--tag", tag]
    if hours:
        cmd += ["--hours", str(hours)]
    p = subprocess.run(cmd, capture_output=True, text=True, env=e, timeout=900)
    assert p.returncode == 0, p.stderr[-800:]
    return json.load(open(os.path.join(out, "%s%s-%d.json" % (case, tag, seed))))


OLD_F15 = {"MIRLT_TILT_FIRST": "0", "MIRLT_ID_DRIVE_CONE": "0", "MIRLT_ID_DRIVE_REFUSED": "0"}


# ------------------------------------------------------------------------------------------------------------- F15
def _hung_nose_low(c, n):
    for k in range(40):
        c.on_raw(n, 0.02 * k, 0.0, 0.0, 0.0)            # its level, taken standing
    for k in range(6):
        # a raised TAIL (nose low): the nose-up pitch is negative of PITCH_NOSE_UP's sign
        c.on_raw(n, c.t - 0.5 + 0.1 * k, 0.0, -FC.PITCH_NOSE_UP * 9.0, 0.0)


@pytest.mark.parametrize("first", [True, False])
def test_a_tilted_lost_robot_takes_its_tilt_recovery_before_any_rescue_rung(monkeypatch, first):
    """F15: Left, lost after a carry, hung nose-out at the edge; on e25 the lost robot's search / identity rungs owned it
    and its recovery never ran (recover_tries 0 for 248 s)."""
    monkeypatch.setattr(FC, "TILT_FIRST", first)
    c, out, logs = _ctrl()
    c.t = 5.0
    r = _place(c, "A", 6.0, 60.0, 180.0, t=5.0, lost=True)
    _place(c, "B", 90.0, 90.0, 0.0, t=5.0)
    _hung_nose_low(c, "A")
    r.start_ok = True
    r.tilted = True
    r.busy_until = 0.0
    for k in range(4):
        c.tick(5.05 + 0.05 * k)
    if first:
        assert r.__dict__.get("recover") is not None, "its tilt recovery took it"
        assert any(tb == "recovery" for tb, _ in logs) or c.counts.get("recover_tries", 0) > 0
    else:
        assert r.__dict__.get("recover") is None, "e25: the lost robot's other rungs went first"


def test_the_identity_drive_room_covers_its_whole_heading_doubt_and_an_unknown_heading_after_a_hand_move():
    c, _, _ = _ctrl()
    r = _place(c, "A", 20.0, 60.0, 90.0)
    # its own sighting, heading 90 (along the x = 0 edge, 20 cm from it): the cone of +-60 deg reaches that edge
    s_ = (20.0, 60.0)
    along = c.ray_room(s_, 0.0, 1.0)
    cone = c.cone_room(r, s_, 90.0, math.radians(60.0), 0.5)
    assert along == pytest.approx(62.0) and cone == pytest.approx(20.0 / math.cos(math.radians(30.0)), abs=0.1)
    r = _place(c, "A", 60.0, 60.0, 90.0)
    # a sighting far outside its shape (a hand put it there, and may have turned it): every direction counts
    far = (12.0, 95.0)
    assert c.cone_room(r, far, 58.0, math.radians(20.0), 0.5) == pytest.approx(12.0)
    assert c.ray_room(far, math.cos(math.radians(58.0)), math.sin(math.radians(58.0))) > 20.0   # what e25 used


def test_a_drive_refused_for_tilt_is_a_failed_try_and_not_sent_again():
    c, out, logs = _ctrl(("A", "B"))
    r = _place(c, "A", 60.0, 60.0, 0.0)
    mv = dict(kind="rescue pair part", cell=None, turn=0.0, L=7.0, v=3.0, t0=c.t, p0=(60.0, 60.0), h0=0.0, h1=0.0,
              end=(67.0, 60.0), phase="drive", n=1, drive_id=5, turn_id=None, t_drive=c.t, adj_scale=1.0, rev=False)
    r.move, r.mode = mv, "move"
    r.steps[5] = dict(status="started")
    c.pair_job = dict(mover="A", names=["A"], S0=[(60.0, 60.0)], L=7.0, d=(1.0, 0.0), t0=c.t, until=c.t + 5.0,
                      rev=False, hd=0.3)
    c.on_step("A", 5, "failed", "tilted 6.5 deg: only a backward drive is allowed")
    assert c.counts.get("id_drive_refused_tilt") == 1 and c.pair_job is None
    assert c.id_drive_refused(r, False) and not c.id_drive_refused(r, True)
    monkeypatch_off = FC.ID_DRIVE_REFUSED
    try:
        FC.ID_DRIVE_REFUSED = False
        assert not c.id_drive_refused(r, False), "e25: the same drive was sent again"
    finally:
        FC.ID_DRIVE_REFUSED = monkeypatch_off


def test_the_carried_robot_put_down_facing_the_edge_is_not_left_hung():
    """The audit's out/custom carryrot, now the carry_edge case: e25 + firmware 2026-11-05d seed 1 hung 248 s."""
    old = _case("carry_edge", 1, "2026-11-05d", env=OLD_F15)
    assert old["pass"] is False and old["longest_hang_s"] > 200.0, old["why"]
    new = _case("carry_edge", 1, "2026-11-05d")
    assert new["pass"], new["why"]


@pytest.mark.parametrize("on", [True, False])
def test_with_its_heading_unknown_near_an_edge_only_the_low_end_drive_and_no_spot_turn(monkeypatch, on):
    """carry_edge seed 4 (found while checking F15 with the stricter simulator): after a 37 cm correction its heading
    was 113 deg off; a creep turned on the spot 3.9 cm from the edge and a forward recovery try took it over."""
    monkeypatch.setattr(FC, "HEADING_UNKNOWN_SAFE", on)
    c, out, logs = _ctrl()
    c.t = 5.0
    r = _place(c, "A", 4.0, 60.0, 30.0, t=5.0)
    _place(c, "B", 90.0, 90.0, 0.0, t=5.0)
    r.head_unknown = c.t
    for k in range(40):
        c.on_raw("A", 0.02 * k, 0.0, 0.0, 0.0)
    for k in range(6):                                  # its side low: no low-end drive
        c.on_raw("A", 4.5 + 0.1 * k, 7.0, 0.0, 0.0)
    r.tilted = True
    c.recover_step(r)
    rows = [row for tb, row in logs if tb == "recovery"]
    skipped_heading = [q for q in rows if "heading is unknown" in str(q.get("result"))]
    sent = [t for n, t in out if n == "A" and t.startswith("fs ")]
    if on:
        assert skipped_heading and not sent, "only the low-end drive may go; nothing driven on the heading"
    else:
        assert not skipped_heading
    # a creep with its heading unknown 4 cm from the edge: no turn on the spot, no step that could leave the board
    r.tilted, r.recover, r.move, r.mode = False, None, None, "idle"
    n0 = len(out)
    c.creep_step(r, "test")
    turned = [t for n, t in out[n0:] if n == "A" and " T " in t]
    if on:
        assert not turned


def test_a_reverse_along_its_own_track_never_ends_nearer_the_edge():
    import observe as OB
    # a track laid onto a pose that points the reverse off the board (carry_edge seed 4: aimed at x = 128.5 of 122)
    pts = [(130.0 - k, 30.0, 180.0) for k in range(0, 26)]
    pos, h = (105.0, 30.0), 180.0
    clear = lambda q: 122.0 - q[0] >= 17.0          # noqa: E731
    old = OB.track_back_target(pts, pos, h, clear)
    assert old is not None and old["end"][0] > 122.0, "e16: the chord ran past the edge"
    new = OB.track_back_target(pts, pos, h, clear, keep_fn=lambda q: 122.0 - q[0] >= 122.0 - pos[0] - 0.5)
    assert new is None or new["end"][0] <= pos[0] + 0.5


# -------------------------------------------------------------------------------------------------------------- F8
def _safe(monkeypatch, **env):
    for k, v in env.items():
        monkeypatch.setenv(k, v)
    import freeroam as FR
    return FR.safe_cmds(3)


def test_the_tilt_settings_are_sent_at_every_run_start(monkeypatch):
    monkeypatch.setenv("MIRLT_CONF_DIR", "/nonexistent-e25b")
    cmds = _safe(monkeypatch)
    assert "set tilt_pitch_sign -1" in cmds and "set tilt_recover 1" in cmds
    cmds = _safe(monkeypatch, MIRLT_PITCH_SIGN="1", MIRLT_TILT_RECOVER="0")
    assert "set tilt_pitch_sign 1" in cmds and "set tilt_recover 0" in cmds
    cmds = _safe(monkeypatch, MIRLT_TILT_PARAMS_PUSH="0")
    assert not [q for q in cmds if q.startswith(("set tilt_pitch_sign", "set tilt_recover "))], "e25: never sent"
    import mission_run as MR
    import argparse
    monkeypatch.delenv("MIRLT_TILT_PARAMS_PUSH")
    assert "set tilt_recover 0" in MR.guard_cmds(argparse.Namespace(site_=None))


def test_the_firmware_ignores_a_parameter_it_does_not_know():
    """Firmware older than 2026-12-04e25 has no tilt_pitch_sign: `set` with an unknown name only answers "no parameter
    called ..." and changes nothing (the same handler as 2026-11-05d's, home_lab.ino)."""
    ino = open(os.path.join(REPO, "firmware", "home_lab", "home_lab.ino")).read()
    i = ino.index('if (verb == "set")')
    body = ino[i:i + 1400]
    a = body.index("Param* p = findParam(name);")
    b = body.index('if (!p) { net::logf("M,no parameter called %s (type params)", name.c_str()); return false; }')
    c = body.index("p->value = v;")
    assert a < b < c


# -------------------------------------------------------------------------------------------------------------- F3
def test_a_pose_set_onto_a_lost_robots_body_is_refused(monkeypatch):
    c, out, logs = _ctrl()
    a = _place(c, "A", 40.0, 60.0, 0.0)
    b = _place(c, "B", 90.0, 60.0, 0.0, lost=True)          # lost: its believed pose and its last sighting
    n0 = len(out)
    assert c.out(a, "fpose 90.50 60.50 0.00 1.00 3.00") is False
    assert not [t for n, t in out[n0:] if t.startswith("fpose")]
    assert any(tb == "identity" and "B's body" in row["why"] and "lost" in row["why"] for tb, row in logs)
    monkeypatch.setattr(FC, "POSE_BODY_FIRST", False)
    a.lost = None
    assert c.out(a, "fpose 90.50 60.50 0.00 1.00 3.00") is True, "e25: a lost robot's body was not checked"


def test_a_fresh_proof_does_not_put_a_robot_on_a_found_robots_body(monkeypatch):
    c, out, logs = _ctrl()
    a = _place(c, "A", 40.0, 60.0, 0.0)
    _place(c, "B", 90.0, 60.0, 0.0)
    a.id_proof = (c.t, 90.0, 60.0, "pair parted (the sighting that moved with its wheels)")
    assert c.out(a, "fpose 90.00 60.00 0.00 1.00 3.00") is False
    monkeypatch.setattr(FC, "POSE_BODY_FIRST", False)
    assert c.out(a, "fpose 90.00 60.00 0.00 1.00 3.00") is True, "e25: a fresh proof skipped the body check"


def test_a_physical_proof_may_take_a_spot_only_a_lost_robots_belief_sits_on():
    c, out, logs = _ctrl()
    a = _place(c, "A", 40.0, 60.0, 0.0)
    b = _place(c, "B", 90.0, 60.0, 0.0, lost=True)
    a.id_proof = (c.t, 90.0, 60.0, "identity light")
    assert c.out(a, "fpose 90.00 60.00 0.00 1.00 3.00") is True
    assert b.__dict__.get("id_unproven") is not None and c.counts.get("lost_belief_contradicted") == 1
    # a weaker proof (a joint assignment) may not
    c2, _, _ = _ctrl()
    a2 = _place(c2, "A", 40.0, 60.0, 0.0)
    _place(c2, "B", 90.0, 60.0, 0.0, lost=True)
    a2.id_proof = (c2.t, 90.0, 60.0, "joint assignment")
    assert c2.out(a2, "fpose 90.00 60.00 0.00 1.00 3.00") is False


@pytest.mark.parametrize("honoured", [True, False])
def test_a_refused_pose_set_changes_nothing_on_the_pi(monkeypatch, honoured):
    monkeypatch.setattr(FC, "POSE_REFUSAL_HONOURED", honoured)
    monkeypatch.setattr(FC, "RESEED_TURN", True)
    c, out, logs = _ctrl()
    a = _place(c, "A", 40.0, 60.0, 0.0)
    _place(c, "B", 90.0, 60.0, 0.0)
    anchors = []
    a.shape.anchor = lambda *q, **k: anchors.append(q)
    ok = c.send_fpose(a, c.t, 90.0, 60.0, 0.0, 1.0, 3.0, "slip")
    own0 = a.own
    if honoured:
        assert ok is False and not anchors, "the shape is not anchored at the refused spot"
    else:
        assert ok is True and anchors, "e25: the shape was anchored at the refused spot"
    # the heading nudge's own-pose write (e25: r.own set to the refused spot)
    a.cam = (c.t, 90.0, 60.0, None)
    c.out(a, "fpose 90.00 60.00 0.00 1.00 3.00")
    if honoured:
        assert c.refused_now(a) and a.own == own0


@pytest.mark.parametrize("seed", [3, 8])
def test_the_hand_move_case_with_turns_keeps_its_pose_sets_off_other_bodies(seed):
    """pair_hand with hand moves that turn the robots (seeds 3 and 8 pass on e25): the first e25b version (a lost
    robot's believed pose blocking pose sets, and the cone ranking a pair's drives) failed both, with 4 pose sets onto
    another body each."""
    r = _case("pair_hand", seed, "2026-11-05d")
    assert r["pass"] and r["pose_set_wrong_n"] == 0, r["why"]


def test_a_lost_robots_believed_pose_alone_blocks_nothing_by_default(monkeypatch):
    c, out, logs = _ctrl()
    a = _place(c, "A", 40.0, 60.0, 0.0)
    b = _place(c, "B", 90.0, 60.0, 0.0, lost=True)
    b.cam = (c.t, 20.0, 20.0, None)               # its last sighting is elsewhere; only its belief sits on the spot
    assert c.out(a, "fpose 90.50 60.50 0.00 1.00 3.00") is True
    monkeypatch.setattr(FC, "POSE_LOST_BELIEF", True)
    assert c.out(a, "fpose 90.50 60.50 0.00 1.00 3.00") is False, "MIRLT_POSE_SET_LOST_BELIEF=1: the audit's way"


# ------------------------------------------------------------------------------------------------------------ minor
def test_the_tip_cases_exercise_the_low_end_drive():
    """The audit's F1: the low-end drive was skipped at 0.05 s in every tip run (no hung RAW row yet)."""
    new = _case("tip_tail_11.5", 1, "2026-11-05d")
    assert new["pass"] and new["counts"].get("tilt_low_end", 0) >= 1, new["counts"]
    old = _case("tip_tail_11.5", 1, "2026-11-05d", env={"MIRLT_SIM_HANG_ROWS": "0"})
    assert old["counts"].get("tilt_low_end", 0) == 0, old["counts"]


def test_a_hung_robot_driven_toward_its_low_end_moves_over():
    import freeroam_fastsim as F
    s = F.Sim(1, 0.001, edge_physics=True)
    s.hang_e25 = True
    b = s.bots[s.names[0]]
    b.x, b.y, b.th = 3.0, 60.0, 180.0              # nose out: the low end ahead
    le = s.low_end(b)
    assert le is not None and le[0] > 0.5
    assert s.frees_e25(b, {"rev": False}) is (F.HANG_OUTWARD is True), "a forward drive (toward the low end) moves it"
    assert s.frees_e25(b, {"rev": True})


def test_slow_pi_counts_body_contacts():
    import e25_cases as E
    s = E.make_sim("slow_pi", 1, hours=0.003)
    summ = s.run()
    s.stats["contacts"], s.stats["contact_s"] = 0, 0.0
    s.stats["watchdog_stops"] = 0
    assert E.result(s, summ, 0.0)["pass"] is True
    s.stats["contacts"], s.stats["contact_s"] = 3, 12.0
    r = E.result(s, summ, 0.0)
    assert r["pass"] is False and "body contacts 3" in r["why"]


def test_hand_moves_turn_the_robot():
    import e25_cases as E
    s = E.make_sim("carried", 2, hours=0.026)
    th0 = {n: b.th for n, b in s.bots.items()}
    s.run()
    assert s.hand and s.hand[0][4] is not None, "the carried robot is put down at a heading of its own"


# -------------------------------------------------------------------------------------------------- the switches
def test_every_e25b_switch_is_in_the_safety_group_with_its_old_way():
    rows = {s[0]: s for s in SG.SWITCHES}
    for env, default, old in (("MIRLT_TILT_FIRST", "1", "0"), ("MIRLT_ID_DRIVE_CONE", "1", "0"),
                              ("MIRLT_ID_DRIVE_REFUSED", "1", "0"), ("MIRLT_TILT_RECOVER", "1", "0"),
                              ("MIRLT_TILT_PARAMS_PUSH", "1", "0"), ("MIRLT_POSE_SET_BODY_FIRST", "1", "0"),
                              ("MIRLT_POSE_REFUSAL_HONOURED", "1", "0"), ("MIRLT_HEADING_UNKNOWN_SAFE", "1", "0"),
                              ("MIRLT_BACKOUT_ON_BOARD", "1", "0"), ("MIRLT_POSE_SET_LOST_BELIEF", "0", "1")):
        assert env in rows and rows[env][1] == default and rows[env][2] == old and rows[env][5] == "e25b", env
    doc = open(os.path.join(REPO, "docs", "how-to", "safety-group.md")).read()
    for env in rows:
        if rows[env][5] == "e25b":
            assert env in doc, env
