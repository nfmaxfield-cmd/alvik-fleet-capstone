"""e25b (the independent audit of e25, 4-5 Dec 2026): each finding fixed, each with a test that fails on e25's way
(the switch at its old value, or the e25 code path) and passes now. Offline only: the controller, the simulator cases.

  F15  a hand-moved robot hung at an edge: tilt recovery before any rescue / identity rung (MIRLT_TILT_FIRST), the
       identity drive's room over its heading-doubt cone (MIRLT_ID_DRIVE_CONE), a drive refused for tilt not re-sent
       (MIRLT_ID_DRIVE_REFUSED); the carry_edge case.
  F8   the tilt settings sent at every run start (MIRLT_TILT_PARAMS_PUSH, MIRLT_TILT_RECOVER, MIRLT_PITCH_SIGN).
  F3   pose sets: bodies first, lost robots' too (MIRLT_POSE_SET_BODY_FIRST); refusals honoured (MIRLT_POSE_REFUSAL_
       HONOURED); pair_hand seed 6.
  minor: slow_pi counts contacts; the tip cases exercise the low-end drive; hand moves turn the robot.

Changelog: e25b-2026-12-05a first version. e25b-2026-12-05b the overnight run's items (N1-N4, N6, N7). e29-2026-12-10: the carry_edge baseline turns e29's switches off too. e34-2026-12-14: the carry_edge baseline turns e34's off-plan steer off too (e25's way halted off plan).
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
    if len(tag) > 60:                   # (e28 b) many switches: a short digest keeps the file name legal
        import hashlib
        tag = "_" + hashlib.md5(tag.encode()).hexdigest()[:12] + fw[-3:]
    out = os.path.join(os.environ.get("TMPDIR", "/tmp"), "e25bt-%d" % os.getpid())
    cmd = [sys.executable, os.path.join(FLEET, "e25_cases.py"), "run", case, "--seed", str(seed), "--fw", fw, "--out",
           out, "--tag", tag]
    if hours:
        cmd += ["--hours", str(hours)]
    p = subprocess.run(cmd, capture_output=True, text=True, env=e, timeout=900)
    assert p.returncode == 0, p.stderr[-800:]
    return json.load(open(os.path.join(out, "%s%s-%d.json" % (case, tag, seed))))


OLD_F15 = {"MIRLT_TILT_FIRST": "0", "MIRLT_ID_DRIVE_CONE": "0", "MIRLT_ID_DRIVE_REFUSED": "0"}
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import e26_old                     # noqa: E402  (e26)
E26_OLD = dict(e26_old.ENV)        # (e26) every e26 part on its old way (the e25b mechanisms on their own numbers)
E26_OLD["MIRLT_CAMERA_OBJECTS"] = "keep"   # (e29c) camera objects kept out, as e25b had them
E26_OLD["MIRLT_LATE_CRAWL"] = "0"          # (e37) the late-fix crawl off, as e25b had it: with it the pair_hand case on
                                           # old firmware passes 3 of 8 seeds, without it 4 of 8 (seed 3 flips: named
                                           # after 315 s, not 15 s); an open item in the e37 build report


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
    # (e28 b) e25's way: e26's and e28's parts off too (e28's small tries and heading fixes free this hang as well)
    e28_old = {s_[0]: s_[2] for s_ in SG.SWITCHES if s_[-1] in ("e28", "e29") and s_[0] != "MIRLT_TILT_HEADING"}
    # ((e29) e29's parts off too: its re-measure after two failed curve searches frees this hang as well)
    # ((e34) e34's off-plan steer off too: e25's way halted off plan, and steering on happens to free this hang)
    old = _case("carry_edge", 1, "2026-11-05d", env=dict(OLD_F15, **E26_OLD, **e28_old, MIRLT_OFFPLAN_STEER="0"))
    assert old["pass"] is False and old["longest_hang_s"] > 200.0, old["why"]
    new = _case("carry_edge", 1, "2026-11-05d")
    assert new["pass"], new["why"]


@pytest.mark.parametrize("on", [True, False])
def test_with_its_heading_unknown_near_an_edge_only_the_low_end_drive_and_no_spot_turn(monkeypatch, on):
    """carry_edge seed 4 (found while checking F15 with the stricter simulator): after a 37 cm correction its heading
    was 113 deg off; a creep turned on the spot 3.9 cm from the edge and a forward recovery try took it over."""
    monkeypatch.setattr(FC, "HEADING_UNKNOWN_SAFE", on)
    monkeypatch.setattr(FC, "HUNG_TRIES", False)   # (e28) e25b's rule; e28's small tries in its own frame: test_e28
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
    # (e26) e25b's gate on its own numbers (every e26 part on its old way). With e26's defaults this case on old
    # firmware is a KNOWN REGRESSION (seed 3: not named in time; 8 seeds: 3 / 8 pass, 4 pose sets onto another body,
    # e25b 6 / 8 and 1): docs/build-reports/e26-tracking-and-planning.md, open item 1
    r = _case("pair_hand", seed, "2026-11-05d", env=E26_OLD)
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
                              ("MIRLT_BACKOUT_ON_BOARD", "1", "0"), ("MIRLT_POSE_SET_LOST_BELIEF", "0", "1"),
                              ("MIRLT_DROP_MARKS", "guarded", "e10"), ("MIRLT_LIFT_SEARCH", "0", "1"),
                              ("MIRLT_HUNG_OWN_SENSORS", "1", "0"), ("MIRLT_TILT_ROBOT_AWAY", "1", "0"),
                              ("MIRLT_WHEELS_CHECK", "1", "0")):
        assert env in rows and rows[env][1] == default and rows[env][2] == old and rows[env][5] == "e25b", env
    doc = open(os.path.join(REPO, "docs", "how-to", "safety-group.md")).read()
    for env in rows:
        if rows[env][5] == "e25b":
            assert env in doc, env


# ------------------------------------------------- the overnight home run of 4 Dec (night report, "(1) For e25b")
class _WS:
    """A stand-in workspace that records drop_at's depth and the cells cleared."""
    cell = 2.5
    board = BOARD

    def __init__(self):
        self.drops, self.cleared = [], []

    def drop_at(self, x, y, h, reach, depth_cm=30.0):
        self.drops.append(depth_cm)
        return 3

    def clear_drops(self, x, y, rad):
        self.cleared.append((x, y))
        return 0


@pytest.mark.parametrize("mode", ["guarded", "e10"])
def test_n1_drop_marks_need_a_confirmed_heading_and_are_shallow(monkeypatch, mode):
    monkeypatch.setattr(FC, "DROP_GUARDED", mode == "guarded")
    c, out, logs = _ctrl()
    r = _place(c, "A", 60.0, 60.0, 0.0)
    c.ws = _WS()
    c.felt(r, "plywood edge at 60 60 0 bottom")
    r.head_unknown = c.t                                   # a far correction: heading not confirmed
    c.felt(r, "plywood edge at 60 60 0 bottom")
    if mode == "guarded":
        assert len(c.ws.drops) == 1 and c.ws.drops[0] < 10.0, "one shallow mark; none on the unconfirmed heading"
        assert c.counts.get("drops_unmapped") == 1
    else:
        assert c.ws.drops == [30.0, 30.0], "e10: every drop 30 cm deep"


def test_n1_a_camera_track_clears_drop_cells_and_the_site_map_can_be_reset(tmp_path):
    import proven_workspace as PW
    ws = PW.ProvenWorkspace(BOARD)
    ws.see(BOARD)
    k = ws.drop_at(60.0, 60.0, 0.0, 4.0)
    assert k > 0 and ws.clear_drops(66.0, 60.0, 4.0) > 0
    p = PW.site_path(str(tmp_path), "home")
    ws.save(p)
    words = PW.reset_site(str(tmp_path), "home")
    assert "set aside" in words and not os.path.exists(p)
    assert [f for f in os.listdir(os.path.dirname(p)) if f.startswith("home.json.reset-")]
    assert "nothing to reset" in PW.reset_site(str(tmp_path), "home")


def test_n1_the_launcher_has_ws_reset():
    sh = open(os.path.join(REPO, "run-fleet-pi.sh")).read()
    assert "  ws-reset)" in sh and "proven_workspace.py reset" in sh


def _raw(c, n, t, lv, v=0.0):
    c.on_raw_full(n, t, v, 0.0, 0.0, abs(v) < 0.05, 0.0, 50.0, lv)


@pytest.mark.parametrize("on", [True, False])
def test_n2_a_lift_seen_by_its_line_sensors_starts_a_board_wide_search(monkeypatch, on):
    monkeypatch.setattr(FC, "LIFT_SEARCH", on)
    c, out, logs = _ctrl()
    r = _place(c, "A", 30.0, 30.0, 0.0)
    for k in range(5):
        _raw(c, "A", 1.0 + 0.1 * k, (50.0, 55.0, 48.0))
    for k in range(8):
        _raw(c, "A", 1.5 + 0.1 * k, (650.0, 654.0, 605.0))       # 4 Dec 21:36:10, Right lifted
    _raw(c, "A", 2.4, (49.0, 55.0, 60.0))                         # put down
    assert c.counts.get("lifts_seen") == 1 and r.__dict__.get("lifted_t") is not None
    if on:
        assert r.lost is not None and r.head_unknown is not None
        fx, fy, rad = c.search_focus["A"]
        assert rad > 80.0, "the whole board, not its old spot"
    else:
        assert r.lost is None


def test_n2_a_hang_is_not_a_lift():
    c, out, logs = _ctrl()
    _place(c, "A", 30.0, 30.0, 0.0)
    for k in range(5):
        _raw(c, "A", 1.0 + 0.1 * k, (50.0, 55.0, 48.0), v=3.0)
    for k in range(8):
        _raw(c, "A", 1.5 + 0.1 * k, (900.0, 900.0, 900.0), v=3.0)  # driven over the edge: wheels turning
    _raw(c, "A", 2.4, (49.0, 55.0, 60.0), v=0.0)
    assert not c.counts.get("lifts_seen")


@pytest.mark.parametrize("on", [True, False])
def test_n4_a_keep_out_ahead_of_floor_reading_line_sensors_does_not_block_the_drive(monkeypatch, on):
    monkeypatch.setattr(FC, "HUNG_OWN_SENSORS", on)
    c, out, logs = _ctrl()
    r = _place(c, "A", 60.0, 60.0, 0.0)
    c.keepouts.append(dict(x=66.0, y=60.0, r=6.72, t=0.0, robot="B", src="tilt", confirmed=True))
    r.line_now = (c.t, [50.0, 52.0, 49.0])
    tr = FC.Traj.move(c.t + 0.2, (60.0, 60.0), 0.0, 0.0, 8.0, FC.BACK_V, m0=c.margin0(r))
    ok = c.recover_keepout_ok(r, tr, c.t, floor_fwd=bool(c.floor_side(r, True)))
    assert ok is on
    r.line_now = (c.t, [900.0, 52.0, 49.0])                 # one sensor off the floor: the keep-out counts
    assert c.recover_keepout_ok(r, tr, c.t, floor_fwd=bool(c.floor_side(r, True))) is False


@pytest.mark.parametrize("on", [True, False])
def test_n6_tilted_against_another_robot_it_drives_away_from_that_robot(monkeypatch, on):
    monkeypatch.setattr(FC, "TILT_ROBOT_AWAY", on)
    c, out, logs = _ctrl()
    r = _place(c, "A", 36.0, 61.0, 0.0)
    _place(c, "B", 45.0, 61.0, 180.0)                      # touching, ahead of A; 36 cm from the nearest edge
    c.tilt_trip(r, "tilted 6.2 deg")
    ev = [row["text"] for tb, row in logs if tb == "events" and row["kind"] == "tilt stop"]
    if on:
        assert "against B" in ev[-1] and "edge" not in ev[-1].split("(")[1].split(")")[0]
        assert not [q for q in c.keepouts if q.get("src") == "tilt"], "no edge keep-out"
        for k in range(40):
            c.on_raw("A", 0.02 * k, 0.0, 0.0, 0.0)
        n0 = len(out)
        c.recover_step(r)
        sent = [t for n, t in out[n0:] if n == "A" and t.startswith("fs ")]
        assert sent and sent[-1].split()[-2] == "1", "backward: away from B, which is ahead"
    else:
        assert "nearest edge" in ev[-1]


@pytest.mark.parametrize("on", [True, False])
def test_n3_a_correction_says_how_far_its_wheels_drove(monkeypatch, on):
    monkeypatch.setattr(FC, "WHEELS_CHECK", on)
    monkeypatch.setattr(FC, "ID_GUARD", False)
    c, out, logs = _ctrl()
    r = _place(c, "A", 60.0, 60.0, 0.0)
    r.agree_t = 0.5
    for k in range(30):                                    # its wheels drove 3 s at 10 cm/s
        c.t = 1.0 + 0.1 * k
        _raw(c, "A", 1.0 + 0.1 * k, (50.0, 50.0, 50.0), v=10.0)
    c.correct_from_camera(r, c.t, 30.0, 30.0, None, c.t, "named far")
    ev = [row["text"] for tb, row in logs if tb == "events" and row["kind"] == "CORRECTED"]
    if on:
        assert ev and "its wheels drove" in ev[-1] and r.head_unknown is not None
    else:
        assert ev and "its wheels did not move" in ev[-1]


def test_n7_no_identity_drive_is_sent_to_a_robot_reading_a_hang():
    c, out, logs = _ctrl()
    r = _place(c, "A", 60.0, 60.0, 0.0, lost=True)
    for k in range(40):
        c.on_raw("A", 0.02 * k, 0.0, 0.0, 0.0)
    for k in range(6):
        c.on_raw("A", c.t - 0.5 + 0.1 * k, 0.0, -FC.PITCH_NOSE_UP * 9.0, 0.0)
    assert c.low_end(r) is not None and not getattr(r, "tilted", False)
    assert c.pair_part(r, [r], [(70.0, 60.0)]) is None and not [t for n, t in out if t.startswith("fs ")]
