"""e31b (the 10-11 Dec battery-out run, docs/results/home-2026-12-10-e30-battery): health monitoring and parking.
A failed wheel found from the real run's own wheel rows; the battery floor checked first; a parked robot put to sleep
only after its run has ended; corner pockets outside the loop; the calibration guard; lost-moment frames; the recorder
restarted when every camera is silent; phone pushes; the calibration revert tool. Offline only: nothing here touches a
robot, a Pi or a camera.

Changelog: e31b-tests-2026-12-11a first version.
"""
import csv
import json
import os
import sys

import pytest

FLEET = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.dirname(os.path.dirname(FLEET))
sys.path.insert(0, FLEET)

import frame_watch as FW        # noqa: E402
import freeroam_core as FC      # noqa: E402
import notify as NT             # noqa: E402
import safety_group as SG       # noqa: E402
import safety_rules as SR       # noqa: E402

BOARD = (0.0, 0.0, 122.0, 122.0)
NEW = ("MIRLT_PARK_FIRST", "MIRLT_SLEEP_CONFIRM", "MIRLT_PARK_OFF_LOOP", "MIRLT_WHEEL_FAIL", "MIRLT_CAL_SAVE_GUARD",
       "MIRLT_LOST_FRAMES", "MIRLT_REC_RESTART", "MIRLT_L0_RETRY", "MIRLT_HEALTH_CHECK")
DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data", "battery_run_wheels.csv")


def ctl(names=("Left", "Center", "Right"), **kw):
    sent, rows = [], []
    c = FC.Controller(list(names), BOARD, lambda n, t: sent.append((n, t)), lambda tb, r: rows.append((tb, r)),
                      pose_source="blend", **kw)
    c.quiet_push = True
    return c, sent, rows


@pytest.fixture(autouse=True)
def _no_push(monkeypatch, tmp_path):
    monkeypatch.delenv("MIRLT_NTFY_TOPIC", raising=False)
    monkeypatch.setenv("MIRLT_CONF_DIR", str(tmp_path))
    NT._sent.clear()


def test_e31b_switches_default_on_and_the_old_way_stays(monkeypatch):
    doc = open(os.path.join(REPO, "docs", "how-to", "safety-group.md")).read()
    for env in NEW:
        monkeypatch.delenv(env, raising=False)
        assert SG.flag(env) and SG.DEFAULT[env] == "1"
        monkeypatch.setenv(env, "0")
        assert not SG.flag(env)
        assert "`%s`" % env in doc


def test_train_hold_is_an_option_off_by_default(monkeypatch):
    monkeypatch.delenv("MIRLT_TRAIN_HOLD", raising=False)
    assert SG.value("MIRLT_TRAIN_HOLD") == "0"
    for v in ("noescape", "hold"):
        monkeypatch.setenv("MIRLT_TRAIN_HOLD", v)
        assert SG.value("MIRLT_TRAIN_HOLD") == v


def test_free_roam_floor_is_15():
    assert SR.battery_floor("freeroam") == 15


# ------------------------------------------------------------------------------------------- the failed wheel
def _replay(c, name, rows):
    for (t, wl, wr, on) in rows:
        c.t = t
        c.on_wheels(name, t, wl, wr, on)
        if c.R[name].__dict__.get("wheel_strikes_due"):
            c.wheel_judge(c.R[name])


def _rows(robot):
    out = []
    with open(DATA) as f:
        for r in csv.DictReader(l for l in f if not l.startswith("#")):
            if r["robot"] == robot:
                out.append((float(r["t_s"]), float(r["wl_rpm"]), float(r["wr_rpm"]), r["step_on"] == "1"))
    return out


def test_the_real_dead_wheel_is_found_and_a_healthy_robot_never(monkeypatch):
    """Replays the battery-out run's own wheel rows: Center's right wheel stopped at 2036 s; Left was healthy."""
    monkeypatch.setattr(FC, "WHEEL_FAIL", True)
    c, sent, rows = ctl()
    for r in c.R.values():
        r.mode = "idle"
    _replay(c, "Left", _rows("Left"))
    assert not c.R["Left"].__dict__.get("wheel_failed")
    _replay(c, "Center", _rows("Center"))
    C = c.R["Center"]
    assert C.wheel_failed == "right"
    t_fail = [r_["t"] for tb, r_ in rows if tb == "wheels" and r_["robot"] == "Center"]
    assert C.mode == "out" and "wheel failed" in C.out_why
    first_bad = min(r_["t"] for tb, r_ in rows if tb == "wheels" and r_["robot"] == "Center" and r_["ratio"] <= 0.28)
    assert first_bad >= 2036.0                       # no strike before the wheel stopped
    assert c.cal_refused("Center") and not c.cal_refused("Left")
    assert t_fail


def test_wheel_check_off_is_e30(monkeypatch):
    monkeypatch.setattr(FC, "WHEEL_FAIL", False)
    c, _s, _r = ctl()
    c.R["Center"].mode = "idle"
    _replay(c, "Center", _rows("Center"))
    assert not c.R["Center"].__dict__.get("wheel_failed")


def test_mostly_failed_steps_refuse_the_calibration(monkeypatch):
    monkeypatch.setattr(FC, "CAL_SAVE_GUARD", True)
    c, _s, _r = ctl()
    c.R["Left"].step_counts = [90, 10]
    c.R["Center"].step_counts = [50, 48]
    assert c.cal_refused("Left") is None
    assert "failed" in c.cal_refused("Center")
    monkeypatch.setattr(FC, "CAL_SAVE_GUARD", False)
    assert c.cal_refused("Center") is None


# ------------------------------------------------------------------------------------------- the floor first, the sleep
def test_a_robot_at_the_floor_parks_whatever_else_holds_it(monkeypatch):
    """The battery-out run: Center stood 'idle' at its floor for 36 min; an identity hold (one of the silent branches)
    stands in for whatever held it."""
    monkeypatch.setattr(FC, "PARK_FIRST", True)
    c, sent, _r = ctl(("Center",), battery_floor=15)
    r = c.R["Center"]
    c.on_battery("Center", 14, 0.0)
    r.mode, r.own, r.cam = "idle", (0.0, 60.0, 60.0, 0.0, "x"), (0.0, 60.0, 60.0, 0.0)
    r.id_hold_until = 1e9
    assert c.park_due(r)
    c.go_park(r, "battery 14 % (floor 15 %)")
    assert r.mode in ("parking", "out")


def test_sleep_waits_for_the_run_to_end_and_retries_until_silent(monkeypatch):
    monkeypatch.setattr(FC, "SLEEP_CONFIRM", True)
    c, sent, _r = ctl(("Left",))
    r = c.R["Left"]
    r.own, r.cam = (0.0, 30.0, 30.0, 0.0, "x"), (0.0, 30.0, 30.0, 0.0)
    c.t = 0.0
    c.parked(r)
    assert ("Left", "stop") in sent and ("Left", "sleep 0") not in sent     # e30 sent both at once: refused
    c.on_runend("Left")
    c.t = 0.1
    c.sleep_watch(r)
    assert ("Left", "sleep 0") in sent
    c.on_busy("Left")                                 # refused: its run had not ended after all
    c.t = 0.2
    c.sleep_watch(r)
    assert sent[-1] == ("Left", "stop")
    c.on_sleep_said("Left")
    assert r.sleep_job["asleep"]


def test_sleep_old_way_sends_both(monkeypatch):
    monkeypatch.setattr(FC, "SLEEP_CONFIRM", False)
    c, sent, _r = ctl(("Left",))
    r = c.R["Left"]
    r.own, r.cam = (0.0, 30.0, 30.0, 0.0, "x"), (0.0, 30.0, 30.0, 0.0)
    c.parked(r)
    assert ("Left", "sleep 0") in sent


def test_the_corner_pocket_is_off_the_loop(monkeypatch):
    import coord as CO
    monkeypatch.setattr(FC, "COORD", "train")
    c, _s, _r = ctl(("Left",))
    r = c.R["Left"]
    r.own, r.cam = (0.0, 30.0, 30.0, 0.0, "x"), (0.0, 30.0, 30.0, 0.0)
    r.mode = "idle"
    sp = c.pocket_spot(r)
    assert sp is not None
    end = sp[2].end
    loop = CO.Route(CO.rounded_rect(BOARD, CO.INSET, CO.LOOP_RC))
    assert loop.project(end[0], end[1])[3] >= FC.REFLEX_CC          # away from the loop's line
    assert min(end[0], end[1]) >= FC.HALF                           # the body on the board


# ------------------------------------------------------------------------------------------- frames, recorder, pushes
def test_lost_frames_are_labelled_and_paced(monkeypatch):
    c, _s, rows = ctl(("Left",))
    r = c.R["Left"]
    r.own, r.cam = (0.0, 40.0, 40.0, 0.0, "x"), (0.0, 41.0, 40.0, 0.0)
    r.lost = dict(drive=10.0)
    c.t = 5.0
    c.lost_frame(r, "lost", (40.0, 40.0), None)
    c.lost_frame(r, "lost", (40.0, 40.0), None)                     # within LOST_FRAME_EVERY_S: skipped
    lf = [x for tb, x in rows if tb == "lost_frames"]
    assert len(lf) == 1 and lf[0]["label"] == "odometry"
    assert lf[0]["label_sd_cm"] == pytest.approx(FC.LABEL_BASE_CM + FC.LABEL_PER_CM * 10.0)
    assert c.pictures and c.pictures[-1]["why"].startswith("lost-frame")


def test_recorder_restarted_when_every_camera_is_silent():
    now = [0.0]
    calls = []
    w = FW.FrameWatch(["overhead", "side"], thread=False, clock=lambda: now[0], say=lambda s: None,
                      restart_fn=lambda: calls.append(now[0]))
    w._restart = lambda: w.restart_fn()             # synchronous for the test
    import threading
    orig = threading.Thread

    class T:
        def __init__(self, target=None, daemon=None, **k):
            self.t = target

        def start(self):
            self.t()
    FW.threading.Thread = T
    try:
        for k in range(40):
            now[0] = 0.5 * k
            w.saw("overhead")
            w.saw("side")
            w.check()
        t0 = now[0]
        for k in range(1, 60):                       # 30 s with no picture from either camera
            now[0] = t0 + 0.5 * k
            w.check()
        assert len(calls) == 1 and calls[0] - t0 >= FW.RESTART_AFTER_S
        w2 = FW.FrameWatch(["overhead", "side"], thread=False, clock=lambda: now[0], say=lambda s: None,
                           restart_fn=lambda: calls.append(-1))
        for k in range(40):                          # one camera still sending: not the recorder
            now[0] = 100 + 0.5 * k
            w2.saw("overhead")
            w2.saw("side")
            w2.check()
        for k in range(1, 60):
            now[0] = 120 + 0.5 * k
            w2.saw("side")
            w2.check()
        assert -1 not in calls
    finally:
        FW.threading.Thread = orig


def test_push_without_a_topic_is_logged_only(monkeypatch):
    got = []
    NT.set_log(got.append)
    try:
        assert NT.push("Center: FAILED WHEEL", "words", tag="wheel", now=1.0) is False
        assert NT.push("Center: FAILED WHEEL", "words", tag="wheel", now=2.0) is False     # not repeated
        assert len(got) == 1 and got[0]["sent"] == 0
    finally:
        NT.set_log(None)


def test_cal_revert_rebuilds_the_start_state(tmp_path):
    import cal_revert as CR
    import steady_learn as SL
    ses = tmp_path / "ses"
    ses.mkdir()
    cols = ["t", "robot", "surface", "kind", "legs", "n_A", "refused_A", "n_arc", "q_rand"]
    vals = dict(wheel_scale=0.9906, wheel_scale_rev=0.9929, gyro_scale=0.9879, gyro_drift_dps=0.55, cam_lag_s=0.0,
                arc_k_scale=0.9218, arc_d_scale=0.9859, track_cm=9.18, asym=-0.0033)
    for k in vals:
        cols += [k, k + "_sd"]
    with open(ses / "calib_learn.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(cols)
        row = ["1", "Center", "home", "arc", "191", "151", "40", "861", "0.03"]
        for k, v in vals.items():
            row += [v, 0.005]
        w.writerow(row)
    conf = tmp_path / "conf"
    assert CR.main(["--robot", "Center", "--session", str(ses), "--conf-dir", str(conf), "--write"]) == 0
    L = SL.load(str(conf), "home", ["Center"])["Center"]
    assert L.values()["arc_k_scale"][0] == pytest.approx(0.9218)
    assert L.values()["wheel_scale"][0] == pytest.approx(0.9906)
    d = json.load(open(conf / "steady_learn.json"))
    assert d["surfaces"]["home"]["Center"]["reverted"]["from_session"] == "ses"


def test_dead_wheel_in_the_simulator_is_found_and_parked():
    """The fast simulator's dead wheel (Center's right from 60 s) against the controller's check, 6 minutes."""
    import freeroam_fastsim as FS
    s = FS.Sim(3, 0.1, new_fw=True, dead_robot=False, pi_freeze=False, dropouts=False, out_dir=None, sensors=True)
    s.bots["Center"].dead_wheel = ("R", 60.0)
    s.ctrl.quiet_push = True
    s.run()
    C = s.ctrl.R["Center"]
    assert C.__dict__.get("wheel_failed") == "right"
    assert C.mode == "out"
    assert not any(r.__dict__.get("wheel_failed") for n, r in s.ctrl.R.items() if n != "Center")


def test_e31c_parking_after_a_robot_kept_out_at_the_start_does_not_crash():
    """(e31c, home 11 Dec 08:31: Center kept out at the start, then Left's failed wheel parked it: the run crashed with
    "'dict' object is not callable", because the start's kept-out record had become an instance dict named parked)"""
    c, sent, rows = ctl(names=("Left", "Right"))
    assert c.on_parked("Center", 36.1, 53.2, "calibration: failed") is not None
    assert callable(c.parked)
    r = c.R["Left"]
    r.out_why = "left wheel failed"
    c.parked(r)                     # must not raise
    assert "Center" in c.parked_start


def test_e31c_a_window_where_something_held_both_wheels_is_not_a_wheel_strike(monkeypatch):
    """(e31c-2) a front stop with BOTH wheels held (pressed against something) is excused"""
    c, sent, rows = ctl(names=("Left", "Right"))
    r = c.R["Left"]
    for k in range(3):                                   # three full windows, the left wheel never turning
        c.t = 100.0 + 40.0 * k
        c.event(r, "front stop", "its own front sensor stopped the step")
        t0 = c.t
        for i in range(200):
            c.on_wheels("Left", t0 + 0.2 * i, 0.0, 30.0 if i % 10 == 0 else 0.0, True)
        c.t = t0 + 40.0
        if r.__dict__.get("wheel_strikes_due"):
            c.wheel_judge(r)
    assert not r.__dict__.get("wheel_failed")


def test_e31c_a_dead_wheel_with_stuck_calls_is_still_found(monkeypatch):
    """(e31c) "stuck" and failed steps are what a dead wheel causes itself: they don't excuse the window"""
    c, sent, rows = ctl(names=("Left", "Right"))
    r = c.R["Left"]
    for k in range(3):
        c.t = 100.0 + 40.0 * k
        c.event(r, "stuck", "drive commanded, the camera saw it move 0.2 cm in 3 s")
        t0 = c.t
        for i in range(200):
            c.on_wheels("Left", t0 + 0.2 * i, 0.0, 30.0, True)
        c.t = t0 + 40.0
        if r.__dict__.get("wheel_strikes_due"):
            c.wheel_judge(r)
    assert r.__dict__.get("wheel_failed") == "left"



def test_e31c2_one_wheel_frozen_by_a_front_stop_is_still_found(monkeypatch):
    """(e31c-2, the 11 Dec 08:31 analysis: Left's left encoder frozen, right wheel turning, front stops seeing Center's
    face 10 cm away: a real stall, called)"""
    c, sent, rows = ctl(names=("Left", "Right"))
    r = c.R["Left"]
    for k in range(3):
        c.t = 100.0 + 40.0 * k
        c.event(r, "front stop", "its own front sensor stopped the step")
        t0 = c.t
        for i in range(200):
            c.on_wheels("Left", t0 + 0.2 * i, 0.0, 30.0, True)
        c.t = t0 + 40.0
        if r.__dict__.get("wheel_strikes_due"):
            c.wheel_judge(r)
    assert r.__dict__.get("wheel_failed") == "left"
