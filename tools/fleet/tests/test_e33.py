"""e33 (the 4-hour run of 11 Dec 19:05, docs/results/home-2026-12-11-e32-right-4h): the heading-check deadlock and the
no-roaming alarm, the stall guard on commanded wheel rpm (firmware 2026-12-12e33), the old one-camera clock held or
guarded, headings from curved chords / reverse starts / contacts, the slip's tilt line, the off-plan line by speed,
the camera bias across the track, heading.csv's columns. Offline only: nothing here touches a robot, a Pi or a camera.

Changelog: e33-tests-2026-12-12a first version.
"""
import csv
import json
import math
import os
import sys

import numpy as np
import pytest

FLEET = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.dirname(os.path.dirname(FLEET))
sys.path.insert(0, FLEET)

import freeroam as FR           # noqa: E402
import freeroam_core as FC      # noqa: E402
import notify as NT             # noqa: E402
import safety_group as SG       # noqa: E402

BOARD = (0.0, 0.0, 122.0, 122.0)
NEW = {"MIRLT_HDCHECK_UNSTICK": ("1", "0"), "MIRLT_ROAM_ALARM": ("1", "0"), "MIRLT_STALL_CMD": ("1", "0"),
       "MIRLT_OLD_CLOCK": ("hold", "e32"), "MIRLT_HEADING_SOURCES": ("1", "0"), "MIRLT_PARKED_REID": ("0", "0"),
       "MIRLT_SLIP_TILT": ("own", "e32"), "MIRLT_OFFPLAN_SCATTER": ("1", "0"), "MIRLT_CAM_BIAS_TRACK": ("1", "0")}
RUN11 = "/home/claude/work/run11/20261211-190551-freeroam"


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


def test_e33_switches_default_on_and_the_old_way_stays(monkeypatch):
    doc = open(os.path.join(REPO, "docs", "how-to", "safety-group.md")).read()
    for env, (d, old) in NEW.items():
        monkeypatch.delenv(env, raising=False)
        assert SG.DEFAULT[env] == d and SG.OLD[env] == old
        monkeypatch.setenv(env, old)
        assert SG.value(env) == old
        assert "`%s`" % env in doc
    monkeypatch.setenv("MIRLT_OLD_CLOCK", "guard")
    assert SG.value("MIRLT_OLD_CLOCK") == "guard"
    monkeypatch.setenv("MIRLT_PARKED_REID", "touch")            # tried, off by default (gates: no gain)
    assert SG.value("MIRLT_PARKED_REID") == "touch"


# ------------------------------------------------------------------------------------------- 1. the deadlock
def _in_crawl(c, r):
    """r roaming, then an off-plan heading re-set, then its check crawl sent (as at 67.6 min)."""
    r.own = (0.0, 60.0, 60.0, 0.0, "idle")
    r.cam = (0.0, 60.0, 60.0, 0.0)
    r.hd_confirm = dict(t=c.t, why="off-plan heading re-set (44 deg)", tries=0, stage="crawl", c0=(60.0, 60.0), L=8.0,
                        h_own=0.0, prec=2.0, t_c0=c.t)
    sid = c.send_step(r, "fs %d D 60 60 68 60 0 2.4 0 -")
    r.move = dict(kind="hdconfirm", cell=None, turn=0.0, L=8.0, v=2.4, t0=c.t, p0=(60.0, 60.0), h0=0.0, h1=0.0,
                  end=(68.0, 60.0), phase="turn", n=1, drive_id=sid, turn_id=None, t_drive=None, adj_scale=1.0,
                  rev=False)
    r.mode = "move"
    dropped = r.next_id
    r.next_id += 1
    r.steps[dropped] = dict(text="fs %d (dropped piece)" % dropped, status="dropped", t_sent=c.t - 0.2)
    return dropped


@pytest.mark.parametrize("unstick", [False, True])
def test_a_crawl_halted_by_a_cross_timed_dropped_piece(monkeypatch, unstick):
    monkeypatch.setattr(FC, "HDC_UNSTICK", unstick)
    c, sent, rows = ctl(names=("Right",))
    c.t = 100.0
    r = c.R["Right"]
    dropped = _in_crawl(c, r)
    c.on_step("Right", dropped, "started")              # "a dropped piece 2808 started": halt, end_move
    assert r.move is None
    if not unstick:
        assert r.hd_confirm["stage"] == "crawl"          # e32: stuck for good (no branch for it, no timeout)
        return
    assert r.hd_confirm["stage"] is None and r.hd_confirm["tries"] == 1
    assert c.counts["hd_confirm_unstuck"] == 1


def test_a_check_left_at_crawl_with_no_crawl_restarts_and_is_bounded(monkeypatch):
    monkeypatch.setattr(FC, "HDC_UNSTICK", True)
    c, sent, rows = ctl(names=("Right",))
    c.t = 100.0
    r = c.R["Right"]
    r.own = (0.0, 60.0, 60.0, 0.0, "idle")
    r.hd_confirm = dict(t=c.t, why="x", tries=0, stage="crawl", c0=(60.0, 60.0), L=8.0)
    r.move = None
    for k in range(FC.HDC_MAX_CRAWLS):
        r.hd_confirm["stage"] = "crawl"
        c.heading_confirm_step(r)
    assert r.hd_confirm is None                          # planned as before, its doubt in the edge rule
    r.hd_confirm = dict(t=c.t - 0.6 * c.roam_n_s(r), why="x", tries=0, stage=None)
    c.heading_confirm_step(r)
    assert r.hd_confirm is None and c.counts["hd_confirm_timeboxed"] == 1


def test_no_roaming_for_n_is_said_pushed_and_drops_the_check(monkeypatch):
    monkeypatch.setattr(FC, "ROAM_ALARM", True)
    pushed = []
    monkeypatch.setattr(NT, "push", lambda title, text, tag="", now=None: pushed.append((title, tag)))
    c, sent, rows = ctl(names=("Right",))
    r = c.R["Right"]
    c.t = 0.0
    r.move = dict(kind="route", v=9.0)
    c.roam_watch(r)
    r.move = dict(kind="creep", v=2.4)
    r.hd_confirm = dict(t=1.0, why="x", tries=0, stage="crawl")
    for k in range(1, 400):
        c.t = float(k)
        c.roam_watch(r)
    assert c.counts["roam_alarms"] == 1 and pushed == [("Right: NOT ROAMING", "hang")]
    assert r.hd_confirm is None
    ro = [row for tb, row in rows if tb == "roam"]
    assert ro and ro[0]["what"] == "not roaming" and "hd_confirm" in ro[0]["held_by"]
    assert ro[0]["gap_s"] == pytest.approx(FC.ROAM_N_FLOOR_S + 1.0, abs=1.01)
    r.move = dict(kind="route join", v=9.0)
    c.t = 401.0
    c.roam_watch(r)
    assert r.roam_alarm is None and [row for tb, row in rows if tb == "roam"][-1]["what"] == "roaming again"


def test_roaming_n_is_derived_from_its_own_gaps():
    c, sent, rows = ctl(names=("Right",))
    r = c.R["Right"]
    assert c.roam_n_s(r) == FC.ROAM_N_FLOOR_S
    r.roam_gaps = [2.0] * 199 + [100.0]
    assert c.roam_n_s(r) == FC.ROAM_N_FLOOR_S
    r.roam_gaps = [2.0] * 300 + [60.0] * 3
    assert c.roam_n_s(r) == pytest.approx(max(FC.ROAM_N_FLOOR_S, 3 * 60.0))


def _bench(env, robots=1, minutes=20, seed=1, **kw):
    import subprocess
    out = subprocess.run([sys.executable, os.path.join(FLEET, "coord_bench.py"), "run", "--seed", str(seed), "--minutes",
                          str(minutes), "--robots", str(robots)] + list(kw.get("args", [])) + ["--env"] + env,
                         capture_output=True, text=True, timeout=1800, cwd=FLEET)
    return json.loads(out.stdout.strip().splitlines()[-1])


def test_bench_replay_of_the_67_min_deadlock_fails_on_e32s_way_and_passes_on_e33():
    old = _bench(["MIRLT_HDCHECK_UNSTICK=0", "MIRLT_ROAM_ALARM=0"], args=["--case", "hdc@0.3"])
    new = _bench(["X=1"], args=["--case", "hdc@0.3"])
    assert old["case_hdc"]["cuts"] >= 1 and new["case_hdc"]["cuts"] >= 1
    assert old["roam_gap_max_s"]["Right"] > old["roam_n_s"]["Right"]          # e32: roaming lost past N
    assert new["roam_gap_max_s"]["Right"] <= new["roam_n_s"]["Right"]          # e33: never
    assert new["hdc_unstuck"] >= 1 and new["falls"] == 0


# ------------------------------------------------------------------------------------------- 2. the stall guard
def _driving(c, name="Left", k=0.0):
    r = c.R[name]
    r.mode = "move"
    r.scale = 1.0
    r.move = dict(kind="loop", phase="drive", t_drive=0.0, t0=0.0, k=k, v=6.0, L=20.0, drive_id=1)
    return r


def _feed(c, name, t0, secs, wl, wr, cmd, hz=35.0):
    n = int(secs * hz)
    for i in range(n):
        c.t = t0 + i / hz
        c.on_wheels(name, c.t, wl, wr, True, cmd=cmd)
    return t0 + n / hz


@pytest.fixture
def stall_ctl(monkeypatch):
    monkeypatch.setattr(FC, "STALL_GUARD", True)
    monkeypatch.setattr(FC, "STALL_CMD", True)
    c, sent, rows = ctl()
    halts = []
    monkeypatch.setattr(c, "halt", lambda r, why: halts.append((r.name, why)))
    monkeypatch.setattr(c, "end_move", lambda r: setattr(r, "move", None))
    return c, rows, halts


def test_the_commanded_still_inner_wheel_of_a_tight_turn_is_not_a_stall(stall_ctl):
    c, rows, halts = stall_ctl
    _driving(c, k=0.05)                                   # planned inner wheel ~13 rpm: e32 judged it
    t = _feed(c, "Left", 0.5, 1.0, 13.0, 40.0, (13.0, 40.0))
    _feed(c, "Left", t, 1.6, 0.0, 40.0, (2.0, 40.0))     # the follower tightened it: commanded 2 rpm, reads 0, 1.6 s
    assert not halts and c.counts.get("stall_cuts_pi", 0) == 0


def test_a_commanded_wheel_that_does_not_turn_is_still_a_stall(stall_ctl):
    c, rows, halts = stall_ctl
    _driving(c)
    t = _feed(c, "Left", 0.5, 1.0, 20.0, 20.0, (20.0, 20.0))
    _feed(c, "Left", t, 1.3, 0.0, 22.0, (20.0, 22.0))
    assert halts == [("Left", "stall")] and c.counts["stall_cuts_pi_single"] == 1


def test_no_single_wheel_call_without_commanded_columns_but_both_wheels_stays(stall_ctl):
    c, rows, halts = stall_ctl
    _driving(c)
    t = _feed(c, "Left", 0.5, 1.0, 20.0, 20.0, None)
    t = _feed(c, "Left", t, 2.0, 0.0, 22.0, None)        # firmware before e33: the Pi cannot know the command
    assert not halts and c.counts.get("stall_single_no_cmd", 0) > 0
    t = _feed(c, "Left", t, 1.3, 0.0, 0.0, None)          # both held: still a call
    assert halts == [("Left", "stall")]
    halts.clear()
    _driving(c)
    t = _feed(c, "Left", t + 1.0, 1.0, 20.0, 20.0, (float("nan"), float("nan")))
    _feed(c, "Left", t, 2.0, 0.0, 22.0, (float("nan"), float("nan")))   # e33 firmware, no setDrive command: not judged
    assert not halts


def test_three_firmware_cuts_are_a_failed_wheel_with_the_commanded_rule(stall_ctl, monkeypatch):
    c, rows, halts = stall_ctl
    failed = []
    monkeypatch.setattr(c, "wheel_failed", lambda r, side, sl, sr, words=None: failed.append(side))
    for k in range(3):
        c.t = 10.0 * k
        c.stall_cut(c.R["Right"], "right", "firmware", None, ended=True)
    assert failed == ["right"] and FC.STALL_FAIL_N_FW_E33 == 3


def test_firmware_logs_the_commanded_rpm_appended_after_raw_n():
    raw = open(os.path.join(REPO, "firmware", "home_lab", "rawlog.h")).read()
    ino = open(os.path.join(REPO, "firmware", "home_lab", "home_lab.ino")).read()
    pose = open(os.path.join(REPO, "firmware", "home_lab", "pose.h")).read()
    assert '#define FW_VERSION "2026-12-12e33"' in ino
    import re
    hdr = "".join(re.findall(r'"([^"]*)"', raw[raw.index("void header()"):raw.index("void start()")]))
    cols = hdr.split(",")[2:]
    assert cols[-3:] == ["raw_n", "cl_rpm", "cr_rpm"]
    fmt_part = raw[raw.index('net::logf("D,RAW'):raw.index("rows,")]
    fmt = "".join(re.findall(r'"([^"]*)"', fmt_part))
    assert fmt.count("%") - 0 == len(cols)                # one value per column
    assert "cmdlog::set(l, r_, millis())" in pose


def test_runner_passes_the_commanded_columns_and_tolerates_old_firmware():
    src = open(os.path.join(FLEET, "freeroam.py")).read()
    assert 'if "cl_rpm" in row:' in src and "cmd=(_fnum(row.get(\"cl_rpm\")), _fnum(row.get(\"cr_rpm\")))" in src
    assert FR._fnum("nan") != FR._fnum("nan")             # nan reaches the guard as "not known"


def test_the_five_real_false_calls_replayed_are_zero():
    res = json.load(open(os.path.join(REPO, "docs", "results", "e33", "stall_replay.json")))
    assert res["real_calls"] == 5 and res["e32_single"] == 5 and res["e32_matching_real"] == 5
    assert res["e33_single"] == 0


# ------------------------------------------------------------------------------------------- 3. the old clock
def _clock_ctl(true_lag, small=False):
    c, sent, rows = ctl(names=("Right",))
    r = c.R["Right"]
    rng = np.random.RandomState(3)
    t, x, v = 0.0, 30.0, 0.0
    r.own_hist, r.cam_raw = [], []
    while t < 12.0:
        v = 8.0 if (int(t / 1.7) % 3) else 0.0             # starts and stops: a clear best
        x += v * 0.05
        r.own_hist.append((t, x, 60.0, 0.0))
        t += 0.05
    for (tt, xx, yy, _h) in r.own_hist[::2]:
        r.cam_raw.append((tt + true_lag, xx + rng.normal(0, 0.2), yy + rng.normal(0, 0.2)))
    r.cam_raw = [q for q in r.cam_raw if q[0] <= 12.0]
    if small:
        r.kind_hist = [(0.0, "rescue out-and-back")]
    c.t = 12.0
    return c, r


def test_old_clock_e32_way_applies_a_fit_at_its_search_edge(monkeypatch):
    monkeypatch.setattr(FC, "OLD_CLOCK", "e32")
    c, r = _clock_ctl(-2.96)
    for k in range(6):
        c.align_clock()
    assert c.clock == pytest.approx(-2.96, abs=0.06)


def test_old_clock_guard_refuses_edge_fits_and_small_moves(monkeypatch):
    monkeypatch.setattr(FC, "OLD_CLOCK", "guard")
    c, r = _clock_ctl(-2.96)
    for k in range(6):
        c.align_clock()
    assert c.clock == 0.0 and c.counts.get("clock_fit_refused_edge", 0) >= 6
    c, r = _clock_ctl(-0.6, small=True)
    for k in range(6):
        c.align_clock()
    assert c.clock == 0.0 and c.counts.get("clock_fit_refused_motion", 0) >= 6
    c, r = _clock_ctl(-0.6)                               # a good fit from roaming motion is still taken
    for k in range(6):
        c.align_clock()
    assert c.clock == pytest.approx(-0.6, abs=0.06)


def test_old_clock_refuses_a_value_that_makes_fixes_arrive_before_they_were_taken(monkeypatch):
    monkeypatch.setattr(FC, "OLD_CLOCK", "guard")
    c, r = _clock_ctl(-0.6)
    c.delays = [0.3] * 150                                # fixes now 0.3 s late; -0.6 would make them -0.3
    for k in range(6):
        c.align_clock()
    assert c.clock == 0.0 and c.counts.get("clock_refused_negative", 0) >= 1


def test_old_clock_hold_keeps_the_starts_value_while_the_smoothing_runs(monkeypatch):
    monkeypatch.setattr(FC, "OLD_CLOCK", "hold")
    monkeypatch.setattr(FC, "CAM_SMOOTH", True)
    monkeypatch.setattr(FC, "CAM_CLOCK", "percam")
    c, r = _clock_ctl(-0.6)
    c.clock = -0.227
    for k in range(6):
        c.align_clock()
    assert c.clock == -0.227 and c.counts.get("clock_held", 0) == 1
    assert c.clock_seen == pytest.approx(-0.6, abs=0.06)          # what it saw is still logged


def test_clock_replay_of_the_real_run_finds_no_true_fit_and_e33_takes_none():
    p = os.path.join(REPO, "docs", "results", "e33", "clock_trap_replay.json")
    res = json.load(open(p))
    st = res["fits_stuck_200_220min"]
    assert st["clear"] >= 5 and st["clear_near_0_3"] == 0 and st["clear_in_small_moves"] == st["clear"]
    for mode in ("guard", "hold"):
        assert res[mode]["final_clock"] == -0.227 and res[mode]["minutes_negative_delay"] == 0


# ------------------------------------------------------------------------------------------- 4. headings
def _arc_own(c, r, t0, t1, R=20.0, v=6.0, h0=0.0):
    r.own_hist = []
    t = t0
    while t <= t1 + 1e-9:
        a = math.radians(h0) + v * (t - t0) / R
        r.own_hist.append((t, 60.0 + R * math.sin(a), 60.0 + R * (1 - math.cos(a)), math.degrees(a)))
        t += 0.05
    return r.own_hist


def test_a_curved_chord_is_compared_with_its_own_chord(monkeypatch):
    monkeypatch.setattr(FC, "HEADING_SOURCES", True)
    c, sent, rows = ctl(names=("Right",))
    r = c.R["Right"]
    h = _arc_own(c, r, 0.0, 3.0)                          # 52 deg of turn over 3 s
    a, b = h[0], h[-1]
    cam_chord = math.degrees(math.atan2(b[2] - a[2], b[1] - a[1]))
    err, turn, d = c.chord_err(r, cam_chord, 0.0, 3.0)
    assert abs(err) < 0.5 and turn > FC.HEAD_CHORD_TURN_DEG
    assert abs(FC.wrap180(cam_chord - a[3])) > 20.0        # e32 compared it with its start heading: ~26 deg "off"


def test_no_heading_within_1_5_s_of_a_contact_or_in_a_reverses_first_half_second(monkeypatch):
    monkeypatch.setattr(FC, "HEADING_SOURCES", True)
    c, sent, rows = ctl(names=("Right",))
    r = c.R["Right"]
    r.contact_t = 10.0
    assert "contact" in c.heading_src_refused(r, 10.2, 11.4)
    assert c.heading_src_refused(r, 11.6, 13.0) is None
    r.rev_t0 = 20.0
    assert "reverse" in c.heading_src_refused(r, 20.2, 21.0)
    assert c.heading_src_refused(r, 20.6, 21.5) is None
    monkeypatch.setattr(FC, "HEADING_SOURCES", False)
    assert c.heading_src_refused(r, 10.2, 11.4) is None


def test_the_motion_heading_on_a_curve_settles_without_a_false_set(monkeypatch):
    monkeypatch.setattr(FC, "HEADING_SOURCES", True)
    monkeypatch.setattr(FC, "MOTION_HEADING", True)
    c, sent, rows = ctl(names=("Right",))
    r = c.R["Right"]
    h = _arc_own(c, r, 0.0, 3.0)
    a, b = h[0], h[-1]
    cam_chord = math.degrees(math.atan2(b[2] - a[2], b[1] - a[1]))
    r.own = (3.0, b[1], b[2], b[3], "drive")
    c.t = 3.1
    r.mh = dict(th=cam_chord, t0=0.0, t=3.0, t_ctrl=3.05, sigma=1.0, state="trusted", cam="side", L=d if (
        d := math.hypot(b[1] - a[1], b[2] - a[2])) else 0.0)
    hc = dict(t=0.0, why="x", tries=0, stage=None)
    r.hd_confirm = hc
    assert c.mh_settles(r, hc)
    assert c.counts.get("hd_confirmed", 0) == 1 and c.counts.get("hd_confirm_set", 0) == 0


# ------------------------------------------------------------------------------------------- 5. slip, off plan, bias
def test_slip_tilt_line_is_its_own_driving_noise(monkeypatch):
    monkeypatch.setattr(FC, "SLIP_TILT", "own")
    c, sent, rows = ctl(names=("Right",))
    r = c.R["Right"]
    lim = FC.SR.tilt_limits()["stand_tilt_deg"]
    c.t = 10.0
    r.fast_t = 9.9
    assert c.slip_tilt_line(r) == 2 * lim                  # driving, no record yet
    r.drive_tilt = list(np.linspace(0.0, 3.0, 3000))
    assert c.slip_tilt_line(r) == pytest.approx(np.percentile(r.drive_tilt, 99.9), abs=0.01)
    r.fast_t = 9.0
    assert c.slip_tilt_line(r) == lim                     # standing or slow: the standing limit


def test_slip_replay_cuts_the_false_calls():
    res = json.load(open(os.path.join(REPO, "docs", "results", "e33", "slip_replay.json")))
    for run in ("20261211-190551-freeroam", "20261211-124014-freeroam"):
        q = res[run]["Right"]
        assert q["tilted_e32"] >= 0.9 * q["slips"]          # the replay finds what e32 called
        assert q["tilted_e33"] <= 0.15 * q["tilted_e32"]


def test_offplan_line_by_speed_band(monkeypatch):
    monkeypatch.setattr(FC, "OFFPLAN_SCATTER", True)
    c, sent, rows = ctl(names=("Right",))
    r = c.R["Right"]
    r.gap_v = [(2.5, 1.0)] * 600 + [(9.0, g) for g in np.linspace(0, 8.0, 600)]
    base = c.noise_gate(FC.OFFPLAN_CM)
    assert c.offplan_gate(r, 2.5) == base
    assert c.offplan_gate(r, 9.0) == pytest.approx(max(base, np.percentile(np.linspace(0, 8.0, 600), 99)), abs=0.05)


def test_camera_bias_is_learned_across_the_track_while_driving(monkeypatch):
    monkeypatch.setattr(FC, "CAM_BIAS", True)
    monkeypatch.setattr(FC, "CAM_BIAS_TRACK", True)
    c, sent, rows = ctl(names=("Right",))
    r = c.R["Right"]
    r.mode = "move"
    rng = np.random.RandomState(2)
    R_, v = 30.0, 8.0
    for k in range(1200):                                 # a loop round the board: every heading
        t = 0.1 * k
        a = v * t / R_
        x, y, h = 61.0 + R_ * math.sin(a), 61.0 - R_ * math.cos(a), math.degrees(a)
        c.t = t + 0.4
        r.own = (t, x, y, h, "drive")
        # each camera sees it at its own time; the overhead 1.6, 1.5 cm off and 0.1 s of leftover timing (along track)
        c.cam_bias_drive(r, "side", t, x + rng.normal(0, 0.4), y + rng.normal(0, 0.4))
        a2 = v * (t + 0.05 - 0.1) / R_
        c.cam_bias_drive(r, "overhead", t + 0.05, 61.0 + R_ * math.sin(a2) + 1.6 + rng.normal(0, 0.4),
                         61.0 - R_ * math.cos(a2) + 1.5 + rng.normal(0, 0.4))
    ob, sd = c.cam_bias.get("overhead"), c.cam_bias.get("side")
    assert ob is not None and sd is not None
    assert abs((ob[0] - sd[0]) - 1.6) < 0.35 and abs((ob[1] - sd[1]) - 1.5) < 0.35
    assert any(tb == "cam_bias" for tb, _ in rows)


# ------------------------------------------------------------------------------------------- 6. small
def test_heading_csv_keeps_the_refusal_text(tmp_path):
    T = FR.Tables(str(tmp_path))
    T("heading", dict(t=1.0, robot="Right", kind="confirm crawl", err_deg=-1.0, moved_cm=14.6, in_a_row=1))
    T("heading", dict(t=2.0, robot="Right", what="side reset refused: a 1.1 cm stretch", cam="side", cam_deg=161.0,
                      own_deg=3.0, L_cm=1.1, sigma=3.0, extra_key=7))
    T.close()
    rows = list(csv.DictReader(open(os.path.join(str(tmp_path), "heading.csv"))))
    assert rows[1]["what"].startswith("side reset refused") and rows[1]["more"] == "extra_key=7"
    assert rows[0]["err_deg"] == "-1.0"


def test_parked_robot_found_by_two_touches_when_switched_on(monkeypatch):
    monkeypatch.setattr(FC, "PARKED_REID", True)
    c, sent, rows = ctl(names=("Left", "Right"))
    lf, rt = c.R["Left"], c.R["Right"]
    c.t = 100.0
    lf.mode = "out"
    lf.traj = FC.Traj.stand(c.t, 30.0, 90.0, m=5.0)
    lf.cam = (10.0, 30.0, 90.0, 0.0)                     # last seen long ago
    u = (1.0, 0.0)
    assert c.parked_found_by_touch(rt, (80.0, 54.0), u) is None          # one touch: pending
    c.t = 110.0
    assert c.parked_found_by_touch(rt, (81.0, 54.5), u) is lf            # a second at the same spot: moved
    assert abs(float(lf.traj.x[0]) - (80.5 + FC.HALF)) < 0.6 and c.counts["parked_found_by_touch"] == 1


def test_e18_doubt_beside_a_neighbour_with_the_check_restarted_never_gets_closer(monkeypatch):
    # (e33) the e18 rig: a reflex halt ends the check's crawl; e33 starts the check again (e32 left it stuck and crept)
    sys.path.insert(0, os.path.join(FLEET, "tests"))
    import conftest as CF
    for env, (name, old) in CF.E30_OLD.items():
        monkeypatch.setattr(FC, name, old)
    monkeypatch.setattr(FC, "URGENT_SEARCH", False)
    monkeypatch.setattr(FC, "HDC_UNSTICK", True)
    import test_e18_safety_blind as T
    R, r = T._doubt_rig(gap=24.0)
    R.run(10.0, hook=T._hold_others)
    assert R.c.counts.get("hd_confirm_unstuck", 0) >= 1
    assert math.dist(R.truth["Left"][:2], R.truth["Center"][:2]) > 24.0 - 0.5
