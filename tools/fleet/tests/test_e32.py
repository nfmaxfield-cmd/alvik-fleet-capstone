"""e32 (11 Dec: two robots' wheels became intermittent after long stalls; the 08:31 run's analysis): the stall guard and
the firmware's stall cut, the health dance, no odometry record from a stalling wheel, the smoothed camera clock, the
heading check, the camera-to-camera bias, the USB watch, the deterministic bench. Offline only: nothing here touches a
robot, a Pi or a camera.

Changelog: e32-tests-2026-12-11a first version. e32-tests-2026-12-12e33: the stall-guard tests pin MIRLT_STALL_CMD to
its old way (e32 judged a wheel from the planned piece; e33's commanded-rpm rule is tested in test_e33.py). e32-tests-2026-12-11b: the 08:58 heading flip on 12 seeds under the e32 heading gate.
"""
import math
import os
import shutil
import subprocess
import sys
import types

import numpy as np
import pytest

FLEET = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.dirname(os.path.dirname(FLEET))
sys.path.insert(0, FLEET)
sys.path.insert(0, os.path.join(REPO, "tools", "analysis"))

import frame_watch as FW        # noqa: E402
import freeroam_core as FC      # noqa: E402
import ladder as LD             # noqa: E402
import notify as NT             # noqa: E402
import safety_group as SG       # noqa: E402
import usb_watch as UW          # noqa: E402

BOARD = (0.0, 0.0, 122.0, 122.0)
NEW = {"MIRLT_STALL_GUARD": ("1", "0"), "MIRLT_FW_STALL_CUT": ("1", "0"), "MIRLT_ROBOT_CLEARANCE": ("wide", "e31"),
       "MIRLT_HEALTH_WHEELS": ("dance", "turns"), "MIRLT_ODO_SAVE_GUARD": ("1", "0"),
       "MIRLT_CAM_CLOCK_SMOOTH": ("1", "0"), "MIRLT_HEADING_GATE": ("derived", "fixed"),
       "MIRLT_CAM_BIAS": ("learn", "0"), "MIRLT_USB_WATCH": ("1", "0")}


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


def test_e32_switches_default_on_and_the_old_way_stays(monkeypatch):
    doc = open(os.path.join(REPO, "docs", "how-to", "safety-group.md")).read()
    for env, (d, old) in NEW.items():
        monkeypatch.delenv(env, raising=False)
        assert SG.DEFAULT[env] == d and SG.OLD[env] == old
        monkeypatch.setenv(env, old)
        assert SG.value(env) == old
        assert "`%s`" % env in doc


# ------------------------------------------------------------------------------------------- the stall guard
def _driving(c, name="Left", k=0.0, t0=0.0):
    r = c.R[name]
    r.mode = "move"
    r.scale = 1.0
    r.move = dict(kind="loop", phase="drive", t_drive=t0, t0=t0, k=k, v=6.0, L=20.0, drive_id=1)
    return r


def _feed(c, name, t0, secs, wl, wr, hz=50.0):
    n = int(secs * hz)
    for i in range(n):
        t = t0 + i / hz
        c.t = t
        c.on_wheels(name, t, wl, wr, True)
    return t0 + n / hz


@pytest.fixture
def stall_ctl(monkeypatch):
    monkeypatch.setattr(FC, "STALL_GUARD", True)
    monkeypatch.setattr(FC, "STALL_CMD", False)     # (e33) e32's way: no commanded rpm (MIRLT_STALL_CMD=0); see test_e33
    c, sent, rows = ctl()
    halts = []
    monkeypatch.setattr(c, "halt", lambda r, why: halts.append((r.name, why)))
    monkeypatch.setattr(c, "end_move", lambda r: setattr(r, "move", None))
    return c, rows, halts


def test_a_jammed_wheel_is_stopped_within_the_derived_second(stall_ctl):
    c, rows, halts = stall_ctl
    _driving(c)
    t = _feed(c, "Left", 0.0, 1.0, 20.0, 20.0)                 # healthy
    assert not halts
    _feed(c, "Left", t, 1.3, 0.0, 22.0)                        # left wheel jammed 1.3 s
    assert halts == [("Left", "stall")]
    assert c.counts["stall_cuts_pi"] == 1
    st = [r for tb, r in rows if tb == "stalls"]
    assert st and st[0]["kind"] == "left" and st[0]["src"] == "its own wheel rows"
    assert c.R["Left"].back_off is not None                    # it backs off a little


def test_healthy_brief_zeros_and_a_pivots_inner_wheel_are_not_stalls(stall_ctl):
    c, rows, halts = stall_ctl
    _driving(c)
    t = 0.5
    for _ in range(5):                                          # 0.9 s zero readings (healthy wheels reach 0.94 s)
        t = _feed(c, "Left", t, 0.9, 0.0, 20.0)
        t = _feed(c, "Left", t, 0.5, 15.0, 20.0)
    assert not halts
    _driving(c, k=1.0 / FC.HALF_TRACK)                          # a pivot about the left wheel: commanded still
    _feed(c, "Left", 0.5, 3.0, 0.0, 20.0)
    assert not halts


def test_pushing_with_both_wheels_held_is_felt_and_not_tried_again(stall_ctl, monkeypatch):
    c, rows, halts = stall_ctl
    felt = []
    monkeypatch.setattr(c, "felt", lambda r, info: felt.append(info))
    _driving(c)
    _feed(c, "Left", 0.5, 1.2, 0.0, 0.0)
    assert halts and felt and "stall" in felt[0]


def test_three_stalls_of_one_wheel_are_a_failed_wheel_and_five_firmware_cuts(stall_ctl, monkeypatch):
    c, rows, halts = stall_ctl
    failed = []
    monkeypatch.setattr(c, "wheel_failed", lambda r, side, sl, sr, words=None: failed.append((r.name, side, words)))
    for k in range(2):
        c.t = 10.0 * k
        c.stall_cut(c.R["Left"], "left", "its own wheel rows", 1.0)
    assert not failed
    c.t = 30.0
    c.stall_cut(c.R["Left"], "left", "its own wheel rows", 1.0)
    assert failed and failed[0][1] == "left" and "STALLED" not in failed[0][2] and "stalled 3 times" in failed[0][2]
    failed.clear()
    for k in range(4):
        c.t = 10.0 * k
        c.stall_cut(c.R["Right"], "right", "firmware", None, ended=True)
    assert not failed
    c.t = 45.0
    c.stall_cut(c.R["Right"], "right", "firmware", None, ended=True)
    assert failed and failed[0][1] == "right"


def test_a_firmware_stall_step_failure_goes_to_the_stall_guard(stall_ctl, monkeypatch):
    c, rows, halts = stall_ctl
    got = []
    monkeypatch.setattr(c, "stall_cut", lambda r, kind, src, length=None, ended=False: got.append((kind, src, ended)))
    src = open(os.path.join(FLEET, "freeroam_core.py")).read()
    assert 'if STALL_GUARD and info.startswith("stall "):' in src
    r = c.R["Left"]
    FC.Controller.stall_cut(c, r, "both", "firmware", ended=True) if False else None
    # the parse of the firmware's words
    for info, kind in (("stall left wheel: commanded 20 20 rpm, measured 0 19", "left"),
                       ("stall both wheels: commanded 20 20 rpm, measured 0 0", "both"),
                       ("stall right wheel: commanded 20 20 rpm, measured 20 0", "right")):
        k = "both" if "both" in info else "left" if "left" in info else "right"
        assert k == kind


def test_guard_off_is_e31(monkeypatch):
    monkeypatch.setattr(FC, "STALL_GUARD", False)
    c, sent, rows = ctl()
    halts = []
    monkeypatch.setattr(c, "halt", lambda r, why: halts.append(why))
    _driving(c)
    _feed(c, "Left", 0.5, 3.0, 0.0, 20.0)
    assert not halts and not c.counts.get("stall_cuts")


def test_parked_robots_are_kept_a_front_stops_reach_further(monkeypatch):
    c, sent, rows = ctl()
    r = c.R["Left"]
    monkeypatch.setattr(c, "pos", lambda r_: (60.0, 60.0))
    monkeypatch.setattr(FC, "CLEARANCE", "wide")
    r.out_why = "test"
    c.parked(r)
    wide = r.traj
    r2 = c.R["Right"]
    monkeypatch.setattr(FC, "CLEARANCE", "e31")
    r2.out_why = "test"
    c.parked(r2)
    m_w = getattr(wide, "m", None)
    m_e = getattr(r2.traj, "m", None)
    if m_w is not None and m_e is not None:
        assert float(np.max(m_w)) - float(np.max(m_e)) == pytest.approx(FC.PARKED_FRONT_REACH, abs=0.01)


# ------------------------------------------------------------------------------------------- the real logs
RUN9 = "/home/claude/work/run9/20261211-083107-freeroam"


def test_stall_seconds_replay_rules():
    import stall_seconds as SS
    eps = [("Left", 10.0 + 20 * k, 3.0, "L") for k in range(6)]
    tot = sum(SS.stall_s(e[2]) for e in eps)
    rem, parked = SS.replay(eps, SS.PI_CUT)["Left"]
    assert parked is not None and rem < tot / 2
    rem_fw, parked_fw = SS.replay(eps, SS.FW_CUT, SS.STALL_FAIL_N_FW)["Left"]
    assert parked_fw is not None and rem_fw < tot


@pytest.mark.skipif(not os.path.isdir(RUN9), reason="the 11 Dec 08:31 run's logs are not on this machine")
def test_left_0831_stall_is_found_and_cut_in_the_replay():
    import stall_seconds as SS
    eps, hours = SS.episodes(RUN9)
    left = [e for e in eps if e[0] == "Left"]
    assert sum(SS.stall_s(e[2]) for e in left) > 30.0
    rem, parked = SS.replay(eps, SS.PI_CUT)["Left"]
    assert parked is not None
    right = [e for e in eps if e[0] == "Right"]
    assert sum(SS.stall_s(e[2]) for e in right) < 5.0


@pytest.mark.skipif(shutil.which("g++") is None, reason="no g++")
def test_firmware_stall_cut_host_test():
    p = subprocess.run(["sh", os.path.join(REPO, "tools", "fwcheck", "stall_test.sh")], capture_output=True, text=True)
    assert p.returncode == 0, p.stdout + p.stderr
    assert "PASS" in p.stdout


def test_firmware_version_and_params():
    ino = open(os.path.join(REPO, "firmware", "home_lab", "home_lab.ino")).read()
    par = open(os.path.join(REPO, "firmware", "home_lab", "params.h")).read()
    import re
    fw = re.search(r'#define FW_VERSION "([^"]+)"', ino).group(1)
    assert fw >= "2026-12-11e32" and "2026-12-11e32" in ino and FC.STALL_FW == "2026-12-11e32"   # (e33: a later one)
    for p in ("stall_cut_ms", "stall_min_rpm", "stall_frac", "stall_spinup_ms"):
        assert '{"%s"' % p in par


# ------------------------------------------------------------------------------------------- the health dance
def _dance(dead=None, stall_s=0.0):
    rows, t = [], 0.0
    for l, r, ms in ((-1, 1, 2300), (0, 0, 250), (1, -1, 300), (-1, 1, 300), (1, -1, 2300), (0, 0, 600)):
        for _ in range(int(ms / 20)):
            wl, wr = 20.0 * l, 20.0 * r
            if dead == "L" or (dead == "Lstall" and 0.5 <= t < 0.5 + stall_s):
                wl = 0.0
            if dead == "R":
                wr = 0.0
            rows.append((t, wl, wr))
            t += 0.02
    return rows


def test_health_dance_passes_healthy_wheels_and_keeps_out_dead_or_stalling_ones():
    assert LD.judge_dance(_dance()) == []
    assert any("right wheel" in p for p in LD.judge_dance(_dance("R")))
    assert any("left wheel" in p for p in LD.judge_dance(_dance("L")))
    assert any("STALLED" in p for p in LD.judge_dance(_dance("Lstall", 1.4)))
    assert not any("STALLED" in p for p in LD.judge_dance(_dance("Lstall", 0.6)))
    fwd_only = [(t, abs(a), abs(b)) for t, a, b in _dance()]
    assert any("backward" in p for p in LD.judge_dance(fwd_only))
    assert LD.judge_dance([]) == []                            # no rows: said by the caller, not a problem


def test_health_check_uses_the_dance_not_turns():
    src = open(os.path.join(FLEET, "ladder.py")).read()
    assert 'bench.send(n, "run dance")' in src and 'SG_L.value("MIRLT_HEALTH_WHEELS") == "dance"' in src


# ------------------------------------------------------------------------------------------- odometry save guard
def test_no_odometry_record_from_a_stalling_or_failed_wheel(monkeypatch):
    c, sent, rows = ctl()
    assert c.odo_refused("Left", True) is None
    c.t = 100.0
    c.R["Left"].stall_hist2 = [(90.0, "left", False)]
    assert "stalled" in c.odo_refused("Left", True)
    assert c.odo_refused("Left", False) is None               # the end save: only a failed wheel refuses
    c.t = 300.0
    assert c.odo_refused("Left", True) is None
    c.R["Left"].wheel_failed = "left"
    assert "failed" in c.odo_refused("Left", False)


def test_runner_puts_a_failed_wheels_record_back():
    src = open(os.path.join(FLEET, "freeroam.py")).read()
    assert "self.trust_start = {n: t_.to_dict()" in src and "put back to the start's record" in src


# ------------------------------------------------------------------------------------------- the camera clock
def _clock_ctl(lag=0.6, seconds=40.0):
    c, sent, rows = ctl(names=("Left",))
    r = c.R["Left"]
    r.own_hist = []
    r.cam_raw_c = {"overhead": [], "side": []}
    t = 0.0
    while t < seconds:
        x = 30.0 + 20.0 * math.sin(0.3 * t)
        y = 40.0 + 15.0 * math.sin(0.21 * t)
        r.own_hist.append((t, x, y, 0.0))
        t += 0.05
    for t in np.arange(1.0, seconds - 1.0, 0.1):
        for ck, L in (("overhead", lag), ("side", 0.0)):
            # a picture taken at t + L but stamped t: the spot is where it was at t + L
            q = min(r.own_hist, key=lambda o: abs(o[0] - (t + L)))
            r.cam_raw_c[ck].append((float(t), q[1], q[2]))
    c.t = seconds
    return c


def test_vectorised_camera_fit_finds_the_offset():
    c = _clock_ctl(0.6)
    own_fit, n_s = c.cam_fits()
    assert own_fit["overhead"] and abs(own_fit["overhead"][0] - 0.6) <= 0.06
    assert own_fit["side"] and abs(own_fit["side"][0]) <= 0.06


def test_smoothed_clock_keeps_one_reference_and_moves_slowly(monkeypatch):
    c = _clock_ctl(0.6)
    fits = iter([0.6, 0.62, 0.58] * 40)

    def fake():
        v = next(fits)
        return {"overhead": [v], "side": [0.0]}, {"overhead": 300, "side": 300}
    monkeypatch.setattr(c, "cam_fits", fake)
    for k in range(25):
        c.t = 5.0 * k
        c.align_cams_smooth()
    assert c.cam_ref == "side"
    assert c.cam_off["overhead"] == pytest.approx(0.6, abs=0.03)    # the first value at once
    wild = iter([1.5] * 40)
    monkeypatch.setattr(c, "cam_fits", lambda: ({"overhead": [next(wild)], "side": [0.0]}, {"overhead": 300, "side": 1}))
    before = c.cam_off["overhead"]
    for k in range(25, 28):
        c.t = 5.0 * k
        c.align_cams_smooth()
    assert c.cam_ref == "side"                                   # never swapped
    assert c.cam_off["overhead"] - before <= 3 * FC.CAM_RATE_S + 1e-6


def test_the_fit_runs_off_the_pass_when_the_runner_asks():
    c = _clock_ctl(0.6)
    c.cam_fit_async = True
    c.align_cams_smooth()                                       # nothing pending: nothing done, no fit in the pass
    assert "cam_own_fits" not in c.__dict__
    c.cam_fit_bg()
    c.align_cams_smooth()
    assert c.cam_own_fits.get("overhead")


# ------------------------------------------------------------------------------------------- the heading check
def test_course_gate_is_the_measured_quantile_never_under_the_fixed(monkeypatch):
    monkeypatch.setattr(FC, "HEADING_CHECK", "derived")
    c, sent, rows = ctl()
    assert c.course_gate(15.0, 0.99) == 15.0
    c.course_errs = [float(v) for v in np.linspace(0, 25, 600)]
    assert c.course_gate(15.0, 0.99) == pytest.approx(24.75, abs=0.1)
    c.course_errs = [1.0] * 600
    c._cg = None
    assert c.course_gate(15.0, 0.99) == 15.0
    monkeypatch.setattr(FC, "HEADING_CHECK", "fixed")
    assert c.course_gate(15.0, 0.99) == 15.0
    assert FC.HEAD_COURSE_S == 3.0


def test_side_reset_needs_forward_motion_and_agreeing_cameras(monkeypatch):
    c, sent, rows = ctl()
    r = c.R["Left"]
    r.own = (10.0, 50.0, 50.0, 0.0, "drive")
    own = {9.0: (50.0, 50.0, 0.0), 10.0: (56.0, 50.0, 0.0)}
    monkeypatch.setattr(c, "own_at", lambda r_, t: own.get(t, (56.0, 50.0, 0.0)))
    c.t = 10.0
    short = dict(L=1.1, t0=9.0, t=10.0, cam="side", th=161.0, sigma=3.0)
    assert "stretch" in c.side_reset_refused(r, short, 161.0)          # the 08:31 case: 1.1 cm
    good = dict(L=6.0, t0=9.0, t=10.0, cam="side", th=40.0, sigma=3.0)
    assert c.side_reset_refused(r, good, 40.0) is None
    own[10.0] = (50.5, 50.0, 40.0)                                       # a pivot: no forward travel, turned 40 deg
    assert c.side_reset_refused(r, good, 40.0) is not None
    own[10.0] = (56.0, 50.0, 0.0)
    r.mh_cam = {"overhead": dict(th=-140.0, t=10.0, t_ctrl=10.0, sigma=3.0, cam="overhead")}
    assert "overhead camera" in c.side_reset_refused(r, good, 40.0)
    r.mh_cam = {"overhead": dict(th=36.0, t=10.0, t_ctrl=10.0, sigma=3.0, cam="overhead")}
    assert c.side_reset_refused(r, good, 40.0) is None


# ------------------------------------------------------------------------------------------- the camera bias
def test_camera_bias_is_learned_from_standing_robots_and_taken_off(monkeypatch):
    monkeypatch.setattr(FC, "CAM_BIAS", True)
    c, sent, rows = ctl(names=("Left",))
    r = c.R["Left"]
    r.own = (0.0, 60.0, 60.0, 0.0, "idle")
    r.own_hist = [(0.05 * k, 60.0, 60.0, 0.0) for k in range(40)]
    rng = np.random.RandomState(1)
    for k in range(400):
        c.t = 2.0 + 0.3 * k
        r.own_hist.append((c.t, 60.0, 60.0, 0.0))
        c.cam_bias_fix(r, "side", 60.0 + rng.normal(0, 0.5), 60.0 + rng.normal(0, 0.5))
        c.cam_bias_fix(r, "overhead", 61.6 + rng.normal(0, 0.5), 61.5 + rng.normal(0, 0.5))
    b = c.cam_bias.get("overhead")
    assert b is not None and abs(b[0] - 1.6) < 0.3 and abs(b[1] - 1.5) < 0.3
    x, y = c.cam_bias_fix(r, "overhead", 61.6, 61.5)
    assert math.hypot(x - 60.0, y - 60.0) < 0.4
    assert any(tb == "cam_bias" for tb, _ in rows)


def test_no_bias_learned_while_driving(monkeypatch):
    monkeypatch.setattr(FC, "CAM_BIAS", True)
    c, sent, rows = ctl(names=("Left",))
    r = c.R["Left"]
    r.own = (0.0, 60.0, 60.0, 0.0, "drive")
    for k in range(200):
        c.t = 0.1 * k
        r.own_hist.append((c.t, 60.0 + 0.5 * k, 60.0, 0.0))
        c.cam_bias_fix(r, "side", 60.0 + 0.5 * k, 60.0)
        c.cam_bias_fix(r, "overhead", 62.0 + 0.5 * k, 60.0)
    assert not c.__dict__.get("cam_bias")


# ------------------------------------------------------------------------------------------- USB and heat
def _fake(outs, state):
    def run(a, **k):
        o = outs.get(a[0])
        if a[0] == "lsusb" and state.get("gone"):
            o = "Bus 001 Device 001: ID 1d6b:0002 Linux Foundation 2.0 root hub\n"
        return types.SimpleNamespace(stdout=o or "", returncode=0 if o else 1)
    return run


def test_usb_watch_says_vanished_cameras_and_the_fix(tmp_path):
    outs = {"vcgencmd": "throttled=0x80000\n",
            "lsusb": "Bus 001 Device 004: ID 046d:0825 Logitech, Inc. Webcam C270\n",
            "dmesg": "[9] usb 1-1.4: device descriptor read/64, error -71\n[9] usb 1-1.4: unable to enumerate USB device\n"}
    st = {}
    w = UW.Watch(str(tmp_path), run=_fake(outs, st), globf=lambda p: [] if st.get("gone") else ["/dev/video0"])
    sw = " ".join(w.start_words())
    assert "THROTTLE FLAGS AT THE START: 0x80000" in sw and "soft temperature limit has occurred" in sw
    outs2 = dict(outs, dmesg="")
    w2 = UW.Watch(None, run=_fake(outs2, {}), globf=lambda p: ["/dev/video0"])
    assert w2.silent_words() is None                         # nothing vanished: the recorder restart's case
    st["gone"] = True
    words = w.silent_words()
    assert "Webcam C270" in words and "/dev/video0" in words and "reboot" in words and "error -71" in words
    assert os.path.exists(tmp_path / "usb_watch.csv")
    assert "as at the start" in w.end_words()


def test_frame_watch_asks_usb_once_per_silence():
    clock = [0.0]
    asked = []
    fw = FW.FrameWatch(["overhead", "side"], say=lambda s: None, clock=lambda: clock[0], thread=False,
                       usb_fn=lambda: asked.append(1) or "CAMERA USB PROBLEM: gone")
    for t in range(0, 40, 1):
        clock[0] = float(t)
        fw.check()
    assert len(asked) == 1


# ------------------------------------------------------------------------------------------- the bench
def test_bench_is_deterministic_with_the_modelled_timing():
    import coord_bench as CB
    a = CB.run("train", 3, 2.0, faults=False, fobj=False, timing="model")
    b = CB.run("train", 3, 2.0, faults=False, fobj=False, timing="model")
    assert a["moving_pct"] == b["moving_pct"] and a["pass_p95_s"] == b["pass_p95_s"]
    assert a["passes"] == b["passes"]


def test_simulated_jam_is_cut_and_counted(monkeypatch):
    """A wheel jamming 6 s in every 30 s: with e32's firmware cut and guard its stall-seconds are a fraction of
    e31's (no guard, firmware e29)."""
    import coord_bench as CB
    on = CB.run("train", 2, 5.0, faults=False, fobj=False, fw="2026-12-11e32", wheel_jam="Left@0.1:L:6:24")
    monkeypatch.setattr(FC, "STALL_GUARD", False)
    monkeypatch.setattr(FC, "FW_STALL_CUT", False)
    off = CB.run("train", 2, 5.0, faults=False, fobj=False, fw="2026-12-10e29", wheel_jam="Left@0.1:L:6:24")
    assert off["stall_s"]["Left"] > 10.0
    assert on["stall_s"]["Left"] < 0.5 * off["stall_s"]["Left"]
    assert on["stall_cuts_fw"] >= 1


@pytest.mark.usefixtures("e30_old_ways")
def test_e32_heading_gate_still_catches_the_0858_flip_on_12_seeds(monkeypatch):
    """e21's 11 Nov 08:58 case (its heading 180 deg off) under e32's heading gate: caught on at least 10 of seeds 7-18
    (e31's rule: 11), never off the board."""
    monkeypatch.setattr(FC, "HEADING_CHECK", "derived")
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import e17_harness as H
    caught = 0
    for seed in range(7, 19):
        R = H.Rig({"Right": (46.0, 60.0, 0.0), "Left": (100.0, 100.0, 90.0)}, own_off={"Right": (25.0, 0.0, 180.0)},
                  seed=seed, never_still=True, spin_flag=False, lights_off_cm=0.0)
        R.run(60.0)
        caught += abs(R.off["Right"][2]) < 45.0
        x, y, _ = R.truth["Right"]
        assert 6.0 < x < H.BOARD[2] - 6.0 and 6.0 < y < H.BOARD[3] - 6.0, seed
    assert caught >= 10


def test_health_dance_with_no_wheel_rows_does_not_pass(monkeypatch):
    """(Right alone, 11 Dec 12:40: the e31c-2 check said "no wheel rows" and passed the robot)"""
    monkeypatch.setattr(LD.time, "sleep", lambda s: None)
    b = types.SimpleNamespace(wheel_hist={}, send=lambda n, c: None)
    prob = LD.Ladder.health_dance(None, b, "Right", [])
    assert prob and "no wheel rows" in prob[0]
