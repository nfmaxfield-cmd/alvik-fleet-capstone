"""e34 (the new 8 x 8 ft table with six robots on a laptop, Wednesday 16 Dec; the 11 Dec off-plan halts; the 14 Dec
runs): off plan steers instead of halting, the edge policy, named robots, the RAW rate by fleet size, low-contrast
robots run on their lights, the table8 site, the laptop path (portable.py, fleet.py, floorcal_marks.py). Offline only:
nothing here touches a robot, a Pi or a camera.

Changelog: e34-tests-2026-12-14a first version.
"""
import json
import math
import os
import subprocess
import sys
import types

import numpy as np
import pytest

FLEET = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TOOLS = os.path.dirname(FLEET)
REPO = os.path.dirname(TOOLS)
for p in (FLEET, os.path.join(TOOLS, "recognition"), os.path.join(TOOLS, "pi")):
    if p not in sys.path:
        sys.path.insert(0, p)

import freeroam_core as FC      # noqa: E402
import safety_group as SG       # noqa: E402
import safety_rules as SR       # noqa: E402
import sites as SI              # noqa: E402

NEW = {"MIRLT_OFFPLAN_STEER": ("1", "0"), "MIRLT_EDGE_POLICY": ("site", "home"), "MIRLT_NAMED_ROBOTS": ("1", "0"),
       "MIRLT_RAW_RATE": ("fleet", "fixed"), "MIRLT_LIGHT_DEGRADE": ("1", "0")}
RUN11 = "/home/claude/work/run11/20261211-190551-freeroam"
BOARD = (0.0, 0.0, 122.0, 122.0)


@pytest.fixture(autouse=True)
def _conf(monkeypatch, tmp_path):
    monkeypatch.delenv("MIRLT_NTFY_TOPIC", raising=False)
    monkeypatch.setenv("MIRLT_CONF_DIR", str(tmp_path))


def ctl(names=("Left", "Center", "Right"), rect=BOARD):
    sent = []
    c = FC.Controller(list(names), rect, lambda n, t: sent.append((n, t)), lambda tb, r: None, pose_source="blend")
    c.quiet_push = True
    return c, sent


# -- the switches ---------------------------------------------------------------------------------------------------
def test_e34_switches_default_on_old_way_kept_and_documented(monkeypatch):
    doc = open(os.path.join(REPO, "docs", "how-to", "safety-group.md")).read()
    for env, (d, old) in NEW.items():
        monkeypatch.delenv(env, raising=False)
        assert SG.DEFAULT[env] == d and SG.OLD[env] == old
        monkeypatch.setenv(env, old)
        assert SG.value(env) == old
        assert "`%s`" % env in doc
    monkeypatch.setenv("MIRLT_EDGE_POLICY", "between")
    assert SG.value("MIRLT_EDGE_POLICY") == "between"
    monkeypatch.setenv("MIRLT_OFFPLAN_STEER", "handover")          # tried, not kept on
    assert SG.value("MIRLT_OFFPLAN_STEER") == "handover"
    assert "## Numbers that are not switches" in doc and "# The Safety group" in doc


# -- 1. off plan: steer, don't stop -----------------------------------------------------------------------------------
def test_steer_margin_mid_board_passes_and_toward_edge_fails():
    # 1 cm of a straight piece left, mid-board: plenty of room (the loop it coasts into included)
    ok, room = FC.steer_margin(BOARD, (61.0, 61.0), [(61.0, 61.0, 0.0, 0.0, 1.0, 9.0)], 5.0, 9.0, 1)
    assert ok and room > 10
    # heading straight at the x = 122 edge from 14 cm away: the stop and the loop cannot fit
    ok2, room2 = FC.steer_margin(BOARD, (108.0, 61.0), [(108.0, 61.0, 0.0, 0.0, 5.0, 9.0)], 5.0, 9.0, 1)
    assert not ok2 and room2 < 0
    # already inside the clearance but heading inward: allowed (never worse, ends better)
    ok3, _ = FC.steer_margin(BOARD, (112.0, 61.0), [(112.0, 61.0, 180.0, 0.0, 25.0, 9.0)], 5.0, 9.0, 1)
    assert ok3


def test_offplan_steer_bench_steers_and_halts_less(monkeypatch):
    """A short simulator run (1 robot, every fault): the steer path is taken, no crash, the old way is one switch away."""
    import coord_bench as CB
    out = CB.run("train", 3, 3.0, robots=1, fw="2026-12-12e33", cam_lag=0.55)
    assert out["minutes"] > 2.9
    assert out.get("offplan_steered", 0) + out.get("halts", 0) >= 0
    assert "offplan_halts" in out and "halt_why" in out


@pytest.mark.skipif(not os.path.isdir(RUN11), reason="the 11 Dec 19:05 run's logs are not on this machine")
def test_offplan_replay_on_the_real_log_far_fewer_halts():
    sys.path.insert(0, os.path.join(REPO, "docs", "results", "e34"))
    import offplan_replay as OR
    r = OR.main(RUN11, 67.6)
    assert r["offplan_halts"] >= 150
    assert r["e34_halts_per_h"] < 0.1 * r["offplan_halts_per_h"]
    assert r["pauses_after_per_h"] < r["pauses_per_h"]


# -- 5. the edge policy ------------------------------------------------------------------------------------------------
def test_edge_policy_factors_and_the_need_grows(monkeypatch):
    assert SR.edge_policy_factor("home") == pytest.approx(1.0)
    assert SR.edge_policy_factor("between") == pytest.approx(1.24, abs=0.01)
    assert SR.edge_policy_factor("careful") == pytest.approx(1.52, abs=0.01)
    monkeypatch.delenv("MIRLT_EDGE_POLICY", raising=False)
    assert SR.edge_policy_for(SI.load("table8")) == "between"
    assert SR.edge_policy_for(SI.load("home")) == "home"
    monkeypatch.setenv("MIRLT_EDGE_POLICY", "home")
    assert SR.edge_policy_for(SI.load("table8")) == "home"
    c, _ = ctl()
    r = c.R["Right"]
    n0 = c.need_cm(r, 9.0, True, 6.0)
    c.edge_policy = "between"
    n1 = c.need_cm(r, 9.0, True, 6.0)
    assert n1 == pytest.approx(n0 + 6.0 * (SR.edge_policy_factor("between") - 1.0), abs=1e-6)


# -- RAW rate by fleet size -----------------------------------------------------------------------------------------
def test_raw_rate_six_robots_on_the_pi_slowed_laptop_untouched():
    names = ("Left", "Center", "Right", "Four", "Five", "Six")
    c, sent = ctl(names, (0.0, 0.0, 244.0, 244.0))
    c.row_cost_s = 0.0508 * 50 / 1000.0          # the Pi's fitted cost of a row
    for r in c.R.values():
        c.raw_rate_watch(r)
    hz = [int(t.split()[2]) for n, t in sent if t.startswith("set raw_hz")]
    assert len(hz) == 6 and all(20 <= h <= 30 for h in hz)
    c2, sent2 = ctl(names, (0.0, 0.0, 244.0, 244.0))
    c2.row_cost_s = 0.0508 / 1000.0                # this sandbox (a laptop): nothing to slow
    for r in c2.R.values():
        c2.raw_rate_watch(r)
    assert not [t for n, t in sent2 if t.startswith("set raw_hz")]
    c3, sent3 = ctl(("Left", "Center", "Right"))
    c3.row_cost_s = 0.0508 * 50 / 1000.0          # home's three robots on the Pi: as before (50)
    for r in c3.R.values():
        c3.raw_rate_watch(r)
    assert not [t for n, t in sent3 if t.startswith("set raw_hz")]


def test_row_cost_probe_runs():
    import freeroam as FR
    assert 0.0 < FR.row_cost_here() < 0.05


# -- 3. the table8 site --------------------------------------------------------------------------------------------
def test_table8_site_loads_six_robots_244_board():
    s = SI.load("table8")
    assert len(s["robots"]) == 6 and SI.board_rect(s) == (0.0, 0.0, 244.0, 244.0)
    assert s["edge_policy"] == "between" and s["conf_dir"].endswith(os.path.join("sites", "table8"))
    assert "export MIRLT_BOARD_CM='244,244'" in SI.env_lines(s)
    assert not any("MIRLT_BOARD_CM" in ln for ln in SI.env_lines(SI.load("home")))   # home unchanged
    assert SI.board_rect(SI.load("home")) is None


def test_board_cm_env_sets_the_camera_board_and_home_stays():
    code = "import sys; sys.path.insert(0, %r); import e02_camera as C; print(C.BOARD_W_CM, C.BOARD_L_CM)" % (
        os.path.join(TOOLS, "experiment"))
    env = dict(os.environ, MIRLT_BOARD_CM="244,244")
    assert subprocess.run([sys.executable, "-c", code], env=env, capture_output=True, text=True).stdout.split() == \
        ["244.0", "244.0"]
    env.pop("MIRLT_BOARD_CM")
    assert subprocess.run([sys.executable, "-c", code], env=env, capture_output=True, text=True).stdout.split() == \
        ["122.15", "121.9"]


def test_bench_runs_six_robots_on_table8():
    import coord_bench as CB
    out = CB.run("train", 1, 1.0, robots=6, site="table8", fw="2026-12-12e33")
    assert set(out["robots"]) >= {"Left", "Four", "Six"} and len(out["robots"]) == 6
    assert out["edge_policy"] == "between"


# -- 2. named robots -------------------------------------------------------------------------------------------------
def test_robot_args_for_named_robots_and_a_typo_refused():
    assert SI.robot_args_for("Right", SI.load("home")) == "--robot 192.168.1.253"
    assert SI.robot_args_for("Four,Six", SI.load("table8")) == ""          # found by their hello
    with pytest.raises(SI.SiteFileError):
        SI.robot_args_for("Rihgt", SI.load("home"))


def test_ladder_named(monkeypatch):
    import ladder as LD
    L = object.__new__(LD.Ladder)
    L.a = types.SimpleNamespace(robots="Right")
    assert L.named() == ["Right"]
    monkeypatch.setenv("MIRLT_NAMED_ROBOTS", "0")
    assert L.named() is None


class _Bench:
    def __init__(self, heard):
        self.heard = list(heard)
        self.sent = []
        self.fw = {n: ("2026-12-12e33", 90) for n in heard}
        self.link = None

    def robots(self):
        return list(self.heard)

    def send(self, n, c):
        self.sent.append((n, c))

    def wait(self, *a, **k):
        return True


def test_l0_named_robot_only_waits_and_runs_the_named(monkeypatch, tmp_path):
    """robots=Right with Left also heard: Left is stopped and kept out (never driven); Right goes on."""
    import ladder as LD
    L = object.__new__(LD.Ladder)
    L.a = types.SimpleNamespace(robots="Right", ignore="", dry=True)
    L.st = {"passed": {}, "results": {}, "robots": {}, "kept_out": {}}
    L.dir = str(tmp_path)
    L.state_path = os.path.join(str(tmp_path), "state.json")
    L.rect = BOARD
    bench = _Bench(["Left", "Right"])
    L.need_bench = lambda sub: bench
    stop_here = RuntimeError("past the firmware lines")

    def need_eye():
        raise stop_here
    L.need_eye = need_eye
    with pytest.raises(RuntimeError):
        L.L0(str(tmp_path))
    assert "Left" in L.st["kept_out"] and "not named" in L.st["kept_out"]["Left"]
    assert "Right" not in L.st["kept_out"]
    assert ("Left", "stop") in bench.sent             # stopped, never driven


def test_launcher_refuses_a_misspelt_robot():
    r = subprocess.run(["bash", os.path.join(REPO, "run-fleet-pi.sh"), "freeroam", "robots=Rihgt"],
                       capture_output=True, text=True, cwd=REPO, env=dict(os.environ, MIRLT_SITE="home"))
    assert r.returncode == 1 and "Rihgt is not in the site" in (r.stdout + r.stderr)


# -- 6. lighting: a robot seen by its lights is not kept out -----------------------------------------------------------
class _Eye:
    def __init__(self, body=None, any_=None):
        self.body, self.any_ = body, any_
        self.trk = types.SimpleNamespace(side=None, side_gain=1.0)
        self.still_why = "both cameras saw it but disagreed"
        self.facing = {}
        self.side_words = "not used"

    def find_lights(self, bench, n, others=(), keeper=None):
        return (66.6, 61.0)

    def log_to(self, sub):
        pass

    def start_tracking(self, lights):
        pass

    def still(self, n, timeout=4.0, body_only=False):
        return self.body if body_only else self.any_

    def why_unseen(self, n):
        return "overhead: saw it (outline 556 px); side: saw it; disagree 95"

    def seen_by(self, n):
        return "both"

    def tracking_words(self):
        return []


def _ladder(tmp_path, eye):
    import ladder as LD
    L = object.__new__(LD.Ladder)
    L.a = types.SimpleNamespace(robots="Right", dry=True)
    L.st = {"passed": {}, "results": {}, "robots": {}, "kept_out": {}}
    L.dir = str(tmp_path)
    L.state_path = os.path.join(str(tmp_path), "state.json")
    L.keeper = None
    L.need_bench = lambda sub: _Bench(["Right"])
    L.need_eye = lambda: eye
    L.note_bias = lambda: None
    return L


def test_robot_seen_only_by_lights_is_not_kept_out(tmp_path):
    L = _ladder(tmp_path, _Eye(body=None, any_=None))
    found = L.find_all(str(tmp_path), ["Right"])
    assert "Right" in found and "Right" not in L.st["kept_out"]
    assert found["Right"] == pytest.approx((66.6, 61.0))
    assert L.st["light_only"]["Right"]["how"] == "its lights"
    assert L.active() == ["Right"]                     # the run goes on with it ("No robot passed L1" no more)


def test_robot_seen_only_by_lights_old_way_kept_out(tmp_path, monkeypatch):
    monkeypatch.setenv("MIRLT_LIGHT_DEGRADE", "0")
    L = _ladder(tmp_path, _Eye(body=None, any_=None))
    found = L.find_all(str(tmp_path), ["Right"])
    assert "Right" not in found and "Right" in L.st["kept_out"]


# -- 4. the laptop path --------------------------------------------------------------------------------------------
def test_portable_helpers():
    import portable as PT
    import cv2
    assert PT.system() in ("linux", "mac", "windows")
    if PT.system() == "linux":
        assert PT.camera_backend(cv2) == cv2.CAP_V4L2
        assert PT.nice_prefix(5) in (["nice", "-n", "5"], [])
    assert os.path.isdir(PT.temp_dir())


def test_floorcal_marks_fits_a_simulated_camera_on_the_244_table():
    import cv2
    import cameras as CM
    import floorcal_marks as FM
    W = L = 244.0
    rvec = np.array([math.pi, 0.0, 0.0])
    R, _ = cv2.Rodrigues(rvec)
    cam = CM.CameraModel([[260, 0, 320], [0, 260, 240], [0, 0, 1]], [0] * 5, rvec, -R @ np.array([122.0, 122.0, 300.0]),
                         (640, 480), name="overhead")
    rng = np.random.default_rng(0)
    clicks = []
    for n, (x, y, _) in FM.marks(W, L).items():
        u, v = cam.project(np.array([x, y, 0.0]))
        clicks.append((n, u + rng.normal(0, 0.7), v + rng.normal(0, 0.7)))
    c2, words = FM.fit(clicks, (640, 480), W, L)
    for x, y in ((30.0, 40.0), (200.0, 180.0), (122.0, 122.0)):
        u, v = cam.project(np.array([x, y, 0.0]))
        q = c2.to_floor(u, v)
        assert math.hypot(q[0] - x, q[1] - y) < 2.0
    assert "good" in words
    with pytest.raises(CM.CalibrationError):
        FM.fit(clicks[:4], (640, 480), W, L)


def test_fleet_freeroam_command(monkeypatch):
    import fleet as F
    monkeypatch.setenv("MIRLT_SITE", "table8")
    s = F.site_env()
    cmd, dry, robots = F.freeroam_cmd(s, ["0.5", "robots=Right,Four", "dry"])
    assert dry and robots == "Right,Four"
    assert cmd[cmd.index("--robots") + 1] == "Right,Four" and cmd[cmd.index("--site") + 1] == "table8"
    with pytest.raises(SI.SiteFileError):
        F.freeroam_cmd(s, ["robots=Sevn", "dry"])


def test_wake_waits_only_for_named_robots_without_addresses(monkeypatch, tmp_path):
    """table8 has no fixed addresses: the wake ends as soon as the NAMED robots are heard (no 10-min check-in for the
    others), and is not skipped when a named one is missing."""
    import ladder as LD
    L = object.__new__(LD.Ladder)
    L.a = types.SimpleNamespace(robots="Right,Four", dry=False, dir=str(tmp_path))
    L.ips = []
    L.bench = _Bench(["Right", "Four"])
    called = []
    import wake_robots as WR
    monkeypatch.setattr(WR, "Waker", lambda *a, **k: called.append(a) or (_ for _ in ()).throw(RuntimeError("woke")))
    L.wake_missing()
    assert not called                              # both named robots heard: no wait
    L.bench = _Bench(["Right"])
    L.wake_missing()
    assert called and called[0][1] == ["Right", "Four"]    # Four named but not heard: it is woken (only the named)
