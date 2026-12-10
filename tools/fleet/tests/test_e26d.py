"""e26d (home 5 Dec: Center kept out at calibration and parked mid-board; Right stuck nose to it for 464 s): each fix
with a test. Offline only (no robot, Pi or camera; the link process tests talk to this machine's own UDP port).

  1  a robot kept out at the start and parked on the board is a keep-out for everyone (body + doubt), moved by its
     sightings; the camera bridge's real obstacle message (points, no centre) is read (MIRLT_PARKED_KEEPOUT,
     MIRLT_OBSTACLE_POINTS). The simulator case is test_parked_robot_simulated (tools/fleet/e26d_parked_case.py).
  2  the run's end writes the open speed-zero stretches (MIRLT_ZEROS_END)
  3  a step that keeps a robot out says so loudly, in L1, state.json and freeroam-status (MIRLT_KEPT_OUT_LOUD)
  4  the link process feeds the watchdogs from its start and through the first pass, and still stops when the planner
     is gone or hung (MIRLT_LINK_START)
  5  a calibration stopped by a tilt the robot's own accelerometer contradicts is a bad level (MIRLT_BAD_LEVEL)

Changelog: e26d-2026-12-05a first version.
"""
import json
import math
import os
import socket
import subprocess
import sys
import threading
import time
from collections import deque

import pytest

FLEET = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.dirname(os.path.dirname(FLEET))
sys.path.insert(0, FLEET)

import freeroam_core as FC       # noqa: E402
import safety_group as SG        # noqa: E402

BOARD = (0.0, 0.0, 122.0, 122.0)
NEW = ["MIRLT_PARKED_KEEPOUT", "MIRLT_OBSTACLE_POINTS", "MIRLT_ZEROS_END", "MIRLT_KEPT_OUT_LOUD", "MIRLT_LINK_START",
       "MIRLT_BAD_LEVEL"]


def _ctrl(names=("Left", "Right")):
    out, logs = [], []
    c = FC.Controller(list(names), BOARD, lambda n, t: out.append((n, t)), lambda tb, row: logs.append((tb, row)))
    c.t = 1.0
    return c, out, logs


def test_switches_in_the_safety_group_with_the_old_way_one_value_away():
    doc = open(os.path.join(REPO, "docs", "how-to", "safety-group.md")).read()
    for k in NEW:
        assert k in SG.DEFAULT and SG.OLD[k] != SG.DEFAULT[k], k
        assert k in doc, "regenerate docs/how-to/safety-group.md"
    assert SG.normalize("MIRLT_PARKED_KEEPOUT", "off") == "off"
    assert SG.normalize("MIRLT_LINK_START", "first-pass") == "first-pass"


# -- 1: the parked robot and the bridge's obstacle ------------------------------------------------------------------
def test_bridge_polygon_obstacle_becomes_a_keepout(monkeypatch):
    monkeypatch.setenv("MIRLT_CAMERA_OBJECTS", "keep")   # (e29c) the old way: kept out (the default now logs them)
    # the message as brickwatch._confirm builds it (5 Dec, bridge.txt: camera-2 at (92.4, 40.8), 20 cm2): no "center"
    msg = {"type": "obstacle", "id": "camera-2", "shape": "polygon", "source": "camera", "area_cm2": 20.0, "t": 5.0,
           "points": [[89.9, 38.3], [94.9, 38.3], [94.9, 43.3], [89.9, 43.3]]}
    k = FC.Controller.obstacle_from_points(msg["points"])
    assert k is not None and abs(k[0] - 92.4) < 1e-6 and abs(k[1] - 40.8) < 1e-6
    assert abs(k[2] - math.hypot(2.5, 2.5)) < 1e-6
    assert FC.Controller.obstacle_from_points([]) is None
    assert FC.Controller.obstacle_from_points([["a", 1]]) is None
    c, _, logs = _ctrl()
    c.on_obstacle(dict(x=k[0], y=k[1], r=k[2], src="camera: new object camera-2"))
    assert any(q.get("confirmed") and abs(q["x"] - 92.4) < 0.1 for q in c.keepouts)


def test_runner_reads_the_points_message_and_hands_parked_robots_over():
    src = open(os.path.join(FLEET, "freeroam.py")).read()
    assert 'ev.get("points") and OBSTACLE_POINTS' in src and "c.obstacle_from_points(" in src
    assert "c.on_parked(n, pk[\"x\"], pk[\"y\"]" in src           # every parked robot handed to the controller
    assert "c.on_parked_seen(ev[\"robot\"]" in src                # its sightings move it
    assert 'bcmd += ["--at", "%s=%.2f,%.2f,%.2f" % (n, pk["x"]' in src   # the bridge follows it


def test_parked_robot_is_a_confirmed_keepout_of_body_plus_doubt():
    c, _, logs = _ctrl()
    q = c.on_parked("Center", 89.2, 39.9, "calibration: stopped:tilted 88.7 deg")
    assert q is not None and q["confirmed"] and q["parked"] == "Center" and q["owner"] is None
    assert q["r"] >= FC.HALF + 2.45 * 0.3 + FC.PARKED_FRONT_REACH - 1e-9   # body + doubt + a front stop's reach
    assert any(tb == "keepouts" and "parked robot" in r_.get("what", "") for tb, r_ in logs)
    c.t = 500.0
    c.clear_keepouts()                                         # never fades, never cleared by a track
    assert any(k.get("parked") == "Center" for k in c.keepouts)
    # handed over twice: still one keep-out
    c.on_parked("Center", 89.2, 39.9, "again")
    assert sum(1 for k in c.keepouts if k.get("parked") == "Center") == 1
    # a roaming robot is never parked
    assert c.on_parked("Left", 30.0, 30.0, "x") is None


def test_parked_keepout_reaches_the_planner():
    c, _, _ = _ctrl()
    c.on_parked("Center", 61.0, 61.0, "kept out")
    src = open(os.path.join(FLEET, "freeroam_core.py")).read()
    # the planner's keep-out lists take every keep-out not owned by the planning robot: a parked one has no owner
    assert 'kos = [(q["x"], q["y"], q["r"]) for q in self.keepouts if q.get("owner") != r.name]' in src
    assert [k for k in c.keepouts if k.get("owner") != "Left" and k.get("parked") == "Center"]


def test_parked_keepout_moves_on_two_agreeing_sightings_only():
    c, _, _ = _ctrl()
    c.on_parked("Center", 89.2, 39.9, "kept out")
    assert c.on_parked_seen("Center", 89.6, 40.1, 1.0) == "same"            # camera noise
    assert c.on_parked_seen("Center", 70.0, 60.0, 1.0) == "pending"         # one sighting is not enough
    assert c.on_parked_seen("Center", 50.0, 20.0, 1.0) == "pending"         # a different one: starts again
    assert c.on_parked_seen("Center", 51.0, 20.5, 1.0) == "moved"
    q = next(k for k in c.keepouts if k.get("parked") == "Center")
    assert abs(q["x"] - 50.5) < 0.11 and abs(q["y"] - 20.2) < 0.11
    assert c.on_parked_seen("Nobody", 1, 1) == "no keep-out"


def test_parked_sighting_on_a_roaming_robots_body_is_ignored():
    c, _, _ = _ctrl()
    c.on_parked("Center", 89.2, 39.9, "kept out")
    c.R["Right"].own = (c.t, 75.0, 40.0, 0.0, "idle")
    c.R["Right"].cam = (c.t, 75.0, 40.0, 0.0)
    c.pos = lambda r: (75.0, 40.0) if r.name == "Right" else None
    assert c.on_parked_seen("Center", 76.0, 41.0, 1.0).startswith("on Right")


def test_creep_keeps_out_of_a_parked_robot():
    """(simulator seeds 2, 4, 5 at (89, 40) before this check: the never-still creep toward the board's middle drove
    into the parked robot) parked_ok refuses a move that comes closer, allows one that goes away."""
    c, _, _ = _ctrl()
    c.on_parked("Center", 89.0, 40.0, "kept out")
    toward = FC.Traj.move(1.0, (109.0, 40.0), 180.0, 0.0, 6.0, 3.8, m0=FC.PLAN_M0)
    away = FC.Traj.move(1.0, (109.0, 40.0), 90.0, 0.0, 6.0, 3.8, m0=FC.PLAN_M0)
    assert not c.parked_ok(c.R["Left"], toward)
    assert c.parked_ok(c.R["Left"], away)
    src = open(os.path.join(FLEET, "freeroam_core.py")).read()
    assert "if PARKED_KEEPOUT and not self.parked_ok(r, tr):" in src


def test_parked_switch_off_is_e26c(monkeypatch):
    monkeypatch.setattr(FC, "PARKED_KEEPOUT", False)
    c, _, _ = _ctrl()
    assert c.on_parked("Center", 89.2, 39.9, "kept out") is None and not c.keepouts


def test_parked_robot_simulated():
    """The simulator case: one robot kept out mid-board (Center at (61, 61)), two roaming for 4 simulated minutes.
    Pass: no roaming robot's front sensor finds it, and no stand goes over the never-still limit."""
    r = subprocess.run([sys.executable, os.path.join(FLEET, "e26d_parked_case.py"), "--seed", "1", "--minutes", "4",
                        "--json"], capture_output=True, text=True, timeout=900)
    assert r.returncode == 0, r.stdout[-2000:] + r.stderr[-2000:]
    res = json.loads(r.stdout.strip().splitlines()[-1])
    assert res["front_finds_parked"] == 0, res
    assert res["stand_max_s"] <= res["never_still_limit_s"], res
    assert res["passed"], res


# -- 2: zeros at the end ---------------------------------------------------------------------------------------------
def test_end_writes_open_zero_stretches(monkeypatch):
    c, _, logs = _ctrl()
    r = c.R["Right"]
    r.zero = dict(t=100.0, why="unexplained")
    c.t = 567.0
    assert c.end_zeros("the time cap (0.3 h)") == 1
    z = [row for tb, row in logs if tb == "zeros"]
    assert len(z) == 1 and z[0]["robot"] == "Right" and abs(z[0]["dur_s"] - 467.0) < 1e-6
    assert "still open at the run's end" in z[0]["why"] and r.zero is None
    assert c.end_zeros("again") == 0                       # nothing twice
    monkeypatch.setattr(FC, "ZEROS_END", False)
    r.zero = dict(t=1.0, why="x")
    assert c.end_zeros("off") == 0 and r.zero is not None


def test_runner_end_save_closes_zeros_first():
    src = open(os.path.join(FLEET, "freeroam.py")).read()
    i, j = src.index("def end_save"), src.index("self.shape_fit_save(why)", src.index("def end_save"))
    assert "c.end_zeros(why)" in src[i:j]


# -- 3: kept out, loudly ---------------------------------------------------------------------------------------------
def _ladder():
    import ladder as LD
    L = object.__new__(LD.Ladder)
    L.st = {"passed": {}, "results": {}, "robots": {"Left": {}, "Right": {}, "Center": {}}, "kept_out": {}}
    L.save = lambda: None
    return LD, L


def test_L1_says_loudly_when_a_robot_is_kept_out(capsys):
    LD, L = _ladder()
    L.keep_out("Center", "tilted 88.7 deg while level: switch it off and on flat on the board")
    L.result("L1", True, "2 of 3 calibrated: Left, Right", "the CALIB lines", "")
    o = capsys.readouterr().out
    assert "L1 PASS, 1 KEPT OUT: 2 of 3 calibrated: Left, Right" in o
    assert "!! Center kept out (tilted 88.7 deg while level: switch it off and on flat on the board)" in o
    assert "\nL1 PASS: " not in o


def test_L1_old_words_behind_the_switch(capsys, monkeypatch):
    LD, L = _ladder()
    monkeypatch.setattr(LD, "KEPT_OUT_LOUD", False)
    L.keep_out("Center", "calibration: stopped:tilted 88.7 deg")
    L.result("L1", True, "calibrated: Left, Right", "x", "")
    assert "L1 PASS: calibrated: Left, Right" in capsys.readouterr().out


def test_status_and_state_name_the_robot_kept_out(tmp_path, capsys):
    import freeroam as FR
    st = dict(t0=0.0, now=60.0, ended=None, robots={"Left": dict(mode="move", battery=80, moves=5)},
              kept_out=["Center kept out (tilted 88.7 deg while level: switch it off and on flat on the board)"],
              counts={})
    (tmp_path / "state.json").write_text(json.dumps(st))
    FR.status(str(tmp_path))
    assert "!! KEPT OUT: Center kept out (tilted 88.7 deg" in capsys.readouterr().out
    src = open(os.path.join(FR.__file__)).read()
    assert 'st["kept_out"] = list(getattr(self, "kept_out", []) or [])' in src
    assert "a._kept_out_words = L.kept_out_words()" in src


# -- 5: a bad stored level -------------------------------------------------------------------------------------------
LEVEL_ROW = dict(ax="0.0370", ay="-0.0080", az="-0.9780", lifted="0", lineL="54", lineC="52", lineR="53")


def test_bad_level_is_seen_from_the_robots_own_accelerometer():
    import ladder as LD
    b = LD.bad_level("stopped:tilted 88.7 deg", LEVEL_ROW)       # 5 Dec, Center
    assert b is not None and abs(b["tilt"] - 88.7) < 1e-9 and b["g_deg"] < 3.0
    assert LD.bad_level("stopped:tilted 9.5 deg", dict(LEVEL_ROW, ax="0.0", ay="0.17", az="-0.985")) is None  # real
    assert LD.bad_level("stopped:tilted 88.7 deg", dict(LEVEL_ROW, ax="0.0", ay="0.99", az="-0.05")) is None  # on side
    assert LD.bad_level("stopped:tilted 88.7 deg", dict(LEVEL_ROW, lifted="1")) is None                    # lifted
    assert LD.bad_level("stopped:tilted 88.7 deg", dict(LEVEL_ROW, az="-1.4")) is None                     # moving
    assert LD.bad_level("stopped:obstacle 5.5 cm", LEVEL_ROW) is None
    assert LD.bad_level("stopped:tilted 88.7 deg", None) is None


class _Bench:
    def __init__(self, answer):
        self.lock = threading.Lock()
        self.msgs = deque(maxlen=50)
        self.sent = []
        self.answer = answer

    def send(self, n, c):
        self.sent.append((n, c))
        if self.answer:
            self.msgs.append((time.time(), n, "%s: %s" % (n, self.answer)))

    def wait(self, cond, s):
        return cond()


def test_relevel_sends_level_and_reads_the_answer():
    LD, L = _ladder()
    b = _Bench("level taken: pitch 2.2 roll 0.4 deg (accelerometer 2.2 deg from straight down, 0.98 g)")
    assert L.relevel(b, "Center") and b.sent == [("Center", "level")]
    assert not L.relevel(_Bench("level refused: tipped (...)"), "Center")
    assert not L.relevel(_Bench(None), "Center", wait_s=0.1)


def test_calibration_failure_path_uses_the_level_only_on_new_firmware():
    src = open(os.path.join(FLEET, "ladder.py")).read()
    import ladder as LD
    assert LD.LEVEL_FW == "2026-12-05e26d"
    fw = open(os.path.join(REPO, "firmware", "home_lab", "home_lab.ino")).read()
    # (e28) any firmware from 2026-12-05e26d on carries the level command (e28: 2026-12-09e28)
    import re as _re
    v_ = _re.search(r'#define FW_VERSION "([^"]+)"', fw).group(1)
    assert v_ >= "2026-12-05e26d" and 'verb == "level"' in fw
    assert "fwv >= LEVEL_FW and not relevel_tried" in src
    assert "switch it off and on flat on the board" in src
    assert "relevel_tried=True" in src                       # calibrated once more, never in a loop


# -- 4: the link process from its start ------------------------------------------------------------------------------
def _listen():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    s.settimeout(0.05)
    got = []
    stop = threading.Event()

    def run():
        while not stop.is_set():
            try:
                d, _ = s.recvfrom(64)
                got.append((time.time(), d))
            except socket.timeout:
                pass
    th = threading.Thread(target=run, daemon=True)
    th.start()
    return s.getsockname()[1], got, stop


def test_link_heartbeats_from_the_start_through_a_slow_first_pass():
    import link_process as LP
    port, got, stop = _listen()
    t0 = time.time()
    lp = LP.LinkProcess({"R": "127.0.0.1"}, mode="start", alive_s=0.4, first_s=3.0, hb_s=0.1, port=port)
    try:
        assert lp.up
        lp.alive()                    # the first pass starts ...
        time.sleep(2.0)               # ... and takes 2 s (> alive_s): heartbeats go on all through it
        late = [t for t, _ in got if t > time.time() - 0.5]
        assert late, "no heartbeat in the last 0.5 s of a 2 s first pass"
        assert got and got[0][0] - t0 < 1.5            # from the start (the planner's own, then the process's)
        lp.alive()                    # the first pass is over: the old rule (alive_s) from here
        time.sleep(1.0)
        n = len(got)
        time.sleep(0.6)
        assert len(got) == n, "heartbeats went on after the planner stopped stamping passes"
    finally:
        lp.close()
        stop.set()


def test_link_heartbeats_stop_when_the_first_pass_hangs():
    import link_process as LP
    port, got, stop = _listen()
    lp = LP.LinkProcess({"R": "127.0.0.1"}, mode="start", alive_s=0.3, first_s=0.8, hb_s=0.1, port=port)
    try:
        lp.alive()
        time.sleep(1.5)               # hung past the first-pass allowance (and past alive_s)
        n = len(got)
        time.sleep(0.6)
        assert n > 0 and len(got) == n, "a hung first pass kept the watchdogs fed"
    finally:
        lp.close()
        stop.set()


def test_link_old_way_first_pass(capsys):
    import link_process as LP
    port, got, stop = _listen()
    lp = LP.LinkProcess({"R": "127.0.0.1"}, mode="first-pass", alive_s=0.3, first_s=3.0, hb_s=0.1, port=port)
    try:
        assert lp.parent_sent == 0
        lp.alive()
        time.sleep(1.2)
        n = len(got)
        time.sleep(0.5)
        assert len(got) == n          # e26: only alive_s after the last stamp, first pass or not
    finally:
        lp.close()
        stop.set()


def test_link_heartbeats_stop_when_the_planner_is_gone():
    """The watchdog's safety meaning: the planner's process dies outright mid first pass; the link process ends and the
    heartbeats stop (the robots' 1.5 s watchdogs brake)."""
    port, got, stop = _listen()
    code = ("import sys, time, os; sys.path.insert(0, %r); import link_process as LP; "
            "lp = LP.LinkProcess({'R': '127.0.0.1'}, mode='start', alive_s=0.4, first_s=30.0, hb_s=0.1, port=%d); "
            "lp.alive(); time.sleep(1.0); os._exit(0)") % (FLEET, port)
    try:
        subprocess.run([sys.executable, "-c", code], timeout=60)
        time.sleep(0.8)               # the link process sees its parent gone within one heartbeat
        n = len(got)
        time.sleep(0.8)
        assert n > 0 and len(got) == n, "heartbeats went on after the planner died"
    finally:
        stop.set()
