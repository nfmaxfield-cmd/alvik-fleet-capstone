"""e35 (the first day on the new 8 x 8 ft table with six new robots; the 14 Dec home run): the park target on the board,
no false board rescale, the table8 dry run, the six-robot edge check, camera coverage, false stuck halts, AprilTags and
the small setup commands. Offline only: nothing here touches a robot, a Pi or a camera.

Changelog: e35-tests-2026-12-15a first version.
"""
import json
import math
import os
import subprocess
import sys

import numpy as np
import pytest

FLEET = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TOOLS = os.path.dirname(FLEET)
REPO = os.path.dirname(TOOLS)
for p in (FLEET, os.path.join(TOOLS, "recognition"), os.path.join(TOOLS, "pi")):
    if p not in sys.path:
        sys.path.insert(0, p)

import freeroam_core as FC      # noqa: E402
import proven_workspace as PW   # noqa: E402
import safety_group as SG       # noqa: E402

HOME = (0.0, 0.0, 122.0, 122.0)
TABLE8 = (0.0, 0.0, 244.0, 244.0)


@pytest.fixture(autouse=True)
def _conf(monkeypatch, tmp_path):
    monkeypatch.delenv("MIRLT_NTFY_TOPIC", raising=False)
    monkeypatch.setenv("MIRLT_CONF_DIR", str(tmp_path))


def ctl(names, board, ws=True):
    sent = []
    w = None
    if ws:
        w = PW.ProvenWorkspace(board)
        w.see()
    c = FC.Controller(list(names), board, lambda n, t: sent.append((n, t)), lambda tb, r: None, pose_source="blend",
                      workspace=w)
    c.quiet_push = True
    return c, sent


# -- 1. the park target on the board ----------------------------------------------------------------------------------
@pytest.mark.parametrize("board", [HOME, TABLE8])
@pytest.mark.parametrize("corner", [0, 1])
def test_pocket_spot_inside_the_board_and_keeps_the_edge_rule(monkeypatch, board, corner):
    monkeypatch.setattr(FC, "COORD", "train")
    monkeypatch.setattr(FC, "PARK_ON_BOARD", True)
    c, _s = ctl(("Left",), board)
    r = c.R["Left"]
    x = 30.0 if corner == 0 else board[2] - 30.0
    r.own, r.cam = (0.0, x, x, 45.0, "x"), (0.0, x, x, 45.0)
    r.mode = "idle"
    sp = c.pocket_spot(r)
    if sp is None:          # nothing that keeps the rule: park_spot's edge spot is used instead (also on the board)
        sp = c.park_spot(r)
    assert sp is not None
    end = sp[2].end
    need = c.end_need(r, 5.0)
    for v in (end[0] - board[0], board[2] - end[0], end[1] - board[1], board[3] - end[1]):
        assert v >= min(need, FC.HALF + FC.POCKET_CLEAR_CM) - 0.5, (end, need)


@pytest.mark.parametrize("board", [HOME, TABLE8])
def test_pocket_old_way_reproduces_the_9_3_cm_past_the_board(monkeypatch, board):
    """The 14 Dec bug: with the switch off the pocket's corner comes from the outer search limit (board + 20 cm)."""
    monkeypatch.setattr(FC, "COORD", "train")
    monkeypatch.setattr(FC, "PARK_ON_BOARD", False)
    c, _s = ctl(("Left",), board)
    r = c.R["Left"]
    x = board[2] - 20.0
    r.own, r.cam = (0.0, x, x, 45.0, "x"), (0.0, x, x, 45.0)
    r.mode = "idle"
    sp = c.pocket_spot(r)
    assert sp is not None
    end = sp[2].end
    assert end[0] == pytest.approx(board[2] + 9.28, abs=0.2) and end[1] == pytest.approx(board[3] + 9.28, abs=0.2)


def test_pocket_found_when_the_loop_leaves_room_and_it_keeps_the_rule(monkeypatch):
    """With the loop further in (table8's derived inset can be), a pocket exists that keeps both the loop gap and the
    edge rule; its drive passes edge_ok."""
    import coord as CO
    monkeypatch.setattr(FC, "COORD", "train")
    monkeypatch.setattr(FC, "PARK_ON_BOARD", True)
    monkeypatch.setattr(CO, "INSET", 32.0)
    c, _s = ctl(("Left",), TABLE8)
    r = c.R["Left"]
    r.own, r.cam = (0.0, 214.0, 214.0, 45.0, "x"), (0.0, 214.0, 214.0, 45.0)
    r.mode = "idle"
    sp = c.pocket_spot(r)
    assert sp is not None
    end = sp[2].end
    assert 244.0 - end[0] >= c.end_need(r, 5.0) and 244.0 - end[1] >= c.end_need(r, 5.0)
    assert c.edge_ok(r, sp[2], 5.0)


def test_park_on_board_switch_listed():
    assert SG.DEFAULT["MIRLT_PARK_ON_BOARD"] == "1" and SG.OLD["MIRLT_PARK_ON_BOARD"] == "0"


# -- 2. no false board rescale ----------------------------------------------------------------------------------------
import random   # noqa: E402

import start_discovery as D     # noqa: E402


def _drive(x, y, h, short, rng, gyro_short=None):
    """A synthetic proof drive (the wed-sim probe's): true stands from the camera (0.5 cm noise), the robot's own legs
    and turns scaled by `short` (gyro_short: its turns alone)."""
    gs = short if gyro_short is None else gyro_short
    h1 = h + 45; x1, y1 = x + 12 * math.cos(math.radians(h1)), y + 12 * math.sin(math.radians(h1))
    h2 = h1 + 90; x2, y2 = x1 + 12 * math.cos(math.radians(h2)), y1 + 12 * math.sin(math.radians(h2))
    true = [(x, y, h), (x1, y1, h1), (x2, y2, h2)]
    oh1 = h + 45 * gs; ox1, oy1 = x + 12 * short * math.cos(math.radians(oh1)), y + 12 * short * math.sin(math.radians(oh1))
    oh2 = oh1 + 90 * gs; ox2, oy2 = ox1 + 12 * short * math.cos(math.radians(oh2)), oy1 + 12 * short * math.sin(math.radians(oh2))
    own = [(x, y, h), (ox1, oy1, oh1), (ox2, oy2, oh2)]
    d = dict(own=[], cam=[], marks=[], failed=None, last_id=7, at_edge=None)
    t = 0.0
    for k in range(3):
        d["marks"].append(dict(phase=k, t0=t, t1=t + 1.5))
        for i in range(30):
            tt = t + 0.05 * i
            d["own"].append((tt, own[k][0], own[k][1], own[k][2], ""))
            d["cam"].append((tt, true[k][0] + rng.gauss(0, .5), true[k][1] + rng.gauss(0, .5), None, "camera"))
        t += 6.0
    return d


def _case(n_rob, n_short, board, short=1 / 1.18, seed=0, measured=False, gyro_short=None):
    rng = random.Random(seed)
    starts = [(30 + 30 * (i % 3), 30 + 40 * (i // 3), rng.uniform(-180, 180)) for i in range(n_rob)]
    data = {"R%d" % i: _drive(*starts[i], short if i < n_short else rng.uniform(0.98, 1.02), rng,
                              gyro_short=(gyro_short if i < n_short else None)) for i in range(n_rob)}
    return D.analyse(data, board, measured=measured)


@pytest.mark.parametrize("n_rob,n_short", [(1, 1), (2, 2), (3, 2), (6, 3), (6, 4), (6, 6)])
def test_cut_short_reports_never_rescale_the_board(monkeypatch, n_rob, n_short):
    monkeypatch.setattr(D, "SCALE_GUARD", True)
    for board, measured in ((HOME, False), (TABLE8, True)):
        r = _case(n_rob, n_short, board, measured=measured)
        assert r["k_used"] == 1.0 and r["board_found"] == list(board), (n_rob, n_short, r["scale"])
        assert len(r["redo"]) == n_short and set(r["no_pool"]) == set(r["redo"])
        for n in r["redo"]:
            assert r["fits"][n].get("no_pool") == "cut short"


def test_the_14_dec_case_old_way_rescaled(monkeypatch):
    monkeypatch.setattr(D, "SCALE_GUARD", False)
    r = _case(1, 1, HOME)
    assert r["k_used"] == pytest.approx(1.18, abs=0.02)            # the bug, kept behind the switch
    assert r["board_found"][2] < 106


def test_a_real_scale_error_with_agreeing_gyros_still_rescales_home(monkeypatch):
    """The camera really reads 8 % long (every robot's wheels short by the same, gyros right): home rescales as before."""
    monkeypatch.setattr(D, "SCALE_GUARD", True)
    r = _case(3, 3, HOME, short=1 / 1.08, gyro_short=1.0)
    assert r["k_used"] == pytest.approx(1.08, abs=0.02)
    assert not r["redo"]


def test_measured_table_needs_strong_evidence_to_shrink(monkeypatch):
    monkeypatch.setattr(D, "SCALE_GUARD", True)
    one = _case(1, 1, TABLE8, short=1 / 1.18, gyro_short=1.0, measured=True)        # one robot: not enough
    assert one["k_used"] == 1.0 and one.get("refused_shrink")
    three = _case(3, 3, TABLE8, short=1 / 1.08, gyro_short=1.0, measured=True)      # three agreeing: shrinks
    assert three["k_used"] == pytest.approx(1.08, abs=0.02)


def test_gyro_disagreeing_robot_not_pooled(monkeypatch, tmp_path):
    monkeypatch.setattr(D, "SCALE_GUARD", True)
    r = _case(2, 1, HOME, short=1.0, gyro_short=0.85)                # its gyro alone reads 15 % short
    assert r["guard"]["R0"]["verdict"] == "gyro disagrees" and r["k_used"] == 1.0
    pooled = D.pool_fit(str(tmp_path), "R0", r["fits"]["R0"])
    assert pooled == {}


def test_fleet_corr_set_and_reset_keep_the_history(monkeypatch, tmp_path):
    import fleet as F
    monkeypatch.setattr(F, "site_env", lambda: dict(conf_dir=str(tmp_path), name="home", robots=[]))
    monkeypatch.setattr(F, "robot_args", lambda s, names=None: [])
    calls = []
    monkeypatch.setattr(F.subprocess, "call", lambda cmd, cwd=None: calls.append(cmd) or 0)
    D.pool_fit(str(tmp_path), "Right", {"gyro": 1.0277, "gyro_se": 0.01, "wheel": 1.0, "wheel_se": 0.01},
               in_use={"gyro_scale": 1.075, "wheel_scale": 0.979})
    assert F.main(["corr", "Right", "set", "gyro_scale", "1.075", "wheel_scale", "0.979"]) == 0
    sent = calls[-1]
    assert "corr save gyro_scale 1.075" in sent and "corr save wheel_scale 0.979" in sent
    assert any(p.startswith("Right.json.bak-") for p in os.listdir(os.path.join(str(tmp_path), "robots")))
    h = json.load(open(D.cal_path(str(tmp_path), "Right")))
    assert h["pooled"]["gyro"]["value"] == pytest.approx(1.075)
    assert F.main(["corr", "Right", "reset"]) == 0 and calls[-1][2] == "corr reset"
