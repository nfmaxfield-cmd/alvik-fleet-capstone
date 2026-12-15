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
