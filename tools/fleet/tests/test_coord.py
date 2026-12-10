"""coord analysis (10 Dec): the coordination prototypes (MIRLT_COORD: tools/fleet/coord.py), the late-fix doubt from the
odometry (MIRLT_STALE_DOUBT) and the e29 home run's continuous-driving fixes (MIRLT_FLOW_FIXES). Offline only.

Changelog: coord-2026-12-10a first version.
"""
import math
import os
import sys

import numpy as np
import pytest

FLEET = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.dirname(os.path.dirname(FLEET))
sys.path.insert(0, FLEET)

import coord as CO              # noqa: E402
import freeroam_core as FC      # noqa: E402
import safety_group as SG       # noqa: E402

BOARD = (0.0, 0.0, 122.24, 121.92)


# ------------------------------------------------------------------------------------------- the switches
def test_switches_default_to_before_and_take_their_choices(monkeypatch):
    for env, d in (("MIRLT_COORD", "menu"), ("MIRLT_STALE_DOUBT", "path"), ("MIRLT_FLOW_FIXES", "0")):
        monkeypatch.delenv(env, raising=False)
        assert SG.value(env) == d and SG.DEFAULT[env] == d == SG.OLD[env]
    for c in CO.STRATEGIES:
        monkeypatch.setenv("MIRLT_COORD", c)
        assert SG.value("MIRLT_COORD") == c
    monkeypatch.setenv("MIRLT_COORD", "teleport")
    assert SG.value("MIRLT_COORD") == "menu"           # refused: the default
    monkeypatch.setenv("MIRLT_FLOW_FIXES", "1")
    assert SG.flag("MIRLT_FLOW_FIXES")
    doc = open(os.path.join(REPO, "docs", "how-to", "safety-group.md")).read()
    for env in ("MIRLT_COORD", "MIRLT_STALE_DOUBT", "MIRLT_FLOW_FIXES"):
        assert "`%s`" % env in doc


# ------------------------------------------------------------------------------------------- routes
def test_train_loop_is_closed_inset_and_full_speed_at_the_corners():
    r = CO.routes_for("train", BOARD, ["Left", "Right", "Center"])["Left"]
    assert abs(r.min_edge(BOARD) - CO.INSET) < 0.6
    assert math.hypot(r.x[0] - r.x[-1], r.y[0] - r.y[-1]) < 2.0          # closed
    assert np.max(np.abs(r.k)) < 1.0 / CO.LOOP_RC + 0.01
    assert FC.v_cap(1.0 / CO.LOOP_RC) >= FC.V_ACC_CMS                       # corners cost no speed
    assert np.all(r.k > -0.005)                                             # counter-clockwise: never turns right


def test_lanes_never_share_ground():
    rs = list(CO.routes_for("lanes", BOARD, ["Left", "Right", "Center"]).values())
    for i in range(3):
        assert rs[i].min_edge(BOARD) >= CO.LANE_INSET - 0.6
        for j in range(i + 1, 3):
            d = np.min(np.hypot(rs[i].x[:, None] - rs[j].x[None, :], rs[i].y[:, None] - rs[j].y[None, :]))
            assert d > FC.PLAN_CC + 2 * FC.PLAN_M_MAX                           # whole reservations apart


def test_pvd_routes_cross_each_other():
    rs = list(CO.routes_for("pvd", BOARD, ["Left", "Right", "Center"]).values())
    d = np.min(np.hypot(rs[0].x[:, None] - rs[1].x[None, :], rs[0].y[:, None] - rs[1].y[None, :]))
    assert d < 1.5                                                          # they cross: coordinated by speed only


# ------------------------------------------------------------------------------------------- pursuit pieces
def _co(st="train"):
    return CO.Coordinator(st, BOARD, ["Left", "Right", "Center"])


def test_on_the_route_a_piece_follows_it():
    cz = _co()
    r = cz.routes["Left"]
    for s in (5.0, 60.0, 120.0):
        x, y, h, k = r.at(s)
        kk, L, _, d = cz.pursuit(r, x, y, h, "Left")
        assert d < 1.0 and L <= CO.PIECE_CM
        ex, ey, _ = FC.arc_at(x, y, h, kk, L)
        assert r.project(float(ex), float(ey))[3] < 1.5                     # its end is still on the route


def test_off_the_route_the_pieces_bring_it_back():
    cz = _co()
    r = cz.routes["Left"]
    x, y, h = 61.0, 61.0, 30.0                                              # the board's middle, 37 cm off the loop
    d0 = r.project(x, y)[3]
    for _ in range(12):
        k, L, _, _ = cz.pursuit(r, x, y, h, "Left")
        ex, ey, eh = FC.arc_at(x, y, h, k, L)
        x, y, h = float(ex), float(ey), float(eh)
    assert r.project(x, y)[3] < min(3.0, 0.2 * d0)


def test_a_route_point_behind_turns_it_round_first():
    cz = _co()
    r = cz.routes["Left"]
    x, y, h, _ = r.at(40.0)
    k, L, _, _ = cz.pursuit(r, x, y, h + 180.0, "Left")
    assert abs(abs(k) - 1.0 / CO.TURN_R) < 1e-6 and L <= CO.PIECE_CM


class _R:
    def __init__(self, name, p, mode="move"):
        self.name, self.p, self.mode = name, p, mode


class _Ctl:
    def __init__(self, poses):
        self.R = {n: _R(n, p) for n, p in poses.items()}
        self.rect = BOARD

    def pos(self, r):
        return r.p

    def heading(self, r):
        return 0.0


def test_train_spacing_slows_a_robot_too_close_behind_and_never_stops_it():
    cz = _co()
    r = cz.routes["Left"]
    even = r.L / 3
    a, b, c = r.at(10.0), r.at(10.0 + even), r.at(10.0 + 2 * even)
    ctl = _Ctl({"Left": a[:2], "Right": b[:2], "Center": c[:2]})
    assert cz.train_factor(ctl, ctl.R["Left"], r) == 1.0                    # even spacing: full speed
    near = r.at(10.0 + 30.0)
    ctl = _Ctl({"Left": a[:2], "Right": near[:2], "Center": c[:2]})
    f = cz.train_factor(ctl, ctl.R["Left"], r)
    assert 0.25 <= f < 0.5                                                  # 30 cm behind: slow, never 0


def test_candidates_go_from_fast_to_slow():
    cz = _co("pvd")
    ctl = _Ctl({"Left": (61.0, 61.0), "Right": (30.0, 30.0), "Center": (90.0, 90.0)})
    x, y, h, _ = cz.routes["Left"].at(10.0)
    cs = cz.candidates(ctl, ctl.R["Left"], x, y, h, lambda k, L: 10.0, FC.arc_at, FC.edge_dist)
    vs = [c[3] for c in cs]
    assert vs[0] == 10.0 and vs == sorted(vs, reverse=True) and min(vs) >= 2.0


def test_spread_prefers_room():
    cz = _co("spread")
    ctl = _Ctl({"Left": (61.0, 61.0), "Right": (90.0, 61.0), "Center": (61.0, 20.0)})
    for o in ctl.R.values():
        o.traj = None
    cs = cz.spread_cands(ctl, ctl.R["Left"], 61.0, 61.0, 0.0, FC.arc_at, FC.edge_dist)
    k0, L0 = cs[0]
    ex, ey, _ = FC.arc_at(61.0, 61.0, 0.0, k0, L0)
    assert math.dist((float(ex), float(ey)), (90.0, 61.0)) > 25.0            # not straight at Right


# ------------------------------------------------------------------------------------------- the fixes bundle
def test_flow_fixes_ignore_camera_objects(monkeypatch):
    class _C:
        keepouts, counts = [], {}
        t, rect = 10.0, BOARD
        logged = []

        def log(self, tbl, row):
            self.logged.append((tbl, row))

        def event(self, *a, **k):
            pass
    c = _C()
    monkeypatch.setattr(FC, "FLOW_FIXES", True)
    FC.Controller.on_obstacle(c, dict(x=40.0, y=40.0, r=3.0))
    assert c.keepouts == [] and c.counts["camera_objects_ignored"] == 1
    monkeypatch.setattr(FC, "FLOW_FIXES", False)
    FC.Controller.on_obstacle(c, dict(x=40.0, y=40.0, r=3.0))
    assert len(c.keepouts) == 1


# ------------------------------------------------------------------------------------------- the bench, short
@pytest.mark.parametrize("coord", ["train", "pvd"])
def test_a_short_bench_run_drives_route_pieces_without_contact(monkeypatch, coord):
    import coord_bench as CB
    monkeypatch.setattr(FC, "COORD", coord)             # module constants are read at import: set them here
    monkeypatch.setattr(FC, "FLOW_FIXES", True)
    out = CB.run(coord, 1, 2.0, sets=(), faults=False, env={"MIRLT_FLOW_FIXES": "1"}, fobj=False)
    monkeypatch.delenv("MIRLT_COORD", raising=False)
    monkeypatch.delenv("MIRLT_FLOW_FIXES", raising=False)
    assert out["coord"] == coord
    assert out["contacts"] == 0 and out["falls"] == 0
    assert out["moving_pct"] > 30.0 and out["coord_pieces"] > 10
