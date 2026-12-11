"""e30 (10 Dec): the home defaults (train, flow fixes, odo doubt), the train's lanes and crawl, the pursuit instead of a
creep, the measured drift rate, the stall back-out and the tilt recovery's pivots after a failed low-end drive.
Offline only: nothing here touches a robot, a Pi or a camera.

Changelog: e30-tests-2026-12-10a first version.
           e30-tests-2026-12-10e31 the stall tests pin MIRLT_FRONT_FLOOR=off (e30's way; e31's is in test_e31.py).
"""
import csv
import math
import os
import random
import sys

import pytest

FLEET = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.dirname(os.path.dirname(FLEET))
sys.path.insert(0, FLEET)
sys.path.insert(0, os.path.join(REPO, "tools", "analysis"))

import coord as CO              # noqa: E402
import freeroam_core as FC      # noqa: E402
import safety_group as SG       # noqa: E402

BOARD = (0.0, 0.0, 122.24, 121.92)


# ------------------------------------------------------------------------------------------- the switches
def test_home_defaults_are_the_coord_decision_and_the_old_way_stays(monkeypatch):
    for env, d, old in (("MIRLT_COORD", "train", "menu"), ("MIRLT_STALE_DOUBT", "odo", "path"),
                        ("MIRLT_FLOW_FIXES", "1", "0"), ("MIRLT_TRAIN_LANES", "1", "0"),
                        ("MIRLT_TRAIN_PURSUIT", "1", "0"), ("MIRLT_SIDE_STALL", "1", "0"),
                        ("MIRLT_PHANTOM_CHECK", "0", "0"), ("MIRLT_CAMERA_OBJECTS", "log", "keep")):
        monkeypatch.delenv(env, raising=False)
        assert SG.value(env) == d and SG.DEFAULT[env] == d and SG.OLD[env] == old
        monkeypatch.setenv(env, old)
        assert SG.value(env) == old                      # the old way is one setting away
    doc = open(os.path.join(REPO, "docs", "how-to", "safety-group.md")).read()
    for env, *_ in SG.SWITCHES:
        assert "`%s`" % env in doc                       # the doc is the whole table (MIRLT_PHANTOM_CHECK was missing)


# ------------------------------------------------------------------------------------------- the train's lanes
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


def test_the_lanes_are_concentric_inside_the_loop():
    cz = CO.Coordinator("train", BOARD, ["Left", "Right", "Center"], lanes=True)
    assert len(cz.lanes) == len(CO.TRAIN_LANES)
    for o, lane in zip(CO.TRAIN_LANES, cz.lanes):
        assert abs(lane.min_edge(BOARD) - (CO.INSET + o)) < 0.6
    assert CO.TRAIN_LANES[-1] >= FC.PLAN_CC            # the innermost lane passes a robot standing on the loop
    off = CO.Coordinator("train", BOARD, ["Left"], lanes=False)
    assert off.lanes == []                              # MIRLT_TRAIN_LANES=0: the coord build's loop alone


def test_train_candidates_loop_first_then_lanes_then_slower_then_the_relaxed_crawl():
    cz = CO.Coordinator("train", BOARD, ["Left", "Right", "Center"], lanes=True)
    x, y, h, _ = cz.lanes[0].at(40.0)
    ctl = _Ctl({"Left": (x, y), "Right": cz.lanes[0].at(40.0 + 100.0)[:2], "Center": cz.lanes[0].at(240.0)[:2]})
    cs = cz.candidates(ctl, ctl.R["Left"], x, y, h, lambda k, L: 10.0, FC.arc_at, FC.edge_dist)
    assert all(len(c) == 6 for c in cs)
    kinds = [c[0] for c in cs]
    assert kinds[0] == "route" and cs[0][5] is False
    assert "route lane" in kinds or "lane join" in kinds
    crawls = [c for c in cs if c[0] == "route crawl"]
    assert len(crawls) == len(cz.lanes) and all(c[5] is True and c[3] <= CO.CRAWL_V and c[2] <= CO.CRAWL_L
                                                for c in crawls)
    assert kinds.index("route crawl") > max(i for i, k in enumerate(kinds) if k != "route crawl" and not cs[i][5]) - 1


def test_a_robot_standing_on_the_loop_leaves_the_innermost_lane_clear():
    cz = CO.Coordinator("train", BOARD, ["Left", "Right"], lanes=True)
    loop, inner = cz.lanes[0], cz.lanes[-1]
    sx, sy, _, _ = loop.at(60.0)                       # the stood robot on the loop
    d = min(math.hypot(px - sx, py - sy) for px, py in zip(inner.x, inner.y))
    assert d >= FC.PLAN_CC - 0.5                       # a follower on the inner lane keeps the planning gap


# ------------------------------------------------------------------------------------------- the drift rate
def _fake_run(folder, slope, noise, seed=1):
    """A robot driving straight lines with an odometry error growing `slope` cm per cm (its scale off by `slope`) and a
    camera with `noise` cm of noise; follow.csv's fused heading equal to its odometry's (phi = 0)."""
    rng = random.Random(seed)
    os.makedirs(os.path.join(folder, "bridge"))
    t0, ms0 = 1796926500.0, 1000000
    rows, fol, cam = [], [], []
    x = y = 0.0
    bx, by = 30.0, 30.0
    th = 0.0
    for i in range(6000):                               # 25 ms rows, 150 s
        t = t0 + 0.025 * i
        if i % 400 == 0:
            th = rng.uniform(-180, 180)
        v = 12.0
        hr = math.radians(th)
        dx, dy = v * 0.025 * math.cos(hr), v * 0.025 * math.sin(hr)
        nbx, nby = bx + dx, by + dy
        if not (15 < nbx < 107 and 15 < nby < 107):
            th = (th + 150.0) % 360.0 - 180.0
            continue
        bx, by = nbx, nby
        x, y = x + dx * (1 + slope), y + dy * (1 + slope)
        ms = ms0 + 25 * i
        rows.append(dict(robot="Left", t_recv="%.4f" % (t + 0.02), run="R1", ms=ms, v_cms="120", x_cm="%.3f" % x,
                         y_cm="%.3f" % y, th_deg="%.2f" % th))
        if i % 4 == 0:
            fol.append(dict(robot="Left", run="R1", ms=ms, state="drive", th_deg="%.2f" % th))
        if i % 10 == 0:
            cam.append(dict(t="%.4f" % t, robot="Left", x="%.3f" % (bx + rng.gauss(0, noise)),
                            y="%.3f" % (by + rng.gauss(0, noise)), status="seen"))
    for name, data in (("raw.csv", rows), ("follow.csv", fol), (os.path.join("bridge", "track.csv"), cam)):
        with open(os.path.join(folder, name), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(data[0]))
            w.writeheader()
            w.writerows(data)


def test_drift_rate_finds_the_slope_not_the_noise_over_short_distances(tmp_path):
    import drift_rate as DR
    _fake_run(str(tmp_path / "run"), slope=0.10, noise=0.6)
    res, allw = DR.analyse([str(tmp_path / "run")], boot=20)
    assert res["windows"] > 500
    assert 0.06 <= res["slope_cm_per_cm"] <= 0.14      # the slope it was given (a straight line's 95 % error grows ~it)
    assert res["old_ratio_p90"] > res["slope_cm_per_cm"]    # one correction / a few cm: inflated by the camera's noise


def test_the_measured_drift_is_in_force_with_odo():
    assert abs(FC.STALE_PER_CM - 0.113) < 1e-9 and FC.STALE_PER_CM > FC.BLIND_PER_CM


def test_late_fix_rate_takes_the_cameras_noise_off_each_correction(monkeypatch):
    class _C:
        t = 100.0
    r = type("R", (), {})()
    r.drift_rec = [(99.0, 2.2, 5.0)] * 12               # 2.2 cm after 5 cm: 0.44 as a raw ratio
    monkeypatch.setattr(FC, "STALE_DOUBT", "odo")
    rate, n = FC.Controller.drift_rate(_C(), r)
    assert n == 12 and rate == pytest.approx(FC.STALE_PER_CM)   # (2.2 - 1.66) / 5 = 0.108 < the measured floor
    monkeypatch.setattr(FC, "STALE_DOUBT", "path")
    rate, _ = FC.Controller.drift_rate(_C(), r)
    assert rate == pytest.approx(0.44)                  # the old way, kept


def test_after_t_is_bisect_right_on_the_first_field():
    import bisect
    rows = [(float(t),) for t in sorted(random.Random(3).sample(range(1000), 300))]
    keys = [q[0] for q in rows]
    for t in (-1.0, 0.0, 10.5, 500.0, 998.0, 2000.0):
        assert FC._after_t(rows, t) == bisect.bisect_right(keys, t)


# ------------------------------------------------------------------------------------------- the stall back-out
class _Stall:
    """Just what stall_back reads and calls."""

    def __init__(self, t=50.0):
        self.t, self.rect, self.counts = t, BOARD, {}
        self.events, self.felts, self.zero = [], [], []

    def heading(self, r):
        return r.h

    def event(self, r, kind, text, *a, **k):
        self.events.append((kind, text))

    def why_zero(self, r, why):
        self.zero.append(why)

    def felt(self, r, info):
        self.felts.append(info)
        r.back_off = dict(t=self.t, h=r.h, edge=False)


def _robot(h, front=12.0):
    r = type("R", (), {})()
    r.h, r.back_off, r.coast, r.front_now = h, None, dict(t=0.0), front
    return r


def test_a_stall_near_a_side_backs_out_at_once(monkeypatch):
    monkeypatch.setattr(FC, "FRONT_FLOOR", False)      # (e31) e30's way: MIRLT_FRONT_FLOOR=off
    c, r = _Stall(), _robot(0.0)                         # facing the right side, 10 cm from it
    hist = [(49.0 + 0.2 * k, 112.0, 60.0) for k in range(6)]
    FC.Controller.stall_back(c, r, hist)
    assert r.back_off is not None and r.back_off["edge"] is True and r.coast is None
    assert c.counts["side_stalls"] == 1 and c.felts == []


def test_a_second_stall_at_the_same_spot_is_felt_as_an_obstacle(monkeypatch):
    monkeypatch.setattr(FC, "FRONT_FLOOR", False)      # (e31) e30's way: MIRLT_FRONT_FLOOR=off
    c, r = _Stall(), _robot(90.0)
    hist = [(49.0 + 0.2 * k, 61.0, 61.0) for k in range(6)]
    FC.Controller.stall_back(c, r, hist)
    assert c.felts == [] and r.back_off is None           # once in the open: the stuck check's own new move
    c.t = 60.0
    FC.Controller.stall_back(c, r, hist)
    assert len(c.felts) == 1 and "2 stalls here" in c.felts[0]
    c.t = 60.0 + FC.STALL_MEMORY_S + 20.0
    r.back_off = None
    FC.Controller.stall_back(c, r, hist)
    assert len(c.felts) == 1                              # an old stall is forgotten


def test_a_repeated_stall_with_nothing_in_front_backs_off_without_a_keepout(monkeypatch):
    monkeypatch.setattr(FC, "FRONT_FLOOR", False)      # (e31) e30's way: MIRLT_FRONT_FLOOR=off
    c, r = _Stall(), _robot(90.0, front=120.0)
    hist = [(49.0 + 0.2 * k, 61.0, 61.0) for k in range(6)]
    FC.Controller.stall_back(c, r, hist)
    c.t = 60.0
    FC.Controller.stall_back(c, r, hist)
    assert c.felts == [] and r.back_off is not None and c.counts["stall_backed"] == 1


def test_a_stall_near_a_side_facing_in_is_something_in_front(monkeypatch):
    monkeypatch.setattr(FC, "FRONT_FLOOR", False)      # (e31) e30's way: MIRLT_FRONT_FLOOR=off
    c, r = _Stall(), _robot(180.0)                       # facing away from the right side: reversing goes out
    hist = [(49.0 + 0.2 * k, 112.0, 60.0) for k in range(6)]
    FC.Controller.stall_back(c, r, hist)
    assert r.back_off is not None and r.back_off["edge"] is False and len(c.felts) == 1


# ------------------------------------------------------------------------------------------- simulator, short
def test_stubborn_hang_is_freed_by_the_pivot_after_a_failed_low_end_drive():
    import e30_cases as EC
    out = EC.run("stubborn_hang", 2, {"MIRLT_SIDE_STALL": "1"}, minutes=1.5)
    assert out["hung_at_start"] and out["falls"] == 0
    assert out["level_t"] is not None and out["level_t"] <= EC.LEVEL_PASS_S


def test_a_short_train_run_on_the_defaults_drives_and_uses_the_lanes(monkeypatch):
    import coord_bench as CB
    for k, v in (("COORD", "train"), ("FLOW_FIXES", True), ("STALE_DOUBT", "odo"), ("TRAIN_LANES", True),
                 ("TRAIN_PURSUIT", True), ("URGENT_SEARCH", True), ("SIDE_STALL", True)):
        monkeypatch.setattr(FC, k, v)                    # module constants are read at import: set them here
    out = CB.run("train", 1, 3.0, sets=(), faults=False, env={}, fobj=False)
    monkeypatch.delenv("MIRLT_COORD", raising=False)
    assert out["falls"] == 0 and out["contacts"] == 0
    assert out["moving_pct"] > 50.0 and out["coord_pieces"] > 20
