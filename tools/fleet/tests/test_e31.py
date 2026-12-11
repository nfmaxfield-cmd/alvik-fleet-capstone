"""e31 (10 Dec evening): each camera's own clock, the late-fix rule on the measured drift, the noise gates, the derived
loop inset, clock-hand slots and unbunching pieces, the robot's own floor for its front sensor, the wheel-stall check on
net travel. Offline only: nothing here touches a robot, a Pi or a camera.

Changelog: e31-tests-2026-12-10a first version.
"""
import math
import os
import sys

import pytest

FLEET = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.dirname(os.path.dirname(FLEET))
sys.path.insert(0, FLEET)

import coord as CO              # noqa: E402
import freeroam_core as FC      # noqa: E402
import safety_group as SG       # noqa: E402
import safety_rules as SR       # noqa: E402

BOARD = (0.0, 0.0, 122.0, 122.0)
NEW = (("MIRLT_CAM_CLOCK", "percam", "one"), ("MIRLT_LATE_DRIFT", "record", "measured"),
       ("MIRLT_LOOP_INSET", "fixed", "derived"), ("MIRLT_TRAIN_SLOTS", "1", "0"),
       ("MIRLT_NOISE_GATES", "derived", "fixed"), ("MIRLT_FRONT_FLOOR", "learned", "off"),
       ("MIRLT_STALL_NET", "net", "path"))


def test_e31_switches_default_on_and_the_old_way_stays(monkeypatch):
    doc = open(os.path.join(REPO, "docs", "how-to", "safety-group.md")).read()
    for env, d, old in NEW:
        monkeypatch.delenv(env, raising=False)
        assert SG.value(env) == d and SG.DEFAULT[env] == d
        monkeypatch.setenv(env, old)                     # the other way (the old one, or e31's held back) is one
        assert SG.value(env) == old                      # setting away
        assert "`%s`" % env in doc


# ------------------------------------------------------------------------------------------- the noise gates
def test_edge_judgement_takes_the_callers_tolerance():
    assert SR.edge_judgement(-1.0, True, 4.0)["state"] == "unsure"            # e30: 3 cm
    assert SR.edge_judgement(-1.0, True, 4.0, tol=6.0)["state"] == "sure_near"
    assert SR.edge_judgement(-1.0, True, 7.0, tol=6.0)["state"] == "unsure"


class _G:
    def __init__(self, gaps):
        self.t, self.gap_rec = 10.0, list(gaps)


def test_noise_gate_is_the_measured_p99_never_under_the_fixed(monkeypatch):
    monkeypatch.setattr(FC, "NOISE_GATES", True)
    g = _G([1.0] * 300 + [6.0] * 10)
    assert FC.Controller.noise_gate(g, 4.0) == pytest.approx(6.0)
    g2 = _G([1.0] * 300)
    assert FC.Controller.noise_gate(g2, 4.0) == 4.0
    g3 = _G([9.0] * 100)                                   # too few: the fixed number
    assert FC.Controller.noise_gate(g3, 4.0) == 4.0
    monkeypatch.setattr(FC, "NOISE_GATES", False)
    assert FC.Controller.noise_gate(_G([1.0] * 300 + [6.0] * 10), 4.0) == 4.0


# ------------------------------------------------------------------------------------------- the slots
class _R:
    def __init__(self, name, p, mode="move"):
        self.name, self.p, self.mode, self.lost = name, p, mode, None


class _Ctl:
    def __init__(self, poses, modes=None):
        self.R = {n: _R(n, p, (modes or {}).get(n, "move")) for n, p in poses.items()}
        self.rect, self.t = BOARD, 0.0

    def pos(self, r):
        return r.p

    def heading(self, r):
        return 0.0


def _on_loop(cz, s):
    x, y, _, _ = cz.lanes[0].at(s)
    return (x, y)


def test_slots_even_spacing_has_no_error_and_a_crowded_robot_is_slowed():
    cz = CO.Coordinator("train", BOARD, ["A", "B", "C"], lanes=True, slots=True)
    L = cz.lanes[0].L
    ctl = _Ctl({"A": _on_loop(cz, 10.0), "B": _on_loop(cz, 10.0 + L / 3), "C": _on_loop(cz, 10.0 + 2 * L / 3)})
    for n in "ABC":
        e, even = cz.slot_err(ctl, ctl.R[n], cz.lanes[0])
        assert abs(e) < 3.0 and even == pytest.approx(L / 3)
    # B right behind C: B is behind its slot (full speed), C ahead of its own (slowed)
    ctl = _Ctl({"A": _on_loop(cz, 10.0), "B": _on_loop(cz, 10.0 + 2 * L / 3 - 20.0), "C": _on_loop(cz, 10.0 + 2 * L / 3)})
    fB, eB = cz.slot_factor(ctl, ctl.R["B"], cz.lanes[0])
    fC, eC = cz.slot_factor(ctl, ctl.R["C"], cz.lanes[0])
    assert fC >= fB or eB < eC
    assert min(fB, fC) >= CO.SLOT_MIN_F


def test_a_standing_robot_does_not_hold_the_slots_back():
    cz = CO.Coordinator("train", BOARD, ["A", "B", "C"], lanes=True, slots=True)
    L = cz.lanes[0].L
    pos = {"A": _on_loop(cz, 10.0), "B": _on_loop(cz, 10.0 + L / 3), "C": _on_loop(cz, 10.0 + 2 * L / 3)}
    ctl = _Ctl(pos, {"B": "idle"})
    e_moving = cz.slot_err(ctl, ctl.R["A"], cz.lanes[0])[0]
    ctl.R["B"].p = _on_loop(cz, 10.0 + L / 3 - 40.0)           # B stood while the others went on
    assert abs(cz.slot_err(ctl, ctl.R["A"], cz.lanes[0])[0] - e_moving) < 3.0   # A's slot is where it was
    assert cz.slot_err(ctl, ctl.R["B"], cz.lanes[0])[0] > 30.0      # B's slot moved on: B is behind it


def test_the_loop_inset_follows_the_measured_need_within_its_bounds():
    cz = CO.Coordinator("train", BOARD, ["A", "B", "C"], lanes=True, inset_derived=True)
    ctl = _Ctl({"A": (30.0, 30.0)})
    for k in range(60):
        cz.note_need_val(float(k), 23.2)
    ctl.t = 60.0
    cz.reinset(ctl)
    assert cz.inset == 23.5 and cz.lanes[0].min_edge(BOARD) == pytest.approx(23.5, abs=0.6)
    for k in range(200):
        cz.note_need_val(61.0 + k * 0.1, 45.0)
    ctl.t = 90.0
    cz.reinset(ctl)
    assert cz.inset == CO.INSET_MAX
    fixed = CO.Coordinator("train", BOARD, ["A"], lanes=True, inset_derived=False)
    fixed.note_need_val(0.0, 40.0)
    fixed.reinset(ctl)
    assert fixed.inset == CO.INSET


# ------------------------------------------------------------------------------------------- the stall check
class _St:
    def __init__(self, own):
        self.own = own                                      # [(t, x, y)]
        self.trust = {"C": type("T", (), {"cam_sd": 0.6})()}

    def own_at(self, r, t):
        o = self.own
        for a, b in zip(o, o[1:]):
            if a[0] <= t <= b[0]:
                f = (t - a[0]) / max(1e-6, b[0] - a[0])
                return (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), 0.0)
        return None

    def own_path(self, r, t0, t1):
        o = [q for q in self.own if t0 <= q[0] <= t1]
        return sum(math.dist(a[1:], b[1:]) for a, b in zip(o, o[1:]))


def _rob(kind="route"):
    r = type("R", (), {})()
    r.name, r.move = "C", {"kind": kind}
    return r


def test_an_out_and_back_creep_is_not_a_stall(monkeypatch):
    """The 10 Dec evening run (Center at the x=0 side): its wheels' PATH 3-4 cm out and back, the camera's NET 0.9 cm."""
    monkeypatch.setattr(FC, "STALL_NET", True)
    own = [(0.0, 30.0, 90.0), (1.0, 32.0, 90.0), (2.0, 30.2, 90.0), (3.0, 30.0, 90.0)]
    hist = [(0.2 * k, 30.0 + 0.1 * (k % 2), 90.0) for k in range(15)]
    c = _St(own)
    assert not FC.Controller.wheel_stall(c, _rob(), hist)
    monkeypatch.setattr(FC, "STALL_NET", False)
    assert FC.Controller.wheel_stall(c, _rob(), hist)          # e30's check called it a stall


def test_a_real_stall_is_still_a_stall_but_never_during_a_creep(monkeypatch):
    monkeypatch.setattr(FC, "STALL_NET", True)
    own = [(0.0, 30.0, 90.0), (3.0, 39.0, 90.0)]               # its own pose went 9 cm, the camera saw it stand
    hist = [(0.2 * k, 30.0, 90.0) for k in range(15)]
    c = _St(own)
    assert FC.Controller.wheel_stall(c, _rob("route"), hist)
    assert not FC.Controller.wheel_stall(c, _rob("creep back"), hist)


# ------------------------------------------------------------------------------------------- the robot's own floor
def test_floor_like_zones_are_no_obstacle_when_the_camera_sees_nothing(monkeypatch):
    monkeypatch.setattr(FC, "FRONT_FLOOR", True)
    c = type("C", (), {})()
    c.clear_ahead = lambda r, d: True
    r = type("R", (), {})()
    r.__dict__["floor_band"] = None
    assert FC.Controller.floor_stop(c, r, 10.5, "obstacle 10.5 cm ahead; zones 15.7 12.1 11.9 11.7 11.3")
    assert not FC.Controller.floor_stop(c, r, 11.6, "obstacle 11.6 cm ahead; zones 104.4 122.4 133.3 144.2 12.5")
    r.floor_band = (10.4, 17.3)
    assert FC.Controller.floor_stop(c, r, 11.6, "obstacle 11.6 cm ahead; zones 104.4 122.4 133.3 144.2 12.5")
    c.clear_ahead = lambda r, d: False                           # the camera has something there: an obstacle
    assert not FC.Controller.floor_stop(c, r, 11.6, "obstacle 11.6 cm ahead; zones 15 12 12 12 12")


def test_clear_board_floor_readings_make_no_kept_keepout_and_stop_stopping():
    """Simulator: the front sensor reads its own floor at 10.5-12.5 cm in spells on a clear board (the 10 Dec evening
    8-hour run). e31: no keep-out kept for the run, the front stop pushed under the floor; e30: kept keep-outs."""
    import coord_bench as CB
    out = CB.run("train", 1, 4.0, faults=False, fobj=False, floor=(10.5, 12.5))
    assert out["falls"] == 0 and out["front_keepouts_kept"] == 0 and out["floor_look_pushed"] >= 1
    assert out["floor_stops"] >= 1


def test_e30_kept_floor_keepouts(monkeypatch):
    import coord_bench as CB
    monkeypatch.setattr(FC, "FRONT_FLOOR", False)
    monkeypatch.setattr(FC, "STALL_NET", False)
    out = CB.run("train", 1, 4.0, faults=False, fobj=False, floor=(10.5, 12.5))
    assert out["front_keepouts_kept"] >= 1


# ------------------------------------------------------------------------------------------- the camera clock
def test_the_overhead_cameras_offset_is_learned_and_applied():
    """Simulator: the overhead camera's pictures stamped 0.55 s early (the e30 home run): e31 learns about 0.5 s."""
    import coord_bench as CB
    out = CB.run("train", 1, 6.0, faults=False, fobj=False, cam_lag=0.55)
    off = out["cam_offsets"].get("overhead")
    assert off is not None and 0.35 <= off <= 0.75
    assert all(abs(v) < 0.2 for k, v in out["cam_offsets"].items() if k != "overhead")


def test_no_offset_without_a_lag():
    import coord_bench as CB
    out = CB.run("train", 2, 5.0, faults=False, fobj=False, cam_lag=0.0)
    assert all(abs(v) < 0.2 for v in out["cam_offsets"].values())


# ------------------------------------------------------------------------------------------- the late-fix drift
def test_late_fix_uses_the_measured_drift_label():
    src = open(os.path.join(FLEET, "freeroam_core.py")).read()
    assert "(measured 10 Dec slope)" in src and "measured_ = LATE_DRIFT == \"measured\"" in src
    assert FC.STALE_PER_CM == pytest.approx(0.113) and FC.STALE_BASE_CM == pytest.approx(1.66)
