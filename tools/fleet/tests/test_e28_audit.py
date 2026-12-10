"""The independent audit of e28 (10 Dec): each fix with a test. Offline only (no robot, Pi or camera).

  A1  the steady-error values are saved on the robot BEFORE its follow run starts: the firmware refuses `corr save`
      while a run is going ("busy: send stop first"), and e28 sent them after (none was ever saved); what the robot
      uses is read back (freeroam.Runner.steady_start)
  A2  a value goes to the robot's flash only inside the firmware's corr save limits and when it differs from the value
      in force past its own error bar (steady_learn.Learner.commands)

Changelog: e28-audit-2026-12-10a first version.
"""
import math
import os
import re
import sys
import types

import numpy as np

FLEET = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, FLEET)

import steady_learn as SL       # noqa: E402


def _learner(gyro=1.075, gyro_sd=0.002, wheel=1.01, wheel_sd=0.002, n=50):
    L = SL.Learner("Left", "home")
    i_g, i_w = L.A.names.index("gyro_scale"), L.A.names.index("wheel_scale")
    L.A.x[i_g], L.A.x[i_w] = gyro, wheel
    L.A.P[i_g, i_g], L.A.P[i_w, i_w] = gyro_sd ** 2, wheel_sd ** 2
    L.A.n = n
    return L


# -- A2: what may be written to the robot's flash -------------------------------------------------------------------
def test_a2_nothing_learned_nothing_sent():
    assert SL.Learner("Left", "home").commands() == []


def test_a2_sure_and_different_is_sent():
    L = _learner()
    cmds = L.commands(in_force={"gyro_scale": 1.0, "wheel_scale": 1.0})
    assert "corr save gyro_scale 1.0750" in cmds and "corr save wheel_scale 1.0100" in cmds


def test_a2_already_in_use_is_not_rewritten():
    L = _learner()
    cmds, why = L.commands(in_force={"gyro_scale": 1.0752, "wheel_scale": 1.0098}, explain=True)
    assert cmds == []
    assert "error bar" in why["gyro_scale"] and "error bar" in why["wheel_scale"]


def test_a2_a_wide_estimate_is_not_written():
    """One noisy update leaves the estimate nearly as wide as its prior (gyro sd 0.08): not sure enough for flash."""
    L = _learner(gyro=1.05, gyro_sd=0.08, wheel=1.02, wheel_sd=0.05, n=1)
    cmds, why = L.commands(in_force={"gyro_scale": 1.0, "wheel_scale": 1.0}, explain=True)
    assert cmds == [] and set(why) == {"gyro_scale", "wheel_scale"}


def test_a2_outside_the_firmware_limits_is_never_sent():
    """e.g. a gyro_scale learned through an unseen slip: a misread, not the robot; the firmware would refuse it too."""
    for bad in (1.4, 0.7, float("nan")):
        L = _learner(gyro=bad)
        cmds, why = L.commands(in_force={"gyro_scale": 1.0, "wheel_scale": 1.0}, explain=True)
        assert not any("gyro_scale" in c for c in cmds)
        assert "limits" in why["gyro_scale"]


def test_a2_limits_match_the_firmware():
    """SAVE_LIMITS are the firmware's own (corr.h looksWrong: 0.8-1.25)."""
    src = open(os.path.join(os.path.dirname(os.path.dirname(FLEET)), "firmware", "home_lab", "corr.h")).read()
    m = re.search(r"v < ([0-9.]+)f \|\| v > ([0-9.]+)f", src)
    assert m, "corr.h looksWrong not found"
    lo, hi = float(m.group(1)), float(m.group(2))
    assert all(v == (lo, hi) for v in SL.SAVE_LIMITS.values())


# -- A1: sent while the robot is idle, read back ----------------------------------------------------------------------
class _FakeRobot:
    """The firmware's rule (home_lab.ino handleCommand -> corr::command): `corr save` is refused while a run goes."""

    def __init__(self):
        self.following = False
        self.vals = {"wheel_scale": 1.0, "gyro_scale": 1.0, "arc_k_scale": 1.0, "arc_d_scale": 1.0}
        self.pending = []

    def cmd(self, text):
        p = text.split()
        if p[0] == "run" and p[1] == "follow":
            self.following = True
        elif p[0] == "corr" and p[1] == "save":
            if self.following:
                return "M,busy: send stop first"
            v = float(p[3])
            if 0.8 <= v <= 1.25:
                self.vals[p[2]] = v
        elif p[0] == "get":
            self.pending.append("%s = %.4f" % (p[1], self.vals[p[1]]))
        return None


def _runner(tmp_path, following):
    os.environ["MIRLT_STEADY_LEARN"] = "learn"   # (e28c) the save path itself; the default is now log

    import freeroam as FR
    rb = _FakeRobot()
    rb.following = following
    L = _learner()
    SL.save(str(tmp_path), "home", {"Left": L})
    ctrl = types.SimpleNamespace(R={"Left": types.SimpleNamespace(mode="start", arc_scales=(1.0, 1.0), name="Left")},
                                 events=[])
    ctrl.event = lambda r, kind, words: ctrl.events.append((kind, words))
    run = types.SimpleNamespace(a=types.SimpleNamespace(dry=False, site="home", conf_dir=str(tmp_path)), ctrl=ctrl,
                                params_read={"Left": {"wheel_scale": 1.0, "gyro_scale": 1.0}}, sent=[])

    def send(n, text):
        run.sent.append(text)
        rb.cmd(text)

    def pump(s):
        for line in rb.pending:
            m = re.match(r"\s*([a-z_0-9]+) = (-?[0-9.]+)", line)
            run.params_read.setdefault("Left", {})[m.group(1)] = float(m.group(2))
        rb.pending = []
    run.send, run.pump = send, pump
    run.steady_folder = lambda: str(tmp_path)
    FR.Runner.steady_start(run, ["Left"])
    return run, rb, ctrl


def test_a1_saved_when_idle_and_read_back(tmp_path):
    run, rb, ctrl = _runner(tmp_path, following=False)
    assert rb.vals["gyro_scale"] == 1.075 and rb.vals["wheel_scale"] == 1.01
    assert run.params_read["Left"]["gyro_scale"] == 1.075          # the controller's in-force values follow
    assert any("gyro_scale 1.0000" in w.split("in use before:")[1] for k, w in ctrl.events if k == "calibration loaded")
    assert not any(k == "calibration" and "not taken" in w for k, w in ctrl.events)


def test_a1_refusal_is_seen_not_claimed(tmp_path):
    """N2: the failure e28 had (sent while following) is reproduced by the fake firmware and is now said."""
    run, rb, ctrl = _runner(tmp_path, following=True)
    assert rb.vals["gyro_scale"] == 1.0
    assert any(k == "calibration" and "gyro_scale not taken" in w for k, w in ctrl.events)


def test_a1_sent_before_the_follow_run_starts():
    """In the runner's start, steady_start comes before the first `run follow` (the firmware is idle then)."""
    src = open(os.path.join(FLEET, "freeroam.py")).read()
    i_steady = src.index("self.steady_start(live)")
    i_follow = src.index('self.send(n, "run follow")')
    assert i_steady < i_follow
    assert src.count("self.steady_start(") == 1


def test_e28c_default_log_never_sends(tmp_path):
    """(e28c, 10 Dec run) MIRLT_STEADY_LEARN=log (the default): learned and logged, nothing sent to a robot."""
    import safety_group as SG
    assert SG.DEFAULT["MIRLT_STEADY_LEARN"] == "log"
