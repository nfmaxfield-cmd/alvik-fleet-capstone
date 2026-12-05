"""e27 (one edge margin at every site, 5 Dec 2026): each new part with a test, offline. Nothing here touches a robot, a Pi
or a camera (the launcher test uses a stand-in `tmux` on PATH).

  M1-M6  the fall-risk margin (fall_margin.py): its numbers, its risk, the old way one value away, the alias, the site's
         edge data and MIRLT_SITE_MARGIN
  C1-C4  free roam's controller uses it (need_cm, the stop's share, the speed limit) and least-visited (MIRLT_ROAM_AIM)
  S1-S3  sites: the edge block, its per-Pi keys; free roam reads the site in use (MIRLT_ROAM_SITE)
  P1-P3  the Pi, 5 Dec: a finished free roam's window does not block ws-reset (MIRLT_FINISHED_SESSION); the link and
         frames processes leave no leaked semaphores

Changelog: e27-2026-12-05a first version.
"""
import json
import math
import os
import stat
import subprocess
import sys
import textwrap
import time

import pytest

FLEET = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.dirname(os.path.dirname(FLEET))
sys.path.insert(0, FLEET)

import fall_margin as FMG          # noqa: E402
import freeroam_core as FC         # noqa: E402
import safety_group as SG          # noqa: E402
import safety_rules as SR          # noqa: E402

BOARD = (0.0, 0.0, 122.0, 122.0)
E27 = ("MIRLT_FALL_RISK", "MIRLT_SCHOOL_FALL_RISK", "MIRLT_SITE_MARGIN", "MIRLT_ROAM_AIM", "MIRLT_ROAM_SITE",
       "MIRLT_FINISHED_SESSION")


@pytest.fixture(autouse=True)
def _clean_env(monkeypatch):
    for k in E27:
        monkeypatch.delenv(k, raising=False)
    SG._FILE = {}
    yield
    SG._FILE = None


def _ctrl(names=("A", "B")):
    c = FC.Controller(list(names), BOARD, lambda n, t: None, lambda tb, row: None)
    c.t = 1.0
    return c


# ---------------------------------------------------------------------------------------------------- the margin
def test_m0_switches_in_the_group_and_its_page():
    doc = open(os.path.join(REPO, "docs", "how-to", "safety-group.md")).read()
    for k in E27:
        assert k in SG.DEFAULT and SG.OLD[k] != SG.DEFAULT[k], k
        assert k in doc, "regenerate docs/how-to/safety-group.md (%s missing)" % k
    assert SG.DEFAULT["MIRLT_FALL_RISK"] == "0.001"


def test_m1_camera_mixture_is_the_tracking_audits():
    import tracker_service as TS
    assert FMG.CAM_MIX == TS.CAM_MIX


def test_m2_margin_numbers_and_their_risk():
    # roof tags (no edge bias), 1 in 1,000, 10 cm/s: 6.72 + Q(C + T + S) (the report's table)
    m = FMG.margin_cm(0.001, 10.0, "tags", True)
    assert 12.0 < m < 13.5
    # the margin's own risk is the one asked for (both quantiles exact for the model)
    for v in (5.0, 10.0, 13.0):
        for p in (0.01, 0.001, 0.0001):
            room = FMG.margin_cm(p, v, "tags", True) - FMG.HALF
            assert abs(FMG.risk_of(room, v, True) / p - 1.0) < 0.05, (v, p)
            room_ = FMG.margin_cm(p, v, "tags", False) - FMG.HALF
            assert abs(FMG.risk_of(room_, v, False) / p - 1.0) < 0.01
    # a smaller accepted risk is a larger margin; the lights' edge bias adds its measured 5 cm
    assert FMG.margin_cm(0.0001, 10.0, "tags") > FMG.margin_cm(0.001, 10.0, "tags") > FMG.margin_cm(0.01, 10.0, "tags")
    assert abs(FMG.margin_cm(0.001, 10.0, "lights") - FMG.margin_cm(0.001, 10.0, "tags") - 5.0) < 1e-9
    # the live doubt beyond the camera's 1 cm is added on top
    assert abs(FMG.need_cm(4.0, 10.0, "tags", True, None, 0.001) - FMG.margin_cm(0.001, 10.0, "tags", True, 3.0)) < 1e-9


def test_m3_hand_is_the_e08_rule():
    assert FMG.need_cm(2.5, 10.0, "lights", True, None, None) == SR.clearance_cm(2.5, 10.0, "lights", True, None)


def test_m4_risk_switch_numbers_alias_and_hand(monkeypatch):
    assert FMG.base_risk() == 0.001
    monkeypatch.setenv("MIRLT_FALL_RISK", "0.0001")
    assert FMG.base_risk() == 0.0001
    monkeypatch.setenv("MIRLT_FALL_RISK", "2")                  # out of range: refused, the default used
    assert FMG.base_risk() == 0.001 and "MIRLT_FALL_RISK" in SG.refused()
    monkeypatch.delenv("MIRLT_FALL_RISK")
    monkeypatch.setenv("MIRLT_SCHOOL_FALL_RISK", "0.01")         # the e26 name still works on its own
    assert FMG.base_risk() == 0.01
    monkeypatch.setenv("MIRLT_FALL_RISK", "0.002")               # the new name wins when both are set
    assert FMG.base_risk() == 0.002
    monkeypatch.setenv("MIRLT_FALL_RISK", "hand")
    assert FMG.base_risk() is None


def test_m5_site_edge_data_scales_the_risk(monkeypatch):
    e = FMG.site_edge({"edge": {"kind": "step", "risk_scale": 10.0}})
    assert e["kind"] == "step" and FMG.risk_for(e) == pytest.approx(0.01)
    monkeypatch.setenv("MIRLT_SITE_MARGIN", "0")                 # the site data ignored: the base risk everywhere
    assert FMG.risk_for(e) == pytest.approx(0.001)
    # no edge data: a drop at the base risk (fail safe)
    monkeypatch.delenv("MIRLT_SITE_MARGIN")
    assert FMG.site_edge(None)["kind"] == "drop" and FMG.risk_for(FMG.site_edge({})) == pytest.approx(0.001)


def test_m6_both_site_files_say_their_edge():
    import sites as SI
    for n, kind in (("home", "step"), ("school-conference", "drop")):
        d = json.load(open(os.path.join(FLEET, "sites", n + ".json")))
        assert d["edge"]["kind"] == kind and d["edge"]["risk_scale"] == 1.0 and d["edge"]["confirmed"] is False
        assert not SI._type_problems(d)


# ---------------------------------------------------------------------------------------------------- free roam
def test_c1_controller_need_is_the_fall_margin():
    c = _ctrl()
    r = c.R["A"]
    assert c.fall_risk == pytest.approx(0.001)
    assert c.need_cm(r, 10.0, True, 1.0) == pytest.approx(FMG.margin_cm(0.001, 10.0, "lights", True))
    assert c.need_cm(r, None, False, 3.0) == pytest.approx(FMG.need_cm(3.0, None, "lights", False, None, 0.001))
    assert c.stop_extend_cm(r, 10.0) == pytest.approx(FMG.stop_share_cm(10.0, 0.001))
    c.set_site_edge({"kind": "step", "risk_scale": 10.0})
    assert c.fall_risk == pytest.approx(0.01) and c.need_cm(r, 10.0, True, 1.0) < FMG.margin_cm(0.001, 10.0, "lights")


def test_c2_controller_hand_is_the_old_rule(monkeypatch):
    monkeypatch.setenv("MIRLT_FALL_RISK", "hand")
    c = _ctrl()
    r = c.R["A"]
    assert c.fall_risk is None
    assert c.need_cm(r, 10.0, True, 2.0) == SR.clearance_cm(2.0, 10.0, "lights", True, None)
    assert c.stop_extend_cm(r, 10.0) == SR.stop_cm(10.0)


def test_c2b_doubt_in_quadrature_and_the_old_firmware_fallback(monkeypatch):
    # a robot the camera sees now: the risk quantile; a doubtful one: its doubt and the quantile in quadrature (about
    # e08's margin when the doubt dominates)
    q = FMG.q_ct(0.001)
    assert FMG.margin_cm(0.001, None, "tags", False, 10.0) == pytest.approx(FMG.HALF + math.hypot(q, 10.0))
    assert FMG.margin_cm(0.001, None, "tags", False, 10.0) < FMG.HALF + q + 10.0
    # never less than e08's for the same robot (the floor): a very doubtful robot keeps at least e08's line sum
    for unc in (1.0, 3.0, 10.0, 30.0):
        for v, st in ((None, False), (10.0, True)):
            assert FMG.need_cm(unc, v, "lights", st, None, 0.001) >= SR.clearance_cm(unc, v, "lights", st, None) - 1e-9
    assert FMG.need_cm(30.0, 10.0, "lights", True, None, 0.001) == SR.clearance_cm(30.0, 10.0, "lights", True, None)
    assert FMG.need_cm(1.0, 10.0, "lights", True, None, 0.001) > SR.clearance_cm(1.0, 10.0, "lights", True, None)
    c = _ctrl()
    r = c.R["A"]
    monkeypatch.setattr(FC, "FALL_MARGIN", False)                # MIRLT_OLD_FW=e25b's fallback: e08's rule
    assert c.risk_now() is None and c.need_cm(r, 10.0, True, 2.0) == SR.clearance_cm(2.0, 10.0, "lights", True, None)
    assert "FALL_MARGIN" in FC.E26_PLAN_SWITCHES


def test_c3_speed_limit_keeps_the_fall_margin():
    c = _ctrl()
    r = c.R["A"]
    c.unc = lambda r_: FC.PLAN_M0                               # a robot seen now: no doubt beyond the camera's base
    # a straight piece along y = 20 (its nearest point 20 cm from the bottom edge): the speed's margin fits there
    v = c.speed_limit(r, 30.0, 20.0, 0.0, 0.0, 20.0, 12.0)
    assert FMG.margin_cm(c.fall_risk, v, c.tracking, True) <= 20.0 + 1e-9
    # 17 cm from the edge with lights: no speed's margin fits (17.1 cm at the slowest): the firmware's floor
    assert c.speed_limit(r, 30.0, 16.5, 0.0, 0.0, 20.0, 12.0) == FC.CREEP_V_MIN


def test_c4_least_visited_picks_the_least_visited_end(monkeypatch):
    monkeypatch.setattr(FC, "ROAM_AIM", "least-visited")
    c = _ctrl(("A",))
    r = c.R["A"]
    r.cam, r.own = (1.0, 61.0, 61.0, 0.0), (1.0, 61.0, 61.0, 0.0, "idle", None)
    c.rng.random = lambda: 0.99                                 # never the free share
    first = []
    orig = c.curve_ok

    def ok(r_, tr, **kw):
        res = orig(r_, tr, **kw)
        if res:
            first.append((float(tr.x[-1]), float(tr.y[-1])))
        return res
    c.curve_ok = ok
    # every square the first fitting piece could end on is "visited" a lot, except none: then load the first one's
    kind = c.pick_curve(r, 61.0, 61.0, 0.0, 1.0)
    assert kind is not None and c.counts.get("aim_least_visited") == 1
    ends = list(first)
    assert len(ends) >= 2
    # make the first fitting end the most visited: the pick moves to another fitting piece
    c.aim_visits[(int(ends[0][0] // FC.AIM_CELL_CM), int(ends[0][1] // FC.AIM_CELL_CM))] = 99
    c.cmenu.n = {k: 0 for k in c.cmenu.n}
    c.cmenu.rng.seed(5)
    first.clear()
    res = c.pick_curve(r, 61.0, 61.0, 0.0, 1.0)
    ex, ey = float(res[6].x[-1]), float(res[6].y[-1])
    assert c.aim_count(ex, ey) <= min(c.aim_count(x, y) for x, y in first)


def test_c4b_menu_aim_is_unchanged():
    c = _ctrl(("A",))
    r = c.R["A"]
    r.cam, r.own = (1.0, 61.0, 61.0, 0.0), (1.0, 61.0, 61.0, 0.0, "idle", None)
    assert FC.ROAM_AIM == "menu"
    c.pick_curve(r, 61.0, 61.0, 0.0, 1.0)
    assert "aim_least_visited" not in c.counts


# ---------------------------------------------------------------------------------------------------- sites
def test_s1_edge_block_is_checked():
    import sites as SI
    assert any("edge.kind" in p for p in SI._type_problems({"edge": {"kind": "cliff"}}))
    assert any("edge.risk_scale" in p for p in SI._type_problems({"edge": {"risk_scale": "ten"}}))
    assert not SI._type_problems({"edge": {"kind": "step", "drop_cm": None, "risk_scale": 3}})


def test_s2_edge_values_per_pi(tmp_path, monkeypatch):
    import sites as SI
    monkeypatch.setenv("MIRLT_CONF_DIR", str(tmp_path))
    site = {"conf_dir": str(tmp_path)}
    SI.set_local(site, "edge.drop_cm", "74.5")
    SI.set_local(site, "edge.risk_scale", "10")
    d = SI.apply_local({"conf_dir": str(tmp_path), "edge": {"kind": "drop", "drop_cm": None, "risk_scale": 1.0}})
    assert d["edge"]["drop_cm"] == 74.5 and d["edge"]["risk_scale"] == 10.0 and d["edge"]["kind"] == "drop"


def test_s3_free_roam_reads_the_site_in_use(monkeypatch):
    import argparse
    import freeroam as FR
    a = argparse.Namespace(site=None)
    monkeypatch.setenv("MIRLT_SITE", "school-conference")
    assert FR.roam_site_name(a) == "school-conference"
    assert FR.roam_site_edge("school-conference")["kind"] == "drop"
    monkeypatch.setenv("MIRLT_ROAM_SITE", "home")
    assert FR.roam_site_name(a) == "home"
    assert FR.roam_site_name(argparse.Namespace(site="school-conference")) == "school-conference"
    assert FR.roam_site_edge("no-such-site") == {}
    # the edge guard's mode comes from the run's own site (school 2: the seam tape trips the line sensors; home 3)
    monkeypatch.delenv("MIRLT_ROAM_SITE")
    monkeypatch.setenv("MIRLT_SITE", "home")
    assert FR.site_safe_edge(argparse.Namespace(safe_edge=None, site="school-conference")) == 2
    assert FR.site_safe_edge(argparse.Namespace(safe_edge=None, site="home")) == 3


# ---------------------------------------------------------------------------------------------------- the Pi, 5 Dec
def _fake_tmux(tmp_path, pane_pid):
    """A stand-in `tmux` on PATH: one session 'freeroam' open until kill-session; its pane's process is pane_pid."""
    b = tmp_path / "bin"
    b.mkdir()
    state = tmp_path / "open"
    state.write_text("freeroam")
    log = tmp_path / "tmux.log"
    (b / "tmux").write_text(textwrap.dedent("""\
        #!/bin/bash
        echo "$@" >> %s
        case "$1" in
          has-session) [ "$3" = freeroam ] && [ -f %s ] && exit 0; exit 1 ;;
          list-panes) [ -f %s ] && echo %d; exit 0 ;;
          kill-session) rm -f %s; exit 0 ;;
        esac
        exit 0
        """ % (log, state, state, pane_pid, state)))
    (b / "tmux").chmod((b / "tmux").stat().st_mode | stat.S_IEXEC)
    return str(b), state, log


def _ws_reset(tmp_path, binp, extra_env=None):
    env = dict(os.environ, PATH=binp + os.pathsep + os.environ["PATH"], MIRLT_CONF_DIR=str(tmp_path / "conf"),
               HOME=str(tmp_path))
    env.update(extra_env or {})
    return subprocess.run(["bash", os.path.join(REPO, "run-fleet-pi.sh"), "ws-reset", "home"], cwd=REPO, env=env,
                          capture_output=True, text=True, timeout=120)


def test_p1_a_finished_run_waiting_for_enter_does_not_block_ws_reset(tmp_path):
    # the pane's process has nothing running under it (as bash waiting at `read` for "Press Enter")
    idle = subprocess.Popen(["sleep", "60"])
    try:
        binp, state, log = _fake_tmux(tmp_path, idle.pid)
        r = _ws_reset(tmp_path, binp)
        assert "A run is going" not in r.stdout, r.stdout
        assert "The previous run had ended; its window is closed (tmux session freeroam)." in r.stdout
        assert "kill-session -t freeroam" in log.read_text() and not state.exists()
    finally:
        idle.kill()


def test_p2_a_live_run_still_refuses_and_blocks_is_the_old_way(tmp_path):
    live = subprocess.Popen(["bash", "-c", "sleep 60; true"])          # a process with a child: a run going
    try:
        time.sleep(0.3)
        binp, state, log = _fake_tmux(tmp_path, live.pid)
        r = _ws_reset(tmp_path, binp)
        assert "A run is going in tmux session freeroam" in r.stdout and state.exists()
    finally:
        live.kill()
    idle = subprocess.Popen(["sleep", "60"])
    try:
        (tmp_path / "bin").rename(tmp_path / "bin_old")
        binp, state, log = _fake_tmux(tmp_path, idle.pid)
        r = _ws_reset(tmp_path, binp, {"MIRLT_FINISHED_SESSION": "blocks"})
        assert "A run is going in tmux session freeroam" in r.stdout and state.exists()
    finally:
        idle.kill()


LEAK = textwrap.dedent("""\
    import os, sys, tempfile, time
    sys.path.insert(0, %r)
    import orderly_exit as OX
    def main():
        if sys.argv[1] == "link":
            import link_process as LP
            lp = LP.LinkProcess({"A": "127.0.0.1"})
            time.sleep(0.5); lp.alive(); lp.ips({"A": "127.0.0.1"})
            lp.stop_beats(); lp.close(); lp.close()
        else:
            import frames_proc as FPx
            d = tempfile.mkdtemp()
            fp = FPx.FramesProxy(d, [], frames_dir=os.path.join(d, "frames"), cores="")
            fp.event("x", "y"); fp.words(); fp.close(); fp.close(); fp.event("after", "close")
        OX.finish(0)       # the free roam's own ending (os._exit when a thread is left: no interpreter clean-up)
    if __name__ == "__main__":
        main()
    """)


@pytest.mark.parametrize("what", ["link", "frames"])
def test_p3_no_leaked_semaphores_at_the_end(tmp_path, what):
    f = tmp_path / "leak.py"
    f.write_text(LEAK % FLEET)
    r = subprocess.run([sys.executable, str(f), what], capture_output=True, text=True, timeout=90)
    assert r.returncode == 0, r.stderr[-500:]
    assert "leaked semaphore" not in r.stderr, r.stderr[-500:]
