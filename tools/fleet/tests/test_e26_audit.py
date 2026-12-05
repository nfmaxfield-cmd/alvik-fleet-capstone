"""The independent audit of e26 (docs/audits/e26-audit.md, 5 Dec 2026): each fix with a test. Offline only.

  A1  a robot on firmware older than 2026-12-04e25, or whose firmware is not known, is detected (fail safe: unknown is
      old), named at the start, in state.json and in every status, and with MIRLT_OLD_FW=e25b (default) e26's planning
      parts go back to e25b's way for the run; the fastest speed stays off for it.
  A2  the watchdog stretch follows the runner's own link state: a link process that failed or died hands the stretch
      back with the in-loop heartbeats (before: LINK_SEPARATE, read once at import, kept it off).
  A3  a link process that died is noticed by the runner's loop (heartbeats from the planner's pass again).

Changelog: e26-audit-2026-12-05a first version.
"""
import json
import os
import sys

import pytest

FLEET = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.dirname(os.path.dirname(FLEET))
sys.path.insert(0, FLEET)

import freeroam_core as FC       # noqa: E402
import safety_group as SG        # noqa: E402

BOARD = (0.0, 0.0, 122.0, 122.0)


def _ctrl(names=("A", "B")):
    out, logs = [], []
    c = FC.Controller(list(names), BOARD, lambda n, t: out.append((n, t)), lambda tb, row: logs.append((tb, row)))
    c.t = 1.0
    return c, out, logs


@pytest.mark.parametrize("fw", [None, "", "?", "unknown", "2026-11-05d", "2026-11-12e21", "2026-12-04e24", "e25"])
def test_old_or_unknown_firmware_is_old(fw):
    assert FC.fw_before_e25(fw)


@pytest.mark.parametrize("fw", ["2026-12-04e25", "2026-12-04e25b", "2026-12-05e26", "2027-01-02a"])
def test_new_firmware_is_not_old(fw):
    assert not FC.fw_before_e25(fw)


def test_old_fw_switch_in_the_safety_group_and_doc():
    assert SG.DEFAULT["MIRLT_OLD_FW"] == "refuse" and SG.OLD["MIRLT_OLD_FW"] == "flag"
    doc = open(os.path.join(REPO, "docs", "how-to", "safety-group.md")).read()
    assert "MIRLT_OLD_FW" in doc, "regenerate docs/how-to/safety-group.md"


def test_fallback_puts_e26_planning_back_to_e25b(monkeypatch):
    for k in FC.E26_PLAN_SWITCHES:
        monkeypatch.setattr(FC, k, True)
    changed = FC.old_fw_fallback()
    assert set(changed) == set(FC.E26_PLAN_SWITCHES)
    assert not any(getattr(FC, k) for k in FC.E26_PLAN_SWITCHES)
    assert FC.old_fw_fallback() == []          # a second call changes nothing


def test_fastest_speed_only_on_known_new_firmware(monkeypatch):
    monkeypatch.setattr(FC, "ROAM_FAST", True)
    c, _o, _l = _ctrl(("A",))
    r = c.R["A"]
    c.on_follow("A", 0.8, "idle", 61.0, 61.0, 0.0)
    c.on_follow("A", 1.0, "idle", 61.0, 61.0, 0.0)
    menu_v = 3.0
    for fw in (None, "2026-11-05d"):
        r.fw = fw
        v = c.speed_limit(r, 61.0, 61.0, 0.0, 0.0, 10.0, menu_v)
        assert v <= menu_v + 1e-9, fw            # old or unknown firmware: never over the menu's speed
    r.fw = "2026-12-04e25"
    assert c.speed_limit(r, 61.0, 61.0, 0.0, 0.0, 10.0, menu_v) > menu_v


def test_watchdog_stretch_comes_back_when_the_link_process_is_gone(monkeypatch):
    monkeypatch.setattr(FC, "LINK_SEPARATE", True)
    c, out, _l = _ctrl(("A",))
    for r in c.R.values():
        r.mode = "idle"
        r.fw = "2026-12-04e25"
    c.link_separate = True                          # the link process running: no stretch
    for _ in range(30):
        c.pass_watch(3.0)
    assert c.__dict__.get("wd_ms", FC.WD_MS) == FC.WD_MS
    c.link_separate = False                         # the runner's link process died or never started
    c.wd_t = -1e9
    for _ in range(30):
        c.pass_watch(3.0)
    assert c.__dict__.get("wd_ms", FC.WD_MS) > FC.WD_MS
    assert any("follow_wd_ms" in t for _n, t in out)


def test_runner_watches_the_link_process_and_flags_old_firmware():
    src = open(os.path.join(FLEET, "freeroam.py")).read()
    assert "self.linkp.p.is_alive()" in src
    assert "self.linkp, c.link_separate = None, False" in src
    assert "self.old_fw_check(live)" in src


def test_status_names_old_firmware(tmp_path, capsys):
    import freeroam as FR
    st = dict(t0=0.0, now=120.0, ended=None,
              robots={"Left": dict(mode="move", battery=80, moves=5, fw="2026-11-05d")},
              old_fw=["Left is on firmware 2026-11-05d, older than 2026-12-04e25"], e26_planning_fallback=True,
              counts={})
    (tmp_path / "state.json").write_text(json.dumps(st))
    FR.status(str(tmp_path))
    o = capsys.readouterr().out
    assert "!! OLD FIRMWARE: Left" in o and "e25b's way" in o


def test_link_process_ends_when_the_planner_is_gone_and_ignores_ctrl_c():
    import multiprocessing as mp
    import signal
    import threading
    import link_process as LP
    on, alive, q = mp.Value("b", 1), mp.Value("d", 0.0), mp.Queue()
    old = signal.getsignal(signal.SIGINT)
    try:
        th = threading.Thread(target=LP._serve, args=({}, alive, on, q, -12345), daemon=True)
        th.start()                                     # (a thread: signal.signal is refused there, which is handled)
        th.join(timeout=3.0)
        assert not th.is_alive()                       # its "planner" (pid -12345) is not its parent: it ended
    finally:
        signal.signal(signal.SIGINT, old)
    src = open(os.path.join(FLEET, "link_process.py")).read()
    assert "signal.SIG_IGN" in src and "os.getpid()), daemon=True" in src


def test_status_says_where_heartbeats_come_from(tmp_path, capsys):
    import freeroam as FR
    st = dict(t0=0.0, now=60.0, ended=None, robots={"Left": dict(mode="move", battery=80, moves=5,
                                                                  fw="2026-12-04e25")},
              heartbeats="link process", counts={})
    (tmp_path / "state.json").write_text(json.dumps(st))
    FR.status(str(tmp_path))
    o = capsys.readouterr().out
    assert "heartbeats from the link process" in o and "OLD FIRMWARE" not in o


def test_frames_snapshot_does_not_block_the_planner(tmp_path):
    import time as _t
    import frames_proc as FP
    fp = FP.FramesProxy(str(tmp_path), [("overhead", "http://127.0.0.1:9/none", 1.0)], cores="")
    try:
        t0 = _t.time()
        paths = fp.snapshot(str(tmp_path / "pictures"), "x")
        assert _t.time() - t0 < 0.2
        assert paths == [str(tmp_path / "pictures" / "x_overhead.jpg")]
    finally:
        fp.close()


def test_old_firmware_refuses_to_start_by_default(monkeypatch):
    """(e26b, Nick 5 Dec) MIRLT_OLD_FW=refuse: a robot on old or unknown firmware stops the start before anything
    moves; e25b and flag still carry on."""
    import pytest
    import freeroam as FR
    assert SG.DEFAULT["MIRLT_OLD_FW"] == "refuse"

    class _C:
        def __init__(self):
            class _R:
                mode = "idle"
            self.R = {"Left": _R()}

        def event(self, *a):
            pass

    class _Me:
        fw = {"Left": "2026-11-05d"}
        ctrl = _C()
        old_fw_words = FR.Runner.old_fw_words if hasattr(FR, "Runner") else None

    me = _Me()
    if me.old_fw_words is None:
        pytest.skip("runner class not found under the expected name")
    monkeypatch.setattr(FC, "OLD_FW_MODE", "refuse")
    with pytest.raises(SystemExit) as e:
        FR.Runner.old_fw_check(me, ["Left"])
    assert "NOT STARTED" in str(e.value) and "Nothing moved" in str(e.value)
    me.fw = {"Left": "2026-12-04e25"}
    assert FR.Runner.old_fw_check(me, ["Left"]) == []
