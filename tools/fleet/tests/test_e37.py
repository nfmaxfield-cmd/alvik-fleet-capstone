"""e37 (fleet continuity: two and three robots' drives broken up every few seconds, 10-11 Dec): the stop metric and its
causes (e37_bench), the never-still pause as long as the pose needs (MIRLT_YIELD_NOW), the loop while a search is paused
(MIRLT_YIELD_LOOP), the late-fix crawl (MIRLT_LATE_CRAWL). Offline only: nothing here touches a robot, a Pi or a camera.

Changelog: e37-tests-2026-12-17a first version.
"""
import math
import os
import sys

import pytest

FLEET = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TOOLS = os.path.dirname(FLEET)
REPO = os.path.dirname(TOOLS)
if FLEET not in sys.path:
    sys.path.insert(0, FLEET)

import e37_bench as EB          # noqa: E402
import freeroam_core as FC      # noqa: E402
import proven_workspace as PW   # noqa: E402
import safety_group as SG       # noqa: E402

HOME = (0.0, 0.0, 122.0, 122.0)


@pytest.fixture(autouse=True)
def _conf(monkeypatch, tmp_path):
    monkeypatch.delenv("MIRLT_NTFY_TOPIC", raising=False)
    monkeypatch.setenv("MIRLT_CONF_DIR", str(tmp_path))


def ctl(names=("Left", "Right")):
    sent = []
    w = PW.ProvenWorkspace(HOME)
    w.see()
    c = FC.Controller(list(names), HOME, lambda n, t: sent.append((n, t)), lambda tb, r: None, pose_source="blend",
                      workspace=w)
    c.quiet_push = True
    return c, sent


def stand(c, name, x, y, th=0.0, t=100.0):
    r = c.R[name]
    c.t = t
    r.own, r.cam = (t, x, y, th, "x"), (t, x, y, th)
    r.cam_arr = t
    r.mode, r.move, r.lost = "idle", None, None
    return r


# -- 1. the metric: Nick's definitions --------------------------------------------------------------------------------
def rows(spec, hz=20.0):
    """spec: [(seconds, v_cms, w_dps)] -> RAW rows."""
    out, t = [], 0.0
    for dur, v, w in spec:
        for _ in range(int(round(dur * hz))):
            out.append((round(t, 3), v, w))
            t += 1.0 / hz
    return out


def test_a_stop_is_half_a_second_standing_and_shorter_dips_are_not():
    R = rows([(5, 8, 0), (0.4, 0, 0), (5, 8, 0), (0.6, 0, 0), (5, 8, 0)])
    stands, m = EB.stops_of(R)
    assert len(stands) == 1 and abs((stands[0][1] - stands[0][0]) - 0.6) < 0.11
    assert m["stops"] == 1 and 7.0 < m["median_drive_s"] < 8.5      # the median of 10.4 s and 5 s


def test_turning_on_the_spot_is_not_standing_and_slow_is():
    assert EB.stops_of(rows([(3, 8, 0), (2, 0.2, 30), (3, 8, 0)]))[1]["stops"] == 0      # a pivot: turn over 4 deg/s
    assert EB.stops_of(rows([(3, 8, 0), (2, 0.9, 3.9), (3, 8, 0)]))[1]["stops"] == 1     # under both limits


def test_moving_blips_under_0_3_s_are_merged_into_one_stop():
    R = rows([(3, 8, 0), (0.4, 0, 0), (0.2, 5, 0), (0.4, 0, 0), (3, 8, 0)])
    stands, m = EB.stops_of(R)
    assert len(stands) == 1 and stands[0][1] - stands[0][0] > 0.9


def test_a_gap_of_over_one_second_without_rows_is_a_stop():
    R = rows([(3, 8, 0)]) + [(t + 4.5, v, w) for t, v, w in rows([(3, 8, 0)])]
    assert EB.stops_of(R)[1]["stops"] == 1


def test_driving_share_counts_speed_of_1_cm_s_or_more():
    m = EB.stops_of(rows([(6, 8, 0), (2, 0, 0), (2, 0.5, 20)]))[1]
    assert 58.0 < m["driving_pct"] < 62.0


def test_causes_from_the_controllers_own_words():
    import collections
    C = collections.Counter
    assert EB.classify([("halt", "off plan: heading re-set")], [], [], C(), 100).startswith("off-plan")
    assert EB.classify([], ["no curve fits from a stand: stop-turn rung"], [], C({"robot": 40, "edge rule": 5}),
                       100).startswith("waits for another robot")
    assert EB.classify([], ["coast ran out (the next piece was late)", "no curve fits from a stand: stop-turn rung"], [],
                       C({"edge rule": 50, "robot": 2}), 100) == "no curve fits: edge rule"
    assert EB.classify([], ["late fixes: waits for the camera"], [], C(), 100).startswith("lost / camera")
    assert EB.classify([], ["train: holds its place on the loop (a robot ahead)"], [], C(), 100).startswith("waits for")
    assert EB.classify([], [], [], C(), 100).startswith("between pieces")
    assert EB.classify([], [], [], C(), 5).startswith("start-up")


# -- 2. MIRLT_YIELD_NOW: the never-still pause as long as the pose needs ------------------------------------------------
def test_switches_in_the_safety_group_and_documented():
    doc = open(os.path.join(REPO, "docs", "how-to", "safety-group.md")).read()
    for k in ("MIRLT_YIELD_NOW", "MIRLT_YIELD_LOOP", "MIRLT_LATE_CRAWL"):
        # (merge 17 Dec, Nick's OK) the late-fix crawl ships OFF until a real three-robot home run shows it helps
        assert SG.DEFAULT[k] == ("0" if k == "MIRLT_LATE_CRAWL" else "1") and SG.OLD[k] == "0"
        assert "`%s`" % k in doc


def test_no_pause_when_no_piece_fits_and_the_fresh_fix_agrees(monkeypatch):
    monkeypatch.setattr(FC, "YIELD_NOW", True)
    c, _ = ctl()
    r = stand(c, "Left", 60.0, 60.0)
    stand(c, "Right", 90.0, 60.0)
    r.still_since = c.t
    full = c.still_pause(r)
    assert full > 0.5
    assert c.yield_pause(r) == full                 # no search has failed from this stand: the old pause
    c.why_zero(r, "no curve fits from a stand: stop-turn rung")
    assert c.yield_pause(r) == 0.0                  # it yields at once
    monkeypatch.setattr(FC, "YIELD_NOW", False)
    assert c.yield_pause(r) == full                 # the old way behind the switch


def test_the_pause_stays_when_the_pose_is_in_doubt(monkeypatch):
    monkeypatch.setattr(FC, "YIELD_NOW", True)
    c, _ = ctl()
    r = stand(c, "Left", 60.0, 60.0)
    r.still_since = c.t
    c.why_zero(r, "train: holds its place on the loop (a robot ahead)")
    assert c.yield_pause(r) == 0.0
    full = c.still_pause(r)
    r.cam = (c.t, 60.0 + 3.0 * 2.45 * (c.trust["Left"].cam_sd or 1.0), 60.0, 0.0)     # the camera disagrees
    assert c.yield_pause(r) == full
    r.cam = (c.t, 60.0, 60.0, 0.0)
    r.hd_confirm = dict(t=c.t, why="test", tries=0, stage=None)                       # its heading in doubt
    assert c.yield_pause(r) == full
    r.hd_confirm = None
    r.lost = dict(t=c.t)                                                              # lost
    assert c.yield_pause(r) == full
    r.lost = None
    r.nofit_t = c.t - 5.0                                                             # an older stand's failure
    assert c.yield_pause(r) == full


# -- 3. MIRLT_LATE_CRAWL ---------------------------------------------------------------------------------------------
def late_case(c, room_edge):
    """Left driving toward the x = 0 side with room_edge cm between its half diagonal and the edge, fixes 1.5 s late."""
    r = stand(c, "Left", FC.HALF + room_edge, 60.0, 180.0)
    stand(c, "Right", 100.0, 100.0)
    r.mode, r.fw, r.silent = "move", "2026-12-12e33", False
    r.move = dict(kind="route", v=10.0, t_drive=c.t - 1.0, phase="drive", L=14.0, k=0.0, x=r.own[1] + 10.0, y=60.0,
                  h=180.0, end=(r.own[1] - 4.0, 60.0), h1=180.0, side=1, curve=True)
    c.fix_delay = lambda q: 1.5
    c.own_path = lambda q, a, b: 6.0
    c.blind_path_ok = lambda *a, **k: False
    sent = []
    c.control = lambda q, text, *a, **k: sent.append(text)
    c.late_fix_watch(r)
    return r, sent


def test_late_fixes_crawl_where_the_crawl_fits(monkeypatch):
    monkeypatch.setattr(FC, "LATE_FIX", True)
    monkeypatch.setattr(FC, "LATE_CRAWL", True)
    c, _ = ctl()
    r, sent = late_case(c, 6.0)        # 2 cm/s x 1.5 s + the base error fits 6 cm; a slow-down to 20 % does not
    assert sent and sent[-1].startswith("fspd 0.2"), sent
    assert r.scale > 0 and c.counts.get("late_crawls", 0) == 1


def test_late_fixes_stop_as_before_behind_the_switch_and_when_nothing_fits(monkeypatch):
    monkeypatch.setattr(FC, "LATE_FIX", True)
    monkeypatch.setattr(FC, "LATE_CRAWL", False)
    c, _ = ctl()
    r, sent = late_case(c, 6.0)
    assert sent and sent[-1] == "fspd 0.00", sent
    monkeypatch.setattr(FC, "LATE_CRAWL", True)
    c, _ = ctl()
    r, sent = late_case(c, 2.0)        # even the crawl does not fit 2 cm of room: it stops
    assert sent and sent[-1] == "fspd 0.00", sent


# -- 4. MIRLT_YIELD_LOOP ---------------------------------------------------------------------------------------------
def loop_case(c, left_s):
    r = stand(c, "Left", 60.0, 60.0, 0.0)
    stand(c, "Right", 100.0, 100.0)
    r.mode, r.curve, r.fw = "move", True, "2026-12-12e33"
    mv = c.send_piece(r, "route", None, 0.0, 14.0, 10.0, 1, 60.0, 60.0, 0.0, c.t)
    mv["phase"], mv["t_drive"] = "drive", c.t - (1.4 - left_s)
    r.move, r.queue = mv, []
    c.pick_curve = lambda *a, **k: FC.DEFER
    c.retraj_curve = lambda q: None
    c.pump = lambda q: None
    c.plan_next(r)
    return r


def test_a_paused_search_with_the_piece_running_out_circles(monkeypatch):
    monkeypatch.setattr(FC, "YIELD_LOOP", True)
    c, _ = ctl()
    r = loop_case(c, 0.2)
    assert [q["kind"] for q in r.queue] == ["loop"] and c.counts.get("yield_loops") == 1
    assert abs(abs(r.queue[0]["k"]) - 1.0 / FC.LOOP_R) < 1e-9


def test_a_paused_search_with_time_left_waits_and_the_switch_keeps_the_old_way(monkeypatch):
    monkeypatch.setattr(FC, "YIELD_LOOP", True)
    c, _ = ctl()
    assert loop_case(c, 1.2).queue == []            # over a pass and the latency left: the search goes on
    monkeypatch.setattr(FC, "YIELD_LOOP", False)
    c, _ = ctl()
    assert loop_case(c, 0.2).queue == []            # e29-e35: waits for the search


# -- 5. the bench runs, and the yields happen -------------------------------------------------------------------------
def test_bench_three_robots_three_minutes():
    import subprocess
    import json
    import tempfile
    out = os.path.join(tempfile.mkdtemp(), "o.json")
    subprocess.run([sys.executable, os.path.join(FLEET, "e37_bench.py"), "run", "--robots", "3", "--seed", "2",
                    "--minutes", "3", "--json", out], check=True, capture_output=True, timeout=600)
    o = json.load(open(out))
    assert set(o["robots"]) == {"Left", "Right", "Center"}
    assert all(0.0 <= v["driving_pct"] <= 100.0 for v in o["robots"].values())
    assert sum(o["causes"].values()) == sum(v["stops"] for v in o["robots"].values())
    assert o["bench"]["falls"] == 0


# -- 6. MIRLT_GIVE_WAY (tried, not kept: off by default, kept behind its switch) ----------------------------------------
def test_give_way_is_off_by_default_and_kept_behind_its_switch():
    assert SG.DEFAULT["MIRLT_GIVE_WAY"] == "0" and "1" in SG.CHOICES["MIRLT_GIVE_WAY"]


def test_give_way_arc_reserves_no_loop_disc_and_keeps_the_reflex_gap(monkeypatch):
    monkeypatch.setattr(FC, "GIVE_WAY", True)
    c, _ = ctl()
    r = stand(c, "Left", 60.0, 60.0, 0.0)
    o = stand(c, "Right", 60.0 + FC.REFLEX_CC + 6.0, 60.0, 180.0)      # just ahead: a straight arc would close the gap
    o.traj = FC.Traj.stand(c.t, o.own[1], o.own[2], m=1.0)
    g = c.give_way_gen(r, [60.0, 60.0, 180.0, c.t + 0.2], c.margin0(r))   # facing away from Right
    try:
        while True:
            next(g)
    except StopIteration as e:
        res = e.value
    assert res is not None and res[0] == "give way" and res[4] == FC.GIVE_V
    tr = res[6]
    assert tr.loop_c is None                                            # no loop disc reserved
    assert FC.clearance(tr, o.traj, now=c.t) >= FC.REFLEX_CC
    g = c.give_way_gen(r, [60.0, 60.0, 0.0, c.t + 0.2], c.margin0(r))     # facing Right: every arc closes the gap
    try:
        while True:
            next(g)
    except StopIteration as e:
        assert e.value is None
