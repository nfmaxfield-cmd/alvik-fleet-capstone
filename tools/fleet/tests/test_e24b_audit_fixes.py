"""e24b (4 Dec 2026): the fixes for the independent audit of e24 and for the 30 Nov school runs (N9 to N12).
Each test fails on e24 (453e81c). Offline only.

Changelog
  2026-12-04e24b  first version.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))
for p_ in (HERE, os.path.dirname(HERE)):
    if p_ not in sys.path:
        sys.path.insert(0, p_)

import test_e24_school_usability as T   # noqa: E402  (its ledger helpers)

RP = T.RP
SG = RP.SG


# ============================================================ audit finding 2 (D3 / D4, the plain case)
def test_a_stop_not_at_the_point_with_no_new_plan_afterwards_gets_its_line_and_one_retry():
    """23 Nov run 16 (P26 stood 19.1 cm off), 30 Nov P26 and P04: the stop was refused, nothing re-planned, and the
    point stayed "listed" in the visit order: no line, no retry, and the end said "the run was stopped"."""
    assert RP.POINT_LISTED_UNDONE and SG.DEFAULT["MIRLT_POINT_LISTED"] == "undone" and SG.OLD["MIRLT_POINT_LISTED"] == "order"
    c = T._ledger_coord({"Alpha": ["P01", "P13", "P02"], "Bravo": ["P21"]})
    # Alpha is standing in its stop at P01: P01 is still listed (its stop is not done), so are P13 and P02
    T._done(c, "Alpha", "point P01")
    assert RP.Coordinator.listed_labels(c, "Alpha") == {"point P01", "point P13", "point P02"}
    # Alpha drives on; its stop at P13 is made 19.1 cm off (not counted); NO new plan follows
    T._done(c, "Alpha", "at point P13", credit=["P01"])
    c.not_reached = [{"robot": "Alpha", "point": "point P13", "miss_cm": 19.1, "reach_tol_cm": 6.2, "t_run": 40.0}]
    assert RP.Coordinator.listed_labels(c, "Alpha") == {"point P02"}
    T._watch(c)
    drop = [k for ev, k in c.logged if ev == "point_dropped"]
    assert len(drop) == 1 and drop[0]["point"] == "point P13" and "19.1 cm" in drop[0]["why"]
    assert any("P13" in w and "tried once more" in w for w in c.said)
    assert RP.Coordinator.ledger_pending(c) is True
    assert not [1 for ev, _ in c.logged if ev == "points_retried"]          # Alpha still has P02
    T._done(c, "Alpha", "at point P02", credit=["P02"])
    T._done(c, "Bravo", credit=["P21"])
    T._watch(c)
    assert [k["points"] for ev, k in c.logged if ev == "points_retried"] == [["point P13"]]
    assert "point P13" in RP.Coordinator.listed_labels(c, "Alpha") and c.pending_replan is not None
    # the retry is refused too: said as missed with its own reason, never "the run was stopped"
    c.pending_replan = None
    e = c.plan["robots"]["Alpha"]
    e["pending"] = None
    assert [v["label"] for v in e["visit_order"]][6:8] == ["point P13", "at point P13"]      # put back before home
    e["steps"] += [{"type": "drive", "label": "point P13", "task": 6, "from": [0, 0, 0], "to": [0, 0, 0]},
                   {"type": "wait", "label": "at point P13", "task": 7, "phase": "dwell"}]
    c.bots["Alpha"].stat += [dict(status="done", t_sent=0.0, text="", info="", sends=1) for _ in range(2)]
    c.not_reached.append({"robot": "Alpha", "point": "point P13", "miss_cm": 12.0, "reach_tol_cm": 6.2, "t_run": 90.0})
    T._watch(c)
    assert len([1 for ev, _ in c.logged if ev == "points_retried"]) == 1
    assert RP.Coordinator.ledger_pending(c) is False
    vr = RP.Coordinator.ledger_summary(c, "done")
    assert vr["headline"] == "Ended: 3 of 4 points reached"
    miss = vr["robots"]["Alpha"]["missed"]
    assert [q["point"] for q in miss] == ["P13"] and miss[0]["tried_again"] and "12.0 cm" in miss[0]["why"]
    assert miss[0]["kind"] == "not_reached" and "stopped before" not in miss[0]["next"]


def test_the_old_way_of_listing_stays_behind_its_switch(monkeypatch):
    monkeypatch.setattr(RP, "POINT_LISTED_UNDONE", False)
    c = T._ledger_coord({"Alpha": ["P01", "P13"], "Bravo": ["P21"]})
    T._done(c, "Alpha", credit=["P01"])
    assert RP.Coordinator.listed_labels(c, "Alpha") == {"point P01", "point P13"}


# ============================================================ N9 (30 Nov): the rejoin stall rule follows the step
def _stall_coord(step, started_ago, moving_cm_s=0.0, cam=True, cam_moving=None):
    """Alpha rejoined 40 s ago (its re-plan done 25 s ago) and has ONE step in progress, started `started_ago` s ago."""
    c = RP.Coordinator.__new__(RP.Coordinator)
    c.logged, c.said, c.retired = [], [], []
    c.log = lambda ev, **k: c.logged.append((ev, k))
    c.say = c.said.append
    c.retire = lambda b, why, kind=None: c.retired.append((b.name, why))
    c.retry_later = lambda b, why: None
    t = RP.now()
    c.t_run = t - 400.0
    c.planning, c.pending_replan, c.paused = None, None, False
    c.rejoined, c.rejoined_t = "Alpha", t - max(40.0, started_ago + 15.0)
    b = RP.Bot("Alpha")
    b.out = None
    b.stat = [dict(status="started", t_sent=t - started_ago - 0.1, t_started=t - started_ago, text="", info="", sends=1)]
    c.plan = {"robots": {"Alpha": {"steps": [step]}}}
    c.steps = lambda n: c.plan["robots"][n]["steps"]
    to = step.get("to") or [0.0, 0.0, 0.0]
    cm = moving_cm_s if cam_moving is None else cam_moving
    # history: it comes toward its target along x at the given speed, a row every 0.2 s
    b.pose_hist = [(t - 4.0 + 0.2 * k, to[0] - 100.0 + moving_cm_s * 0.2 * k, to[1], 0.0, 0) for k in range(21)]
    b.cam_hist = [(t - 4.3 + 0.2 * k, t - 4.0 + 0.2 * k, to[0] - 100.0 + cm * 0.2 * k, to[1], "both", 0.0)
                  for k in range(21)] if cam else []
    c.bots, c.names = {"Alpha": b}, ["Alpha"]
    return c, t


_LEG = {"type": "drive", "from": [20.0, 80.0, 0.0], "to": [296.0, 80.0, 0.0], "t_start": 100.0, "t_end": 127.9,
        "speed": 10.0}                                  # 276 cm at 10 cm/s: the longest 30 Nov leg that was held


def test_a_rejoined_robot_driving_a_long_leg_is_not_held_again_for_no_step_finished():
    """30 Nov runs 3 and 4: 8 holds fired on legs of 164 to 276 cm (16 to 28 s of driving) because no step had
    finished for 20 s."""
    assert RP.REJOIN_STALL_STEP and SG.DEFAULT["MIRLT_REJOIN_STALL"] == "step" and SG.OLD["MIRLT_REJOIN_STALL"] == "fixed"
    c, t = _stall_coord(_LEG, started_ago=24.0, moving_cm_s=9.0)
    RP.Coordinator.rejoin_stall(c, t)
    assert not c.retired and c.rejoined == "Alpha"
    allowed, planned = RP.Coordinator.step_allowed_s(c, _LEG)
    assert planned == 27.9 and allowed == round(27.9 * RP.Coordinator.STEP_TIME_RATIO + RP.Coordinator.STEP_TIME_OVER_S, 2)


def test_a_rejoined_robot_in_a_thirty_second_stop_is_not_held_again():
    """30 Nov run 5: seven 30 s stops were cut at 20 s."""
    stop = {"type": "wait", "phase": "pause", "from": [50.0, 50.0, 0.0], "to": [50.0, 50.0, 0.0], "t_start": 10.0,
            "t_end": 40.0, "label": "at point P05"}
    c, t = _stall_coord(stop, started_ago=29.0)
    RP.Coordinator.rejoin_stall(c, t)
    assert not c.retired


def test_past_its_time_but_seen_moving_toward_its_target_is_never_stuck_and_standing_past_its_time_is():
    over = RP.Coordinator.STEP_TIME_RATIO * 27.9 + RP.Coordinator.STEP_TIME_OVER_S + 5.0
    # past its allowed time, the camera sees it coming closer: not stuck, said once in the log
    c, t = _stall_coord(_LEG, started_ago=over, moving_cm_s=4.0)
    RP.Coordinator.rejoin_stall(c, t)
    RP.Coordinator.rejoin_stall(c, t)
    assert not c.retired
    mv = [k for ev, k in c.logged if ev == "rejoin_stall_moving"]
    assert len(mv) == 1 and mv[0]["by"] == "camera" and mv[0]["gain"] >= 1.0
    # no camera pictures: its own wheels count
    c, t = _stall_coord(_LEG, started_ago=over, moving_cm_s=4.0, cam=False)
    RP.Coordinator.rejoin_stall(c, t)
    assert not c.retired and [k["by"] for ev, k in c.logged if ev == "rejoin_stall_moving"] == ["own pose"]
    # wheels turning but the camera sees it standing (stuck against something): the camera wins: held
    c, t = _stall_coord(_LEG, started_ago=over, moving_cm_s=4.0, cam_moving=0.0)
    RP.Coordinator.rejoin_stall(c, t)
    assert c.retired and "nothing moved on" in c.retired[0][1]
    und = [k for ev, k in c.logged if ev == "rejoin_undone"]
    assert und[0]["rule"] == "step" and "not seen moving" in und[0]["overdue"][0]
    # past its time and standing: held, as the old rule meant
    c, t = _stall_coord(_LEG, started_ago=over, moving_cm_s=0.0)
    RP.Coordinator.rejoin_stall(c, t)
    assert c.retired


def test_nobody_with_a_step_in_progress_is_stuck_after_the_measured_start_wait_and_a_plan_in_the_making_restarts_it():
    c, t = _stall_coord(_LEG, started_ago=5.0)
    c.bots["Alpha"].stat[0]["status"] = "acked"                 # sent, never started (the dry run's deadlock)
    c.rejoined_t = t - RP.Coordinator.STEP_START_WAIT_S + 1.0
    RP.Coordinator.rejoin_stall(c, t)
    assert not c.retired
    c.rejoined_t = t - RP.Coordinator.STEP_START_WAIT_S - 1.0
    c.planning = object()                                        # a re-plan is being worked out (14 to 16 s on the Pi)
    RP.Coordinator.rejoin_stall(c, t)
    c.planning = None
    RP.Coordinator.rejoin_stall(c, t + 1.0)
    assert not c.retired                                         # the wait counts from the end of the planning
    RP.Coordinator.rejoin_stall(c, t + 1.0 + RP.Coordinator.STEP_START_WAIT_S)
    assert c.retired


def test_the_watch_ends_once_the_rejoined_robot_has_finished_a_step_and_the_twenty_seconds_stay_behind_the_switch(monkeypatch):
    c, t = _stall_coord(_LEG, started_ago=5.0)
    st = c.bots["Alpha"].stat[0]
    st.update(status="done", t_done=t - 1.0)
    RP.Coordinator.rejoin_stall(c, t)
    assert c.rejoined is None and [ev for ev, _ in c.logged] == ["rejoin_settled"]
    monkeypatch.setattr(RP, "REJOIN_STALL_STEP", False)
    c, t = _stall_coord(_LEG, started_ago=24.0, moving_cm_s=9.0)
    RP.Coordinator.rejoin_stall(c, t)
    assert c.retired and "nothing moved on for 40 s" in c.retired[0][1]


# ============================================================ N11 (30 Nov run 5): a stop cut short by a hold
def _in_its_stop(since_s=2.0):
    from test_keep_going import coord, production_plan
    from test_e23_school_fixes import _dwelling
    mm, plan = production_plan()
    c = coord(mm, plan)
    c.args.visit_lists, c.args.visit_missing, c.args.dedupe_points, c.args.no_rejoin = "per_robot", "", "on", False
    i, stp = _dwelling(c, "Alpha")
    b = c.bots["Alpha"]
    for st in b.stat:
        st.setdefault("t_sent", 0.0)
    t = RP.now()
    px, py = RP.Coordinator.point_xy(c, stp["label"][3:])
    b.pose, b.pose_t = (px + 1.0, py, 0.0), t
    b.stat[i].update(status="started", t_started=t - since_s)
    b.dwell = dict(point=stp["label"][3:], t0=t - since_s, pose=list(b.pose), tag=None)
    return c, b, i, stp, t


def test_a_robot_held_in_the_middle_of_its_stop_makes_the_whole_stop_again_when_it_rejoins():
    """30 Nov run 5: held 20 s into a 30 s stop; on rejoining the new plan began with 0.1 s of stop, which was
    credited (P05 to P10)."""
    assert RP.STOP_CUT_REDO and SG.DEFAULT["MIRLT_STOP_CUT"] == "redo" and SG.OLD["MIRLT_STOP_CUT"] == "credit"
    c, b, i, stp, t = _in_its_stop()
    asked = RP.Coordinator.asked_stop_s(c, stp["label"][3:])
    assert asked and asked > 1.0
    assert c.states()["Alpha"]["dwell_left_s"] < asked - 1.5            # not held: the rest of its stop, as before
    stat0 = [dict(x) for x in b.stat]
    c.retire(b, "the camera lost it near an edge", kind="restarted")
    assert b.dwell is None and b.dwell_cut["point"] == stp["label"][3:] and b.dwell_cut["had_s"] >= 1.9
    assert [k["had_s"] for ev, k in c.logged if ev == "dwell_cut"] == [b.dwell_cut["had_s"]]
    # it rejoins (its steps back, the one in progress halted): the stop is asked again in full
    c.plan["robots"]["Alpha"] = b.out_entry
    b.stat = stat0
    b.stat[i].update(status="failed", info="halted: rejoined")
    b.out = b.out_kind = None
    c.names = list(c.bots)
    assert c.states()["Alpha"]["dwell_left_s"] == asked


def test_a_stop_that_lasted_a_tenth_of_a_second_is_written_as_cut_and_not_counted(tmp_path, monkeypatch):
    c, b, i, stp, t = _in_its_stop(since_s=0.1)
    point = stp["label"][3:]
    asked = RP.Coordinator.asked_stop_s(c, point)
    RP.Coordinator.ledger_init(c)
    b.stat[i]["status"] = "done"
    RP.Coordinator.point_step(c, b, stp, "done", t)
    assert ("at " + point) not in c.__dict__.get("done_labels", set()) and not c.__dict__.get("points")
    cut = [k for ev, k in c.logged if ev == "point_stop_cut"]
    assert len(cut) == 1 and cut[0]["cut"] == 1 and cut[0]["asked_s"] == asked and cut[0]["dwell_s"] <= 0.2
    assert any("STOP CUT" in w and "not counted" in w for w in c.said)
    why, kind = RP.Coordinator.ledger_reason(c, point)
    assert kind == "cut" and "cut short" in why and "cut" in RP.Coordinator.NEXT_WORDS
    assert point not in RP.Coordinator.listed_labels(c, "Alpha")        # so the ledger gives it its line and retry
    # stops.csv: the cut stop is a row with cut = 1 and no stop number; a whole stop has cut = 0
    import run_exports as RX
    run = tmp_path / "m" / "run"
    run.mkdir(parents=True)
    whole = dict(event="point_confidence", robot="Alpha", point="point 9", t_abs=t, dwell_s=asked, x=1.0, y=2.0,
                 plus_minus_cm=1.6, n_fixes=20, source="one camera", interrupted=0)
    (run / "coordinator.jsonl").write_text(json_line(dict(cut[0], event="point_stop_cut")) + json_line(whole))
    out, n = RX.stops(str(tmp_path / "m"))
    import csv
    rows = list(csv.DictReader(open(out)))
    assert RX.STOP_COLS[-2:] == ["cut", "asked_s"] and n == 2
    assert rows[0]["cut"] == "1" and rows[0]["n"] == "" and rows[0]["point"] == point.replace("point ", "")
    assert rows[1]["cut"] == "0" and rows[1]["n"] == "1"
    # the old way stays behind its switch
    monkeypatch.setattr(RP, "STOP_CUT_REDO", False)
    assert RP.Coordinator.stop_cut_check(c, b, point, t - 0.1, t) is None


def json_line(d):
    import json
    return json.dumps(d) + "\n"


# ============================================================ N12 and audit finding 5: the time limit
def test_the_visit_points_limit_is_the_larger_of_the_plans_and_the_one_asked_for_and_never_cuts_a_run_that_gets_on():
    """Audit: e24 gave a 4 + 4 list (87 s plan) 348 s where it had 900 s before. 30 Nov run 4 said "goes on to 1320 s
    at most" and ended at 1668 s."""
    assert SG.DEFAULT["MIRLT_VISIT_LIMIT_FLOOR"] == "typed" and SG.OLD["MIRLT_VISIT_LIMIT_FLOOR"] == "plan"
    c = T._ledger_coord({"Alpha": ["P01", "P02"], "Bravo": ["P21", "P22"]})
    c.first_makespan = 87.0
    c.t_run = RP.now() - 1000.0                                  # 1000 s in: past both limits
    lim, quiet = RP.Coordinator.visit_limit_s(c)
    assert lim == 348.0 and quiet == 87.0
    # nothing has moved on since the start: the limit is the typed 900 s, not 348 s
    assert RP.Coordinator.deadline(c, 900.0) == c.t_run + 900.0
    said = [w for w in c.said if "time limit for this run" in w]
    assert len(said) == 1 and "900 s" in said[0] and "larger" in said[0] and "at most" not in said[0]
    # a step finished 10 s ago and points are left: the run goes on (until nothing has moved on for `quiet`)
    c.bots["Alpha"].stat[0].update(status="done", t_done=RP.now() - 10.0)
    d = RP.Coordinator.deadline(c, 900.0)
    assert RP.now() + quiet - 11.0 < d < RP.now() + quiet - 9.0
    over = [w for w in c.said if "is passed" in w]
    assert len(over) == 1 and "ends when nothing has moved on for 87 s" in over[0] and "at most" not in over[0]
    assert [k["points_left"] for ev, k in c.logged if ev == "visit_time_limit_passed"] == [4]
    # every point reached: nothing left to wait for
    for n, pts in (("Alpha", ["P01", "P02"]), ("Bravo", ["P21", "P22"])):
        T._done(c, n, credit=pts)
    assert RP.Coordinator.visit_points_left(c) == []
    assert RP.Coordinator.deadline(c, 900.0) == c.t_run + 900.0


def test_the_at_most_line_of_a_run_without_a_points_list_is_said_again_when_a_new_plan_moves_it():
    from test_keep_going import coord, production_plan
    mm, plan = production_plan()
    c = coord(mm, plan)
    c.ledger = {}
    c.t_run = RP.now() - 150.0
    c.plan_start = c.t_run + 90.0
    c.plan["summary"]["makespan_s"] = 60.0
    d1 = c.deadline(100.0)
    c.plan["summary"]["makespan_s"] = 75.0                        # a new plan ends 15 s later
    d2 = c.deadline(100.0)
    c.deadline(100.0)
    lines = [w for w in c.said if "goes on to" in w]             # (carry_on says its line too)
    assert d2 == d1 + 15.0 and len(lines) == 2
    assert "270 s for now" in lines[0] and "285 s for now" in lines[1] and all("never past 300 s" in w for w in lines)
    assert [k["to_s"] for ev, k in c.logged if ev == "time_limit_moved"] == [285.0]
