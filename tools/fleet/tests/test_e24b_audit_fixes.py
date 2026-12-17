"""e24b (4 Dec 2026): the fixes for the independent audit of e24 and for the 30 Nov school runs (N9 to N12).
Each test fails on e24 (453e81c). Offline only.

Changelog
  2026-12-04e24b  first version.
  2026-12-11e31b  the tilt-limit check reads only safety_rules.py's tilt lines (other rules there have changed since).
"""
import json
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


# ============================================================ audit finding 3: the heading check's numbers and the guard
def _turned(own_before, own_after, leg_to=(220.0, 84.0), turn_s=1.5):
    """Alpha has just turned on the spot from own_before to own_after (its own headings), the turn done 1.0 s ago."""
    c, b, t = T._turn_coord((200.0, 84.0), leg_to, own_after)
    td = b.stat[0]["t_done"]
    b.stat[0].update(t_started=td - turn_s, pose_started=(200.0, 84.0, own_before))
    b.pose_hist = [(td - turn_s - 2.0 + 0.1 * k, 200.0, 84.0, own_before, 0) for k in range(20)] + \
                  [(td - turn_s + 0.1 * k, 200.0, 84.0, own_before + (own_after - own_before) * k / (10 * turn_s), 0)
                   for k in range(int(10 * turn_s))] + \
                  [(td + 0.1 * k, 200.0, 84.0, own_after, 0) for k in range(int((t - td) * 10) + 1)]
    return c, b, t, td


def test_the_heading_checks_numbers_come_from_the_real_turns_and_the_bound_covers_the_largest_disagreement():
    """Audit: 30 deg was chosen below a real 46.6 deg event, with zero margin, and the tolerance came from the bridge's
    default sigma. Replay on 720 real turns: e24's 4.4 deg corrects 31 headings that were right."""
    assert RP.HEAD_MEASURED and SG.DEFAULT["MIRLT_HEAD_BOUND"] == "measured" and SG.OLD["MIRLT_HEAD_BOUND"] == "jump"
    C = RP.Coordinator
    c, b, t, td = _turned(0.0, 90.0)
    assert C.head_err_possible(c) >= 46.6 * 1.15 and C.head_err_possible(c) == C.HEAD_ERR_MEASURED_DEG * C.HEAD_ERR_MARGIN_X
    assert abs(C.turn_head_tol(c, 2) - 3 * C.TURN_HEAD_SIGMA_MEAS_DEG) < 1e-9 and 5.0 < C.turn_head_tol(c, 2) < 6.0
    rep = json.load(open(os.path.join(REPO, "docs", "results", "e24b-audit-fixes", "heading_replay.json")))
    assert rep["measured"]["largest_standing_deg"] == C.HEAD_ERR_MEASURED_DEG
    assert rep["measured"]["after_check_robust_sigma_deg"] == C.TURN_HEAD_SIGMA_MEAS_DEG
    assert rep["after_e24b"]["false"] < rep["before_e24"]["false"] / 2
    # the audit's leg: P19 (170, 18) to P13 (137, 28), 18.4 cm from the long edge. e24: "drives, checked on the way"
    stp = {"type": "drive", "from": [170.0, 18.0, 163.0], "to": [137.0, 28.0, 163.0], "speed": 10.0}
    risky, room, at = C.leg_heading_risk(c, "Alpha", stp, C.head_err_possible(c))
    assert risky and room < 6.72 + 2.0
    # margin: a leg whose worst room is inside body + stopping room + the 1.7 cm a leg strays is at risk; e24 said no
    import safety_rules as SR
    need0 = SR.HALF_DIAG_CM + SR.stop_cm(10.0)
    c.m["floor"]["y_min"] = 84.0 - (need0 + 1.0)                 # the edge 1 cm beyond body + stop, along the whole leg
    stp2 = {"type": "drive", "from": [150.0, 84.0 + 20.0, 0.0], "to": [250.0, 84.0, 0.0], "speed": 10.0}
    assert C.leg_heading_risk(c, "Alpha", stp2, 0.0)[0] is True
    RP.HEAD_MEASURED = False
    try:
        assert C.leg_heading_risk(c, "Alpha", stp2, 0.0)[0] is False
        assert C.head_err_possible(c) == 30.0 and abs(C.turn_head_tol(c, 2) - 4.4) < 0.1
    finally:
        RP.HEAD_MEASURED = True


def test_pictures_that_still_show_the_heading_from_before_the_turn_are_old_pictures_not_a_wrong_heading():
    """Audit: heading pictures 1.4 s late occur on the Pi (run 12); two of them agree with each other (the robot
    stood before its turn) and e24 would "correct" a right heading by the size of the turn."""
    C = RP.Coordinator
    c, b, t, td = _turned(0.0, 90.0)
    b.cam_hist = [(td - 1.9, td + 0.50, 200.0, 84.0, "overhead", 0.4),      # taken before the turn, read 2.4 s late
                  (td - 1.7, td + 0.70, 200.0, 84.0, "overhead", 0.1)]
    use, d, tol, verdict = C.turn_heading_judge(c, b, 0, td)
    assert verdict == "stale" and use == [] and abs(d + 89.7) < 1.0
    assert C.turn_heading_open(c, b, 1, td + 0.8) is True                    # (nothing at risk on this short leg)
    assert not [x for x in c.sent if x[1].startswith("fpose")]               # and nothing was "corrected"
    assert any(ev == "turn_heading_stale" for ev, _ in c.logged)
    RP.HEAD_MEASURED = False
    try:
        assert C.turn_heading_judge(c, b, 0, td)[3] == "disagree"            # e24: a 90 deg "correction"
    finally:
        RP.HEAD_MEASURED = True
    # a real jump is still found: the camera shows neither its own heading now nor the one before the turn
    c, b, t, td = _turned(0.0, 90.0)
    b.cam_hist = [(td + 0.2, td + 0.55, 200.0, 84.0, "overhead", 64.0), (td + 0.4, td + 0.75, 200.0, 84.0, "overhead", 64.3)]
    assert C.turn_heading_judge(c, b, 0, td)[3] == "disagree"
    # and a picture can only be "old" for as long as pictures have ever been old (4.1 s): after that it is believed
    c, b, t, td = _turned(0.0, 90.0)
    late = td - 1.5 + C.TURN_HEAD_OLDEST_S + 0.5
    b.pose_hist += [(late - 1.0 + 0.1 * k, 200.0, 84.0, 90.0, 0) for k in range(12)]
    b.cam_hist = [(late - 0.5, late - 0.2, 200.0, 84.0, "overhead", 0.3), (late - 0.3, late, 200.0, 84.0, "overhead", 0.2)]
    assert C.turn_heading_judge(c, b, 0, td)[3] == "disagree"


def test_the_camera_heading_is_compared_with_its_own_heading_when_the_picture_was_taken():
    """The picture is 0.34 s old when it is read (measured). A robot already driving on and curving 10 deg a second
    is 3.4 deg further by then: e24 compared with the heading at arrival."""
    C = RP.Coordinator
    c, b, t, td = _turned(0.0, 90.0)
    b.pose_hist += [(td + 1.0 + 0.1 * k, 200.0, 84.0, 90.0 + 1.5 * k, 0) for k in range(1, 9)]     # 15 deg/s from td + 1
    f = (td + 1.4, td + 1.4 + C.TURN_HEAD_AGE_S, 200.0, 84.0, "overhead", 96.0)                      # true then: 96
    assert abs(C._heading_diff(c, b, [f])) < 1.0
    RP.HEAD_MEASURED = False
    try:
        assert abs(C._heading_diff(c, b, [f])) > 4.0
    finally:
        RP.HEAD_MEASURED = True


def test_with_no_heading_picture_for_as_long_as_a_picture_can_be_old_it_drives_and_is_checked_on_the_way():
    """Never still: with the measured bound many more legs are 'at risk'; in a place where the camera gives no
    heading (a dark patch) e24's wait had no end."""
    C = RP.Coordinator
    plate = {"id": "plate", "shape": "polygon", "points": [[225, 70], [245, 70], [245, 98], [225, 98]]}
    c, b, t = T._turn_coord((200.0, 84.0), (215.0, 84.0), 0.0, obstacles=[plate])
    td = b.stat[0]["t_done"]
    assert C.turn_heading_open(c, b, 1, td + 1.0) is False                   # at risk, no picture yet: a brief pause
    assert C.turn_heading_open(c, b, 1, td + 1.0 + C.TURN_HEAD_OLDEST_S + 0.1) is True
    assert b.thead_late is not None and any("no heading picture" in k.get("result", "") for ev, k in c.logged
                                            if ev == "turn_heading")
    # a gyro jump that was seen still waits for the camera
    c, b, t = T._turn_coord((200.0, 84.0), (215.0, 84.0), 0.0, obstacles=[plate])
    b.yaw_jump = dict(t=t - 2.0, deg=25.0)
    assert C.turn_heading_open(c, b, 1, t + 10.0) is False


def _guard_coord(own_hist_th, cam_th, cam_xy=(100.0, 80.0)):
    c = RP.Coordinator.__new__(RP.Coordinator)
    c.logged, c.said, c.sent = [], [], []
    c.log = lambda ev, **k: c.logged.append((ev, k))
    c.say = c.said.append
    c.send = lambda n, text: c.sent.append((n, text))
    c.control = lambda bb, text, ok=None: c.sent.append((bb.name, text))
    c.source = T._Src()
    c.args = type("A", (), {"cam_guard_cm": 6.0, "on_problem": "keep_going"})()
    c.self_correct, c.straightening, c.pending_replan, c.t_run = True, False, None, RP.now() - 100.0
    c.plan = {"robots": {"Alpha": {"steps": []}}}
    c.steps = lambda n: c.plan["robots"][n]["steps"]
    b = RP.Bot("Alpha")
    b.out, b.own_until, b.backoff, b.stat = None, 0.0, None, []
    t = RP.now()
    b.pose_hist = [(t - 0.1 * (len(own_hist_th) - 1 - k), 100.0, 80.0, th, 0) for k, th in enumerate(own_hist_th)]
    b.pose, b.pose_t = (100.0, 80.0, own_hist_th[-1]), t
    b.last_cam, b.cam_t = [cam_xy[0], cam_xy[1], cam_th], t
    b.cam_hist = [(t - 0.3, t, cam_xy[0], cam_xy[1], "overhead", cam_th)]
    b.last_cam_src = "cam_bridge:overhead"
    b.follow = {}
    c.bots, c.names = {"Alpha": b}, ["Alpha"]
    return c, b, t


def test_the_camera_guard_does_not_reset_a_heading_from_an_old_picture_while_the_robot_turns():
    """23 Nov run 12 (387 s): mid-turn the camera's heading was 40.6 deg from its own (the picture 1.4 s old at
    60 deg/s); the guard reset its pose to that heading and it stood 46.6 deg wrong for 4 s. 30 Nov: 9 such resets."""
    assert RP.GUARD_TURN_WAIT and SG.DEFAULT["MIRLT_GUARD_IN_TURN"] == "wait" and SG.OLD["MIRLT_GUARD_IN_TURN"] == "compare"
    C = RP.Coordinator
    turning = [30.0 + 6.0 * k for k in range(16)]            # 60 deg/s for 1.5 s, still turning now (120 deg)
    c, b, t = _guard_coord(turning, cam_th=36.0)             # an old picture: the heading it had 1.4 s ago
    C.cam_guard(c)
    assert b.guard_since is None and [ev for ev, _ in c.logged] == ["cam_guard_turning"]
    b.guard_since = t - 5.0
    C.cam_guard(c)
    assert not [x for x in c.sent if x[1].startswith("fpose")]
    # the old way, behind its switch: the same picture starts the guard and resets the heading to 36 deg
    RP.GUARD_TURN_WAIT = False
    try:
        c, b, t = _guard_coord(turning, cam_th=36.0)
        C.cam_guard(c)
        assert b.guard_since is not None
        b.guard_since = t - 5.0
        C.cam_guard(c)
        fp = [x for x in c.sent if x[1].startswith("fpose")]
        assert fp and abs(float(fp[0][1].split()[3]) - 36.0) < 0.1
    finally:
        RP.GUARD_TURN_WAIT = True
    # a robot whose heading has been steady and is truly 105 deg off (5 Nov rehearsal) is still reset from the camera
    c, b, t = _guard_coord([10.0] * 60, cam_th=115.0)
    C.cam_guard(c)
    b.guard_since = t - 5.0
    C.cam_guard(c)
    fp = [x for x in c.sent if x[1].startswith("fpose")]
    assert fp and abs(float(fp[0][1].split()[3]) - 115.0) < 0.1
    # a reset on POSITION while it turns keeps its own heading (the picture's heading is old)
    c, b, t = _guard_coord(turning, cam_th=36.0, cam_xy=(110.0, 80.0))
    C.cam_guard(c)
    b.guard_since = t - 5.0
    C.cam_guard(c)
    fp = [x for x in c.sent if x[1].startswith("fpose")]
    assert fp and abs(float(fp[0][1].split()[1]) - 110.0) < 0.1 and abs(float(fp[0][1].split()[3]) - 120.0) < 0.1


# ============================================================ audit finding 4 (D1): the blind rule
def _blind_coord():
    c = RP.Coordinator.__new__(RP.Coordinator)
    c.logged, c.said, c.sent = [], [], []
    c.log = lambda ev, **k: c.logged.append((ev, k))
    c.say = c.said.append
    c.send = lambda n, text: c.sent.append((n, text))
    plate = [[60.96, 75.41], [67.16, 75.41], [67.16, 92.23], [60.96, 92.23]]            # the zone 1 outlet plate
    wide = [[56.78, 71.23], [71.34, 71.23], [71.34, 96.41], [56.78, 96.41]]             # grown 4.18 cm for the paths
    c.m = {"floor": dict(x_min=0.0, y_min=0.0, x_max=396.2, y_max=167.6), "obstacles": [
        {"id": "out-Bravo", "shape": "polygon", "points": [[290, 70], [310, 70], [310, 90], [290, 90]]}],
        "keepouts": [{"name": "zone 1 outlet plate", "polygon": wide, "measured_polygon": plate}]}
    steps = [{"type": "drive", "from": [120.0, 62.0, 180.0], "to": [40.0, 62.0, 180.0], "speed": 10.0},
             {"type": "drive", "from": [40.0, 62.0, 180.0], "to": [40.0, 120.0, 90.0], "speed": 10.0}]
    c.plan = {"robots": {"Alpha": {"steps": steps}}}
    c.steps = lambda n: c.plan["robots"][n]["steps"]
    b = RP.Bot("Alpha")
    b.out = None
    t = RP.now()
    b.stat = [dict(status="started", t_started=t - 5.0, speed_sent=10.0), dict(status="unsent")]
    b.pose, b.pose_t = (64.0, 62.0, 180.0), t
    b.pose_hist = [(t - 0.6 + 0.1 * k, 70.0 - k, 62.0, 180.0, 0) for k in range(7)]     # 10 cm/s now
    c.bots, c.names = {"Alpha": b}, ["Alpha"]
    c.t_run = t - 60.0
    return c, b, t


def test_the_blind_rooms_count_keep_outs_and_plates_and_not_the_robots_own_held_outline():
    """Audit: blind_watch used the table's edges only; the e24 report said "edge or keep-out"."""
    assert RP.BLIND_KEEPOUT and SG.DEFAULT["MIRLT_BLIND_KEEPOUT"] == "count" and SG.OLD["MIRLT_BLIND_KEEPOUT"] == "edges"
    C = RP.Coordinator
    c, b, t = _blind_coord()
    # passing 13.4 cm below the plate's measured edge (the planner's own clearance is the body + 4.1 = 8.85 cm)
    r, name = C.fixed_room(c, 64.0, 62.0)
    assert name == "zone 1 outlet plate" and abs(r - 13.41) < 0.05
    room, nm = C.keepout_room(c, b, reach=3.0, stop=2.0)
    assert nm == "zone 1 outlet plate" and abs(room - (13.41 - 3.0 - 4.75)) < 0.05
    assert C.keepout_room(c, b, reach=9.0, stop=2.0)[0] < 0                 # its doubt has grown: it could reach the plate
    # heading for the plate: where it would stand after its stopping distance counts
    b.pose = (64.0, 70.0, 90.0)
    assert C.keepout_room(c, b, reach=0.0, stop=2.0)[0] == pytest_approx(5.41 - 2.0 - 4.75)
    # an older map without the measured outline: the note's "paths keep 4.18 cm more" is given back
    c.m["keepouts"][0].pop("measured_polygon")
    c.m["keepouts"][0]["note"] = "site keep-out; paths keep 4.18 cm more (track error + stopping distance)"
    assert abs(C.fixed_room(c, 64.0, 62.0)[0] - 13.41) < 0.05
    # its own held outline is not a keep-out for itself; another robot's is
    assert C.fixed_room(c, 300.0, 60.0)[1] == "out-Bravo" and C.fixed_room(c, 300.0, 60.0, skip="out-Bravo")[0] > 100
    # the heading check sees the plate too (e24 read the map's obstacles only)
    stp = {"type": "drive", "from": [120.0, 84.0, 180.0], "to": [77.0, 84.0, 180.0], "speed": 10.0}
    assert C.leg_heading_risk(c, "Alpha", stp, 10.0)[0] is True
    # normalize keeps the measured outline
    import fleetmap as FM
    m = FM.normalize(dict(FM.DEFAULT_MAP, keepouts=[{"name": "p", "polygon": [[10, 10], [30, 10], [30, 30], [10, 30]],
                                                    "measured_polygon": [[14, 14], [26, 14], [26, 26], [14, 26]]}]))
    assert m["keepouts"][0]["measured_polygon"][0] == [14.0, 14.0]


def pytest_approx(v):
    import pytest
    return pytest.approx(v, abs=0.05)


def test_the_slow_speed_is_sent_again_at_each_new_step_while_it_is_still_unseen_and_the_speed_is_the_one_it_has_now():
    """Audit: fspd was sent once per loss; the firmware sets the speed back to full at every new step (follow.h:546),
    so the next leg ran at full speed while still blind. And the stopping room used the AVERAGE blind speed."""
    C = RP.Coordinator
    c, b, t = _blind_coord()
    bl = dict(dist=20.0, t0=t - 4.0)
    C.blind_slow(c, b, bl, room=3.0, v_s=10.0)
    assert c.sent == [("Alpha", "fspd 0.50")] and bl["slow_step"] == 0
    C.blind_slow(c, b, bl, room=3.0, v_s=5.0)
    assert len(c.sent) == 1                                                  # same step: not sent again
    b.stat[0]["status"] = "done"
    b.stat[1].update(status="started", t_started=t, speed_sent=10.0)         # its next leg starts: full speed again
    C.blind_slow(c, b, bl, room=30.0, v_s=5.0)
    assert c.sent[-1] == ("Alpha", "fspd 0.50") and len(c.sent) == 2
    assert [k.get("again") for ev, k in c.logged if ev == "blind_slow"] == [None, True]
    C.blind_slow(c, b, bl, room=30.0, v_s=5.0)
    assert len(c.sent) == 2
    # the speed it has now: it stood 9 s of the 10 s it has been unseen, and drives 10 cm/s now (average 1 cm/s)
    assert abs(C.speed_now(c, b, t) - 10.0) < 0.2
    # the old way behind the switch: once per loss
    RP.BLIND_KEEPOUT = False
    try:
        c, b, t = _blind_coord()
        bl = dict(dist=20.0, t0=t - 4.0)
        C.blind_slow(c, b, bl, room=3.0, v_s=10.0)
        b.stat[0]["status"] = "done"
        b.stat[1].update(status="started", t_started=t, speed_sent=10.0)
        C.blind_slow(c, b, bl, room=3.0, v_s=10.0)
        assert len(c.sent) == 1
    finally:
        RP.BLIND_KEEPOUT = True


# ============================================================ audit minor items
def test_the_base_map_stays_in_the_planners_memory_however_many_maps_are_derived_from_it():
    """Audit: the base map was not moved up when it was used to derive another: after 8 derived maps it was dropped
    and later re-plans were made from nothing (the speed-up lost in long runs)."""
    import fleetmap as FM
    import planner as P
    m = FM.normalize(dict(FM.DEFAULT_MAP, floor={"x_min": 0.0, "x_max": 200.0, "y_min": 0.0, "y_max": 120.0}))
    body, s = FM.body_of(m), P.settings({})
    P._GRID_CACHE.clear()
    w0 = FM.World(m)
    P.Grid(w0, body, s)
    base_key = P._grid_key(w0, body, s)
    assert base_key in P._GRID_CACHE
    for k in range(P.GRID_CACHE_N + 4):                   # twelve different held-robot outlines, one after another
        extra = [{"id": "out-%d" % k, "shape": "circle", "center": [20.0 + 12.0 * k, 60.0], "radius": 8.0}]
        P.Grid(FM.World(m, extra=extra), body, s)
        assert base_key in P._GRID_CACHE, "the base map was dropped after %d derived maps" % (k + 1)
    assert len(P._GRID_CACHE) <= P.GRID_CACHE_N
    P._GRID_CACHE.clear()


def test_runs_are_started_without_preexec_fn_and_still_take_ctrl_c():
    """Audit: preexec_fn was used from Mission Control's threaded server (Python's documentation: not safe with
    threads). A handled SIGINT is reset to the default at exec; only a process that still IGNORES it uses the wrapper."""
    import signal
    import subprocess
    import sigint_default as SDF
    for f in ("mission_control.py", "start_job.py"):
        src = open(os.path.join(REPO, "tools", "fleet", f)).read()
        assert "preexec_fn=" not in src and "SDF.wrap(cmd)" in src
    assert SDF.popen_kw() == {}
    old = signal.getsignal(signal.SIGINT)
    probe = [sys.executable, "-c", "import signal; print(signal.getsignal(signal.SIGINT) == signal.SIG_IGN)"]
    try:
        signal.signal(signal.SIGINT, signal.SIG_IGN)       # as when started from a shell that ignores Ctrl+C
        cmd = SDF.wrap(probe)
        assert cmd[1].endswith("sigint_default.py") and cmd[2] == "--exec"
        assert subprocess.run(cmd, capture_output=True, text=True).stdout.strip() == "False"
        assert subprocess.run(probe, capture_output=True, text=True).stdout.strip() == "True"      # without it: ignored
        signal.signal(signal.SIGINT, signal.default_int_handler)
        assert SDF.wrap(probe) == probe                    # handled here: exec gives the child the default by itself
        assert subprocess.run(probe, capture_output=True, text=True).stdout.strip() == "False"
    finally:
        signal.signal(signal.SIGINT, old)


def test_chosen_numbers_named_by_the_audit_are_marked_chosen():
    src = open(os.path.join(REPO, "tools", "fleet", "run_plan.py")).read()
    for name in ("DWELL_AT_X", "YAW_WATCH_GAP_S", "YAW_SENT_BACK_S", "BLIND_SLOW_MIN_SCALE", "BLIND_SLOW_SAME"):
        line = next(ln for ln in src.splitlines() if ln.strip().startswith(name + " ="))
        assert "[chosen]" in line and "DOE" in line, name
    assert RP.Coordinator.DWELL_AT_X == 2.0 and RP.Coordinator.YAW_WATCH_GAP_S == 0.25


# ============================================================ N10: the tilt limit is NOT changed; a record is added
def test_each_robots_tilt_from_its_own_standing_pitch_is_recorded_and_nothing_acts_on_it():
    """30 Nov: AL-EB54 tripped the 4 deg tilt stop four times on a flat table (4.3 to 4.9 deg from its standing pitch
    as it braked or started a turn). The limit waits for Nick; the record a per-robot limit needs is kept."""
    c = RP.Coordinator.__new__(RP.Coordinator)
    c.logged, c.sent = [], []
    c.log = lambda ev, **k: c.logged.append((ev, k))
    c.send = lambda n, text: c.sent.append((n, text))
    c.m = {"floor": dict(x_min=0.0, y_min=0.0, x_max=396.2, y_max=167.6)}
    c.plan = {"robots": {"Alpha": {"steps": [{"type": "drive"}]}}}
    c.steps = lambda n: c.plan["robots"][n]["steps"]
    t = RP.now()
    c.t_run = t - 100.0
    b = RP.Bot("Alpha")
    b.out, b.pose, b.stat = None, (225.0, 51.0, 0.0), [dict(status="started")]
    c.bots = {"Alpha": b}
    for k in range(300):                                           # 6 s standing: pitch 1.2, roll -0.4
        RP.Coordinator.tilt_note(c, b, t + 0.02 * k, dict(roll_deg="-0.4", pitch_deg="1.2", v_cms="0.0", w_dps="0.0"))
    for k in range(100):                                           # driving: 1 deg of wobble
        RP.Coordinator.tilt_note(c, b, t + 6.0 + 0.02 * k, dict(roll_deg="-0.4", pitch_deg="2.2", v_cms="9.7", w_dps="0.0"))
    for k in range(15):                                            # braking: nose up 4.6 deg from standing for 0.3 s
        RP.Coordinator.tilt_note(c, b, t + 8.0 + 0.02 * k, dict(roll_deg="-0.3", pitch_deg="5.8", v_cms="3.0", w_dps="0.0"))
    rec = RP.Coordinator.tilt_record(c)["Alpha"]
    assert rec["standing_pitch_deg"] == 1.2 and rec["standing_roll_deg"] == -0.4
    assert rec["rows_standing"] == 300 and rec["rows_moving"] == 115
    assert rec["moving_largest_from_standing_deg"] == 4.6
    assert rec["moving_rows_by_deg"]["1 to 2"] == 100 and rec["moving_rows_by_deg"]["4 to 5"] == 15
    top = rec["largest_moments"][0]
    assert top["pitch_from_standing_deg"] == 4.6 and top["doing"] == "drive" and top["edge_cm"] == 51.0
    assert not c.sent and not c.logged                             # a record only
    # the limit itself is untouched by this build
    import subprocess
    if subprocess.run(["git", "cat-file", "-e", "453e81c^{commit}"], cwd=REPO, capture_output=True).returncode == 0:
        # (e31b) safety_rules.py has changed since (e31: the edge judgement's tolerance; e31b: free roam's battery
        # floor): only its tilt lines must not
        d0 = subprocess.run(["git", "diff", "-U0", "453e81c", "--", "tools/fleet/safety_rules.py"], cwd=REPO,
                            capture_output=True, text=True).stdout
        assert not [l for l in d0.splitlines() if l[:1] in "+-" and not l.startswith(("+++", "---")) and
                    not l[1:].startswith("VERSION") and any(k in l for k in ("STAND_TILT", "TILT_DEG", "TILT_STOP",
                                                                              "tilt_limit", "TILT_MS"))], \
            "safety_rules.py changed: the tilt limit must not\n" + d0[:600]
        # (e25b) observe.py gained the tilt-recovery settings sent at each start and a back-out guard; the tilt limit
        # and its standing-tilt rule must not change
        d = subprocess.run(["git", "diff", "-U0", "453e81c", "--", "tools/fleet/observe.py"], cwd=REPO,
                           capture_output=True, text=True).stdout
        assert not [l for l in d.splitlines() if l[:1] in "+-" and not l.startswith(("+++", "---")) and
                    any(k in l for k in ("STAND_TILT", "tilt_limits", "TILT_DEG", "def safety_settings"))], d[:600]
    # (e25, Nick 4 Dec, D3) the firmware changed since (the low-end drive while tilted, behind tilt_recover); the stop
    # limit and its time are as they were
    par = open(os.path.join(REPO, "firmware", "home_lab", "params.h")).read()
    assert '{"tilt_stop_deg",    5,' in par and '{"tilt_ms",        300,' in par and '{"tilt_recover",     1,' in par


def test_a_stop_carried_over_from_the_plan_before_is_still_listed_and_a_long_halt_in_a_stop_makes_it_whole_again():
    """Simulator, 4 Dec (30 s stops, a robot restarting): (1) Alpha stood in its stop at P02 when a new plan came in:
    the stop was carried over as a step, P02 was not in the new visit order, and the ledger called it "in no robot's
    list" 10 s before it was credited. (2) Bravo was halted in its stop for 90 s while Alpha was checked again: the
    0.1 s left was a cut stop, made again only at the end of the list."""
    c = T._ledger_coord({"Alpha": ["P01", "P02", "P03"], "Bravo": ["P21"]})
    T._done(c, "Alpha", "point P02", credit=["P01"])
    e = c.plan["robots"]["Alpha"]
    # the new plan: the stop at P02 carried over as its first step (task number from before), the list from P03 on
    e["steps"] = [{"type": "wait", "label": "at point P02", "task": 3, "phase": "pause"}] + \
        [dict(s_, task=k) for k, s_ in enumerate(st for st in e["steps"] if "P03" in st["label"] or st["label"] == "home")]
    e["visit_order"] = [v for v in e["visit_order"] if "P03" in v["label"] or v["label"] == "home"]
    e["task_offset"] = 4
    c.bots["Alpha"].stat = [dict(status="started", t_sent=0.0, text="", info="", sends=1)] + \
        [dict(status="unsent", t_sent=0.0, text="", info="", sends=0) for _ in e["steps"][1:]]
    assert "point P02" in RP.Coordinator.listed_labels(c, "Alpha")
    T._watch(c, times=4)
    assert not [1 for ev, _ in c.logged if ev == "point_dropped"]
    # (2) halted in its stop for longer than a stop is kept as one: the whole stop again, now
    c2, b, i, stp, t = _in_its_stop(since_s=2.9)
    asked = RP.Coordinator.asked_stop_s(c2, stp["label"][3:])
    b.stat[i].update(status="failed", info="halted")
    b.dwell["t0"] = t - RP.Coordinator.DWELL_KEEP_S - 30.0
    assert c2.states()["Alpha"]["dwell_left_s"] == asked
    b.dwell["t0"] = t - 2.9                        # a short halt, it did not move: kept as one stop (e12), the rest
    assert c2.states()["Alpha"]["dwell_left_s"] < 1.0
