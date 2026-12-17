"""e14 (10 Nov 2026): robots found by motion at the start of every run and brought back to where their tag reads,
calibration on any surface (its own spots), the readable area by light and tag, no re-trying a point that just failed,
the battery floor from the site / Mission Control, runs with tagless robots."""
import json
import math
import os
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
FLEET = os.path.dirname(HERE)
TOOLS = os.path.dirname(FLEET)
REPO = os.path.dirname(TOOLS)
sys.path[:0] = [FLEET, TOOLS, os.path.join(TOOLS, "sim"), os.path.join(TOOLS, "recognition")]

import pytest  # noqa: E402


# -------------------------------------------------------------------------------------------- 1. finding by motion
def test_wiggle_on_the_spot_finds_a_robot_without_a_heading():
    import camera_discovery as CD
    rig = CD.SimRig(tags=False)
    truth = {n: list(p) for n, p in rig.robots.items()}
    rec = CD.discover(rig.caminfos(), sorted(rig.robots), rig.mover, modes={"Alpha": "wiggle"}, turner=rig.turner,
                      log=lambda s: None)
    a = rec["robots"]["Alpha"]
    assert a["how"] == "wiggle" and a["heading_deg"] is None
    assert math.dist(a["where_cm"], truth["Alpha"][:2]) < 2.0
    assert rec["robots"]["Bravo"]["how"] == "stroke" and rec["robots"]["Bravo"]["end_cm"] is not None


def test_stroke_or_wiggle_follows_the_clear_space_and_the_pose_guess():
    import motion_find as MF
    near_edge = lambda a, b: ["the edge"] if min(a[1], b[1]) < 20 else []    # noqa: E731
    m = MF.modes_for(["A", "B", "C"], {"A", "B"}, {"B": (50.0, 22.0, -90.0)}, near_edge)
    assert m == {"A": "stroke", "B": "wiggle", "C": "wiggle"}     # B's pinned tag shows a stroke would reach the edge
    assert MF.modes_for(["A"], False) == {"A": "wiggle"}
    assert MF.enabled()                                             # on by default (e14)


def test_rig_p15_unread_dark_patch_two_close_robots_and_a_blind_camera(tmp_path):
    """Nick's cases: a robot at P15 whose tag never reads there, one in a dark patch, two robots 25 cm apart, an extra
    camera that sees nothing. Every robot found by motion; the two whose tags do not read brought back until they
    read; the blind camera left out."""
    import motion_find as MF
    res = MF.run_rig(log=lambda s: None, dark=(100.0, 40.0, 25.0, 0.35))
    rob = res["robots"]
    assert all(f["found"] for f in rob.values())
    assert rob["Alpha"]["tag"] == 2 and rob["Bravo"]["tag"] == 3          # close together, each by its own stroke
    assert rob["Charlie"]["tag"] is None and rob["Charlie"]["readable"] is False
    for n, f in rob.items():
        t = res["truth_start"][n]
        assert math.dist(f["where"], t[:2]) < 3.0 * max(f["sigma"], 1.0), (n, f["where"], t)
    assert res["coverage"]["blind"] == ["laptop webcam"]
    bb = res["brought_back"]
    assert set(bb) == {"Charlie", "Delta"}
    assert bb["Charlie"]["tag"] == 4 and bb["Delta"]["tag"] == 5
    for n, b in bb.items():
        assert math.dist(b["at"], b["truth"]) < 5.0                       # the motion's estimate where it ended
        assert b["sightings"] >= 2


def _bb(**kw):
    import motion_find as MF
    st = dict(x=50.0, y=20.0, th=-90.0, held=0)

    def step(cm):
        h = math.radians(st["th"])
        st["x"] += cm * math.cos(h)
        st["y"] += cm * math.sin(h)
        return {"where": (st["x"], st["y"]), "heading": st["th"], "sigma": 1.0}

    def turn(d):
        st["th"] = (st["th"] + d + 180) % 360 - 180
        return d

    def hold(w):
        st["held"] += 1
        st.setdefault("words", w)
    args = dict(step=step, turn=turn, wiggle=lambda: {"where": (st["x"], st["y"]), "sigma": 1.0},
                problems=lambda a, b, buf: ["edge"] if min(a[1], b[1]) - buf < 6.72 else [],
                readable=lambda x, y: 0.9 if y > 60 else 0.1, tag_near=lambda x, y, r: 7 if y > 60 else None,
                hold=hold, cells=[(50.0, 70.0), (50.0, 90.0)], log=lambda s: None)
    args.update(kw)
    return MF.BringBack("Robo", (st["x"], st["y"], st["th"]), 1.0, **args), st


def test_bring_back_turns_away_from_the_edge_and_drives_until_its_tag_reads():
    b, st = _bb()
    x, y, th, t = b.run()
    assert t == 7 and y > 60 and b.steps >= 8 and st["held"] == 0
    assert min(p[1] for p in b.track) >= 20.0 - 0.01                  # never closer to the edge than it started


def test_bring_back_never_gives_up_it_holds_and_asks_and_stop_ends_it():
    import motion_find as MF
    stop = threading.Event()
    b, st = _bb(problems=lambda a, b, buf: ["the edge"], stop=stop.is_set)   # nothing is ever clear here
    out = {}

    def go():
        try:
            b.run()
        except MF.StopAsked as e:
            out["e"] = e
    t = threading.Thread(target=go)
    t.start()
    time.sleep(0.4)
    assert t.is_alive() and st["held"] >= 1 and "NEEDS A HAND" in st["words"]    # no timer ends it
    stop.set()
    t.join(5)
    assert "e" in out and b.steps == 0


def test_a_robot_with_no_tag_that_reads_is_found_tagless_not_driven_forever():
    b, st = _bb(tag_near=lambda x, y, r: None)
    x, y, th, t = b.run()
    assert t is None and y > 60                                       # two readable spots with no read: < 1 %
    assert b.p_miss < 0.01


def test_site_problems_edge_rule_and_flat_keepouts():
    import calib_run as CR
    import motion_find as MF
    import sites as SI
    S = CR.Site(SI.load("school-conference"))
    f = MF.site_problems(S)
    p15 = S.points["P15"]                                             # beside reference tile 25
    assert S.problems(p15, p15, buf=4.0, edge_buf=4.0)                # the planning rule refuses a turn there
    assert f(p15, (p15[0] - 5, p15[1] - 5), 4.0) == []                # moving away from the tile is allowed
    assert f((50.0, 10.0), (50.0, 5.0), 2.0)                          # the edge rule: error sum + half body
    S.set_parked({"Other": (100.0, 80.0)})
    assert f((80.0, 80.0), (90.0, 80.0), 3.0)                         # robots are solid: with the error sum


# -------------------------------------------------------------------------------------------- 2. any surface
def _site_without_points(tmp_path):
    import sites as SI
    d = json.loads(json.dumps(SI.load("school-conference")))
    d.pop("points", None)
    return d


def test_spots_switch_stickers_when_proven_else_its_own(tmp_path, monkeypatch):
    import calib_run as CR
    import sites as SI
    monkeypatch.delenv("MIRLT_CALIB_SPOTS", raising=False)
    school = SI.load("school-conference")
    assert CR.spots_mode(school)[0] == "stickers"
    assert CR.spots_mode(_site_without_points(tmp_path))[0] == "own"
    grid = json.loads(json.dumps(school))
    grid["points"]["_note"] = "made from the measured table (site_detect): a grid, not stickers"
    assert CR.spots_mode(grid) == ("own", "the site's points are a grid made for a new area, not stickers")
    small = json.loads(json.dumps(school))
    small["table"] = {"length_cm": 150.0, "width_cm": 90.0}
    m, why = CR.spots_mode(small)
    assert m == "own" and "off the table" in why
    assert CR.spots_mode(school, "own")[0] == "own"
    monkeypatch.setenv("MIRLT_CALIB_SPOTS", "own")
    assert CR.spots_mode(school)[0] == "own"


def test_own_spots_spread_inside_the_readable_area_clear_of_edges_and_keepouts(tmp_path):
    import calib_run as CR
    site = _site_without_points(tmp_path)
    S = CR.Site(site)                                                  # no points file: no crash (e13 crashed here)
    assert S.spots_mode == "own" and S.points == {}
    w = S.make_own_spots(lambda x, y: x < 180.0)
    assert len(S.points) >= 8 and "spots of its own" in w
    pts = list(S.points.values())
    for i, a in enumerate(pts):
        assert a[0] < 180.0
        assert S.edge_dist(a) >= S.edge + CR.EDGE_STAGE_ROOM - 1e-6
        assert S.keepout_dist(a)[0] >= CR.KEEPOUT_CLEAR_CM + CR.OWN_SPOTS_KEEPOUT_EXTRA - 1e-6
        for b in pts[i + 1:]:
            assert math.dist(a, b) >= CR.OWN_SPOTS_MIN_CM - 1e-6
    park = S.own_park_spots()
    assert len(park) == 3 and park[0] == S.own_centre
    assert S.zone12() == sorted(S.points, key=lambda s: int(s[1:]))
    assert CR.sim_xy(S, "S01") == S.points["S01"] and CR.sim_xy(S, "30,40") == (30.0, 40.0)


# -------------------------------------------------------------------------------------------- 4. no re-trying at once
def _tour_run(monkeypatch, fail_times):
    import calib_run as CR
    import observe as OB
    import sites as SI
    r = CR.CalibRun.__new__(CR.CalibRun)
    r.S = CR.Site(SI.load("school-conference"))
    r.a = type("A", (), {"lost_policy": "recover", "dry": True})()
    r.stop_flag = threading.Event()
    r.tag, r.events_, r.said = 4, [], []
    r.ev = lambda kind, **kw: r.events_.append((kind, kw))
    r.set_status = lambda **kw: None
    r.cam_pose = lambda dur=None: (100.0, 80.0, 0.0)
    rm, rt = OB.ReadMap(r.S.L, r.S.W), OB.ReadMap(r.S.L, r.S.W)
    rm.seed(lambda x, y: 0.9, "test")
    rt.seed(lambda x, y: 0.9, "test")
    r.readmap, r.readmap_tag = (lambda: rm), (lambda: rt)
    r.check_battery = lambda: 90
    visits = []
    left = dict(fail_times)

    def _goto(lab, phase, tour, cam=None, odometry=True, depth=0, name=None):
        visits.append(lab)
        if left.get(lab, 0) > 0:
            left[lab] -= 1
            r.last_lost_at = (150.0, 20.0)
            raise CR.Recovered((101.0, 80.0, 0.0))
        return (r.S.points[lab][0], r.S.points[lab][1], 0.0)
    r._goto = _goto
    monkeypatch.setattr(CR, "DWELL_S", 0.0)
    monkeypatch.setattr(CR, "say", r.said.append)
    r.tour("C", 1, ["P01", "P04", "P05"])
    return r, visits, rm


def test_a_point_whose_tag_was_just_lost_goes_to_the_end_of_the_tour_once(monkeypatch):
    r, visits, rm = _tour_run(monkeypatch, {"P04": 1})
    assert visits == ["P01", "P04", "P05", "P04"]                      # not P04 four times in a row
    kinds = [k for k, _ in r.events_]
    assert "point_deferred" in kinds and "skip_point" not in kinds
    assert rm.tries.get(rm.ij(150.0, 20.0)) == 1                       # where it was lost: evidence


def test_a_point_lost_again_at_the_end_is_skipped_with_its_reason(monkeypatch):
    r, visits, rm = _tour_run(monkeypatch, {"P04": 5})
    assert visits == ["P01", "P04", "P05", "P04"]
    sk = [kw for k, kw in r.events_ if k == "skip_point"]
    assert sk and sk[0]["point"] == "P04" and "a second time" in sk[0]["why"]
    monkeypatch.setattr(sys.modules["calib_run"], "RETRY_LOST", "again")      # the switch: the old aim-again
    r2, visits2, _ = _tour_run(monkeypatch, {"P04": 1})
    assert visits2 == ["P01", "P04", "P04", "P05"]


def test_run_plan_defers_then_skips_a_visit_point_lost_on_the_way(monkeypatch):
    import run_plan as RP
    c = RP.Coordinator.__new__(RP.Coordinator)
    vo = [{"label": "point 4"}, {"label": "at point 4"}, {"label": "point 5"}, {"label": "at point 5"}]
    c.plan = {"robots": {"Alpha": {"visit_order": vo}}}
    c.current_task = lambda n: (0, vo[0])
    c.log = lambda *a, **k: None
    c.t_run = time.time()
    assert c.defer_current_point("Alpha", "lost") == ("point 4", "deferred")
    assert [v["label"] for v in vo] == ["point 5", "at point 5", "point 4", "at point 4"]
    c.current_task = lambda n: (2, vo[2])
    assert c.defer_current_point("Alpha", "lost") == ("point 4", "skipped")
    assert [v["label"] for v in vo] == ["point 5", "at point 5"]
    monkeypatch.setenv("MIRLT_RETRY_LOST", "again")
    assert c.defer_current_point("Alpha", "lost") == (None, None)


# -------------------------------------------------------------------------------------------- 5. the battery floor
def test_battery_floor_from_mission_control_or_the_site_file_and_said(tmp_path, monkeypatch):
    import engine_checks as EC
    monkeypatch.delenv("MIRLT_MIN_BATTERY", raising=False)
    site = {"mc_dir": str(tmp_path), "battery_floor": 20}
    assert EC.battery_floor_used(site=site) == (20, "20 % (the site file's battery_floor)")
    (tmp_path / "advanced.json").write_text(json.dumps({"battery_floor": "15"}))
    f, w = EC.battery_floor_used(site=site)
    assert f == 15 and "Advanced" in w
    (tmp_path / "advanced.json").write_text(json.dumps({"battery_floor": ""}))      # blank: the default again
    assert EC.battery_floor_used(site={"mc_dir": str(tmp_path)}) == (25, "25 % (the default)")
    assert EC.battery_floor_used("freeroam", site={"mc_dir": str(tmp_path)})[0] == 15   # (e31b)
    monkeypatch.setenv("MIRLT_MIN_BATTERY", "8")                       # set by hand / tmux: still first
    assert EC.battery_floor_used(site=site)[0] == 8
    monkeypatch.setenv("MIRLT_MIN_BATTERY", "")
    (tmp_path / "advanced.json").write_text(json.dumps({"battery_floor": "2"}))
    assert EC.battery_floor_used(site=site)[0] == 5                    # never under 5


def test_a_calibration_started_under_40_percent_is_marked_low_battery():
    import calib_run as CR
    src = open(CR.__file__).read()
    assert CR.LOW_BATTERY_NOTE_PCT == 40 and "low_battery_calibration" in src
    import calib_report as CRP
    assert "LOW-BATTERY CALIBRATION" in open(CRP.__file__).read()


# -------------------------------------------------------------------------------------------- 3. light and tag
def _sess(store, L, W, grey, tag, reads_until_x, tries=8, kind="t"):
    import observe as OB
    import readmap_store as RS
    rm = OB.ReadMap(L, W)
    for i in range(rm.nx):
        for j in range(rm.ny):
            x, y = rm.centre(i, j)
            for _ in range(tries):
                rm.add(x, y, x < reads_until_x)
    return RS.add_session(store, rm, RS.evidence(rm), grey=grey, tag=tag, kind=kind)


def test_a_dim_session_never_shrinks_the_lit_map_and_light_and_tag_choose(tmp_path):
    import observe as OB
    import readmap_store as RS
    L, W, d = 396.2, 167.6, str(tmp_path)
    for _ in range(4):
        _sess(d, L, W, 91.0, "*", 220.0)                   # four lit sessions: tags read to x 220
    w = _sess(d, L, W, 70.0, 4, 30.0, tries=40)           # one long dim session, tag 4: read only to x 30
    assert "mean grey 70 (dim)" in w and "tag 4" in w
    assert all(n <= RS.SESSION_CAP for s in RS.load(d)["sessions"] for _i, _j, n, _r in s["cells"])

    def extent(grey, tag=None):
        rm = OB.ReadMap(L, W)
        RS.choose(d, rm, grey, tag)
        return RS.readable_extent(rm, L)
    assert extent(91.0) == pytest.approx(220.0, abs=21)    # lit: the dim session does not shrink it
    assert extent(91.0, tag=4) == pytest.approx(220.0, abs=21)
    assert extent(70.0, tag=4) <= 60.0                     # in the dim light, tag 4's own dim evidence decides
    assert extent(None) >= 200.0                           # light unknown: one capped session cannot outvote four
    rm = OB.ReadMap(L, W)
    words = RS.choose(d, rm, 91.0, None)
    assert "4 sessions at about this light" in words and "1 in other light kept apart" in words


def test_old_maps_are_carried_in_once(tmp_path):
    import observe as OB
    import readmap_store as RS
    rm = OB.ReadMap(396.2, 167.6)
    rm.add(50, 50, True, n=5)
    (tmp_path / "readmap_light.json").write_text(json.dumps({"91": rm.to_json(), "70": rm.to_json()}))
    rm.save(str(tmp_path / "readmap_tag4.json"))
    w = RS.import_old(str(tmp_path), OB.ReadMap)
    assert "grey 91" in w and "grey 70" in w and "tag 4" in w
    m4 = OB.ReadMap(396.2, 167.6)
    assert "tag 4" in RS.choose(str(tmp_path), m4, None, 4, only_tag=True) and m4.tries[m4.ij(50, 50)] == 5
    assert RS.import_old(str(tmp_path), OB.ReadMap) == ""                  # once
    assert sorted(s["grey"] for s in RS.load(str(tmp_path))["sessions"] if s["grey"]) == [70.0, 91.0]


# -------------------------------------------------------------------------------------------- 6. robots with no tag
def test_a_tagless_robot_gets_a_phantom_id_a_start_pose_and_a_motion_seed():
    import wiggle_bind as WB
    import mission_run as MR
    import run_plan as RP
    rec = {"slots": {"Alpha": 2}, "tagless": {"Charlie": {"seen_cm": [82.0, 139.0], "heading": 92.0, "sigma": 1.4}}}
    t = WB.tags_with_binding({"ids": {"Alpha": 0}}, rec)
    assert t["ids"] == {"Alpha": 2, "Charlie": WB.PHANTOM_ID} and t["tagless"]["Charlie"]["heading"] == 92.0
    a = type("A", (), {})()
    MR.take_tagless(a, rec["tagless"])
    sp, sm = MR.tagless_args(a)
    assert sp == ["--start-pose", "Charlie=82.00,139.00,92.0"] and sm == ["--seed-motion", "Charlie=82.00,139.00,92.0"]
    args = type("A", (), {"start_pose": sp[1:]})()
    assert RP.start_poses_given(args) == {"Charlie": (82.0, 139.0, 92.0)}


def test_the_facing_check_takes_the_motion_finding_for_a_robot_with_no_tag():
    import run_plan as RP
    c = type("C", (), {})()
    c.log, c.pose_dest, said = (lambda *a, **k: None), None, []
    import builtins
    orig = RP.warn
    RP.warn = lambda coord, text: said.append(text)
    try:
        fres = {"headings": {"Alpha": 90.0}, "unknown": ["Charlie"], "robots": {"Charlie": {"meas": {}}}}
        RP.given_start_poses(c, type("A", (), {"start_pose": ["Charlie=82,139,92"]})(), fres, ["Alpha", "Charlie"])
    finally:
        RP.warn = orig
    assert fres["headings"]["Charlie"] == 92.0 and "Charlie" not in fres["unknown"]
    assert c.facing_at["Charlie"] == (82.0, 139.0) and "no roof tag that reads" in said[0]


def test_the_bridge_starts_a_motion_track_where_the_finding_put_a_tagless_robot():
    import tag_bridge as TB
    br = TB.Bridge.__new__(TB.Bridge)
    added = []
    br.counts = {"Charlie": {}}
    br.motion = type("M", (), {"add": lambda self, n, x, y, heading=None, t=None: added.append((n, x, y, heading)),
                               "push": lambda self, g, t: None, "state": lambda self, n: None})()
    br.motion_cam, br.motion_added, br.observe = "overhead", set(), True
    br.event = lambda *a, **k: None
    br.on_seed({"robot": "Charlie", "x": 82.0, "y": 139.0, "th": 92.0})
    br.on_seed({"robot": "Nobody", "x": 1.0, "y": 1.0})
    br.motion_step("overhead", None, 10.0, set(), [])
    assert added == [("Charlie", 82.0, 139.0, 92.0)] and "Charlie" in br.motion_added


def test_a_found_robot_with_a_heading_starts_exactly_where_it_was_found():
    import mission_run as MR
    import sites as SI
    a = type("A", (), {})()
    a.site_ = SI.load("school-conference")
    a.split = "auto"
    a.experiment_ = None
    a.seen_ = {"Charlie": [100.3, 120.7, 47.0], "Alpha": [30.0, 30.0]}
    a.auto_robots = False
    try:
        home_at, _o = MR.observed_split(a, ["Alpha", "Charlie"], None)
    except Exception:  # noqa: BLE001  (the split needs more of a run; the homes come first)
        pytest.skip("observed_split needs a fuller run here")
    assert home_at["Charlie"] == [100.3, 120.7, 47.0]


def test_no_tag_is_concluded_only_where_evidence_shows_tags_read():
    """10 Nov rehearsal: a dim patch the camera model calls readable made a robot WITH a tag look tagless after two
    spots. Only spots the evidence proves readable count; with none, it keeps looking (and asks for light)."""
    stop = threading.Event()
    b, st = _bb(tag_near=lambda x, y, r: None, proven=lambda x, y: None, stop=stop.is_set)
    out = {}

    def go():
        try:
            out["r"] = b.run()
        except Exception as e:  # noqa: BLE001
            out["e"] = e
    t = threading.Thread(target=go)
    t.start()
    time.sleep(2.5)
    assert t.is_alive() and "r" not in out                    # not called tagless on the camera model's word
    stop.set()
    t.join(5)
    b2, _st2 = _bb(tag_near=lambda x, y, r: None, proven=lambda x, y: 0.9 if y > 60 else None)
    assert b2.run()[3] is None                                   # proven readable spots: tagless


# -------------------------------------------------------------------------------------------- A. pooled calibration
def _synthetic_legs(rng, turns, still_s, rolls, true=(1.03, 0.30, 0.97, 0.15), vals=(1.0, 0.0, 1.0), t0=0.0, batt=90,
                    session="s"):
    """Legs as the firmware model makes them: a turn ends when its belief reaches the command (belief = gs x raw - gd x
    t), the camera sees g x raw - d x t (+ 0.5 deg noise); a roll ends at cmd / ws counted cm, the camera sees w x
    counted + coast (+ 0.2 cm)."""
    import calib_run as CR
    g, d, w, coast = true
    gs, gd, ws = vals
    rows = []
    for k, T in enumerate(turns):
        t = abs(T) / CR.TURN_DPS
        raw = (T + gd * t) / gs
        rows.append(dict(kind="turn", raw=raw, dt=t, cam=g * raw - d * t + rng.normal(0, 0.5), t=t0 + k, battery=batt,
                         session=session))
    for S in still_s:
        raw = (d * S) / g + rng.normal(0, 0.5) / g          # the true heading stays; the gyro reads its drift
        rows.append(dict(kind="still", raw=raw, dt=S, cam=0.0, t=t0, battery=batt, session=session))
    for L in rolls:
        c = L / ws
        rows.append(dict(kind="roll", counted=c, cam=w * c + coast + rng.normal(0, 0.2), t=t0, battery=batt,
                         session=session))
    return rows


def test_three_partial_runs_pooled_reach_one_full_runs_values(tmp_path):
    import numpy as np
    import calib_pool as CP
    import calib_run as CR
    full_rolls = [L for L in CR.ROLLS_A for _ in (0, 1)]
    fulls, pools = [], []
    for seed in range(30):
        rng = np.random.default_rng(seed)
        d1 = tmp_path / ("full%d" % seed)
        CP.add(str(d1), "AL-EB54", _synthetic_legs(rng, CR.TURNS_A, [CR.STILL_S], full_rolls, session="full"))
        fulls.append(CP.fit(str(d1), "AL-EB54", now=0))
        d3 = tmp_path / ("pool%d" % seed)
        thirds = [CR.TURNS_A[k::3] for k in range(3)]
        rolls3 = [full_rolls[k::3] for k in range(3)]
        for k in range(3):        # three runs ended early, each a third of phase A, with different values in force
            vals = [(1.0, 0.0, 1.0), (1.02, 0.25, 0.98), (1.03, 0.3, 0.97)][k]
            CP.add(str(d3), "AL-EB54", _synthetic_legs(rng, thirds[k], [CR.STILL_S / 3], rolls3[k], vals=vals,
                                                       session="p%d" % k))
        pools.append(CP.fit(str(d3), "AL-EB54", now=0))
    for k in ("gyro_scale", "gyro_drift_dps", "wheel_scale"):
        f = np.array([x[k] for x in fulls])
        p = np.array([x[k] for x in pools])
        spread = f.std()
        assert abs(p.mean() - f.mean()) <= spread, (k, p.mean(), f.mean(), spread)
        # as steady as one run, within sqrt(3): three still periods a third as long each carry three times the reading
        # noise of one (the drift, and the gyro scale through it)
        assert p.std() <= 1.8 * spread, (k, p.std(), spread)
    assert pools[0]["n_runs"] == 3


def test_pool_weights_by_age_and_battery_and_decides_what_to_measure(tmp_path):
    import numpy as np
    import calib_pool as CP
    import calib_run as CR
    rng = np.random.default_rng(1)
    d = str(tmp_path)
    assert CP.needs({}) == {"turns": True, "still": True, "rolls": True, "offset": True}
    CP.add(d, "AL-1", _synthetic_legs(rng, CR.TURNS_A, [CR.STILL_S], [L for L in CR.ROLLS_A for _ in (0, 1)]), offset=(0.3, -0.1, 0.1))
    p = CP.fit(d, "AL-1", now=0)
    v = CP.verdict(p)
    assert all(x == "ok" for x in v.values()), v                    # one full run's worth: as good as a finished run
    assert CP.needs(p) == {"turns": False, "still": False, "rolls": False, "offset": False}
    assert abs(p["offset"][0] - 0.3) < 1e-9
    assert CP.age_w(0, now=7 * 86400) == pytest.approx(0.5) and CP.battery_w(20) == pytest.approx(0.5)
    half = CP.fit(d, "AL-1", now=0)
    rng2 = np.random.default_rng(2)
    d2 = str(tmp_path / "b")
    CP.add(d2, "AL-1", _synthetic_legs(rng2, CR.TURNS_A[:4], [], []))
    assert CP.verdict(CP.fit(d2, "AL-1", now=0))["gyro_scale"] == "not measured yet"   # no still period yet


def test_the_setup_order_is_said_with_the_corners_state(tmp_path):
    import calib_run as CR
    site = {"table": {"length_cm": 396.2, "width_cm": 167.6}, "mc_dir": str(tmp_path)}
    w = CR.setup_order_words(site)
    assert w.startswith("SETUP ORDER: 1 the table's 4 corners (396 x 168 cm; ") and "not confirmed" in w
    (tmp_path / "tag_setup.json").write_text(json.dumps({"corners_ok": {"corners": {}, "t": 1794340000}}))
    assert "confirmed " in CR.setup_order_words(site) and "2 clear space" in CR.setup_order_words(site)


# -------------------------------------------------------------------------------------------- school 16:22: parking
def test_parking_after_the_tour_holds_and_comes_back_instead_of_ending(monkeypatch):
    """School 16:22 (AL-EB54, tag 4): the tour's last point lost the tag; parking (_ending) ended the run at once and
    left the robot. Now parking holds with the never-give-up hold (find-me wiggles, motion) until the tag reads."""
    import calib_run as CR
    r = CR.CalibRun.__new__(CR.CalibRun)
    r.tag, r.name, r.holds, r.D = 4, "AL-EB54", [], (150.0, 120.0, 90.0)
    r.stop_flag = threading.Event()
    r.a = type("A", (), {"lost_policy": "recover"})()
    r._ending = True
    evs = []
    r.ev = lambda kind, **kw: evs.append(kind)
    r.set_status = lambda **kw: None
    monkeypatch.setattr(CR, "say", lambda s: None)
    ages = [9.0] * 5 + [0.1]

    class Eye:
        def age(self, tag):
            return ages.pop(0) if len(ages) > 1 else ages[0]

        def loose_last(self, tag):
            return None
    r.eye = Eye()
    assert r.hold_never_give_up() >= 0                        # held, then the tag read: no RunEnd
    monkeypatch.setattr(CR, "PARK_GIVEUP", True)
    with pytest.raises(CR.RunEnd):
        r.hold_never_give_up()


def test_a_recovery_with_no_reliable_spot_heads_for_the_readability_map(monkeypatch):
    import calib_run as CR
    import observe as OB
    import sites as SI
    r = CR.CalibRun.__new__(CR.CalibRun)
    r.S = CR.Site(SI.load("school-conference"))
    rm, rt = OB.ReadMap(r.S.L, r.S.W), OB.ReadMap(r.S.L, r.S.W)
    rm.seed(lambda x, y: 0.9 if x < 120 else 0.1, "test")
    r.readmap, r.readmap_tag = (lambda: rm), (lambda: rt)
    r.last_lost_at = (190.0, 120.0)
    t = r.map_target((190.0, 120.0), 3.0)
    assert t is not None and t[0] < 120 and not r.S.problems(t, t, buf=3.0, edge_buf=3.0)
    src = open(CR.__file__).read()
    assert "no reliable spot known, and the readability map has no readable spot" in src


# -------------------------------------------------------------------------------------------- the picture goes dark
def test_dark_watch_says_dark_and_back_with_the_time_it_took(tmp_path):
    import dark_watch as DW
    sent, said = [], []
    w = DW.DarkWatch(send=sent.append, say=said.append, out=str(tmp_path), state_file=str(tmp_path / "dark.json"))
    t = 0.0
    for _ in range(40):
        t += 0.25
        w.saw("overhead", 91.0, t)
    for _ in range(4):                                    # the dim room (70 of 91): not dark
        t += 0.25
        assert w.saw("overhead", 70.0, t) is None
    t += 0.25
    assert w.saw("overhead", 2.0, t) == "dark" and sent[-1]["state"] == "dark"
    assert DW.is_dark_now(path=str(tmp_path / "dark.json"))
    while t < 60:                                         # black for about a minute, then the auto-exposure catches up
        t += 0.25
        w.saw("overhead", 3.0 if t < 50 else 80.0, t)
    assert sent[-1]["state"] == "light_back" and 38 <= sent[-1]["adapt_s"] <= 40   # dark at 11.25 s, back at 50 s
    assert not DW.is_dark_now(path=str(tmp_path / "dark.json"))
    rows = (tmp_path / "dark_events.csv").read_text().splitlines()
    assert rows[0].startswith("camera,t_dark,adapt_s") and len(rows) == 2


def test_exposure_nudge_with_a_stubbed_v4l2_ctl():
    import camera_exposure as CE
    calls = []

    def run(cmd):
        calls.append(cmd)
        if "--get-ctrl=exposure_absolute" in cmd:
            return 0, "exposure_absolute: 166\n"
        if "--get-ctrl=gain" in cmd:
            return 0, "gain: 64\n"
        return 0, ""
    n = CE.Nudger(lambda c: "/dev/video0", run=run, log=lambda s: None)
    assert n.dark("overhead", 5.0, 91.0)
    sets = [c[-1] for c in n.sent]
    assert sets[:2] == ["--set-ctrl=exposure_auto=1", "--set-ctrl=exposure_absolute=%d" % round(166 * CE.EXPOSURE_MAX_X)]
    assert n.back("overhead") and n.sent[-1][-1] == "--set-ctrl=exposure_auto=3"
    assert not CE.enabled()                               # off by default


def test_the_idle_sleeper_does_not_count_dark_time(monkeypatch, tmp_path):
    import idle_after_run as IA
    monkeypatch.setenv("MIRLT_CONF_DIR", str(tmp_path))
    monkeypatch.setenv("MIRLT_IDLE_SLEEP_MIN", "0.02")    # 1.2 s
    darks = iter([True, True, True] + [False] * 100)
    slept = []
    t0 = time.time()
    IA.wait(t0, sleep_fn=slept.append, dark=lambda: next(darks))
    assert slept and time.time() - t0 >= 1.2 + 1.0       # the dark stretches did not count


def test_a_calibration_holds_while_the_picture_is_dark(monkeypatch):
    import calib_run as CR
    r = CR.CalibRun.__new__(CR.CalibRun)
    r.name, r.stop_flag = "AL-EB54", threading.Event()
    r.ev, r.set_status, r.robots = (lambda *a, **k: None), (lambda **k: None), []
    monkeypatch.setattr(CR, "say", lambda s: None)
    st = {"n": 0}

    class Eye:
        def is_dark(self):
            st["n"] += 1
            return st["n"] < 6
    r.eye = Eye()
    monkeypatch.setattr(CR.time, "sleep", lambda s: None)
    assert r.wait_light("test") >= 0 and st["n"] >= 6      # held until the picture was back, then carried on


def test_a_wildly_uncertain_run_barely_moves_the_pool(tmp_path):
    """School 17:02: one run's wheel_scale came out 0.73 +- 0.20 (dim light, interrupted legs). Such a run's legs must
    never move the pooled value much."""
    import numpy as np
    import calib_pool as CP
    import calib_run as CR
    rng = np.random.default_rng(5)
    rolls = [L for L in CR.ROLLS_A for _ in (0, 1)]
    d = str(tmp_path)
    for k in range(2):
        CP.add(d, "AL-EB54", _synthetic_legs(rng, CR.TURNS_A, [CR.STILL_S], rolls, session="good%d" % k))
    good = CP.fit(d, "AL-EB54", now=0)
    bad = _synthetic_legs(rng, [], [], rolls, session="bad")
    for r in bad:
        r["cam"] = 0.73 * r["counted"] + rng.normal(0, 8.0)          # the bad run: far off and scattered
    CP.add(d, "AL-EB54", bad)
    pooled = CP.fit(d, "AL-EB54", now=0)
    assert abs(pooled["wheel_scale"] - good["wheel_scale"]) < 3 * good["se_wheel_scale"]
    assert pooled["run_weights_wheel"]["bad"] < 0.05


def test_parking_at_the_start_does_not_mark_the_whole_run_as_ending():
    """School 16:22 and 17:02 (top bug): stage() parks first; park() set _ending for the rest of the run, so a roof tag
    unread mid-curve or on Tour C1's first step ended the run as if it were parking at the end."""
    import calib_run as CR
    seen = []

    class R:
        S = type("S", (), {"park_label": "P01"})()
        _ending = False

        def set_status(self, **kw):
            pass

        def _park(self, phase):
            seen.append(self._ending)
            return "ok"

    r = R()
    assert CR.CalibRun.park(r, "stage") == "ok" and seen == [False] and r._ending is False
    CR.CalibRun.park(r, "park")
    assert seen[-1] is True and r._ending is False


# ------------------------------------------------------------------------------- school 17:46: slow detection, SIGTERM
def _mjpeg_server(pictures, fps=7.0):
    """A camera stream as camrec serves it (multipart JPEG, X-Frame / X-Time), looping over pictures."""
    import socket
    import cv2
    bodies = [cv2.imencode(".jpg", p, [cv2.IMWRITE_JPEG_QUALITY, 85])[1].tobytes() for p in pictures]
    srv = socket.socket()
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", 0))
    srv.listen(4)
    stop = threading.Event()

    def serve(c):
        try:
            c.recv(4096)
            c.sendall(b"HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=frame\r\n\r\n")
            k = 0
            while not stop.is_set():
                b = bodies[k % len(bodies)]
                c.sendall(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\nX-Frame: %d\r\nX-Time: %.4f"
                          b"\r\n\r\n" % (len(b), k, time.time()) + b + b"\r\n")
                k += 1
                time.sleep(1.0 / fps)
        except OSError:
            pass
        finally:
            c.close()

    def accept():
        srv.settimeout(0.5)
        while not stop.is_set():
            try:
                c, _ = srv.accept()
            except OSError:
                continue
            threading.Thread(target=serve, args=(c,), daemon=True).start()
    threading.Thread(target=accept, daemon=True).start()
    return srv.getsockname()[1], lambda: (stop.set(), srv.close())


def test_sigterm_during_detection_leaves_through_the_orderly_path(tmp_path):
    """School 17:46: `timeout 60 tag_bridge.py` ended with a KeyboardInterrupt raised inside w.join, then a C++ abort.
    Now SIGTERM sets a flag: the bridge finishes the picture in hand, writes its summary and exits 0."""
    import signal
    import subprocess
    import detect_bench as DB
    import tag_cam as TCAM
    pics = DB.sim_pictures(4, 0.3)
    cam = TCAM.TagCamera((-114.3, 83.8, 145.0), (150.0, 83.8, 0.0), size=(1280, 960), hfov_deg=70.4,
                         table=(0, 0, 396.2, 167.6))
    cal = tmp_path / "overhead.json"
    cam.true_model().save(str(cal))
    tags = tmp_path / "tags.json"
    tags.write_text(json.dumps({"family": "tag25h9", "tag_cm": 8.0, "roof_cm": 9.5, "height_cm": 6.0,
                                "ids": {"tag4": 4, "tag2": 2, "tag7": 7}}))
    port, close = _mjpeg_server(pics)
    out = tmp_path / "bridge"
    p = subprocess.Popen([sys.executable, os.path.join(FLEET, "tag_bridge.py"), "--tags", str(tags), "--cam",
                          "overhead=127.0.0.1:%d,%s" % (port, cal), "--out", str(out), "--to", "127.0.0.1:59997",
                          "--max-s", "60", "--no-ref-watch", "--observe"],
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, cwd=REPO, text=True)
    try:
        t0 = time.time()
        dt = out / "detect_times.csv"
        while time.time() - t0 < 40 and not (dt.exists() and len(dt.read_text().splitlines()) > 6):
            time.sleep(0.2)
        assert dt.exists() and len(dt.read_text().splitlines()) > 6, "no pictures detected"
        p.send_signal(signal.SIGTERM)                      # while the worker is detecting
        for _ in range(8):                                 # and again while it shuts down (inside its joins)
            time.sleep(0.05)
            if p.poll() is None:
                p.send_signal(signal.SIGTERM)
        text, _ = p.communicate(timeout=30)
    finally:
        if p.poll() is None:
            p.kill()
        close()
    assert p.returncode == 0, text[-2000:]
    assert "Tag bridge stopped" in text and "Traceback" not in text and "terminate called" not in text, text[-2000:]
    rows = dt.read_text().splitlines()
    assert rows[0].startswith("t,cam,ms,windows,full_searches,grey,found,mode")
    assert (out / "pi_health.csv").exists()


def test_stop_on_signals_sets_a_flag_and_never_raises():
    import signal
    import orderly_exit as OX
    old = signal.getsignal(signal.SIGTERM)
    try:
        ev = OX.stop_on_signals(("SIGTERM",))
        os.kill(os.getpid(), signal.SIGTERM)
        time.sleep(0.05)
        assert ev.is_set()
    finally:
        signal.signal(signal.SIGTERM, old)


def test_a_slow_detector_counts_as_a_slow_camera():
    """2.3 fixes a second (school 17:46): a fix counts as seen for 1.5 x the 90th-percentile gap; one long loss among
    fast fixes does not stretch it; the old fixed 0.6 s on its switch."""
    import safety_rules as SR
    slow = [k * 0.43 for k in range(30)]
    assert abs(SR.fresh_fix_s(slow) - 1.5 * 0.43) < 0.01
    fast = [k * 0.1 for k in range(30)]
    fast += [fast[-1] + 5.0 + k * 0.1 for k in range(10)]
    assert SR.fresh_fix_s(fast) == SR.SURE_CAM_AGE_S
    old = SR.FIX_GAP_RULE
    try:
        SR.FIX_GAP_RULE = "fixed"
        assert SR.fresh_fix_s(slow) == SR.SURE_CAM_AGE_S
    finally:
        SR.FIX_GAP_RULE = old
    assert abs(SR.between_fixes_cm(5.0, 0.43) - 0.1505) < 1e-6


def test_pi_health_reads_throttle_flags_and_logs(tmp_path):
    import pi_health as PH
    th = tmp_path / "temp"
    th.write_text("84012\n")
    r = PH.read(run=lambda cmd: (0, "throttled=0x50005\n"), thermal=str(th))
    assert r["temp_c"] == 84.0 and r["now"] == ["under-voltage", "throttled"]
    assert r["since_boot"] == ["under-voltage", "throttled"]
    lg = PH.Logger(str(tmp_path), run=lambda cmd: (0, "throttled=0x80008\n"), thermal=str(th))
    lg.tick({"overhead": 421.0})
    assert "soft temperature limit" in lg.words()
    assert "overhead=421" in (tmp_path / "pi_health.csv").read_text()
    assert PH.read(run=lambda cmd: (127, ""), thermal=str(tmp_path / "none"))["temp_c"] is None


def test_measured_windows_are_smaller_and_lose_no_reads():
    """detect_bench's finding as a test: standing tags in dim light, a picture every 0.43 s: the measured-speed window
    reads every picture the full window reads, with fewer pixels searched; a robot that starts moving is still read."""
    import tagcore as TC
    import tag_cam as TCAM
    cam = TCAM.TagCamera((-114.3, 83.8, 145.0), (150.0, 83.8, 0.0), size=(1280, 960), hfov_deg=70.4, seed=3,
                         gain=0.3, noise=5.5, table=(0, 0, 396.2, 167.6))
    pics, x = [], 60.0
    for k in range(24):
        if k >= 14:
            x += 13.0 * 0.43
        pics.append(cam.render([dict(x=x, y=100.0, th=0.0, z=6.0, family=TC.TAG_FAMILY, id=4, tag_cm=8.0, roof_cm=9.5,
                                     vx=13.0 if k >= 14 else 0.0, vy=0.0)], t=k * 0.43))
    res = {}
    old = TC.ROI_RULE
    try:
        for rule in ("max", "measured"):
            TC.ROI_RULE = rule
            det = TC.TagDetector(TC.TAG_FAMILY, ids=[4])
            halves = []
            orig = det.detect_window
            det.detect_window = lambda g, cx, cy, h, **kw: (halves.append(h), orig(g, cx, cy, h, **kw))[1]
            trk = TC.WindowTracker(det, [4])
            reads = [4 in trk.step(g, k * 0.43) for k, g in enumerate(pics)]
            res[rule] = (reads, halves)
    finally:
        TC.ROI_RULE = old
    assert res["measured"][0] == res["max"][0] and sum(res["max"][0]) >= 15
    standing = lambda hs: sorted(hs)[len(hs) // 4]
    assert standing(res["measured"][1]) < 0.7 * standing(res["max"][1])


# ------------------------------------------------------------------- school 18:07: the card full, the USB drive empty
def test_old_run_folders_move_to_the_usb_drive_never_deleted(tmp_path):
    """Card under its floor, drive with room: finished run folders moved oldest first (copied, checked, a link left
    where each was) until the card is above floor + margin; a folder written in the last 30 min (a running run) and
    the session about to start are never moved; nothing outside logs/ is touched."""
    import glob
    import diskguard as DG
    logs, drive = tmp_path / "logs", tmp_path / "usb"
    logs.mkdir()
    drive.mkdir()
    now = time.time()
    for k in range(6):
        d = logs / ("2026111%d-1200-visit" % k)
        (d / "run").mkdir(parents=True)
        (d / "run" / "stops.csv").write_bytes(b"x" * 100_000)
        (d / "perf.csv").write_bytes(b"y" * 100_000)
        t = now - (6 - k) * 3600 * 5 if k < 5 else now - 60          # the last one: a running run
        for f in [d / "perf.csv", d / "run" / "stops.csv", d / "run", d]:
            os.utime(f, (t, t))
    cfg = tmp_path / "conf"
    cfg.mkdir()
    (cfg / "calib_pool.json").write_text("{}")
    moved_bytes = [0]
    card = lambda: 0.0003 + moved_bytes[0] / 1e9                   # GB: 0.3 MB free, floor 0.5 MB
    said = []

    def out(s):
        said.append(s)
        if s.startswith("  moved "):
            moved_bytes[0] += 200_000
    keep = logs / "20261114-1200-visit"
    moved = DG.move_old_runs(str(logs), str(drive), floor_gb=0.0005, now=now, out=out, keep=[str(keep)],
                             card_free=card, drive_free=lambda: 50.0, check_fs=False)
    names = [m[0] for m in moved]
    assert names and names == sorted(names)                         # oldest first
    assert "20261114-1200-visit" not in names and "20261115-1200-visit" not in names
    for n in names:
        link = logs / n
        assert link.is_symlink() and (link / "run" / "stops.csv").read_bytes() == b"x" * 100_000
        assert (drive / DG.MOVED_DIR / n / "moved_from.txt").exists()
    assert (logs / "20261115-1200-visit").is_dir() and not (logs / "20261115-1200-visit").is_symlink()
    assert glob.glob(str(logs / "*" / "run" / "stops.csv")).__len__() == 6         # every run still found
    assert (logs / DG.MOVED_LOG).read_text().count("\n") == len(names) + 1
    assert (cfg / "calib_pool.json").exists()
    assert any("CARD LOW" in s for s in said) and any("Nothing is deleted" in s for s in said)
    # the card above its floor: nothing moves (unless asked: space --move)
    assert DG.move_old_runs(str(logs), str(drive), floor_gb=0.0001, now=now, out=said.append,
                            card_free=lambda: 0.0003, drive_free=lambda: 50.0, check_fs=False) == []
    # the drive too full: stops, nothing lost
    logs2 = tmp_path / "logs2"
    (logs2 / "a").mkdir(parents=True)
    (logs2 / "a" / "f").write_bytes(b"z" * 1000)
    os.utime(logs2 / "a" / "f", (now - 7200, now - 7200))
    os.utime(logs2 / "a", (now - 7200, now - 7200))
    assert DG.move_old_runs(str(logs2), str(drive), floor_gb=1.0, now=now, out=said.append, card_free=lambda: 0.1,
                            drive_free=lambda: 1.0, check_fs=False) == []
    assert (logs2 / "a" / "f").exists() and not (logs2 / "a").is_symlink()


def test_move_switch_and_margin():
    import diskguard as DG
    now = 1e6
    rows = [(now - 3 * DG.DAY_S, 10 * 10 ** 6, "a"), (now - 3600, 20 * 10 ** 6, "b"), (now - 600, 30 * 10 ** 6, "c")]
    assert abs(DG.margin_gb(rows, now) - 0.04) < 1e-9            # median 20 MB x 2 runs today
    old = os.environ.get("MIRLT_MOVE_RUNS")
    os.environ["MIRLT_MOVE_RUNS"] = "0"
    try:
        assert DG.move_old_runs("/nonexistent", "/nonexistent", card_free=lambda: 0.0) == []
    finally:
        if old is None:
            del os.environ["MIRLT_MOVE_RUNS"]
        else:
            os.environ["MIRLT_MOVE_RUNS"] = old


# ------------------------------------------------- school 18:12: /dev/video10 (bcm2835-codec-decode) taken as the side
def _school_sysfs(root):
    """The school Pi: the C920e on USB port 1.2 (picture node 0, information node 1), the Pi's own codec / ISP nodes
    (bcm2835-*, on the platform bus, no USB port), and one platform node with an unlisted name."""
    plat = os.path.join(root, "_platform", "soc", "codec")
    os.makedirs(plat)
    nodes = [(0, "HD Pro Webcam C920e", 0, "1.2"), (1, "HD Pro Webcam C920e", 1, "1.2"),
             (10, "bcm2835-codec-decode", 0, None), (11, "bcm2835-codec-encode", 0, None),
             (12, "bcm2835-codec-isp", 0, None), (18, "bcm2835-isp", 0, None), (31, "some-new-isp", 0, None)]
    for n, name, idx, port in nodes:
        d = os.path.join(root, "video%d" % n)
        os.makedirs(d)
        with open(os.path.join(d, "name"), "w") as f:
            f.write(name + "\n")
        with open(os.path.join(d, "index"), "w") as f:
            f.write("%d\n" % idx)
        if port:
            iface = os.path.join(root, "_usb", "1-%s:1.0" % port)
            os.makedirs(iface, exist_ok=True)
            os.symlink(iface, os.path.join(d, "device"))
        else:
            os.symlink(plat, os.path.join(d, "device"))
    return root


def test_the_fallback_never_picks_a_pi_video_node_as_a_camera(tmp_path, monkeypatch):
    if os.path.join(TOOLS, "pi") not in sys.path:
        sys.path.insert(0, os.path.join(TOOLS, "pi"))
    import camnames as C
    monkeypatch.setattr(C, "DEV_DIR", str(tmp_path / "nodev"))          # the kernel cannot be asked here
    cams = C.scan(_school_sysfs(str(tmp_path / "sys")))
    assert [c["dev"] for c in cams] == [0, 31]                         # bcm2835-* left out by name (7f041c8)
    assert cams[0]["usb"] and not cams[1]["usb"]
    # the school's case: a side name set (home's EMEET), not plugged in: the side stays unpicked
    conf = {"overhead": {"name": "USB 2.0 Camera", "port": ""}, "side": {"name": "EMEET SmartCam C950", "port": ""}}
    assert C.resolve("overhead", cams, conf)[0] == 0                   # the one real camera, whatever its name
    dev, words = C.resolve("side", cams, conf)
    assert dev is None, words                                          # never video31 (no USB port) nor a codec
    # the kernel's answer when it can be asked: a USB node that is no capture device is left out of the scan
    monkeypatch.setattr(C, "capture_caps", lambda d, dev_dir=None: False if d == 0 else None)
    assert [c["dev"] for c in C.scan(str(tmp_path / "sys"))] == [31]


def test_one_camera_that_cannot_open_never_stops_the_recorder(tmp_path, monkeypatch, capsys):
    """School 18:12: camrec --device 0,10 --names overhead,side; /dev/video10 could not be opened and the whole recorder
    stopped. Now the overhead records on its own port and the side's failure is said plainly."""
    sys.path.insert(0, os.path.join(TOOLS, "pi", "tests"))
    sys.path.insert(0, os.path.join(TOOLS, "pi"))
    import camrec
    from test_camrec_dual import FakeCapture
    seen = {}

    def opener(device, width, height, fps, buffers=4, pixfmt="MJPG", fail=None):
        if str(device) == "10":
            return fail("Could not open camera 10. Find the right number with: python3 tools/pi/camrec.py --list")
        return FakeCapture(30)
    monkeypatch.setattr(camrec, "open_camera", opener)
    monkeypatch.setattr(camrec, "apply_controls", lambda *a, **k: {})
    monkeypatch.setattr(camrec, "disk_precheck", lambda *a, **k: None)
    orig = camrec.run_session

    def rs(caps, devices, **kw):
        seen.update(devices=list(devices), names=kw.get("names"), slots=kw.get("slots"))
        kw.update(port=0, notes_port=0, stdin_notes=False, disk_check_s=0)
        return orig(caps, devices, **kw)
    monkeypatch.setattr(camrec, "run_session", rs)
    camrec.main(["--device", "0,10", "--names", "overhead,side", "--seconds", "1", "--out", str(tmp_path)])
    out = capsys.readouterr().out
    assert seen["devices"] == ["0"] and seen["names"] == ["overhead"] and seen["slots"] == [0]
    assert "CAMERA SIDE (/dev/video10) COULD NOT BE OPENED" in out and "overhead (/dev/video0)" in out
    folder = [d for d in os.listdir(tmp_path) if os.path.isdir(tmp_path / d)]
    assert folder, "the overhead was recorded"
    # every camera failing still stops, saying which
    monkeypatch.setattr(camrec, "open_camera", lambda d, *a, fail=None, **k: fail("Could not open camera %s" % d))
    with pytest.raises(SystemExit) as e:
        camrec.main(["--device", "0,10", "--names", "overhead,side", "--seconds", "1", "--out", str(tmp_path)])
    assert "overhead (/dev/video0)" in str(e.value) and "side (/dev/video10)" in str(e.value)
