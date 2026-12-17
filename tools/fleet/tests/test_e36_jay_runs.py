"""e36: the fixes for Jay-Sun's school Visit points runs of 16 Dec (docs/build-reports/e36-jay-runs-fixes.md).

Version 2026-12-17e36. Changelog: 2026-12-17e36 first version.

Item 1: a run never ends because robots are quiet, held or out (MIRLT_QUIET_NEVER_END); who is quiet, since when and
the likely cause; the runs' real ender (the 10-rejoin cap of the school Pi's build) reproduced behind its old switch.
Items 4 and 5: the camera guard compares at the picture's own time, measures its limit, resets to the carried picture.
Item 7: one battery rule for the start and the re-check.

    python3 -m pytest tools/fleet/tests/test_e36_jay_runs.py -q
"""
import os
import sys
import types

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import test_keep_going as KG      # noqa: E402  (its plan and coordinator helpers)
import run_plan as RP             # noqa: E402
import safety_group as SG         # noqa: E402


def one(c, name="Alpha"):
    """A coordinator with one robot running: the other was never in this run."""
    other = [n for n in c.names if n != name][0]
    c.names = [name]
    del c.bots[other]
    c.plan = c.without(c.plan, [other])
    return c.bots[name]


def new_coord(**k):
    mm, plan = KG.production_plan()
    c = KG.coord(mm, plan, **k)
    c.args.battery_floor = 25
    c.args.no_rejoin = False
    return c


# ------------------------------------------------------------------------------------------------ item 1: the run-ender

def test_the_16_dec_ender_was_the_ten_rejoin_cap_and_it_is_off(monkeypatch):
    """What ended 171214, 174942, 201216 and 205641: the robot's 11th hold after 10 rejoins, on a build with the cap."""
    for cap, ends in ((False, True), (True, False)):
        monkeypatch.setattr(RP, "REJOIN_NO_CAP", cap)
        monkeypatch.setattr(RP, "QUIET_NEVER_END", cap)
        c = new_coord()
        b = one(c)
        b.rejoins_n = 10
        c.retire(b, "heard again, but nothing moved on for 20 s after it rejoined", kind="restarted")
        c.rejoin_watch()
        assert bool(c.abort) is ends, c.abort


def test_the_last_robot_going_out_does_not_end_the_run(monkeypatch):
    c = new_coord()
    a, b = c.bots["Alpha"], c.bots["Bravo"]
    c.retire(b, "nothing heard", kind="out")
    c.retire(a, "no plan could be made for it (boxed in)", kind="out")
    assert c.abort is None
    assert c.rejoinable(a) and a.retry_at > RP.now()            # it is checked again, with a wait
    c.rejoin_watch()
    assert c.abort is None
    assert any("NO ROBOT IS RUNNING" in s_ and "never ends by itself" in s_ for s_ in c.said)
    # the old way stays behind the switch
    monkeypatch.setattr(RP, "QUIET_NEVER_END", False)
    c = new_coord()
    c.retire(c.bots["Bravo"], "nothing heard", kind="out")
    c.retire(c.bots["Alpha"], "nothing heard", kind="out")
    assert c.abort and c.abort.startswith("every robot is out")


def test_a_silent_robot_is_waited_for_past_90_s_and_named_with_since_when_and_cause():
    c = new_coord()
    b = one(c)
    t = RP.now()
    b.battery, b.wifi_dbm, b.last_heard = 27, -58, t - 400.0
    c.retire(b, "nothing heard from it for 3.0 s (battery dead or WiFi gone)", kind="silent")
    b.out_t = t - 400.0
    c.rejoin_watch()
    assert c.abort is None                                      # 400 s of silence: still waiting (before: 90 s)
    line = [s_ for s_ in c.said if "NO ROBOT IS RUNNING" in s_][-1]
    assert "Alpha" in line and "400 s" in line and "likely a flat battery (27 % when last heard, floor 25 %)" in line
    ev = [k for e, k in c.logged if e == "quiet_wait"][-1]
    assert ev["robots"][0]["robot"] == "Alpha" and ev["robots"][0]["answers"] is False
    al = [x for x in c.live_alerts(t) if x["kind"] == "quiet"]
    assert al and al[0]["title"] == "Alpha is silent" and "does not end by itself" in al[0]["words"]
    # said again only after a minute
    n = len(c.said)
    c.rejoin_watch()
    assert len(c.said) == n


def test_the_cause_follows_the_data():
    c = new_coord()
    a, b = c.bots["Alpha"], c.bots["Bravo"]
    t = RP.now()
    for r in (a, b):
        r.battery, r.wifi_dbm, r.last_heard, r.out, r.out_kind, r.out_t = 80, -55, t - 120.0, "nothing heard", "silent", t
    assert "went quiet together with Bravo" in c.quiet_cause(a, t)[2]
    b.last_heard = t - 0.5
    assert c.quiet_cause(b, t)[1] is True and "it answers" in c.quiet_cause(b, t)[2]
    a.wifi_dbm = -82
    assert "weak WiFi (-82 dBm" in c.quiet_cause(a, t)[2]
    a.wifi_dbm = -55
    assert "cause not shown by its data" in c.quiet_cause(a, t)[2]


def test_every_robot_under_the_battery_floor_ends_the_run_and_says_why():
    c = new_coord()
    b = one(c)
    c.retire(b, "its re-check did not pass", kind="restarted")
    b.battery, b.low_refused = 19, True
    c.rejoin_watch()
    assert c.abort and "every robot is under the battery floor (Alpha 19 %; floor 25 %)" in c.abort
    assert "90 s" not in c.abort


def test_the_others_being_done_does_not_end_the_run_while_a_held_robot_can_come_back(monkeypatch):
    c = new_coord(lost="skip")
    a, b = c.bots["Alpha"], c.bots["Bravo"]
    c.retire(b, "nothing heard", kind="silent")
    for st in a.stat:
        st["status"] = "done"
    c.others_done_t = RP.now() - 500.0
    assert c.finished() is False                                # (before: True 90 s after the others finished)
    c.done_labels = {"at point 2", "at point 4", "at point 6"}   # no point is left waiting for it: the run ends
    assert c.finished() is True and any("no point is left waiting for it" in s_ for s_ in c.said)
    c.done_labels = set()
    b.battery, b.low_refused = 12, True
    assert c.finished() is True                                 # it cannot come back: said, and the run ends
    assert any("cannot rejoin (battery under the 25 % floor)" in s_ for s_ in c.said)
    monkeypatch.setattr(RP, "QUIET_NEVER_END", False)
    b.low_refused = False
    assert c.finished() is True                                 # the old 90 s wait behind the switch


# -------------------------------------------------------------------------------- items 4 and 5: the camera guard

def guard_coord(speed=15.0, age=0.4, n=60, dt=0.1):
    """One robot driving +x at `speed`, a pose row every dt, and a newest picture `age` s old that agrees with where
    the robot was when it was taken."""
    c = new_coord()
    b = one(c)
    c.args.cam_guard_cm = RP.Coordinator.CAM_GUARD_CM
    c.holds_one = lambda: True
    c.carry_on = lambda *a, **k: None
    t = RP.now()
    b.pose_hist = [(t - (n - i) * dt, 100.0 + speed * i * dt, 50.0, 0.0, 0) for i in range(n + 1)]
    b.pose, b.pose_t = b.pose_hist[-1][1:4], t
    xp = 100.0 + speed * (n * dt - age)
    b.cam_hist = [(t - age, t, xp, 50.0, "overhead", 0.0)]
    b.last_cam, b.cam_t, b.last_cam_src = [xp, 50.0, 0.0], t, "cam_bridge:overhead"
    b.own_until = 0.0
    return c, b


def test_a_picture_0_4_s_old_at_15_cm_s_is_no_disagreement(monkeypatch):
    c, b = guard_coord()
    c.cam_guard()
    assert b.guard_since is None and not [e for e, k in c.logged if e == "cam_guard_start"]
    monkeypatch.setattr(RP, "GUARD_AT_PICTURE", False)          # before e36: 6 cm of age alone starts the guard's clock
    c, b = guard_coord(age=0.45)
    c.cam_guard()
    assert b.guard_since is not None


def test_a_real_disagreement_is_still_caught_and_the_reset_is_the_picture_carried_forward(monkeypatch):
    c, b = guard_coord()
    b.cam_hist[-1] = b.cam_hist[-1][:2] + (b.cam_hist[-1][2] - 9.0,) + b.cam_hist[-1][3:]    # camera 9 cm behind
    b.last_cam[0] -= 9.0
    c.cam_guard()
    assert b.guard_since is not None
    b.guard_since -= 1.1
    x_now = b.pose[0]
    c.cam_guard()
    sent = [x for n_, x in c.sent if x.startswith("fpose")]
    assert sent, c.sent
    x_set = float(sent[-1].split()[1])
    assert abs(x_set - (x_now - 9.0)) < 0.5                     # where the robot is NOW by the camera (carried 6 cm)
    assert abs(x_set - b.last_cam[0]) > 5.0                     # not the old picture's own spot
    # a picture taken before that reset says nothing about the pose the reset made
    b.guard_since = None
    c.cam_guard()
    assert b.guard_since is None


def test_the_guard_limit_is_measured_from_driving_comparisons_only():
    c, b = guard_coord()
    C = RP.Coordinator
    for _ in range(80):
        assert c.guard_limit(b, C.CAM_GUARD_CM, None) == C.CAM_GUARD_CM          # standing: nothing measured
    import random
    r = random.Random(1)
    for _ in range(100):
        lim = c.guard_limit(b, C.CAM_GUARD_CM, abs(r.gauss(0.8, 0.8)))           # the 16 Dec scatter at picture time
    assert C.GUARD_FIX_GATE_CM <= lim <= C.CAM_GUARD_CM + 1.0, lim
    assert [k for e, k in c.logged if e == "cam_guard_limit"]
    assert c.guard_limit(b, 4.0, 0.5) == 4.0                                     # a typed limit is kept as typed


# ----------------------------------------------------------------------------------------------- item 7: the battery

def test_a_robot_let_to_start_under_the_floor_is_not_refused_for_it_at_a_recheck(monkeypatch):
    c = new_coord()
    b = one(c)
    args = types.SimpleNamespace(battery_floor=25, facing_check=False)
    monkeypatch.setattr(RP, "read_status", lambda *a, **k: setattr(b, "boot", "92FB") or setattr(b, "battery", 19))
    monkeypatch.setattr(RP, "send_settings", lambda *a, **k: (_ for _ in ()).throw(SystemExit("past the battery rule")))
    link = types.SimpleNamespace(send_name=lambda *a, **k: None)
    monkeypatch.setattr(RP.time, "sleep", lambda s_: None)
    c.started_low = {"Alpha"}
    try:
        RP.recheck_robot(c, link, args, "Alpha", c.source)
        raise AssertionError("expected to get past the battery rule")
    except SystemExit as e:
        assert "past the battery rule" in str(e)
    assert not b.low_refused
    c.started_low = set()                                       # started above the floor, fell under it: refused
    ok, words = RP.recheck_robot(c, link, args, "Alpha", c.source)
    assert ok is False and "under the" in words and b.low_refused


def test_every_e36_switch_is_in_the_safety_group_on_its_automatic_default():
    for env, d in (("MIRLT_CAM_GUARD_COMPARE", "picture"), ("MIRLT_CAM_GUARD_LIMIT", "measured"),
                   ("MIRLT_CAM_GUARD_RESET", "carried"), ("MIRLT_QUIET_NEVER_END", "1"),
                   ("MIRLT_BATTERY_RECHECK", "start"), ("MIRLT_HAZARD_EVIDENCE", "place"), ("MIRLT_POINT_FIX_TIME", "stop"),
                   ("MIRLT_HAZARD_RECHECK", "1"), ("MIRLT_SAME_POINT_VISIT", "new"),
                   ("MIRLT_STOP_LEAD_ABOVE", "extend")):
        assert SG.DEFAULT[env] == d and SG.value(env) == d


# ------------------------------------------------------------------------------ item 6: a refusal is not a place hazard

def _refused_three_times(monkeypatch, place_only):
    """16 Dec 20:45 (run 204345): a 7-8 cm step answered done 0.03 s after it was sent, three times at one spot."""
    monkeypatch.setattr(RP, "HAZARD_PLACE_ONLY", place_only)
    c = RP.Coordinator.__new__(RP.Coordinator)
    stp = {"type": "drive", "from": [75.6, 51.4], "to": [82.0, 53.6]}
    c.plan = {"robots": {"Alpha": {"steps": [stp]}}}
    c.logged, c.said, added = [], [], []
    c.log = lambda ev, **k: c.logged.append((ev, k))
    c.say = c.said.append
    c.add_obstacle = added.append
    b = RP.Bot("Alpha")
    b.follow, b.cam_hist, b.cam_t = {}, [], None
    c.bots = {"Alpha": b}
    for k in range(3):
        t = 1000.0 + 3.0 * k
        b.stat = [dict(status="started", t_started=t - 0.03, info="")]
        b.step_pose0 = {0: (75.25, 51.39, 178.1)}
        b.pose = (75.25, 51.39, 178.1)
        assert RP.Coordinator.fast_done(c, b, 0, b.stat[0], t) is True        # still counted as NOT done, re-planned
    return added, c


def test_three_refused_steps_do_not_put_a_hazard_on_the_visit_point(monkeypatch):
    added, c = _refused_three_times(monkeypatch, True)
    assert not added and [k for e, k in c.logged if e == "refusal_not_a_hazard"][-1]["n"] == 3
    added, c = _refused_three_times(monkeypatch, False)                       # before e36, behind the switch
    assert len(added) == 1 and added[0]["id"].startswith("hazard-Alpha")


# ------------------------------------------------------------------- item 8: a short stop is measured where it stood

def test_a_short_stop_is_measured_from_pictures_carried_to_the_stop(monkeypatch):
    """A 0.1 s stop at (200, 50) after rolling in along +x at 15 cm/s: the only picture that arrived during the stop
    was taken 0.35 s earlier, 5.25 cm short."""
    for at_stop, x_want in ((True, 200.0), (False, 194.75)):
        monkeypatch.setattr(RP, "POINT_FIX_AT_STOP", at_stop)
        c = new_coord()
        b = one(c)
        c.cam_unc = lambda f: 1.6
        c.cam_info = lambda: {"moved": {}}
        c.point_csv = lambda rec: None
        t0 = RP.now() - 0.1
        b.pose_hist = [(t0 - 3.0 + 0.1 * i, 200.0 - 15.0 * (3.0 - 0.1 * i), 50.0, 0.0, 0) for i in range(31)]
        b.pose_hist.append((t0 + 0.1, 200.0, 50.0, 0.0, 0))
        b.pose = (200.0, 50.0, 0.0)
        b.fix_log = [dict(t=t0 + 0.02, tp=t0 - 0.35, x=194.75, y=50.0, sigma=0.5, cams=["overhead"], apart=0.0,
                          ppc=None, tagged=True, unc=1.6)]
        c.record_point(b, "point P13", t0, t0 + 0.1, target=[200.0, 50.0])
        rec = c.points[-1]
        assert abs(rec["x"] - x_want) < 0.3, (at_stop, rec["x"])
        assert rec["reached"] is True if at_stop else rec["miss_cm"] > 5.0


# ------------------------------------------------------------------------ item 1 (analysis): the build this Pi runs

def test_mission_control_says_which_build_it_runs_and_when_it_is_behind_githubs_main(tmp_path):
    import subprocess
    import mission_control as MC

    def git(d, *a):
        subprocess.run(["git", "-C", str(d), "-c", "user.name=t", "-c", "user.email=t@example.com"] + list(a),
                       check=True, capture_output=True)
    up, pi = tmp_path / "github", tmp_path / "pi"
    up.mkdir()
    git(up, "init", "-q", "-b", "main")
    (up / "a.txt").write_text("19 Nov\n")
    git(up, "add", "a.txt")
    git(up, "commit", "-qm", "the build of 19 Nov")
    subprocess.run(["git", "clone", "-q", str(up), str(pi)], check=True, capture_output=True)
    b = MC.build_info(str(pi))
    assert b["behind"] == 0 and "up to date" in b["words"]
    for k in range(3):
        (up / "a.txt").write_text("fix %d\n" % k)
        git(up, "commit", "-qam", "fix %d" % k)
    git(pi, "fetch", "-q", "origin", "main")
    b = MC.build_info(str(pi))
    assert b["behind"] == 3 and "3 COMMITS BEHIND GitHub's main" in b["words"] and "run-fleet-pi.sh update" in b["words"]
    assert MC.CodeWatch(str(pi)).status(False)["build"]["behind"] == 3


# ---------------------------------------- the 16 Dec false holds ("nothing moved on for N s after it rejoined", 64 of 77)

def test_a_rejoined_robot_that_gets_on_is_not_held_at_20_60_or_400_s(monkeypatch):
    """The school Pi's build held a rejoined robot whenever no step had finished for 20 s, and kept watching for the
    whole run (the last hold of 171214 came 459 s after the rejoin). Since e24b the watch ends at its first finished
    step and a step in progress is judged by its own time and by motion; the old rule stays behind its switch."""
    for step_rule in (True, False):
        monkeypatch.setattr(RP, "REJOIN_STALL_STEP", step_rule)
        c = new_coord()
        b = one(c)
        c.paused = False
        t = RP.now()
        c.rejoined, c.rejoined_t = "Alpha", t - 400.0
        b.stat[0].update(status="done", t_started=t - 399.0, t_done=t - 395.0)        # it drove on after the rejoin
        b.stat[1].update(status="started", t_started=t - 30.0)                        # a long leg in progress
        stp = c.steps("Alpha")[1]
        stp["t_start"], stp["t_end"] = 0.0, 28.0
        c.rejoin_stall(t)
        held = [k for e, k in c.logged if e == "rejoin_undone"]
        if step_rule:
            assert not held and c.rejoined is None and [e for e, k in c.logged if e == "rejoin_settled"]
        else:
            assert held and "nothing moved on for" in held[0]["why"]                   # the 16 Dec false hold


# ------------------------------------------------------------------------- item 12: the start's warnings need a click

def test_a_real_start_with_frames_not_saved_no_token_and_a_full_card_needs_a_click(monkeypatch, tmp_path):
    import diskguard as DG
    import start_job as SJ
    st = SJ.Starter.__new__(SJ.Starter)
    st.S = types.SimpleNamespace(settings={"run": {"upload": True}}, site={})
    st.practice = lambda: False
    monkeypatch.setenv("HOME", str(tmp_path))                              # no ~/.config/mirlt/github_token here
    monkeypatch.setattr(DG, "drive_mount", lambda user=None: None)
    monkeypatch.setattr(DG, "run_folders", lambda logs: [(0.0, int(0.3 * DG.GB), "x")])

    class G:
        card_stop_gb = 0.55

        def __init__(self, **k):
            pass

        def state(self):
            return {"stop": False, "frames_ok": False,
                    "why_frames": "the USB drive has 16.4 GB free (frames stop under 20 GB)"}

        def card_gb(self):
            return 0.6
    monkeypatch.setattr(DG, "Guard", G)
    keys = [w["key"] for w in st.start_warnings()]
    assert keys == ["card_low", "frames", "token"], keys
    assert "0.60 GB free" in st.start_warnings()[0]["words"] and "16.4 GB" in st.start_warnings()[1]["words"]
    try:
        st.start("visit", ack=["frames"])                                 # the page had not shown the other two
        raise AssertionError("started without the click")
    except ValueError as e:
        assert "Not started, nothing moved" in str(e) and "nearly full" in str(e) and "GitHub token" in str(e)
    st.practice = lambda: True
    st._start_warn = None
    assert st.start_warnings() == []                                      # practice: nothing to warn about
    monkeypatch.setenv("MIRLT_START_WARN", "0")
    st.practice = lambda: False
    assert st.start_warnings() == []                                      # the old way, behind its switch


# ------------------------------------- item 6, the rest: a hazard is re-checked, a stop in place is no visit, "done"

def _moved_drive(c, b, frm, to, t=2000.0):
    """A 10 cm drive the wheels made in a plausible time."""
    c.plan = {"robots": {"Alpha": {"steps": [{"type": "drive", "from": list(frm), "to": list(to)}]}}}
    b.stat = [dict(status="started", t_started=t - 1.2, info="")]
    b.step_pose0 = {0: (frm[0], frm[1], 0.0)}
    b.pose = (to[0], to[1], 0.0)
    return RP.Coordinator.fast_done(c, b, 0, b.stat[0], t)


def test_a_place_hazard_is_lifted_by_a_drive_that_moves_from_inside_it_once(monkeypatch):
    import fleetmap as FM
    monkeypatch.setattr(FM, "normalize", lambda m: m)
    c = RP.Coordinator.__new__(RP.Coordinator)
    c.logged, c.said, c.replans_asked = [], [], []
    c.log = lambda ev, **k: c.logged.append((ev, k))
    c.say = c.said.append
    c.request_replan = c.replans_asked.append
    b = RP.Bot("Alpha")
    b.follow, b.cam_hist, b.cam_t = {}, [], None
    c.bots = {"Alpha": b}
    hz = dict(id="hazard-Alpha-3-0", center=[75.0, 51.0], radius=6.0, robot="Alpha", t=1.0, confirmed=False)
    c.hazards = [dict(hz)]
    c.m = {"obstacles": [{"id": hz["id"]}, {"id": "outlet"}]}
    c.ledger = {"point P02": {"asked": 5, "reached": 1, "tries": 1, "items": [{"goto": [75.6, 54.0]}]},
                "point P31": {"asked": 5, "reached": 5, "tries": 0, "items": [{"goto": [300.0, 100.0]}]}}
    assert _moved_drive(c, b, (75.0, 51.0), (85.0, 51.0)) is False             # the drive happened
    assert [o["id"] for o in c.m["obstacles"]] == ["outlet"]                    # the hazard is off the map
    assert c.ledger["point P02"]["tries"] == 0 and c.replans_asked              # P02 gets its retry back
    assert any("the hazard is lifted" in s_ for s_ in c.said)
    # set again at the same place: confirmed, a second drive out does not lift it
    c.hazards.append(dict(hz, id="hazard-Alpha-3-1", confirmed=True))
    c.m["obstacles"].append({"id": "hazard-Alpha-3-1"})
    _moved_drive(c, b, (75.0, 51.0), (85.0, 51.0))
    assert "hazard-Alpha-3-1" in [o["id"] for o in c.m["obstacles"]]
    # the old way behind the switch
    monkeypatch.setattr(RP, "HAZARD_RECHECK", False)
    c.hazards = [dict(hz)]
    c.m = {"obstacles": [{"id": hz["id"]}]}
    _moved_drive(c, b, (75.0, 51.0), (85.0, 51.0))
    assert c.m["obstacles"]


def test_a_stop_where_the_robot_already_stands_is_not_a_new_visit(monkeypatch):
    for new_rule in (True, False):
        monkeypatch.setattr(RP, "SAME_POINT_NO_VISIT", new_rule)
        c = new_coord()
        b = one(c)
        c.cam_unc = lambda f: 1.6
        c.cam_info = lambda: {"moved": {}}
        c.point_csv = lambda rec: None
        b.pose, b.odo = (300.0, 100.0, 0.0), 500.0
        t0 = RP.now() - 1.0

        def stop():
            b.fix_log = [dict(t=t0 + 0.5, tp=t0 + 0.4, x=300.0, y=100.0, sigma=0.5, cams=["side"], apart=0.0, ppc=None,
                              tagged=True, unc=1.6)]
            return c.record_point(b, "point P31", t0, t0 + 1.0, target=[300.0, 100.0])
        assert stop() is True
        b.odo += 1.0                                            # it has not left the point
        assert stop() is (False if new_rule else True)
        if new_rule:
            assert any("NOT A NEW VISIT" in s_ for s_ in c.said)
        b.odo += 400.0                                          # away and back: a visit again
        assert stop() is True


def test_done_is_not_said_for_a_run_that_missed_points():
    s = {"result": "done", "visit_result": {"asked": 8, "reached": 7, "robots": {
        "Bravo": {"missed": [{"point": "P31", "why": "held"}]}}}}
    assert RP.result_words(s) == "ended with 7 of 8 points reached, NOT all done (missed: P31)"
    assert s["result"] == "done"                                # the stored result is unchanged (chains read it)
    assert RP.result_words({"result": "done", "visit_result": {"asked": 8, "reached": 8}}) == "done"
    assert RP.result_words({"result": "timeout", "visit_result": {"asked": 8, "reached": 2}}) == "timeout"


# ------------------------------------------------------------------ item 11: the stop lead above the calibrated speeds

def test_the_stop_lead_goes_on_above_the_calibrated_speeds(monkeypatch):
    import safety_rules as SR
    leads = {"5.0": 0.4, "10.0": 0.9}                           # calibrated at 5 and 10 cm/s; the tour drives 15
    assert abs(SR.stop_lead_for(leads, 10.0, 100.0) - 0.9) < 1e-9          # inside the range: unchanged
    assert abs(SR.stop_lead_for(leads, 7.5, 100.0) - 0.65) < 1e-9
    assert abs(SR.stop_lead_for(leads, 15.0, 100.0) - 1.4) < 1e-9          # along the calibrated line (was 0.9)
    assert abs(SR.stop_lead_for({"10.0": 1.3}, 15.0, 100.0) - 1.95) < 1e-9  # one speed: in proportion, cap 2.25
    assert abs(SR.stop_lead_for({"5.0": 0.4, "10.0": 1.4}, 15.0, 100.0) - 2.25) < 1e-9   # the cap, grown by 15 / 10
    assert abs(SR.stop_lead_for({"5.0": 0.9, "10.0": 0.6}, 15.0, 100.0) - 0.6) < 1e-9    # never along a falling line
    assert abs(SR.stop_lead_for(leads, 15.0, 2.0)) < 1e-9 and SR.stop_lead_for(leads, 15.0, 3.0) <= 0.4 * 3.0
    w = SR.lead_range_words(leads, 15.0)
    assert "calibrated at 5 and 10 cm/s" in w and "drives at 15 cm/s" in w and SR.lead_range_words(leads, 10.0) is None
    monkeypatch.setattr(SR, "LEAD_EXTRAPOLATE", False)          # before e36, behind MIRLT_STOP_LEAD_ABOVE=hold
    assert abs(SR.stop_lead_for(leads, 15.0, 100.0) - 0.9) < 1e-9
