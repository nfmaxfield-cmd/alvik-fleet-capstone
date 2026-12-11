"""e29 (the home run of 10 Dec: robots stood 81 % of the time, stopping after every move, because the planner's pass took
6.9 s with three robots): each item with a unit test. Offline only (no robot, Pi or camera). The closed-loop timing gate
is tools/fleet/e29_pass_bench.py (its own short check at the end here).

  1  the pass: RAW rows merged per robot per pass (MIRLT_RAW_BATCH), the speed-only changes (MIRLT_PASS_FAST: the
     filter's closed-form updates, the running clock offset, the jolt check's running median, the workspace's
     coefficients) give the same numbers; curve searches paused and resumed (MIRLT_CURVE_BUDGET)
  2  the clock: a step read in a slow pass is timed by the robot's own ms, never "0.00 s" (MIRLT_PASS_CLOCK)
  3  the horizon and the coast from the measured pass (MIRLT_HORIZON); the firmware's coast slows down (2026-12-10e29)
  4  heading near a side: a trusted camera heading 30 deg off resets it, the edge guard's trip is evidence
     (MIRLT_SIDE_HEADING); creeps near a side go back along the camera's track (MIRLT_CREEP_TRACK)
  5  a curve search that finds nothing says why, and its pose is measured again after two (MIRLT_CURVE_WHY)

Changelog: e29-2026-12-10a first version. e32-2026-12-11: the firmware check accepts newer firmware that keeps e29's
changelog line; the side-camera reset test runs e29's rule (MIRLT_HEADING_GATE=fixed).
"""
import math
import os
import queue
import random
import sys

import numpy as np
import pytest

FLEET = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.dirname(os.path.dirname(FLEET))
sys.path.insert(0, FLEET)
sys.path.insert(0, os.path.join(os.path.dirname(FLEET), "fusion"))

import freeroam_core as FC       # noqa: E402
import safety_group as SG        # noqa: E402

BOARD = (0.0, 0.0, 122.0, 122.0)
NEW = ["MIRLT_PASS_FAST", "MIRLT_RAW_BATCH", "MIRLT_PASS_CLOCK", "MIRLT_HORIZON", "MIRLT_CURVE_BUDGET",
       "MIRLT_CURVE_WHY", "MIRLT_SIDE_HEADING", "MIRLT_CREEP_TRACK"]


def _ctrl(names=("Left", "Right")):
    out, logs = [], []
    c = FC.Controller(list(names), BOARD, lambda n, t: out.append((n, t)), lambda tb, row: logs.append((tb, row)))
    c.t = 1.0
    for r in c.R.values():
        r.mode = "idle"
    return c, out, logs


def _own(c, name, t, x, y, th):
    c.t = t
    c.on_follow(name, t, "idle", x, y, th)


def _seen(c, name, x, y, th, t0=1.0, n=12):
    for k in range(n):
        t = t0 + 0.1 * k
        _own(c, name, t, x, y, th)
        c.on_fix(name, t, x, y, None, arrival=t)


def test_switches_in_the_safety_group_with_the_old_way_one_value_away():
    doc = open(os.path.join(REPO, "docs", "how-to", "safety-group.md")).read()
    for k in NEW:
        assert k in SG.DEFAULT and SG.OLD[k] != SG.DEFAULT[k], k
        assert k in doc, "regenerate docs/how-to/safety-group.md"


# -- 1: the pass ----------------------------------------------------------------------------------------------------
def test_merge_raw_keeps_distance_turn_and_splits_standing_from_moving():
    import freeroam as FR
    rows = []
    t = 10.0
    for k in range(18):                       # 0.35 s moving at 5 cm/s, turning 10 deg/s, then 0.1 s standing
        t += 0.025
        still = k >= 14
        rows.append((t, 0.0 if still else 5.0, 0.0 if still else 10.0, 0.6 if still else 10.5, still,
                     0.5 if k == 3 else 0.01, 40.0 - k, (50.0, 900.0 if k == 5 else 50.0, 50.0)))
    out = FR.merge_raw(rows, prev_t=10.0)
    assert [q[4] for q in out] == [False, False, True]          # moving split at the 0.25 s span, then standing
    dist = sum(q[1] * (q[0] - p) for q, p in zip(out, [10.0] + [o[0] for o in out[:-1]]))
    assert abs(dist - 5.0 * 0.35) < 1e-9                        # 14 rows x 0.025 s x 5 cm/s, all of it kept
    assert out[0][5] == 0.5 and out[0][7][1] == 900.0          # the jolt and the line drop are not lost
    assert out[-1][0] == rows[-1][0] and out[-1][6] == rows[-1][6]


def test_ekf_closed_form_updates_equal_the_matrix_ones():
    import ekf
    def mk(fast):
        e = ekf.EKF(10, 20, 0.3, 0.0, scale=dict(k=1.0, sk=0.03, kw=1.0, skw=0.04, qk=0.0005, qkw=0.0005))
        e.fast = fast
        return e
    a, b = mk(False), mk(True)
    rng = random.Random(4)
    t = 0.0
    for i in range(800):
        t += 0.025
        v, w, g = rng.uniform(-5, 12), rng.uniform(-1, 1), rng.uniform(-1, 1)
        for e in (a, b):
            e.predict(t)
            if i % 7 == 0:
                e.zupt()
            else:
                e.wheel_v(v)
                e.wheel_w(w)
                e.gyro(g)
            if i % 40 == 0:
                e.cam_xy((10 + i * 0.01, 20))
    assert np.max(np.abs(a.s - b.s)) < 1e-9 and np.max(np.abs(a.P - b.P)) < 1e-12


def test_jolt_check_running_median_and_mad_equal_the_sorts():
    class R_:
        pass
    import bisect
    rng = random.Random(2)
    r, hist, ref = R_(), [], []
    for i in range(500):
        a = abs(rng.gauss(1.0, 0.01)) + (0.3 if rng.random() < 0.01 else 0.0)
        ref.append(a)
        del ref[:-200]
        e = None
        if len(ref) >= 30:
            base = sorted(ref[:-1])
            med = base[len(base) // 2]
            dev = sorted(abs(v - med) for v in base)
            e = (med, 1.4826 * dev[len(dev) // 2])
        srt = r.__dict__.get("acc_sorted")
        if srt is None or len(srt) != len(hist):
            srt = r.acc_sorted = sorted(hist)
        while len(hist) > 199:
            o = hist.pop(0)
            del srt[bisect.bisect_left(srt, o)]
        m = FC.Controller._acc_stats(r, hist)
        hist.append(a)
        bisect.insort(srt, a)
        assert (e is None and m[0] is None) or (e[0] == m[0] and abs(e[1] - m[1]) < 1e-15)


def test_workspace_distance_from_coefficients_equals_the_bilinear(monkeypatch):
    import proven_workspace as PW
    w = PW.ProvenWorkspace((0, 0, 122.24, 121.92))
    w.g[5:50, 5:48] = PW.SEEN
    w.version += 1
    xs, ys = np.random.RandomState(1).uniform(-30, 150, 200), np.random.RandomState(2).uniform(-30, 150, 200)
    monkeypatch.setattr(PW, "PASS_FAST", False)
    a = w.dist_v(xs, ys)
    monkeypatch.setattr(PW, "PASS_FAST", True)
    assert np.max(np.abs(a - w.dist_v(xs, ys))) < 1e-9


def _runner(c, clock):
    import freeroam as FR
    R = object.__new__(FR.Runner)

    class AC:
        @staticmethod
        def now():
            return clock[0]

    class Q(list):
        def get_nowait(self):
            if not self:
                raise queue.Empty
            return self.pop(0)
    R.AC, R.ctrl, R.q, R.offsets = AC, c, Q(), {}
    R.disc_drv = R.pose_sock = R.frames = None
    R.fw, R.run_exp, R.boots, R.params_read = {}, {}, {}, {}
    R.restarts = {n: 0 for n in c.R}

    class L:
        class session:
            headers = {"RAW": ["run", "ms", "wl_rpm", "wr_rpm", "v_cms", "w_dps", "gz", "ax", "ay", "roll_deg",
                               "pitch_deg", "dC_cm", "lineL", "lineC", "lineR", "lifted"]}
    R.link = L
    return R


def test_clock_offset_running_minimum_equals_the_search():
    import freeroam as FR
    c, _, _ = _ctrl()
    R = _runner(c, [0.0])
    rng = random.Random(3)
    for k in range(700):
        t = 100.0 + 0.1 * k
        got = R.offset("Left", t, (t - 5.0 - rng.uniform(0.005, 0.2)) * 1000.0)
        o = R.offsets["Left"]
        rec = [v for tt, v in o if tt > t - 30.0]
        assert abs(got - min(rec)) < 1e-9
        assert abs(R.off_all("Left") - min(q[1] for q in o)) < 1e-9


def test_raw_rows_of_a_pass_go_into_the_filter_merged_once_per_run():
    c, _, _ = _ctrl(("Left",))
    calls = []
    c.on_raw_full = lambda n, *a: calls.append(a)
    R = _runner(c, [0.0])
    R.offset("Left", 50.0, 45000.0)
    cols = R.link.session.headers["RAW"]
    for k in range(20):                        # 20 rows, 25 ms apart, all moving
        row = dict.fromkeys(cols, "0")
        row.update(ms=str(45000 + 25 * k), wl_rpm="10", wr_rpm="10", v_cms="54.0", w_dps="1.08")
        R.q.append((50.0 + 0.025 * k, "Left", "D", "RAW", [row[x] for x in cols]))
    R.drain()
    assert 1 <= len(calls) <= 3                # 0.5 s of rows: two or three runs of at most 0.25 s, not 20 steps


def test_a_step_read_in_a_slow_pass_is_timed_by_the_robots_own_clock(monkeypatch):
    """(10 Dec: 124 'did not move in 0.00 s' verdicts) The step's 'started' and 'done' arrive in one pass, read with the
    pass's clock 6.9 s stale: the move is judged on the robot's 2.0 s, not 0.00 s."""
    import observe as OB
    c, _, _ = _ctrl(("Left",))
    r = c.R["Left"]
    _seen(c, "Left", 60.0, 60.0, 0.0)
    took = []
    real = OB.move_outcome

    def spy(L, took_s, **kw):
        took.append(took_s)
        return real(L, took_s, **kw)
    monkeypatch.setattr(OB, "move_outcome", spy)
    mv = dict(kind="creep", cell=None, turn=0.0, L=5.0, v=2.5, t0=2.0, p0=(60.0, 60.0), h0=0.0, h1=0.0,
              end=(65.0, 60.0), phase="turn", n=1, drive_id=7, turn_id=None, t_drive=None, adj_scale=1.0, rev=False)
    r.move, r.mode = mv, "move"
    r.steps[7] = dict(status="sent", t_sent=2.0)
    clock = [9.0]
    R = _runner(c, clock)
    R.offset("Left", 3.0, 1000.0)              # its ms 1000 = 2.0 s here (arrival 3.0, offset 2.0)
    c.t = 2.1                                   # the pass started long before (stale)
    R.q.append((10.0, "Left", "D", "STEP", ["run", "7", "started", "2000", "60", "60", "0", "100", ""]))
    R.q.append((10.0, "Left", "D", "STEP", ["run", "7", "done", "4000", "65", "60", "0", "100", ""]))
    R.drain()
    assert took and abs(took[-1] - 2.0) < 0.05, took


def test_pass_work_ticks_after_the_drain_and_the_fixes():
    c, _, _ = _ctrl(("Left",))
    clock = [20.0]
    R = _runner(c, clock)
    seen = []
    c.tick = lambda t: seen.append(t)

    def fixes():
        clock[0] = 26.9                         # the drain and the fixes took 6.9 s
    R.fixes = fixes
    R.q.append((24.0, "Left", "M", None, "status battery 80%"))
    R.pass_work(20.0)
    assert seen == [26.9] and c.t >= 24.0


def test_a_curve_search_paused_by_the_budget_resumes_to_the_same_answer(monkeypatch):
    c, _, _ = _ctrl(("Left",))
    r = c.R["Left"]
    _seen(c, "Left", 30.0, 60.0, 90.0)
    c.plan_slowdown = 1.0
    ticks = [0.0]

    def clock():
        ticks[0] += 0.12                        # every look at the clock: 0.12 s of the Pi's time
        return ticks[0]
    c.work_clock = clock
    st, stm = c.rng.getstate(), c.cmenu.rng.getstate()     # the menu draws from its own random stream
    c.tick_w0 = clock()
    res, calls = FC.DEFER, 0
    while res is FC.DEFER and calls < 400:
        c.tick_w0 = clock()
        res = c.pick_curve(r, 30.0, 60.0, 90.0, c.t, budget=True)
        calls += 1
    assert res is not FC.DEFER and calls >= 1
    c.rng.setstate(st)
    c.cmenu.rng.setstate(stm)
    r.pc_gen = None
    whole = c.pick_curve(r, 30.0, 60.0, 90.0, c.t)
    assert (res is None) == (whole is None)
    if res is not None:
        assert res[:6] == whole[:6]


# -- 3: horizon and coast --------------------------------------------------------------------------------------------
def test_horizon_grows_with_the_measured_pass_and_the_search(monkeypatch):
    monkeypatch.setattr(FC, "HORIZON_MEASURED", True)
    c, out, _ = _ctrl(("Left",))
    import collections
    c.pass_hist = collections.deque([0.05] * 100 + [2.0] * 20, maxlen=FC.H_WIN)
    assert abs(c.h_s() - (FC.H_PASS_K * 2.0 + FC.H_LAT_S)) < 1e-6
    c.search_hist = collections.deque([1.0] * 20)
    c.s90_c = None
    c.p95_c = None
    assert abs(c.h_s() - (FC.H_PASS_K * 2.0 + 1.0 + FC.H_LAT_S)) < 1e-6
    c.coast_sync()
    assert any("set arc_coast_ms 2300" in t for _, t in out)
    monkeypatch.setattr(FC, "HORIZON_MEASURED", False)
    assert c.h_s() == FC.H_S


def test_firmware_coast_slows_down_and_says_its_version():
    fw = open(os.path.join(REPO, "firmware", "home_lab", "home_lab.ino")).read()
    fo = open(os.path.join(REPO, "firmware", "home_lab", "follow.h")).read()
    pa = open(os.path.join(REPO, "firmware", "home_lab", "params.h")).read()
    assert '#define FW_VERSION "2026-12-10e29"' in fw or '// 2026-12-10e29 (the home run of 10 Dec' in fw   # (e32: newer firmware)
    assert '"arc_coast_slow"' in pa and 'P("arc_coast_slow")' in fo


def test_simulated_e29_coast_slows_and_follows_the_pis_coast():
    import freeroam_fastsim as F
    s = F.Sim(1, 0.01, names=("Left",), fw="2026-12-10e29")
    b = s.bots["Left"]
    s.robot_cmd("Left", "set arc_coast_ms 2000")
    assert b.coast_ms == 2000.0
    b.coast = dict(t=s.t, k=0.0, v=8.0, dodge=False)
    b.q = []
    b.last_rx = s.t
    vs = []
    for k in range(30):
        s.t += 0.05
        b.last_rx = s.t
        if not s.coast_step(b):
            break
        vs.append(b.v)
    assert vs[0] > vs[-1] >= 2.0 and len(vs) >= 25


# -- 4: heading near a side ---------------------------------------------------------------------------------------
def test_a_trusted_camera_heading_far_off_resets_the_heading(monkeypatch):
    monkeypatch.setattr(FC, "SIDE_HEADING", True)
    monkeypatch.setattr(FC, "HEADING_CHECK", "fixed")   # (e32) e29's reset; e32's stricter one: test_e32.py
    c, out, _ = _ctrl(("Left",))
    r = c.R["Left"]
    _seen(c, "Left", 60.0, 10.0, 0.0)
    sent = []
    monkeypatch.setattr(c, "send_fpose", lambda r_, t, x, y, th, *a, **k: sent.append(th) or True)
    r.mh = dict(t=c.t - 0.2, t_ctrl=c.t, th=-110.0, sigma=4.0)
    c.side_heading_watch(r)
    assert sent and abs(FC.wrap180(sent[0] + 110.0)) < 1.0
    sent.clear()
    r.mh = dict(t=c.t - 0.2, t_ctrl=c.t, th=20.0, sigma=4.0)        # 20 deg off: left to the filter
    r.hd_reset_t = -1e9
    c.side_heading_watch(r)
    assert not sent


def test_the_edge_guard_trip_with_a_heading_pointing_inward_sets_it_toward_the_side(monkeypatch):
    c, out, _ = _ctrl(("Left",))
    r = c.R["Left"]
    _seen(c, "Left", 60.0, 9.0, 90.0)          # 9 cm from the y = 0 side, its heading says +y (inward)
    sent = []
    monkeypatch.setattr(c, "send_fpose", lambda r_, t, x, y, th, *a, **k: sent.append(th) or True)
    c.edge_guard_heading(r, "plywood edge")
    assert sent == [-90.0] and r.hd_confirm is not None
    sent.clear()
    r.hd_confirm = None
    _seen(c, "Left", 60.0, 9.0, -80.0, t0=3.0)  # heading agrees with the drop ahead: nothing
    c.edge_guard_heading(r, "plywood edge")
    assert not sent


def test_a_creep_near_a_side_goes_straight_back_along_the_cameras_track(monkeypatch):
    monkeypatch.setattr(FC, "CREEP_TRACK", True)
    c, out, _ = _ctrl(("Left",))
    r = c.R["Left"]
    # it drove forward (its own heading 0, its own x rising) while the camera saw it go down toward y = 0: its heading
    # belief is 90 deg wrong; a straight reverse retraces what the camera saw
    for k in range(40):
        t = 1.0 + 0.1 * k
        _own(c, "Left", t, 40.0 + 0.5 * k, 60.0, 0.0)
    r.cam_hist = [(1.0 + 0.1 * k, 60.0, 30.0 - 0.5 * k) for k in range(40)]
    r.cam = (r.cam_hist[-1][0], 60.0, r.cam_hist[-1][2], None)
    r.cam_arr = c.t
    p = (r.cam[1], r.cam[2])
    assert FC.edge_dist(c.rect, *p) < 15.0
    out.clear()
    assert c.track_creep(r, p, "stood still")
    d = [t for n, t in out if " D " in t]
    assert d and d[-1].split()[-2] == "1" and not any(" T " in t for n, t in out)   # a reverse, no turn
    assert r.move["end"][1] > p[1]                                                    # back inward (the camera's way)
    # (e29 audit, e28-item8) a hand moved it lately, or its doubt reaches the side: no reverse on that track
    r.move, r.mode = None, "idle"
    r.lifted_t = c.t - 1.0
    assert not c.track_creep(r, p, "stood still")
    r.lifted_t = -1e9
    monkeypatch.setattr(c, "unc", lambda r_: 40.0)
    assert not c.track_creep(r, p, "stood still")
    monkeypatch.undo()
    monkeypatch.setattr(FC, "CREEP_TRACK", True)
    # the camera's stretch far longer than its wheels drove (carried): no track creep
    r.cam_hist = [(1.0 + 0.1 * k, 60.0, 69.0 - 1.5 * k) for k in range(40)]      # 3 x its wheels; same end
    assert abs(r.cam_hist[-1][2] - p[1]) < 1e-6
    assert not c.track_creep(r, p, "stood still")
    r.cam_hist = [(1.0 + 0.1 * k, 60.0, 30.0 - 0.5 * k) for k in range(40)]
    # it turned since (its gyro): a reverse would not retrace the camera's track, so no track creep
    r.move, r.mode = None, "idle"
    _own(c, "Left", c.t + 0.1, 60.0, 60.0, 60.0)
    r.cam_arr = c.t
    assert not c.track_creep(r, p, "stood still")


# -- 5: a failed curve search -------------------------------------------------------------------------------------
def test_a_failed_curve_search_says_why_and_two_ask_for_a_fresh_measure(monkeypatch):
    monkeypatch.setattr(FC, "CURVE_WHY", True)
    c, out, logs = _ctrl(("Left",))
    r = c.R["Left"]
    _seen(c, "Left", 60.0, 60.0, 0.0)
    monkeypatch.setattr(c, "curve_ok", lambda *a, **k: c._why("edge rule"))
    re_ = []
    monkeypatch.setattr(c, "remeasure", lambda r_, why: re_.append(why))
    assert c.pick_curve(r, 60.0, 60.0, 0.0, c.t) is None
    rows = [row for tb, row in logs if tb == "curve_search"]
    assert rows and "edge rule" in rows[-1]["why"] and rows[-1]["candidates"] > 10
    assert not re_
    c.pick_curve(r, 60.0, 60.0, 0.0, c.t)
    assert len(re_) == 1


# -- the bench -----------------------------------------------------------------------------------------------------
def test_the_pass_bench_runs_the_real_drain_and_reports():
    import e29_pass_bench as B
    out = B.run(1, 0.4, B.PI_FACTOR, fw="2026-12-10e29")
    for k in ("pass_med_s", "pass_tmed_s", "pass_p95_s", "driving_pct", "watchdog_cuts", "fix_refused_pct",
              "zero_s_verdicts"):
        assert k in out
    assert out["passes"] > 20 and out["rows_per_pass_med"] >= 1
