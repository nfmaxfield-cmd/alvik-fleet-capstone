"""e38: the drive speed of Visit points as a data decision (Nick, 17 Dec 2026; requirement R1: a stop within 2 cm of
its point at the median and 3 cm 95 % of the time). docs/build-reports/e38-derived-speed.md.

Version 2026-12-17e38. Changelog: 2026-12-17e38 first version.

    python3 -m pytest tools/fleet/tests/test_e38_derived_speed.py -q
"""
import json
import math
import os
import random
import sys
import types

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(HERE)), "sim"))

import test_keep_going as KG      # noqa: E402
import run_plan as RP             # noqa: E402
import safety_group as SG         # noqa: E402
import safety_rules as SR         # noqa: E402
import speed_ladder as SL         # noqa: E402
import mission_run as MR          # noqa: E402


def stops(tau=0.25, cv=0.3, cross_sd=0.3, n=60, seed=1, levels=SL.LEVELS, lead=0.0, fixed_sd=0.0):
    """Stops as a robot whose wheels run down with time constant tau (spread cv) makes them: past the point by
    speed x tau, scattered by speed x tau x cv, a little to the side."""
    rng = random.Random(seed)
    out = []
    for v in levels:
        for k in range(n):
            o = v * tau * (1.0 + rng.gauss(0.0, cv)) + rng.gauss(0.0, fixed_sd)
            out.append(dict(v=v, along=o - lead, cross=rng.gauss(0.0, cross_sd), lead=lead, t=len(out), run="t"))
    return out


# --------------------------------------------------------------------------------------------- the statistics

def test_59_stops_at_a_level_give_a_counted_95th_percentile_bound():
    assert SL.stops_needed() == 59                      # 0.95^59 = 0.0485 <= 0.05 < 0.95^58
    vals = sorted(random.Random(3).random() for _ in range(59))
    assert SL.order_upper(vals, 0.95) == vals[-1]       # the largest of 59
    assert SL.order_upper(vals[:58], 0.95) is None      # 58 are not enough for a counted bound
    assert SL.p95_upper(vals)[1] == "counted" and SL.p95_upper(vals[:20])[1] == "fitted shape"


def test_fewer_stops_give_a_wider_margin():
    k10, k20, k40, k1000 = (SL.tolerance_k(n) for n in (10, 20, 40, 1000))
    assert k10 > k20 > k40 > k1000 > 1.645 and abs(k20 - 2.40) < 0.05 and abs(k10 - 2.91) < 0.05
    rng = random.Random(5)
    errs = [abs(rng.gauss(1.0, 0.3)) for _ in range(58)]
    assert SL.p95_upper(errs[:10])[0] > SL.p95_upper(errs[:40])[0] > SL.quantile(errs[:40], 0.95)
    assert SL.median_upper(errs) > sorted(errs)[len(errs) // 2]


def test_the_lead_is_what_the_stops_ran_past_whatever_lead_they_were_driven_with():
    a = SL.level_stats(stops(lead=0.0))
    b = SL.level_stats(stops(lead=1.0))                 # the same robot driven with 1 cm of lead: the same answer
    for lv in SL.LEVELS:
        assert abs(a[lv]["lead_mean_cm"] - lv * 0.25) < 0.15 * lv * 0.25 + 0.05
        assert abs(a[lv]["lead_cm"] - a[lv]["lead_mean_cm"]) < 0.2 * lv * 0.25 + 0.05      # the median: near the mean
        assert abs(a[lv]["lead_cm"] - b[lv]["lead_cm"]) < 1e-6
        assert a[lv]["n"] == 60 and a[lv]["p95_how"] == "counted"
    assert a[12.0]["p95_upper_cm"] > a[5.0]["p95_upper_cm"]     # the scatter grows with the speed


# --------------------------------------------------------------------------------------------- the derived speed

def test_the_speed_is_the_fastest_whose_stops_meet_r1_and_the_reason_is_said():
    ss = stops(tau=0.5, cv=0.3)                         # scatter sd = 0.15 x speed: 0.75 cm at 5, 1.8 cm at 12
    st = SL.level_stats(ss)
    assert SL.meets_r1(st[5.0]) and not SL.meets_r1(st[12.0])
    d = SL.derive(ss, robot="Alpha")
    assert d["source"] == "derived" and d["r1_ok"] is True
    assert 5.0 <= d["speed"] < 12.0 and d["speed"] * 2 == int(d["speed"] * 2)       # between levels, to 0.5 cm/s
    p = SL.predict(st, d["speed"])
    assert p["p95_upper_cm"] <= 3.0 + 1e-6 and p["median_upper_cm"] <= 2.0 + 1e-6
    w = d["words"]
    assert w.startswith("Alpha drives at %g cm/s: the fastest speed whose stops stay within 3 cm 95 %% of the time"
                        % d["speed"]) and "calibration stops" in w
    # only the measured levels (MIRLT_VISIT_SPEED=ladder): never between them
    assert SL.derive(ss, interpolate=False)["speed"] in SL.LEVELS
    assert SL.derive(ss, interpolate=False)["speed"] <= d["speed"]


def test_a_tight_robot_gets_the_top_level_and_a_loose_one_the_slowest_with_a_warning():
    fast = SL.derive(stops(tau=0.1, cv=0.2, cross_sd=0.2))
    assert fast["speed"] == 12.0 and fast["r1_ok"] and "fastest speed measured" in fast["words"]
    loose = SL.derive(stops(tau=0.5, cv=0.3, fixed_sd=2.5))
    assert loose["speed"] == 5.0 and loose["r1_ok"] is False and "at no measured speed" in loose["words"]
    assert loose["warn"]


def test_few_stops_cost_speed():
    many = SL.derive(stops(tau=0.3, cv=0.3, n=60, seed=4))
    few = SL.derive(stops(tau=0.3, cv=0.3, n=12, seed=4))
    assert few["speed"] < many["speed"]
    assert ("fitted shape" in few["words"] and "12 stops" in few["words"]) or few["r1_ok"] is False
    st = SL.level_stats(stops(tau=0.3, cv=0.3, n=12, seed=4))
    assert all(v["p95_how"] == "fitted shape" and v["p95_upper_cm"] > v["p95_cm"] for v in st.values())


def test_no_ladder_stops_falls_back_to_the_top_calibrated_speed_and_says_so():
    d = SL.derive([], calibrated={"5": 0.3, "10": 0.5}, default=15.0, robot="Alpha")
    assert d["speed"] == 10.0 and d["source"] == "calibrated top" and d["r1_ok"] is None
    assert "no speed-ladder stops" in d["words"] and "5 and 10 cm/s" in d["words"]
    assert SL.derive([], default=10.0)["source"] == "site default"
    assert SL.derive([], default=15.0)["speed"] <= SL.FW_MAX_CMS      # never over what the wheels can do


def test_a_typed_speed_is_kept_and_warned_when_it_breaks_r1():
    ss = stops(tau=0.5, cv=0.3)
    d = SL.derive(ss, typed=12.0, robot="Alpha")
    assert d["speed"] == 12.0 and d["source"] == "typed" and d["r1_ok"] is False
    assert "R1 asks 2 and 3 cm" in d["warn"] and "the data's own speed is" in d["warn"]
    ok = SL.derive(ss, typed=5.0)
    assert ok["speed"] == 5.0 and ok["warn"] is None and ok["r1_ok"] is True
    hi = SL.derive(ss, typed=15.0)                      # 16 Dec: typed 15; the wheels top out at 12.46 cm/s
    assert hi["speed"] == 15.0 and "outside the speeds" in hi["warn"] and "above what the wheels can do" in hi["warn"]
    assert abs(SL.FW_MAX_CMS - 12.46) < 0.01


def test_the_camera_guard_limits_the_speed():
    ss = stops(tau=0.1, cv=0.2, cross_sd=0.2)           # the stops alone allow 12
    site = {"pic_age_s": [0.3] * 90 + [0.5] * 10, "guard_limit_cm": 4.5}      # 4.5 cm / 0.5 s = 9 cm/s
    d = SL.derive(ss, site)
    assert d["speed"] == 9.0 and "camera guard" in d["words"] and "held to 9 cm/s" in d["words"]
    assert SL.derive(ss, {"pic_age_s": [0.3] * 100, "guard_limit_cm": 6.0})["speed"] == 12.0


def test_the_ladder_drives_every_level_equally_often_in_random_blocks():
    lv = SL.ladder_levels(40, seed=2)
    assert all(lv.count(v) == 10 for v in SL.LEVELS)
    assert all(sorted(lv[i:i + 4]) == sorted(SL.LEVELS) for i in range(0, 40, 4))
    assert lv != SL.ladder_levels(40, seed=3) and lv != sorted(lv)
    pts = {"P01": (30.0, 30.0), "P02": (40.0, 30.0), "P05": (16.0, 126.0), "P11": (150.0, 82.0)}
    order = SL.ladder_order(pts, 5, seed=1)
    assert len(order) == 20 and all(a[0] != b[0] for a, b in zip(order, order[1:]))
    for (a, _), (b, _) in zip(order, order[1:]):        # every leg long enough to reach its speed
        assert math.hypot(pts[a][0] - pts[b][0], pts[a][1] - pts[b][1]) >= 25.0
    assert max(SL.LEVELS) <= SL.FW_MAX_CMS


# --------------------------------------------------------------------------------------------- the lead, measured

def test_a_lead_measured_by_the_ladder_is_not_capped_at_1_5_cm():
    leads = {"5": 1.2, "7.5": 1.9, "10": 2.5, "12": 3.0}
    assert abs(SR.stop_lead_for(leads, 12.0, 100.0, measured=True) - 3.0) < 1e-9
    assert abs(SR.stop_lead_for(leads, 11.0, 100.0, measured=True) - 2.75) < 1e-9
    assert abs(SR.stop_lead_for(leads, 15.0, 100.0, measured=True) - 3.0) < 1e-9      # nothing extended past the top
    assert abs(SR.stop_lead_for(leads, 2.5, 100.0, measured=True) - 0.6) < 1e-9
    assert SR.stop_lead_for(leads, 12.0, 5.0, measured=True) <= 0.4 * 5.0             # the share of a leg stays
    assert SR.stop_lead_for(leads, 12.0, 100.0) <= 1.5 * 12.0 / 12.0 + 1e-9           # the two-speed way: capped


# --------------------------------------------------------------------------------------------- the stop's log

def _coord():
    mm, plan = KG.production_plan()
    c = KG.coord(mm, plan)
    c.args.stop_lead_measured = []
    return c


def _stand(c, b, at, target, t0, age=0.3):
    c.cam_unc = lambda f: 1.6
    c.cam_info = lambda: {"moved": {}}
    c.point_csv = lambda rec: None
    b.pose = (at[0], at[1], 0.0)
    b.pose_hist = [(t0 - 1.0, at[0], at[1], 0.0, 0), (t0 + 2.0, at[0], at[1], 0.0, 0)]
    b.fix_log = [dict(t=t0 + 0.3 * k + age, tp=t0 + 0.3 * k, x=at[0], y=at[1], sigma=0.5, cams=["overhead"],
                      apart=0.0, ppc=None, tagged=True, unc=1.6) for k in range(1, 5)]
    return c.record_point(b, "point P13", t0, t0 + 2.0, target=list(target))


def test_every_stop_is_logged_with_its_arrival_speed_and_its_miss_along_and_across(monkeypatch):
    for on in (True, False):
        monkeypatch.setattr(RP, "APPROACH_LOG", on)
        c = _coord()
        b = c.bots["Alpha"]
        c.args.stop_lead = ["Alpha=5:0.4,10:0.9"]
        stp = c.with_stop_lead("Alpha", {"type": "drive", "from": [100.0, 50.0, 0.0], "to": [200.0, 50.0, 0.0],
                                         "speed": 10.0})
        assert abs(stp["to"][0] - 199.1) < 1e-6
        _stand(c, b, (202.6, 49.2), (200.0, 50.0), RP.now() - 2.0)
        rec = c.points[-1]
        if not on:
            assert "approach_cms" not in rec            # before e38
            continue
        assert rec["approach_cms"] == 10.0 and rec["lead_cm"] == 0.9 and rec["approach_leg_cm"] == 100.0
        assert abs(rec["along_cm"] - 2.6) < 0.01 and abs(rec["cross_cm"] + 0.8) < 0.01
        assert abs(rec["pic_age_s"] - 0.3) < 0.01
        # a drive that was to end somewhere else is not this stop's approach
        c.with_stop_lead("Alpha", {"type": "drive", "from": [100.0, 50.0, 0.0], "to": [150.0, 50.0, 0.0],
                                   "speed": 10.0})
        b.odo = float(getattr(b, "odo", 0.0) or 0.0) + 500.0
        _stand(c, b, (202.6, 49.2), (200.0, 50.0), RP.now() - 2.0)
        assert "approach_cms" not in c.points[-1]


def test_a_runs_stops_go_into_the_record_once_and_the_next_run_derives_from_them(tmp_path):
    run = tmp_path / "20261217-visit"
    (run / "run").mkdir(parents=True)
    ss = stops(tau=0.5, cv=0.3, n=20)
    with open(run / "run" / "coordinator.jsonl", "w") as f:
        for k, s in enumerate(ss):
            f.write(json.dumps(dict(event="point_confidence" if k % 7 else "point_not_reached", t=1000.0 + k,
                                    robot="Alpha", point="point P01", approach_cms=s["v"], along_cm=s["along"],
                                    cross_cm=s["cross"], lead_cm=0.0, pic_age_s=0.3, interrupted=0)) + "\n")
        f.write(json.dumps(dict(event="point_confidence", t=5000.0, robot="Alpha", point="point P02")) + "\n")
        f.write(json.dumps(dict(event="cam_guard_limit", t=5001.0, robot="Alpha", limit_cm=4.6)) + "\n")
    store = str(tmp_path / "speed_ladder.json")
    assert SL.ingest(store, str(run), "school", {"Alpha": "AL-EB54"}) == {"AL-EB54": 80}
    assert SL.ingest(store, str(run), "school", {"Alpha": "AL-EB54"}) == {"AL-EB54": 0}        # not twice
    d = SL.load(store)
    assert len(d["robots"]["AL-EB54"]["stops"]) == 80 and d["sites"]["school"]["guard_limit_cm"] == 4.6
    assert len(d["sites"]["school"]["pic_age_s"]) == 160       # the ages of both passes are a record of the site
    got = SL.derive(d["robots"]["AL-EB54"]["stops"], d["sites"]["school"])
    assert got["source"] in ("derived", "slowest measured") and got["n_stops"] == 80


# --------------------------------------------------------------------------------------------- the mission's choice

def _args(tmp_path, **k):
    a = types.SimpleNamespace(dry=True, site_={"name": "school"}, aliases_={"AL-EB54": "Alpha"}, robots="Alpha",
                              visit_speed_cms=None, speed_ladder=0, speed_ladder_file=str(tmp_path / "sl.json"),
                              visit_order="P01,P05")
    a.__dict__.update(k)
    return a


def _mm():
    return {"tasks": {"Alpha": {"visit": [{"goto": [10, 10, 90.0], "label": "sync wiggle 1 turn"},
                                          {"goto": [30.0, 30.0], "label": "point P01"},
                                          {"wait_s": 1.0, "label": "at point P01"},
                                          {"goto": [16.0, 126.0], "label": "point P05"}]}}}


def test_a_visit_run_drives_each_robot_at_its_derived_speed_and_the_old_way_is_behind_the_switch(tmp_path, monkeypatch):
    out = tmp_path / "runs" / "r1"
    out.mkdir(parents=True)
    d = SL.load(str(tmp_path / "sl.json"))
    SL.add_stops(d, "AL-EB54", stops(tau=0.5, cv=0.3))            # kept under its WiFi name
    SL.save(str(tmp_path / "sl.json"), d)
    said = []
    monkeypatch.setattr(MR, "say", said.append)
    mm = _mm()
    a = _args(tmp_path)
    v = MR.speed_choice(a, str(out), mm, 10.0)
    want = SL.derive(d["robots"]["AL-EB54"]["stops"])["speed"]
    assert v == want and 5.0 <= v < 12.0
    its = mm["tasks"]["Alpha"]["visit"]
    assert its[1]["cruise_cms"] == want and its[3]["cruise_cms"] == want and "cruise_cms" not in its[0]
    assert any(s.startswith("SPEED Alpha drives at %g cm/s: the fastest speed whose stops stay within 3 cm" % want)
               for s in said)
    line = json.load(open(out / "speed_choice.json"))["line"]
    assert "the fastest speed whose stops stay within 3 cm 95 % of the time" in line      # Mission Control's line
    # the measured leads go to run_plan
    assert MR.ladder_lead_specs(a, str(out), ["Alpha"])["Alpha"].startswith("5:")
    # a typed speed: kept, warned
    said[:] = []
    assert MR.speed_choice(_args(tmp_path, visit_speed_cms=12.0), str(out), _mm(), 10.0) == 12.0
    assert any(s.startswith("WARNING: SPEED Alpha at the typed 12 cm/s") for s in said)
    # the old way
    monkeypatch.setenv("MIRLT_VISIT_SPEED", "typed")
    mm2 = _mm()
    assert MR.speed_choice(_args(tmp_path), str(out), mm2, 10.0) == 10.0
    assert all("cruise_cms" not in it for it in mm2["tasks"]["Alpha"]["visit"])
    assert MR.ladder_lead_specs(a, str(out), ["Alpha"]) == {}


def test_the_ladder_run_tags_each_leg_with_its_level(tmp_path, monkeypatch):
    out = tmp_path / "runs" / "r2"
    out.mkdir(parents=True)
    monkeypatch.setattr(MR, "say", lambda s: None)
    mm = _mm()
    a = _args(tmp_path, speed_ladder=1, ladder_speeds_={"Alpha": [7.5, 12.0]})
    MR.speed_choice(a, str(out), mm, 10.0)
    its = mm["tasks"]["Alpha"]["visit"]
    assert its[1]["cruise_cms"] == 7.5 and its[3]["cruise_cms"] == 12.0
    assert MR.visit_dwell_of(a) == MR.LADDER_DWELL_S


def test_the_e38_switches_are_in_the_safety_group():
    assert SG.DEFAULT["MIRLT_VISIT_SPEED"] == "derived" and SG.OLD["MIRLT_VISIT_SPEED"] == "typed"
    assert "ladder" in SG.CHOICES["MIRLT_VISIT_SPEED"]
    assert SG.DEFAULT["MIRLT_STOP_APPROACH_LOG"] == "1" and SG.value("MIRLT_VISIT_SPEED") == "derived"


def test_the_simulated_brake_has_a_scatter_that_grows_with_the_speed():
    import robot as SIMR
    rb = types.SimpleNamespace(name="Alpha", mode="move", mv=1, cmdL=60.0, cmdR=60.0, brake_tau_s=0.25,
                               brake_tau_cv=0.3, m=types.SimpleNamespace(brake_tau_s=0.03))
    taus = []
    for _ in range(200):
        rb.cmdL = rb.cmdR = 60.0
        SIMR.Robot.brake(rb)
        taus.append(rb.brake_tau_now)
    m = sum(taus) / len(taus)
    sd = (sum((t - m) ** 2 for t in taus) / len(taus)) ** 0.5
    assert abs(m - 0.25) < 0.02 and abs(sd - 0.075) < 0.015 and rb.cmdL == 0.0
    rb2 = types.SimpleNamespace(name="Alpha", mode="move", mv=1, cmdL=60.0, cmdR=60.0,
                                m=types.SimpleNamespace(brake_tau_s=0.03))
    SIMR.Robot.brake(rb2)
    assert not hasattr(rb2, "brake_tau_now")            # no spread asked: as before


def test_the_ladder_says_which_points_only_teach_the_slow_level():
    """Simulator, 17 Dec: every leg ending at P02 (beside a keep-out) was finished at 5 cm/s whatever its level."""
    def leg(lab, v):
        return [{"type": "turn", "speed": 60.0}, {"type": "drive", "speed": v, "label": "point " + lab},
                {"type": "wait", "label": "at point " + lab}]
    plan = {"robots": {"Alpha": leg("P01", 12.0) + leg("P02", 5.0) + leg("P11", 7.5) + leg("P02", 5.0)}}
    w = MR.ladder_plan_words(plan, {"Alpha": [12.0, 10.0, 7.5, 5.0]})
    assert "arrives at its stops at 5 cm/s x 2, 7.5 cm/s x 1, 12 cm/s x 1" in w[0]
    assert w[1].startswith("WARNING: SPEED LADDER Alpha: 1 legs were finished slower than their level (P02 x 1)")
    assert len(MR.ladder_plan_words({"robots": {"Alpha": leg("P01", 12.0)}}, {"Alpha": [12.0]})) == 1
