"""e26 (tracking and planning rebuilt, 5 Dec 2026): the new parts, offline. Each test fails on the old way where there is
one (the switch's old value), and checks the new part's own rule otherwise.

Changelog: e26-2026-12-05a first version.
"""
import math
import os
import socket
import subprocess
import sys
import time

import pytest

FLEET = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.dirname(os.path.dirname(FLEET))
sys.path.insert(0, FLEET)

import safety_group as SG          # noqa: E402
import tracker_service as TS       # noqa: E402
import e26_timing as ET            # noqa: E402

E26 = ("MIRLT_FIX_FORWARD", "MIRLT_REFIT", "MIRLT_FRAMES_IN", "MIRLT_LINK_PROCESS", "MIRLT_DRIFT_MODEL",
       "MIRLT_BLIND_PATH", "MIRLT_ID_AUTHORITY", "MIRLT_HEADING_LEG_CHECK", "MIRLT_SMOOTH_CORRECT", "MIRLT_PLANNER",
       "MIRLT_SPEED_RULE", "MIRLT_ROAM_SPEED", "MIRLT_PLAN_ORDER", "MIRLT_CREEP_RESERVED", "MIRLT_SITE_MARGIN",
       "MIRLT_SCHOOL_FALL_RISK", "MIRLT_ROAM_AIM", "MIRLT_VISIT_EXEC")


def test_switches_in_the_safety_group_with_an_old_way():
    for k in E26:
        assert k in SG.DEFAULT, k
        assert SG.OLD[k] != SG.DEFAULT[k], k
    doc = open(os.path.join(REPO, "docs", "how-to", "safety-group.md")).read()
    for k in E26:
        assert k in doc, "regenerate docs/how-to/safety-group.md (%s missing)" % k


def test_freeroam_forwards_the_newest_fix_per_batch():
    src = open(os.path.join(FLEET, "freeroam.py")).read()
    assert 'SG_.value("MIRLT_FIX_FORWARD") == "newest"' in src and "newest_i.get(n) != i_" in src


def _auth():
    a = TS.IdentityAuthority(["A", "B"])
    return a


def _drive(a, name, t0, t1, v, cam_v=None, start=(0.0, 0.0), dt=0.1):
    cam_v = v if cam_v is None else cam_v
    t = t0
    while t <= t1 + 1e-9:
        a.own_pose(name, t, start[0] + v * (t - t0), start[1])
        a.fix(name, t, start[0] + cam_v * (t - t0), start[1])
        t += dt


def test_authority_motion_agreeing_keeps_the_name():
    a = _auth()
    _drive(a, "A", 0.0, 10.0, 5.0)
    assert a.ok("A") and a.counts["matches"] > 5 and a.counts["mismatches"] == 0


def test_authority_track_moving_unlike_the_wheels_unproves():
    a = _auth()
    _drive(a, "A", 0.0, 10.0, 0.0, cam_v=6.0)       # the camera's "A" drives, A's wheels stand: another body
    assert not a.ok("A")


def test_authority_slip_is_not_identity_evidence():
    a = _auth()
    _drive(a, "A", 0.0, 10.0, 6.0, cam_v=0.0)       # wheels turn, the body stands: a slip / a hang
    assert a.ok("A") and a.counts["mismatches"] == 0


def test_kidnap_is_seen_from_a_jump_while_the_wheels_stand():
    a = _auth()
    for k in range(40):
        t = 0.1 * k
        a.own_pose("A", t, 10.0, 10.0)
        a.fix("A", t, 10.0, 10.0)
    for k in range(40, 44):
        t = 0.1 * k
        a.own_pose("A", t, 10.0, 10.0)
        a.fix("A", t, 40.0, 40.0)
    assert a.counts["kidnaps"] == 1


def test_blind_error_from_the_record_and_the_path_check():
    class Tr:
        k_cal = 1.0

        def fit(self):
            return (2.0, 0.07, 0.0, 0.0, 100)
    assert abs(TS.blind_err(Tr(), 100.0) - 9.0) < 1e-9
    pts = [(60.0, 60.0 + s, s) for s in range(0, 20, 2)]
    assert TS.path_clear(pts, 0.0, lambda d: TS.blind_err(Tr(), d), lambda x, y: 50.0, 5.0, 6.72)
    assert not TS.path_clear(pts, 0.0, lambda d: TS.blind_err(Tr(), d), lambda x, y: 9.0, 5.0, 6.72)


def test_school_margin_from_the_fall_risk():
    m5, m10 = TS.edge_margin_cm(0.001, 5.0), TS.edge_margin_cm(0.001, 10.0)
    assert 11.0 < m5 < 13.0 and m10 > m5
    assert TS.edge_margin_cm(0.0001, 5.0) > m5 > TS.edge_margin_cm(0.01, 5.0)


def test_track_heading():
    pts = [(10.0 + 0.8 * k, 20.0 + 0.8 * k) for k in range(10)]
    h, sd = TS.track_heading(pts)
    assert abs(h - 45.0) < 0.5 and sd < 1.0


def test_cpu_model_e25b_saturated_e26_not():
    a = ET.CpuModel(dict(tracker="in-loop", refit="every-5-fleet", frames="planner"))
    b = ET.CpuModel(dict(tracker="in-loop", refit="own-samples", frames="recorder"))
    assert a.saturated and not b.saturated
    assert sorted(a.pass_s() for _ in range(200))[100] > 1.0 > sorted(b.pass_s() for _ in range(200))[100]


def test_refit_rule_fewer_refits(monkeypatch):
    import odo_trust as OT
    monkeypatch.setattr(OT, "ASYNC", False)

    def run(mode):
        monkeypatch.setattr(OT, "REFIT_MODE", mode)
        OT._FLEET_FIT.clear()
        ts = {n: OT.Trust(n) for n in ("Left", "Center", "Right")}
        OT.link(ts)
        n0 = OT.REFITS[0]
        for k in range(150):
            for t in ts.values():
                t.add_sample(10.0 + k % 30, 2.5 + 0.05 * (k % 30), t=float(k))
                t.fit()
        return OT.REFITS[0] - n0
    assert run("own-samples") < run("every-5-fleet") / 3


def test_link_process_stops_when_the_planner_stalls():
    import link_process as LP
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("127.0.0.1", 0))
    port = rx.getsockname()[1]
    rx.settimeout(0.05)
    old = LP.CMD_PORT
    LP.CMD_PORT = port
    try:
        lp = LP.LinkProcess({"A": "127.0.0.1"})
        lp.alive()
        time.sleep(LP.ALIVE_S + 2.0)          # the planner silent: heartbeats stop after ALIVE_S
        while True:
            try:
                rx.recv(64)
            except OSError:
                break
        got = 0
        t0 = time.time()
        while time.time() - t0 < 1.5:
            try:
                rx.recv(64)
                got += 1
            except OSError:
                pass
        lp.close()
    finally:
        LP.CMD_PORT = old
    assert got == 0


def test_horizon_planner_no_conflicts_short_roam(tmp_path):
    out = tmp_path / "r.json"
    subprocess.run([sys.executable, os.path.join(FLEET, "horizon_planner.py"), "--mode", "roam", "--robots", "3",
                    "--minutes", "1.5", "--seed", "2", "--json-out", str(out)], check=True, capture_output=True,
                   timeout=600)
    import json
    r = json.loads(out.read_text())
    assert r["conflicts"] == 0 and r["driving_share"] > 0.5
