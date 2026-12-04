"""Ground truth by tape (tools/groundtruth, 2026-12-04). Changelog: 2026-12-04a first version.

    python3 -m pytest tools/groundtruth/tests -q          # about 4 minutes (two real-time simulator flows)
    python3 -m pytest tools/groundtruth/tests -q -k "not flow"     # the arithmetic alone, a few seconds

Offline only: the arithmetic against a wheel-by-wheel model with known errors, the tape layout's room on the board,
typed readings, the analysis on fake typed measurements, and the whole flow (runner -> simulated robots on firmware
2026-11-05d -> a simulated tape measure -> analysis) in its own network namespace, so the robots' ports never clash
with another simulated board on this machine.
"""
import csv
import json
import math
import os
import shutil
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
GT = os.path.dirname(HERE)
if GT not in sys.path:
    sys.path.insert(0, GT)

import gt_math as M        # noqa: E402
import gt_run as R         # noqa: E402
import gt_analyze as A     # noqa: E402


# ---------------------------------------------------------------------------------------------- the arithmetic
@pytest.mark.parametrize("e_b,e_d", [(1.03, 1.0), (0.98, 1.0), (1.0, 1.005), (1.0, 0.996), (1.02, 1.004), (0.985, 0.997)])
def test_umbmark_recovers_known_wheel_errors(e_b, e_d):
    """A robot with a known wheelbase error and wheel-diameter ratio drives the open-loop squares; UMBmark's
    formulas must give those two numbers back (signs included)."""
    cw = [M.model_return(40, "cw", e_b, e_d)[:2]]
    ccw = [M.model_return(40, "ccw", e_b, e_d)[:2]]
    u = M.umbmark(cw, ccw, 40)
    assert u["e_b"] == pytest.approx(e_b, abs=0.004)
    assert u["e_d"] == pytest.approx(e_d, abs=0.0008)
    assert u["e_max_syst"] == pytest.approx(max(math.hypot(*cw[0]), math.hypot(*ccw[0])))
    assert u["alpha_y_deg"] == pytest.approx(u["alpha_deg"], abs=0.6)       # the x and y versions agree
    assert u["beta_y_deg"] == pytest.approx(u["beta_deg"], abs=0.35)


@pytest.mark.parametrize("gain,drift", [(0.96, 0.0), (1.03, 0.0), (1.0, 0.5), (0.98, -0.3)])
def test_umbmark_gyro_reading(gain, drift):
    """Turns on the gyro: alpha is the gyro's scale (real turn / asked turn), beta the drift picked up per side."""
    u = M.umbmark([M.model_return(40, "cw", turn_gain=gain, drift_deg_per_side=drift)[:2]],
                  [M.model_return(40, "ccw", turn_gain=gain, drift_deg_per_side=drift)[:2]], 40)
    assert u["gyro_scale_factor"] == pytest.approx(gain, abs=0.006)
    assert u["beta_deg"] == pytest.approx(drift, abs=0.08)


def test_perfect_robot_returns_to_zero():
    for d in ("cw", "ccw"):
        assert M.model_return(40, d) == pytest.approx((0, 0, 0), abs=1e-6)
    u = M.umbmark([(0.0, 0.0)], [(0.0, 0.0)], 40)
    assert u["e_b"] == pytest.approx(1.0) and u["e_d"] == pytest.approx(1.0) and u["e_max_syst"] == 0


def test_tape_readings_round_trip():
    for pose in [(0, 0, 0), (1.3, -2.2, 7.0), (-4.0, 5.5, -14.0), (0.4, 0.1, 25.0)]:
        assert M.pose_from_corners(*M.corners_from_pose(*pose)) == pytest.approx(pose, abs=1e-9)
    # on the mark: every reading is zero
    assert M.corners_from_pose(0, 0, 0) == pytest.approx((0, 0, 0))
    # 2 cm ahead, square: both corners 2 cm in front; 1 cm to the right: the third reading is +1
    assert M.corners_from_pose(2, -1, 0) == pytest.approx((2, 2, 1))
    # turned left: the right back corner swings forward
    a, b, c = M.corners_from_pose(0, 0, 10)
    assert b > a
    d, th = M.straight_from_ticks(*M.ticks_from_pose(100.4, 0.0, 2.0))
    assert d == pytest.approx(100.4, abs=0.02) and th == pytest.approx(2.0, abs=0.05)
    d, _ = M.straight_from_ticks(*M.ticks_from_pose(99.0, 3.0, 0.0))     # 3 cm sideways: 0.05 cm on the distance
    assert d == pytest.approx(99.0, abs=0.06)


def test_layout_keeps_the_clearance_and_side_is_derived():
    lay = M.layout()
    assert lay["side"] == 40.0                       # 122 cm board, 10 cm/s: the largest multiple of 5 cm that fits
    for k in ("square", "straight"):
        assert lay[k]["room_cm"] >= lay[k]["need_cm"]
    assert M.square_side_cm(122.0) == 40.0 and M.square_side_cm(100.0) < 40.0 and M.square_side_cm(244.0) > 40.0
    # every corner of both squares and both ends of the straight keep the room, on the board itself
    b, s = lay["board"], lay["side"]
    cx, cy = lay["square"]["centre"]
    for d in ("cw", "ccw"):
        for st in M.square_steps(s, d):
            if st[0] == "D":
                for mx, my in ((st[1], st[2]), (st[3], st[4])):
                    bx, by = cx - my, cy + mx            # mark frame (x ahead, y left), heading 90 deg on the board
                    assert min(bx, b - bx, by, b - by) >= lay["square"]["need_cm"]
    sx, sy = lay["straight"]["centre"]
    ex, ey = sx + 100 / math.sqrt(2), sy + 100 / math.sqrt(2)
    assert min(sx, sy, b - ex, b - ey) >= lay["straight"]["need_cm"]


def test_square_steps_close_and_turn_the_right_way():
    for d, s in (("ccw", 1), ("cw", -1)):
        st = M.square_steps(40, d)
        assert [q[0] for q in st] == ["D", "T"] * 4
        assert st[0][1:5] == (0.0, 0.0, 40.0, 0.0) and st[6][3:5] == (0.0, 0.0)
        assert st[1][1] == s * 90.0 and st[7][1] == 0.0
        assert st[2][4] == s * 40.0                  # ccw: the square lies to the left (+y)


def test_typed_readings():
    assert R.parse_cm("3.4") == 3.4 and R.parse_cm(" -0,5 ") == -0.5 and R.parse_cm("12 cm") == 12.0
    assert R.parse_cm("+1") == 1.0 and R.parse_cm("") is None and R.parse_cm("abc") is None and R.parse_cm("nan") is None


def test_refuses_a_board_too_small(capsys):
    assert R.main(["umbmark", "--board", "122", "--side", "60", "--dry"]) == 2
    assert "REFUSED" in capsys.readouterr().out


def test_only_commands_of_firmware_1105d():
    """The runner sends nothing the home robots' firmware (2026-11-05d, not reflashed) does not know."""
    src = open(os.path.join(GT, "gt_run.py")).read()
    for newer in ("farc", "fspd", "fsteer", "fix_escape", "fs %d R", " R %"):
        assert newer not in src.replace("fleet_sim", "")
    fw = subprocess.run(["git", "show", "18fe4e6:firmware/home_lab/params.h"], capture_output=True, text=True,
                        cwd=os.path.dirname(os.path.dirname(GT)))
    if fw.returncode != 0:
        pytest.skip("the firmware's history is not in this clone")
    used = [k for k, _ in R.SAFE_SETTINGS] + ["straight_cm", "straight_rpm", "turn_n", "turn_alt", "turn_method",
                                             "turn_deg", "start_nudge_cm", "calib_spin_deg", "calib_roll_min_cm",
                                             "calib_blink_ms", "wheel_scale", "gyro_scale", "gyro_drift_dps"]
    for k in used:
        assert '{"%s"' % k in fw.stdout, k


# ---------------------------------------------------------------------------------------------- fake typed measurements
def _fake_session(tmp_path, name, rows):
    d = tmp_path / name
    d.mkdir()
    with open(d / "gt_runs.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=R.RUN_COLUMNS)
        w.writeheader()
        for r in rows:
            w.writerow(r)
    json.dump(dict(dry=False, test=rows[0]["test"]), open(d / "gt_session.json", "w"))
    return str(d)


def test_analysis_on_fake_typed_measurements(tmp_path):
    """Nick's typed readings for a robot with known errors: the analysis must report them."""
    rows = []
    k = 0
    for i in range(3):
        for d in ("ccw", "cw"):
            k += 1
            x, y, th = M.model_return(40, d, turn_gain=0.97, drift_deg_per_side=0.2)
            a, b, c = M.corners_from_pose(x + 0.05 * (i - 1), y - 0.05 * (i - 1), th)     # a little scatter
            mx, my, mth = M.pose_from_corners(round(a, 1), round(b, 1), round(c, 1))       # typed to 1 mm
            rows.append(dict(session="fake", test="umbmark", robot="Left", mode="gyro", direction=d, run=k, valid=1,
                             result="done", side_cm=40, speed_cms=10, gyro_scale=1.0, wheel_scale=0.98,
                             t_start=1000, t_end=1048, own_x=0.0, own_y=0.0, own_th=0.0, tape_1=round(a, 1),
                             tape_2=round(b, 1), tape_3=round(c, 1), meas_x="%.2f" % mx, meas_y="%.2f" % my,
                             meas_th="%.2f" % mth))
    rows.append(dict(session="fake", test="umbmark", robot="Left", mode="gyro", direction="cw", run=k + 1, valid=0,
                     result="failed", note="step 3 (drive) failed: plywood edge"))
    s1 = _fake_session(tmp_path, "fake-umb", rows)
    t = [dict(session="fake2", test="tape100", robot="Left", mode="gyro", direction="straight", run=i + 1, valid=1,
              result="done", cmd_cm=100, wheel_scale=0.98, own_x=100.0, own_y=0.0, own_th=0.0, tape_1=v, tape_2=v,
              meas_x="%.2f" % v, meas_th="0.0") for i, v in enumerate([96.1, 96.0, 96.2, 95.9, 96.0])]
    s2 = _fake_session(tmp_path, "fake-tape", t)
    out = tmp_path / "out"
    assert A.main([s1, s2, "--out", str(out)]) == 0
    res = json.load(open(out / "results.json"))
    u = res["umbmark"][0]
    assert u["cw"]["n"] == 3 and u["ccw"]["n"] == 3
    assert u["gyro_scale_factor"] == pytest.approx(0.97, abs=0.006) and u["beta_deg"] == pytest.approx(0.2, abs=0.1)
    assert u["resolved"] is True and u["drift_dps"] == pytest.approx(0.2 / 12.0, abs=0.01)
    assert res["runs"]["valid"] == 11 and len(res["runs"]["not_counted"]) == 1
    tp = res["tape100"][0]
    assert tp["tape_mean"] == pytest.approx(96.04, abs=0.01) and tp["own_vs_tape_pct"] == pytest.approx(4.12, abs=0.05)
    assert tp["wheel_scale_tape"] == pytest.approx(0.98 * 0.9604, abs=0.0005)
    md = open(out / "results.md").read()
    for word in ("## Premise", "## Data", "## Conclusion", "## What's next", "Sweep 1", "Sweep 2", "E_max,syst",
                 "standard deviation", "plywood edge"):
        assert word in md
    assert "PRACTICE DATA" not in md
    assert os.path.exists(out / "umbmark_clusters.png") and os.path.exists(out / "tape100_runs.png")


def test_one_direction_only_is_said_not_computed(tmp_path):
    x, y, th = M.model_return(40, "cw", turn_gain=0.97)
    s = _fake_session(tmp_path, "one", [dict(session="one", test="umbmark", robot="Right", mode="gyro", direction="cw",
                                             run=1, valid=1, result="done", side_cm=40, own_x=0, own_y=0, own_th=0,
                                             meas_x=x, meas_y=y, meas_th=th)])
    assert A.main([s, "--no-camera"]) == 0
    assert "only one direction was measured" in open(os.path.join(s, "results.md")).read()


# ---------------------------------------------------------------------------------------------- the whole flow
def _flow(tmp_path, args, timeout):
    if shutil.which("unshare") is None:
        pytest.skip("no unshare: the simulated robots need their own network namespace")
    out = str(tmp_path / "session")
    cmd = ["unshare", "-rn", sys.executable, os.path.join(GT, "gt_run.py")] + args + ["--dry", "--out", out]
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    if "Operation not permitted" in p.stderr or "unshare:" in p.stderr:
        pytest.skip("network namespaces are not allowed here")
    assert p.returncode == 0, p.stdout[-3000:] + p.stderr[-2000:]
    return out, p.stdout


def test_flow_tape100_in_the_simulator(tmp_path):
    out, txt = _flow(tmp_path, ["tape100", "--runs", "2", "--sim-arg=--uncalibrated"], 240)
    rows = list(csv.DictReader(open(os.path.join(out, "gt_runs.csv"))))
    assert len(rows) == 2 and all(r["valid"] == "1" and r["firmware"] == "2026-11-05d" for r in rows)
    assert "compass check" in txt                    # an uncalibrated robot is checked BEFORE it is put on the mark
    for r in rows:
        assert 95.0 < float(r["meas_x"]) < 105.0 and float(r["own_x"]) == pytest.approx(100.0, abs=0.5)
    res = json.load(open(os.path.join(out, "results.json")))
    assert res["tape100"][0]["n"] == 2 and abs(res["tape100"][0]["own_vs_tape_pct"]) < 5
    assert os.path.exists(os.path.join(out, "results.md")) and os.path.exists(os.path.join(out, "follow.csv"))
    info = json.load(open(os.path.join(out, "gt_session.json")))
    assert info["robots"]["Left"]["firmware"] == "2026-11-05d" and info["valid_runs"] == 2


def test_flow_umbmark_both_modes_in_the_simulator(tmp_path):
    out, txt = _flow(tmp_path, ["umbmark", "--robots", "Left", "--runs", "1", "--side", "25"], 300)
    rows = list(csv.DictReader(open(os.path.join(out, "gt_runs.csv"))))
    assert [r["direction"] for r in rows] == ["ccw", "cw"] and all(r["valid"] == "1" for r in rows)
    for r in rows:                                   # gyro squares: the robot believes it is back on its start
        assert math.hypot(float(r["own_x"]), float(r["own_y"])) < 1.5
        assert math.hypot(float(r["meas_x"]), float(r["meas_y"])) < 12.0
    res = json.load(open(os.path.join(out, "results.json")))
    assert "e_max_syst" in res["umbmark"][0] and res["umbmark"][0]["mode"] == "gyro"
    out2, _ = _flow(tmp_path / "w", ["umbmark", "--robots", "Left", "--runs", "1", "--side", "25", "--mode", "wheels"], 300)
    rows = list(csv.DictReader(open(os.path.join(out2, "gt_runs.csv"))))
    assert len(rows) == 2 and all(r["valid"] == "1" and r["wheel_x"] != "" for r in rows)
    assert len(rows[0]["run_ids"].split()) == 8      # four `run straight` and four `run turn`
    turns = list(csv.DictReader(open(os.path.join(out2, "turn.csv"))))
    assert len(turns) == 8 and all(t["method"] == "library" for t in turns)
    # the robot's settings are put back after the wheel-only runs
    log = open(os.path.join(out2, "gt_log.txt")).read()
    assert "does NOT count" not in log


def test_flow_stop_from_outside_ends_the_run(tmp_path):
    """`stopall` (a `stop` straight to the robot) in the middle of a square: the run does not count, nothing more is
    sent, the program ends (tests/stop_harness.py)."""
    if shutil.which("unshare") is None:
        pytest.skip("no unshare")
    p = subprocess.run(["unshare", "-rn", sys.executable, os.path.join(HERE, "stop_harness.py"), str(tmp_path / "s")],
                       capture_output=True, text=True, timeout=200)
    if "Operation not permitted" in p.stderr or "unshare:" in p.stderr:
        pytest.skip("network namespaces are not allowed here")
    assert "STOP-HARNESS PASS" in p.stdout, p.stdout[-2500:] + p.stderr[-1500:]
