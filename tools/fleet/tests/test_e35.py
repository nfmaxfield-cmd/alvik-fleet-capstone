"""e35 (the first day on the new 8 x 8 ft table with six new robots; the 14 Dec home run): the park target on the board,
no false board rescale, the table8 dry run, the six-robot edge check, camera coverage, false stuck halts, AprilTags and
the small setup commands. Offline only: nothing here touches a robot, a Pi or a camera.

Changelog: e35-tests-2026-12-15a first version.
"""
import json
import math
import os
import subprocess
import sys

import numpy as np
import pytest

FLEET = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TOOLS = os.path.dirname(FLEET)
REPO = os.path.dirname(TOOLS)
for p in (FLEET, os.path.join(TOOLS, "recognition"), os.path.join(TOOLS, "pi")):
    if p not in sys.path:
        sys.path.insert(0, p)

import freeroam_core as FC      # noqa: E402
import proven_workspace as PW   # noqa: E402
import safety_group as SG       # noqa: E402

HOME = (0.0, 0.0, 122.0, 122.0)
TABLE8 = (0.0, 0.0, 244.0, 244.0)


@pytest.fixture(autouse=True)
def _conf(monkeypatch, tmp_path):
    monkeypatch.delenv("MIRLT_NTFY_TOPIC", raising=False)
    monkeypatch.setenv("MIRLT_CONF_DIR", str(tmp_path))


def ctl(names, board, ws=True):
    sent = []
    w = None
    if ws:
        w = PW.ProvenWorkspace(board)
        w.see()
    c = FC.Controller(list(names), board, lambda n, t: sent.append((n, t)), lambda tb, r: None, pose_source="blend",
                      workspace=w)
    c.quiet_push = True
    return c, sent


# -- 1. the park target on the board ----------------------------------------------------------------------------------
@pytest.mark.parametrize("board", [HOME, TABLE8])
@pytest.mark.parametrize("corner", [0, 1])
def test_pocket_spot_inside_the_board_and_keeps_the_edge_rule(monkeypatch, board, corner):
    monkeypatch.setattr(FC, "COORD", "train")
    monkeypatch.setattr(FC, "PARK_ON_BOARD", True)
    c, _s = ctl(("Left",), board)
    r = c.R["Left"]
    x = 30.0 if corner == 0 else board[2] - 30.0
    r.own, r.cam = (0.0, x, x, 45.0, "x"), (0.0, x, x, 45.0)
    r.mode = "idle"
    sp = c.pocket_spot(r)
    if sp is None:          # nothing that keeps the rule: park_spot's edge spot is used instead (also on the board)
        sp = c.park_spot(r)
    assert sp is not None
    end = sp[2].end
    need = c.end_need(r, 5.0)
    for v in (end[0] - board[0], board[2] - end[0], end[1] - board[1], board[3] - end[1]):
        assert v >= min(need, FC.HALF + FC.POCKET_CLEAR_CM) - 0.5, (end, need)


@pytest.mark.parametrize("board", [HOME, TABLE8])
def test_pocket_old_way_reproduces_the_9_3_cm_past_the_board(monkeypatch, board):
    """The 14 Dec bug: with the switch off the pocket's corner comes from the outer search limit (board + 20 cm)."""
    monkeypatch.setattr(FC, "COORD", "train")
    monkeypatch.setattr(FC, "PARK_ON_BOARD", False)
    c, _s = ctl(("Left",), board)
    r = c.R["Left"]
    x = board[2] - 20.0
    r.own, r.cam = (0.0, x, x, 45.0, "x"), (0.0, x, x, 45.0)
    r.mode = "idle"
    sp = c.pocket_spot(r)
    assert sp is not None
    end = sp[2].end
    assert end[0] == pytest.approx(board[2] + 9.28, abs=0.2) and end[1] == pytest.approx(board[3] + 9.28, abs=0.2)


def test_pocket_found_when_the_loop_leaves_room_and_it_keeps_the_rule(monkeypatch):
    """With the loop further in (table8's derived inset can be), a pocket exists that keeps both the loop gap and the
    edge rule; its drive passes edge_ok."""
    import coord as CO
    monkeypatch.setattr(FC, "COORD", "train")
    monkeypatch.setattr(FC, "PARK_ON_BOARD", True)
    monkeypatch.setattr(CO, "INSET", 32.0)
    c, _s = ctl(("Left",), TABLE8)
    r = c.R["Left"]
    r.own, r.cam = (0.0, 214.0, 214.0, 45.0, "x"), (0.0, 214.0, 214.0, 45.0)
    r.mode = "idle"
    sp = c.pocket_spot(r)
    assert sp is not None
    end = sp[2].end
    assert 244.0 - end[0] >= c.end_need(r, 5.0) and 244.0 - end[1] >= c.end_need(r, 5.0)
    assert c.edge_ok(r, sp[2], 5.0)


def test_park_on_board_switch_listed():
    assert SG.DEFAULT["MIRLT_PARK_ON_BOARD"] == "1" and SG.OLD["MIRLT_PARK_ON_BOARD"] == "0"


# -- 2. no false board rescale ----------------------------------------------------------------------------------------
import random   # noqa: E402

import start_discovery as D     # noqa: E402


def _drive(x, y, h, short, rng, gyro_short=None):
    """A synthetic proof drive (the wed-sim probe's): true stands from the camera (0.5 cm noise), the robot's own legs
    and turns scaled by `short` (gyro_short: its turns alone)."""
    gs = short if gyro_short is None else gyro_short
    h1 = h + 45; x1, y1 = x + 12 * math.cos(math.radians(h1)), y + 12 * math.sin(math.radians(h1))
    h2 = h1 + 90; x2, y2 = x1 + 12 * math.cos(math.radians(h2)), y1 + 12 * math.sin(math.radians(h2))
    true = [(x, y, h), (x1, y1, h1), (x2, y2, h2)]
    oh1 = h + 45 * gs; ox1, oy1 = x + 12 * short * math.cos(math.radians(oh1)), y + 12 * short * math.sin(math.radians(oh1))
    oh2 = oh1 + 90 * gs; ox2, oy2 = ox1 + 12 * short * math.cos(math.radians(oh2)), oy1 + 12 * short * math.sin(math.radians(oh2))
    own = [(x, y, h), (ox1, oy1, oh1), (ox2, oy2, oh2)]
    d = dict(own=[], cam=[], marks=[], failed=None, last_id=7, at_edge=None)
    t = 0.0
    for k in range(3):
        d["marks"].append(dict(phase=k, t0=t, t1=t + 1.5))
        for i in range(30):
            tt = t + 0.05 * i
            d["own"].append((tt, own[k][0], own[k][1], own[k][2], ""))
            d["cam"].append((tt, true[k][0] + rng.gauss(0, .5), true[k][1] + rng.gauss(0, .5), None, "camera"))
        t += 6.0
    return d


def _case(n_rob, n_short, board, short=1 / 1.18, seed=0, measured=False, gyro_short=None):
    rng = random.Random(seed)
    starts = [(30 + 30 * (i % 3), 30 + 40 * (i // 3), rng.uniform(-180, 180)) for i in range(n_rob)]
    data = {"R%d" % i: _drive(*starts[i], short if i < n_short else rng.uniform(0.98, 1.02), rng,
                              gyro_short=(gyro_short if i < n_short else None)) for i in range(n_rob)}
    return D.analyse(data, board, measured=measured)


@pytest.mark.parametrize("n_rob,n_short", [(1, 1), (2, 2), (3, 2), (6, 3), (6, 4), (6, 6)])
def test_cut_short_reports_never_rescale_the_board(monkeypatch, n_rob, n_short):
    monkeypatch.setattr(D, "SCALE_GUARD", True)
    for board, measured in ((HOME, False), (TABLE8, True)):
        r = _case(n_rob, n_short, board, measured=measured)
        assert r["k_used"] == 1.0 and r["board_found"] == list(board), (n_rob, n_short, r["scale"])
        assert len(r["redo"]) == n_short and set(r["no_pool"]) == set(r["redo"])
        for n in r["redo"]:
            assert r["fits"][n].get("no_pool") == "cut short"


def test_the_14_dec_case_old_way_rescaled(monkeypatch):
    monkeypatch.setattr(D, "SCALE_GUARD", False)
    r = _case(1, 1, HOME)
    assert r["k_used"] == pytest.approx(1.18, abs=0.02)            # the bug, kept behind the switch
    assert r["board_found"][2] < 106


def test_a_real_scale_error_with_agreeing_gyros_still_rescales_home(monkeypatch):
    """The camera really reads 8 % long (every robot's wheels short by the same, gyros right): home rescales as before."""
    monkeypatch.setattr(D, "SCALE_GUARD", True)
    r = _case(3, 3, HOME, short=1 / 1.08, gyro_short=1.0)
    assert r["k_used"] == pytest.approx(1.08, abs=0.02)
    assert not r["redo"]


def test_measured_table_needs_strong_evidence_to_shrink(monkeypatch):
    monkeypatch.setattr(D, "SCALE_GUARD", True)
    one = _case(1, 1, TABLE8, short=1 / 1.18, gyro_short=1.0, measured=True)        # one robot: not enough
    assert one["k_used"] == 1.0 and one.get("refused_shrink")
    three = _case(3, 3, TABLE8, short=1 / 1.08, gyro_short=1.0, measured=True)      # three agreeing: shrinks
    assert three["k_used"] == pytest.approx(1.08, abs=0.02)


def test_gyro_disagreeing_robot_not_pooled(monkeypatch, tmp_path):
    monkeypatch.setattr(D, "SCALE_GUARD", True)
    r = _case(2, 1, HOME, short=1.0, gyro_short=0.85)                # its gyro alone reads 15 % short
    assert r["guard"]["R0"]["verdict"] == "gyro disagrees" and r["k_used"] == 1.0
    pooled = D.pool_fit(str(tmp_path), "R0", r["fits"]["R0"])
    assert pooled == {}


def test_fleet_corr_set_and_reset_keep_the_history(monkeypatch, tmp_path):
    import fleet as F
    monkeypatch.setattr(F, "site_env", lambda: dict(conf_dir=str(tmp_path), name="home", robots=[]))
    monkeypatch.setattr(F, "robot_args", lambda s, names=None: [])
    calls = []
    monkeypatch.setattr(F.subprocess, "call", lambda cmd, cwd=None: calls.append(cmd) or 0)
    D.pool_fit(str(tmp_path), "Right", {"gyro": 1.0277, "gyro_se": 0.01, "wheel": 1.0, "wheel_se": 0.01},
               in_use={"gyro_scale": 1.075, "wheel_scale": 0.979})
    assert F.main(["corr", "Right", "set", "gyro_scale", "1.075", "wheel_scale", "0.979"]) == 0
    sent = calls[-1]
    assert "corr save gyro_scale 1.075" in sent and "corr save wheel_scale 0.979" in sent
    assert any(p.startswith("Right.json.bak-") for p in os.listdir(os.path.join(str(tmp_path), "robots")))
    h = json.load(open(D.cal_path(str(tmp_path), "Right")))
    assert h["pooled"]["gyro"]["value"] == pytest.approx(1.075)
    assert F.main(["corr", "Right", "reset"]) == 0 and calls[-1][2] == "corr reset"


# -- AprilTags found, paired and measured with nothing typed -----------------------------------------------------------
def _split_cams(res=(1280, 720), H=200.0, hfov=70.0):
    sys.path.insert(0, os.path.join(TOOLS, "sim"))
    import tag_cam as CAMS
    a = CAMS.TagCamera((122.0, 61.0, H), (122.01, 61.0, 0.0), size=res, hfov_deg=hfov, seed=3, name="overhead",
                       table=(0, 0, 244, 244), blur_px=0.8, noise=3.0)
    b = CAMS.TagCamera((122.0, 183.0, H), (122.01, 183.0, 0.0), size=res, hfov_deg=hfov, seed=4, name="side",
                       table=(0, 0, 244, 244), blur_px=0.8, noise=3.0)
    return a, b


def _robot(x, y, th_deg, tid, z=6.5, fam="tag36h11", tag_cm=9.0):
    return dict(x=x, y=y, th=math.radians(th_deg), z=z, family=fam, id=tid, tag_cm=tag_cm, roof_cm=9.5, vx=0, vy=0)


def test_tag_family_ids_pairing_and_landmarks_found_without_typing():
    import tag_discover as TD
    a, b = _split_cams()
    robots = [_robot(80, 50, 30, 7), _robot(160, 70, -60, 12), _robot(100, 190, 120, 3)]
    landmark = _robot(200, 20, 0, 40, z=0.0)                 # a reference tag lying on the table: never turns
    frames = {"overhead": [a.render(robots + [landmark]) for _ in range(5)],
              "side": [b.render(robots + [landmark]) for _ in range(5)]}
    sc, _missing = TD.scan(frames, families=("tag36h11", "tag25h9", "tag16h5"))
    fam, ids, words = TD.pick_family(sc, {"overhead": 5, "side": 5})
    assert fam == "tag36h11", words
    assert {7, 12, 40} <= set(ids["overhead"]) and 3 in ids["side"]
    # robot 12 turns a quarter turn on its spot: its tag is found, the others stay still
    det = __import__("tagcore").TagDetector("tag36h11", upscale=2.0)
    before = TD.summary({d.id: [d] for d in det.detect_full(a.render(robots + [landmark]))})
    turned = [dict(r, th=r["th"] + math.radians(90)) if r["id"] == 12 else r for r in robots]
    after = TD.summary({d.id: [d] for d in det.detect_full(a.render(turned + [landmark]))})
    tid, why = TD.pair_by_turn(before, after, px_per_cm=a.px_per_cm(160, 70, 6.5))
    assert tid == 12, why


def test_tag_plane_height_measured_from_the_overlap():
    """A tag both cameras see (the split layout's middle strip): the height where their readings agree is the tag's."""
    import tag_discover as TD
    a, b = _split_cams()
    cams = {"overhead": a.true_model(), "side": b.true_model()}
    det = __import__("tagcore").TagDetector("tag36h11", upscale=2.0)
    pairs = []
    for k, (x, th) in enumerate(((60, 10), (122, 100), (190, -40))):
        r = [_robot(x, 122.0 + (k - 1) * 4, th, 5, z=6.5)]
        da = [d for d in det.detect_full(a.render(r)) if d.id == 5]
        db = [d for d in det.detect_full(b.render(r)) if d.id == 5]
        if da and db:
            pairs.append(("overhead", da[0], "side", db[0]))
    assert len(pairs) >= 2
    z, gap, gap0, n = TD.estimate_height(pairs, cams)
    assert abs(z - 6.5) < 1.5 and gap < 1.0 and gap0 > gap
    assert TD.parallax_cm(100.0, 6.5, 200.0) == pytest.approx(3.36, abs=0.05)


def _fleet_site(monkeypatch, tmp_path):
    import fleet as F
    import setup_conf as SC
    s = dict(conf_dir=str(tmp_path), name="table8", robots=[], table=dict(length_cm=244.0, width_cm=244.0))
    monkeypatch.setattr(F, "site_env", lambda: s)
    monkeypatch.setattr(SC, "overhead_calib", lambda relative=False: (str(tmp_path / "o.json"), None))
    monkeypatch.setattr(SC, "side_calib", lambda: (str(tmp_path / "s.json"), None))
    monkeypatch.setattr(F, "robot_args", lambda s, names=None: [])
    return F, s


def test_freeroam_uses_the_tag_bridge_when_tags_were_paired(monkeypatch, tmp_path):
    import sites as SI
    import tag_discover as TD
    F, s = _fleet_site(monkeypatch, tmp_path)
    monkeypatch.setattr(SI, "robot_names", lambda s: ["AL-1", "AL-2", "AL-3"])
    monkeypatch.setattr(SI, "robot_args_for", lambda r, s: "")
    TD.save_found(str(tmp_path), dict(family="tag36h11", ids={"AL-1": 3, "AL-2": 9}, landmarks=[40], height_cm=6.4))
    monkeypatch.delenv("MIRLT_TAG_TRACKING", raising=False)
    cmd, dry, robots = F.freeroam_cmd(s, ["0.2"])
    assert "--external-bridge" in cmd and cmd[cmd.index("--tracking") + 1] == "tags"
    assert cmd[cmd.index("--robots") + 1] == "AL-1,AL-2"
    bc = F.tag_bridge_cmd(s, TD.load_found(str(tmp_path)), ["AL-1", "AL-2"], str(tmp_path / "tb"))
    tj = json.load(open(bc[bc.index("--tags") + 1]))
    assert tj["family"] == "tag36h11" and tj["ids"] == {"AL-1": 3, "AL-2": 9} and tj["height_cm"] == 6.4
    assert any(a.startswith("side=127.0.0.1:8001") for a in bc)
    monkeypatch.setenv("MIRLT_TAG_TRACKING", "lights")                     # the old way: the lights
    cmd2, _d, _r = F.freeroam_cmd(s, ["0.2"])
    assert "--external-bridge" not in cmd2 and "--calib" in cmd2


def test_tag_size_needs_1280_on_table8():
    s = json.load(open(os.path.join(FLEET, "sites", "table8.json")))
    assert (s["capture"]["width"], s["capture"]["height"]) == (1280, 720)


# -- 3. the dry run on table8 with six robots ---------------------------------------------------------------------------
def test_dry_starts_fit_six_on_table8_and_never_loop():
    import random as R
    import freeroam as FR
    pts = FR.dry_starts(R.Random(1), TABLE8, 6)
    assert len(pts) == 6
    assert all(math.dist(p, q) >= 40 for i, p in enumerate(pts) for q in pts[i + 1:])
    assert all(30 <= p[0] <= 214 and 30 <= p[1] <= 214 for p in pts)
    g = FR.dry_starts(R.Random(1), HOME, 4, tries=0)          # the grid fallback alone: 62 cm of room, 40 cm apart
    assert len(g) == 4
    with pytest.raises(SystemExit) as e:
        FR.dry_starts(R.Random(1), HOME, 6)                    # six never fit home's board: a clear error, no hang
    assert "do not fit" in str(e.value)


def test_dry_run_isolates_a_site_folder(monkeypatch, tmp_path):
    import freeroam as FR
    home = tmp_path / "h"
    monkeypatch.setenv("HOME", str(home))
    monkeypatch.delenv("MIRLT_DRY_CONF_DIR", raising=False)
    real = os.path.join(str(home), ".config", "mirlt", "sites", "table8")
    rel = os.path.relpath(real, os.path.join(str(home), ".config", "mirlt"))
    assert os.path.join(FR.dry_conf_dir(), rel).startswith(os.path.join(str(home), ".config", "mirlt-dry"))
    assert FR.DRY_ISOLATE_SITES


# -- 7. small setup commands --------------------------------------------------------------------------------------------
def test_check_fails_and_explains_when_no_robot_answers(monkeypatch, tmp_path, capsys):
    F, s = _fleet_site(monkeypatch, tmp_path)
    monkeypatch.setattr(F, "heard_robots", lambda **k: {})
    assert F.main(["check"]) == 1
    out = capsys.readouterr().out
    assert "NO ROBOT ANSWERED" in out and "ufw" in out and "Windows" in out


def test_check_lists_missing_named_robots(monkeypatch, tmp_path, capsys):
    import sites as SI
    F, s = _fleet_site(monkeypatch, tmp_path)
    monkeypatch.setattr(SI, "robot_names", lambda s: ["Left", "Right"])
    monkeypatch.setattr(F, "heard_robots", lambda **k: {"Left": ("1.2.3.4", "2026-12-12e33", 90)})
    assert F.main(["check"]) == 1
    assert "NOT HEARD: Right" in capsys.readouterr().out


def test_name_refuses_when_two_robots_answer(monkeypatch, tmp_path, capsys):
    F, s = _fleet_site(monkeypatch, tmp_path)
    monkeypatch.setattr(F, "heard_robots", lambda **k: {"AL-1": ("a", "x", 1), "AL-2": ("b", "x", 1)})
    assert F.main(["name", "R1"]) == 1
    assert "REFUSED" in capsys.readouterr().out
    with pytest.raises(SystemExit):
        F.main(["name", "bad name!"])


def test_cams_side_none_saves_one_camera(monkeypatch, tmp_path, capsys):
    F, s = _fleet_site(monkeypatch, tmp_path)
    assert F.main(["cams", "overhead=2", "side=none"]) == 0
    assert F.cams_saved(s) == {"overhead": 2, "side": None}
    assert "one camera" in capsys.readouterr().out
    with pytest.raises(SystemExit) as e:
        F.main(["cams", "overhead=x"])
    assert "Not understood" in str(e.value)


def test_heard_site_uses_the_robots_heard_today(monkeypatch, tmp_path):
    F, s = _fleet_site(monkeypatch, tmp_path)
    s["robots_from"] = "heard"
    monkeypatch.setattr(F, "heard_robots", lambda **k: {"AL-1A2B": ("a", "x", 1), "AL-3C4D": ("b", "x", 1)})
    assert F.site_robots(s) == "AL-1A2B,AL-3C4D"
    assert F.site_robots(s, "AL-3C4D") == "AL-3C4D"
    with pytest.raises(SystemExit):
        F.site_robots(s, "AL-9999")


def test_pack_zips_the_newest_run(monkeypatch, tmp_path):
    import zipfile
    F, s = _fleet_site(monkeypatch, tmp_path)
    logs = tmp_path / "repo" / "logs"
    run = logs / "20261216-100000-freeroam"
    run.mkdir(parents=True)
    (run / "events.csv").write_text("t,x\n")
    monkeypatch.setattr(F, "REPO", str(tmp_path / "repo"))
    assert F.main(["pack"]) == 0
    z = [p for p in os.listdir(str(logs)) if p.startswith("pack-")]
    assert z and "logs/20261216-100000-freeroam/events.csv" in zipfile.ZipFile(str(logs / z[0])).namelist()


def test_laptop_words(monkeypatch):
    import portable as PT
    monkeypatch.setenv("MIRLT_LAPTOP", "1")
    assert "fleet.py stopall" in PT.laptop_words("to stop now: ./run-fleet-pi.sh stopall")
    monkeypatch.setenv("MIRLT_LAPTOP", "0")
    assert PT.laptop_words("on the Pi") == "on the Pi"


# -- 4. the six-robot edge check ----------------------------------------------------------------------------------------
class _FakeEdgeRobot:
    """A robot placed with its front PLACE_CM from an edge, facing it: `go` legs stop where its cues trip (the bottom
    zone BOT ahead of the axle, the line sensors 3.5 cm ahead) and EDGE records / RAW rows say the line readings."""

    def __init__(self, rl, name, bot_reach=9.0, table=600.0, drop=900.0, noise=15.0, place=20.0):
        self.rl, self.name, self.ip = rl, name, "1.1.1.1"
        self.axle = place + 4.75                  # the axle's distance to the edge
        self.bot, self.table, self.drop, self.noise = bot_reach, table, drop, noise
        self.safe = 3
        self.min_axle = self.axle

    def leg(self, kind, value, timeout=0):
        import edgecheck as EC
        start = (0.0, 0.0, 0.0, 0)
        a0 = self.axle
        if value > 0:
            stop_bot = self.axle - self.bot if self.safe & 2 else 1e9
            stop_line = self.axle - 3.5 if self.safe & 1 else 1e9
            go = min(value, max(0.0, stop_bot), max(0.0, stop_line) + 0.3)
            self.axle -= go
            for k in range(8):                       # RAW rows along the way
                a = a0 - go * (k + 1) / 8.0
                over = a - 3.5 < 0
                self.rl.add(self.name, dict(lineL=self.drop if over else self.table + self.noise * ((-1) ** k),
                                            lineC=self.table, lineR=self.table, dbot_cm=20.0 if a - self.bot < 0 else 6.0))
            if go < value:
                cue = "bottom" if go == max(0.0, stop_bot) else "line"
                self.rl.edge(self.name, dict(event="trip", info=cue, lineL=self.drop if cue == "line" else self.table,
                                             baseL=self.table, baseC=self.table, baseR=self.table,
                                             dbot_cm=20.0 if cue == "bottom" else 6.0))
        else:
            self.axle -= value
        self.min_axle = min(self.min_axle, self.axle)
        return dict(result="done", info="", start=start, end=(a0 - self.axle, 0.0, 0.0, 1))


class _FakeRL:
    def __init__(self):
        self.r, self.e = {}, {}
        rl = self

        class L:
            def send(self_, ip, c):
                if c.startswith("set safe_edge"):
                    for rb in rl.robots:
                        rb.safe = int(c.split()[-1])
        self.link = L()
        self.robots = []

    def add(self, n, row):
        self.r.setdefault(n, []).append((time.time(), row))

    def edge(self, n, row):
        self.e.setdefault(n, []).append((time.time(), row))

    def rows(self, n, t0, t1):
        return [r for t, r in self.r.get(n, []) if t0 - 0.01 <= t <= t1 + 0.01]

    def edges(self, n, since):
        return [(t, r) for t, r in self.e.get(n, []) if t >= since - 0.01]


import time   # noqa: E402


def test_edgecheck_plan_spreads_six_robots_over_four_sides():
    import collections
    import edgecheck as EC
    sp = EC.plan(["A", "B", "C", "D", "E", "F"], TABLE8)
    assert len(sp) == 8 and set(collections.Counter(s["side"] for s in sp).values()) == {2}
    c = collections.Counter(s["robot"] for s in sp)
    assert set(c) == set("ABCDEF") and max(c.values()) == 2
    assert {s["side"] for s in sp if s["round"] == 1} == {"x_min", "x_max", "y_min", "y_max"}


def test_edgecheck_crawl_learns_the_threshold_and_never_passes_the_edge(monkeypatch):
    import edgecheck as EC
    monkeypatch.setattr(EC.time, "sleep", lambda s: None)
    rl = _FakeRL()
    rb = _FakeEdgeRobot(rl, "AL-1")
    rl.robots = [rb]
    spot = dict(id="S1", side="x_max", along=73.2, x=219.3, y=73.2, heading=0.0, robot="AL-1", round=1)
    r = EC.crawl_one(rl, rb, spot, log=lambda s: None)
    assert r["cue1"] == "bottom" and r["leg1"]["travel_cm"] == pytest.approx(24.75 - 9.0, abs=0.01)
    assert rb.min_axle >= 2.0                                   # the axle stayed on the table (2.5 cm inside)
    res = EC.analyse([r], TABLE8)
    lt = res["robots"]["AL-1"]["line"]
    assert lt["ok"] and lt["dir"] == 1 and 15 < lt["thr"] < 300
    assert res["feels"][0]["tape_off_cm"] == pytest.approx(0.0, abs=0.01)


def test_edgecheck_refuses_a_threshold_when_table_and_drop_look_alike():
    import edgecheck as EC
    lt = EC.learn_threshold([30.0, -40.0, 35.0] * 4, [60.0, 70.0])
    assert not lt["ok"] and "CANNOT" in lt["words"]
    assert not EC.learn_threshold([5.0] * 3, [300.0])["ok"]          # too few table readings: kept


def test_edgecheck_moves_a_side_in_capped_and_logs_the_suspect_one():
    import edgecheck as EC
    feels = [dict(side="x_max", off_cm=4.0), dict(side="x_max", off_cm=5.0), dict(side="y_min", off_cm=1.0),
             dict(side="y_max", off_cm=14.0), dict(side="y_max", off_cm=15.0)]
    mv = EC.side_moves(feels)
    assert mv["x_max"]["move_cm"] == pytest.approx(4.5) and mv["y_min"]["move_cm"] == 0.0
    assert mv["y_max"]["move_cm"] == 0.0 and "NOT applied" in mv["y_max"]["words"]
    assert EC.moved_board(TABLE8, mv) == [0.0, 0.0, 239.5, 244.0]


def test_edgecheck_results_used_by_free_roam_behind_switches(monkeypatch, tmp_path):
    import edgecheck as EC
    res = dict(robots={"AL-1": dict(line=dict(ok=True, thr=210.0, dir=1)), "AL-2": dict(line=dict(ok=False))},
               board=list(TABLE8), board_moved=[0.0, 0.0, 239.5, 244.0])
    EC.save(str(tmp_path), res)
    monkeypatch.delenv("MIRLT_EDGE_LEARNED", raising=False)
    assert EC.robot_cmds(str(tmp_path), "AL-1") == ["set edge_thr 210", "set edge_dir 1"]
    assert EC.robot_cmds(str(tmp_path), "AL-2") == []
    assert EC.board_from_check(str(tmp_path), TABLE8) == (0.0, 0.0, 239.5, 244.0)
    assert EC.board_from_check(str(tmp_path), HOME) is None             # another board size: not used
    monkeypatch.setenv("MIRLT_EDGE_LEARNED", "0")
    monkeypatch.setenv("MIRLT_EDGE_CHECK_BOARD", "0")
    assert EC.robot_cmds(str(tmp_path), "AL-1") == [] and EC.board_from_check(str(tmp_path), TABLE8) is None


# -- 5. camera coverage -------------------------------------------------------------------------------------------------
def test_coverage_of_the_split_layout_and_a_gap_warned(tmp_path):
    import camera_coverage as CC
    a, b = _split_cams(res=(1280, 720), H=200.0, hfov=70.0)
    rep = CC.report({"overhead": a.true_model(), "side": b.true_model()}, TABLE8)
    assert rep["union"] > 95.0 and rep["per_camera"]["overhead"] < 70
    png = CC.coverage_png(rep, TABLE8, str(tmp_path / "cov.png"))
    assert os.path.getsize(png) > 1000
    low_a, low_b = _split_cams(res=(1280, 720), H=120.0, hfov=70.0)       # cameras too low: gaps
    rep2 = CC.report({"overhead": low_a.true_model(), "side": low_b.true_model()}, TABLE8)
    assert rep2["union"] < 99.0 and any("SEEN BY NO CAMERA" in w for w in rep2["words"])


def test_workspace_takes_out_ground_no_camera_sees():
    import camera_coverage as CC
    low_a, low_b = _split_cams(res=(1280, 720), H=120.0, hfov=70.0)
    ws = PW.ProvenWorkspace(TABLE8)
    ws.see()
    before = int(ws.proven_mask().sum())
    k = ws.unsee_where(CC.seen_fn({"overhead": low_a.true_model(), "side": low_b.true_model()}))
    assert k > 0 and int(ws.proven_mask().sum()) == before - k
    assert ws.edge_dist(5.0, 5.0) <= 0.0                                 # a far corner no camera sees: not ground
    assert SG.DEFAULT["MIRLT_CAMERA_COVERAGE"] == "1"


# -- 6. false stuck halts and needless out-and-backs --------------------------------------------------------------------
def _moving(c, r, t1=10.0, v=6.0):
    """r drove straight along +x at v cm/s for 3 s up to t1; its own history and the camera's agree."""
    r.own_hist = [(t1 - 3.0 + 0.05 * k, 30.0 + v * 0.05 * k, 60.0, 0.0) for k in range(61)]
    r.own = (t1, r.own_hist[-1][1], 60.0, 0.0, "curve")


def test_wheel_stall_not_called_when_the_camera_saw_it_move(monkeypatch):
    """The 14 Dec pattern: sightings in ARRIVAL order (two cameras, different lags): two late side sightings from the
    window's start appended after the newest, so the old medians read 'no camera travel'."""
    c, _ = ctl(("Right",), HOME, ws=False)
    r = c.R["Right"]
    _moving(c, r)
    cam_t = [7.1, 7.3, 7.5, 8.0, 8.5, 9.0, 9.5, 7.2, 7.4, 9.8]          # two early ones arrived late
    hist = [(t, 30.0 + 6.0 * (t - 7.0), 60.0) for t in cam_t]
    monkeypatch.setattr(FC, "STALL_SORTED", False)
    assert c.wheel_stall(r, hist)                                         # the bug, kept behind the switch
    monkeypatch.setattr(FC, "STALL_SORTED", True)
    assert not c.wheel_stall(r, hist)
    stand = [(t, 31.0 + 0.1 * (k % 2), 60.0) for k, t in enumerate(sorted(cam_t))]
    assert c.wheel_stall(r, stand)                                        # a real stall is still called


def test_settle_by_agreement_corrects_without_a_test_move(monkeypatch):
    c, sent = ctl(("Right",), HOME, ws=False)
    r = c.R["Right"]
    c.t = 20.0
    r.own = (20.0, 25.0, 40.0, 90.0, "idle")
    r.own_hist = [(19.0 + 0.1 * k, 25.0, 40.0, 90.0) for k in range(11)]
    r.cam = (19.9, 27.3, 34.8, None)
    r.idh = [(19.3 + 0.2 * k, 27.3, 34.8 + 0.1 * k, None) for k in range(4)]
    monkeypatch.setattr(c, "id_check", lambda *a, **k: (True, ""))
    assert c.settle_by_agreement(r, (27.3, 35.0))
    assert c.counts.get("settles_by_agreement") == 1
    assert any("fpose" in t for _n, t in sent)


def test_settle_by_agreement_refused_when_another_robot_is_near(monkeypatch):
    c, _ = ctl(("Right", "Left"), HOME, ws=False)
    r, o = c.R["Right"], c.R["Left"]
    c.t = 20.0
    r.own = (20.0, 25.0, 40.0, 90.0, "idle")
    r.own_hist = [(19.0 + 0.1 * k, 25.0, 40.0, 90.0) for k in range(11)]
    r.idh = [(19.3 + 0.2 * k, 27.3, 34.8, None) for k in range(4)]
    o.own = (20.0, 30.0, 30.0, 0.0, "idle")                              # Left stands 6 cm from that spot
    o.cam = (19.9, 30.0, 30.0, None)
    assert not c.settle_by_agreement(r, (27.3, 34.8))
