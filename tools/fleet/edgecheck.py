#!/usr/bin/env python3
"""(e35) The six-robot edge check for a NEW table (Nick 15 Dec: "all 6 participate"), run from the laptop:

    python3 tools/fleet/fleet.py edgecheck            # every robot heard takes part; prompts say where to put each

Recommended once per new table, before the first free roam. It reuses feel_table.py's crawl (3 cm/s straight at an
edge, the robot's own edge guard ending it, back off straight) without its school runner, so the laptop runs it alone:

  spots      8 spots, 2 on each of the 4 sides (at 30 % and 70 % along), shared out so EVERY robot takes part: with 6
             robots, two rounds (all six at once, then two of them again); robots are placed by hand: its FRONT on the
             tape mark 20 cm (PLACE_CM) from the edge, square to it (the guide's tape step).
  surface    the new tabletop's line-sensor level and noise while standing and while crawling on it (the firmware's
             own EDGE "base" record and RAW rows), and its bottom-zone (look-ahead) readings: the plywood numbers
             (edge_thr 150, edge_bot_cm 11) are a starting guess, not a fact (Observe, then trust).
  crawl      `go` straight at the edge at CRAWL_CMS with the guard on both cues (safe_edge 3), capped so the robot's
             middle stops END_IN_CM inside the tape-measured edge even if no cue trips (feel_table's END_IN_CM).
  line drop  where the bottom zone tripped first (it looks ~9 cm ahead, the line sensors 3.5), a second, shorter creep
             at LINE_CMS with the line cue alone (the plywood threshold as a backstop) puts the line sensors about
             LINE_PAST_CM past the edge, its axle still inside: the line sensors' reading at the drop.
  learned    edge_thr = half-way between the table's largest swing from its level (crawling) and the smallest change
             at the drop, per robot, with edge_dir from the drop's sign; REFUSED (kept at 150, said loudly) when the
             drop is not at least 2x the table's swing + 20: the table and the drop cannot be told apart by the line
             sensors, the bottom-zone cue is what protects that robot. Bottom zone: the table's highest reading must
             stay BOT_MARGIN_CM under edge_bot_cm (else warned).
  edges      per spot: where the robot felt the edge (its travel + the cue's reach) against where it should be (the
             tape: PLACE_CM + half its body), and, with AprilTags found (fleet.py tags) and floor calibrations,
             against the CAMERA's board edge (its tag at the stop + the cue's reach along its heading). A side felt more
             than AGREE_CM inside the camera's line is moved in by the median of its feels, at most MAX_ADJUST_CM
             (feel_table's numbers), logged; further than that is NOT applied (the camera setup is suspect: said).
  saved      <conf_dir>/edge_check/latest.json (+ a dated copy); free roam uses the learned edge_thr / edge_dir per
             robot (MIRLT_EDGE_LEARNED) and the moved board (MIRLT_EDGE_CHECK_BOARD).

Changelog: edgecheck-2026-12-15e35 first version.
"""
import json
import math
import os
import re
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.dirname(HERE)
REPO = os.path.dirname(TOOLS)
for p in (HERE, TOOLS):
    if p not in sys.path:
        sys.path.insert(0, p)

import feel_table as FT   # noqa: E402

VERSION = "edgecheck-2026-12-15e35"
PLACE_CM = 20.0           # the robot's FRONT on a tape mark this far from the edge. CHOSEN (room for the bottom zone's
                          # ~9 cm reach plus a crawl that is measured); DOE: no, geometry
HALF_BODY = 4.75          # the 9.5 cm body's half: its middle (the axle) is this far behind its front. Not chosen
CRAWL_CMS = 3.0           # feel_table's crawl speed (the planner's probe_cms). Not chosen here
LINE_CMS = 2.0            # CHOSEN: the line creep's speed (slower: it goes nearer the drop). DOE: no (stop distance)
END_IN_CM = FT.END_IN_CM  # the crawl's cap leaves the middle this far inside the edge (3 cm: feel_table)
LINE_REACH_CM = FT.REACH_DEFAULT["line"]      # 3.5 cm ahead of the axle
BOT_REACH_CM = FT.REACH_DEFAULT["bottom"]     # 9 cm ahead (a starting guess, learned by feel_table's reach store)
LINE_PAST_CM = 1.0        # CHOSEN: the line sensors this far past the edge in the line creep: the axle 2.5 cm inside,
                          # the centre of mass (guessed 1.5 cm ahead of it) 1 cm inside. DOE: yes (the reading's change
                          # against how far past: 0.5 / 1 / 1.5 cm, on the real table edge)
AGREE_CM = FT.AGREE_CM    # 2 cm
MAX_ADJUST_CM = FT.MAX_ADJUST_CM   # 10 cm
SEPARATE_K = 2.0          # CHOSEN: the drop's change must be at least this many times the table's swing (+ SEPARATE_ADD)
SEPARATE_ADD = 20.0       # to learn a threshold. DOE: yes (crawls over the real edge with the learned threshold: trips
                          # at the edge and none on the table)
BOT_MARGIN_CM = FT.BOT_MARGIN_CM
TABLE_MIN_N = 10          # CHOSEN: table readings needed before a threshold is learned (the table's swing must be seen).
                          # DOE: no (more is better; 10 is a floor)
EDGE_THR_DEFAULT = FT.EDGE_THR
EDGE_BOT_DEFAULT = FT.EDGE_BOT_CM
SIDES = ("x_min", "x_max", "y_min", "y_max")


def plan(names, board, per_side=2):
    """The spots and the rounds: [{side, along, x, y, heading (deg: facing the edge), robot, round}], 4 sides x
    per_side spots, robots taken in turn so that every robot has at least one and none more than ceil(8 / n)."""
    x0, y0, x1, y1 = board
    sp = []
    for side in SIDES:
        for f in ((0.3, 0.7) if per_side == 2 else [(k + 0.5) / per_side for k in range(per_side)]):
            if side.startswith("x"):
                a = y0 + (y1 - y0) * f
                x = x0 + PLACE_CM + HALF_BODY if side == "x_min" else x1 - PLACE_CM - HALF_BODY
                sp.append(dict(side=side, along=round(a, 1), x=round(x, 1), y=round(a, 1),
                               heading=180.0 if side == "x_min" else 0.0))
            else:
                a = x0 + (x1 - x0) * f
                y = y0 + PLACE_CM + HALF_BODY if side == "y_min" else y1 - PLACE_CM - HALF_BODY
                sp.append(dict(side=side, along=round(a, 1), x=round(a, 1), y=round(y, 1),
                               heading=-90.0 if side == "y_min" else 90.0))
    # interleave the sides so a round spreads robots round the table (not all on one side)
    order = [sp[i] for k in range(per_side) for i in range(k, len(sp), per_side)]
    n = max(1, len(names))
    for k, s in enumerate(order):
        s["robot"] = names[k % n]
        s["round"] = k // n + 1
        s["id"] = "S%d" % (k + 1)
    return order


def learn_threshold(table_dev, drop_dev):
    """table_dev: [signed line change from its level while crawling on the table]; drop_dev: [signed change at the
    drop]. Returns dict(thr, dir, ok, words): half-way between the table's largest swing and the drop's smallest change
    (in the drop's direction), refused when they are not clearly apart."""
    if not drop_dev:
        return dict(ok=False, thr=None, dir=0, words="no line reading at the drop: edge_thr kept")
    if len(table_dev) < TABLE_MIN_N:
        return dict(ok=False, thr=None, dir=0, words="only %d line readings on the table (needs %d: the robot sends "
                    "RAW rows only in some modes): edge_thr kept" % (len(table_dev), TABLE_MIN_N))
    sgn = 1 if sum(drop_dev) >= 0 else -1
    drop = min(sgn * d for d in drop_dev)
    swing = max([abs(d) for d in table_dev] or [0.0])
    if drop < SEPARATE_K * swing + SEPARATE_ADD:
        return dict(ok=False, thr=None, dir=sgn, swing=round(swing, 1), drop=round(drop, 1),
                    words="the table and the drop CANNOT be told apart by the line sensors (table swings %.0f, the "
                          "drop changes %.0f, needs %.0f): edge_thr kept at %.0f; the bottom-zone cue protects this "
                          "robot" % (swing, drop, SEPARATE_K * swing + SEPARATE_ADD, EDGE_THR_DEFAULT))
    thr = 0.5 * (swing + drop)
    return dict(ok=True, thr=round(thr, 1), dir=sgn, swing=round(swing, 1), drop=round(drop, 1),
                words="edge_thr %.0f (table swings %.0f, the drop changes %.0f %s)" % (
                    thr, swing, drop, "up" if sgn > 0 else "down"))


def side_moves(feels, cam=True):
    """feels: [{side, off_cm}] (felt edge minus the camera's line, + = felt further IN). Per side: the median; moved in
    by it when over AGREE_CM, capped (a larger one is NOT applied: the camera setup is suspect). {side: dict}."""
    out = {}
    for side in SIDES:
        v = sorted(f["off_cm"] for f in feels if f["side"] == side and f.get("off_cm") is not None)
        if not v:
            out[side] = dict(n=0, move_cm=0.0, verdict="not felt", words="not felt: the camera's line kept")
            continue
        med = v[len(v) // 2] if len(v) % 2 else 0.5 * (v[len(v) // 2 - 1] + v[len(v) // 2])
        if med <= AGREE_CM:
            out[side] = dict(n=len(v), median_cm=round(med, 1), move_cm=0.0, verdict="agrees" if med >= -AGREE_CM
                             else "felt further out", words="felt %.1f cm %s the line: kept" % (
                                 abs(med), "inside" if med >= 0 else "outside"))
        elif med <= MAX_ADJUST_CM or not cam:
            out[side] = dict(n=len(v), median_cm=round(med, 1), move_cm=round(min(med, MAX_ADJUST_CM), 1),
                             verdict="moved in", words="felt %.1f cm inside the line: the edge moved in %.1f cm" % (
                                 med, min(med, MAX_ADJUST_CM)))
        else:
            out[side] = dict(n=len(v), median_cm=round(med, 1), move_cm=0.0, verdict="too far: not applied",
                             words="felt %.1f cm inside the line (over %.0f cm): NOT applied; the camera setup is "
                                   "suspect: check the floor calibration" % (med, MAX_ADJUST_CM))
    return out


def moved_board(board, moves):
    x0, y0, x1, y1 = board
    m = {k: v.get("move_cm", 0.0) for k, v in moves.items()}
    return [x0 + m.get("x_min", 0.0), y0 + m.get("y_min", 0.0), x1 - m.get("x_max", 0.0), y1 - m.get("y_max", 0.0)]


def path(conf_dir):
    return os.path.join(os.path.expanduser(conf_dir), "edge_check", "latest.json")


def load(conf_dir):
    try:
        with open(path(conf_dir)) as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def save(conf_dir, res):
    p = path(conf_dir)
    os.makedirs(os.path.dirname(p), exist_ok=True)
    res = dict(res, made_by=VERSION, when=time.strftime("%Y-%m-%d %H:%M:%S"))
    for q in (p, p.replace("latest.json", time.strftime("%Y%m%d-%H%M%S") + ".json")):
        with open(q + ".tmp", "w") as f:
            json.dump(res, f, indent=1)
        os.replace(q + ".tmp", q)
    return p


def robot_cmds(conf_dir, name):
    """(MIRLT_EDGE_LEARNED) The `set` commands for this robot's learned edge threshold and direction ([] none)."""
    import safety_group as SG
    if not SG.flag("MIRLT_EDGE_LEARNED"):
        return []
    r = ((load(conf_dir) or {}).get("robots") or {}).get(name) or {}
    lt = r.get("line") or {}
    if not lt.get("ok"):
        return []
    return ["set edge_thr %g" % lt["thr"], "set edge_dir %d" % int(lt["dir"])]


def board_from_check(conf_dir, board):
    """(MIRLT_EDGE_CHECK_BOARD) The board moved in by the last edge check made on this board size (None: none)."""
    import safety_group as SG
    if not SG.flag("MIRLT_EDGE_CHECK_BOARD"):
        return None
    d = load(conf_dir) or {}
    if not d.get("board_moved") or [round(v, 1) for v in d.get("board", [])] != [round(v, 1) for v in board]:
        return None
    return tuple(float(v) for v in d["board_moved"])


# ------------------------------------------------------------------------------------------------- the live check
RAW_COLS = None


class RawLink:
    """calib_run.Link keeping each robot's RAW rows (line sensors, bottom zone, speed) and EDGE records."""

    def __init__(self, folder):
        import calib_run as CR
        import alvik_console as AC
        global RAW_COLS
        RAW_COLS = list(AC.KNOWN_HEADERS.get("RAW") or [])
        self.ecols = list(AC.KNOWN_HEADERS.get("EDGE") or [])
        self.link = CR.Link(folder)
        self.raw, self.edge = {}, {}
        self._orig = self.link._raw
        self.link._raw = self._raw
        self.lock = threading.Lock()

    def _raw(self, t, name, line):
        self._orig(t, name, line)
        row = dict(zip(RAW_COLS, line.split(",")[2:]))
        with self.lock:
            self.raw.setdefault(name, []).append((t, row))

    def edges(self, name, since):
        out = []
        with self.link.cond:
            lines = list(self.link.lines)
        for t, n, _ip, line in lines:
            if n == name and t >= since and line.startswith("D,EDGE,"):
                out.append((t, dict(zip(self.ecols, line.split(",")[2:]))))
        return out

    def rows(self, name, t0, t1):
        with self.lock:
            return [r for t, r in self.raw.get(name, []) if t0 <= t <= t1]


def _f(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def crawl_one(rl, rb, spot, log, at_stop=None):
    """One robot's crawl at one spot (it stands there by hand, facing the edge). Returns the spot's result."""
    link = rl.link
    out = dict(spot)
    for c in ("set safe_edge 3", "set e02_cms %g" % CRAWL_CMS):
        link.send(rb.ip, c)
        time.sleep(0.05)
    t0 = time.time()
    time.sleep(2.0)                                     # standing: the table's level (RAW rows, if it sends them)
    stand = rl.rows(rb.name, t0, time.time())
    cap = PLACE_CM + HALF_BODY - END_IN_CM               # the middle stops END_IN_CM inside even if nothing trips
    t1 = time.time()
    r1 = rb.leg("go", cap, timeout=cap / CRAWL_CMS + 15.0)
    t2 = time.time()
    d1 = math.dist(r1["start"][:2], r1["end"][:2]) if r1.get("start") and r1.get("end") else None
    ev = rl.edges(rb.name, t1)
    trip = [e for _t, e in ev if e.get("event") == "trip"]
    base = [e for _t, e in ev if e.get("event") == "base"]
    out.update(leg1=dict(result=r1.get("result"), info=r1.get("info"), travel_cm=None if d1 is None else round(d1, 2)),
               trip1=trip[-1] if trip else None, base=base[-1] if base else None)
    crawl_rows = rl.rows(rb.name, t1, t2)
    cue = None
    if trip:
        info = (trip[-1].get("info") or "").lower()
        cue = "bottom" if "bot" in info else "line" if "line" in info else ("bottom" if (_f(trip[-1].get("dbot_cm"))
                                                                                        or 0) > EDGE_BOT_DEFAULT
                                                                           else "line")
    out["cue1"] = cue
    # the line creep: only after a bottom-zone trip, to put the line sensors just past the edge
    drop_rows, d2 = [], None
    if cue == "bottom" and d1 is not None:
        axle_to_edge = PLACE_CM + HALF_BODY - d1         # from the tape placement
        L2 = axle_to_edge - LINE_REACH_CM + LINE_PAST_CM
        if 0.5 <= L2 <= 9.0:
            link.send(rb.ip, "set safe_edge 1")
            link.send(rb.ip, "set e02_cms %g" % LINE_CMS)
            time.sleep(0.2)
            t3 = time.time()
            r2 = rb.leg("go", L2, timeout=L2 / LINE_CMS + 10.0)
            time.sleep(0.6)
            t4 = time.time()
            d2 = math.dist(r2["start"][:2], r2["end"][:2]) if r2.get("start") and r2.get("end") else None
            drop_rows = rl.rows(rb.name, t4 - 1.2, t4)
            ev2 = [e for _t, e in rl.edges(rb.name, t3) if e.get("event") == "trip"]
            out.update(leg2=dict(planned_cm=round(L2, 2), result=r2.get("result"),
                                 travel_cm=None if d2 is None else round(d2, 2)), trip2=ev2[-1] if ev2 else None)
        else:
            out["leg2"] = dict(skipped="the creep would be %.1f cm (outside 0.5-9): the placement looks off" % L2)
    if at_stop is not None and cue is not None:
        try:
            p_ = at_stop(rb.name, spot)          # the camera's place of its tag where the crawl stopped (tags only)
            if p_ is not None:
                # the creep moved it on: the felt edge is from where the FIRST cue tripped
                out["tag_stop"] = [p_[0] - (d2 or 0.0) * math.cos(math.radians(p_[2])),
                                   p_[1] - (d2 or 0.0) * math.sin(math.radians(p_[2])), p_[2]]
        except Exception as e:  # noqa: BLE001
            log("  (%s: no tag position at the stop: %s)" % (rb.name, e))
    # back off straight the way it came (blind backing, at the crawl speed), the guard back on both cues
    link.send(rb.ip, "set e02_cms %g" % CRAWL_CMS)
    link.send(rb.ip, "set safe_edge 3")
    back = (d1 or 0.0) + (d2 or 0.0)
    if back > 0.5:
        rb.leg("go", -min(back, 30.0), timeout=back / CRAWL_CMS + 15.0)
    link.send(rb.ip, "set e02_cms 10")
    out["rows"] = dict(stand=len(stand), crawl=len(crawl_rows), drop=len(drop_rows))
    out["_stand"], out["_crawl"], out["_drop"] = stand, crawl_rows, drop_rows
    return out


def line_devs(rows, base, per_row=False):
    """Signed changes of the line sensors from their levels (the firmware's learned base, else the rows' median).
    per_row: one value per row, the sensor that moved most (the firmware trips on ANY one sensor): the drop's reading;
    otherwise every sensor's change (the table's swing)."""
    lv = {}
    for c, b in (("lineL", "baseL"), ("lineC", "baseC"), ("lineR", "baseR")):
        vals = sorted(_f(r.get(c)) for r in rows if _f(r.get(c)) is not None)
        lvl = _f((base or {}).get(b)) if base else None
        if lvl is None and vals:
            lvl = vals[len(vals) // 2]
        if lvl is not None:
            lv[c] = lvl
    devs = []
    for r in rows:
        d = [_f(r.get(c)) - l for c, l in lv.items() if _f(r.get(c)) is not None]
        if not d:
            continue
        if per_row:
            devs.append(max(d, key=abs))
        else:
            devs += d
    return devs


def analyse(results, board, tag_ends=None):
    """Per robot: the line threshold learned, the bottom zone's margin on the table; per spot: the felt edge against
    the tape (and the camera's line from tag_ends {spot id: (x, y, heading)} when the tags read)."""
    robots, feels = {}, []
    for r in results:
        n = r["robot"]
        R = robots.setdefault(n, dict(table=[], drop=[], bot_table=[], spots=[]))
        R["table"] += line_devs(r.get("_crawl", [])[:-3] + r.get("_stand", []), r.get("base") or r.get("trip1"))
        base = r.get("base") or r.get("trip2") or r.get("trip1")
        # at the drop: the creep's final reading (it stands there) and the line cue's own trip record when it tripped
        at = ([r["_drop"][-1]] if r.get("_drop") else []) + ([r["trip2"]] if r.get("trip2") else [])
        if at:
            R["drop"] += line_devs(at, base, per_row=True)
        R["bot_table"] += [_f(q.get("dbot_cm")) for q in r.get("_stand", []) + r.get("_crawl", [])[:-3]
                           if _f(q.get("dbot_cm")) is not None]
        d1 = (r.get("leg1") or {}).get("travel_cm")
        cue = r.get("cue1")
        R["spots"].append(r["id"])
        if d1 is None or cue is None:
            feels.append(dict(id=r["id"], side=r["side"], robot=n, felt=False, off_cm=None,
                              words="%s at %s: no edge felt in %.0f cm (the camera's line kept there)" % (
                                  n, r["id"], PLACE_CM + HALF_BODY - END_IN_CM)))
            continue
        reach = BOT_REACH_CM if cue == "bottom" else LINE_REACH_CM
        felt_from_start = d1 + reach                          # the axle's start to the felt edge
        tape_off = (PLACE_CM + HALF_BODY) - felt_from_start   # + = felt further IN than the tape says
        f = dict(id=r["id"], side=r["side"], robot=n, felt=True, cue=cue, tape_off_cm=round(tape_off, 1), off_cm=None)
        if tag_ends and r["id"] in tag_ends:
            x, y, h = tag_ends[r["id"]]
            ex, ey = x + reach * math.cos(math.radians(h)), y + reach * math.sin(math.radians(h))
            line = {"x_min": ex - board[0], "x_max": board[2] - ex, "y_min": ey - board[1], "y_max": board[3] - ey}
            f["off_cm"] = round(line[r["side"]], 1)          # + = the felt edge is INSIDE the camera's line
            f["cam_point"] = [round(ex, 1), round(ey, 1)]
        feels.append(f)
    out_r = {}
    for n, R in robots.items():
        lt = learn_threshold(R["table"], R["drop"])
        bt = max(R["bot_table"]) if R["bot_table"] else None
        bot_ok = bt is None or EDGE_BOT_DEFAULT - bt >= BOT_MARGIN_CM
        out_r[n] = dict(line=lt, bottom_table_max_cm=bt, bottom_ok=bot_ok, spots=R["spots"],
                        words="%s: %s; look-ahead on the table up to %s cm (edge limit %.0f: %s)" % (
                            n, lt["words"], "?" if bt is None else "%.1f" % bt, EDGE_BOT_DEFAULT,
                            "ok" if bot_ok else "TOO CLOSE: the look-ahead may trip on the table"))
    cam = any(f.get("off_cm") is not None for f in feels)
    moves = side_moves(feels, cam=cam) if cam else {s: dict(n=0, move_cm=0.0, verdict="no camera comparison",
                                                            words="no AprilTag reads: compared with the tape only")
                                                    for s in SIDES}
    return dict(robots=out_r, feels=feels, sides=moves, board=list(board),
                board_moved=moved_board(board, moves) if cam else None, camera_compared=cam)


def words(res):
    out = ["EDGE CHECK (%d spots, %d robots):" % (len(res["feels"]), len(res["robots"]))]
    for n, r in sorted(res["robots"].items()):
        out.append("  " + r["words"])
    for f in res["feels"]:
        out.append("  %s %s (%s): %s" % (f["id"], f["robot"], f["side"], f.get("words") or (
            "felt by the %s cue, %+.1f cm against the tape%s" % (
                f["cue"], f["tape_off_cm"], "" if f.get("off_cm") is None else ", %+.1f cm against the camera's line"
                % f["off_cm"]))))
    for s, v in res["sides"].items():
        out.append("  side %s: %s" % (s, v["words"]))
    if res.get("board_moved"):
        out.append("  board used from now on: %s (typed %s)" % (res["board_moved"], res["board"]))
    bad = [n for n, r in res["robots"].items() if not r["line"]["ok"] or not r["bottom_ok"]]
    if bad:
        out.append("!! CHECK THESE ROBOTS' EDGE SENSORS ON THIS TABLE: %s (see above)" % ", ".join(sorted(bad)))
    return out


def run(names_ips, board, conf_dir, folder, log=print, ask=input, at_stop=None):
    """The live check: placement prompts, the crawls (each round in parallel), the analysis, saved."""
    import calib_run as CR
    rl = RawLink(folder)
    try:
        robots = {n: CR.Robot(rl.link, n, ip) for n, ip in names_ips.items()}
        for n, rb in robots.items():
            for c in CR.EDGE_GUARD:
                rl.link.send(rb.ip, c)
            okc, why = CR.compass_check(rl.link, rb, log=log)
            if not okc:
                log("  %s: no compass check (%s): it sits this out" % (n, why))
        sp = plan([n for n in robots], board)
        results = []
        tag_ends = {}
        for rnd in sorted(set(s["round"] for s in sp)):
            todo = [s for s in sp if s["round"] == rnd]
            log("")
            log("ROUND %d: put each robot with its FRONT on the tape mark %.0f cm from the edge, square to it, facing "
                "the edge:" % (rnd, PLACE_CM))
            for s in todo:
                log("  %-10s -> spot %s: %s, %.0f cm along" % (s["robot"], s["id"], FT.SIDE_WORDS.get(s["side"],
                                                                                                    s["side"]),
                                                            s["along"]))
            ask("Press Enter when they are all placed (nothing moves before) ... ")
            res, th = [], []
            for s in todo:
                t = threading.Thread(target=lambda s_=s: res.append(crawl_one(rl, robots[s_["robot"]], s_, log,
                                                                              at_stop)))
                t.start()
                th.append(t)
                time.sleep(0.3)
            for t in th:
                t.join()
            for r in res:
                if r.get("tag_stop"):
                    tag_ends[r["id"]] = tuple(r["tag_stop"])
            results += res
        out = analyse(results, board, tag_ends)
        with open(os.path.join(folder, "edgecheck_rows.json"), "w") as f:
            json.dump([{k: v for k, v in r.items() if not k.startswith("_")} for r in results], f, indent=1,
                      default=str)
        p = save(conf_dir, out)
        for ln in words(out):
            log(ln)
        log("Saved: %s (free roam uses it from now on)" % p)
        return out
    finally:
        rl.link.close()
