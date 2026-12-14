#!/usr/bin/env python3
"""COPIED from branch e34 (/home/claude/work/e31repo, docs/results/e34/offplan_replay.py, version
e34-offplan-replay-2026-12-14a) for the 14 Dec 14:03 home run (20261214-140334-freeroam). Read-only use of e34's
freeroam_core (imported from the e34 checkout given on the command line; nothing written there).
Changelog of this copy:
  home1214-offplan-replay-2026-12-14a: (1) the e34 checkout's tools/fleet and the output file are arguments (the
  original wrote its JSON beside itself, in the e34 folder); (2) the board rectangle is the one the run really used:
  when its start discovery changed the board (discovery.json k_used != 1, board_found), that one (14 Dec: 103.3 x
  103.3 in the run's shrunk frame), else map.json's floor as before; (3) also prints the run's own pause count under
  e34's definition. The rule, the pause definition and the match windows are unchanged.

    python3 -I -B offplan_replay_1214.py RUN_DIR MINUTES E34_TOOLS_FLEET OUT.json

ORIGINAL DOCSTRING: e34: the 11 Dec 19:05 run's off-plan halts replayed through e34's steer rule (freeroam_core.steer_margin, the same
function the controller uses), logs only. Nothing here touches a robot.

    python3 docs/results/e34/offplan_replay.py RUN_DIR [MINUTES]      (default 67.6: the smooth part before the deadlock)

Pauses: every stretch of RAW rows (raw.csv) in which the robot's own speed (v_cms, in mm/s despite its name) is under
3 mm/s (the coord bench's 0.3 cm/s "moving" line) for 0.15 s or more while the robot is roaming (a stretch of 2 s or more is a stand, not a pause, and is counted apart). A pause belongs to an off-plan halt
when it starts within 0.2 s before to 1.0 s after the halt's event. For each off-plan halt ("stopped, re-planned"),
e34's rule is asked: the rest of the running piece driven from where the robot really was (its own fused pose from
follow.csv, and the camera's spot from camera_track.csv) with its logged doubt (pose.csv, queue watch rows), its drift
per cm and its stopping distance against the edge rule. It passes (the planner's own edge rule from there, or never worse and ending better for a robot already inside it): e34
steers on (no halt, no pause); else it halts. The loop side it would coast into is not logged: the better side (the
one the planner would choose), passing at both spots.
ASSUMPTIONS (flagged in the e34 report): the queued pieces were not logged (dropped pieces never reach moves.csv), so
only the running piece's rest is checked (optimistic for halts with queued pieces: counted apart); a steered robot is
assumed not to pause (the next piece is handed over from where it really is); the speed of a piece is its length over
its logged duration.
Changelog: e34-offplan-replay-2026-12-14a first version.
"""
import bisect
import csv
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[3])
import freeroam_core as FC   # noqa: E402

VERSION = "home1214-offplan-replay-2026-12-14a (from e34-offplan-replay-2026-12-14a)"
PAUSE_MIN_S, PAUSE_MAX_S = 0.15, 2.0     # the task's pause (0.15 s, e33's figure); 2 s and over is a stand. Definitions
STILL_MMS = 3.0     # the coord bench's MOVE_CMS (0.3 cm/s) in the RAW row's mm/s. Not chosen anew
MATCH_BEFORE_S, MATCH_AFTER_S = 0.2, 1.0  # a pause belongs to a halt starting in this window. Chosen; DOE: no


def load(d, f):
    return list(csv.DictReader(open(os.path.join(d, f))))


def main(d, minutes=67.6):
    ev = load(d, "events.csv")
    t0 = float(ev[0]["t"])
    t1 = t0 + minutes * 60.0
    fl = json.load(open(os.path.join(d, "map.json")))["floor"]
    rect = (fl["x_min"], fl["y_min"], fl["x_max"], fl["y_max"])
    dp = os.path.join(d, "discovery.json")
    if os.path.exists(dp):
        dj = json.load(open(dp))
        if float(dj.get("k_used", 1.0) or 1.0) != 1.0:
            rect = tuple(dj["board_found"])
    moves = [m for m in load(d, "moves.csv") if t0 <= float(m["t"]) <= t1 + 30]
    fol = [r for r in load(d, "follow.csv") if r["state"] not in ("nopose",)]
    ft = [float(r["t_recv"]) for r in fol]
    cam = load(d, "camera_track.csv")
    ct = [float(r["t"]) for r in cam]
    qw = [(float(r["t"]), float(r["unc_cm"])) for r in load(d, "pose.csv") if r["what"].startswith("queue watch")]
    # pauses from RAW rows
    pauses, stands = [], 0
    run_t, last_move, cur = None, None, None
    with open(os.path.join(d, "raw.csv")) as f:
        for r in csv.DictReader(f):
            t = float(r["t_recv"])
            if t < t0 or t > t1:
                continue
            try:
                still = abs(float(r["v_cms"])) < STILL_MMS
            except ValueError:
                continue
            ms = float(r["ms"]) / 1000.0
            if still:
                if cur is None:
                    cur = [ms, t]
            else:
                if cur is not None and last_move is not None:
                    dur = ms - cur[0]
                    if PAUSE_MIN_S <= dur < PAUSE_MAX_S:
                        pauses.append((cur[1], dur))
                    elif dur >= PAUSE_MAX_S:
                        stands += 1
                cur = None
                last_move = ms
    hours = minutes / 60.0
    halts = [e for e in ev if e["kind"] == "off plan" and t0 <= float(e["t"]) <= t1]
    stops = [e for e in halts if "stopped, re-planned" in e["text"] and "heading re-set" not in e["text"]]
    # (the same test for the "unsure near an edge" halts of a running piece: e34 steers on when it passes)
    unsure = [e for e in ev if e["kind"] == "halt" and e["text"] == "unsure near an edge" and t0 <= float(e["t"]) <= t1]
    out_rows = []
    for e in stops + unsure:
        te = float(e["t"])
        mv = [m for m in moves if float(m["t"]) - float(m["dur_s"]) <= te <= float(m["t"]) + 0.05]
        nq = int(e["text"].split(";")[1].split("queued")[0].strip()) if "queued" in e["text"] else 0
        i = bisect.bisect_right(ft, te) - 1
        j = bisect.bisect_right(ct, te) - 1
        u = [v for tq, v in qw if abs(tq - te) < 0.05]
        if not mv or i < 0:
            out_rows.append(dict(t=round(te - t0, 1), kind="unsure" if e in unsure else "off plan",
                                 verdict="no piece found", nq=nq))
            continue
        m = mv[-1]
        L, dur = float(m["length_cm"]), max(0.05, float(m["dur_s"]))
        v = L / dur
        k = float(m["curvature"] or 0.0)
        ts = float(m["t"]) - dur
        rem = max(0.0, L - v * (te - ts))
        x, y, th = float(fol[i]["x_cm"]), float(fol[i]["y_cm"]), float(fol[i]["th_deg"])
        unc = u[0] if u else float(fol[i]["pos_sd_cm"]) * 2.45
        segs = [(x, y, th, k, rem, v)] if rem > 0.2 else []
        # the loop side it would coast into is not logged: the side the planner would have chosen (the better one;
        # the same side must pass at both spots)
        best = None
        for sd in (1, -1):
            res = [FC.steer_margin(rect, (x, y), segs, unc, v, sd, "lights")]
            if j >= 0 and te - ct[j] < 1.5:
                cx, cy = float(cam[j]["x_cm"]), float(cam[j]["y_cm"])
                dx, dy = cx - x, cy - y
                segs2 = [(a + dx, b + dy, h, kk, LL, vv) for (a, b, h, kk, LL, vv) in segs]
                res.append(FC.steer_margin(rect, (cx, cy), segs2, 2.45, v, sd, "lights"))
            cand = (all(q[0] for q in res), min(q[1] for q in res))
            best = cand if best is None or cand > best else best
        ok, room = best
        pz = [p for p in pauses if te - MATCH_BEFORE_S <= p[0] <= te + MATCH_AFTER_S]
        out_rows.append(dict(t=round(te - t0, 1), kind="unsure" if e in unsure else "off plan", nq=nq, rem_cm=round(rem, 1), unc=round(unc, 1),
                             edge_cm=round(FC.edge_dist(rect, x, y), 1), room=round(room, 1),
                             verdict="steer" if ok else "halt", pause=round(pz[0][1], 2) if pz else None))
    matched = [r for r in out_rows if r.get("pause") is not None]
    removed = [r for r in matched if r["verdict"] == "steer"]
    # every pause by what came just before it (within 1 s; the first match in this order)
    cats = {}
    for tp, dur in pauses:
        near = [e for e in ev if -1.0 <= tp - float(e["t"]) <= MATCH_AFTER_S + MATCH_BEFORE_S and
                e["kind"] not in ("camera object", "camera trust")]
        txt = " | ".join("%s: %s" % (e["kind"], e["text"][:60]) for e in near)
        if tp - t0 < 120:
            c = "start (first 2 min)"
        elif "halt: off plan" in txt or ("off plan" in txt and "stopped" in txt):
            c = "off-plan halt"
        elif "unsure near an edge" in txt or "trophy break" in txt or "reverse refused" in txt:
            c = "unsure near an edge / its hold"
        elif "stall" in txt.lower() or "contact" in txt:
            c = "stall or contact"
        elif "self-rescue" in txt or "creep" in txt or "backs out" in txt or "rescue" in txt:
            c = "rescue / creep / back-out"
        elif "dropped piece" in txt:
            c = "a dropped piece started"
        elif "heading" in txt:
            c = "heading check or set"
        else:
            c = "between pieces (no event)"
        cats[c] = cats.get(c, 0) + 1
    res = dict(version=VERSION, run=os.path.basename(d.rstrip("/")), minutes=minutes,
               pauses=len(pauses), pauses_per_h=round(len(pauses) / hours, 1), stands=stands,
               pause_s_median=round(sorted(p[1] for p in pauses)[len(pauses) // 2], 2) if pauses else None,
               offplan_events=len(halts), offplan_halts=len(stops),
               offplan_halts_per_h=round(len(stops) / hours, 1), unsure_halts=len(unsure),
               unsure_steer=sum(1 for r in out_rows if r["kind"] == "unsure" and r["verdict"] == "steer"),
               pause_causes=cats,
               reaim=sum(1 for e in halts if "re-aimed" in e["text"]),
               heading_resets=sum(1 for e in halts if "heading re-set" in e["text"]),
               halts_matched_to_pause=len(matched),
               e34_steer=sum(1 for r in out_rows if r["verdict"] == "steer" and r["kind"] == "off plan"),
               e34_halt=sum(1 for r in out_rows if r["verdict"] == "halt" and r["kind"] == "off plan"),
               e34_halt_with_queued=sum(1 for r in out_rows if r["verdict"] == "halt" and r.get("nq")),
               e34_steer_with_queued=sum(1 for r in out_rows if r["verdict"] == "steer" and r.get("nq")),
               e34_halts_per_h=round(sum(1 for r in out_rows if r["verdict"] == "halt" and r["kind"] == "off plan") /
                                     hours, 1),
               pauses_removed=len(removed),
               pauses_after=len(pauses) - len(removed),
               pauses_after_per_h=round((len(pauses) - len(removed)) / hours, 1),
               offplan_pauses_per_h_before=round(len(matched) / hours, 1),
               offplan_pauses_per_h_after=round((len(matched) - len(removed)) / hours, 1),
               rows=out_rows, pause_list=[(round(p[0] - t0, 2), round(p[1], 2)) for p in pauses])
    res["rect"] = list(rect)
    json.dump(res, open(sys.argv[4], "w"), indent=1)
    print(json.dumps({k: v for k, v in res.items() if k not in ("rows", "pause_list")}, indent=1))
    return res


if __name__ == "__main__":
    main(sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 67.6)
