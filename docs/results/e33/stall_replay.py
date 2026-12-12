#!/usr/bin/env python3
"""e33: the 19:05 run's RAW wheel rows replayed through the Pi's stall guard, e32's way and e33's (MIRLT_STALL_CMD).

Every RAW row of the run (raw.csv: both wheels' rpm, the step flag; the Pi's clock from clock_sync's offset) goes to
Controller.on_wheels with the piece the robot was running then (moves.csv: kind, curvature, speed, start and length; a
step moves.csv does not list, such as the run's escape pieces, as a non-pivot piece starting at its first row), as the
live run fed it (APPROXIMATE: the live controller knew each piece's exact start and curvature). The run's firmware (2026-12-11e32) sent no commanded rpm, so e33 makes no single-wheel call; the
both-wheels call stays. Writes stall_replay.json: the calls each way, with their times and pieces.
    python3 docs/results/e33/stall_replay.py RUN_DIR
Changelog: e33-stall-replay-2026-12-12a first version.
"""
import bisect, csv, json, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "tools", "fleet"))
import numpy as np            # noqa: E402
import freeroam_core as FC    # noqa: E402

VERSION = "e33-stall-replay-2026-12-12a"


def replay(run, cmd_rule):
    FC.STALL_GUARD, FC.STALL_CMD = True, cmd_rule
    c = FC.Controller(["Right"], (0.0, 0.0, 122.0, 122.0), lambda n, t: None, lambda tb, r: None, pose_source="blend")
    c.quiet_push = True
    calls = []
    c.halt = lambda r, why: None
    c.end_move = lambda r: None
    c.felt = lambda r, info: None
    c.wheel_failed = lambda *a, **k: None
    c0 = c.stall_cut

    def cut(r, kind, src, length=None, ended=False):
        calls.append(dict(t=round(c.t, 2), kind=kind, src=src, length_s=round(length or 0, 2),
                          move=str((r.move or {}).get("kind")), k=(r.move or {}).get("k")))
        r.stall_hist2 = []                       # each call judged on its own (no failed-wheel parking in the replay)
        return c0(r, kind, src, length, ended)
    c.stall_cut = cut
    off = float(np.median([float(q["offset_s"]) for q in csv.DictReader(open(os.path.join(run, "clock_sync.csv")))
                           if q["robot"] == "Right"]))
    mv = sorted((float(q["t"]), float(q["dur_s"] or 0), q["kind"], float(q["curvature"] or 0), float(q["speed"] or 0))
                for q in csv.DictReader(open(os.path.join(run, "moves.csv"))) if q["robot"] == "Right")
    mt = [q[0] for q in mv]
    r = c.R["Right"]
    r.scale = 1.0
    r.mode = "move"
    with open(os.path.join(run, "raw.csv")) as f:
        for q in csv.DictReader(f):
            try:
                t = off + float(q["ms"]) / 1000.0
                wl, wr = float(q["wl_rpm"]), float(q["wr_rpm"])
            except (ValueError, KeyError):
                continue
            i = bisect.bisect_right(mt, t) - 1
            if i >= 0 and t <= mv[i][0] + mv[i][1]:
                p = mv[i]
                if r.move is None or r.move.get("t0") != p[0]:
                    r.move = dict(kind=p[2], phase="drive", t_drive=p[0], t0=p[0], k=p[3], v=p[4], L=10.0, drive_id=1)
            elif str(q.get("step") or "0") not in ("0", ""):
                # a step runs that moves.csv does not list (the run's escape pieces are not logged there): a piece of
                # unknown curvature, judged as e32 judged a non-pivot (its planned inner wheel 10-16 rpm, the report)
                if r.move is None or r.move.get("kind") != "unlisted step %s" % q.get("step"):
                    r.move = dict(kind="unlisted step %s" % q.get("step"), phase="drive", t_drive=t, t0=t, k=0.0,
                                  v=8.0, L=10.0, drive_id=1)
            else:
                r.move = None
            c.t = t
            c.on_wheels("Right", t, wl, wr, str(q.get("step") or "0") not in ("0", ""))
    return calls


def main():
    run = sys.argv[1]
    e32 = replay(run, False)
    e33 = replay(run, True)
    real = [dict(t=float(q["t"]), kind=q["kind"], move=q["move"]) for q in
            csv.DictReader(open(os.path.join(run, "stalls.csv")))]
    matched = sum(1 for q in real if any(abs(a["t"] - q["t"]) < 2.0 for a in e32))
    one = lambda L: sum(1 for a in L if a["kind"] in ("left", "right"))
    out = dict(version=VERSION, run=os.path.basename(run.rstrip("/")), real_calls=len(real), e32_calls=len(e32),
               e32_single=one(e32), e32_matching_real=matched, e33_calls=len(e33), e33_single=one(e33), e32=e32, e33=e33,
               note="a 'both' call found by both ways at the same moment is the replay's (an unlisted step taken as a "
                    "drive), not the run's: the live run made no both-wheels call")
    print({k: v for k, v in out.items() if k not in ("e32", "e33")})
    json.dump(out, open(os.path.join(HERE, "stall_replay.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
