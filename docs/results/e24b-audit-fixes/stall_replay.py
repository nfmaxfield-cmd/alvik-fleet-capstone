#!/usr/bin/env python3
"""stall_replay.py <repo> <run folders...> [--out stall_replay.json]   (e24b, N9)
Replays the real runs' own records through run_plan.Coordinator.rejoin_stall (the e24b rule) for every stretch
between a rejoin and the old rule's "nothing moved on for N s" hold: would the new rule have held the robot at or
before that moment? Fed: every step sent / started / done (coordinator.jsonl), the plan's own time for each step
(plan_<n>.json), the robot's own pose (follow.csv), the camera's track (camera_track.csv), and when a plan was
being worked out (the replan lines' cpu_s). After the old hold the real run went another way, so each stretch is
judged only up to it. Read-only: `python3 -I stall_replay.py <repo> <folders>` from outside the data.

Changelog
  2026-12-04e24b  first version.
"""
import csv
import glob
import json
import os
import sys

VERSION = "stall-replay-2026-12-04e24b"


def load(folder):
    run = os.path.join(folder, "run")
    plans = {}
    for f in glob.glob(os.path.join(run, "plan_[0-9]*.json")):
        try:
            plans[int(os.path.basename(f)[5:-5])] = json.load(open(f))
        except Exception:  # noqa: BLE001
            pass
    ev = []
    for line in open(os.path.join(run, "coordinator.jsonl"), errors="replace"):
        try:
            d = json.loads(line)
        except ValueError:
            continue
        if d.get("event") in ("step_sent", "step_report", "robot_rejoined", "rejoin_undone", "replan", "robot_out"):
            ev.append((float(d["t"]), 0, d))
    p = os.path.join(run, "follow.csv")
    if os.path.isfile(p):
        for r in csv.DictReader(open(p, errors="replace")):
            try:
                if r["state"] != "nopose":
                    ev.append((float(r["t_recv"]), 1, ("own", r["robot"], float(r["x_cm"]), float(r["y_cm"]),
                                                       float(r["th_deg"]))))
            except (ValueError, KeyError, TypeError):
                pass
    p = os.path.join(run, "camera_track.csv")
    if os.path.isfile(p):
        for r in csv.DictReader(open(p, errors="replace")):
            try:
                th = float(r["heading_deg"]) if r.get("heading_deg") not in (None, "") else None
                ev.append((float(r["t"]), 1, ("cam", r["robot"], float(r["x_cm"]), float(r["y_cm"]), th)))
            except (ValueError, KeyError, TypeError):
                pass
    ev.sort(key=lambda e: (e[0], e[1]))
    return plans, ev


def replay(RP, folder):
    plans, ev = load(folder)
    clock = [0.0]
    RP.now = lambda: clock[0]
    c = RP.Coordinator.__new__(RP.Coordinator)
    fired = []
    c.log = lambda e, **k: fired.append((clock[0], e, k)) if e in ("rejoin_undone", "rejoin_stall_moving",
                                                                    "rejoin_settled") else None
    c.say = lambda *a, **k: None
    c.retire = lambda b, why, kind=None: None
    c.retry_later = lambda b, why: None
    c.planning, c.pending_replan, c.paused, c.rejoined, c.rejoined_t = None, None, False, None, 0.0
    c.t_run = ev[0][0] if ev else 0.0
    c.bots, c.names = {}, []
    c.plan = {"robots": {}}
    c.steps = lambda n: c.plan["robots"][n]["steps"]
    cur_plan = {}
    index = {}
    out = []
    plan_until = 0.0
    episode = None
    next_tick = 0.0

    def bot(n):
        if n not in c.bots:
            b = RP.Bot(n)
            b.out = None
            b.stat, b.pose_hist, b.cam_hist = [], [], []
            c.bots[n] = b
            c.names.append(n)
            c.plan["robots"][n] = {"steps": []}
        return c.bots[n]

    def tick(t):
        clock[0] = t
        c.planning = object() if t < plan_until else None
        if episode is not None and c.rejoined:
            RP.Coordinator.rejoin_stall(c, t)

    for t, _, d in ev:
        while episode is not None and next_tick < t:
            tick(next_tick)
            next_tick += 0.5
        clock[0] = t
        if isinstance(d, tuple):
            b = bot(d[1])
            if d[0] == "own":
                b.pose_hist.append((t, d[2], d[3], d[4], 0))
                del b.pose_hist[:-200]
            else:
                b.cam_hist.append((t, t, d[2], d[3], "both", d[4]))
                del b.cam_hist[:-60]
            continue
        e = d["event"]
        if e == "replan":
            plan_until = t          # logged when the plan is in; the planning ran for cpu_s before it
            c._stall_mark = t
        elif e == "step_sent":
            b = bot(d["robot"])
            if cur_plan.get(d["robot"]) != d.get("plan"):
                cur_plan[d["robot"]] = d.get("plan")
                b.stat, c.plan["robots"][d["robot"]]["steps"] = [], []
            try:
                stp = plans[d["plan"]]["robots"][d["robot"]]["steps"][d["i"]]
            except Exception:  # noqa: BLE001
                stp = {"type": "?", "t_start": 0.0, "t_end": 0.0}
            index[(d["robot"], d["id"])] = len(b.stat)
            b.stat.append(dict(status="sent", t_sent=t))
            c.plan["robots"][d["robot"]]["steps"].append(stp)
        elif e == "step_report":
            b = bot(d["robot"])
            k = index.get((d["robot"], d["id"]))
            if k is None or k >= len(b.stat):
                continue
            st = b.stat[k]
            if d["state"] == "started" and st["status"] == "sent":
                st.update(status="started", t_started=t)
            elif d["state"] == "done":
                st.update(status="done", t_done=t)
                st.setdefault("t_started", t)
            elif d["state"] in ("failed", "halted"):
                st["status"] = "failed"
        elif e == "robot_rejoined":
            b = bot(d["robot"])
            for st in b.stat:
                if st["status"] in ("sent", "started"):
                    st["status"] = "failed"
            c.rejoined, c.rejoined_t = d["robot"], t
            episode = dict(robot=d["robot"], t_rejoin=t, n0=len(fired))
            next_tick = t + 0.5
        elif e == "robot_out" and episode is not None and d["robot"] == episode["robot"] and \
                "nothing moved on" not in str(d.get("why")):
            episode = None          # held for another reason: the stretch ends without the rule
            c.rejoined = None
        elif e == "rejoin_undone" and episode is not None and "nothing moved on" not in str(d.get("why")):
            episode = None          # undone by another rule (no route in the new plan): not this rule's hold
            c.rejoined = None
        elif e == "rejoin_undone" and episode is not None:
            mine = fired[episode["n0"]:]
            new_fired = [f for f in mine if f[1] == "rejoin_undone"]
            b = bot(d["robot"])
            k = next((j for j, st in enumerate(b.stat) if st["status"] == "started"), None)
            stp = c.plan["robots"][d["robot"]]["steps"][k] if k is not None else None
            own = [q for q in b.pose_hist if q[0] >= t - 3.0]
            import math
            spd = (math.hypot(own[-1][1] - own[0][1], own[-1][2] - own[0][2]) / max(0.1, own[-1][0] - own[0][0])
                   if len(own) >= 2 else None)
            row = dict(run=os.path.basename(folder), robot=d["robot"], old_why=d.get("why"),
                       s_after_rejoin=round(t - episode["t_rejoin"], 1),
                       step_in_progress=None if stp is None else stp.get("type"),
                       step_planned_s=None if stp is None else round(float(stp["t_end"]) - float(stp["t_start"]), 1),
                       step_going_s=None if k is None else round(t - b.stat[k].get("t_started", t), 1),
                       own_speed_cm_s=None if spd is None else round(spd, 1),
                       new_rule_would_hold=bool(new_fired),
                       new_rule_said=[f[1] for f in mine])
            if new_fired:
                row["new_rule_hold_at_s_after_rejoin"] = round(new_fired[0][0] - episode["t_rejoin"], 1)
                row["new_rule_overdue"] = new_fired[0][2].get("overdue")
            out.append(row)
            episode = None
            c.rejoined = None
    return out


def main(argv):
    out = "stall_replay.json"
    if "--out" in argv:
        out = argv[argv.index("--out") + 1]
        argv = [a for a in argv if a not in ("--out", out)]
    repo, folders = argv[0], argv[1:]
    sys.path.insert(0, os.path.join(repo, "tools", "fleet"))
    import run_plan as RP
    rows = []
    for f in folders:
        try:
            rows += replay(RP, f)
        except FileNotFoundError:
            continue
    by_run = {}
    for r in rows:
        q = by_run.setdefault(r["run"], dict(old_holds=0, new_holds=0))
        q["old_holds"] += 1
        q["new_holds"] += int(r["new_rule_would_hold"])
    res = dict(version=VERSION, run_plan=RP.VERSION.split()[0], old_holds=len(rows),
               new_holds=sum(r["new_rule_would_hold"] for r in rows), by_run=by_run, rows=rows)
    json.dump(res, open(out, "w"), indent=1)
    print(json.dumps({k: v for k, v in res.items() if k != "rows"}, indent=1))
    for r in rows:
        print(r["run"][9:15], str(r["old_why"])[:28], "| after rejoin", r["s_after_rejoin"], "| step", r["step_in_progress"],
              r["step_planned_s"], "going", r["step_going_s"], "| own cm/s", r["own_speed_cm_s"], "| NEW holds:",
              r["new_rule_would_hold"], r.get("new_rule_overdue") or "")


if __name__ == "__main__":
    main(sys.argv[1:])
