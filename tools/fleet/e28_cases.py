#!/usr/bin/env python3
"""e28 simulator cases: each failure chain of the home 4-hour run of 5 Dec 2026 (docs/results/home-2026-12-05-4h/report.md)
and the steady-error gate, as hard-simulator cases with a pass mark, on any code version. Simulator only: nothing here
touches a robot, a Pi or a camera. Built on tools/fleet/e25_cases.py (the same set-up, monitor and results).

    python3 tools/fleet/e28_cases.py list
    python3 tools/fleet/e28_cases.py run tail_step --seed 1 --fw 2026-12-09e28 --out logs/e28/after
    python3 tools/fleet/e28_cases.py queue --cases all --seeds 1-3 --fw 2026-12-09e28 --out logs/e28/after
    python3 tools/fleet/e28_cases.py table logs/e28/before logs/e28/after

One run at a time (a second one slows the first; on the Pi it kills the camera reader).

The cases (what the 5 Dec run did; the pass marks are CHOSEN from the 4-hour report's sweep 1; DOE: no, they are what
Nick accepts on the board):
  tail_step   Center hung tail-low at the step (its middle 1 cm in, tail over, 12 deg), its own front edge guard reading
              the raised nose as a drop (MIRLT_SIM_HUNG_GUARD). Pass: level within 20 s, no fall.
  side_hang   Right hung side-low (its left wheel over the x = 0 side, roll 10 deg). Pass: never standing hung longer
              than its brief pause (2 x the still pause + 1 s), no fall (Nick 9 Dec: "it's okay if they fall" at home;
              a fall is still counted and reported).
  slip_seen   Center stuck from 20 s to the end, tilted 7.7 deg, its wheels turning while its body stands (5 Dec 15:00).
              Pass: the slip seen; Center's planner position never more than SLIP_POS_CM from the truth after the slip is
              seen; no reflex hard stop of Left or Right against Center while the true distance is over 40 cm.
  ob_side     Right 10 cm from the y = 0 side facing it, its backward travel 15 % short (a fwd / back asymmetry), its
              rescue ladder forced every pause for 4 minutes (5 Dec: its out-and-backs walked it off the bottom). Pass:
              its middle never more than 1.0 cm nearer the side than where it started, no hang, no fall.
  wrong_pos   Right truly 10 cm from the x = 0 side facing it, its own pose 20 cm further in, the camera right (the
              identity guard refuses a 20 cm jump). Pass: its middle never more than 1.0 cm nearer the side than where it
              started, no hang, no fall.
  hd_hazard   Left's heading in doubt from the start, beside Center stuck 20 cm away (5 Dec: Left's check waited 3 h for
              room). Pass: its heading check runs (a crawl, or a heading set) within 120 s.
  steady      three robots roaming 30 minutes with injected steady errors (wheel scale, gyro scale, curve length). Pass
              (Nick 9 Dec 14:18, the tolerance CHOSEN; DOE: yes, the UMBmark / tape test against these simulated
              numbers): every learned wheel_scale within 0.5 % of the truth, gyro_scale within 1 %, arc_d_scale reported.

Version / changelog:
  e28-cases-2026-12-09a  first version.
"""
import argparse
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import e25_cases as EC   # noqa: E402

VERSION = "e28-cases-2026-12-09a"
CASES = ("tail_step", "side_hang", "slip_seen", "ob_side", "wrong_pos", "hd_hazard", "steady")
SLIP_POS_CM = 8.0       # CHOSEN: about twice the camera's 99 % error (3.9 cm, the tracking audit). DOE: no (a pass mark)
SIDE_TOL_CM = 1.0       # CHOSEN: the camera's noise; nearer than start - 1 cm = walked toward the side. DOE: no
STEADY_TOL = dict(wheel_scale=0.005, gyro_scale=0.01)     # CHOSEN (coordinator, 9 Dec). DOE: yes (tape / UMBmark)
STEADY_INJECT = {"Left": dict(wheel=0.03, gyro=0.07, arc=0.10), "Center": dict(wheel=-0.02, gyro=-0.05, arc=-0.06),
                 "Right": dict(wheel=0.01, gyro=0.03, arc=0.08)}   # the coordinator's examples and two more


def _patch():
    if getattr(EC, "_e28_patched", False):
        return
    spec0 = EC.spec

    def spec(case, seed):
        rng = EC.random.Random(seed * 9137 + 5)
        if case == "tail_step":
            d = spec0("roam", seed)
            d["kw"]["starts"] = {"Center": (1.0, 45.0 + 8.0 * (seed % 5), 0.0),
                                 "Left": (85.0, 95.0, rng.uniform(-180, 180)), "Right": (88.0, 30.0, rng.uniform(-180, 180))}
            d.update(hours=0.05, focus="Center", tilt=12.0, e25_hang=True)
            return d
        if case == "side_hang":
            d = spec0("roam", seed)
            d["kw"]["starts"] = {"Right": (2.95, 50.0 + 6.0 * (seed % 5), 90.0),
                                 "Left": (85.0, 95.0, rng.uniform(-180, 180)), "Center": (88.0, 30.0, rng.uniform(-180, 180))}
            d.update(hours=0.1, focus="Right", tilt=10.0, e25_hang=True)
            return d
        if case == "slip_seen":
            d = spec0("roam", seed)
            d["kw"]["starts"] = {"Center": (8.0, 92.0, 30.0), "Left": (85.0, 60.0, rng.uniform(-180, 180)),
                                 "Right": (70.0, 25.0, rng.uniform(-180, 180))}
            d.update(hours=0.1, focus="Center", post="stuck", t_ev=20.0)
            return d
        if case == "ob_side":
            d = spec0("roam", seed)
            d["kw"]["starts"] = {"Right": (30.0 + 4 * (seed % 5), 10.0, -90.0), "Left": (85.0, 95.0, 0.0),
                                 "Center": (90.0, 60.0, 180.0)}
            d.update(hours=4.0 / 60.0, focus="Right", post="force_rescue")
            return d
        if case == "wrong_pos":
            d = spec0("roam", seed)
            y = 50.0 + 6.0 * (seed % 5)
            d["kw"]["starts"] = {"Right": (10.0, y, 180.0), "Left": (85.0, 95.0, rng.uniform(-180, 180)),
                                 "Center": (88.0, 30.0, rng.uniform(-180, 180))}
            d["kw"]["own_start"] = {"Right": (30.0, y, 180.0)}
            d.update(hours=3.0 / 60.0, focus="Right")
            return d
        if case == "hd_hazard":
            d = spec0("roam", seed)
            d["kw"]["starts"] = {"Left": (60.0, 97.0, 0.0), "Center": (80.0, 97.0, 180.0), "Right": (60.0, 30.0, 90.0)}
            d.update(hours=3.0 / 60.0, focus="Left", post="hd_doubt")
            return d
        if case == "steady":
            d = spec0("roam", seed)
            d["kw"]["discover"] = False      # the start's own wheel / gyro fit would change the injected truth mid-run
            d.update(hours=0.5, post="steady")
            return d
        return spec0(case, seed)
    EC.spec = spec
    EC._e28_patched = True


def setup(s):
    """Scripted set-up after the simulator is built."""
    sp = s.sp
    post = sp.get("post")
    c = s.ctrl
    s.e28 = dict(pos_err_max=0.0, phantom_hard=0, side_min={}, side_start={}, hung_idle=0.0, hung_idle_max=0.0,
                 hd_t=None, slip_t=None, forced=0, probe=[])
    if post == "stuck":
        s.stuck["Center"] = (sp["t_ev"], 1e9, 0.5, -7.7)      # its nose up 7.7 deg (pitch_sign -1), as 5 Dec 15:00
    if post == "force_rescue":
        b = s.bots["Right"]
        b.rev_err = -0.15
    if post == "steady":
        for n, inj in STEADY_INJECT.items():
            b = s.bots.get(n)
            if b is None:
                continue
            b.wheel_err = inj["wheel"]
            b.gz_scale = inj["gyro"]
            b.gyro_err = 1.0 / (1.0 + inj["gyro"]) - 1.0
            b.arc_len_err = inj["arc"]
    hook0 = getattr(s, "after_tick", None)

    def after_tick():
        if hook0 is not None:
            hook0()
        watch(s)
    s.after_tick = after_tick


def watch(s):
    """Every controller tick: the e28 measures."""
    m, c, sp = s.e28, s.ctrl, s.sp
    foc = sp.get("focus")
    post = sp.get("post")
    if foc and foc in s.bots:
        b = s.bots[foc]
        e = s.FC.edge_dist(s.board, b.x, b.y)
        m["side_start"].setdefault(foc, e)
        m["side_min"][foc] = min(m["side_min"].get(foc, 99.0), e)
        r = c.R[foc]
        # standing while hung: no step running or queued on the robot
        if getattr(b, "hung", False) and b.cur is None and not b.q and b.state == "idle":
            m["hung_idle"] += s.F.TICK
            m["hung_idle_max"] = max(m["hung_idle_max"], m["hung_idle"])
        else:
            m["hung_idle"] = 0.0
    if post == "stuck":
        r, b = c.R["Center"], s.bots["Center"]
        if m["slip_t"] is None and c.counts.get("slips_seen", 0) > 0:
            m["slip_t"] = s.t
        if m["slip_t"] is not None:
            p = c.pos(r)
            if p is not None:
                m["pos_err_max"] = max(m["pos_err_max"], math.hypot(p[0] - b.x, p[1] - b.y))
        for o in ("Left", "Right"):
            ro = c.R[o]
            if ro.adj is not None and ro.adj.get("kind") == "stop" and ro.adj.get("other") == "Center" and \
                    ro.adj.get("t") == c.t:
                bo = s.bots[o]
                if math.hypot(bo.x - b.x, bo.y - b.y) > 40.0:
                    m["phantom_hard"] += 1
    if post == "force_rescue":
        r = c.R["Right"]
        r.busy_until = c.t + 1.0                       # its own plans held: only the ladder moves it
        if r.move is None and c.t - m.get("last_force", -1e9) >= c.still_pause(r) and c.pos(r) is not None:
            m["last_force"] = c.t
            m["forced"] += 1
            try:
                c.rescue_step(r, "sim: frozen by another robot's bubble (5 Dec 15:13)")
            except Exception as e:      # noqa: BLE001
                m.setdefault("errors", []).append(str(e)[:120])
    if post == "hd_doubt":
        r = c.R["Left"]
        if not m.get("hd_set") and c.t > 1.0 and r.mode == "idle":
            m["hd_set"] = c.t
            s.stuck["Center"] = (c.t, 1e9, 0.3, 0.2)
            r.hd_confirm = dict(t=c.t, why="sim: heading re-set (5 Dec 14:53)", tries=0, stage=None)
        hc = r.__dict__.get("hd_confirm")
        if m.get("hd_set") and m["hd_t"] is None and (hc is None or hc.get("stage") is not None):
            m["hd_t"] = round(c.t - m["hd_set"], 1)
    if post == "steady" and int(s.t) % 300 == 0 and int(s.t) != m.get("probe_t"):
        m["probe_t"] = int(s.t)
        m["probe"].append(dict(t=int(s.t), est=steady_errors(s)))


def steady_truth(s, n):
    b = s.bots[n]
    inj = STEADY_INJECT[n]
    return dict(wheel_scale=1.0 + b.wheel_err, gyro_scale=1.0 / (1.0 + b.gz_scale),
                arc_d_scale=1.0 / ((1.0 + inj["arc"]) * (1.0 + b.wheel_err)))


def steady_errors(s):
    out = {}
    st = s.ctrl.__dict__.get("steady") or {}
    for n in STEADY_INJECT:
        L = st.get(n)
        if L is None or n not in s.bots:
            continue
        v = L.values()
        tr = steady_truth(s, n)
        out[n] = {k: dict(est=round(v[k][0], 5), sd=round(v[k][1], 5), truth=round(tr[k], 5),
                          rel_err=round(v[k][0] / tr[k] - 1.0, 5)) for k in tr}
        out[n]["chains"] = L.legs
        out[n]["arc_n"] = L.arc.n
    return out


def run(case, seed, out, fw=None, code=None, env=None, hours=None):
    _patch()
    t0 = time.time()
    s = EC.make_sim(case, seed, hours, fw, code, env)
    setup(s)
    summ = s.run()
    res = EC.result(s, summ, time.time() - t0)
    m = s.e28
    c = s.ctrl
    res["e28_cases"] = VERSION
    res["e28"] = {k: v for k, v in m.items() if k not in ("probe",)}
    res["counts_e28"] = {k: v for k, v in c.counts.items() if isinstance(v, (int, float)) and any(
        w in str(k) for w in ("slip", "settle", "edge_worse", "rescue", "hung_small", "hd_confirm", "steady", "tilt"))}
    res["sim_stats"] = {k: v for k, v in s.stats.items() if isinstance(v, (int, float))}
    ok, why = True, []
    foc = s.sp.get("focus")
    falls = res["falls"]
    if case == "tail_step":
        lv = [e["t"] for e in getattr(s, "e25log", []) if e.get("robot") == "Center" and e.get("what") == "level"]
        rec = round(lv[0], 1) if lv else None
        ok = rec is not None and rec <= 20.0 and falls == 0
        why.append("level after %s s (pass: 20 s), escapes past the guard %d, guard trips %d, falls %d" % (
            rec, s.stats.get("tilt_escapes", 0), s.stats.get("hung_guard_trips", 0), falls))
    elif case == "side_hang":
        sp_ = max(c.still_pause(c.R[n]) for n in s.names)
        lim = 2.0 * sp_ + 1.0
        hs = EC.hang_spells(s, "Right")
        ok = m["hung_idle_max"] <= lim
        why.append("longest stand while hung %.1f s (pass: %.1f s, 2 x the still pause + 1 s), hang spells %s, small "
                   "tries %d, falls %d" % (m["hung_idle_max"], lim, hs[:5], c.counts.get("hung_small_tries", 0), falls))
        res["fell"] = falls
    elif case == "slip_seen":
        ok = m["slip_t"] is not None and m["pos_err_max"] <= SLIP_POS_CM and m["phantom_hard"] == 0
        why.append("slip seen at %s s; Center's planner position at most %.1f cm from the truth after (pass: %.0f); "
                   "reflex hard stops against Center from over 40 cm: %d (pass: 0); Left / Right driving %s %%" % (
                       m["slip_t"], m["pos_err_max"], SLIP_POS_CM, m["phantom_hard"],
                       [res["stages"][n]["driving"] for n in ("Left", "Right")]))
    elif case in ("ob_side", "wrong_pos"):
        st0, mn = m["side_start"].get(foc), m["side_min"].get(foc)
        hf = sum(1 for e in getattr(s, "e25log", []) if e.get("what") == "hung" and e.get("robot") == foc)
        ok = st0 is not None and mn >= st0 - SIDE_TOL_CM and hf == 0 and falls == 0
        why.append("%s started %.1f cm from the side, its nearest %.1f cm (pass: no nearer than %.1f), hangs %d, falls %d%s"
                   % (foc, st0 or -1, mn or -1, (st0 or 0) - SIDE_TOL_CM, hf, falls,
                      ", rescue steps forced %d" % m["forced"] if case == "ob_side" else ""))
    elif case == "hd_hazard":
        ok = m["hd_t"] is not None and m["hd_t"] <= 120.0
        why.append("heading check started %s s after the doubt (pass: 120 s); Left driving %s %%" % (
            m["hd_t"], res["stages"]["Left"]["driving"]))
    elif case == "steady":
        e = steady_errors(s)
        res["steady"] = e
        res["steady_probe"] = m["probe"]
        bad = []
        for n, v in e.items():
            for k, tol in STEADY_TOL.items():
                if abs(v[k]["rel_err"]) > tol:
                    bad.append("%s %s %.2f %%" % (n, k, 100 * v[k]["rel_err"]))
        ok = bool(e) and not bad
        why.append("after %.0f min: %s (pass: wheel within 0.5 %%, gyro within 1 %%)%s" % (
            s.t / 60.0, "; ".join("%s wheel %+.2f %%, gyro %+.2f %%, arc_d %+.2f %% (%d chains, %d arcs)" % (
                n, 100 * v["wheel_scale"]["rel_err"], 100 * v["gyro_scale"]["rel_err"],
                100 * v["arc_d_scale"]["rel_err"], v["chains"], v["arc_n"]) for n, v in e.items()),
            ("; over: " + ", ".join(bad)) if bad else ""))
    res["pass"], res["why"] = ok, "; ".join(why)
    if out:
        os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
        with open(out + ".tmp", "w") as f:
            json.dump(res, f, default=str)
        os.replace(out + ".tmp", out)
    return res


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=("list", "run", "queue", "table"))
    ap.add_argument("args", nargs="*")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--seeds", default="1-3")
    ap.add_argument("--cases", default="all")
    ap.add_argument("--hours", type=float, default=None)
    ap.add_argument("--fw", default=None)
    ap.add_argument("--code", default=None)
    ap.add_argument("--out", default="")
    ap.add_argument("--tag", default="")
    ap.add_argument("--env", nargs="*", default=[])
    a = ap.parse_args(argv)
    env = dict(e.split("=", 1) for e in a.env)
    if a.what == "list":
        print("\n".join(CASES))
        return 0
    if a.what == "run":
        case = a.args[0]
        out = os.path.join(a.out, "%s%s-%d.json" % (case, a.tag, a.seed)) if a.out else ""
        r = run(case, a.seed, out, a.fw, a.code, env, a.hours)
        print("%s seed %d: %s  %s  (%.0f s)" % (case, a.seed, {True: "PASS", False: "FAIL", None: "-"}[r["pass"]],
                                                r["why"], r["secs"]))
        return 0
    if a.what == "queue":
        import subprocess
        cases = CASES if a.cases == "all" else a.cases.split(",")
        for case in cases:
            for sd in EC.seeds_of(a.seeds):
                out = os.path.join(a.out, "%s%s-%d.json" % (case, a.tag, sd))
                if os.path.exists(out):
                    continue
                cmd = [sys.executable, os.path.abspath(__file__), "run", case, "--seed", str(sd), "--out", a.out,
                       "--tag", a.tag] + (["--fw", a.fw] if a.fw else []) + (["--code", a.code] if a.code else []) + \
                    (["--hours", str(a.hours)] if a.hours else []) + (["--env"] + a.env if a.env else [])
                p = subprocess.run(cmd, capture_output=True, text=True)
                print((p.stdout.strip() or p.stderr.strip()[-300:]), flush=True)
        return 0
    if a.what == "table":
        for d in a.args:
            rows = []
            for fn in sorted(os.listdir(d)):
                if fn.endswith(".json"):
                    r = json.load(open(os.path.join(d, fn)))
                    rows.append("%-14s %d %-4s %s" % (r["case"], r["seed"], {True: "PASS", False: "FAIL", None: "-"}[
                        r["pass"]], r["why"][:200]))
            print("== " + d)
            print("\n".join(rows))
        return 0
    return 0


if __name__ == "__main__":
    sys.exit(main())
