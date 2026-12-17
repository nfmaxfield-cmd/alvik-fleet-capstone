#!/usr/bin/env python3
"""Put one robot's calibration on the Pi back to what it was at the START of a run (e31b; Nick 11 Dec 05:47: "don't
use the one saved at the end of last night", learned on Center's dead right wheel).

    python3 tools/fleet/cal_revert.py --robot Center --session logs/20261210-214834-freeroam            # look only
    python3 tools/fleet/cal_revert.py --robot Center --session logs/20261210-214834-freeroam --write    # do it

What it changes (each file backed up first as <file>.bak-<date-time>):
  steady_learn.json   the robot's running steady-error estimate (wheel, gyro, curves, track) on the run's surface is
                      rebuilt from the run's FIRST calib_learn.csv row for that robot: the state loaded at the start of
                      that run, i.e. the end of the run before it. Values and their error bars are exact; the filter's
                      correlations between parameters are not in the log, so they start at 0 (it learns them again).
  odo_trust.json      the robot's own odometry-trust record is removed: it uses the fleet's record until it has its own
                      again (the run's start record is not in the session's logs).
Nothing is sent to the robot. (MIRLT_STEADY_LEARN=log, the default since e28c, never sends steady values to a robot;
the end-of-run line "loaded on the robot at the next start" only holds with MIRLT_STEADY_LEARN=learn. The robot's own
saved calibration was therefore not changed by that run.)

The settings folder is MIRLT_CONF_DIR, else ~/.config/mirlt (as the runs use it).

Changelog
  cal-revert-2026-12-11e31b  first version.
"""
import argparse
import csv
import json
import os
import shutil
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
VERSION = "cal-revert-2026-12-11e31b"


def start_row(session, robot):
    p = os.path.join(session, "calib_learn.csv")
    with open(p, newline="") as f:
        for r in csv.DictReader(f):
            if r.get("robot") == robot:
                return r
    return None


def learner_from_row(row, prev_state=None):
    """A steady_learn.Learner state dict from one calib_learn.csv row (x and the diagonal of P from its values and sds)."""
    import steady_learn as SL

    def kf(names):
        x = {n: float(row[n]) for n in names}
        sd = {n: float(row[n + "_sd"]) for n in names}
        k = SL.KF(names, x)
        for i, n in enumerate(names):
            for j in range(len(names)):
                k.P[i, j] = (sd[n] ** 2) if i == j else 0.0
        return k
    L = SL.Learner(row["robot"], row.get("surface") or "home", prev_state)
    L.A = kf(list(SL.PARAMS))
    L.A.n, L.A.refused = int(float(row.get("n_A") or 0)), int(float(row.get("refused_A") or 0))
    L.arc = kf(["arc_k_scale", "arc_d_scale"])
    L.arc.n = int(float(row.get("n_arc") or 0))
    L.C = kf(["track_cm", "asym"])
    L.legs = int(float(row.get("legs") or 0))
    L.q_rand = float(row.get("q_rand") or L.q_rand)
    return L


def backup(p):
    if os.path.exists(p):
        b = p + ".bak-" + time.strftime("%Y%m%d-%H%M%S")
        shutil.copy2(p, b)
        return b
    return None


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot", required=True)
    ap.add_argument("--session", required=True, help="the run's folder (its calib_learn.csv)")
    ap.add_argument("--conf-dir", default=None)
    ap.add_argument("--write", action="store_true", help="change the files (without it: only say what would change)")
    a = ap.parse_args(argv)
    import steady_learn as SL
    conf = a.conf_dir or os.path.expanduser(os.environ.get("MIRLT_CONF_DIR") or "~/.config/mirlt")
    row = start_row(a.session, a.robot)
    if row is None:
        print("No calib_learn.csv row for %s in %s: nothing to revert to." % (a.robot, a.session))
        return 1
    surface = row.get("surface") or "home"
    sp = SL.path(conf)
    d = {}
    if os.path.exists(sp):
        with open(sp) as f:
            d = json.load(f)
    cur = ((d.get("surfaces") or {}).get(surface) or {}).get(a.robot)
    L = learner_from_row(row, cur)
    v_new = L.values()
    print("%s on %s, steady error at the start of %s:" % (a.robot, surface, os.path.basename(a.session.rstrip("/"))))
    print("  wheel %.4f, gyro %.4f, curves k %.4f d %.4f (legs %d)" % (
        v_new["wheel_scale"][0], v_new["gyro_scale"][0], v_new["arc_k_scale"][0], v_new["arc_d_scale"][0], L.legs))
    if cur:
        L0 = SL.Learner(a.robot, surface, cur)
        v0 = L0.values()
        print("  now on the Pi: wheel %.4f, gyro %.4f, curves k %.4f d %.4f (legs %d)" % (
            v0["wheel_scale"][0], v0["gyro_scale"][0], v0["arc_k_scale"][0], v0["arc_d_scale"][0], L0.legs))
    op = os.path.join(conf, "odo_trust.json")
    has_trust = False
    if os.path.exists(op):
        try:
            with open(op) as f:
                has_trust = a.robot in (json.load(f).get("robots") or {})
        except (OSError, ValueError):
            pass
    print("  odometry trust: %s" % ("its own record will be removed (the fleet's is used)" if has_trust else
                                    "no record of its own (nothing to change)"))
    if not a.write:
        print("Nothing changed (add --write to do it).")
        return 0
    b1 = backup(sp)
    d.setdefault("surfaces", {}).setdefault(surface, {})[a.robot] = L.to_dict()
    d["surfaces"][surface][a.robot]["reverted"] = dict(by=VERSION, from_session=os.path.basename(a.session.rstrip("/")),
                                                       t=time.time())
    os.makedirs(os.path.dirname(os.path.abspath(sp)), exist_ok=True)
    with open(sp + ".tmp", "w") as f:
        json.dump(d, f, indent=1)
    os.replace(sp + ".tmp", sp)
    print("Steady error reverted (%s; backup %s)." % (sp, b1 or "none: there was no file"))
    if has_trust:
        b2 = backup(op)
        with open(op) as f:
            od = json.load(f)
        od.get("robots", {}).pop(a.robot, None)
        with open(op + ".tmp", "w") as f:
            json.dump(od, f, indent=1)
        os.replace(op + ".tmp", op)
        print("Odometry trust: %s's own record removed (%s; backup %s)." % (a.robot, op, b2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
