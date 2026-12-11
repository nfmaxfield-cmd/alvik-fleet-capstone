#!/usr/bin/env python3
# Home free roam 10-11 Dec 2026, battery-out run: does a robot whose drives never finish (Center's right wheel stopped
# at 2036 s; every drive "timed out") park at the battery floor in the fast simulator? Read only (simulator).
# usage: python3 -I center_park_repro.py TOOLS_FLEET_DIR [seed]
# v1 2026-12-11: first version. Center starts at 13 % (the others 40 %), drains 40 %/h (chosen: reaches the floor in
#   minutes; DOE: no), and from 30 s on it never translates and every drive / turn / curve fails "drive timed out"
#   after 6 s. Result on main 09f022c, tools as e30 b336423 (seed 1): Center PARKS at 10 % ("no free spot ... parks where it stands"), so the
#   real run's failure needs a state this repro does not reach.
import sys, os, collections
sys.path.insert(0, os.path.abspath(sys.argv[1]))
import freeroam_fastsim as FS
seed = int(sys.argv[2]) if len(sys.argv) > 2 else 1
s = FS.Sim(seed, 0.25, new_fw=True, dead_robot=False, pi_freeze=False, dropouts=False, out_dir=None)
for n, b in s.bots.items():
    b.battery = 13.0 if n == "Center" else 40.0
orig = s.bot_step
held = {}
def bot_step(b):
    if b.name == "Center" and s.t > 30:
        x, y, th = b.x, b.y, b.th
        orig(b)
        if b.cur is not None and b.cur.get("type") in ("D", "C", "R", "T"):
            k = b.cur["id"]
            held.setdefault(k, s.t)
            b.x, b.y = x, y                       # it does not translate
            if s.t - held[k] > 6.0:
                b.report(s, k, "failed", "drive timed out")
                b.cur, b.state, b.q, b.v = None, "idle", [], 0.0
        b.battery -= 40.0 * FS.DT / 3600.0      # drains fast (it stands at the floor in minutes)
    else:
        orig(b)
s.bot_step = bot_step
c = s.ctrl
seen = collections.Counter()
orig_ev = c.event
def ev(r, kind, text=""):
    if r is not None and getattr(r, "name", "") == "Center":
        seen[kind] += 1
        if kind in ("parking", "out", "step failed") and seen[kind] <= 3:
            print("%7.1f %s %s | %s" % (c.t, r.name, kind, text[:110]))
    return orig_ev(r, kind, text)
c.event = ev
res = s.run()
C = c.R["Center"]
print("Center end: mode", C.mode, "battery", C.battery, "out_why", C.out_why, "floor", c.floor)
print("events", dict(seen.most_common(12)))
print("state", {k: C.__dict__.get(k) for k in ("lost", "lost_hold", "unsure", "held", "busy_until", "silent", "make_room",
                                               "hd_confirm", "start_ok", "probe_ret", "rescue")})
