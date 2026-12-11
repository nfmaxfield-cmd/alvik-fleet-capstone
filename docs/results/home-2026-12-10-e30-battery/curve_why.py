#!/usr/bin/env python3
# (copied unchanged from docs/results/home-2026-12-10-e30 on 2026-12-11 and run on the battery-out run 20261210-214834-freeroam, on time-window copies made by trim_run.py: phase0 0-2030 s, phase1 0-11792 s, phase2 11792-13700 s)
# (copied unchanged from docs/results/home-2026-12-10-e29 on 2026-12-10 and run on the e30 run 20261210-193619-freeroam)
# Home free roam 10 Dec 2026, e29 run (20261210-131258-freeroam): why curve searches found nothing (curve_search.csv,
# new in e29, MIRLT_CURVE_WHY), per robot and by where on the board; and how near the other robots were each time.
# This split (edges vs other robots vs keep-outs) is the input for the coordination redesign. Read only.
# usage: python3 -I curve_why.py RUN_DIR [OUT.json]
# v1 2026-12-10: first version.
#
# What the log can and cannot say: curve_ok (freeroam_core) checks a candidate in a fixed order -- the edge rule, then
# keep-outs, then every other robot's reservation -- and stops at the FIRST refusal. curve_search.csv counts that first
# refusal per candidate, and only for searches that found NOTHING (a search that succeeded after refusals is not
# logged). So "robot X 0" means no candidate in a failed search passed the edges and keep-outs and was then refused
# for a robot; robot conflicts behind an edge refusal are not visible. To bound them, every failed search is paired
# with the distance to the nearest other robot (the camera track, nearest row within 1 s), against REACH_CM: the
# farthest a menu piece plus its loop disc and the planning gap can reach (55 cm piece + 2 x 10 cm loop disc + 17.4 cm
# planning gap = 92 cm; geometry, not chosen). Another robot farther than that cannot have refused any candidate.
# Also: creeps that name another robot ("away from X"), reflex rows, and hard stops that involve two robots.
import csv, sys, os, json, bisect, collections, math, re, statistics as st
D = sys.argv[1]; OUT = sys.argv[2] if len(sys.argv) > 2 else None
rd = lambda f: list(csv.DictReader(open(os.path.join(D, f), newline="")))
BOARD = 122.0; REACH_CM = 55.0 + 2 * 10.0 + 17.4
ed = lambda x, y: min(x, y, BOARD - x, BOARD - y)
side = lambda x, y: min((x, "x=0 side"), (y, "y=0 side"), (BOARD - x, "x=122 side"), (BOARD - y, "y=122 side"))[1]
tr = collections.defaultdict(list)
for r in rd("camera_track.csv"):
    tr[r["robot"]].append((float(r["t"]), float(r["x_cm"]), float(r["y_cm"])))
for n in tr: tr[n].sort()


def at(n, t):
    L = tr[n]; i = bisect.bisect_left(L, (t,)); c = L[max(0, i - 2):i + 2]
    q = min(c, key=lambda q: abs(q[0] - t)) if c else None
    return q if q and abs(q[0] - t) <= 1.0 else None


cs = rd("curve_search.csv")
per = collections.defaultdict(collections.Counter); cand = collections.defaultdict(collections.Counter)
band = collections.defaultdict(collections.Counter); sides = collections.Counter(); near = []
cells = collections.Counter(); rows_out = []
for r in cs:
    n = r["robot"]; x, y = float(r["x"]), float(r["y"]); t = float(r["t"])
    why = dict((k.strip(), int(v)) for k, v in re.findall(r"([a-zA-Z /\-]+?) (\d+)(?:;|$)", r["why"]))
    first = "edge rule only" if set(why) == {"edge rule"} else ("edge rule + keep-outs" if set(why) == {"edge rule", "keep-outs"}
                                                                  else "+".join(sorted(why)))
    per[n][first] += 1
    for k, v in why.items(): cand[n][k] += v
    band[n][int(ed(x, y) // 5) * 5] += 1; sides[side(x, y)] += 1; cells[(int(x // 20), int(y // 20))] += 1
    others = [math.dist((x, y), q[1:]) for o in tr if o != n for q in [at(o, t)] if q]
    dmin = min(others) if others else None
    near.append(dmin)
    rows_out.append(dict(t=t, robot=n, x=x, y=y, edge_cm=ed(x, y), unc_cm=float(r["unc_cm"]), first=first,
                         nearest_other_cm=dmin, **{"n_" + k.replace(" ", "_"): v for k, v in why.items()}))
print("failed curve searches: %d (Left %d, Center %d, Right %d) over %.0f s" % (
    len(cs), sum(per["Left"].values()), sum(per["Center"].values()), sum(per["Right"].values()),
    float(cs[-1]["t"]) - float(cs[0]["t"])))
print("\nfirst refusal of the candidates, summed over the failed searches (curve_ok order: edge, keep-outs, robots):")
tot = collections.Counter()
for n in ("Left", "Center", "Right"):
    tot += cand[n]; s = sum(cand[n].values())
    print("  %-6s %s" % (n, ", ".join("%s %d (%.0f %%)" % (k, v, 100 * v / s) for k, v in cand[n].most_common())))
s = sum(tot.values())
print("  all    %s; other robots' reservations: %d" % (", ".join("%s %d (%.1f %%)" % (k, v, 100 * v / s) for k, v in tot.most_common()),
                                                   sum(v for k, v in tot.items() if k.startswith("robot"))))
print("\nsearches by what refused their candidates:", {n: dict(per[n]) for n in per})
print("\ndistance to the nearest edge where a search failed (5 cm bins, per robot):")
for n in ("Left", "Center", "Right"):
    print("  %-6s %s" % (n, sorted(band[n].items())))
print("by side:", dict(sides))
ue = sorted(float(r["unc_cm"]) for r in cs)
print("its doubt (unc_cm) at the failures: median %.1f, 90 %% %.1f cm" % (st.median(ue), ue[int(0.9 * len(ue))]))
nn = [d for d in near if d is not None]
print("\nnearest other robot (camera) at each failed search: median %.0f cm; under %.0f cm (could have refused a candidate "
      "behind the edge refusal): %d of %d (%.0f %%); under 40 cm: %d" % (
          st.median(nn), REACH_CM, sum(1 for d in nn if d < REACH_CM), len(nn), 100 * sum(1 for d in nn if d < REACH_CM) / len(nn),
          sum(1 for d in nn if d < 40)))
# creeps that name another robot
cr = collections.Counter(); crd = []
for r in rd("events.csv"):
    if r["kind"] != "creeps": continue
    m = re.search(r"away from (Left|Center|Right)", r["text"])
    if m:
        cr["away from another robot"] += 1
        p, q = at(r["robot"], float(r["t"])), at(m.group(1), float(r["t"]))
        if p and q: crd.append(math.dist(p[1:], q[1:]))
    elif "toward the middle" in r["text"]: cr["toward the middle"] += 1
    elif "back along the camera's track" in r["text"]: cr["back along the camera's track (e29)"] += 1
    else: cr["other"] += 1
print("\ncreep events (events.csv 'creeps', first of each streak):", dict(cr))
if crd: print("  creeps 'away from' a robot: that robot was median %.0f cm away (min %.0f, max %.0f)" % (st.median(crd), min(crd), max(crd)))
try:
    rf = rd("reflex.csv"); print("reflex rows:", len(rf))
except FileNotFoundError:
    print("reflex rows: 0 (no reflex.csv)")
br = rd("breaks.csv"); ev_tb = [r for r in rd("events.csv") if r["kind"] == "trophy break"]
print("hard stops (events 'trophy break'): %d, %s; naming another robot: %d" % (
    len(ev_tb), dict(collections.Counter(r["text"].split(":")[0][:40] for r in ev_tb)),
    sum(1 for r in ev_tb if re.search(r"Left|Center|Right", r["text"]))))
print("board cells (20 cm) with failed searches, x across, y up (row y=100-120 on top):")
for j in range(5, -1, -1):
    print("   " + " ".join("%4d" % cells[(i, j)] for i in range(7)))
if OUT:
    json.dump(dict(version="curve_why v1", reach_cm=REACH_CM, per_robot={n: dict(per[n]) for n in per},
                   candidates={n: dict(cand[n]) for n in cand}, edge_bins={n: dict(band[n]) for n in band},
                   sides=dict(sides), nearest_other_cm=nn, creeps=dict(cr), rows=rows_out), open(OUT, "w"), indent=1)
# NOTE on causation (v1): curve_ok refuses for the edges or keep-outs BEFORE it looks at any other robot, so a search
# whose every candidate was refused by the edges or keep-outs would have failed with no other robot on the board at all.
