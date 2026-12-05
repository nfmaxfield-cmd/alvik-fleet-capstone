#!/usr/bin/env python3
# Home free roam: the numbers behind the 5 Dec e26 report's tables, for one run (optionally its first WINDOW seconds),
# so the 4 Dec night can be measured the same way as today. Read only.
# usage: python3 -I run_metrics.py REPO RUN_DIR [WINDOW_S] [EXCLUDE robot:a-b]
#   REPO: the repository (for tools/raw_units.py, the RAW speed units). EXCLUDE: run-time seconds left out of the
#   "free robot" stand measure (today: Right's deadlock against parked Center, Right:725-1190).
# Based on docs/results/home-2026-12-04-night/night_metrics.py (v1); this file is new (v1 2026-12-05) because the
# measures changed: per-robot divisors (a robot may not roam), RAW speeds, fix ages, stands, edge approach.
# v1 2026-12-05: first version.
#
# Measures (each says its file):
#   translating     motion.csv translating = 1, share of each robot's rows (the simulator's "translating")
#   speed           raw.csv v_cms in true units (raw_units.speed_cms), rows with |v| > 0.5 cm/s: median, 90 %
#                   (the planning audit's method: night 1.59 cm/s)
#   stands          motion.csv: stretches with any = 0 (no wheel turning) per robot; count over 5 s, longest
#   zeros           zeros.csv speed-zero time by reason, plus the stretch still open at the end (e26 does not write it)
#   fix age         camera_track.csv replay: per robot and batch (arrival time), the newest picture's age (e26 forwards
#                   the newest: MIRLT_FIX_FORWARD) and the oldest's (e25b forwarded the oldest); camera.csv delay
#   refusals        follow.csv, each robot's row at the window's end: fixes_used, fixes_rejected and the reasons
#   watchdog        moves.csv results "watchdog"
#   edge approach   camera_track.csv: each robot's centre against the board's sides (0-122 cm), by camera
import csv, sys, os, collections, statistics as st, math, bisect
REPO, D = sys.argv[1], sys.argv[2]
WIN = float(sys.argv[3]) if len(sys.argv) > 3 and sys.argv[3] not in ("", "0") else None
EXC = collections.defaultdict(list)
if len(sys.argv) > 4:
    for part in sys.argv[4].split(","):
        n, ab = part.split(":"); a, b = ab.split("-"); EXC[n].append((float(a), float(b)))
sys.path.insert(0, os.path.join(REPO, "tools"))
import raw_units as RU


def rd(f):
    p = os.path.join(D, f)
    return list(csv.DictReader(open(p, newline=""))) if os.path.exists(p) else []


def fl(v):
    try: return float(v)
    except (TypeError, ValueError): return None


def q(xs, p):
    xs = sorted(xs); return xs[min(len(xs) - 1, int(p * len(xs)))] if xs else float("nan")


mo = rd("motion.csv"); T0 = min(float(r["t"]) for r in mo); TE = max(float(r["t"]) for r in mo)
if WIN: TE = min(TE, T0 + WIN)
mo = [r for r in mo if float(r["t"]) <= TE]
NAMES = [n for n in ("Left", "Center", "Right") if any(r["robot"] == n for r in mo)]
SPAN = TE - T0
print("T0 %.2f span %.0f s; robots in the roam: %s" % (T0, SPAN, ", ".join(NAMES)))
inw = lambda t: T0 <= t <= TE

print("\n== translating (motion.csv) and stands (any = 0)")
for n in NAMES:
    rows = [r for r in mo if r["robot"] == n]
    tr = 100.0 * sum(r["translating"] == "1" for r in rows) / len(rows)
    an = 100.0 * sum(r["any"] == "1" for r in rows) / len(rows)
    st_, cur = [], None
    for r in rows:
        t = float(r["t"])
        if r["any"] == "0":
            if cur is None: cur = t
        elif cur is not None:
            st_.append((cur, t)); cur = None
    if cur is not None: st_.append((cur, TE))
    ex = lambda a: any(x <= a - T0 <= y for x, y in EXC[n])
    free = [b - a for a, b in st_ if not ex(a)]
    allst = [b - a for a, b in st_]
    lo = max(st_, key=lambda s: s[1] - s[0])
    print("  %s translating %.1f %%, any motion %.1f %%; stands over 5 s: %d (free of excluded %d), longest %.1f s at %.0f s"
          " (free robots' longest %.1f s)" % (n, tr, an, sum(x > 5 for x in allst), sum(x > 5 for x in free), lo[1] - lo[0],
                                             lo[0] - T0, max(free or [0])))

print("\n== speed when moving (raw.csv v_cms, true units, |v| > 0.5 cm/s)")
allv = []
with open(os.path.join(D, "raw.csv"), newline="") as f:
    v = collections.defaultdict(list)
    for r in csv.DictReader(f):
        t = fl(r["t_recv"])
        if t is None or not inw(t) or r["robot"] not in NAMES: continue
        try: x = abs(RU.speed_cms(r["v_cms"]))
        except (ValueError, TypeError): continue
        if x > 0.5: v[r["robot"]].append(x)
for n in NAMES:
    allv += v[n]
    print("  %s median %.2f, 90 %% %.2f cm/s (n %d)" % (n, st.median(v[n]), q(v[n], .9), len(v[n])))
print("  all: median %.2f, 90 %% %.2f cm/s" % (st.median(allv), q(allv, .9)))

print("\n== fix age (camera_track.csv replay: per robot and batch, at arrival; camera.csv)")
B = collections.defaultdict(lambda: collections.defaultdict(list))
for r in rd("camera_track.csv"):
    a = fl(r["arrived"]); t = fl(r["t"])
    if a is None or t is None or not inw(a): continue
    B[a][r["robot"]].append(t)
new, old = collections.defaultdict(list), collections.defaultdict(list)
for a in sorted(B):
    for n, ts in B[a].items():
        new[n].append(a - max(ts)); old[n].append(a - min(ts))
for n in sorted(new):
    print("  %s newest median %.2f / 99 %% %.2f s; oldest median %.2f / 99 %% %.2f s (batches %d)" % (
        n, st.median(new[n]), q(new[n], .99), st.median(old[n]), q(old[n], .99), len(new[n])))
cam = [r for r in rd("camera.csv") if inw(float(r["t"]))]
xs = [fl(r["delay_med_s"]) for r in cam if fl(r["delay_med_s"]) is not None]
x9 = [fl(r["delay_p90_s"]) for r in cam if fl(r["delay_p90_s"]) is not None]
if xs: print("  camera.csv picture to planner: median of rows %.2f s, 90 %% column median %.2f s, max %.2f" % (st.median(xs), st.median(x9), max(x9)))

print("\n== fixes the robots used / refused (follow.csv, each robot's row at the window's end)")
last = {}
with open(os.path.join(D, "follow.csv"), newline="") as f:
    for r in csv.DictReader(f):
        if fl(r["t_recv"]) is not None and fl(r["t_recv"]) <= TE: last[r["robot"]] = r
for n in NAMES:
    r = last.get(n)
    if not r: continue
    u, j = int(r["fixes_used"] or 0), int(r["fixes_rejected"] or 0)
    why = {k: r.get(k) for k in ("rej_old", "rej_far", "rej_hist", "rej_future", "escapes") if r.get(k) not in (None, "")}
    print("  %s used %d refused %d (%.1f %% refused) %s" % (n, u, j, 100 * j / max(1, u + j), why))

print("\n== moves and the watchdog (moves.csv)")
mv = [r for r in rd("moves.csv") if inw(float(r["t"]))]
wd = [r for r in mv if "watchdog" in r["result"]]
print("  sent %d, done %d, cut by the watchdog %d (%.1f %%) at run times %s" % (
    len(mv), sum(r["result"] == "done" for r in mv), len(wd), 100 * len(wd) / max(1, len(mv)),
    [round(float(r["t"]) - T0, 1) for r in wd][:10]))
fr = collections.Counter((r["robot"], "front stop" if "obstacle" in r["result"] else r["result"][:30]) for r in mv if r["result"] != "done")
print("  not done:", dict(fr))

print("\n== speed-zero time by reason (zeros.csv; robot-seconds; share of the roaming robots' time)")
zr = collections.Counter(); zn = collections.Counter()
for r in rd("zeros.csv"):
    if not inw(float(r["t"])): continue
    k = r["why"].split(":")[0][:48]; zr[k] += fl(r["dur_s"]) or 0; zn[k] += 1
# the stretch still open at the end: motion.csv's last translating row per robot, then zeros.csv's last row
for n in NAMES:
    rows = [r for r in mo if r["robot"] == n]
    lt = max([float(r["t"]) for r in rows if r["translating"] == "1"] or [T0])
    zl = [float(r["t"]) + (fl(r["dur_s"]) or 0) for r in rd("zeros.csv") if r["robot"] == n and inw(float(r["t"]))]
    end_logged = max(zl or [T0])
    if TE - max(lt, end_logged) > 5:
        k = "open at the end, not logged (%s)" % n
        zr[k] += TE - max(lt, end_logged); zn[k] += 1
tot = sum(zr.values()); rt = len(NAMES) * SPAN
print("  total %.0f s = %.1f %% of %d robots' time" % (tot, 100 * tot / rt, len(NAMES)))
for k, v_ in zr.most_common(14): print("  %7.0f s %5.1f %% of robot-time %5d  %s" % (v_, 100 * v_ / rt, zn[k], k))

print("\n== full stops (breaks.csv)")
br = collections.Counter(); bn = collections.Counter()
for r in rd("breaks.csv"):
    if not inw(float(r["t"])): continue
    k = (r["robot"], r["why"][:70]); br[k] += fl(r["dur_s"]) or 0; bn[k] += 1
for k, v_ in br.most_common(8): print("  %6.0f s %4d %s" % (v_, bn[k], k))

print("\n== edge approach (camera_track.csv: each robot's centre against the board's sides, 0-122 cm)")
ct = [r for r in rd("camera_track.csv") if inw(float(r["t"]))]
for n in NAMES:
    for cm in ("overhead", "side"):
        e = [min(float(r["x_cm"]), float(r["y_cm"]), 122 - float(r["x_cm"]), 122 - float(r["y_cm"])) for r in ct if r["robot"] == n and r["cam"] == cm]
        if e: print("  %s %s: closest %.1f cm; sightings under 12.7 cm (the edge rule along a path) %.1f %%, under 6.7 cm (half its diagonal) %.2f %%" % (
            n, cm, min(e), 100 * sum(x < 12.7 for x in e) / len(e), 100 * sum(x < 6.7 for x in e) / len(e)))

print("\n== events (events.csv) of note")
ev = [e for e in rd("events.csv") if inw(float(e["t"]))]
kinds = collections.Counter((e["robot"], e["kind"]) for e in ev)
for k in ("front stop", "drop felt", "tilt stop", "contact", "stuck", "lost", "CORRECTED", "moved while parked", "did not move",
          "off plan", "late fixes", "not its sighting", "keep-out", "unsure near an edge", "reverse refused", "trophy break",
          "joint", "pair part", "identity light", "halt", "heading set", "heading confirmed"):
    row = {n: kinds[(n, k)] for n in ("Left", "Center", "Right") if kinds[(n, k)]}
    if row: print("  %-20s %s" % (k, row))
idn = rd("identity.csv")
print("  identity.csv: ambiguous %d, joint %d, rows %d" % (sum("ambiguous" in (r["why"] + r["what"]) for r in idn),
                                                           sum("joint" in (r["why"] + r["what"]) for r in idn), len(idn)))
for r in rd("contact.csv"):
    if inw(float(r["t"])): print("  contact %.0f s %s %s" % (float(r["t"]) - T0, r["robot"], r["why"][:70]))
