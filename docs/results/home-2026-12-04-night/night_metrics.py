#!/usr/bin/env python3
# Home free roam, night of 4 Dec 2026 (run 20261204-191242-freeroam, Pi e25, firmware 2026-11-05d): the numbers behind
# the report's tables, for this run or the morning one (same files). usage: python3 -I night_metrics.py RUN_DIR
# v1 2026-12-05: first version.
import csv, sys, collections, statistics as st, json, os
D = sys.argv[1]
def rd(f):
    p = os.path.join(D, f)
    return list(csv.DictReader(open(p, newline=""))) if os.path.exists(p) else []
def fl(v):
    try: return float(v)
    except (TypeError, ValueError): return None
mo = rd("motion.csv"); T0 = min(float(r["t"]) for r in mo); TE = max(float(r["t"]) for r in mo)
print("T0", T0, "span", TE - T0)
def q(xs, p):
    xs = sorted(xs); return xs[min(len(xs) - 1, int(p * len(xs)))] if xs else float("nan")

print("\n== moves: results")
mv = rd("moves.csv")
res = collections.Counter(r["result"].split(":")[0] + (":" + r["result"].split(":")[1].strip()[:20] if ":" in r["result"] else "") for r in mv)
for k, v in res.most_common(14): print("  %5d %s" % (v, k))
wd = [r for r in mv if "watchdog" in r["result"]]
roam = ("menu", "loop", "escape", "free", "off-menu")
print("  sent %d, watchdog cuts %d (%.1f %%); roaming (menu/loop/escape/free/off-menu) %d, cut %d" % (
    len(mv), len(wd), 100 * len(wd) / len(mv), sum(r["kind"].startswith(roam) for r in mv), sum(r["kind"].startswith(roam) for r in wd)))
print("  menu-only: %d sent, %d cut" % (sum(r["kind"].startswith("menu") for r in mv), sum(r["kind"].startswith("menu") for r in wd)))
z0 = [r for r in mv if r["result"] == "done" and fl(r["dur_s"]) == 0.0]
print("  done in 0.00 s:", len(z0))

print("\n== planner pass and Pi (pi_monitor.csv)")
pm = [r for r in rd("pi_monitor.csv") if T0 <= float(r["t"]) <= TE]
for k in ("core0", "core1", "core2", "core3", "temp_c"):
    xs = [fl(r[k]) for r in pm if fl(r[k]) is not None]
    print("  %-8s median %.1f  95%% %.1f  max %.1f  (n %d)" % (k, st.median(xs), q(xs, .95), max(xs), len(xs)))
xs = [fl(r["loop_work_ms_p95"]) / 1000 for r in pm if fl(r["loop_work_ms_p95"]) is not None]
print("  planner pass p95-per-2s: median %.2f s, 95%% %.2f s, max %.2f s; share of readings over 1.5 s %.0f %%" % (
    st.median(xs), q(xs, .95), max(xs), 100 * sum(x > 1.5 for x in xs) / len(xs)))
hot = [r for r in pm if fl(r["temp_c"]) and fl(r["temp_c"]) >= 80]
print("  minutes at 80 C or more: %.0f; throttled now in %d readings; soft-limit" % (len(hot) * 2 / 60, sum(r["throttle_now"] not in ("", "0", "0x0") for r in pm)))
for k in ("lag_overhead_s", "lag_side_s"):
    xs = [fl(r[k]) for r in pm if fl(r[k]) is not None]
    if xs: print("  %s median %.2f 95%% %.2f max %.2f" % (k, st.median(xs), q(xs, .95), max(xs)))
cam = rd("camera.csv")
xs = [fl(r["delay_med_s"]) for r in cam if fl(r["delay_med_s"]) is not None]
if xs: print("  fix delay (camera.csv delay_med_s): median %.2f, 90%% of rows %.2f, max %.2f" % (st.median(xs), q(xs, .9), max(xs)))
ev = rd("events.csv")
wdl = [e["text"] for e in ev if e["kind"] == "watchdog"]
print("  watchdog-stretch notes:", len(wdl), wdl[:1], wdl[-1:])

print("\n== follow.csv: fixes the robots used / rejected (last row per robot)")
last = {}
with open(os.path.join(D, "follow.csv"), newline="") as f:
    for r in csv.DictReader(f): last[r["robot"]] = r
for n, r in sorted(last.items()):
    u, j = int(r["fixes_used"] or 0), int(r["fixes_rejected"] or 0)
    print("  %s used %d rejected %d (%.0f %% rejected)" % (n, u, j, 100 * j / max(1, u + j)))

print("\n== contacts, reflex, edge")
for r in rd("contact.csv"): print("  contact %.0f %s %s %s near=%s stopped=%s" % (float(r["t"]) - T0, r["robot"], r["src"], r["why"][:80], r["near"], r["stopped"]))
rf = rd("reflex.csv"); print("  reflex events", len(rf), collections.Counter(r["outcome"] for r in rf))
print("  edge.csv events", collections.Counter((r["robot"], r["event"]) for r in rd("edge.csv")))
kinds = collections.Counter((e["robot"], e["kind"]) for e in ev)
for k in ("front stop", "drop felt", "tilt stop", "tilt recovered", "contact", "stuck", "lost", "CORRECTED", "correction revoked",
          "moved while parked", "hand", "lifted", "search over", "did not move", "overdue piece", "off plan", "late fixes", "identity light",
          "joint", "pair part", "consistent sightings", "not its sighting", "pose set refused", "keep-out", "unsure near an edge"):
    row = {n: kinds[(n, k)] for n in ("Left", "Center", "Right") if kinds[(n, k)]}
    if row: print("  %-22s %s" % (k, row))
print("  all event kinds:", sorted(set(e["kind"] for e in ev)))

print("\n== identity.csv")
idc = collections.Counter((r["robot"], r["what"][:60]) for r in rd("identity.csv"))
for k, v in idc.most_common(25): print("  %4d %s" % (v, k))
amb = [r for r in rd("identity.csv") if "ambiguous" in (r["why"] + r["what"])]
print("  ambiguous refusals:", len(amb), collections.Counter(r["robot"] for r in amb))

print("\n== rescue.csv rungs")
rs = rd("rescue.csv")
print("  ", collections.Counter((r["robot"], r["rung"][:1]) for r in rs))
jp = [r for r in rs if r["rung"][:2] in ("j:", "p:")]
for r in jp: print("   %.0f %s %s | %s" % (float(r["t"]) - T0, r["robot"], r["why"][:60], r["rung"][:90]))
xs = [fl(r["shape_cm"]) for r in rs if fl(r["shape_cm"]) is not None]
print("  largest shape in rescue rows: %.1f cm" % max(xs))

print("\n== doubt and shapes")
for n in ("Left", "Center", "Right"):
    b = [fl(r["bubble"]) for r in mo if r["robot"] == n and fl(r["bubble"]) is not None]
    lost = sum(r["lost"] == "1" for r in mo if r["robot"] == n) / max(1, sum(r["robot"] == n for r in mo))
    u = [fl(r["unc_cm"]) for r in rd("edge_judgement.csv") if r["robot"] == n and fl(r["unc_cm"]) is not None]
    print("  %s bubble max %.1f, 99%% %.1f; lost rows %.1f %%; edge_judgement unc max %.1f, 99%% %.1f" % (n, max(b), q(b, .99), 100 * lost, max(u or [0]), q(u, .99)))

print("\n== lost.csv (camera dropouts: blind travel vs error found when seen again)")
for r in rd("lost.csv"):
    print("  %s %.0f-%.0f dur %s blind_cm %s blind_deg %s bubble %s jump %s within %s" % (r["robot"], float(r["t0"]) - T0, float(r["t1"]) - T0 if fl(r["t1"]) else -1, r["dur_s"], r["blind_cm"], r["blind_deg"], r["bubble_cm"], r["jump_cm"], r["within"]))
print("\n== blind_checks.csv")
for r in rd("blind_checks.csv"): print("  ", {k: r[k] for k in r})

print("\n== zeros.csv: speed-zero time by reason (robot-seconds)")
zr = collections.Counter(); zn = collections.Counter()
for r in rd("zeros.csv"):
    k = r["why"].split(":")[0][:48]; zr[k] += fl(r["dur_s"]) or 0; zn[k] += 1
tot = sum(zr.values()); print("  total %.0f s = %.1f %% of robot-time" % (tot, 100 * tot / (3 * (TE - T0))))
for k, v in zr.most_common(18): print("  %7.0f s %5.1f %% %5d  %s" % (v, 100 * v / tot, zn[k], k))

print("\n== breaks.csv (full stops) by reason")
br = collections.Counter(); bn = collections.Counter()
for r in rd("breaks.csv"):
    k = (r["robot"], r["why"][:60]); br[k] += fl(r["dur_s"]) or 0; bn[k] += 1
for k, v in br.most_common(12): print("  %7.0f s %4d %s" % (v, bn[k], k))

print("\n== calibration (L0)")
for e in ev:
    if float(e["t"]) < T0 + 5 and ("roll" in e["text"] or "calib" in e["kind"]): print("  ", e["robot"], e["kind"], e["text"][:160])
