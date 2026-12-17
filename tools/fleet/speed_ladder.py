#!/usr/bin/env python3
"""e38: the drive speed of Visit points / missions as a data decision (Nick, 17 Dec 2026: "The speed should be a data
decision, not arbitrary"; target: requirement R1, a robot stops at a commanded point with median <= 2 cm and 95th
percentile <= 3 cm from the point).

Version 2026-12-17e38. Changelog: 2026-12-17e38 first version.

What it keeps (speed_ladder.json beside stop_leads.json, by the robot's WiFi name): every measured stop at a point
(run_plan.record_point, pictures taken after the wheels stopped: e36's point-fix-at-stop) with the speed it arrived at,
how far past the point it stood along its approach, how far to the side, and the stop lead that drive was sent with.
Per site: how old the pictures were and the camera guard's measured limit.

What it works out, per robot and speed level:
  stop lead        the median of (along + the lead it was sent with): what a drive at that speed must be sent short
  stop error       each stop's distance from the point once that lead is taken off (the lead found from the OTHER
                   stops, leave-one-out, so a stop never corrects itself)
  the bounds       an upper confidence bound on the median and on the 95th percentile of that error (CONF), so few
                   stops give a wide margin and many a narrow one
and from them the derived speed: the fastest speed (between measured levels: along the straight line between them)
whose bounds meet R1, never over what the camera guard and the firmware allow.

    python3 tools/fleet/speed_ladder.py show   [--file speed_ladder.json] [--site NAME]
    python3 tools/fleet/speed_ladder.py ingest <run folder> [...] [--file speed_ladder.json] [--site NAME]
    python3 tools/fleet/speed_ladder.py chart  --file speed_ladder.json --out chart.png

The speed-ladder calibration itself is a Visit points tour with each leg at a ladder speed in a random order:
mission_run.py --speed-ladder (run-fleet-pi.sh speed-ladder).
"""
import argparse
import json
import math
import os
import random
import statistics
import sys

VERSION = "2026-12-17e38"

FILE = "speed_ladder.json"
# Requirement R1 (the capstone report's Table 1; Nick chose it as the target on 17 Dec). Not chosen here.
R1 = {"median_cm": 2.0, "p95_cm": 3.0}
CONF = 0.95              # [chosen] the confidence of every bound below (the usual 95 %). DOE: no (a convention; a
                         # lower confidence gives a faster speed with more risk of missing R1, which is Nick's call)
# The firmware's ceiling: pose.h setDrive() clamps each wheel at 70 rpm; on 34 mm wheels that is 12.46 cm/s.
# A drive asked faster than this is NOT driven faster (the 16 Dec tours were asked 15 cm/s).
FW_MAX_RPM = 70.0
WHEEL_R_CM = 1.7
FW_MAX_CMS = FW_MAX_RPM * 2.0 * math.pi * WHEEL_R_CM / 60.0
# [chosen] the ladder's levels, cm/s: four, evenly spread from the slowest speed the robots are driven at (the final
# approach, 5) to just under the firmware's ceiling (12: 0.46 cm/s, 2.6 rpm, left for steering). This IS a designed
# experiment with speed as its one factor; the levels are its design, to be changed here when the data asks (e.g. a
# level at 11 if the answer lies between 10 and 12).
LEVELS = (5.0, 7.5, 10.0, 12.0)
MIN_N = 5                # [chosen] a level with fewer stops is not used (calib_run's OVERRUN_MIN_N). DOE: no: the
                         # bounds below widen with a small n by themselves; this only keeps the arithmetic defined
KEEP_STOPS = 400         # [chosen] the newest stops kept per robot and level (a record, not a tuning). DOE: no
KEEP_AGES = 2000         # ... and picture ages per site
LEVEL_TOL_CMS = 0.26     # a stop driven within this of a level counts at that level (the levels are 2 cm/s or more
                         # apart; speeds are sent in whole and half cm/s). Not a tuning


# =============================================================================================== statistics
def stops_needed(p=0.95, conf=CONF):
    """How many stops one level needs before its 95th percentile has an upper bound that assumes NO shape of the
    scatter: the largest of n stops is above the true 95th percentile with confidence 1 - p**n, so n is the smallest
    with p**n <= 1 - conf. 59 for 95 % / 95 %. With fewer the bound comes from a fitted shape (see p95_upper)."""
    return int(math.ceil(math.log(1.0 - conf) / math.log(p)))


def _binom_cdf(k, n, p):
    return sum(math.comb(n, i) * p ** i * (1.0 - p) ** (n - i) for i in range(0, k + 1))


def order_upper(sorted_vals, p, conf=CONF):
    """The distribution-free upper confidence bound on the p-quantile: the smallest order statistic x(k) with
    P(Binomial(n, p) <= k - 1) >= conf. None when no order statistic is high enough (too few values)."""
    n = len(sorted_vals)
    for k in range(1, n + 1):
        if _binom_cdf(k - 1, n, p) >= conf:
            return sorted_vals[k - 1]
    return None


def _z(q):
    return statistics.NormalDist().inv_cdf(q)


def tolerance_k(n, p=0.95, conf=CONF):
    """The one-sided normal tolerance factor (Natrella's approximation): mean + k x sd is above the p-quantile with
    the given confidence. 1.645 with endless data, about 2.4 at n = 20 and 2.9 at n = 10."""
    zp, zc = _z(p), _z(conf)
    a = 1.0 - zc * zc / (2.0 * (n - 1))
    b = zp * zp - zc * zc / n
    if a <= 0.0 or zp * zp - a * b < 0.0:
        return float("inf")
    return (zp + math.sqrt(zp * zp - a * b)) / a


def p95_upper(vals, conf=CONF):
    """(bound, how) for the 95th percentile of the stop errors. With stops_needed() or more: the distribution-free
    order statistic ("counted"). With fewer: a tolerance bound on the logarithms (the errors are distances, never
    negative and skewed, so a lognormal shape is assumed: "fitted shape"); its factor grows as n falls, which is the
    margin for the sample size."""
    s = sorted(float(v) for v in vals)
    n = len(s)
    if n >= stops_needed(0.95, conf):
        return order_upper(s, 0.95, conf), "counted"
    if n < 3:
        return float("inf"), "too few"
    lg = [math.log(max(v, 0.01)) for v in s]       # 0.01 cm: under the camera's own resolution
    m, sd = statistics.fmean(lg), statistics.stdev(lg)
    k = tolerance_k(n, 0.95, conf)
    return (math.exp(m + k * sd) if math.isfinite(k) else float("inf")), "fitted shape"


def median_upper(vals, conf=CONF):
    s = sorted(float(v) for v in vals)
    u = order_upper(s, 0.5, conf)
    return u if u is not None else float("inf")


def quantile(vals, q):
    s = sorted(vals)
    if not s:
        return None
    i = q * (len(s) - 1)
    lo = int(math.floor(i))
    hi = min(len(s) - 1, lo + 1)
    return s[lo] + (s[hi] - s[lo]) * (i - lo)


def level_of(v, levels=None):
    """The ladder level a driven speed counts at (None: between levels)."""
    for lv in (levels or LEVELS):
        if abs(float(v) - lv) <= LEVEL_TOL_CMS:
            return float(lv)
    return None


def level_stats(stops, levels=None, conf=CONF):
    """{level: dict(n, lead_cm, lead_mean_cm, median_cm, p95_cm, median_upper_cm, p95_upper_cm, p95_how, cross_sd_cm,
    along_sd_cm)} from a robot's stops [{v, along, cross, lead}]. Levels are the ladder's and any other speed with
    MIN_N stops of its own (an ordinary tour's speed teaches too)."""
    by = {}
    for s in stops or []:
        try:
            v, al, cr = float(s["v"]), float(s["along"]), float(s["cross"])
        except (KeyError, TypeError, ValueError):
            continue
        lv = level_of(v, levels)
        key = lv if lv is not None else round(v * 2.0) / 2.0
        by.setdefault(key, []).append((al + float(s.get("lead") or 0.0), cr))
    out = {}
    for lv, rows in sorted(by.items()):
        n = len(rows)
        if n < MIN_N:
            continue
        over = [r[0] for r in rows]
        lead = statistics.median(over)
        errs = []
        for i, (o, c) in enumerate(rows):
            others = over[:i] + over[i + 1:]
            errs.append(math.hypot(o - statistics.median(others), c))     # leave-one-out: the lead from the others
        pu, how = p95_upper(errs, conf)
        out[lv] = dict(n=n, lead_cm=round(lead, 3), lead_mean_cm=round(statistics.fmean(over), 3),
                       median_cm=round(statistics.median(errs), 3), p95_cm=round(quantile(errs, 0.95), 3),
                       median_upper_cm=round(median_upper(errs, conf), 3),
                       p95_upper_cm=round(pu, 3) if math.isfinite(pu) else None, p95_how=how,
                       along_sd_cm=round(statistics.pstdev(over), 3),
                       cross_sd_cm=round(statistics.pstdev([r[1] for r in rows]), 3))
    return out


def meets_r1(st, r1=None):
    r1 = r1 or R1
    return bool(st and st.get("p95_upper_cm") is not None and st["median_upper_cm"] <= r1["median_cm"]
                and st["p95_upper_cm"] <= r1["p95_cm"])


def leads_from(stats):
    """{speed: lead cm} for safety_rules.stop_lead_for (measured=True: no 1.5 cm cap, nothing extended)."""
    return {("%g" % lv): max(0.0, st["lead_cm"]) for lv, st in sorted(stats.items())}


def _interp(stats, key, v):
    ks = sorted(stats)
    if v <= ks[0]:
        return stats[ks[0]][key]
    if v >= ks[-1]:
        return stats[ks[-1]][key]
    j = max(i for i in range(len(ks)) if ks[i] <= v)
    a, c = ks[j], ks[j + 1]
    ya, yc = stats[a][key], stats[c][key]
    if ya is None or yc is None:
        return None
    return ya + (yc - ya) * (v - a) / (c - a)


def predict(stats, v):
    """The bounds at a speed between measured levels: along the straight line between its two neighbours."""
    if not stats:
        return None
    return {k: _interp(stats, k, v) for k in ("median_upper_cm", "p95_upper_cm", "lead_cm", "median_cm", "p95_cm")}


def r1_speed(stats, r1=None, interpolate=True):
    """(speed, passing level or None, failing level above it or None): the fastest speed whose bounds meet R1. The
    fastest level that passes; when the next level up fails and interpolate, the speed between them where the first
    bound reaches its limit (rounded DOWN to 0.5 cm/s, the firmware's step for a speed). None: no level passes."""
    r1 = r1 or R1
    ok = [lv for lv in sorted(stats) if meets_r1(stats[lv], r1)]
    if not ok:
        return None, None, None
    best = ok[-1]
    above = [lv for lv in sorted(stats) if lv > best]
    if not above or not interpolate:
        return best, best, (above[0] if above else None)
    nx = above[0]
    v = nx
    for key, lim in (("median_upper_cm", r1["median_cm"]), ("p95_upper_cm", r1["p95_cm"])):
        a, c = stats[best][key], stats[nx][key]
        if c is None:
            v = best
        elif c > lim:
            v = min(v, best + (nx - best) * (lim - a) / (c - a) if c > a else best)
    return max(best, math.floor(v * 2.0 + 1e-9) / 2.0), best, nx


# =============================================================================================== the derived speed
def derive(stops, site_rec=None, typed=None, calibrated=None, default=10.0, r1=None, interpolate=True, robot="",
           fw_max=FW_MAX_CMS, levels=None):
    """The drive speed for one robot and why.
      stops       its ladder record's stops (None / [] : none yet)
      site_rec    the site's record: {"pic_age_s": [...], "guard_limit_cm": x} (the camera guard's limit: a robot may
                  drive speed x the 95th-percentile picture age before a picture can show it; that must stay inside
                  the guard's measured limit)
      typed       a speed typed for this run (an override: used as typed, warned when its prediction breaks R1)
      calibrated  the speeds its stop lead was calibrated at (calib_run): with no ladder data the top one is used
      default     the site's speed (used only when nothing at all is measured)
    Returns dict(speed, source, words, r1_ok, stats, limits, warn)."""
    r1 = r1 or R1
    stats = level_stats(stops, levels)
    n_all = sum(st["n"] for st in stats.values())
    who = ("%s " % robot) if robot else ""
    limits = []
    # the camera guard: speed x p95 picture age within the measured limit
    ages = [float(a) for a in ((site_rec or {}).get("pic_age_s") or []) if a is not None]
    glim = (site_rec or {}).get("guard_limit_cm")
    v_guard = None
    if len(ages) >= MIN_N and glim:
        a95 = quantile(ages, 0.95)
        if a95 and a95 > 0:
            v_guard = float(glim) / a95
            limits.append(("camera guard", v_guard, "pictures here are up to %.2f s old (95th percentile of %d) and "
                           "the camera guard's measured limit is %.1f cm" % (a95, len(ages), float(glim))))
    limits.append(("firmware", fw_max, "the firmware's wheels top out at %.0f rpm, %.1f cm/s" % (FW_MAX_RPM, fw_max)))
    v_cap = min(l[1] for l in limits)
    cap_by = min(limits, key=lambda l: l[1])

    def capped(v):
        return (math.floor(v_cap * 2.0 + 1e-9) / 2.0, cap_by) if v > v_cap + 1e-9 else (v, None)

    out = dict(stats={("%g" % k): v for k, v in stats.items()}, n_stops=n_all, warn=None, r1=dict(r1),
               limits=[dict(name=l[0], cms=round(l[1], 2), why=l[2]) for l in limits],
               pic_age_p95_s=round(quantile(ages, 0.95), 3) if ages else None, pic_age_n=len(ages))
    if typed is not None:
        v = float(typed)
        p = predict(stats, v) if stats else None
        ks = sorted(stats)
        inside = bool(ks) and ks[0] - 1e-6 <= v <= ks[-1] + 1e-6
        if p and inside and p["p95_upper_cm"] is not None:
            ok = p["median_upper_cm"] <= r1["median_cm"] and p["p95_upper_cm"] <= r1["p95_cm"]
            words = "%sdrives at %g cm/s: typed for this run" % (who, v)
            if not ok:
                best = r1_speed(stats, r1, interpolate)[0]
                out["warn"] = ("%sat the typed %g cm/s its stops are predicted up to %.1f cm from the point at the "
                               "median and %.1f cm 95 %% of the time (R1 asks %.0f and %.0f cm), from %d calibration "
                               "stops%s" % (who, v, p["median_upper_cm"], p["p95_upper_cm"], r1["median_cm"],
                                            r1["p95_cm"], n_all, "; the data's own speed is %g cm/s" % best
                                            if best else "; no measured speed meets R1 yet"))
        else:
            ok = None
            words = "%sdrives at %g cm/s: typed for this run" % (who, v)
            out["warn"] = ("%sthe typed %g cm/s is %s: its stop accuracy there is not known" % (
                who, v, "outside the speeds its stops were measured at (%s cm/s)" % ", ".join("%g" % k for k in ks)
                if ks else "not backed by any speed-ladder stops yet"))
        if v > fw_max + 1e-6:
            out["warn"] = (out["warn"] + "; " if out["warn"] else who) + \
                "%g cm/s is above what the wheels can do (%.1f cm/s): it will really drive %.1f" % (v, fw_max, fw_max)
        out.update(speed=v, source="typed", words=words, r1_ok=ok)
        return out
    if not stats:
        # no ladder data: the top of the calibrated range, never above it
        try:
            cal = sorted(float(k) for k in (calibrated or {}))
        except (TypeError, ValueError):
            cal = []
        v0 = cal[-1] if cal else float(default)
        v, cb = capped(v0)
        words = ("%sdrives at %g cm/s: %s; no speed-ladder stops are measured for it yet, so whether its stops meet "
                 "R1 at this speed is not known (run the speed-ladder calibration)" % (
                     who, v, ("the fastest speed its stop lead was calibrated at (%s cm/s)" % " and ".join(
                         "%g" % k for k in cal)) if cal else "the site's speed (it has no calibration at all yet)"))
        if cb:
            words += "; held to %g cm/s because %s" % (v, cb[2])
        out.update(speed=v, source="calibrated top" if cal else "site default", words=words, r1_ok=None)
        return out
    v, best, nx = r1_speed(stats, r1, interpolate)
    if v is None:
        lo = min(stats)
        st = stats[lo]
        v, cb = capped(lo)
        words = ("%sdrives at %g cm/s, the slowest speed measured: at no measured speed are its stops predicted "
                 "within R1 (at %g cm/s: up to %.1f cm at the median and %s 95 %% of the time, from %d stops; R1 asks "
                 "%.0f and %.0f cm)" % (who, v, lo, st["median_upper_cm"],
                                        "%.1f cm" % st["p95_upper_cm"] if st["p95_upper_cm"] is not None else "unknown",
                                        st["n"], r1["median_cm"], r1["p95_cm"]))
        out.update(speed=v, source="slowest measured", words=words, r1_ok=False,
                   warn=who + "no measured speed meets R1 yet: more stops at the slow levels, or a slower level")
        return out
    v2, cb = capped(v)
    p = predict(stats, v2)
    n_used = stats[best]["n"] + (stats[nx]["n"] if (nx is not None and v2 > best) else 0)
    how = stats[best]["p95_how"]
    words = ("%sdrives at %g cm/s: the fastest speed whose stops stay within %.0f cm 95 %% of the time (and %.0f cm "
             "at the median), from %d calibration stops (predicted: up to %.1f cm 95 %% of the time, %.1f cm at the "
             "median; the 95 %% bound is %s)" % (
                 who, v2, r1["p95_cm"], r1["median_cm"], n_used, p["p95_upper_cm"], p["median_upper_cm"],
                 "counted from the stops" if how == "counted" else
                 "from a fitted shape with a margin for only %d stops (%d give a counted one)" % (
                     stats[best]["n"], stops_needed())))
    if cb:
        words += "; held to %g cm/s (the data alone allows %g) because %s" % (v2, v, cb[2])
    elif nx is None and best >= max(stats):
        words += "; this is the fastest speed measured, so a faster one is not ruled out, only not measured"
    out.update(speed=v2, source="derived", words=words, r1_ok=True, level=best, next_level=nx)
    return out


# =============================================================================================== the ladder's plan
def ladder_levels(n_legs, levels=None, seed=1, fw_max=FW_MAX_CMS):
    """The speed of each of n_legs legs: every level equally often, in random order inside each block of one of each
    (a randomised block design: a slow drift of the day, battery or light, falls on every level alike)."""
    lv = [float(v) for v in (levels or LEVELS) if float(v) <= fw_max + 1e-6]
    rng = random.Random(seed)
    out = []
    while len(out) < n_legs:
        blk = list(lv)
        rng.shuffle(blk)
        out += blk
    return out[:n_legs]


def ladder_order(points, n_per_level, levels=None, seed=1, start=None, min_leg_cm=25.0):
    """A visit order for the ladder: n_per_level stops at each level, each leg at least min_leg_cm long so the robot
    reaches the level's speed before it stops (acceleration room). points {label: (x, y)}. Returns [(label, speed)].
    min_leg_cm 25: [chosen] (at 12 cm/s about 2 s of drive; the planner's pieces are 15 cm). DOE: yes, a second
    factor (leg length 15 / 25 / 50 cm) if the stop error turns out to depend on how long the drive was."""
    lv = [float(v) for v in (levels or LEVELS)]
    speeds = ladder_levels(n_per_level * len(lv), lv, seed)
    rng = random.Random(seed + 7)
    labs = sorted(points)
    cur = start
    out = []
    for v in speeds:
        cand = [l_ for l_ in labs if l_ != cur and (cur is None or math.hypot(
            points[l_][0] - points[cur][0], points[l_][1] - points[cur][1]) >= min_leg_cm)]
        if not cand:
            cand = [l_ for l_ in labs if l_ != cur] or labs
        cur = rng.choice(cand)
        out.append((cur, v))
    return out


# =============================================================================================== the store
def load(path):
    try:
        with open(path) as f:
            d = json.load(f)
    except (OSError, ValueError):
        d = {}
    d.setdefault("robots", {})
    d.setdefault("sites", {})
    d["version"] = VERSION
    return d


def save(path, d):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(d, f, indent=1)
    os.replace(tmp, path)


def add_stops(d, robot, stops):
    """Add stops to a robot's record (a stop already there, same run and time, is not added twice)."""
    rec = d["robots"].setdefault(robot, {"stops": []})
    have = {(s.get("run"), s.get("t")) for s in rec["stops"]}
    n = 0
    for s in stops:
        if (s.get("run"), s.get("t")) in have:
            continue
        rec["stops"].append(s)
        n += 1
    by = {}
    for s in rec["stops"]:
        by.setdefault(level_of(s["v"]) or round(float(s["v"]) * 2.0) / 2.0, []).append(s)
    rec["stops"] = [s for k in sorted(by) for s in by[k][-KEEP_STOPS:]]
    return n


def stops_from_run(folder):
    """A run folder's measured stops: ({robot: [stop]}, picture ages [s], {robot: guard limit cm}) from its
    coordinator log (run/coordinator.jsonl or coordinator.jsonl)."""
    paths = [os.path.join(folder, "run", "coordinator.jsonl"), os.path.join(folder, "coordinator.jsonl")]
    p = next((q for q in paths if os.path.exists(q)), None)
    stops, ages, guard = {}, [], {}
    if not p:
        return stops, ages, guard
    run = os.path.basename(os.path.normpath(folder))
    with open(p, errors="replace") as f:
        for line in f:
            if '"point_' not in line and '"cam_guard_limit"' not in line:
                continue
            try:
                e = json.loads(line)
            except ValueError:
                continue
            ev = e.get("event")
            if ev == "cam_guard_limit" and e.get("limit_cm"):
                guard[e.get("robot")] = float(e["limit_cm"])
            if ev not in ("point_confidence", "point_not_reached") or e.get("approach_cms") is None:
                continue
            if e.get("along_cm") is None or e.get("interrupted") or e.get("same_stop") or e.get("cut"):
                continue
            stops.setdefault(e.get("robot"), []).append(dict(
                v=float(e["approach_cms"]), along=float(e["along_cm"]), cross=float(e["cross_cm"]),
                lead=float(e.get("lead_cm") or 0.0), point=e.get("point"), t=e.get("t"), run=run,
                leg_cm=e.get("approach_leg_cm")))
            if e.get("pic_age_s") is not None:
                ages.append(float(e["pic_age_s"]))
    return stops, ages, guard


def ingest(path, folder, site="", names=None):
    """A run's stops into the store. names {run name: WiFi name} (the run's binding). Returns {robot: n added}."""
    d = load(path)
    stops, ages, guard = stops_from_run(folder)
    added = {}
    for rn, ss in stops.items():
        key = (names or {}).get(rn) or rn
        for s in ss:
            s["site"] = site
        added[key] = add_stops(d, key, ss)
    if site:
        sr = d["sites"].setdefault(site, {})
        sr["pic_age_s"] = ([float(a) for a in sr.get("pic_age_s") or []] + [round(a, 3) for a in ages])[-KEEP_AGES:]
        if guard:
            sr["guard_limit_cm"] = round(max(guard.values()), 2)     # the widest any robot's run measured
    save(path, d)
    return added


def table_words(stats, r1=None):
    """The per-level table as terminal lines."""
    r1 = r1 or R1
    out = ["  speed   stops  lead    median  95th    median<=  95th<=   R1 (%.0f / %.0f cm)" % (r1["median_cm"],
                                                                                           r1["p95_cm"])]
    for lv in sorted(stats, key=float):
        st = stats[lv]
        out.append("  %5g  %5d  %5.2f   %5.2f   %5.2f   %5.2f     %-7s  %s" % (
            float(lv), st["n"], st["lead_cm"], st["median_cm"], st["p95_cm"], st["median_upper_cm"],
            ("%.2f" % st["p95_upper_cm"]) if st["p95_upper_cm"] is not None else "?",
            "met" if meets_r1(st, r1) else "not met"))
    return out


def chart(path, out_png, title="", source=""):
    """Stop error against speed for every robot in the store: each stop's error after the lead correction (dots), the
    bounds per level, R1's two limits. States what is measured and where the data comes from."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    d = load(path)
    robots = sorted(d["robots"])
    fig, axes = plt.subplots(1, max(1, len(robots)), figsize=(max(7.6, 5.2 * len(robots)), 5.4), squeeze=False, sharey=True)
    for ax, rn in zip(axes[0], robots):
        stops = d["robots"][rn]["stops"]
        stats = level_stats(stops)
        for lv, st in stats.items():
            rows = [(float(s["along"]) + float(s.get("lead") or 0.0), float(s["cross"])) for s in stops
                    if (level_of(s["v"]) or round(float(s["v"]) * 2.0) / 2.0) == lv]
            errs = [math.hypot(o - st["lead_cm"], c) for o, c in rows]
            rng = random.Random(int(lv * 10))
            ax.plot([lv + rng.uniform(-0.25, 0.25) for _ in errs], errs, ".", color="#8a8f98", ms=4, alpha=0.6,
                    label="one stop (after the lead correction)" if lv == min(stats) else None)
        ks = sorted(stats)
        ax.plot(ks, [stats[k]["median_upper_cm"] for k in ks], "o-", color="#2a78d6",
                label="median, upper bound (95 % confidence)")
        ax.plot(ks, [stats[k]["p95_upper_cm"] if stats[k]["p95_upper_cm"] is not None else float("nan") for k in ks],
                "s-", color="#d9622b", label="95th percentile, upper bound")
        ax.axhline(R1["median_cm"], color="#2a78d6", ls=":", lw=1)
        ax.axhline(R1["p95_cm"], color="#d9622b", ls=":", lw=1)
        xm = (ks[0] + ks[-1]) / 2.0 if ks else 8.5
        ax.text(xm, R1["p95_cm"] + 0.05, "R1: 95 % within 3 cm", color="#d9622b", fontsize=8, ha="center")
        ax.text(xm, R1["median_cm"] + 0.05, "R1: median within 2 cm", color="#2a78d6", fontsize=8, ha="center")
        ax.set_ylim(0.0, max(R1["p95_cm"] + 0.5, ax.get_ylim()[1]))
        dv = derive(stops, robot=rn)
        if dv.get("source") in ("derived", "slowest measured"):
            ax.axvline(dv["speed"], color="#3a9a5c", lw=1.5)
            ax.text(dv["speed"] - 0.1, ax.get_ylim()[1] * 0.97, "derived speed\n%g cm/s" % dv["speed"],
                    color="#3a9a5c", fontsize=8, va="top", ha="right")
        ax.set_title("%s (%d stops)" % (rn, sum(st["n"] for st in stats.values())), fontsize=10)
        ax.set_xlabel("speed the robot arrived at, cm/s")
        ax.grid(alpha=0.25)
    axes[0][0].set_ylabel("distance from the commanded point after the stop, cm")
    axes[0][0].legend(fontsize=7, loc="upper center", bbox_to_anchor=(0.5, -0.16), ncol=3, frameon=False)
    fig.suptitle(title or "Stop error against arrival speed", fontsize=11)
    fig.text(0.01, 0.01, "Measured: where the camera sees the robot standing after its wheels stopped, against the "
             "commanded point, lead taken off.\nData: %s" % (source or os.path.basename(path)), fontsize=7)
    fig.tight_layout(rect=(0, 0.07, 1, 0.95))
    fig.savefig(out_png, dpi=110)
    plt.close(fig)
    return out_png


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("cmd", choices=["show", "ingest", "chart", "needed"])
    ap.add_argument("folders", nargs="*")
    ap.add_argument("--file", default="")
    ap.add_argument("--site", default="")
    ap.add_argument("--out", default="speed_ladder.png")
    ap.add_argument("--title", default="")
    ap.add_argument("--source", default="")
    a = ap.parse_args(argv)
    path = a.file or os.path.join(os.environ.get("MIRLT_CONF_DIR") or os.path.expanduser("~/.config/mirlt"), FILE)
    if a.cmd == "needed":
        print("%d stops at a level give its 95th percentile a bound that assumes no shape (0.95^%d <= %.2f); the "
              "ladder has %d levels (%s cm/s)" % (stops_needed(), stops_needed(), 1 - CONF, len(LEVELS),
                                                 ", ".join("%g" % v for v in LEVELS)))
        return 0
    if a.cmd == "ingest":
        for f in a.folders:
            print("%s: %s" % (f, ingest(path, f, a.site) or "no measured stops with an arrival speed"))
    if a.cmd == "chart":
        print(chart(path, a.out, a.title, a.source))
        return 0
    d = load(path)
    if not d["robots"]:
        print("No speed-ladder stops yet in %s" % path)
    for rn in sorted(d["robots"]):
        dv = derive(d["robots"][rn]["stops"], d["sites"].get(a.site), robot=rn)
        print("%s" % rn)
        for ln in table_words(level_stats(d["robots"][rn]["stops"])):
            print(ln)
        print("  " + dv["words"])
    for sn, sr in sorted(d["sites"].items()):
        ag = sr.get("pic_age_s") or []
        if ag:
            print("site %s: pictures %.2f s old at the median, %.2f s at the 95th percentile (%d stops)%s" % (
                sn, statistics.median(ag), quantile(ag, 0.95), len(ag),
                "; camera guard limit %.1f cm" % sr["guard_limit_cm"] if sr.get("guard_limit_cm") else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())
