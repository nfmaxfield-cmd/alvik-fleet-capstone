#!/usr/bin/env python3
"""Usable-area audit (5 Dec 2026): how far the run's believed edge is from the board's real sides, how much of the board
is usable, the driving time lost to over-cautious area, near misses, and the cameras' outline agreement.

usage: python3 -I area_audit.py REPO MORNING_RUN NIGHT_RUN TODAY_RUN OUT_DIR [E27_REPO]
  REPO       the alvik-fleet-capstone checkout (its tools/fleet/proven_workspace.py is used to rebuild maps)
  *_RUN      unzipped free-roam run folders (read only; untrusted data: run this with python3 -I)
  OUT_DIR    where the charts go (docs/screenshots/2026-12-05)
  E27_REPO   optional: a checkout of origin/e27 (fall_margin.py) for the e27 margins
Prints every number the audit report quotes, as JSON at the end.

Version / changelog:
  area-audit-2026-12-05a  first version.
"""
import csv, json, math, os, sys, bisect, statistics as st

VERSION = "area-audit-2026-12-05a"
REPO, MORN, NIGHT, TODAY, OUT = sys.argv[1:6]
E27 = sys.argv[6] if len(sys.argv) > 6 else None
sys.path.insert(0, os.path.join(REPO, "tools", "fleet"))
import numpy as np                      # noqa: E402
import proven_workspace as PW           # noqa: E402
import safety_rules as SR               # noqa: E402

BOARD = (0.0, 0.0, 122.0, 122.0)
HALF = SR.HALF_DIAG_CM
T0 = {"night": 1796429885.25, "today": 1796488964.67}
RUNS = {"night": NIGHT, "today": TODAY}
R = {}                                  # results


def fl(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def side_d(x, y):
    """Distance to each real side (the camera outline 0..122): x_min, y_min, x_max, y_max."""
    return (x - BOARD[0], y - BOARD[1], BOARD[2] - x, BOARD[3] - y)


def true_d(x, y):
    return min(side_d(x, y))


# ------------------------------------------------------------------ A. the grid's own haircut (fresh map, no drops)
ws = PW.ProvenWorkspace(BOARD)
ws.see(BOARD)
hair = {}
for name, pts in (("x_min", [(d, 61.0) for d in (5, 10, 15, 20)]), ("y_min", [(61.0, d) for d in (5, 10, 15, 20)]),
                  ("x_max", [(122 - d, 61.0) for d in (5, 10, 15, 20)]), ("y_max", [(61.0, 122 - d) for d in (5, 10, 15, 20)])):
    hair[name] = round(st.mean(true_d(x, y) - ws.edge_dist(x, y) for x, y in pts), 2)
R["grid_haircut_cm_by_side"] = hair
R["fresh_map_board_proven_pct"] = ws.summary()["board_proven_pct"]
R["outer_rect_used_as_rect"] = list(ws)[:4]


def usable_pct(w, need):
    """Share of the real board (122 x 122) where a robot's middle has at least `need` cm to the map's edge."""
    xs = np.arange(0.25, 122.0, 0.5)
    X, Y = np.meshgrid(xs, xs, indexing="ij")
    if w is None:
        d = np.minimum(np.minimum(X, 122 - X), np.minimum(Y, 122 - Y))
    else:
        d = w.dist_v(X.ravel(), Y.ravel()).reshape(X.shape)
    return round(100.0 * float((d >= need).mean()), 1)


# ------------------------------------------------------------------ B. the night's map rebuilt from the drop events
def evs(D):
    return json.load(open(os.path.join(D, "workspace.json")))["events"]


morning_drops = [e[1] for e in evs(MORN) if e[0] == "drop"]
night_drops = [e[1] for e in evs(NIGHT) if e[0] == "drop"]


def rebuilt(drops):
    w = PW.ProvenWorkspace(BOARD)
    w.see(BOARD)
    for d in drops:                     # e25-era drop_at: 12 x 30 cm from the logged drop line (reach already in x, y)
        w.drop_at(d["x"], d["y"], d["heading"], 0.0)
    return w


w_night_start = rebuilt(morning_drops)
w_night_end = rebuilt(morning_drops + night_drops)
R["rebuilt_night_start_proven_pct"] = w_night_start.summary()["board_proven_pct"]
R["rebuilt_night_end_proven_pct"] = w_night_end.summary()["board_proven_pct"]
R["reported_proven_pct"] = {"morning_end": 81.5, "night_end": 77.9, "today_end": 96.0}
R["drop_cm2_chain"] = {"before_morning (saved, 349 cells)": 349 * 6.25, "morning_end": 3712, "night_end": 4700,
                       "today_end": 0}

# needs (e08 rule with unc 1 cm = PLAN_M0, lights): path, stop at 10 cm/s; e27 from fall_margin when given
need = {"geometry only (half diagonal)": HALF,
        "e08 along a path": SR.clearance_cm(1.0, None, "lights", stops_here=False),
        "e08 where a move stops (10 cm/s)": SR.clearance_cm(1.0, 10.0, "lights", stops_here=True)}
if E27:
    sys.path.insert(0, os.path.join(E27, "tools", "fleet"))
    for m in [k for k in list(sys.modules) if k in ("safety_rules", "safety_group")]:
        pass
    import importlib.util
    spec = importlib.util.spec_from_file_location("fall_margin_e27", os.path.join(E27, "tools", "fleet", "fall_margin.py"))
    FMG = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(FMG)
    need["e27 along a path (1 in 1,000)"] = FMG.margin_cm(0.001, 10.0, "lights", stops=False)
    need["e27 where a move stops (10 cm/s)"] = FMG.margin_cm(0.001, 10.0, "lights", stops=True)
R["needs_cm"] = {k: round(v, 2) for k, v in need.items()}
R["usable_middle_pct"] = {}
for k, v in need.items():
    R["usable_middle_pct"][k] = {"real board": usable_pct(None, v), "fresh map (grid)": usable_pct(ws, v),
                                 "night end, rebuilt (no 349 older cells)": usable_pct(w_night_end, v)}

# ------------------------------------------------------------------ C. edge judgements: believed vs real
def judgements(D, w=None):
    out = []
    for r in csv.DictReader(open(os.path.join(D, "edge_judgement.csv"), newline="")):
        x, y, m, n = fl(r["x"]), fl(r["y"]), fl(r["margin_cm"]), fl(r["need_cm"])
        if None in (x, y, m, n):
            continue
        out.append(dict(t=float(r["t"]), robot=r["robot"], x=x, y=y, believed=m + n, real=true_d(x, y), need=n,
                        state=r["state"], rebuilt=(w.edge_dist(x, y) if w is not None else None)))
    return out


J = {"night": judgements(NIGHT, w_night_end), "today": judgements(TODAY)}
for k, rows in J.items():
    gap = [j["real"] - j["believed"] for j in rows]
    R["judgements_" + k] = dict(n=len(rows), median_believed=round(st.median(j["believed"] for j in rows), 1),
                                median_real=round(st.median(j["real"] for j in rows), 1),
                                median_gap=round(st.median(gap), 1),
                                share_gap_over_10=round(100 * sum(g > 10 for g in gap) / len(gap), 1),
                                share_believed_under_need_real_over_need=round(100 * sum(
                                    j["believed"] < j["need"] <= j["real"] for j in rows) / len(rows), 1))
# the rebuilt map against the run's own judgements (how much the 349 unknown cells matter)
rb = [abs(j["rebuilt"] - j["believed"]) for j in J["night"]]
R["rebuilt_vs_logged_night"] = dict(median_abs_diff=round(st.median(rb), 1),
                                    share_within_3cm=round(100 * sum(d <= 3 for d in rb) / len(rb), 1))
# over time: the gap per hour of the night
byh = {}
for j in J["night"]:
    byh.setdefault(int((j["t"] - T0["night"]) // 3600), []).append(j["real"] - j["believed"])
R["night_gap_by_hour"] = {h: dict(n=len(v), median=round(st.median(v), 1)) for h, v in sorted(byh.items())}


# ------------------------------------------------------------------ D. bridge track: real distance to each side
def bridge(D):
    rows = []
    for r in csv.DictReader(open(os.path.join(D, "bridge", "track.csv"), newline="")):
        if r["status"] != "seen":
            continue
        x, y = fl(r["x"]), fl(r["y"])
        if x is None:
            continue
        cams = {}
        for part in (r.get("cams") or "").split(";"):
            bits = part.split(":")
            if len(bits) == 3 and fl(bits[1]) is not None:
                cams[bits[0]] = (float(bits[1]), float(bits[2]))
        rows.append((float(r["t"]), r["robot"], x, y, cams))
    return rows


B = {k: bridge(D) for k, D in RUNS.items()}
SIDES = ("x_min", "y_min", "x_max", "y_max")
for k, rows in B.items():
    per = {}
    for t, rb_, x, y, cams in rows:
        if k == "night" and rb_ == "Right" and 5600 <= t - T0[k] <= 8900:
            continue                                     # the hang and the hand move (their own section)
        p = per.setdefault(rb_, dict(n=0, under_need=0, under_half=0, min={s: 1e9 for s in SIDES}))
        p["n"] += 1
        sd = side_d(x, y)
        for s, v in zip(SIDES, sd):
            p["min"][s] = min(p["min"][s], v)
        p["under_need"] += min(sd) < need["e08 along a path"]
        p["under_half"] += min(sd) < HALF
    R["bridge_sides_" + k] = {rb_: dict(n=p["n"], min={s: round(v, 1) for s, v in p["min"].items()},
                                        pct_under_e08_path_need=round(100 * p["under_need"] / p["n"], 2),
                                        pct_under_half_diag=round(100 * p["under_half"] / p["n"], 3))
                              for rb_, p in per.items()}

# ------------------------------------------------------------------ E. overhead against side camera, by board area
CELL = 20.0
for k, rows in B.items():
    diff = {}
    allv = []
    for t, rb_, x, y, cams in rows:
        if "overhead" in cams and "side" in cams:
            o, s = cams["overhead"], cams["side"]
            dx, dy = o[0] - s[0], o[1] - s[1]
            allv.append((dx, dy))
            i, j = min(5, int(o[0] // CELL)), min(5, int(o[1] // CELL))
            if 0 <= i and 0 <= j:
                diff.setdefault((i, j), []).append(math.hypot(dx, dy))
    R["cam_disagree_" + k] = dict(n=len(allv), median_dx=round(st.median(a for a, b in allv), 2),
                                  median_dy=round(st.median(b for a, b in allv), 2),
                                  median_abs=round(st.median(math.hypot(a, b) for a, b in allv), 2),
                                  p95_abs=round(float(np.percentile([math.hypot(a, b) for a, b in allv], 95)), 2),
                                  cells={"%d,%d" % c: dict(n=len(v), median=round(st.median(v), 2))
                                         for c, v in sorted(diff.items()) if len(v) >= 30})
    # near each side (middle within 20 cm of it): the disagreement across that side (the coordinate that matters)
    near = {}
    for t, rb_, x, y, cams in rows:
        if "overhead" in cams and "side" in cams:
            o, s = cams["overhead"], cams["side"]
            sd = side_d(*o)
            for si, sname in enumerate(SIDES):
                if sd[si] < 20:
                    near.setdefault(sname, []).append((o[0] - s[0]) if si in (0, 2) else (o[1] - s[1]))
    R["cam_disagree_across_side_" + k] = {s: dict(n=len(v), median=round(st.median(v), 2),
                                                  p95_abs=round(float(np.percentile(np.abs(v), 95)), 2))
                                          for s, v in near.items() if len(v) >= 20}


# ------------------------------------------------------------------ F. driving share by real distance; phantom effect
def motion(D):
    out = []
    for r in csv.DictReader(open(os.path.join(D, "motion.csv"), newline="")):
        x, y = fl(r["x"]), fl(r["y"])
        if x is None or r["mode"] in ("out", "gone", "start"):
            continue
        out.append((float(r["t"]), r["robot"], x, y, r["translating"] == "1"))
    return out


BINS = ((0, 15), (15, 30), (30, 45), (45, 62))
M = {k: motion(D) for k, D in RUNS.items()}
excl = {"night": ("Right", 5600, 8900), "today": ("Right", 725, 1190)}
drive_by_bin = {}
for k, rows in M.items():
    c = {b: [0, 0] for b in BINS}
    for t, rb_, x, y, tr in rows:
        e = excl[k]
        if rb_ == e[0] and e[1] <= t - T0[k] <= e[2]:
            continue
        if k == "today" and rb_ == "Center":
            continue
        d = true_d(x, y)
        for b in BINS:
            if b[0] <= d < b[1]:
                c[b][0] += 1
                c[b][1] += tr
    drive_by_bin[k] = {"%d-%d" % b: dict(rows=v[0], drive_pct=round(100 * v[1] / max(1, v[0]), 1)) for b, v in c.items()}
R["drive_share_by_real_distance"] = drive_by_bin

ev_t = sorted(float(r["t"]) for r in csv.DictReader(open(os.path.join(NIGHT, "events.csv"), newline=""))
              if r["kind"] == "drop felt")
R["night_drop_event_times_s"] = [round(t - T0["night"]) for t in ev_t]

# robot-seconds each motion.csv row stands for, per run (rows per robot over the run's length)
ROW_S = {}
for k, rows in M.items():
    per = {}
    for t, rb_, x, y, tr in rows:
        per.setdefault(rb_, []).append(t)
    ROW_S[k] = st.median((max(v) - min(v)) / max(1, len(v) - 1) for v in per.values())
R["motion_row_seconds"] = {k: round(v, 2) for k, v in ROW_S.items()}

# edge-reason speed-zero time by real distance (zeros.csv start, bridge position)
EDGE_WORDS = ("no curve fits", "near an edge", "clear of the edge", "corner could reach the edge")


def zeros(k):
    D = RUNS[k]
    pos = {}
    for t, rb_, x, y, cams in B[k]:
        pos.setdefault(rb_, []).append((t, x, y))
    res = {b: [0.0, 0.0] for b in BINS}
    for r in csv.DictReader(open(os.path.join(D, "zeros.csv"), newline="")):
        t, du = fl(r["t"]), fl(r["dur_s"])
        if t is None or du is None or r["robot"] not in pos:
            continue
        e = excl[k]
        if r["robot"] == e[0] and e[1] <= t - T0[k] <= e[2]:
            continue
        P = pos[r["robot"]]
        i = bisect.bisect_left([p[0] for p in P], t) if False else None
        lo, hi = 0, len(P) - 1
        while lo < hi:
            mid = (lo + hi) // 2
            if P[mid][0] < t:
                lo = mid + 1
            else:
                hi = mid
        if abs(P[lo][0] - t) > 5:
            continue
        d = true_d(P[lo][1], P[lo][2])
        edge = any(w in r["why"] for w in EDGE_WORDS)
        for b in BINS:
            if b[0] <= d < b[1]:
                res[b][0 if edge else 1] += du
    return {"%d-%d" % b: dict(edge_reason_s=round(v[0]), other_s=round(v[1])) for b, v in res.items()}


R["zeros_by_real_distance"] = {k: zeros(k) for k in RUNS}
for k in RUNS:
    for b in R["zeros_by_real_distance"][k]:
        rs = R["drive_share_by_real_distance"][k][b]["rows"] * ROW_S[k]
        z = R["zeros_by_real_distance"][k][b]
        z["robot_s_in_bin"] = round(rs)
        z["edge_reason_pct"] = round(100 * z["edge_reason_s"] / rs, 1) if rs else None

# ------------------------------------------------------------------ G. Right's hang: camera middle against the line sensors
cam = [(t, x, y) for t, rb_, x, y, c in B["night"] if rb_ == "Right" and 5744 <= t - T0["night"] <= 8280]
hd = []
for r in csv.DictReader(open(os.path.join(NIGHT, "camera_track.csv"), newline="")):
    if r["robot"] == "Right":
        t = float(r["t"]) - T0["night"]
        if 5744 <= t <= 8280 and fl(r["th_deg"]) is not None:
            hd.append(float(r["th_deg"]))
R["hang"] = dict(n=len(cam), cam_y_median=round(st.median(c[2] for c in cam), 1),
                 cam_y_p10_p90=[round(float(np.percentile([c[2] for c in cam], q)), 1) for q in (10, 90)],
                 cam_x_median=round(st.median(c[1] for c in cam), 1),
                 cam_heading_median=round(st.median(hd), 1) if hd else None, heading_n=len(hd))

# ------------------------------------------------------------------ H. today's closest pass (Left, y = 0)
lp = [(t - T0["today"], x, y, c) for t, rb_, x, y, c in B["today"] if rb_ == "Left" and 540 <= t - T0["today"] <= 560]
if lp:
    m = min(lp, key=lambda q: q[2])
    R["today_left_closest"] = dict(t=round(m[0], 1), x=round(m[1], 1), y=round(m[2], 1),
                                   cams={k_: [round(v[0], 1), round(v[1], 1)] for k_, v in m[3].items()})
jl = [j for j in J["today"] if j["robot"] == "Left" and 530 <= j["t"] - T0["today"] <= 570]
R["today_left_judgements_540_560"] = [dict(t=round(j["t"] - T0["today"], 1), state=j["state"], believed=round(j["believed"], 1),
                                           real=round(j["real"], 1), x=j["x"], y=j["y"]) for j in jl]

# ------------------------------------------------------------------ charts
import matplotlib                       # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt         # noqa: E402
BLUE, ORANGE, AQUA, YELLOW, MAG, GREEN, VIOLET = "#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2"
GREY = "#666666"
plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False, "axes.edgecolor": "#999999",
                     "axes.grid": True, "grid.color": "#e6e6e6", "grid.linewidth": 0.6})
os.makedirs(OUT, exist_ok=True)

# 1. the gap between the real side and the run's edge, over run time, both runs
fig, ax = plt.subplots(figsize=(7.6, 3.9))
for k, col, lab in (("night", ORANGE, "4 Dec night (e25, saved drop map)"), ("today", BLUE, "5 Dec (e26, after ws-reset)")):
    ax.scatter([(j["t"] - T0[k]) / 60 for j in J[k]], [j["real"] - j["believed"] for j in J[k]], s=9, color=col,
               alpha=0.65, lw=0, label="%s: %d judgements" % (lab, len(J[k])))
ax.axhline(0, color=GREY, lw=0.8, ls="--")
ax.axhline(10, color="#bbbbbb", lw=0.6, ls=":")
for tt in R["night_drop_event_times_s"]:
    ax.axvline(tt / 60, color=ORANGE, lw=0.5, alpha=0.4)
ax.set_xlabel("run time (minutes)")
ax.set_ylabel("real side minus the run's edge (cm)")
ax.set_title("How much nearer the run believed the edge was than the board's real side\n"
             "Source: edge_judgement.csv (margin + need) and the camera outline 0-122 cm; thin lines: drops felt (night)",
             fontsize=9, loc="left")
ax.legend(frameon=False, fontsize=8, loc="upper right")
fig.tight_layout()
fig.savefig(os.path.join(OUT, "area-audit-problem-chart-believed-edge-gap-over-time.png"), dpi=110)
plt.close(fig)

# 2. usable middle area by rule (real board, fresh map, night's rebuilt map)
keys = list(need)
fig, ax = plt.subplots(figsize=(7.6, 3.9))
wbar = 0.26
cols = (BLUE, AQUA, ORANGE)
labs = ("real board (no grid)", "fresh map (2.5 cm grid)", "night end: known drops only (a lower bound of the loss)")
for i, (lab, col) in enumerate(zip(labs, cols)):
    key = ("real board", "fresh map (grid)", "night end, rebuilt (no 349 older cells)")[i]
    vals = [R["usable_middle_pct"][k][key] for k in keys]
    xpos = [q + (i - 1) * wbar for q in range(len(keys))]
    ax.bar(xpos, vals, width=wbar - 0.03, color=col, label=lab)
    for xp, v in zip(xpos, vals):
        ax.text(xp, v + 1, "%.0f" % v, ha="center", fontsize=7, color="#191919")
ax.set_xticks(range(len(keys)))
ax.set_xticklabels(["%s\n%.1f cm" % (k.replace(" (", "\n("), need[k]) for k in keys], fontsize=7)
ax.set_ylabel("% of the 122 x 122 cm board")
ax.set_ylim(0, 112)
ax.set_title("Where a robot's middle may be: share of the board, by edge rule and map\n"
             "Source: proven_workspace.py rebuilt from workspace.json drop events (4 Dec morning and night);\n"
             "rules from safety_rules.py (e08) and origin/e27 fall_margin.py", fontsize=9, loc="left")
ax.legend(frameon=False, fontsize=8, ncol=3, loc="upper right")
fig.tight_layout()
fig.savefig(os.path.join(OUT, "area-audit-feature-chart-usable-area-by-rule.png"), dpi=110)
plt.close(fig)

# 3. driving share and edge-reason standing share by real distance to the nearest side, night against today
bl = ["%d-%d" % b for b in BINS]
fig, axs = plt.subplots(1, 2, figsize=(8.4, 3.6), sharey=True)
for ax, what, ttl in ((axs[0], "drive", "driving (translating)"), (axs[1], "edge", "standing for an edge reason")):
    for i, (k, col, lab) in enumerate((("night", ORANGE, "4 Dec night (saved drop map)"),
                                       ("today", BLUE, "5 Dec (after ws-reset)"))):
        if what == "drive":
            vals = [R["drive_share_by_real_distance"][k][b]["drive_pct"] for b in bl]
        else:
            vals = [R["zeros_by_real_distance"][k][b]["edge_reason_pct"] for b in bl]
        xpos = [q + (i - 0.5) * 0.38 for q in range(len(bl))]
        ax.bar(xpos, [v or 0 for v in vals], width=0.35, color=col, label=lab)
        for xp, v in zip(xpos, vals):
            ax.text(xp, (v or 0) + 1, "-" if v is None else "%.0f" % v, ha="center", fontsize=7, color="#191919")
    ax.set_xticks(range(len(bl)))
    ax.set_xticklabels(["%s cm" % b for b in bl], fontsize=8)
    ax.set_title(ttl, fontsize=9)
    ax.set_xlabel("real distance to the nearest side")
axs[0].set_ylabel("% of robot-time in that band")
axs[0].set_ylim(0, 100)
axs[0].legend(frameon=False, fontsize=8, loc="upper left")
fig.suptitle("What robots did at each distance from the board's real side\n"
             "Source: motion.csv ('translating', position) and zeros.csv (reasons with 'no curve fits', 'near an edge', "
             "'clear of the edge', 'corner could reach the edge'); stuck stretches left out", fontsize=9, x=0.02, ha="left")
fig.tight_layout()
fig.savefig(os.path.join(OUT, "area-audit-problem-chart-driving-and-edge-stands-by-real-distance.png"), dpi=110,
            bbox_inches="tight")
plt.close(fig)

# 4. overhead minus side camera, per 20 cm square, both runs
fig, axs = plt.subplots(1, 2, figsize=(7.6, 3.6))
for ax, k in zip(axs, ("night", "today")):
    g = np.full((6, 6), np.nan)
    for c, v in R["cam_disagree_" + k]["cells"].items():
        i, j = map(int, c.split(","))
        g[j, i] = v["median"]
    im = ax.imshow(g, origin="lower", extent=(0, 120, 0, 120), cmap="Blues", vmin=0, vmax=8)
    for c, v in R["cam_disagree_" + k]["cells"].items():
        i, j = map(int, c.split(","))
        ax.text(i * 20 + 10, j * 20 + 10, "%.1f" % v["median"], ha="center", va="center", fontsize=7,
                color="white" if v["median"] > 5 else "#191919")
    ax.set_title("%s" % ("4 Dec night" if k == "night" else "5 Dec (e26)"), fontsize=9)
    ax.set_xlabel("x (cm)")
    ax.grid(False)
axs[0].set_ylabel("y (cm)")
fig.colorbar(im, ax=axs, shrink=0.8, label="median |overhead - side| (cm)")
fig.suptitle("How far apart the two cameras put the same robot, by board square\n"
             "Source: bridge/track.csv 'cams' (both cameras' spot in the same picture); squares with 30+ pictures",
             fontsize=9, x=0.02, ha="left")
fig.savefig(os.path.join(OUT, "area-audit-problem-chart-camera-disagreement-map.png"), dpi=110, bbox_inches="tight")
plt.close(fig)

R["version"] = VERSION
print(json.dumps(R, indent=1, default=str))
