#!/usr/bin/env python3
"""Ground truth by tape, the analysis (MIRLT, 2026-12-04): reads what tools/groundtruth/gt_run.py saved and writes
results.md, results.json and two charts.

    python3 tools/groundtruth/gt_analyze.py logs/20261205-101500-groundtruth-umbmark
    python3 tools/groundtruth/gt_analyze.py <session> <session> ... [--out docs/results/ground-truth/2026-12-05]
Several sessions are pooled (runs of the same robot, test and mode count together), so runs added later in a second
session sharpen the same answer.

Version / changelog
  gt_analyze-2026-12-04a   first version: the 100 cm table (tape / robot's odometry / camera), UMBmark per robot and
                           mode (centres of gravity, E_max,syst, alpha, beta, E_b, E_d; their gyro reading), the
                           camera's own reading of each run from the saved pictures when there are any, two charts.

What it works out
  tape100   per run: the tape's distance, the robot's own (odometry) distance, the camera's distance (first and last
            still picture of the run through the overhead calibration). Then who is off against the tape, in percent,
            and the wheel_scale that would make the odometry agree with the tape.
  umbmark   per run: epsilon = where the tape found the robot - where the robot believed it was (mark frame, cm).
            Per robot and direction: the centre of gravity of the epsilons. Then gt_math.umbmark().
The camera is never used to compute a tape result; it is a third column beside it.
"""
import argparse
import csv
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.dirname(HERE)
REPO = os.path.dirname(TOOLS)
for p in (HERE, TOOLS, os.path.join(TOOLS, "experiment"), os.path.join(TOOLS, "live")):
    if p not in sys.path:
        sys.path.insert(0, p)

import gt_math as M   # noqa: E402

VERSION = "gt_analyze-2026-12-04a"
ROBOT_TOP_CM = 3.7        # the height the camera sees a robot at (tools/experiment/e02_camera.py ROBOT_TOP_CM)
BG_FRAMES = 15            # [chosen] pictures spread over a run whose median is the empty board. DOE: no
RESOLVED_SE = 2.0         # a centre of gravity counts as "resolved" when it is at least 2 standard errors from zero
                          # (the usual ~95 % reading); not a tuned number. DOE: no
# categorical colours in fixed order (blue, orange, aqua), ink for text
C1, C2, C3, INK, GRID = "#257de0", "#f47230", "#00b894", "#1f1f1f", "#d9d9d9"


def fnum(v):
    try:
        f = float(v)
        return f if math.isfinite(f) else None
    except (TypeError, ValueError):
        return None


def mean(v):
    v = [q for q in v if q is not None]
    return sum(v) / len(v) if v else None


def sd(v):
    v = [q for q in v if q is not None]
    if len(v) < 2:
        return None
    m = mean(v)
    return math.sqrt(sum((q - m) ** 2 for q in v) / (len(v) - 1))


def fmt(v, nd=2, plus=False):
    if v is None or (isinstance(v, float) and not math.isfinite(v)):
        return "-"
    return ("%+.*f" if plus else "%.*f") % (nd, v)


def pct(v):
    return "-" if v is None else "%+.2f %%" % v


def load(sessions):
    rows, infos = [], []
    for s in sessions:
        p = os.path.join(s, "gt_runs.csv")
        if not os.path.exists(p):
            print("No gt_runs.csv in %s (skipped)" % s)
            continue
        info = {}
        try:
            info = json.load(open(os.path.join(s, "gt_session.json")))
        except (OSError, ValueError):
            pass
        infos.append(info)
        for r in csv.DictReader(open(p)):
            r["_dir"] = s
            r["_info"] = info
            rows.append(r)
    return rows, infos


# ------------------------------------------------------------------------------------------------ the camera's reading
def camera_run(row):
    """The camera's own reading of one run from its saved pictures: dict(start, end, leg1) floor points in cm (the
    robot's top through the overhead calibration), or dict(why=...) when it cannot be read. Method: the median of
    pictures spread over the run is the empty board (the robot stands in no one place for half the run); the robot in
    a picture is the largest patch that differs from it."""
    fr = row.get("frames") or ""
    d = os.path.join(row["_dir"], fr)
    cal = os.path.join(row["_dir"], "camera_calib.json")
    if not fr or not os.path.isdir(d):
        return dict(why="no pictures saved")
    if not os.path.exists(cal):
        return dict(why="no camera calibration in the session")
    try:
        import cv2
        import numpy as np
        import e02_camera as CAM
        cam = CAM.load_camera(cal)
    except Exception as e:  # noqa: BLE001
        return dict(why="camera tools not available (%s)" % e)
    fl = list(csv.DictReader(open(os.path.join(d, "frames.csv"))))
    if len(fl) < 6:
        return dict(why="too few pictures (%d)" % len(fl))

    def grey(i):
        im = cv2.imread(os.path.join(d, fl[i]["file"]), cv2.IMREAD_GRAYSCALE)
        return None if im is None else cv2.GaussianBlur(im, (5, 5), 0).astype(np.float32)
    idx = sorted(set(int(round(k)) for k in np.linspace(0, len(fl) - 1, BG_FRAMES)))
    stack = [g for g in (grey(i) for i in idx) if g is not None]
    if len(stack) < 5:
        return dict(why="pictures could not be read")
    bg = np.median(np.stack(stack), axis=0)
    noise = float(np.median([np.median(np.abs(g - bg)) for g in stack])) + 1.0

    def spot(i):
        g = grey(i)
        if g is None:
            return None
        diff = np.abs(g - bg)
        mask = (diff > max(12.0, 8.0 * noise)).astype(np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        n, lab, stats, cen = cv2.connectedComponentsWithStats(mask, 8)
        if n < 2:
            return None
        k = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        if stats[k, cv2.CC_STAT_AREA] < 25:
            return None
        ys, xs = np.nonzero(lab == k)
        w = diff[ys, xs]
        u, v = float((xs * w).sum() / w.sum()), float((ys * w).sum() / w.sum())
        x, y = cam.to_floor(u, v, ROBOT_TOP_CM)[:2]
        return float(x), float(y)

    def avg(ids):
        pts = [p for p in (spot(i) for i in ids) if p is not None]
        return (mean([p[0] for p in pts]), mean([p[1] for p in pts])) if pts else None
    out = dict(start=avg([0, 1]), end=avg([len(fl) - 2, len(fl) - 1]))
    legs = os.path.join(d, "legs.csv")
    if os.path.exists(legs):
        lg = list(csv.DictReader(open(legs)))
        if lg:
            t1 = float(lg[0]["t"])
            i1 = min(range(len(fl)), key=lambda i: abs(float(fl[i]["t_arrived"]) - t1))
            out["leg1"] = spot(i1)
    if out["start"] is None or out["end"] is None:
        return dict(why="the robot was not found in the first or last picture")
    return out


def camera_numbers(row):
    """(distance for tape100) or (x, y in the mark frame for umbmark), or None, and a reason."""
    c = camera_run(row)
    if "why" in c:
        return None, c["why"]
    s, e = c["start"], c["end"]
    if row["test"] == "tape100":
        return (math.hypot(e[0] - s[0], e[1] - s[1]),), ""
    l1 = c.get("leg1")
    if l1 is None or math.hypot(l1[0] - s[0], l1[1] - s[1]) < 5:
        return None, "the first side's direction was not seen"
    fx, fy = l1[0] - s[0], l1[1] - s[1]
    n = math.hypot(fx, fy)
    fx, fy = fx / n, fy / n
    rx, ry = e[0] - s[0], e[1] - s[1]
    return (rx * fx + ry * fy, -rx * fy + ry * fx), ""


# ------------------------------------------------------------------------------------------------ the two tests
def analyse(rows, use_camera=True):
    res = dict(version=VERSION, math_version=M.VERSION, tape100=[], umbmark=[], runs=dict(all=len(rows)))
    good = [r for r in rows if str(r.get("valid")) == "1"]
    res["runs"]["valid"] = len(good)
    res["runs"]["not_counted"] = [dict(robot=r["robot"], test=r["test"], run=r["run"], result=r["result"], note=r.get("note", ""))
                                  for r in rows if str(r.get("valid")) != "1"]
    cam_why = set()
    for r in good:
        r["_cam"] = None
        if use_camera:
            r["_cam"], why = camera_numbers(r)
            if why:
                cam_why.add(why)
    res["camera_note"] = "; ".join(sorted(cam_why))
    keys = sorted(set((r["test"], r["robot"], r["mode"]) for r in good))
    for test, robot, mode in keys:
        rs = [r for r in good if (r["test"], r["robot"], r["mode"]) == (test, robot, mode)]
        if test == "tape100":
            runs = []
            for r in rs:
                tape, own = fnum(r["meas_x"]), fnum(r["own_x"])
                cam = r["_cam"][0] if r["_cam"] else None
                runs.append(dict(run=int(r["run"]), cmd=fnum(r["cmd_cm"]), tape=tape, own=own, camera=cam,
                                 heading=fnum(r["meas_th"]), session=r["session"]))
            tape, own, cam = mean([q["tape"] for q in runs]), mean([q["own"] for q in runs]), mean([q["camera"] for q in runs])
            ws = fnum(rs[0].get("wheel_scale")) or 1.0
            out = dict(robot=robot, mode=mode, n=len(runs), runs=runs, cmd=runs[0]["cmd"], tape_mean=tape,
                       tape_sd=sd([q["tape"] for q in runs]), own_mean=own, own_sd=sd([q["own"] for q in runs]),
                       camera_mean=cam, camera_sd=sd([q["camera"] for q in runs]),
                       camera_n=sum(1 for q in runs if q["camera"] is not None), wheel_scale_now=ws,
                       firmware=rs[0].get("firmware", ""))
            if tape and own:
                out["own_vs_tape_pct"] = 100.0 * (own - tape) / tape
                out["wheel_scale_tape"] = ws * tape / own
            if tape and cam:
                out["camera_vs_tape_pct"] = 100.0 * (cam - tape) / tape
            if own and cam:
                out["own_vs_camera_pct"] = 100.0 * (own - cam) / cam
            res["tape100"].append(out)
        else:
            side = fnum(rs[0]["side_cm"])
            pts = dict(cw=[], ccw=[])
            ret = dict(cw=[], ccw=[])
            cams = dict(cw=[], ccw=[])
            heads = dict(cw=[], ccw=[])
            secs = []
            for r in rs:
                mx, my, ox, oy = fnum(r["meas_x"]), fnum(r["meas_y"]), fnum(r["own_x"]) or 0.0, fnum(r["own_y"]) or 0.0
                pts[r["direction"]].append((mx - ox, my - oy))
                ret[r["direction"]].append((mx, my))
                heads[r["direction"]].append((fnum(r["meas_th"]) or 0.0) - (fnum(r["own_th"]) or 0.0))
                if r["_cam"]:
                    cams[r["direction"]].append(r["_cam"])
                if fnum(r["t_start"]) and fnum(r["t_end"]):
                    secs.append(fnum(r["t_end"]) - fnum(r["t_start"]))
            u = M.umbmark(pts["cw"], pts["ccw"], side, M.WHEELBASE_CM)
            u.update(robot=robot, mode=mode, points=pts, returns=ret, firmware=rs[0].get("firmware", ""),
                     heading_cw=mean(heads["cw"]), heading_ccw=mean(heads["ccw"]),
                     gyro_scale_now=fnum(rs[0].get("gyro_scale")) or 1.0, wheel_scale_now=fnum(rs[0].get("wheel_scale")) or 1.0,
                     camera=dict(cw=M.cluster(cams["cw"]) if cams["cw"] else None,
                                 ccw=M.cluster(cams["ccw"]) if cams["ccw"] else None),
                     camera_points=cams, seconds_per_run=mean(secs))
            if "alpha_deg" in u:
                ses = [c["se"] for c in (u["cw"], u["ccw"]) if c["se"] is not None and math.isfinite(c["se"])]
                u["se_max"] = max(ses) if ses else None
                u["resolved"] = bool(ses) and u["e_max_syst"] >= RESOLVED_SE * max(ses)
                if mode == "gyro":
                    u["gyro_scale_tape"] = u["gyro_scale_now"] * u["gyro_scale_factor"]
                    if u["seconds_per_run"]:
                        u["drift_dps"] = u["beta_deg"] / (u["seconds_per_run"] / 4.0)
            res["umbmark"].append(u)
    return res


# ------------------------------------------------------------------------------------------------ charts
def charts(res, out):
    made = {}
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except Exception as e:  # noqa: BLE001
        print("No charts (matplotlib: %s)" % e)
        return made
    plt.rcParams.update({"font.size": 10, "axes.edgecolor": "#8a8a8a", "axes.labelcolor": INK, "text.color": INK,
                         "xtick.color": INK, "ytick.color": INK, "axes.spines.top": False, "axes.spines.right": False})
    um = [u for u in res["umbmark"] if "alpha_deg" in u or u["cw"]["n"] or u["ccw"]["n"]]
    if um:
        n = len(um)
        fig, axs = plt.subplots(1, n, figsize=(4.6 * n + 0.6, 5.9), squeeze=False)
        for ax, u in zip(axs[0], um):
            lim = 1.0
            for k in ("cw", "ccw"):
                for q in u["points"][k]:
                    lim = max(lim, abs(q[0]), abs(q[1]))
            lim = math.ceil(lim * 1.3)
            ax.axhline(0, color="#8a8a8a", lw=1, zorder=0)
            ax.axvline(0, color="#8a8a8a", lw=1, zorder=0)
            for k, col, lab, mk in (("cw", C1, "clockwise (right turns)", "o"), ("ccw", C2, "counter-clockwise (left turns)", "s")):
                p = u["points"][k]
                if not p:
                    continue
                # x on the chart = to the robot's RIGHT (-y), y on the chart = ahead (+x): as Nick sees it from behind
                ax.scatter([-q[1] for q in p], [q[0] for q in p], s=46, color=col, marker=mk, edgecolor="white",
                           linewidth=1.2, label="%s, %d runs" % (lab, len(p)), zorder=3)
                c = u[k]
                ax.scatter([-c["y"]], [c["x"]], s=260, marker="+", color=col, linewidth=2.2, zorder=4)
            ax.scatter([], [], s=120, marker="+", color=INK, linewidth=2, label="cross = the average of that direction's runs")
            ax.set_xlim(-lim, lim)
            ax.set_ylim(-lim, lim)
            ax.set_aspect("equal")
            ax.grid(color=GRID, lw=0.5)
            ax.set_xlabel("cm to the right of where the robot believed it was")
            ax.set_ylabel("cm ahead of where the robot believed it was")
            ax.set_title("%s (%s turns)" % (u["robot"], "gyro" if u["mode"] == "gyro" else "wheel-only"), fontsize=11, loc="left")
            ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.17), frameon=False, fontsize=8.5)
        fig.suptitle("UMBmark: where the tape measure found each robot after a %g cm square, against its own belief"
                     % um[0]["side"], fontsize=11.5, x=0.01, y=0.985, ha="left")
        fig.text(0.01, 0.905, "Measured: tape-measured end position minus the robot's own end pose, cm. "
                             "Source: gt_runs.csv (tools/groundtruth/gt_run.py).", fontsize=8, color="#555555")
        fig.tight_layout(rect=(0, 0, 1, 0.90))
        p = os.path.join(out, "umbmark_clusters.png")
        fig.savefig(p, dpi=110, bbox_inches="tight")
        plt.close(fig)
        made["umbmark"] = p
    tp = res["tape100"]
    if tp:
        n = len(tp)
        fig, axs = plt.subplots(1, n, figsize=(5.6 * n + 0.8, 4.8), squeeze=False)
        for ax, t in zip(axs[0], tp):
            xs = [q["run"] for q in t["runs"]]
            ax.axhline(t["cmd"], color="#8a8a8a", lw=1, ls=(0, (4, 3)), zorder=1)
            ax.annotate("asked for: %g cm" % t["cmd"], (max(xs) + 0.38, t["cmd"]), textcoords="offset points",
                        xytext=(0, -11), fontsize=8.5, ha="right")
            for key, col, lab, mk in (("tape", C1, "tape measure", "o"), ("own", C2, "robot's own odometry", "s"),
                                      ("camera", C3, "overhead camera", "^")):
                v = [(q["run"], q[key]) for q in t["runs"] if q[key] is not None]
                if v:
                    ax.plot([a for a, _ in v], [b for _, b in v], color=col, lw=2, marker=mk, ms=8, mec="white", mew=1.2,
                            label=lab, zorder=3)
            ax.set_xticks(xs)
            ax.set_xlim(min(xs) - 0.4, max(xs) + 0.4)
            ax.grid(axis="y", color=GRID, lw=0.5)
            ax.set_xlabel("run")
            ax.set_ylabel("distance travelled, cm")
            ax.set_title("%s (%s)" % (t["robot"], "gyro-held drive" if t["mode"] == "gyro" else "wheel-only drive"),
                         fontsize=11, loc="left")
            ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.16), ncol=3, frameon=False, fontsize=8.5)
        fig.suptitle("100 cm straight drive: the same runs by three measures", fontsize=11.5, x=0.01, y=0.985, ha="left")
        fig.text(0.01, 0.885, "Measured: distance travelled per run, cm.\nSource: gt_runs.csv (tape typed by Nick; odometry "
                             "from the robot's records; camera from the run's pictures).", fontsize=8, color="#555555")
        fig.tight_layout(rect=(0, 0, 1, 0.88))
        p = os.path.join(out, "tape100_runs.png")
        fig.savefig(p, dpi=110, bbox_inches="tight")
        plt.close(fig)
        made["tape100"] = p
    return made


# ------------------------------------------------------------------------------------------------ the write-up
def write_md(res, infos, made, out, sessions):
    L = []
    w = L.append
    dry = any(i.get("dry") for i in infos)
    w("# Ground truth by tape measure: results")
    w("")
    if dry:
        w("**PRACTICE DATA: simulated robots and a simulated tape measure. Not a result.**")
        w("")
    w("Sessions: %s. Analysis %s, arithmetic %s." % (", ".join("`%s`" % os.path.basename(s.rstrip("/")) for s in sessions),
                                                 VERSION, M.VERSION))
    w("%d runs measured, %d did not count." % (res["runs"]["valid"], res["runs"]["all"] - res["runs"]["valid"]))
    w("")
    w("## Premise")
    w("")
    w("The instructor asked for ground truth that the cameras did not measure. A tape measure is that: Nick measured "
      "where each robot stopped; nothing below uses a camera to get a tape number. The camera's own reading of the "
      "same runs is shown beside it where pictures were saved.")
    w("")
    w("## Data")
    w("")
    if res["tape100"]:
        w("### 100 cm straight drive")
        w("")
        w("| Robot | Drive | Runs | Tape, cm (mean ± SD) | Robot's odometry, cm | Camera, cm | Odometry vs tape | Camera vs tape | Odometry vs camera |")
        w("|---|---|---|---|---|---|---|---|---|")
        for t in res["tape100"]:
            w("| %s | %s | %d | %s ± %s | %s ± %s | %s | %s | %s | %s |" % (
                t["robot"], "gyro-held" if t["mode"] == "gyro" else "wheel-only", t["n"], fmt(t["tape_mean"]), fmt(t["tape_sd"]),
                fmt(t["own_mean"]), fmt(t["own_sd"]),
                ("%s ± %s (%d runs)" % (fmt(t["camera_mean"]), fmt(t["camera_sd"]), t["camera_n"])) if t["camera_mean"] else "-",
                pct(t.get("own_vs_tape_pct")), pct(t.get("camera_vs_tape_pct")), pct(t.get("own_vs_camera_pct"))))
        w("")
        w("<sub>SD (standard deviation): how much the runs differ from one another; about two thirds of runs fall within "
          "one SD of the mean. \"Odometry vs tape +1 %\" means the robot believed it drove 1 % further than it did.</sub>")
        w("")
        if "tape100" in made:
            w("![100 cm runs by tape, odometry and camera](%s)" % os.path.basename(made["tape100"]))
            w("")
            w("Each run's distance by the tape measure, by the robot's own wheel count and, where pictures were saved, "
              "by the camera; the dashed line is the 100 cm asked for.")
            w("")
    if res["umbmark"]:
        w("### UMBmark squares")
        w("")
        w("| Robot | Turns | Runs cw / ccw | Centre cw (x, y) cm | Centre ccw (x, y) cm | E_max,syst cm | Spread cm | alpha deg | beta deg | E_b | E_d |")
        w("|---|---|---|---|---|---|---|---|---|---|---|")
        for u in res["umbmark"]:
            w("| %s | %s | %d / %d | %s, %s | %s, %s | %s | %s | %s (y: %s) | %s (y: %s) | %s | %s |" % (
                u["robot"], "gyro" if u["mode"] == "gyro" else "wheel-only", u["cw"]["n"], u["ccw"]["n"],
                fmt(u["cw"]["x"], 2, True), fmt(u["cw"]["y"], 2, True), fmt(u["ccw"]["x"], 2, True), fmt(u["ccw"]["y"], 2, True),
                fmt(u.get("e_max_syst")), fmt(max([c["spread"] for c in (u["cw"], u["ccw"]) if c["n"]] or [float("nan")])),
                fmt(u.get("alpha_deg"), 2, True), fmt(u.get("alpha_y_deg"), 2, True), fmt(u.get("beta_deg"), 2, True),
                fmt(u.get("beta_y_deg"), 2, True), fmt(u.get("e_b"), 4), fmt(u.get("e_d"), 4)))
        w("")
        w("<sub>x = ahead of the start, y = to its left, in cm; each point is the tape's position minus the robot's own "
          "end pose. **Centre** (centre of gravity): the average end point of the runs driven one way. **E_max,syst**: the "
          "larger of the two centres' distances from zero, Borenstein's one-number measure of repeatable (systematic) "
          "error. **Spread**: the furthest any one run lies from its centre, the non-repeatable part. **alpha**: the "
          "heading error made at every corner (positive = it turns too little); **beta**: the heading picked up along "
          "every side (positive = it bends left); each is worked out from the x values and again from the y values (in "
          "brackets), and the two should agree. **E_b** = real / nominal wheelbase = 90 / (90 - alpha); **E_d** = right / "
          "left wheel diameter. With gyro turns E_b and E_d are not wheel numbers: see the next table.</sub>")
        w("")
        gy = [u for u in res["umbmark"] if u["mode"] == "gyro" and "alpha_deg" in u]
        if gy:
            w("With the turns made on the gyro, the same two numbers read as gyro errors:")
            w("")
            w("| Robot | gyro_scale now | Real turn per 90 deg asked | gyro_scale the tape suggests | Drift along the sides, deg/s | Centres resolved? |")
            w("|---|---|---|---|---|---|")
            for u in gy:
                w("| %s | %s | %s deg | %s | %s | %s |" % (
                    u["robot"], fmt(u["gyro_scale_now"], 3), fmt(90.0 - u["alpha_deg"], 2), fmt(u.get("gyro_scale_tape"), 4),
                    fmt(u.get("drift_dps"), 3, True),
                    "yes" if u.get("resolved") else "no: %s cm against a standard error of %s cm; more runs each way would settle it"
                    % (fmt(u.get("e_max_syst")), fmt(u.get("se_max")))))
            w("")
            w("<sub>Standard error: the spread of the runs divided by the square root of how many there were; a centre "
              "less than two standard errors from zero could be chance.</sub>")
            w("")
        wh = [u for u in res["umbmark"] if u["mode"] == "wheels" and "alpha_deg" in u]
        if wh:
            w("With wheel-only turns (Borenstein's own conditions) they are wheel numbers:")
            w("")
            w("| Robot | Real wheelbase, cm (nominal %.1f) | Right / left wheel diameter | Centres resolved? |" % M.WHEELBASE_CM)
            w("|---|---|---|---|")
            for u in wh:
                w("| %s | %s | %s | %s |" % (u["robot"], fmt(u.get("wheelbase_real"), 2), fmt(u.get("e_d"), 4),
                                             "yes" if u.get("resolved") else "no (more runs each way)"))
            w("")
        cam = [u for u in res["umbmark"] if u["camera"]["cw"] or u["camera"]["ccw"]]
        if cam:
            w("The camera's reading of where each robot ended against where it started (not against its belief):")
            w("")
            w("| Robot | Turns | Tape, centre cw (x, y) | Camera, centre cw | Tape, centre ccw | Camera, centre ccw |")
            w("|---|---|---|---|---|---|")
            for u in cam:
                tc, tcc = M.cluster(u["returns"]["cw"]), M.cluster(u["returns"]["ccw"])
                cc, ccc = u["camera"]["cw"], u["camera"]["ccw"]
                w("| %s | %s | %s, %s | %s | %s, %s | %s |" % (
                    u["robot"], u["mode"], fmt(tc["x"], 2, True), fmt(tc["y"], 2, True),
                    ("%s, %s" % (fmt(cc["x"], 2, True), fmt(cc["y"], 2, True))) if cc else "-",
                    fmt(tcc["x"], 2, True), fmt(tcc["y"], 2, True),
                    ("%s, %s" % (fmt(ccc["x"], 2, True), fmt(ccc["y"], 2, True))) if ccc else "-"))
            w("")
        if "umbmark" in made:
            w("![UMBmark end-point clusters](%s)" % os.path.basename(made["umbmark"]))
            w("")
            w("Each dot is one square: how far from its own belief the tape found the robot; the two colours are the two "
              "directions and the crosses their averages.")
            w("")
    if res.get("camera_note"):
        w("Camera column: %s." % res["camera_note"])
        w("")
    if res["runs"]["not_counted"]:
        w("Runs that did not count: " + "; ".join("%s %s run %s (%s%s)" % (
            q["robot"], q["test"], q["run"], q["result"], (": " + q["note"]) if q["note"] else "") for q in res["runs"]["not_counted"]) + ".")
        w("")
    w("## Conclusion")
    w("")
    w("_Worked out by the analysis program from the numbers above (its reading, not yet the team's)._")
    w("")
    for t in res["tape100"]:
        if t.get("own_vs_tape_pct") is None:
            continue
        s = "- **%s, 100 cm:** the tape says %s cm; the robot's odometry says %s cm (%s %%)" % (
            t["robot"], fmt(t["tape_mean"], 1), fmt(t["own_mean"], 1), fmt(t["own_vs_tape_pct"], 1, True))
        if t.get("camera_vs_tape_pct") is not None:
            s += "; the camera says %s cm (%s %%). Of the wheel-against-camera difference (%s %%), the tape puts %s %% on the " \
                 "wheels and %s %% on the camera" % (fmt(t["camera_mean"], 1), fmt(t["camera_vs_tape_pct"], 1, True),
                                                    fmt(t.get("own_vs_camera_pct"), 1, True), fmt(t["own_vs_tape_pct"], 1, True),
                                                    fmt(t["camera_vs_tape_pct"], 1, True))
        s += ". A wheel_scale of %s (now %s) would make its odometry agree with the tape." % (
            fmt(t.get("wheel_scale_tape"), 4), fmt(t["wheel_scale_now"], 3))
        w(s)
    for u in res["umbmark"]:
        if "alpha_deg" not in u:
            w("- **%s, squares (%s):** only one direction was measured; both are needed." % (u["robot"], u["mode"]))
            continue
        if u["mode"] == "gyro":
            w("- **%s, squares on the gyro:** repeatable error E_max,syst %s cm after a %g cm square. It turns %s deg for "
              "every 90 asked (gyro scale), and picks up %s deg along each side (drift). %s" % (
                  u["robot"], fmt(u["e_max_syst"], 1), u["side"], fmt(90 - u["alpha_deg"], 1), fmt(u["beta_deg"], 2, True),
                  "" if u.get("resolved") else "The centres are not yet clear of chance: more runs."))
        else:
            w("- **%s, squares on the wheels alone:** E_max,syst %s cm; wheelbase %s cm against %.1f nominal (E_b %s); "
              "right wheel %s x the left (E_d). %s" % (
                  u["robot"], fmt(u["e_max_syst"], 1), fmt(u["wheelbase_real"], 2), M.WHEELBASE_CM, fmt(u["e_b"], 4),
                  fmt(u["e_d"], 4), "" if u.get("resolved") else "The centres are not yet clear of chance: more runs."))
    w("")
    w("## What's next")
    w("")
    w("- Nick and the team read the numbers above and decide whether any correction (wheel_scale, gyro_scale) is saved "
      "on a robot; nothing was changed on the robots by this test.")
    w("- A correction that is saved is checked by repeating the same runs: E_max,syst should fall.")
    w("")
    w("## Sweep 1: new tests that may now be needed")
    w("")
    w("- The same squares after any saved correction (the before / after is Borenstein's proof that it worked).")
    w("- Wheel-only squares on the robots that only ran gyro squares, if their wheel numbers matter for the report.")
    w("- The 100 cm drive at 5 and 13 cm/s if wheel error against speed is wanted by tape (a designed experiment).")
    w("- The same tests on the school table (another surface: tyre slip differs).")
    w("")
    w("## Sweep 2: possible inaccuracies in what this relied on")
    w("")
    w("- **The tape readings** are to about 1 mm by hand; three readings give the pose. A robot that was not flat "
      "against the tape at the start shifts every reading of that run (the start heading does not change a square's "
      "return position, the start position does, one for one).")
    w("- **Body size 9.5 x 9.5 cm** (assumed from the fleet's maps, not re-measured): it enters the heading (corner "
      "difference / width) and the few-mm step from the corner to the robot's middle. Next step if wrong: measure the "
      "body, rerun this analysis with the right numbers (the typed readings are kept).")
    w("- **The robot's middle is taken as the mid-point between its wheels** (assumed). If the axle sits ahead or behind, "
      "a turned robot's middle shifts by that offset x the sine of its turn.")
    w("- **Nominal wheelbase %.1f cm** (data sheet). E_b is a ratio and does not depend on it; E_d does, weakly." % M.WHEELBASE_CM)
    w("- **alpha and beta assume small angles and only two error sources.** When the x and y versions differ by more "
      "than their scatter, something else is acting (slip at the corners, a caster effect, the surface).")
    w("- **Gyro squares do not show wheel errors**: the heading is held on the gyro along every side, so unequal wheels "
      "are steered out. Their beta is gyro drift (deg/s x the time per side), not E_d.")
    w("- **That the library's rotate() uses the wheels alone** is our reading of the library; the TURN records' own "
      "wheel-counted and gyro-counted angles are both saved, so it can be checked from the data.")
    w("- **The camera column** uses the run's first and last still pictures and the overhead calibration at the robot's "
      "top (3.7 cm); the median of the run's pictures is taken as the empty board. It is a rough reading, not the "
      "fleet's tracker.")
    w("- **Chosen numbers** (each with whether a designed experiment should set it): square side rounded down to 5 cm "
      "(DOE no: bounded by the board and the clearance rule); speed 10 cm/s (DOE yes if error against speed is wanted); "
      "3 runs each way (DOE no: the standard error above says when more are needed); 2 pictures a second, 1 s / 1.5 s "
      "standing (DOE no).")
    w("")
    p = os.path.join(out, "results.md")
    open(p, "w").write("\n".join(L) + "\n")
    return p


def strip(o):
    if isinstance(o, dict):
        return {k: strip(v) for k, v in o.items() if not str(k).startswith("_")}
    if isinstance(o, (list, tuple)):
        return [strip(v) for v in o]
    if isinstance(o, float) and not math.isfinite(o):
        return None
    return o


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("sessions", nargs="+")
    ap.add_argument("--out", default="", help="where results.md, results.json and the charts go (default: the first session)")
    ap.add_argument("--no-camera", action="store_true", help="skip reading the saved pictures")
    a = ap.parse_args(argv)
    rows, infos = load(a.sessions)
    if not rows:
        print("No runs found.")
        return 1
    out = a.out or a.sessions[0]
    os.makedirs(out, exist_ok=True)
    res = analyse(rows, use_camera=not a.no_camera)
    made = charts(res, out)
    with open(os.path.join(out, "results.json"), "w") as f:
        json.dump(strip(res), f, indent=1)
    p = write_md(res, infos, made, out, a.sessions)
    print("")
    print("RESULTS (%s)" % p)
    for t in res["tape100"]:
        print("  %s 100 cm: tape %s cm, its odometry %s cm (%s %%)%s" % (
            t["robot"], fmt(t["tape_mean"], 1), fmt(t["own_mean"], 1), fmt(t.get("own_vs_tape_pct"), 1, True),
            (", camera %s cm (%s %%)" % (fmt(t["camera_mean"], 1), fmt(t.get("camera_vs_tape_pct"), 1, True))) if t["camera_mean"] else ""))
    for u in res["umbmark"]:
        if "alpha_deg" in u:
            print("  %s squares (%s): E_max,syst %s cm, alpha %s deg, beta %s deg%s" % (
                u["robot"], u["mode"], fmt(u["e_max_syst"], 1), fmt(u["alpha_deg"], 2, True), fmt(u["beta_deg"], 2, True),
                "" if u.get("resolved") else "  (not yet clear of chance: more runs each way)"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
