#!/usr/bin/env python3
"""(e24b) The report's three charts, from this folder's own result files.

    charts.py [OUT_DIR]        default: this folder

  step_time_and_stall_rule.png   step_times.json rows are not kept per step, so this one re-reads the run folders:
                                 charts.py --steps <run folders...> first writes step_rows.json (python3 -I)
  heading_check_replay.png       heading_replay.json
  acceptance_runs.png            acceptance/runs.jsonl
Colours: blue = e24b, orange = e24 (checked with the dataviz validator: colour-blind separation 26, both over 3:1 on
white); the two are also told apart by marker shape. Every chart says what it measures and where the data is from.
Changelog
  2026-12-04e24b  first version.
"""
import json, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
BLUE, ORANGE, GREY, INK, MUTED = "#257de0", "#f47230", "#b8bcc4", "#191919", "#666666"

if len(sys.argv) > 1 and sys.argv[1] == "--steps":
    sys.path.insert(0, HERE)
    import step_times as ST
    rows = []
    for f in sys.argv[2:]:
        rows += ST.run_steps(f)
    json.dump([[r["type"], r["planned_s"], r["actual_s"]] for r in rows], open(os.path.join(HERE, "step_rows.json"), "w"))
    print(len(rows), "steps")
    sys.exit(0)

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
OUT = sys.argv[1] if len(sys.argv) > 1 else HERE
plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False, "axes.edgecolor": "#9aa0a8",
                     "axes.labelcolor": INK, "xtick.color": MUTED, "ytick.color": MUTED, "font.family": "DejaVu Sans"})


def src(fig, text):
    import textwrap
    w = int(fig.get_figwidth() * 18)
    text = "\n".join("\n".join(textwrap.wrap(part, w)) for part in text.split("\n"))
    fig.text(0.01, 0.01, text, fontsize=7.5, color=MUTED, ha="left", va="bottom")


# ---------------------------------------------------------------- 1. step times and the stall rule
try:
    rows = json.load(open(os.path.join(HERE, "step_rows.json")))
    rep = json.load(open(os.path.join(HERE, "stall_replay30.json")))["rows"] + \
        json.load(open(os.path.join(HERE, "stall_replay23.json")))["rows"]
    fig, ax = plt.subplots(figsize=(9.2, 5.6))
    ax.scatter([r[1] for r in rows], [r[2] for r in rows], s=7, color=GREY, linewidths=0, label="a real step that finished (2,156)")
    xs = [0, 32]
    ax.plot(xs, [1.57 * x + 6.2 for x in xs], color=BLUE, lw=2, label="e24b: the wait before a step counts as overdue (plan x 1.57 + 6.2 s)")
    ax.plot(xs, [20, 20], color=ORANGE, lw=2, ls=(0, (5, 3)), label="e24: held again when no step finished for 20 s")
    held = [r for r in rep if r.get("step_planned_s") is not None and r.get("step_going_s") is not None and r["step_going_s"] <= 40]
    ax.scatter([r["step_planned_s"] for r in held], [r["step_going_s"] for r in held], s=58, marker="X", color=ORANGE,
               edgecolors="white", linewidths=0.8, zorder=5, label="a step in progress when the 20 s rule held the robot (%d)" % len(held))
    ax.set_xlabel("the plan's own time for the step (s)")
    ax.set_ylabel("how long the step took, or had been going when held (s)")
    ax.set_xlim(0, 32); ax.set_ylim(0, 60)
    ax.grid(color="#eceef1", lw=0.8); ax.set_axisbelow(True)
    ax.legend(frameon=False, fontsize=8.5, loc="upper left")
    ax.set_title("Step time against its plan, and where the two rules draw the line", loc="left", fontsize=12, color=INK)
    src(fig, "Measured: seconds from a step's start to its end. Source: coordinator.jsonl and plan_<n>.json of the 18 school runs of 23 and 30 Nov that drove (step_times.py, stall_replay.py).")
    fig.tight_layout(rect=(0, 0.06, 1, 1))
    fig.savefig(os.path.join(OUT, "step_time_and_stall_rule.png"), dpi=130)
    plt.close(fig)
except Exception as e:  # noqa: BLE001
    print("chart 1 not made:", e)

# ---------------------------------------------------------------- 2. the heading check on the real turns
try:
    d = json.load(open(os.path.join(HERE, "heading_replay.json")))
    fig, axs = plt.subplots(1, 2, figsize=(10.4, 5.2), sharex=True, sharey=True)
    for ax, key, name, tol, col, mk in ((axs[0], "before_e24_rows", "e24: tolerance 4.4 degrees", 4.4, ORANGE, "^"),
                                        (axs[1], "after_e24b_rows", "e24b: tolerance 5.3 degrees", 5.3, BLUE, "o")):
        rr = [r for r in d[key] if r["check"] and r["check"]["verdict"] in ("agreed", "disagree") and r["truth_deg"] is not None]
        ok = [r for r in rr if r["check"]["verdict"] == "agreed"]
        co = [r for r in rr if r["check"]["verdict"] == "disagree"]
        clip = lambda v: max(-14.5, min(14.5, v))      # noqa: E731
        ax.scatter([clip(r["truth_deg"]) for r in ok], [clip(r["check"]["d"]) for r in ok], s=9, color=GREY, linewidths=0,
                   label="the check agreed (%d turns)" % len(ok))
        ax.scatter([clip(r["truth_deg"]) for r in co], [clip(r["check"]["d"]) for r in co], s=34, marker=mk, color=col,
                   edgecolors="white", linewidths=0.7, zorder=4, label="the check would correct the heading (%d)" % len(co))
        for s_ in (-1, 1):
            ax.axhline(s_ * tol, color=col, lw=1.2, ls=(0, (4, 3)))
            ax.axvline(s_ * tol, color="#9aa0a8", lw=0.8, ls=(0, (2, 3)))
        ax.plot([-15, 15], [-15, 15], color="#d5d8dd", lw=0.8, zorder=0)
        n_false = sum(1 for r in co if not (abs(r["truth_deg"]) > tol and r["truth_deg"] * r["check"]["d"] > 0))
        ax.set_title("%s\n%d corrections, %d of them of a heading that was right" % (name, len(co), n_false), loc="left", fontsize=10.5, color=INK)
        ax.set_xlim(-15, 15); ax.set_ylim(-15, 15)
        ax.set_xlabel("true difference, camera minus own heading (degrees)")
        ax.grid(color="#eceef1", lw=0.8); ax.set_axisbelow(True)
        ax.legend(frameon=False, fontsize=8.5, loc="upper left")
    axs[0].set_ylabel("what the check read after the turn (degrees)")
    fig.suptitle("The heading check after a turn, replayed on the real turns of 23 and 30 Nov", x=0.01, ha="left", fontsize=12, color=INK)
    src(fig, "Measured: camera heading minus the robot's own heading, per finished turn; points beyond 14.5 degrees are drawn at the frame (the 21 to 50 degree ones). True difference: the median over the pictures taken after the turn.\nSource: bridge/fixes.csv, bridge/detect_times.csv, follow.csv and coordinator.jsonl of the school runs of 23 and 30 Nov (heading_replay.py, heading_replay.json).")
    fig.tight_layout(rect=(0, 0.10, 1, 0.95))
    fig.savefig(os.path.join(OUT, "heading_check_replay.png"), dpi=130)
    plt.close(fig)
except Exception as e:  # noqa: BLE001
    print("chart 2 not made:", e)

# ---------------------------------------------------------------- 3. the acceptance runs
try:
    rows = [json.loads(l) for l in open(os.path.join(HERE, "acceptance", "runs.jsonl"))]
    order = ["four", "twenty", "crossed", "nr", "n9", "n11", "yaw"]
    words = {"four": "4 + 4", "twenty": "20 + 20", "crossed": "20 + 20 crossed", "nr": "stops pushed\noff their points",
             "n9": "restart, then\nlong legs", "n11": "30 s stops,\nrestart mid-stop", "yaw": "gyro jump"}
    fig, axs = plt.subplots(2, 1, figsize=(10.2, 6.6), sharex=True, gridspec_kw={"height_ratios": [1, 1.25]})
    xt, xl = [], []
    x = 0.0
    for case in order:
        seeds = sorted({r["seed"] for r in rows if r["case"] == case})
        if not seeds:
            continue
        x0 = x
        for seed in seeds:
            for code, col, mk, dx in (("before", ORANGE, "^", -0.16), ("after", BLUE, "o", 0.16)):
                for r in [q for q in rows if q["case"] == case and q["seed"] == seed and q["code"] == code]:
                    share = 100.0 * (r["reached"] or 0) / max(1, r["asked"] or 1)
                    axs[0].scatter([x + dx], [share], s=64, marker=mk, color=col, edgecolors="white", linewidths=0.8, zorder=3)
                    if share < 99.9:
                        axs[0].annotate("%s of %s" % (r["reached"], r["asked"]), (x + dx, share), textcoords="offset points",
                                        xytext=(0, -13 if share > 60 else 7), ha="center", fontsize=7.5, color=MUTED)
                    axs[1].scatter([x + dx], [r["duration_s"] or 0], s=64, marker=mk, color=col, edgecolors="white", linewidths=0.8, zorder=3)
                    n_h = r.get("held_again_nothing_moved_on") or 0
                    n_s = r.get("short_stops_credited") or 0
                    note = (" %d held again" % n_h if n_h else "") + (" %d short stops" % n_s if n_s else "")
                    if note:
                        axs[1].annotate(note.strip(), (x + dx, r["duration_s"] or 0), textcoords="offset points", xytext=(0, 8),
                                        ha="center", fontsize=7, color=INK, rotation=90, va="bottom")
            x += 1.0
        xt.append((x0 + x - 1.0) / 2.0); xl.append(words.get(case, case))
        x += 0.6
    for ax in axs:
        ax.grid(axis="y", color="#eceef1", lw=0.8); ax.set_axisbelow(True)
    axs[0].set_ylabel("points reached (% of asked)"); axs[0].set_ylim(0, 112)
    axs[1].set_ylabel("run time (s)"); axs[1].set_ylim(0, max([r["duration_s"] or 0 for r in rows] + [100]) * 1.35)
    axs[1].set_xticks(xt); axs[1].set_xticklabels(xl, fontsize=8.5, color=INK)
    axs[0].scatter([], [], s=64, marker="^", color=ORANGE, label="before (e24, 453e81c)")
    axs[0].scatter([], [], s=64, marker="o", color=BLUE, label="after (e24b); every mark at 100 % reached all its points")
    axs[0].legend(frameon=False, fontsize=8.5, loc="lower right", ncol=2)
    axs[0].set_title("Every acceptance run: points reached and run time, before and after (one pair of marks per seed)", loc="left", fontsize=12, color=INK)
    src(fig, "Measured: points a robot truly stopped at (the simulator's own positions) of the points asked, and the run's length. Source: %d simulator runs on the school stand-in, acceptance/runs.jsonl (run_case.py, acceptance_table.py)." % len(rows))
    fig.tight_layout(rect=(0, 0.06, 1, 1))
    fig.savefig(os.path.join(OUT, "acceptance_runs.png"), dpi=130)
    plt.close(fig)
except Exception as e:  # noqa: BLE001
    print("chart 3 not made:", e)
