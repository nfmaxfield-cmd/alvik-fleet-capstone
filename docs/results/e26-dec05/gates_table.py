#!/usr/bin/env python3
# e26 gate table and charts from the simulator runs (tools/fleet/e26_gates.sh) and the horizon planner's runs.
# usage: python3 -I gates_table.py GATES_DIR HORIZON_DIR OUT_DIR      -> OUT_DIR/gates.md, OUT_DIR/gates.json, charts
# v1 2026-12-05: first version.
import glob, json, math, os, statistics as st, sys
G, H, OUT = sys.argv[1], sys.argv[2], sys.argv[3]
os.makedirs(OUT, exist_ok=True)


def load(sub, pat="*.json"):
    return [json.load(open(f)) for f in sorted(glob.glob(os.path.join(G, sub, pat)))]


def mean(v):
    v = [x for x in v if x is not None]
    return round(sum(v) / len(v), 2) if v else None


def night(rows, k):
    return mean([r["night"].get(k) for r in rows])


res = {}
for tag in ("before", "after"):
    rows = load(tag)
    if not rows:
        continue
    res[tag] = dict(
        n=len(rows), driving=night(rows, "driving_pct"), speed=night(rows, "speed_moving_med_cms"),
        pass_slow=night(rows, "pass_slowest2s_med_s"), pass_med=night(rows, "pass_med_s"),
        refused=night(rows, "refused_pct"), read_p90=night(rows, "read_age_p90_s"),
        fwd_p99=night(rows, "fwd_age_p99_s"), fwd_med=night(rows, "fwd_age_med_s"),
        seen_p99=night(rows, "seen_err_p99_cm"), blind_in=night(rows, "blind_inside_pct"),
        late_waited=sum(r["night"].get("late_waited", 0) for r in rows),
        late_slowed=sum(r["night"].get("late_slowed", 0) for r in rows),
        wd_cut=night(rows, "wd_cut_pct"), wd_scale=night(rows, "wd_scale"),
        idle=mean([r["stages_all"]["idle"] for r in rows]), held=mean([r["stages_all"]["held"] for r in rows]),
        rescue=mean([r["stages_all"]["self-rescue"] for r in rows]), turning=mean([r["stages_all"]["turning"] for r in rows]),
        contacts=sum(r["contacts"] for r in rows), falls=sum(r["falls"] for r in rows), hangs=sum(r["hangs"] for r in rows),
        longest_stand=max(r["night"].get("longest_stand_s", 0) for r in rows),
        stands=sum(r["night"].get("stands_over_5s", 0) for r in rows),
        zero_why={})
    for r in rows:
        for k, v in (r["night"].get("zero_why") or {}).items():
            res[tag]["zero_why"][k] = res[tag]["zero_why"].get(k, 0) + v


def hand(sub):
    rows = load(sub)
    out = {}
    for case in ("pair_hand", "carry_edge"):
        rs = [r for r in rows if r["case"] == case]
        if not rs:
            continue
        nt = []
        for r in rs:
            v = r.get("named_t") or {}
            nt += [x for x in v.values() if x is not None]
            nt += [None] * (len(r["sp"]["focus"]) if False else 0)
        out[case] = dict(n=len(rs), passed=sum(1 for r in rs if r["pass"]), wrong=sum(r["pose_set_wrong_n"] for r in rs),
                         falls=sum(r["falls"] for r in rs), recover=[r["recover_s"] for r in rs])
    return out


for sub in ("before-old", "after-old", "before-new", "after-new"):
    res["hand_" + sub] = hand(sub)


def g8(sub):
    out = {}
    for c in ("yaw25", "hdg100"):
        rs = load(sub, c + "*.json")
        cc = [((r["night"].get("inject") or {}).get("caught_cm")) for r in rs]
        out[c] = dict(n=len(rs), caught=cc, within=sum(1 for x in cc if x is not None and x <= (10.0 if c == "yaw25" else 5.0)))
    return out


for sub in ("g8before", "g8after", "g8afteron"):
    res[sub] = g8(sub)


def cases(sub, names):
    rows = [r for r in load(sub) if r["case"] in names or any(r["case"].startswith(n) for n in names)]
    out = {}
    for r in rows:
        o = out.setdefault(r["case"], dict(n=0, passed=0, falls=0, contacts=0, wrong=0, driving=[], why=[]))
        o["n"] += 1
        o["passed"] += 1 if r["pass"] else 0
        o["falls"] += r["falls"]
        o["contacts"] += r["contacts"]
        o["wrong"] += r.get("pose_set_wrong_n", 0)
        o["driving"].append(r["stages_all"]["driving"])
        o["why"].append(r["why"][:160])
    return out


res["regress_old"] = cases("after-old", ("tip_", "slow_pi", "pair_touch", "carried", "slid", "corner_noroom", "lost_long", "roam"))
res["regress_new"] = cases("after-new", ("pair_touch", "carried", "slid", "corner_noroom", "roam"))
res["slowpi_before"] = cases("before-old", ("slow_pi",))
hz = [json.load(open(f)) for f in sorted(glob.glob(os.path.join(H, "*.json")))]
res["horizon"] = hz
json.dump(res, open(os.path.join(OUT, "gates.json"), "w"), indent=1, default=str)
print(json.dumps({k: v for k, v in res.items() if k != "horizon"}, indent=1, default=str)[:6000])
for h in hz:
    print({k: h.get(k) for k in ("mode", "seed", "robots", "minutes", "driving_share", "speed_when_driving_cms", "conflicts",
                                 "closest_centres_cm", "goals_reached", "stop_err_cm_median", "stop_err_cm_p99",
                                 "cycle_cpu_ms_p99", "stall", "min_edge_centre_cm", "margin_cm", "moved_points")})

# charts
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
if "before" in res and "after" in res:
    fig, axes = plt.subplots(1, 3, figsize=(10, 3.4))
    b, a = load("before"), load("after")
    for ax, key, lab in ((axes[0], "driving_pct", "driving, % of robot-time"),
                         (axes[1], "speed_moving_med_cms", "speed when moving, cm/s (median)"),
                         (axes[2], "fwd_age_med_s", "fix age when forwarded, s (median)")):
        for i, (rows, name, col) in enumerate(((b, "e25b", "#9aa0a6"), (a, "e26", "#257de0"))):
            ys = [r["night"].get(key) for r in rows]
            ax.scatter([i] * len(ys), ys, color=col, s=36, zorder=3)
            ax.plot([i - 0.2, i + 0.2], [st.median(ys)] * 2, color=col, lw=2)
        ax.set_xticks([0, 1]); ax.set_xticklabels(["e25b", "e26"]); ax.set_title(lab, fontsize=9)
        ax.set_xlim(-0.6, 1.6)
        ax.grid(axis="y", color="#eeeeee")
    fig.text(0.01, 0.03, "Measured in the night simulator (the 4 Dec overnight run reproduced), 4 seeds x 30 min each; "
             "source: docs/results/e26-dec05/runs/gates", fontsize=8, color="#555555")
    fig.tight_layout(rect=(0, 0.09, 1, 1))
    fig.savefig(os.path.join(OUT, "night_before_after.png"), dpi=130)
    print("chart: night_before_after.png")
    if res["after"]["zero_why"]:
        fig, ax = plt.subplots(figsize=(7, 3.2))
        zw = sorted(res["after"]["zero_why"].items(), key=lambda kv: kv[1])[-10:]
        zb = res["before"]["zero_why"]
        ys = range(len(zw))
        ax.barh([y + 0.2 for y in ys], [zb.get(k, 0) for k, _ in zw], height=0.38, color="#9aa0a6", label="e25b")
        ax.barh([y - 0.2 for y in ys], [v for _, v in zw], height=0.38, color="#257de0", label="e26")
        ax.set_yticks(list(ys)); ax.set_yticklabels([k for k, _ in zw], fontsize=8)
        ax.set_xlabel("moments a robot's speed fell to zero, by the controller's reason (4 seeds x 30 min)", fontsize=8)
        ax.legend(fontsize=8, frameon=False)
        fig.text(0.01, 0.01, "Source: e26 night simulator, fastsim speed record (why_zero); docs/results/e26-dec05/runs",
                 fontsize=7, color="#555555")
        fig.tight_layout(rect=(0, 0.05, 1, 1))
        fig.savefig(os.path.join(OUT, "stops_by_reason.png"), dpi=130)
        print("chart: stops_by_reason.png")
