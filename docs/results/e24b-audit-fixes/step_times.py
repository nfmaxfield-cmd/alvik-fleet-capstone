#!/usr/bin/env python3
"""step_times.py <run folders...> [--out step_times.json]   (e24b, N9)
How long real steps took against their plan: for every step a robot started and finished on 23 and 30 Nov, the time
from "started" to "done" (coordinator.jsonl step_report) against the plan's own time for it (plan_<n>.json t_end -
t_start). Read-only; run as `python3 -I step_times.py <folders>` from outside the data.

Changelog
  2026-12-04e24b  first version.
"""
import glob
import json
import os
import sys

VERSION = "step-times-2026-12-04e24b"


def run_steps(folder):
    run = os.path.join(folder, "run")
    plans = {}
    for f in glob.glob(os.path.join(run, "plan_[0-9]*.json")):
        try:
            plans[int(os.path.basename(f)[5:-5])] = json.load(open(f))
        except Exception:  # noqa: BLE001
            pass
    sent, started, out = {}, {}, []
    p = os.path.join(run, "coordinator.jsonl")
    if not os.path.isfile(p):
        return out
    for line in open(p, errors="replace"):
        try:
            d = json.loads(line)
        except ValueError:
            continue
        ev = d.get("event")
        if ev in ("step_sent",):
            sent[(d["robot"], d["id"])] = (d.get("plan"), d.get("i"), d["t"])
        elif ev == "step_report":
            k = (d["robot"], d["id"])
            if d.get("state") == "started":
                started.setdefault(k, d["t"])
            elif d.get("state") == "done" and k in started and k in sent:
                pl, i, ts = sent[k]
                try:
                    stp = plans[pl]["robots"][d["robot"]]["steps"][i]
                except Exception:  # noqa: BLE001
                    continue
                planned = float(stp["t_end"]) - float(stp["t_start"])
                out.append(dict(run=os.path.basename(folder), robot=d["robot"], type=stp["type"],
                                planned_s=round(planned, 2), actual_s=round(d["t"] - started[k], 2),
                                sent_to_start_s=round(started[k] - ts, 2)))
    return out


def q(v, f):
    v = sorted(v)
    return v[min(len(v) - 1, int(f * len(v)))] if v else None


def main(argv):
    out = "step_times.json"
    if "--out" in argv:
        out = argv[argv.index("--out") + 1]
        argv = [a for a in argv if a not in ("--out", out)]
    rows = []
    for f in argv:
        rows += run_steps(f)
    res = {"version": VERSION, "n": len(rows), "runs": len({r["run"] for r in rows}), "by_type": {}}
    for ty in sorted({r["type"] for r in rows}):
        rr = [r for r in rows if r["type"] == ty]
        over = [r["actual_s"] - r["planned_s"] for r in rr]
        ratio = [r["actual_s"] / r["planned_s"] for r in rr if r["planned_s"] >= 1.0]
        res["by_type"][ty] = dict(n=len(rr), over_s_median=q(over, 0.5), over_s_p95=q(over, 0.95),
                                  over_s_p99=q(over, 0.99), over_s_max=max(over),
                                  ratio_n=len(ratio), ratio_median=q(ratio, 0.5), ratio_p95=q(ratio, 0.95),
                                  ratio_p99=q(ratio, 0.99), ratio_max=max(ratio) if ratio else None)
    s2s = [r["sent_to_start_s"] for r in rows]
    res["sent_to_start_s"] = dict(median=q(s2s, 0.5), p95=q(s2s, 0.95), p99=q(s2s, 0.99), max=max(s2s) if s2s else None)
    over = [r["actual_s"] - r["planned_s"] for r in rows]
    ratio = [r["actual_s"] / r["planned_s"] for r in rows if r["planned_s"] >= 1.0]
    res["all"] = dict(over_s_p95=q(over, 0.95), over_s_p99=q(over, 0.99), over_s_max=max(over) if over else None,
                      ratio_p95=q(ratio, 0.95), ratio_p99=q(ratio, 0.99), ratio_max=max(ratio) if ratio else None)
    res["worst"] = sorted(rows, key=lambda r: r["planned_s"] - r["actual_s"])[:12]
    json.dump(res, open(out, "w"), indent=1)
    print(json.dumps({k: v for k, v in res.items() if k != "worst"}, indent=1))
    for r in res["worst"]:
        print(r)


if __name__ == "__main__":
    main(sys.argv[1:])
