"""side_drops.py: the start ladder's side-camera tracking, split into pictures skipped by design and pictures lost to
cost (rollfix, 2026-12-10). Read-only; run with python -I.

tracking_times.csv (ladder.py: one row per tracked picture: cost_ms, behind_s, dropped = pictures that arrived since
the last tracked one). The side camera sends about 29 a second; e02_twocam.SIDE_HZ (10) tracks at most 10 of them, so
about 19 of 29 are skipped by design. Whatever is skipped beyond that is lost because each picture took too long.
pi_monitor.csv / cpu.csv: the Pi's four cores and the soft temperature limit (now, not since boot), matched by time.
Usage: python -I side_drops.py <run folder> [...] [--csv out.csv]
"""
import csv, glob, os, statistics as st, sys

SIDE_HZ, CAM_FPS = 10.0, None


def q(v, p):
    v = sorted(v)
    return v[min(len(v) - 1, int(p * len(v)))] if v else float("nan")


def main(args):
    out = None
    if "--csv" in args:
        i = args.index("--csv"); out = args[i + 1]; args = args[:i] + args[i + 2:]
    rows_out = []
    for run in args:
        tt = glob.glob(os.path.join(run, "*-L0", "tracking_times.csv"))
        if not tt:
            continue
        rows = list(csv.DictReader(open(tt[0])))
        cpu = []
        for name in ("pi_monitor.csv", "cpu.csv"):     # pi_monitor.csv starts with the run; cpu.csv only after the ladder
            f = os.path.join(run, name)
            if os.path.exists(f):
                cpu += list(csv.DictReader(open(f)))
        for cam in ("overhead", "side"):
            r = [x for x in rows if x["camera"] == cam]
            if len(r) < 3:
                continue
            t = [float(x["t_picture"]) for x in r]
            span = t[-1] - t[0]
            tracked = len(r)
            dropped = sum(int(x["dropped"]) for x in r[1:])
            arrived = tracked - 1 + dropped
            fps = arrived / span if span > 0 else 0
            cap = SIDE_HZ if cam == "side" else 12.0
            want = min(cap, fps)
            by_design = max(0.0, arrived - want * span)
            got = (tracked - 1) / span
            cost = [float(x["cost_ms"]) for x in r]
            beh = [float(x["behind_s"]) for x in r]
            cs = [c for c in cpu if t[0] <= float(c["t"]) <= t[-1]]
            busy = st.mean(st.mean(float(c["core%d" % k]) for k in range(4)) for c in cs) if cs else float("nan")
            hot = sum(1 for c in cs if "temperature" in (c.get("throttle_now") or c.get("throttle_words") or "")) / len(cs) if cs else float("nan")
            print("%s %-8s %4.0f s: camera sends %4.1f/s, tracked %4.1f/s (cap %.0f); dropped %5d of %5d (%3.0f %%): "
                  "%4.0f %% by design, %4.0f %% lost to cost; cost %3.0f ms (90%%: %3.0f), behind max %.2f s; "
                  "Pi cores %3.0f %% busy, soft temp limit in %3.0f %% of cpu rows" % (
                      os.path.basename(run.rstrip("/")), cam, span, fps, got, cap, dropped, arrived,
                      100 * dropped / max(1, arrived), 100 * by_design / max(1, arrived),
                      100 * (dropped - by_design) / max(1, arrived), st.median(cost), q(cost, .9), max(beh), busy,
                      100 * hot))
            rows_out.append([os.path.basename(run.rstrip("/")), cam, round(span), round(fps, 1), round(got, 1), cap,
                             dropped, arrived, round(by_design), round(dropped - by_design), round(st.median(cost)),
                             round(q(cost, .9)), round(max(beh), 2), busy if busy != busy else round(busy), hot if hot != hot else round(hot, 2)])
    if out:
        with open(out, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["run", "camera", "span_s", "camera_fps", "tracked_fps", "cap_fps", "dropped", "arrived",
                        "by_design", "lost_to_cost", "cost_med_ms", "cost_p90_ms", "behind_max_s", "cores_busy_pct",
                        "soft_temp_share"])
            w.writerows(rows_out)


if __name__ == "__main__":
    main(sys.argv[1:])
