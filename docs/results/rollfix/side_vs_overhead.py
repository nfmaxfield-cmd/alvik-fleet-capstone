"""side_vs_overhead.py: does a lower side-camera picture rate cost tracking accuracy? (rollfix, 2026-12-10). Read-only;
run with python -I.

bridge/track.csv (the free-roam camera bridge): for every fix seen by both cameras, each camera's own position
(cams = overhead:x:y;side:x:y). The overhead camera is the reference. perf.csv (one row every 2 s): side_fps, the
side pictures handled a second. Each both-camera fix is matched to the perf row before it; the side-minus-overhead
distance is grouped by that rate, for robots standing (< 0.5 cm/s by the overhead track) and moving.
Usage: python -I side_vs_overhead.py <run folder> [...] [--csv out.csv]
"""
import bisect, csv, math, os, statistics as st, sys

BINS = [(0, 8), (8, 12), (12, 18), (18, 24), (24, 40)]


def q(v, p):
    v = sorted(v)
    return v[min(len(v) - 1, int(p * len(v)))] if v else float("nan")


def main(args):
    out = None
    if "--csv" in args:
        i = args.index("--csv"); out = args[i + 1]; args = args[:i] + args[i + 2:]
    res = []
    for run in args:
        perf = list(csv.DictReader(open(os.path.join(run, "perf.csv"))))
        pt = [float(p["t"]) for p in perf]
        last = {}
        groups = {}
        for r in csv.DictReader(open(os.path.join(run, "bridge", "track.csv"))):
            cams = dict((c.split(":")[0], (float(c.split(":")[1]), float(c.split(":")[2])))
                        for c in (r.get("cams") or "").split(";") if c.count(":") == 2)
            t = float(r["t"])
            if "overhead" in cams:
                o = cams["overhead"]
                pv = last.get(r["robot"])
                last[r["robot"]] = (t, o)
                if "side" not in cams or pv is None or not (0.05 < t - pv[0] < 1.0):
                    continue
                v = math.dist(o, pv[1]) / (t - pv[0])
                k = bisect.bisect_right(pt, t) - 1
                if k < 0 or not perf[k]["side_fps"]:
                    continue
                fps = float(perf[k]["side_fps"])
                b = next((b for b in BINS if b[0] <= fps < b[1]), None)
                if b is None:
                    continue
                key = (b, "moving" if v >= 0.5 else "standing")
                groups.setdefault(key, []).append(math.dist(o, cams["side"]))
        name = os.path.basename(run.rstrip("/"))
        for (b, mv), d in sorted(groups.items()):
            if len(d) < 30:
                continue
            print("%s side %2d-%2d/s %-8s n=%6d  side-overhead median %.2f cm, 90%% %.2f cm" % (
                name, b[0], b[1], mv, len(d), st.median(d), q(d, .9)))
            res.append([name, "%d-%d" % b, mv, len(d), round(st.median(d), 2), round(q(d, .9), 2)])
    if out:
        with open(out, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["run", "side_fps", "motion", "n", "median_cm", "p90_cm"])
            w.writerows(res)


if __name__ == "__main__":
    main(sys.argv[1:])
