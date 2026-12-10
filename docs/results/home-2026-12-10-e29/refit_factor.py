#!/usr/bin/env python3
# Refit e29_pass_bench's Pi factor (x31.35, derived on 10 Dec from main's drain cost per row) on the e29 code, from
# the e29 home run. Read only (the bench runs are simulator-only; run them first, see below).
#   bench runs (this container, e29 code a5764c8, firmware 2026-12-09e28 as on the Pi, 3 robots, 10 simulated min):
#     for f in 31.35 50 75 100 150; do for s in 1 2; do python3 tools/fleet/e29_pass_bench.py run --minutes 10 \
#       --seed $s --factor $f --json BENCH_DIR/f${f}_s${s}.json; done; done
#   real targets (pass_profile.txt of the run, every pass counted): passes per 10 min, the share of passes over 0.5 s,
#   and the share of the roam's time spent inside passes over 0.5 s.
#   The factor is where each bench measure crosses the real one (linear between the two factors around it), and the
#   fit is their median. The bench times drain + fixes + tick only; the Pi's loop also writes Mission Control's error
#   shapes every second (write_shape_live: 28.7 % of the slow passes' time in this run) and pictures, so the refitted
#   factor is an EFFECTIVE one that folds those in.
# usage: python3 -I refit_factor.py BENCH_DIR RUN_DIR [OUT.json]
# v1 2026-12-10: first version.
import sys, os, json, glob, re, csv, statistics as st
B, D = sys.argv[1], sys.argv[2]; OUT = sys.argv[3] if len(sys.argv) > 3 else None
head = open(os.path.join(D, "pass_profile.txt")).readline()
m = re.search(r"(\d+) of (\d+) passes were slower than ([0-9.]+) s \(([0-9.]+) s of work", head)
ns, na, ws = int(m.group(1)), int(m.group(2)), float(m.group(4))
mo = [float(r["t"]) for r in csv.DictReader(open(os.path.join(D, "motion.csv")))]
span = max(mo) - min(mo)
real = dict(passes_10min=na * 600 / span, frac_slow=ns / na, time_slow=ws / span)
rows = []
for f in sorted(glob.glob(os.path.join(B, "f*_s*.json"))):
    d = json.load(open(f)); pl = [w for _, w in d["pass_list"][20:]]; T = d["minutes"] * 60
    rows.append(dict(factor=d["pi_factor"], seed=d["seed"], passes_10min=len(pl) * 600 / T,
                     frac_slow=sum(1 for w in pl if w > 0.5) / len(pl), time_slow=sum(w for w in pl if w > 0.5) / T,
                     pass_med_s=d["pass_med_s"], pass_tmed_s=d["pass_tmed_s"], pass_p95_s=d["pass_p95_s"],
                     driving_pct=d["driving_pct"], watchdog_cuts=d["watchdog_cuts"], fix_refused_pct=d["fix_refused_pct"]))
fs = sorted({r["factor"] for r in rows})
mean = {f: {k: st.mean(r[k] for r in rows if r["factor"] == f) for k in rows[0] if k not in ("factor", "seed")} for f in fs}
print("real (pass_profile.txt): %.0f passes per 10 min, %.1f %% of passes over 0.5 s, %.1f %% of the time inside them" % (
    real["passes_10min"], 100 * real["frac_slow"], 100 * real["time_slow"]))
print("factor  passes/10min  over0.5s  time-in-them  median  t-w median  95 %  driving  watchdog  refused %")
for f in fs:
    a = mean[f]
    print("%6.2f  %8.0f  %7.1f %%  %8.1f %%  %6.3f  %6.3f  %6.3f  %5.1f %%  %4.1f  %5.1f" % (
        f, a["passes_10min"], 100 * a["frac_slow"], 100 * a["time_slow"], a["pass_med_s"], a["pass_tmed_s"],
        a["pass_p95_s"], a["driving_pct"], a["watchdog_cuts"], a["fix_refused_pct"]))
fit = {}
for k in ("passes_10min", "frac_slow", "time_slow"):
    for f0, f1 in zip(fs, fs[1:]):
        y0, y1 = mean[f0][k], mean[f1][k]
        if min(y0, y1) <= real[k] <= max(y0, y1) and y1 != y0:
            fit[k] = f0 + (real[k] - y0) * (f1 - f0) / (y1 - y0)
            break
F = st.median(fit.values())
print("crossings:", {k: round(v, 1) for k, v in fit.items()}, "-> refitted factor %.0f (x%.2f of 31.35)" % (F, F / 31.35))
if OUT:
    json.dump(dict(version="refit_factor v1", real=real, bench=rows, crossings=fit, factor=F), open(OUT, "w"), indent=1)
