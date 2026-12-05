"""School Visit-points runs (read only): per run, robot-time translating, turning on the spot and standing, and the
speed when translating, from the robots' own RAW rows (true units via raw_units). Usage: school_motion.py REPO DIR..."""
import csv, sys, glob, os, statistics as st, json
sys.path.insert(0, os.path.join(sys.argv[1], "tools"))
import raw_units as RU
out = []
for root in sys.argv[2:]:
    for d in sorted(glob.glob(os.path.join(root, "*-visit-robots"))):
        f = os.path.join(d, "run", "raw.csv")
        if not os.path.exists(f): continue
        n = tr = tu = 0; v = []
        for r in csv.DictReader(open(f)):
            try: x = abs(RU.speed_cms(r["v_cms"])); w = abs(RU.turn_dps(r["w_dps"]))
            except (ValueError, TypeError, KeyError): continue
            n += 1
            if x > 0.5: tr += 1; v.append(x)
            elif w > 5: tu += 1
        if n < 100: continue
        out.append(dict(run=os.path.basename(d)[:15], rows=n, translating=round(tr / n, 3), turning=round(tu / n, 3),
                        standing=round(1 - (tr + tu) / n, 3), v_med=round(st.median(v), 1) if v else None))
for o in out: print(json.dumps(o))
tot = sum(o["rows"] for o in out)
print("pooled: translating %.3f, turning %.3f, standing %.3f" % tuple(sum(o[k] * o["rows"] for o in out) / tot for k in ("translating", "turning", "standing")))
