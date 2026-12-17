#!/usr/bin/env python3
"""e33: the slip calls of a real run replayed under e33's tilt sign (MIRLT_SLIP_TILT=own).

For every "slip" event of the run (events.csv) the robot's RAW rows (raw.csv) at that moment are read: its tilt (roll and
pitch from its level, the newest 5 rows, as freeroam_core.low_end and the tilt watch read them), whether every row of the last
0.5 s was under 2 cm/s, and its own driving-tilt 99.9th percentile over the 3,000 driving rows before. e32 called a slip when the tilt was
over the standing limit (2.5 deg); e33 only when slow and over it, or over its own driving line. Also the rate per hour.
    python3 docs/results/e33/slip_replay.py RUN_DIR [RUN_DIR ...]
Changelog: e33-slip-replay-2026-12-12a first version.
"""
import bisect, csv, json, os, sys
import numpy as np

VERSION = "e33-slip-replay-2026-12-12a"
STAND = 2.5          # observe.STAND_TILT_DEG at home (the e32 line)
SLOW_MMS = 20.0
LEVEL_N = 25         # observe.LEVEL_N


def one(run):
    ev = list(csv.DictReader(open(os.path.join(run, "events.csv"))))
    t0 = float(ev[0]["t"])
    T1 = float(ev[-1]["t"])
    out = {}
    for rob in sorted({e["robot"] for e in ev if e["kind"] == "slip"}):
        sl = [float(e["t"]) for e in ev if e["kind"] == "slip" and e["robot"] == rob]
        # RAW rows on the Pi's clock: the session's clock_sync offset + the robot's ms
        off = float(np.median([float(r["offset_s"]) for r in csv.DictReader(open(os.path.join(run, "clock_sync.csv")))
                               if r["robot"] == rob]))
        T, RP, V = [], [], []
        with open(os.path.join(run, "raw.csv")) as f:
            for r in csv.DictReader(f):
                if r.get("robot", rob) != rob:
                    continue
                try:
                    T.append(off + float(r["ms"]) / 1000.0)
                    RP.append((float(r["roll_deg"]), float(r["pitch_deg"])))
                    V.append(abs(float(r["v_cms"])))
                except (ValueError, KeyError):
                    pass
        T, RP, V = np.array(T), np.array(RP), np.array(V)
        o = np.argsort(T)
        T, RP, V = T[o], RP[o], V[o]
        lvl = np.median(RP[V < 0.5][:LEVEL_N], axis=0)       # TiltWatch: the first LEVEL_N standing rows
        mag = np.max(np.abs(RP - lvl), axis=1)                # TiltWatch.last: the larger of the two, one row
        keep32 = keep33 = 0
        rows = []
        for ts in sl:
            i = bisect.bisect_right(T, ts)
            if i < 6:
                continue
            le = float(np.hypot(*np.mean(RP[i - 5:i] - lvl, axis=0)))     # low_end: the mean of its newest rows
            m_now = max(float(mag[i - 1]), le)
            j = bisect.bisect_left(T, ts - 0.5)
            slow = bool((V[j:i] < SLOW_MMS).all())
            drv = mag[:i][V[:i] >= SLOW_MMS][-3000:]
            line = max(STAND, float(np.percentile(drv, 99.9))) if len(drv) >= 500 else 2 * STAND
            k32 = m_now > STAND
            k33 = m_now > (STAND if slow else line)
            keep32 += k32
            keep33 += k33
            rows.append(dict(t=round(ts - t0, 1), tilt=round(m_now, 2), slow=slow, line=round(line, 2), e32=k32, e33=k33))
        h = (T1 - t0) / 3600.0
        out[rob] = dict(slips=len(sl), per_h=round(len(sl) / h, 1), tilted_e32=keep32, tilted_e33=keep33,
                        e33_per_h=round(keep33 / h, 1), rows=rows)
        print(run, rob, {k: v for k, v in out[rob].items() if k != "rows"})
    return out


def main():
    res = {os.path.basename(p.rstrip("/")): one(p) for p in sys.argv[1:]}
    res["version"] = VERSION
    json.dump(res, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "slip_replay.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
