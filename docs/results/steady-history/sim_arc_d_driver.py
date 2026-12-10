# sim_arc_d_driver.py v1 2026-12-10 (steady history). Driver (analysis only, not repo code): the e28 steady case with the injected steady errors re-assigned, to test
# whether Center's arc_d gap follows Center or follows the injected values.
# usage: python3 sim_arc_d_driver.py VARIANT SEED OUT_DIR   (VARIANT: orig, swapLC, Carc, Cwheel, zero; simulator only)
import json, sys, time
sys.path.insert(0, __import__("os").path.join(__import__("os").path.dirname(__import__("os").path.abspath(__file__)), "..", "..", "..", "tools", "fleet"))
import e28_cases as C
VAR = {
 "orig":   None,
 "swapLC": {"Left": dict(wheel=-0.02, gyro=-0.05, arc=-0.06), "Center": dict(wheel=0.03, gyro=0.07, arc=0.10),
            "Right": dict(wheel=0.01, gyro=0.03, arc=0.08)},
 "Carc":   {"Left": dict(wheel=0.03, gyro=0.07, arc=0.10), "Center": dict(wheel=0.0, gyro=0.0, arc=-0.06),
            "Right": dict(wheel=0.01, gyro=0.03, arc=0.08)},
 "Cwheel": {"Left": dict(wheel=0.03, gyro=0.07, arc=0.10), "Center": dict(wheel=-0.02, gyro=0.0, arc=0.0),
            "Right": dict(wheel=0.01, gyro=0.03, arc=0.08)},
 "zero":   {n: dict(wheel=0.0, gyro=0.0, arc=0.0) for n in ("Left", "Center", "Right")},
}
v, seed = sys.argv[1], int(sys.argv[2])
if VAR[v] is not None:
    C.STEADY_INJECT.clear(); C.STEADY_INJECT.update(VAR[v])
t = time.time()
out = sys.argv[3] + "/%s_s%d.json" % (v, seed)
r = C.run("steady", seed, out, fw="2026-12-09e28")
print(v, seed, round(time.time() - t), "s:", r.get("why"))
