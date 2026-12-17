"""e35: the 14 Dec home run's 36 stuck halts against e35's veto (MIRLT_STALL_SORTED): each halt's own numbers, as the
controller logged them ("its wheels drove W cm while the camera saw it move C cm"), and the veto's rule: not stuck when
the camera's first-to-last travel C >= max(0.25 * W, 4 x camera sigma) (sigma ~1.1 cm that run). Also the identity
out-and-backs (MIRLT_SETTLE_AGREE): each one's trigger gap and what the test move found.
    python3 docs/results/e35/stuck_replay_1214.py /home/claude/work/run13/20261214-140334-freeroam"""
import csv, re, sys
d = sys.argv[1]
ev = [r for r in csv.reader(open(d + "/events.csv")) if len(r) > 3 and r[0][:1].isdigit()]
st = [r for r in ev if r[2] == "stuck"]
sig = 1.12
vet = 0
for r in st:
    w, c = (float(v) for v in re.findall(r"([0-9.]+) cm", r[3])[:2])
    if c >= max(0.25 * w, 4 * sig):
        vet += 1
hours = 224.4 / 60.0   # the roaming time (the run report)
print("stuck halts as run: %d (%.1f an hour over %.2f h of events)" % (len(st), len(st) / hours, hours))
print("vetoed by e35 (camera saw it move >= a quarter of the wheels' path): %d of %d; left: %d" % (vet, len(st), len(st) - vet))
ratios = sorted(float(re.findall(r"([0-9.]+) cm", r[3])[1]) / float(re.findall(r"([0-9.]+) cm", r[3])[0]) for r in st)
print("camera / wheels in those halts: min %.2f, median %.2f, max %.2f" % (ratios[0], ratios[len(ratios) // 2], ratios[-1]))
idd = [r for r in ev if r[2] == "identity drive"]
print("identity out-and-backs: %d" % len(idd))
for r in idd:
    g = re.search(r"are (\d+) cm apart", r[3])
    print("  t=%s gap %s cm" % (r[0], g.group(1) if g else "?"))
