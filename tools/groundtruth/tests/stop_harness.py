"""Run inside `unshare -rn` (its own network): a simulated square is stopped from OUTSIDE while it drives, the way
`./run-fleet-pi.sh stopall` does it (`stop` straight to the robot's command port, three copies), and the runner must
mark the run not valid and send nothing more. Changelog: 2026-12-04a first version.

    unshare -rn python3 tools/groundtruth/tests/stop_harness.py <out folder>
Prints STOP-HARNESS PASS / FAIL and the runner's last lines.
"""
import csv
import os
import socket
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
GT = os.path.dirname(HERE)
sys.path.insert(0, GT)
import gt_run as R   # noqa: E402


def main(out):
    R.loopback_up()
    log = out + ".txt"
    p = subprocess.Popen([sys.executable, os.path.join(GT, "gt_run.py"), "umbmark", "--dry", "--robots", "Left",
                          "--runs", "1", "--out", out], stdout=open(log, "w"), stderr=subprocess.STDOUT)
    t0 = time.time()
    while time.time() - t0 < 60 and "is driving" not in open(log).read():
        time.sleep(0.3)
    time.sleep(7.0)                                   # in the middle of the first side or corner
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    for _ in range(3):
        tx.sendto(b"stop", ("127.0.0.2", 5006))
        time.sleep(0.2)
    t_stop = time.time()
    try:
        p.wait(60)
    except subprocess.TimeoutExpired:
        p.terminate()
    txt = open(log).read()
    rows = list(csv.DictReader(open(os.path.join(out, "gt_runs.csv")))) if os.path.exists(os.path.join(out, "gt_runs.csv")) else []
    steps = list(csv.DictReader(open(os.path.join(out, "step.csv"))))
    late = [s for s in steps if float(s["t_recv"]) > t_stop + 1.0 and s["state"] == "started"]
    ok = (len(rows) == 1 and rows[0]["valid"] == "0" and "STOPPED" in rows[0]["note"] and "does NOT count" in txt
          and not late and p.returncode is not None)
    print("\n".join(txt.splitlines()[-8:]))
    print("STOP-HARNESS %s (rows %d, steps started after the stop: %d)" % ("PASS" if ok else "FAIL", len(rows), len(late)))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
