#!/usr/bin/env python3
"""Ground truth by tape measure (MIRLT, 2026-12-04): two tests whose answer does not come from the cameras.

  tape100   one robot drives 100 cm straight, 5 times. Nick measures how far it went with a tape measure.
            Compared with the robot's own odometry and, when the recorder is running, the camera.
  umbmark   Borenstein and Feng's UMBmark: each robot drives a square clockwise and counter-clockwise and Nick
            measures where it stopped against the start mark. The two clusters of end points separate the error made
            at every corner (wheelbase, or gyro scale when the turns are on the gyro) from the error made along
            every side (unequal wheels, or gyro drift).
  mark      prints where the two strips of masking tape go on the board (nothing moves).

    ./run-fleet-pi.sh tape100 [Left]                      (what Nick types; see docs/how-to/ground-truth-umbmark.md)
    ./run-fleet-pi.sh umbmark [Left|Center|Right|all] [runs] [wheels]
    FLEET_DRY=1 ./run-fleet-pi.sh umbmark                 (practice: simulated robots, a simulated tape measure)

    python3 tools/groundtruth/gt_run.py umbmark --robot 192.168.1.250 ... --robots Left,Center,Right --runs 3
    python3 tools/groundtruth/gt_run.py tape100 --dry --robots Left

Version / changelog
  gt_run-2026-12-04a   first version. Firmware 2026-11-05d commands only (the home robots are not reflashed):
                       status, get, set, calibrate, run follow / fpose / fs D / fs T / stop, run straight, run turn.

How it drives (--mode):
  gyro (default)   the way the fleet drives: the step follower (`run follow`), straight drives held on the gyro's
                   heading, turns made on the gyro, distance from the wheels. The robot believes it ends exactly on
                   its start; what the tape finds is the error of that belief.
  wheels           Borenstein's own conditions: every side is the library's move() and every corner the library's
                   rotate(), both closed on the WHEEL encoders alone (`run straight`, `run turn` with turn_method 0).
                   Slower (8 short firmware runs per square) and it drifts more; use it for one robot.

Safety. Each path keeps the robot's middle at least gt_math.clearance_cm() from every plywood edge (its half diagonal +
the measured stopping distance + the measured blind drift); one step is sent at a time, so a program that dies leaves
at most the side in progress to finish; the robot's own edge guard, tilt stop and lift stop are switched on and read
back before anything moves. Ctrl+C here, or `./run-fleet-pi.sh stopall` in another window, stops it (a robot stopped
from outside is never sent another step: that run is marked not valid).

Everything goes into one session folder, logs/<date-time>-groundtruth-<test>/: the robots' own records (CSV, as every
fleet run), gt_session.json, gt_runs.csv (one row per run: the robot's own end pose and what Nick typed), frames/ (2
pictures a second from the recorder, if it runs), results.md / results.json and charts (gt_analyze.py, run at the end).
"""
import argparse
import csv
import json
import math
import os
import random
import re
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
from collections import deque

HERE = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.dirname(HERE)
REPO = os.path.dirname(TOOLS)
for p in (HERE, TOOLS):
    if p not in sys.path:
        sys.path.insert(0, p)

import gt_math as M   # noqa: E402

VERSION = "gt_run-2026-12-04a"
PY = sys.executable

# ---------------------------------------------------------------------------------------------- chosen numbers
FRAME_HZ = 2.0            # [chosen] pictures saved per second while a run drives (about 50 kB each: a 50 s square is
                          # 5 MB). DOE: no (only the first and last pictures and the corner times are measured)
STILL_BEFORE_S = 1.0      # [chosen] the robot stands this long after Enter, so the camera has a still start picture.
STILL_AFTER_S = 1.5       # [chosen] ... and this long after the last step before its end pose is read (the firmware's
                          # own settle is 1 s). DOE: no for both (longer costs seconds, shorter risks a moving picture)
ACK_RESEND_S = 0.4        # [chosen] a command with no answer is sent again after this (UDP drops up to 1 in 10) ...
ACK_TRIES = 4             # ... this many times. DOE: no (a repeated `set` or step id is harmless: the robot says dup)
STEP_SLACK = 2.5          # a step's time limit = its nominal time x this + STEP_BASE_S: derived from the step, with
STEP_BASE_S = 8.0         # [chosen] slack for the turn the robot may make first. DOE: no (a limit, not a setting)
FOUND_S = 8.0             # [chosen] how long to wait for the robots to answer at the start. DOE: no
BATTERY_FLOOR = 25        # the fleet's default battery floor (run-fleet-pi.sh: "low-battery = 5 %, default 25")
PLACE_SD_CM, PLACE_SD_DEG, TAPE_SD_CM = 0.1, 0.5, 0.1   # the simulated Nick's hand: placement and reading scatter

# the robots' own protection, as run-fleet-pi.sh's SAFE list (safe_edge is not kept over a power-off), plus what a
# run in the robot's own start frame needs: no virtual border from an earlier run's board frame, no heartbeat watchdog
SAFE_SETTINGS = [("safe_edge", 3), ("edge_dir", 0), ("edge_thr", 150), ("edge_n", 3), ("edge_bot_cm", 11),
                 ("bumper_cm", 0), ("tilt_stop_deg", 5), ("tilt_ms", 300), ("safe_lift", 1),
                 ("follow_wd_ms", 0), ("border_cm", 0), ("bd_on", 0)]
MUST_READ_BACK = ("safe_edge", "tilt_stop_deg")          # nothing moves unless these two read back

RUN_COLUMNS = ["session", "test", "robot", "mode", "direction", "run", "valid", "result", "t_start", "t_end",
               "side_cm", "cmd_cm", "speed_cms", "firmware", "battery", "wheel_scale", "gyro_scale", "gyro_drift_dps",
               "own_x", "own_y", "own_th", "own_source", "wheel_x", "wheel_y", "wheel_th",
               "tape_1", "tape_2", "tape_3", "meas_x", "meas_y", "meas_th", "frames", "run_ids", "note"]


class Stopped(Exception):
    """The robots were stopped (Ctrl+C here, stopall, a lift, the robot's own guard): nothing more is sent."""


class Quit(Exception):
    pass


def loopback_up():
    """In a fresh network namespace (unshare -rn, the tests) the loopback starts down (calib_run.py's way)."""
    import fcntl
    import struct
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        ifr = struct.pack("16sH14s", b"lo", 0, b"\0" * 14)
        flags = struct.unpack("16sH14s", fcntl.ioctl(s, 0x8913, ifr))[1]
        if not flags & 1:
            fcntl.ioctl(s, 0x8914, struct.pack("16sH14s", b"lo", flags | 1, b"\0" * 14))
    except OSError:
        pass
    finally:
        s.close()


class Tee:
    """Everything printed also goes to gt_log.txt in the session folder (the terminal's words, kept)."""

    def __init__(self, path):
        self.f = open(path, "a")

    def say(self, s=""):
        print(s, flush=True)
        self.f.write(s + "\n")
        self.f.flush()


# ============================================================================================== the robots
class Bus:
    """The robots' link (tools/alvik_console.py Link: it logs every record to CSV) with waits on what they answer."""

    def __init__(self, out, ips):
        import alvik_console as AC
        self.link = AC.Link(out, ips)
        self.link.session.quiet = True
        self.ev = deque(maxlen=20000)
        self.cv = threading.Condition()
        self.n = 0
        self.stopped = set()          # robots whose run was stopped from outside (stopall, lift, cancel button)
        self.expect_stop = set()      # robots we stopped ourselves just now (an ordinary end)
        self.link.session.listeners.append(self._on)

    def _on(self, name, kind, rtype, vals):
        with self.cv:
            self.n += 1
            self.ev.append((self.n, time.time(), name, kind, rtype, vals))
            if kind == "D" and rtype == "RUNEND" and len(vals) >= 2 and str(vals[1]).startswith("stopped") \
                    and name not in self.expect_stop:
                self.stopped.add(name)
            self.cv.notify_all()

    def mark(self):
        with self.cv:
            return self.n

    def wait(self, name, pred, timeout, since=0):
        """The first event from this robot after `since` for which pred(kind, rtype, vals) is true, else None."""
        end = time.time() + timeout
        seen = since
        with self.cv:
            while True:
                for e in self.ev:
                    if e[0] > seen:
                        seen = e[0]
                        if e[2] == name and pred(e[3], e[4], e[5]):
                            return e
                left = end - time.time()
                if left <= 0:
                    return None
                self.cv.wait(min(left, 0.25))

    def last(self, name, rtype, since=0):
        with self.cv:
            for e in reversed(self.ev):
                if e[0] <= since:
                    break
                if e[2] == name and e[3] == "D" and e[4] == rtype:
                    return e
        return None

    def send(self, name, cmd):
        return self.link.send_name(name, cmd)

    def ask(self, name, cmd, pred, timeout=ACK_RESEND_S, tries=ACK_TRIES):
        """Send cmd until pred answers (at most `tries` times). Returns the event or None."""
        for _ in range(tries):
            m = self.mark()
            self.send(name, cmd)
            e = self.wait(name, pred, timeout, m)
            if e is not None:
                return e
        return None

    def set(self, name, key, value):
        want = float(value)

        def ok(kind, rtype, vals):
            if kind != "M":
                return False
            mt = re.match(r"\s*%s = (-?[\d.]+)" % re.escape(key), vals)
            return bool(mt) and abs(float(mt.group(1)) - want) < 0.0006
        return self.ask(name, "set %s %g" % (key, want), ok) is not None

    def get(self, name, key):
        def ok(kind, rtype, vals):
            return kind == "M" and re.match(r"\s*%s = -?[\d.]+" % re.escape(key), vals) is not None
        e = self.ask(name, "get %s" % key, ok)
        return float(re.match(r"\s*%s = (-?[\d.]+)" % re.escape(key), e[5]).group(1)) if e else None

    def status(self, name):
        pat = re.compile(r"status (\S+) \(firmware ([^,)]+)[^)]*\): (\w+).*battery (\d+)%")
        e = self.ask(name, "status", lambda k, r, v: k == "M" and pat.search(v) is not None, timeout=1.0)
        if not e:
            return None
        mt = pat.search(e[5])
        return dict(firmware=mt.group(2), state=mt.group(3), battery=int(mt.group(4)))

    def stop_all(self):
        for _ in range(3):                       # as stop_all.py: three copies, UDP can drop one
            self.link.send_all("stop")
            time.sleep(0.2)

    def stop_robot(self, name, wait_s=4.0):
        """An ordinary end: `stop`, then its RUNEND."""
        self.expect_stop.add(name)
        m = self.mark()
        self.send(name, "stop")
        e = self.wait(name, lambda k, r, v: (k == "D" and r == "RUNEND") or (k == "M" and "nothing running" in v),
                      wait_s, m)
        if e is None:
            self.send(name, "stop")
            self.wait(name, lambda k, r, v: (k == "D" and r == "RUNEND") or (k == "M" and "nothing running" in v),
                      wait_s, m)
        time.sleep(0.2)
        self.expect_stop.discard(name)
        self.stopped.discard(name)

    def close(self):
        try:
            self.link.close()
        except Exception:  # noqa: BLE001
            pass


class Settings:
    """Settings changed for the test and put back afterwards (the robot is left as it was found)."""

    def __init__(self, bus, name):
        self.bus, self.name, self.old = bus, name, {}

    def put(self, key, value):
        if key not in self.old:
            self.old[key] = self.bus.get(self.name, key)
        return self.bus.set(self.name, key, value)

    def restore(self):
        for k, v in self.old.items():
            if v is not None:
                self.bus.set(self.name, k, v)
        self.old = {}


# ============================================================================================== the camera
class FrameSaver:
    """Pictures from the recorder's live stream (http://host:port/live, as every fleet run reads it), FRAME_HZ a second
    into the run's own folder with the time each arrived. No decoding here: the analysis reads them afterwards. A
    recorder that is not running is not an error: the tests' answer is the tape."""

    def __init__(self, stream, say):
        self.stream, self.say = stream, say
        self.dir, self.rows, self.lock = None, None, threading.Lock()
        self.alive = False
        self.stop_ev = threading.Event()
        self.got = 0
        self.th = None

    def start(self):
        if not self.stream:
            self.say("Camera: not used in this run.")
            return False
        self.th = threading.Thread(target=self._loop, daemon=True)
        self.th.start()
        t0 = time.time()
        while time.time() - t0 < 3.0 and not self.alive:
            time.sleep(0.1)
        if self.alive:
            self.say("Camera: the recorder's pictures are arriving; %g a second are saved while a robot drives." % FRAME_HZ)
        else:
            self.say("Camera: no pictures from the recorder (%s). That is fine: the test's answer is the tape. "
                     "(To have the camera's reading too: ./run-fleet-pi.sh rec , then start this again.)" % self.stream)
        return self.alive

    def _loop(self):
        import urllib.request
        while not self.stop_ev.is_set():
            try:
                r = urllib.request.urlopen("http://%s/live" % self.stream, timeout=3)
                last = 0.0
                while not self.stop_ev.is_set():
                    line = r.readline()
                    if not line:
                        break
                    if not line.lower().startswith(b"content-length"):
                        continue
                    n = int(line.split(b":")[1])
                    t_pic = None
                    while True:
                        h = r.readline()
                        if h in (b"\r\n", b"\n", b""):
                            break
                        if h.lower().startswith(b"x-time"):
                            try:
                                t_pic = float(h.split(b":")[1])
                            except ValueError:
                                pass
                    body = r.read(n)
                    now = time.time()
                    self.alive = True
                    with self.lock:
                        if self.dir and now - last >= 1.0 / FRAME_HZ:
                            last = now
                            self.got += 1
                            fn = "f%05d.jpg" % self.got
                            with open(os.path.join(self.dir, fn), "wb") as f:
                                f.write(body)
                            self.rows.writerow([fn, "%.3f" % now, "" if t_pic is None else "%.3f" % t_pic])
                            self.fh.flush()
            except Exception:  # noqa: BLE001
                self.alive = False
                if self.stop_ev.wait(2.0):
                    return

    def begin(self, folder):
        if not self.alive:
            return ""
        os.makedirs(folder, exist_ok=True)
        with self.lock:
            self.fh = open(os.path.join(folder, "frames.csv"), "w", newline="")
            self.rows = csv.writer(self.fh)
            self.rows.writerow(["file", "t_arrived", "t_picture"])
            self.got = 0
            self.dir = folder
        return folder

    def end(self):
        with self.lock:
            if self.dir:
                self.fh.close()
            self.dir = None

    def close(self):
        self.stop_ev.set()


# ============================================================================================== Nick (and his stand-in)
def parse_cm(text):
    """A typed tape reading in cm: 3.2, -0.5, 3,2 (comma decimal), '3.2 cm', '+1'. None if it is not a number."""
    t = text.strip().lower().replace("cm", "").replace(",", ".").replace(" ", "")
    try:
        v = float(t)
    except ValueError:
        return None
    return v if math.isfinite(v) else None


class Keyboard:
    """Nick at the terminal."""
    sim = False

    def __init__(self, say):
        self.say = say

    def ask(self, prompt, kind="", ctx=None):
        self.say(prompt)
        try:
            ans = input("> ")
        except EOFError:
            raise Quit()
        self.say.__self__.f.write("> %s\n" % ans)
        return ans.strip()

    def place(self, robot, test):
        pass

    def clear_board(self, robot):
        pass


class SimNick:
    """The dry run's stand-in for Nick (simulator only): it puts the robot on the mark (the simulator's `simctl move`,
    with a hand's placement scatter), and reads the simulated robot's TRUE position (`simctl where`) the way a tape
    would, to 0.1 cm with a reading scatter. Its answers go through the same typed-text path as Nick's."""
    sim = True

    def __init__(self, say, bus, lay, body, seed=1):
        self.say, self.bus, self.lay, self.body = say, bus, lay, body
        self.rng = random.Random(seed)
        self.parked = {}
        self.queue = []

    def mark_pose(self, test):
        k = self.lay["square"] if test == "umbmark" else self.lay["straight"]
        return (k["centre"][0], k["centre"][1], k["heading_deg"])

    def place(self, robot, test):
        x, y, h = self.mark_pose(test)
        th = math.radians(h)
        dx, dy = self.rng.gauss(0, PLACE_SD_CM), self.rng.gauss(0, PLACE_SD_CM)
        self.bus.ask(robot, "simctl move %.3f %.3f %.3f" % (x + dx * math.cos(th) - dy * math.sin(th),
                                                             y + dx * math.sin(th) + dy * math.cos(th),
                                                             h + self.rng.gauss(0, PLACE_SD_DEG)),
                     lambda k, r, v: k == "M" and "moved to" in v)
        self.test = test

    def clear_board(self, robot):
        """Off the paths: a far corner of the board (the real Nick lifts the robot off)."""
        i = len(self.parked)
        self.parked.setdefault(robot, (10.0 + 12.0 * i, self.lay["board"] - 8.0, 90.0))
        self.bus.ask(robot, "simctl move %.1f %.1f %.1f" % self.parked[robot], lambda k, r, v: k == "M" and "moved to" in v)

    def truth(self, robot):
        pat = re.compile(r"truly at (-?[\d.]+) (-?[\d.]+) (-?[\d.]+)")
        e = self.bus.ask(robot, "simctl where", lambda k, r, v: k == "M" and pat.search(v) is not None)
        return tuple(float(g) for g in pat.search(e[5]).groups()) if e else None

    def ask(self, prompt, kind="", ctx=None):
        self.say(prompt)
        if kind == "measure":
            if not self.queue:
                p = M.to_mark_frame(self.mark_pose(self.test), self.truth(ctx["robot"]))
                if self.test == "umbmark":
                    vals = M.corners_from_pose(*p, body_l=self.body[0], body_w=self.body[1])
                else:
                    vals = M.ticks_from_pose(*p, body_l=self.body[0], body_w=self.body[1])
                self.queue = ["%.1f" % (v + self.rng.gauss(0, TAPE_SD_CM)) for v in vals]
            ans = self.queue.pop(0)
        else:
            ans = ""
        self.say("> %s   (the simulated tape measure)" % ans if ans else ">    (simulated Enter)")
        return ans


# ============================================================================================== driving
def follow_start(bus, name, say):
    """`run follow` and its start pose (0, 0, 0) in the mark frame. Returns True, or 'uncal' when the robot has had
    no compass check since power-on, or a reason."""
    m = bus.mark()
    bus.send(name, "run follow")
    e = bus.wait(name, lambda k, r, v: k == "M" and ("ready for steps" in v or "not calibrated since power-on" in v
                                                    or "busy" in v), 8.0, m)
    if e is None:
        bus.send(name, "run follow")
        e = bus.wait(name, lambda k, r, v: k == "M" and ("ready for steps" in v or "not calibrated since power-on" in v
                                                        or "busy" in v), 8.0, m)
    if e is None:
        return "no answer to `run follow`"
    if "not calibrated" in e[5]:
        return "uncal"
    if "busy" in e[5]:
        return "busy with another run (./run-fleet-pi.sh stopall , then start again)"
    for _ in range(ACK_TRIES):
        m2 = bus.mark()
        bus.send(name, "fpose 0 0 0 0.3 1")
        if bus.wait(name, lambda k, r, v: k == "D" and r == "FOLLOW" and len(v) >= 10 and v[3] != "nopose"
                    and abs(float(v[7])) < 0.5 and abs(float(v[8])) < 0.5, 1.0, m2):
            return True
    return "the start pose was not taken (fpose)"


def compass_check(bus, name, say):
    """The firmware refuses to drive before a compass check since power-on (`calibrate`). A calibration cut down to its
    wiggle (no spin, no roll: about 4 s) does it; the robot moves a little, so it happens BEFORE the robot is put on
    the mark. The three settings changed for it are put back."""
    st = Settings(bus, name)
    st.put("calib_spin_deg", 0)
    st.put("calib_roll_min_cm", 999)
    st.put("calib_blink_ms", 300)
    m = bus.mark()
    bus.send(name, "calibrate")
    e = bus.wait(name, lambda k, r, v: k == "D" and r == "RUNEND", 30.0, m)
    st.restore()
    return e is not None and not str(e[5][1]).startswith(("failed", "stopped"))


def send_step(bus, name, sid, body):
    """One follower step, acknowledged (queued / dup / started). Returns the mark to wait from, or None."""
    for _ in range(ACK_TRIES):
        m = bus.mark()
        bus.send(name, "fs %d %s" % (sid, body))
        e = bus.wait(name, lambda k, r, v: k == "D" and r == "STEP" and len(v) >= 3 and v[1] == str(sid), ACK_RESEND_S * 2, m)
        if e is not None:
            return m
    return None


def wait_step(bus, name, sid, since, limit_s):
    """Wait for step sid to end. Returns ('done', info) / ('failed', info) / ('timeout', '')."""
    end = time.time() + limit_s
    while time.time() < end:
        if name in bus.stopped:
            raise Stopped("%s was stopped from outside" % name)
        e = bus.wait(name, lambda k, r, v: k == "D" and r == "STEP" and len(v) >= 3 and v[1] == str(sid)
                     and v[2] in ("done", "failed", "dropped", "halted", "bad", "full"), 0.5, since)
        if e is not None:
            if e[5][2] != "done":
                # a step that ends early may be the first sign of a stop from outside (stopall, a lift, the cancel
                # button): the run's own end record follows within the firmware's 1 s settle and end flash
                if bus.wait(name, lambda k, r, v: k == "D" and r == "RUNEND", 2.5, since) is not None and name in bus.stopped:
                    raise Stopped("%s was stopped from outside" % name)
            return ("done" if e[5][2] == "done" else "failed"), (e[5][8] if len(e[5]) > 8 else e[5][2])
    return "timeout", ""


def drive_gyro(bus, name, steps, speed, on_leg=None):
    """The steps (gt_math.square_steps, or one straight) through the step follower, one at a time. Returns
    (ok, why, own pose (x, y, th), run id). The follow run is left running; the caller stops it."""
    sid = 0
    for st in steps:
        sid += 1
        if st[0] == "D":
            body = "D %.2f %.2f %.2f %.2f %.1f %.1f 0 -" % (st[1], st[2], st[3], st[4], st[5], speed)
            nominal = math.hypot(st[3] - st[1], st[4] - st[2]) / speed
        else:
            body = "T %.1f -" % st[1]
            nominal = 3.0
        since = send_step(bus, name, sid, body)
        if since is None:
            return False, "step %d was not acknowledged (WiFi?)" % sid, None
        res, info = wait_step(bus, name, sid, since, nominal * STEP_SLACK + STEP_BASE_S)
        if on_leg:
            on_leg(sid, st, res)
        if res != "done":
            return False, "step %d (%s) %s%s" % (sid, "drive" if st[0] == "D" else "turn", res,
                                                 (": " + info) if info else ""), None
    time.sleep(STILL_AFTER_S)
    e = bus.last(name, "FOLLOW")
    if e is None:
        return False, "no FOLLOW record at the end", None
    v = e[5]
    return True, "", (float(v[7]), float(v[8]), float(v[9]))


def firmware_run(bus, name, exp, rtype, limit_s):
    """One short firmware run (`run straight`, `run turn`): its record and its RUNEND. Returns (record values or
    None, result words, run id)."""
    m = bus.mark()
    bus.send(name, "run %s" % exp)
    e0 = bus.wait(name, lambda k, r, v: (k == "D" and r == "RUNINFO") or (k == "M" and ("not calibrated" in v or "busy" in v)),
                  3.0, m)
    if e0 is None:
        bus.send(name, "run %s" % exp)
        e0 = bus.wait(name, lambda k, r, v: (k == "D" and r == "RUNINFO") or (k == "M" and ("not calibrated" in v or "busy" in v)),
                      3.0, m)
    if e0 is None or e0[3] == "M":
        return None, "the robot did not start `run %s`%s" % (exp, (": " + e0[5]) if e0 else ""), ""
    end = time.time() + limit_s
    while time.time() < end:
        if name in bus.stopped:
            raise Stopped("%s was stopped from outside" % name)
        e = bus.wait(name, lambda k, r, v: k == "D" and r == "RUNEND", 0.5, m)
        if e is not None:
            if str(e[5][1]).startswith("stopped"):
                raise Stopped("%s was stopped from outside (%s)" % (name, e[5][1]))
            rec = bus.last(name, rtype, m)
            return (rec[5] if rec else None), str(e[5][1]), str(e[5][0])
    return None, "no end record within %.0f s" % limit_s, ""


def drive_wheels(bus, name, steps, st, ws, on_leg=None):
    """The same steps as short firmware runs closed on the WHEELS alone: `run straight` (the library's move()) for a
    side, `run turn` with turn_method 0 (the library's rotate()) for a corner. Returns (ok, why, pose by wheel
    odometry, pose with the gyro's heading, run ids). The poses chain each run's own record: STRAIGHT gives the
    library's odometry in the side's own frame (x wheel_scale = cm), TURN the wheel-counted and gyro-counted turn."""
    x = y = th = thg = 0.0
    ids = []
    prev_h = 0.0
    k = 0
    for s in steps:
        k += 1
        if s[0] == "D":
            d = math.hypot(s[3] - s[1], s[4] - s[2])
            st.put("straight_cm", d)
            st.put("straight_rpm", 0)
            rec, res, rid = firmware_run(bus, name, "straight", "STRAIGHT", d / 5.0 * STEP_SLACK + STEP_BASE_S + 4)
            if rec is None or res != "done":
                return False, "side %d: %s" % ((k + 1) // 2, res), None, None, ids
            ox, oy, oth, dyaw = float(rec[5]) * ws, float(rec[6]) * ws, float(rec[7]), float(rec[8])
            c, sn = math.cos(math.radians(th)), math.sin(math.radians(th))
            x, y = x + ox * c - oy * sn, y + ox * sn + oy * c
            th, thg = th + oth, thg + dyaw
            prev_h = s[5]
        else:
            turn = M.wrap180(s[1] - prev_h)
            st.put("turn_n", 1)
            st.put("turn_alt", 0)
            st.put("turn_method", 0)
            st.put("turn_deg", turn)
            rec, res, rid = firmware_run(bus, name, "turn", "TURN", STEP_BASE_S + 8)
            if rec is None or res != "done":
                return False, "corner %d: %s" % (k // 2, res), None, None, ids
            th, thg = th + float(rec[8]), thg + float(rec[5])
            prev_h = s[1]
        ids.append(rid)
        if on_leg:
            on_leg(k, s, "done")
    time.sleep(STILL_AFTER_S)
    return True, "", (x, y, M.wrap180(th)), (x, y, M.wrap180(thg)), ids


# ============================================================================================== the session
class Session:
    def __init__(self, a):
        self.a = a
        self.test = a.test
        stamp = time.strftime("%Y%m%d-%H%M%S")
        self.dir = a.out or os.path.join(REPO, "logs", "%s-groundtruth-%s%s" % (stamp, a.test, "-dryrun" if a.dry else ""))
        os.makedirs(self.dir, exist_ok=True)
        self.name = os.path.basename(self.dir.rstrip("/"))
        self.tee = Tee(os.path.join(self.dir, "gt_log.txt"))
        self.say = self.tee.say
        self.body = tuple(float(v) for v in a.body.split(","))
        self.lay = M.layout(a.board, a.side, a.speed, self.body[0], self.body[1])
        self.side = self.lay["side"]
        self.sim = None
        self.bus = None
        self.rows = []
        self.info = {}
        self.runs_path = os.path.join(self.dir, "gt_runs.csv")
        self.t0 = time.time()

    # ---- the simulated board (--dry) ---------------------------------------------------------------
    def start_dry(self):
        loopback_up()
        sd = os.path.join(self.dir, "sim")
        os.makedirs(sd, exist_ok=True)
        names = ["Left", "Center", "Right"]
        b = self.a.board
        m = {"format": "alvik-fleet-map", "version": 1, "notes": "ground-truth dry run: the home plywood, open edges",
             "floor": {"x_min": 0, "y_min": 0, "x_max": b, "y_max": b},
             "sides": {"x_min": "open", "x_max": "open", "y_min": "open", "y_max": "open"},
             "robot": {"length_cm": self.body[0], "width_cm": self.body[1], "front_offset_cm": self.body[0] / 2},
             "obstacles": [], "mission": {"name": "groundtruth", "planner": {"cruise_cms": self.a.speed}},
             "robots": [{"name": n, "start": [10.0 + 12.0 * i, b - 8.0, 90.0]} for i, n in enumerate(names)]}
        mp = os.path.join(sd, "board_map.json")
        json.dump(m, open(mp, "w"), indent=1)
        cmd = [PY, os.path.join(TOOLS, "sim", "fleet_sim.py"), "--map", mp, "--out", sd, "--seed", str(self.a.seed),
               "--fix-hz", "0", "--persist", "--max-s", "7200", "--quiet", "--tof-robots", "0", "--start-noise", "0"]
        if self.a.dry_camera:
            self.calib = os.path.join(sd, "table_camera.json")
            cmd += ["--serve-live", "8765", "--live-calib-out", self.calib, "--live-fps", "6"]
            self.a.stream = "127.0.0.1:8765"
            self.a.calib = self.calib
        else:
            self.a.stream = ""
        if not any(x.startswith("--fw") for x in self.a.sim_arg):
            for n in names:                       # the home robots' firmware: only its commands may be used
                cmd += ["--fw", "%s=2026-11-05d" % n]
        for x in self.a.sim_arg:
            cmd.append(x)
        self.sim = subprocess.Popen(cmd, stdout=open(os.path.join(sd, "sim_stdout.txt"), "a"), stderr=subprocess.STDOUT)
        self.a.robot = ["127.0.0.%d" % (2 + i) for i in range(len(names))]
        self.say("Practice run: simulated robots on a simulated %g cm board, and a simulated tape measure. Nothing real moves." % b)
        time.sleep(2.5 if not self.a.dry_camera else 6.0)

    def stop_dry(self):
        if self.sim is not None and self.sim.poll() is None:
            self.sim.send_signal(signal.SIGTERM)          # our own child, by its process id
            try:
                self.sim.wait(8)
            except subprocess.TimeoutExpired:
                self.sim.kill()

    # ---- start -------------------------------------------------------------------------------------
    def open(self):
        a = self.a
        if a.dry:
            self.start_dry()
        self.bus = Bus(self.dir, a.robot)
        self.frames = FrameSaver("" if a.no_camera else a.stream, self.say)
        self.frames.start()
        if a.calib and os.path.exists(a.calib):
            shutil.copy(a.calib, os.path.join(self.dir, "camera_calib.json"))
        self.nick = SimNick(self.say, self.bus, self.lay, self.body, a.seed) if a.dry else Keyboard(self.say)
        def listen(secs):
            t0 = time.time()
            while time.time() - t0 < secs and not all(r in self.bus.link.robots() for r in a.robots):
                time.sleep(0.25)
                self.bus.link.send_all("ping")
                for ip in list(a.robot) + ["255.255.255.255"]:
                    try:
                        self.bus.link.send_ip(ip, "wake")   # a robot in its sleep check-in stays awake on this
                    except OSError:
                        pass                                # no route for the broadcast (a test's own network)
            return self.bus.link.robots()
        heard = listen(FOUND_S)
        missing = [r for r in a.robots if r not in heard]
        self.say("Robots heard: %s" % (", ".join(heard) or "none"))
        if missing and not a.dry:
            # a robot asleep after an earlier run hears nothing until its next check-in; a power-on wakes it at once
            self.nick.ask("NOT heard: %s. If it is off or asleep: slide its power switch OFF, then ON, wait until its "
                          "lights come on, then press Enter. (Enter alone: carry on without it.)" % ", ".join(missing), "enter")
            heard = listen(FOUND_S * 3)
            missing = [r for r in a.robots if r not in heard]
            self.say("Robots heard: %s" % (", ".join(heard) or "none"))
        if missing:
            self.say("Carrying on without: %s." % ", ".join(missing))
        self.robots = [r for r in a.robots if r in heard]
        self.info = dict(version=VERSION, math_version=M.VERSION, test=self.test, session=self.name, mode=a.mode,
                         started=time.strftime("%Y-%m-%d %H:%M:%S"), dry=bool(a.dry), board_cm=a.board,
                         side_cm=self.side, speed_cms=a.speed, runs=a.runs, body_cm=list(self.body),
                         wheelbase_cm=M.WHEELBASE_CM, layout=self.lay, robots={},
                         chosen=dict(side_step_cm=M.SIDE_STEP_CM, speed_cms=M.DEFAULT_SPEED_CMS, runs=M.DEFAULT_RUNS,
                                     frame_hz=FRAME_HZ, still_before_s=STILL_BEFORE_S, still_after_s=STILL_AFTER_S),
                         camera=bool(self.frames.alive))
        self.save_info()
        return bool(self.robots)

    def save_info(self):
        with open(os.path.join(self.dir, "gt_session.json"), "w") as f:
            json.dump(self.info, f, indent=1)

    def save_runs(self):
        with open(self.runs_path, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=RUN_COLUMNS)
            w.writeheader()
            for r in self.rows:
                w.writerow({k: r.get(k, "") for k in RUN_COLUMNS})

    # ---- one robot, before its runs ----------------------------------------------------------------
    def prepare(self, name):
        bus, say = self.bus, self.say
        stt = bus.status(name)
        if stt is None:
            say("%s does not answer `status`: left out." % name)
            return None
        if stt["state"] == "running":
            say("%s is in the middle of another run. Stop it first: ./run-fleet-pi.sh stopall . Left out." % name)
            return None
        say("%s: firmware %s, battery %d %%." % (name, stt["firmware"], stt["battery"]))
        if stt["battery"] < BATTERY_FLOOR:
            say("  Its battery is under %d %%: wheel speed sags on a low battery. Better charged first; carrying on." % BATTERY_FLOOR)
        bad = [k for k, v in SAFE_SETTINGS if not bus.set(name, k, v)]
        if any(k in bad for k in MUST_READ_BACK):
            say("%s did not confirm its edge guard / tilt stop (%s): it will not be driven." % (name, ", ".join(bad)))
            return None
        if bad:
            say("  (not confirmed, carrying on: %s)" % ", ".join(bad))
        info = dict(stt, wheel_scale=bus.get(name, "wheel_scale"), gyro_scale=bus.get(name, "gyro_scale"),
                    gyro_drift_dps=bus.get(name, "gyro_drift_dps"))
        say("  Its saved corrections: wheel_scale %s, gyro_scale %s, gyro_drift_dps %s." % (
            info["wheel_scale"], info["gyro_scale"], info["gyro_drift_dps"]))
        # the compass check, before the robot is put on its mark (it wiggles)
        r = follow_start(bus, name, say)
        if r == "uncal":
            self.nick.ask("%s needs its compass check first (a small wiggle, 4 seconds). Stand it anywhere near the "
                          "MIDDLE of the board, nothing within a hand's width of it, and press Enter." % name)
            if self.a.dry:
                self.nick.bus.ask(name, "simctl move %.1f %.1f 90" % (self.a.board / 2, self.a.board / 2),
                                  lambda k, r_, v: k == "M" and "moved to" in v)
            if not compass_check(bus, name, say):
                say("%s's compass check did not finish: left out." % name)
                return None
            say("  Compass check done.")
        elif r is True:
            bus.stop_robot(name)
        else:
            say("%s: %s. Left out." % (name, r))
            return None
        self.info["robots"][name] = info
        self.save_info()
        return info

    # ---- one run -----------------------------------------------------------------------------------
    def one_run(self, name, info, direction, k, n_total, label):
        a, bus, say, nick = self.a, self.bus, self.say, self.nick
        test = self.test
        row = dict(session=self.name, test=test, robot=name, mode=a.mode, direction=direction, run=k, valid=0,
                   side_cm=self.side if test == "umbmark" else "", cmd_cm=M.TAPE100_CM if test == "tape100" else "",
                   speed_cms=a.speed, firmware=info["firmware"], wheel_scale=info["wheel_scale"],
                   gyro_scale=info["gyro_scale"], gyro_drift_dps=info["gyro_drift_dps"])
        say("")
        say("=" * 78)
        if test == "umbmark":
            say("%s, run %d of %d: a %g cm square to its %s (%s)." % (
                name, k, n_total, self.side, "LEFT" if direction == "ccw" else "RIGHT",
                "counter-clockwise" if direction == "ccw" else "clockwise"))
            where = "the SQUARE mark (the strip parallel to the board's edge), facing AWAY from that edge"
        else:
            say("%s, run %d of %d: %g cm straight along the board's diagonal." % (name, k, n_total, M.TAPE100_CM))
            where = "the STRAIGHT mark (the strip across the corner), facing the far corner"
        nick.place(name, test)
        ans = nick.ask("Put %s on %s:\n   its BACK flat against the tape's edge, its two back corners on the two pen marks.\n"
                       "Take your hands away; nothing else on the board. Then press Enter.   (s + Enter: skip this run, "
                       "q + Enter: finish now)" % (name, where), "enter").lower()
        if ans == "q":
            raise Quit()
        if ans == "s":
            row.update(result="skipped", note="skipped by Nick")
            return row
        fdir = self.frames.begin(os.path.join(self.dir, "frames", "%s-%s-%s-%02d" % (name, test, direction, k)))
        row["frames"] = os.path.relpath(fdir, self.dir) if fdir else ""
        row["t_start"] = "%.3f" % time.time()
        legs = []

        def on_leg(sid, st, res):
            legs.append(["%.3f" % time.time(), sid, st[0], res])
        steps = M.square_steps(self.side, direction) if test == "umbmark" else [("D", 0.0, 0.0, M.TAPE100_CM, 0.0, 0.0)]
        st = Settings(bus, name)
        ok, why, own, own_g, ids = False, "", None, None, []
        try:
            say("%s is driving. To stop it: Ctrl+C here, or ./run-fleet-pi.sh stopall in another window." % name)
            if a.mode == "gyro":
                r = follow_start(bus, name, say)
                if r is not True:
                    why = "not started: %s" % ("no compass check" if r == "uncal" else r)
                else:
                    rid = bus.last(name, "RUNINFO")
                    ids = [rid[5][0]] if rid else []
                    time.sleep(STILL_BEFORE_S)
                    ok, why, own = drive_gyro(bus, name, steps, a.speed, on_leg)
                    row["own_source"] = "follower pose (wheels for distance, gyro for heading)"
            else:
                st.put("start_nudge_cm", 0)
                time.sleep(STILL_BEFORE_S)
                ok, why, own, own_g, ids = drive_wheels(bus, name, steps, st, info["wheel_scale"] or 1.0, on_leg)
                row["own_source"] = "library odometry (wheels alone), chained over the short runs"
        except Stopped as e:
            ok, why = False, "STOPPED: %s" % e
        except KeyboardInterrupt:
            bus.stop_all()
            ok, why = False, "STOPPED: Ctrl+C"
            say("\nStop sent to every robot.")
        finally:
            if a.mode == "gyro":
                bus.stop_robot(name)
            st.restore()
            row["t_end"] = "%.3f" % time.time()
            time.sleep(0.6)
            self.frames.end()
        if legs and fdir:
            with open(os.path.join(fdir, "legs.csv"), "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["t", "step", "kind", "result"])
                w.writerows(legs)
        row["run_ids"] = " ".join(ids)
        stt = bus.status(name)
        row["battery"] = stt["battery"] if stt else ""
        if not ok:
            row.update(result="failed", note=why)
            say("")
            say("This run does NOT count: %s." % why)
            if "edge" in why or "tilt" in why:
                say("The robot's own edge guard stopped it. Lift it back to the middle of the board.")
            if why.startswith("STOPPED"):
                raise Quit(row)
            return row
        if own:
            row.update(own_x="%.2f" % own[0], own_y="%.2f" % own[1], own_th="%.2f" % own[2])
        if a.mode == "wheels" and own:
            row.update(wheel_x="%.2f" % own[0], wheel_y="%.2f" % own[1], wheel_th="%.2f" % own[2])
            row["note"] = "heading by the gyro over the same run: %.2f deg" % own_g[2]
        # ---- the tape
        say("")
        say("%s has stopped. DO NOT move it yet. Measure with the tape measure, in cm (one decimal: 3.4)." % name)
        while True:
            if test == "umbmark":
                qs = ["1 of 3. LEFT back corner: how far IN FRONT of the tape's edge?   (behind the edge: a minus sign, e.g. -1.2)",
                      "2 of 3. RIGHT back corner: how far IN FRONT of the tape's edge?  (behind: minus)",
                      "3 of 3. LEFT back corner: how far to the RIGHT of its pen mark, measured along the tape?   (to the left: minus)"]
            else:
                qs = ["1 of 2. From the LEFT pen mark straight to the robot's LEFT back corner: how many cm?",
                      "2 of 2. From the RIGHT pen mark straight to the robot's RIGHT back corner: how many cm?"]
            vals, redo = [], False
            for q in qs:
                while True:
                    t = nick.ask(q + "\n   (r + Enter: this run does not count, e.g. the robot was touched)", "measure",
                                 dict(robot=name))
                    if t.lower() == "r":
                        redo = True
                        break
                    v = parse_cm(t)
                    if v is None:
                        say("   That is not a number. Type it like 3.4 or -0.5.")
                        continue
                    vals.append(v)
                    break
                if redo:
                    break
            if redo:
                row.update(result="discarded", note="discarded by Nick at the tape")
                return row
            why_not = self.plausible(test, vals)
            if why_not:
                say("   Those cannot all be right: %s. Measure the three again." % why_not if test == "umbmark"
                    else "   Those cannot both be right: %s. Measure the two again." % why_not)
                if nick.sim:
                    row.update(result="discarded", note="simulated tape implausible: %s" % why_not)
                    return row
                continue
            break
        row["tape_1"], row["tape_2"] = vals[0], vals[1]
        if test == "umbmark":
            row["tape_3"] = vals[2]
            x, y, th = M.pose_from_corners(vals[0], vals[1], vals[2], self.body[0], self.body[1])
            row.update(meas_x="%.2f" % x, meas_y="%.2f" % y, meas_th="%.2f" % th)
            say("   Noted: its middle is %.1f cm %s and %.1f cm to the %s of where it started, turned %.1f deg to the %s." % (
                abs(x), "ahead" if x > -0.05 else "behind", abs(y), "left" if y > -0.05 else "right", abs(th),
                "left" if th > -0.05 else "right"))
            if own:
                say("   The robot itself believes: %.1f cm ahead, %.1f cm left, turned %.1f deg." % tuple(
                    round(q, 1) + 0.0 for q in own))
        else:
            d, th = M.straight_from_ticks(vals[0], vals[1], self.body[0], self.body[1])
            row.update(meas_x="%.2f" % d, meas_y="", meas_th="%.2f" % th)
            say("   Noted: it travelled %.1f cm by the tape and ended turned %.1f deg to the %s." % (
                d, abs(th), "left" if th >= 0 else "right"))
            if own:
                say("   The robot itself believes it travelled %.1f cm." % own[0])
        row.update(valid=1, result="done")
        return row

    def plausible(self, test, v):
        """Readings that cannot be right, in words ('' when they can). Limits from the geometry, not chosen: the two
        back corners are one body width apart, and a robot more than a square's side from its mark has left its path."""
        w = self.body[1]
        if test == "umbmark":
            if abs(v[1] - v[0]) > w:
                return "the two back corners differ by %.1f cm, more than the robot is wide (%.1f cm)" % (abs(v[1] - v[0]), w)
            if max(abs(q) for q in v) > self.side:
                return "one is more than the square's side (%g cm) from the mark" % self.side
        else:
            if abs(v[1] - v[0]) > w:
                return "they differ by %.1f cm, more than the robot is wide (%.1f cm)" % (abs(v[1] - v[0]), w)
            if not (M.TAPE100_CM / 2 <= (v[0] + v[1]) / 2 <= self.a.board * 1.5):
                return "a %g cm drive cannot end %.1f cm from the mark" % (M.TAPE100_CM, (v[0] + v[1]) / 2)
        return ""

    # ---- the whole test ----------------------------------------------------------------------------
    def run(self):
        a, say = self.a, self.say
        n = a.runs
        plan = []
        for name in self.robots:
            if self.test == "umbmark":
                plan.append((name, [("ccw" if i % 2 == 0 else "cw", i // 2 + 1) for i in range(2 * n)]))
            else:
                plan.append((name, [("straight", i + 1) for i in range(n)]))
        per = self.minutes_per_run()
        say("")
        say("Plan: %s. About %.0f minutes in all (%.1f min a run with the measuring)." % (
            "; ".join("%s x %d" % (nm, len(rs)) for nm, rs in plan), per * sum(len(rs) for _, rs in plan) + 1.0 * len(plan), per))
        say("Only the robot being tested may be on the board. The others: off the board, or switched off.")
        try:
            for name, runs in plan:
                say("")
                say("#" * 78)
                say("%s" % name)
                for other in self.robots:
                    if other != name:
                        self.nick.clear_board(other)
                info = self.prepare(name)
                if info is None:
                    continue
                for i, (direction, k) in enumerate(runs):
                    row = self.one_run(name, info, direction, k if self.test == "tape100" else i + 1, len(runs), "")
                    row["run"] = i + 1
                    self.rows.append(row)
                    self.save_runs()
                self.nick.ask("%s is finished. Take it off the board (or switch it off) and press Enter." % name, "enter")
                self.nick.clear_board(name)
        except Quit as q:
            if q.args and isinstance(q.args[0], dict):
                self.rows.append(q.args[0])
            say("")
            say("Finishing now with the runs made so far.")
        except KeyboardInterrupt:
            self.bus.stop_all()
            say("\nCtrl+C: stop sent to every robot. Finishing with the runs made so far.")
        self.save_runs()
        good = sum(1 for r in self.rows if str(r.get("valid")) == "1")
        self.info.update(ended=time.strftime("%Y-%m-%d %H:%M:%S"), minutes=round((time.time() - self.t0) / 60.0, 1),
                         valid_runs=good, all_runs=len(self.rows))
        self.save_info()
        say("")
        say("%d runs measured (%d did not count). Saved in %s" % (good, len(self.rows) - good, self.dir))
        return good

    def minutes_per_run(self):
        """Estimated from the path and the speed, plus the time to measure, type and put the robot back."""
        if self.test == "umbmark":
            drive = 4 * (self.side / self.a.speed + 1.5) + 4 * 3.0 + 4.0
            if self.a.mode == "wheels":
                drive += 8 * 3.5
            return (drive + 60.0) / 60.0
        return (M.TAPE100_CM / self.a.speed + 6.0 + 45.0) / 60.0

    def close(self):
        try:
            if self.bus:
                self.bus.close()
        finally:
            if getattr(self, "frames", None):
                self.frames.close()
            self.stop_dry()


def print_mark(a, say=print):
    lay = M.layout(a.board, a.side, a.speed, *[float(v) for v in a.body.split(",")])
    sq, sg = lay["square"], lay["straight"]
    say("Where the tape goes (board %g x %g cm; stand at one edge, call it the NEAR edge):" % (lay["board"], lay["board"]))
    say("")
    say(" SQUARE mark (umbmark): a strip of masking tape about 20 cm long, parallel to the near edge,")
    say("   its FAR edge (the edge away from you) %.1f cm from the near edge of the board," % sq["strip_from_near_edge"])
    say("   centred on the board's middle. On the tape's far edge, two pen marks:")
    say("   %.1f cm and %.1f cm from the board's LEFT edge (the robot's two back corners)." % (
        sq["left_tick_from_left_edge"], sq["right_tick_from_left_edge"]))
    say("   The robot stands beyond the tape, its back against the tape's far edge, facing away from you.")
    say("   Square side %g cm; the robot's middle stays %.1f cm or more from every edge (it needs %.1f)." % (
        lay["side"], sq["room_cm"], sq["need_cm"]))
    say("")
    say(" STRAIGHT mark (tape100): at the near-left corner. Make a pencil dot on the near edge and one on the left edge,")
    say("   each %.1f cm from that corner. A strip of tape between the two dots (its middle 20 cm is enough)," % sg["along_each_edge"])
    say("   the tape lying on the CORNER's side of that line. On the tape's edge away from the corner, mark the middle")
    say("   (%.1f cm from each dot), then two pen marks %.2f cm either side of it (the back corners)." % (
        sg["along_each_edge"] / math.sqrt(2.0), float(a.body.split(",")[1]) / 2))
    say("   The robot stands with its back against that edge, facing the far-right corner.")
    say("   Its middle stays %.1f cm or more from every edge (it needs %.1f)." % (sg["room_cm"], sg["need_cm"]))
    return lay


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("test", choices=["tape100", "umbmark", "mark"])
    ap.add_argument("--robot", action="append", default=[], help="a robot's address (repeatable; run-fleet-pi.sh gives the site's)")
    ap.add_argument("--robots", default="", help="names, comma separated (default: tape100 Left; umbmark Left,Center,Right)")
    ap.add_argument("--runs", type=int, default=0, help="tape100: runs (default 5); umbmark: runs EACH way per robot (default %d)" % M.DEFAULT_RUNS)
    ap.add_argument("--mode", choices=["gyro", "wheels"], default="gyro")
    ap.add_argument("--speed", type=float, default=M.DEFAULT_SPEED_CMS, help="cm/s of the gyro-mode drives")
    ap.add_argument("--board", type=float, default=M.BOARD_CM, help="the square board's side, cm")
    ap.add_argument("--side", type=float, default=None, help="the square's side, cm (default: the largest that keeps the clearance)")
    ap.add_argument("--body", default="%g,%g" % (M.BODY_L_CM, M.BODY_W_CM), help="the robot's body, length,width cm")
    ap.add_argument("--stream", default="127.0.0.1:8000", help="the recorder's pictures")
    ap.add_argument("--calib", default="", help="the overhead camera's floor calibration (copied into the session)")
    ap.add_argument("--no-camera", action="store_true")
    ap.add_argument("--out", default="", help="session folder (default logs/<date-time>-groundtruth-<test>)")
    ap.add_argument("--dry", action="store_true", help="practice: simulated robots and a simulated tape measure")
    ap.add_argument("--dry-camera", action="store_true", help="--dry with the simulated overhead camera too")
    ap.add_argument("--sim-arg", action="append", default=[], help="(--dry) an option for tools/sim/fleet_sim.py")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--no-analysis", action="store_true")
    a = ap.parse_args(argv)
    if a.test == "mark":
        print_mark(a)
        return 0
    a.robots = [r for r in (a.robots or ("Left" if a.test == "tape100" else "Left,Center,Right")).split(",") if r]
    if a.runs <= 0:
        a.runs = 5 if a.test == "tape100" else M.DEFAULT_RUNS
    lay = M.layout(a.board, a.side, a.speed)
    k = lay["square"] if a.test == "umbmark" else lay["straight"]
    if k["room_cm"] < k["need_cm"]:
        print("REFUSED: on a %g cm board this path would bring the robot's middle within %.1f cm of an edge; it needs "
              "%.1f cm (its half diagonal + stopping distance + blind drift). Nothing moved." % (a.board, k["room_cm"], k["need_cm"]))
        return 2
    s = Session(a)
    good = 0
    try:
        s.say("Ground truth by tape: %s (%s), %s turns. Session %s" % (
            a.test, VERSION, "gyro" if a.mode == "gyro" else "wheel-only", s.name))
        if not s.open():
            s.say("No robot answered. Nothing moved.")
            return 1
        good = s.run()
    finally:
        s.close()
    if good and not a.no_analysis:
        try:
            import gt_analyze
            gt_analyze.main([s.dir])
        except Exception as e:  # noqa: BLE001
            print("The analysis did not run (%s). The measurements are safe in %s; run it later with:\n"
                  "  python3 tools/groundtruth/gt_analyze.py %s" % (e, s.runs_path, s.dir))
    print("SESSION %s" % s.dir)
    return 0 if good else 1


if __name__ == "__main__":
    sys.exit(main())
