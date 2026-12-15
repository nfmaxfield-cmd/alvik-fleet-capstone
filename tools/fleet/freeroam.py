#!/usr/bin/env python3
"""Home free roam (MIRLT, 2026-11-05): Left, Center and Right moving at the same time, all the time, on the home board
until each battery reaches 10 % (or the time cap, 4 h), unattended on the home Pi, then everything uploaded.

Nick, 5 Nov: "Continuous simultaneous movement of multiple robots is the accomplishment, that's a trophy. Everything
else is bonus." 11:23: "the trophy is shiniest if they never stop moving".

    python3 tools/fleet/freeroam.py run [--hours 4] --robot IP ... --stream 127.0.0.1:8000 --calib C.json
    python3 tools/fleet/freeroam.py run --dry [--hours 0.5] [--sim-minutes 30]     the simulator (fleet_sim.py), no robots
    python3 tools/fleet/freeroam.py status [--dir logs/<...>-freeroam]
    python3 tools/fleet/freeroam.py report <folder>                                   the report again
run-fleet-pi.sh starts it in tmux session "freeroam" (./run-fleet-pi.sh freeroam [hours]), so it keeps running when
the SSH window closes or Tailscale is switched to another account.

  start   (robots) the remote ladder's L0 (find the robots by their lights, battery, firmware, the edge guard) and L1
          (calibrate; kept when calibrated today on this power-on), a heading crawl for a robot whose heading is not
          known; (--dry) the simulated board, robots at random spots 30 cm in and 40 cm apart
  roam    the camera bridge (cam_bridge.py, every robot followed from where L0 found it), then the controller
          (freeroam_core.py: balanced menu, reservations, fallbacks, reflex, dead reckoning, battery) at 20 Hz;
          every robot in follow mode, its watchdog on (firmware 2026-11-05b), its edge guard and own border on
  end     every robot parked and stopped at 10 % (asleep: `sleep 0`, switch off and on to wake), or the time cap, or
          the card nearly full (diskguard), or Ctrl+C / freeroam-stop: every robot stops; the logs, the camera track and
          the report (report.md + charts) in logs/<date-time>-freeroam/; run-fleet-pi.sh uploads it.
"""
import argparse
import collections
import csv
import datetime as dt
import glob
import json
import math
import os
import queue
import random
import re
import signal
import socket
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.dirname(HERE)
REPO = os.path.dirname(TOOLS)
for p in (HERE, TOOLS):
    if p not in sys.path:
        sys.path.insert(0, p)

import freeroam_core as FC   # noqa: E402
import safety_group as _SG   # noqa: E402
FW_STALL_CUT_MS = 700   # (e32) firmware 2026-12-11e32's stall_cut_ms default (params.h), sent at every start. Chosen there
PASS_FAST = _SG.flag("MIRLT_PASS_FAST")               # (e29) speed-only changes to the pass, same results
RAW_BATCH = _SG.value("MIRLT_RAW_BATCH") == "pass"   # (e29) a robot's RAW rows into its filter once per pass (runs)
PASS_CLOCK = _SG.value("MIRLT_PASS_CLOCK") == "now"  # (e29) messages at their arrival, the tick after the fixes
RAW_SPAN_S = 0.25       # (e29) CHOSEN: a merged run of RAW rows spans at most this (the motion model's integration
                        # step: 2.5 cm at the top speed, 23 deg at the fastest turn). DOE: no (a numerical setting)
OBSTACLE_POINTS = _SG.flag("MIRLT_OBSTACLE_POINTS")   # (e26d) the bridge's polygon obstacle message read
KEPT_OUT_LOUD = _SG.flag("MIRLT_KEPT_OUT_LOUD")       # (e26d) robots kept out named in state.json and the status

PY = sys.executable
VERSION = "freeroam-runner-2026-12-15e35"   # e35: the planner's ground is what a camera sees (MIRLT_CAMERA_COVERAGE); each robot's learned edge settings sent (MIRLT_EDGE_LEARNED); the dry run on the site's board with a bounded placement (dry_starts) and its own settings folder for every site (MIRLT_DRY_ISOLATE); the start discovery's scale guard (a cut-short proof drive redone once, no shrink below a measured table on weak evidence: MIRLT_SCALE_GUARD). Before: "freeroam-runner-2026-12-14e34"   # e34: the site's edge policy handed to the controller (MIRLT_EDGE_POLICY); this computer's RAW row cost measured at the start (row_cost_probe / row_cost_here) so the controller sets each robot's raw_hz (MIRLT_RAW_RATE); the named robots (--robots) reach the ladder's start. Before: "freeroam-runner-2026-12-12e33"   # e33: heading.csv's columns named up front (HEADERS: its refusal rows kept their text); the RAW rows' commanded wheel rpm (cl_rpm, cr_rpm, firmware 2026-12-12e33) passed to the stall guard (on_wheels cmd=; older firmware: as before). Before: "freeroam-runner-2026-12-11e32"   # e32: the camera clock's fit in its own thread (cam_fit_thread, MIRLT_CAM_CLOCK_SMOOTH); the USB cameras and the throttle flags at the start and end (usb_watch, MIRLT_USB_WATCH); the odometry records of a robot with a recent stall skipped by checkpoints and a failed wheel's put back to the start's (MIRLT_ODO_SAVE_GUARD); the firmware stall cut set at every start (MIRLT_FW_STALL_CUT). Before: "freeroam-runner-2026-12-11e31b"   # e31b (the 10-11 Dec battery-out run): each RAW row's wheel speeds to the failed-wheel check (on_wheels, MIRLT_WHEEL_FAIL); a parked robot's RUNEND, "busy" and "sleeping" answers to its confirmed sleep (on_runend / on_busy / on_sleep_said, MIRLT_SLEEP_CONFIRM); end-of-run calibration saves skip robots the controller refuses (cal_refused, MIRLT_CAL_SAVE_GUARD); phone pushes logged into notify.csv (notify.py). Before: "freeroam-runner-2026-12-10e29"   # e29 (10 Dec run: a 6.9 s pass, robots stood 81 %): the pass's work in pass_work, its tick at the time after the fixes (MIRLT_PASS_CLOCK) and each message handled at its arrival time, steps timed by the robot's STEP ms; a robot's RAW rows merged into its filter once per pass (merge_raw, raw_flush: MIRLT_RAW_BATCH); the clock offsets' running minimum (MIRLT_PASS_FAST); the link process's heartbeats follow the measured horizon (MIRLT_HORIZON). Before: "freeroam-runner-2026-12-10e28c"   # e28c (10 Dec run): MIRLT_STEADY_LEARN=log by default: learned and logged, never sent to a robot (the gyro is learned in integrated-rate units, the firmware multiplies library yaw: saving it would put back an 8 percent heading error). Before: "freeroam-runner-2026-12-10e28a"   # e28 audit (A1, A2): the steady-error values are saved on each robot BEFORE its follow run starts (the firmware refuses corr save while a run goes: e28 sent them after, none was ever saved), only inside the firmware's limits and when they differ from the value in use past their error bar, the value replaced is said, and what the robot uses is read back. Before: "freeroam-runner-2026-12-09e28"   # e28: slow passes profiled into pass_profile.txt (pass_profile.py, MIRLT_PASS_PROFILE); the steady-error learner loaded, sent and saved (steady_learn.py, MIRLT_STEADY_LEARN). Before: "freeroam-runner-2026-12-05e26d"   # e26d (home 5 Dec): every robot the start kept out and left parked on the board is handed to the controller as a keep-out at its camera spot and followed by the camera bridge (MIRLT_PARKED_KEEPOUT); the bridge's polygon obstacle message read (MIRLT_OBSTACLE_POINTS); open speed-zero stretches written at the end (MIRLT_ZEROS_END); robots kept out named in state.json and freeroam-status (MIRLT_KEPT_OUT_LOUD); the link process feeds the watchdogs from its start (MIRLT_LINK_START). Before: "freeroam-runner-2026-12-05e26c"   # e26c: status without --dry shows the newest run, dry or real (the Pi's dry run of 5 Dec showed the 4 Dec night instead). Before: "freeroam-runner-2026-12-05e26b"   # e26b (Nick 5 Dec 10:07): MIRLT_OLD_FW=refuse by default: a robot on old or unknown firmware stops the start before anything moves. Before: "freeroam-runner-2026-12-05e26a"   # e26a (the independent audit of e26): old or unknown firmware flagged at the start, in state.json and in every status (MIRLT_OLD_FW: e26's planning back to e25b's for the run); a link process that died hands the heartbeats back to the planner's pass at once. Before: "freeroam-runner-2026-12-05e26"   # e26 (tracking and planning rebuilt): the NEWEST fix of each batch forwarded per robot (MIRLT_FIX_FORWARD; e25b forwarded the oldest, 1.8 s old, refused by the robots); the odometry record refitted on each robot's own samples (MIRLT_REFIT, odo_trust); no frame-saving threads when the recorder saves them (MIRLT_FRAMES_IN); the link process for heartbeats (MIRLT_LINK_PROCESS); the identity authority gates every forwarded fix (fix_gate_ok); no watchdog stretch with the link process (MIRLT_WD_STRETCH). Before: "freeroam-runner-2026-12-05e25b"   # e25b (audit of e25, F8): the tilt-recovery settings (tilt_pitch_sign, tilt_recover) sent at every start and restart from the safety group (safe_cmds). Before: "freeroam-runner-2026-12-04e25"   # e25 (home 4 Dec): the identity proofs wired (the layer's steady sightings and proven names, the identity light asked of the camera bridge and its answer), the run report's shares weighted by time. Before: "freeroam-runner-2026-11-24e24"   # e24 (the usability audit's B1): Ctrl+C reaches this program even when its parent ignores it (sigint_default.restore). Before: "freeroam-runner-2026-11-13e22"   # e22: shape_live.json every second (each robot's error shape, stage, lost, self-rescue) for Mission Control's map. Before: "freeroam-runner-2026-11-12e21"   # e21: FOLLOW's five new columns (firmware 2026-11-12e21: refused fixes by reason, escapes) and its pos_sd_cm passed to the controller (on_fw_state: the firmware's real gate for the consistency escape); each robot's error shape and stage written into state.json (Mission Control); a searched robot's shape is the tracking layer's focus. Before: "freeroam-runner-2026-11-12e20"   # e20 (camera trust): every bridge fix says its camera (det_of: cam_bridge:<camera>); the site's learned camera trust (camera_trust.TrustBook) loaded at the start from <conf>/camera_trust/<site>.json, hooked into the layer and the controller, saved with every checkpoint and at every end, written into state.json and camera_trust.json in the run folder (Mission Control's Camera trust view); a motion heading from a trusted camera goes with the next fix. Before: "freeroam-runner-2026-11-12e19"   # e19 (the Fable audit H1, H2, H4, 10, 11): the layer gets the robots' stated doubt (proof_fn) and says the whole-camera verdict; a restart re-establishes pose and heading, the follow run always started again (no 20-restart cap); camera test drives while the camera is not trusted. (H1, H2): a dry run has its own settings folder (dry_conf_dir); every pooled fit and workspace save records its source; a real run checks the settings for dry-run data first (dry_check.at_real_start). H1: stop to every robot FIRST at every ending (the time cap, all out, Stop / Ctrl+C / SIGTERM, an error), then each save in its own try (a full card cannot keep stop or the later steps from running); a second signal while ending is said and ignored. Before: "freeroam-runner-2026-11-12e18"   # e18 (Nick 12 Nov decisions 2, 5, 6): the Safety group said at the start and written into run.json; each robot's odometry trust record loaded from the Pi's store (odo_trust.json) and saved at every end and every minute; every calibration correction saved at ANY end (the time cap, Stop / Ctrl+C / SIGTERM, an error: save_corrections in the finally), the wheel and gyro scales in use read back at the start (get); the layer's out-and-back request passed to the controller. Before: "freeroam-runner-2026-11-12e17"   # e17: the layer told who is unaccounted, its corrections (how) to the controller (an fpose, never a fix the robot's filter would refuse), revoked eliminations, the board for the gate's cap, the ML hook (off). Before: "freeroam-runner-2026-11-11e16"
VERSION_E16 = "freeroam-runner-2026-11-11e16"   # e16 (home 11 Nov 08:48): each RAW row's accelerometer (ax, ay) and lift flag to the controller (on_raw_motion: a jolt while standing is a contact; a lift is evidence a person moved it). Before: "freeroam-runner-2026-11-10e14b"   # e14b: a dark picture holds every robot until the camera has adjusted. e14 (10 Nov): the battery floor from MIRLT_MIN_BATTERY, else Mission Control's Advanced, else the site file, said at the start
VERSION_E13 = "freeroam-runner-2026-11-10e13"   # e13 (10 Nov): --readable-map (school: plan only where the camera reads tags; MIRLT_ROAM_READABLE=0 the old whole table)
VERSION_E12 = "freeroam-runner-2026-11-10e12"   # e12 (10 Nov): the bridge's "camera" messages (no pictures) said and logged; one robot held at an edge parked and shown, the others roam on; orderly shutdown
VERSION_E11 = "freeroam-runner-2026-11-09e11"   # e11 (9 Nov school): --alias WIFI=SLOT (names in the run only), --practice-real
VERSION_D = "freeroam-runner-2026-11-07d"   # 11-07d: a robot at an edge makes no proof drive (the run 2 incident d)
VERSION_C = "freeroam-runner-2026-11-07c"   # 11-07c (e10 Phase C): the start's proof drive (start_discovery.py), the proven
                                          # workspace (proven_workspace.py, saved per site), --no-discovery,
                                          # --typed-board, --probe-ahead, --tracking tags (school free roam)
                                          # 11-07b (e09 Phase B): the tracking layer on the bridge's fixes, RAW to each
                                          # robot's filter, pictures (B4), the brick watch on, --pose-source,
                                          # --gyro-heading, --old-tracking, --no-brick-watch
                                          # 11-07a (e08 Phase A): --edge-rule, --pose-rule, --keepout-rule,
                                          # --silent-out, --no-tilt-recovery, --stop-lead; attended runs ask questions
                                          # (Mission Control's card); a failed heading crawl joins held, not out
                                          # 11-05d: --motion curves|stopturn, arc calibration save
VERSION_MONITOR = "freeroam-runner-2026-11-12mc"   # (Mission Control build, 12 Nov) the loop feeds the Pi efficiency monitor (monitor_feed.Feed: work time a pass, picture ages, the detector's numbers; read-only)
VERSION_TAGFREE = "freeroam-runner-2026-11-12tf"   # tag-free (12 Nov): tagfree.attach on the tracking layer (the detector on demand from the recorder's newest pictures, in a worker on the planner's core; overhead heading fused with each robot's own; MIRLT_TAGFREE auto/1/0), its summary in run.json, a fix's heading sigma passed on (kept apart from VERSION so the parallel e18 build's bump does not collide)
HOME_BOARD = (0.0, 0.0, 122.24, 121.92)    # roam.py's board (the home plywood in the floor calibration's cm)
FOLLOW_LOOK_CM = 8.0    # the robots' own front stop while driving: roam.py's 8 (the plywood reads ~10 cm ahead, 12
                        # stopped drives). Another robot's face at the planned gap is 7.9 cm or more away; the reflex
                        # keeps 2.5 cm between the circles (about 6.5 face to face). No DOE: a backstop
FIX_HZ = 10.0           # camera fixes forwarded to each robot a second (run_plan --fix-hz). Not chosen here
TICK_S = 0.05           # the controller's loop (20 a second; the camera bridge sends ~12 fixes a second per robot)
WAKE_AT_START = os.environ.get("MIRLT_WAKE_AT_START", "1") != "0"   # (e22) a start wakes sleeping robots (0: e21's 30 s)
SHAPE_LIVE_S = 1.0      # (e22, 7) Mission Control's live error shapes: Nick's "every second". Not a tuning number
SAFE = ["set safe_edge 3", "set edge_dir 0", "set edge_thr 150", "set edge_n 3", "set edge_bot_cm 11",
        "set bumper_cm 0"]                 # the robots' edge guard (ladder.SAFE; not kept over a power-off)
DISK_CHECK_S = 60.0
READABLE_MIN_CM2 = 2 * 2 * 40.0 * 40.0   # (e13) under this much readable ground (two robots' 40 cm squares, twice) the
                        # limit is ignored and said: a run that could not move is worse. Chosen; no DOE (a floor)



def bridge_pin():
    """(e17) The camera bridge's cores under the core layout (MIRLT_BRIDGE_CORES, set by run-fleet-pi.sh): a taskset
    prefix, or nothing."""
    try:
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "pi"))
        import core_layout as CL
        return CL.bridge_prefix()
    except Exception:  # noqa: BLE001
        return []

def _fnum(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def site_safe_edge(a):
    """--safe-edge, else the site in use's (school 2), else 3."""
    if getattr(a, "safe_edge", None) is not None:
        return int(a.safe_edge)
    try:
        import sites as SI
        import observe as OB
        return OB.site_safe_edge(SI.load(None), 3)
    except Exception:  # noqa: BLE001
        return 3


def safe_cmds(safe_edge=None):
    """(11-05h) SAFE with the edge guard's mode from --safe-edge (default 3, home) and the tilt stop added."""
    import observe as OB
    se = 3 if safe_edge is None else int(safe_edge)
    out = [("set safe_edge %d" % se) if c.startswith("set safe_edge") else c for c in SAFE]
    # (e25b, F8) + the tilt-recovery settings from the safety group (a robot's `save` does not keep them)
    return out + [c for c in OB.safety_commands(se) if not c.startswith(("set safe_edge", "set edge_bot_cm"))] + \
        OB.tilt_param_commands()


def say(s=""):
    try:
        import portable as PT_w
        s = PT_w.laptop_words(s)       # (e35) the laptop's own wording when fleet.py started this
    except Exception:  # noqa: BLE001
        pass
    print(s, flush=True)


def merge_raw(rows, prev_t=None, span_s=None):
    """(e29, MIRLT_RAW_BATCH) A robot's RAW rows (tt, v, w, gz, still, ax, front, line), oldest first, as a few rows for
    its filter: consecutive rows that are all standing or all moving, at most span_s (RAW_SPAN_S) apart from first to
    last, become one row at the last one's time, with speeds and turn rates averaged over the rows' own intervals (the
    distance and the angle they count are kept), the largest jolt, the last front reading and each line sensor's
    largest reading (a drop is not missed). prev_t: the time of the row before the first (None: the rows' own spacing)."""
    span = RAW_SPAN_S if span_s is None else span_s
    out = []
    i, n = 0, len(rows)
    while i < n:
        j = i + 1
        while j < n and rows[j][4] == rows[i][4] and rows[j][0] - rows[i][0] <= span:
            j += 1
        run = rows[i:j]
        if len(run) == 1:
            out.append(run[0])
        else:
            if i > 0:
                p = rows[i - 1][0]
            elif prev_t is not None and 0.0 < run[0][0] - prev_t < 0.5:
                p = prev_t
            else:
                p = run[0][0] - (run[-1][0] - run[0][0]) / (len(run) - 1)
            sw = sv = swv = sg = 0.0
            g_ok = True
            for q in run:
                dt = max(1e-4, q[0] - p)
                p = q[0]
                sw += dt
                sv += q[1] * dt
                swv += q[2] * dt
                if q[3] is None:
                    g_ok = False
                else:
                    sg += q[3] * dt
            axs = [q[5] for q in run if q[5] is not None]
            ax = max(axs, key=abs) if axs else None
            fr = [q[6] for q in run if q[6] is not None]
            lines = [q[7] for q in run if q[7] is not None and len(q[7]) == 3 and all(v is not None for v in q[7])]
            line = tuple(max(L[k] for L in lines) for k in range(3)) if lines else run[-1][7]
            out.append((run[-1][0], sv / sw, swv / sw, sg / sw if g_ok else None, run[0][4], ax,
                        fr[-1] if fr else None, line))
        i = j
    return out


ROW_COST_REF_MS = 0.0508    # (e32) e29_pass_bench.MODEL_COST_MS["row"]: the drain's fitted cost of one RAW row there


def row_cost_probe(n=3000):
    """(e34, MIRLT_RAW_RATE) This computer's time per RAW row of a stand-in for the drain's work on one row (split the
    line, read its floats, merge the rows: merge_raw), in ms. Compared with the same probe on the machine the bench's
    row cost was fitted on (ROW_PROBE_REF_MS) it gives the cost of one real row here (row_cost_here)."""
    line = ("1DDC-3,1256913,0,4.40,-0.80,0.00,0.00,95.00,1.20,0.07,0.21,-0.99,-0.0000,0.0260,-0.9810,0.280,0.490,0.770,"
            "-1.51,0.05,24.64,15.6,123.6,125.9,128.2,126.4,100.0,7.0,50,55,52,96,0,0,-1,-1,0,10.0,10.0")
    t0 = time.process_time()
    rows = []
    for k in range(n):
        v = line.split(",")
        f = [float(x) for x in v[1:]]
        rows.append((k * 0.02, f[6], f[7], f[16], f[6] < 0.5, f[11], f[22], (f[27], f[28], f[29])))
        if len(rows) >= 12:
            merge_raw(rows, None, 0.25)
            rows = []
    return 1000.0 * (time.process_time() - t0) / n


ROW_PROBE_REF_MS = 0.0030   # (e34) MEASURED: row_cost_probe() on the machine the bench was fitted on (the build's
                            # sandbox, median of 5): its drain row there cost ROW_COST_REF_MS


def row_cost_here():
    """(e34) The cost of one RAW row on this computer, seconds: the bench's fitted row cost scaled by this computer's
    probe time against the reference machine's (the median of 3 probes)."""
    q = sorted(row_cost_probe() for _ in range(3))[1]
    return ROW_COST_REF_MS * q / ROW_PROBE_REF_MS / 1000.0


# (e33; 19:05: heading.csv's refusal rows lost their text, the header being the first row's keys) tables whose rows differ:
# every column named up front; a key still not in a table's header goes into its "more" column as key=value
HEADERS = {"heading": ["t", "robot", "kind", "what", "err_deg", "moved_cm", "in_a_row", "cam", "cam_deg", "own_deg",
                       "L_cm", "sigma", "more"]}


class Tables:
    def __init__(self, folder):
        self.dir = folder
        self.w = {}

    def __call__(self, table, row):
        w = self.w.get(table)
        if w is None:
            p = os.path.join(self.dir, table + ".csv")
            f = open(p, "w", newline="", buffering=1)
            w = (csv.DictWriter(f, fieldnames=list(HEADERS.get(table) or row.keys()), extrasaction="ignore"), f)
            w[0].writeheader()
            self.w[table] = w
        if "more" in w[0].fieldnames:
            extra = [k for k in row if k not in w[0].fieldnames]
            if extra:
                row = dict(row, more=";".join("%s=%s" % (k, row[k]) for k in extra))
        try:
            w[0].writerow(row)
        except ValueError:
            pass

    def close(self):
        for _, f in self.w.values():
            try:
                f.close()
            except OSError:
                pass


class Runner:
    """The controller on a live link: robots (alvik_console.Link) and camera fixes (UDP JSON lines)."""

    def __init__(self, a, outdir, names, ips, rect, fix_port=5010, pose_to=None, frames=None, guard=None):
        import alvik_console as AC
        from run_plan import UdpSource
        self.AC = AC
        self.a, self.dir, self.names = a, outdir, list(names)
        self.rect = rect
        self.safe_edge_used = site_safe_edge(a)
        self.params_read = {}
        self.boots = {}
        self.q = queue.Queue()
        # (e11, 9 Nov school) names in the run only: a robot answering with its WiFi name (AL-1DC0) is the run's slot
        # (Alpha) everywhere here (link, fixes, logs, status, the identity wiggle), as run_plan's --alias
        self.aliases = dict(kv.split("=", 1) for kv in (getattr(a, "alias", None) or []) if "=" in kv)
        if self.aliases:
            say("Names in this run only (the robots keep their WiFi names): %s" % ", ".join(
                "%s is %s" % kv for kv in sorted(self.aliases.items())))
        self.link = AC.Link(outdir, ips, aliases=self.aliases)
        self.ips_ = list(ips or ())
        self.link.session.quiet = True
        self.link.session.listeners.append(lambda *v: self.q.put((AC.now(),) + v))
        self.source = UdpSource(fix_port)
        self.tables = Tables(outdir)
        import notify as NT_
        NT_.set_log(lambda row: self.tables("notify", row))     # (e31b) every push (or would-be push) in notify.csv
        import safety_rules as SR
        asks = SR.Questions(run=os.path.basename(outdir.rstrip("/"))) if a.attended else None
        self.ctrl = FC.Controller(names, rect, self.send, self.logrow, seed=a.seed, lost_mode=a.lost_mode,
                                  battery_floor=a.battery_floor, park_sleep=not a.no_sleep,
                                  drill=a.reflex_drill if a.dry else 0.0, motion=a.motion,
                                  edge_rule=a.edge_rule, pose_rule=a.pose_rule, keepout_rule=a.keepout_rule,
                                  silent_out=a.silent_out, tilt_recovery=not a.no_tilt_recovery,
                                  attended=a.attended, questions=asks, leads=stop_leads(a, names),
                                  pose_source=getattr(a, "pose_source", None),
                                  gyro_heading=getattr(a, "gyro_heading", False) or None,
                                  workspace=self.make_workspace(rect),
                                  probe_ahead=getattr(a, "probe_ahead", False) and not getattr(a, "careful", False),
                                  shuffle=not getattr(a, "no_shuffle", False),
                                  picture_every_s=getattr(a, "picture_every_s", None),
                                  tracking=getattr(a, "tracking", "lights") or "lights")
        # (e34, MIRLT_RAW_RATE) the cost of one RAW row on this computer: the controller sets each robot's raw_hz from it
        if _SG.value("MIRLT_RAW_RATE") == "fleet" and not getattr(a, "dry", False):
            try:
                self.ctrl.row_cost_s = row_cost_here()
                say("This computer: %.2f ms a RAW row (the Pi measured about 2.5): %s" % (
                    1000.0 * self.ctrl.row_cost_s, "the robots keep 50 rows a second" if
                    0.30 / (max(1, len(names)) * self.ctrl.row_cost_s * 0.74) >= 50 else
                    "each robot's rows slowed so the planner keeps up"))
            except Exception as e:  # noqa: BLE001  (the firmware's rate then)
                say("  (row cost not measured: %s)" % e)
        # (e34, MIRLT_EDGE_POLICY) the site's edge policy (home: home, table8: between) for the edge rule's doubt term
        try:
            import sites as SI_
            self.ctrl.edge_policy = SR.edge_policy_for(SI_.load(getattr(a, "site", None) or None))
        except Exception:  # noqa: BLE001  (no site: home's rule)
            self.ctrl.edge_policy = SR.edge_policy_for(None)
        # (e09, Phase B1) the ONE tracking layer: the bridge's fixes (outlines, lights, lock-on) are named again here
        # against the robots' own poses, with the close-pass guard (wiggle first), the camera watch, the parked watch
        import tracking_layer as TL
        old = bool(getattr(a, "old_tracking", False))
        self.layer = TL.TrackingLayer(names, TL.sources_for(getattr(a, "tracking", "lights") or "lights", old=old),
                                      identity="predict" if old else None, parked_watch=not old,
                                      brick_watch=False, cluster=not old,
                                      # (e10) the layer's default (MIRLT_CAMERA_WATCH, on): e09 passed True here, so
                                      # e09b's "off" never reached the home runner
                                      camera_watch=None if not old else False,
                                      log=lambda kind, row: self.tables(kind, row),
                                      wiggle=None if old else (lambda n, why: self.ctrl.identity_wiggle(
                                          self.ctrl.R[n], why, spots=getattr(self.layer, "wiggle_spots", None),
                                          req=getattr(self.layer, "wiggle_req", None))),
                                      board=tuple(rect)[:4], ml_fn=ml_detector_fn())
        self.layer.say_fn = say                 # (e19, audit 10) the whole-camera verdict on screen
        # (e20) the site's learned camera trust: every camera starts unproven at a new site and earns its scores; the
        # scores of earlier runs at this site are loaded (MIRLT_CAMERA_TRUST=e19: off)
        self.camtrust = None
        try:
            import camera_trust as CT
            if TL.CAMERA_TRUST != "e19":
                self.camtrust = CT.for_site(getattr(a, "site", "home") or "home", board=tuple(rect)[:4],
                                            light=getattr(a, "tracking", None), conf_dir=getattr(a, "conf_dir", None))
                self.layer.book = self.camtrust
                self.ctrl.camtrust = self.camtrust
                self.layer.own_sd_fn = lambda n, d: self.ctrl.trust[n].radius(d) / 2.45
                self.camtrust.say_fn = say
                c_ = self.ctrl
                # (e20, 2) every camera's sighting of a named robot: heading from motion, at the picture's time
                self.layer.member_fn = lambda n, d, t: c_.motion_heading(c_.R[n], t - c_.clock, d.x, d.y, d.cam, d.src,
                                                                         d.light)
                c_.mh_by_layer = True
                self.layer.cam_sigma_fn = lambda cam, m: c_.mheading.sigma_cam(
                    cam if m in ("motion", None) else "%s/%s" % (cam, m))
                say("Camera trust (e20): %s" % ("; ".join(self.camtrust.plain_words()) if self.camtrust.cells else
                                                 "a new site: every camera starts unproven and earns its trust from checks "
                                                 "against the robots' own wheels and gyro"))
        except Exception as e:  # noqa: BLE001  (never stops a run: the layer runs as e19)
            say("(camera trust not started: %s)" % e)
        # (e19, audit H4) an elimination beyond the robot's own stated doubt asks for motion proof first
        self.layer.proof_fn = (lambda n, sg: self.ctrl.proof_limit(self.ctrl.R[n], sg)) if FC.MOTION_PROOF else None
        # (e17, 1c / 6) the controller's measured corrections widen the layer's gate for that robot
        self.ctrl.record_fn = lambda n, t, d, trav: self.layer.record(n, t, d, trav)
        # (e25) identity proofs: the steady sightings for the joint assignment, a proven name told to the layer, and
        # the identity light asked of the camera bridge (cam_bridge answers {"type": "light_id"}; the tag bridge does
        # not: light_fn stays None there, and the run uses its check drive)
        if hasattr(self.ctrl, "spots_fn") and hasattr(self.layer, "steady_spots"):
            self.ctrl.spots_fn = lambda: self.layer.steady_spots()
            self.ctrl.seed_fn = lambda n, t, x, y, why: self.layer.name_proven(n, t + self.ctrl.clock, x, y, why)
            if (getattr(a, "tracking", "lights") or "lights") == "lights" and not getattr(a, "external_bridge", False):
                self.ctrl.light_fn = self.light_ask
        self.ctrl.fix_fn = self.fix_to_robot
        self.ctrl.place_fn = self.ask_place          # (e13, Nick 12:56) a held robot: a person clicks it on a picture
        self.ctrl.place_residual_fn = self.place_residual
        self.ctrl.place_cancel_fn = lambda n: __import__("place_click").cancel(n)
        self.place_poll_t = 0.0
        self.disc_drv = None                 # (e10, C1) the start's proof drive while it runs
        self.cam_fix = None                  # (e10) the calibration the discovery chose (None: as configured)
        self.cam_mirror = False
        self.tag_yaw = {}
        self.camera_off = False
        self.held = dict(getattr(a, "_held", None) or {})
        self.parked = dict(getattr(a, "_parked", None) or {})   # (e26d) kept out at the start, parked on the board
        self.kept_out = list(getattr(a, "_kept_out_words", None) or [])   # (e26d) said in state.json and the status
        self.ctrl.arc_save_on = not a.no_arc_save
        self.offsets = {n: [] for n in names}
        self.fix_last = {n: 0.0 for n in names}
        self.run_exp = {n: None for n in names}
        self.fw = {}
        self.restarts = {n: 0 for n in names}
        self.track = open(os.path.join(outdir, "camera_track.csv"), "w", buffering=1)
        self.track.write("t,robot,x_cm,y_cm,th_deg,arrived,cam,src\n")   # (e21) cam, src appended: each fix's camera
        self.pose_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM) if pose_to else None
        self.pose_to = pose_to
        self.frames, self.guard = frames, guard
        # (tag-free, 12 Nov) the trained detector on demand where no roof tag names a robot: tagfree.py, MIRLT_TAGFREE
        # auto (default: on when the model file is there) / 1 / 0; a missing model is said and the layer runs without it
        self.tagfree = None
        try:
            import tagfree as TF
            src_, mp_ = TF.for_runner(self, say=say)
            self.tagfree = TF.attach(self.layer, src_, ctrl=self.ctrl, model_path=mp_, say=say)
        except Exception as e:  # noqa: BLE001  (the run goes on without it)
            say("(tag-free mode not started: %s)" % e)
        self.t0 = None
        self.joined = set()

    # -- (e10) the proven workspace and the start's discovery ------------------------------------------------------
    def make_workspace(self, rect, camera=True):
        """(e10, C2) The planner's workspace: what the camera's setup shows of the board (its outline, the whole of it at
        home: the home camera sees the board) plus what earlier runs at this site felt (saved per site, used again only
        on the same outline). --typed-board: the plain rectangle, as before e10."""
        if getattr(self.a, "typed_board", False):
            return None
        import proven_workspace as PW
        ws = PW.ProvenWorkspace(rect)
        if camera:
            ws.see(rect)
            if CAMERA_COVERAGE and not self.a.dry:
                # (e35) the planner's ground is what a camera sees, not the typed table: cells no camera sees are not
                # proven (felt ground still is)
                try:
                    import camera_coverage as CC
                    models = CC.site_models()
                    for role, pth in (("overhead", getattr(self.a, "calib", None)),
                                      ("side", getattr(self.a, "side_calib", None))):
                        if pth and os.path.exists(pth) and role not in models and "overhead_floorcal_roam1" not in pth:
                            import e02_camera as CAM_
                            models[role] = CAM_.load_camera(pth)
                    if models:
                        rep = CC.report(models, tuple(rect))
                        for w in rep["words"]:
                            say(w)
                        if rep["union"] < CC.APPLY_MIN_PCT:
                            raise RuntimeError("the cameras see only %.0f %% of the table: a calibration looks wrong; "
                                               "the typed table is used" % rep["union"])
                        k = ws.unsee_where(CC.seen_fn(models))
                        if k:
                            say("PLANNER: %d cm2 no camera sees is left out of the robots' ground "
                                "(MIRLT_CAMERA_COVERAGE=0: the whole typed table)" % round(k * ws.cell * ws.cell))
                except Exception as e:  # noqa: BLE001  (never stops a run: the typed table, as before)
                    say("(camera coverage not applied: %s)" % e)
        p = PW.site_path(self.a.conf_dir, self.a.site)
        if not getattr(self.a, "careful", False):
            ws.events.append(("saved", ws.merge_saved(p)))
        self.ws_path = p
        self.limit_readable(ws)
        return ws

    def limit_readable(self, ws):
        """(e13, e12's school practice: robots roamed past x 254 cm where the camera cannot read and stood lost) At a
        roof-tag site the planner's ground is the proven workspace AND the area the camera has proven readable (the
        run's readability map: the camera model's seed, earlier runs' reads and stops). Switch MIRLT_ROAM_READABLE=0
        (the whole proven table, before e13). An empty or tiny readable area is said and ignored (degrade, not stop)."""
        rp = getattr(self.a, "readable_map", "") or ""
        if not rp or os.environ.get("MIRLT_ROAM_READABLE", "1") == "0":
            return None
        try:
            import observe as OB
            with open(rp) as f:
                rm = OB.ReadMap.from_json(json.load(f))
        except (OSError, ValueError, KeyError) as e:
            say("(the readability map %s could not be read (%s): the whole proven table is used)" % (rp, e))
            return None
        area = ws.limit_to(lambda x, y: rm.readable(x, y)[0], "readable")
        if area < READABLE_MIN_CM2:
            ws.unlimit()
            say("!! THE READABLE AREA IS ONLY %d cm2 (under %d): the whole proven table is used; robots may be lost "
                "where the camera cannot read" % (area, READABLE_MIN_CM2))
            return None
        say("FREE ROAM AREA: only where the camera reads roof tags (%d cm2; readability map %s). A robot that strays "
            "out comes back along the ground it drove." % (area, os.path.basename(rp)))
        self.readable_cm2 = area
        return area

    def discover(self, live):
        """(e10, C1) The proof drive on every robot that joined (start_discovery.py), then what it found is used: the
        camera's calibration (or none), the board's size, the clock, turned tags, robots not seen, each robot's wheel and
        gyro fit (pooled on the Pi, saved on the robot by corr save once sure). Said in plain words and written to
        discovery.json."""
        import start_discovery as D
        c = self.ctrl
        say("Discovery: each robot makes a short proof drive on its spot (a turn, 12 cm, a quarter turn, 12 cm), "
            "slowly, its edge sensors on ...")
        first = {n: c.R[n].next_id for n in live}
        # (e10, run 2 incident d) a robot over or at an edge does not make the proof drive (the controller's start
        # check then holds it with a plain message)
        def drive(names):
            first_ = {n: c.R[n].next_id for n in names}
            self.disc_drv = D.ProofDriver(names, self.send, t0=self.AC.now(),
                                          first_id=max(first_.values()) if first_ else 1,
                                          board=tuple(self.rect) if c.start_edge else None, edge_cm=FC.START_EDGE_CM)
            end = time.time() + D.TIMEOUT_S + 5
            while time.time() < end and not self.disc_drv.done():
                self.drain()
                self.fixes()
                self.disc_drv.tick(self.AC.now())
                time.sleep(0.02)
            data_ = self.disc_drv.data()
            self.disc_drv = None
            for n, d in data_.items():
                c.R[n].next_id = max(c.R[n].next_id, d["last_id"] + 1)          # the robot takes only higher ids
            return data_
        data = drive(live)
        # (e35, MIRLT_SCALE_GUARD) the site's table measured (table8 exports MIRLT_BOARD_CM): never shrunk on weak evidence
        measured = bool(os.environ.get("MIRLT_BOARD_CM", "").strip())
        res = D.analyse(data, tuple(self.rect), {"mirrored": D.mirror_x(self.rect)}, measured=measured)
        if res.get("redo"):
            # (e35) a robot whose drive was cut short (wheels and gyro short by a similar ratio) redoes it ONCE; the
            # whole analysis then runs on the new drive in place of the old one
            say("!! %s: proof drive looked cut short; doing it again once ..." % ", ".join(res["redo"]))
            c.event(None, "discovery redo", "cut-short proof drives redone once: %s" % ", ".join(res["redo"]))
            again = drive([n for n in res["redo"] if n in live])
            data = dict(data, **{n: d for n, d in again.items() if d.get("cam") or d.get("own")})
            first_res = res
            res = D.analyse(data, tuple(self.rect), {"mirrored": D.mirror_x(self.rect)}, measured=measured)
            res["redone"] = first_res["redo"]
            res["first_guard"] = first_res.get("guard")
            if res.get("redo"):
                say("!! still cut short after the redo: %s; their fits are not pooled and they do not vote on the "
                    "board's size (they still roam)" % ", ".join(res["redo"]))
        for line in res["say"]:
            say("  " + line)
        c.event(None, "discovery", " ".join(res["say"]))
        if res["camera"] in ("missing", "unproven") and not getattr(self.a, "discovery_strict", False):
            # (e11, 9 Nov home: a 0 cm2 workspace froze every robot for 9 min) discovery could not prove the camera:
            # the TYPED board, as before e10 (the camera stays on; nothing is taken as proven by the camera's drive)
            msg = ("DISCOVERY COULD NOT PROVE THE CAMERA (%s): FALLING BACK TO THE TYPED BOARD %.0f x %.0f cm and the "
                   "camera as configured (the way before e10). Check the camera if the robots drift." % (
                       res["camera"], self.rect[2] - self.rect[0], self.rect[3] - self.rect[1]))
            say("!" * 20)
            say(msg)
            say("!" * 20)
            c.event(None, "discovery fallback", msg)
            res["fallback"] = "typed board"
            if c.ws is not None:
                ws = self.make_workspace(self.rect, camera=True)
                c.ws, c.rect = ws, ws
        elif res["camera"] in ("missing", "wrong", "unproven"):
            self.camera_off = True             # (e10) --discovery-strict: the run narrows to the robots' own sensors
            if c.ws is not None:
                ws = self.make_workspace(self.rect, camera=False)
                c.ws, c.rect = ws, ws
        else:
            if res["calibration"] != "as configured" or res.get("k_used", 1.0) != 1.0:
                self.cam_fix = res["fix"]
                self.cam_mirror = res["calibration"] == "mirrored"
            if res.get("k_used", 1.0) != 1.0:
                self.rect = tuple(res["board_found"])
                if c.ws is not None:
                    ws = self.make_workspace(self.rect)
                    c.ws, c.rect = ws, ws
                else:
                    c.rect = self.rect
            self.tag_yaw.update(res["tag_yaw"])
            if res.get("clock_s") is not None and abs(res["clock_s"]) >= D.SKEW_MIN_S:
                c.clock = float(res["clock_s"])
                c.clock_ests = [c.clock] * 5
                c.clock_seen = c.clock
            for n, rb in res["robots"].items():
                self.send(n, "fpose %.2f %.2f %.2f 1.00 2.00" % (rb["x"], rb["y"], rb["heading"]))
        for n in res["unseen"]:
            if c.R[n].mode not in ("gone", "out"):
                c.R[n].mode, c.R[n].out_why = "gone", "not seen by the camera at the start"
        for n, fit in res["fits"].items():
            pooled = D.pool_fit(self.a.conf_dir, n, fit, source="dry" if self.a.dry else "real",  # (e19, H2) tagged
                                run=os.path.basename(self.dir.rstrip("/")), in_use=self.params_read.get(n))
            # (e19, audit 7: corr_now was never set) the values in use, read back at the start
            for cmd in D.corr_commands(pooled, self.params_read.get(n) or getattr(self, "corr_now", {}).get(n)):
                if not self.a.dry:
                    self.send(n, cmd)
                c.event(c.R[n], "calibration saved", "%s (pooled over %d runs, the robot keeps it at power-off)" % (
                    cmd, pooled.get("wheel", pooled.get("gyro", {})).get("runs", 0)))
        with open(os.path.join(self.dir, "discovery.json"), "w") as f:
            json.dump({k: v for k, v in res.items() if k != "fix"}, f, indent=1, default=str)
        self.pump(0.5)
        return res

    def save_workspace(self):
        ws = self.ctrl.ws
        if ws is None or not getattr(self, "ws_path", None):
            return
        try:
            ws.save(self.ws_path, source=dict(run=os.path.basename(self.dir.rstrip("/")), dry=bool(self.a.dry)))
            with open(os.path.join(self.dir, "workspace.json"), "w") as f:
                json.dump(ws.summary(), f, indent=1, default=str)
        except OSError as e:
            say("(the workspace could not be saved: %s)" % e)

    # -- (e13) a person's click on a held robot ---------------------------------------------------------------------
    def ask_place(self, name, last, stage="position", first=None, drive_cm=None, sigma_cm=None):
        import place_click as PC
        PC.request(name, last, run=os.path.basename(self.dir.rstrip("/")),
                   why="its possible error could reach an edge" if stage == "position" else
                   "it drove %.0f cm straight to show its heading: click it again" % (drive_cm or 0),
                   stage=stage, first=first, drive_cm=drive_cm, sigma_cm=sigma_cm)
        import socket as _s
        say("!! %s NEEDS A HAND: click it on a camera's picture in Mission Control (http://%s:%d, the card at the top), "
            "or put it on a sticker and click that point on the map; it moves again from there" % (
                name, _s.gethostname(), 8095))

    def place_poll(self):
        if time.time() - self.place_poll_t < 0.5:
            return
        self.place_poll_t = time.time()
        import place_click as PC
        for n, r in self.ctrl.R.items():
            if r.__dict__.get("place_asked") is None:
                continue
            hd = r.__dict__.get("hd_drive")
            if hd is not None and hd.get("asked") and not hd.get("suggested"):
                # (Nick 13:01) the motion detector / lock-on saw the drive's end: offered as the second click
                for u in list(getattr(self.layer, "unclaimed", []) or []):
                    d_ = math.hypot(u["x"] - hd["p0"][0], u["y"] - hd["p0"][1])
                    if abs(d_ - hd["L"]) <= max(3.0, 2 * hd["sig"]):         # (the layer keeps only recent ones)
                        PC.set_suggest(n, u["x"], u["y"], "the motion detector", 1.0)
                        hd["suggested"] = True
                        break
            a = PC.take_answer(n)
            if a is not None:
                self.ctrl.on_place(n, a)

    def place_residual(self, name, pl, x, y, res):
        import place_click as PC
        PC.residual(name, pl["t"], pl["x"], pl["y"], x, y, self.ctrl.t, driven_cm=pl.get("driven_cm"), res_cm=res)

    # -- out ---------------------------------------------------------------------------------------------------
    def send(self, name, text):
        self.link.send_name(name, text)

    def logrow(self, table, row):
        self.tables(table, row)
        if table == "events":
            k = row.get("kind", "")
            if k not in ("halt",):
                say("[%7.1f] %-7s %s: %s" % (row["t"] - (self.t0 or row["t"]), row["robot"], k, row["text"]))
            if self.frames is not None and k in ("trophy break", "front stop", "stuck", "lost", "find me", "silent",
                                                 "watchdog", "out"):
                self.frames.event(k, row["text"], robot=row["robot"])

    # -- in ----------------------------------------------------------------------------------------------------
    def offset(self, name, t, ms):
        o = self.offsets.setdefault(name, [])
        v_ = t - ms / 1000.0
        o.append((t, v_))
        om = self.__dict__.setdefault("off_min", {})
        if len(o) > 300:
            del o[:100]
            om[name] = min(q[1] for q in o)
            w0 = self.__dict__.get("off_win", {}).get(name)
            while w0 and w0[0][0] < o[0][0]:
                w0.popleft()                  # (e29) what the kept list dropped leaves the running record too
        elif name not in om or v_ < om[name]:
            om[name] = v_                     # (e29, MIRLT_PASS_FAST) the minimum of every offset kept, kept running
        if PASS_FAST:
            # (e29) the last 30 s's minimum: its own running record (entries leave it only by age, newest last)
            w = self.__dict__.setdefault("off_win", {}).setdefault(name, collections.deque())
            while w and w[-1][1] >= v_:
                w.pop()
            w.append((t, v_))
            while w and w[0][0] <= t - 30.0:
                w.popleft()
            return w[0][1] if w else None
        rec = [v for tt, v in o if tt > t - 30.0]
        return min(rec) if rec else None

    def off_all(self, name):
        """(e29) The minimum of a robot's kept clock offsets (raw_to_filter's), or None."""
        o = self.offsets.get(name) or []
        if not o:
            return None
        if PASS_FAST and name in self.__dict__.get("off_min", {}):
            return self.off_min[name]
        return min(q[1] for q in o)

    def drain(self):
        try:
            self._drain()
        finally:
            if RAW_BATCH:
                self.raw_flush()           # (e29) each robot's RAW rows of this pass into its filter

    def _drain(self):
        c = self.ctrl
        while True:
            try:
                t, name, kind, rtype, vals = self.q.get_nowait()
            except queue.Empty:
                return
            if name not in c.R:
                continue
            if PASS_CLOCK and t > c.t:
                c.t = t                    # (e29) handled at its own arrival time, not the pass's start
            c.on_heard(name, t)
            if kind == "M":
                low = vals.lower()
                m = re.search(r"\(firmware ([0-9a-z-]+)", vals)
                if m:
                    self.fw[name] = m.group(1)
                    c.on_fw(name, m.group(1))
                m = re.search(r"boot ([0-9A-F]{4})\)", vals)
                if m:
                    self.on_boot(name, m.group(1))
                m = re.search(r"battery (\d+)%", vals)
                if m:
                    c.on_battery(name, int(m.group(1)), t)
                if hasattr(c, "on_sleep_said") and "sleeping" in low:
                    c.on_sleep_said(name)          # (e31b) going to sleep: confirmed
                elif hasattr(c, "on_busy") and "busy: send stop first" in low:
                    c.on_busy(name)                # (e31b) a sleep refused while its run still went
                m = re.search(r"arc_k_scale ([0-9.]+).*arc_d_scale ([0-9.]+)", vals)
                if m:                       # (11-05d) the curves' calibration in use (boot / saved lines)
                    c.R[name].arc_scales = (float(m.group(1)), float(m.group(2)))
                if "not calibrated" in low:
                    c.event(c.R[name], "not calibrated", vals)
                    self.__dict__.setdefault("not_cal", set()).add(name)
                elif low.startswith("calibrated") or "m,calibrated" in low or " calibrated" in low[:40]:
                    self.__dict__.setdefault("cal_ok", set()).add(name)     # (e22) its compass check after a wake
                m = re.match(r"\s*([a-z_0-9]+) = (-?[0-9.]+)", vals)
                if m:                       # (11-05h) a `get` answer: the safety layers' read back
                    self.params_read.setdefault(name, {})[m.group(1)] = float(m.group(2))
                continue
            try:
                if rtype == "STEP" and len(vals) >= 9:
                    self.offset(name, t, int(float(vals[3])))
                    if self.disc_drv is not None:            # (e10) the start's proof drive
                        self.disc_drv.on_step(name, int(vals[1]), vals[2], ",".join(vals[8:]))
                        continue
                    if PASS_CLOCK:
                        off = self.off_all(name)       # (e29) the step's own time: its ms on this clock
                        if RAW_BATCH and vals[2] in ("started", "done", "failed", "dropped"):
                            self.raw_flush(name)       # its filter up to the step's end before the step is judged
                        c.on_step(name, int(vals[1]), vals[2], ",".join(vals[8:]),
                                  t_ev=None if off is None else min(t, float(vals[3]) / 1000.0 + off))
                    else:
                        c.on_step(name, int(vals[1]), vals[2], ",".join(vals[8:]))
                elif rtype == "FOLLOW" and len(vals) >= 10:
                    ms = int(float(vals[1]))
                    self.offset(name, t, ms)
                    if vals[3] != "nopose":
                        c.on_follow(name, t, vals[3], float(vals[7]), float(vals[8]), float(vals[9]), int(vals[2]),
                                    int(vals[5]), int(vals[6]))
                        if hasattr(c, "on_fw_state") and len(vals) >= 13:
                            # (e21) its filter's sd (the firmware's real gate) and, from firmware 2026-11-12e21, its
                            # refusals by reason and escapes (old firmware: the first, the rest None)
                            rej = None
                            try:            # every firmware reports its refused fixes in all (FOLLOW fixes_rejected)
                                rej = dict(total=int(float(vals[13])))
                            except (ValueError, IndexError):
                                rej = None
                            if len(vals) >= 23:
                                try:
                                    rej = dict(old=int(vals[18]), far=int(vals[19]), hist=int(vals[20]),
                                               future=int(vals[21]), escapes=int(vals[22]))
                                except ValueError:
                                    rej = None
                            try:
                                c.on_fw_state(name, float(vals[10]), rej)
                            except ValueError:
                                pass
                        if self.disc_drv is not None:        # (e10) the start's proof drive
                            self.disc_drv.on_follow(name, t, float(vals[7]), float(vals[8]), float(vals[9]), vals[3],
                                                    int(vals[5]), int(vals[6]))
                        if self.pose_sock is not None:
                            off = self.offset(name, t, ms)
                            msg = {"type": "pose", "robot": name, "t": round(ms / 1000.0 + off, 4),
                                   "x": float(vals[7]), "y": float(vals[8]), "th": float(vals[9]), "state": vals[3]}
                            try:
                                self.pose_sock.sendto(json.dumps(msg).encode(), self.pose_to)
                            except OSError:
                                pass
                elif rtype == "RUNINFO" and len(vals) >= 6:
                    self.run_exp[name] = vals[1]
                    self.fw[name] = vals[2]
                    c.on_fw(name, vals[2])
                    try:
                        c.on_battery(name, int(float(vals[5])), t)
                    except ValueError:
                        pass
                elif rtype == "RUNEND" and len(vals) >= 2:
                    if c.R[name].mode == "out" and hasattr(c, "on_runend"):
                        c.on_runend(name)              # (e31b) a parked robot's run ended: it may sleep now
                    if self.run_exp.get(name) == "follow" and c.R[name].mode not in ("out", "gone"):
                        self.run_exp[name] = None
                        c.event(c.R[name], "follow ended", "its follow run ended (%s): started again" % vals[1])
                        self.restarts[name] += 1
                        r = c.R[name]
                        if r.move is not None:
                            c.end_move(r)
                        # (e19, never give up) always started again (before: not after 20 restarts)
                        self.send(name, "run follow")
                        if hasattr(c, "follow_again"):
                            c.follow_again(r)          # (e19) its pose goes out once the run is up
                elif rtype == "FSPD":
                    c.on_fspd(name)
                elif rtype == "RAW":
                    # (11-05h, protection 2) the standing tilt from the robot's own roll / pitch
                    cols = self.link.session.headers.get("RAW") or []
                    if cols:
                        row = dict(zip(cols, vals))
                        c.on_raw(name, t, float(row["roll_deg"]), float(row["pitch_deg"]), float(row.get("v_cms") or 0))
                        if hasattr(c, "on_wheels"):
                            if "cl_rpm" in row:
                                # (e33, firmware 2026-12-12e33) the commanded wheel rpm too (nan: none known)
                                c.on_wheels(name, t, _fnum(row.get("wl_rpm")) or 0.0, _fnum(row.get("wr_rpm")) or 0.0,
                                            str(row.get("step") or "0") not in ("0", ""),
                                            cmd=(_fnum(row.get("cl_rpm")), _fnum(row.get("cr_rpm"))))
                            else:
                                c.on_wheels(name, t, _fnum(row.get("wl_rpm")) or 0.0, _fnum(row.get("wr_rpm")) or 0.0,
                                            str(row.get("step") or "0") not in ("0", ""))   # (e31b) the failed-wheel check
                        c.on_raw_evidence(name, t, float(row.get("ax") or 0.0), _fnum(row.get("dC_cm")),
                                          _fnum(row.get("lineC")))
                        c.on_raw_motion(name, t, _fnum(row.get("ax")), _fnum(row.get("ay")),   # (e16, 8c / 8a)
                                        str(row.get("lifted") or "0") not in ("0", "", "-1"))
                        self.raw_to_filter(name, t, row)
            except (ValueError, IndexError):
                continue

    def on_boot(self, name, boot):
        """(11-05h, Observe then trust: robot state) Its boot id changed: the robot restarted (a power dip, a sleep
        check-in), which wipes every `set` (the safety layers too) and its compass check (it then refuses to turn).
        Shared rule (observe.restarted): the safety layers are set again and the compass check run (a few degrees of
        wiggle, no spin, no roll) before its follow run starts again; said and logged."""
        import observe as OB
        import calib_room as CRM
        prev = self.boots.get(name)
        self.boots[name] = boot
        if prev is None or not OB.restarted({"boot": prev}, {"boot": boot}):
            return
        c = self.ctrl
        c.event(c.R[name], "restarted", "boot %s (was %s): safety layers set again, compass check, then its follow run"
                % (boot, prev))
        r = c.R[name]
        if r.move is not None:
            c.end_move(r)
        try:
            c.on_restart(r)                    # (e19) its pose and heading are re-established after the follow run
        except AttributeError:
            pass
        for cmd in safe_cmds(self.safe_edge_used) + ["set follow_look_cm %.1f" % FOLLOW_LOOK_CM] + \
                border_cmds(self.rect):
            self.send(name, cmd)
        self.send(name, "set calib_spin_deg 0")
        self.send(name, CRM.caps_cmd([(d, 0.0) for d in CRM.CAP_DEGS]))
        self.run_exp[name] = "follow"          # the calibrate's RUNEND starts the follow run again (drain)
        self.send(name, "calibrate")
        self.restarts[name] += 1

    def raw_to_filter(self, name, t, row):
        """(e09, B2) A RAW row to the robot's filter, in true units (raw_units), on this clock (its ms + offset).
        (e29, MIRLT_RAW_BATCH=pass) kept for raw_flush at the pass's end instead of one filter step each."""
        import fused_pose as FPm
        try:
            v, w = FPm.raw_true(row)
            ms = float(row.get("ms") or 0.0)
            off = self.off_all(name)
            tt = ms / 1000.0 + off if off is not None else t
            still = abs(float(row.get("wl_rpm") or 0)) < FPm.STILL_RPM and abs(float(row.get("wr_rpm") or 0)) < \
                FPm.STILL_RPM
            line = tuple(_fnum(row.get(k)) for k in ("lineL", "lineC", "lineR"))
            one = (tt, v, w, _fnum(row.get("gz")), still, _fnum(row.get("ax")), _fnum(row.get("dC_cm")), line)
            if RAW_BATCH:
                self.__dict__.setdefault("rawb", {}).setdefault(name, []).append(one)
                return
            self.ctrl.on_raw_full(name, *one)
        except (TypeError, ValueError):
            pass

    def raw_flush(self, name=None):
        """(e29, MIRLT_RAW_BATCH) Each robot's RAW rows kept this pass into its filter, merged (merge_raw)."""
        rb = self.__dict__.get("rawb")
        if not rb:
            return
        prev = self.__dict__.setdefault("rawb_prev", {})
        for n in ([name] if name is not None else list(rb)):
            rows = rb.pop(n, None)
            if not rows:
                continue
            for one in merge_raw(rows, prev.get(n)):
                self.ctrl.on_raw_full(n, *one)
            prev[n] = rows[-1][0]

    def fix_to_robot(self, name, t, x, y):
        """(e09, B2) The filter's position sent to the robot in a camera gap (its own pose drifts more)."""
        o = self.offsets.get(name) or []
        if not o:
            return
        off = min(v for tt, v in o)
        ms = int(round((t - off) * 1000))
        self.send(name, "fix %d %.2f %.2f - %.2f %.2f" % (ms, x, y, 2.0, 5.0))

    def pictures(self):
        """(e09, B4) Pictures the controller asked for (unsure near an edge with nobody there, a parked robot moved):
        each camera's newest picture into <session>/pictures/."""
        for p in self.ctrl.take_pictures():
            name = "%s_%s_%s" % (time.strftime("%H%M%S"), p["robot"], "".join(
                ch if ch.isalnum() else "-" for ch in p["why"])[:40].strip("-"))
            paths = self.frames.snapshot(os.path.join(self.dir, "pictures"), name) if self.frames is not None else []
            self.tables("pictures", dict(t=p["t"], robot=p["robot"], why=p["why"], files=";".join(
                os.path.basename(q) for q in paths) or "(no camera pictures: frames not saved in this run)"))
            if self.frames is not None:
                self.frames.event("other", p["why"], robot=p["robot"])

    def light_ask(self, name, win_s):
        """(e25) Ask the camera bridge which spot's lights go steady in the next win_s seconds (its answer comes back
        with the fixes as {"type": "light_id"}). False: there is no bridge to ask."""
        if getattr(self, "pose_sock", None) is None:
            return False
        try:
            self.pose_sock.sendto(json.dumps({"type": "light_ask", "robot": name, "win_s": float(win_s)}).encode(),
                                  self.pose_to)
        except OSError:
            return False
        return True

    @staticmethod
    def det_of(ev):
        """A bridge fix as a tracking-layer sighting: roof tags and lock-ons keep their name; outlines and lights are
        named again by the layer."""
        import tracking_layer as TL
        src = str(ev.get("src") or "")
        kind = src.split(":")[-1]
        th = ev.get("th")
        th = None if th is None else float(th)
        try:
            import camera_trust as CT
            cam = CT.cam_of(src, ev.get("cam"))           # (e20) cam_bridge:<camera>, or the detector's camera
        except Exception:  # noqa: BLE001
            cam = None
        d = Runner._det_of(ev, src, kind, th)
        d.cam, d.light = cam, ev.get("light")
        return d

    @staticmethod
    def _det_of(ev, src, kind, th):
        import tracking_layer as TL
        if kind == "ml":
            # (e13) the trained detector (tag_bridge --ml, off by default): an outline with no name, as motion
            return TL.Det("ml", float(ev["t"]), ev["x"], ev["y"], th, None, ev.get("sigma"))
        if src.startswith("tag_bridge") or kind == "tags":
            return TL.Det("tags", float(ev["t"]), ev["x"], ev["y"], th, ev.get("robot"), ev.get("sigma"))
        if kind == "lock":
            return TL.Det("lock", float(ev["t"]), ev["x"], ev["y"], th, ev.get("robot"), ev.get("sigma"))
        if kind == "lights":
            return TL.Det("lights", float(ev["t"]), ev["x"], ev["y"], th, None, ev.get("sigma"))
        return TL.Det("motion", float(ev["t"]), ev["x"], ev["y"], th, None, ev.get("sigma"))

    def fixes(self):
        c = self.ctrl
        now = self.AC.now()
        evs = self.source.poll()
        sd, sc = getattr(self.a, "sim_cam_delay", 0.0), getattr(self.a, "sim_cam_clock", 0.0)
        if self.a.dry and (sd or sc):
            # SIMULATOR ONLY: the camera's fixes held back sd s more and stamped on a clock sc s ahead (the Pi's real
            # pipeline: 0.45 s; a clock mismatch the run must discover)
            # (e11) its own list: self.held is the held robots (e08) and the two collided (TypeError)
            self.cam_held = getattr(self, "cam_held", []) + [(now + sd, dict(ev, t=float(ev["t"]) + sc)) for ev in evs
                                                             if ev.get("type") == "fix"]
            evs = [e for due, e in self.cam_held if due <= now]
            self.cam_held = [(due, e) for due, e in self.cam_held if due > now]
        try:
            self.place_poll()                         # (e13) a person's click on a held robot
        except Exception:  # noqa: BLE001
            pass
        try:                                         # (e13) which sources tracked each robot, each second
            sl = self.__dict__.get("srclog")
            if sl is None:
                import source_log as SL_
                sl = self.srclog = SL_.SourceLog(self.dir, list(c.R))
            for ev in evs:
                if ev.get("type") == "fix":
                    sl.add(ev.get("robot"), ev.get("src") or ("lights" if not getattr(self.a, "external_bridge", False)
                                                              else "tag_bridge"))
            sl.tick(time.time())
        except Exception:  # noqa: BLE001  (the log never stops the run)
            pass
        # (e12) the bridge's frame watch: no new picture from a camera (or pictures again): said loudly, an event;
        # the robots then run on the lost-by-the-camera rules as they are (bubble, find-me, hold) until fixes return
        for ev in evs:
            if ev.get("type") == "camera":
                w = str(ev.get("words") or "CAMERA %s: %s" % (ev.get("cam"), ev.get("state")))
                print(w, flush=True)
                self.camera_pictures = ev.get("state") != "no_pictures"
                c.on_camera_state(ev.get("state"))      # (e13) each robot's own risk-based limit from here
                if ev.get("state") == "dark":
                    # (e14, school 17:2x) the picture went dark: held at once (as if its no-pictures limit had passed)
                    c.on_camera_state("no_pictures")
                    c.nopic_since = c.t - 1e6
                elif ev.get("state") == "light_back":
                    c.on_camera_state("pictures")
                try:
                    for r in c.R.values():
                        c.event(r, "camera " + str(ev.get("state")), w)
                        break
                except Exception:   # noqa: BLE001
                    pass
        for ev in evs:                                # (e25) the bridge's answer to an identity light
            if ev.get("type") == "light_id" and ev.get("robot") in c.R and hasattr(c, "on_light_id"):
                spot = (float(ev["x"]), float(ev["y"])) if ev.get("found") and ev.get("x") is not None else None
                if spot is not None and self.cam_fix is not None:
                    spot = self.cam_fix(*spot)
                c.on_light_id(ev["robot"], float(ev.get("t") or now) - c.clock, spot, str(ev.get("why") or ""))
        # (e09, B1) obstacles from the bridge's brick watch: kept out by every robot
        for ev in evs:
            if ev.get("type") == "obstacle" and ev.get("center") is not None:
                cx, cy = ev["center"][:2]
                c.on_obstacle(dict(x=float(cx), y=float(cy), r=float(ev.get("radius") or 6.0),
                                   src="camera: new object (brick watch)"))
            elif ev.get("type") == "obstacle" and ev.get("points") and OBSTACLE_POINTS:
                # (e26d; 5 Dec: brickwatch.py sends points and no centre, so no camera object was ever kept out)
                k = c.obstacle_from_points(ev["points"])
                if k is not None:
                    if self.cam_fix is not None:
                        k = (*self.cam_fix(k[0], k[1]), k[2])
                    c.on_obstacle(dict(x=k[0], y=k[1], r=k[2], src="camera: new object %s (brick watch, %s cm2)" % (
                        ev.get("id", "?"), ev.get("area_cm2", "?"))))
        # (e10, C1) the camera as the start's discovery found it: none at all, or through the calibration it chose; a
        # turned roof tag's heading corrected; during the proof drive every named fix also goes to the discovery
        if self.camera_off:
            evs = [e for e in evs if e.get("type") != "fix"]
        for ev in evs:
            if ev.get("type") != "fix":
                continue
            if self.cam_fix is not None:
                ev["x"], ev["y"] = self.cam_fix(float(ev["x"]), float(ev["y"]))
                if self.cam_mirror and ev.get("th") is not None:
                    ev["th"] = 180.0 - float(ev["th"])
            if ev.get("th") is not None and ev.get("robot") in self.tag_yaw:
                ev["th"] = (float(ev["th"]) + self.tag_yaw[ev["robot"]] + 180.0) % 360.0 - 180.0
            if self.disc_drv is not None and ev.get("robot") in c.R:
                self.disc_drv.on_sighting(ev["robot"], float(ev["t"]) - c.clock, float(ev["x"]), float(ev["y"]),
                                          ev.get("th"), str(ev.get("src") or "camera"))
        for ev in evs:                                # (e26d) sightings of a parked robot move its keep-out
            if ev.get("type") == "fix" and ev.get("robot") in self.parked and ev.get("robot") not in c.R:
                c.on_parked_seen(ev["robot"], float(ev["x"]), float(ev["y"]), ev.get("sigma"))
        # (e09, B1) one picture's fixes through the tracking layer (one batch per picture time)
        batch = {}
        for ev in evs:
            if ev.get("type") == "fix" and ev.get("robot") in c.R:
                batch.setdefault(round(float(ev["t"]), 3), []).append(ev)
        named = []
        for n, r in c.R.items():                      # (e17) who the run cannot account for (the layer's elimination)
            self.layer.set_unaccounted(n, c.unaccounted_why(r))
            if hasattr(self.layer, "set_focus"):
                self.layer.set_focus(n, getattr(c, "search_focus", {}).get(n))   # (e21) a searched robot: its shape
                self.layer.set_slips(n, [(a - c.clock, b - c.clock) for a, b in
                                         (getattr(c, "slip_windows", None) or {}).get(n, [])])   # (e21) its slips
        for tp in sorted(batch):
            for ev in batch[tp]:
                if self.layer.T[ev["robot"]].sure is None:
                    # its first fix: the bridge found it at the start (lights, L0) and named it; the layer starts there
                    self.layer.seed(ev["robot"], tp, float(ev["x"]), float(ev["y"]), "start")
            for n, r in c.R.items():
                if r.own is not None:
                    oa = c.own_at(r, tp - c.clock) or r.own[1:4]      # its own pose at the picture's time
                    self.layer.own(n, tp, oa[0], oa[1], oa[2], r.own[4] == "idle")
            for f in self.layer.feed(tp, [self.det_of(ev) for ev in batch[tp]]):
                named.append(dict(type="fix", robot=f["robot"], t=f["t"], x=f["x"], y=f["y"], th=f["th"],
                                  sigma=f["sigma"], src=f["src"], sigma_th=f.get("sigma_th", 3.0), how=f.get("how"),
                                  cam=f.get("cam"), light=f.get("light")))
        c.camera_proven = self.layer.proven
        if getattr(self.layer, "cam_test_want", None) and hasattr(c, "camera_test_step"):
            c.camera_test_step(self.layer.cam_test_want)     # (e19) the camera not trusted: a short test drive
        for rv in self.layer.take_revoked():         # (e17) an elimination the robot's own drive disproved
            c.on_elim_revoked(rv)
        for pe in self.layer.take_parked():
            c.on_parked_moved(pe)
        # (e26, MIRLT_FIX_FORWARD) which fix of this batch goes to each robot: "newest" = the last picture's (the
        # batch runs oldest first); "oldest" = e25b's rule (the first one past FIX_HZ, refused by the robots as too old)
        import safety_group as SG_
        newest_i = {}
        if SG_.value("MIRLT_FIX_FORWARD") == "newest":
            for i_, ev in enumerate(named):
                if not ev.get("how"):
                    newest_i[ev.get("robot")] = i_
        for i_, ev in enumerate(named):
            n = ev.get("robot")
            th = ev.get("th")
            # (11-05c) the arrival time too: the controller measures the camera's delay and compares each fix with
            # the robot's own pose at the picture's time
            c.on_fix(n, float(ev["t"]), float(ev["x"]), float(ev["y"]), None if th is None else float(th),
                     arrival=now, sigma=ev.get("sigma"), src=ev.get("src"), how=ev.get("how"), cam=ev.get("cam"),
                     light=ev.get("light"))
            if ev.get("how"):
                continue                              # (e17) a correction: the robot got an fpose, not a fix
            self.track.write("%.3f,%s,%.2f,%.2f,%s,%.3f,%s,%s\n" % (
                ev["t"], n, ev["x"], ev["y"], "" if th is None else "%.1f" % th, now,
                ev.get("cam") or str(ev.get("src") or "").split(":")[-1], ev.get("src") or ""))
            o = self.offsets.get(n) or []
            if not o or now - self.fix_last[n] < 1.0 / FIX_HZ or c.R[n].lost is not None or \
                    not getattr(c.R[n], "fix_used", True):
                continue
            if newest_i and newest_i.get(n) != i_:
                continue                              # (e26) a newer fix of this robot comes later in the batch
            if getattr(self, "tracker_forwards", False):
                continue                              # (e26) the tracking service forwards the fixes itself
            if hasattr(c, "fix_gate_ok") and not c.fix_gate_ok(n):
                continue                              # (e26) the identity authority: an unproven name gets no fix
            off = min(v for tt, v in o if tt > now - 30.0) if any(tt > now - 30.0 for tt, _ in o) else o[-1][1]
            ms = int(round((float(ev["t"]) - c.clock - off) * 1000))     # the picture's time on this clock
            if th is None and hasattr(c, "mh_for_fix"):
                mh = c.mh_for_fix(n)        # (e20, 2) a trusted camera's heading from its motion goes with the fix
                if mh is not None:
                    th, ev["sigma_th"] = mh[0], round(max(1.0, mh[1]), 2)
            self.send(n, "fix %d %.2f %.2f %s %.2f %.2f" % (ms, ev["x"], ev["y"], "-" if th is None else "%.2f" % th,
                                                            ev.get("sigma", 1.0), ev.get("sigma_th", 3.0)))
            self.fix_last[n] = now
            c.sent(n)

    def pass_work(self, now):
        """(e29) One pass's work: the robots' messages, the camera's fixes, the planner's tick. MIRLT_PASS_CLOCK=now: the
        tick at the time after the fixes were read (10 Dec: a pass's time taken before its 6.9 s made every step read
        in it look 0.00 s long); start: at the pass's start (e28)."""
        c = self.ctrl
        self.drain()
        self.fixes()
        t = self.AC.now() if PASS_CLOCK else now
        if PASS_CLOCK:
            t = max(t, c.t)
        self.pass_t = (now, t)
        c.tick(t)

    def pump(self, s):
        end = time.time() + s
        while time.time() < end:
            self.drain()
            self.fixes()
            self.ctrl.t = self.AC.now()
            time.sleep(0.02)

    # -- start ---------------------------------------------------------------------------------------------------
    def start(self):
        c = self.ctrl
        say("Waiting for the robots: %s ..." % ", ".join(self.names))
        end = time.time() + 30
        while time.time() < end and not set(self.names) <= set(self.link.robots()):
            self.pump(0.3)
        if WAKE_AT_START and not set(self.names) <= set(self.link.robots()) and \
                (not self.a.dry or getattr(self.a, "sim_asleep", None)):
            # (a dry run's simulated robots sleep only when told so: --sim-asleep)
            # (e22, the 13 Nov 08:14 home run: none found, all asleep from "sleep as soon as a run ends") a robot not
            # heard may be asleep: it is woken at its check-in, waited for one whole check-in interval, and said so
            import wake_robots as WR
            w = WR.Waker(self.link, self.names, getattr(self, "ips_", ()), say=say,
                         status_path=os.path.join(self.dir, "wake.json"))
            say("Not heard yet: %s. Asleep? Waking them: %s" % (
                ", ".join(sorted(set(self.names) - set(self.link.robots()))),
                "; ".join("%s %s" % (n, w.words(n)) for n in self.names if n not in self.link.robots())))
            while not w.done() and not w.expired():
                w.step()
                self.pump(0.3)
            w.step()
            if w.woken:
                say("Awake: %s" % ", ".join(sorted(w.heard())))
        missing = sorted(set(self.names) - set(self.link.robots()))
        if missing:
            say("Not heard from: %s: they stay out of the run." % ", ".join(missing))
            for n in missing:
                c.R[n].mode, c.R[n].out_why = "gone", "not heard at the start"
        live = [n for n in self.names if n not in missing]
        if not live:
            raise SystemExit("No robot answered, after waking them through a whole check-in (asleep robots answer at "
                             "their check-in): are they switched on and on the WiFi?" if WAKE_AT_START else
                             "No robot answered.")
        for n in live:
            self.send(n, "stop")
        self.pump(1.0)
        safe = safe_cmds(self.safe_edge_used)
        for n in live:
            try:                     # (e35, MIRLT_EDGE_LEARNED) this robot's edge threshold learned on this table
                import edgecheck as EC_
                learned = EC_.robot_cmds(self.a.conf_dir, n) if not self.a.dry else []
            except Exception:  # noqa: BLE001
                learned = []
            if learned:
                say("  %s: edge sensors as learned on this table by the edge check: %s" % (n, "; ".join(learned)))
            for cmd in safe + learned + ["set follow_look_cm %.1f" % FOLLOW_LOOK_CM] + border_cmds(self.rect):
                self.send(n, cmd)
                time.sleep(0.01)
            self.send(n, "status")
        self.pump(2.0)
        # (11-05h, Nick 20:46) the robot-side safety layers (tilt stop, bottom-zone drop) READ BACK; a robot whose
        # layers do not read back after two tries stays out of the run
        import observe as OB
        want = OB.safety_settings(self.safe_edge_used)
        self.params_read = getattr(self, "params_read", {})
        for attempt in range(2):
            for n in live:
                for k in want:
                    self.params_read.setdefault(n, {}).pop(k, None)
                    self.send(n, "get %s" % k)
                    time.sleep(0.01)
            self.pump(2.0)
            bad = {n: OB.check_safety(want, self.params_read.get(n, {})) for n in live}
            bad = {n: v for n, v in bad.items() if v}
            if not bad:
                break
            for n, lst in bad.items():
                for k, v, g in lst:
                    self.send(n, "set %s %g" % (k, v))
            self.pump(0.5)
        for n in list(live):
            lst = OB.check_safety(want, self.params_read.get(n, {}))
            if lst:
                say("SAFETY: %s's safety layers did not read back (%s): it stays out of the run" % (
                    n, "; ".join("%s sent %g, read %s" % x for x in lst)))
                c.R[n].mode, c.R[n].out_why = "gone", "safety layers not read back"
                live.remove(n)
            else:
                say("  %s: safety layers on and read back (tilt stop %g deg, edge guard %g)" % (
                    n, want["tilt_stop_deg"], want["safe_edge"]))
                c.event(c.R[n], "safety armed", ", ".join("%s %g" % (k, v) for k, v in want.items()))
        if not live:
            raise SystemExit("No robot's safety layers read back: nothing moved.")
        # (e18, 6) the drive and turn calibration in use, read back so a correction measured in this run can be saved
        for n in live:
            for k in ("wheel_scale", "gyro_scale"):
                self.send(n, "get %s" % k)
                time.sleep(0.01)
        self.pump(1.0)
        c.params = self.params_read
        if not self.a.dry and FC.CURVE_LIVE and SG_flag("MIRLT_CURVE_FLASH_RESET"):
            # (e19, Nick 12 Nov: Left's arc_k_scale 1.0736 reset to 1.0) a curve scale saved on a robot came from one
            # session; this run's own fleet estimate is applied live instead (curve_live). Saved 1.0, said
            for n in live:
                sc = c.R[n].arc_scales
                if sc is not None and (abs(sc[0] - 1.0) > 1e-4 or abs(sc[1] - 1.0) > 1e-4):
                    for cmd in ("set arc_k_scale 1.0000", "set arc_d_scale 1.0000", "save"):
                        self.send(n, cmd)
                    c.R[n].arc_scales = (1.0, 1.0)
                    c.event(c.R[n], "curve scales reset", "arc_k_scale %.4f, arc_d_scale %.4f saved on it -> 1.0 (Nick "
                            "12 Nov); this run's fleet curve estimate is set live instead" % sc)
        # (e28, A; e28 audit A1) the running estimate of each robot's steady error, loaded and saved on the robot BEFORE its
        # follow run starts: the firmware refuses `corr save` while a run is going ("busy: send stop first"), so e28's call
        # after the discovery (follow already running) never reached any robot's flash
        self.steady_start(live)
        import safety_group as SG
        say(SG.start_words())
        if not self.a.dry:
            import odo_trust as OT
            c.trust.update(OT.load(list(c.R)))            # (e18, 5) each robot's own record from earlier runs
            OT.link(c.trust)                              # (e18b, the replay) pooled as one fleet record
            try:                                          # (e32, MIRLT_ODO_SAVE_GUARD) the records as they were at
                self.trust_start = {n: t_.to_dict() for n, t_ in c.trust.items()}   # the start, to put back
            except Exception:  # noqa: BLE001
                self.trust_start = {}
        for t_ in c.trust.values():
            t_.async_fit = True                           # (e19, audit 12) the trust refits off the 50 ms loop
        for n in live:
            c.event(c.R[n], "odometry trust", c.trust[n].words())
        for n in live:
            fw = self.fw.get(n) or "?"
            new = fw >= FC.FRESH_FW
            if new:
                self.send(n, "set follow_wd_ms %d" % FC.WD_MS)
            if fw >= FC.STALL_FW:
                # (e32, MIRLT_FW_STALL_CUT) the firmware's own stall cut on (its default) or off, said every start
                self.send(n, "set stall_cut_ms %d" % (FW_STALL_CUT_MS if FC.FW_STALL_CUT else 0))
            elif FC.STALL_GUARD:
                c.event(c.R[n], "stall guard", "firmware %s has no stall cut of its own (2026-12-11e32 has): the Pi's "
                        "guard alone stops a stalled wheel, about %.1f s after it stalls" % (fw, FC.STALL_GUARD_S + 0.4))
            curves = c.motion_style == "curves" and fw >= FC.ARC_FW
            say("  %s: firmware %s, battery %s%%: %s; motion: %s" % (
                n, fw, c.R[n].battery if c.R[n].battery is not None else "?",
                "speed and steer changes while driving, watchdog on" if new else
                "OLDER FIRMWARE: speed and steer changes by halt + resend (a short stop each), no watchdog",
                "CURVES (never stops on purpose)" if curves else
                "stop-turn-drive (%s)" % ("chosen: stopturn" if c.motion_style == "stopturn" else
                                         "its firmware is older than %s: reflash for curves" % FC.ARC_FW)))
            c.event(c.R[n], "firmware", "%s (%s)" % (fw, "fspd/fsteer/watchdog" if new else "halt + resend"))
        self.old_fw_check(live)                # (e26 audit) a missed flash: flagged, e26's planning back to e25b's
        for attempt in range(3):
            for n in live:
                if self.run_exp.get(n) != "follow":
                    self.send(n, "run follow")
            self.pump(3.0)
            if all(self.run_exp.get(n) == "follow" for n in live):
                break
        if WAKE_AT_START:
            self.recheck_woken(live)       # (e22) a robot woken from sleep restarted: its compass check, then it joins
        for n in live:
            if self.run_exp.get(n) != "follow":
                say("  %s did not start following: out of the run." % n)
                c.R[n].mode, c.R[n].out_why = "gone", "did not start following"
        live = [n for n in live if c.R[n].mode != "gone"]
        say("Waiting for the camera and each robot's own pose ...")
        # (e10) a bridge handed over by another runner (the school's tag bridge) may still be fitting its cameras
        end = time.time() + (90 if getattr(self.a, "external_bridge", False) else 25)
        told = {}
        while time.time() < end:
            self.pump(0.3)
            if getattr(self.a, "external_bridge", False):
                # (e10, C3) a robot handed over with no pose of its own yet (the school's runner tells each robot
                # where it is from its roof tag): told from its first tag fix, which carries the heading too
                for n in live:
                    r = c.R[n]
                    if r.own is None and r.cam is not None and r.cam[3] is not None and \
                            time.time() - told.get(n, 0.0) > 2.0:
                        told[n] = time.time()
                        self.send(n, "fpose %.2f %.2f %.2f 1.0 3.0" % (r.cam[1], r.cam[2], r.cam[3]))
            if all(c.R[n].cam is not None and c.R[n].own is not None for n in live):
                break
        if not getattr(self.a, "no_discovery", False):
            import start_discovery as D
            posed = [n for n in live if c.R[n].own is not None and c.R[n].cam is not None]
            if D.ENABLED and posed:
                self.discover(posed)     # (e10, C1)
            elif D.ENABLED:
                say("Discovery skipped: no robot has a camera fix and its own pose yet.")
        for n in live:
            r = c.R[n]
            if r.mode == "gone":
                say("  %s: %s: out of the run." % (n, r.out_why))
                continue
            if (r.cam is None and not self.camera_off) or r.own is None:
                say("  %s: %s: out of the run." % (n, "no camera fix" if r.cam is None else "no own pose"))
                r.mode, r.out_why = "gone", "not seen at the start"
                continue
            c.t = self.AC.now()
            c.begin(n, held=self.held.get(n))
            self.joined.add(n)
            q = r.cam if r.cam is not None else (None, r.own[1], r.own[2])
            say("  %s joins at %.1f, %.1f (facing %.0f deg)" % (n, q[1], q[2], r.own[3]))
        if not self.joined:
            raise SystemExit("No robot could join.")
        for n, pk in sorted(self.parked.items()):
            # (e26d, MIRLT_PARKED_KEEPOUT) a robot the start kept out stands where it was left: everyone keeps out of it
            if n in c.R:
                continue
            c.t = self.AC.now()
            q = c.on_parked(n, pk["x"], pk["y"], pk.get("why", "kept out"))
            if q is not None:
                say("  %s stays parked at %.1f, %.1f (%s): every robot keeps %.1f cm from its middle; the camera "
                    "follows it" % (n, q["x"], q["y"], pk.get("why", "kept out"), q["r"]))

    # -- the roam --------------------------------------------------------------------------------------------------
    def cam_fit_thread(self):
        """(e32, MIRLT_CAM_CLOCK_SMOOTH; the 08:31 run: the camera clock's fit was 72 % of the slow passes' time) The fit
        runs in its own daemon thread every CLOCK_EVERY_S on copies of the histories (vectorised: a few ms); the planner's
        pass only applies its result (align_cams_smooth)."""
        c = self.ctrl
        if not (FC.CAM_SMOOTH and FC.CAM_CLOCK == "percam"):
            return
        import threading

        def loop():
            while not getattr(self, "_cam_fit_stop", False):
                time.sleep(FC.CLOCK_EVERY_S)
                try:
                    c.cam_fit_bg()
                except Exception as e:   # noqa: BLE001  (a fit that fails is retried next time; said once)
                    if not getattr(self, "_cam_fit_said", False):
                        self._cam_fit_said = True
                        say("  (camera clock fit failed once: %s; tried again every %.0f s)" % (e, FC.CLOCK_EVERY_S))
        c.cam_fit_async = True
        threading.Thread(target=loop, name="cam-clock-fit", daemon=True).start()

    def usb_watch_start(self):
        """(e32, MIRLT_USB_WATCH) The USB cameras seen now and the Pi's throttle flags at the start (usb_watch.py)."""
        import safety_group as SG_u
        self.usbw = None
        if not SG_u.flag("MIRLT_USB_WATCH") or self.a.dry:
            return
        try:
            import usb_watch as UW
            self.usbw = UW.Watch(self.dir)
            for line in self.usbw.start_words():
                say(line)
        except Exception as e:   # noqa: BLE001
            say("  (USB / throttle watch not started: %s)" % e)

    def roam(self, hours):
        c = self.ctrl
        self.t0 = self.AC.now()
        t_end = self.t0 + hours * 3600.0
        last_disk = last_say = self.t0
        if self.frames is not None:
            self.frames.active(True, "freeroam")
        say("Free roam: %s, until each is at %d %% or %.1f h. Ctrl+C (or ./run-fleet-pi.sh freeroam-stop) stops "
            "every robot." % (", ".join(sorted(self.joined)), c.floor, hours))
        say(board_words(self.rect, "" if self.a.dry else getattr(self.a, "calib", ""), self.a.edge_rule))
        why = None
        self.linkp = None
        import safety_group as SG_
        if SG_.value("MIRLT_LINK_PROCESS") == "separate":
            try:
                import link_process as LP_
                self.linkp = LP_.LinkProcess(self._robot_ips())
                c.link_separate = True
                say("Heartbeats from the link process (every %.1f s while the planner is alive%s; %s)." % (
                    LP_.HEARTBEAT_S, ", from its start and through the first pass (up to %.1f s; the planner sent %d "
                    "while it started)" % (LP_.FIRST_PASS_S, self.linkp.parent_sent) if self.linkp.mode == "start" else "",
                    LP_.VERSION))
            except Exception as e:      # noqa: BLE001  (in-loop heartbeats as before)
                say("  (link process not started: %s; heartbeats from the planner's pass)" % e)
                c.link_separate = False
        ips_t = 0.0
        self.pprof = None
        import safety_group as SGP_
        if SGP_.value("MIRLT_PASS_PROFILE") == "slow":
            try:                                   # (e28) where a slow pass spends its time, written to pass_profile.txt
                import pass_profile as PPF_
                self.pprof = PPF_.PassProfiler(self.dir, PPF_.SLOW_S)
                say("Slow passes (over %.1f s) are profiled into pass_profile.txt (%s)." % (PPF_.SLOW_S, PPF_.VERSION))
            except Exception as e:      # noqa: BLE001
                say("  (pass profile not started: %s)" % e)
        self.cam_fit_thread()                          # (e32, MIRLT_CAM_CLOCK_SMOOTH) the camera clock's fit off the pass
        self.usb_watch_start()                         # (e32, MIRLT_USB_WATCH) the USB cameras and the throttle flags
        while True:
            now = self.AC.now()
            if self.linkp is not None and not self.linkp.p.is_alive():
                # (e26 audit) the link process died: the heartbeats come from the planner's pass again at once (e25b's
                # way, with its watchdog stretch), instead of every robot's watchdog braking every move from now on
                say("!! The link process stopped (exit code %s): heartbeats from the planner's pass again." %
                    self.linkp.p.exitcode)
                c.event(None, "link process", "stopped (exit code %s): in-loop heartbeats" % self.linkp.p.exitcode)
                self.linkp, c.link_separate = None, False
            if self.linkp is not None:
                self.linkp.alive()                     # (e26) the planner is alive: heartbeats go on
                if FC.HORIZON_MEASURED and hasattr(self.linkp, "set_alive_s"):
                    self.linkp.set_alive_s(c.h_s())    # (e29) for as long as the planner has booked ahead
                if now - ips_t > 5.0:
                    ips_t = now
                    self.linkp.ips(self._robot_ips())
            self.pass_work(now)                    # (e29) drain, fixes, tick
            self.pictures()                        # (e09, B4)
            if c.all_out():
                why = "every robot is out (battery %d %%, or silent)" % c.floor
                break
            if now >= t_end:
                why = "the time cap (%.1f h)" % hours
                break
            if self.guard is not None and now - last_disk > DISK_CHECK_S:
                last_disk = now
                st = self.frames.check_space() if self.frames is not None else self.guard.state()
                if st and st.get("stop"):
                    why = "the Pi's card is nearly full (%s)" % st.get("why")
                    break
            if now - getattr(self, "_trust_cp", self.t0) >= FC.CHECKPOINT_S:
                self._trust_cp = now                   # (e18, 6) a crash or power cut loses at most a minute
                self.trust_save("checkpoint")
            if now - getattr(self, "_shape_live_t", 0.0) >= SHAPE_LIVE_S:
                self._shape_live_t = now               # (e22, 7) Mission Control's live error shapes, every second
                self.write_shape_live()
            if now - last_say > 60.0:
                last_say = now
                say("[%7.1f] " % (now - self.t0) + "; ".join(
                    "%s %s %s%% %d moves" % (n, r.mode, r.battery if r.battery is not None else "?", r.n_moves)
                    for n, r in c.R.items()))
                self.write_state(why=None)
            work = self.AC.now() - now
            if self.__dict__.get("mfeed") is None:     # (12 Nov) the Pi efficiency monitor's feed: loop time,
                import monitor_feed as MF_            # picture ages, the detector's share (read-only, monitor_feed.py)
                self.mfeed = MF_.Feed(self.dir)
            self.mfeed.tick(work, self)
            if self.pprof is not None:
                self.pprof.pass_done(work)             # (e28) its samples kept only when this pass was slow
            time.sleep(max(0.0, TICK_S - work))
        if self.pprof is not None:
            self.pprof.close()
        say("\nThe run ends: %s." % why)
        self.stop_all(why)                     # (e19, audit H1) stop FIRST, then anything is saved
        c.event(None, "end", why)
        self.end_save(why)
        return why

    def old_fw_words(self):
        """(e26 audit) One warning per robot whose firmware is older than 2026-12-04e25 or not known."""
        out = []
        for n in sorted(self.fw.keys() | set(getattr(self, "names", []) or [])):
            r = self.ctrl.R.get(n) if getattr(self, "ctrl", None) is not None else None
            if r is not None and r.mode == "gone":
                continue
            fw = self.fw.get(n)
            if FC.fw_before_e25(fw):
                out.append("%s is on firmware %s, older than %s (or not known): e26 was tested on %s. Flash it "
                           "(the e26 report's step b); to stop now: ./run-fleet-pi.sh stopall" % (
                               n, fw or "unknown", FC.E25_FW, FC.E25_FW))
        return out

    def old_fw_check(self, live):
        """(e26 audit, MIRLT_OLD_FW) At the start: every robot on old or unknown firmware named in a warning (here, in
        the events, in state.json and in every status); with MIRLT_OLD_FW=e25b (the default) e26's planning parts go
        back to e25b's way for the whole fleet for this run."""
        old = [n for n in live if FC.fw_before_e25(self.fw.get(n))]
        self.old_fw = old
        if not old:
            return []
        for w in self.old_fw_words():
            say("!! OLD FIRMWARE: " + w)
        changed = []
        if FC.OLD_FW_MODE == "refuse":       # (e26b, Nick 5 Dec 10:07: refuse to start on old firmware, "it would be unsafe")
            raise SystemExit("NOT STARTED: %s on firmware older than %s or not known. Nothing moved. Flash it (the e26 "
                             "report's step b) and start again; MIRLT_OLD_FW=e25b runs anyway with e25b's planning." % (
                                 ", ".join(old), FC.E25_FW))
        if FC.OLD_FW_MODE == "e25b":
            changed = FC.old_fw_fallback()
            say("!! Because of it, e26's planning runs e25b's way for this whole run (%s back to e25b; "
                "MIRLT_OLD_FW=flag keeps e26's)." % (", ".join(changed) or "already"))
        for n in old:
            self.ctrl.event(self.ctrl.R[n], "old firmware", "%s older than %s or unknown; e26 planning %s" % (
                self.fw.get(n) or "unknown", FC.E25_FW, "back to e25b's (%s)" % ", ".join(changed) if changed else
                "unchanged (MIRLT_OLD_FW=%s)" % FC.OLD_FW_MODE))
        return changed

    def _robot_ips(self):
        """(e26) {name: ip} of the robots the link knows (for the link process)."""
        try:
            with self.link.session.lock:
                return {n: r["ip"] for n, r in self.link.session.robots.items() if r.get("ip")}
        except Exception:      # noqa: BLE001
            return {}

    def stop_all(self, why=""):
        lp = getattr(self, "linkp", None)
        if lp is not None:
            try:
                lp._on.value = 0                       # (e26) no more heartbeats (the process ends by itself; joined
            except Exception:      # noqa: BLE001     # later, never before the stops go out)
                pass
        """(e19, audit H1) `stop` to every robot, sent FIRST at every ending (the time cap, all out, Stop / Ctrl+C /
        SIGTERM, an error), before anything is saved: a save that fails (a full card) or hangs can no longer leave the
        robots driving. Each send on its own; returns the robots it went to. close() sends it again later."""
        sent = []
        for n in list(self.names):
            try:
                self.link.send_name(n, "stop")
                sent.append(n)
            except Exception:  # noqa: BLE001
                pass
        if not getattr(self, "_stop_said", False):
            self._stop_said = True
            say("Every robot is sent stop (%s), before anything is saved." % (", ".join(sent) or "none answered"))
        return sent

    def end_save(self, why):
        """(e17 item 6, e18 decision 6) Every calibration correction this run measured, saved by the agreement rules at
        ANY end (here at the run's own end; main's finally for Stop / Ctrl+C / SIGTERM / an error), once; and every
        robot's odometry trust record into the Pi's store. (e17: the 4-hour run ended on its time cap with 126-176
        consistent curve fits a robot and nothing saved.)"""
        if getattr(self, "_end_saved", False):
            return
        self._end_saved = True
        c = self.ctrl
        if getattr(self, "usbw", None) is not None:
            try:
                say(self.usbw.end_words())       # (e32, MIRLT_USB_WATCH) the throttle flags at the end
            except Exception as e:  # noqa: BLE001
                say("(throttle flags not read at the end: %s)" % e)
        try:
            k = c.end_zeros(why)                 # (e26d, MIRLT_ZEROS_END) the open speed-zero stretches, written first
            if k:
                say("(%d speed-zero stretch%s still open at the end: written into zeros.csv)" % (k, "es" if k > 1 else ""))
        except Exception as e:  # noqa: BLE001
            say("(the open speed-zero stretches were not written: %s)" % e)
        self.shape_fit_save(why)                 # (e22, 5) the back reach refitted from this run's own record
        try:
            done = c.save_corrections(why)
            self.saved_corrections = done
        except Exception as e:  # noqa: BLE001
            done = []
            say("(the calibration corrections were not saved: %s)" % e)
        # (e19, audit 7) ONE owner of wheel_scale / gyro_scale: this run's measurements join each robot's pool on the Pi
        try:
            import start_discovery as D
            for q in done or []:
                if q.get("pool"):
                    k = "wheel" if q["param"] == "wheel_scale" else "gyro"
                    D.pool_fit(self.a.conf_dir, q["robot"], {k: q["new"], k + "_se": max(1e-4, q["hw"] / 1.96),
                                                             "abs": True},
                               source="dry" if self.a.dry else "real", run=os.path.basename(self.dir.rstrip("/")))
        except Exception as e:  # noqa: BLE001
            say("(this run's corrections not added to the pool: %s)" % e)
        try:
            self.pump(0.3)
        except Exception:  # noqa: BLE001
            time.sleep(0.3)
        self.trust_save("the run ended: %s" % why)

    def steady_folder(self):
        """(e28) Where the steady-error store lives: the site's settings folder (a dry run has its own: dry_conf_dir)."""
        return getattr(self.a, "conf_dir", None)

    def steady_start(self, live=None):
        """(e28, A; Nick 9 Dec: "calibration sticks") Each robot's running estimate of its steady odometry error is loaded
        from the Pi (steady_learn.json, per surface: the site) and handed to the controller, which goes on learning; the
        estimate is sent to the robot and saved on it (corr save), so a robot never runs on its out-of-the-box values
        once it has been measured. Nothing is sent on a dry run (the simulator) or with MIRLT_STEADY_LEARN=off."""
        import safety_group as SG_
        mode_ = SG_.value("MIRLT_STEADY_LEARN")
        if mode_ not in ("learn", "log"):
            return
        send_ok = mode_ == "learn"   # (e28c, 10 Dec run: the learner's gyro is in integrated-rate units, not the
        # firmware's library-yaw units (yaw = 0.917 x rate), so saving it would put back an 8 % heading error; log only)
        try:
            import steady_learn as SLm
            surface = getattr(self.a, "site", None) or "home"
            c = self.ctrl
            c.steady_surface = surface
            c.steady = SLm.load(self.steady_folder(), surface, list(c.R.keys()))
            sent = {}
            for n, L in c.steady.items():
                if live is not None and n not in live:
                    continue
                if c.R[n].mode in ("gone", "out"):
                    continue
                # (e28 audit A2) the values in force on the robot now (read back at the start; the curve scales from its
                # boot / saved lines), so a value is sent only when it is sure, within the firmware's limits and differs
                # from the one in force past its error bar (steady_learn.Learner.commands); the one it replaces is said
                was = dict((self.params_read.get(n) or {}))
                sc_ = c.R[n].arc_scales
                if sc_ is not None:
                    was.setdefault("arc_k_scale", sc_[0])
                    was.setdefault("arc_d_scale", sc_[1])
                cmds, why_not = L.commands(in_force=was, explain=True)
                for k_, w_ in sorted(why_not.items()):
                    say("  %s: %s not sent (%s)" % (n, k_, w_))
                if not send_ok:
                    say("  %s: steady error learned and logged, not sent (MIRLT_STEADY_LEARN=log): %s" % (
                        n, "; ".join(cmds) or "nothing sure yet"))
                    continue
                if not cmds:
                    say("  %s: no steady-error value to save on %s (none learned yet, or none sure and different "
                        "from the one in use)" % (n, surface))
                    continue
                for cmd in cmds:
                    if not self.a.dry:
                        self.send(n, cmd)
                        time.sleep(0.01)
                sent[n] = (cmds, was)
                v = L.values()
                c.event(c.R[n], "calibration loaded", "steady error from %d runs: wheel %.4f +- %.4f, gyro %.4f +- %.4f, "
                        "curves k %.3f d %.3f: %s (in use before: %s)" % (
                            L.runs, v["wheel_scale"][0], v["wheel_scale"][1], v["gyro_scale"][0], v["gyro_scale"][1],
                            v["arc_k_scale"][0], v["arc_d_scale"][0], "; ".join(cmds),
                            ", ".join("%s %.4f" % (k_, was[k_]) for k_ in sorted(was) if k_ in SLm.SAVE_LIMITS)))
                say("  %s: steady error loaded (%d runs): %s" % (n, L.runs, "; ".join(cmds)))
            if sent and not self.a.dry:
                # (e28 audit A1: observe, then trust) read back what the robot now uses: a value it refused is said
                for n in sent:
                    for k_ in ("wheel_scale", "gyro_scale"):
                        self.params_read.setdefault(n, {}).pop(k_, None)
                        self.send(n, "get %s" % k_)
                        time.sleep(0.01)
                self.pump(1.0)
                for n, (cmds, was) in sent.items():
                    for cmd in cmds:
                        k_, v_ = cmd.split()[2], float(cmd.split()[3])
                        if k_ in ("arc_k_scale", "arc_d_scale"):
                            continue
                        got = (self.params_read.get(n) or {}).get(k_)
                        if got is None or abs(got - v_) > 5e-4:
                            say("  %s: %s NOT taken by the robot (sent %.4f, it reads %s): it runs on the value it had"
                                % (n, k_, v_, "nothing" if got is None else "%.4f" % got))
                            c.event(c.R[n], "calibration", "%s not taken (sent %.4f, reads %s)" % (k_, v_, got))
                for n, (cmds, was) in sent.items():
                    ks = {cmd.split()[2]: float(cmd.split()[3]) for cmd in cmds}
                    if "arc_k_scale" in ks or "arc_d_scale" in ks:
                        sc_ = c.R[n].arc_scales or (1.0, 1.0)
                        c.R[n].arc_scales = (ks.get("arc_k_scale", sc_[0]), ks.get("arc_d_scale", sc_[1]))
        except Exception as e:  # noqa: BLE001
            say("  (the steady-error estimates were not loaded: %s)" % e)

    def steady_save(self, why):
        """(e28, A) The running estimates written to the Pi's store (every checkpoint and every end)."""
        st = getattr(self.ctrl, "__dict__", {}).get("steady")
        if not st or self.a.dry:
            return None
        try:
            import steady_learn as SLm
            ref = getattr(self.ctrl, "cal_refused", lambda n: None)
            keep = {}
            for n_, L_ in st.items():
                w_ = ref(n_)
                if w_:
                    if "checkpoint" not in why:
                        say("  %s: steady error NOT saved: %s (MIRLT_CAL_SAVE_GUARD)" % (n_, w_))
                    continue
                keep[n_] = L_
            p = SLm.save(self.steady_folder(), getattr(self.ctrl, "steady_surface", "home"), keep,
                         run_ended="checkpoint" not in why)
            if p and "checkpoint" not in why:
                say("Steady-error estimates saved (%s)." % p)
            return p
        except Exception as e:  # noqa: BLE001
            say("(the steady-error estimates were not saved: %s)" % e)
            return None

    def trust_save(self, why):
        import safety_group as SG
        self.steady_save(why)                   # (e28, A) the running estimates, with every trust save
        if getattr(self, "camtrust", None) is not None:
            try:                            # (e20) the site's camera trust: every checkpoint and every end
                p_ = self.camtrust.save(why=why)
                if p_ and "checkpoint" not in why:
                    say("Camera trust saved (%s): %s" % (p_, "; ".join(self.camtrust.plain_words())))
                with open(os.path.join(self.dir, "camera_trust.json"), "w") as f:
                    json.dump(dict(self.camtrust.summary(), words=self.camtrust.plain_words(),
                                   motion_heading=self.ctrl.mheading.summary()), f, default=str)
            except Exception as e:  # noqa: BLE001
                say("(camera trust not saved: %s)" % e)
        if self.a.dry or not (SG.flag("MIRLT_SAVE_CAL_AT_END") and SG.flag("MIRLT_BLIND_ALLOW")):
            return None
        import odo_trust as OT
        ref = getattr(self.ctrl, "cal_refused", lambda n: None)
        if SG.flag("MIRLT_ODO_SAVE_GUARD") and hasattr(self.ctrl, "odo_refused"):
            # (e32; 08:31: Left's record was saved by the minute checkpoints while its wheel stalled) a robot with a
            # recent stall is skipped by checkpoints; one whose wheel failed gets its start-of-run record put back
            ref = lambda n: self.ctrl.odo_refused(n, "checkpoint" in why)    # noqa: E731
        keep = {n: t for n, t in self.ctrl.trust.items() if not ref(n)}
        back = {}
        if SG.flag("MIRLT_ODO_SAVE_GUARD"):
            st_ = getattr(self, "trust_start", None) or {}

            class _D:
                def __init__(self, d):
                    self.d = d

                def to_dict(self):
                    return self.d
            back = {n: _D(st_[n]) for n in self.ctrl.trust if n not in keep and n in st_ and
                    getattr(self.ctrl.R.get(n), "wheel_failed", None)}
        p = OT.save(dict(keep, **back), why=why)   # (e31b) the guard
        if p and "checkpoint" not in why:
            say("Odometry trust records saved (%s): %s%s" % (p, "; ".join(t.words() for t in keep.values()) or "none",
                                                            ("; put back to the start's record (a failed wheel): %s" %
                                                             ", ".join(sorted(back))) if back else ""))
        return p

    def shape_fit_save(self, why):
        """(e22, 5; Nick 13 Nov: "keep the measured 19 cm; make sure it is refitted from each real run's data") Each
        robot's error-shape fit at the run's end (error_shape.AxesFit: its own record or the fleet's, the measured cone
        as the prior until the record weighs enough) into shape_fit.json, and said: the back reach (stuck wheels) now
        against the 18.9 cm prior. The record itself (odo_trust's samples, each with its error along and across its own
        track) is saved with the trust records, so the next run starts from it."""
        out = {}
        try:
            for n, r in self.ctrl.R.items():
                sh = getattr(r, "shape", None)
                if sh is None:
                    continue
                f = dict(sh.axes_fit._compute())
                out[n] = {k: (round(v, 3) if isinstance(v, float) else v) for k, v in f.items()}
            with open(os.path.join(self.dir, "shape_fit.json"), "w") as fh:
                json.dump(dict(why=why, robots=out), fh, indent=1, default=str)
            say("Error shape refitted from this run's record: " + "; ".join(
                "%s back reach %.1f cm (prior %.1f, %s, %d samples)" % (n, f.get("b_back", 0.0),
                                                                        f.get("prior_b_back", 0.0),
                                                                        f.get("source"), f.get("n", 0))
                for n, f in out.items()))
        except Exception as e:  # noqa: BLE001
            say("(the error shape's fit was not written: %s)" % e)
        return out

    def recheck_woken(self, live):
        """(e22) A robot woken from deep sleep restarted (a fresh boot: "not calibrated since power-on", every value not
        saved on it gone): its compass check only, where it stands (no spin, no roll: a few degrees' wiggle; its saved
        gyro and wheel scales are kept: run_plan's compass_only way), one robot at a time, then its follow run."""
        import calib_room as CR
        for n in [n for n in live if self.run_exp.get(n) != "follow" and n in self.__dict__.get("not_cal", set())]:
            say("  %s restarted when it woke (not calibrated since power-on): its compass check where it stands, then "
                "it joins (about 10 s)" % n)
            self.send(n, "stop")
            self.send(n, "set calib_spin_deg 0")
            self.send(n, CR.caps_cmd([(d, 0.0) for d in CR.CAP_DEGS]))
            self.pump(0.3)
            self.__dict__.setdefault("cal_ok", set()).discard(n)
            self.send(n, "calibrate")
            end = time.time() + 90.0
            while time.time() < end and n not in self.cal_ok:
                self.pump(0.3)
            self.ctrl.event(self.ctrl.R[n], "compass checked", "after its wake: %s" % (
                "done" if n in self.cal_ok else "no answer in 90 s"))
            self.not_cal.discard(n)
            for _ in range(3):
                if self.run_exp.get(n) == "follow":
                    break
                self.send(n, "run follow")
                self.pump(3.0)

    def write_shape_live(self):
        """(e22, 7; Nick 13 Nov: "show the error shape live in Mission Control, every second") Each robot's error shape
        (error_shape.Shape.draw: its pose, disc, ellipse and seen segment), stage and lost flag into shape_live.json
        (small; atomic). live_view.py reads it for the map page; state.json stays once a minute."""
        c = self.ctrl
        try:
            d = dict(t=self.AC.now(), robots={n: dict(shape=(r.shape.draw() if getattr(r, "shape", None) is not None
                                                              else None),
                                                       summary=(r.shape.summary() if getattr(r, "shape", None)
                                                                is not None else None),
                                                       stage=getattr(r, "stage", None), lost=r.lost is not None,
                                                       rescue=bool(r.__dict__.get("rescue")))
                                               for n, r in c.R.items()})
            tmp = os.path.join(self.dir, "shape_live.json.tmp")
            with open(tmp, "w") as f:
                json.dump(d, f, default=str)
            os.replace(tmp, os.path.join(self.dir, "shape_live.json"))
        except Exception:  # noqa: BLE001
            pass

    def write_state(self, why):
        c = self.ctrl
        st = dict(version=VERSION, version_tagfree=VERSION_TAGFREE, version_monitor=VERSION_MONITOR, core=FC.VERSION, t0=self.t0, now=self.AC.now(), ended=why, seed=self.a.seed,
                  robots={n: dict(mode=r.mode, out=r.out_why, battery=r.battery, moves=r.n_moves, fw=self.fw.get(n),
                                  lost=r.lost is not None,
                                  # (e21) its one error shape and Nick's stage (Mission Control draws them)
                                  shape=(r.shape.summary() if getattr(r, "shape", None) is not None else None),
                                  stage=getattr(r, "stage", None),
                                  fw_refusals=r.__dict__.get("fw_rej")) for n, r in c.R.items()},
                  stage_s={k: round(v, 1) for k, v in (getattr(c, "stage_s", None) or {}).items()},
                  counts=c.counts, tracking=self.layer.summary(),
                  tagfree=self.tagfree.summary() if self.tagfree is not None else None,
                  filters={n: (r.fp.summary() if r.fp is not None else None) for n, r in c.R.items()},
                  odo_trust={n: t.summary() for n, t in getattr(c, "trust", {}).items()},     # (e18, 5)
                  camera_trust=(dict(words=self.camtrust.plain_words(), calls=dict(self.camtrust.calls),
                                     events=list(self.camtrust.events[-10:]))
                                if getattr(self, "camtrust", None) is not None else None),          # (e20)
                  excursions=list(getattr(c, "excursions", []))[-50:],
                  corrections_saved=list(getattr(self, "saved_corrections", []) or []))
        ep = list(getattr(c, "edge_parked", None) or [])
        st["edge_parked"] = [q["words"] for q in ep]       # (e12) robots parked at an edge: someone must move them
        nh = c.needs_hand() if hasattr(c, "needs_hand") else []
        st["needs_hand"] = [q["words"] for q in nh]        # (e13) robots waiting for a hand now (they rejoin when moved)
        try:
            st["old_fw"] = self.old_fw_words()                 # (e26 audit) old or unknown firmware: shown by status
            st["e26_planning_fallback"] = FC.OLD_FW_MODE == "e25b" and bool(getattr(self, "old_fw", None))
            st["heartbeats"] = "link process" if getattr(self, "linkp", None) is not None else "planner's pass"
            if KEPT_OUT_LOUD:
                st["kept_out"] = list(getattr(self, "kept_out", []) or [])     # (e26d) robots the start kept out
                st["parked"] = {q["parked"]: [q["x"], q["y"], q["r"]] for q in c.keepouts if q.get("parked")}
        except Exception:  # noqa: BLE001
            pass
        if ep or nh or os.path.exists(os.path.join(self.dir, "edge_parked.json")):
            write_edge_parked(self.dir, ep, nh)
        tmp = os.path.join(self.dir, "state.json.tmp")
        with open(tmp, "w") as f:
            json.dump(st, f, indent=1, default=str)
        os.replace(tmp, os.path.join(self.dir, "state.json"))

    def close(self):
        for n in self.names:
            try:
                self.link.send_name(n, "stop")
            except Exception:
                pass
        time.sleep(0.5)
        try:
            self.link.close()
        except Exception:
            pass
        self.source.close()
        self.tables.close()
        self.track.close()


def SG_flag(env):
    import safety_group as SG
    return SG.flag(env)


import safety_group as SG_cc        # noqa: E402
CAMERA_COVERAGE = SG_cc.flag("MIRLT_CAMERA_COVERAGE")   # (e35) plan only where a camera sees
DRY_ISOLATE_SITES = os.environ.get("MIRLT_DRY_ISOLATE", "1") != "0"   # (e35) not a safety switch: where a dry run
                                                                     # writes (0: e19-e34, home's folder only)


def dry_conf_dir():
    """(e19, audit H2) A simulator run's own settings folder: MIRLT_DRY_CONF_DIR, else ~/.config/mirlt-dry (beside the
    real ~/.config/mirlt, never inside it)."""
    return os.path.abspath(os.path.expanduser(os.environ.get("MIRLT_DRY_CONF_DIR") or "~/.config/mirlt-dry"))


def ending_signals():
    """(e19, audit H1) While a run ends: Ctrl+C, SIGTERM and SIGHUP are said and ignored (every robot has been sent
    stop; the saving goes on) instead of raising inside a save."""
    def late(*_):
        say("(already ending: every robot was sent stop; saving what can be saved)")
    import portable as PT_
    for s_ in [signal.SIGINT, signal.SIGTERM] + PT_.hangup_signals():     # (e34) no SIGHUP on Windows
        try:
            signal.signal(s_, late)
        except (ValueError, OSError):
            pass                      # not the main thread (tests)


def write_edge_parked(folder, ep, nh=()):
    """(e12) edge_parked.json in the run's folder: Mission Control's status box reads it (each robot left at an edge,
    where, why, and that someone must move it before the next run). (e13) nh: robots waiting for a hand NOW (they rejoin
    by themselves once moved in; the list empties when they do)."""
    try:
        tmp = os.path.join(folder, "edge_parked.json.tmp")
        with open(tmp, "w") as f:
            json.dump({"robots": ep, "words": [q["words"] for q in ep], "needs_hand": [q["words"] for q in nh],
                       "needs_hand_robots": list(nh)}, f, indent=1, default=str)
        os.replace(tmp, os.path.join(folder, "edge_parked.json"))
    except OSError:
        pass


def ml_detector_fn():
    """(e17, 4) The ML detector on demand: OFF (no model exists yet). With MIRLT_ML_ON_DEMAND=1 and a model file in
    MIRLT_ML_MODEL, a function the tracking layer calls only for robots that are unaccounted, unsure or asked for (a
    heading check), at a capped rate. Until a model and its bridge hook exist this returns None (the layer runs as
    without it), said once."""
    if os.environ.get("MIRLT_ML_ON_DEMAND", "0") != "1":
        return None
    path = os.environ.get("MIRLT_ML_MODEL", "")
    if not path or not os.path.exists(path):
        say("(MIRLT_ML_ON_DEMAND=1 but no detector model at MIRLT_ML_MODEL: the layer runs without it)")
        return None
    say("(MIRLT_ML_ON_DEMAND=1: model %s found; the detector is hooked in by tag-free mode (tagfree.py, "
        "MIRLT_TAGFREE), not here)" % path)
    return None


def stop_leads(a, names):
    """(e08, A5) each robot's stop lead {name: {speed: cm}}: --stop-lead NAME=SPEED:CM,... else the Pi's stop_leads.json
    (calib_run keeps it by WiFi name; at home the robots' names), else none (drives as planned)."""
    out = {}
    for spec in getattr(a, "stop_lead", None) or []:
        try:
            n, rest = spec.split("=", 1)
            out[n.strip()] = {float(x): float(y) for x, y in (kv.split(":") for kv in rest.split(",") if kv)}
        except ValueError:
            continue
    if a.dry or out:
        return out
    try:
        p = os.path.join(os.path.expanduser("~/.config/mirlt"), "stop_leads.json")
        recs = json.load(open(p))
        for n in names:
            sl = (recs.get(n) or {}).get("stop_lead_cm") or {}
            if sl:
                out[n] = {float(k): float(v) for k, v in sl.items()}
    except (OSError, ValueError, AttributeError):
        pass
    return out


def board_words(rect, calib="", edge_rule=None):
    """(11-05c) What board the planner assumes, said at the start (Nick 5 Nov: say what board size it assumes).
    (e08) and the edge rule in force."""
    import safety_rules as SR
    x0, y0, x1, y1 = rect
    src = os.path.basename(calib) if calib else "the simulator's board"
    head = "Board assumed: x %.0f to %.0f cm, y %.0f to %.0f cm (%.0f x %.0f cm, from %s). " % (
        x0, x1, y0, y1, x1 - x0, y1 - y0, src)
    tail = ("Walls or objects inside it are found during the run: a front stop felt twice, or an edge-guard or tilt "
            "stop, becomes a keep-out; one felt once fades after %.0f s (events: keep-out; keepouts.csv)."
            % SR.UNCONFIRMED_S)
    if (edge_rule or SR.EDGE_RULE) == "fixed":
        return head + ("Edge rule: fixed (before e08). Moves end %.0f cm or more inside it (%.0f x %.0f cm usable); "
                       "turns on the spot %.1f cm in. " % (FC.EDGE_CC, x1 - x0 - 2 * FC.EDGE_CC, y1 - y0 - 2 * FC.EDGE_CC,
                                                           FC.TURN_EDGE_CC)) + tail
    return head + ("Edge rule: derived (e08): a robot's middle stays half its diagonal (6.7 cm) + its position "
                   "uncertainty now + the camera's edge error (%.0f cm) from every edge along the whole path, plus its "
                   "stopping distance where it stops: about %.1f cm along a path and %.1f cm where a move ends when "
                   "the camera and the robot agree, more when they do not. " % (
                       SR.tracking_bias_cm("lights"), SR.clearance_cm(1.0, None, "lights", False),
                       SR.clearance_cm(1.0, 13.0, "lights", True))) + tail


def loopback_up():
    """In a fresh network namespace (unshare -rn) the loopback starts down (calib_run.py / sweeps/rp_shim.py's way);
    a no-op where it is up already. (e34) A no-op where there is no fcntl (Windows)."""
    try:
        import fcntl
    except ImportError:
        return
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


def border_cmds(rect):
    """The robots' own four-sided border 6 cm inside the board (run_plan.border_commands on a plain map)."""
    try:
        import run_plan as RP
        m = {"format": "alvik-fleet-map", "version": 1,
             "floor": {"x_min": rect[0], "y_min": rect[1], "x_max": rect[2], "y_max": rect[3]}, "robots": [],
             "tasks": {}}
        import fleetmap as FM
        return RP.border_commands(FM.normalize(m), RP.BORDER_CM)
    except Exception as e:      # noqa: BLE001  (the edge guard still stands)
        say("  (the robots' own border was not set: %s)" % e)
        return []


# ---------------------------------------------------------------------------------------------- the dry board
DRY_GAP_CM = 40.0        # robots start at least this far apart (the real start's instruction). Not chosen here
DRY_MARGIN_CM = 30.0     # and this far from every edge (the same)
DRY_TRIES = 2000         # (e35) random draws before the grid fallback. CHOSEN: only bounds the search; DOE: no


def dry_starts(rng, board, n, gap=DRY_GAP_CM, margin=DRY_MARGIN_CM, tries=DRY_TRIES):
    """(e35; `fleet.py freeroam 0.2 dry` hung on table8: six robots never fit home's 122 cm board and the draw looped
    for ever) n start spots on `board`, at least `gap` apart and `margin` from the edges: random draws (bounded), then
    a grid with the most room; a clear error when even the grid cannot hold n (never an endless loop)."""
    x0, y0, x1, y1 = board
    lo_x, hi_x, lo_y, hi_y = x0 + margin, x1 - margin, y0 + margin, y1 - margin
    if hi_x < lo_x or hi_y < lo_y:
        raise SystemExit("The simulated board (%.0f x %.0f cm) has no room %.0f cm from its edges." % (
            x1 - x0, y1 - y0, margin))
    for _ in range(tries):
        pts = [(rng.uniform(lo_x, hi_x), rng.uniform(lo_y, hi_y)) for _ in range(n)]
        if all(math.dist(pts[i], pts[j]) >= gap for i in range(n) for j in range(i + 1, n)):
            return pts
    nx = int((hi_x - lo_x) // gap) + 1
    ny = int((hi_y - lo_y) // gap) + 1
    if nx * ny < n:
        raise SystemExit("%d robots do not fit the simulated board %.0f x %.0f cm (%.0f cm apart, %.0f cm from the "
                         "edges: at most %d). Name fewer robots (robots=...)." % (n, x1 - x0, y1 - y0, gap, margin,
                                                                                    nx * ny))
    cells = [(lo_x + (hi_x - lo_x) * (i / max(1, nx - 1) if nx > 1 else 0.5),
              lo_y + (hi_y - lo_y) * (j / max(1, ny - 1) if ny > 1 else 0.5)) for j in range(ny) for i in range(nx)]
    rng.shuffle(cells)
    return cells[:n]


def dry_board(a, outdir, names):
    rng = random.Random(a.seed)
    import ladder as LD_
    board = LD_.site_board() or HOME_BOARD           # (e35) the site's board (table8: 244 cm), home's otherwise
    a._dry_rect = tuple(float(v) for v in board)
    x0, y0, x1, y1 = a._dry_rect
    pts = dry_starts(rng, a._dry_rect, len(names))
    starts = {n: [round(p[0], 1), round(p[1], 1), round(rng.uniform(-180, 180), 1)] for n, p in zip(names, pts)}
    for spec in getattr(a, "sim_start", None) or []:
        # (e12) --sim-start NAME=X,Y,HEADING: that robot starts there (e.g. at an edge, facing out: the rehearsal of
        # one robot stuck at an edge while the others roam)
        n_, _, v_ = spec.partition("=")
        if n_ in starts:
            starts[n_] = [float(q) for q in v_.split(",")][:3]
    sd = os.path.join(outdir, "sim")
    os.makedirs(sd, exist_ok=True)
    m = {"format": "alvik-fleet-map", "version": 1, "floor": {"x_min": x0, "x_max": x1, "y_min": y0, "y_max": y1},
         "robots": [{"name": n, "start": s} for n, s in starts.items()], "tasks": {}}
    mp = os.path.join(sd, "dry_map.json")
    json.dump(m, open(mp, "w"), indent=1)
    rate = 90.0 / (a.sim_minutes / 60.0)          # moving: 100 % -> 10 % in --sim-minutes of driving
    cfg = {"robot": {"battery_start_pct": [100.0, 100.0], "battery_moving_pct_per_h": rate,
                     "battery_idle_pct_per_h": rate / 4.0}}
    cp = os.path.join(sd, "sim_config.json")
    json.dump(cfg, open(cp, "w"), indent=1)
    cmd = [PY, os.path.join(TOOLS, "sim", "fleet_sim.py"), "--map", mp, "--out", sd, "--seed", str(a.seed), "--quiet",
           "--fixes-to", "127.0.0.1:%d" % a.fix_port, "--fix-hz", "%g" % float(getattr(a, "sim_fix_hz", 12.0) or 12.0), "--fix-delay", "0.15", "--fix-sigma", "0.5",
           "--config", cp, "--max-s", str(int(a.hours * 3600 + 300))]
    gaps = []
    T = a.hours * 3600.0
    for n in names:                                # tag dropouts: about one per robot every 6 min, 3-20 s long
        t = rng.uniform(60, 360)
        while t < T - 30:
            d = rng.uniform(3, 20)
            gaps.append("%s@%.0f:%.0f" % (n, t, d))
            t += d + rng.uniform(200, 520)
    for g in gaps:
        cmd += ["--cam-gap", g]
    for fw in a.sim_fw:
        cmd += ["--fw", fw]
    for s_ in getattr(a, "sim_asleep", None) or []:
        cmd += ["--asleep", s_]                    # (e22) that robot starts asleep: NAME:MIN[:FRAC] (fleet_sim)
    for s in a.sim_silent:
        cmd += ["--silent", s]
    for w in a.sim_wifi_drop:
        cmd += ["--wifi-drop", w]
    json.dump(dict(starts=starts, gaps=gaps, config=cfg, cmd=cmd), open(os.path.join(sd, "dry_setup.json"), "w"),
              indent=1)
    p = subprocess.Popen(cmd, stdout=open(os.path.join(sd, "sim_stdout.txt"), "w"), stderr=subprocess.STDOUT,
                         start_new_session=True)
    time.sleep(2.0)
    return p, ["127.0.0.%d" % (2 + k) for k in range(len(names))], gaps


# ---------------------------------------------------------------------------------------------- the real start
def real_start(a, outdir):
    """L0 + L1 of the remote ladder (as the DOE loop starts), a heading for every robot, then the camera bridge.
    Returns (names, ips, bridge process, frames, guard)."""
    import ladder as LD
    import diskguard as DG
    from ladder import LadderStop
    a.dir = outdir
    L = LD.Ladder(a)                  # a.dry (--dry-chain): the ladder's simulated board (pictures, not fixes)
    a._ladder = L
    st = DG.Guard(card=outdir).state()
    if st["stop"]:
        raise SystemExit("NOT STARTED: %s. Nothing moved. Free space first (./run-fleet-pi.sh space)." % st["why"])
    if not L.run_step("L0", in_order=True):
        raise SystemExit("L0 found no robot that can go on: nothing moved.")
    import safety_group as SG_h
    if SG_h.flag("MIRLT_HEALTH_CHECK") and hasattr(L, "health_check") and not getattr(a, "dry", False):
        try:                                   # (e31b) wheels both ways, battery, cameras: a problem keeps that robot out
            L.health_check(L.sub("health"), list(L.active()))
            L.save()
        except LadderStop as e:
            say("(the health check could not run: %s)" % e)
    if not any(L.st["passed"].get("L1:%s" % n) for n in L.active()):
        L.run_step("L1", in_order=True)
    names = [n for n in L.active("L1")]
    if not names:
        raise SystemExit("No robot passed L1 (calibration).")
    sub = L.sub("headings")
    for n in names:
        if L.heading(n) is None:
            say("  %s: heading not known: heading crawl first" % n)
            try:
                L.need_bench(sub)
                L.need_eye()
                q0 = L.eye.still(n) or L.pos(n)
                h, _ = L.crawl(n, q0, None, **L.hint_for(n, q0))
                q = L.eye.still(n) or q0
                L.set_pose(n, q[0], q[1], h, "crawl")
            except LadderStop as e:
                if getattr(a, "heading_out", False):
                    say("  %s: no heading (%s): it stays out of the run, parked where it is." % (n, e))
                    L.keep_out(n, "no heading for the free roam: %s" % e)
                else:
                    # (e08, A7; 6 Nov: Right parked for the whole run after the camera re-found it 15 cm from its first
                    # placement: a camera mis-placement, not its wheels) it joins HELD as an obstacle; the controller
                    # finds its heading by a nudge the camera watches and it rejoins
                    q = L.eye.still(n) if getattr(L, "eye", None) else None
                    q = q or L.pos(n)
                    h = getattr(e, "heading", None)
                    L.set_pose(n, q[0], q[1], h if h is not None else 0.0, "crawl failed: held")
                    a._held = dict(getattr(a, "_held", None) or {}, **{n: "heading"})
                    say("  %s: no heading (%s): it joins HELD as an obstacle; a short nudge the camera watches will "
                        "find its heading, then it rejoins." % (n, e))
    names = [n for n in L.active("L1") if L.heading(n) is not None]
    rect = tuple(L.rect)
    # (e26d) the robots the start kept out: named in state.json and the status, and those still on the board parked
    # there as keep-outs for everyone, followed by the camera bridge (MIRLT_PARKED_KEEPOUT)
    a._kept_out_words = L.kept_out_words() if hasattr(L, "kept_out_words") else []
    a._parked = {}
    if FC.PARKED_KEEPOUT:
        for n, why in L.st["kept_out"].items():
            p = L.pos(n)
            if n in names or p is None or not (rect[0] <= p[0] <= rect[2] and rect[1] <= p[1] <= rect[3]):
                continue
            a._parked[n] = dict(x=float(p[0]), y=float(p[1]), h=L.heading(n), why=why)
    L.drop_bench()
    L.drop_eye()
    m = {"format": "alvik-fleet-map", "version": 1,
         "floor": {"x_min": rect[0], "y_min": rect[1], "x_max": rect[2], "y_max": rect[3]},
         "robots": [{"name": n, "start": [*L.pos(n), L.heading(n)]} for n in names], "tasks": {},
         "notes": "home free roam"}
    mp = os.path.join(outdir, "map.json")
    json.dump(m, open(mp, "w"), indent=1)
    bcmd = bridge_pin() + [PY, os.path.join(HERE, "cam_bridge.py"), "--map", mp, "--calib", L.calib, "--stream", L.stream,
            "--out", os.path.join(outdir, "bridge")]
    for n in names:
        x, y = L.pos(n)
        bcmd += ["--at", "%s=%.2f,%.2f,%.2f" % (n, x, y, L.heading(n))]
    for n, pk in sorted(a._parked.items()):           # (e26d) the bridge follows a parked robot too (its body is known)
        bcmd += ["--at", "%s=%.2f,%.2f,%.2f" % (n, pk["x"], pk["y"], pk["h"] if pk["h"] is not None else 0.0)]
    if L.side_calib:
        bcmd += ["--side-stream", L.side_stream, "--side-calib", L.side_calib]
        kb = L.kept_bias()
        if kb is not None:
            bcmd += LD.side_bias_args(kb)
    if a.no_lights:
        bcmd += ["--no-lights"]
    if not getattr(a, "no_brick_watch", False):
        bcmd += ["--brick-watch"]          # (e09) the "what changed" watch on in free roam (7 Nov audit: never on)
    if getattr(a, "old_tracking", False):
        bcmd += ["--no-lock"]              # (e09) the lock-on off: the tracking before e09
    bf = open(os.path.join(outdir, "bridge.txt"), "w")
    import portable as PT_
    br = subprocess.Popen(PT_.nice_prefix(5) + bcmd, stdout=bf, stderr=subprocess.STDOUT)   # (e34) no nice on Windows
    say("Camera bridge started (%s)." % ", ".join(names))
    time.sleep(5.0)
    frames = guard = None
    if not a.no_frames and not a.dry:
        try:
            import doe_loop as DL
            fdir, _ = DG.frames_dir_for(outdir)
            guard = DG.Guard(card=outdir, frames_dir=fdir)
            ho_, hs_ = DL.frames_rates(LD.Eye.OVERHEAD_HZ, DL.SIDE_HZ)     # (e17) default 4 a second (MIRLT_FRAMES_HZ)
            streams = [("overhead", L.stream, ho_)]
            if L.side_stream:
                streams.append(("side", L.side_stream, hs_))
            import safety_group as SG_
            if SG_.value("MIRLT_FRAMES_IN") == "recorder":
                # (e26) its own process on the recorder's core, not two threads on the planner's (frames_proc.py)
                import frames_proc as FP_
                frames = FP_.FramesProxy(outdir, streams, frames_dir=fdir,
                                         cores=os.environ.get("MIRLT_FRAMES_CORES", "0"))
                frames.guard = guard
                say("Frames saved by their own process (cores %s)." % os.environ.get("MIRLT_FRAMES_CORES", "0"))
            else:
                frames = DL.Frames(outdir, streams, frames_dir=fdir, guard=guard)
        except Exception as e:     # noqa: BLE001  (the run goes on without frames)
            say("  (frames not saved: %s)" % e)
    if guard is None:
        guard = DG.Guard(card=outdir)
    return names, L.ips, br, frames, guard, rect


# ---------------------------------------------------------------------------------------------- status
def latest_dir(dry=False):
    ds = sorted(glob.glob(os.path.join(REPO, "logs", "*-freeroam" + ("-dryrun" if dry else ""))))
    return ds[-1] if ds else None


def status(folder):
    if not folder or not os.path.isdir(folder):
        say("No free-roam folder found.")
        return 1
    p = os.path.join(folder, "state.json")
    if not os.path.exists(p):
        say("%s: starting (no state yet)." % folder)
        return 0
    try:
        with open(p) as f:
            st = json.load(f)
    except (OSError, ValueError) as e:
        say("%s: its state.json could not be read (%s): it may be being written; try again." % (folder, e))
        return 0
    robots = st.get("robots") if isinstance(st.get("robots"), dict) else {}
    if "t0" not in st and not any(isinstance(r, dict) and "mode" in r for r in robots.values()):
        # (e12, 10 Nov: KeyError 'mode') the start-up's ladder (L0 + L1) keeps ITS state.json in the same folder until
        # the free roam writes its own: the run is still starting (or stopped during the start)
        say("Free roam %s: starting (the start-up checks: finding the robots, their headings, the camera). Robots so "
            "far: %s" % (os.path.basename(folder), ", ".join(sorted(robots)) or "none yet"))
        return 0
    mins = (st["now"] - st["t0"]) / 60.0 if st.get("t0") and st.get("now") else 0.0
    say("Free roam %s: %.0f min%s" % (os.path.basename(folder), mins, "; ENDED: %s" % st["ended"] if st.get("ended")
                                       else ""))
    for n, r in robots.items():
        r = r if isinstance(r, dict) else {}
        say("  %-7s %-8s battery %s%%  moves %s  %s%s" % (n, r.get("mode", "?"), r.get("battery", "?"),
                                                       r.get("moves", "?"),
                                                       "firmware %s" % r["fw"] if r.get("fw") else "",
                                                       ("  out: %s" % r["out"]) if r.get("out") else ""))
    for w in st.get("edge_parked") or []:
        say("  " + str(w))                 # (e12) a robot parked at an edge: someone must move it
    for w in st.get("needs_hand") or []:
        say("  !! " + str(w))              # (e13) waiting for a hand now: it rejoins once moved in
    if st.get("heartbeats"):
        say("  heartbeats from the %s" % st["heartbeats"])   # (e26 audit) Nick's step: the link process is running
    for w in st.get("old_fw") or []:
        say("  !! OLD FIRMWARE: " + str(w))   # (e26 audit) a missed flash
    for w in st.get("kept_out") or []:
        say("  !! KEPT OUT: " + str(w))       # (e26d) a robot the start kept out (and what to do about it)
    if st.get("e26_planning_fallback"):
        say("  !! e26's planning runs e25b's way in this run because of old firmware (MIRLT_OLD_FW)")
    cn = st.get("counts", {})
    say("  reflex events %s; fallbacks %s; full stops (trophy breaks) %s" % (
        cn.get("reflex"), cn.get("fallback"), cn.get("breaks")))
    return 0


# ---------------------------------------------------------------------------------------------- main
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=["run", "status", "report"])
    ap.add_argument("folder", nargs="?", default="")
    ap.add_argument("--hours", type=float, default=4.0, help="time cap (Nick: 4 h)")
    ap.add_argument("--battery-floor", type=int, default=None, help="(e14 default: MIRLT_MIN_BATTERY, else Mission "
                    "Control's Advanced 'Battery floor', else the site file's battery_floor, else free roam's %d %%)"
                    % FC.BATTERY_FLOOR)
    ap.add_argument("--lost-mode", choices=("reckon", "hold"), default="reckon",
                    help="reckon (default): dead reckoning with a growing bubble; hold: the old cautious halt")
    ap.add_argument("--no-sleep", action="store_true", default=True, help="(default since 11-05h) a parked robot is "
                    "stopped and stays awake (a wake restarts it and wipes values not saved on it)")
    ap.add_argument("--sleep-parked", dest="no_sleep", action="store_false", help="(the old way, kept) a parked "
                    "robot is put to sleep")
    ap.add_argument("--attended", action="store_true", help="(11-05h) a person is in the room with the robots: "
                    "required on a site with attended_only (school, Jay-Sun 5 Nov)")
    ap.add_argument("--safe-edge", type=int, default=None, choices=[0, 1, 2, 3], help="(11-05h) the edge guard: 3 both "
                    "cues (home, default), 2 the bottom zone's drop only (school: the seam tape trips the line sensors)")
    ap.add_argument("--motion", choices=("curves", "stopturn"), default="curves",
                    help="(5 Nov) curves (default: continuous curving pieces on firmware 2026-11-05c+, older robots "
                         "stop-turn-drive) or stopturn (everyone as before)")
    # (e08 Phase A) the new rules, each with the old one behind its switch
    ap.add_argument("--edge-rule", choices=("derived", "fixed"), default=None,
                    help="(e08, A2) derived (default: half diagonal + uncertainty + stop distance + camera edge bias, on "
                         "the whole path) or fixed (the 16 cm end / 9.2 cm path rule before e08)")
    ap.add_argument("--pose-rule", choices=("widen", "wait2s"), default=None,
                    help="(e08, A1) widen (default: own pose vs camera widens the uncertainty at once) or wait2s (before)")
    ap.add_argument("--keepout-rule", choices=("fade", "permanent"), default=None,
                    help="(e08, A6) fade (default: sensor-only keep-outs fade after 15 s) or permanent (before)")
    ap.add_argument("--silent-out", action="store_true",
                    help="(e08, A7: the old way) a robot silent 120 s is out for the rest of the run (default: held, "
                         "checked, rejoins)")
    ap.add_argument("--heading-out", action="store_true",
                    help="(e08, A7: the old way) a robot whose heading crawl fails stays out (default: joins held)")
    ap.add_argument("--pose-source", choices=("ekf", "blend"), default=None,
                    help="(e09, B2) the robots' poses from one filter per robot (ekf) or the one-step blend as before "
                         "with the filter beside it, logged (blend, the default after e09); MIRLT_POSE_SOURCE sets it too")
    ap.add_argument("--gyro-heading", action="store_true",
                    help="(e09, B3, OFF by default) the heading from the raw gyro rate, its bias taken at every "
                         "standstill; MIRLT_GYRO_HEADING=1 sets it too")
    ap.add_argument("--old-tracking", action="store_true",
                    help="(e09, B1) the tracking before e09: the bridge's names by prediction, no close-pass guard, no "
                         "camera watch, no parked watch")
    ap.add_argument("--no-brick-watch", action="store_true",
                    help="(e09) the camera's \"what changed\" watch off (on by default since e09)")
    ap.add_argument("--no-discovery", action="store_true",
                    help="(e10, the switch) no proof drive at the start: the camera and the typed board as configured")
    ap.add_argument("--typed-board", action="store_true",
                    help="(e10, the switch) plan on the typed board's rectangle, not the proven workspace")
    ap.add_argument("--probe-ahead", action="store_true",
                    help="(e10, a setting, off by default) robots may drive slowly into ground nobody has proven yet, "
                         "their own edge sensors guarding them, and prove it")
    ap.add_argument("--tracking", choices=("lights", "tags"), default="lights",
                    help="(e10, C3) the site's camera sources: lights (home) or roof tags (school, with motion and "
                         "lock-on); the same controller either way")
    ap.add_argument("--no-shuffle", action="store_true", help="(e10, the switch) no corner shuffle: a robot in a corner "
                    "trap stands, as before")
    ap.add_argument("--picture-every-s", type=float, default=None,
                    help="(e10) at most one 'unsure near an edge' picture per robot per this many s (default 60)")
    ap.add_argument("--careful", action="store_true", help="(e10, preferences: very careful) only ground the camera "
                    "sees this run: no felt ground from earlier runs, no probing")
    ap.add_argument("--site", default="home", help="(e10) the site's name: the workspace is saved per site")
    ap.add_argument("--external-bridge", action="store_true",
                    help="(e10, C3) robots (--robot IP, --robots names) and a camera bridge already set up by another "
                         "runner (mission_run at a roof-tag site): no ladder start, the bridge's fixes on --fix-port")
    ap.add_argument("--board", default="", help="(e10) x0,y0,x1,y1 cm: the board's outline (--external-bridge)")
    ap.add_argument("--readable-map", default="", help="(e13) the run's readability map (observe.ReadMap JSON): plan "
                    "only where the camera reads roof tags (MIRLT_ROAM_READABLE=0: the whole proven table)")
    ap.add_argument("--alias", action="append", default=[], metavar="ANSWERS_AS=RUN_NAME",
                    help="(e11, 9 Nov) a robot that answers with its WiFi name (e.g. AL-1DC0) is called RUN_NAME (its "
                         "slot, e.g. Alpha) in this run: the site keeps the robots' names (tags.rename_to_slot false)")
    ap.add_argument("--practice-real", action="store_true",
                    help="(e11) --sim-cmd: the simulated robots on the REAL path (not marked dry: the same code as at "
                         "school; they still are simulated)")
    ap.add_argument("--sim-cmd", default="", help="(e10, practice) --external-bridge: start these simulated robots "
                    "(a JSON list: the fleet_sim command run_plan would use)")
    ap.add_argument("--conf-dir", default=os.path.expanduser("~/.config/mirlt"),
                    help="(e10) where the per-site workspace and the per-robot calibration are kept on the Pi")
    ap.add_argument("--no-tilt-recovery", action="store_true",
                    help="(e08, A3: the old way) a tilted robot with no room to back away stands")
    ap.add_argument("--stop-lead", action="append", default=[], metavar="NAME=SPEED:CM,...",
                    help="(e08, A5) a robot's stop lead (default: the Pi's stop_leads.json)")
    ap.add_argument("--no-arc-save", action="store_true", help="(5 Nov) do not save the curves' calibration found "
                    "in the run on a robot when it parks")
    ap.add_argument("--seed", type=int, default=None, help="the menu's seed (default: from the clock; recorded)")
    ap.add_argument("--robots", default="Left,Center,Right")
    ap.add_argument("--dir")
    ap.add_argument("--dry", action="store_true", help="tools/sim/fleet_sim.py instead of the robots and camera")
    ap.add_argument("--dry-chain", action="store_true",
                    help="the real start (ladder L0 + L1, heading crawls, the camera bridge on simulated pictures) "
                         "against the ladder's simulated board: the whole chain, slower")
    ap.add_argument("--sim-minutes", type=float, default=200.0,
                    help="--dry: minutes of driving from 100 %% to 10 %% (time-compressed battery)")
    ap.add_argument("--reflex-drill", type=float, default=0.0, metavar="SHARE",
                    help="--dry only: this share of moves ignores the others' reservations, so the reflex has to act "
                         "(refused on the robots)")
    ap.add_argument("--sim-fw", action="append", default=[], metavar="NAME=VERSION")
    ap.add_argument("--sim-silent", action="append", default=[], metavar="NAME@T:DUR")
    ap.add_argument("--sim-asleep", action="append", default=[], metavar="NAME:MIN[:FRAC]",
                    help="(e22) --dry: that robot starts in deep sleep, checking in every MIN minutes, its next check-in "
                         "FRAC of the way through (the start must wake it)")
    ap.add_argument("--sim-start", action="append", default=[], metavar="NAME=X,Y,HEADING",
                    help="(e12) --dry: that robot starts there (e.g. 3,60,180: at the x = 0 edge, facing out)")
    ap.add_argument("--sim-wifi-drop", action="append", default=[], metavar="NAME@T:DUR")
    ap.add_argument("--discovery-strict", action="store_true",
                    help="(e10's way, kept off) a camera discovery cannot prove is switched off and only felt ground "
                         "is used; default (e11): the typed board, said loudly")
    ap.add_argument("--sim-fix-hz", type=float, default=12.0, metavar="HZ",
                    help="(e11) the simulated camera's fixes a second per robot (the 9 Nov home Pi gave about 4-5)")
    ap.add_argument("--sim-cam-delay", type=float, default=0.0, metavar="S",
                    help="--dry: hold every camera fix back this many s more (the real Pi: ~0.45 s in all)")
    ap.add_argument("--sim-cam-clock", type=float, default=0.0, metavar="S",
                    help="--dry: stamp the camera's fixes on a clock this many s ahead of the controller's")
    ap.add_argument("--fix-port", type=int, default=5010)
    ap.add_argument("--no-frames", action="store_true")
    # the ladder's connection (the real start; as doe_loop.py)
    ap.add_argument("--robot", action="append", default=[])
    ap.add_argument("--stream", default="127.0.0.1:8000")
    ap.add_argument("--calib", default=os.path.join(REPO, "tools", "experiment", "data", "overhead_floorcal_roam1.json"))
    ap.add_argument("--side-stream", default="127.0.0.1:8001")
    ap.add_argument("--side-calib", default="")
    ap.add_argument("--no-lights", action="store_true")
    ap.add_argument("--no-facing", action="store_true")
    ap.add_argument("--ignore", default="")
    # (the ladder's --attended, same meaning: a person is there; declared once above since 11-05h)
    ap.add_argument("--full", action="store_true")
    ap.add_argument("--day-state", default="")
    ap.add_argument("--turn-err", action="append", default=[])
    ap.add_argument("--sim-washout", action="store_true")
    ap.add_argument("--sim-side-bias", default="")
    ap.add_argument("--sim-no-side", action="store_true")
    ap.add_argument("--sim-calibrated", action="store_true")
    ap.add_argument("--sim-place", action="append", default=[])
    ap.add_argument("--sim-from", default="")
    a = ap.parse_args(argv)
    if a.what == "status":
        # (e26c, 5 Dec Pi dry run) without --dry the NEWEST run of either kind: a dry run just started is not hidden
        # behind the last real run any more
        newest = latest_dir(True) if a.dry else max([d for d in (latest_dir(False), latest_dir(True)) if d] or [None],
                                                    key=lambda d: os.path.basename(d or "")[:15])
        return status(a.folder or a.dir or newest)
    if a.what == "report":
        import freeroam_report as FR
        say(FR.make(a.folder or a.dir or latest_dir(a.dry)))
        return 0
    if a.seed is None:
        a.seed = int(time.time()) % 100000
    if a.reflex_drill and not (a.dry or a.dry_chain):
        say("--reflex-drill is for the simulator only: refused (nothing started).")
        return 2
    names = [n.strip() for n in a.robots.split(",") if n.strip()]
    outdir = a.dir or os.path.join(REPO, "logs", dt.datetime.now().strftime("%Y%m%d-%H%M%S") + "-freeroam" +
                                   ("-dryrun" if a.dry else ""))
    os.makedirs(outdir, exist_ok=True)
    real_conf = os.path.abspath(os.path.expanduser("~/.config/mirlt"))
    cd_ = os.path.abspath(os.path.expanduser(a.conf_dir))
    if (a.dry or a.dry_chain or (getattr(a, "sim_cmd", "") and not getattr(a, "practice_real", False))) and \
            (cd_ == real_conf or (DRY_ISOLATE_SITES and cd_.startswith(real_conf + os.sep))):
        # (e19, audit H2) a simulator run never writes the real robots' calibration pool or the site's workspace: it
        # has its own settings folder. (e35) a site's own folder too (table8: ~/.config/mirlt/sites/table8): the dry
        # run gets the same sub-folder under the dry folder
        a.conf_dir = dry_conf_dir() if cd_ == real_conf else os.path.join(dry_conf_dir(), os.path.relpath(cd_, real_conf))
        os.makedirs(a.conf_dir, exist_ok=True)
        try:
            import alvik_console as AC_         # the emergency stop's list of addresses: the dry run's own copy
            AC_.HEARD_FILE = os.path.join(a.conf_dir, "heard_robots.json")
        except Exception:  # noqa: BLE001
            pass
        say("DRY RUN: its own settings folder %s (the real robots' calibration and the site's workspace are never "
            "written by a simulator run)" % a.conf_dir)
    elif not (a.dry or a.dry_chain or getattr(a, "sim_cmd", "")):
        import dry_check as DC          # (e19, audit H2) dry-run data in the real settings: found and repaired, said
        DC.at_real_start(a.conf_dir, say=say)

    def hup(*_):
        raise KeyboardInterrupt()
    import portable as PT_
    PT_.on_hangup(hup)                       # (e34) SIGHUP where it exists (not on Windows)
    signal.signal(signal.SIGTERM, hup)
    sim = br = frames = guard = None
    runner = None
    why = "stopped before the roam"
    code = 0
    cpu = None
    if not a.dry and not a.attended and not getattr(a, "sim_cmd", ""):     # (e10) --sim-cmd: simulated robots
        try:
            import sites as SI
            st_ = SI.load(None)
        except (Exception, SystemExit):  # noqa: BLE001
            st_ = {}
        if st_.get("attended_only"):
            say("NOT STARTED: site %s is attended only (Jay-Sun 5 Nov: the robots drive only while he is in the room; "
                "no unattended or overnight driving). With him there, start again with --attended. Nothing moved."
                % st_.get("name"))
            return 2
    if a.battery_floor is None:
        try:
            import engine_checks as EC_
            a.battery_floor, bw_ = EC_.battery_floor_used("freeroam")
        except Exception as e:  # noqa: BLE001
            a.battery_floor, bw_ = FC.BATTERY_FLOOR, "%d %% (free roam's; %s)" % (FC.BATTERY_FLOOR, e)
    else:
        bw_ = "%d %% (--battery-floor)" % a.battery_floor
    say("BATTERY FLOOR: %s" % bw_)
    say("Free roam: %s (seed %d, battery floor %d %%, lost: %s)" % (outdir, a.seed, a.battery_floor, a.lost_mode))
    import safety_rules as SR
    run_info = dict(version=VERSION, core=FC.VERSION, motion=a.motion, seed=a.seed, hours=a.hours, battery_floor=a.battery_floor,
                    rules=dict(safety_rules=SR.VERSION, edge=a.edge_rule or SR.EDGE_RULE, pose=a.pose_rule or SR.POSE_RULE,
                               keepouts=a.keepout_rule or SR.KEEPOUT_RULE, silent_out=a.silent_out,
                               tilt_recovery=not a.no_tilt_recovery, tilt=SR.tilt_limits(), attended=a.attended,
                               queue_watch=FC.QUEUE_WATCH, mark_unc=FC.MARK_UNC, start_edge=FC.START_EDGE,
                               start_edge_mode=FC.START_EDGE_MODE),
                    tracking=dict(layer=__import__("tracking_layer").VERSION, filter=__import__("fused_pose").VERSION,
                                  pose_source=a.pose_source or __import__("fused_pose").POSE_SOURCE,
                                  gyro_heading=bool(a.gyro_heading), old_tracking=bool(a.old_tracking),
                                  brick_watch=not a.no_brick_watch),
                    safety_group=__import__("safety_group").snapshot(),
                    lost_mode=a.lost_mode, dry=a.dry, reflex_drill=a.reflex_drill, started=dt.datetime.now().isoformat(timespec="seconds"),
                    argv=sys.argv[1:])
    try:
        if a.dry_chain:
            loopback_up()
            a.dry = True
            names, ips, br, frames, guard, rect = real_start(a, outdir)
            pose_to = ("127.0.0.1", 5011)
        elif a.dry:
            loopback_up()              # run inside `unshare -rn` (its own network namespace): the loopback starts down
            sim, ips, gaps = dry_board(a, outdir, names)
            run_info["sim_gaps"] = gaps
            rect = getattr(a, "_dry_rect", None) or HOME_BOARD      # (e35) the site's board
            pose_to = None
        elif getattr(a, "external_bridge", False):
            # (e10, C3: one controller at every site) the robots and a camera bridge already set up by another runner
            # (mission_run at a roof-tag site: robots found by their wiggle, the feel-out, the tag bridge with its
            # lock-on sending to --fix-port and reading poses on 5011): this free-roam controller drives them
            ips = list(a.robot)
            br, frames, guard = None, None, None
            if a.sim_cmd:
                # (practice) the simulated robots, as run_plan would start them (mission_run's dry school free roam)
                loopback_up()
                br = subprocess.Popen(json.loads(a.sim_cmd), cwd=REPO, stdout=open(os.path.join(outdir, "sim_stdout.txt"),
                                                                                  "w"), stderr=subprocess.STDOUT)
                time.sleep(1.5)
                if getattr(a, "practice_real", False):
                    run_info["practice_real"] = True      # (e11) the real path, simulated robots: not marked dry
                else:
                    a.dry = True
            rect = tuple(float(v) for v in a.board.split(",")) if a.board else HOME_BOARD
            pose_to = ("127.0.0.1", 5011)
        else:
            names, ips, br, frames, guard, rect = real_start(a, outdir)
            pose_to = ("127.0.0.1", 5011)
        run_info.update(robots=names, rect=rect)
        json.dump(run_info, open(os.path.join(outdir, "run.json"), "w"), indent=1)
        if not a.dry:
            # (11-05h, CLAUDE.md heat tracker) cpu.csv, as the missions have
            import calib_run as CRN
            cpu = CRN.start_cpu_log(outdir, {"freeroam": os.getpid()}, {"bridge": "cam_bridge.py",
                                                                        "recorder": "camrec.py"})
        runner = Runner(a, outdir, names, ips, rect, fix_port=a.fix_port, pose_to=pose_to, frames=frames, guard=guard)
        runner.start()
        why = runner.roam(a.hours)
    except KeyboardInterrupt:
        why = "stopped by hand (Ctrl+C, freeroam-stop, or the tmux session closed)"
        say("\n%s: every robot is sent stop." % why)
        code = 130
    except SystemExit as e:
        why = "STOPPED: %s" % e
        say(why)
        code = 1
    finally:
        # (e19, audit H1) a second Ctrl+C / SIGTERM while ending no longer cuts the saving short
        ending_signals()
        # (e19, audit H1) stop FIRST, before anything is saved: each later step in its own try, so a full card (OSError
        # 28) or any other failure in one step cannot keep `stop` from going out or the others from running
        if runner is not None:
            try:
                runner.stop_all(why)
            except Exception as e:  # noqa: BLE001
                say("(stop could not be sent: %s)" % e)
        if cpu is not None:
            try:
                cpu.stop()
            except Exception:  # noqa: BLE001
                pass
        if runner is not None:
            if getattr(runner, "t0", None) is not None:
                try:
                    runner.end_save(why)       # (e18, 6) Stop / Ctrl+C / SIGTERM / an error: saved here too
                except Exception as e:  # noqa: BLE001
                    say("(corrections not saved at the end: %s)" % e)
            for step, words in ((lambda: runner.write_state(why), "the state"),
                                (runner.save_workspace, "the workspace"),   # (e10, C2) the proven workspace, per site
                                (runner.close, "closing the links")):
                try:
                    step()
                except Exception as e:  # noqa: BLE001
                    say("(%s: not done at the end: %s)" % (words, e))
        if br is not None:
            try:
                br.send_signal(signal.SIGINT)
                br.wait(timeout=8)
            except Exception:
                br.kill()
        if frames is not None:
            say("Frames: %s" % frames.words())
            frames.close()
        if getattr(a, "_ladder", None) is not None:
            # (e12, 9 Nov home 12:52: "FATAL: exception not rethrown" right after "L0 found no robot") the start-up
            # ladder's camera threads (its Eye, lights keeper: OpenCV in threads) were left running at exit: stopped
            try:
                a._ladder.drop_eye()
            except Exception:  # noqa: BLE001
                pass
            if a.dry:
                try:
                    a._ladder.stop_dry()
                except Exception:
                    pass
        if sim is not None:
            try:
                os.killpg(sim.pid, signal.SIGTERM)
                sim.wait(timeout=20)
            except Exception:
                pass
        ep = list(getattr(getattr(runner, "ctrl", None), "edge_parked", None) or [])
        if ep:
            # (e12, Nick 10 Nov) a robot left at an edge: said loudly at the very end, where the person looks
            say("\n" + "!" * 100)
            for q in ep:
                say("!! " + q["words"])
            say("!" * 100)
            run_info["edge_parked"] = ep
        nh = list(getattr(getattr(runner, "ctrl", None), "needs_hand", lambda: [])() or [])
        if nh:
            # (e13) still waiting for a hand when the run ended (its cap, or the others' batteries)
            say("\n" + "!" * 100)
            for q in nh:
                say("!! STILL WAITING FOR A HAND AT THE END: " + q["words"])
            say("!" * 100)
            run_info["needs_hand"] = nh
        run_info.update(ended=why, finished=dt.datetime.now().isoformat(timespec="seconds"))
        try:
            with open(os.path.join(outdir, "run.json"), "w") as f_:
                json.dump(run_info, f_, indent=1)
        except OSError as e:
            say("(run.json not written at the end: %s)" % e)
        try:
            import freeroam_report as FR
            say("Report: %s" % FR.make(outdir))
        except Exception as e:     # noqa: BLE001
            say("(report not made: %s)" % e)
        say("Free roam folder: %s" % outdir)
    return code


if __name__ == "__main__":
    try:                                   # (e24, audit B1) Ctrl+C reaches this program even when its parent ignores it
        import sigint_default as _SD
        _SD.restore()
    except ImportError:
        pass
    import idle_after_run as IA     # (e13) robots asleep 10 min after the run ends if no new run starts
    with (IA.track("freeroam") if sys.argv[1:2] == ["run"] else IA.contextlib.nullcontext()):
        _code = main()
    import orderly_exit as OX      # (e12) no thread torn down inside OpenCV at exit (the 9 Nov abort)
    OX.finish(_code)
