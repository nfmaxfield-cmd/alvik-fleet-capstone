#!/usr/bin/env python3
"""The remote ladder (MIRLT, 2026-10-27): Phase 0 run from the laptop over SSH, with nobody at the board.

Nick leaves the robots switched on, spread out on the plywood (no boards, every side an open edge), at least 12 cm
from the edges and 21 cm apart (calibration room, 2026-10-29; 30 cm and 40 cm give the later steps room to drive), where and facing whichever way they happen to be. Nobody can move them. His
instruction: "start cautious and grow increasingly more bold. I'll be available at my laptop to review as needed."

The steps, each run only after the one before it passed, each ending with PASS or FAIL and what to look at:

  L0  status    firmware and battery of every robot; the edge guard switched on; the camera's pictures arrive; each
                robot found by its lights (nothing moves). None is kept out for being near an edge (L1 handles it).
  L1  calibrate each robot alone (the planner needs a calibration since power-on), after the camera checked it has
                room to spin (12 cm to every edge, 21 cm to every other robot: calib_room.py); its roll is capped per
                direction towards open space. A robot calibrated today on this power-on (same boot ID) keeps it.
                A robot without that room is driven to open space first (compass wiggle, crawl, slow drive).
  L2  turns     the turn check (replaces the ruler): the camera measures four `turn 90`s. Headings come from short
                out-and-back crawls the camera watches (one still picture cannot tell a square robot's heading).
                A robot whose turns are off is kept out of every later step (it stays parked: the others go round it).
  L3  straight  each robot that passed L2: the planner drives it 25 cm straight out and back, slowly, with camera
                fixes (the first time run_plan drives it); the line check gate.
  L4  square    test one (b1): one robot is planned from where it stands to the square's start spot (the others
                parked), driven there with camera fixes, then drives the square twice: first slowly, then normally.
  L5  cross     test cross (b2): two robots driven to their starts, then cross four times: first slowly with wide
                spacing, then at normal speed and spacing.
  L6  brick     (attended only: someone at the board) test cross with the brick watch on.

    python3 tools/fleet/ladder.py run [--from L2] [--pause]       the ladder from the first step not yet passed
    python3 tools/fleet/ladder.py step L2 [--robots Left]         one step (its predecessor must have passed)
    python3 tools/fleet/ladder.py turncheck Left                  the camera-measured turn check alone (bench a2)
    python3 tools/fleet/ladder.py status                          what has passed so far, where the robots are
    python3 tools/fleet/ladder.py calibrate [--full]              calibrate every robot found (kept when calibrated
                                                                  today on this power-on; --full: always)
    python3 tools/fleet/ladder.py stop                            (dry runs) stop the simulated board

run-fleet-pi.sh calls it (`./run-fleet-pi.sh ladder`, `./run-fleet-pi.sh L2`, ...). Ctrl+C (or a dropped SSH link)
stops every robot. Everything is kept in logs/<date>-ladder/ (state.json: what passed, where each robot is; one
folder per step). --dry runs it all against the simulator (tools/sim/fleet_sim.py --persist --serve-live: the
simulated overhead camera, robots at random spots and headings; --turn-err for a robot whose turns are off).
"""
VERSION = "ladder-2026-12-15e35"   # e35: messages in the laptop's own wording when fleet.py started it (portable.laptop_words). Before: "ladder-2026-12-14e34"   # e34: a run told which robots to use (--robots / robots=...) waits for, wakes and runs only those; a robot heard but not named is stopped and kept clear of, never driven (named, MIRLT_NAMED_ROBOTS); a robot whose body is low contrast but whose lights are seen is run on its lights with a warning instead of kept out, and the L0 lighting check says what to change before anything moves (MIRLT_LIGHT_DEGRADE). Before: "ladder-2026-12-11e32"   # e32 (11 Dec 08:31: the health check's turns were refused before calibration): the health check moves each robot by `run dance` (timed wheel moves, accepted before any compass check) and judges its signed RAW wheel speeds: each wheel both ways, no stall, no failed-wheel ratio (health_dance, judge_dance, MIRLT_HEALTH_WHEELS). Before: "ladder-2026-12-11e31b"   # e31b (the 10-11 Dec battery-out run; brief item 6): L0 looks again for a robot its lights did not find and then starts with the robots found (MIRLT_L0_RETRY); a pre-run health check (health_check: each wheel turns both ways on the spot, read from its RAW wheel speeds; battery; cameras; health.csv, pushed; MIRLT_HEALTH_CHECK). Before: "ladder-2026-12-10e29b"   # e29b (home 10 Dec 13:53: "Robots heard: none", the start stopped while the robots slept from the idle sleeper): L0 wakes robots not heard through one check-in (wake_missing, MIRLT_WAKE_AT_START). Before: "ladder-2026-12-05e26d"   # e26d (home 5 Dec: Center's calibration stopped "tilted 88.7 deg" while it stood level, L1 said PASS): a calibration stopped by a tilt the robot's own accelerometer contradicts is a bad stored level (bad_level): firmware 2026-12-05e26d is told `level` and calibrated once more, older firmware is kept out with the exact fix said (MIRLT_BAD_LEVEL); a step that keeps a robot out says so in its verdict (kept_out_words, MIRLT_KEPT_OUT_LOUD); the Bench keeps each robot's latest RAW row. Before: "ladder-2026-11-10e13"   # e13: run from the command line, its robots are put to sleep 10 min after it ends with no new run (idle_after_run). No version string before
import argparse
import csv
import datetime as dt
import json
import math
import os
import random
import signal
import subprocess
import sys
import threading
import time
from collections import deque

import safety_group as _SG   # noqa: E402  (same folder)
KEPT_OUT_LOUD = _SG.flag("MIRLT_KEPT_OUT_LOUD")         # (e26d) a step that keeps a robot out says so in its verdict
BAD_LEVEL_MODE = _SG.value("MIRLT_BAD_LEVEL")            # (e26d) relevel | off

HERE = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.dirname(HERE)
REPO = os.path.dirname(TOOLS)
for p in (HERE, TOOLS, os.path.join(TOOLS, "experiment"), os.path.join(TOOLS, "live"),
          os.path.join(TOOLS, "recognition")):
    if p not in sys.path:
        sys.path.append(p)

import numpy as np   # noqa: E402
import diskguard as DG   # noqa: E402   (free space: a step is not started with the card under its floor)
import calib_room as CR  # noqa: E402   (calibration room, roll caps, keep-or-calibrate: 2026-10-29)

PY = sys.executable

# ---------------------------------------------------------------------------------------------- chosen numbers
EDGE_REFUSE_CM = CR.SR.edge_room_cm("ladder")   # (e08, A2) the one derived rule: 6.72 + 1.7 + 2.4 + 5 + the
                        # 2.7 cm blind error of a 10 cm crawl = 18.5 cm (MIRLT_EDGE_RULE=fixed: 25, as below). Before:
                        # 25.0 Nick (2026-10-27): the turn check refuses a robot the camera puts within 25 cm of an edge;
                        # used for every step: a robot nearer than this is never moved today. No DOE: a safety rule
CALIB_EDGE_CM = CR.ROOM_EDGE_CM   # 12 cm (was 30): calibration room is spin room only (2026-10-29, Nick: "calibrate
CALIB_GAP_CM = CR.ROOM_ROBOT_CM   # with less space"); 21 cm (was 35) to another robot's middle. The roll is capped
                                  # per direction towards open space instead (calib_room.py says how the numbers
                                  # follow from the body; its DOE notes)
CRAWL_CM = 10.0         # chosen: a heading crawl's length, forward then back to where it was (e02_back_max_cm is
                        # 10 cm: backing is blind to the edge guard). DOE note: 6 / 10 cm (camera heading spread on a
                        # still-standing robot's repeated crawls against the time it takes); docs/doe-backlog.md
CRAWL_CMS = 5.0         # chosen: crawl speed (e02_cms; half the route speed): more pictures per cm. No DOE: the
                        # line fit uses every picture, the speed barely matters to it
TURN_TOL_DEG = 6.0      # chosen: each of the four camera-measured quarter turns within 6 deg of 90 (the ruler's
                        # "about 5 deg" gate plus the camera's heading spread, ~1 deg in the dry runs). DOE note: on
                        # the board, 4 / 6 / 8 deg against repeated checks of a healthy robot (false FAILs) and the
                        # turn error that later breaks the line check (L3/L4 p95); docs/doe-backlog.md
TOTAL_TOL_DEG = 8.0     # chosen: after the four turns it faces within 8 deg of where it started. DOE: as above
SLOW_CMS = 5.0          # chosen: the cautious runs' speed (L3, L4 slow, L5 slow, drives to a start spot): half the
                        # planner's 10 cm/s. DOE note: 5 / 7.5 / 10 cm/s against the line check's p95 and the camera
                        # guard's stops (the 10 cm/s runs are the ladder's last rung anyway); docs/doe-backlog.md
NORMAL_CMS = 10.0       # the planner's own cruise_cms (planner.py DEFAULT_SETTINGS)
OUTBACK_CM = 25.0       # chosen: L3's straight out-and-back (one 15 cm step and one 10 cm step each way, as the
                        # planner chunks it). No DOE: long enough for a travel heading from the camera (5 cm)
WIDE_SEP_CM = 10.0      # chosen: L5 slow: the planner keeps the two bodies at least this far apart, twice its default
                        # separation_cm of 5 (20 was tried: the smaller crosses' start spots are only ~15 cm apart, so
                        # no plan exists). DOE note: 5 / 10 / 15 cm (who-is-who unsure moments against the closest
                        # the camera saw them); docs/doe-backlog.md
LINE_CLEAR_CM = 20.0    # chosen: a test's planned lines and spots keep a parked robot's centre this far away
                        # (bodies about 10 cm apart). No DOE: a safety room, any size that fits works
LAYOUT_MARGINS = (30.0, 25.0)   # test spots and lines this far in from every edge (30 as the Phase 0 maps; 25 if
                                # nothing fits at 30). No DOE: the camera spot rides onto the nose within ~15 cm
SQUARE_SIDES = (62.0, 52.0, 42.0, 32.0)      # test one's square: 62 cm as the Phase 0 map, smaller if the parked
CROSS_SIZES = ((62.0, 52.0), (52.0, 44.0), (42.0, 36.0))   # robots leave no room. Cross: along x across
LEAD_IN_CM = 15.0       # chosen: a test starts this far along its first line from the corner, and the drive there
                        # visits the corner first, so its last leg is straight along the start heading and it barely
                        # turns at the end (dry run 2026-10-27: a final turn of 163 deg on the spot swung the robot's
                        # centre 4 cm round its axle and the start check refused it). One planner step (chunk_cm).
                        # No DOE: any length from ~10 cm (a camera heading) to the side's length works
START_TOL_CM = 4.0      # the start-spot check after a drive (the launcher's --place-tol-cm for a taped spot)
START_TOL_DEG = 10.0    # was 6 (chosen from dry runs, ~1 deg spread). Real L4 2026-10-27 14:3x: Left 1.8 cm off but
# 8.3 deg, its heading read from a camera line through only 8 cm of straight driving (26 pictures): at about 1 cm of
# camera wobble that is worth ~7 deg alone, so 6 deg refused a good start. The test's own camera fixes correct the
# heading within the first leg. DOE note: yes, 6 / 8 / 10 deg against how often good starts are refused and the line
# check's p95 on the first leg. Previous comment: chosen: run_plan's 5 deg plus the heading's spread from one 15 cm leg (dry runs: ~1 deg).
                        # The test's first straight drive corrects the rest (a 10 deg start passed). No DOE: a check
MIN_TRAVEL_CM = 3.0     # chosen: the camera must see a straight leg's spots travel at least this far before its line
                        # gives a heading (the direction comes from the camera's own travel; standing still the
                        # spots wobble 0.5-1.5 cm). No DOE: a floor well above the wobble, well under any leg
LEG_QUIET_S = 6.0       # chosen: a crawl leg or quarter turn takes 2-3 s (10 cm at 5 cm/s, or 90 deg, plus the edge
                        # guard's 0.35 s): no end heard 6 s after it was sent, the robot is asked whether it is still
                        # going. DOE note: from leg.csv, each leg's time from sent to `done` over a session (the
                        # longest real one plus a margin); a smaller value only costs one `status` question
CRAWL_MIN_EDGE_CM = 10.0  # chosen: a crawl's tip (its middle) at least this far from an edge or 12 cm + this from
                          # another robot's middle: the body's back 5 cm in. No DOE: a safety room
ROBOT_BORDER_IN_CM = 19.5   # where the robot's OWN virtual border stops its middle: run_plan sends it from the drive's
                            # map floor, and the DOE loop's floor is the board less 13.5 cm (doe_loop.FLOOR_INSET_CM),
                            # plus run_plan.BORDER_CM 6. The border stays on the robot after the drive, so every later
                            # crawl meets it there (29 Oct 21:36 Center, 22:15 Left: "failed (virtual border)", both
                            # parked). Not chosen: follows from those two numbers (a ladder map's floor is the whole
                            # board, its border 6 cm in: this is the stricter of the two)
CRAWL_BORDER_MARGIN_CM = 2.0  # chosen: a crawl's tip keeps this much more than ROBOT_BORDER_IN_CM from every edge (the
                              # camera's spot error once the side camera's offset is taken out: the night's replay,
                              # side camera alone, median 1.5 cm; plus half a cm).
                              # DOE note: yes, 2 / 3 / 5 cm against crawls refused for no room and crawls stopped by
                              # the border, from leg.csv + border.csv over a night session; docs/doe-backlog.md
CRAWL_BORDER_EDGE_CM = 0.5   # chosen: crawl_sign's last resort keeps the tip half a cm outside the border line
                             # itself (when neither way has the margin below). No DOE: the margin is the number to
                             # tune; this only picks between two ways that both lack it
CRAWL_ALONG_CM = 3.0    # a crawl that ends no more than this nearer the nearest edge is "along or away from" it: the
                        # firmware's border lets a leg go unless it closes on the border by half the distance driven
                        # (border.h MOSTLY 0.5: 5 cm of 10); 3 cm keeps 40 % of that in hand. DOE note: no, it follows
                        # from the firmware's rule; change it with MOSTLY
HINT_SPREAD_DEG = 30.0  # chosen: a heading the loop had before it was dropped (a HINT, not a measure) is trusted to
                        # +-30 deg for choosing which way a crawl goes (29 Oct night: dropped headings were 1-2 deg from
                        # the robot's own; the worst unfinished drive, Right's drive 7, ended 27 deg off). A known
                        # heading: +-10. DOE note: yes, 15 / 30 / 45 deg against crawls refused for no room (wider)
                        # and crawls that met the border (narrower), from the next night's leg.csv; docs/doe-backlog.md
KNOWN_SPREAD_DEG = 10.0  # chosen: as above for a heading the loop still holds (camera line or crawl, ~1-5 deg). No DOE:
                         # the margin above covers it
CHECK_SPREAD_DEG = 3.0   # chosen: inside a turn check each crawl's heading is the last crawl's camera heading plus what
                         # the gyro turned (29 Oct night: 40 turns, mean error +0.5 deg; Left's p95 under 5): +-3 deg.
                         # DOE note: from turns.csv, the |error| p90 of the robots in the check against crawls refused
                         # for no room inside a check; docs/doe-backlog.md
HINT_NEAR_CM = 10.0     # chosen: a hint is used only while the camera has the robot within this of where the hint
                        # was noted (29 Oct night: the find step's spot and the drive's end spot differ by 3-7 cm when
                        # only the side camera saw one of them). DOE note: from state.json's hints against the next
                        # crawl's measured heading; docs/doe-backlog.md
REFIND_WAIT_S = 4.0     # chosen: a robot not seen standing still after a crawl leg is waited for this much longer...
REFIND_SPREAD_CM = 2.0  # ... with its spots allowed this spread (the 1.2 cm rule's 1.4 cm hops passed), then looked for
FACING_DROP_DEG = 30.0  # chosen: a kept heading further than this from what the robot's lights say is dropped (a heading
                        # crawl measures it again). 28 Oct: the lights' error was 0.4-3.7 deg (side camera) and ~10
                        # (overhead, washed out); Center's kept heading was 190 deg wrong. DOE note: the find steps'
                        # measured-minus-kept differences over a loop (facing_events.jsonl, state.json): the limit must
                        # clear the spread of agreeing robots
FACING_AGREE_DEG = 10.0 # chosen: two cameras this close make a lights heading good enough to drive by without the side
                        # camera's own reading. DOE note: as above, against the next drive's camera line
REFIND_NEAR_CM = 12.0   # by its lights within this of where it should be. DOE note: all three from the frames kept
                        # round each crawl (seconds to "still" and spread per camera source, lamp / daylight); a
                        # larger spread lowers the crawl's precision by about the same amount
GATE_CM = 3.0           # line check: each robot's 95th percentile within 3 cm of its planned lines (Phase 0's gate)
# Battery floor: below it a robot is kept out (a run at 20 % sagged on 2026-10-25). One source of truth since 2 Nov
# 2026: engine_checks.battery_floor() (25 by default; MIRLT_MIN_BATTERY, never under 5). Low-battery runs (Nick, 2 Nov:
# "I don't think it needs to stop before 5%"): `./run-fleet-pi.sh doe <h> low-battery` sets MIRLT_MIN_BATTERY=5, and
# run_planned passes the same floor to every run_plan (dfb3396 lowered this line only, and run_plan's own 25 % floor
# refused all 8 drives under 25 % on 2 Nov). The edge guard and every safety stop are unchanged. No DOE: safety floors
import engine_checks as EC   # noqa: E402
MIN_BATTERY = EC.battery_floor()
import safety_group as SG_L        # (e31b) the L0 retry and the health check switches


def site_board():
    """(e34) The board when the site's typed table is the board (MIRLT_BOARD_CM from the launchers, else the site
    file's board_from_table: table8 244 x 244 cm), else None (home: 122 x 122 as before)."""
    v = os.environ.get("MIRLT_BOARD_CM", "").strip()
    try:
        if v:
            w, h = (float(q) for q in v.split(",")[:2])
            b = (0.0, 0.0, w, h)
            cd = os.environ.get("MIRLT_CONF_DIR", "").strip()
            if cd:                        # (e35, MIRLT_EDGE_CHECK_BOARD) the sides the edge check moved in
                import edgecheck as EC_
                m = EC_.board_from_check(cd, b)
                if m is not None:
                    say("Board from the edge check: %s (typed %s)" % (tuple(round(q, 1) for q in m), b))
                    return m
            return b
        import sites as SI_
        return SI_.board_rect(SI_.load())
    except Exception:  # noqa: BLE001  (home's board)
        return None
LIGHT_PAUSE_S = 10      # (e34) the pause after the lighting box, to read it before anything moves. CHOSEN (reading time);
                        # DOE: no
LIGHT_OK_LEVEL = 30.0   # lighting.OVERHEAD_LOW: the contrast the overhead camera needs (words only). Not chosen here
L0_RETRIES = 2          # (e31b) CHOSEN: two more looks by its lights (each a few seconds) before starting without it.
                        # DOE: no (a robot that is there is found on the second look; one that is not costs seconds)
HEALTH_TURN_DEG = 30.0  # (e31b) CHOSEN: the health check's turn on the spot each way (a corner swings 1-2 cm; both wheels
                        # turn for about a second, 30+ RAW rows). DOE: no
HEALTH_DANCE_RPM = 20   # (e32) CHOSEN: the health dance's wheel speed (the firmware's 30 spins ~70 deg/s; 20 turns each
                        # way about 100 deg in its 2.3 s spins, a corner swings inside its own 6.7 cm circle). DOE: no
HEALTH_DANCE_S = 7.95   # one dance (dance.h MOVES: 2.3 + 0.25 + 4 x 0.3 + 0.25 + 2.3 + 0.25 + 2 x 0.3 + 0.6 s). Not chosen
HEALTH_DANCE_START_S = 1.2   # a logged run's start before the dance (settle_start_ms 500, the 0.3 s sync flash, the
                        # PARAM records). Not chosen
HEALTH_STALL_S = 1.0    # (e32) freeroam_core.STALL_GUARD_S (derived from healthy wheels): one wheel still this long
                        # while the other turns is a stall
MIN_FIRMWARE = "2026-10-18b"
OBSTACLE_R_CM = 10.0    # chosen: a parked robot on the planner's map: a circle round its corners (half diagonal 6.7 cm)
                        # plus 3 cm (dry run 2026-10-27 with 7 cm: a drive passed the parked Center 6.8 cm body to
                        # body). No DOE: a safety room
SAFE = ["set safe_edge 3", "set edge_dir 0", "set edge_thr 150", "set edge_n 3", "set edge_bot_cm 11",
        "set bumper_cm 0"]   # the robots' edge guard, as run-fleet-pi.sh / e02.py (not kept over a power-off)
# The stored driving corrections (2026-10-27 13:58, real L2: every robot turned +5 to +10 deg too far on each quarter
# turn, about 7.5 %, because the ladder left them on factory values; the e02 runner has always sent its prior,
# e02_fit.PRIOR: the robots' gyros under-read by ~7.5 % and their wheels over-read ~2 %). Sent with the edge guard on
# every connect (not kept over a power-off). A per-robot file ~/.config/mirlt/corrections.json
# {"Left": {"gyro_scale": .., "wheel_scale": .., "gyro_drift_dps": ..}} overrides it when present.
CORR_FILE = os.path.expanduser(os.environ.get("MIRLT_CONF_DIR", "~/.config/mirlt") + "/corrections.json")



def bridge_pin():
    """(e17) The camera bridge's cores under the core layout (MIRLT_BRIDGE_CORES, set by run-fleet-pi.sh): a taskset
    prefix, or nothing."""
    try:
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "pi"))
        import core_layout as CL
        return CL.bridge_prefix()
    except Exception:  # noqa: BLE001
        return []

def corrections_for(name):
    try:
        sys.path.insert(0, os.path.join(TOOLS, "experiment"))
        import e02_fit as FIT
        c = dict(FIT.PRIOR)
    except Exception:
        c = dict(gyro_scale=1.075, gyro_drift_dps=0.0, wheel_scale=0.979)
    try:
        with open(CORR_FILE) as f:
            c.update((json.load(f) or {}).get(name) or {})
    except (OSError, ValueError):
        pass
    return c


def corrections_cmds(name):
    c = corrections_for(name)
    return ["set gyro_scale %.4f" % c["gyro_scale"], "set gyro_drift_dps %.4f" % c["gyro_drift_dps"],
            "set wheel_scale %.4f" % c["wheel_scale"]]
STEPS = ["L0", "L1", "L2", "L3", "L4", "L5", "L6"]
TITLES = {"L0": "status: firmware, battery, edge guard, camera, every robot found by its lights",
          "L1": "calibrate each robot alone (the camera checks its room first)",
          "L2": "turn check: four quarter turns measured by the camera",
          "L3": "one robot at a time: 25 cm straight out and back, slowly, planned and with camera fixes",
          "L4": "test one (b1): drive to the square's start, the square twice, slow then normal speed",
          "L5": "test cross (b2): both to their starts, cross 4 times, slow with wide spacing then normal",
          "L6": "brick (b3): test cross with the brick watch on (attended only)"}
PREFER = ["Left", "Right", "Center"]


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def say(s=""):
    try:
        import portable as PT_w
        s = PT_w.laptop_words(s)       # (e35) the laptop's own wording when fleet.py started this
    except Exception:  # noqa: BLE001
        pass
    print(s, flush=True)


class LadderStop(Exception):
    """A step that cannot go on: the words say why and what to decide."""


# ---------------------------------------------------------------------------------------------------- the camera
class Eye:
    """The overhead camera's pictures (the recorder's /live) in a thread, the side camera's too when it is calibrated
    (two-camera tracking, 2026-10-27: e02_twocam.TwoCamTracker), a tracker on every robot, lights finding.

    Reading and tracking are apart (real run 2026-10-27 13:01: the reading thread also tracked every picture, ~23 a
    second from both cameras, and on the Pi it fell seconds behind, so `still` never found 4 recent sightings and all
    three robots were reported unseen): one reading thread per camera keeps only the NEWEST picture; one tracking
    thread per camera takes the newest picture when it is due (OVERHEAD_HZ / e02_twocam.SIDE_HZ) and drops the ones it
    had no time for. Every tracked picture's cost and how far behind it was go to tracking_times.csv in the step
    folder (log_to)."""
    OVERHEAD_HZ = 12.0      # chosen: overhead pictures tracked a second (the camera sends ~21-25). At 10 cm/s, the
                            # ladder's fastest leg, that is under 1 cm between pictures; Pi budget: 12 x ~45 ms = about
                            # half of one core. DOE note: 8 / 12 / 16 a second against the Pi's measured cost and lag
                            # (tracking_times.csv) and the line check's p95
    BEHIND_S = 0.5          # tracking more than this behind the newest picture is reported in plain words

    def __init__(self, stream, calib, rect, side_stream=None, side_calib=None, lights=True):
        import e02_camera as CAM
        import sources as S
        try:
            import scipy.optimize  # noqa: F401  (loaded now, not inside the first tracked picture: ~0.6 s here, more on the Pi)
        except Exception:
            pass
        self.CAM = CAM
        self.cam = CAM.load_camera(calib)
        self.rect = rect
        self.frames = deque(maxlen=90)
        self.trk = None
        self.lock = threading.Lock()
        self.cv = threading.Condition()
        self.closed = False
        self.n = 0
        self.lights = lights
        self.facing_on = True              # the facing check in every find (facing.py); --no-facing turns it off
        self.facing = {}                   # name -> its last facing measure
        self.side_cam, self.side_lag, self.side_bias = None, None, (0.0, 0.0)
        self.side_frames = deque(maxlen=30)
        self.side_n = 0
        self.newest = {"overhead": None, "side": None}       # (img, t, t_arrived, n)
        self.done = {"overhead": None, "side": None}         # (t, t_arrived) of the last picture tracked
        self.cost = {"overhead": deque(maxlen=300), "side": deque(maxlen=300)}   # (cost ms, behind s, dropped)
        self.tlog = None
        self.tlog_lock = threading.Lock()
        self.side_words = "no side camera calibration: the overhead camera alone (and the robots' lights)"
        if side_calib and side_stream:
            import e02_twocam as TW
            self.side_cam, self.side_lag, self.side_bias = TW.load_side(side_calib)
            self.side_words = "side camera %s (lag %.3f s), calibration %s" % (side_stream, self.side_lag, side_calib)
            self.side_src = S.StreamSource(side_stream, log=lambda s: None)
            threading.Thread(target=self._run_side, daemon=True).start()
            threading.Thread(target=self._track, args=("side",), daemon=True).start()
        self.src = S.StreamSource(stream, log=lambda s: None)
        self.th = threading.Thread(target=self._run, daemon=True)
        self.th.start()
        threading.Thread(target=self._track, args=("overhead",), daemon=True).start()

    def _run(self):
        try:
            for fr in self.src:
                if self.closed:
                    break
                t = fr.t_pi - 0.04
                with self.lock:
                    self.frames.append((fr.img, t))
                    self.n += 1
                with self.cv:
                    self.newest["overhead"] = (fr.img, t, fr.t_arrived, self.n)
                    self.cv.notify_all()
        except Exception as e:      # the stream ended
            self.error = str(e)

    def _run_side(self):
        try:
            for fr in self.side_src:
                if self.closed:
                    break
                t = fr.t_pi - 0.04
                with self.lock:
                    self.side_frames.append((fr.img, t))
                    self.side_n += 1
                with self.cv:
                    self.newest["side"] = (fr.img, t, fr.t_arrived, self.side_n)
                    self.cv.notify_all()
        except Exception as e:
            self.side_error = str(e)

    def _track(self, cam):
        """Tracks the newest picture of camera cam when one is due; the ones in between are dropped."""
        import e02_twocam as TW
        every = 1.0 / (self.OVERHEAD_HZ if cam == "overhead" else TW.SIDE_HZ)
        last_t, last_n, seen_t = None, None, None
        while not self.closed:
            with self.cv:
                self.cv.wait_for(lambda: self.closed or (self.newest[cam] is not None
                                                         and self.newest[cam][1] not in (last_t, seen_t)), timeout=0.5)
                item = self.newest[cam]
            trk = self.trk
            if self.closed or item is None or item[1] in (last_t, seen_t):
                continue
            img, t, t_arr, n = item
            if trk is None:
                last_t, last_n = t, n
                continue
            if last_t is not None and t - last_t < 0.8 * every:
                # not due yet: wait for the next picture (0.8: a camera sending 25 a second gives every 2nd picture at
                # the 12-a-second cap, 12.5 a second, not every 3rd)
                seen_t = t
                continue
            c0 = time.perf_counter()
            try:
                if cam == "overhead":
                    trk.push(img, t)
                else:
                    trk.side_t = None                             # the rate is kept here (push_side's own gate off)
                    trk.push_side(img, t)
            except Exception as e:                                # a tracking error must not kill the thread
                self.track_error = "%s: %s" % (cam, e)
            cost = (time.perf_counter() - c0) * 1000.0
            behind = time.time() - t_arr                          # this machine's clock only: waited + tracked
            dropped = 0 if last_n is None else max(0, n - last_n - 1)
            last_t, last_n = t, n
            self.done[cam] = (t, t_arr)
            self.cost[cam].append((cost, behind, dropped))
            with self.tlog_lock:
                if self.tlog is not None:
                    try:
                        self.tlog.write("%s,%.3f,%.3f,%.1f,%.3f,%d\n" % (cam, t, time.time(), cost, behind, dropped))
                    except (OSError, ValueError):
                        self.tlog = None

    def log_to(self, folder):
        """Every tracked picture from now on: camera, picture time, done time, cost ms, behind s, pictures dropped."""
        with self.tlog_lock:
            if self.tlog is not None:
                try:
                    self.tlog.close()
                except OSError:
                    pass
            self.tlog = None
            try:
                new = not os.path.exists(os.path.join(folder, "tracking_times.csv"))
                self.tlog = open(os.path.join(folder, "tracking_times.csv"), "a", buffering=1)
                if new:
                    self.tlog.write("camera,t_picture,t_done,cost_ms,behind_s,dropped\n")
            except OSError:
                self.tlog = None

    def tracking_words(self):
        """One line per camera: pictures tracked a second, cost a picture (median / 90th percentile), how far behind."""
        out = []
        for cam in ("overhead", "side"):
            c = list(self.cost[cam])[-120:]
            if len(c) < 3:
                continue
            ms = np.array([q[0] for q in c])
            bh = np.array([q[1] for q in c])
            dr = sum(q[2] for q in c)
            out.append("%s camera tracking: %.0f ms a picture (90%%: %.0f ms), %.2f s behind at most, %d pictures "
                       "dropped of %d" % (cam, np.median(ms), np.percentile(ms, 90), float(bh.max()), dr, dr + len(c)))
        return out

    def behind(self):
        """Seconds the overhead tracking is behind the newest picture it was given (0 when caught up)."""
        nw, d = self.newest["overhead"], self.done["overhead"]
        if nw is None:
            return 0.0
        if d is None:
            return time.time() - nw[2] if self.trk is not None else 0.0
        return max(0.0, nw[1] - d[0])

    def trk_time(self):
        """The time of the newest picture the tracker has worked through (either camera), or None."""
        ts = [d[0] for d in self.done.values() if d is not None]
        return max(ts) if ts else None

    def learned_bias(self):
        """(x, y) the side camera's offset against the overhead as the tracker has learned it (e02_twocam: robots
        standing still that both cameras see), or None until it has learned it from BIAS_MIN_N pictures."""
        import e02_twocam as TW
        trk = self.trk
        if trk is None or self.side_cam is None or getattr(trk, "bias_n", 0) < TW.BIAS_MIN_N:
            return None
        return float(trk.bias[0]), float(trk.bias[1])

    def close(self):
        self.closed = True
        with self.cv:
            self.cv.notify_all()
        with self.tlog_lock:
            if self.tlog is not None:
                try:
                    self.tlog.close()
                except OSError:
                    pass
                self.tlog = None
        self.src.closed = True
        if getattr(self, "side_src", None) is not None:
            self.side_src.closed = True

    def rate(self, s=2.0):
        n0, m0 = self.n, self.side_n
        time.sleep(s)
        self.side_rate = (self.side_n - m0) / s
        return (self.n - n0) / s

    def collect(self, s):
        t0 = time.time()
        time.sleep(s)
        with self.lock:
            return [im for im, t in self.frames if t >= t0 - 0.05]

    def latest(self, k=5):
        with self.lock:
            return [im for im, _ in list(self.frames)[-k:]]

    def latest_side(self, k=5):
        with self.lock:
            return [im for im, _ in list(self.side_frames)[-k:]]

    def collect2(self, s):
        """(overhead pictures, side pictures) taken over the next s seconds."""
        t0 = time.time()
        time.sleep(s)
        with self.lock:
            return ([im for im, t in self.frames if t >= t0 - 0.05],
                    [im for im, t in self.side_frames if t >= t0 - 0.05])

    def find_lights(self, bench, name, others=(), tries=2, keeper=None):
        """Its lights (`led 1 1 1 2500`, steady white): the one spot that got brighter. (x, y) of the lights (near
        its middle: they sit across the robot) or None. keeper: the ladder's lights keeper, paused meanwhile (its steady
        lights would leave nothing to change), and this robot's lights put out first. The facing check (2026-10-29,
        facing.py) follows when the white lights were found: its left light alone, then its right one, so which way
        it faces goes to self.facing[name] (dict: heading or None, sure, how)."""
        if keeper is not None:
            keeper.pause(True)
        try:
            for _ in range(tries):
                if keeper is not None or self.facing_on:
                    bench.send(name, "led 0 0 0 3000")      # dark before (the keeper had them on; the facing check
                                                            # needs both lights dark, not the idle colour)
                    time.sleep(0.4)
                before, before_s = self.collect2(0.8)
                bench.send(name, "led 1 1 1 2500")
                time.sleep(0.5)
                during = self.collect(1.0)
                if len(before) < 2 or len(during) < 2:
                    time.sleep(1.3)
                    continue
                f = self.CAM.locate_light(self.cam, before, during, board_rect=self.rect, margin_cm=8.0)
                if not f and self.side_cam is not None and before_s and SG_L.flag("MIRLT_LIGHT_DEGRADE"):
                    # (e34) not seen by the first camera (too bright there, or outside its part of a split table): the
                    # second camera's pictures of the same flash
                    with self.lock:
                        during_s = [im for im, t in self.side_frames if t >= time.time() - 1.05]
                    if len(during_s) >= 2:
                        f = self.CAM.locate_light(self.side_cam, before_s, during_s, board_rect=self.rect,
                                                  margin_cm=8.0)
                        if f:
                            say("  %s: its lights were found by the second camera only" % name)
                if f and all(math.hypot(f["x"] - o[0], f["y"] - o[1]) > 12.0 for o in others):
                    if self.facing_on:
                        self.measure_facing(bench, name, before, before_s, (f["x"], f["y"]))
                        for k in range(2):
                            # its left / right light not read (30 Oct 10:02, Center: "too few pictures (19 dark, 0,
                            # 12)"): measured again with fresh dark pictures, before anything gives up on it
                            m_ = self.facing.get(name) or {}
                            if m_.get("heading") is not None or m_.get("axis") is not None:
                                break
                            say("  %s: its lights were not read (%s): measured again" % (name, m_.get("how")))
                            bench.send(name, "led 0 0 0 3000")
                            time.sleep(0.4 + 0.3 * k)
                            before, before_s = self.collect2(0.8)
                            self.measure_facing(bench, name, before, before_s, (f["x"], f["y"]))
                    else:
                        time.sleep(1.3)
                    return f["x"], f["y"]
                time.sleep(1.3)
            return None
        finally:
            if keeper is not None:
                keeper.pause(False)

    def measure_facing(self, bench, name, dark_o, dark_s, near):
        """Which way it faces (facing.py): its left light alone, then its right one (firmware 2026-10-29a; older: its
        idle state, the left light in its experiment's colour), against the dark pictures before. About 1.8 s."""
        import facing as FC
        fw = (bench.fw.get(name) or ("",))[0]
        new = FC.new_firmware(fw)
        bench.send(name, "led 1 1 1 1500 L")
        time.sleep(FC.SETTLE_S)
        first = self.collect2(FC.COLLECT_S)
        bench.send(name, "led 1 1 1 1500 R" if new else "led 0 0 0 60")
        time.sleep(FC.SETTLE_S)
        second = self.collect2(FC.COLLECT_S)
        bench.send(name, "led 0 0 0 60")                    # back to normal (the keeper lights it again)
        per = {"overhead": FC.one_camera(self.cam, dark_o, first[0], second[0], not new, self.rect, near)}
        if self.side_cam is not None and len(dark_s) >= 2:
            per["side"] = FC.one_camera(self.side_cam, dark_s, first[1], second[1], not new, self.rect, near)
        meas = FC.combine(per)
        meas["cameras"] = {c: {k: v for k, v in r.items() if k != "pair"} for c, r in per.items()}
        meas["firmware"] = fw
        self.facing[name] = meas

    def start_tracking(self, spots):
        """Floor memory from the last pictures (each camera's) with every robot's floor filled in from around it; a
        track on each."""
        import e02_twocam as TW
        cx, cy = (self.rect[0] + self.rect[2]) / 2.0, (self.rect[1] + self.rect[3]) / 2.0
        side_ok = self.side_cam is not None and len(self.side_frames) >= 3
        trk = TW.TwoCamTracker(self.cam, board_center=(cx, cy), board_rect=self.rect, margin_cm=8.0,
                               side_cam=self.side_cam if side_ok else None, side_lag_s=self.side_lag or TW.SIDE_LAG_S,
                               lights=self.lights, side_bias=self.side_bias)
        fr = self.latest(5)
        trk.set_background(fr, robots=[(x, y) for x, y in spots.values()])
        if side_ok:
            trk.set_side_background(self.latest_side(5), robots=[(x, y) for x, y in spots.values()])
        for n, (x, y) in spots.items():
            trk.add(n, x, y)
        self.done = {"overhead": None, "side": None}
        self.trk = trk
        time.sleep(0.8)

    def still(self, name, s=0.8, timeout=6.0, spread_cm=1.2, body_only=False):
        """Where the camera sees it standing still: the median of its sure spots over the last s, or None. body_only:
        only spots where a camera saw its body (not its lights alone): L0's check."""
        t_end = time.time() + timeout
        self.still_why = ""
        while time.time() < t_end:
            ref = self.trk_time()           # the tracker's own newest picture: a slow tracker is not "unseen"
            h = self.hist_src(name, ref - s - 0.1, ref, body_only=body_only) if self.trk and ref else []
            p = still_spot(h, s, spread_cm)
            if p is not None:
                return p
            time.sleep(0.15)
        b = self.behind()
        if b > self.BEHIND_S:
            self.still_why = "camera tracking is %.1f s behind the camera" % b
        return None

    def hist_src(self, name, t0, t1, body_only=False):
        """[(t, x, y, source)] of its sure sightings between t0 and t1 (tracker time), in time order; source: 'both',
        'overhead', 'side', 'lights' (None on a one-camera tracker)."""
        with self.trk.lock:
            tr = self.trk.tracks.get(name)
            out = [(q[0], q[1], q[2], q[4] if len(q) > 4 else None) for q in (tr.hist if tr else [])
                   if t0 <= q[0] <= t1 and q[3] == "seen"
                   and (not body_only or (len(q) > 4 and q[4] in ("overhead", "side", "both")))]
        out.sort(key=lambda q: q[0])
        return out

    def sources(self, name, t0, t1):
        """{camera word: sightings} of the robot's sure body sightings between t0 and t1 (tracker time):
        'both', 'overhead', 'side' (and 'lights')."""
        out = {}
        if not self.trk:
            return out
        with self.trk.lock:
            tr = self.trk.tracks.get(name)
            for q in (tr.hist if tr else []):
                if t0 <= q[0] <= t1 and q[3] == "seen" and len(q) > 4 and q[4]:
                    out[q[4]] = out.get(q[4], 0) + 1
        return out

    def why_unseen(self, name):
        """Each camera's last verdict on the robot, in words (16:41 on 28 Oct: Right "kept out" with no reason per
        camera and no pictures kept to look at afterwards)."""
        if not self.trk:
            return "no tracker"
        with self.trk.lock:
            tr = self.trk.tracks.get(name)
            if tr is None:
                return "not tracked"
            out = []
            for c in ("overhead", "side"):
                ob = getattr(tr, "obs", {}).get(c)
                if ob is None:
                    out.append("%s: no picture judged" % c)
                elif ob[3] == "seen":
                    out.append("%s: saw it (outline %s px, a robot is ~%.0f)" % (c, ob[5] if len(ob) > 5 else "?",
                                                                               self.trk.area))
                else:
                    out.append("%s: %s (%s)" % (c, ob[3], ob[4] if len(ob) > 4 else ""))
            counts = self.trk.counts.get(name, {})
        return "; ".join(out) + "; so far %s" % ", ".join("%s %d" % kv for kv in counts.items() if kv[1])

    def seen_by(self, name, s=1.5):
        """Which camera saw it over the last s: 'both', 'overhead', 'side', 'lights' (the most frequent), or None."""
        if not self.trk:
            return None
        with self.trk.lock:
            tr = self.trk.tracks.get(name)
            ref = self.trk_time() or time.time()
            hs = [q[4] for q in tr.hist if q[0] >= ref - s and len(q) > 4 and q[4]] if tr else []
        return max(set(hs), key=hs.count) if hs else None


class LightsKeeper(threading.Thread):
    """Keeps every robot's lights on (`led 1 1 1 20000`, renewed every RENEW_S) while the ladder watches between its
    steps, so the lights can stand in for a body neither camera sees (e02_twocam). The robots ignore `led` while a
    run is going (their blink codes then do the same job)."""
    RENEW_S = 12.0          # chosen: well inside the firmware's 20 s cap on one `led`. No DOE: a renewal period

    def __init__(self, bench, names):
        super().__init__(daemon=True)
        self.bench, self.names = bench, list(names)
        self.paused = threading.Event()
        self.stopping = False
        self.next_t = 0.0

    def pause(self, on):
        if on:
            self.paused.set()
        else:
            self.paused.clear()
            self.next_t = 0.0

    def run(self):
        while not self.stopping:
            if not self.paused.is_set() and time.time() >= self.next_t:
                for n in self.names:
                    try:
                        self.bench.send(n, "led 1 1 1 20000")
                    except Exception:
                        pass
                self.next_t = time.time() + self.RENEW_S
            time.sleep(0.2)

    def stop(self):
        self.stopping = True


# ------------------------------------------------------------------------------------------------- the robots
# (e26d) a bad stored level (MIRLT_BAD_LEVEL)
LEVEL_FW = "2026-12-05e26d"   # the first firmware with `level` (and the 20 deg guard on its level)
LEVEL_G_DEG = 6.5    # DERIVED: a robot on the flat board reads its accelerometer within 2.2 deg of straight down (5 Dec,
                     # first rows: Center 2.2, Left 0.6, Right 2.2: 113832-L0/raw.csv) and within 4.1 deg of its own level driving
                     # (firmware TILT note, 210,000 rows): 2.2 + 4.1 = 6.3, rounded up. No DOE: a measurement
BAD_TILT_DEG = 20.0  # CHOSEN: a reported tilt this far past what the accelerometer says (the firmware's guard is the
                     # same 20 deg). DOE: no; any real tilt the accelerometer would see as well
G_BAND = (0.85, 1.15)  # CHOSEN: |a| this close to 1 g = standing still (a drive's jolts reach 0.15 g: bump_jolt_g)


def _f(d, k):
    try:
        v = float(d.get(k))
        return v if math.isfinite(v) else None
    except (TypeError, ValueError, AttributeError):
        return None


def bad_level(result, raw):
    """(e26d) A calibration's end record and the robot's latest RAW row: a dict(tilt, g_deg, words) when the firmware
    stopped it for a tilt its own accelerometer contradicts (standing still, near 1 g straight down, its line sensors on
    the floor, not lifted): its stored level is wrong. None otherwise (a real tilt, no reading, another reason)."""
    import re
    m = re.search(r"tilted\s+(-?[0-9.]+)\s*deg", str(result or ""))
    if not m or not raw:
        return None
    tilt = float(m.group(1))
    ax, ay, az = _f(raw, "ax"), _f(raw, "ay"), _f(raw, "az")
    if None in (ax, ay, az):
        return None
    g = math.sqrt(ax * ax + ay * ay + az * az)
    if not (G_BAND[0] <= g <= G_BAND[1]):
        return None
    g_deg = math.degrees(math.acos(min(1.0, abs(az) / g)))
    if g_deg > LEVEL_G_DEG or abs(tilt) - g_deg < BAD_TILT_DEG:
        return None
    if str(raw.get("lifted", "0")).strip() not in ("0", "", "0.0"):
        return None
    return dict(tilt=tilt, g_deg=g_deg, words="its firmware stopped the calibration for a tilt of %.1f deg, but its "
                "own accelerometer says it stands %.1f deg from level, on the floor: its stored level is wrong (taken "
                "while it was tipped), not the robot" % (tilt, g_deg))


def judge_dance(hist, shares=None):
    """(e32) The health dance's wheel rows [(t, wl_rpm, wr_rpm)] judged: each wheel must turn both ways (at least
    3 rpm forward and backward: the spins command each wheel both ways), the slower's turning share must stay over the
    failed-wheel ratio of the faster's (freeroam_core.WHEEL_DEAD_RATIO, derived), and no wheel may stand still for
    HEALTH_STALL_S while the other turns. Returns [problems] ("no wheel rows" is not a problem: said by the caller)."""
    import freeroam_core as FC_
    prob = []
    if len(hist) < 10:
        return prob
    sl = sum(1 for q in hist if abs(q[1]) > 1.0) / len(hist)
    sr = sum(1 for q in hist if abs(q[2]) > 1.0) / len(hist)
    if shares is not None:
        shares.append(("dance", sl, sr, len(hist)))
    hi, lo = max(sl, sr), min(sl, sr)
    if hi < FC_.WHEEL_MOVING_MIN:
        return ["neither wheel turned in the health dance (%.0f %% / %.0f %% of %d rows)" % (100 * sl, 100 * sr,
                                                                                           len(hist))]
    if (lo / hi if hi else 1.0) <= FC_.WHEEL_DEAD_RATIO:
        prob.append("its %s wheel hardly turned in the health dance (%.0f %% of the rows against %.0f %%)" % (
            "right" if sr < sl else "left", 100 * lo, 100 * hi))
    for k, side in ((1, "left"), (2, "right")):
        fw = any(q[k] >= 3.0 for q in hist)
        bw = any(q[k] <= -3.0 for q in hist)
        if not (fw and bw):
            prob.append("its %s wheel did not turn %s in the health dance" % (
                side, "either way" if not (fw or bw) else ("backward" if fw else "forward")))
    for k, o, side in ((1, 2, "left"), (2, 1, "right")):
        t0 = None
        for q in hist:
            if abs(q[k]) < 1.0 and abs(q[o]) >= 3.0:
                t0 = q[0] if t0 is None else t0
                if q[0] - t0 >= HEALTH_STALL_S:
                    prob.append("its %s wheel STALLED for %.1f s in the health dance while the other turned" % (
                        side, q[0] - t0))
                    break
            else:
                t0 = None
    return prob


class Bench:
    """The WiFi link (tools/alvik_console.py's Link): commands, and the robots' answers as they come."""

    def __init__(self, ips, outdir):
        import alvik_console as AC
        import re
        self.re_fw = re.compile(r"status (\S+) \(firmware ([^)]+)\).*battery (\d+)%")
        self.re_state = re.compile(r"status (\S+) \(firmware [^)]+\)[^:]*: (running|idle)")
        self.state = {}         # name -> (t, "running" | "idle"): its last `status` answer
        self.link = AC.Link(outdir, ips)
        self.link.session.quiet = True
        self.lock = threading.Lock()
        self.fw = {}
        self.legs = {}          # name -> [(t, kind, value, result, x, y, th, info)]
        self.runs = {}          # name -> {run_id: exp}
        self.runend = {}        # name -> (exp, result, t)
        self.calib_look = {}
        self.boot = {}          # name -> boot ID from its CLOCK answer (firmware 2026-10-28a: a new one = restarted)
        self.raw_last = {}      # (e26d) name -> (t, {column: value}): its latest RAW row (accelerometer, line sensors)
        self.wheel_hist = {}    # (e31b) name -> deque of (t, wl_rpm, wr_rpm): the health check's wheel rows
        self.msgs = deque(maxlen=400)
        self.link.session.listeners.append(self._listen)

    def _listen(self, name, kind, rtype, vals):
        t = time.time()
        with self.lock:
            if kind == "M":
                text = vals if isinstance(vals, str) else ",".join(vals)
                self.msgs.append((t, name, text))
                m = self.re_fw.search(text)
                if m:
                    self.fw[m.group(1)] = (m.group(2), int(m.group(3)))
                m = self.re_state.search(text)
                if m:
                    self.state[name] = (t, m.group(2))
                return
            if rtype == "LEG" and len(vals) >= 10:
                try:
                    self.legs.setdefault(name, []).append((t, vals[2], float(vals[3]), vals[4], float(vals[6]),
                                                           float(vals[7]), float(vals[8]), ",".join(vals[9:])))
                except ValueError:
                    pass
            elif rtype == "RUNINFO" and len(vals) >= 2:
                self.runs.setdefault(name, {})[vals[0]] = vals[1]
            elif rtype == "RUNEND" and len(vals) >= 2:
                self.runend[name] = (self.runs.get(name, {}).get(vals[0]), vals[1], t)
            elif rtype == "CALIB_LOOK" and len(vals) >= 10:
                lk = dict(result=vals[9])
                try:
                    lk.update(heading_deg=float(vals[3]), roll_cm=float(vals[8]))
                except ValueError:
                    pass
                if len(vals) >= 15:
                    lk.update(caps=vals[11], spin=vals[12], roll=vals[13], reason=vals[14])
                self.calib_look[name] = lk
            elif rtype == "CLOCK" and len(vals) >= 3 and vals[2].strip():
                self.boot[name] = vals[2].strip()
            elif rtype == "RAW":
                cols = self.link.session.headers.get("RAW") if hasattr(self.link, "session") else None
                if cols and len(cols) == len(vals):
                    row = dict(zip(cols, vals))
                    self.raw_last[name] = (t, row)
                    try:
                        self.wheel_hist.setdefault(name, deque(maxlen=2000)).append(
                            (t, float(row.get("wl_rpm") or 0.0), float(row.get("wr_rpm") or 0.0)))
                    except ValueError:
                        pass

    def robots(self):
        return self.link.robots()

    def boots(self, names, s=3.0):
        """{name: boot ID} from each robot's `clock` answer (asked once, waited for up to s)."""
        for n in names:
            self.boot.pop(n, None)
            self.send(n, "clock boot")
            time.sleep(0.02)
        self.wait(lambda: all(n in self.boot for n in names), s)
        return {n: self.boot.get(n) for n in names}

    def send(self, name, cmd):
        return self.link.send_name(name, cmd)

    def wait(self, cond, s):
        t_end = time.time() + s
        while time.time() < t_end:
            if cond():
                return True
            time.sleep(0.1)
        return cond()

    def leg(self, name, text, timeout):
        """An idle leg (`go <cm>` / `turn <deg>`): sends it, waits for its end. (result, x, y, th, info).
        Its end record can be lost on the WiFi (19:22, 28 Oct: Left's `go 10` ended in 3 s, the next leg started 9.8 cm
        on, but no `done` arrived and the turn check waited 20 s and gave up). From LEG_QUIET_S after its start, the
        robot is asked for its `status` every 2 s: "idle" means the leg has ended; it is then taken as done, with no
        pose (the caller has the camera's), and the info says the end was not heard."""
        kind = text.split()[0]
        t0 = time.time()
        n0 = len(self.legs.get(name, []))
        self.send(name, text)

        resent = []

        def recs():
            # the copy sent again is refused while the first one runs (its `queued` / `started` answers were lost, not
            # the command: 29 Oct 21:45, Right's turn check ended on "refused (a leg is running)" while its leg went
            # on): that refusal is not this leg's end
            with self.lock:
                return [r for r in self.legs.get(name, [])[n0:] if r[1] == kind and
                        not (resent and r[3] == "refused" and "a leg is running" in str(r[7]))]

        def ended():
            return any(r[3] in ("done", "failed", "refused", "dup") for r in recs())
        if not self.wait(lambda: recs(), 1.5):
            resent.append(time.time())
            self.send(name, text)           # nothing heard: lost on the way (an answer lost would show `started`)
        t_ask = t0 + LEG_QUIET_S
        while time.time() < t0 + timeout:
            if self.wait(ended, max(0.1, min(t_ask, t0 + timeout) - time.time())):
                break
            if time.time() >= t_ask and time.time() < t0 + timeout:
                asked = time.time()
                self.send(name, "status")
                if self.wait(lambda: self.state.get(name, (0, ""))[0] >= asked, 1.5):
                    if ended():
                        break
                    with self.lock:
                        heard = bool(self.legs.get(name, [])[n0:])     # (a refusal of the copy: it was running)
                    if self.state[name][1] == "idle" and (recs() or heard):
                        return ("done", None, None, None, "its end was not heard (lost on the WiFi): the robot says "
                                "it is idle after %.1f s" % (time.time() - t0))
                t_ask = time.time() + 2.0
        if not ended():
            return ("timeout", None, None, None, "no end of the leg in %.0f s" % (time.time() - t0))
        r = [q for q in recs() if q[3] in ("done", "failed", "refused", "dup")][-1]
        return (r[3], r[4], r[5], r[6], r[7])

    def close(self):
        self.link.close()       # sends stop to every robot


# -------------------------------------------------------------------------------------------------- geometry
def seg_dist(p, a, b):
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    L2 = dx * dx + dy * dy
    f = 0.0 if L2 < 1e-9 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
    return math.hypot(p[0] - ax - f * dx, p[1] - ay - f * dy)


def edge_dist(rect, x, y):
    return min(x - rect[0], rect[2] - x, y - rect[1], rect[3] - y)


def edge_words(rect, x, y):
    d = {"x = %.0f" % rect[0]: x - rect[0], "x = %.0f" % rect[2]: rect[2] - x,
         "y = %.0f" % rect[1]: y - rect[1], "y = %.0f" % rect[3]: rect[3] - y}
    k = min(d, key=d.get)
    return "%.0f cm from the %s edge" % (d[k], k)


def side_bias_args(b):
    """cam_bridge's --side-bias for the offset b (x, y), in one word: "--side-bias", "-4.40,3.70" would read the
    minus as an option and stop the bridge (the first dry run of 2026-10-30: every drive "No camera fix")."""
    return ["--side-bias=%.2f,%.2f" % (b[0], b[1])]


def note_hint(r, why):
    """Before a robot's heading is dropped (r: its state.json record), keep it as a hint with where the robot was
    (Ladder.heading_hint). 29 Oct night: 20 heading crawls started with no heading at all, forwards whichever way the
    robot faced; two of them ended the run (Left at its virtual border, Right at the plywood edge)."""
    if r.get("h") is None:
        return
    r["h_hint"] = r["h"]
    r["h_hint_at"] = [r.get("x"), r.get("y")] if r.get("x") is not None else None
    r["h_hint_why"] = why
    r["h_hint_t"] = round(time.time(), 1)


def still_spot(h, s=0.8, spread_cm=1.2):
    """Where a robot stands still from its sightings h [(t, x, y, source)] over the last s: the median, when every
    spot is within spread_cm of it, or else when the spots of ONE source are (both cameras first, then the source with
    the most spots). None when neither holds.
    Why by source (19:43, 28 Oct, Right "lost during its crawl"): standing still under the lamp, its spot hopped
    between the two cameras' mix (51.6, 85.6) and the side camera alone (50.4, 84.7), 1.4 cm apart, as the washed-out
    overhead's outline came and went; every 0.8 s held both, so the 1.2 cm rule failed for the whole 6 s, though
    each source on its own was still within 0.5 cm."""
    def ok(g):
        if len(g) < 4 or g[-1][0] - g[0][0] < 0.6 * s:
            return None
        xs, ys = np.array([q[1] for q in g]), np.array([q[2] for q in g])
        mx, my = float(np.median(xs)), float(np.median(ys))
        return (mx, my) if float(np.max(np.hypot(xs - mx, ys - my))) <= spread_cm else None
    p = ok(h)
    if p is not None:
        return p
    groups = {}
    for q in h:
        groups.setdefault(q[3] if len(q) > 3 else None, []).append(q)
    for src in sorted(groups, key=lambda k: (k != "both", -len(groups[k]))):
        p = ok(groups[src])
        if p is not None:
            return p
    return None


def misread_heading(rows, total):
    """The turn number k whose OFF error the next turn undoes (opposite sign, the two within TURN_TOL_DEG together,
    the total within TOTAL_TOL_DEG), or 0. Each turn is the difference of two camera headings, so ONE misread heading
    shows as two opposite errors in a row; a robot that really turns wrong shows the error once and in the total.
    Replays of 27-28 Oct: a single 10 cm crawl's heading is off by up to 5-14 deg on either camera alone; the two FAILs
    (Center +7.9 then -5.6; Right -10.6 then +6.0) were this pattern."""
    if abs(total) > TOTAL_TOL_DEG:
        return 0
    e = [r["error_deg"] for r in rows]
    for k in range(len(e) - 1):
        if abs(e[k]) > TURN_TOL_DEG and e[k] * e[k + 1] < 0 and abs(e[k] + e[k + 1]) <= TURN_TOL_DEG:
            return k + 1
    if len(e) >= 2 and abs(e[-1]) > TURN_TOL_DEG and e[-1] * e[-2] < 0 and abs(e[-1] + e[-2]) <= TURN_TOL_DEG:
        return len(e)
    return 0


def line_fit_heading(pts, p_from, p_to):
    """Direction of the straight line through the camera's spots (principal axis), pointing from p_from to p_to."""
    a = np.array([[q[1], q[2]] for q in pts], float)
    if len(a) < 5:
        return None
    c = a - a.mean(0)
    _, _, vt = np.linalg.svd(c, full_matrices=False)
    d = vt[0]
    if d[0] * (p_to[0] - p_from[0]) + d[1] * (p_to[1] - p_from[1]) < 0:
        d = -d
    return math.degrees(math.atan2(d[1], d[0]))


def segs_clear(segs, pts, need):
    """The least distance of the points from the segments (inf when none)."""
    best = float("inf")
    for p in pts:
        for a, b in segs:
            best = min(best, seg_dist(p, a, b))
    return best


def square_layouts(rect, parked, mover_at):
    """Test one's square, the largest that fits: corners LAYOUT_MARGINS in, every side and corner LINE_CLEAR_CM from
    every parked robot. Start: the corner nearest the robot, facing along a side. Returns a list, best first."""
    out = []
    for s in SQUARE_SIDES:
        for margin in LAYOUT_MARGINS:
            xs = np.arange(rect[0] + margin, rect[2] - margin - s + 0.01, 2.0)
            ys = np.arange(rect[1] + margin, rect[3] - margin - s + 0.01, 2.0)
            for x0 in xs:
                for y0 in ys:
                    c = [(x0, y0), (x0, y0 + s), (x0 + s, y0 + s), (x0 + s, y0)]
                    segs = [(c[k], c[(k + 1) % 4]) for k in range(4)]
                    if segs_clear(segs, parked, LINE_CLEAR_CM) < LINE_CLEAR_CM:
                        continue
                    mid = (rect[0] + rect[2]) / 2.0, (rect[1] + rect[3]) / 2.0
                    off = math.hypot(x0 + s / 2 - mid[0], y0 + s / 2 - mid[1])
                    k = min(range(4), key=lambda i: math.hypot(c[i][0] - mover_at[0], c[i][1] - mover_at[1]))
                    out.append((-s, margin != LAYOUT_MARGINS[0], off, dict(side=s, margin=margin, corners=c, start=k)))
        if out:
            break                       # the biggest square that fits, at whichever margin
    out.sort(key=lambda q: q[:3])
    return [q[3] for q in out]


def square_segs(lay):
    c = lay["corners"]
    return [(c[k], c[(k + 1) % 4]) for k in range(4)]


def holding_spots(rect, segs, blockers, keep_clear):
    """Where to drive robots that are in a test's way (healthy ones only): LINE_CLEAR_CM from the test's lines,
    LAYOUT_MARGINS[0] in from the edges, 30 cm from every other robot (keep_clear) and each other; nearest first.
    {name: (x, y)} or None when one has nowhere to go."""
    out, taken = {}, list(keep_clear)
    xs = np.arange(rect[0] + LAYOUT_MARGINS[0], rect[2] - LAYOUT_MARGINS[0] + 0.01, 2.0)
    ys = np.arange(rect[1] + LAYOUT_MARGINS[0], rect[3] - LAYOUT_MARGINS[0] + 0.01, 2.0)
    cand = [(float(x), float(y)) for x in xs for y in ys
            if segs_clear(segs, [(x, y)], 0) >= LINE_CLEAR_CM]
    for n, p in blockers.items():
        ok = [q for q in cand if all(math.dist(q, t) >= 30.0 for t in taken)]
        if not ok:
            return None
        q = min(ok, key=lambda c: math.dist(c, p))
        out[n] = q
        taken.append(q)
    return out


def square_map(rect, lay, name, parked_obs, cms):
    c, k = lay["corners"], lay["start"]
    order = [c[(k + i) % 4] for i in range(4)]          # counter-clockwise from the start corner
    a, b = order[0], order[1]
    h = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
    st = (a[0] + LEAD_IN_CM * math.cos(math.radians(h)), a[1] + LEAD_IN_CM * math.sin(math.radians(h)))
    names = "ABCD"
    m = base_map(rect, "Remote ladder L4 (test one, b1): a %.0f cm square twice, %.0f cm/s" % (lay["side"], cms),
                 parked_obs, cms)
    m["spots"] = {names[i]: [round(order[i][0], 1), round(order[i][1], 1)] for i in range(4)}
    m["robots"] = [{"name": name, "start": [round(st[0], 1), round(st[1], 1), round(h, 1)]}]
    m["lead_in"] = {name: m["spots"]["A"]}      # the drive to the start comes in through A (ladder.drive_to)
    m["tasks"] = {name: {"visit": [{"spot": q} for q in "BCDABCDA"]}}
    return m


def cross_layouts(rect, parked, movers):
    """Test cross: a rectangle L (the way they travel) x W, the two start spots on one short side, each robot to the
    far corner across and back twice. Both diagonals and all four corners LINE_CLEAR_CM from every parked robot."""
    out = []
    mid = (rect[0] + rect[2]) / 2.0, (rect[1] + rect[3]) / 2.0
    for L, W in CROSS_SIZES:
        for margin in LAYOUT_MARGINS:
            for rot in (0, 90, 180, 270):
                ux, uy = math.cos(math.radians(rot)), math.sin(math.radians(rot))
                vx, vy = -uy, ux
                ext_x = abs(ux) * L + abs(vx) * W
                ext_y = abs(uy) * L + abs(vy) * W
                for cx in np.arange(rect[0] + margin + ext_x / 2, rect[2] - margin - ext_x / 2 + 0.01, 2.0):
                    for cy in np.arange(rect[1] + margin + ext_y / 2, rect[3] - margin - ext_y / 2 + 0.01, 2.0):
                        def P(u, v):
                            return (cx + (u - L / 2) * ux + (v - W / 2) * vx, cy + (u - L / 2) * uy + (v - W / 2) * vy)
                        A, B, C, D = P(0, 0), P(0, W), P(L, 0), P(L, W)
                        segs = [(A, D), (B, C), (A, A), (B, B), (C, C), (D, D)]
                        if segs_clear(segs, parked, LINE_CLEAR_CM) < LINE_CLEAR_CM:
                            continue
                        n1, n2 = movers[0][0], movers[1][0]
                        p1, p2 = movers[0][1], movers[1][1]
                        d_ab = math.dist(p1, A) + math.dist(p2, B)
                        d_ba = math.dist(p1, B) + math.dist(p2, A)
                        asg = {n1: "A", n2: "B"} if d_ab <= d_ba else {n1: "B", n2: "A"}
                        off = math.hypot(cx - mid[0], cy - mid[1])
                        out.append((-L * W, margin != LAYOUT_MARGINS[0], off + 0.2 * min(d_ab, d_ba),
                                    dict(size=[L, W], rot=rot, margin=margin, A=A, B=B, C=C, D=D, heading=rot,
                                         assign=asg)))
        if out:
            break                       # the biggest cross that fits
    out.sort(key=lambda q: q[:3])
    return [q[3] for q in out]


def cross_map(rect, lay, parked_obs, cms, sep):
    m = base_map(rect, "Remote ladder L5 (test cross, b2): %.0f x %.0f cm, %.0f cm/s, bodies kept %.0f cm apart"
                 % (lay["size"][0], lay["size"][1], cms, sep), parked_obs, cms, sep)
    m["spots"] = {k: [round(lay[k][0], 1), round(lay[k][1], 1)] for k in "ABCD"}
    m["robots"], m["tasks"] = [], {}
    far = {"A": "D", "B": "C"}
    m["lead_in"] = {}
    for n, s in sorted(lay["assign"].items(), key=lambda q: q[1]):
        p, q = lay[s], lay[far[s]]
        h = math.degrees(math.atan2(q[1] - p[1], q[0] - p[0]))      # facing along its own diagonal
        st = (p[0] + LEAD_IN_CM * math.cos(math.radians(h)), p[1] + LEAD_IN_CM * math.sin(math.radians(h)))
        m["robots"].append({"name": n, "start": [round(st[0], 1), round(st[1], 1), round(h, 1)]})
        m["tasks"][n] = {"visit": [{"spot": q} for q in (far[s], s, far[s], s)]}
        m["lead_in"][n] = [round(p[0], 1), round(p[1], 1)]
    return m


def base_map(rect, notes, parked_obs, cms, sep=None):
    pl = {"cruise_cms": float(cms)}
    if sep is not None:
        pl["separation_cm"] = float(sep)
    return {"format": "alvik-fleet-map", "version": 1, "notes": notes,
            "floor": {"x_min": rect[0], "y_min": rect[1], "x_max": rect[2], "y_max": rect[3]},
            "sides": {"x_min": "open", "x_max": "open", "y_min": "open", "y_max": "open"},
            "robot": {"length_cm": 9.5, "width_cm": 9.5, "front_offset_cm": 4.75},
            "obstacles": [{"id": "parked-%s" % n, "shape": "circle", "center": [round(x, 1), round(y, 1)],
                           "radius": OBSTACLE_R_CM, "source": "camera", "note": "%s, parked" % n}
                          for n, (x, y) in parked_obs.items()],
            "mission": {"name": "ladder", "planner": pl}}


# ---------------------------------------------------------------------------------------------- the ladder
class Ladder:
    def __init__(self, a):
        self.a = a
        self.day = dt.date.today().strftime("%Y%m%d")
        self.dir = a.dir or os.path.join(REPO, "logs", "%s-ladder%s" % (self.day, "-dryrun" if a.dry else ""))
        os.makedirs(self.dir, exist_ok=True)
        self.state_path = os.path.join(self.dir, "state.json")
        self.st = self.load()
        self.eye = None
        self.bench = None
        self.sim = None
        self.keeper = None
        self.side_stream, self.side_calib = None, None
        if a.dry and getattr(a, "what", "run") not in ("status", "stop", "reset"):
            self.dry_board()
        elif a.dry:
            self.ips, self.stream, self.calib = [], "", ""
        else:
            self.ips = a.robot
            self.stream = a.stream
            self.calib = a.calib
            if a.side_calib:
                self.side_stream, self.side_calib = a.side_stream, a.side_calib
        self.rect = tuple(self.st.get("rect") or site_board() or (0.0, 0.0, 122.0, 122.0))

    # -- state ----------------------------------------------------------------------------------------
    def load(self):
        if os.path.exists(self.state_path):
            with open(self.state_path) as f:
                return json.load(f)
        return {"passed": {}, "results": {}, "robots": {}, "kept_out": {}, "rect": [0.0, 0.0, 122.0, 122.0]}

    def save(self):
        tmp = self.state_path + ".tmp"
        with open(tmp, "w") as f:
            json.dump(self.st, f, indent=1)
        os.replace(tmp, self.state_path)

    def pos(self, n):
        r = self.st["robots"].get(n) or {}
        return (r["x"], r["y"]) if "x" in r else None

    def heading(self, n):
        r = self.st["robots"].get(n) or {}
        return r.get("h")

    def set_pose(self, n, x, y, h=None, how=None):
        r = self.st["robots"].setdefault(n, {})
        r.update(x=round(x, 2), y=round(y, 2), t=round(time.time(), 1))
        if h is not None:
            r.update(h=round(wrap180(h), 2), h_how=how, h_t=round(time.time(), 1))
        self.save()

    def named(self):
        """(e34, MIRLT_NAMED_ROBOTS; 14 Dec: a Right-alone run waited a whole 10-min check-in for Left and Center,
        switched off) The robots this run was told to use (--robots, from `robots=...` or the site's list), or None
        (the switch off, or none given: every robot heard, as before)."""
        if not SG_L.flag("MIRLT_NAMED_ROBOTS"):
            return None
        v = getattr(self.a, "robots", None)
        if not v:
            return None
        out = [q.strip() for q in str(v).split(",") if q.strip()]
        return out or None

    def keep_out(self, n, why):
        self.st["kept_out"][n] = why
        self.save()

    def kept_out_words(self):
        """(e26d) One line per robot kept out: "Center kept out (tilted 88.7 deg while level: switch it off and on flat
        on the board)"; the free roam writes them into state.json and freeroam-status shows them."""
        return ["%s kept out (%s)" % (n, why) for n, why in self.st["kept_out"].items()]

    def active(self, need=None):
        names = sorted(self.st["robots"], key=lambda n: PREFER.index(n) if n in PREFER else 9)
        out = [n for n in names if n not in self.st["kept_out"]]
        if need:
            out = [n for n in out if self.st["passed"].get("%s:%s" % (need, n))]
        return out

    # -- the dry board ----------------------------------------------------------------------------------
    def dry_board(self):
        """The simulator as the board: three robots at random spots and headings (30 cm in, 40 cm apart), Center's
        turns --turn-err off; it keeps running between steps (fleet_sim --persist) until `ladder.py stop`."""
        sd = os.path.join(getattr(self.a, "sim_from", "") or self.dir, "sim")
        os.makedirs(sd, exist_ok=True)
        self.ips = ["127.0.0.2", "127.0.0.3", "127.0.0.4"]
        self.stream = "127.0.0.1:8765"
        self.calib = os.path.join(sd, "table_camera.json")
        self.side_calib_dry = os.path.join(sd, "side_camera.json")
        if not self.a.sim_no_side:
            self.side_stream, self.side_calib = "127.0.0.1:8766", self.side_calib_dry
        pidf = os.path.join(sd, "pid")
        if os.path.exists(pidf):
            try:
                os.kill(int(open(pidf).read()), 0)
                return
            except (OSError, ValueError):
                pass
        if getattr(self.a, "sim_from", ""):
            raise LadderStop("--sim-from %s: no simulated board is running there" % self.a.sim_from)
        rng = random.Random(self.a.seed)
        names = ["Left", "Center", "Right"]
        while True:
            pts = [(rng.uniform(30, 92), rng.uniform(30, 92)) for _ in names]
            if all(math.dist(pts[i], pts[j]) >= 40 for i in range(3) for j in range(i + 1, 3)):
                break
        starts = {n: [round(p[0], 1), round(p[1], 1), round(rng.uniform(-180, 180), 1)] for n, p in zip(names, pts)}
        for pl in getattr(self.a, "sim_place", None) or []:      # --sim-place Right=107,61,0
            nm, _, v = pl.partition("=")
            starts[nm] = [float(x) for x in v.split(",")[:3]]
        m = base_map((0, 0, 122, 122), "remote ladder dry board", {}, NORMAL_CMS)
        m["robots"] = [{"name": n, "start": starts[n]} for n in names]
        mp, sp = os.path.join(sd, "board_map.json"), os.path.join(sd, "starts.json")
        json.dump(m, open(mp, "w"), indent=1)
        json.dump(starts, open(sp, "w"), indent=1)
        if os.path.exists(self.calib):
            os.remove(self.calib)
        cmd = ["nice", "-n", "10", PY, os.path.join(TOOLS, "sim", "fleet_sim.py"), "--map", mp, "--starts", sp,
               "--out", sd, "--seed", str(self.a.seed), "--fix-hz", "0", "--serve-live", "8765",
               "--live-calib-out", self.calib, "--persist", "--max-s", "5400", "--quiet"]
        if not self.a.sim_calibrated:
            cmd.append("--uncalibrated")           # as switched on: L1 must calibrate them
        if not self.a.sim_no_side:
            cmd += ["--live-side", "8766", "--live-side-calib-out", self.side_calib_dry]
        if self.a.sim_washout:
            cmd.append("--live-washout")
        if getattr(self.a, "sim_side_bias", "") and not self.a.sim_no_side:
            cmd += ["--live-side-bias=" + self.a.sim_side_bias]     # the side camera reads every robot this far off
        for te in self.a.turn_err:
            cmd += ["--turn-err", te]
        p = subprocess.Popen(cmd, stdout=open(os.path.join(sd, "sim_stdout.txt"), "a"), stderr=subprocess.STDOUT,
                             start_new_session=True)
        open(pidf, "w").write(str(p.pid))
        self.st["dry"] = dict(starts=starts, turn_err=self.a.turn_err, seed=self.a.seed)
        self.save()
        say("Dry run: the simulated board is up (robots at %s; turns off: %s)" % (
            ", ".join("%s (%.0f, %.0f, %.0f deg)" % (n, *s) for n, s in starts.items()), ", ".join(self.a.turn_err) or "none"))
        t0 = time.time()
        while not os.path.exists(self.calib) and time.time() - t0 < 30:
            time.sleep(0.3)
        time.sleep(1.0)

    def stop_dry(self):
        pidf = os.path.join(self.dir, "sim", "pid")
        if os.path.exists(pidf):
            try:
                os.killpg(int(open(pidf).read()), signal.SIGTERM)
            except (OSError, ValueError):
                pass
            os.remove(pidf)
            time.sleep(2.0)

    # -- links -----------------------------------------------------------------------------------------
    def need_bench(self, sub):
        if self.bench is None:
            self.bench = Bench(self.ips, sub)
            nm_ = self.named() if hasattr(self, "named") else None
            if nm_ and not self.ips:
                # (e34) a site with no fixed addresses (table8: robots found by their hello): wait for the named ones
                self.bench.wait(lambda: set(nm_) <= set(self.bench.robots()), 10)
            else:
                self.bench.wait(lambda: len(self.bench.robots()) >= len(self.ips), 10)
            self.wake_missing()
            for n in self.bench.robots():           # the edge guard: not kept over a power-off, so every time
                # (the simulator's robots have no real gyro under-read: dry runs keep factory values)
                for c in SAFE + ([] if getattr(self.a, "dry", False) else corrections_cmds(n)):
                    self.bench.send(n, c)
                    time.sleep(0.02)
            time.sleep(0.3)
        return self.bench

    def wake_missing(self):
        """(e29b, the home run of 10 Dec 13:53: "Robots heard: none" — the robots were asleep from the idle sleeper 10 min
        after the 13:12 run, and L0 waited only 10 s and stopped the start) Robots not heard yet may be asleep: wake them
        through one whole check-in (wake_robots.Waker, as freeroam's own start and missions do). MIRLT_WAKE_AT_START=0:
        the 10 s wait only. Dry runs: their simulated robots are always awake."""
        if os.environ.get("MIRLT_WAKE_AT_START", "1") == "0" or getattr(self.a, "dry", False):
            return
        names = [n.strip() for n in str(getattr(self.a, "robots", None) or "Left,Center,Right").split(",") if n.strip()]
        if (self.ips and len(self.bench.robots()) >= len(self.ips)) or set(names) <= set(self.bench.robots()):
            return              # (e34) with no fixed addresses (table8) only the named robots being heard ends it
        try:
            import wake_robots as WR
            w = WR.Waker(self.bench.link, names, list(self.ips or ()), say=say,
                         status_path=os.path.join(self.a.dir, "wake.json") if getattr(self.a, "dir", None) else None)
            say("Not heard yet: %s. Asleep? Waking them (up to one check-in) ..." % ", ".join(
                sorted(set(names) - set(self.bench.robots()))))
            while not w.done() and not w.expired():
                w.step()
                time.sleep(0.3)
            w.step()                                # `wake` by name to every robot heard (it stays awake)
            say("Heard after waking: %s" % (", ".join(sorted(self.bench.robots())) or "none"))
        except Exception as e:      # noqa: BLE001  (waking must never stop the start; L0 then says who is missing)
            say("  (waking not done: %s)" % e)

    def drop_bench(self):
        if self.keeper is not None:
            self.keeper.stop()
            self.keeper = None
        if self.bench is not None:
            self.bench.close()
            self.bench = None
            time.sleep(0.5)

    def need_eye(self):
        if self.eye is None:
            self.eye = Eye(self.stream, self.calib, self.rect, side_stream=self.side_stream,
                           side_calib=self.side_calib, lights=not self.a.no_lights)
            kb = self.kept_bias()
            if kb is not None and self.eye.side_cam is not None:
                self.eye.side_bias = kb             # this session's learned offset, not the file's (note_bias)
            self.eye.facing_on = not getattr(self.a, "no_facing", False)
            t0 = time.time()
            while (self.eye.n < 5 or (self.eye.side_cam is not None and self.eye.side_n < 5)) and time.time() - t0 < 15:
                time.sleep(0.2)
            if self.eye.n < 5:
                raise LadderStop("No pictures from the overhead camera (%s). Is the recorder running? "
                                 "(./run-fleet-pi.sh rec)" % self.stream)
            if self.eye.side_cam is not None and self.eye.side_n < 5:
                say("  NOTE: no pictures from the side camera (%s): following with the overhead camera alone."
                    % self.side_stream)
            if not self.a.no_lights and self.bench is not None and self.keeper is None:
                self.keeper = LightsKeeper(self.bench, self.bench.robots())
                self.keeper.start()
        return self.eye

    def drop_eye(self):
        if self.keeper is not None:
            self.keeper.stop()
            self.keeper = None
        if self.eye is not None:
            self.note_bias()
            self.eye.close()
            self.eye = None

    def note_bias(self):
        """The side camera's offset the eye has learned, kept (state.json "side_bias") for the next eye and handed to
        the camera bridge of every drive (run_planned). 29 Oct night: the offset was 4-8 cm (09:22 that day: 1.4 cm
        median); each new tracker started from the calibration file's (0, 0) and learned it again only while both
        cameras saw a robot standing still, so a robot only the side camera saw was put 4-6 cm off: four start-ups
        refused, the two cameras "disagreeing" by 6.6 cm (no fix at all), a 10 cm crawl read as 14.3 cm."""
        eye = self.eye
        try:
            b = eye.learned_bias() if eye is not None else None
        except Exception:          # noqa: BLE001  (a note only)
            b = None
        if b is None:
            return None
        self.st["side_bias"] = dict(x=round(b[0], 2), y=round(b[1], 2), t=round(time.time(), 1))
        eye.side_bias = (b[0], b[1])
        self.save()
        return b

    def kept_bias(self):
        """The side camera's offset kept from this session's trackers (note_bias), or None."""
        sb = (getattr(self, "st", None) or {}).get("side_bias")
        if not sb or sb.get("x") is None:
            return None
        return float(sb["x"]), float(sb["y"])

    def sub(self, step):
        d = os.path.join(self.dir, time.strftime("%H%M%S") + "-" + step)
        os.makedirs(d, exist_ok=True)
        return d

    # -- where is everyone ------------------------------------------------------------------------------
    def find_all(self, sub, names=None):
        """Every robot by its lights (nothing moves), then the tracker on all of them. Returns {name: (x, y)}."""
        bench, eye = self.need_bench(sub), self.need_eye()
        names = names or sorted(bench.robots(), key=lambda n: PREFER.index(n) if n in PREFER else 9)
        found, lights = {}, {}
        for n in names:
            q = eye.find_lights(bench, n, others=list(lights.values()), keeper=self.keeper)
            if q is None:
                say("  %s: its lights were not seen anywhere on the board." % n)
                continue
            lights[n] = q
        eye.log_to(sub)
        eye.start_tracking(lights)
        if eye.trk.side is not None and eye.trk.side_gain > 1.0:
            say("  side camera picture is dark (mean %.0f of 255): brightened %.1fx for tracking"
                % (eye.trk.side_mean, eye.trk.side_gain))
        for n, q in lights.items():
            p = eye.still(n, timeout=4.0, body_only=True)
            if p is None and eye.still_why:
                say("  %s: %s" % (n, eye.still_why))
            if p is None and SG_L.flag("MIRLT_LIGHT_DEGRADE"):
                # (e34; 14 Dec 13:48: both cameras saw Right's body but disagreed in the bright room (overhead 16 grey
                # levels from the board), L1 kept the only robot out and the run ended "No robot passed L1") a robot
                # whose lights are seen is NOT kept out: it runs on the camera's lights or whichever camera has it,
                # its heading unknown until its first move, with a warning; observe, then trust
                p2 = eye.still(n, timeout=2.0, body_only=False)
                src = "the camera's other sightings (lights, one camera)" if p2 is not None else "its lights"
                p = p2 if p2 is not None else (float(q[0]), float(q[1]))
                why_ = eye.why_unseen(n)
                say("  %s: WARNING: its body is hard to see (too little contrast with the board, or the two cameras "
                    "disagree: %s). It is NOT kept out: it runs on %s at (%.1f, %.1f), its heading found by its first "
                    "move. Less light on the table (or a darker mat) would make it surer." % (n, why_, src, p[0], p[1]))
                self.st.setdefault("light_only", {})[n] = dict(t=round(time.time(), 1), how=src, why=why_)
                try:
                    import notify as NT
                    NT.push("Low contrast: %s runs on its lights" % n, "%s: body hard to see (%s); it runs on %s."
                            % (n, why_, src), tag="lighting")
                except Exception:  # noqa: BLE001
                    pass
                found[n] = p
                r = self.st["robots"].setdefault(n, {})
                r.update(x=round(p[0], 2), y=round(p[1], 2), t=round(time.time(), 1), body_unseen=True)
                h_, how_ = self.facing_heading(n, None, eye.facing.get(n))
                if h_ is None:
                    r.pop("h", None)
                else:
                    r.update(h=round(wrap180(h_), 2), h_how=how_, h_t=round(time.time(), 1))
                self.save()
                continue
            if p is None:
                # NEITHER camera sees its body (2026-10-27 11:20: the overhead alone could not, on the washed-out board;
                # the side camera now looks too): it cannot be followed, so it never moves today, but it is on every
                # map where its lights are, so the others go round it (OBSTACLE_R_CM covers the ~3 cm from its lights
                # to its middle)
                cams = "neither the overhead camera nor the side camera can" if eye.trk.side is not None else \
                    "the overhead camera cannot (the side camera is not in use: %s)" % eye.side_words
                say("  %s: its lights are at (%.1f, %.1f), but %s see its body there (too little contrast with the "
                    "board): kept out, parked there; the others go round it." % (n, q[0], q[1], cams))
                say("    why, camera by camera: %s" % eye.why_unseen(n))
                r = self.st["robots"].setdefault(n, {})
                r.update(x=round(q[0], 2), y=round(q[1], 2), t=round(time.time(), 1), body_unseen=True)
                r.pop("h", None)
                self.st["kept_out"].setdefault(n, "no camera can see its body (only its lights)")
                self.save()
                continue
            found[n] = p
            say("  %s: body seen by %s" % (n, {"both": "both cameras", "overhead": "the overhead camera",
                                               "side": "the side camera only"}.get(eye.seen_by(n), "a camera")))
            h = None
            old = self.st["robots"].get(n)
            if old and "h" in old and math.hypot(old["x"] - p[0], old["y"] - p[1]) < 2.5:
                h = old["h"]                    # it has not moved since its heading was measured
            elif old and old.get("h") is not None:
                # dropped (moved 2.5 cm or more by the camera: 29 Oct night, mostly the drive's end spot from the side
                # camera alone against the find step's from both): kept as a hint for which way its crawl goes
                note_hint(old, "the camera has it %.1f cm from where its heading was measured" % math.hypot(
                    old["x"] - p[0], old["y"] - p[1]))
            r = self.st["robots"].setdefault(n, {})
            r.update(x=round(p[0], 2), y=round(p[1], 2), t=round(time.time(), 1))
            r.pop("lights_dir", None)           # (the old guess: body middle -> lights; they sit across the middle)
            h, how = self.facing_heading(n, h, eye.facing.get(n))
            if h is None:
                r.pop("h", None)
                if how:
                    r["h_how"] = how
            elif how:
                r.update(h=round(wrap180(h), 2), h_how=how, h_t=round(time.time(), 1))
            self.save()
        for w in eye.tracking_words():
            say("  " + w)
        self.note_bias()
        return found

    def facing_heading(self, n, h, meas):
        """The facing check in the find step (facing.py, 2026-10-29: Center kept a heading 190 deg wrong for three
        drives on 28 Oct). Returns (heading to use or None, words for h_how or None).
        A kept heading the lights contradict (over FACING_DROP_DEG) is dropped: the next move starts with a heading
        crawl. No kept heading and a sure measure with the side camera in it (or both cameras within
        FACING_AGREE_DEG): the measured heading is used."""
        import facing as FC
        r = self.st["robots"].setdefault(n, {})
        if not meas:
            return h, None
        r["facing"] = meas.get("heading")
        r["facing_how"] = meas.get("how")
        r["facing_sure"] = bool(meas.get("sure"))
        r["facing_at"] = [r.get("x"), r.get("y")]       # where it stood (turn_from_edge: only while it is still there)
        fh = meas.get("heading")
        if fh is None:
            say("  %s: which way it faces is not known from its lights (%s)" % (n, meas.get("how")))
            return h, None
        if h is not None:
            d = abs(FC.wrap180(fh - h))
            if d > FACING_DROP_DEG:
                say("  %s: its lights say it faces %.0f deg, but the loop had %.0f deg (%.0f off): that heading is "
                    "dropped; it is measured again before it moves" % (n, fh, h, d))
                self.log_event("facing_disagrees", robot=n, facing=fh, kept=h)
                return None, "unknown: its lights said %.0f deg, the kept heading %.0f" % (fh, h)
            say("  %s faces %.0f deg by its lights (kept heading %.0f: agrees)" % (n, fh, h))
            return h, None
        cams = meas.get("cameras") or {}
        side_ok = (cams.get("side") or {}).get("heading") is not None
        tight = meas.get("spread") is not None and meas["spread"] <= FACING_AGREE_DEG
        if meas.get("sure") and (side_ok or tight):
            say("  %s faces %.0f deg by its lights (%s): used as its heading" % (n, fh, meas.get("how")))
            return fh, "its lights (facing check: %s)" % meas.get("how")
        say("  %s faces about %.0f deg by its lights (%s): not sure enough to drive by" % (n, fh, meas.get("how")))
        return None, None

    def log_event(self, kind, **kw):
        try:
            with open(os.path.join(self.dir, "facing_events.jsonl"), "a") as f:
                f.write(json.dumps(dict(kw, kind=kind, t=round(time.time(), 1))) + "\n")
        except (OSError, TypeError, ValueError):
            pass

    def lighting_check(self, sub, spots):
        """Before anything moves (Nick, 2026-10-28): does each camera see the robots against the board? lighting.py
        on the newest picture of each camera, at the robots' spots; plain words per camera, lighting.json in sub, and
        the recorder's exposure changes (its washout guard) so far. Says; never stops on its own (a robot neither
        camera sees is still kept out by find_all)."""
        eye = self.eye
        if eye is None or not spots:
            return None
        try:
            import lighting as LG
            out = []
            with eye.lock:
                o = list(eye.frames)[-1][0] if eye.frames else None
                sd = list(eye.side_frames)[-1][0] if eye.side_frames else None
            if o is not None:
                out.append(LG.measure(o, eye.cam, rect=self.rect, spots=spots, name="overhead"))
            if sd is not None and eye.side_cam is not None:
                out.append(LG.measure(sd, eye.side_cam, rect=self.rect, spots=spots, z=0.5 * eye.CAM.ROBOT_TOP_CM,
                                      name="side"))
            say("Lighting check (before anything moves):")
            for m in out:
                say("  %s%s" % ("" if m["verdict"] == "ok" else "WARNING: ", m["words"]))
            bad = [m for m in out if m["verdict"] != "ok"]
            if bad and SG_L.flag("MIRLT_LIGHT_DEGRADE"):
                # (e34; 14 Dec: the warning was one line among many, then L1 kept the only robot out) said plainly in a
                # box, pushed to the phone, and a short pause to read it before anything moves; the run goes on
                ok_ = [m["camera"] for m in out if m["verdict"] == "ok"]
                box = ["LIGHTING: %s" % "; ".join("%s camera %s (robots %s grey levels from the board, it needs about "
                                                   "%.0f)" % (m["camera"], m["verdict"], "?" if m["min_contrast"] is None
                                                              else "%.0f" % m["min_contrast"], LIGHT_OK_LEVEL)
                                                   for m in bad),
                       "What it means: the camera may lose a robot now and then, or not see its body at all.",
                       "The run GOES ON: a robot seen by its lights is not kept out; it is followed by %s." % (
                           "the %s camera and the lights" % " and ".join(ok_) if ok_ else "its lights"),
                       "To make it surer (now, or before the next run): less light on the table (turn the lamp over it "
                       "off or away, close the blinds), or a mat that differs more from the robots.",
                       "Press Ctrl+C in the next %d s to stop and fix the light first." % LIGHT_PAUSE_S]
                import textwrap as TW_
                box = [ln for x in box for ln in TW_.wrap(x, 96, subsequent_indent="  ")]
                w_ = max(len(x) for x in box)
                say("  +" + "-" * (w_ + 2) + "+")
                for x in box:
                    say("  | " + x.ljust(w_) + " |")
                say("  +" + "-" * (w_ + 2) + "+")
                try:
                    import notify as NT
                    NT.push("Lighting before the run", box[0], tag="lighting")
                except Exception:  # noqa: BLE001
                    pass
                if not getattr(self.a, "dry", False):
                    time.sleep(LIGHT_PAUSE_S)
            if out and all(m["verdict"] in ("washed out", "not found") for m in out):
                say("  Neither camera sees the robots well: expect robots kept out below. Fix the light, then run "
                    "this step again.")
            try:
                sys.path.insert(0, os.path.join(TOOLS, "pi"))
                import camrec as CR
                with open(CR.EXPOSURE_LOG) as f:
                    for ln in f.readlines()[-3:]:
                        say("  recorder: %s" % ln.strip().split(",", 1)[-1])
            except Exception:      # noqa: BLE001  (no exposure change logged)
                pass
            with open(os.path.join(sub, "lighting.json"), "w") as f:
                json.dump(out, f, indent=1)
            self.st["lighting"] = {m["camera"]: dict(verdict=m["verdict"], min_contrast=m["min_contrast"])
                                   for m in out}
            self.save()
            return out
        except Exception as e:      # noqa: BLE001  (a check must never stop the ladder)
            say("  (lighting check not done: %s)" % e)
            return None

    def others_of(self, n):
        return {m: self.pos(m) for m in self.st["robots"] if m != n and self.pos(m)}

    # ===================================================================================== the steps
    def L0(self, sub):
        bench = self.need_bench(sub)
        say("Robots heard: %s" % (", ".join(bench.robots()) or "none"))
        nm = self.named()
        not_named = [n for n in bench.robots() if nm is not None and n not in nm]
        if nm is not None:
            # (e34) only the named robots take part; one heard but not named is stopped (as every robot heard is) and,
            # if the camera finds it on the board, kept clear of as a parked robot: never driven
            missing = [n for n in nm if n not in bench.robots()]
            say("Robots named for this run: %s%s%s" % (", ".join(nm), "; heard but NOT named (left standing, never "
                                                       "driven): %s" % ", ".join(not_named) if not_named else "",
                                                       "; named but NOT heard (switched off?): %s: the run starts "
                                                       "without %s" % (", ".join(missing), "it" if len(missing) == 1
                                                                        else "them") if missing else ""))
        say("Battery floor: %s" % EC.battery_floor_words(MIN_BATTERY))
        for n in bench.robots():
            bench.send(n, "stop")
        time.sleep(0.8)
        for n in bench.robots():
            for c in SAFE + ["set e02_cms %.1f" % NORMAL_CMS]:
                bench.send(n, c)
                time.sleep(0.03)
            bench.send(n, "status")
        bench.wait(lambda: all(n in bench.fw for n in bench.robots()), 5)
        good = []
        for n in sorted(bench.robots(), key=lambda q: PREFER.index(q) if q in PREFER else 9):
            fw = bench.fw.get(n)
            if fw is None:
                say("  %s: did not say its firmware (status lost?)" % n)
                continue
            ok = fw[0] >= MIN_FIRMWARE and fw[1] >= MIN_BATTERY
            say("  %s: firmware %s, battery %d%%%s" % (n, fw[0], fw[1], "" if ok else (
                "  -> kept out: firmware older than %s" % MIN_FIRMWARE if fw[0] < MIN_FIRMWARE else
                "  -> kept out: battery under the %s floor" % EC.battery_floor_words(MIN_BATTERY))))
            if n in not_named:
                self.keep_out(n, "not named for this run (robots=%s): left standing" % ",".join(nm))
            elif ok:
                good.append(n)
            else:
                self.keep_out(n, "firmware %s, battery %d%%" % fw)
        eye = self.need_eye()
        fps = eye.rate(2.0)
        say("Overhead camera: %.0f pictures a second" % fps)
        if eye.side_cam is not None:
            say("Side camera: %.0f pictures a second (%s)" % (getattr(eye, "side_rate", 0.0), eye.side_words))
        else:
            say("Side camera: not used (%s)" % eye.side_words)
        if fps < 5:
            raise LadderStop("The camera sends only %.0f pictures a second (it needs 5+). Is the Pi too hot or busy? "
                             "Look at the recorder window (tmux attach -t fleet)." % fps)
        say("Finding each robot by its lights (nothing moves) ...")
        heard = sorted(bench.robots(), key=lambda q: PREFER.index(q) if q in PREFER else 9)
        found = self.find_all(sub, heard)        # every robot heard, kept out or not: the planner must know where
        self.lighting_check(sub, [self.pos(n) for n in heard if self.pos(n) is not None])
        ignore = [q.strip() for q in (self.a.ignore or "").split(",") if q.strip()]
        lost = [n for n in heard if self.pos(n) is None and n not in ignore and n not in not_named]
        for n in ignore:
            self.keep_out(n, "ignored: Nick says it is not on the board")
        if lost and SG_L.flag("MIRLT_L0_RETRY"):
            # (e31b, brief item 6: one robot not found by its lights stopped the whole start) look again, then start
            # with the robots found: the rest are kept out (said, pushed) and join when the camera finds them
            for k_ in range(L0_RETRIES):
                say("  not found yet: %s: looking again (%d of %d) ..." % (", ".join(lost), k_ + 1, L0_RETRIES))
                time.sleep(1.0)
                again = self.find_all(sub, lost)
                found.update(again)
                lost = [n for n in lost if self.pos(n) is None]
                if not lost:
                    break
            if lost:
                for n in lost:
                    self.keep_out(n, "not found by its lights (looked %d more times): the run starts without it"
                                  % L0_RETRIES)
                words = ("%s not found by %s lights after %d more looks: the run starts with %s" % (
                    " and ".join(lost), "its" if len(lost) == 1 else "their", L0_RETRIES,
                    ", ".join(n for n in good if n not in lost) or "no robot"))
                say("  " + words)
                try:
                    import notify as NT
                    NT.push("Start: robot not found", words, tag="start")
                except Exception:  # noqa: BLE001
                    pass
                lost = []
        if lost:
            for n in lost:
                self.keep_out(n, "not found by its lights")
            self.result("L0", False, "not found anywhere on the board: %s" % ", ".join(lost),
                        "the live picture (http://100.122.222.75:8000): is it on the board, are its lights on?",
                        "The planner would not know where %s is, so nothing moves. Run L0 again (./run-fleet-pi.sh L0). "
                        "If it is still not found and you are SURE it is not on the board: ./run-fleet-pi.sh L0 ignore "
                        "%s" % (" and ".join(lost), ",".join(lost)))
            return False
        res = {}
        for n in good:
            p = found.get(n)
            if p is None:
                res[n] = "kept out"          # lights only (body not seen) or ignored: kept out above
                continue
            ed = edge_dist(self.rect, *p)
            near = [(m, math.dist(p, q)) for m, q in found.items() if m != n and math.dist(p, q) < 30]
            why = ""
            # 2026-10-29 (calibration room): L0 keeps no robot out for being near an edge (was: under 25 cm). L1
            # calibrates it where it stands when it has room to spin (CALIB_EDGE_CM), else drives it to open space first
            # (compass check, crawl, slow drive); the DOE loop moves one under EDGE_REFUSE_CM in before it drives
            say("  %s at (%.1f, %.1f), %s%s" % (n, p[0], p[1], edge_words(self.rect, *p),
                                                 "  (no room to spin: L1 drives it to open space first)"
                                                 if ed < CALIB_EDGE_CM else
                                                 "  (room to calibrate; under %.0f cm it is moved in before it drives)"
                                                 % EDGE_REFUSE_CM if ed < EDGE_REFUSE_CM else ""))
            for m, d in near:
                say("  note: %s and %s are only %.0f cm apart (centres)" % (n, m, d))
            res[n] = "ok" if not why else "kept out"
            if not why:
                self.st["passed"]["L0:%s" % n] = round(time.time())
        self.save()
        ok = [n for n in res if res[n] == "ok"]
        self.result("L0", bool(ok), "found and fine: %s" % (", ".join(ok) or "none"),
                    "the robots' firmware lines above; the live picture (http://100.122.222.75:8000)",
                    "" if ok else "No robot can go on. Check they are switched on and on the board, then run L0 again.")
        return bool(ok)

    def health_check(self, sub, names):
        """(e31b, MIRLT_HEALTH_CHECK; the battery-out run: Center's right wheel failed at 22:27 and nothing said so) Before
        the run: each robot turns HEALTH_TURN_DEG on the spot each way (`turn`), its RAW wheel speeds read meanwhile: a
        wheel turning under the failed-wheel ratio (freeroam_core.WHEEL_DEAD_RATIO, derived) of the other's, or a turn
        that did not finish, is a problem; the battery against the floor; each camera's pictures a second. Every result
        into health.csv; a problem is said and pushed and that robot is kept out (parked where it stands). Returns
        [names that passed]. A robot that sent no wheel rows (older firmware or no RAW while idle) is passed with that
        said (its wheels are then checked during the run by the failed-wheel check)."""
        import freeroam_core as FC_
        bench = self.need_bench(sub)
        eye = self.need_eye()
        rows, ok = [], []
        fps = eye.rate(1.0)
        side_fps = getattr(eye, "side_rate", None) if eye.side_cam is not None else None
        for n in names:
            prob = []
            fw = bench.fw.get(n)
            bat = fw[1] if fw else None
            if bat is not None and bat <= MIN_BATTERY:
                prob.append("battery %d %% at or under the floor" % bat)
            shares = []
            if SG_L.value("MIRLT_HEALTH_WHEELS") == "dance":
                # (e32; 11 Dec 08:31: every `turn` below was refused before calibration) timed wheel moves
                prob += self.health_dance(bench, n, shares)
            for deg in ((HEALTH_TURN_DEG, -HEALTH_TURN_DEG) if SG_L.value("MIRLT_HEALTH_WHEELS") != "dance" else ()):
                t0 = time.time()
                res = bench.leg(n, "turn %.0f" % deg, 15.0)
                t1 = time.time()
                hist = [q for q in list(bench.wheel_hist.get(n, ())) if t0 <= q[0] <= t1]
                if res[0] not in ("done",):
                    # said, not a keep-out: a turn refused by its edge guard or a lost end is not a broken wheel
                    say("  health check: %s's turn of %+.0f deg ended '%s' (%s)" % (n, deg, res[0], res[4]))
                if len(hist) >= 5:
                    sl = sum(1 for q in hist if abs(q[1]) > 1.0) / len(hist)
                    sr = sum(1 for q in hist if abs(q[2]) > 1.0) / len(hist)
                    shares.append((deg, sl, sr, len(hist)))
                    hi, lo = max(sl, sr), min(sl, sr)
                    if hi >= FC_.WHEEL_MOVING_MIN and (lo / hi if hi else 1.0) <= FC_.WHEEL_DEAD_RATIO:
                        prob.append("its %s wheel did not turn on the %+.0f deg turn (%.0f %% against %.0f %%)" % (
                            "right" if sr < sl else "left", deg, 100 * lo, 100 * hi))
                    elif hi < FC_.WHEEL_MOVING_MIN and res[0] == "done":
                        prob.append("neither wheel turned on the %+.0f deg turn" % deg)
            row = dict(t=round(time.time(), 2), robot=n, battery=bat if bat is not None else "",
                       wheels=";".join(("%+.0f: L %.2f R %.2f (%d rows)" % q) if not isinstance(q[0], str) else
                                       ("%s: L %.2f R %.2f (%d rows)" % q) for q in shares) or "no wheel rows",
                       overhead_fps=round(fps, 1), side_fps=round(side_fps, 1) if side_fps is not None else "",
                       problems="; ".join(prob), ok=int(not prob))
            rows.append(row)
            if prob:
                words = "%s: %s. It stays out of this run (parked where it stands)." % (n, "; ".join(prob))
                say("  HEALTH CHECK: " + words)
                self.keep_out(n, "health check: " + "; ".join(prob))
                try:
                    import notify as NT
                    NT.push("Health check: %s" % n, words, tag="health")
                except Exception:  # noqa: BLE001
                    pass
            else:
                say("  health check: %s fine (%s)" % (n, row["wheels"]))
                ok.append(n)
        try:
            folder = getattr(self.a, "dir", None) or "."
            with open(os.path.join(folder, "health.csv"), "a", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
                if f.tell() == 0:
                    w.writeheader()
                w.writerows(rows)
        except (OSError, IndexError):
            pass
        return ok

    def health_dance(self, bench, n, shares):
        """(e32, MIRLT_HEALTH_WHEELS=dance) `run dance` (firmware dance.h: timed set_wheels_speed moves, accepted before
        any compass check) at HEALTH_DANCE_RPM for one dance (HEALTH_DANCE_S: a spin each way and wiggles), then `stop`.
        Its RAW wheel rows (signed rpm) judged by judge_dance. Returns [problems]; appends (phase, left share, right
        share, rows) to shares."""
        bench.send(n, "set dance_rpm %d" % HEALTH_DANCE_RPM)
        time.sleep(0.2)
        t0 = time.time()
        bench.send(n, "run dance")
        time.sleep(HEALTH_DANCE_S + HEALTH_DANCE_START_S)
        bench.send(n, "stop")
        time.sleep(0.6)
        bench.send(n, "set dance_rpm 30")             # the firmware's default back (RAM only: nothing was saved)
        hist = [q for q in list(bench.wheel_hist.get(n, ())) if q[0] >= t0]
        if len(hist) < 10:
            # (e32; Right alone, 11 Dec 12:40: e31c-2's check said "no wheel rows" and passed) the dance is a logged run:
            # no rows means its wheels were not checked at all, so it does not pass
            return ["no wheel rows came during the health dance (%d rows): its wheels were not checked (its RAW log "
                    "off? on the robot: set raw_hz 50; or the WiFi dropped them)" % len(hist)]
        return judge_dance(hist, shares)

    def L1(self, sub, names, force=None):
        """Calibrate each robot alone, or keep today's calibration (calib_room.decide). force: always a full one
        (default: --full)."""
        self.find_all(sub, names)
        force = bool(getattr(self.a, "full", False)) if force is None else force
        boots = self.need_bench(sub).boots(names)
        done, later = self.calibrate_each(sub, names, force, boots)
        if later:                               # blocked by a robot that may have moved away since: once more
            say("  once more, now the others have moved: %s" % ", ".join(later))
            self.find_all(sub)
            d2, _ = self.calibrate_each(sub, later, force, boots, defer=False)
            done += d2
        kept = [n for n in done if (self.st.get("calib") or {}).get(n, {}).get("how") == "kept"]
        self.result("L1", bool(done), "%scalibrated: %s%s" % (
                        "%d of %d " % (len(done), len(names)) if KEPT_OUT_LOUD else "", ", ".join(done) or "none",
                                                             " (kept from earlier today: %s)" % ", ".join(kept)
                                                             if kept else ""),
                    "the CALIB lines in %s; the live picture" % sub,
                    "" if done else "No robot calibrated. Look at the reasons above: a robot without room cannot be "
                                    "moved to where it has room today.")
        return bool(done)

    def calibrate_each(self, sub, names, force, boots, defer=True):
        """calibrate_one on each; ([calibrated], [put off: its way to open space was blocked by another robot]).
        defer: a robot whose crawl or drive to open space another robot blocked is tried again after the rest."""
        done, later = [], []
        for n in names:
            r = self.calibrate_one(sub, n, force=force, boot=boots.get(n), defer=defer)
            if r == "later":
                later.append(n)
            elif r:
                done.append(n)
        return done, later

    def day_record(self):
        return CR.day_state(dry=bool(getattr(self.a, "dry", False)), path=getattr(self.a, "day_state", None) or None)

    ROLL_HEADING_MIN_CM = 6.0   # chosen: as a heading crawl's (0.6 x CRAWL_CM). DOE note: from the calibration runs,
    ROLL_WINDOW_S = 14.0        # the roll heading against the next crawl's; window: the turn, the roll and back
                                # (15 cm at the library's speed, 1 s stills) end within ~12 s of RUNEND (+1 s settle)

    def roll_heading(self, n, q, t_end, lk):
        """The heading the robot faces after its calibration (it turned to its roll heading and rolled out and back
        along it): the line through the camera's spots in the roll's last ROLL_WINDOW_S, pointing from where it stands
        to the spot furthest out. (deg, cm out) or None (no roll, too short, or not seen)."""
        try:
            if not t_end or not lk or float(lk.get("roll_cm") or 0.0) < self.ROLL_HEADING_MIN_CM:
                return None
            pts = self.eye.trk.history(n, t_end - self.ROLL_WINDOW_S, t_end)
            if len(pts) < 8:
                return None
            tip = max(pts, key=lambda r: math.hypot(r[1] - q[0], r[2] - q[1]))
            out = math.hypot(tip[1] - q[0], tip[2] - q[1])
            if out < self.ROLL_HEADING_MIN_CM or out > float(lk["roll_cm"]) * 1.5 + 3.0:
                return None
            h = line_fit_heading(pts, q, (tip[1], tip[2]))
            return None if h is None else (wrap180(h), out)
        except Exception:     # noqa: BLE001  (a heading is a bonus: the crawl measures it otherwise)
            return None

    def recal_after_quick_check(self, sub, n):
        """The quick check (its first turn check after a KEPT calibration) failed: calibrate it fully once, now.
        True: calibrated again (check it again)."""
        rec = (self.st.get("calib") or {}).get(n) or {}
        if rec.get("how") != "kept" or rec.get("recal"):
            return False
        say("  %s: its turn check failed with the calibration kept from earlier today: the quick check says "
            "calibrate it fully, now, then check its turns again." % n)
        rec["recal"] = round(time.time())
        self.save()
        ok = self.calibrate_one(sub, n, force=True)
        if ok:
            self.st["calib"][n]["recal"] = rec["recal"]
            self.save()
        return ok

    # a robot without room to spin is driven to open space first (2026-10-29: Right kept out all of the 09:22 run at
    # 27 cm from x = 122 under the old 30 cm rule; under the new 12 cm one it would still be kept out nearer the edge)
    OPEN_EDGE_CM = 32.0     # chosen: as the DOE loop's ROOM_TARGET_CM (7 cm past the 25 cm drive rule, so camera wobble
    OPEN_ROBOT_CM = 38.0    # does not bring it back under); robots: its ROOM_TARGET_ROBOT_CM. DOE note: as there
    COMPASS_ONLY = ["set calib_spin_deg 0", "set calib_roll_cm 0", "set calib_roll_min_cm 99"]   # e02.py's own way:
    COMPASS_BACK = ["set calib_spin_deg 720", "set calib_roll_cm 15", "set calib_roll_min_cm 5"]  # the wiggle alone;
    #                                                                       then back to the firmware's defaults

    def open_spot(self, n, p):
        """The nearest spot OPEN_EDGE_CM from every edge and OPEN_ROBOT_CM from every other robot (a slight pull to the
        board's middle), or None."""
        others = [q for q in self.others_of(n).values() if q is not None]
        mid = ((self.rect[0] + self.rect[2]) / 2.0, (self.rect[1] + self.rect[3]) / 2.0)
        best = None
        for x in np.arange(self.rect[0] + self.OPEN_EDGE_CM, self.rect[2] - self.OPEN_EDGE_CM + 0.01, 2.0):
            for y in np.arange(self.rect[1] + self.OPEN_EDGE_CM, self.rect[3] - self.OPEN_EDGE_CM + 0.01, 2.0):
                q = (float(x), float(y))
                if any(math.dist(q, o) < self.OPEN_ROBOT_CM for o in others):
                    continue
                sc = math.dist(p, q) + 0.1 * math.dist(q, mid)
                if best is None or sc < best[0]:
                    best = (sc, q)
        return None if best is None else best[1]

    def compass_only(self, sub, n):
        """The calibration with no spin and no roll: the compass wiggle alone (a few degrees each way on the spot), so
        the robot may drive. True when it ended done (or limited)."""
        bench = self.need_bench(sub)
        for c in self.COMPASS_ONLY:
            bench.send(n, c)
            time.sleep(0.05)
        bench.runend.pop(n, None)
        bench.calib_look.pop(n, None)
        bench.send(n, "calibrate")
        fin = bench.wait(lambda: n in bench.runend and bench.runend[n][0] == "calib", 60)
        for c in self.COMPASS_BACK:
            bench.send(n, c)
            time.sleep(0.05)
        import session_checks as SC
        oc = SC.calib_outcome(bench.runend[n][1] if fin else None, bench.calib_look.get(n))
        return fin and oc != SC.CALIB_FAILED

    def calibrate_in_open_space(self, sub, n, boot, why, defer=False):
        """No room to spin where it stands: the compass check alone, a heading crawl, a slow planned drive to open
        space with camera fixes, then the full calibration there. True: calibrated."""
        p = self.pos(n)
        q = self.open_spot(n, p)
        if q is None:
            say("  %s: no room to calibrate where it stands (%s), and no open spot %.0f cm from every edge and %.0f cm "
                "from the others to drive it to. Kept out." % (n, why, self.OPEN_EDGE_CM, self.OPEN_ROBOT_CM))
            self.keep_out(n, "no room to calibrate (%s) and no open spot to drive to" % why)
            return False
        say("  %s: no room to calibrate where it stands (%s). It is driven to open space first: (1) the compass check "
            "alone, a small wiggle on the spot (no spin, no roll), so it may drive; (2) a short crawl so the camera "
            "knows which way it faces; (3) a slow drive to (%.0f, %.0f); (4) the full calibration there."
            % (n, why, q[0], q[1]))
        if not self.compass_only(sub, n):
            self.keep_out(n, "no room to calibrate (%s), and its compass check did not finish" % why)
            return False
        say("    compass check done")
        try:
            if self.heading(n) is None:
                q0 = self.eye.still(n) or p
                h, _ = self.crawl(n, q0, None, **self.hint_for(n, q0))
                p2 = self.eye.still(n) or p
                self.set_pose(n, p2[0], p2[1], h, "crawl (to open space)")
                say("    heading %.1f deg (camera)" % h)
            mid = ((self.rect[0] + self.rect[2]) / 2.0, (self.rect[1] + self.rect[3]) / 2.0)
            th = math.degrees(math.atan2(mid[1] - q[1], mid[0] - q[0])) if math.dist(q, mid) > 1.0 else \
                math.degrees(math.atan2(q[1] - p[1], q[0] - p[0]))
            ends = self.drive_to(sub, "open-space-%s" % n, {n: (q[0], q[1], th)}, cms=SLOW_CMS)
        except LadderStop as e:
            self.forget_heading(n, "the drive to open space did not finish")
            if defer and "obstacle" in str(e):
                say("    %s: its way out is blocked (%s): tried again after the others have calibrated or moved"
                    % (n, e))
                return "later"
            say("    %s: the move to open space did not finish: %s. Kept out." % (n, e))
            self.keep_out(n, "no room to calibrate (%s); the drive to open space did not finish: %s" % (why, e))
            return False
        e = ends.get(n) or {}
        say("    %s is in open space at (%.1f, %.1f): calibrating it there" % (n, e.get("x", q[0]), e.get("y", q[1])))
        self.find_all(sub)                       # (the drive closed the camera and the robots' link: look again)
        return self.calibrate_one(sub, n, force=True, boot=boot, moved=True)

    def relevel(self, bench, n, wait_s=3.0):
        """(e26d) Firmware 2026-12-05e26d: `level` makes the robot take its level again (it refuses unless it stands
        still within LEVEL_MAX_DEG of gravity). True when it answered "level taken"."""
        t0 = time.time()
        bench.send(n, "level")

        def ans():
            with bench.lock:
                return [m for (t, nm, m) in bench.msgs if nm == n and t >= t0 and "level " in m and
                        ("taken" in m or "refused" in m)]
        bench.wait(lambda: bool(ans()), wait_s)
        a = ans()
        if a:
            say("    %s: %s" % (n, a[-1]))
        return bool(a) and "taken" in a[-1]

    def calibrate_one(self, sub, n, force=False, boot=None, moved=False, defer=False, relevel_tried=False):
        """One robot: keep today's calibration, or calibrate fully with its roll capped towards open space
        (calib_room.py); a robot without room to spin is driven to open space first (once). True: it is calibrated
        (passed L1:n). Says every step in plain words."""
        bench, eye = self.need_bench(sub), self.need_eye()
        p = self.pos(n)
        if p is None:
            self.keep_out(n, "not on the camera: cannot check its room to calibrate")
            return False
        if boot is None:
            boot = bench.boots([n]).get(n)
        others = self.others_of(n)
        day = self.day_record()
        how, words = CR.decide(n, boot, day, force)
        rec = self.st.setdefault("calib", {})
        if how == "keep":                       # (a kept calibration needs no room: nothing moves)
            say("  %s: %s" % (n, words))
            r = day.robot(n)
            rec[n] = dict(how="kept", boot=boot, t=r.get("calibrated_t"), kept_t=round(time.time()))
            self.st["passed"]["L1:%s" % n] = round(time.time())
            self.save()
            return True
        ok, why = CR.spin_room(p, self.rect, others)
        if not ok:
            if moved:
                say("  %s: still no room to calibrate after its drive (%s). Kept out." % (n, why))
                self.keep_out(n, "no room to calibrate even after the drive to open space: " + why)
                return False
            return self.calibrate_in_open_space(sub, n, boot, why, defer=defer)
        say("  %s: %s" % (n, "in open space now: full calibration (about 65 s)" if moved else words))
        h = self.heading(n)
        hw = ((self.st["robots"].get(n) or {}).get("h_how") or "").lower()
        unc = CR.HEADING_UNC_LOOSE_DEG if ("lights" in hw or "facing" in hw) else CR.HEADING_UNC_DEG
        cp = CR.caps(p, h, self.rect, fixed=[q for q in others.values() if q is not None], unc=unc)
        say("    room to roll (camera: (%.1f, %.1f), %s; heading %s): %s" % (
            p[0], p[1], edge_words(self.rect, *p), "not known" if h is None else "%.0f deg (%s)" % (h, hw or "?"),
            CR.caps_words(cp, h, unc)))
        bench.send(n, CR.caps_cmd(cp))
        time.sleep(0.15)
        say("    calibrating alone (about 65 s) ...")
        t0 = time.time()
        bench.runend.pop(n, None)
        bench.calib_look.pop(n, None)
        bench.send(n, "calibrate")
        fin = bench.wait(lambda: n in bench.runend and bench.runend[n][0] == "calib", 120)
        import session_checks as SC
        le = bench.runend.get(n)
        lk = bench.calib_look.get(n)
        oc = SC.calib_outcome(le[1] if fin else None, lk)
        q = eye.still(n, timeout=6.0)
        if q is None:
            lq = eye.find_lights(bench, n, others=list(others.values()))
            if lq is not None:
                eye.trk.add(n, *lq)
                q = eye.still(n, timeout=4.0)
        if q is not None:
            self.set_pose(n, *q)
            self.st["robots"][n].pop("h", None)       # it turned to its roll heading: its heading is not known now
            hr = self.roll_heading(n, q, fin and bench.runend[n][2], lk)
            if hr is not None:                        # ... unless the camera watched it roll: it faces that way now
                self.set_pose(n, q[0], q[1], hr[0], "calibration roll (camera, %.0f cm)" % hr[1])
                say("    the camera watched its %.0f cm roll: it now faces %.0f deg (%s on the board)" % (
                    hr[1], hr[0], CR.compass_words(hr[0])))
        moved = math.dist(p, q) if q else None
        txt = SC.calib_outcome_text(le[1], lk) if fin else "no end record in 120 s"
        say("    %s: %s in %.0f s; the camera has it %s" % (
            n, txt, time.time() - t0, "at (%.1f, %.1f), %.1f cm from where it started" % (q[0], q[1], moved)
            if q else "nowhere (lost)"))
        if lk and lk.get("roll_cm") is not None:
            rolled = float(lk.get("roll_cm") or 0.0)
            hd = lk.get("heading_deg")
            if rolled > 0:
                say("    its roll: %.1f cm at %+.0f deg from where it faced%s" % (
                    rolled, hd or 0.0, "" if h is None else ", %s on the board" % CR.compass_words(h + (hd or 0.0))))
            else:
                say("    its roll: skipped (no direction had room for %.0f cm): calibrated, limited" % CR.ROLL_MIN_CM)
        if oc == SC.CALIB_FAILED and BAD_LEVEL_MODE == "relevel":
            # (e26d, MIRLT_BAD_LEVEL; 5 Dec: Center "stopped:tilted 88.7 deg" while its accelerometer read 2 deg)
            raw = (bench.raw_last.get(n) or (0.0, None))[1]
            bl = bad_level(le[1] if fin else None, raw)
            if bl is not None:
                fwv = (bench.fw.get(n) or ("", 0))[0]
                say("    %s: %s" % (n, bl["words"]))
                if fwv >= LEVEL_FW and not relevel_tried:
                    if self.relevel(bench, n):
                        say("    %s took its level again: calibrating once more" % n)
                        return self.calibrate_one(sub, n, force=force, boot=boot, moved=moved, defer=defer,
                                                  relevel_tried=True)
                self.keep_out(n, "tilted %.1f deg while level: switch it off and on flat on the board%s" % (
                    bl["tilt"], "" if fwv >= LEVEL_FW else ", or flash firmware %s (it can take its level again "
                    "on the Pi's word)" % LEVEL_FW))
                return False
        if oc == SC.CALIB_FAILED or q is None or edge_dist(self.rect, *q) < CALIB_EDGE_CM:
            self.keep_out(n, "calibration: %s" % (txt if oc == SC.CALIB_FAILED else "camera lost it or it is "
                                                  "now too near an edge"))
            return False
        self.st["passed"]["L1:%s" % n] = round(time.time())
        rec[n] = dict(how="full", boot=boot, t=round(time.time()), caps=cp, roll=lk)
        self.save()
        if boot:
            try:
                day.note_calibrated(n, boot)
                day.save()
                say("    noted: %s calibrated today at %s, boot %s (kept on this power-on until a restart)" % (
                    n, time.strftime("%H:%M"), boot))
            except OSError as e:
                say("    (today's calibration record not written: %s)" % e)
        return True

    # -- L2: the turn check --------------------------------------------------------------------------
    def crawl_sign(self, n, p0, h, spread):
        """Which way a crawl goes (1 forwards first, -1 backwards first) for a robot at p0 facing about h (+-spread
        deg), or raises LadderStop (no room either way). A way is fine when, at the heading's either end and middle,
        its 10 cm tip stays CRAWL_MIN_EDGE_CM + 12 cm from every other robot's middle and EITHER ROBOT_BORDER_IN_CM +
        CRAWL_BORDER_MARGIN_CM from every edge (outside the robot's own virtual border, which stays on after a DOE drive
        at 19.5 cm) OR it comes no more than CRAWL_ALONG_CM nearer the nearest edge (moving away from, or along, the
        border: the firmware lets that go, border.h) and stays CRAWL_MIN_EDGE_CM in. Forwards is preferred (the edge
        guard watches it); backwards is blind. 29 Oct 21:36 / 22:15: Center and Left crawled forwards into their own
        border with a heading the loop had (Center's was 3.5 deg, straight at x = 122) and were parked."""
        others = list(self.others_of(n).values())
        e0 = edge_dist(self.rect, *p0)
        need = ROBOT_BORDER_IN_CM + CRAWL_BORDER_MARGIN_CM

        def fine(sg):
            for a in (h - spread, h, h + spread):
                tip = (p0[0] + sg * CRAWL_CM * math.cos(math.radians(a)),
                       p0[1] + sg * CRAWL_CM * math.sin(math.radians(a)))
                e1 = edge_dist(self.rect, *tip)
                if not (e1 >= need or (e0 - e1 <= CRAWL_ALONG_CM and e1 >= CRAWL_MIN_EDGE_CM)):
                    return False
                if any(math.dist(tip, o) - 12.0 < CRAWL_MIN_EDGE_CM for o in others):
                    return False
            return True
        if fine(1):
            return 1
        if fine(-1):
            return -1
        # neither has the margin: the way whose tip stays outside the border itself at every heading in the spread
        # (the border cannot stop it there), the roomier one first. 29 Oct 22:12: Left's turn check crawled to 21.6 cm
        # from y = 0 and back, fine; with the margin alone that check could not have finished
        def worst(sg):
            out = []
            for a in (h - spread, h, h + spread):
                tip = (p0[0] + sg * CRAWL_CM * math.cos(math.radians(a)),
                       p0[1] + sg * CRAWL_CM * math.sin(math.radians(a)))
                if any(math.dist(tip, o) - 12.0 < CRAWL_MIN_EDGE_CM for o in others):
                    return -1e9
                out.append(edge_dist(self.rect, *tip))
            return min(out)
        best = max((1, -1), key=worst)
        if worst(best) >= ROBOT_BORDER_IN_CM + CRAWL_BORDER_EDGE_CM:
            return best
        return None

    def crawl_way(self, n, p0, h, spread, may_turn=True):
        """(sign, heading it faces then): crawl_sign, and when neither way is fine, a turn on the spot towards the
        board's middle first (a turn is never stopped by the border; it needs straighten.SPIN_EDGE_CM from every edge)
        when that leaves a fine way. Raises LadderStop when nothing does."""
        sg = self.crawl_sign(n, p0, h, spread)
        if sg is not None:
            return sg, h
        import straighten as STR
        mid = ((self.rect[0] + self.rect[2]) / 2.0, (self.rect[1] + self.rect[3]) / 2.0)
        want = math.degrees(math.atan2(mid[1] - p0[1], mid[0] - p0[0]))
        sg = self.crawl_sign(n, p0, want, spread) if may_turn and edge_dist(self.rect, *p0) >= STR.SPIN_EDGE_CM \
            else None
        if sg is None:
            raise LadderStop("%s has no room to crawl %.0f cm either way (%s; facing about %.0f deg): it needs moving "
                             "by hand" % (n, CRAWL_CM, edge_words(self.rect, *p0), h))
        turn = wrap180(want - h)
        say("    %s: facing about %.0f deg, a %.0f cm crawl either way would come too near an edge or its own virtual "
            "border: it turns %.0f deg on the spot towards the middle first" % (n, h, CRAWL_CM, turn))
        res = self.bench.leg(n, "turn %.1f" % turn, 20)
        if res[0] != "done":
            raise LadderStop("%s's turn towards the middle did not finish: %s (%s)" % (n, res[0], res[4]))
        return sg, want

    def crawl(self, n, p0, h_known, retry=True, hint=None, may_turn=True, hint_spread=None, known_spread=None):
        """Out and back CRAWL_CM, the camera watching: (heading deg, details) or raises LadderStop.
        A distance off by more than 40 % is crawled AGAIN once before it counts (2026-10-28): the first crawl starts
        where the robot stood when tracking began, on floor that was filled in, and its outline there is a piece,
        off its middle. Replays of 27-28 Oct: first crawls read 12-18 cm on the overhead and 10-13 cm on the side for
        9.8 cm; later crawls of the same robots read 9.5-12.2 cm. The error says which camera(s) saw it
        (err.evidence: 'both' or one camera's name).
        hint (2026-10-30): a heading the loop had, or had until it was dropped, used ONLY to choose which way the crawl
        goes (crawl_sign) and, when it backs first, as the heading of the fix that gives a robot without a pose one
        (the firmware refuses a position-only fix then, and every blind back leg after the first)."""
        bench, eye = self.bench, self.eye
        sign = 1
        if h_known is None:
            h_known = self.turn_from_edge(n, p0)
        h_dir, spread = (h_known, KNOWN_SPREAD_DEG if known_spread is None else known_spread) if h_known is not None \
            else (hint, HINT_SPREAD_DEG if hint_spread is None else hint_spread)
        if h_dir is not None:
            sign, h_turned = self.crawl_way(n, p0, h_dir, spread, may_turn=may_turn)
            if h_turned != h_dir:
                h_dir = h_turned
                if h_known is not None:
                    h_known = h_turned
        # where the camera sees it now, as a position-only fix (its own heading kept): the firmware's blind-backing
        # allowance (e02_back_max_cm since the last camera fix) starts full from a camera sighting (19:22, 28 Oct:
        # Left's crawl stopped after its forward leg, and the next crawl's back leg was refused, 10 cm already used).
        # Backing first, the fix carries the heading too: a robot with no pose (a run_plan that ended before its first
        # fix leaves it so) refuses a position-only fix and so any back leg (29 Oct 22:12-22:16, Right)
        if sign < 0 and h_dir is not None:
            bench.send(n, "fix %.2f %.2f %.2f %.3f" % (p0[0], p0[1], h_dir, time.time()))
        else:
            bench.send(n, "fix %.2f %.2f - %.3f" % (p0[0], p0[1], time.time()))
        time.sleep(0.2)
        t0 = time.time()
        r1 = bench.leg(n, "go %.1f" % (sign * CRAWL_CM), 20)
        if r1[0] != "done":
            if r1[0] == "failed" and sign > 0:
                # stopped on the way (the edge guard, its front sensor): back only as far as the camera saw it go,
                # along the floor it has just crossed
                q = eye.still(n)
                back = min(CRAWL_CM, math.dist(p0, q)) if q is not None else 0.0
                if back >= 1.0:
                    bench.leg(n, "go %.1f" % -back, 20)
            else:
                bench.send(n, "stop")   # never back blind after a leg whose end is unknown
            raise LadderStop("%s's crawl did not finish: %s (%s)" % (n, r1[0], r1[4]))
        p1 = eye.still(n) or self.refind(n, p0, sign * CRAWL_CM, h_known)
        r2 = bench.leg(n, "go %.1f" % (-sign * CRAWL_CM), 20)
        if r2[0] == "refused" and "backing blind" in str(r2[4]) and sign > 0 and p1 is not None:
            # the robot has no pose (its position-only fix was refused), so its blind-backing allowance never refilled
            # and it would stay 10 cm on: three such crawls walked Right 30 cm to the x = 0 edge (29 Oct 22:11-22:16).
            # Its forward leg, which the camera watched, gives its heading: that fix gives it a pose, and it backs
            h1 = line_fit_heading(eye.trk.history(n, t0, time.time()), p0, p1)
            if h1 is not None:
                say("    %s: its back leg was refused (no pose on the robot): the camera's heading from its forward leg "
                    "(%.0f deg) is sent with its spot, and it backs" % (n, h1))
                bench.send(n, "fix %.2f %.2f %.2f %.3f" % (p1[0], p1[1], h1, time.time()))
                time.sleep(0.3)
                r2 = bench.leg(n, "go %.1f" % (-sign * CRAWL_CM), 20)
        p2 = eye.still(n) or self.refind(n, p0, 0.0, h_known)
        t1 = time.time()
        if r2[0] != "done":
            raise LadderStop("%s's crawl did not finish: %s (%s)" % (n, r2[0], r2[4]))
        if p1 is None or p2 is None:
            raise LadderStop("the camera lost %s during its crawl (still not found after waiting and looking for its "
                             "lights)" % n)
        pts = eye.trk.history(n, t0, t1)
        h = line_fit_heading(pts, p0, p1)
        moved = math.dist(p0, p1)
        src = eye.sources(n, t0 - 1.0, t1) if hasattr(eye, "sources") else {}
        body = {k: v for k, v in src.items() if k in ("both", "overhead", "side")}
        tot = sum(body.values())
        evidence = "both" if tot and body.get("both", 0) >= 0.5 * tot else (max(body, key=body.get) if body else "lights")
        if (h is None or not (0.6 * CRAWL_CM <= moved <= 1.4 * CRAWL_CM)) and retry:
            say("    %s: the camera saw it crawl %.1f cm for %.0f (%s): crawling again to re-check" % (
                n, moved, CRAWL_CM, "both cameras" if evidence == "both" else "%s only" % evidence))
            return self.crawl(n, p2, h_known if h is None else (wrap180(h + 180.0) if sign < 0 else h), retry=False,
                              hint=hint, may_turn=may_turn, hint_spread=hint_spread, known_spread=known_spread)
        if h is None or not (0.6 * CRAWL_CM <= moved <= 1.4 * CRAWL_CM):
            err = LadderStop("the camera saw %s crawl %.1f cm (it was sent %.0f cm): the camera or its wheels are "
                             "wrong" % (n, moved, CRAWL_CM))
            err.heading = None if h is None else (wrap180(h + 180.0) if sign < 0 else h)   # (doe_loop --keep-going)
            err.evidence = evidence
            raise err
        if sign < 0:
            h = wrap180(h + 180.0)
        # the camera's pose as a fix (firmware e02.h `fix`, idle: replaces its pose): its own heading starts from the
        # camera's for the next turn, and its blind-backing allowance (e02_back_max_cm since the last fix) refills
        bench.send(n, "fix %.2f %.2f %.2f %.3f" % (p2[0], p2[1], h, time.time()))
        time.sleep(0.3)
        return h, dict(crawl_cm=round(moved, 2), back_off_cm=round(math.dist(p0, p2), 2), pictures=len(pts),
                       evidence=evidence, sources=src,
                       end=[round(p2[0], 2), round(p2[1], 2)], own_th_before_fix=r2[3])

    def turn_from_edge(self, n, p0):
        """Facing an edge under straighten.EDGE_AHEAD_CM (12 cm) with no known heading (Nick, 29 Oct 15:41): the
        firmware's edge guard refuses a forward crawl towards it, and backing is blind. The facing check's heading
        from its lights (when sure) says which way it faces: it turns on the spot towards the board's middle first
        (a spin needs straighten.SPIN_EDGE_CM, 7 cm, from every edge), then crawls into open space. Returns the
        heading it should now face (for the crawl's room check), or None (nothing done)."""
        import straighten as STR
        r = ((getattr(self, "st", None) or {}).get("robots") or {}).get(n) or {}
        hl = r.get("facing")
        at = r.get("facing_at") or [None, None]
        if hl is None or not r.get("facing_sure") or p0 is None or at[0] is None or \
                math.dist(at, p0[:2]) > 3.0:
            return None                         # not measured, not sure, or measured somewhere else
        ahead = STR.ahead_to_edge(self.rect, p0[0], p0[1], hl) - STR.BODY_HALF_CM
        if ahead >= STR.EDGE_AHEAD_CM:
            return None
        room = edge_dist(self.rect, *p0)
        if room < STR.SPIN_EDGE_CM:
            raise LadderStop("%s faces %s %.1f cm away and its middle is %.1f cm from an edge: no room to turn on the "
                             "spot (%.0f cm) and backing is blind: it needs moving by hand"
                             % (n, STR.side_words(self.rect, hl), ahead, room, STR.SPIN_EDGE_CM))
        mid = ((self.rect[0] + self.rect[2]) / 2.0, (self.rect[1] + self.rect[3]) / 2.0)
        want = math.degrees(math.atan2(mid[1] - p0[1], mid[0] - p0[0]))
        turn = wrap180(want - hl)
        say("    %s faces %s with its nose %.1f cm from it (its lights: %.0f deg): it turns %.0f deg on the spot "
            "towards open space before its crawl (no backing)" % (n, STR.side_words(self.rect, hl), max(0.0, ahead),
                                                                  hl, turn))
        self.log_event("turn_from_edge", robot=n, facing=hl, ahead_cm=round(ahead, 1), turn=round(turn, 1))
        res = self.bench.leg(n, "turn %.1f" % turn, 20)
        if res[0] != "done":
            raise LadderStop("%s's turn away from the edge did not finish: %s (%s)" % (n, res[0], res[4]))
        r["facing"] = wrap180(hl + turn)
        r["facing_sure"] = False                # (a gyro turn since: the crawl measures it again)
        return wrap180(hl + turn)

    def refind(self, n, p0, along_cm, h_known):
        """Not seen standing still after a crawl leg (19:43, 28 Oct: Right, "the camera lost Right during its crawl",
        parked, though both cameras saw it all along): nothing is moving, so wait longer with a looser spread, then
        look for its lights where it should be and start its track there again. (x, y) or None (then it is lost)."""
        eye, bench = self.eye, self.bench
        say("    %s: not seen standing still: holding (nothing moves) and looking again ..." % n)
        p = eye.still(n, timeout=REFIND_WAIT_S, spread_cm=REFIND_SPREAD_CM)
        if p is not None:
            say("    %s: found again at (%.1f, %.1f)" % (n, p[0], p[1]))
            return p
        if h_known is None:
            exp, near = p0, abs(along_cm) + REFIND_NEAR_CM
        else:
            exp = (p0[0] + along_cm * math.cos(math.radians(h_known)), p0[1] + along_cm * math.sin(math.radians(h_known)))
            near = REFIND_NEAR_CM
        q = eye.find_lights(bench, n, others=list(self.others_of(n).values()), keeper=self.keeper)
        if q is None or math.dist(q, exp) > near:
            say("    %s: its lights %s" % (n, "were not seen" if q is None else
                                            "are %.0f cm from where it should be" % math.dist(q, exp)))
            return None
        eye.trk.add(n, q[0], q[1])
        p = eye.still(n, timeout=REFIND_WAIT_S, spread_cm=REFIND_SPREAD_CM)
        say("    %s: its lights at (%.1f, %.1f)%s" % (n, q[0], q[1], "" if p is None else
                                                       ": tracked again at (%.1f, %.1f)" % p))
        return p

    def turncheck(self, n, sub):
        bench, eye = self.need_bench(sub), self.need_eye()
        p = self.pos(n)
        if p is None or not eye.trk or eye.trk.state(n) is None:
            self.find_all(sub)
            p = self.pos(n)
        if p is None:
            raise LadderStop("%s is not on the camera" % n)
        p = eye.still(n) or p
        if edge_dist(self.rect, *p) < EDGE_REFUSE_CM:
            raise LadderStop("%s is %s: the turn check needs it %.0f cm in (it turns and crawls %.0f cm). Not "
                             "checked." % (n, edge_words(self.rect, *p), EDGE_REFUSE_CM, CRAWL_CM))
        bench.send(n, "set e02_cms %.1f" % CRAWL_CMS)
        time.sleep(0.3)
        say("  %s at (%.1f, %.1f): heading crawl (%.0f cm out and back) ..." % (n, p[0], p[1], CRAWL_CM))
        rows = []
        try:
            # the heading the loop has (or had) chooses which way the first crawl goes (29 Oct 21:36: Center's 3.5 deg
            # was known, but the crawl went forwards blind, at x = 122, into its own virtual border, and was parked)
            h0, d0 = self.crawl(n, p, None, **self.hint_for(n, p))
            heads = [h0]
            say("    start heading %.1f deg (camera, %d pictures)" % (h0, d0["pictures"]))
            for k in range(4):
                r = bench.leg(n, "turn 90", 20)
                if r[0] != "done":
                    raise LadderStop("%s's turn %d did not finish: %s (%s)" % (n, k + 1, r[0], r[4]))
                own_turn = wrap180(r[3] - heads[-1]) if r[3] is not None else None   # its gyro, from the fix
                last_end = (rows[-1]["crawl"]["end"] if rows else d0["end"])
                pk = eye.still(n) or self.refind(n, tuple(last_end), 0.0, None)
                if pk is None:
                    raise LadderStop("the camera lost %s after turn %d (still not found after waiting and looking "
                                     "for its lights)" % (n, k + 1))
                # (no turn towards the middle inside the check: it would add to the turn being measured)
                hk, dk = self.crawl(n, pk, wrap180(heads[-1] + (own_turn if own_turn is not None else 90.0)),
                                    may_turn=False, known_spread=CHECK_SPREAD_DEG)
                cam_turn = wrap180(hk - heads[-1])
                heads.append(hk)
                err = abs(cam_turn) - 90.0
                rows.append(dict(turn=k + 1, camera_deg=round(cam_turn, 1), own_deg=None if own_turn is None
                                 else round(own_turn, 1), error_deg=round(err, 1), crawl=dk))
                say("    turn %d: camera %+.1f deg, the robot's gyro %s -> error %+.1f deg  %s" % (
                    k + 1, cam_turn, "%+.1f" % own_turn if own_turn is not None else "?", err,
                    "ok" if abs(err) <= TURN_TOL_DEG else "OFF"))
        finally:
            bench.send(n, "set e02_cms %.1f" % NORMAL_CMS)
        total = wrap180(heads[-1] - heads[0])
        signs = {1 if r["camera_deg"] > 0 else -1 for r in rows}
        evid = [d0.get("evidence", "both")] + [r["crawl"].get("evidence", "both") for r in rows]
        one_camera = any(e != "both" for e in evid)
        misread = misread_heading(rows, total)
        ok = all(abs(r["error_deg"]) <= TURN_TOL_DEG for r in rows) and abs(total) <= TOTAL_TOL_DEG and len(signs) == 1
        q = eye.still(n) or p
        self.set_pose(n, q[0], q[1], heads[-1], "turn check crawl")
        res = dict(robot=n, turns=rows, total_error_deg=round(total, 1), start_heading=round(h0, 1),
                   pass_=ok, tol_turn_deg=TURN_TOL_DEG, tol_total_deg=TOTAL_TOL_DEG, evidence=evid,
                   one_camera=one_camera, misread=misread, recheck=bool(not ok and (one_camera or misread)))
        with open(os.path.join(sub, "turncheck-%s.json" % n), "w") as f:
            json.dump(res, f, indent=1)
        say("    after 4 turns it faces %+.1f deg from where it started (allowed %.0f); each turn allowed %.0f deg "
            "-> %s%s" % (total, TOTAL_TOL_DEG, TURN_TOL_DEG, "PASS" if ok else "FAIL",
                         "" if not one_camera else " (headings from one camera in %d of 5 crawls: %s)" % (
                             sum(e != "both" for e in evid), ", ".join(evid))))
        if not ok and misread:
            say("    turn %d's error is undone by the next turn's (%s): one heading was misread, not a bad turn" % (
                misread, ", ".join("%+.1f" % r["error_deg"] for r in rows)))
        return ok, res

    def L2(self, sub, names):
        self.find_all(sub)
        ok = []
        for n in names:
            try:
                good, res = self.turncheck(n, sub)
            except LadderStop as e:
                say("    %s: %s" % (n, e))
                good, res = False, dict(error=str(e), exc=e)
            if not good and res.get("turns") and not (res.get("recheck") or res.get("one_camera") or
                                                      res.get("misread")) and self.recal_after_quick_check(sub, n):
                try:
                    good, res = self.turncheck(n, sub)
                except LadderStop as e:
                    say("    %s: %s" % (n, e))
                    good, res = False, dict(error=str(e), exc=e)
            if good:
                self.st["passed"]["L2:%s" % n] = round(time.time())
                ok.append(n)
            elif res.get("recheck") or getattr(res.get("exc"), "evidence", "both") != "both":
                # never set aside on one camera's evidence (Nick, 2026-10-28): held, not kept out
                say("  %s: HELD, not kept out: the FAIL rests on one camera's view (%s). It stays in; check it again "
                    "when both cameras see it." % (n, ", ".join(res.get("evidence") or [res["exc"].evidence])))
            else:
                why = res.get("error") or "turns off (%s; total %+.1f deg)" % (
                    ", ".join("%+.1f" % r["error_deg"] for r in res["turns"]), res["total_error_deg"])
                self.keep_out(n, "turn check: " + why)
                say("  %s is KEPT OUT of every later step: it stays parked where it is, and the others go round it."
                    % n)
            self.save()
        out = [n for n in names if n not in ok]
        self.result("L2", bool(ok), "turns true: %s%s" % (", ".join(ok) or "none", "; kept out: %s" % ", ".join(out)
                                                         if out else ""),
                    "turncheck-<robot>.json in %s; the live picture" % sub,
                    "" if ok else "No robot turns true. Decide: calibrate again (L1) and repeat L2, or end today's "
                                  "remote test here.")
        return bool(ok)

    # -- runs through the planner ------------------------------------------------------------------------
    def run_planned(self, tag, m, at, sub, gate=True, bridge_extra=()):
        """cam_bridge + run_plan on map m; at: {name: (x, y, heading)} where the camera has each moving robot now.
        Returns dict(code, summary, check, sess)."""
        self.drop_bench()
        self.drop_eye()
        sess = os.path.join(sub, tag)
        os.makedirs(sess, exist_ok=True)
        mp = os.path.join(sess, "map.json")
        with open(mp, "w") as f:
            json.dump(m, f, indent=1)
        import portable as PT_
        bcmd = bridge_pin() + PT_.nice_prefix(5) + [PY, os.path.join(HERE, "cam_bridge.py"), "--map", mp, "--calib", self.calib,
                "--stream", self.stream, "--out", os.path.join(sess, "bridge")]
        for n, (x, y, h) in at.items():
            bcmd += ["--at", "%s=%.2f,%.2f,%.2f" % (n, x, y, h)]
        cms = float(((m.get("mission") or {}).get("planner") or {}).get("cruise_cms", NORMAL_CMS))
        if cms < 7.5:
            # cam_bridge's travel heading needs HEADING_MIN_CM (5 cm) inside its window: 1 s at 5 cm/s never has it
            # (dry run 2026-10-27: no heading sent in a whole slow drive, a 19 deg error stayed); 2 s does
            bcmd += ["--heading-window-s", "%.1f" % max(1.0, 2.0 * 5.0 / cms)]
        if self.side_calib:
            bcmd += ["--side-stream", self.side_stream, "--side-calib", self.side_calib]
            kb = self.kept_bias()
            if kb is not None:
                bcmd += side_bias_args(kb)      # the offset learned so far, not the file's (note_bias)
        if self.a.no_lights:
            bcmd += ["--no-lights"]
        bcmd += list(bridge_extra)
        bf = open(os.path.join(sess, "bridge.txt"), "w")
        br = subprocess.Popen(bcmd, stdout=bf, stderr=subprocess.STDOUT)
        time.sleep(5.0)
        rcmd = [PY, os.path.join(HERE, "run_plan.py"), "--map", mp, "--session", sess, "--fixes", "udp",
                "--poses-to", "127.0.0.1:5011", "--place-tol-cm", str(START_TOL_CM), "--place-tol-deg",
                str(START_TOL_DEG)]
        for ip in self.ips:
            rcmd += ["--robot", ip]
        for c in SAFE:
            rcmd += ["--send", c]
        # the same battery floor as the loop's own check (one source: engine_checks.battery_floor; 2 Nov 2026)
        rcmd += ["--battery-floor", str(MIN_BATTERY)]
        if self.a.dry:
            import portable as PT_
            rcmd = PT_.nice_prefix(10) + rcmd
        say("    run_plan: %s" % m["notes"])
        code = subprocess.call(rcmd)
        try:
            br.send_signal(signal.SIGINT)
            br.wait(timeout=8)
        except subprocess.TimeoutExpired:
            br.kill()
        bf.close()
        summ = {}
        sp = os.path.join(sess, "run_plan_summary.json")
        if os.path.exists(sp):
            summ = json.load(open(sp))
        chk = None
        if os.path.exists(os.path.join(sess, "coordinator.jsonl")) and os.path.exists(os.path.join(sess, "bridge",
                                                                                                    "track.csv")):
            import line_check as LC
            tru = os.path.join(getattr(self.a, "sim_from", "") or self.dir, "sim", "truth.csv") if self.a.dry else None
            try:
                chk = LC.check(sess, os.path.join(sess, "bridge"), truth=tru, gate=GATE_CM,
                               png=os.path.join(sess, "line_check.png"))
            except Exception as e:      # no step was sent: nothing to check
                say("    (line check: %s)" % e)
        return dict(code=code, summary=summ, check=chk, sess=sess)

    def end_poses(self, sess, names):
        """Where each robot ended: the camera's spot (median of its last second, standing still) and its heading:
        the camera's line through its LAST straight drive (one or more drive steps on one heading) plus what its own
        gyro turned after that leg."""
        track = {}
        with open(os.path.join(sess, "bridge", "track.csv")) as f:
            for r in csv.DictReader(f):
                if r["status"] == "seen":
                    track.setdefault(r["robot"], []).append((float(r["t"]), float(r["x"]), float(r["y"])))
        sent, done = {}, {}
        with open(os.path.join(sess, "coordinator.jsonl")) as f:
            for ln in f:
                try:
                    e = json.loads(ln)
                except ValueError:
                    continue
                if e.get("event") == "step_sent":
                    sent[(e["robot"], e["id"])] = e
                elif e.get("event") == "step_report" and e.get("state") in ("started", "done"):
                    done.setdefault((e["robot"], e["id"]), {})[e["state"]] = e
        own = {}
        with open(os.path.join(sess, "follow.csv")) as f:
            for r in csv.DictReader(f):
                try:
                    own.setdefault(r["robot"], []).append((float(r["t_recv"]), float(r["th_deg"])))
                except (ValueError, KeyError):
                    pass
        out = {}
        for n in names:
            tr = track.get(n, [])
            if not tr:
                out[n] = None
                continue
            t_last = tr[-1][0]
            last = [q for q in tr if q[0] >= t_last - 1.0]
            x, y = float(np.median([q[1] for q in last])), float(np.median([q[2] for q in last]))
            drives = []
            for (rn, sid), e in sorted(sent.items(), key=lambda q: q[1]["t"]):
                parts = e["text"].split()
                if rn != n or len(parts) < 8 or parts[2] != "D" or "done" not in done.get((rn, sid), {}):
                    continue
                ts = done[(rn, sid)].get("started", e)["t"]
                drives.append((ts, done[(rn, sid)]["done"]["t"], float(parts[7]),
                               (float(parts[3]), float(parts[4])), (float(parts[5]), float(parts[6]))))
            h, how = None, "none"
            if drives:
                leg = [drives[-1]]
                for d in reversed(drives[:-1]):
                    if abs(wrap180(d[2] - leg[0][2])) < 1.0 and math.dist(d[4], leg[0][3]) < 1.0:
                        leg.insert(0, d)
                    else:
                        break
                ta, tb = leg[0][0], leg[-1][1]
                pts = [q for q in tr if ta <= q[0] <= tb]
                length = math.dist(leg[0][3], leg[-1][4])
                mv = math.degrees(math.atan2(leg[-1][4][1] - leg[0][3][1], leg[-1][4][0] - leg[0][3][0]))
                hc, opposite = None, False
                if len(pts) >= 8:
                    # pointed the way the CAMERA saw it travel, not the way the plan said (2026-10-28 19:29: Center's
                    # heading was 190 deg off, it drove 216 deg for a planned 45, and the plan's direction turned
                    # the camera's line round to 34 deg: the wrong heading was "confirmed" and used for two more
                    # drives, each one backwards towards the x = 0 edge)
                    went = (pts[-1][1] - pts[0][1], pts[-1][2] - pts[0][2])
                    if math.hypot(*went) >= MIN_TRAVEL_CM:
                        hc = line_fit_heading(pts, (0.0, 0.0), went)
                        opposite = abs(wrap180(hc - mv)) > 90.0
                if hc is not None:
                    if abs(wrap180(mv - leg[0][2])) > 90:      # a backwards leg: it faces the other way
                        hc = wrap180(hc + 180.0)
                    # its own heading where that leg ended and at its very end, from the steps' `done` reports
                    # (follow.csv's records stop mid-way through the last turn: dry run, 2026-10-27, read 20 deg short)
                    dn = sorted((d["done"]["t"], d["done"].get("th")) for (rn, _), d in done.items()
                                if rn == n and "done" in d and d["done"].get("th") is not None)
                    th_leg = [q[1] for q in dn if q[0] <= tb + 1e-3]
                    turn_after = wrap180(dn[-1][1] - th_leg[-1]) if dn and th_leg else 0.0
                    h = wrap180(hc + turn_after)
                    how = "camera line through its last %.0f cm straight (%d pictures) %+.1f deg its gyro turned " \
                          "after" % (length, len(pts), turn_after)
                    if opposite:
                        how += "; it travelled the OPPOSITE way to its plan (its own heading was about 180 deg off)"
            out[n] = dict(x=x, y=y, h=h, how=how, opposite=opposite if drives else False)
        return out

    def forget_heading(self, n, why):
        """Its heading is not known any more: the next move starts with a camera-watched heading crawl."""
        r = self.st["robots"].get(n)
        if r is not None and "h" in r:
            note_hint(r, why)
            r.pop("h", None)
            r["h_how"] = "unknown: " + why
            r["h_t"] = round(time.time(), 1)
            self.save()

    def hint_for(self, n, p=None):
        """crawl()'s keyword arguments for n at p: its heading as a hint, with the spread it is trusted to (a heading
        the loop holds: KNOWN_SPREAD_DEG; one it dropped: HINT_SPREAD_DEG)."""
        r = ((getattr(self, "st", None) or {}).get("robots") or {}).get(n) or {}
        return dict(hint=self.heading_hint(n, p),
                    hint_spread=KNOWN_SPREAD_DEG if r.get("h") is not None else HINT_SPREAD_DEG)

    def heading_hint(self, n, p=None):
        """The heading the loop has for n (known), or the one it had before it was dropped (a hint) while the camera
        has the robot within HINT_NEAR_CM of where that was noted. For choosing which way a crawl goes only (crawl);
        never a measured heading. None when there is neither."""
        r = ((getattr(self, "st", None) or {}).get("robots") or {}).get(n) or {}
        if r.get("h") is not None:
            return r["h"]
        hh, at = r.get("h_hint"), r.get("h_hint_at")
        if hh is None or not at:
            return None
        if p is not None and math.dist(at, p[:2]) > HINT_NEAR_CM:
            return None
        return hh

    def drive_to(self, sub, tag, targets, cms=SLOW_CMS, via=None):
        """Plan each robot in targets {name: (x, y, heading)} from where the camera has it to its target pose (the
        other robots parked, on the map as obstacles), drive it there with camera fixes. Returns {name: end pose}."""
        at = {n: (*self.pos(n), self.heading(n)) for n in targets}
        for n, (x, y, h) in at.items():
            if h is None:
                raise LadderStop("%s's heading is not known (it moved since its last heading crawl)" % n)
        need = {n: (x, y, h) for n, (x, y, h) in targets.items()
                if math.dist((x, y), at[n][:2]) > 1.5 or abs(wrap180(h - at[n][2])) > 3.0}
        if not need:
            return {n: dict(x=at[n][0], y=at[n][1], h=at[n][2], how="already there") for n in targets}
        parked = {m: self.pos(m) for m in self.st["robots"] if m not in need and self.pos(m)}
        m = base_map(self.rect, "Remote ladder: drive %s to %s" % (", ".join(need), tag), parked, cms)
        m["robots"] = [{"name": n, "start": [round(v, 2) for v in at[n]],
                        "park": [round(v, 2) for v in need[n]]} for n in need]
        m["tasks"] = {n: {"visit": [], "park": True} for n in need}
        m["spots"] = {}
        for n, q in (via or {}).items():           # in through the corner: the last leg runs along the start heading
            if n in need:
                # as a run-in (planner.py, one system 2026-10-28): the straight last leg is part of the target, so a
                # re-plan on the way keeps it (14:30 L4: a re-plan dropped the corner and Left reached its start on
                # an 8 cm drive plus a 57 deg turn); its end checks the camera heading against the robot's
                x, y, h = need[n]
                m["tasks"][n] = {"visit": [{"goto": [round(x, 2), round(y, 2), round(h, 2)],
                                            "run_in_cm": round(math.dist(q[:2], (x, y)), 2)}], "park": False}
        r = self.run_planned("drive-" + tag, m, {n: at[n] for n in need}, sub, gate=False)
        if r["summary"].get("result") != "done":
            raise LadderStop("the drive to %s's start did not finish (%s). Look at %s/bridge.txt and the live picture"
                             % (tag, r["summary"].get("result"), r["sess"]))
        ends = self.end_poses(r["sess"], list(need))
        for n, e in ends.items():
            if e is None:
                raise LadderStop("the camera did not see %s at the end of its drive" % n)
            self.set_pose(n, e["x"], e["y"], e["h"], e["how"])
            if e["h"] is None:
                self.forget_heading(n, "no camera line from its drive (%s)" % e["how"])
            say("    %s ended at (%.1f, %.1f), heading %s: %s" % (n, e["x"], e["y"],
                                                                   "?" if e["h"] is None else "%.1f" % e["h"], e["how"]))
        return {**ends, **{n: dict(x=at[n][0], y=at[n][1], h=at[n][2], how="already there")
                           for n in targets if n not in need}}

    def start_check(self, n, end, target):
        d = math.dist((end["x"], end["y"]), target[:2])
        dh = None if end["h"] is None else abs(wrap180(end["h"] - target[2]))
        ok = d <= START_TOL_CM and dh is not None and dh <= START_TOL_DEG
        say("    start spot check, %s: %.1f cm and %s deg from the test's start (allowed %.0f cm, %.0f deg) -> %s" % (
            n, d, "?" if dh is None else "%.1f" % dh, START_TOL_CM, START_TOL_DEG, "ok" if ok else "REFUSED"))
        if not ok:
            raise LadderStop("%s is not on the test's start spot after its drive (%.1f cm, %s deg off; allowed %.0f cm, "
                             "%.0f deg), so the test is not run. The drive's picture: line_check.png in its folder"
                             % (n, d, "?" if dh is None else "%.1f" % dh, START_TOL_CM, START_TOL_DEG))

    def gate_words(self, r, names):
        chk = r["check"] or {}
        res = r["summary"].get("result")
        lines, ok = [], res == "done" and bool(chk.get("pass"))
        for n in names:
            c = (chk.get("robots") or {}).get(n, {}).get("camera", {})
            lines.append("%s p95 %s cm (median %s, max %s)" % (n, c.get("p95_cm"), c.get("median_cm"), c.get("max_cm")))
        cp = chk.get("closest_pair_camera")
        if cp:
            lines.append("closest bodies %.1f cm (camera)" % cp["bodies_cm"])
        return ok, "run %s; %s" % (res, "; ".join(lines))

    def L3(self, sub, names):
        self.find_all(sub)
        ok = []
        for n in names:
            p, h = self.pos(n), self.heading(n)
            if h is None:
                say("  %s: heading not known (it moved since L2): heading crawl first" % n)
                self.need_bench(sub)
                self.need_eye()
                q0 = self.eye.still(n) or p
                h, _ = self.crawl(n, q0, None, **self.hint_for(n, q0))
                q = self.eye.still(n) or p
                self.set_pose(n, q[0], q[1], h, "crawl")
                p = q
            others = self.others_of(n)
            best = None
            for turn in (0, 90, -90, 180):
                d = wrap180(h + turn)
                o = (p[0] + OUTBACK_CM * math.cos(math.radians(d)), p[1] + OUTBACK_CM * math.sin(math.radians(d)))
                if edge_dist(self.rect, *o) < LAYOUT_MARGINS[0]:
                    continue
                if segs_clear([(p, o)], list(others.values()), LINE_CLEAR_CM) < LINE_CLEAR_CM:
                    continue
                best = o
                break
            if best is None:
                say("  %s: no straight 25 cm way out that stays %.0f cm in and %.0f cm from the others: not run"
                    % (n, LAYOUT_MARGINS[0], LINE_CLEAR_CM))
                continue
            m = base_map(self.rect, "Remote ladder L3: %s 25 cm straight out and back at %.0f cm/s" % (n, SLOW_CMS),
                         others, SLOW_CMS)
            m["spots"] = {"O": [round(best[0], 1), round(best[1], 1)]}
            m["robots"] = [{"name": n, "start": [round(p[0], 2), round(p[1], 2), round(h, 2)]}]
            m["tasks"] = {n: {"visit": [{"spot": "O"}], "park": True}}
            r = self.run_planned("L3-" + n, m, {n: (p[0], p[1], h)}, sub)
            good, words = self.gate_words(r, [n])
            say("  %s: %s -> %s" % (n, words, "PASS" if good else "FAIL"))
            if r["check"] is not None:
                e = self.end_poses(r["sess"], [n])[n]
                if e:
                    self.set_pose(n, e["x"], e["y"], e["h"], e["how"])
            if good:
                ok.append(n)
                self.st["passed"]["L3:%s" % n] = round(time.time())
            else:
                self.keep_out(n, "L3 straight: " + words)
            self.st["results"]["L3:%s" % n] = dict(words=words, sess=r["sess"])
            self.save()
            self.find_all(sub)
        self.result("L3", bool(ok), "straight and back within the gate: %s" % (", ".join(ok) or "none"),
                    "line_check.png in each L3-<robot> folder of %s" % sub,
                    "" if ok else "No robot followed a straight line within %.0f cm. Decide: look at the "
                                  "line_check.png and the bridge's 'unsure' lines before going further." % GATE_CM)
        return bool(ok)

    def L4(self, sub, names):
        self.find_all(sub)
        n = names[0]
        parked = {m: q for m, q in self.others_of(n).items()}
        # the robots that cannot move (kept out, or not through L3) fix where the square can go; a healthy robot in
        # its way is driven to a holding spot first (2026-10-27 dry runs: with two robots parked where they were
        # left, a square of the plan's size fitted in 0 of 60 random layouts, only 42 cm ones in 26)
        fixed = {m: q for m, q in parked.items() if not self.st["passed"].get("L3:%s" % m)}
        movable = {m: q for m, q in parked.items() if m not in fixed}
        lays = square_layouts(self.rect, list(fixed.values()), self.pos(n))
        moves = None
        if lays:
            segs = square_segs(lays[0])
            block = {m: q for m, q in movable.items() if segs_clear(segs, [q], 0) < LINE_CLEAR_CM}
            if block:
                keep = [q for m, q in parked.items() if m not in block] + [self.pos(n)]
                hs = holding_spots(self.rect, segs, block, keep)
                if hs:
                    moves = {m: (hs[m][0], hs[m][1], self.heading(m)) for m in block}
                else:
                    lays = None
        if not lays:
            lays = square_layouts(self.rect, list(parked.values()), self.pos(n))
            moves = None
        if moves:
            say("  making room: %s" % "; ".join("%s from (%.0f, %.0f) to (%.0f, %.0f)" % (
                m, *parked[m], v[0], v[1]) for m, v in moves.items()))
            if any(v[2] is None for v in moves.values()):
                raise LadderStop("a robot in the square's way has no known heading: run L3 again")
            self.drive_to(sub, "L4-room", moves)
            parked = {m: q for m, q in self.others_of(n).items()}
        if not lays:
            raise LadderStop("No square of %s cm fits between the parked robots (%s) with %.0f cm room, even with the "
                             "healthy ones driven out of the way. Decide: skip L4 and try L5 (`./run-fleet-pi.sh L5`: "
                             "the cross needs less room), or end here." % (
                                 "/".join("%.0f" % s for s in SQUARE_SIDES),
                                 ", ".join("%s (%.0f, %.0f)" % (m, *q) for m, q in parked.items()), LINE_CLEAR_CM))
        lay = lays[0]
        self.st["results"]["L4_layout"] = lay
        say("  %s's square: %.0f cm, corners %s, %.0f cm in; start at corner %s" % (
            n, lay["side"], ", ".join("(%.0f, %.0f)" % c for c in lay["corners"]), lay["margin"], "ABCD"[0]))
        allok, words = True, []
        for label, cms in (("slow", SLOW_CMS), ("normal", NORMAL_CMS)):
            m = square_map(self.rect, lay, n, parked, cms)
            st = m["robots"][0]["start"]
            say("  L4 %s (%.0f cm/s): driving %s to the square's start (%.0f, %.0f) facing %.0f deg ..."
                % (label, cms, n, *st))
            end = self.drive_to(sub, "L4%s-%s" % (label[0], n), {n: tuple(st)}, via=m["lead_in"])[n]
            self.start_check(n, end, st)
            r = self.run_planned("L4-%s-%s" % (label, n), m, {n: (end["x"], end["y"], end["h"])}, sub)
            good, w = self.gate_words(r, [n])
            say("  L4 %s: %s -> %s" % (label, w, "PASS" if good else "FAIL"))
            words.append("%s: %s" % (label, w))
            if r["check"] is not None:
                e = self.end_poses(r["sess"], [n])[n]
                if e:
                    self.set_pose(n, e["x"], e["y"], e["h"], e["how"])
            if not good:
                allok = False
                break
            self.find_all(sub)
        self.st["results"]["L4"] = words
        if allok:
            self.st["passed"]["L4:%s" % n] = round(time.time())
        self.save()
        self.result("L4", allok, "; ".join(words), "line_check.png in the L4-slow-%s and L4-normal-%s folders of %s"
                    % (n, n, sub), "" if allok else "The square left the 3 cm gate. Decide: look at its "
                    "line_check.png; if the dots slant away after a corner, it is the turns (L2's numbers); if they "
                    "jump, it is the camera (bridge.txt 'unsure').")
        return allok

    def L5(self, sub, names):
        if len(names) < 2:
            raise LadderStop("L5 needs two robots that passed L3; only %s did. The ladder ends here." %
                             (", ".join(names) or "none"))
        self.find_all(sub)
        movers = names[:2]
        parked = {m: q for m, q in self.st["robots"].items() if m not in movers and "x" in q}
        parked = {m: (q["x"], q["y"]) for m, q in parked.items()}
        lays = cross_layouts(self.rect, list(parked.values()), [(n, self.pos(n)) for n in movers])
        if not lays:
            raise LadderStop("No crossing layout fits round the parked robots (%s). Decide: run L5 another day, or "
                             "accept a smaller cross (CROSS_SIZES in ladder.py)." %
                             ", ".join("%s (%.0f, %.0f)" % (m, *q) for m, q in parked.items()))
        lay = lays[0]
        self.st["results"]["L5_layout"] = {k: v for k, v in lay.items()}
        say("  cross: %.0f x %.0f cm, travel heading %d deg, %s on A (%.0f, %.0f), %s on B (%.0f, %.0f)" % (
            lay["size"][0], lay["size"][1], lay["rot"], [k for k, v in lay["assign"].items() if v == "A"][0],
            *lay["A"], [k for k, v in lay["assign"].items() if v == "B"][0], *lay["B"]))
        allok, words = True, []
        for label, cms, sep in (("slow, wide", SLOW_CMS, WIDE_SEP_CM), ("normal", NORMAL_CMS, 5.0)):
            m = cross_map(self.rect, lay, parked, cms, sep)
            starts = {r["name"]: tuple(r["start"]) for r in m["robots"]}
            say("  L5 %s: driving %s to their starts ..." % (label, " and ".join(starts)))
            ends = self.drive_to(sub, "L5-%s" % label.split(",")[0], starts, via=m["lead_in"])
            for n in starts:
                self.start_check(n, ends[n], starts[n])
            r = self.run_planned("L5-%s" % label.replace(", ", "-"), m,
                                 {n: (ends[n]["x"], ends[n]["y"], ends[n]["h"]) for n in starts}, sub)
            good, w = self.gate_words(r, list(starts))
            say("  L5 %s: %s -> %s" % (label, w, "PASS" if good else "FAIL"))
            words.append("%s: %s" % (label, w))
            if r["check"] is not None:
                for n, e in self.end_poses(r["sess"], list(starts)).items():
                    if e:
                        self.set_pose(n, e["x"], e["y"], e["h"], e["how"])
            if not good:
                allok = False
                break
            self.find_all(sub)
        self.st["results"]["L5"] = words
        if allok:
            self.st["passed"]["L5"] = round(time.time())
        self.save()
        self.result("L5", allok, "; ".join(words), "line_check.png in the L5 folders of %s; bridge.txt 'unsure' "
                    "lines when they passed each other" % sub, "" if allok else "Decide: if the camera lost who is "
                    "who as they passed (bridge.txt 'unsure'/'merged'), the normal spacing is too close for the "
                    "camera; if one stopped for the camera guard, look at its turns.")
        return allok

    def L6(self, sub, names):
        if not self.a.attended:
            raise LadderStop("L6 (the brick) needs someone at the board to put the brick down. Run it with "
                             "`./run-fleet-pi.sh L6 attended` when you are there.")
        lay = self.st["results"].get("L5_layout")
        if not lay:
            raise LadderStop("L6 needs L5's layout: run L5 first")
        self.find_all(sub)
        movers = list(lay["assign"])
        parked = {m: self.pos(m) for m in self.st["robots"] if m not in movers and self.pos(m)}
        m = cross_map(self.rect, {**lay, "A": tuple(lay["A"]), "B": tuple(lay["B"]), "C": tuple(lay["C"]),
                                  "D": tuple(lay["D"])}, parked, NORMAL_CMS, 5.0)
        starts = {r["name"]: tuple(r["start"]) for r in m["robots"]}
        ends = self.drive_to(sub, "L6", starts, via=m["lead_in"])
        for n in starts:
            self.start_check(n, ends[n], starts[n])
        say("  About 15 s after they start, put the brick down where they cross and take your hand away.")
        r = self.run_planned("L6-brick", m, {n: (ends[n]["x"], ends[n]["y"], ends[n]["h"]) for n in starts}, sub,
                             bridge_extra=["--brick-watch"])
        good, w = self.gate_words(r, list(starts))
        self.result("L6", good, w, "bridge.txt 'brick watch' lines in %s" % r["sess"], "")
        return good

    # -- running the ladder -------------------------------------------------------------------------------------
    def result(self, step, ok, what, look, decide):
        self.st["results"][step] = dict(ok=ok, what=what, t=round(time.time()))
        if ok:
            self.st["passed"][step] = round(time.time())
        self.save()
        say("")
        if ok and self.st["kept_out"] and KEPT_OUT_LOUD:
            # (e26d, MIRLT_KEPT_OUT_LOUD; 5 Dec: "L1 PASS" with Center's exit one line below it)
            say("%s PASS, %d KEPT OUT: %s" % (step, len(self.st["kept_out"]), what))
            for w in self.kept_out_words():
                say("    !! " + w)
        else:
            say("%s %s: %s" % (step, "PASS" if ok else "FAIL", what))
        say("    Look at: %s" % look)
        if self.st["kept_out"]:
            say("    Kept out (parked where they are): %s" % "; ".join("%s (%s)" % kv for kv in self.st["kept_out"].items()))
        if decide:
            say("    For you to decide: %s" % decide)

    def run_step(self, step, in_order=False):
        """in_order (the ladder): the step before must have passed. A single step (./run-fleet-pi.sh L5) needs only
        the step it builds on: L5 needs L3 (the cross can still run when no square fitted for L4), L6 needs L5."""
        need = {"L1": "L0", "L2": "L1", "L3": "L2", "L4": "L3", "L5": "L3", "L6": "L5"}.get(step)
        prev = (STEPS[STEPS.index(step) - 1] if step != "L0" else None) if in_order else need
        if prev and not self.st["passed"].get(prev):
            raise LadderStop("%s comes after %s, which has not passed yet." % (step, prev))
        need = "L3" if step == "L6" else need
        names = self.active(need)
        if self.a.robots:
            names = [n for n in names if n in self.a.robots.split(",")]
        if step != "L0" and not names:
            raise LadderStop("no robot is left for %s" % step)
        st = DG.Guard(card=self.dir).state()       # 2026-10-28: the DOE loop that filled the card
        if st["stop"]:
            raise LadderStop("%s is not started: %s. Nothing moved. Free space first: ./run-fleet-pi.sh space, then "
                             "./run-fleet-pi.sh clean-uploaded" % (step, st["why"]))
        say("")
        say("=" * 100)
        say("%s  %s%s" % (step, TITLES[step], ("  [%s]" % ", ".join(names)) if step != "L0" else ""))
        say("=" * 100)
        sub = self.sub(step)
        fn = getattr(self, step)
        return fn(sub) if step == "L0" else fn(sub, names)

    def run(self, start=None, pause=False):
        steps = STEPS[:-1]
        i = steps.index(start) if start else next((k for k, s in enumerate(steps) if not self.st["passed"].get(s)),
                                                  len(steps))
        for s in steps[i:]:
            if pause and s != steps[i]:
                input("\nPress Enter to start %s (%s), or Ctrl+C to stop here: " % (s, TITLES[s]))
            if not self.run_step(s, in_order=True):
                say("\nThe ladder stopped at %s." % s)
                return False
        say("\nThe ladder is done: every step passed (L6, the brick, needs you at the board: "
            "./run-fleet-pi.sh L6 attended).")
        return True

    def calibrate_all(self):
        """./run-fleet-pi.sh calibrate [full]: every robot heard and seen, each alone: kept when calibrated today on
        this power-on (unless --full), else a full calibration with its roll capped towards open space."""
        sub = self.sub("calibrate")
        bench = self.need_bench(sub)
        names = sorted(bench.robots(), key=lambda q: PREFER.index(q) if q in PREFER else 9)
        if self.a.robots:
            names = [n for n in names if n in self.a.robots.split(",")]
        say("Calibration%s: %s" % (" (full, as asked)" if self.a.full else "", ", ".join(names) or "no robot heard"))
        for n in names:
            bench.send(n, "stop")
        time.sleep(0.5)
        found = self.find_all(sub, names)
        boots = bench.boots(names)
        done, later = self.calibrate_each(sub, [n for n in names if n in found], self.a.full, boots)
        if later:
            say("  once more, now the others have moved: %s" % ", ".join(later))
            self.find_all(sub, names)
            done += self.calibrate_each(sub, later, self.a.full, boots, defer=False)[0]
        miss = [n for n in names if n not in done]
        say("")
        say("Calibrated: %s%s" % (", ".join(done) or "none", "; not calibrated: %s" % ", ".join(
            "%s (%s)" % (n, self.st["kept_out"].get(n, "not seen by the camera")) for n in miss) if miss else ""))
        if not self.a.full and done:
            say("(To calibrate anyway, even a robot calibrated earlier today: ./run-fleet-pi.sh calibrate full)")
        return bool(done) and not miss

    def status(self):
        say("Ladder folder: %s" % self.dir)
        for s in STEPS:
            r = self.st["results"].get(s)
            say("  %s %-6s %s" % (s, "PASS" if self.st["passed"].get(s) else ("FAIL" if r else "-"),
                                  (r or {}).get("what", "")))
        for n, r in self.st["robots"].items():
            say("  %s at (%s, %s), heading %s%s" % (n, r.get("x"), r.get("y"), r.get("h", "?"),
                                                    "  KEPT OUT: " + self.st["kept_out"][n] if n in self.st["kept_out"] else ""))

    def close(self):
        self.drop_eye()
        self.drop_bench()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=["run", "step", "turncheck", "status", "stop", "reset", "calibrate"])
    ap.add_argument("arg", nargs="?", help="step: L0..L6; turncheck: the robot")
    ap.add_argument("--from", dest="start", help="run: start at this step")
    ap.add_argument("--pause", action="store_true", help="run: wait for Enter before each step")
    ap.add_argument("--robots", default="", help="only these robots, e.g. Left,Right")
    ap.add_argument("--attended", action="store_true", help="someone is at the board (L6)")
    ap.add_argument("--ignore", default="", help="L0: robots heard on the WiFi but NOT on the board (Nick's word)")
    ap.add_argument("--robot", action="append", default=[], help="robot IP (repeatable)")
    ap.add_argument("--stream", default="127.0.0.1:8000", help="the recorder's /live")
    ap.add_argument("--calib", default=os.path.join(REPO, "tools", "experiment", "data",
                                                    "overhead_floorcal_roam1.json"))
    ap.add_argument("--side-stream", default="127.0.0.1:8001", help="the recorder's side camera /live (camera 1)")
    ap.add_argument("--side-calib", default="", help="the side camera's floor calibration (setup page); none: the "
                                                      "overhead camera alone")
    ap.add_argument("--no-lights", action="store_true", help="no lights-as-markers fallback (and no steady lights)")
    ap.add_argument("--no-facing", action="store_true",
                    help="no facing check in the find step (which way each robot faces, from its lights: facing.py)")
    ap.add_argument("--sim-side-bias", default="", metavar="DX,DY",
                    help="--dry: the simulated side camera reads every robot this far off (29 Oct night: about -5,5)")
    ap.add_argument("--sim-washout", action="store_true", help="--dry: the simulated board washed out under the lamp "
                                                               "for the overhead camera (11:20), the side camera on")
    ap.add_argument("--sim-no-side", action="store_true", help="--dry: no simulated side camera")
    ap.add_argument("--dir", help="the ladder's folder (default logs/<date>-ladder)")
    ap.add_argument("--dry", action="store_true", help="the simulator as the board")
    ap.add_argument("--seed", type=int, default=7, help="--dry: where the simulated robots start")
    ap.add_argument("--turn-err", action="append", default=[], metavar="NAME=PCT", help="--dry: a robot's turns off")
    ap.add_argument("--sim-calibrated", action="store_true", help="--dry: the robots start calibrated (quick tests)")
    ap.add_argument("--full", action="store_true", help="L1 / calibrate: a full calibration even for a robot "
                                                        "calibrated today on this power-on")
    ap.add_argument("--day-state", default="", help="today's calibration record (default ~/.config/mirlt/day/<date>"
                                                    ".json; dry runs: ~/.config/mirlt/day-dry/<date>.json)")
    ap.add_argument("--sim-place", action="append", default=[], metavar="NAME=X,Y,DEG",
                    help="--dry: put that robot there instead of a random spot (repeatable)")
    ap.add_argument("--sim-from", default="", help="--dry: use the simulated board already running in that "
                                                   "folder (the same robots, the same power-on: a second session)")
    a = ap.parse_args(argv)

    def hup(*_):
        raise KeyboardInterrupt()
    import portable as PT_
    PT_.on_hangup(hup)                         # the SSH link dropped: stop every robot as Ctrl+C does (e34: not Windows)
    signal.signal(signal.SIGTERM, hup)
    L = None
    try:
        L = Ladder(a)
        if a.what == "status":
            L.status()
            return 0
        if a.what == "stop":
            L.stop_dry()
            say("Stopped the simulated board." if a.dry else "Nothing to stop (the robots stop when a step ends).")
            return 0
        if a.what == "reset":
            L.stop_dry()
            os.remove(L.state_path) if os.path.exists(L.state_path) else None
            say("Ladder state cleared: the next run starts at L0.")
            return 0
        if a.what == "turncheck":
            n = a.arg or "Center"
            sub = L.sub("turncheck-" + n)
            L.find_all(sub)
            ok, _ = L.turncheck(n, sub)
            say("TURN CHECK %s: %s" % (n, "PASS" if ok else "FAIL"))
            return 0 if ok else 1
        if a.what == "step":
            ok = L.run_step((a.arg or "L0").upper())
            return 0 if ok else 1
        if a.what == "calibrate":
            ok = L.calibrate_all()
            return 0 if ok else 1
        ok = L.run(a.start.upper() if a.start else None, a.pause)
        return 0 if ok else 1
    except LadderStop as e:
        say("\nSTOPPED: %s" % e)
        return 1
    except KeyboardInterrupt:
        say("\nStopped (Ctrl+C or the connection dropped): every robot was sent stop.")
        return 130
    finally:
        if L is not None:
            L.close()


if __name__ == "__main__":
    import idle_after_run as IA     # (e13) robots asleep 10 min after the run ends if no new run starts
    with (IA.track("ladder") if sys.argv[1:2] and sys.argv[1] in ("run", "step", "turncheck", "calibrate") else
          IA.contextlib.nullcontext()):
        _rc = main()
    sys.exit(_rc)
