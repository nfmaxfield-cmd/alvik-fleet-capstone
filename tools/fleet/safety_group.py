#!/usr/bin/env python3
"""The Safety group (e18, Nick 12 Nov, decision 2): every safety switch of the fleet in ONE place.

    python3 tools/fleet/safety_group.py show        # each switch, what it does, its value now and its old way
    python3 tools/fleet/safety_group.py doc         # the same as a Markdown table (docs/how-to/safety-group.md)
    python3 tools/fleet/safety_group.py env NAME=0  # the export line for one switch (the old way back)
    python3 tools/fleet/safety_group.py exports     # the switches set in this shell, K=V (run-fleet-pi.sh's tmux)

Every switch is decided automatically by default (the value in DEFAULT below) and lives out of a new user's way:
nothing has to be set for a normal run. Each one keeps its old behaviour behind it (CLAUDE.md "keep features, switch
them off"), reached in one of two ways, the first that is set wins:
  1. the environment variable for one run (on the Pi: `MIRLT_NEVER_STILL=0 ./run-fleet-pi.sh freeroam`);
  2. Mission Control's Run screen > More > Safety box, saved into the Pi's ~/.config/mirlt/safety.json (MIRLT_CONF_DIR):
     every run on that Pi then uses it (free roam, missions, calibration) until it is set back to "auto".

The code reads each switch through flag() / value() here, so the default lives in this one table: a test checks that
every MIRLT_* switch the safety code reads is listed here (tools/fleet/tests/test_e18_safety_blind.py).

Changelog
  2026-11-12e18  first version: the group, the e18 switches (out-and-back identity drive, never still in missions and
                 calibration, a doubtful heading beside a known / unknown neighbour, lost robots first, the blind-drive
                 allowance, calibration saved at every run end) and the earlier safety switches gathered from
                 freeroam_core, safety_rules, tracking_layer, run_plan, calib_run and mission_run.
  2026-11-12e19  the Fable audit (e19): MIRLT_HANG_RECOVERY (H6) and the e19 switches listed with "e19" in their row;
                 (audit 8) each switch takes only its two choices or auto (normalize; a typed "Auto" no longer turns a
                 switch on), refusals said at the start; missions, calibration and the frame watch read through here.
  2026-11-12e20  learned camera trust (e20): MIRLT_CAMERA_TRUST, MIRLT_ODO_LEARN_TRUST, MIRLT_DETECTOR_ROUTE,
                 MIRLT_MOTION_HEADING; MIRLT_PAIR_STAND_PART (a close pair standing apart is parted).
  2026-11-12e21  one error shape (e21): MIRLT_ERROR_SHAPE, MIRLT_STAGES, MIRLT_LOST_CREEP (the creep with no edge
                 rule, now off), MIRLT_SHAPE_PLAN, MIRLT_CONSISTENT_ESCAPE, MIRLT_INWARD_TWO_HEADINGS,
                 MIRLT_CAMERA_VERDICT (per camera), MIRLT_BRIDGE_PER_CAMERA, MIRLT_FW_FILTER_PARAMS.
  2026-11-13e21b MIRLT_CAMERA_VERDICT's automatic default is "whole" (e19's one verdict): in the 25-run comparison the
                 per-camera verdict let robots drive on a faulty camera's names (8 falls against 3, harsh and wrong-name
                 runs); per_camera stays one switch away. MIRLT_PAIR_STAND_PART and MIRLT_UNCONF_REVERSE stay on (their
                 "off" runs: more falls and stands; e21 report section 9).
  2026-11-16ko   MIRLT_KEEPOUT_ROOM: the paths keep the edge rule's room (track error + stopping distance) from a site's
                 keep-outs, not the body and 1.5 cm only (school Visit points ran into the outlet plates, 16 Nov).
  2026-11-19e23  the fixes for Jay-Sun's school runs of 16 / 18 Nov: MIRLT_STOP_UNNAMED, MIRLT_CAMERA_PROBE,
                 MIRLT_MOVE_CHECK, MIRLT_IMPROVE_SKIP_OVER, MIRLT_PLAN_AHEAD, MIRLT_POINT_CREDIT, MIRLT_OLD_FIX,
                 MIRLT_EDGE_SLOW_END, MIRLT_BIND_CAMS, MIRLT_WAKE_WAIT, MIRLT_VISIT_UNSEEN.
  2026-11-19e23b MIRLT_VEER_AT_POINT (found while finishing e23): a robot standing in its dwell at a point is not sent
                 on the veer stage's early turn-back when the camera loses it.
  2026-11-19e23c the audit of e23: MIRLT_STOP_NO_ANSWER, MIRLT_OLD_FIX_JUMPS, MIRLT_REACH_TOL, MIRLT_WAKE_PARTIAL;
                 MIRLT_WAKE_WAIT's and MIRLT_STOP_UNNAMED's words corrected to what the code does.
  2026-11-24e24  the school runs of 23 Nov and the usability audit (e24): MIRLT_TURN_HEADING (heading checked by the
                 camera after every turn), MIRLT_SIGINT_RESTORE, MIRLT_WRAPUP_GUARD, MIRLT_VEER_RULE and
                 MIRLT_BLIND_STANDING (picture stalls: slow, or stay put), MIRLT_PLAN_FAST, MIRLT_POINT_RETRY,
                 MIRLT_HELD_POINTS, MIRLT_REJOIN_CAP, MIRLT_REJOIN_STRANDED, MIRLT_BATTERY_LOW, MIRLT_VISIT_TIME_LIMIT,
                 MIRLT_CALIBRATED_CORR, MIRLT_NAMING_SETTLE, MIRLT_DWELL_PLACE, MIRLT_CRAWL_AGAIN.
  2026-12-04e24b the audit of e24 and the school runs of 30 Nov: MIRLT_POINT_LISTED, MIRLT_REJOIN_STALL,
                 MIRLT_STOP_CUT, MIRLT_VISIT_LIMIT_FLOOR, MIRLT_HEAD_BOUND, MIRLT_GUARD_IN_TURN, MIRLT_BLIND_KEEPOUT;
                 the words of MIRLT_TURN_HEADING, MIRLT_VEER_RULE and MIRLT_VISIT_TIME_LIMIT say what the code does now.
  2026-12-04e25  the home free roam of 4 Dec (e25): MIRLT_TILT_LOW_END, MIRLT_TILT_RAISE, MIRLT_PITCH_SIGN,
                 MIRLT_ROLL_SIGN (tilt recovery by the low end), and the switches listed with "e25" in their row.
  2026-12-05e25b the audit of e25: MIRLT_TILT_FIRST, MIRLT_ID_DRIVE_CONE, MIRLT_ID_DRIVE_REFUSED (F15, a hand-moved
                 robot hung at an edge), MIRLT_TILT_RECOVER and MIRLT_TILT_PARAMS_PUSH (F8, the tilt settings sent at
                 every run start), MIRLT_POSE_SET_BODY_FIRST, MIRLT_POSE_SET_LOST_BELIEF (off) and MIRLT_POSE_REFUSAL_HONOURED (F3, pose sets onto
                 another robot's body), MIRLT_HEADING_UNKNOWN_SAFE and MIRLT_BACKOUT_ON_BOARD (found while
                 checking F15 with the stricter simulator); MIRLT_DROP_MARKS, MIRLT_LIFT_SEARCH, MIRLT_HUNG_OWN_SENSORS,
                 MIRLT_TILT_ROBOT_AWAY, MIRLT_WHEELS_CHECK (the overnight run of 4 Dec, N1-N6); MIRLT_PITCH_SIGN's words
                 say it is sent to the robots too.
  2026-12-05e26  tracking and planning rebuilt (e26): MIRLT_FIX_FORWARD, MIRLT_REFIT, MIRLT_FRAMES_IN,
                 MIRLT_LINK_PROCESS (MIRLT_WD_STRETCH not applied with it), MIRLT_DRIFT_MODEL, MIRLT_BLIND_PATH,
                 MIRLT_ID_AUTHORITY, MIRLT_HEADING_LEG_CHECK, MIRLT_SMOOTH_CORRECT, MIRLT_PLANNER, MIRLT_SPEED_RULE,
                 MIRLT_PLAN_ORDER, MIRLT_CREEP_RESERVED, MIRLT_SITE_MARGIN, MIRLT_ROAM_AIM, MIRLT_VISIT_EXEC.
  2026-12-05e26b MIRLT_OLD_FW defaults to refuse: no start on old or unknown firmware (Nick 5 Dec 10:07).
  2026-12-05e26d home 5 Dec (Center kept out and parked mid-board): MIRLT_PARKED_KEEPOUT, MIRLT_OBSTACLE_POINTS,
                 MIRLT_ZEROS_END, MIRLT_KEPT_OUT_LOUD, MIRLT_LINK_START, MIRLT_BAD_LEVEL.
  2026-12-09e28  the home 4-hour run of 5 Dec and Nick's steady-error goal (e28): MIRLT_SLIP_WATCH, MIRLT_EDGE_WORSE,
                 MIRLT_EDGE_SETTLE, MIRLT_RESCUE_EDGE, MIRLT_HUNG_TRIES, MIRLT_TILT_ESCAPE_EDGE, MIRLT_HEADING_HAZARD,
                 MIRLT_PASS_PROFILE, MIRLT_STEADY_LEARN, MIRLT_STEADY_SAVE. e28b: MIRLT_MOTION_SIGN, MIRLT_TILT_HEADING (off), MIRLT_ID_SIG_TURNED, MIRLT_STEADY_PIECE.
  2026-12-10e29  the 10 Dec home run (robots stood 81 %: a 6.9 s pass): MIRLT_PASS_FAST, MIRLT_RAW_BATCH,
                 MIRLT_PASS_CLOCK, MIRLT_HORIZON, MIRLT_SIDE_HEADING, MIRLT_CREEP_TRACK, MIRLT_CURVE_WHY.
  2026-12-10coord the coord analysis: MIRLT_COORD (menu by default; spread, train, lanes, pvd prototypes; tools/fleet/coord.py),
                 MIRLT_STALE_DOUBT (path by default; odo: a late fix's doubt from the odometry's drift),
                 MIRLT_FLOW_FIXES (0 by default; 1: the e29 home run's three continuous-driving fixes), MIRLT_PHANTOM_CHECK
                 (0 by default; 1: camera objects are suspects the robots look at and touch; phantom.py).
  2026-12-10e30  e30 (Claude's decision under Nick's 10 Dec hand-over, docs/build-reports/coord-analysis.md): the home
                 defaults become MIRLT_COORD=train, MIRLT_FLOW_FIXES=1, MIRLT_STALE_DOUBT=odo (old: menu, 0, path);
                 odo's drift is the 10 Dec runs' measured slope (tools/analysis/drift_rate.py). New: MIRLT_TRAIN_LANES
                 (the loop's inner lanes, a way round, the slow crawl), MIRLT_TRAIN_PURSUIT (a train robot with no
                 piece pursues the loop instead of creeping; a paused search is planned first), MIRLT_SIDE_STALL (a
                 stall near a side tracks back at once; a failed tail-low recovery tries reverse and pivots next).
  2026-12-10e31  e31 (the e30 home run of 10 Dec evening, docs/results/home-2026-12-10-e30): MIRLT_CAM_CLOCK (each
                 camera's own time offset, learned against the robots' odometry), MIRLT_LATE_DRIFT (the late-fix rule on
                 the measured 0.113 cm per cm), MIRLT_LOOP_INSET (the loop as far in as the edge rule needs at the
                 robots' measured doubt), MIRLT_TRAIN_SLOTS (clock-hand slots on the loop; a stood robot is passed),
                 MIRLT_NOISE_GATES (off plan and "unsure near an edge" above the measured own-vs-camera noise).
  2026-12-11e31b e31 after the battery-out run of 10-11 Dec (docs/results/home-2026-12-10-e30-battery): health
                 monitoring and parking. MIRLT_PARK_FIRST (the battery floor checked first for every robot each tick),
                 MIRLT_SLEEP_CONFIRM (a parked robot is put to sleep only after its stop is confirmed, retried until it
                 is silent), MIRLT_PARK_OFF_LOOP (park in a corner pocket outside the loop), MIRLT_WHEEL_FAIL (a wheel
                 that stops turning while the other turns is a failed wheel: parked, pushed, no calibration saved),
                 MIRLT_CAL_SAVE_GUARD (end-of-run calibration refused for a failed wheel or mostly failed drives),
                 MIRLT_TRAIN_HOLD (a blocked train robot holds its place on the loop instead of circling or escaping
                 into the middle; tried, worse in the gates: off by default), MIRLT_LOST_FRAMES (both cameras' frames kept at every lost / seen-again moment,
                 labelled, for the detector), MIRLT_REC_RESTART (the recorder restarted when its pictures stop),
                 MIRLT_L0_RETRY (a robot its lights do not find is looked for again, then the run starts with the
                 robots found), MIRLT_HEALTH_CHECK (a pre-run check: each wheel both ways, battery, cameras live).
  2026-12-11e32  e32 (11 Dec: two robots' wheels became intermittent after long stalls; the 08:31 run's analysis,
                 docs/results/home-2026-12-11-e31b): MIRLT_STALL_GUARD (a wheel commanded but not turning: stop, back off,
                 no same push again, a repeat is a failed wheel), MIRLT_FW_STALL_CUT (firmware 2026-12-11e32's own stall
                 cut), MIRLT_ROBOT_CLEARANCE (parked robots kept a front stop's reach further), MIRLT_HEALTH_WHEELS (the
                 health check by timed wheel moves the firmware runs before calibration), MIRLT_ODO_SAVE_GUARD (no
                 odometry record saved for a robot whose wheel stalls or failed), MIRLT_CAM_CLOCK_SMOOTH (the camera clock
                 smoothed, rate-limited, one reference, fitted off the pass), MIRLT_HEADING_GATE (the course check on 3 s
                 with a noise-derived line; side-camera resets need forward motion and agreeing cameras), MIRLT_CAM_BIAS
                 (the camera-to-camera position bias learned from standing robots), MIRLT_USB_WATCH (silent cameras: USB
                 devices checked; the Pi's throttle flags read at start and end).
  2026-12-14e34  e34 (the new 8 x 8 ft table with six robots on a laptop, 16 Dec; the 11 Dec off-plan halts; the 14 Dec
                 runs): MIRLT_OFFPLAN_STEER, MIRLT_EDGE_POLICY, MIRLT_NAMED_ROBOTS, MIRLT_RAW_RATE, MIRLT_LIGHT_DEGRADE.
  2026-12-12e33  e33 (the 4-hour run of 11 Dec 19:05, docs/results/home-2026-12-11-e32-right-4h): MIRLT_HDCHECK_UNSTICK
                 (a heading check never stuck at its crawl), MIRLT_ROAM_ALARM (no roaming piece for N: said and pushed),
                 MIRLT_STALL_CMD (the Pi judges a wheel only when commanded >= 5 rpm), MIRLT_OLD_CLOCK (the one camera
                 clock held while the smoothing runs), MIRLT_HEADING_SOURCES (no heading from curved chords, reverse
                 starts or right after a contact call), MIRLT_PARKED_REID (a hand-moved parked robot named again),
                 MIRLT_SLIP_TILT (slip's tilt sign against its own driving noise), MIRLT_OFFPLAN_SCATTER (the off-plan
                 distance from speed and scatter), MIRLT_CAM_BIAS_TRACK (camera bias along / across the track).
  2026-12-15e35  e35 (the first day on the 8 x 8 ft table with six new robots; the 14 Dec home run): MIRLT_PARK_ON_BOARD
                 and the other switches listed with "e35" in their row.
  2026-12-17e36  e36 (Jay-Sun's school Visit points runs of 16 Dec): MIRLT_CAM_GUARD_COMPARE, MIRLT_CAM_GUARD_LIMIT,
                 MIRLT_CAM_GUARD_RESET (the camera guard at the picture's own time, its limit measured, its reset
                 carried forward), MIRLT_QUIET_NEVER_END (a run never ends because robots are quiet),
                 MIRLT_BATTERY_RECHECK (one battery rule for the start and the re-check), MIRLT_HAZARD_EVIDENCE (a
                 refused step does not mark a place as a hazard), MIRLT_POINT_FIX_TIME (a stop measured at the stop),
                 MIRLT_HAZARD_RECHECK (a hazard lifted by a drive that moves from inside it), MIRLT_SAME_POINT_VISIT (a
                 stop where the robot already stands is not a new visit).
  2026-12-17e37  e37 (fleet continuity: two and three robots' drives broken up every few seconds, 10-11 Dec):
                 MIRLT_YIELD_NOW (the never-still pause as long as the pose needs), MIRLT_YIELD_LOOP (circles while its
                 search is paused instead of running out), MIRLT_GIVE_WAY (a short slow arc out of the way when
                 nothing fits, no loop disc), MIRLT_LATE_CRAWL (late fixes: the slowest crawl where it fits).
  2026-12-05e26a the e26 audit: MIRLT_OLD_FW (a robot on firmware older than 2026-12-04e25 is flagged, and the e26
                 planning parts go back to e25b's way for that run).
"""
import os
import sys

VERSION = "safety-group-2026-12-17e38"   # e38: MIRLT_VISIT_SPEED (the derived drive speed), MIRLT_STOP_APPROACH_LOG. Before: "safety-group-2026-12-17e36e37"   # e36 (school Visit points runs of 16 Dec) and e37 (fleet continuity) merged; see the changelog above

# Each row: env name, default (automatic), the old way's value, the areas it touches, what it does (plain words),
# the build that added it. "areas": F free roam, M missions (run_plan, School Visit tours), C calibration, T tracking
# layer (every run type that names camera sightings).
SWITCHES = [
    # -- never still and never give up -----------------------------------------------------------------------------
    ("MIRLT_NEVER_STILL", "1", "0", "F M C",
     "Held, unsure, lost or needs-a-hand robots keep making small slow moves toward safety and being found (step and "
     "speed scaled by their doubt); 0: the e16 hold-and-wait everywhere", "e17 (free roam), e18 (missions, calibration)"),
    ("MIRLT_HELD_NEVER_END", "1", "0", "M",
     "Every robot held never ends a mission by itself; 0: the 90 s wait and the keep-going cap", "e16"),
    ("MIRLT_EDGE_PARK", "0", "1", "F",
     "1: a robot held at an edge for 60 s is parked for the rest of the run (e12); 0: it stays in and rejoins", "e13"),
    ("MIRLT_PARK_GIVEUP", "0", "1", "C",
     "1: parking after a calibration gives up on a lost tag (e13); 0: never gives up", "e14"),
    ("MIRLT_CALIB_GIVEUP", "0", "1", "C",
     "1: a calibration whose roof tag is lost ends after 30 s (e12); 0: held, never gives up", "e13"),
    ("MIRLT_HANG_RECOVERY", "grow", "e08", "F",
     "A robot hung at an edge is never given up on: it first tries the opposite of what tilted it (backed over: forward "
     "in; turned: the other way), forward tries whenever its nose points inward (the tilt stop raised for that step), and "
     "each new round of tries is longer and wider, one derived pause after the last; a failed try is remembered only "
     "within its round. e08: the fixed reverse / pivot tries, a 20 s hold, failures remembered for ever", "e19 (audit H6)"),
    ("MIRLT_TILT_LOW_END", "1", "0", "F",
     "(home 4 Dec: Center hung tail-out for 4 min) A tilted robot first drives straight away from its LOW end, judged "
     "from its own pitch (tail low: forward; nose low: backward), without waiting for the camera to agree; recovery "
     "moves do not count the keep-outs this same tilt placed and may leave a keep-out without ending clear of it. 0: "
     "e19 (the tries need the camera's inward direction and end clear of every keep-out)", "e25"),
    ("MIRLT_TILT_RAISE", "measured", "cap9", "F",
     "For one recovery step the robot's tilt stop is raised to the tilt measured now + 2 deg, whatever the hang reads "
     "(4 Dec: 11.3 deg). cap9: never above 9 deg (e08), which refused every try at a steeper hang", "e25"),
    ("MIRLT_PITCH_SIGN", "-1", "1", "F",
     "Which sign of pitch a RAISED NOSE reads on the robots. -1 was inferred from the 4 Dec run; the bench check in "
     "the e25 report settles it (tip one robot nose-up by hand and read pitch). 1: the opposite. (e25b) Also sent to the "
     "robots at every run start as `set tilt_pitch_sign`, so the Pi and the robots always agree", "e25"),
    ("MIRLT_TILT_RECOVER", "1", "0", "F M",
     "(firmware 2026-12-04e25) Sent to every robot at every run start as `set tilt_recover`: 1, a tilted robot may start "
     "and keep running the straight drive away from its low end; 0, only a backward drive, as firmware 2026-11-05d. The "
     "rollback if the bench check or a run shows the low-end rule misbehaving", "e25b"),
    ("MIRLT_TILT_PARAMS_PUSH", "1", "0", "F M",
     "(audit of e25, F8: a robot's `save` keeps only its five calibration names, so a hand-typed `set tilt_pitch_sign` "
     "is lost at a power-off) The Pi sends `set tilt_pitch_sign` (MIRLT_PITCH_SIGN) and `set tilt_recover` "
     "(MIRLT_TILT_RECOVER) at every run start and robot restart; older firmware ignores them. 0: e25 (not sent: the "
     "robots use their own defaults, -1 and 1)", "e25b"),
    ("MIRLT_ROLL_SIGN", "1", "-1", "F",
     "Which sign of roll a robot's LEFT side low reads. Not yet observed (chosen); the same bench check settles it. It "
     "only matters for telling a side-low hang from an end-low one", "e25"),
    ("MIRLT_EDGE_NO_SPOT_TURN", "1", "0", "F",
     "(home 4 Dec: the ninth turn on the spot in 3 minutes, 8.6 cm from the edge, tipped Center) The self-rescue ladder "
     "never turns a robot on the spot where a corner could reach the edge (the nearest edge by the camera, its own pose "
     "and the fused pose, less the camera's noise, under the turning clearance): it drives straight the way both the "
     "camera and its own pose call inward, or a short out-and-back along its heading. 0: e22's 20 deg wiggle", "e25"),
    ("MIRLT_DOUBT_BOUND", "wheels", "age", "F",
     "(home 4 Dec: doubt of 468 cm on a 122 cm board) A robot's doubt while it waits for a fix grows only by what its "
     "own wheels drove since the last one (not 10 cm a second), no doubt or error shape reaches past the board's far "
     "corner, a turn on the spot or a standing robot adds no driven distance to its shape, and the ladder's wait uses "
     "the fleet's quickest measured camera answer. age: e24b (10 cm a second, unbounded; each robot's own gaps)", "e25"),
    ("MIRLT_RESCUE_FAIR", "1", "0", "F",
     "(home 4 Dec: Right took one ladder step in 2 h 12 min while Left stepped every 8-14 s) Lost robots take turns: "
     "one that was held back because another robot's identity move was being watched is queued and steps before that "
     "robot steps again. 0: e22 (whoever is free first)", "e25"),
    ("MIRLT_REVOKE_WHEELS", "1", "0", "T",
     "(home 4 Dec 07:55: Right's true correction was revoked one second later) 'The camera spot stayed while it drove' "
     "counts only what the robot's wheels drove: a pose set from the camera while it stood is not a drive. 0: e17 (any "
     "change of its own pose counts)", "e25"),
    ("MIRLT_POSE_SET_GUARD", "1", "0", "F T",
     "(home 4 Dec 06:45:23: 'moved while parked' put Left on Right's body) Every pose set goes through the identity "
     "guard: a parked robot the camera saw move further than another robot's bump moves one (8.1 cm, measured), or to "
     "a spot another robot could be on, is not believed until it has proven who it is (its identity light, else a "
     "check drive); no pose is ever set onto another robot's body. While its proof is pending a standing sighting does "
     "not name it, and a wiggle names nobody while another robot nobody has a sighting for moved too. 0: e09-e24b (the "
     "camera's spot taken at once)", "e25"),
    ("MIRLT_POSE_SET_BODY_FIRST", "1", "0", "F",
     "(audit of e25, F3: pair_hand seed 6, 14 of 24 pose sets onto another robot's body) The last gate before a pose set "
     "checks every other robot's body FIRST, before any identity proof (a joint assignment or a pair-part proof can be "
     "wrong), and a lost robot's body counts too: its last sighting (while its wheels have not driven a body's width "
     "since); its believed pose only with MIRLT_POSE_SET_LOST_BELIEF=1. Only a proof the robot made itself (its light, its own motion seen, a person's "
     "click) may take a spot a LOST robot is only believed on; that robot then proves who it is. 0: e25 (a fresh "
     "proof passed at once; only found robots' bodies were checked)", "e25b"),
    ("MIRLT_POSE_SET_LOST_BELIEF", "0", "1", "F",
     "(audit of e25, F3; off by default) 1: a LOST robot's believed pose also blocks pose sets onto it, as the audit "
     "suggested. Off because in the simulator's hand-move case the two touching robots' believed poses (1 cm apart) sat "
     "on the other robot's true spot and refused every correct set (4 of 8 seeds passed instead of 5, 10 sets onto "
     "another body instead of 1). Its last sighting blocks either way", "e25b"),
    ("MIRLT_POSE_REFUSAL_HONOURED", "1", "0", "F",
     "(audit of e25, F3) A pose set the gate refused changes nothing on the Pi either: its error shape is not anchored "
     "there, its own pose and history are not moved there, its filter is not reset there, it stays lost. 0: e25 (the "
     "callers carried on as if the set had gone)", "e25b"),
    ("MIRLT_ID_LIGHT", "1", "0", "F",
     "(Nick 4 Dec) A robot proves who it is by its lights: the Pi asks one robot to hold its top lights steady for 1.5 s "
     "(firmware 2026-12-04e25, `idl`) and the camera finds the one spot that stopped blinking. No movement, about 2 s. "
     "Robots on older firmware are found by a check drive instead. 0: never asked", "e25"),
    ("MIRLT_JOINT_ID", "1", "0", "F",
     "(home 4 Dec: 1,218 sightings refused as ambiguous, two robots touching for 13 min) Unresolved robots and the "
     "steady sightings nobody else stands on are assigned together: when one assignment is shorter than every other "
     "by a body width each robot takes its sighting; when it is not, a robot's identity light is asked, and the last "
     "robot takes the last sighting. 0: e22 (each sighting judged alone, refused when it fits two shapes)", "e25"),
    ("MIRLT_PAIR_PART", "1", "0", "F",
     "(Nick 4 Dec) Touching or ambiguous robots with no identity light: the one with the most room drives straight "
     "away slowly, never further than the room every sighting leaves to an edge, while the other stands; the sighting "
     "that moves is that robot. 0: e22 (turns on the spot only)", "e25"),
    ("MIRLT_TILT_FIRST", "1", "0", "F",
     "(audit of e25, F15: a carried robot set down facing the edge hung for 248 s) A tilted robot takes its tilt "
     "recovery before any self-rescue or identity step, lost or not; a hung robot is never chosen to make an identity "
     "drive. 0: e25 (a lost robot's search and identity drives went first, its recovery never ran)", "e25b"),
    ("MIRLT_ID_DRIVE_CONE", "1", "0", "F",
     "(audit of e25, F15) The identity drive's room to the edge is checked over every heading the robot may really have "
     "(its heading +- its heading doubt), and a sighting outside its error shape (only a hand could have put it there, "
     "and a hand turns it too) counts every direction. 0: e25 (along its believed heading only)", "e25b"),
    ("MIRLT_HEADING_UNKNOWN_SAFE", "1", "0", "F",
     "(e25b, the carried-and-turned robot at an edge: a creep turned on the spot 3.9 cm from the edge, then a recovery "
     "drive on a heading 113 deg off took it over) Where a hand may have turned a robot (its pose corrected further than "
     "a fix may correct it without proof, or a lost robot seen that far from its own pose), nothing near an edge is "
     "driven on its heading: an identity drive or a creep only as far as the board allows in ANY direction, of the "
     "recovery tries only the drive away from its low end (judged in its own frame); and no creep turns on the spot "
     "where a corner can reach the edge. 0: e25", "e25b"),
    ("MIRLT_BACKOUT_ON_BOARD", "1", "0", "F",
     "(e25b, found with the stricter simulator: a reverse 'along its own track' was aimed 6.5 cm past the board's edge, "
     "the track laid onto a pose that had been corrected) A reverse along its own track never ends nearer the edge "
     "than it starts. 0: e16 (the farthest point of the track that the chord follows)", "e25b"),
    ("MIRLT_DROP_MARKS", "guarded", "e10", "F",
     "(the night run of 4 Dec, N1: the run's edge a median 14.6 cm away against a real 49) A drop felt by the edge guard "
     "is marked on the workspace map only while the robot's heading is confirmed (not lost, no correction pending), as "
     "deep as its position doubt (not a fixed 30 cm), and a robot's camera track through drop cells clears them. "
     "e10: every drop marked 30 cm deep along its heading, never cleared", "e25b"),
    ("MIRLT_LIFT_SEARCH", "0", "1", "F",
     "(the night run, N2: Right lifted and put down in plain view, unfound for 593 s) All three line sensors off the "
     "floor while its wheels stand, then on it again within 3 s, is a lift (the robot's own lifted flag never fired); "
     "1: it is then lost, its heading unknown, and searched for over the whole board until found. Off by default: in the simulator it left a carried robot never named in 1 of 4 runs "
     "(carry_edge seed 4) that is named in 18 s without it; the lift is still seen and logged ('lifted' in the events)",
     "e25b"),
    ("MIRLT_HUNG_OWN_SENSORS", "1", "0", "F",
     "(the night run, N4: 109 recovery rounds refused by keep-outs placed along a wrong heading) A hung robot whose "
     "line sensors read floor ahead is not stopped by a keep-out ahead of it from driving forward off the hang. 0: "
     "every keep-out blocks", "e25b"),
    ("MIRLT_TILT_ROBOT_AWAY", "1", "0", "F",
     "(the night run, N6: Right tilted on Center was told 'at the board's edge' and drove into Center) A robot tilted "
     "against another robot (touching, its body clear of every edge) places no edge keep-out, is said to be tilted "
     "against that robot, and first drives straight away from it. 0: treated as an edge hang", "e25b"),
    ("MIRLT_WHEELS_CHECK", "1", "0", "F",
     "(the night run, N3: 'its wheels did not move' written while Right's wheels drove 44 cm) A correction from the "
     "camera says how far its raw wheels turned since its own pose last agreed, and a far one made while they drove "
     "marks its heading as unknown. 0: always 'its wheels did not move'", "e25b"),
    ("MIRLT_ID_DRIVE_REFUSED", "1", "0", "F",
     "(audit of e25, F15: the same 7 cm forward drive re-sent every 6 s to a hung robot) An identity drive the robot "
     "refused or stopped for tilt is a failed try: remembered where it stood and never sent again from there. 0: e25 "
     "(re-sent)", "e25b"),
    ("MIRLT_PLAN_MEMO", "1", "0", "F",
     "(home 4 Dec: the planner's pass took 1.34 s, the robots' watchdog cut 352 moves) A standing robot for which no "
     "curve fits does not search all its candidate curves again every tick: the search is repeated when its pose, its "
     "lost state, the other robots or the keep-outs changed, or after one ladder wait. 0: e22 (every tick)", "e25"),
    ("MIRLT_WD_STRETCH", "1", "0", "F",
     "(home 4 Dec: 352 of 3,673 moves cut by the robots' 1.5 s watchdog while the planner's pass took 1.3-4 s) While "
     "the planner's own pass is slower than the watchdog allows, the watchdog is stretched to the measured pass (its "
     "slowest 1 in 20 x 1.3, at most 6 s) and every drive is sent that much slower, so a robot covers no more ground "
     "unsteered than before. 0: always 1.5 s. (e26) Not applied while MIRLT_LINK_PROCESS=separate: the link process "
     "feeds the watchdog and each robot's committed path ends in a reserved stop", "e25, e26"),
    ("MIRLT_LIGHT_ADAPT", "1", "0", "F T",
     "(Nick 4 Dec: the basement window; the system must adapt to much bigger brightness shifts) The camera tracker "
     "re-learns the room's light as it changes: the whole picture's brightness factor against its floor memory, and a "
     "map of local patches (a window's light, a shadow), both measured every few pictures and taken out before robots "
     "are looked for. 0: one added number for the whole picture (before e25)", "e25"),
    ("MIRLT_ASK_UNATTENDED", "0", "1", "F",
     "1: keeps asking a person when nobody answers; 0: decides by itself after 30 s", "e16"),
    # -- telling robots apart, trusting the camera -------------------------------------------------------------------
    ("MIRLT_ELIMINATE", "1", "0", "T",
     "A steady sighting nobody else can claim names the one unaccounted robot (on probation)", "e17"),
    ("MIRLT_OUTBACK_ID", "1", "0", "T F",
     "Two or more robots unaccounted and the wiggle cannot tell them apart: one at a time drives a short slow straight "
     "out-and-back (2-4 cm, from the camera's measured noise) so the camera sees which sighting moved", "e18"),
    ("MIRLT_OUTBACK_SOUND", "1", "0", "T F",
     "(audit H3) The out-and-back is as long as the camera's measured noise needs (it may pass 4 cm; up to 12 cm), "
     "refused where there is no room for that length (never shortened below it), and 'moved' is judged on the median of "
     "the sightings at the time the robot's own wheels say it was out (a robot whose own track did not move names "
     "nobody). 0: e18 (2-4 cm, the 3 farthest sightings)", "e19"),
    ("MIRLT_OUTBACK_INWARD", "1", "0", "F",
     "(Nick 12 Nov) A robot near or half over an edge gets an inward-only out-and-back (forward or back, whichever takes "
     "every place the camera might have it further in). 0: e18 (refused near an edge)", "e19"),
    ("MIRLT_ID_PAUSE", "1", "0", "F",
     "(Nick asked 'why unnamed, fix it'; his answer pending: on by default, flip it here) With two or more robots "
     "unaccounted, an unnamed robot pauses its never-still creeps for a few seconds (the camera's steady time plus one "
     "identity move) ONLY while it is being identified, then never still resumes. 0: e18 (creeps go on)", "e19"),
    ("MIRLT_ELIM_PAIR_GUARD", "1", "0", "T",
     "The elimination counts robots in a close pass as unaccounted too, and never gives a spot that lies on another "
     "robot's own pose (within the 6 cm fix gate) to an unaccounted robot (5 Nov 14:55: Right corrected onto Left's spot "
     "56 cm away)", "e18 (replay of all home runs)"),
    ("MIRLT_FAR_NAMED_CORRECT", "1", "0", "F",
     "A standing robot the layer keeps naming whose own pose is beyond its firmware's fix gate (6 cm) for a second, the "
     "offset steady and no other robot on that spot: its pose is set from the camera (a correction, as after an "
     "elimination; 11 Nov 08:26: Center held 86 s at 31 cm, then a false REJOINED)", "e18 (replay)"),
    ("MIRLT_RESEED_HEADING_KEEP", "1", "0", "F",
     "A re-seed to a standing robot keeps its own heading unless the camera's heading is better evidence (a roof tag's "
     "1-2 deg against its own doubt, grown 1.6 deg per 90 deg turned since its heading was last set; the replay: standing "
     "re-seeds jumped the heading 16-64 deg, worse in 4 of 6 checked)", "e18 (replay)"),
    ("MIRLT_TRUST_FLEET", "1", "0", "F M",
     "The blind-drive trust model is fitted to the whole fleet's pooled samples, updated live each run; a robot gets its "
     "own record only once its own samples differ (Mann-Whitney p < 0.01); curve samples count only in their own run (the "
     "replay: drift 0.06 cm/cm for all three robots, stable between runs; curve response moves by session). 0: each "
     "robot's own record, every run's curves", "e18 (replay)"),
    ("MIRLT_CURVE_SCALE_SAVE", "0", "1", "F",
     "Curve scales (arc_k_scale, arc_d_scale) measured in a run are logged, NOT saved on the robot, until Nick decides "
     "(the replay: the curve response moves by session for all robots together; Left's 1.0736 came from one session). 1: "
     "saved by the agreement rule (e17)", "e18 (replay; Nick to decide)"),
    ("MIRLT_IDENTITY", "wiggle", "predict", "T",
     "Close passes resolved by a wiggle (predict: by the prediction alone, before e09)", "e09"),
    ("MIRLT_GATE_RECORD", "1", "0", "T", "Each robot's gate grows with its own measured drift record", "e17"),
    ("MIRLT_OWN_RESET_RULE", "velocity", "speed", "T",
     "An own-pose re-set is found by its own velocity at any picture rate", "e17"),
    ("MIRLT_CAMERA_CORRECT", "1", "0", "F",
     "A sighting named by elimination or a wiggle / out-and-back is a CORRECTION (pose set at once)", "e17"),
    ("MIRLT_RESEED_TURN", "1", "0", "F", "A re-seed is projected to now and never lands mid-turn", "e17"),
    ("MIRLT_REJOIN_EVIDENCE", "1", "0", "F", "'Moved in' (REJOINED) only on evidence", "e16"),
    ("MIRLT_CAMERA_WATCH", "1", "0", "T", "The camera's turn directions checked against the robots' own", "e10"),
    ("MIRLT_WHOLE_CAMERA_WATCH", "1", "0", "T",
     "(audit finding 10) When most of the camera's sightings fall outside EVERY robot's gate in each picture for a few "
     "seconds (a wrong camera name, a bumped camera), the camera as a whole is not trusted: no fixes or eliminations from "
     "it, said on screen; trusted again when its sightings agree again. 0: e18 (each robot alone says 'camera "
     "disagrees')", "e19"),
    ("MIRLT_CAMERA_TRUST", "learn", "e19", "T F",
     "(Nick 12 Nov: any camera at any angle, the system works out which is best for what) Each camera earns a trust "
     "score per job (position, heading, telling robots apart), per board square and per lighting, from checks against "
     "the robots' own wheels and gyro, other cameras, roof tags and heading from motion; a camera is refused where its own "
     "evidence says it is wrong, and can earn trust back; kept per site. The whole-camera watch's verdict still stands for a "
     "camera-wide fault (and counts as evidence), but a wrong-way sighting lying on another robot no longer counts toward it (its false alarm). "
     "e19: the whole-camera watch alone", "e20"),
    ("MIRLT_ODO_LEARN_TRUST", "trust", "e19", "F",
     "(Nick 12 Nov) A robot's odometry record learns only from cameras trusted for position where the check was made, "
     "each check weighted by that trust. e19: every accepted fix teaches it", "e20"),
    ("MIRLT_DETECTOR_ROUTE", "trust", "e19", "F T",
     "Each on-demand detector call runs the camera most likely to answer that question (position, heading, telling robots "
     "apart) for that robot's square, now and then a less-trusted one (Thompson sampling) so the scores stay current. e19: "
     "the first camera, the second only where the first found nothing", "e20"),
    ("MIRLT_MOTION_HEADING", "1", "0", "F",
     "Heading from motion on every camera: while a robot drives straight (its command gives front and back), each camera's "
     "line of sightings gives its heading, with a precision from that camera's measured noise across the line and the "
     "distance driven; it is a heading source, evidence for the cameras' trust, and it settles a heading in doubt without "
     "a crawl when it is precise enough. 0: e19 (the crawl)", "e20"),
    ("MIRLT_CAMERA_VERDICT", "whole", "per_camera", "T F",
     "A camera found wrong: e19's one verdict refuses every camera's sightings until the evidence clears (the automatic "
     "default since e21's 25-run comparison: fewer falls). per_camera: (e20's open problem) only the camera(s) the "
     "evidence implicates are refused, and a trusted camera's agreement releases it; shorter stands, but robots drove "
     "on a faulty camera's names (more falls in the hard simulator)", "e21"),
    ("MIRLT_BRIDGE_PER_CAMERA", "1", "0", "T",
     "The camera bridge sends each camera's sighting of a robot on its own (its camera named), so every camera earns "
     "its own trust; 0: one merged 'both' sighting when both cameras see it", "e21"),
    ("MIRLT_PAIR_STAND_PART", "1", "0", "T",
     "Two robots that passed close and then BOTH stand still beyond the close-pass distance count as parted, so who is "
     "who is checked (kept, swapped or a wiggle) instead of neither taking a camera fix until one moves 22 cm away (hard "
     "simulator: two lost robots stood 17 cm apart for 105 s). 0: e19 (parted only past 22 cm)", "e20"),
    ("MIRLT_POSE_RULE", "widen", "wait2s", "F M", "Own pose vs camera disagreement widens the doubt at once", "e08"),
    # -- edges ---------------------------------------------------------------------------------------------------------
    ("MIRLT_EDGE_RULE", "derived", "fixed", "F M C",
     "One derived edge clearance (body + doubt + stop + camera bias) on the whole swept path", "e08"),
    ("MIRLT_CAM_EDGE_BIAS", "on", "off", "F M", "The lights camera's measured 5 cm edge bias added", "e08"),
    ("MIRLT_EDGE_BACKOUT", "1", "0", "F M", "An edge stop reverses along the robot's own recorded track", "e16"),
    ("MIRLT_START_EDGE", "1", "0", "F", "A robot put down at or over an edge is checked before it starts", "e10"),
    ("MIRLT_START_EDGE_MODE", "recover", "wait", "F", "... and frees itself first (wait: always waits for a person)",
     "e10"),
    ("MIRLT_MARK_UNC", "1", "0", "F", "A line-sensor trip near an edge (with its doubt) is an edge, not a mark", "e10"),
    ("MIRLT_QUEUE_WATCH", "1", "0", "F", "Queued curve pieces re-checked from where the robot really is", "e10"),
    ("MIRLT_PINNED_OBSTACLE", "1", "0", "F", "A robot held at an edge is a fixed obstacle with its doubt", "e16"),
    ("MIRLT_CONTACT_WATCH", "1", "0", "F", "Pushes and collisions noticed (camera and accelerometer)", "e16"),
    ("MIRLT_TILT_RULE", "logs", "old", "F M", "Tilt stop 4 deg (from the 5-6 Nov logs); old: 5 deg", "e08"),
    ("MIRLT_KEEPOUT_RULE", "fade", "permanent", "F M", "Sensor-only keep-outs fade after 15 s", "e08"),
    # -- the camera lost, blind driving, watchdogs ------------------------------------------------------------------
    ("MIRLT_BLIND_RULE", "edge", "cap", "F M C",
     "A robot with no camera drives on while its whole possible error cannot reach an edge (cap: the 8 / 40 cm caps)",
     "e13"),
    ("MIRLT_ERROR_SHAPE", "cone", "circle", "F M",
     "(Nick 12 Nov) ONE error shape per robot (tools/fleet/error_shape.py): a cone along its own track (its measured "
     "along and sideways growth, from its own record and the fleet's) plus a disc for the error already seen when it was "
     "lost and the events it reports since (bumps, slips, stuck wheels, re-seeds, merges, restarts, each by its measured "
     "jump); it shrinks only with an accepted fix. Plans, the edge rule, the pause, corrections and Mission Control read "
     "it. circle: e20's lost bubble (2 cm + its record per cm, a circle) and every user's own radius", "e21"),
    ("MIRLT_STAGES", "four", "e20", "F M",
     "(Nick 12 Nov) Nick's four stages: run; veer (when the shape would reach an edge within the next moves, moves are "
     "scored by the room they gain and how well the cameras read the ground ahead); found (the shape shrinks); pause and "
     "search only when NO move gains room (it turns on the spot, the cameras and detector look at its shape, nearby "
     "robots hold still only if they must, then a person is asked). e20: moves refused at the edge, a pause by the "
     "bubble where it stands", "e21"),
    ("MIRLT_LOST_CREEP", "0", "1", "F",
     "1: e17's never-still creep at the blind limit, which ignored the edge rule; 0: no creep without the edge rule "
     "(the pause and search instead)", "e21"),
    ("MIRLT_SHAPE_PLAN", "ellipse", "circle", "F",
     "Reservations carry each robot's shape (a disc and an ellipse); two shapes are kept apart along the line between "
     "them, planned ahead. circle: each shape as the circle of its largest reach", "e21"),
    ("MIRLT_CONSISTENT_ESCAPE", "1", "0", "F",
     "(the ratchet) When the camera's sightings of a robot agree with each other but not with its own pose, for more "
     "sightings than the camera's measured noise can explain, its own pose is wrong: the camera's pose is sent (fpose) "
     "and its heading is taken from its next short move as the camera sees it (a 180 deg flip is caught). 0: e20", "e21"),
    ("MIRLT_INWARD_TWO_HEADINGS", "1", "0", "F",
     "The 'inward by both' check uses each position's own heading (its own heading for its own pose, the camera's "
     "measured heading for the camera's spot); 0: one heading for both (e08)", "e21"),
    ("MIRLT_UNCONF_REVERSE", "1", "0", "F",
     "(e19, audit H4) No reverse toward an edge while the robot's pose is unconfirmed (no rear sensor). 0: the error "
     "shape's edge rule alone carries a reverse's whole margin (its sensors cannot see an edge behind it). Nick 12 Nov: "
     "off only if the long checks show no difference", "e19, switch e21"),
    ("MIRLT_SLIP_TAG", "1", "0", "F T",
     "(Nick 12 Nov) A move the robot's own wheels, accelerometer, line sensors and the camera say did not move is a slip: "
     "it does not count against the camera's trust in that square, its own pose is corrected from the camera at once, "
     "and a square that keeps causing slips is logged as a surface feature. 0: as e20", "e21"),
    ("MIRLT_SELF_RESCUE", "ladder", "ask", "F",
     "(Nick 13 Nov: robots never pause for a person) A robot that stands longer than the camera needs to answer its last "
     "move (2 fix delays + the time to be called lost, measured) takes the next rung of a never-ending ladder: its "
     "heading from a short out-and-back the camera sees (or a turn on the spot); a straight move that gains room for its "
     "error shape; else one that keeps its room toward the ground where the cameras find robots best (learned in the "
     "run); else a turn on the spot; again after the dwell. Questions, NEEDS A HAND and click requests become notes in "
     "the log. ask: e13-e21 (held while a person is asked)", "e22"),
    ("MIRLT_KEEPOUT_ROOM", "edge", "body", "M",
     "(Nick 16 Nov: school Visit points ran into the outlet plates) The paths keep the edge rule's room from a site's "
     "keep-outs (outlet plates, the middle box, reference tiles): the robot's body + 1.5 cm, plus its measured track "
     "error and stopping distance (school: 4.1 cm more). body: the body + 1.5 cm only, as before", "2026-11-16"),
    ("MIRLT_BOX_ASK", "0", "1", "F",
     "(Nick 13 Nov ~10:00: two standing robots boxed the third into a corner) A robot with no move that gains room asks "
     "every robot in its way out (the straight way with the fewest robots in it) to step aside, nearest first, held or "
     "not, again at each ladder rung until the way is open; a held robot makes room and takes the ladder too. OFF by "
     "default in e22: in the 25 hard-simulator runs it brought body contact into 2 runs (a lost robot making room, a held "
     "robot's rung) and 5 falls against 1 without it; on only to try Nick's corner case. 0: only a lost robot asks, and "
     "only the nearest robot on its line", "e22"),
    ("MIRLT_RESCUE_STILL", "pose", "idle", "F",
     "(e22b) The ladder's clock restarts only when the robot's own pose really moved (3 cm, or a turn of half the "
     "wiggle), so moves planned and then refused every second no longer keep it standing for minutes. idle: e22's first "
     "rule (the clock restarted by any planned move)", "e22"),
    ("MIRLT_ID_GUARD", "1", "0", "F",
     "(e21's falls: a sighting of another robot or a mirrored camera taken as its own) A correction, re-seed, 'seen "
     "again' or escape beyond the camera's noise only from a sighting that is the robot's: inside its own error shape "
     "and no other robot's (shapes never overlap), its joined-up sightings moving as its wheels did (or standing as it "
     "stood), and not elsewhere than its last fix when it has not moved since. 0: e21", "e22"),
    ("MIRLT_FW_ESCAPE", "pi", "robot", "F",
     "(Nick 13 Nov) The robots' own consistency escape (firmware 2026-11-12e21's fix_escape_n) is set to 0: the Pi's "
     "escape, which checks who the camera saw, is the only one. robot: the Pi sends the derived count (e21)", "e22"),
    ("MIRLT_PLAN_BUDGET", "derived", "every_tick", "F",
     "(Pi speed) Planning is paced by its own measured cost: in each 50 ms tick steering (the reflex, adjustments, the "
     "queue watch, heartbeats) always runs; a robot's plan runs if it is the tick's first or the time used plus "
     "planning's measured 95th percentile stays inside the loop less steering's slowest 1 in 100 ticks, else the next "
     "tick (it goes first then). Far-apart reservations are not compared sample by sample (a box test), and a paused "
     "robot's 'no move gains room' is kept until its pose, shape or the others change. every_tick: e21 (every free "
     "robot plans in the same tick, every check run in full)", "e22"),
    ("MIRLT_FW_FILTER_PARAMS", "derived", "off", "F",
     "Robots on firmware 2026-11-12e21 or newer get their filter's settings from the measured record at the start of a "
     "run (variance growth, fix age limit from the measured delay, the consistency escape); off: their own defaults",
     "e21"),
    ("MIRLT_BLIND_ALLOW", "1", "0", "F M",
     "Each robot's own measured odometry record (cm per cm, deg per turn and per curve) predicts its error on a blind "
     "leg; a blind excursion is allowed only where that prediction keeps the margin from edges and robots with a way "
     "back; checked against the error found when it is seen again. 0: the fixed 29 Oct numbers (2 cm + 0.07 cm per cm) "
     "and no planned blind legs", "e18"),
    ("MIRLT_BLIND_BUBBLE", "record", "fixed", "F M",
     "(e19, the audit's finding 13a: lost robots used 2 + 0.07 cm per cm while the record said otherwise) Every loss of "
     "the camera, planned or not, grows the robot's doubt by the SAME model: its fleet record, started from calibration-"
     "run data (MIRLT_TRUST_PRIOR) and widened by its own checks. fixed: an unplanned loss by the fixed 29 Oct numbers "
     "(e18; with e18's cautious 0.28 cm/cm prior the record made robots with 1 s late fixes stand up to 20 min)",
     "e18, default changed e19"),
    ("MIRLT_TRUST_PRIOR", "calibration", "replay", "F M",
     "(Nick 12 Nov) The odometry trust record starts from calibration-run data: dead reckoning on the calibrated scales "
     "against both cameras, 22,000 stretches (29 Oct): 2.0 cm + 0.07 cm per cm at the 95th percentile. replay: e18b's "
     "cautious 2.3 + 0.28 (free-roam stretches, mostly curves)", "e19"),
    ("MIRLT_MOTION_PROOF", "1", "0", "F T",
     "(audit H4) A camera correction that would move a robot's pose further than its own stated doubt (its 95 % doubt "
     "and the camera's measured noise together) is applied only with motion proof: a wiggle or out-and-back the camera "
     "saw; an elimination or a 'named far' beyond it asks for that drive first. Until a correction is confirmed by the "
     "robot's own move it permits no reverse toward an edge and does not widen the camera's gate. 0: e17/e18 (applied at "
     "once, any distance)", "e19"),
    ("MIRLT_NOPIC_RULE", "risk", "off", "F M", "No pictures: each robot's risk-based limit", "e13"),
    ("MIRLT_FIX_GAP_RULE", "derived", "fixed", "F M", "How old a fix may be, from each robot's measured fix gap", "e14"),
    ("MIRLT_STAND_TRUST", "1", "0", "F", "A standing robot keeps its fix (not lost while it stands)", "e13"),
    ("MIRLT_STAND_UNC", "1", "0", "F", "... and its doubt does not grow while it stands", "e16"),
    ("MIRLT_LATE_FIX", "1", "0", "F", "Late fixes slow a drive to what its measured drift allows", "e17"),
    ("MIRLT_STRAY_RETURN", "1", "0", "F", "A robot outside the readable area comes back first", "e13"),
    ("MIRLT_FRAME_WATCH", "1", "0", "F M C", "The bridge says when the camera stops sending pictures (watchdog)",
     "e13"),
    # -- headings --------------------------------------------------------------------------------------------------------
    ("MIRLT_HEADING_CONFIRM", "1", "0", "F", "After a heading re-set, a short crawl the camera measures", "e17"),
    ("MIRLT_TAGFREE_HAND", "risk", "e18", "F T",
     "(audit finding 9, Nick) Tag-free hands a detector heading on only when the disagreement is more than the detector's "
     "measured heading error (95 %: 26 deg) and the robot's own heading doubt explain; the limit for handing on (was a "
     "fixed 45 deg) comes from the robot's room to an edge or a neighbour; past it, the camera-measured heading check is "
     "asked. e18: 2 sigmas of the averaged offset, 45 deg", "e19"),
    ("MIRLT_HEADING_CLICKS", "1", "0", "F", "After a click, a straight drive and a second click give the heading",
     "e13"),
    ("MIRLT_DOUBT_NEIGHBOUR", "1", "0", "F",
     "A robot whose heading is in doubt beside another: the neighbour camera-confirmed -> wait for room (or creep "
     "straight away when even its worst heading cannot close the gap); not confirmed -> creep cautiously (half steps, "
     "slowest) away from where the neighbour was last believed to be. 0: e17 (creeps keep the reflex gap on the "
     "heading it has)", "e18"),
    # -- priority ----------------------------------------------------------------------------------------------------------
    ("MIRLT_LOST_PRIORITY", "1", "0", "F M",
     "A lost robot (or one with no readable point) goes first to the nearest readable point nobody else uses; the "
     "others yield (free roam: it outranks them in the reflex and standing robots in its way make room; missions: "
     "right of way in the plan, a robot standing in its recovery path steps aside)", "e18"),
    ("MIRLT_EMPTY_TO_READABLE", "1", "0", "M", "A robot with no readable points goes to the nearest one nobody has",
     "e17"),
    # -- calibration kept --------------------------------------------------------------------------------------------------
    ("MIRLT_ARC_SAVE_AT_END", "1", "0", "F", "The curves' calibration saved at any run end (agreement rule)", "e17"),
    ("MIRLT_WHEEL_OWNER", "pool", "e18", "F",
     "(audit finding 7) ONE owner of wheel_scale / gyro_scale: the robot's pool on the Pi, in absolute values (each run's "
     "fit kept with the value in use when it was measured); a run's end adds its measurement to the pool; the start saves "
     "the pooled value on the robot only when it is sure and differs from the value in use by more than its own 95 % error "
     "bar. e18: the start's pool and the end's saver both wrote it", "e19"),
    ("MIRLT_CURVE_LIVE", "1", "0", "F",
     "(Nick 12 Nov: the best, most accurate numbers) The curve scales in use are this session's fleet-wide estimate, set "
     "live on every robot (never saved); a robot gets its own only when its pieces differ from the rest's (Mann-Whitney, "
     "p < 0.01). 0: the scales saved on each robot", "e19"),
    ("MIRLT_CURVE_FLASH_RESET", "1", "0", "F",
     "(Nick 12 Nov: Left's arc_k_scale 1.0736 back to 1.0) A curve scale saved on a robot is reset to 1.0 at a real run's "
     "start (it came from one session); the live fleet estimate replaces it. 0: kept", "e19"),
    ("MIRLT_SAVE_CAL_AT_END", "1", "0", "F M",
     "Every calibration correction a run measured (curves, straight drives, turns: each by the agreement rule; each "
     "robot's odometry record) saved at every ending: the time cap, Stop / Ctrl+C, an error (a checkpoint every minute "
     "covers a crash or power cut). 0: only the curves at a normal end (e17)", "e18"),
    # -- e23: Jay-Sun's school runs of 16 and 18 Nov -----------------------------------------------------------------------
    ("MIRLT_STOP_UNNAMED", "once", "wait", "F M C",
     "A Stop pressed before the robots are named: a robot known only by its slot name (no address, no WiFi name) is "
     "settled by a `stop` that went out with the robots' log port read, and a new Start ends the watch. wait: "
     "asked for by its slot name every 3 s for ever (school 16 / 18 Nov: it stopped the next three starts). wait is "
     "not the whole way before e23: a new Start still ends the watch and a second Stop still joins the running "
     "watch instead of starting another (those two have no switch)", "e23"),
    ("MIRLT_STOP_NO_ANSWER", "resend", "first", "F M C",
     "A Stop before the robots are named that NO robot answers: the `stop` is sent 3 times, 3 s apart, and the page "
     "then says it was sent and no robot answered (never 'every robot confirmed'). first: settled after the first "
     "`stop`, as e23 was built (the page still says that no robot answered)", "e23c"),
    ("MIRLT_CAMERA_PROBE", "usb", "e13", "M C",
     "Looking for cameras at a start: only USB cameras that no other program holds are opened, each in a child process "
     "with a time limit (3 x the longest open on record), and what was found or skipped is said. e13: every /dev/video "
     "node opened in the run's own process, no limit (school 18 Nov: two starts hung 4-5 min)", "e23"),
    ("MIRLT_MOVE_CHECK", "e23", "e22", "M",
     "Did a drive step happen? Judged from where the robot started the step, done when its own pose ended at the "
     "target, and the camera votes only with a picture newer than the step's end (it has its say afterwards, logged). "
     "e22: the plan's length and the newest picture whatever its age (school 18 Nov: 18 of 19 'did NOT move' false)",
     "e23"),
    ("MIRLT_IMPROVE_SKIP_OVER", "1", "0", "M",
     "No search for a shorter plan after a re-plan that already took longer than its budget. 0: always (school 18 Nov: "
     "the planner was busy 87 % of a run)", "e23"),
    ("MIRLT_PLAN_AHEAD", "near", "all", "M",
     "A list of points in a fixed order is planned a few points ahead for each robot (how many: from the planning "
     "time measured in this run against its budget), the rest added as it gets there. all: the whole list in every "
     "re-plan (school 18 Nov: 15 s a re-plan for 20 + 20 points)", "e23"),
    ("MIRLT_POINT_CREDIT", "reached", "always", "M",
     "A stop at a point is recorded as reached only when the robot's best position (camera during the stop, else its "
     "own pose) is within the point's tolerance; else 'not reached' with the distance, and the point stays not "
     "visited. always: every stop the plan made counts (school 18 Nov: stops credited 11-77 cm from their points)",
     "e23"),
    ("MIRLT_OLD_FIX", "project", "send", "M",
     "A camera fix whose picture is older than the robot accepts is carried forward by the robot's own motion since "
     "that picture and sent as a fix for now, with a wider +-. send: sent as it is and refused by the robot as old "
     "(school 18 Nov 17:54: no fix used for the last 40 cm before the edge)", "e23"),
    ("MIRLT_EDGE_SLOW_END", "1", "0", "M",
     "The last part of a leg that ends inside the edge rule's room is driven at the slow speed, so the stop is short "
     "and fixes arrive before the edge. 0: the leg's speed to its end", "e23"),
    ("MIRLT_VEER_AT_POINT", "stand", "recover", "M",
     "A robot standing in its dwell at a point when the camera loses it is not sent on the veer stage's early "
     "turn-back: it has not moved, and where the camera last read it is where it stands. Its stops (its possible error "
     "reaching an edge) still apply, and the veer stage applies again once it drives on unseen. recover: it turns and "
     "drives about 10 cm away mid-dwell (school 18 Nov: 6 of 36 veers; the dwell then ended off the point)", "e23"),
    ("MIRLT_BIND_CAMS", "run", "one", "M C",
     "Naming the robots by their wiggle reads roof tags with every camera the run uses. one: camera 1 only (school 18 "
     "Nov 14:27: a robot standing where only camera 2 sees it could not be named)", "e23"),
    ("MIRLT_WAKE_WAIT", "site", "fixed", "M C",
     "A start that hears NO robot keeps trying for as long as the site's own sleep check-in (school: 60 min check-in, "
     "so up to 60.5 min; home: 10.5 min), and says the real interval and how to wake the robots now. fixed: it waits "
     "the time asked for (3 min) and its message says 'every 10 min' whatever the site", "e23"),
    ("MIRLT_WAKE_PARTIAL", "go", "wait", "M C",
     "A start where some robots answer and others do not: the others are waited for the usual 3 min, then the run "
     "starts with the robots that answered and says loudly which did not (a robot that did not answer is not driven "
     "and not tracked in that run). wait: every robot is waited for the whole sleep check-in (school: Start stood up "
     "to 60.5 min for one sleeping robot), as e23 was built", "e23c"),
    ("MIRLT_OLD_FIX_JUMPS", "remove", "count", "M",
     "A camera picture too old for the robot is carried forward by what the robot DROVE since: the pose corrections "
     "it took since the picture (camera fixes it used, pose resets) are taken out of its pose history first. count: "
     "the newest pose minus the pose at the picture's time, corrections counted as driving, as e23 was built (a "
     "standing robot corrected by 5 cm had the picture moved 5 cm)", "e23c"),
    ("MIRLT_REACH_TOL", "bounded", "e23", "M",
     "How far from its point a stop may be and still count: learned from the stops that were REACHED only, the stop's "
     "own +- counted against it (position within the tolerance AND position + its +- within a second one), and both "
     "kept between the table's measured value and 1.5 times it. e23: learned from every stop, the +- added to the "
     "tolerance, no bound (16:11 run: it grew from 6 to 25.5 cm as stops missed)", "e23c"),
    ("MIRLT_VISIT_UNSEEN", "warn", "quiet", "M",
     "Visit points: a listed point outside every camera the run uses is warned about loudly at the start (Mission "
     "Control and the run log). quiet: a NOTE line only", "e23"),
    ("MIRLT_TURN_HEADING", "check", "off", "M",
     "After every turn the camera's heading is compared with the robot's own. It waits for a fresh camera heading "
     "only when its next leg, driven on a heading as wrong as has been measured (MIRLT_HEAD_BOUND: 93 deg; 30 deg "
     "with its old way), could bring its body to an edge or a keep-out; otherwise it drives and the first picture after the turn is compared on the "
     "way. When they disagree the camera wins: heading set from the camera, the turn driven again (school 23 Nov: "
     "a 26 deg gyro jump put a robot on an outlet plate). off: position only, as before e24", "e24"),
    ("MIRLT_SIGINT_RESTORE", "1", "0", "F M C",
     "Every run program takes Ctrl+C even when it was started from a shell that ignores it (a script's &, nohup, "
     "an AI agent's background shell): Mission Control's STOP then stops the run in about a second instead of 52 s "
     "(the 24 Nov audit, B1). 0: SIGINT left as inherited, as before e24", "e24"),
    ("MIRLT_WRAPUP_GUARD", "1", "0", "M",
     "After the first Ctrl+C or STOP (the robots are told to stop at once), a second one no longer breaks the "
     "saving of the run's records (stops.csv, the camera track, the summary: lost in three school runs on 23 Nov); "
     "it is passed on as another stop and said. Three more abandon the saving. 0: any further Ctrl+C ends the "
     "program where it is, as before e24", "e24"),
    ("MIRLT_VEER_RULE", "reach", "ahead", "M",
     "A DRIVING robot the camera has lost turns back only when its position doubt, at its speed, could reach an "
     "edge (e24b: or a keep-out or plate, MIRLT_BLIND_KEEPOUT); until then it keeps going, slowed to the slowest measured speed when the room left is less than it "
     "would drive before pictures usually return (Nick 24 Nov; school 23 Nov: 3 of 223 losses of a moving robot "
     "needed a turn-back). ahead: e21's early turn-back when its doubt would reach an edge within the next 27.5 cm", "e24"),
    ("MIRLT_BLIND_STANDING", "stay", "act", "M",
     "A STANDING robot (anywhere: waiting for a plan, after a turn, just rejoined, in its dwell) stays put when "
     "the camera loses it: no turn-back and no hold while it has not moved (Nick 24 Nov; 13 of the 16 real turn-"
     "backs on 23 Nov were standing robots). act: e23, only a robot in its dwell at a point stays", "e24"),
    ("MIRLT_PLAN_FAST", "1", "0", "M F",
     "The planner's geometry worked out with every polygon side in one step and its repeated look-ups remembered "
     "(the same numbers, several times quicker: on 23 Nov 113 of 114 re-plans at school were over their 2 s budget "
     "and a crossed-lists first plan took 79 s). 0: the arithmetic as before e24", "e24"),
    ("MIRLT_POINT_RETRY", "retry", "off", "M",
     "Visit points: a point that was missed (a stop not at the point, no room to turn, refused, or dropped by a "
     "new plan) gets a line with its reason and is tried once more when its robot reaches the end of its list, by "
     "another robot when its own is held or was never found; then it is reported with what to do next. off: a "
     "missed point is not tried again, as before e24", "e24"),
    ("MIRLT_HELD_POINTS", "wait", "reassign", "M",
     "With a list per robot, a held robot keeps its points while it is expected back and takes them up on "
     "rejoining; another robot takes them only after finishing its own list, if the owner is still held then. "
     "reassign: handed to the other robots the moment it is held (before e24; the points then lay inside the held "
     "robot own outline and were dropped as no room to turn)", "e24"),
    ("MIRLT_REJOIN_CAP", "none", "ten", "M",
     "Never give up on a robot: a held robot may rejoin as often as it is found again. ten: after its 10th rejoin "
     "it is out for good (23 Nov run 5 ended every robot is out this way after 470 s)", "e24"),
    ("MIRLT_REJOIN_STRANDED", "wait", "hold", "M",
     "A robot that rejoined and has no route in the next plan waits where it stands and the route is tried again. "
     "hold: it is made a held obstacle again and re-checked later (no plan fits it back in: 18 times on 23 Nov, "
     "50-100 s each)", "e24"),
    ("MIRLT_BATTERY_LOW", "home", "finish", "M",
     "A robot whose battery falls under the floor finishes the point it is on, then drives to its home spot; the "
     "points it had left go to the other robots. With one robot running, or finish: it finishes the run (as before "
     "e24) and says charge it", "e24"),
    ("MIRLT_VISIT_TIME_LIMIT", "plan", "fixed", "M",
     "A Visit points run's time limit follows its own plan: 4 times the first plan's length (the school's finished "
     "runs took 1.2 to 3.3 times theirs), and past that it ends only once no new point has been reached for 4 "
     "times the plan's time per point (e24b: never less than the limit asked for, MIRLT_VISIT_LIMIT_FLOOR). "
     "fixed: the typed limit (900 s from Mission Control), as before e24", "e24"),
    ("MIRLT_CALIBRATED_CORR", "robot", "prior", "M",
     "A robot that has been through a calibration run is sent its OWN fitted wheel and gyro corrections at each "
     "start and re-check. prior: every robot gets the general ones (1.075 / 0.979 / 0), which wrote over what a "
     "calibration had saved on the robot (school 23 Nov: AL-EB54 recalibrated, never in force)", "e24"),
    ("MIRLT_NAMING_SETTLE", "1", "0", "M C T",
     "Naming the robots: after each robot's own move the start waits until the pictures show a still table again "
     "(late pictures are in), looks for its roof tag only then, and only where its motion was found. 0: as before "
     "e24 (on 23 Nov late pictures of one robot's stroke gave its tag to the other robot and the run would not "
     "start)", "e24"),
    ("MIRLT_DWELL_PLACE", "point", "where", "M",
     "A re-plan that begins with a point's stop while the robot is no longer at that point (turned back or re-"
     "seeded after it arrived) plans the drive to the point again first. where: the stop is made where the robot "
     "stands, refused as not reached, and the point never visited (23 Nov run 7: P28 judged 198 cm away)", "e24"),
    ("MIRLT_CRAWL_AGAIN", "1", "0", "M C T",
     "The start's watched crawl (3 cm) measures a roof tag's turn. When its answer is not near a quarter turn (a "
     "tag is stuck on square, so such an answer means the short crawl was read badly), the robot crawls once more "
     "and the two answers are averaged before one is used and remembered. 0: the first answer is used as measured, "
     "as before e24 (a simulator run on the school stand-in took +67 deg for a tag at +90 and missed three "
     "points).", "e24"),
    # -- e24b (the audit of e24 and the 30 Nov school runs) ----------------------------------------------------------
    ("MIRLT_POINT_LISTED", "undone", "order", "M",
     "Visit points: a point counts as still in a robot's list only while its steps are not done. A stop that was "
     "driven and not counted (the robot stood too far from the point) therefore gets its line and its one retry at "
     "the end of the list even when no new plan was made afterwards (23 Nov run 16 P26, 30 Nov P26 and P04). "
     "order: every point in the visit order counts, driven or not, as e24 (such a point got no line and no retry)", "e24b"),
    ("MIRLT_REJOIN_STALL", "step", "fixed", "M",
     "After a robot rejoins, the plan counts as stuck (and the robot is held again) only when no step in progress "
     "is inside its own time (the plan's time for that step x 1.57 + 6.2 s: how much longer real steps took on 23 "
     "and 30 Nov) and no robot is seen moving toward its target by the camera or its wheels; with no step in "
     "progress at all, after 18.7 s (99 of 100 real steps had started by then). The watch ends once the rejoined "
     "robot finishes a step. fixed: no step finished by anyone for 20 s, as before e24b (30 Nov: it held a robot "
     "20 times, 12 while driving a long leg and 7 in a 30 s stop)", "e24b"),
    ("MIRLT_STOP_CUT", "redo", "credit", "M",
     "A stop at a point that was cut short (the robot was held in the middle of it, or a new plan cut in and it "
     "had moved) is not a visit: when the robot rejoins, the stop is made again in full, and a stop that lasted "
     "less than its asked time is written as cut (stops.csv cut = 1, a line in the end card) and made again at the "
     "end of the list. credit: what was left of the stop is credited, as before e24b (30 Nov run 5: six 30 s stops "
     "credited on 0.1 s records after the robot had crept up to 6 cm while held)", "e24b"),
    ("MIRLT_VISIT_LIMIT_FLOOR", "typed", "plan", "M",
     "A Visit points run's time limit is the larger of the plan's own (4 times its first plan) and the limit asked "
     "for (900 s from Mission Control), and past it the run goes on while points can still be reached and the "
     "robots are getting on (a point reached or a step finished within 4 times the plan's time per point); the "
     "line said about it names what ends the run, not a time that later plans move (30 Nov run 4 said 1320 s at "
     "most and ended at 1668 s). plan: 4 times the plan alone, as e24 (a 4 + 4 list had 348 s where it had 900 s "
     "before)", "e24b"),
    ("MIRLT_HEAD_BOUND", "measured", "jump", "M",
     "The heading check after a turn uses numbers measured on the 23 and 30 Nov school logs: the heading error a "
     "turn may hide is the largest disagreement that stood there (80.9 deg) x 1.15; a leg waits for a fresh camera "
     "heading when its room at that error is within the body, the stopping room and the 1.7 cm a leg strays by "
     "itself; the tolerance is 3 x the measured spread of the check on real turns (5.3 deg); the camera heading is "
     "compared with the robot's own 0.34 s earlier (the measured picture age); pictures that still show the "
     "heading from before the turn are not used; and with no heading picture for 4.1 s it drives and is checked on "
     "the way. jump: e24 (30 deg, no margin, 4.4 deg from the bridge's default sigma: on the real turns it would "
     "have corrected 31 headings that were right)", "e24b"),
    ("MIRLT_GUARD_IN_TURN", "wait", "compare", "M",
     "The camera guard does not judge HEADING while the robot's own heading has changed by more than half its "
     "limit within the time a picture can be old (4.1 s) or a turn is in progress, and a reset on position in that "
     "time keeps the robot's own heading: an old picture read in a turn no longer resets its heading (23 Nov run "
     "12: 46.6 deg wrong for 4 s; 30 Nov: 9 resets on heading alone, up to 80.9 deg wrong afterwards). compare: "
     "heading is compared at any time, as before e24b", "e24b"),
    ("MIRLT_BLIND_KEEPOUT", "count", "edges", "M",
     "A driving robot the camera has lost: the room its doubt has left is measured to the site's keep-outs and "
     "plates and to held robots' outlines as well as to the edges (it turns back or stops when its doubt, half its "
     "body and its stopping distance could reach one); its stopping room uses the speed it has now, not its "
     "average since it was lost; and the slow speed is sent again at each new step while it is still unseen (the "
     "robot's own program puts the speed back to full at every step). edges: the table's edges only, the average "
     "speed, slowed once per loss, as e24", "e24b"),
    # -- e26: tracking and planning rebuilt for smooth continuous motion (docs/build-reports/e26-tracking-and-planning.md)
    ("MIRLT_FIX_FORWARD", "newest", "oldest", "F",
     "(e26 tracking audit: 80-83 % of the fixes the home robots got were refused as too old) Of each batch of camera "
     "fixes the free roam reads, the NEWEST per robot is forwarded to it. oldest: e25b (the first, oldest picture of the "
     "batch: 1.8 s old on 4 Dec, refused by the robots' 1.0 s age limit)", "e26"),
    ("MIRLT_REFIT", "own-samples", "every-5-fleet", "F",
     "(e26 planning audit: the odometry record's refits took about 72 % of the planner's Pi core) Each robot's record is "
     "refitted after enough of ITS OWN new samples to change the fit (or a failed check), and the pooled fleet fit once "
     "for the fleet. every-5-fleet: e25b (every robot refitted the same pooled rows every 5 fleet samples, ~1 a second)",
     "e26"),
    ("MIRLT_FRAMES_IN", "recorder", "planner", "F",
     "Saving the camera frames for the run folder is the recorder's job (it already reads the streams), not two threads "
     "on the planner's core. planner: e25b (two MJPEG reader threads inside the free roam)", "e26"),
    ("MIRLT_LINK_PROCESS", "separate", "in-loop", "F",
     "Heartbeats to the robots come from a small link process, 5 a second, while the planner is alive and the robots "
     "have committed moves; a slow planner pass no longer stretches the watchdog or slows the drives. in-loop: e25b "
     "(heartbeats from the planner's pass)", "e26"),
    ("MIRLT_DRIFT_MODEL", "record", "corrections", "F",
     "How far a robot may have drifted since its last fix comes from its own measured odometry record (99 % error by "
     "distance driven blind, odo_trust), checked at every re-sighting. corrections: e25b (90th percentile of correction "
     "size over distance: 15-20 x too high on 4 Dec, N10)", "e26"),
    ("MIRLT_BLIND_PATH", "path", "late_fix", "F",
     "A dropout or a late fix changes nothing while the robot's predicted 99 % error along its path, plus half its "
     "diagonal and its stopping distance, keeps clear of every edge (the safe blind distance). late_fix: e25b (slowed "
     "or stopped to wait for the camera)", "e26"),
    ("MIRLT_ID_AUTHORITY", "paths", "one", "F",
     "Every pose set and every fix forwarded passes ONE identity gate: the name must be proven by the robot's own "
     "motion (each camera track against each robot's wheels), a light, a drive or a click; a hand move, a lift or a "
     "close pass resets the name to evidence. paths: e25b (each of nine correction paths trusted the tracking layer's "
     "name; F3). OFF by default (e26's own result): in the simulator's hand-move cases it named fewer robots in time "
     "and its swap re-seeds made more pose sets onto another body (pair_hand old firmware: 2 / 8 pass, 20 wrong sets, "
     "against e25b's 6 / 8 and 1); one = the authority, for the next build to fix", "e26"),
    ("MIRLT_HEADING_LEG_CHECK", "0", "1", "F",
     "After every turn the first centimetres of the next leg are checked against the camera's track (and the track is "
     "watched while driving); a heading that disagrees beyond its measured noise is re-set from the track, without "
     "stopping (a 25 deg gyro jump, N3's 100 deg). OFF by default (e26's own result): in the simulator it caught a 25 deg "
     "jump after 12-62 cm, not the 10 cm mark, and once re-set a correct heading 130 deg wrong; 1: on, for the next "
     "build to fix", "e26"),
    ("MIRLT_SMOOTH_CORRECT", "jump", "blend", "F",
     "A correction the robot needs is spread over the next moments (the planner's pose moves at most 1 cm a tick, the "
     "plan re-joins from the corrected pose); never a hold. jump: e25b (set at once)", "e26"),
    ("MIRLT_PLANNER", "horizon", "menu", "F",
     "Receding-horizon planning: every robot keeps about 3 s of committed, reserved path ahead, extended at its tip "
     "with curvature-limited pieces checked against everyone's reservations at the same times. menu: e25b (one piece "
     "queued while one runs, the menu's balance first)", "e26"),
    ("MIRLT_SPEED_RULE", "accuracy", "menu", "F M",
     "Each piece's speed is the lowest of the curve's limit, the accuracy limit and the speed whose stopping distance "
     "still keeps the edge margin. menu: the menu's speed bins", "e26"),
    ("MIRLT_ROAM_SPEED", "fastest", "menu", "F",
     "(Nick 5 Dec 05:50: eliminate slowdowns, trust the calibrated commands) Each free-roam piece runs at the fastest "
     "speed the speed rule allows (curve, accuracy 10 cm/s, edge stop); the menu still balances curvature and length, "
     "so the curve calibration loses its spread of speeds (Nick's open question 2). Only on robots with firmware "
     "2026-12-04e25 or newer (the low-end tilt rule): on older firmware the simulator's falls rose with it. menu: the "
     "menu's speed bin, capped",
     "e26"),
    ("MIRLT_PLAN_ORDER", "held-first", "as-listed", "F",
     "Lost, held and needs-a-hand robots plan first each cycle (the least able to dodge), then the robot with the least "
     "time committed. as-listed: e25b's robot order", "e26"),
    ("MIRLT_CREEP_RESERVED", "1", "0", "F",
     "A never-still creep is checked against every other robot's reserved path at the same times before it is sent "
     "(the 21:52 contact on 4 Dec came from an unplanned creep). 0: e25b", "e26"),
    ("MIRLT_SCHOOL_FALL_RISK", "0.001", "hand", "M",
     "(Nick 5 Dec 05:50: about 1 fall in 1,000 edge moves) The school's edge margin is derived from this accepted risk, "
     "the measured position error and the stopping distance (tracker_service.edge_margin_cm: about 11.9 cm from the "
     "middle at 5 cm/s, 14.0 cm at 10 cm/s). The risk level itself is CHOSEN by Nick; DOE: yes (falls are rare, so the "
     "DOE measures the error tail and stop distance it rests on). hand: the site file's edge_in_cm (13 cm). (e26 audit) NOT wired yet: only the simulated executor (horizon_planner.py) uses it; run_plan still keeps edge_in_cm, so changing this does nothing on the robots", "e26"),
    ("MIRLT_SITE_MARGIN", "derived", "0", "F M",
     "A site with a real drop (the school's raised table) keeps a larger edge margin, derived from the tracker's 99.9 % "
     "bound instead of 99 % plus the stopping distance. 0: the same margin as home. (e26 audit) NOT wired yet: read by no run (horizon_planner.py has its own --site-margin), so changing this does nothing on the robots", "e26"),
    ("MIRLT_ROAM_AIM", "menu", "least-visited", "F",
     "Free roam's aim: keep the curve menu's balance (it feeds the curve calibration). least-visited: steer toward the "
     "least-visited reachable ground (coverage); Nick's open question, the menu kept until he decides. (e26 audit) least-visited is NOT built: the free roam always keeps the menu, so changing this does nothing", "e26"),
    ("MIRLT_VISIT_EXEC", "plan", "horizon", "M",
     "School Visit points: plan = run_plan's planner (whole-list re-plans), as before; horizon = the receding-horizon "
     "executor with local re-plans, brief arrival stops and points inside the margin reached at the nearest safe spot "
     "and counted with the offset logged (Nick 5 Dec, answer 3). Built and simulated in e26 (horizon_planner.py) but "
     "NOT yet wired into run_plan, so the school still runs plan", "e26"),
    # -- the independent audit of e26 (docs/audits/e26-audit.md)
    ("MIRLT_OLD_FW", "refuse", "flag", "F",
     "(e26 audit; e26b, Nick 5 Dec: refuse by default) refuse: the free roam does not start while any robot is on "
     "firmware older than 2026-12-04e25 or not known (nothing moves; flash it). e25b: (the e26 audit's default) a robot on firmware older than 2026-12-04e25 (a missed flash) or whose firmware is not known: it is "
     "named in a warning at the start, in every status and in state.json, and the free roam's e26 planning parts "
     "(the horizon, the speed rule, held-first, the blind path, the drift record, reserved creeps) go back to e25b's "
     "way for the whole fleet for that run (on old firmware the e26 simulator's hand-move cases were worse than "
     "e25b's). flag: the warning only, e26's planning stays on", "e26 audit"),
    # -- e26d (home 5 Dec: Center kept out at calibration and parked mid-board; Right stuck nose to it for 464 s)
    ("MIRLT_PARKED_KEEPOUT", "camera", "off", "F",
     "Every robot the start kept out (a failed calibration, no heading) that stands on the board becomes a keep-out "
     "for everyone at its camera spot (its body's half diagonal plus 2.45 x the camera's doubt), for the whole run; "
     "the camera bridge follows it, and its keep-out moves when two sightings in a row put it somewhere else. off: "
     "e26c (nothing planned round it: 5 Dec, Right stuck nose to parked Center for 464 s)", "e26d"),
    ("MIRLT_OBSTACLE_POINTS", "1", "0", "F",
     "The free roam takes the camera bridge's real obstacle message (brick watch: {type obstacle, points [...]}, no "
     "centre): a keep-out round the polygon (its centre, out to its furthest corner). 0: e26c (only a message with a "
     "centre was read, so no camera object was ever kept out)", "e26d"),
    ("MIRLT_ZEROS_END", "1", "0", "F",
     "The run's end writes every speed-zero stretch still open into zeros.csv (why: as it was, plus 'still open at the "
     "run's end'). 0: e26c (an open stretch was lost: Right's last 467 s on 5 Dec)", "e26d"),
    ("MIRLT_KEPT_OUT_LOUD", "1", "0", "F C",
     "A start step that keeps a robot out says so in its verdict ('L1 PASS, 2 of 3 calibrated: Center KEPT OUT (...)'), "
     "in freeroam-status and in state.json. 0: e26c ('L1 PASS' and one line below it)", "e26d"),
    ("MIRLT_LINK_START", "start", "first-pass", "F",
     "The link process feeds the robots' watchdogs from its own start (the planner sends them itself until the process "
     "is up) and through the planner's first pass, for at most the first pass's allowance; then only while the planner "
     "stamps passes, as before. A planner that is gone or hung still lets every watchdog brake. first-pass: e26 (no "
     "heartbeats between the process's start and its first stamp: 2 watchdog cuts at 0.0 and 1.3 s on 5 Dec)", "e26d"),
    ("MIRLT_BAD_LEVEL", "relevel", "off", "C",
     "A calibration stopped by 'tilted N deg' while the robot's own accelerometer says it stands level (and its line "
     "sensors are on the floor): its stored level is wrong. relevel: firmware with a `level` command is told to take "
     "its level again and is calibrated once more; older firmware: the exact steps to fix it are said in L1, the "
     "status and state.json. off: e26c (kept out with 'calibration: stopped:tilted ...')", "e26d"),

    # -- e28 (home 4-hour run of 5 Dec; Nick 9 Dec 14:10 "build e28 first, then run")
    ("MIRLT_SLIP_WATCH", "camera", "off", "F",
     "(5 Dec: Center's wheels turned 137 cm while the camera saw it move under 8 cm; its belief walked off the board and "
     "its 97 cm bubble froze Left and Right for 36 min) Wheels that turn while the camera sees the robot stand at its "
     "last fix, with a slip sign of its own (tilted, or a move that did not move), are a SLIP: that wheel travel does not "
     "move its belief (the camera's spot is not projected by it), its pose is set to the camera's spot, a lost robot is "
     "found there, and while it slips its doubt for the others is the camera's own (a robot the camera sees is not lost "
     "to their reflex). off: e26d (the sighting refused as 'did not move as its wheels did')", "e28"),
    ("MIRLT_EDGE_WORSE", "worse", "belief", "F",
     "(5 Dec: two of three hangs came from a wrong own position with the camera's right one refused, 15-24 cm apart) "
     "Near an edge a robot plans with the WORSE of its belief and the camera's newest sighting of it (refused or not): "
     "every move's edge check is passed at both places. belief: e26d (its belief alone)", "e28"),
    ("MIRLT_EDGE_SETTLE", "1", "0", "F",
     "(Nick 9 Dec) The disagreement between its belief and the camera near an edge is settled by a tiny test move "
     "(an out-and-back whose out leg never goes nearer a side at either place): whichever estimate moved the way the "
     "robot did wins. 0: e26d (the identity drive is refused near edges: 'room 0.0 cm')", "e28"),
    ("MIRLT_RESCUE_EDGE", "inward", "old", "F",
     "(5 Dec: Right's 2 cm out-and-backs walked its middle from 10 cm to -0.5 cm off the bottom in 8 min) Within the "
     "edge margin a rescue move (out-and-back, rescue step, search turn, wiggle, pivot) never ends nearer a side by the "
     "worse of its belief and the camera; an out-and-back goes OUT inward (or along the side), and when the camera shows "
     "one walked it nearer a side the next goes the other way first. old: e26d", "e28"),
    ("MIRLT_HUNG_TRIES", "always", "hold", "F",
     "(Nick 9 Dec: 'it's okay if they fall'; 5 Dec: Right sat side-low for 2 h with one move) A hung robot with no "
     "'safe' try left makes one small try every pause anyway, in its own frame (no heading needed): the drives and "
     "pivots ranked by how far each takes its body away from its low end (the best guess of where the board is), "
     "side-low (roll) hangs included; a try that did not free it moves to the back of the list. hold: e26d (the round "
     "ends in a hold: 'no safe way out remains')", "e28"),
    ("MIRLT_TILT_ESCAPE_EDGE", "1", "0", "F M",
     "(firmware 2026-12-09e28; Nick 9 Dec) Sent to every robot at every run start as `set tilt_escape_edge` with the "
     "Pi's derived `tilt_escape_cm` (half the body + the bumper's lip + the stop at the recovery speed): while its tail "
     "is low, a forward drive may pass the robot's own front edge guard for that far. 0: the guard always stops it "
     "(firmware e26d; 5 Dec: 1,564 forward escapes refused)", "e28"),
    ("MIRLT_HEADING_HAZARD", "1", "0", "F",
     "(5 Dec: Left's heading was in doubt from 14:53 and its check never ran: 0 roaming moves for 3 h, 4,704 s in "
     "'hazard: 3 moves failed here' stops) The heading check runs from any standing state, hazard stops and creeps "
     "included, once a still pause has passed; the hazard keep-out it stands in does not block the check's short drive "
     "when that drive leaves it. 0: e26d (only from 'idle, no hold')", "e28"),
    ("MIRLT_PASS_PROFILE", "slow", "off", "F",
     "(5 Dec: the planner's pass 2.3 s with two robots roaming, not reproduced offline) A sampler thread looks at "
     "the planner's stack 20 times a second; the samples of every pass slower than 0.5 s (the e28 gate's mark) are "
     "added up and the top functions written to pass_profile.txt in the run folder every minute. A fast pass's samples "
     "are dropped. off: no profile", "e28"),
    ("MIRLT_CAMERA_OBJECTS", "log", "keep", "F",
     "(e29c, home 10 Dec: 46 camera 'new objects' in 5 min on the bare home board, wood grain, refused 83 % of the failed "
     "curve searches; Nick 10 Dec: nothing is on the home board, a fall is a failure not a danger) Something new the "
     "camera's brick watch sees is logged, not kept out. keep: a confirmed keep-out for every robot (e09)", "e29c"),
    ("MIRLT_WHEEL_BLOCKED_SKIP", "1", "0", "F",
     "(e31c, home 11 Dec 08:31: Left, pressed against the parked Center with its drives timing out, was called a failed "
     "wheel and parked) A wheel-check window in which something held the robot from outside (a front stop, a contact, "
     "a tilt) with BOTH wheels held is not judged; one wheel frozen while the other turns is judged (e31c-2: Left's real "
     "stall of 11 Dec 08:31); stuck calls and failed steps never excuse a window. 0: every window judged (e31b)", "e31c"),
    ("MIRLT_STEADY_LEARN", "log", "off", "F M C",
     "(e28c, 10 Dec run: log by default = learn and log, never send to a robot, until the gyro units are fixed; learn = send and save) (Nick 9 Dec 14:18: steady error as close to 0 as possible) Each robot's systematic odometry (wheel scale forward "
     "and backward, gyro scale, gyro drift, curve curvature and length scales; wheel left / right and track width "
     "logged) is a running estimate with its uncertainty, learned from every clean camera leg (no slip, hang, hand move "
     "or identity doubt) and every fitted curve piece, kept per robot and per surface on the Pi (steady_learn.json) "
     "across runs, sent to the robot and saved on it at every run start, and logged over time (calib_learn.csv). "
     "off: e26d (corrections per run, saved only past ARC_FIT_CI)", "e28"),
    ("MIRLT_STEADY_SAVE", "running", "ci", "F",
     "(Nick 9 Dec: 'the arc calibration was never saved because ARC_FIT_CI 0.03 rejected a 7-12 % spread') The "
     "end-of-run save takes the running estimate (any number of pieces, weighted by its uncertainty) instead of the "
     "all-or-nothing rule. ci: e26d (at least ARC_FIT_MIN pieces and a 95 % half-width under 0.03)", "e28"),
    ("MIRLT_MOTION_SIGN", "own", "move", "F",
     "(e28 b: an out-and-back's back leg read as forward made 'heading flipped' set a robot's heading 174 deg wrong) "
     "Whether the camera's line of a robot is a forward or a backward drive comes from its own track against its own "
     "heading over the last half second. move: e28 (the move's own reverse flag, its first leg's)", "e28"),
    ("MIRLT_TILT_HEADING", "0", "1", "F",
     "(e28 b: carried robots hung at the edge with their heading 60-120 deg wrong drove along or over it on that "
     "heading) A robot hung beside an edge has its low end toward that edge: its tilt and the edge give the heading it "
     "must have; its own more than 30 deg (chosen; DOE: bench hangs) from that makes its heading unknown, and the tilt alone decides its "
     "tries. OFF by default: the simulator's corner hangs put the low end up to 73 deg from the edge's normal (tip_corner "
     "slowed past its 20 s mark), so the premise does not hold for this body; 1 to try it", "e28"),
    ("MIRLT_ID_SIG_TURNED", "length", "vector", "F",
     "(e28 b: pair_hand seed 3, a robot carried and turned 117 deg was refused its own sightings for 140 s because its "
     "4 cm identity drive was compared as a vector on its old heading) While a robot is lost or its heading is unknown, "
     "the motion signature compares how far its sightings moved with how far its own wheels say it drove, not the "
     "direction. vector: e28 (always the direction too)", "e28"),
    ("MIRLT_STEADY_PIECE", "follow", "pi", "F",
     "(e28 b: arc_d_scale did not converge, 0.1-8.8 % off after 30 min) A curve piece's length is counted from its "
     "wheels between the robot's OWN start and stop of that step (its FOLLOW rows' current step), not between the "
     "Pi's 'started' and 'done' reports. pi: e28 (the reports' arrival times)", "e28"),
    # (e29, the 10 Dec home run: the planner's pass took 6.9 s with three robots, the robots stood 81 % of the time)
    ("MIRLT_PASS_FAST", "1", "0", "F M",
     "(e29) Speed-only changes to the planner's pass, same results: the robots' filter updates in closed form (no "
     "matrix inverse), the clock offset of each robot kept as a running minimum (not searched for every RAW row), the "
     "standing jolt check's median kept sorted (not re-sorted for every row), the proven workspace's distance from "
     "per-cell coefficients, scipy's statistics loaded at the start (not in the middle of a run). 0: e28's code", "e29"),
    ("MIRLT_RAW_BATCH", "pass", "row", "F",
     "(e29; 10 Dec: 46 % of the slow passes went into the robots' RAW rows, ~40 a second a robot, one filter step each) "
     "The RAW rows a robot sent since the last pass go into its filter as one step per run of rows that are all "
     "standing or all moving, at most 0.25 s each (chosen: the motion model's integration step; DOE: no), their speeds "
     "averaged over their own times; every row still goes to the tilt, jolt and evidence checks. row: one filter step "
     "per RAW row (e28)", "e29"),
    ("MIRLT_PASS_CLOCK", "now", "start", "F",
     "(e29; 10 Dec: 124 false 'did not move in 0.00 s' verdicts: the pass's time was taken before its slow part, so a "
     "step's start and end read in one pass had the same time) Each robot message is handled at its own arrival time, "
     "the tick at the time after the fixes were read, and a step's start and end are timed by the robot's own clock "
     "(its STEP ms). start: e28 (everything at the time the pass started)", "e29"),
    ("MIRLT_HORIZON", "measured", "fixed", "F",
     "(e29; 10 Dec: the 3 s horizon ran out inside every 6.9 s pass and the robots stopped after each move) The time "
     "booked ahead of every curve robot is 2 x the 95th percentile of the last 400 passes + 0.3 s (chosen; DOE: yes), "
     "never under the robots' 1.5 s watchdog nor over 12 s; the link process keeps the heartbeats going that long; the "
     "firmware's coast at the end of what was booked (arc_coast_ms) is set to the slow pass + 0.3 s (0.8-3 s), and on "
     "firmware 2026-12-10e29 the coast slows down instead of running at full speed and braking. fixed: e26's 3 s "
     "horizon, 0.8 s coast, heartbeats for 3 s", "e29"),
    ("MIRLT_SIDE_HEADING", "1", "0", "F",
     "(e29; 10 Dec: Right's heading was 90-135 deg wrong near a side) A trusted camera's heading (a camera trusted for "
     "heading, from the robot's straight motion) more than 30 deg (chosen; DOE: yes) off its own heading sets the heading "
     "from the camera at once (fpose), at most every 3 s; a step its own edge guard stopped ('plywood edge') while its "
     "heading pointed more than 90 deg away from the nearest side sets it to face that side (45 deg doubt) and asks for a "
     "camera-confirmed crawl. 0: e28 (the firmware's filter alone, which refuses a heading that far off)", "e29"),
    ("MIRLT_CREEP_TRACK", "1", "0", "F",
     "(e29; 10 Dec: never-still creeps on a wrong heading walked Right 43 cm to the bottom side, where it hung 20 min) "
     "Near a side, a creep goes straight back along the camera's track (a reverse with no turn retraces its last forward "
     "drive whatever its heading belief), when its wheels drove forward and its gyro turned under 20 deg since a sighting "
     "further in (the last 10 s). 0: e28 (the creep aimed by its heading)", "e29"),
    ("MIRLT_CURVE_BUDGET", "1", "0", "F",
     "(e29; the 10 Dec slow passes: a robot for which nothing fitted searched ~500 candidate curves in one pass, 9-40 s "
     "of the Pi's time while the other robots' horizons ran out) A curve search stops when the tick has spent 0.3 s of "
     "the Pi's time on searches (chosen; DOE: yes) and goes on next tick where it stopped (its candidate order kept). "
     "0: e28 (the whole search in one tick)", "e29"),
    ("MIRLT_CURVE_WHY", "1", "0", "F",
     "(e29) A curve search that found nothing writes why (curve_search.csv: candidates, refusals by the edge rule, keep-"
     "outs or which robot, its doubt and edge distance), and after 2 such searches in a row (chosen) its pose is "
     "measured again from a fresh camera fix before the next. 0: e28 (nothing logged, no re-measure)", "e29"),
    ("MIRLT_COORD", "train", "menu", "F",
     "(coord analysis, Nick 10 Dec: continuous full-speed movement first) How the robots' next pieces are chosen before "
     "the planner's own checks: menu (the balanced menu, as before), spread (a fan of pieces scored by the room they "
     "leave the others and the edges), train (one shared loop 20 cm in, counter-clockwise, same direction, spacing kept by speed), lanes "
     "(each robot its own small circle), pvd (each robot its own crossing ellipse, coordinated by speed only). Every "
     "piece still passes the edge rule and the reservations; when none fits, the menu takes over for that piece. "
     "(e30) train by default (the coord analysis: the loop drove most). menu: before the coord analysis", "coord"),
    ("MIRLT_STALE_DOUBT", "odo", "path", "F",
     "(coord analysis; 10 Dec: searches failed on the edge rule 23-29 cm from a side) How much a late camera fix adds to "
     "a robot's doubt: path (as before) counts every cm its wheels drove since the picture, as if odometry told nothing; "
     "odo counts only the odometry's measured drift over that path plus what its newest rows have not shown yet at top "
     "speed, since its position is the fix moved on by its own odometry. (e30) odo by default; its drift is the 10 Dec "
     "home runs' measured slope (95th percentile error against distance, tools/analysis/drift_rate.py), and the late-fix "
     "rule's own running rate takes the camera's noise floor off each correction first", "coord"),
    ("MIRLT_FLOW_FIXES", "1", "0", "F",
     "(coord analysis; the e29 home run of 10 Dec) 1: three fixes for continuous driving together: a late-fix 'slow to "
     "100 %' sets nothing and a slowed robot still gets its next piece queued; the next piece is chained unless the "
     "robot is off its path ACROSS it (along it is timing: 84 % of the simulator's off-plan stops); a creep never ends "
     "nearer an edge. (Camera objects: MIRLT_CAMERA_OBJECTS / MIRLT_PHANTOM_CHECK.) 0: before", "coord"),
    ("MIRLT_PHANTOM_CHECK", "0", "0", "F",
     "(coord analysis, Nick 10 Dec 14:22: robots may bump objects) 1: a camera 'new object' is a suspect, not a keep-out; "
     "a robot driving with it in front (within 32 cm) checks it with its front sensor: something there = confirmed "
     "keep-out, clear = phantom where that board area's objects have mostly been phantoms, else the next robot over it "
     "drives that piece at 4 cm/s: blocked (wheels turn, camera sees no progress) = confirmed, a clean pass = phantom, "
     "deleted. A dismissed object that is bumped later is confirmed then. Overrides MIRLT_CAMERA_OBJECTS while on. 0: "
     "MIRLT_CAMERA_OBJECTS decides (log or keep)", "coord"),
    ("MIRLT_TRAIN_LANES", "1", "0", "F",
     "(e30; coord analysis: robots were on the loop only 40-50 % of the time, a robot standing on it blocked the one "
     "behind, and loop pieces were refused by the edge rule at a doubt of 3-8 cm) The train's loop has inner lanes 6, 12 "
     "and 18 cm further in (chosen): when the loop piece is refused, the same pursuit on the nearest inner lane that fits "
     "(a way round a stood robot, room for a larger doubt), back on the loop as soon as it fits; last, a 6 cm crawl at "
     "3 cm/s that never gets nearer an edge or a robot, before the menu's long search. 0: coord (the loop alone, then "
     "the menu)", "e30"),
    ("MIRLT_TRAIN_PURSUIT", "1", "0", "F",
     "(e30; coord analysis: 36-58 % of the stops were stand-then-creep) A train robot with no piece is never sent a "
     "never-still creep while its search for the next piece is still going (a paused search is planned first, next "
     "tick); when the search finds nothing its next move is the crawl back onto the loop, and a creep only when the "
     "edge rule refuses every crawl. 0: coord (creeps after the still pause whatever the search is doing)", "e30"),
    ("MIRLT_SIDE_STALL", "1", "0", "F",
     "(e30; home 10 Dec run 2: Center 'stuck' 13 times in 80 s at one spot about 31 cm from the sides, its front sensor "
     "at 11-14 cm; later hung tail-low over the right side for minutes, its forward drives stopped by its own edge guard) "
     "A stall is also seen whatever piece runs (its wheels drove 3 cm or more while the camera saw under 1 cm in 3 s). "
     "A stall within 15 cm of a side (chosen) backs straight out at once, before a hang; a second stall within 10 cm "
     "of an earlier one (2 min) is felt as an obstacle (a keep-out its camera track can clear) and backed away from. "
     "A tilt recovery whose drive away from its low end left it hung pivots first next round (alternating sides), "
     "takes forward tries that end further in even before its body is wholly on the board, and has a longer escape "
     "past its edge guard (+4.75 cm a failed round, at most 16 cm, chosen; back to the derived 6.4 cm when level). "
     "0: e29 (the per-piece stuck check alone; the same recovery round again)", "e30"),
    ("MIRLT_CAM_CLOCK", "percam", "one", "F",
     "(e31; the e30 home run of 10 Dec evening: the overhead camera's pictures fitted the robots' own odometry 0.5-0.6 s "
     "after their time stamps while the side camera's fitted at 0, so the two cameras disagreed by 2.5 cm and the robots "
     "were held 'unsure near an edge', stopped 'off plan' and widened their doubt) Each camera's own time offset is "
     "learned while the robots drive (its sightings against each robot's own pose at shifted times, every 5 s) and "
     "applied to that camera's fixes once five estimates agree and it is 0.15 s or more (chosen). one: the single "
     "camera clock for every camera (e30)", "e31"),
    ("MIRLT_LATE_DRIFT", "record", "record", "F",
     "(e31; the e30 home run: the late-fix rule slowed robots 284 times on a drift of 0.3-1.1 cm per cm from the "
     "odometry-trust record, labelled 'prior', while the drift measured between fixes is 0.113) With MIRLT_STALE_DOUBT=odo, "
     "the late-fix rule and its safe-distance-along-the-path check use the measured drift (1.66 cm + 0.113 cm per cm, "
     "tools/analysis/drift_rate.py). record: the odometry-trust record as in e26-e30. (e31 gates: measured drove the "
     "simulator's robots into each other more, 52 against 37 % of the time a pair under 40 cm, and less accurately, so "
     "record stays the default until a real A/B run; measured is one setting away)", "e31"),
    ("MIRLT_LOOP_INSET", "fixed", "fixed", "F",
     "(e31; the e30 home run: the edge rule needed more than the loop's 20 cm in 16 % of its judgements, 60 % of the "
     "failed searches' refusals were the edge rule, and robots circled in place or escaped for half their move time) "
     "The train's loop sits as far in as the edge rule needs for a loop piece at the robots' measured doubt (the 90th "
     "percentile of the last 2 minutes, chosen), never under 20 cm nor over 30 cm (chosen); the lanes move with it. "
     "fixed: 20 cm (e30). (e31 gates: derived moved the loop to 22-30 cm, a shorter loop crowded the three robots and "
     "drove less, so fixed stays the default; the doubt is cut at its source instead, MIRLT_CAM_CLOCK and "
     "MIRLT_NOISE_GATES)", "e31"),
    ("MIRLT_TRAIN_SLOTS", "1", "0", "F",
     "(e31; Nick 10 Dec evening: 'sometimes they all drive toward a single point and end up bunched up'; the e30 run: "
     "two robots under 40 cm apart 46 % of the time) Slots on the loop turning like clock hands, evenly spaced and "
     "carried round by the robots that drive: a robot ahead of its slot slows (never under 40 %, chosen), one behind "
     "it drives at full speed, a joining robot aims further along the loop toward its slot, and a robot that stands "
     "does not hold the slots back or slow the one behind it (that one passes on a lane). 0: spacing by the gap to "
     "the robot ahead alone (e30)", "e31"),
    ("MIRLT_FRONT_FLOOR", "learned", "off", "F",
     "(e31; the 10 Dec evening 8-hour run, nothing on the board: Center's front sensor stopped its steps at 10.5 and "
     "11.2 cm, all five zones 11-16 cm, and two front-sensor keep-outs stayed for the run 24-31 cm inside the x=0 "
     "edge) Each robot learns its own floor band (front readings under 25 cm while it drives with nothing ahead by "
     "the camera, from 4 or more places) and its drive's front stop (follow_look_cm) is set under it, never under "
     "safe_front_cm; a front stop the camera has nothing for, inside its band or with the zones reading alike (a "
     "floor), makes no keep-out and no back-off; a keep-out from the front sensor alone (stalls included) is never "
     "kept for the run: it fades (15 s) unless the camera sees the thing. off: e30 (felt twice = kept for the run)",
     "e31"),
    ("MIRLT_STALL_NET", "net", "path", "F",
     "(e31; the 10 Dec evening run: Center's small creeps and pivots read as stalls, its wheels' 3.2 cm of PATH against "
     "the camera's 0.9 cm of NET travel, trapping it at a side) The wheel-stall check compares like with like: its own "
     "NET travel between the first and last picture times against the camera's (medians of 3 sightings at each end), "
     "a stall only when its own is at least 3 cm and 4 camera noise sigmas and the camera's under a quarter of it; "
     "never during a creep, reverse, back-off, rescue, inward step, circle or escape. path: e30's check", "e31"),
    ("MIRLT_PARK_FIRST", "1", "0", "F",
     "(e31b; the 10-11 Dec battery-out run: Center reached the 10 % floor and stood 'idle' for 36 min without ever "
     "parking, because the park call was the last of about 20 branches in the idle loop and an earlier one held it) "
     "Every tick, before anything else, a robot at or under the battery floor parks (where it stands when it cannot "
     "drive to a spot). 0: e30's order (the floor checked last)", "e31b"),
    ("MIRLT_SLEEP_CONFIRM", "1", "0", "F",
     "(e31b; the battery-out run: 'stop' and 'sleep 0' were sent back to back, the firmware refuses sleep while its run "
     "is still going, and both parked robots stayed awake, drained 13.5-14 % an hour and ran down to 1-2 %) A parked "
     "robot is sent 'stop', and 'sleep 0' only once its run has ended (its RUNEND heard, or a 'busy' answer re-sends "
     "the stop); retried until it says it is sleeping or goes silent. 0: stop and sleep sent together (e30)", "e31b"),
    ("MIRLT_PARK_OFF_LOOP", "1", "0", "F",
     "(e31b; the battery-out run: both robots parked 20-24 cm from a side, on the shared loop's line) A robot parks in "
     "the free board corner pocket outside the loop's rounded corner nearest to it (body clear of the sides, away "
     "from the loop by the train's spacing); none free or reachable: the old spot near an edge. 0: e30's spot", "e31b"),
    ("MIRLT_WHEEL_FAIL", "1", "0", "F",
     "(e31b; the battery-out run: Center's right wheel read 0 rpm from 22:27 to the end while its left wheel turned; "
     "nothing flagged it and it pivoted 3 hours in one place, 750 'drive timed out') While its steps run, each wheel's "
     "turning share is compared over 30 s of driving; the slower under 0.28 of the faster (derived from that run: "
     "healthy windows never under 0.56, the dead wheel's never over 0.35) twice running is a FAILED WHEEL: said "
     "loudly, a phone push, parked where it stands as an obstacle for the rest of the run, no calibration saved for "
     "it. 0: not checked (e30)", "e31b"),
    ("MIRLT_CAL_SAVE_GUARD", "1", "0", "F",
     "(e31b; the battery-out run saved Center's calibration learned on a dead right wheel and loads it at the next "
     "start) End-of-run calibration saves (steady error, curves, corrections, odometry trust) skip a robot with a "
     "failed wheel or with more failed than finished drives. 0: saved for every robot (e30)", "e31b"),
    ("MIRLT_TRAIN_HOLD", "0", "noescape", "F",
     "(e31b; the e30 run and the battery-out run: bunching in the board's middle began after a blocked robot circled "
     "or escaped inward; 2030 circles and 1186 escape curves overnight) A train robot near the loop or a lane whose "
     "loop, lane and crawl pieces are all refused holds its place on the loop (it waits for the next pass, the never-"
     "still rule still moves it after its pause) instead of circling in its disc or escaping inward. noescape: it may "
     "circle in its own disc but never escapes inward; hold: it stands its place until a piece fits. 0 (the default): "
     "e30's circle and escape. (e31b gates, 8 seeds with every fault: hold drove 52 % and bunched 50 %, noescape 52 % "
     "and 47 %, against 0's 57 % and 43 %: both held robots back more than they spread them, so 0 stays the default)",
     "e31b"),
    ("MIRLT_LOST_FRAMES", "1", "0", "F",
     "(e31b; Nick 10 Dec 21:53: save frames when the cameras cannot find a robot; the battery-out run kept none for its "
     "64 lost episodes) At every 'lost' and 'seen again' moment both cameras' newest pictures are saved and a row "
     "goes to lost_frames.csv: the robot's own position and the label's doubt (1.7 cm + 0.11 cm per cm driven since "
     "its last fix), or the camera's position when seen again; at most one a robot every 5 s (chosen). 0: none", "e31b"),
    ("MIRLT_REC_RESTART", "1", "0", "F",
     "(e31b; the battery-out run: at 04:17 the recorder process ended, both cameras' pictures stopped for the last 54 "
     "min and nothing restarted it) When the bridge hears no picture from any camera for longer than its own frame "
     "watch allows and the picture server refuses the connection, the recorder is started again (run-fleet-pi.sh rec), "
     "at most once a minute, said and pushed. 0: only warned (e30)", "e31b"),
    ("MIRLT_L0_RETRY", "1", "0", "F",
     "(e31b; brief item 6, the 10 Dec 21:35 start: Right not found by its lights near an edge stopped the start) A "
     "robot its lights do not find is looked for again; after that the run starts with the robots found and the rest "
     "join when the camera finds them. 0: the start stops (e30)", "e31b"),
    ("MIRLT_HEALTH_CHECK", "1", "0", "F",
     "(e31b; the battery-out run: Center's dead wheel was never flagged) Before the run: each wheel turns both ways (a "
     "short turn on the spot each way, read from its own wheel speeds), the battery is over the floor, each camera "
     "sends pictures; a problem is said, logged in health.csv and pushed, and that robot stays out. 0: no check", "e31b"),
    ("MIRLT_NOISE_GATES", "derived", "fixed", "F",
     "(e31; the e30 home run: 281 'off plan' events at 4-6 cm, 206 of them stops, and 36 'unsure near an edge' holds at "
     "a 3.7-5.7 cm own-vs-camera gap, while that gap's own 99th percentile was 6 cm) The off-plan distance and the "
     "'unsure near an edge' tolerance are never under the measured 99th percentile of the own-vs-camera gap of "
     "driving robots (the last 600 fixes); fixed: 4 cm and 3 cm (e30)", "e31"),
    # -- (e32) stalls, health, clocks, headings, camera bias, USB ------------------------------------------------------
    ("MIRLT_STALL_GUARD", "1", "0", "F",
     "(e32; 11 Dec: Center's right wheel and Left's left wheel became intermittent after long stalls; Left's 08:31 run "
     "had 43 stall-seconds in 22 min, Center's dead wheel 5,500 overnight) From every RAW row while it drives: one wheel "
     "not turning while the other turns, or both held, for 1.0 s (derived: healthy wheels' zero readings last at most "
     "0.94 s) stops the drive at once and backs it off a little; with both wheels held, something within reach ahead or "
     "another robot within contact range, the same push is not tried again (felt). Firmware 2026-12-11e32's own cut "
     "('stall ...') is handled the same. The same wheel stalling 3 times (5 firmware cuts) in 2 minutes is a FAILED "
     "WHEEL: said, pushed, parked. Stall-seconds counted (stalls.csv). 0: e31 (only the 30 s wheel windows)", "e32"),
    ("MIRLT_FW_STALL_CUT", "1", "0", "F",
     "(e32) Firmware 2026-12-11e32 ends a follow step itself when a wheel commanded at least 5 rpm turns under a "
     "quarter of it for 0.7 s (stall_cut_ms 700): the fastest stop. 0: `set stall_cut_ms 0` at every start (the robot "
     "drives as firmware e29 did)", "e32"),
    ("MIRLT_ROBOT_CLEARANCE", "wide", "e31", "F",
     "(e32; the 10-11 Dec battery run: 8 robot-against-robot tilts; 08:31: Left 19-25 cm from the parked Center with its "
     "front stops on Center's face) A parked or out robot (battery, failed wheel) is kept clear by a roaming robot's "
     "front-stop reach more (as a robot parked at the start already is), so no nose is planned close enough to press "
     "on it. e31: the stand reservation alone", "e32"),
    ("MIRLT_HEALTH_WHEELS", "dance", "turns", "F",
     "(e32; 11 Dec 08:31: the e31b health check's 30 deg turns were all refused, 'no compass check since power-on') The "
     "pre-run health check moves each robot by `run dance` (timed wheel moves the firmware runs before any compass "
     "check: a spin each way and wiggles) for one dance, read from its RAW wheel speeds: each wheel must turn both ways "
     "and neither may stall while the other turns. turns: e31b's `turn` legs", "e32"),
    ("MIRLT_ODO_SAVE_GUARD", "1", "0", "F",
     "(e32; 08:31: Left's odometry record was saved by the minute checkpoints while its wheel stalled, before the "
     "failed-wheel call) A robot with a stall in the last 2 minutes is skipped by the checkpoints; a robot whose wheel "
     "failed has its record put back to what it was at the run's start. 0: e31b (only the end save checks)", "e32"),
    ("MIRLT_CAM_CLOCK_SMOOTH", "1", "0", "F",
     "(e32; 08:31: the overhead camera's real offset was a steady 0.65 s while the live value wandered 0.30-0.95 s and "
     "swapped its reference camera once; the fit was 72 % of the slow passes' time) Each camera's offset is the median "
     "of its fits over the last 3 minutes (at least 10), moved at most 0.05 s per update, against ONE reference camera "
     "kept for the run; the fit runs vectorised in its own thread on the Pi, outside the planner's pass. 0: e31", "e32"),
    ("MIRLT_HEADING_GATE", "derived", "fixed", "F",
     "(e32; 08:31: 20 heading re-sets of 15-33 deg, 19 while turning; noise alone crossed the 15 deg line in 5.4 % of "
     "driving seconds on a 1.5 s track) The course check uses 3 s of camera track and its re-set line is never under "
     "the measured 99th percentile of its own readings (the last 600; like the noise gates); a side-camera heading "
     "reset needs a stretch of FORWARD motion with both wheels turning, as long as the camera's noise needs (at least "
     "5 cm), and the other camera agreeing when it sees the robot too (08:31: a wrong 161 deg reset from 1.1 cm of a "
     "one-wheel pivot). fixed: 1.5 s and 15 deg; any motion heading", "e32"),
    ("MIRLT_CAM_BIAS", "learn", "0", "F",
     "(e32; 08:31: the overhead and side cameras disagree by 2.2 cm even on standing robots, the 30 Oct floor "
     "calibrations) Learned online from standing robots both cameras see at once: the median difference over the last "
     "200 such pairs (at least 30) is taken off the camera that agrees less with the robots' own poses, and logged "
     "(cam_bias.csv). 0: not learned", "e32"),
    ("MIRLT_USB_WATCH", "1", "0", "F",
     "(e32; 11 Dec 04:17: both cameras went silent, the kernel said 'usb 1-1.4 ... error -71 ... unable to enumerate', "
     "only a reboot fixed it; 11 Dec the Pi read throttled 0x80000) When every camera is silent the USB devices are "
     "checked (lsusb, /dev/video*) against the run's start: vanished devices are said and pushed with the fix ('replug "
     "the camera or reboot the Pi'); `vcgencmd get_throttled` is read at the start and the end, logged and flagged. "
     "0: not checked", "e32"),
    # -- (e33) the 4-hour run of 11 Dec 19:05 (docs/results/home-2026-12-11-e32-right-4h) ---------------------------
    ("MIRLT_HDCHECK_UNSTICK", "1", "0", "F",
     "(e33; 19:05 at 67.6 min: a heading check's crawl was ended by a halt for a cross-timed dropped piece, the check "
     "stayed at its 'crawl' stage for 2.9 h and blocked every roaming piece) Any end of a check crawl (its own report, "
     "a halt, end_move) starts the check again; a check at 'crawl' with no crawl running starts again; a doubt gets at "
     "most 3 crawls and may hold back roaming at most half the robot's no-roaming limit, then it plans as before with "
     "the doubt in the edge rule. 0: e32", "e33"),
    ("MIRLT_ROAM_ALARM", "1", "0", "F",
     "(e33; 19:05: the never-still creeps kept Right moving for 2.9 h without a roaming piece, so no hang alarm fired) "
     "No roaming piece for N (130 s, derived: twice the longest normal gap in the 11 Dec runs; or 3 x the robot's own "
     "99.9th percentile gap once it has 200) is said, logged in roam.csv with what held it back, pushed to the phone, "
     "and a pending heading check is dropped. 0: not watched", "e33"),
    ("MIRLT_STALL_CMD", "1", "0", "F",
     "(e33; 19:05: all 5 Pi stall calls were false: the left wheel was the commanded-still inner wheel of a tight turn, "
     "the firmware's path follower having tightened a 10-16 rpm piece to a near pivot) Firmware 2026-12-12e33 logs the "
     "rpm it commands each wheel in its RAW rows (cl_rpm, cr_rpm); the Pi judges a wheel only while it was commanded "
     "at least 5 rpm, and until a robot's firmware sends those columns the Pi makes no single-wheel stall call (the "
     "firmware's own cut and the both-wheels call stay). 0: e32 (judged from the planned piece)", "e33"),
    ("MIRLT_OLD_CLOCK", "hold", "e32", "F",
     "(e33; 19:05 at 215.7 min: the one camera clock locked onto a false -2.9 s fit at the edge of its +-3 s search "
     "during repeated out-and-backs; fixes 'arrived before they were taken' and accuracy fell to ~45 %. In the four "
     "11 Dec runs its live fit never made a needed change after the start's value.) hold: the start's camera clock is "
     "kept while the per-camera smoothing (MIRLT_CAM_CLOCK_SMOOTH) runs, its live fit only logged; guard: live, but a "
     "value that makes fix delays negative, a fit at the search's edge or one from out-and-back / creep motion is "
     "refused and a jump over 0.5 s is said; e32: as before", "e33"),
    ("MIRLT_HEADING_SOURCES", "1", "0", "F",
     "(e33; 12:40 at 520 s: a heading set from the chord of a curved crawl sent Right on a 220 deg loop toward the "
     "edge; a second wrong reset came right after a contact call) No heading is set from a curved piece's chord, from "
     "the first 0.5 s of a reverse, or within 1.5 s after a contact call. 0: e32", "e33"),
    ("MIRLT_PARKED_REID", "0", "0", "F",
     "(e33; the e32 contacts gate: a parked robot slid by a hand is never seen again, a standing robot making no motion "
     "in the picture, and the planner kept its old spot clear while the others drove into it) When a roaming robot's "
     "front sensor or a stall feels something twice at one spot where no robot is known, a parked robot with no fresh "
     "sighting is taken to stand there and its keep-clear moves there. TRIED, NOT KEPT ON: in the e33 gates (6 seeds) it made no difference to "
     "contacts (7 on, 6 off): the simulated camera sees no standing robot and a misnamed sighting moves the keep-clear "
     "back; touch: on. 0 (default): e32", "e33"),
    ("MIRLT_SLIP_TILT", "own", "e32", "F",
     "(e33; 19:05: 184 slip calls an hour while roaming, all false: at 9 cm/s the tilt reading crosses the fixed 2.5 deg "
     "line) A slip's 'tilted' sign counts only while standing or slow, or past the robot's own driving tilt noise "
     "(its 99.9th percentile while driving); the camera's 'stood' test uses the same window as the wheels' travel. "
     "e32: the fixed 2.5 deg line", "e33"),
    ("MIRLT_OFFPLAN_SCATTER", "1", "0", "F",
     "(e33; 19:05: 220 off-plan halts an hour) The off-plan distance grows with the robot's speed x its fix delay and "
     "with its own measured own-vs-camera scatter at that speed. 0: e32 (the noise gate only)", "e33"),
    ("MIRLT_CAM_BIAS_TRACK", "1", "0", "F",
     "(e33; 19:05: MIRLT_CAM_BIAS=learn learned nothing in 4 h; offline a bias per 30 cm square lifts the overhead "
     "camera to 99 %) The bias is learned from both cameras' sightings while standing AND while driving, split along "
     "and across the robot's track: across the track is position bias, along it partly leftover timing, so only the "
     "across part is learned from driving. 0: e32 (standing pairs only)", "e33"),
    # -- (e34) the new 8 x 8 ft table with six robots on a laptop (Wednesday 16 Dec), off-plan halts, named robots, light
    ("MIRLT_OFFPLAN_STEER", "1", "0", "F",
     "(e34; 11 Dec 19:05: 155 off-plan halts in 67.6 min, Right pausing 0.2-0.4 s about 40 times an hour; 14 Dec 'very "
     "short stops occasionally') When the robot's own pose and the camera disagree past the off-plan line, it steers "
     "on: it is re-aimed as before when it can be; when it cannot (too little of the piece left, or no re-aim found) "
     "its queued pieces are dropped WITHOUT a stop (`hold`) and the next piece starts from where it really is. It "
     "halts only when the rest of its piece, driven from where it really is (the fused spot and the camera's spot), "
     "could break the edge rule: its doubt plus its stopping distance in the loop it coasts into. 'Unsure near an "
     "edge' steers on by the same test. handover: also queue the next piece from where it really ends while off plan "
     "(tried: more dropped-piece races and contacts in the gates). 0: e33 (re-aim, else halt)", "e34"),
    ("MIRLT_EDGE_POLICY", "site", "home", "F M",
     "(e34; Nick 14 Dec for the new table: 'in between': a larger fall, damage acceptable, but not hobbled by "
     "over-caution) The edge rule's position-doubt term is taken at the site's accepted chance of being further out "
     "than the 95 % doubt: home 5 % (factor 1.00, every run before e34), between 1 % (1.24), careful 0.1 % (1.52, the "
     "school's 99.9 % bound). site: the site file's edge_policy (home: home; table8: between). The chances are chosen "
     "from the fall's cost; never-still and no freezing holds stay as they are", "e34"),
    ("MIRLT_NAMED_ROBOTS", "1", "0", "F",
     "(e34; 14 Dec: a Right-alone run waited a whole 10-min sleep check-in for Left and Center, which were switched "
     "off) A run told which robots to use (robots=Right on the command line, or the site's robot list) waits and wakes "
     "only those; a robot heard that was not named is sent stop and left standing (the others keep clear of it), never driven. The wake wait for the "
     "named robots stays. 0: e33 (every robot of the site is waited for)", "e34"),
    ("MIRLT_RAW_RATE", "fleet", "fixed", "F",
     "(e34; six robots: on the Pi the robots' RAW rows alone would take over half the planner's core, its pass 3-4 s) "
     "Each robot's RAW rate (raw_hz) is set at the start so all the robots' rows together take at most the share of "
     "the planner's time three robots took at home (30 %), from the measured cost of one row on this computer: on a "
     "laptop the robots keep their 50 a second, on the Pi six robots get about 20. fixed: the firmware's own rate", "e34"),
    ("MIRLT_LIGHT_DEGRADE", "1", "0", "F",
     "(e34; 14 Dec: the overhead camera saw Right only 16 grey levels from the board (it needs ~30), L1 kept the only "
     "robot out and the run ended 'No robot passed L1') A robot the camera finds by its lights but whose body is low "
     "contrast is NOT kept out: it is calibrated and run on its lights (and the other camera), with a warning said "
     "before anything moves; a robot is kept out only when neither its body nor its lights are seen. The L0 lighting "
     "check says plainly, before anything moves, which robots are low contrast and what to change (lamp, blinds, a "
     "darker or lighter mat). 0: e33 (low contrast keeps the robot out)", "e34"),
    # -- e35: the first day on the 8 x 8 ft table with six new robots -----------------------------------------------
    ("MIRLT_PARK_ON_BOARD", "1", "0", "F",
     "(e35; 14 Dec home run: the battery park's corner pocket was cut from the workspace's outer search area, board + "
     "20 cm, so it aimed 9.3 cm past the board and only the robot's line sensors stopped it) The corner pocket is cut "
     "from the board itself, at least the edge rule's end room (doubt + stop) from both sides, and the drive there must "
     "pass the edge rule like any other move; otherwise the robot parks by an edge the usual way. 0: e31b-e34 (the "
     "outer limit's corners, the drive not checked against the edge)", "e35"),
    ("MIRLT_SCALE_GUARD", "1", "0", "F",
     "(e35; 14 Dec home run: Right's proof drive came back 18 % short, the start discovery shrank the board to 103 cm "
     "and saved gyro_scale 1.1048, while its gyro read 72.7 deg against the camera's 89.9) The gyro referees the board's "
     "scale (a turn's angle has no scale in it): a robot whose gyro disagrees with the camera's turn, or whose wheels "
     "and gyro read short by a similar ratio (a cut-short report), neither votes on the board's size nor pools its fit; "
     "a cut-short drive is redone once. On a site whose table was measured (table8) the board is never shrunk below it "
     "without at least two agreeing robots. Said loudly. 0: e10-e34 (the median ratio of every robot rescales)", "e35"),
    ("MIRLT_TAG_TRACKING", "auto", "lights", "F",
     "(e35; the new school robots carry AprilTags, so their lights may be hidden) auto: a laptop free roam tracks the "
     "robots by their AprilTags when `fleet.py tags` paired them (family, ids and which robot wears which found from "
     "the cameras and a quarter turn per robot, nothing typed; the tag plane's height measured where both cameras see "
     "a tag), the tag bridge's lock-on and motion detector covering a tag it misses; robots not paired are left out. "
     "lights: the robots' lights and outlines as before (every robot). tags: tags or refuse", "e35"),
    ("MIRLT_EDGE_LEARNED", "1", "0", "F",
     "(e35; a new tabletop: the edge guard's line threshold 150 was set on plywood) Each robot's edge_thr and edge_dir "
     "as the edge check (`fleet.py edgecheck`) learned them on this table (half-way between the table's swing and the "
     "drop's change; refused, and the plywood value kept, when the two cannot be told apart) are sent at the start of "
     "every free roam. 0: the plywood values (edge_thr 150, edge_dir 0) for every robot", "e35"),
    ("MIRLT_EDGE_CHECK_BOARD", "1", "0", "F",
     "(e35) A side the edge check felt more than 2 cm inside the camera's board line (AprilTag positions) is moved in "
     "by the median of its feels, at most 10 cm (feel_table's limits), for every later run on this board size; a "
     "larger difference is not applied (the camera setup is suspect: said). 0: the typed board", "e35"),
    ("MIRLT_CAMERA_COVERAGE", "1", "0", "F",
     "(e35; two webcams each over half of the new table: nobody had checked that together they see all of it) The "
     "planner's ground is the part of the table some camera sees (a robot's middle inside a picture, from the floor "
     "calibrations; said at the start with each camera's share); ground no camera sees is not planned into (felt "
     "ground still counts). 0: the whole typed table, as before", "e35"),
    ("MIRLT_STALL_SORTED", "1", "0", "F",
     "(e35; 14 Dec home run: 36 stuck halts in 3.7 h, all false: both cameras saw Right move, e.g. 'wheels 12.9 cm, "
     "camera 12.9 cm') The wheel-stall check takes the camera's sightings in the order they were TAKEN (they were in "
     "arrival order: two cameras' different lags put old sightings among the newest), and a robot the camera saw "
     "travel more than a quarter of its wheels' path is never called stuck. 0: e31-e34 (arrival order, medians only)",
     "e35"),
    ("MIRLT_SETTLE_AGREE", "1", "0", "F",
     "(e35; 14 Dec: 7 identity out-and-backs near the x 23-31 side, each finding Right 0.0-0.2 cm off) A gap between a "
     "robot's belief and the camera near an edge is settled by correcting to the camera, with no out-and-back, when "
     "its last 3 fresh sightings agree within the camera's noise and no other robot is near that spot (the identity "
     "guard still checks the correction); otherwise the test move as before. 0: e28-e34 (always the test move)", "e35"),
    # -- e36: Jay-Sun's school Visit points runs of 16 Dec ------------------------------------------------------------------
    ("MIRLT_CAM_GUARD_COMPARE", "picture", "now", "M",
     "(e36; school 16 Dec: pictures 0.25-0.5 s old, at 15 cm/s the age alone passed the 6 cm limit; 63 of 63 first "
     "resets had the robot's own pose ahead along its heading) The camera guard carries the newest picture forward by "
     "what the robot drove since it was taken before comparing it with the pose now, and ignores a picture taken "
     "before its last reset. now: the picture's own spot against the pose now (before e36)", "e36"),
    ("MIRLT_CAM_GUARD_LIMIT", "measured", "fixed", "M",
     "(e36) The camera guard's distance limit comes from the run's own measured agreement between camera and pose "
     "(median + 5 robust sd after 50 comparisons, never under the robot's 3 cm fix gate, never over 12 cm); the 6 cm "
     "until then. fixed: 6 cm always (chosen on 27 Oct)", "e36"),
    ("MIRLT_CAM_GUARD_RESET", "carried", "picture", "M",
     "(e36; 16 Dec: 19 of 24 follow-up resets flipped sign, one pushed a pose back 8.6 cm and the robot drove past its "
     "point toward the edge) A camera-guard reset sets the pose to the picture carried forward by the drive since it "
     "was taken. picture: the old picture's own spot written as the pose now (before e36)", "e36"),
    ("MIRLT_QUIET_NEVER_END", "1", "0", "M",
     "(e36; Nick: robots never give up, no fixed timeouts) A mission never ends because robots are quiet, held or out: "
     "it waits, says every minute which robots are quiet, since when and the likely cause, and a robot that answers "
     "again is checked and takes up its list where it left off. It ends only when a person stops it, at its time "
     "limit, or when every robot left is under the battery floor (said so). 0: the run ends when its last robot is "
     "out, and 90 s after the others finish (REJOIN_WAIT_S, before e36)", "e36"),
    ("MIRLT_HAZARD_EVIDENCE", "place", "any", "M",
     "(e36; 16 Dec 20:45: three done-reports in 6 s, two of them 0.03 s after the step was sent, put a hazard on a "
     "visit point for the rest of the run) A place becomes a hazard only when moves that were tried there did not "
     "move the robot; a step answered done faster than it can be driven is a robot-side refusal and is re-planned "
     "without marking the place. any: every failed step counts toward the hazard (before e36)", "e36"),
    ("MIRLT_POINT_FIX_TIME", "stop", "arrival", "M",
     "(e36; 16 Dec: 0.1 s stops were measured from pictures taken 0.25-0.5 s earlier, 5-6 cm short along the approach; "
     "19 false NOT REACHED in one run) A stop at a point is measured from pictures carried forward to the moment the "
     "stop began (by what the robot drove since each was taken). arrival: every picture that arrived during the stop, "
     "wherever the robot was when it was taken (before e36)", "e36"),
    ("MIRLT_SAME_POINT_VISIT", "new", "count", "M",
     "(e36; 16 Dec 20:43: with one of two alternating points dropped, the robot was credited 32 visits of the other "
     "without leaving it) A stop at the point of the robot's last counted stop, with less driven in between than a "
     "stop may be off its point, is the same stop: said, listed as not reached, not a visit. count: every stop counts "
     "(before e36)", "e36"),
    ("MIRLT_HAZARD_RECHECK", "1", "0", "M",
     "(e36; a hazard never expired: 16 Dec 20:43 it cost every later visit of a point) A place hazard is lifted when "
     "a drive that started inside it is judged as moved by the wheels, accelerometer, front range and camera; the "
     "points it hid are tried again. A hazard set again at a place lifted before stays for the run. 0: a hazard "
     "stays for the run (before e36)", "e36"),
    ("MIRLT_STOP_LEAD_ABOVE", "extend", "hold", "M F",
     "(e36; 16 Dec: the tour drove at 15 cm/s on stop leads calibrated at 5 and 10 cm/s, and stops overshot 3-4 cm) "
     "Above the fastest calibrated speed the stop lead goes on along the line through the two fastest calibrated "
     "speeds (one speed: in proportion to the speed), and its cap grows in the same proportion. hold: held at the "
     "fastest calibrated speed's value (before e36)", "e36"),
    ("MIRLT_BATTERY_RECHECK", "start", "floor", "M",
     "(e36; 16 Dec 18:24: a robot let to start at 21 % under the 25 % floor was refused at its first re-check for the "
     "same battery and stood held for 12 min) One battery rule for the start and the re-check: a robot the start let "
     "run under the floor is not refused for the floor at a re-check. floor: any re-check under the floor fails "
     "(before e36)", "e36"),
    # -- (e37) fleet continuity: two or three robots drive without breaking up every few seconds
    ("MIRLT_YIELD_NOW", "1", "0", "F",
     "(e37; 10-11 Dec home runs and the simulator at three robots: 245 stops a robot-hour, median unbroken drive 4.5 s; "
     "a robot for which no piece fitted stood one fix delay plus half a second before every never-still creep, creep "
     "after creep) The pause before a never-still creep is as long as the robot's pose needs: none when it is not "
     "lost, its heading is not in doubt and its newest camera fix is fresh and agrees with its own pose within the "
     "camera's noise (nothing a new picture would tell it); otherwise the fix delay as before. A robot blocked by "
     "another robot's reservation yields by creeping at once instead of standing. 0: e17-e35 (always the fix delay "
     "plus 0.5 s)", "e37"),
    ("MIRLT_YIELD_LOOP", "1", "0", "F",
     "(e37; simulator, three robots: 60 % of the pieces that ran out did so while the search for the next piece was "
     "paused for the pass's time budget) A robot whose next-piece search is still paused when its committed pieces "
     "have less time left than one more pass (the measured 95th percentile) and the link's latency circles in its "
     "own reserved disc meanwhile (the loop piece, as when nothing fits) instead of running out and standing. "
     "0: e29-e35 (waits for the search)", "e37"),
    ("MIRLT_GIVE_WAY", "0", "0", "F",
     "(e37; the simulator at three robots: every piece of the search had to end with a free loop disc, a 10 cm circle "
     "beside its end, and on the 122 cm board that is what another robot's reservation or the edge rule refused; the "
     "never-still creep that followed is a turn on the spot and a short straight, three pauses each) When no piece "
     "fits, the curve search's last rung is a give-way arc: 5-8 cm at 4 cm/s, no loop disc reserved (it ends in a "
     "stop like a creep, its coast reserved with it), taken when it keeps the edge rule and the reflex gap to every "
     "reservation; of those that fit, the one that stays furthest from every other robot's reservation. It is a curve "
     "piece, so the next piece is searched from its end while it drives. TRIED, NOT KEPT (off by default): in the "
     "gates it drove less and stopped more than the other three e37 switches without it (80.9 % against 84.2 % "
     "driving, 215 against 173 stops a robot-hour, three robots, seeds 1-2): its arcs end with no disc to circle in. "
     "1: on. 0: e35 (stands, then creeps)", "e37"),
    ("MIRLT_LATE_CRAWL", "0", "0", "F",
     "(e37; simulator, three robots: 30 stops a robot-hour were 'late fixes: waits for the camera') A robot whose "
     "fixes arrive late slows as before, but where the rule would stop it (fspd 0) it goes on at the firmware's "
     "slowest (2 cm/s) while that crawl over one fix delay, with its base error, still fits the room to the nearest "
     "edge and keeps the bodies of the nearest robot apart, no robot's identity is in doubt and its newest picture "
     "is where its own pose says it was; otherwise it stops as before. 0: e17-e35 "
     "(stops, and crawls only after the never-still pause)", "e37"),
    # -- (e38) the drive speed as a data decision (Nick 17 Dec; requirement R1: a stop within 2 cm at the median and
    #    3 cm 95 % of the time)
    ("MIRLT_VISIT_SPEED", "derived", "typed", "M",
     "(e38; Nick 17 Dec: 'The speed should be a data decision, not arbitrary'; 16 Dec: tours typed at 15 cm/s stopped "
     "4.1 cm from their points at the median, 5.8 cm at the 95th percentile, and the wheels cannot turn faster than "
     "12.5 cm/s) Visit points drives each robot at the fastest speed whose measured stops meet requirement R1 (median "
     "within 2 cm, 95 % within 3 cm, each with a margin for how many stops were measured), from the robot's own "
     "speed-ladder record (speed_ladder.py), never over the camera guard's limit (speed x the 95th-percentile "
     "picture age) or the firmware's wheel ceiling; with no ladder stops yet, the fastest speed its stop lead was "
     "calibrated at. The reason is said in the terminal and in Mission Control. A typed speed is still used as typed "
     "and warned about when the record says it breaks R1. ladder: only the measured levels themselves, nothing "
     "between them. typed: the typed speed, else the site's (before e38)", "e38"),
    ("MIRLT_STOP_APPROACH_LOG", "1", "0", "M",
     "(e38) Every stop at a point is logged with the speed it arrived at, how far past the point it stood along its "
     "approach and to the side (pictures taken after the wheels stopped), the lead its drive was sent with and how "
     "old the pictures were; each finished Visit points run adds its stops to the robot's speed-ladder record, so "
     "ordinary tours keep teaching the derived speed (not with MIRLT_VISIT_SPEED=typed). 0: not logged, nothing added (before e38)", "e38"),
]

DEFAULT = {s[0]: s[1] for s in SWITCHES}
OLD = {s[0]: s[2] for s in SWITCHES}
# (e19, audit finding 8: a typed "Auto" turned five off-by-default switches ON; "Fixed" was reported as set but was not
# "fixed") each switch takes only its automatic default or its old way (or "auto"), any case, spaces trimmed; anything
# else is refused: the default is used and the refusal said (refused())
CHOICES = {s[0]: (s[1], s[2]) for s in SWITCHES}
# (e28c) a switch with a third choice beside its default and its old behaviour
MORE_CHOICES = {"MIRLT_TAG_TRACKING": ("tags",), "MIRLT_OFFPLAN_STEER": ("handover",), "MIRLT_EDGE_POLICY": ("between", "careful"), "MIRLT_PARKED_REID": ("touch",), "MIRLT_OLD_CLOCK": ("guard",), "MIRLT_TRAIN_HOLD": ("hold",), "MIRLT_STEADY_LEARN": ("learn",), "MIRLT_COORD": ("spread", "train", "lanes", "pvd"),
                "MIRLT_STALE_DOUBT": ("odo",), "MIRLT_LATE_DRIFT": ("measured",), "MIRLT_LOOP_INSET": ("derived",), "MIRLT_FLOW_FIXES": ("1",), "MIRLT_PHANTOM_CHECK": ("1",), "MIRLT_GIVE_WAY": ("1",), "MIRLT_VISIT_SPEED": ("ladder",)}
for _k, _v in MORE_CHOICES.items():
    CHOICES[_k] = CHOICES[_k] + _v
_REFUSED = {}


def normalize(env, v):
    """(e19) The switch's value as one of its choices, or None for "auto" / empty / not one of them (refused)."""
    if v is None:
        return None
    w = str(v).strip()
    if w == "" or w.lower() == "auto":
        return None
    for c in CHOICES.get(env, ()):
        if w.lower() == str(c).lower():
            return c
    _REFUSED[env] = w
    return None


def refused():
    """{env: the refused value} seen so far (said at a run's start)."""
    return dict(_REFUSED)
_OFF = ("0", "off", "no", "false")
_FILE = None


def file_path():
    d = os.path.expanduser(os.environ.get("MIRLT_CONF_DIR") or "~/.config/mirlt")
    return os.path.join(d, "safety.json")


def _file():
    """The Pi's safety.json (Mission Control's Safety box), read once; {} when there is none."""
    global _FILE
    if _FILE is None:
        _FILE = {}
        try:
            import json
            with open(file_path()) as f:
                d = json.load(f)
            _FILE = {k: normalize(k, v) for k, v in (d.get("switches") or {}).items() if k in DEFAULT}
            _FILE = {k: v for k, v in _FILE.items() if v is not None}
        except (OSError, ValueError, AttributeError):
            pass
    return _FILE


def write_file(settings, path=None):
    """Mission Control's Safety box -> safety.json (only the switches not on "auto"). Returns the path or None."""
    import json
    p = path or file_path()
    if not env_from_settings(settings) and not os.path.exists(p):
        return None                            # every switch on auto and no file yet: nothing to keep
    try:
        os.makedirs(os.path.dirname(p), exist_ok=True)
        tmp = p + ".tmp"
        with open(tmp, "w") as f:
            json.dump({"version": VERSION, "switches": env_from_settings(settings)}, f, indent=1)
        os.replace(tmp, p)
        global _FILE
        _FILE = None
        return p
    except OSError:
        return None


def value(env, default=None):
    """The switch's value now: the environment's, else the Pi's safety.json, else the group's automatic default."""
    d = DEFAULT.get(env, default)
    v = os.environ.get(env)
    if env in CHOICES:
        v = normalize(env, v)                    # (e19) only its choices; "auto" and anything else: the default
    if v is None or v == "":
        v = _file().get(env)
    return d if v is None or v == "" else v


def flag(env, default=None):
    """An on / off switch: False for 0 / off / no / false, True otherwise (the group's default when unset)."""
    v = value(env, default)
    return str(v).strip().lower() not in _OFF


def changed():
    """[(env, value, default)] for every switch set away from its default now (said at each run's start)."""
    out = []
    for env, d, _o, _a, _w, _b in SWITCHES:
        v = value(env)
        if str(v) != str(d):
            out.append((env, v, d))
    return out


def start_words():
    """One line for a run's start: the group's version and any switch set away from its automatic default."""
    ch = changed()
    ref = refused()
    if ref:
        return ("Safety group: REFUSED (not one of its choices, its automatic default used): %s; " % ", ".join(
            "%s=%r" % kv for kv in sorted(ref.items()))) + (start_words_ch(ch))
    return start_words_ch(ch)


def start_words_ch(ch):
    if not ch:
        return "Safety group: every switch on its automatic default (%d switches; tools/fleet/safety_group.py show)" % \
            len(SWITCHES)
    return "Safety group: %d of %d switches set by hand: %s" % (len(ch), len(SWITCHES), ", ".join(
        "%s=%s (default %s)" % c for c in ch))


def snapshot():
    """{env: value} for a run's meta (run.json / summary)."""
    return {env: value(env) for env, *_ in SWITCHES}


def env_from_settings(d):
    """Mission Control's Settings > Safety box -> environment for the run it starts: "auto" (or empty) = the default;
    anything else is passed as it is. Unknown names are ignored (said by the caller)."""
    out = {}
    for k, v in (d or {}).items():
        if k in DEFAULT:
            n = normalize(k, v)                  # (e19) only its own choices pass
            if n is not None:
                out[k] = str(n)
    return out


def settings_defaults():
    """Mission Control's settings group: every switch "auto"."""
    return {env: "auto" for env, *_ in SWITCHES}


def doc():
    rows = ["| Switch | Automatic default | Old way | Used in | What it does | Since |", "|---|---|---|---|---|---|"]
    names = {"F": "free roam", "M": "missions", "C": "calibration", "T": "tracking layer"}
    for env, d, o, a, w, b in SWITCHES:
        rows.append("| `%s` | %s | %s | %s | %s | %s |" % (env, d, o, ", ".join(names[x] for x in a.split()),
                                                            w.replace("|", "/"), b))
    return "\n".join(rows)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    cmd = argv[0] if argv else "show"
    if cmd == "doc":
        print(doc())
        return 0
    if cmd == "exports":
        # (for run-fleet-pi.sh) the Safety switches set in THIS shell, as K=V words for a tmux command line (a tmux
        # session does not inherit the caller's environment once its server runs)
        print(" ".join("%s=%s" % (k, os.environ[k]) for k in DEFAULT if os.environ.get(k) not in (None, "")
                       and all(c.isalnum() or c in "._-" for c in os.environ[k])))
        return 0
    if cmd == "env":
        for kv in argv[1:]:
            k, _, v = kv.partition("=")
            if k not in DEFAULT:
                print("# %s is not in the Safety group" % k)
                continue
            print("export %s=%s" % (k, v or OLD[k]))
        return 0
    print(VERSION)
    for env, d, o, a, w, b in SWITCHES:
        v = value(env)
        print("%-24s %-9s (default %s, old way %s)  [%s]  %s" % (env, v, d, o, a, w))
    print(start_words())
    return 0


if __name__ == "__main__":
    sys.exit(main())
