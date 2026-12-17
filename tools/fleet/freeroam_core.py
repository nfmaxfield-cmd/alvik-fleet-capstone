#!/usr/bin/env python3
"""Home free roam, the controller (2026-11-05, Nick: "continuous simultaneous movement of multiple robots is the
accomplishment, that's a trophy"; 11:23: "the trophy is shiniest if they never stop moving").

No sockets and no clock of its own: every input comes in through on_*() with the time, every command goes out through
`out(name, text)`, every log row through `log(table, row)`. tools/fleet/freeroam.py runs it on the Pi (robots and
camera) and against tools/sim/fleet_sim.py; tools/fleet/freeroam_fastsim.py runs it many times faster than real time
for the stress tests. Same code in all three.

Layers, from planning to the last safety net:
  1. MENU      each robot's next move = turn x length x speed from a balanced menu: cells drawn least-used first
               (seeded; FREE_SHARE of the picks in a random order), the first one that is feasible is taken.
  2. PLAN      feasible = the end spot keeps EDGE_CC from every edge (plus its uncertainty) and the move, as a
               reservation in space AND time (turn spot, swept line sampled every SAMPLE_S, then standing at the end
               until its next move), never comes within PLAN_CC + execution margins of another robot's reservation
               in overlapping time windows (+ time slack for latency and timing error).
  3. FALLBACKS no menu move fits: off-menu (any heading, shorter), escape to open space, a holding turn on the spot
               (always possible: it never leaves its own circle). Deadlock (two robots holding next to each other):
               the lower-priority one yields (escape with the gap relaxed to REFLEX_CC). No waiting rung: Nick 11:23.
  4. REFLEX    every camera frame, ACTUAL positions and commanded motion, the next REFLEX_H_S: a predicted gap under
               REFLEX_CC -> the lower-priority mover changes speed (fspd), else steers (fsteer), else the other mover
               does; a hard stop only if nothing keeps it above HARD_CC within HARD_T_S (a "trophy break", logged).
  5. ROBOT     the robots' own front stop (follow_look_cm), edge guard, virtual border, heartbeat watchdog
               (firmware 2026-11-05b follow_wd_ms): their own safety stops, under all of the above.
Lost by the camera: dead reckoning with a growing bubble (BLIND_*), find-me wiggle when it grows too big; the old
cautious hold is kept behind lost_mode="hold".

(e22, 13 Nov) NEVER WAIT FOR A PERSON: any robot that stands longer than the camera needs to answer its last move takes
the next rung of the self-rescue ladder (rescue_watch / rescue_step), for ever; and no correction moves a pose beyond
the camera's noise unless the sighting is the robot's own (id_check).

(11-05d) MOTION STYLE (Nick, 5 Nov 16:06: "eliminate the stop and turn ... curving turns where velocity never drops
to 0"; "both options should always be available"): motion="curves" (the default here) or "stopturn" (everything
above, unchanged). In curves each robot on firmware 2026-11-05c or newer drives PIECES of constant curvature (follow
step R) that run into each other without slowing: the menu is curvature x length x speed; the next piece is planned
and queued while the current one runs; every piece ends where the robot can always LOOP AWAY (a circle of LOOP_R
inside the board, reserved for it), so when nothing else fits it circles in its own reserved disc instead of stopping;
the reflex slows to no less than V_MIN_AVOID or bends the curve (farc) instead of stopping; the robot's own front
check dodges (a tight curve away) instead of stopping. A robot on older firmware keeps stop-turn-drive (said at the
start, counted apart). Every moment a robot's speed reaches zero is logged with why (zeros.csv): the trophy is "never
stops".
"""
import bisect
import math
import os
import random
import sys

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)
import safety_rules as SR   # noqa: E402  (e08 Phase A: the rules shared with run_plan and observe)
import safety_group as SG   # noqa: E402  (e18: every safety switch's automatic default in one place)
import odo_trust as OT      # noqa: E402  (e18, 5: each robot's measured odometry trust, the blind-drive allowance)
import fused_pose as FP     # noqa: E402  (e09 Phase B: one filter per robot, fed by the tracking layer and RAW)
import camera_trust as CT   # noqa: E402  (e20: learned camera trust, heading from motion)
import error_shape as ES    # noqa: E402  (e21: ONE error shape per robot)

VERSION = "freeroam-2026-12-17e37"   # e37 (fleet continuity: two and three robots): the never-still pause as long as the pose needs (yield_pause, MIRLT_YIELD_NOW: a robot for which no piece fits and whose fresh fix agrees with its own pose creeps at once), the loop in its own disc while its next-piece search is paused and its pieces run out (MIRLT_YIELD_LOOP), late fixes: the slowest crawl where it fits the room to the edge and the bodies (MIRLT_LATE_CRAWL), and the give-way arc as the curve search's last rung (give_way_gen, MIRLT_GIVE_WAY: a short slow arc with no loop disc, the one furthest from every reservation). Before: "freeroam-2026-12-15e35"   # e35 (the first day on the 8 x 8 ft table with six new robots; the 14 Dec home run): the battery park's corner pocket cut from the board itself and its drive kept to the edge rule (pocket_spot, MIRLT_PARK_ON_BOARD); the wheel-stall check on sightings in the order they were taken and vetoed when the camera saw the robot move (wheel_stall, MIRLT_STALL_SORTED); a belief-vs-camera gap near an edge settled without an out-and-back when fresh sightings agree and no other robot is near (settle_by_agreement, MIRLT_SETTLE_AGREE). Before: "freeroam-2026-12-14e34"   # e34 (the new 8 x 8 ft table with six robots, 16 Dec; the 11 Dec off-plan halts): off plan with no re-aim steers on: the queued pieces dropped without a stop (hold) and the next piece handed over from where it really ends, a halt only when the rest from where it really is (both spots, its doubt, its stopping distance) could break the edge rule (steer_margin, steer_room, real_chain_end, MIRLT_OFFPLAN_STEER); "unsure near an edge" steers on by the same test; the edge rule's doubt at the site's edge policy (need_cm, MIRLT_EDGE_POLICY); each robot's raw_hz from the fleet's size and the row cost (raw_rate_watch, MIRLT_RAW_RATE). Before: "freeroam-2026-12-12e33"   # e33 (the 4-hour run of 11 Dec 19:05): a heading check whose crawl ends from outside starts again, a check at "crawl" with no crawl running restarts, at most 3 crawls and half the no-roaming limit per doubt (hdc_crawl_ended, hdc_blocked_too_long, MIRLT_HDCHECK_UNSTICK); no roaming piece for N said, logged in roam.csv, pushed, a pending check dropped (roam_watch, roam_n_s, MIRLT_ROAM_ALARM); the stall guard judges a wheel only when commanded >= 5 rpm (firmware 2026-12-12e33's cl_rpm / cr_rpm), no single-wheel call without them, 3 firmware cuts a failed wheel (stall_cmd_kind, MIRLT_STALL_CMD); the one camera clock held while the smoothing runs, or guarded against negative delays, search-edge fits and out-and-back motion, jumps said (align_clock, small_moves_in, MIRLT_OLD_CLOCK); no heading from a reverse's first 0.5 s or within 1.5 s of a contact, a curved chord compared with its own chord (chord_err, heading_src_refused, MIRLT_HEADING_SOURCES); a parked robot found by two touches (parked_found_by_touch, MIRLT_PARKED_REID=touch, off: no gain); the slip's tilt sign against its own driving tilt noise (slip_tilt_line, MIRLT_SLIP_TILT); the off-plan line by its own scatter at its speed (offplan_gate, MIRLT_OFFPLAN_SCATTER); the camera bias learned across the track while driving (cam_bias_drive, cam_bias_solve, MIRLT_CAM_BIAS_TRACK); fixes arriving before they were taken counted (neg_delay_s). Before: "freeroam-2026-12-11e32"   # e32 (11 Dec: two wheels failing after long stalls; the 08:31 analysis): the stall guard (stall_watch on every RAW row, stall_cut for its own and the firmware's cuts: stop, back off, the same push felt and not tried again, a repeat a failed wheel; MIRLT_STALL_GUARD, STALL_GUARD_S derived 1.0 s), parked robots kept a front stop's reach further (MIRLT_ROBOT_CLEARANCE), no odometry record from a stalling or failed wheel (odo_refused, MIRLT_ODO_SAVE_GUARD), the camera clock smoothed with one reference and a vectorised fit the runner runs in its own thread (cam_fits, cam_fit_bg, align_cams_smooth, MIRLT_CAM_CLOCK_SMOOTH), the course check on 3 s with a noise-derived line and side-camera resets only from forward motion the other camera agrees with (course_gate, side_reset_refused, MIRLT_HEADING_GATE), the camera-to-camera bias learned from standing robots (cam_bias_fix, MIRLT_CAM_BIAS), the planner's budgets on cpu_clock (the bench's deterministic timing). Before: "freeroam-2026-12-11e31c2"   # e31c-2: the held-window skip only when BOTH wheels were held (the 08:31 analysis: Left's stall was real). e31c (home 11 Dec 08:31 run: a window in which something held the robot from outside (front stop, contact, tilt) is not judged by the wheel check (Left falsely called a failed wheel against the parked Center); the run crashed when Left was parked for a failed wheel: a robot kept out at the start had made "parked" an instance dict, shadowing the parked() method; renamed parked_start). Before: "freeroam-2026-12-11e31b"   # e31b (the 10-11 Dec battery-out run, docs/results/home-2026-12-10-e30-battery): the battery floor first for every robot each tick (park_due, MIRLT_PARK_FIRST); a parked robot sleeps only after its run has ended, retried until it is silent (sleep_watch, on_runend / on_busy / on_sleep_said, MIRLT_SLEEP_CONFIRM); parking in a corner pocket outside the loop (pocket_spot, MIRLT_PARK_OFF_LOOP); a failed wheel found from the two wheels' turning shares, parked and pushed (on_wheels, wheel_judge, wheel_failed, MIRLT_WHEEL_FAIL); no end-of-run calibration for a failed wheel or mostly failed drives (cal_refused, MIRLT_CAL_SAVE_GUARD); a blocked train robot holds its place on the loop (on_lane, hold_on_lane, MIRLT_TRAIN_HOLD); both cameras' pictures and a labelled row at every lost / seen-again moment (lost_frame, lost_frames.csv, MIRLT_LOST_FRAMES); phone pushes (notify.py). Before: "freeroam-2026-12-10e31"   # e31 (the e30 home run of 10 Dec evening, docs/results/home-2026-12-10-e30): each camera's own time offset learned against the robots' odometry and applied to its fixes (MIRLT_CAM_CLOCK: align_cams); the late-fix rule and its path check on the measured drift (MIRLT_LATE_DRIFT); the off-plan distance and the "unsure near an edge" tolerance never under the measured own-vs-camera noise (MIRLT_NOISE_GATES: noise_gate); the train's derived loop inset and clock-hand slots live in coord.py (MIRLT_LOOP_INSET, MIRLT_TRAIN_SLOTS). Before: "freeroam-2026-12-10e30"   # e30 (Claude's coord decision under Nick's 10 Dec hand-over): the train's inner lanes and slow crawl before the menu, a train robot not lost skips the menu (MIRLT_TRAIN_LANES: coord_pick_gen, coord.py); a train robot with no piece pursues the loop instead of a never-still creep, a creep waits for a paused search, a robot with nothing to drive searches on its own budget (MIRLT_TRAIN_PURSUIT: train_crawl, never_still_watch, pick_curve); the odo doubt's drift is the 10 Dec runs' measured slope 0.113 cm per cm and the late-fix rate takes the camera's noise floor off each correction (STALE_PER_CM, drift_rate); a stall seen by the wheels against the camera whatever piece runs, near a side backed out at once, repeated with something in front felt as an obstacle, and a tilt recovery whose low-end drive failed pivots first with a longer escape past the edge guard (MIRLT_SIDE_STALL: stall_back, recover_step, recover_forward); steady_fix finds its chain by bisection (_after_t). Before: "freeroam-2026-12-10coord"   # coord analysis (Nick 10 Dec: continuous full-speed movement first): coordination strategies picked by MIRLT_COORD (coord_pick_gen, coord.py: menu as before, spread, train, lanes, pvd); a late fix's doubt from the odometry's drift (MIRLT_STALE_DOUBT=odo); three continuous-driving fixes (MIRLT_FLOW_FIXES: no no-op late hold, the next piece queued while slowed, off plan only across the path, net-inward creeps); camera objects as suspects the robots look at and touch (MIRLT_PHANTOM_CHECK: phantom_watch, phantom.py; a touch-stage suspect slows the piece over it). Before: "freeroam-2026-12-10e29c"   # e29c (home 10 Dec e29 run: 46 false camera objects from wood grain refused 83 % of the failed curve searches): the camera's new objects logged, not kept out (on_obstacle, MIRLT_CAMERA_OBJECTS=log; keep: as before). Before: "freeroam-2026-12-10e29"   # e29 (the home run of 10 Dec: robots stood 81 %, a 6.9 s planner pass): steps timed by the robot's own clock and the tick's own previous time (on_step t_ev, MIRLT_PASS_CLOCK); the horizon and the firmware's coast from the measured pass and curve-search time (h_s, coast_sync, lost_after: MIRLT_HORIZON); curve searches paused at a per-tick budget and resumed from where the robot is (pick_curve / _pick_curve_gen / veer_pick_gen, MIRLT_CURVE_BUDGET); why a search found nothing and a re-measure after two (curve_fail_why, remeasure, MIRLT_CURVE_WHY); a trusted camera heading 30 deg off resets the heading, the edge guard's trip is heading evidence (side_heading_watch, edge_guard_heading: MIRLT_SIDE_HEADING); creeps near a side go straight back along the camera's track (track_creep, MIRLT_CREEP_TRACK); the jolt check's running median and doubt worked out once per search (MIRLT_PASS_FAST). Before: "freeroam-2026-12-09e28b"   # e28b: a hung robot's small tries ranked by its tilted rows or what tilted it when its mean tilt is still diluted by level rows (hung_low_end; carry_edge seed 1 drove forward over the edge); a curve piece's length measured on the robot's own pose between its own start and stop of the step (steady_follow, steady_piece_count, MIRLT_STEADY_PIECE); a lost or turned robot's motion signature compares distances, not vectors on a heading a hand may have turned (MIRLT_ID_SIG_TURNED). Before: "freeroam-2026-12-09e28"   # e28 (the home 4-hour run of 5 Dec; Nick 9 Dec 14:10 and 14:18): slip watch (slip_watch, seen_spot, reflex_bubble: MIRLT_SLIP_WATCH); the worse of belief and camera near an edge and the test move that settles it (alt_spot, edge_ok, settle_start: MIRLT_EDGE_WORSE, MIRLT_EDGE_SETTLE); rescue moves never end nearer a side (rescue_loss, rescue_walk, rescue_unwalk, corner_near: MIRLT_RESCUE_EDGE); a hung robot keeps making small tries ranked by its tilt (hung_small_try: MIRLT_HUNG_TRIES); the heading check beside a standing neighbour (MIRLT_HEADING_HAZARD); the steady odometry error learned online (steady_fix, steady_arc: MIRLT_STEADY_LEARN, MIRLT_STEADY_SAVE). Before: "freeroam-2026-12-05e26d"   # e26d (home 5 Dec): a robot kept out at the start and parked on the board is a keep-out for everyone at its camera spot, moved by its sightings (on_parked, on_parked_seen, MIRLT_PARKED_KEEPOUT); the bridge's polygon obstacle read (obstacle_from_points, MIRLT_OBSTACLE_POINTS); open speed-zero stretches written at the end (end_zeros, MIRLT_ZEROS_END). Before: "freeroam-2026-12-05e26a"   # e26a (the independent audit of e26): a robot on firmware older than 2026-12-04e25 or unknown is flagged and e26's planning goes back to e25b's for the run (fw_before_e25, old_fw_fallback, MIRLT_OLD_FW); the watchdog stretch follows the runner's own link state (a failed link process hands it back). Before: "freeroam-2026-12-05e26"   # e26 (tracking and planning rebuilt, docs/build-reports/e26-tracking-and-planning.md): no watchdog stretch with the link process (LINK_SEPARATE), the identity authority (tracker_service, MIRLT_ID_AUTHORITY, off), drift from the odometry record and the safe blind distance along the path (MIRLT_DRIFT_MODEL, MIRLT_BLIND_PATH), the heading check from the camera track (heading_leg_watch, off), smooth corrections (pos_smooth, off), the receding horizon (committed_s, plan_next, MIRLT_PLANNER), the speed rule and the fastest allowed speed (speed_limit, MIRLT_SPEED_RULE, MIRLT_ROAM_SPEED), lost and held robots plan first (plan_order), creeps checked against every reservation (MIRLT_CREEP_RESERVED). Before: "freeroam-2026-12-05e25b"   # e25b (the independent audit of e25; and the overnight home run of 4 Dec, N1-N7: drop marks only on a confirmed heading, shallow and cleared by a camera track (MIRLT_DROP_MARKS), a lift seen by its line sensors (lift_watch; the board-wide search MIRLT_LIFT_SEARCH, off), a hung robot's floor-reading line sensors beat a keep-out ahead (MIRLT_HUNG_OWN_SENSORS), tilted against a robot: away from it (MIRLT_TILT_ROBOT_AWAY), a correction says how far its raw wheels drove (MIRLT_WHEELS_CHECK), no identity drive to a robot reading a hang): a tilted robot takes its tilt recovery before any rescue or identity rung, lost or not (MIRLT_TILT_FIRST); the identity drive's room over its whole heading-doubt cone, every direction where a hand may have turned it (cone_room, MIRLT_ID_DRIVE_CONE); a drive refused for tilt not re-sent (id_drive_refused, MIRLT_ID_DRIVE_REFUSED); with its heading unknown nothing near an edge driven on it (MIRLT_HEADING_UNKNOWN_SAFE); a reverse along its own track never ends nearer the edge (MIRLT_BACKOUT_ON_BOARD); pose sets: every body first, lost robots' too (pose_bodies_ok, MIRLT_POSE_SET_BODY_FIRST), a refusal honoured by every caller (refused_now, MIRLT_POSE_REFUSAL_HONOURED). Before: "freeroam-2026-12-04e25"   # e25 (home free roam 4 Dec; Nick's decisions D1-D3): tilt recovery by the low end with no 9 deg cap (low_end, tilt_raise, recover_keepout_ok), every pose set through the identity guard (pose_set_ok, on_parked_moved, id_prove), the identity light (light_ask / on_light_id, firmware 2026-12-04e25), the joint assignment and parting a touching pair (joint_step, pair_part), no turn on the spot where a corner can reach the edge (corner_can_reach, rescue_nudge), doubt / shapes / ladder waits bounded and the ladder's turns shared (unc, board_reach, rescue_dwell, the identity queue), a failed curve search not repeated every tick and the watchdog stretched to a slow pass (start_curve, pass_watch), reasons logged for skipped recovery tries and ladder ticks. Before: "freeroam-2026-11-13e22c"; (e25 14) while a robot's identity is being proven a standing sighting inside its shape does not name it (id_check, id_refused_unproven), and a far standing sighting names nobody while another robot has no fresh sighting of its own (id_refused_other_unseen)
VERSION_E22C = "freeroam-2026-11-13e22c"   # e22c (Nick 13 Nov ~10:00, boxed into a corner): a robot with no move that gains room asks every robot in its way out to step aside, nearest first, held or not (ask_way_out, MIRLT_BOX_ASK, off by default: contacts in the 25 runs); a held robot makes room and takes the ladder. Before: "freeroam-2026-11-13e22b"   # e22b: the ladder's clock restarts only when its own pose really moved (MIRLT_RESCUE_STILL), not on moves planned and then refused. Before: "freeroam-2026-11-13e22"   # e22 (Nick 13 Nov 07:03): robots never wait for a person: a never-ending self-rescue ladder after a derived dwell (rescue_step: heading from a short out-and-back, a move that gains room for its shape, else one that keeps its room toward learned camera coverage, else a turn on the spot; questions, NEEDS A HAND and click requests become notes; MIRLT_SELF_RESCUE); a correction, re-seed, "seen again" or escape only from a sighting that is the robot's (id_check: shape exclusivity, motion signature, track continuity; MIRLT_ID_GUARD); the robots' own escape off (MIRLT_FW_ESCAPE); planning paced by its measured cost, the spatial cull, a resumable menu search, the shape fit once a tick (MIRLT_PLAN_BUDGET); a lost robot is no longer held "unsure"; a slip's re-seed not projected by wheel travel that never happened. Before: "freeroam-2026-11-12e21"   # e21 (Nick 12 Nov): ONE error shape per robot (error_shape.Shape: a cone along its own track plus a disc for the error seen and the events it reports; MIRLT_ERROR_SHAPE) read by the plans (reservations carry it: MIRLT_SHAPE_PLAN), the edge rule, the blind stop, corrections and Mission Control; Nick's four stages (run, veer, found, pause and search: MIRLT_STAGES); no creep without the edge rule (MIRLT_LOST_CREEP); the ratchet broken on the Pi (consistency escape, MIRLT_CONSISTENT_ESCAPE) with the heading from its next move; 'inward by both' with two headings (MIRLT_INWARD_TWO_HEADINGS); the firmware filter's settings derived (MIRLT_FW_FILTER_PARAMS). Before: "freeroam-2026-11-12e20"   # e20 (camera trust): every fix says its camera (on_fix cam=); the odometry record learns only from a camera trusted for position there, weighted by that trust (MIRLT_ODO_LEARN_TRUST); heading from motion on every camera (camera_trust.MotionHeading: a camera's straight-drive line with its measured noise across it) as evidence for the cameras, a heading source handed with the next fix, and a heading in doubt settled without a crawl when it is precise enough (MIRLT_MOTION_HEADING). Before: "freeroam-2026-11-12e19"   # e19 (the Fable audit, 12 Nov): 7/10 ONE owner of wheel_scale (MIRLT_WHEEL_OWNER=pool), curves live from this session's fleet estimate (MIRLT_CURVE_LIVE, curve_live). H4 a correction beyond the robot's stated doubt (stated_doubt: its record from calibration-run data, MIRLT_BLIND_BUBBLE=record for every loss) needs motion proof (MIRLT_MOTION_PROOF: named far proves itself by an out-and-back, proof_watch; an unconfirmed correction permits no reverse toward an edge and does not widen the gate until its own move confirms it); after a restart its pose is sent and a heading check asked (on_restart / boot_watch); camera_test_step while the camera is not trusted. H6 a hung robot is never given up on (MIRLT_HANG_RECOVERY): the opposite of what tilted it first (tilt_cause), forward tries with the tilt stop raised when its nose points inward (recover_forward), growing rounds one derived pause apart, the fail memory per round, the tilt keep-out at the nearest edge, no refused creeps while tilted. H5 the creep token stands only while its holder's creep is under way; a stuck robot (tilted, recovering, its last moves did not move: stuck()) never holds or takes it. Before: "freeroam-2026-11-12e18b"   # e18b (the replay of all 10 home runs): a standing robot named all along beyond its 6 cm fix gate is corrected from the camera (MIRLT_FAR_NAMED_CORRECT); a standing re-seed keeps its own heading unless the camera's is better (MIRLT_RESEED_HEADING_KEEP); curve scales logged, not saved, until Nick decides (MIRLT_CURVE_SCALE_SAVE); the trust record pooled for the fleet (odo_trust, MIRLT_TRUST_FLEET). e18 (Nick 12 Nov decisions): (1) the tracking layer's out-and-back identity drive, made only where no body can touch (outback); (3) a creep with its heading in doubt beside a robot the camera has waits for room or goes straight away when no heading can close the gap; beside one it does not have, half steps at the slowest speed away from where it was last believed to be (MIRLT_DOUBT_NEIGHBOUR); (4) a lost / stray / needs-a-hand robot goes first (reflex priority) to the nearest readable point nobody uses, and a standing robot in its way makes room (MIRLT_LOST_PRIORITY); (5) each robot's odometry trust (odo_trust: shadow dead reckoning against the camera, its own record) gives its lost bubble and allows blind legs (curves through unreadable ground, blind_excursion) only where the predicted error keeps every margin with a way back; checked against the error found when seen again (MIRLT_BLIND_ALLOW); (6) every calibration correction (curves, straight drives) saved at any end by the agreement rules (save_corrections, MIRLT_SAVE_CAL_AT_END). Every safety switch read through safety_group. Before: "freeroam-2026-11-12e17"   # e17 (home 11 Nov, the 08:26 and 08:58 runs): (1d) a camera position the tracking layer named by elimination or a wiggle is a CORRECTION: its pose set from the camera at once (fpose, never rejected by its filter), said "CORRECTED", never "moved in" / REJOINED, and a held robot rejoins on it (MIRLT_CAMERA_CORRECT=0: as e16); (1e) a re-seed is projected to now and never lands while the robot turns (the Pi's copy of its heading is ~0.3 s old: 13-15 deg median jump when it landed mid-turn, MIRLT_RESEED_TURN=0: as before); (2) no driving blind on late fixes: each robot's measured fix age and drift against the room its path has (MIRLT_LATE_FIX=0); after an off-plan heading re-set the next move waits for a short crawl the camera confirms (MIRLT_HEADING_CONFIRM=0); (6) each robot's drift per cm measured from its own corrections. Before: "freeroam-2026-11-11e16"
VERSION_E16 = "freeroam-2026-11-11e16"   # e16 (home free roam 11 Nov 08:45-08:48, commit 4732a48: Right stopped at an edge and stood; then "REJOINED ... moved in" 1 s after NEEDS A HAND with nobody there, and Center pushed it off): (7) an edge stop reverses along the robot's own recorded track as far as the derived edge rule needs (observe.track_back_target), checked against the others' reservations, then re-plans; it holds and asks only when the track is unknown or blocked (MIRLT_EDGE_BACKOUT=0: as before); (8a) "moved in" needs evidence: a lift or a sustained camera move past its own measured noise, or its own drive out (MIRLT_REJOIN_EVIDENCE=0: as before); (8b) a robot held or stuck at an edge, or rejoined and not yet driven away, is a fixed obstacle with its uncertainty (own pose against the camera) in every plan and the reflex (MIRLT_PINNED_OBSTACLE=0); (8c) contact: a standing robot the camera sees move past its noise, or whose accelerometer jolts, stops the robots near it; a driving robot whose camera progress falls far below its wheels' stops and backs off; contact.csv (MIRLT_CONTACT_WATCH=0); (8d) a question nobody answers (ASK_WAIT_S) makes the run decide by itself, as an unattended run does (MIRLT_ASK_UNATTENDED=1: keeps asking); (9b) a standing robot's doubt no longer grows with its fix's age (home: "cannot tell whether it is clear of the edge" 22 cm in; MIRLT_STAND_UNC=0). Before: "freeroam-2026-11-10e13b"   # e13b (10 Nov, Nick 13:34): a standing robot (its own odometry shows no motion since its last fix) keeps that fix: never lost while it stands, sparse reads confirm it (MIRLT_STAND_TRUST=0: before); the lost threshold grows only for a camera slower than about 2.5 pictures a second (1.5 x the longest recent gap). e13 (10 Nov): never give up blind (BLIND_RULE edge: a lost robot drives on while its bubble + body + stop cannot reach an edge; BUBBLE_CAP behind MIRLT_BLIND_RULE=cap); stray return (a robot outside the readable area comes back along ground it drove); never give up (a robot held at an edge waits, says it needs a hand and rejoins: EDGE_PARK off); risk-based no-pictures limit per robot
VERSION_E12 = "freeroam-2026-11-10a"   # 11-10a (e12): the curve-fit maths moved into module functions (fit_arc_points, arc_summary, arc_agree) so the calibration's curve phase uses the very same (free roam's own fitting and saving unchanged); a robot held at an edge for EDGE_PARK_S is parked and said loudly, the others roam on (MIRLT_EDGE_PARK=0: before)
VERSION_E = "freeroam-2026-11-07e"   # 11-07e (Nick 7 Nov): a robot put down at or over an edge first tries the e08 tilt recovery, a person asked only if that fails (MIRLT_START_EDGE_MODE=wait: always wait)
VERSION_D = "freeroam-2026-11-07d"   # 11-07d (e10, the 7 Nov run 2 incident): the queue watch (every tick, off plan or a queued piece breaking the edge rule from where the robot really is: re-aimed or stopped, heading re-set), the surface-mark verdict less the uncertainty, the start check (held at an edge)
VERSION_C = "freeroam-2026-11-07c"   # 11-07c (e10 Phase C): proven workspace, probe ahead, corner shuffle, empty moves end, pictures 1/min
VERSION_B = "freeroam-2026-11-07b"     # 11-07b (e09 Phase B): the filter's pose and uncertainty for the planner and the
                                     # edge rule (pose_source "ekf"; "blend" the one-step blend as before), fixes with a
                                     # source and sigma from the tracking layer, the identity wiggle, camera objects and
                                     # parked-robot moves as evidence, a picture asked when unsure near an edge alone,
                                     # B3 heading from the raw gyro (switch, off)
                                     # 11-07a (e08 Phase A): fused position (A1), the derived edge rule on every swept
                                     # path with a sure / unsure judgement (A2), tilt recovery tries (A3), heading watch,
                                     # stop lead, surface marks (A5), fading keep-outs (A6), held robots rejoin (A7)
                                     # 11-05d: continuous curves (motion style "curves", firmware 2026-11-05c)

# ------------------------------------------------------------------------------------------------- body and board
HALF = 6.72             # the 9.5 cm square's half diagonal: a circle round the body however it turns. Not chosen
BODY = 9.5              # the body's side, cm. Not chosen
# ------------------------------------------------------------------------------------------------- chosen numbers
EDGE_CC = 16.0          # chosen: a move's end spot (its middle) at least this far from every edge: the body's corner
                        # 9.3 cm in (roam.py's 3 in + 1.5 cm was 15.8). The robot's own border (6 cm) and edge guard
                        # are under it. DOE: yes, 14 / 16 / 20 cm against edge-guard trips and menu coverage (long
                        # moves need room); docs/doe-backlog.md
TURN_EDGE_CC = HALF + 2.5   # a robot turns on the spot only with its middle this far in (corners swing 6.72 cm).
                            # Follows from the body plus 2.5 cm chosen; no DOE
PLAN_GAP = 4.0          # chosen: planned reservations keep the circles round the bodies this far apart (squares face
                        # to face: 7.9 cm). DOE: yes, 3 / 4 / 6 cm against fallbacks per hour and reflex events
PLAN_CC = 2 * HALF + PLAN_GAP          # 17.4 cm middle to middle, before margins
REFLEX_GAP = 2.5        # chosen: the reflex acts when the predicted circles come closer than this. DOE: yes, with
REFLEX_CC = 2 * HALF + REFLEX_GAP      # PLAN_GAP (16.0 cm middle to middle)
HARD_CC = 2 * HALF + 0.5               # 13.9 cm: under this the circles touch (two squares can first touch at
                                       # 13.44 when corner meets corner). Hard stop only if heading for this
HARD_T_S = 1.2          # chosen: ... within this many seconds. No DOE: a reaction time (stop takes ~0.3 s at 13 cm/s)
REFLEX_H_S = 2.0        # chosen: reflex looks this far ahead (Nick: "~1-2 s"). DOE: 1.5 / 2 / 3 s against events
REFLEX_STEP_S = 0.1
CLEAR_HOLD_S = 1.0      # an adjustment is undone after the nominal prediction is clear (+2 cm) for this long
SPEED_OPTIONS = (0.6, 1.35, 0.35, 1.5, 0.15)   # chosen order: smallest change first, slower before faster
STEER_OPTIONS = (25, -25, 50, -50, 80, -80)    # deg off the current heading; chosen
V_MAX = 12.0            # the wheels' top speed in a straight line is ~12.5 cm/s (70 rpm, 1.7 cm wheels); a faster
                        # setting is not asked for. Not chosen
PLAN_M0 = 1.0           # chosen: execution margin at the start of a move (the camera's ~1 sigma, FIX_SIGMA_CM)
PLAN_M_PER_CM = 0.06    # ... growing this much per cm along the move (turn error 3 deg = 0.05 cm per cm, distance
PLAN_M_MAX = 3.0        # error 1-3 %), capped here: with camera fixes the robots stay within 2-3 cm of the line 95 %
                        # of the time (28 Oct, Phase 0 gate). DOE: yes, against the reflex events per hour
SLACK0_S = 0.6          # time slack of every reservation: camera frame 0.08 s + tracking 0.1 + command and ack
                        # latency with one resend 0.3 + step start 0.1. Chosen from those; DOE: no (a sum)
SLACK_FRAC = 0.15       # ... plus this share of the time since the move was committed (turn time and the speed ramps
                        # are estimates). Chosen; DOE: from moves.csv est_s vs dur_s after the first run
SAMPLE_S = 0.25         # reservation samples (3.3 cm apart at 13 cm/s; PLAN_M0 covers half of that). Not chosen
TURN_DPS = 75.0         # turn time = TURN_S0 + |deg| / TURN_DPS (40 rpm wheels: 92 deg/s, slower near the end).
TURN_S0 = 0.6           # Estimates; moves.csv logs the real times
ACCEL = 20.0            # firmware drive_accel, cm/s per s. Not chosen
# the balanced menu (Nick approved 11:23: "mostly balanced, a small share of free picks")
TURN_BINS = (-150, -90, -45, 0, 45, 90, 150)   # deg (+ = left), each drawn +-15 (0: +-10). Chosen; DOE note below
LEN_BINS = ((10, 20), (20, 35), (35, 55), (55, 80))   # cm. Chosen
SPEED_BINS = (5.0, 7.5, 10.0, 13.0)           # cm/s: the DOE loop's speeds (Nick's figures)
FREE_SHARE = 0.10       # chosen: 1 pick in 10 tries the cells in a random order, not least-used first, so the three
                        # robots do not chase the same rare long cells at once (they cluster on the long diagonals).
                        # DOE: yes, 0 / 10 / 25 % against coverage evenness and fallbacks per hour
PAUSE_S = 0.15          # between moves (the robot's own step queue; no visible stop). Not chosen
EMPTY_MOVE_PAUSE_S = 0.5    # (e10) CHOSEN: after a move with nothing to send, pick again this soon (DOE: no)
# dead reckoning (lost by the camera)
LOST_AFTER_S = 0.6      # no camera fix this long = lost (run_plan.BLIND_AFTER_S). Not chosen here
STAND_TRUST = SG.flag("MIRLT_STAND_TRUST")   # (e13, Nick 13:34) a standing robot keeps its fix
STAND_UNC = SG.flag("MIRLT_STAND_UNC")     # (e16, 9b) ... and its doubt does not grow while it
                        # stands (0: the fix's age grows the doubt at 10 cm/s as before e16)
STAND_CM = 1.0          # ... "not moved" = its own odometry moved under this since the fix: the camera's own noise (~1 cm),
STAND_DEG = 2.0         # and under 2 deg turned (the gyro's drift over a minute is far less). Not tuning numbers: below
                        # what a camera fix could tell apart anyway
LOST_GAPS = 1.5         # (e13) ... and never under 1.5 x the robot's longest recent gap between fixes (lost_after).
                        # CHOSEN (4 x the 90th percentile held a trapped robot 66 s in the 1 s-late-camera stress test);
                        # DOE row (the dark-room rate, e13)
BLIND_BASE = 2.0        # bubble p95 = 2.0 cm + 0.07 cm per cm driven blind: MEASURED, 29 Oct logs, 22,000 stretches,
BLIND_PER_CM = 0.07     # straight drives up to 40 cm (run_plan.BLIND_ERR_*). Beyond 40 cm extrapolated
STALE_PER_CM = 0.113    # (e30) MEASURED: own-pose error against the camera between fixes, the slope of its 95th percentile
STALE_BASE_CM = 1.66    # against distance driven (and its intercept: the camera's own noise and clocks), the two home
                        # runs of 10 Dec on firmware e29, 53,520 windows (tools/analysis/drift_rate.py; 95 % range of the
                        # slope 0.109-0.117). The morning e28 run (before the e28c gyro-unit fix) gave 0.25-0.44. DOE: no
                        # (a measurement; re-measure after a firmware or calibration change)
BLIND_TURN_FRAC = 0.03  # heading error 3 % of the degrees turned blind (the e03 rerun: 0.85-0.90 deg per turn after the
                        # fit, 6 deg on a 173 deg turn before it): CHOSEN between the two, its lateral effect added
BUBBLE_CAP = 8.0        # BEFORE e13 (now MIRLT_BLIND_RULE=cap): over this the robot eased to a stop and wiggled
BLIND_RULE = SG.value("MIRLT_BLIND_RULE")   # (e13, Nick 12:51 "never give up", CLAUDE.md) "edge": a lost
                        # robot keeps moving on odometry and gyro while its bubble (grown per cm and degree blind) + half
                        # its body + its stop cannot reach an edge (blind_stop); the plans carry the bubble in their edge
                        # margins along the whole path. No fixed bubble cap. "cap": BUBBLE_CAP as before
REACQUIRE_CM = 2.5      # seen again: its pose is set to the camera's when they differ by more (run_plan). Not chosen
REACQUIRE_MAX_CM = 12.0  # ... over this, 3 agreeing fixes first (the camera may have the wrong robot)
WIGGLE_DEG = 20.0       # find-me wiggle: +-20 deg on the spot. Chosen; no DOE (any visible motion works)
LOST_HOLD_S = 1.5       # lost_mode "hold" (the old roam.py rule): halt a mover unseen this long
# robots
STUCK_S = 3.0           # driving with no camera travel (< 1 cm) for this long = stuck. Chosen; DOE no
SILENT_S = 6.0          # nothing heard for this long: "silent", kept as an obstacle where the camera sees it
OUT_SILENT_S = 120.0    # silent this long: out for the rest of the run (before e08; now behind silent_out=True: A7 holds
                        # it as an obstacle and rejoins it when the camera and its own pose agree again)
RESEND_S = 0.3          # a step or control not acknowledged is sent again after this (run_plan --resend-s 0.3)
HEARTBEAT_S = 0.5       # something goes to every robot at least this often (its watchdog: follow_wd_ms 1500)
WD_MS = 1500            # the robots' watchdog. Chosen: 15 camera fixes; DOE no (a safety timeout)
STATUS_S = 20.0         # battery asked this often
try:                    # (e08, A11) one source of truth: engine_checks.battery_floor("freeroam") = safety_rules' 10 %
    import engine_checks as _EC
    BATTERY_FLOOR = _EC.battery_floor(run_type="freeroam")     # Nick: each robot drives down to 15 % (e31b; was 10)
except Exception:  # noqa: BLE001
    BATTERY_FLOOR = 15
PARK_EDGE_CC = EDGE_CC + 3.0   # a parked robot's spot: near an edge, out of the way
FRESH_FW = "2026-11-05b"       # fspd / fsteer / follow_wd_ms
# (11-05c, the first real run, 5 Nov 14:35) camera timing, discovered keep-outs, backing off, the edge trap
CAM_DELAY0 = 0.15       # a fix's delay (picture taken -> here) assumed until measured. The real home Pi: 0.42-0.46 s
                        # (the camera bridge's own processing, bridge/events.jsonl, 5 Nov). Measured online after ~10 fixes
CLOCK_DEADBAND_S = 0.25 # the camera's and this controller's clocks are taken as one clock unless the fixes line up with
                        # the robots' own poses this far or more apart (the own poses' WiFi lag is 0.1-0.2 s: 5 Nov logs).
                        # Chosen; no DOE (a threshold above a measured lag)
CLOCK_EVERY_S = 5.0     # the clock alignment is redone this often (only from robots that move)
VERIFY_CM = 5.0         # a camera spot far from the robot's own pose (> REACQUIRE_MAX_CM) is believed only after the
                        # camera has followed the robot's own motion for this far with an unchanged offset (5 Nov: the
                        # camera put Center 45 cm off, on Right's spot, and the controller set Center's pose there).
                        # Chosen; DOE: no (any travel the camera must agree with; 5 cm is 5 camera sigmas)
VERIFY_STILL_S = 2.0    # ... or, standing still, the camera's spot steady this long (and nobody else there). Chosen
WALL_MIN_IN = 3.0       # ... and at least this far (closer is the calibration's own error and the felt point's). Chosen
WALL_MAX_IN = 20.0      # a side moves in at most this far from the calibration's (more: an object). Chosen
KEEP_R = 2.0            # a felt obstacle point (front stop, edge guard) is a keep-out disc this big: the front sensor's
                        # zones are ~1 cm apart at 3 cm. Chosen; DOE no
KEEP_GAP = 1.0          # planned bodies' circles keep this much more from a keep-out. Chosen; DOE with EDGE_CC
BACK_CM = (8.0, 6.0, 4.0)   # backing off after the robot's own front stop: the longest of these that fits. Chosen:
                            # 8 cm takes a 2.9 cm obstacle past the turn check (safe_front_cm 7) with room. DOE no
BACK_V = 5.0            # cm/s: backwards is blind (no rear sensor): slowest menu speed
CORNER_BACK_CM = (14.0, 10.0, 6.0, 3.0, 2.0, 1.5)   # (e10, C4) the edge trap's reverses: + 2 and 1.5 cm. Near a CORNER,
                            # facing along neither side, the best inward reverse is short (the e09 hung-robot case with
                            # the filter in charge: freed 7.1 cm from a side, a 2 cm reverse gains 0.9 cm and reaches the
                            # 7.7 cm a tight edge turn needs; 3 cm or more gains nothing)
RECOVER_EXTRA_CM = 6.0      # (e10) CHOSEN: a recovery reverse may go this much past its usual length for room; DOE: no
PROBE_V = 3.0               # (e10) cm/s: a probe's speed (feel_table's crawl, the warm-up's side-feel speed): not chosen anew
PROBE_IN_CM = 8.0           # (e10) CHOSEN: a probe's planned end lies this far past the last proven ground; the bottom
                            # zone sees a drop 9-11 cm ahead of the wheels (feel_table), so it stops before reaching it
PROBE_MAX_L = 50.0          # (e10) CHOSEN: the longest probe drive (cm)
PROBE_REACH_CM = 60.0       # (e10) CHOSEN: frontiers looked for within this of the robot
PROBE_EVERY_S = 8.0         # (e10) CHOSEN: a robot probes again at most this often; DOE: yes, against area proven per
                            # minute and time lost to probing
FELT_HALF_W = 4.0           # (e10) the strip a robot's wheels prove (its track 8.9 cm: HALF_TRACK, less 0.45): not chosen
BOTTOM_REACH_CM = 9.0       # (e10) the bottom zone notices a drop 9-11 cm ahead of the wheels (feel_table): the low end
LINE_REACH_CM = 4.0         # (e10) the line sensors sit about 3.5-4 cm ahead of the middle (feel_table)
PICTURE_EVERY_S = 60.0      # (e10) Claude's default (Nick may change): one "unsure near an edge" picture per robot a minute
SHUFFLE_MARGIN_CM = 1.0     # (e10) CHOSEN: the corner shuffle keeps each body corner this + its uncertainty inside; DOE: yes,
                            # against hangs per hour in corners (the board's edge bench test)
INWARD_GAIN_CM = 0.5        # (e10) CHOSEN: such a reverse must end at least this much further in (was 1.0); DOE: no
EDGE_TURN_MIN = HALF + 1.0  # the edge trap's last resort: a turn on the spot with the middle this far in (corners swing
                            # 6.72 cm: they stay 1 cm inside the edge). Only after reversing found nothing


# (11-05d) continuous curves
ARC_FW = "2026-11-05c"  # follow step R, farc, coast, dodge
V_MIN_AVOID = 5.0       # cm/s: the slowest an avoiding curve robot is made to go (never 0). EVIDENCE-BASED: 2 / 3 / 5
                        # cm/s compared in the stress simulator, 4 seeds x 1 h each (docs/build-reports/e05-nov05-curves.md,
                        # "Minimum speed"): with a dead robot in the way 2 cm/s touched 3 times, 3 cm/s came to 0.7 cm,
                        # 5 cm/s to 1.6 cm with the fewest speed-zero moments; the other seeds alike. A finer DOE (4 / 5 /
                        # 6 / 7 cm/s, more seeds) would pin it down
K_BINS = (-1 / 12.0, -1 / 25.0, -1 / 50.0, 0.0, 1 / 50.0, 1 / 25.0, 1 / 12.0)   # curvature 1/cm (+ = left): radius
                        # 12, 25, 50 cm and straight. Chosen (12 cm: the tightest the wheels do at 9 cm/s); DOE: yes,
                        # with LOOP_R, against fallbacks per hour and coverage
ARC_LEN_BINS = ((10, 20), (20, 35), (35, 55))   # cm along the curve. Chosen (shorter than stop-turn's: the next piece
                        # is planned while this one runs, so a piece is a commitment of ~2-8 s)
ARC_SPEED_BINS = (5.0, 7.5, 10.0, 12.0)        # cm/s (the DOE loop's, top capped at what the wheels do)
WHEEL_TOP = 12.3        # cm/s: the outer wheel's top speed on a curve (70 rpm, 1.7 cm wheels: 12.5). Not chosen
HALF_TRACK = 4.45       # cm (setDrive's 89 mm track). Not chosen
LOOP_R = 10.0           # the loop-away circle's radius, cm: every piece ends where a circle this big (on one side)
                        # stays inside the board and clear of everyone's reservations. Chosen: the outer wheel at 2.3x
                        # the inner, 6.3 cm/s at the edge of the disc; DOE: yes, 8 / 10 / 14 cm against fallbacks
LOOP_EDGE = HALF + 2.5  # a curve's samples keep their middle this far in (the corners 2.5 cm inside). Chosen = TURN_EDGE_CC
DODGE_K = 1 / 6.0       # firmware arc_dodge_r 6 cm. Not chosen here
COAST_S = 0.8           # firmware arc_coast_ms. Not chosen here (e29: coast_s() follows the measured pass)
AVOID_K = (1 / 30.0, -1 / 30.0, 1 / 15.0, -1 / 15.0, 1 / 10.0, -1 / 10.0)   # the reflex's bends (farc), smallest first.
                        # Chosen; DOE with REFLEX_GAP
ARC_FIT_MIN = 15        # (11-05d) the curves' calibration, discovered from the run: at least this many fitted curve pieces
                        # (|k| >= 1/40, >= 35 deg) before arc_k_scale / arc_d_scale are saved on a parked robot. Chosen
ARC_FIT_CI = 0.03       # ... and the median's 95 % half-width under this. Chosen
EDGE_AWAY = True        # (11-05d) a curve from a stand near an edge may run along it if it never gets closer (switch)
REAIM = True            # (11-05d) an overdue curve piece is re-aimed with farc (switch)
# (e10, the 7 Nov run 2 incident: Right's 55 cm straight ran 25 deg off, the piece queued behind it was planned from
# the straight's PLANNED end, ran from where the robot really was, and its line-sensor stop 9 cm from the edge by the
# camera was called a surface mark; Right ended hung over the y = 0 edge) switches, decided automatically (on), the old
# way behind each (CLAUDE.md "keep features, switch them off"):
QUEUE_WATCH = SG.flag("MIRLT_QUEUE_WATCH")   # (a, c) every tick the running piece is checked
                        # against the fused position (and the camera's own fix) and its queued pieces against the edge
                        # rule from where the robot really is and the way it really goes; off plan: re-aimed or stopped
MARK_UNC = SG.flag("MIRLT_MARK_UNC")         # (b) the surface-mark verdict uses the camera's
                        # edge distance minus the fused pose's uncertainty (near an edge a line trip is an edge)
START_EDGE = SG.flag("MIRLT_START_EDGE")     # (d) a robot that starts over or at an edge: checked
START_EDGE_MODE = SG.value("MIRLT_START_EDGE_MODE")   # (d; Nick 7 Nov) "recover": it first tries to
                        # free itself the e08 tilt-recovery way (straight back when the camera and its own pose agree
                        # that backing is inward, then the other tries) and a person is asked only if that fails;
                        # "wait": it always waits for a person (the first e10 way, the switch)
OFFPLAN_CM = 4.0        # (a) off plan: the fused position (or the camera's fix) this far ACROSS the running piece's path
                        # (SURE_TOL_CM + PLAN_M0: own pose and camera agree within 3 cm, the plan's 1 cm margin).
                        # 25 deg off is caught after ~10 cm. Chosen; DOE with OFFPLAN_S
OFFPLAN_S = 0.3         # ... for this long (one camera fix's noise is not enough). Chosen
COURSE_S = 1.5          # the way it really goes: a straight line through the camera's fixes over this long
COURSE_MIN_CM = 3.0     # ... when they spread at least this far (else the filter's / its own heading)
COURSE_ERR_DEG = 10.0   # its own heading this far off the camera's course (for COURSE_ERR_S): the rest of the piece and
COURSE_ERR_S = 0.5      # the queued ones are checked from where it really is, the way it really goes. Chosen; DOE
COURSE_RESET_DEG = 15.0 # its own heading this far from the camera's course while off plan: re-set (fpose), stop, re-plan
HEADING_CLICKS = SG.flag("MIRLT_HEADING_CLICKS")   # (e13, Nick 13:01) after a click, a straight drive
                        # and a second click give the heading; 0 = the gyro's heading kept
NOPIC_RULE = SG.value("MIRLT_NOPIC_RULE") != "off"   # (e13) no pictures: each robot's risk-based limit
                        # (slowed, then held); "off": as e12 (the lost-robot rules alone after the bridge's message)
STRAY_RETURN = SG.flag("MIRLT_STRAY_RETURN")   # (e13) a robot outside the readable area comes back
                        # (only where the workspace is limited to it: school free roam). 0 = before e13 (lost there)
EDGE_PARK = SG.flag("MIRLT_EDGE_PARK")   # (e13, Nick 10 Nov "robots never give up"): OFF by default.
                        # A robot held at an edge now stays in the run: still and safe, it says loudly that it needs a
                        # hand (NEEDS A HAND: event, state, Mission Control) and keeps checking; moved in, it rejoins by
                        # itself; held, its own battery floor still parks it (so the run can end). MIRLT_EDGE_PARK=1:
                        # e12's park after EDGE_PARK_S, kept as the switch.
                        # (e12, Nick 10 Nov) a robot held at an edge (put down there
                        # and not moved in; tilted with no safe way out; unsure near an edge and held) for EDGE_PARK_S is
                        # PARKED for the rest of the run: it stays still where it is (kept out by the others), it counts
                        # as out (so the run is never held up waiting for it: home ends when the others park), and it is
                        # said loudly at once, in the state, at the end and on Mission Control. 0 = before e12 (held,
                        # retried and asked for the whole run)
# (e16, home 11 Nov 08:45-08:48, run 20261111-082651-freeroam) switches, decided automatically (on), the old way behind
# each (CLAUDE.md "keep features, switch them off"):
EDGE_BACKOUT = SG.flag("MIRLT_EDGE_BACKOUT")        # (7) an edge stop reverses along its own track
REJOIN_EVIDENCE = SG.flag("MIRLT_REJOIN_EVIDENCE")  # (8a) "moved in" only on evidence
PINNED_OBSTACLE = SG.flag("MIRLT_PINNED_OBSTACLE")  # (8b) held at an edge: a fixed obstacle + doubt
CONTACT_WATCH = SG.flag("MIRLT_CONTACT_WATCH")      # (8c) pushes and collisions noticed
ASK_UNATTENDED = SG.flag("MIRLT_ASK_UNATTENDED")    # (8d) 1 = keep asking when nobody answers
CAMERA_CORRECT = SG.flag("MIRLT_CAMERA_CORRECT")   # (e17, 1d) the layer's elimination = a correction
RESEED_TURN = SG.flag("MIRLT_RESEED_TURN")         # (e17, 1e) no re-seed lands mid-turn; projected
LATE_FIX = SG.flag("MIRLT_LATE_FIX")               # (e17, 2) slow or wait on late fixes
HEADING_CONFIRM = SG.flag("MIRLT_HEADING_CONFIRM")   # (e17, 2) camera-confirmed heading after a re-set
NEVER_STILL = SG.flag("MIRLT_NEVER_STILL")     # (e17, Nick 12 Nov standing rule) held / unsure /
                        # needs-a-hand / lost-at-the-limit robots keep creeping toward safety and being found; 0: e16's
                        # hold-and-wait
CREEP_MAX_CM = 8.0      # (e17) CHOSEN: a creep step's longest (a robot's own 9.5 cm body or so) ...
CREEP_MIN_CM = 2.0      # ... and shortest (over the camera's noise, so the camera sees it go)
CREEP_UNC0_CM = 5.0     # CHOSEN: step and speed scale as UNC0 / (UNC0 + its uncertainty): 5 cm doubt halves them.
                        # DOE: yes, with CREEP_MAX_CM (time to be found again vs falls per hour)
CREEP_V_MIN = 2.0       # cm/s: the firmware's slowest drive (driveLine's 2 cm/s floor). Not chosen
# (e18, Nick 12 Nov decisions 1-6) the Safety group's new switches (tools/fleet/safety_group.py: decided automatically,
# the old way behind each)
OUTBACK_ID = SG.flag("MIRLT_OUTBACK_ID")              # (1) the out-and-back identity drive (the layer asks it)
DOUBT_NEIGHBOUR = SG.flag("MIRLT_DOUBT_NEIGHBOUR")    # (3) a doubtful heading beside a known / unknown neighbour
LOST_PRIORITY = SG.flag("MIRLT_LOST_PRIORITY")        # (4) lost robots first; the others yield
BLIND_ALLOW = SG.flag("MIRLT_BLIND_ALLOW")            # (5) each robot's measured odometry trust; blind legs
SAVE_CAL_AT_END = SG.flag("MIRLT_SAVE_CAL_AT_END")    # (6) every calibration correction saved at any run end
HANG_GROW = SG.value("MIRLT_HANG_RECOVERY") != "e08"   # (e19, audit H6) a hung robot: the opposite of what tilted it
                        # first, forward tries when its nose points inward, growing rounds one derived pause apart, the
                        # fail memory per round ("e08": the fixed tries, then 20 s holds, failures remembered for ever)
MOTION_PROOF = SG.flag("MIRLT_MOTION_PROOF")   # (e19, audit H4) a correction beyond the robot's stated doubt needs
                        # motion proof; until confirmed by its own move: no reverse toward an edge, no gate widening
PROOF_K = 2.0           # (e19) the camera's measured sigma counted as a 95 % bound (2 sigmas), as the robot's doubt is
                        # a 95 % bound. Statistical, not tuned; DOE: no
FAR_NAMED_CORRECT = SG.flag("MIRLT_FAR_NAMED_CORRECT")   # (replay) named all along but beyond its fix gate: corrected
RESEED_HEADING_KEEP = SG.flag("MIRLT_RESEED_HEADING_KEEP")   # (replay) a standing re-seed keeps its own heading
CURVE_LIVE = SG.flag("MIRLT_CURVE_LIVE")    # (e19, Nick: "always use the best, most accurate numbers") the curve scales
                        # in use are this session's fleet-wide estimate, set live (not saved); a robot its own only
                        # when its fits differ from the rest (Mann-Whitney, p < CURVE_OWN_P)
CURVE_OWN_P = 0.01      # (e19) as odo_trust.DIFFER_P. Chosen; DOE: no (when, not whether)
WHEEL_OWNER = SG.value("MIRLT_WHEEL_OWNER")   # (e19, audit finding 7) "pool": ONE owner of wheel_scale / gyro_scale (the
                        # start's pool on the Pi, absolute values); a run's end adds its measurement to the pool instead of
                        # saving it on the robot. "e18": both savers, as before
CURVE_SCALE_SAVE = SG.flag("MIRLT_CURVE_SCALE_SAVE")    # (replay; Nick to decide) curve scales logged, not saved
FAR_AFTER_FPOSE_S = 3.0   # no named-far correction within 3 s of any fpose (the late fixes, up to ~1 s, plus the
                          # 1 s steadiness window, then one more second of margin). Chosen; DOE: no
FIX_GATE_CM = 6.0       # the firmware's fix gate (pose.h: 4 sigmas of ~1.5 cm): a fix further off its own pose is refused.
                        # Not chosen here
HEAD_SD_PER_90 = 1.6    # deg of heading doubt per 90 deg turned on the spot (the replay of 505 DOE turn checks: median
                        # 1.2-1.9 per 90 deg). Measured; HEAD_SD0 2 deg after its heading was set. CAM_HEAD_SD tags 2 deg
HEAD_SD0 = 2.0
CAM_HEAD_SD = {"tags": 2.0, "": 2.0}   # ("": no source named = tags, as on_fix reads it) sources whose heading is better than a few degrees; others (lights outlines: 180 deg
                              # ambiguous) never overwrite a standing robot's heading
BLIND_BUBBLE = SG.value("MIRLT_BLIND_BUBBLE")         # (5) "fixed": an unplanned loss grows the bubble by the 29 Oct
                        # numbers (its record's prediction logged and checked); "record": by its own record every time
OB_MIN_CM_ROBOT = 2.0   # (1) Nick 12 Nov: 2-4 cm (the layer sizes it from the camera's noise; never under this)
ID_PAUSE = SG.flag("MIRLT_ID_PAUSE")          # (e19) an unnamed robot pauses while it is being identified (bounded)
OB_INWARD = SG.flag("MIRLT_OUTBACK_INWARD")   # (e19, Nick) near / half over an edge: an inward-only out-and-back
OB_GAP_CM = 0.5         # (1) CHOSEN: an out-and-back keeps the bodies' circles this far apart even driving straight at
                        # another robot or candidate spot (Nick: contacts not allowed). DOE: no (a guard)
DOUBT_DEG_UNKNOWN = 180.0   # (3) a heading in doubt with no measure of how far off: any direction. Not chosen
CAUTIOUS_SHARE = 0.5    # (3) CHOSEN: beside a robot the camera does not confirm, a creep is this share of its step, at the
                        # slowest speed. DOE: yes, with CREEP_MAX_CM (time to be found vs contacts in the simulator)
CAMERA_TRUST_BOOK = SG.value("MIRLT_CAMERA_TRUST") != "e19"   # (e21) e20's trust map read for the veer's found chance
SHAPE = SG.value("MIRLT_ERROR_SHAPE") == "cone"       # (e21, 1) one error shape per robot ("circle": e20's bubble)
STAGES = SG.value("MIRLT_STAGES") == "four"           # (e21, 2) Nick's four stages ("e20": as before)
LOST_CREEP = SG.flag("MIRLT_LOST_CREEP")              # (e21, 2) 1: the never-still creep with no edge rule (e17)
SHAPE_PLAN = SG.value("MIRLT_SHAPE_PLAN") == "ellipse"   # (e21, 3) reservations carry the ellipse ("circle": its reach)
CONSISTENT_ESCAPE = SG.flag("MIRLT_CONSISTENT_ESCAPE")   # (e21, 4) the ratchet broken on the Pi
INWARD_TWO = SG.flag("MIRLT_INWARD_TWO_HEADINGS")     # (e21, 4) "inward by both" with each position's own heading
FW_FILTER = SG.value("MIRLT_FW_FILTER_PARAMS") == "derived"   # (e21, 6) the new firmware's filter settings derived
ESCAPE_ALPHA = 1e-3     # (e21, 4) the consistency escape fires when the chance that the camera's noise alone put this
                        # many sightings this far off its own pose is under 1 in 1000 (a statistical level, not tuned;
                        # DOE: no). Never fewer than ESCAPE_MIN_N sightings
ESCAPE_MIN_N = 3        # (e21, 4) the tracking layer's own steadiness count (STEADY: 3 fixes). Reused; DOE: no
UNCONF_REVERSE = SG.flag("MIRLT_UNCONF_REVERSE")   # (e19 H4, Nick 12 Nov 21:38 to decide) no reverse toward an edge
                        # on an unconfirmed pose; the error shape's edge rule carries the margin either way
SLIP_TAG = SG.flag("MIRLT_SLIP_TAG")                # (Nick 12 Nov 21:38) a move that did not move: a slip, not a camera fault
SLIP_SPOT_N = 3          # (e21) a 30 cm square (camera_trust.AREA_CM) with this many slips is a surface feature, logged and
                         # said: the layer's steadiness count reused. Not a tuning number; DOE: no (it only names a spot)
FW_HIST_MS = 3840          # (e21, 6) the new firmware's pose history: 96 x 40 ms (pose.h NH)
FW_E21 = "2026-11-12e21"   # (e21, 6) firmware with the derived filter (variance growth, age, history, refusal reasons,
                           # the escape on the robot)
# ------------------------------------------------------------------------------------------------- e22 (Nick 13 Nov 07:03)
SELF_RESCUE = SG.value("MIRLT_SELF_RESCUE") == "ladder"   # (e22, 1) robots never wait for a person: the recovery ladder
                        # (rescue_step); "ask": the questions, NEEDS A HAND and click requests that held a robot (e13-e21)
# (e25, home 4 Dec: Center hung tail-out at 11.3 deg for 4 min 11 s, 166 refused rounds) the e25 switches
TILT_LOW_END = SG.flag("MIRLT_TILT_LOW_END")     # a tilted robot first drives straight AWAY from its low end (its own pitch)
TILT_RAISE_MEASURED = SG.value("MIRLT_TILT_RAISE") == "measured"   # the tilt stop raised to the measured hang; cap9: e08's 9 deg
PITCH_NOSE_UP = float(SG.value("MIRLT_PITCH_SIGN"))   # a raised nose reads this sign of pitch (-1: inferred on 4 Dec; the bench check settles it)
ROLL_LEFT_LOW = float(SG.value("MIRLT_ROLL_SIGN"))    # its LEFT side low reads this sign of roll (+1: CHOSEN, not yet observed; the bench check)
TILT_PITCH_SHARE = 0.5   # CHOSEN: the low-end drive only when pitch carries at least this share of the tilt (a robot low
                         # mostly to one SIDE is not freed by a straight drive). DOE: yes (the tilt-recovery DOE, corner-out)
POSE_SET_GUARD = SG.flag("MIRLT_POSE_SET_GUARD")   # (e25, fix 1) every pose set goes through the identity guard
ID_LIGHT = SG.flag("MIRLT_ID_LIGHT")               # (e25, D1/D2) a robot proves who it is by its lights (firmware e25: idl)
JOINT_ID = SG.flag("MIRLT_JOINT_ID")               # (e25, fix 2) one picture's sightings assigned to the unresolved robots together
PAIR_PART = SG.flag("MIRLT_PAIR_PART")             # (e25, D2) touching / ambiguous robots: one backs straight away, the other stands
# (e25b, the audit of e25: F15, a carried robot set down 12 cm from the edge facing it hung for 248 s while its identity
# drive was re-sent every 6 s) the three e25b switches for a hung robot and the identity drive
TILT_FIRST = SG.flag("MIRLT_TILT_FIRST")           # a tilted robot takes its tilt recovery before any rescue / identity rung
ID_DRIVE_CONE = SG.flag("MIRLT_ID_DRIVE_CONE")     # the identity drive's room over its whole heading-doubt cone
ID_DRIVE_REFUSED = SG.flag("MIRLT_ID_DRIVE_REFUSED")   # a drive the firmware refused for tilt is a failed try, not re-sent
HEADING_UNKNOWN_SAFE = SG.flag("MIRLT_HEADING_UNKNOWN_SAFE")   # (e25b) a heading a hand may have turned moves nothing near an edge on it
BACKOUT_ON_BOARD = SG.flag("MIRLT_BACKOUT_ON_BOARD")   # (e25b) a reverse along its own track never ends nearer the edge
# (e25b, the overnight home run of 4 Dec, docs/results/home-2026-12-04-night/report.md, N1-N7)
DROP_GUARDED = SG.value("MIRLT_DROP_MARKS") == "guarded"   # (N1) drop marks: confirmed heading only, cleared by a camera track, shallow
LIFT_SEARCH = SG.flag("MIRLT_LIFT_SEARCH")          # (N2) a lift seen by its own sensors: proven again, searched for board-wide
HUNG_OWN_SENSORS = SG.flag("MIRLT_HUNG_OWN_SENSORS")   # (N4) a keep-out ahead of floor-reading line sensors blocks no recovery
TILT_ROBOT_AWAY = SG.flag("MIRLT_TILT_ROBOT_AWAY")   # (N6) tilted against another robot: away from that robot first
WHEELS_CHECK = SG.flag("MIRLT_WHEELS_CHECK")         # (N3) "its wheels did not move" checked against its raw wheel travel
LIFT_MAX_S = 3.0         # CHOSEN: a lift is all three line sensors off the floor, then all three on it again within this
                         # long, its wheels standing throughout (4 Dec 21:36: off the floor for about 1 s). DOE: no (a
                         # hand's put-down; a longer gap is a hang, which the tilt watch handles)
POSE_BODY_FIRST = SG.flag("MIRLT_POSE_SET_BODY_FIRST")   # (e25b, F3) bodies checked before any proof, lost robots' too
POSE_LOST_BELIEF = SG.flag("MIRLT_POSE_SET_LOST_BELIEF")   # (e25b) a lost robot's BELIEVED pose blocks pose sets too (off:
                         # in the touching pair its believed pose sat on the other robot's true spot and refused every
                         # correct set: pair_hand 4 of 8 instead of 5 of 8, 10 wrong sets instead of 1)
POSE_REFUSAL_HONOURED = SG.flag("MIRLT_POSE_REFUSAL_HONOURED")   # (e25b, F3) a refused pose set changes nothing here
STRONG_PROOFS = ("identity light", "moved with its wheels", "a person's click", "wiggle", "out-and-back")   # (e25b) a
                         # proof the robot itself made physically (its light, its own motion seen, a person): it may name
                         # a spot a LOST robot's belief sits on (that belief is then wrong); never a found robot's body
ID_LIGHT_MS = 1500       # CHOSEN (e25): the identity light stays on this long: about 10 pictures at the bridge's 7 a second,
                         # over the slowest blink code's 0.5 s period three times. DOE: yes (0.5 / 1 / 1.5 / 2.5 s against
                         # the share of asks that find the robot, on the home board, lamp on and window light)
PUSH_MAX_CM = ES.EVENT_CM.get("felt a robot", 8.1)   # MEASURED (e21/e22: 95 % of the real runs' "felt a robot" jumps): a
                         # parked robot moved further than another robot's bump moves one was moved by a hand
EDGE_NO_SPOT_TURN = SG.flag("MIRLT_EDGE_NO_SPOT_TURN")   # (e25, fix 4) no turn on the spot where a corner can reach the edge
DOUBT_BOUND = SG.value("MIRLT_DOUBT_BOUND") == "wheels"  # (e25, fix 5) doubt, shapes and ladder waits bounded (age: e24b)
WD_STRETCH = SG.flag("MIRLT_WD_STRETCH")                 # (e25, fix 6) a slow planner pass stretches the robots' watchdog
LINK_SEPARATE = SG.value("MIRLT_LINK_PROCESS") == "separate"
ID_AUTHORITY = SG.value("MIRLT_ID_AUTHORITY") == "one"            # (e26) one identity gate (tracker_service)
DRIFT_RECORD = SG.value("MIRLT_DRIFT_MODEL") == "record"          # (e26) drift from the robot's own odometry record
BLIND_PATH = SG.value("MIRLT_BLIND_PATH") == "path"               # (e26) the safe blind distance along the path
HEADING_LEG = SG.flag("MIRLT_HEADING_LEG_CHECK")                  # (e26) heading re-set from the camera's track
SMOOTH_CORRECT = SG.value("MIRLT_SMOOTH_CORRECT") == "blend"      # (e26) corrections spread, never a jump in the plan
CREEP_RESERVED = SG.flag("MIRLT_CREEP_RESERVED")                   # (e26) creeps checked against reservations
HORIZON = SG.value("MIRLT_PLANNER") == "horizon"                   # (e26) receding horizon: ~H_S committed ahead
SPEED_RULE = SG.value("MIRLT_SPEED_RULE") == "accuracy"            # (e26) speed = min(curve, accuracy, edge stop)
ROAM_FAST = SG.value("MIRLT_ROAM_SPEED") == "fastest"             # (e26) the fastest allowed, not the menu's bin
FLOW_FIXES = SG.flag("MIRLT_FLOW_FIXES")   # (coord) the e29 home run's fixes: no no-op late hold, off plan across only, net-inward creeps
PHANTOM_CHECK = SG.flag("MIRLT_PHANTOM_CHECK")   # (coord, Nick 10 Dec 14:22) camera objects are suspects the robots check
STALE_DOUBT = SG.value("MIRLT_STALE_DOUBT")   # (coord) a late fix's doubt: path (before) or odo (odometry drift)
CAM_CLOCK = SG.value("MIRLT_CAM_CLOCK")   # (e31) percam: each camera's own time offset; one: one clock (e30)
LATE_DRIFT = SG.value("MIRLT_LATE_DRIFT")   # (e31) measured: the late-fix rule on STALE_*; record: odo_trust (e26-e30)
NOISE_GATES = SG.value("MIRLT_NOISE_GATES") == "derived"   # (e31) off plan / unsure never under the measured noise
CAM_OFF_DEADBAND_S = 0.15   # (e31) CHOSEN: a camera's own offset is applied from this size (the e30 run: 0.55 s; the
                            # e29 run's cameras 0-0.1 s). DOE: no (below it the fit's own step, 0.05 s, and noise decide)
CAM_OFF_RANGE_S = 1.2       # (e31) the offsets tried, +-; geometry of the search, not a tuning number
CAM_OFF_WIN_S = 30.0        # (e31) chosen: the sightings one estimate is made from (own_hist keeps ~20 s). DOE: no
FRONT_FLOOR = SG.value("MIRLT_FRONT_FLOOR") == "learned"   # (e31) a front reading on its own floor band is no obstacle
STALL_NET = SG.value("MIRLT_STALL_NET") == "net"   # (e31) the wheel-stall check: own NET travel against the camera's
FLOOR_MAX_CM = 25.0         # (e31) front readings under this, with nothing ahead by the camera, teach the floor band
                            # (the floor readings seen: 8-20 cm, rollfix and the 10 Dec evening runs). Not chosen: a bound
FLOOR_MIN_N, FLOOR_MIN_CELLS = 30, 4   # (e31) chosen: a band from 30 readings in 4 or more 15 cm cells. DOE: no
SAFE_FRONT_CM = 7.0         # (e31) the firmware's safe_front_cm (params.h): follow_look_cm is never pushed under it
FOLLOW_LOOK_CM = 12.0       # (e31) the firmware's follow_look_cm default (params.h)
NOISE_N = 600               # (e31) own-vs-camera gaps kept (about 1 min of three robots' fixes); NOISE_MIN 200 before use
COORD = SG.value("MIRLT_COORD")   # (coord) how the robots are coordinated: menu (before), spread, train, lanes, pvd
TRAIN_PURSUIT = SG.flag("MIRLT_TRAIN_PURSUIT")   # (e30) a train robot pursues the loop, never creeps mid-search
SIDE_STALL = SG.flag("MIRLT_SIDE_STALL")   # (e30) a stall near a side tracks back at once; tail-low tries other moves
URGENT_SEARCH = TRAIN_PURSUIT   # (e30) a robot with nothing to drive searches on its own budget (part of TRAIN_PURSUIT)
SIDE_STALL_CM = 15.0     # (e30) CHOSEN (the coordinator's "~15 cm of a side"): a stall this near a side backs out at
                         # once. DOE: yes (against the stalls that end in a hang, per side and surface)
TILT_ESCAPE_MAX_CM = 16.0   # (e30) CHOSEN: the longest escape past the edge guard after failed low-end drives (the
                         # derived 6.4 cm + two half bodies). DOE: yes (the bench tilt test, tail over 1 / 2 / 4 cm)
STALL_WHEELS_CM = 3.0    # (e30) CHOSEN: wheels that drove this far while the camera saw under 1 cm = a stall (three
                         # times the camera's 1 cm noise). DOE: no (a definition)
STALL_FRONT_CM = 20.0    # (e30) CHOSEN: a repeated stall is an object in front only when its front sensor reads under
                         # this (10 Dec run 2 read 11-14 cm). DOE: no (the sensor's range against the camera's objects)
STALL_SPOT_CM = 10.0     # (e30) CHOSEN: a second stall this near an earlier one is the same thing in front (about a
STALL_MEMORY_S = 120.0   # body); remembered 2 min. DOE: no (a definition; the keep-out is cleared by a camera track)
TRAIN_LANES = SG.flag("MIRLT_TRAIN_LANES")   # (e30) the train's inner lanes (a way round) and its slow crawl before the menu
HELD_FIRST = SG.value("MIRLT_PLAN_ORDER") == "held-first"          # (e26) lost / held robots plan first
PASS_CLOCK = SG.value("MIRLT_PASS_CLOCK") == "now"                 # (e29) steps timed by the robot's own clock
PASS_FAST = SG.flag("MIRLT_PASS_FAST")                             # (e29) speed-only changes, same results
HORIZON_MEASURED = SG.value("MIRLT_HORIZON") == "measured"         # (e29) the horizon from the measured pass
CURVE_BUDGET = SG.flag("MIRLT_CURVE_BUDGET")                       # (e29) a curve search paused when the tick's time is up
CURVE_WHY = SG.flag("MIRLT_CURVE_WHY")                             # (e29) why a curve search found nothing, logged
CURVE_BUDGET_S = 0.3     # (e29) CHOSEN: the Pi's time a tick may spend on curve searches before they pause to the next
                         # tick (a third of the e29 gate's 1 s pass). DOE: yes (pass length against how long a search
                         # takes to finish: horizon stops vs late plans)
H_PASS_K = 2.0           # (e29) CHOSEN: the horizon covers this many 95th-percentile passes (the pass that books the next
                         # piece may itself be one of the slow ones). DOE: yes (H_PASS_K x pass tail against stops / replan)
H_LAT_S = 0.3            # (e29) CHOSEN: a piece's way to the robot and its start (WiFi 5-40 ms, the step's own start, the
                         # pass's commands sent part-way through it). DOE: no (a small margin)
H_MAX_S = 12.0           # (e29) CHOSEN: never more committed than this (the firmware queue holds 8 pieces). DOE: no
H_WIN = 400              # (e29) the last this many passes measure the 95th percentile (20-200 s). DOE: no
COAST_MAX_S = 3.0        # (e29) CHOSEN: the longest coast the Pi asks of the firmware (arc_coast_ms). DOE: yes, with
                         # H_PASS_K (coast distance against the reservation it runs into)
SIDE_HEADING = SG.flag("MIRLT_SIDE_HEADING")
CREEP_TRACK = SG.flag("MIRLT_CREEP_TRACK")
SIDE_HEADING_DEG = 30.0  # (e29) the coordinator's 30 deg: a trusted camera heading this far off its own resets it. CHOSEN;
                         # DOE: yes (a reset on camera noise costs a small turn of belief; a missed one walked Right off)
SIDE_HEADING_SIGMA = 10.0   # (e29) CHOSEN: the camera's motion heading counts as trusted at or under this sd (its
                         # straight-drive line's own measured noise). DOE: no (camera_trust measures it)
SIDE_HEADING_GAP_S = 3.0 # (e29) CHOSEN: at most one reset this often (a reset settles before it is judged again). DOE: no
TRACK_S = 10.0           # (e29) CHOSEN: the camera's track a creep may retrace (the last 10 s). DOE: no
TRACK_AGREE_CM = 2.0     # (e29) CHOSEN: the camera's stretch and its wheels' forward travel agree within this (or 30 %)
                         # before a reverse is taken to retrace it (a hand move or a slip breaks it). DOE: no
TRACK_TURN_DEG = 20.0    # (e29) CHOSEN: turned less than this (its gyro) since that sighting: a reverse retraces it. DOE: no
TICK_S_CORE = 0.05       # freeroam.TICK_S (the loop's aim), not chosen here
FOLLOW_LOOK_CM_E29 = 8.0 # freeroam.FOLLOW_LOOK_CM (the robots' own front look), for edge_guard_heading's reach
CURVE_RESUME_CM = 3.0    # (e29) CHOSEN: a paused search goes on from where the robot is now while it is within this of
CURVE_RESUME_DEG = 15.0  # where the search began (a coast, a fix's nudge); further: started again. DOE: no (the
                         # candidates already refused nearby are only skipped, never taken without a check)
CURVE_REMEASURE_N = 2    # (e29) CHOSEN (the coordinator's "re-measure after 1-2"): failed searches in a row before its
                         # pose is measured again from the camera. DOE: no (a fresh fix costs nothing)
H_S = 3.0                # (e26) committed time kept ahead of every curve robot: the planning audit's H (over the 1.5 s
                         # watchdog plus one slow pass). CHOSEN; DOE: yes (standing after a Pi stall against re-plan freedom)
H_QMAX = 4               # (e26) pieces queued on the robot at most (firmware follow.h NQ holds more); CHOSEN, DOE: no
V_ACC_CMS = 10.0         # (e26) the accuracy speed cap: the fastest speed whose cross-track and stop errors keep the
                         # tracker's bound. CHOSEN (school legs ran 9 cm/s; the menu's bins reach 12); DOE: YES, the
                         # "full speed" DOE (speed x surface x robot) sets it
SMOOTH_STEP_CM = 1.0     # (e26) the planner's pose moves at most this much a tick toward a correction: the tracking audit's
                         # G7 mark. CHOSEN; DOE: yes (tau: cross-track error against jerk and edge approach)
SMOOTH_GATE_CM = 6.0     # (e26) a correction larger than this is taken at once (a real jump, not noise): the camera's 99 %
                         # noise 3.9 cm + 2 cm. DERIVED   # (e26) the link process feeds the watchdog: no stretch
WD_PASS_K = 1.3          # CHOSEN (e25): the stretched watchdog is this many of the pass's slowest 1 in 20 (a pass that slow
                         # must not cut a move). DOE: no (a margin over a measured percentile)
WD_STRETCH_MAX_MS = 6000  # CHOSEN (e25): never longer (4 Dec: the pass's 95 % mark was 4.15 s). DOE: no: a Pi slower than
                          # this is not steering in real time, and the moves SHOULD be cut
PLAN_MEMO = SG.flag("MIRLT_PLAN_MEMO")                   # (e25, fix 6) a failed curve search is not repeated every tick
RESCUE_FAIR = SG.flag("MIRLT_RESCUE_FAIR")               # (e25, fix 5) lost robots take turns at the ladder's identity moves
RESCUE_NUDGE_CM = 2.0    # CHOSEN (e25): the ladder's straight nudge where it may not turn: the firmware's shortest drive
                         # (GAIN_L_CM's first). DOE: no (never-still's smallest move; the camera sees 3 sigmas of it)
E25_FW = "2026-12-04e25"   # firmware with the low-end tilt rule, the identity light (idl) and the calibration look's repeats
PARKED_KEEPOUT = SG.value("MIRLT_PARKED_KEEPOUT") == "camera"   # (e26d) a robot kept out at the start is a keep-out
ZEROS_END = SG.flag("MIRLT_ZEROS_END")     # (e26d) the run's end writes the open speed-zero stretches
FRONT_STOP_CM = 7.0      # (e26d) the firmware's front stop, safe_front_cm (firmware params.h), not chosen here
PARKED_FRONT_REACH = max(0.0, FRONT_STOP_CM + BODY / 2.0 - HALF)   # (e26d) DERIVED: a roaming robot's front stop
                         # reaches its face (BODY / 2) + safe_front_cm ahead of its middle, 5.0 cm past the half-diagonal
                         # circle the planner keeps clear (5 Dec: Right stood 4-5 cm from parked Center, its front sensor
                         # reading 5.5 cm): a parked robot's keep-out is grown by it, so no planned move brings a front
                         # sensor within its stop of the parked body
PARKED_SAME_CM = 3.0     # (e26d) two sightings of a parked robot this close agree: brickwatch.STILL_CM (the camera's ~1 cm
                         # noise on a centre plus settling), not chosen anew
# (e28, the home 4-hour run of 5 Dec; Nick 9 Dec 14:10) the e28 switches (tools/fleet/safety_group.py)
SLIP_WATCH = SG.value("MIRLT_SLIP_WATCH") == "camera"      # wheels turning while the camera sees it stand: a slip
EDGE_WORSE = SG.value("MIRLT_EDGE_WORSE") == "worse"      # near an edge: plan with the worse of belief and camera
EDGE_SETTLE = SG.flag("MIRLT_EDGE_SETTLE")                 # ... settled by a tiny test move
RESCUE_EDGE = SG.value("MIRLT_RESCUE_EDGE") == "inward"   # rescue moves never end nearer a side within the margin
HUNG_TRIES = SG.value("MIRLT_HUNG_TRIES") == "always"     # a hung robot keeps making small tries
MOTION_SIGN_OWN = SG.value("MIRLT_MOTION_SIGN") == "own"   # (e28 b) forward / back of a camera line by its own track
ID_SIG_TURNED = SG.value("MIRLT_ID_SIG_TURNED") == "length"   # (e28 b) a lost robot's motion signature by distance
TILT_HEADING = SG.flag("MIRLT_TILT_HEADING")   # (e28 b) a hang's low end against the nearest edge checks its heading
TILT_HEADING_DEG = 30.0     # CHOSEN: how far its own heading may be from the one its hang implies before it is doubted.
                            # A false doubt costs little (the tilt decides its tries until the camera confirms the
                            # heading); a missed one drove carry_edge seed 2 (45 deg off) along the edge. DOE: yes (bench
                            # hangs over each side and corner: the low end's angle against the edge's normal)
TILT_ESCAPE_EDGE = SG.flag("MIRLT_TILT_ESCAPE_EDGE")       # firmware e28: the escape past its own front edge guard
HEADING_HAZARD = SG.flag("MIRLT_HEADING_HAZARD")           # the heading check runs through hazard stops and creeps
E28_FW = "2026-12-09e28"   # firmware with the tilt escape past the front edge guard
STEADY_LEARN = SG.value("MIRLT_STEADY_LEARN") in ("learn", "log")   # (e28c: log = learn and log, never sent to a robot) (e28, A/B) the steady odometry error learned online
STEADY_SAVE_RUNNING = SG.value("MIRLT_STEADY_SAVE") == "running"   # (e28, A) the running estimate replaces ARC_FIT_CI
STEADY_PIECE_FOLLOW = SG.value("MIRLT_STEADY_PIECE") == "follow"   # (e28 b) a piece counted between its own start and stop
STEADY_WAYPOINT_CM = 10.0   # (e28, B) a camera waypoint every 10 cm of wheel travel along a learning chain (the turn
                            # between waypoints measures the gyro scale). CHOSEN; DOE: no (which fixes are used, not a
                            # robot behaviour)
BODY_HALF_LEN = BODY / 2.0  # (e28) the 9.5 cm body's half length: the most a tail can hang over while its axle is on the board
BUMPER_LIP_CM = 1.0      # (e28) CHOSEN: the bumper's lip past the body's square (not measured). DOE: yes, the bench tilt
                         # test (tail over 1 / 2 / 4 cm at the home step) sets tilt_escape_cm as a whole
RESCUE_LOSS_CM = 0.3     # (e28, 3) an out leg "along the side" may end this much nearer it (e25's own tolerance in
                         # rescue_nudge, reused; well under the camera's noise). DOE: no
SLIP_MIN_N = 3           # (e28) a slip needs this many sightings in a row at its last fix while its wheels turn: the
                         # tracking layer's steadiness count (STEADY), reused; DOE: no
OLD_FW_MODE = SG.value("MIRLT_OLD_FW")    # (e26 audit) e25b: a robot older than E25_FW puts e26's planning back to e25b's
E26_PLAN_SWITCHES = ("HORIZON", "SPEED_RULE", "HELD_FIRST", "BLIND_PATH", "DRIFT_RECORD", "CREEP_RESERVED")


def fw_before_e25(fw):
    """(e26 audit) True when a robot's firmware is older than 2026-12-04e25 OR not known (None, "?", not a dated
    version): an unknown firmware is treated as old (fail safe)."""
    fw = str(fw or "")
    if len(fw) < 10 or not (fw[:4].isdigit() and fw[4] == "-" and fw[5:7].isdigit() and fw[7] == "-" and
                            fw[8:10].isdigit()):
        return True
    return fw < E25_FW


def old_fw_fallback():
    """(e26 audit, MIRLT_OLD_FW=e25b) e26's planning parts back to e25b's way for this run (the whole fleet: the
    reservations are shared). Returns the switches changed. The module's switches are read at call time, so this works
    after import, before the controller's loop starts."""
    g = globals()
    changed = [k for k in E26_PLAN_SWITCHES if g.get(k)]
    for k in changed:
        g[k] = False
    return changed
ID_GUARD = SG.flag("MIRLT_ID_GUARD")      # (e22, 2) a correction only from a sighting that is the robot's (id_check)
FW_ESCAPE_ROBOT = SG.value("MIRLT_FW_ESCAPE") == "robot"   # (e22, 4) "pi": the robots' own escape off (fix_escape_n 0)
import tracking_layer as _TL   # noqa: E402  (e22: the whole watch's own window, move and tolerance, reused)
import camera_trust as _CT     # noqa: E402
ID_WIN_S = _TL.WHOLE_WIN_S      # (e22, 2) the motion signature's window: the whole-camera watch's (4 s). Reused; DOE: no
ID_MOVE_CM = _TL.WHOLE_MOVE_CM  # (e22, 2) "it moved": 3 camera sigmas (the whole watch's). Reused; DOE: no
ID_TOL_SHARE = 0.35             # (e22, 2) a chain agrees with its own motion within 35 % of the distance (the whole
                                # watch's tolerance, e19, CHOSEN there). DOE: yes, with WHOLE_WIN_S, on real two-robot logs
ID_MIN_N = 3                    # (e22, 2) sightings in a chain: the layer's steadiness count (ESCAPE_MIN_N). Reused
ID_TRACK_S = 1.0                # (e22, 2) another robot's sighting this close in time on the same spot (within what it
                                # can drive meanwhile): its track. The layer's own STEADY window is shorter; 1 s covers
                                # a picture gap. CHOSEN; DOE: yes, with ID_TOL_SHARE, on real close passes
ID_HIST_N = 80                  # (e22, 2) sightings kept per robot (>= 4 s at 15 a second). Not a tuning number
COV_CELL_CM = _CT.AREA_CM       # (e22, 1c) the learned coverage's square: the trust map's 30 cm. Reused; DOE: no
SHAPE_CHECKED_KINDS = ("veer step", "search turn", "rescue step", "rescue turn", "rescue out-and-back",
                       "rescue pair part")   # (e25) the pair's parting drive is checked against every sighting's room
                                # (e22, 1; harsh seed 2: robots at their blind limit never moved) moves planned against
                                # the error shape itself (a gain or never worse; a turn on the spot never moves the middle)
                                # are not eased to a stop by the blind limit's own check the moment they start (before
                                # e22 every e21 veer step and search turn was halted at once: "a dropped piece started")
BOX_ASK = SG.flag("MIRLT_BOX_ASK")   # (e22c, Nick 13 Nov ~10:00: boxed into a corner by two standing robots; off by
                                     # default: the 25 runs had contacts with it on, see the e22 report)
BOX_CORRIDOR_N = 3                   # (e22c) the way out asked for: 3 body widths long. Chosen; DOE: no (any length
                                     # that clears a body works; a longer one asks more robots to move)
RESCUE_TURN_DEG = WIGGLE_DEG / 2.0   # (e22b) a turn the ladder's clock counts as motion: half its smallest turn
STILL_BY_POSE = SG.value("MIRLT_RESCUE_STILL") != "idle"   # (e22b) the ladder's clock: own pose (default) or idle
RESCUE_WIGGLE_DEG = WIGGLE_DEG  # (e22, 1d) where its corners could swing over an edge: the find-me wiggle. Reused
ROOM_CLEAR_CM = 2.0     # (4) CHOSEN: a robot making room for a lost one clears its corridor by this much more. DOE: no
EXC_MIN_CM = 3.0        # (5) CHOSEN: an excursion shortened below this is refused (the camera's noise is ~1 cm). DOE: no
RATIO_MIN_CM = 10.0     # (6) CHOSEN: a straight drive this long or longer, the camera fresh at both ends, measures the
                        # drive ratio (camera / asked). DOE: no (the agreement rule decides whether it is saved)
CHECKPOINT_S = 60.0     # (6) CHOSEN: the corrections' evidence written out this often (a crash or power cut loses at most
                        # a minute). DOE: no
RESEED_TURN_DPS = 8.0   # (e17) a re-seed waits while its own heading turns faster than this: at the measured ~0.3 s
                        # landing lag that is under 3 deg planted (the camera heading's own sigma). Derived; DOE: no
RESEED_WAIT_MAX_S = 3.0  # (e17) ... at most this long (a robot circling for ever is re-seeded anyway, said). Chosen
LATE_SLOW_MIN = 0.2     # (e17, 2) CHOSEN: under 0.2 of its speed it waits for a fix instead (fspd 0). DOE: yes, with
                        # the drift record's percentile (stops per hour vs closest approach to an edge)
LATE_REC_MIN = 3        # (e17) corrections needed before a robot's own drift rate replaces the measured prior
                        # (BLIND_PER_CM 0.07 cm per cm, 29 Oct). Chosen
ODO_LEARN = SG.value("MIRLT_ODO_LEARN_TRUST")   # (e20) "trust": the odometry record learns only from trusted cameras
MOTION_HEADING = SG.flag("MIRLT_MOTION_HEADING")  # (e20) heading from motion on every camera
# (e31b, the 10-11 Dec battery-out run, docs/results/home-2026-12-10-e30-battery) health monitoring and parking
PARK_FIRST = SG.flag("MIRLT_PARK_FIRST")          # the battery floor checked before every other branch, each tick
SLEEP_CONFIRM = SG.flag("MIRLT_SLEEP_CONFIRM")    # sleep only after the robot's run has ended; retried until silent
SLEEP_RETRY_S = 3.0     # CHOSEN: a parked robot's stop / sleep is sent again this often until it sleeps (a few of its
                        # status reports; DOE: no, it only paces retries)
PARK_OFF_LOOP = SG.flag("MIRLT_PARK_OFF_LOOP")    # park in a corner pocket outside the loop
STALL_SORTED = SG.flag("MIRLT_STALL_SORTED")      # (e35) the stall check on sightings in the order they were taken,
                                                  # vetoed when the camera saw it move (14 Dec: 36 false stuck halts)
YIELD_NOW = SG.flag("MIRLT_YIELD_NOW")      # (e37) the never-still pause as long as the pose needs: none when the
                                            # camera's fresh fix agrees with its own pose (it yields by creeping at once)
YIELD_LOOP = SG.flag("MIRLT_YIELD_LOOP")    # (e37) circles in its own disc while its search is paused and its pieces run out
GIVE_WAY = SG.flag("MIRLT_GIVE_WAY")        # (e37) nothing fits: a short slow arc that gives way (no loop disc to reserve),
                                            # the one that keeps furthest from every other robot's reservation
GIVE_V = 4.0             # (e37) CHOSEN: a give-way arc's speed, the escape rung's 4 cm/s. DOE: yes, with GIVE_L (how far
                         # a robot moves out of the way per piece against the contacts and falls of a 4-hour run)
GIVE_L = (8.0, 5.0)      # (e37) CHOSEN: its lengths tried, cm (a creep step's longest, CREEP_MAX_CM, then shorter). DOE: as GIVE_V
GIVE_K = (0.0, 1 / 25.0, -1 / 25.0, 1 / 12.0, -1 / 12.0)   # (e37) its curvatures: the escape's, without the 8 cm radius
                         # (at 4 cm/s its inner wheel would run under the firmware's near-pivot line). Not chosen
LATE_CRAWL = SG.flag("MIRLT_LATE_CRAWL")    # (e37) late fixes: the firmware's slowest crawl where it fits, not a stop
SETTLE_AGREE = SG.flag("MIRLT_SETTLE_AGREE")      # (e35) a belief-vs-camera gap settled by agreeing fresh sightings
SETTLE_AGREE_N = 3      # CHOSEN: sightings that must agree (as the identity guard's ID_MIN_N-sized checks). DOE: yes
                        # (replays: out-and-backs saved against wrong corrections, N = 2 / 3 / 5)
PARK_ON_BOARD = SG.flag("MIRLT_PARK_ON_BOARD")    # (e35, the 14 Dec park drive: a pocket target 9.3 cm past the board)
                                                  # the pocket cut from the board itself, its drive kept to the edge rule
POCKET_CLEAR_CM = 4.0   # CHOSEN: a pocket robot's body corner is this far from both sides (the home board: a fall is a
                        # failure, not danger; DOE: no, any value that keeps the body on the board does)
WHEEL_FAIL = SG.flag("MIRLT_WHEEL_FAIL")          # a wheel that stopped turning while the other turns
WHEEL_WIN_S = 30.0      # CHOSEN: a wheel window is 30 s of rows with a step running (about 1000 rows at 35 Hz). DOE:
                        # no; the battery-out run's replay finds the dead wheel in its 2nd window either way
WHEEL_DEAD_RATIO = 0.28  # DERIVED (docs/results/home-2026-12-10-e30-battery, wheel windows of 30 s): the slower wheel's
                        # turning share over the faster's: healthy windows (Left, Right, Center before 22:27; 867) never
                        # under 0.56, the dead wheel's (388) never over 0.35 and median 0: the midpoint of 0.56 and 0
WHEEL_MOVING_MIN = 0.2  # DERIVED: the faster wheel turns at least this share of the window (the dead windows' median
                        # 0.47, 1st percentile 0.21): a robot that only stands is not judged
BLOCKED_KINDS = ("front stop", "contact", "tilt")   # (e31c) events that mean something held the robot from outside,
                    # so its wheels' window is not a fair test (NOT "stuck" or "step failed": a dead wheel causes those
                    # itself; the 10-11 Dec night's dead wheel came with 300 stuck calls and 750 failed steps)
WHEEL_BLOCKED_SKIP = SG.flag("MIRLT_WHEEL_BLOCKED_SKIP")   # (e31c) 0: every window judged (e31b)
WHEEL_STRIKES = 2       # CHOSEN: two windows in a row (no healthy window of 867 fell under the ratio; two keep it so
                        # with a margin). DOE: no
CAL_SAVE_GUARD = SG.flag("MIRLT_CAL_SAVE_GUARD")  # no end-of-run calibration for a failed wheel / mostly failed drives
CAL_FAIL_SHARE = 0.30   # DERIVED (the battery-out run's step.csv): failed / finished steps were 10-11 % for the healthy
                        # Left and Right and 49 % for Center on its dead wheel: the midpoint
CAL_MIN_STEPS = 50      # CHOSEN: under 50 finished steps the share says little. DOE: no
HOLD_MODE = SG.value("MIRLT_TRAIN_HOLD")          # (e31b) "0" (default: e30's circle and escape), "noescape", "hold"
TRAIN_HOLD = HOLD_MODE in ("noescape", "hold")    # a blocked train robot keeps to the loop (gates: worse; off)
HOLD_BAND_CM = 6.0      # the train's own "on the loop" distance (coord: a robot under 6 cm from its lane is on it)
# (e32, 11 Dec: two robots' wheels became intermittent after long stalls; docs/results/e32/real_stall_replay.json)
STALL_GUARD = SG.flag("MIRLT_STALL_GUARD")        # a wheel commanded but not turning: stop, back off, no same push again
FW_STALL_CUT = SG.flag("MIRLT_FW_STALL_CUT")      # firmware 2026-12-11e32's own stall cut on (0: `set stall_cut_ms 0`)
STALL_FW = "2026-12-11e32"                        # the firmware with the stall cut
STALL_GUARD_S = 1.0     # DERIVED (tools/analysis/stall_seconds.py --healthy-limits on the e30 run's three healthy robots,
                        # 1805 episodes): a healthy wheel's zero readings while driving last at most 0.94 s (99.9th
                        # percentile; 1.15 s the longest): a stall this long is not a healthy one. The replay at 1.0 s
                        # parked no healthy robot and caught Left's (08:31) and Center's (10-11 Dec) failed wheels
STALL_RPM = 1.0         # a wheel under this reads as not turning (the RAW rows' resolution is 0.67 rpm). Not chosen
STALL_OTHER_RPM = 3.0   # ... while the other turns at least this. CHOSEN (well over the resolution); DOE: no
STALL_SPINUP_S = 0.4    # a piece's first 0.4 s is not judged (firmware bump_spinup_ms / stall_spinup_ms). Not chosen here
STALL_FAIL_N = 3        # CHOSEN: the same wheel stalled this many times (Pi guard) within STALL_FAIL_WIN_S = a failed wheel
STALL_FAIL_N_FW = 5     # DERIVED (the replay): firmware cuts are sooner (0.7 s), so a healthy wheel reaches more of them;
                        # 5 = the smallest count that parked no healthy robot in the replay of three real runs
STALL_FAIL_WIN_S = 120.0  # CHOSEN: within 2 minutes. DOE: yes (false parks against stall time, from more real failures)
STALL_GRACE_S = 0.3     # the metric's definition (stall_seconds.py): each episode's first 0.3 s is not counted
CLEARANCE = SG.value("MIRLT_ROBOT_CLEARANCE")     # (e32) "wide": parked / out robots kept a front stop's reach further
HEADING_CHECK = SG.value("MIRLT_HEADING_GATE")   # (e32) "derived": the course check on 3 s, a noise-derived line
HEAD_COURSE_S = 3.0     # MEASURED (docs/results/home-2026-12-11-e31b, the heading-check noise chart): on a 3 s track the
                        # course check's noise crosses 15 deg in about 1 % of driving seconds (5.4 % on 1.5 s)
HEAD_FAST_DEG = 60.0    # CHOSEN: a 1.5 s course reading this far off is acted on at once (4 x the 15 deg line; the 1.5 s
                        # track's noise crossed 15 deg in 5.4 % of driving seconds, never near 60). DOE: no
HEAD_GATE_N = 600       # the course readings the line is measured on (as the noise gates' NOISE_N). Not chosen anew
SIDE_MIN_CM = 5.0       # CHOSEN: a side-camera heading reset needs at least this much straight FORWARD motion (and 8 of the
                        # camera's noise sigmas; 08:31: a wrong 161 deg reset from 1.1 cm). DOE: yes (resets that were
                        # right against wrong, per length, from the camera's motion headings)
SIDE_AGREE_DEG = 20.0   # CHOSEN: both cameras' motion headings within this (or 3 of their combined sigmas) when both saw
                        # it. DOE: no (two cameras disagreeing more than a reset's own 30 deg line cannot both be right)
CAM_BIAS = SG.value("MIRLT_CAM_BIAS") == "learn"   # (e32) the camera-to-camera position bias learned from standing robots
CAM_BIAS_N = 200        # CHOSEN: the last 200 standing pairs (a few minutes of standing between pieces). DOE: no
CAM_BIAS_MIN_N = 30     # CHOSEN: applied from 30 pairs (the median's error then ~0.2 cm at the cameras' ~1 cm noise). DOE: no
CAM_BIAS_CLEAR_CM = 1.0  # CHOSEN: one camera's sightings this much further from the robots' own poses (median) carries
                        # the whole bias; less: each camera takes half. DOE: no (a real run's own-pose gaps decide it)
CAM_BIAS_PAIR_S = 0.3   # two cameras' sightings this close in arrival time see the same standing robot. Not chosen: a
                        # standing robot does not move in any time; 0.3 s keeps them from one stretch of standing
CAM_SMOOTH = SG.flag("MIRLT_CAM_CLOCK_SMOOTH")     # (e32) the camera clock smoothed, rate-limited, one reference, off-pass
CAM_SMOOTH_S = 180.0    # CHOSEN: a camera's offset is the median of its fits over the last 3 minutes (the 08:31 run's real
                        # offset was steady for the whole 22 min; 3 min keeps a real change visible). DOE: no
CAM_SMOOTH_MIN_N = 10   # CHOSEN: ... once there are at least 10 (two minutes of fits at CLOCK_EVERY_S). DOE: no
CAM_RATE_S = 0.05       # CHOSEN: the applied offset moves at most this per update (0.6 s a minute: a real 0.65 s offset
                        # is reached in about a minute; one wild fit moves it 0.05 s at most). DOE: no
# (e33, the 4-hour run of 11 Dec 19:05: docs/results/home-2026-12-11-e32-right-4h)
HDC_UNSTICK = SG.flag("MIRLT_HDCHECK_UNSTICK")    # a heading check never left at "crawl" with no crawl running
HDC_MAX_CRAWLS = 3      # a doubt gets at most this many check crawls (the e17 rule "tries >= 3: planned as before",
                        # now also for crawls ended by a halt). Not chosen anew
ROAM_ALARM = SG.flag("MIRLT_ROAM_ALARM")          # "no roaming piece for N" said, pushed, and a stuck check dropped
ROAM_KINDS = ("route", "lane", "loop", "menu", "free", "unbunch", "escape", "join", "veer step")   # the planner's
                        # roaming pieces (moves.csv kinds); creeps, rescues, out-and-backs and checks are not roaming
ROAM_N_FLOOR_S = 130.0  # DERIVED (moves.csv of the 11 Dec runs, docs/results/e33/roam_gaps.json): the longest gap between
                        # two roaming pieces of a robot that roamed normally was 65 s (08:31, two robots; 16 s 12:40 and 22 s
                        # in the 19:05 run's first 67 min, one robot); x2 (CHOSEN margin, DOE: no: an alarm, not a stop)
ROAM_N_K = 3.0          # CHOSEN: with 200 or more gaps of its own, N is at least 3 x its own 99.9th percentile gap (a run
                        # whose normal gaps are longer, three robots and a crowded loop, does not alarm on them). DOE: no
STALL_CMD = SG.flag("MIRLT_STALL_CMD")            # (e33) the Pi judges a wheel only when it was commanded >= STALL_CMD_RPM
STALL_FAIL_N_FW_E33 = 3  # DERIVED (the 19:05 run, firmware e32's cut, which knows the command: 0 cuts in 4 h of a healthy
                        # robot; e32's 5 came from a replay blind to the command): with MIRLT_STALL_CMD, 3 firmware cuts of one
                        # wheel in STALL_FAIL_WIN_S are a failed wheel, as 3 Pi calls are
STALL_CMD_RPM = 5.0     # the firmware's own stall_min_rpm (params.h): under it a wheel is not judged. Not chosen here
OLD_CLOCK = SG.value("MIRLT_OLD_CLOCK")           # (e33) "hold": the start's camera clock held while MIRLT_CAM_CLOCK_SMOOTH
                        # runs (its live fit only logged); "guard": live, with the e33 refusals; "e32": as before
CAM_BIAS_TRACK = SG.flag("MIRLT_CAM_BIAS_TRACK")  # (e33) camera bias also from driving, across the track only
CAM_BIAS_GAP_S = 0.3    # the other camera's two sightings around the picture time at most this far apart (its ~4-10 Hz).
                        # CHOSEN; DOE: no
CAM_BIAS_DRIVE_N = 2000  # the last 2000 across-gaps (a few minutes of driving). CHOSEN; DOE: no
PARKED_REID = SG.value("MIRLT_PARKED_REID") == "touch"       # (e33) a hand-moved parked robot found by a roaming robot's touch
PARKED_TOUCH_S = 120.0  # two touches at one spot within this long. CHOSEN (the same 2-minute window as the stall guard's
                        # STALL_FAIL_WIN_S); DOE: no (false moves are cheap to undo: the next two touches move it again)
OFFPLAN_SCATTER = SG.flag("MIRLT_OFFPLAN_SCATTER")  # (e33) the off-plan line from the robot's own scatter at its speed
RAW_RATE = SG.value("MIRLT_RAW_RATE")      # (e34) "fleet": each robot's raw_hz from the fleet's size and the row cost
RAW_ROW_SHARE = 0.30    # (e34) all the robots' RAW rows together take at most this share of the planner's time: the share
                        # three robots took at home on the Pi (the bench's measured row rate, 117 rows/s, x its fitted
                        # 2.54 ms a row on the Pi = 0.30), the load the home runs were tuned on. CHOSEN as that reference;
                        # DOE: yes, on the laptop or Pi used (raw_hz 15 / 20 / 30 with six robots: the pass's 95th
                        # percentile against slip and stall calls found)
RAW_HZ_MIN = 10.0       # (e34) never under this: the stall guard's 1.0 s window and the slip watch need ~10 rows. CHOSEN;
                        # DOE: no (a floor for the checks that read the rows)
RAW_HZ_MAX = 50.0       # the firmware's own default (params.h raw_hz): never raised above it. Not chosen
RAW_HZ_DELIVERED = 0.74  # MEASURED: at raw_hz 50 the 10 Dec robots delivered 34.6-48 rows a second (e29_pass_bench
                        # RAW_HZ: 117.3 rows/s for 3 robots = 0.78 x 50 x 3; the slowest robot 0.69): 0.74 the mean
OFFPLAN_HANDOVER = SG.value("MIRLT_OFFPLAN_STEER") == "handover"   # (e34) tried, not kept: also queue the next piece
                        # from where it really ends while off plan (more dropped-piece races and contacts in the gates)
OFFPLAN_STEER = SG.flag("MIRLT_OFFPLAN_STEER")   # (e34) off plan: steer on (keep / re-aim, next piece from where it
                        # really is); halt only when the rest could break the edge rule from where it really is
STEER_ADOPT_S = 3.0     # (e34) a piece dropped by a steer that starts on the robot within this long is taken on. CHOSEN
                        # (several link round trips, 0.1-0.5 s each); DOE: no (a bookkeeping window)
STEER_SAMPLE_CM = 1.0   # (e34) the rest is checked every cm along it. Not chosen (a sampling step under the camera's 1 cm)
OFFPLAN_BAND = 2.0      # cm/s either side. CHOSEN (the 19:05 pieces run at 2.5, 6 and 9 cm/s: bands that keep them apart);
                        # DOE: no
OFFPLAN_N = 1500        # its last 1500 driving gaps (~5 min of fixes). CHOSEN; DOE: no
OFFPLAN_MIN_N = 200     # as the noise gates' own minimum (NOISE_N's 200). Not chosen anew
SLIP_TILT = SG.value("MIRLT_SLIP_TILT")           # (e33) "own": a slip's tilt sign against its own driving tilt noise
SLIP_SLOW_MMS = 20.0    # its RAW speed (v_cms, mm/s) under this (2 cm/s) in every row of the last 0.5 s: standing or slow. CHOSEN (the
                        # 19:05 raw.csv: the tilt's 99.9th percentile is 2.4 deg under 0.5 cm/s and 2.9 deg at 6-10 cm/s);
                        # DOE: no (a band edge; the threshold itself is measured)
SLIP_TILT_Q = 99.9      # its own driving tilt's 99.9th percentile (the last SLIP_TILT_N rows over 2 cm/s): the line
SLIP_TILT_N = 3000      # ~1.5 min of RAW rows at 35 Hz. CHOSEN; DOE: no
SLIP_TILT_MIN_N = 500   # until then, driving: twice the standing limit. CHOSEN; DOE: yes (false slips against real ones)
HEADING_SOURCES = SG.flag("MIRLT_HEADING_SOURCES")  # (e33) no heading from curved chords, reverse starts, contacts
HEAD_AFTER_CONTACT_S = 1.5   # CHOSEN (Nick's e33 brief, "~1.5 s"; 12:40: the wrong reset came 1.5 s after the contact call).
                        # DOE: yes (resets right against wrong, by time since a contact, from the camera's own tracks)
HEAD_REV_START_S = 0.5  # CHOSEN (the brief): a reverse's first 0.5 s (the wheels' backlash, the nose's swing). DOE: yes
HEAD_CHORD_TURN_DEG = 2.0 * 5.0   # DERIVED: a chord's direction is its arc's middle heading, off its ends by half the
                        # turn; a stretch is taken as straight while that half is under the crawl's own 5 deg resolution
                        # (HD_CONFIRM_DEG); past it the camera's chord is compared with its OWN chord over the same times
CLOCK_EDGE_S = 0.1      # a fit within this of the search's end (+-3 s) is at its edge: refused (0.1 s = 5 search steps)
CLOCK_JUMP_S = 0.5      # (e33) an applied change larger than this is said loudly. CHOSEN (the 4 runs' starts settled within
                        # 0.25 s of each other; the false one jumped 2.7 s). DOE: no (a warning)
LOST_FRAMES =SG.flag("MIRLT_LOST_FRAMES")        # frames from both cameras at lost / seen-again moments
LOST_FRAME_EVERY_S = 5.0  # CHOSEN: at most one lost-frame picture a robot this often (a few hundred a night at the
                        # battery-out run's 64 episodes; DOE: no, it only limits the card's use)
LABEL_BASE_CM, LABEL_PER_CM = 1.7, 0.11   # MEASURED (Nick's brief, the odometry record): a label from its own odometry
                        # is good to 1.7 cm + 0.11 cm per cm driven since its last fix
MH_FRESH_S = 30.0       # (e20) a motion heading counts for a heading in doubt only if measured after the doubt began and
                        # within this long (CHOSEN: under the gyro's measured drift a heading stays good to 1-2 deg for
                        # half a minute of driving; DOE: no, HEAD_SD_PER_90 already bounds it by the turns since)
HD_CONFIRM_DEG = 5.0    # (e17) CHOSEN: the heading the crawl checks is good to this (half COURSE_ERR_DEG). DOE: yes
HD_CONFIRM_MAX_CM = 12.0   # (e17) CHOSEN: the crawl's longest (it is derived from the camera's noise, up to this)
MOVED_IN_K = 4.0        # (8a) sigmas of the robot's own camera noise a move must exceed (one-sided, ~3e-5 by chance per
                        # check on Gaussian noise). Statistical, not a tuning; DOE: no
CONTACT_K = 4.0         # (8c) the same test for a standing robot pushed (its camera spot moves past its own noise)
IMPACT_K = 8.0          # (8c) an accelerometer jolt this many robust sigmas of its own standing noise. CHOSEN (the
IMPACT_FLOOR_G = 0.05   # floor: the 3' "felt it roll" jolt is 0.03 g); DOE: yes, on raw.csv of bumps and of stands
PROGRESS_MIN = 0.3      # (8c) a drive whose camera progress over PROGRESS_WIN_S is under this share of its wheels', on
PROGRESS_WIN_S = 1.0    # PROGRESS_N checks in a row (half a second apart) is pushing or blocked. CHOSEN: at 0.5 and one
PROGRESS_N = 2          # check the run-2 simulation stopped 2 free drives (camera 0.48-0.49 of the wheels while its
                        # fixes lag a starting piece); a robot pushing a held one reads ~0. DOE: yes (0.2 / 0.3 / 0.4 x
                        # 1-3 checks against false stops on the real logs and stops caught in the push simulation)
ASK_WAIT_S = 30.0       # (8d) a question unanswered this long: nobody is watching. CHOSEN (a person in the room answers
                        # in seconds); no DOE: a human's response time, not a physical quantity
NEED_HAND_SAY_S = 60.0  # (e13) the NEEDS A HAND line is said again this often while it lasts: display only, no DOE
EDGE_PARK_S = 60.0      # chosen: three of the recovery's 20 s retry cycles (RECOVER_RETRY_S) with no way out. DOE: yes, a
                        # small one (30 / 60 / 120 s against robots freed by a later retry vs minutes stood waiting), from
                        # the recovery.csv of real runs
FARC_MIN_S = 0.6        # a re-aim (farc) only with this much of the running piece left (else the queued piece may have
                        # started on the robot by the time the farc arrives: halted instead)
START_EDGE_CM = HALF + 1.0          # (d) the proof drive (its first move a turn on the spot) needs the middle this far in
START_CORNER_CM = 1.0               # (d) to start at all, every corner of the body this far inside the board by the camera
                                    # (its ~1 cm error): a robot over the edge waits; one just inside it starts, and e08's
                                    # edge-trap rule backs it out (Right 5 Nov, 6.6 cm in, facing out). Chosen; no DOE
START_CLEAR_CM = START_CORNER_CM + 2.0  # ... and its corners this far in once held (a person moved it in)
CURVE_SAMPLE_CM = 3.0   # reservation samples along a curve at most this far apart (PLAN_M0 covers half). Not chosen


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def arc_at(x, y, h, k, s):
    """Pose after s cm (scalar or array) along a curve of curvature k (1/cm, + = left) from (x, y) facing h deg."""
    s = np.asarray(s, float)
    hr = math.radians(h)
    if abs(k) < 1e-6:
        return x + s * math.cos(hr), y + s * math.sin(hr), h + 0.0 * s
    a = hr + k * s
    return x + (np.sin(a) - math.sin(hr)) / k, y - (np.cos(a) - math.cos(hr)) / k, h + np.degrees(k * s)


def loop_centre(x, y, h, side):
    """The centre of the loop-away circle of a robot at (x, y) facing h, looping left (side +1) or right (-1)."""
    hr = math.radians(h)
    return x - math.sin(hr) * side * LOOP_R, y + math.cos(hr) * side * LOOP_R


def v_cap(k):
    """The fastest a curve of curvature k can be driven (its outer wheel at WHEEL_TOP)."""
    return WHEEL_TOP / (1.0 + HALF_TRACK * abs(k))


def fit_arc_points(pts, k, L, min_k=1 / 40.0, min_sweep_deg=35.0, min_pts=12):
    """(11-10a, moved out of FreeRoam.arc_fit unchanged, so the calibration's curve phase uses the same maths) The
    camera's spots along one finished curve piece fitted with a circle (its last 80 %: the start bends from the last
    piece): (k ratio = fitted curvature / asked, length ratio = the camera's arc (angle swept x radius) / asked, fitted
    radius) or None when the piece is too straight, too short or the fit is not believable. min_k: free roam 1/40
    (radius 40 cm or tighter); the calibration passes its own (it drives radius 50 too)."""
    if abs(k) < min_k or abs(k * L) < math.radians(min_sweep_deg) or len(pts) < min_pts:
        return None
    P = np.array(pts[len(pts) // 5:], float)
    A = np.c_[2 * P[:, 0], 2 * P[:, 1], np.ones(len(P))]
    sol, *_ = np.linalg.lstsq(A, (P ** 2).sum(1), rcond=None)
    cx, cy = sol[0], sol[1]
    R = math.sqrt(max(1e-6, sol[2] + cx * cx + cy * cy))
    if not (2.0 < R < 200.0):
        return None
    Q = np.array(pts, float)
    ang = np.unwrap(np.arctan2(Q[:, 1] - cy, Q[:, 0] - cx))
    kr = (1.0 / R) / abs(k)
    dr = abs(ang[-1] - ang[0]) * R / L
    if not (0.6 < kr < 1.6 and 0.6 < dr < 1.6):
        return None
    return kr, dr, R


def arc_summary(fits):
    """(median k ratio, its 95 % half-width, median length ratio, its half-width, n) of [(k ratio, length ratio)], or
    None under 3 fits. (11-10a: FreeRoam.arc_result's maths, shared.)"""
    if len(fits) < 3:
        return None
    a = np.array(fits)
    n = len(a)
    hw = lambda v: 1.2533 * 1.96 * float(np.std(v)) / math.sqrt(n)     # noqa: E731 (median's standard error)
    return float(np.median(a[:, 0])), hw(a[:, 0]), float(np.median(a[:, 1])), hw(a[:, 1]), n


def arc_agree(res, cur=(1.0, 1.0), min_n=None, ci=None):
    """(11-10a: arc_save's agreement rule, shared) (ok, new arc_k_scale, new arc_d_scale): ok when there are min_n
    (ARC_FIT_MIN) fits, both medians' 95 % half-widths are under ci (ARC_FIT_CI) and the new values stay in 0.8-1.25."""
    kr, kh, dr, dh, n = res
    min_n = ARC_FIT_MIN if min_n is None else min_n
    ci = ARC_FIT_CI if ci is None else ci
    ks, ds = cur[0] / kr, cur[1] / dr
    ok = n >= min_n and kh <= ci and dh <= ci and 0.8 <= ks <= 1.25 and 0.8 <= ds <= 1.25
    return ok, ks, ds


def edge_dist(rect, x, y):
    """Distance from (x, y) to the board's nearest edge. (e10, C2) rect may be a proven_workspace.ProvenWorkspace: then
    the distance to the nearest ground that is not proven table (the switch: a plain rectangle, as before)."""
    f = getattr(rect, "edge_dist", None)
    if f is not None:
        return f(x, y)
    return min(x - rect[0], rect[2] - x, y - rect[1], rect[3] - y)

def steer_margin(rect, p0, segs, unc_cm, speed, side, tracking="lights", leads=None):
    """(e34, MIRLT_OFFPLAN_STEER) Does the rest of a robot's pieces, driven from where it REALLY is (segs: [(x, y, h,
    k, L, v)] chained from the fused position or the camera's spot p0), keep the planner's own edge rule (edge_ok_one's
    derived rule, the same numbers): at every sample the board's edge distance less the derived clearance
    (safety_rules.clearance_cm: half diagonal + its doubt now + the plan's execution margin growing PLAN_M_PER_CM per
    cm up to PLAN_M_MAX + the camera's edge bias), and the loop disc it coasts into at the end with its stopping
    distance on the rim; a robot already inside the clearance only if it never gets worse and ends better. Returns
    (ok, room cm: the worst sample's margin). Pure: the real-log replay uses the same function."""
    mar = [edge_dist(rect, p0[0], p0[1]) - SR.clearance_cm(unc_cm, None, tracking, False, leads)]
    s_tot = 0.0
    end = None
    for (x, y, h, k, L, v) in segs:
        if L <= 0.0:
            continue
        n = max(2, int(L / STEER_SAMPLE_CM) + 1)
        ss = (np.arange(n) + 0.5) * L / n
        xs, ys, _ = arc_at(x, y, h, k, ss)
        u = unc_cm + np.minimum(PLAN_M_MAX, PLAN_M_PER_CM * (s_tot + ss))
        base = SR.clearance_cm(0.0, None, tracking, False, leads)
        mar.extend((np.array([edge_dist(rect, float(a), float(b)) for a, b in zip(xs, ys)]) - base - u).tolist())
        s_tot += L
        ex, ey, eh = arc_at(x, y, h, k, L)
        end = (float(ex), float(ey), float(eh))
    if end is not None:
        c = loop_centre(end[0], end[1], end[2], side)
        need = SR.clearance_cm(unc_cm + min(PLAN_M_MAX, PLAN_M_PER_CM * s_tot), speed, tracking, True, leads)
        mar.append(edge_dist(rect, c[0], c[1]) - LOOP_R - need)
    m0 = mar[0]
    if m0 >= 0:
        ok = min(mar) >= 0
    else:
        ok = all(m >= min(0.0, m0) - 0.5 for m in mar) and (mar[-1] >= 0 or mar[-1] > m0 + 0.5)
    return bool(ok), float(min(mar))


def edge_dist_v(rect, xs, ys):
    """edge_dist for numpy arrays of points."""
    f = getattr(rect, "dist_v", None)
    if f is not None:
        return f(xs, ys)
    return np.minimum(np.minimum(xs - rect[0], rect[2] - xs), np.minimum(ys - rect[1], rect[3] - ys))


def turn_s(deg):
    return 0.0 if abs(deg) < 3.0 else TURN_S0 + abs(deg) / TURN_DPS


def drive_s(L, v):
    return L / v + v / ACCEL + 0.3


# ------------------------------------------------------------------------------------------------ reservations
INF = 1e12


class Traj:
    """A robot's reservation: samples (t_lo, t_hi, x, y, margin, slack) and the open-ended stand at its end."""

    def __init__(self, rows):
        a = np.array(rows, dtype=float).reshape(-1, 6)
        self.lo, self.hi, self.x, self.y, self.m, self.sl = a.T
        self.ea = None          # (e21, 3) the error shape's ellipse per sample (along, across semi-axes and their axis'
        self.eb = None          # cos / sin); None: the margins are discs only, as before
        self.ec = self.es = None
        self.gx = self.gy = None    # (e21) the seen error's segment per sample (None: none)

    def set_shape(self, rows):
        """(e21, 3) rows [(iso_extra, along, across, angle deg)] per sample: the disc part is added to the margin, the
        ellipse kept for the reach along any direction (clearance)."""
        if not rows or len(rows) != len(self.x):
            return self
        a = np.array(rows, dtype=float)
        self.m = self.m + a[:, 0]
        self.ea, self.eb = a[:, 1], a[:, 2]
        self.ec, self.es = np.cos(np.radians(a[:, 3])), np.sin(np.radians(a[:, 3]))
        if a.shape[1] > 5 and (a[:, 4].any() or a[:, 5].any()):
            self.gx, self.gy = a[:, 4], a[:, 5]
        return self

    @staticmethod
    def stand(t, x, y, m=PLAN_M0, slack=SLACK0_S):
        return Traj([(t, INF, x, y, m, slack)])

    @staticmethod
    def move(t0, p0, h0, turn, L, v, m0=PLAN_M0, bubble_grow=0.0, slack0=SLACK0_S):
        """Turn on the spot by `turn` deg at p0, then drive L cm at v cm/s. bubble_grow: extra margin per cm (lost)."""
        rows = []
        h1 = h0 + turn
        tt = turn_s(turn)
        if tt > 0:
            rows.append((t0, t0 + tt, p0[0], p0[1], m0, slack0 + SLACK_FRAC * tt))
        td = drive_s(L, v) if L > 0 else 0.0
        ux, uy = math.cos(math.radians(h1)), math.sin(math.radians(h1))
        n = max(1, int(math.ceil(td / SAMPLE_S))) if L > 0 else 0
        for k in range(n):
            a, b = t0 + tt + k * td / n, t0 + tt + (k + 1) * td / n
            s = min(L, L * (k + 0.5) / n)
            m = m0 + min(PLAN_M_MAX, PLAN_M_PER_CM * s) + bubble_grow * s
            rows.append((a, b, p0[0] + ux * s, p0[1] + uy * s, m, slack0 + SLACK_FRAC * (b - t0)))
        t1 = t0 + tt + td
        s = L
        m = m0 + min(PLAN_M_MAX, PLAN_M_PER_CM * s) + bubble_grow * s
        rows.append((t1, INF, p0[0] + ux * L, p0[1] + uy * L, m, slack0 + SLACK_FRAC * (t1 - t0)))
        tr = Traj(rows)
        tr.t_end, tr.end, tr.h_end = t1, (p0[0] + ux * L, p0[1] + uy * L), h1
        tr.v = v
        return tr


def _after_t(rows, t):
    """(e30) The index of the first row whose time (q[0]) is after t, in rows kept in time order (bisect_right on the
    first field; any Python 3)."""
    lo, hi = 0, len(rows)
    while lo < hi:
        m = (lo + hi) // 2
        if rows[m][0] <= t:
            lo = m + 1
        else:
            hi = m
    return lo


def curve_traj(t0, segs, side, m0=PLAN_M0, bubble_grow=0.0, slack0=SLACK0_S, tail=True):
    """(e28, item 6) curve_traj_rows' reservation, the samples built as whole arrays (the same numbers: test_e28 checks
    them against curve_traj_rows; the row-by-row loop was the planner's largest own cost in the profile with two robots
    roaming, tools/fleet/e28_planner_profile.py)."""
    blocks = []
    t, s_tot = t0, 0.0
    end = None
    for (x, y, h, k, L, v) in segs:
        v = max(0.5, v)
        td = L / v
        n = max(1, int(math.ceil(max(td / SAMPLE_S, L / CURVE_SAMPLE_CM))))
        jj = np.arange(n)
        ss = (jj + 0.5) * L / n
        xs, ys, _ = arc_at(x, y, h, k, ss)
        a = t + jj * td / n
        b = t + (jj + 1) * td / n
        st = s_tot + ss
        m = m0 + np.minimum(PLAN_M_MAX, PLAN_M_PER_CM * st) + bubble_grow * st
        blocks.append(np.column_stack([a, b, np.broadcast_to(xs, a.shape), np.broadcast_to(ys, a.shape), m,
                                       slack0 + SLACK_FRAC * (b - t0)]))
        t += td
        s_tot += L
        ex, ey, eh = arc_at(x, y, h, k, L)
        end = (float(ex), float(ey), float(eh))
    m = m0 + min(PLAN_M_MAX, PLAN_M_PER_CM * s_tot) + bubble_grow * s_tot
    if tail and end is not None:
        c = loop_centre(end[0], end[1], end[2], side)
        blocks.append(np.array([[t, INF, c[0], c[1], m + LOOP_R, slack0 + SLACK_FRAC * (t - t0)]]))
    elif end is not None:
        blocks.append(np.array([[t, INF, end[0], end[1], m, slack0 + SLACK_FRAC * (t - t0)]]))
    tr = Traj(np.vstack(blocks) if blocks else [])
    tr.t_end, tr.end, tr.h_end, tr.side = t, (end[0], end[1]), end[2], side
    tr.loop_c = loop_centre(end[0], end[1], end[2], side) if tail else None
    tr.v = segs[-1][5] if segs else None
    return tr


def curve_traj_rows(t0, segs, side, m0=PLAN_M0, bubble_grow=0.0, slack0=SLACK0_S, tail=True):
    """(11-05d) A curve robot's reservation: segs = [(x, y, h, k, L, v)] driven one after the other from t0 (each at
    its own speed: the firmware's ramps between them are under the slack), sampled every SAMPLE_S or CURVE_SAMPLE_CM;
    then (tail) the loop-away disc at the last piece's end, looping to `side`, reserved for ever (its margin covers the
    circle: LOOP_R)."""
    rows = []
    t, s_tot = t0, 0.0
    end = None
    for (x, y, h, k, L, v) in segs:
        v = max(0.5, v)
        td = L / v
        n = max(1, int(math.ceil(max(td / SAMPLE_S, L / CURVE_SAMPLE_CM))))
        ss = (np.arange(n) + 0.5) * L / n
        xs, ys, _ = arc_at(x, y, h, k, ss)
        for j in range(n):
            a, b = t + j * td / n, t + (j + 1) * td / n
            st = s_tot + ss[j]
            m = m0 + min(PLAN_M_MAX, PLAN_M_PER_CM * st) + bubble_grow * st
            rows.append((a, b, float(xs[j]), float(ys[j]), m, slack0 + SLACK_FRAC * (b - t0)))
        t += td
        s_tot += L
        ex, ey, eh = arc_at(x, y, h, k, L)
        end = (float(ex), float(ey), float(eh))
    m = m0 + min(PLAN_M_MAX, PLAN_M_PER_CM * s_tot) + bubble_grow * s_tot
    if tail and end is not None:
        c = loop_centre(end[0], end[1], end[2], side)
        rows.append((t, INF, c[0], c[1], m + LOOP_R, slack0 + SLACK_FRAC * (t - t0)))
    elif end is not None:
        rows.append((t, INF, end[0], end[1], m, slack0 + SLACK_FRAC * (t - t0)))
    tr = Traj(rows)
    tr.t_end, tr.end, tr.h_end, tr.side = t, (end[0], end[1]), end[2], side
    tr.loop_c = loop_centre(end[0], end[1], end[2], side) if tail else None
    tr.v = segs[-1][5] if segs else None
    return tr


def json_s(d):
    import json as _j
    return _j.dumps(d, separators=(",", ":"))


def shape_words(sh):
    f, bk, c = sh.axes()
    return "disc %.1f cm, %.1f cm ahead, %.1f back along its track, %.1f across" % (sh.iso(), f, bk, c)


def concat(*ts):
    rows = np.vstack([np.stack([t.lo, t.hi, t.x, t.y, t.m, t.sl], 1) for t in ts])
    out = Traj(rows)
    out.end = getattr(ts[-1], "end", (rows[-1, 2], rows[-1, 3]))
    if any(t.ea is not None for t in ts):          # (e21, 3) the shapes carried on (zeros where a part had none)
        z = [np.zeros(len(t.x)) for t in ts]
        out.ea = np.concatenate([t.ea if t.ea is not None else z[k] for k, t in enumerate(ts)])
        out.eb = np.concatenate([t.eb if t.eb is not None else z[k] for k, t in enumerate(ts)])
        out.ec = np.concatenate([t.ec if t.ec is not None else z[k] + 1.0 for k, t in enumerate(ts)])
        out.es = np.concatenate([t.es if t.es is not None else z[k] for k, t in enumerate(ts)])
        if any(t.gx is not None for t in ts):
            out.gx = np.concatenate([t.gx if t.gx is not None else z[k] for k, t in enumerate(ts)])
            out.gy = np.concatenate([t.gy if t.gy is not None else z[k] for k, t in enumerate(ts)])
    return out


def _shape_reach(A, B, dx, dy, dd):
    """(e21, 3) Each reservation's ellipse reach along the line between the samples (dx, dy from A's to B's; dd its
    length): the separating-axis test on that line (a gap left there is a real gap). 0 where neither has a shape."""
    out = 0.0
    if A.ea is None and B.ea is None:
        return out
    inv = 1.0 / np.maximum(dd, 1e-9)
    ux, uy = dx * inv, dy * inv
    if A.ea is not None:
        c, s = A.ec[:, None], A.es[:, None]
        out = out + np.sqrt((A.ea[:, None] * (ux * c + uy * s)) ** 2 + (A.eb[:, None] * (uy * c - ux * s)) ** 2)
    if B.ea is not None:
        c, s = B.ec[None, :], B.es[None, :]
        out = out + np.sqrt((B.ea[None, :] * (ux * c + uy * s)) ** 2 + (B.eb[None, :] * (uy * c - ux * s)) ** 2)
    if A.gx is not None:                     # the seen segments: A's reach toward B, B's toward A
        out = out + np.maximum(0.0, A.gx[:, None] * ux + A.gy[:, None] * uy)
    if B.gx is not None:
        out = out + np.maximum(0.0, -(B.gx[None, :] * ux + B.gy[None, :] * uy))
    return out


def clearance_profile(A, B, now=None):
    """Per sample of A: the smallest (distance - margins) to B over overlapping time windows (+inf: none)."""
    lo_a, hi_a = A.lo[:, None] - A.sl[:, None] - B.sl[None, :], A.hi[:, None]
    over = (lo_a <= B.hi[None, :]) & (B.lo[None, :] - A.sl[:, None] - B.sl[None, :] <= hi_a)
    if now is not None:
        over &= (A.hi[:, None] >= now) & (B.hi[None, :] >= now)
    dx, dy = B.x[None, :] - A.x[:, None], B.y[None, :] - A.y[:, None]
    dd = np.hypot(dx, dy)
    d = dd - A.m[:, None] - B.m[None, :] - _shape_reach(A, B, dx, dy, dd)
    d = np.where(over, d, np.inf)
    return d.min(axis=1)


CULL_CM = 60.0      # (e22, 6: the spatial cull) two reservations whose boxes are this far apart (less every margin and
                    # shape reach) are not compared sample by sample: every caller asks "under PLAN_CC / REFLEX_CC?"
                    # (17.4 / 16 cm), so a lower bound over 60 cm answers it. Not a tuning number; DOE: no
CULL = SG.value("MIRLT_PLAN_BUDGET") == "derived"
DEFER = ("defer",)      # (e22, 6) pick's "the tick's planning time ran out: again next tick"
PLAN_BUDGET = CULL      # (e22, 6) planning paced by its measured cost (plan_slot); "every_tick": every robot plans in
                        # the tick it is free (e21)
TICK_S = 0.05           # the Pi's control loop (freeroam.py's 20 a second). Not chosen
PLAN_SLOWDOWN = float(os.environ.get("MIRLT_PLAN_SLOWDOWN", "1") or 0)   # (e22) the timing bench's "as slow as the Pi";
                        # 0: never deferred (the hard simulator: its seeds must replay the same, and its machine's
                        # clock is not the Pi's)


def _reach_bound(T):
    """(e22) A reservation's box and the most any sample reaches past its middle (margin + ellipse + seen segment)."""
    r = float(T.m.max())
    if T.ea is not None:
        r += float(max(T.ea.max(), T.eb.max()))
    if T.gx is not None:
        r += float(np.hypot(T.gx, T.gy).max())
    return float(T.x.min()), float(T.x.max()), float(T.y.min()), float(T.y.max()), r


def clearance_lb(A, B):
    """(e22, 6) A lower bound of clearance(A, B) from the two boxes alone (cheap)."""
    ax0, ax1, ay0, ay1, ra = _reach_bound(A)
    bx0, bx1, by0, by1, rb = _reach_bound(B)
    dx = max(0.0, ax0 - bx1, bx0 - ax1)
    dy = max(0.0, ay0 - by1, by0 - ay1)
    return math.hypot(dx, dy) - ra - rb


def clearance(A, B, now=None):
    """The smallest (distance - margins) between two reservations over overlapping time windows (+ slack). +inf if
    they never overlap in time. (e22) Two far apart (clearance_lb over CULL_CM): that lower bound, which every caller's
    "under PLAN_CC?" reads the same."""
    if CULL:
        lb = clearance_lb(A, B)
        if lb >= CULL_CM:
            return lb
    lo_a, hi_a = A.lo[:, None] - A.sl[:, None] - B.sl[None, :], A.hi[:, None]
    over = (lo_a <= B.hi[None, :]) & (B.lo[None, :] - A.sl[:, None] - B.sl[None, :] <= hi_a)
    if now is not None:
        over &= (A.hi[:, None] >= now) & (B.hi[None, :] >= now)
    if not over.any():
        return float("inf")
    dx, dy = B.x[None, :] - A.x[:, None], B.y[None, :] - A.y[:, None]
    dd = np.hypot(dx, dy)
    d = dd - A.m[:, None] - B.m[None, :] - _shape_reach(A, B, dx, dy, dd)
    return float(d[over].min())


# ------------------------------------------------------------------------------------------------ the menu
class Menu:
    def __init__(self, rng):
        self.rng = rng
        self.cells = [(a, b, c) for a in range(len(TURN_BINS)) for b in range(len(LEN_BINS))
                      for c in range(len(SPEED_BINS))]
        self.n = {c: 0 for c in self.cells}
        self.n_robot = {}

    def order(self, name, free=False):
        cs = list(self.cells)
        self.rng.shuffle(cs)
        if free:
            return cs
        nr = self.n_robot.setdefault(name, {})
        return sorted(cs, key=lambda c: (self.n[c], nr.get(c, 0)))   # stable: the shuffle breaks ties

    def draw(self, cell):
        a, b, c = cell
        jit = 10.0 if TURN_BINS[a] == 0 else 15.0
        turn = TURN_BINS[a] + self.rng.uniform(-jit, jit)
        L = self.rng.uniform(*LEN_BINS[b])
        return turn, L, SPEED_BINS[c]

    def use(self, cell, name):
        self.n[cell] += 1
        nr = self.n_robot.setdefault(name, {})
        nr[cell] = nr.get(cell, 0) + 1

    @staticmethod
    def label(cell):
        a, b, c = cell
        return "t%+d_L%d-%d_v%g" % (TURN_BINS[a], LEN_BINS[b][0], LEN_BINS[b][1], SPEED_BINS[c])


class CurveMenu(Menu):
    """(11-05d) The curves' balanced menu: curvature x length x speed (7 x 3 x 4 = 84 cells), least-used first, seeded,
    the same free share. A curve's speed is capped by what its outer wheel can do (v_cap)."""

    def __init__(self, rng):
        self.rng = rng
        self.cells = [(a, b, c) for a in range(len(K_BINS)) for b in range(len(ARC_LEN_BINS))
                      for c in range(len(ARC_SPEED_BINS))]
        self.n = {c: 0 for c in self.cells}
        self.n_robot = {}

    def draw(self, cell):
        a, b, c = cell
        k = K_BINS[a] * self.rng.uniform(0.85, 1.15) if K_BINS[a] else self.rng.uniform(-1 / 300.0, 1 / 300.0)
        L = self.rng.uniform(*ARC_LEN_BINS[b])
        return k, L, min(ARC_SPEED_BINS[c], v_cap(k))

    @staticmethod
    def label(cell):
        a, b, c = cell
        k = K_BINS[a]
        return "%s_L%d-%d_v%g" % ("straight" if not k else "r%+d" % round(1 / k), ARC_LEN_BINS[b][0],
                                  ARC_LEN_BINS[b][1], ARC_SPEED_BINS[c])


# ------------------------------------------------------------------------------------------------ one robot
class Robot:
    def __init__(self, name, rank):
        self.name, self.rank = name, rank
        self.cam = None                 # (t, x, y, th or None)
        self.cam_hist = []              # [(t, x, y)] last ~4 s
        self.own = None                 # (t, x, y, th, state, cur)
        self.own_hist = []
        self.mode = "start"             # start, idle, move, parking, parked, out
        self.out_why = None
        self.move = None                # dict: kind, cell, steps, traj, t0, v, end, h, phase
        self.traj = None
        self.next_id = 1
        self.steps = {}                 # sid -> dict(text, status, t_sent)
        self.controls = []              # dict(text, t_last, kind)
        self.scale = 1.0
        self.adj = None                 # reflex adjustment in force (event dict)
        self.battery = None
        self.fw = None
        self.heard = None
        self.silent = False
        self.silent_t = None
        self.bat_logged = (None, -1e9)
        self.lost = None                # dict while lost: t0, drive, turn, bubble, last_own
        self.bubble = 0.0
        self.hold_n = 0                 # holding turns in a row
        self.hold_sign = 1
        self.busy_until = 0.0
        self.last_sent = 0.0
        self.last_status = -1e9
        self.wiggle_due = 0.0
        self.reacq = []
        self.n_moves = 0
        self.stopped_hard = None        # t of a hard stop (trophy break) in force
        self.lost_hold = False
        self.cam_arr = None             # when the newest fix arrived (this controller's clock)
        self.cam_raw = []               # [(t as stamped, x, y)] for the clock alignment
        self.cam_off = None             # camera minus own pose at the picture's time, the last accepted fix
        self.back_off = None            # dict after its own front stop: the next move backs away
        self.pc = None                  # (t, pos) cache
        self.disagree_t = -1e9
        self.jump_n = 0
        self.curve = False              # (11-05d) drives continuous curves (motion "curves" and firmware 2026-11-05c+)
        self.queue = []                 # curve pieces sent after the current one
        self.coast = None               # dict(t, k, v, dodge): the robot rolls on round its last curve (no piece)
        self.zero_why = None            # (why, t): the latest reason this robot's speed may reach zero
        self.zero = None                # dict while its speed is zero (motion rows): t, why
        self.zeros = []                 # closed speed-zero moments (t, dur, why)
        self.arc_pts = []               # (11-05d) camera spots during the current curve piece (the arc fit)
        self.arc_fits = []              # (k ratio, length ratio) per fitted piece
        self.arc_scales = None          # (arc_k_scale, arc_d_scale) the robot said it uses (boot / saved lines)
        self.fp = None                  # (e09) its filter (fused_pose.FusedPose), made by the controller
        self.gap_fwd_t = -1e9
        self.gyro_fix_t = -1e9

    @property
    def new_fw(self):
        return bool(self.fw) and self.fw >= FRESH_FW


# ------------------------------------------------------------------------------------------------ the controller
class Controller:
    def __init__(self, names, rect, out, log, seed=1, lost_mode="reckon", battery_floor=BATTERY_FLOOR,
                 park_sleep=True, fw_override=None, drill=0.0, motion="curves", v_min_avoid=None, edge_rule=None,
                 tracking="lights", attended=False, questions=None, silent_out=False, leads=None, pose_rule=None,
                 keepout_rule=None, tilt_recovery=True, heading_watch=True, pose_source=None, gyro_heading=None,
                 shuffle=True, workspace=None, picture_every_s=None, probe_ahead=False, queue_watch=None,
                 mark_unc=None, start_edge=None, start_mode=None):
        # (e08 Phase A) switches, each with the old behaviour on its other side (CLAUDE.md keep features, switch off):
        #   edge_rule "derived" | "fixed" (EDGE_CC 16 / LOOP_EDGE 9.2 as before); pose_rule "widen" | "wait2s";
        #   keepout_rule "fade" | "permanent"; silent_out False (held, rejoins) | True (out at 120 s as before);
        #   tilt_recovery True (the tries) | False (stands as before); heading_watch True | False
        self.edge_rule = edge_rule or SR.EDGE_RULE
        self.shuffle = bool(shuffle)        # (e10, C4) the corner trap's last rung (False: stands, as before)
        # (e10, C2) probing ahead: a robot may drive slowly into ground nobody has proven yet, its own bottom zone and
        # line sensors guarding it, and prove it (a setting, OFF by default: Nick's "behind a setting")
        self.probe_ahead = bool(probe_ahead)
        # (e10, the 7 Nov run 2 incident) the queue watch, the surface-mark verdict with the uncertainty, the start check
        self.queue_watch_on = QUEUE_WATCH if queue_watch is None else bool(queue_watch)
        self.mark_unc = MARK_UNC if mark_unc is None else bool(mark_unc)
        self.start_edge = START_EDGE if start_edge is None else bool(start_edge)
        self.start_mode = start_mode or START_EDGE_MODE
        # (e10) at most one "unsure near an edge, alone" picture per robot per this many seconds (Claude's default: 60)
        self.picture_every_s = PICTURE_EVERY_S if picture_every_s is None else float(picture_every_s)
        # (e09, Phase B) pose_source "ekf" (one filter per robot: fused_pose.FusedPose) | "blend" (as before);
        # gyro_heading: B3, the heading from the raw gyro rate with its bias taken at every standstill (OFF by default)
        self.pose_source = pose_source or FP.POSE_SOURCE
        self.gyro_heading = FP.GYRO_HEADING if gyro_heading is None else bool(gyro_heading)
        self.fix_fn = None               # host: fix_fn(name, t, x, y) forwards a fused position to the robot (gaps)
        self.never_still = NEVER_STILL   # (e17, Nick 12 Nov) held robots creep (MIRLT_NEVER_STILL=0: they wait)
        self.record_fn = None            # (e17) host: record_fn(name, t, d_cm, travel_cm): a measured correction
        self.pictures = []               # (B4) pictures the host should save: dict(t, robot, why)
        self.camera_proven = True        # (e09) set by the host from its tracking layer: the camera's picture has turned
                                         # the robots the way their own gyros did. Until then a camera spot never sets a
                                         # robot's own pose by itself (no re-seed) nor names "inward" for an unsure robot
        self.pose_rule = pose_rule or SR.POSE_RULE
        self.keepout_rule = keepout_rule or SR.KEEPOUT_RULE
        self.tracking = tracking
        self.attended = bool(attended)
        self.asks = questions            # safety_rules.Questions (attended runs) or None: said and logged only
        self.silent_out = bool(silent_out)
        self.lead_tab = dict(leads or {})   # {robot: {speed: cm}} its stop lead from its calibration (A5)
        self.tilt_recovery = bool(tilt_recovery)
        import time as _tm
        self.tick_t0, self.plans_tick = None, 0   # (e22b) no tick running yet (a step called on its own): never deferred
        self.plan_slowdown = PLAN_SLOWDOWN       # (e22b) per controller: the simulator sets 0 (its seeds repeat)
        if STEADY_LEARN and PASS_FAST:
            try:                                 # (e29) scipy's statistics loaded now, not mid-run (10 s on the Pi)
                import steady_learn as SLw
                SLw.warm()
            except Exception:  # noqa: BLE001
                pass
        self.heading_watch = bool(heading_watch)
        # (e10, C2) the proven workspace: a ProvenWorkspace (a tuple of its outer limit, with the grid) in place of the
        # board rectangle; None: the rectangle, as before (the switch)
        self.ws = workspace
        self.rect = workspace if workspace is not None else tuple(float(v) for v in rect)
        self.out_fn, self.log = out, log
        self.rng = random.Random(seed)
        self.seed = seed
        self.menu = Menu(random.Random(seed + 1))
        # (11-05d) the motion style: "curves" (robots on firmware 2026-11-05c+; older ones keep stop-turn) or
        # "stopturn" (everyone as before). Nick: free roam defaults to curves, both always available
        if motion not in ("curves", "stopturn"):
            raise ValueError("motion must be curves or stopturn")
        self.motion_style = motion
        self.cmenu = CurveMenu(random.Random(seed + 2))
        self.v_min = V_MIN_AVOID if v_min_avoid is None else float(v_min_avoid)
        self.R = {n: Robot(n, k) for k, n in enumerate(names)}
        self.lost_mode = lost_mode
        self.floor = battery_floor
        self.park_sleep = park_sleep
        self.fw_override = fw_override
        self.drill = float(drill)       # SIMULATOR ONLY (freeroam.py refuses it on robots): this share of moves is
                                        # planned ignoring the others' reservations, to make the reflex work
        self.t = 0.0
        self.t_start = None
        self.ev_id = 0
        self.last_motion = -1e9
        self.counts = dict(fallback={}, reflex={}, breaks=0, contacts=0, front_stops=0, keepouts=0, backoffs=0,
                           cam_refused=0, dodges=0, pieces=0, loops=0, zeros={})
        self.ended = False
        self.keepouts = []              # discovered: dict(x, y, r, t, robot, src); the planner keeps out for the run
        self.delays = []                # arrival - picture time (this clock), recent fixes
        self.cam_delay, self.cam_delay_hi = CAM_DELAY0, CAM_DELAY0
        self.clock = 0.0                # camera clock minus this clock, applied (0 inside the deadband)
        self.cam_off = {}               # (e31, MIRLT_CAM_CLOCK) {camera: s its pictures are later than stamped}, applied
        self.cam_off_ests = {}          # (e31) {camera: [estimates]}
        self.gap_rec = []               # (e31, MIRLT_NOISE_GATES) own-vs-camera gaps of driving robots (cm)
        self.clock_seen = None          # the alignment's own estimate (reported even inside the deadband)
        self.clock_ests = []
        self.clock_min = None           # the camera clock is at least this far ahead (a fix cannot arrive before it
                                        # was taken)
        self.last_clock = self.last_delay = self.last_camlog = -1e9
        # (e18, 5) each robot's odometry trust (odo_trust.Trust): fed by its own motion and the camera, saved by the host
        self.trust = OT.link({n: OT.Trust(n) for n in names})   # (e18b) one fleet record (MIRLT_TRUST_FLEET)
        self.blind_allow = BLIND_ALLOW
        self.params = {}                 # (e18, 6) host: {robot: {param: value}} read back with `get` (wheel_scale ...)
        self.excursions = []             # (e18, 5) every blind leg asked: allowed / shortened / refused, and its check
        self.camtrust = None             # (e20) the site's camera_trust.TrustBook (the runner / simulator sets it)
        self.mheading = CT.MotionHeading()   # (e20, 2) heading from motion, per robot and camera
        for n_, r_ in self.R.items():        # (e21, 1) ONE error shape per robot (error_shape), fed here, read by all
            r_.shape = ES.Shape(n_, self.trust[n_])
            r_.stage, r_.stage_t = "run", None
        # (e25) identity proofs: the runner / simulator sets light_fn(name, seconds) -> True when the camera side will
        # look for the spot whose lights went steady (it answers through on_light_id), spots_fn() -> the steady
        # sightings of the last pictures [(x, y, n)], seed_fn(name, t, x, y, why): the tracking layer told a proven name
        self.light_fn = None
        self.spots_fn = None
        self.seed_fn = None
        self.light_busy_until = -1e9
        self.pair_job = None
        self.stage_s = {}                    # (e21, 2) {stage: seconds}, all robots
        self.search_focus = {}               # (e21, 2) {robot: (x, y, reach cm)}: where the cameras and detector look
        import tracker_service as TSV
        self.TSV = TSV
        self.idauth = TSV.IdentityAuthority(list(self.R), log=self._idauth_log,
                                            seed=lambda n, t, x, y, why: self.seed_fn(n, t, x, y, why)
                                            if self.seed_fn is not None else None)   # (e26) one identity gate
        self.leg_fixes = {n: [] for n in self.R}        # (e26) accepted fixes (t, x, y) for the heading check

    # -- I/O ---------------------------------------------------------------------------------------------------
    def out(self, r, text):
        if POSE_SET_GUARD and text.startswith("fpose ") and not self.pose_set_ok(r, text):
            return False
        r.last_sent = self.t
        self.out_fn(r.name, text)
        return True

    def pose_set_ok(self, r, text):
        """(e25, fix 1, Nick 4 Dec D1: EVERY pose set goes through the identity guard) The last gate before an fpose
        leaves: a pose that moves the robot's own position by more than the camera's noise needs the spot to be this
        robot's: named by an identity proof in the last 3 s (the guard's own yes, its light, a joint assignment, its
        move seen, a person's click), or at least not on another robot's body. On 66813d8 fourteen places sent fpose
        directly; one of them ("moved while parked") put Left on Right's body at 06:45:23. A refused set is logged
        (identity.csv) and the robot's identity is proven first (id_prove)."""
        try:
            q = text.split()
            x, y = float(q[1]), float(q[2])
        except (IndexError, ValueError):
            return True
        if r.own is None:
            return True
        d = math.hypot(x - r.own[1], y - r.own[2])
        noise = 2.45 * max(0.3, self.trust[r.name].cam_sd or 1.0) * math.sqrt(2.0)
        if d <= noise + 1.0:
            return True
        pr = r.__dict__.get("id_proof")
        fresh_pr = pr is not None and self.t - pr[0] <= 3.0 and math.hypot(x - pr[1], y - pr[2]) <= noise + V_MAX * 3.0
        if ID_AUTHORITY and not self.idauth.ok(r.name):
            # (e26) the one identity gate: an unproven name sets no pose, unless a physical proof just named it there
            if fresh_pr and any(k in str(pr[3]) for k in STRONG_PROOFS):
                self.idauth.prove(r.name, self.t, "a physical proof: %s" % pr[3])
            else:
                r.pose_refused_t = self.t
                self.counts["id_auth_pose_refused"] = self.counts.get("id_auth_pose_refused", 0) + 1
                self.log("identity", dict(t=round(self.t, 2), robot=r.name, what="a pose set %.0f cm away" % d,
                                          why="refused: its name is not proven (%s)" % self.idauth.why.get(r.name)))
                return False
        if POSE_BODY_FIRST:
            return self.pose_bodies_ok(r, x, y, d, pr if fresh_pr else None)
        if fresh_pr:
            return True
        for o in self.R.values():
            if o is r or o.mode == "gone":
                continue
            for q2 in ((o.cam[1], o.cam[2]) if (o.cam is not None and o.lost is None and self.fresh(o)) else None,
                       (o.own[1], o.own[2]) if (o.own is not None and o.lost is None) else None):
                if q2 is not None and math.hypot(x - q2[0], y - q2[1]) < BODY:
                    self.counts["pose_set_refused"] = self.counts.get("pose_set_refused", 0) + 1
                    self.log("identity", dict(t=round(self.t, 2), robot=r.name, what="a pose set %.0f cm away" % d,
                                              why="refused: the spot (%.0f, %.0f) is on %s's body, and nothing has "
                                                  "proven it is %s" % (x, y, o.name, r.name)))
                    self.event(r, "pose set refused", "a pose set to %.0f, %.0f (%.0f cm away) is on %s's body: not "
                               "sent; its identity is proven first" % (x, y, d, o.name))
                    self.id_prove(r, "a pose set onto %s's body was refused" % o.name, (x, y))
                    return False
        return True

    def fix_gate_ok(self, name):
        """(e26) May a camera fix named `name` be forwarded to that robot? Not while its name is unproven."""
        return not ID_AUTHORITY or self.idauth.ok(name)

    def _idauth_log(self, n, t, what, why):
        self.counts["id_auth_" + what.split()[0]] = self.counts.get("id_auth_" + what.split()[0], 0) + 1
        self.log("identity", dict(t=round(self.t, 2), robot=n, what="identity authority: " + what, why=why))
        r = self.R.get(n)
        if r is not None and what != "name proven":
            self.event(r, "identity authority", "%s: %s" % (what, why))

    def on_kidnap(self, r):
        """(e26) Moved by a hand (a jump while its wheels stood): its name is evidence again (reset in the authority),
        its heading unknown (a hand turns what it carries), the lift search's board-wide look when that switch is on."""
        r.kidnap_t = self.t                               # (e28, B) no steady learning across a hand move
        self.counts["kidnaps"] = self.counts.get("kidnaps", 0) + 1
        r.head_unknown = self.t
        r.lifted_t = self.t
        if LIFT_SEARCH:
            self.lift_search(r)

    def pose_bodies_ok(self, r, x, y, d, pr):
        """(e25b, the audit of e25: F3; pair_hand seed 6 on e25 + firmware 2026-11-05d: 14 of 24 pose sets onto another
        robot's true body, the gate never fired) The body check comes FIRST, before any identity proof: a proof can be
        wrong (seed 6: a joint assignment swapped Left and Right; a pair-part proof put Right on Center). Every other
        robot's body counts: a found one's fresh sighting and own pose, and a LOST one's last sighting (while its own
        wheels have driven under a body's width since it). A lost robot's believed own pose counts only with
        MIRLT_POSE_SET_LOST_BELIEF=1 (the audit asked for it; in the touching pair, whose own poses are 1 cm apart, it
        sat on the other robot's true spot and refused every correct set). One exception: a proof r made physically (STRONG_PROOFS) may take a spot only a
        lost robot's belief sits on; that robot's belief is then wrong and it must prove who it is. Refused: logged, said,
        r.pose_refused_t set (callers change nothing), and r's identity proven first."""
        strong = pr is not None and any(k in str(pr[3]) for k in STRONG_PROOFS)
        wrong_beliefs = []
        for o in self.R.values():
            if o is r or o.mode == "gone":
                continue
            pts = []
            if o.lost is None:
                if o.cam is not None and self.fresh(o):
                    pts.append(((o.cam[1], o.cam[2]), "its fresh sighting", False))
                if o.own is not None:
                    pts.append(((o.own[1], o.own[2]), "its own pose", False))
            else:
                if o.cam is not None:
                    oa = self.own_at(o, o.cam[0])
                    drove = math.hypot(o.own[1] - oa[0], o.own[2] - oa[1]) if (oa is not None and o.own is not None) \
                        else 0.0
                    if drove < BODY:
                        pts.append(((o.cam[1], o.cam[2]), "its last sighting (lost)", True))
                if POSE_LOST_BELIEF and o.own is not None:
                    pts.append(((o.own[1], o.own[2]), "its believed pose (lost)", True))
            for q2, what, lost_ in pts:
                if math.hypot(x - q2[0], y - q2[1]) >= BODY:
                    continue
                if lost_ and strong:
                    if all(o is not w_[0] for w_ in wrong_beliefs):
                        wrong_beliefs.append((o, what))
                    continue
                r.pose_refused_t = self.t
                self.counts["pose_set_refused"] = self.counts.get("pose_set_refused", 0) + 1
                self.log("identity", dict(t=round(self.t, 2), robot=r.name, what="a pose set %.0f cm away" % d,
                                          why="refused: the spot (%.0f, %.0f) is on %s's body (%s)%s" % (
                                              x, y, o.name, what, (", whatever the proof (%s) says" % pr[3]) if pr
                                              else ", and nothing has proven it is %s" % r.name)))
                self.event(r, "pose set refused", "a pose set to %.0f, %.0f (%.0f cm away) is on %s's body (%s): not "
                           "sent; its identity is proven first" % (x, y, d, o.name, what))
                self.id_prove(r, "a pose set onto %s's body was refused" % o.name, (x, y))
                return False
        for o, what in wrong_beliefs:
            # the robot r proved itself here physically: the lost robot believed here is not here
            self.counts["lost_belief_contradicted"] = self.counts.get("lost_belief_contradicted", 0) + 1
            self.log("identity", dict(t=round(self.t, 2), robot=o.name, what="its belief is taken",
                                      why="%s proved itself at %.0f, %.0f (%s), on %s: %s is not there" % (
                                          r.name, x, y, pr[3], what, o.name)))
            if o.__dict__.get("id_unproven") is None:
                o.id_unproven = dict(t=self.t, why="%s proved itself where %s was believed" % (r.name, o.name),
                                     cand=None)
        return True

    def refused_now(self, r):
        """(e25b, F3) The pose set just tried for r was refused by the body check (this tick): its caller changes
        nothing it would have changed had the set gone (its own pose, its shape, its filter, lost)."""
        return POSE_REFUSAL_HONOURED and r.__dict__.get("pose_refused_t") == self.t

    def event(self, r, kind, text):
        self.log("events", dict(t=round(self.t, 2), robot=r.name if r else "-", kind=kind, text=text))
        if r is not None and kind in BLOCKED_KINDS:
            r.blocked_t = self.t    # (e31c) its wheel window can't be judged: something held the robot
        if SHAPE and r is not None and kind in ES.EVENT_ALIASES and kind != "pose re-seeded":
            # (e21, 1) what it reports widens its shape at once, by the measured jump (a re-seed: after its fpose)
            cm = r.shape.event(self.t, kind)
            if cm:
                self.counts["shape_events"] = self.counts.get("shape_events", 0) + 1
                if r.lost is not None:
                    self.grow_bubble(r)

    def send_step(self, r, fmt):
        sid = r.next_id
        r.next_id += 1
        text = fmt % sid
        k = self.__dict__.get("wd_scale", 1.0)
        if k < 0.999:
            # (e25, fix 6) the watchdog is stretched because the planner's pass is slow: every drive and curve goes
            # that much slower, so a robot covers no more ground between two passes than the 1.5 s watchdog allows
            q = text.split()
            if len(q) > 8 and q[2] in ("D", "R"):
                try:
                    q[8] = "%.2f" % max(2.0, float(q[8]) * k)
                    text = " ".join(q)
                except ValueError:
                    pass
        r.steps[sid] = dict(text=text, status="queued_local", t_sent=-1e9)
        return sid

    def pass_watch(self, dt):
        """(e25, fix 6; 4 Dec: the pass took 1.34 s (median) and 4.15 s (95 %), and the robots' 1.5 s watchdog cut 352 of
        3,673 moves, 76 of the 94 roaming ones) The planner's own pass time, measured tick to tick: while its slowest 1
        in 20 (x WD_PASS_K) is over the robots' watchdog, the watchdog is stretched to it (`set follow_wd_ms`, firmware
        2026-11-05b and newer) and every drive is sent slower by the same factor, so the ground a robot can cover with
        nobody steering stays what the 1.5 s watchdog allows. Back to 1.5 s when the pass is quick again. Derived from
        the measured pass; DOE: no."""
        h = self.__dict__.setdefault("pass_dts", [])
        h.append(dt)
        del h[:-200]
        if getattr(self, "link_separate", LINK_SEPARATE):
            return              # (e26) the link process keeps the watchdog fed; the committed path holds the robot
                                # (e26 audit: the runner's own state, so a link process that failed or died hands the
                                # watchdog stretch back with the in-loop heartbeats)
        if len(h) < 20 or self.t - self.__dict__.get("wd_t", -1e9) < 5.0:
            return
        p95 = sorted(h)[int(0.95 * (len(h) - 1))]
        cur = self.__dict__.get("wd_ms", WD_MS)
        want = WD_MS if p95 * WD_PASS_K * 1000.0 <= WD_MS else min(WD_STRETCH_MAX_MS, int(math.ceil(
            p95 * WD_PASS_K * 10.0)) * 100)
        if want > cur + 100 or want < cur - 500 or (want == WD_MS and cur != WD_MS) or (want != WD_MS and self.t - self.__dict__.get("wd_sent", -1e9) > 30.0):
            self.wd_ms, self.wd_t, self.wd_sent = want, self.t, self.t
            self.wd_scale = min(1.0, WD_MS / float(want))
            for r in self.R.values():
                if r.new_fw and r.mode not in ("out", "gone"):
                    self.out(r, "set follow_wd_ms %d" % want)
            if want != cur:
                self.counts["wd_stretches"] = self.counts.get("wd_stretches", 0) + 1
                self.event(None, "watchdog", "the planner's pass takes %.2f s (slowest 1 in 20): the robots' watchdog "
                           "is %s %.1f s and every drive is sent at %.0f %% of its speed" % (
                               p95, "stretched to" if want > WD_MS else "back at", want / 1000.0,
                               100.0 * self.wd_scale))

    def control(self, r, text, kind):
        r.controls = [c for c in r.controls if c["kind"] != kind]
        r.controls.append(dict(text=text, t_last=self.t, kind=kind))
        self.out(r, text)

    def pump(self, r):
        """Steps go one at a time: the next only after the one before was acked (ids must go up); none while a halt is
        not yet acknowledged (a resent halt arriving after the new step would stop it)."""
        for c in r.controls:
            if self.t - c["t_last"] > RESEND_S:
                c["t_last"] = self.t
                self.out(r, c["text"])
        if any(c["kind"] in ("halt", "hold") for c in r.controls):
            return              # (e34) nor while a `hold` (queued pieces dropped without a stop) is not yet acknowledged
        for sid in sorted(r.steps):
            st = r.steps[sid]
            if st["status"] == "queued_local":
                if any(o["status"] == "sent" for o in r.steps.values()):
                    return
                st["status"], st["t_sent"] = "sent", self.t
                self.out(r, st["text"])
                return
            if st["status"] == "sent" and self.t - st["t_sent"] > RESEND_S:
                st["t_sent"] = self.t
                self.out(r, st["text"])
                return

    # -- inputs ------------------------------------------------------------------------------------------------
    def on_heard(self, name, t):
        r = self.R.get(name)
        if r is None:
            return
        r.heard = t
        if r.silent:
            r.silent = False
            self.event(r, "heard again", "heard again after %.1f s" % (t - (r.silent_t or t)))

    def on_fw(self, name, fw):
        r = self.R.get(name)
        if r is not None:
            r.fw = self.fw_override or fw
            if FW_FILTER and str(r.fw or "") >= FW_E21 and not r.__dict__.get("fw_filter_sent"):
                self.fw_filter_params(r)

    def on_fw_state(self, name, sd, rej=None):
        """(e21, 6) Its FOLLOW row's filter state: its own position sd (pos_sd_cm: the firmware's real gate for the
        consistency escape) and, from firmware 2026-11-12e21, its refused fixes by reason and its escapes (old firmware:
        rej None). A change in the refusals is logged (fw_refusals) so a run reports why fixes were refused."""
        r = self.R.get(name)
        if r is None:
            return
        try:
            r.fw_sd = max(0.0, float(sd))
        except (TypeError, ValueError):
            pass
        if rej:
            if "far" in rej and "total" not in rej:
                rej = dict(rej, total=sum(int(rej.get(k, 0)) for k in ("old", "far", "hist", "future")))
            old = r.__dict__.get("fw_rej") or {}
            if any(int(rej.get(k, 0)) != int(old.get(k, 0)) for k in rej):
                self.log("fw_refusals", dict(t=round(self.t, 2), robot=name, sd_cm=round(r.fw_sd, 2),
                                             **{k: int(v) for k, v in rej.items()}))
            r.fw_rej = {k: int(v) for k, v in rej.items()}

    def fw_filter_params(self, r):
        """(e21, 6) A robot on firmware 2026-11-12e21 or newer: its filter's settings from the measured record, sent once
        (old firmware keeps its own defaults; the Pi's consistency escape works for both). pose_sd_per_cm: the shape's
        across growth per cm at 95 % / 2.45 (an sd); fix_max_age_ms: this run's measured fix delay at its 99th percentile
        (camera_timing) plus the robot's own lag, within the firmware's history; fix_escape_n: the escape's count for the
        camera's noise and the firmware's gate (consistent_escape's rule)."""
        r.fw_filter_sent = self.t
        _f, _b, b = r.shape.axes_at(40.0, 0.0)
        per = max(0.001, b / 40.0 / 2.45)
        hi = float(np.percentile(self.delays, 99)) if len(self.delays) >= 20 else None
        age = int(min(FW_HIST_MS - 100, max(1000, 1000.0 * ((hi if hi is not None else 1.39) + 0.2))))
        sg = self.trust[r.name].cam_sd or 1.0
        p1 = math.exp(-1.0 / (2.0 * sg * sg))           # one sigma past the gate (the first sighting that counts)
        n = max(ESCAPE_MIN_N, int(math.ceil(math.log(ESCAPE_ALPHA) / math.log(p1))))
        if not FW_ESCAPE_ROBOT:
            n = 0              # (e22, 4; Nick 13 Nov) the robot's own escape off: the Pi's (it checks who the camera saw)
        for k, v in (("pose_sd_per_cm", "%.4f" % per), ("fix_max_age_ms", "%d" % age), ("fix_escape_n", "%d" % n)):
            self.out(r, "set %s %s" % (k, v))
        self.event(r, "filter settings", "firmware %s: variance growth %.3f cm sd per cm (its shape's record), fix age "
                   "limit %d ms (measured delay%s), escape after %d agreeing far fixes (0: the Pi's escape only)" % (
                       r.fw, per, age, "" if hi is not None else ": the 11 Nov p95 1.39 s until measured here", n))

    def on_battery(self, name, pct, t):
        r = self.R.get(name)
        if r is None or pct is None:
            return
        r.battery = pct
        if pct != r.bat_logged[0] or t - r.bat_logged[1] > 60.0:
            r.bat_logged = (pct, t)
            self.log("battery", dict(t=round(t, 1), robot=name, pct=pct))

    def on_fix(self, name, t, x, y, th=None, arrival=None, sigma=None, src=None, how=None, cam=None, light=None):
        """A camera fix stamped t (the picture's time on the camera's clock), arrived at `arrival` (this controller's
        clock; None: it counts as arriving now with no delay, as the tests and older callers give it). (11-05c) The
        delay is measured online; the fix is compared with the robot's own pose AT THE PICTURE'S TIME, never now.
        (e20) cam: the camera that made it (None: not known, as before e20); light: its lighting key."""
        r = self.R.get(name)
        if r is None:
            return
        r.fix_cam = (CT.cam_of(src, cam), (src or "motion").split(":")[-1] or "motion", light)
        if CAM_BIAS and r.fix_cam[0]:
            x, y = self.cam_bias_fix(r, r.fix_cam[0], x, y, t)  # (e32) learned from standing robots, then applied
        if arrival is not None:
            lead = t - arrival
            # (11-05h, home run 5 Nov) not the all-time max: a few odd fixes stamped ahead of their arrival ratcheted
            # it to 0.44 then 1.32 s, the applied clock followed, and every fix read 1.3 s staler than it was (the
            # robots stood "near an edge" and lost). The 90th percentile of the last 300, once there are 50
            self.leads = (getattr(self, "leads", None) or []) + [lead]
            del self.leads[:-300]
            if len(self.leads) >= 50:
                self.clock_min = float(np.percentile(self.leads, 90))
            r.cam_raw.append((t, x, y))
            if len(r.cam_raw) > 200:
                del r.cam_raw[:50]
            t = t - self.clock
            if CAM_CLOCK == "percam":
                # (e31) this camera's own offset: its pictures were taken that much later than stamped (never after
                # the fix arrived)
                ck = r.fix_cam[0] or "?"
                rc = r.__dict__.setdefault("cam_raw_c", {}).setdefault(ck, [])
                rc.append((t + self.clock, x, y))
                if len(rc) > 300:
                    del rc[:100]
                off_ = self.cam_off.get(ck)
                if off_:
                    t = min(t + off_, arrival - 0.02)
            self.delays.append(arrival - t)
            if len(self.delays) > 400:
                del self.delays[:100]
        arr = t if arrival is None else arrival
        r.pc = None
        if ID_AUTHORITY:
            # (e26) the one identity gate: every fix feeds the evidence; an unproven name's fixes are not this robot's
            if self.idauth.fix(name, t, x, y) == "kidnap":
                self.on_kidnap(r)
            pr_ = r.__dict__.get("id_proof")
            if not self.idauth.ok(name) and pr_ is not None and self.t - pr_[0] <= 3.0 and \
                    any(k in str(pr_[3]) for k in STRONG_PROOFS) and math.hypot(x - pr_[1], y - pr_[2]) <= 6.0:
                self.idauth.prove(name, t, "a physical proof: %s" % pr_[3])
            if not self.idauth.ok(name):
                # the fix still counts (the controller's own identity proofs look at it), but nothing it says is set on
                # the robot (pose_set_ok) or forwarded to it (fix_gate_ok) until the name is proven
                self.counts["id_auth_unproven_fixes"] = self.counts.get("id_auth_unproven_fixes", 0) + 1
        if how is None and HEADING_LEG and (not ID_AUTHORITY or self.idauth.ok(name)):
            lf = self.leg_fixes.setdefault(name, [])
            lf.append((t, x, y))
            del lf[:-40]
        if ID_GUARD:
            self.id_hist_add(r, t, x, y)                      # (e22, 2) the evidence for who the camera saw
        ages = r.__dict__.setdefault("fix_ages", [])        # (e17, 2) this robot's measured fix age at arrival
        ages.append(max(0.0, arr - t))
        del ages[:-100]
        if r.__dict__.get("proof") is not None:
            self.proof_watch(r, t, x, y)                      # (e19, H4) its out-and-back proof, watched
        if SLIP_WATCH and self.slip_watch(r, t, x, y, th, arr):
            return None                                       # (e28, 1) a slip: anchored at the camera's spot
        if how and CAMERA_CORRECT and str(how).startswith(("elimination", "wiggle")):
            if MOTION_PROOF and str(how).startswith("elimination") and not self.within_doubt(r, t, x, y, sigma):
                # (e19, H4) the layer should have asked for motion proof first (its proof_limit_fn); refused here too
                self.counts["corrections_refused_far"] = self.counts.get("corrections_refused_far", 0) + 1
                self.event(r, "correction held", "an elimination would move its pose %.0f cm, beyond its own doubt "
                           "(%.1f cm): not applied without motion proof" % (self.own_dist(r, t, x, y),
                                                                            self.proof_limit(r, sigma)))
                return None
            return self.correct_from_camera(r, t, x, y, th, arr, how, src)
        oa = self.own_at(r, t)
        if CONSISTENT_ESCAPE and CAMERA_CORRECT and oa is not None and self.consistent_escape(r, t, x, y, oa, sigma,
                                                                                             src, how):
            return self.correct_from_camera(r, t, x, y, th, arr, "consistent", src)
        if FAR_NAMED_CORRECT and CAMERA_CORRECT and oa is not None and self.far_named(r, t, x, y, oa, src):
            if MOTION_PROOF and not self.within_doubt(r, t, x, y, sigma):
                # (e19, audit H4: "named far" made 3 of the 7 falls' wrong corrections, 24-91 cm) beyond its doubt: it
                # proves the sighting is its own with a short out-and-back the camera must see, before any correction
                return self.proof_start(r, t, x, y, sigma)
            return self.correct_from_camera(r, t, x, y, th, arr, "named far", src)
        if oa is not None and math.hypot(x - oa[0], y - oa[1]) <= REACQUIRE_CM:
            r.agree_t = t                                     # (e17, 6) own and camera agree here (drift record)
        if r.lost is None and oa is not None and r.cam_off is not None:
            off = (x - oa[0], y - oa[1])
            r.jump_n = r.jump_n + 1 if math.dist(off, r.cam_off) > REACQUIRE_MAX_CM else 0
            if r.jump_n >= 3:
                # the camera's spot jumped away from where its own wheels say it went (three fixes in a row): not
                # believed until it agrees
                r.jump_n = 0
                self.start_lost(r, "the camera's spot jumped %.0f cm from its own pose's track" %
                                math.dist(off, r.cam_off))
            elif r.jump_n:
                return                       # one odd fix: skipped
        if r.lost is not None:
            self.reacquire(r, t, x, y, th, arr)
            if r.lost is not None:
                return
        r.cam = (t, x, y, th)
        r.cam_arr = arr
        if self.ws is not None and getattr(self.ws, "limited", False) and self.ws.edge_dist(x, y) >= HALF:
            r.last_in = (x, y)                 # (e13) the last camera fix well inside the readable area
        if r.__dict__.get("hd_drive") is not None and (th is not None or (src or "").split(":")[-1] in ("tags", "")):
            # (e13) the camera reads it again (with a heading): no second click needed
            r.hd_drive = None
            r.place_asked = None
            fn = getattr(self, "place_cancel_fn", None)
            if fn is not None:
                try:
                    fn(r.name)
                except Exception:  # noqa: BLE001
                    pass
            self.event(r, "heading from the camera", "the camera reads it again: the second click is not needed")
        pl = r.__dict__.get("place")
        if pl is not None:
            # (e13) the first camera fix after a click: the click's residual (its own driving since, by its wheels, added)
            r.place = None
            dx = dy = 0.0
            if pl.get("own") is not None and r.own is not None:
                dx, dy = r.own[1] - pl["x"], r.own[2] - pl["y"]
            res = math.hypot(x - (pl["x"] + dx), y - (pl["y"] + dy))
            self.counts["place_residuals"] = self.counts.get("place_residuals", 0) + 1
            self.log("place", dict(t=round(self.t, 2), robot=r.name, how=pl["how"], click_x=round(pl["x"], 2),
                                   click_y=round(pl["y"], 2), cam_x=round(x, 2), cam_y=round(y, 2),
                                   residual_cm=round(res, 2), after_s=round(self.t - pl["t"], 1),
                                   driven_cm=round(math.hypot(dx, dy), 1)))
            pl["driven_cm"] = math.hypot(dx, dy)
            fn = getattr(self, "place_residual_fn", None)
            if fn is not None:
                try:
                    fn(r.name, pl, x, y, res)
                except Exception:  # noqa: BLE001
                    pass
        self.fp_fix(r, t, x, y, th, sigma, src)
        if self.blind_allow:
            self.trust_fix(r, t, x, y, oa)            # (e18, 5) the camera against its shadow dead reckoning
        if r.curve and r.move is not None and r.move.get("curve") and r.move["phase"] == "drive":
            r.arc_pts.append((x, y))
        if oa is not None:
            r.cam_off = (x - oa[0], y - oa[1])
            if self.pose_rule == "wait2s":
                self.pose_agree(r, (oa[0], oa[1]), (x, y), th)      # the rule before e08 (kept behind the switch)
            else:
                self.pose_fuse(r, (oa[0], oa[1]), (x, y), th, t_pic=t, src_=src)
        if STEADY_LEARN:
            self.steady_fix(r, t, x, y, sigma)                   # (e28, B) a clean camera chain teaches the steady error
        r.cam_hist.append((t, x, y))
        if len(r.cam_hist) > 80:
            del r.cam_hist[:20]
        if oa is not None and r.lost is None:
            self.heading_check(r, x, y)            # (e08, A5) its own heading against the camera's motion
        if MOTION_HEADING and not self.__dict__.get("mh_by_layer"):
            self.motion_heading(r, t, x, y)        # (e20, 2) heading from this camera's motion (the layer feeds every
                                                   # camera's sighting instead when it can: mh_by_layer)
        if SHAPE:
            self.shape_found(r, sigma)             # (e21, 1) an accepted fix: the shape starts again from what is seen

    def shape_base(self, r, sigma=None):
        """(e21) The shape's disc after a fix: the fix's own 95 % (2.45 sigma, 2-D) when its sigma is given, else its
        camera's measured noise, else its odometry record's base (the measured error at the start of a blind stretch,
        2.0 cm by the calibration-run prior)."""
        if sigma:
            return 2.45 * float(sigma)
        tru = self.trust[r.name]
        return 2.45 * tru.cam_sd if tru.cam_sd else tru.fit()[0]

    def shape_found(self, r, sigma=None, why="fix"):
        """(e21, 1) An accepted fix: the shape is anchored at its own pose with the error seen now: the camera's 95 %
        noise and its own pose's disagreement with the camera (a firmware that refused the fix keeps it wide)."""
        pf = r.__dict__.get("pfuse")
        gap = pf.disagree_cm if pf is not None else 0.0
        o = r.own
        if o is None:
            return
        was = r.stage if STAGES else None
        r.shape.anchor(self.t, o[1], o[2], o[3], self.shape_base(r, sigma) + gap, why)
        if was in ("veer", "pause"):
            r.found_t = self.t
        if r.__dict__.get("search") is not None:
            self.search_end(r, "found: the camera has it again")

    def on_follow(self, name, t, state, x, y, th, cur=0, last_done=None, last_failed=None):
        r = self.R.get(name)
        if r is None:
            return
        # a step's own end report can be lost (a WiFi drop: the watchdog stopped it and said so into the gap); the
        # FOLLOW record (10 a second) carries the last done and last failed step ids, so the end is noticed anyway
        if r.move is not None and (last_done is not None or last_failed is not None):
            ids = [i for i in (r.move.get("turn_id"), r.move.get("drive_id")) if i]
            st = {i: r.steps.get(i, {}).get("status") for i in ids}
            ev = None
            if last_failed and last_failed in st and st[last_failed] not in ("done", "failed", "dropped"):
                ev = (last_failed, "failed")
            elif last_done and ids and max(ids) <= last_done and st[max(ids)] not in ("done", "failed", "dropped") \
                    and state == "idle":
                ev = (max(ids), "done")
            if ev is None:
                r.lost_rep = None
            elif getattr(r, "lost_rep", None) is None or r.lost_rep[0] != ev:
                r.lost_rep = (ev, t)                  # the step's own report may still be on its way: 0.5 s
            elif t - r.lost_rep[1] >= 0.5:
                r.lost_rep = None
                self.event(r, "lost report", "step %d %s (its own report was lost: seen in FOLLOW)" % ev)
                self.on_step(name, ev[0], ev[1], "report lost; seen in FOLLOW" if ev[1] == "failed" else "")
        if r.move is not None and r.move.get("curve") and cur and any(q["drive_id"] == cur for q in r.queue):
            # (11-05d) the robot runs a queued piece (its own reports of the last one's end and this one's start lost)
            self.on_step(name, cur, "started")
        if STEADY_LEARN and STEADY_PIECE_FOLLOW:
            self.steady_follow(r, t, cur, (x, y, th))              # (e28 b) the robot's own start and stop of each step
        if t - getattr(r, "fpose_t", -1e9) < 0.15:
            return          # (11-05c) a record sent before our fpose reached it: the old frame
        prev = r.own
        if prev is not None:
            r.turn_since_head = r.__dict__.get("turn_since_head", 0.0) + abs(wrap180(th - prev[3]))
        r.own = (t, x, y, th, state, cur)
        if ID_AUTHORITY:
            if prev is not None and math.hypot(x - prev[1], y - prev[2]) > 5.0 and t - prev[0] < 0.5:
                self.idauth.own[name].clear()  # (e26) a pose set, not motion: its own track starts again
            self.idauth.own_pose(name, t, x, y)
        if prev is not None:                   # (e21, 1) its own motion carries its shape along its track
            d_ = math.hypot(x - prev[1], y - prev[2])
            if d_ > 15.0 and t - prev[0] < 0.5:
                r.shape.anchor(t, x, y, th, r.shape.iso(), "its pose was set")    # an fpose, not motion
            else:
                spot_ = d_ / max(1e-3, t - prev[0]) < OT.SPOT_V
                if DOUBT_BOUND and (state in ("turn", "idle") or (spot_ and d_ < 0.05)):
                    # (e25, fix 5; 4 Dec: Left's shape grew 0.24 cm a wiggle, 21 to 149 cm over 538 wiggles) a turn on
                    # the spot or a standing robot's pose jitter is not distance driven: the turn's degrees count
                    # (heading doubt), its millimetres do not
                    d_ = 0.0
                r.shape.drive(x, y, th, d_, abs(wrap180(th - prev[3])), spot_)
        else:
            r.shape.anchor(t, x, y, th, r.shape.base, "first pose")
        if DOUBT_BOUND:
            r.shape.cap_on = True                      # (e25, fix 5) its shape capped by what its wheels covered ...
            r.shape.max_reach = self.board_reach(r)    # ... and by the board's far corner
        if self.blind_allow:
            tru = self.trust.get(name)
            if r.__dict__.get("fpose_t") != r.__dict__.get("trust_fpose"):
                r.trust_fpose = r.__dict__.get("fpose_t")
                tru.reset()                            # (e18, 5) its pose was set from elsewhere: shadows restart
                tru._pp = None
            if t - r.__dict__.get("raw_prev_t", -1e9) > 1.0:
                tru.own_pose(t, x, y, th)              # no RAW: its own pose's steps along its heading
        if r.fp is not None and r.fp.started:
            if t - getattr(r, "fpose_t", -1e9) < 0.5:
                r.fp.reset_own_turn()              # its heading was just set (fpose): no turn across it
            else:
                r.fp.own_turn(t, th)               # (e09) the robot's own heading's turn, as a reading
        r.pc = None
        r.own_hist.append((t, x, y, th))
        if r.__dict__.get("sl_closed"):
            cl, r.sl_closed = r.sl_closed, []
            for q_ in cl:
                self.steady_piece_count(r, *q_)              # (e28 b) its own poses at both ends are in now
        import observe as OB
        if not (r.move is not None and r.move.get("track_back")):        # (e16) not its own reverse over it
            r.__dict__.setdefault("trail", OB.Trail()).add(x, y, th)  # (11-05h, 4'a) its breadcrumb trail
        if len(r.own_hist) > 200:          # ~20 s at 10 a second: covers a camera delay of several seconds
            del r.own_hist[:50]
        if r.lost is not None and prev is not None:
            d = math.hypot(x - prev[1], y - prev[2])
            r.lost["drive"] += d
            dth = abs(wrap180(th - prev[3]))
            r.lost["turn"] += dth
            r.lost["after_turn"] += d
            # (e18, 5) the turns split as the trust model counts them: on the spot or on a curve, and when (cm driven)
            spot = d / max(1e-3, t - prev[0]) < OT.SPOT_V
            r.lost["ts" if spot else "tc"] = r.lost.get("ts" if spot else "tc", 0.0) + dth
            r.lost["ms" if spot else "mc"] = r.lost.get("ms" if spot else "mc", 0.0) + dth * r.lost["drive"]
            self.grow_bubble(r)

    def on_step(self, name, sid, state, info="", t_ev=None):
        """A STEP report. t_ev (e29, MIRLT_PASS_CLOCK): the report's own time (the robot's ms on the Pi's clock): a
        step's start and end are timed by it, not by when the pass read them."""
        r = self.R.get(name)
        if r is None:
            return
        te = t_ev if (PASS_CLOCK and t_ev is not None) else self.t
        if state in ("done", "failed") and sid:
            sc = r.__dict__.setdefault("step_counts", [0, 0])        # (e31b) [done, failed] for the calibration guard
            sc[0 if state == "done" else 1] += 1
        if state in ("held", "halted"):
            r.controls = [c for c in r.controls if c["kind"] not in ("halt", "hold")]
            return
        st = r.steps.get(sid)
        sd_ = r.__dict__.get("steer_dropped")
        if OFFPLAN_STEER and st is not None and st["status"] == "dropped" and state == "started" and sd_ and \
                sid in sd_["q"] and self.t - sd_["t"] <= STEER_ADOPT_S and r.move is not None and r.move.get("curve"):
            # (e34, MIRLT_OFFPLAN_STEER) a piece dropped without a stop that had already started on the robot (the
            # `hold` and its start crossed): taken on as the running piece, not halted; the queue watch checks it from
            # where the robot really is on the next tick (re-aimed, or halted only for the edge rule)
            q = sd_["q"].pop(sid)
            st["status"] = "started"
            q["t_drive"] = te
            r.queue = [q]
            if r.move.get("drive_id") != sid:
                r.steps.get(r.move["drive_id"], {})["status"] = "done"
                self.curve_step_over(r, r.move["drive_id"], "done", "")
            self.counts["steer_adopted"] = self.counts.get("steer_adopted", 0) + 1
            self.event(r, "off plan", "piece %d had started before the drop reached it: taken on, no stop" % sid)
            return
        if st is not None and st["status"] == "dropped" and state == "started" and self.queue_watch_on and \
                st.get("t_sent", -1e9) > -1e8:
            # (e10, run 2 incident a) a queued piece this controller dropped started on the robot anyway (the drop and
            # the robot's own start crossed): it is not driven blind, it is halted and planned afresh
            self.counts["dropped_started"] = self.counts.get("dropped_started", 0) + 1
            self.halt(r, "a dropped piece %d started" % sid)
            if r.move is not None:
                self.end_move(r)
            return
        if st is None or st["status"] == "dropped":
            return                  # a step this controller already dropped (halted, replaced): its report is old news
        if state in ("queued", "dup") and st["status"] == "sent":
            st["status"] = "acked"
        elif state == "full":
            st["status"] = "queued_local"
        elif state == "bad":
            st["status"] = "failed"
            self.step_over(r, sid, "failed", "bad: " + info)
        elif state == "started":
            st["status"] = "started"
            for q in r.queue:
                if q["drive_id"] == sid and q.get("t_drive") is None:
                    q["t_drive"] = te
            # (11-05d) a queued piece started: the one before it is over even if its own report was lost
            while r.move is not None and r.move.get("curve") and any(q["drive_id"] == sid for q in r.queue) and \
                    r.move.get("drive_id") != sid:
                self.event(r, "lost report", "piece %d done (the next piece started; its own report was lost)" %
                           r.move["drive_id"])
                r.steps.get(r.move["drive_id"], {})["status"] = "done"
                self.curve_step_over(r, r.move["drive_id"], "done", "")
            if r.move and sid == r.move.get("drive_id"):
                r.move["phase"] = "drive"
                r.move["t_drive"] = te
        elif state in ("done", "failed", "dropped"):
            st["status"] = state
            if r.move is not None and PASS_CLOCK and t_ev is not None:
                r.move.setdefault("t_ends", {})[sid] = te  # (e29) when the robot ended this step
            self.step_over(r, sid, state, info)

    def on_fspd(self, name):
        r = self.R.get(name)
        if r is not None:
            r.controls = [c for c in r.controls if c["kind"] not in ("fspd", "fsteer", "farc")]   # (11-05d) farc too

    # -- where is it -------------------------------------------------------------------------------------------
    def fresh(self, r):
        """(11-05c) Lost = no fix arrived for LOST_AFTER_S, or the newest is older than LOST_AFTER_S beyond the
        measured delay (5 Nov: fixes arrived 0.45 s old, so every 0.15 s gap read as lost)."""
        if r.cam is None:
            return False
        arr = r.cam_arr if r.cam_arr is not None else r.cam[0]
        if STAND_TRUST and self.standing(r):
            return True                      # (e13, Nick 13:34) it has not moved since that fix: the fix still holds
        if SLIP_WATCH and r.lost is None and self.slipping(r):
            return True                      # (e28, 1) slipping in place: the camera's spot still holds
        la = self.lost_after(r)              # (e13) longer only when this robot's own fixes come slower than that
        return self.t - arr < la and self.t - r.cam[0] < la + self.cam_delay_hi

    def standing(self, r):
        """(e13; coordinator from Nick 13:34 "if it finds it and doesn't move it, can't it trust that it knows where it
        is?") True when the robot is not driving and its own wheels and gyro (FOLLOW, current) show it has not moved
        since its last camera fix: that fix still holds and its error sum does not grow while it stands; sparse reads
        (a dark room's slow camera) only confirm it. Switch: MIRLT_STAND_TRUST=0 (every fix ages as before)."""
        if r.cam is None or r.own is None or self.t - r.own[0] > 1.0 or r.mode == "move" or r.move is not None:
            return False
        oa = self.own_at(r, r.cam[0])
        if oa is None:
            return False
        return math.hypot(r.own[1] - oa[0], r.own[2] - oa[1]) < STAND_CM and abs(wrap180(r.own[3] - oa[2])) < STAND_DEG

    def lost_after(self, r):
        """(e13, school 13:1x lights off: the camera fell to ~7 pictures a second) how long with no fix means lost: at
        least LOST_AFTER_S, and never under LOST_GAPS times this robot's longest recent gap between fixes (its last 40),
        so a camera much slower in the dark (under about 2.5 pictures a second) does not call a robot lost between two
        of its pictures; at 7 a second LOST_AFTER_S already covers it."""
        base = LOST_AFTER_S
        if HORIZON_MEASURED:
            # (e29) fixes are read once a pass: a pass as slow as the 95th percentile is not a camera loss (10 Dec: every
            # robot read as lost between two slow passes, then crept)
            p95 = self.pass_p95()
            if p95 is not None:
                base = LOST_AFTER_S + max(0.0, p95 - 2 * TICK_S_CORE)   # a fast pass changes nothing
        h = r.cam_hist
        if len(h) < 10:
            return base
        hh = h[-41:]
        gaps = sorted(b[0] - a[0] for a, b in zip(hh, hh[1:]) if b[0] > a[0])
        if not gaps:
            return base
        return max(base, LOST_GAPS * gaps[-1])

    def own_at(self, r, t):
        """The robot's own pose (x, y, th) at time t, from its FOLLOW records (interpolated); None if t is older than
        the history kept."""
        h = r.own_hist
        if not h or t < h[0][0] - 0.05:
            return None
        if t >= h[-1][0]:
            return h[-1][1:4]
        k = len(h) - 1
        while k > 0 and h[k - 1][0] > t:
            k -= 1
        if k == 0:
            return h[0][1:4]
        a, b = h[k - 1], h[k]
        f = (t - a[0]) / max(1e-6, b[0] - a[0])
        return (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), wrap180(a[3] + f * wrap180(b[3] - a[3])))

    def projected(self, r, t, x, y, th=None):
        """A camera spot taken at t moved on to now by the robot's own motion since then (x, y, th or None);
        None when its own pose does not reach back that far or is not current."""
        if r.own is None or self.t - r.own[0] > 1.0:
            return None
        oa = self.own_at(r, t)
        if oa is None:
            return None
        return (x + r.own[1] - oa[0], y + r.own[2] - oa[1],
                None if th is None else wrap180(th + wrap180(r.own[3] - oa[2])))

    def pos(self, r):
        if r.pc is not None and r.pc[0] == self.t:
            return r.pc[1]
        p = self.pos_raw(r)
        if SMOOTH_CORRECT and p is not None:
            p = self.pos_smooth(r, p)
            r.pc = (self.t, p)
        return p

    def pos_smooth(self, r, p):
        """(e26, MIRLT_SMOOTH_CORRECT) The planner's position moves toward a correction at most SMOOTH_STEP_CM a tick
        (plus the robot's own motion), so a re-found robot's plan joins smoothly; what is still to go is added to its
        uncertainty (unc), so every edge and robot check stays honest. A correction over SMOOTH_GATE_CM is taken at once."""
        sm = r.__dict__.get("sm")
        own = (r.own[1], r.own[2]) if r.own is not None else None
        if sm is None or own is None or sm.get("own") is None or r.lost is not None:
            r.sm = dict(t=self.t, out=p, own=own, base=p, left=0.0)
            return p
        if sm["t"] == self.t:
            base = sm["base"]
        else:
            base = (sm["out"][0] + own[0] - sm["own"][0], sm["out"][1] + own[1] - sm["own"][1])
        off = math.dist(p, base)
        if off <= SMOOTH_STEP_CM or off > SMOOTH_GATE_CM:
            out = p
        else:
            f = SMOOTH_STEP_CM / off
            out = (base[0] + f * (p[0] - base[0]), base[1] + f * (p[1] - base[1]))
            self.counts["smooth_steps"] = self.counts.get("smooth_steps", 0) + 1
        r.sm = dict(t=self.t, out=out, own=own, base=base, left=math.dist(p, out))
        return out

    # -- (e28, A / B; Nick 9 Dec 14:18) the steady odometry error, learned online ---------------------------------------
    def steady_of(self, r):
        """The robot's learner (steady_learn.Learner), made on first use; the host hands in the stored ones at the start
        (self.steady)."""
        import steady_learn as SLm
        st = self.__dict__.setdefault("steady", {})
        if r.name not in st:
            st[r.name] = SLm.Learner(r.name, self.__dict__.get("steady_surface", ""))
        return st[r.name]

    def steady_raw(self, r, t, v_cms, w_dps, gz_dps):
        """Its RAW rows' pure odometry: counted distance (the wheel speed x the time) and the raw gyro's yaw, kept for the
        chains (the last two minutes)."""
        pt = r.__dict__.get("sl_prev_t")
        r.sl_prev_t = t
        if pt is None or not (0.0 < t - pt < 0.5) or v_cms is None or gz_dps is None:
            return
        try:
            buf = r.__dict__.setdefault("sl_buf", [])
            buf.append((float(t), float(v_cms) * (t - pt), float(gz_dps) * (t - pt), float(w_dps or 0.0) * (t - pt)))
            if len(buf) > 4000:
                del buf[:1000]
        except (TypeError, ValueError):
            pass

    def steady_gate(self, r):
        """(e28, B) Why a camera chain may NOT teach the steady error now (None: it may): a slip, a hang or tilt, a hand
        move or lift, a lost robot or one whose identity is in doubt, a pose its camera disagrees with near an edge."""
        if self.slipping(r) or self.slip_sign(r) is not None:
            return "slip or tilt"
        if getattr(r, "tilted", False) or r.__dict__.get("recover") is not None:
            return "hung"
        if self.t - r.__dict__.get("lifted_t", -1e9) < 5.0 or self.t - r.__dict__.get("kidnap_t", -1e9) < 5.0:
            return "lifted or moved by a hand"
        if r.lost is not None or r.__dict__.get("id_unproven") is not None or r.__dict__.get("proof") is not None:
            return "identity in doubt"
        amb = r.__dict__.get("amb")
        if amb is not None and self.t - amb[0] < 5.0:
            return "identity in doubt"
        if r.mode in ("start", "out", "gone") or r.silent:
            return "not running"
        return None

    def steady_fix(self, r, t, x, y, sigma=None):
        """(e28, B) Every accepted camera fix: a waypoint of the robot's learning chain (one every STEADY_WAYPOINT_CM of
        its wheels' travel); a chain of LEG_MIN_CM-LEG_MAX_CM with its pure odometry between teaches the learner. Any gate
        (steady_gate) or a gap of more than 10 s ends the chain without using it."""
        import steady_learn as SLm
        why = self.steady_gate(r)
        ch = r.__dict__.get("sl_chain")
        if why is not None:
            if ch is not None:
                self.counts["steady_gated"] = self.counts.get("steady_gated", 0) + 1
            r.sl_chain = None
            return
        buf = r.__dict__.get("sl_buf") or []
        if ch is None or t - ch["fixes"][-1][0] > 10.0 or t <= ch["fixes"][-1][0]:
            oa = self.own_at(r, t)
            r.sl_chain = dict(fixes=[(t, x, y)], h0=oa[2] if oa else (r.own[3] if r.own else 0.0))
            return
        # (e30) the buffer is in time order (steady_raw appends only later rows): the chain's rows found by bisection,
        # not a scan of up to 4,000 rows at every fix (the e30 bench: 0.2-3 s of the Pi's time in slow passes)
        i0 = _after_t(buf, ch["fixes"][0][0])
        i1 = _after_t(buf, t)
        i2 = max(i0, _after_t(buf, ch["fixes"][-1][0]))
        path = sum(abs(buf[j][1]) for j in range(i0, i1))
        since = sum(abs(buf[j][1]) for j in range(i2, i1))
        if since >= STEADY_WAYPOINT_CM:
            ch["fixes"].append((t, x, y))
        if path >= SLm.LEG_MAX_CM or (path >= SLm.LEG_MIN_CM and since < 0.5 * STEADY_WAYPOINT_CM and
                                      len(ch["fixes"]) >= 3 and ch.get("still_n", 0) >= 2):
            self.steady_chain_end(r, ch)
            oa = self.own_at(r, t)
            r.sl_chain = dict(fixes=[(t, x, y)], h0=oa[2] if oa else (r.own[3] if r.own else 0.0))
            return
        ch["still_n"] = ch.get("still_n", 0) + 1 if since < 0.5 else 0

    def steady_chain_end(self, r, ch):
        L = self.steady_of(r)
        fx = ch["fixes"]
        buf = r.__dict__.get("sl_buf") or []
        seg = [(q[0], q[1], q[2]) for q in buf if fx[0][0] - 1.0 < q[0] <= fx[-1][0] + 1.0]   # a second either side:
        # the camera's own lag is learned with the rest (steady_learn: "lag")
        if len(fx) < 2 or len(seg) < 3:
            return
        sg = self.trust[r.name].cam_sd or 1.0
        d2 = L.chain(self.t, seg, fx, ch["h0"], sg)
        # the wheels' own turn against the gyro's (track width and asymmetry)
        wt = sum(q[3] for q in buf if fx[0][0] < q[0] <= fx[-1][0])
        g, d = L.A.val("gyro_scale"), L.A.val("gyro_drift_dps")
        inner = [q for q in seg if fx[0][0] < q[0] <= fx[-1][0]]
        mt = sum((inner[i][0] - inner[i - 1][0]) for i in range(1, len(inner)) if abs(inner[i][1]) > 1e-6)
        true_turn = math.radians(g * sum(q[2] for q in inner) - d * mt)
        L.track(self.t, math.radians(wt) * HALF_TRACK * 2.0, true_turn, sum(q[1] for q in inner))
        self.counts["steady_chains"] = self.counts.get("steady_chains", 0) + 1
        if d2 is None:
            self.counts["steady_refused"] = self.counts.get("steady_refused", 0) + 1
        self.steady_flush(L)

    def steady_follow(self, r, t, cur, pose=None):
        """(e28 b) Each step's span by the robot's OWN FOLLOW rows (10 a second, each with the step running then): it
        starts half way between the last row without it and the first with it, and ends half way between the last row
        with it and the first row after. A piece that finished waits here (sl_pend) until its span is closed."""
        fs = r.__dict__.setdefault("sl_fspan", {})
        prev = r.__dict__.get("sl_flast")
        cur = int(cur or 0)

        def mid(p0, p1):
            # half way between two rows' own poses (by pose, not by arrival time: the link's jitter of 0.2 s cut pieces)
            if p0 is None or p1 is None:
                return p1 or p0
            return ((p0[0] + p1[0]) / 2.0, (p0[1] + p1[1]) / 2.0, wrap180(p0[2] + wrap180(p1[2] - p0[2]) / 2.0))
        near = prev is not None and t - prev[0] < 0.5
        if cur and (prev is None or prev[1] != cur) and cur not in fs:
            fs[cur] = [(t + prev[0]) / 2.0 if near else t, t, None, mid(prev[2], pose) if near else pose, None]
        if cur and cur in fs and fs[cur][2] is None:
            fs[cur][1] = t
        if prev is not None and prev[1] and prev[1] != cur and prev[1] in fs and fs[prev[1]][2] is None:
            sp = fs[prev[1]]
            sp[2] = (prev[0] + t) / 2.0 if near else prev[0]
            sp[4] = mid(prev[2], pose) if near else prev[2]
            pend = r.__dict__.setdefault("sl_pend", {}).pop(prev[1], None)
            if pend is not None:
                r.__dict__.setdefault("sl_closed", []).append((pend, sp[0], sp[2], sp[3], sp[4]))
        r.sl_flast = (t, cur, pose)
        if len(fs) > 60:
            for k in sorted(fs)[:-40]:
                del fs[k]

    @staticmethod
    def steady_counted(buf, a, b):
        """(e28 b) Wheel distance counted from a to b: each RAW row's count covers the time since the row before; a row
        that straddles a or b counts in proportion."""
        tot, pt = 0.0, None
        for q in buf:
            t_ = q[0]
            if pt is not None and t_ > a and pt < b and t_ > pt:
                lo, hi = max(pt, a), min(t_, b)
                tot += q[1] * max(0.0, hi - lo) / (t_ - pt)
            pt = t_
        return tot

    def steady_piece_count(self, r, pend, a, b, p0=None, p1=None):
        """(e28 b) The piece's length by the robot's OWN pose (what its firmware drives to: the arc from its own poses
        at its start and stop, the chord over sinc of half its turn), x the learned wheel scale over the one in force on
        the robot (its own pose's distance is the counted one x that), against the length asked. Its own pose takes
        the camera's corrections, so this is what arc_d_scale scales; the wheels' count instead would carry every
        correction along the piece (a robot whose wheels under-read is pushed on by the camera and stops early)."""
        o0 = p0 if p0 is not None else self.own_at(r, a)
        o1 = p1 if p1 is not None else self.own_at(r, b)
        if o0 is None or o1 is None:
            return
        ch = math.hypot(o1[0] - o0[0], o1[1] - o0[1])
        dth = math.radians(abs(wrap180(o1[2] - o0[2])))
        if dth > math.radians(300.0):
            return
        arc = ch * (0.5 * dth / math.sin(0.5 * dth)) if dth > 1e-3 else ch
        cur = self.params.get(r.name) or {}
        ws_fw = float(cur.get("wheel_scale", 1.0) or 1.0)
        self.steady_piece_ratio(r, pend["L"], arc / ws_fw)

    def steady_piece(self, r, mv):
        """(e28, A) A finished curve piece (not bent by the reflex): how far its wheels counted over it, x the learned
        wheel scale, against the length asked: its length ratio, for arc_d_scale. A piece whose robot slipped, hung or
        was moved is skipped (steady_gate). (e28 b, MIRLT_STEADY_PIECE=follow) counted between the robot's own start and
        stop of the piece (steady_follow); pi: between the Pi's 'started' report and now."""
        if "bend" in str(mv.get("kind", "")) or self.steady_gate(r) is not None or not mv.get("L"):
            return
        if STEADY_PIECE_FOLLOW:
            sid = mv.get("drive_id")
            if not sid or "offplan" in str(mv.get("kind", "")):
                return          # (e28 b) a piece re-aimed on the robot (farc) ran another length than asked
            sp = (r.__dict__.get("sl_fspan") or {}).get(int(sid))
            if sp is not None and sp[2] is not None:
                self.steady_piece_count(r, dict(L=float(mv["L"])), sp[0], sp[2], sp[3], sp[4])
            else:
                pend = r.__dict__.setdefault("sl_pend", {})
                pend[int(sid)] = dict(L=float(mv["L"]), t=self.t)
                for k in [k for k, v in pend.items() if self.t - v["t"] > 5.0]:
                    del pend[k]
            return
        t0 = mv.get("t_drive") or mv.get("t0")
        buf = r.__dict__.get("sl_buf") or []
        cnt = sum(q[1] for q in buf if t0 < q[0] <= self.t)
        self.steady_piece_ratio(r, float(mv["L"]), cnt)

    def steady_piece_ratio(self, r, L_asked, cnt):
        if cnt <= 0.3 * L_asked:
            return
        mv = dict(L=L_asked)
        L = self.steady_of(r)
        dr = L.A.val("wheel_scale") * cnt / float(mv["L"])
        pf = r.__dict__.setdefault("piece_ratios", [])
        pf.append(dr)
        del pf[:-60]
        sd = 0.05 if len(pf) < 5 else max(0.005, float(np.median(np.abs(np.array(pf) - np.median(pf)))) * 1.4826)
        L.arc_piece(self.t, None, dr, 1.0, self.steady_arc_in_force(r)[1], sd)
        self.steady_flush(L)

    def steady_arc_in_force(self, r):
        """(e28 b) The curve scales the robot drives with NOW: this session's live ones (curve_live's 'set'), else what
        it said it uses (arc_scales), else the parameter table, else 1. (e28 read only the table: the live sets moved the
        pieces' lengths under the learner, arc_d drifted 2-9 % over 30 min)"""
        if STEADY_PIECE_FOLLOW:
            v = r.__dict__.get("arc_live") or r.__dict__.get("arc_scales")
            if v:
                return float(v[0] or 1.0), float(v[1] or 1.0)
        cur = self.params.get(r.name) or {}
        return float(cur.get("arc_k_scale", 1.0) or 1.0), float(cur.get("arc_d_scale", 1.0) or 1.0)

    def steady_arc(self, r, kr, dr):
        L = self.steady_of(r)
        cur = self.params.get(r.name) or {}
        fits = r.__dict__.get("arc_fits") or []
        sd = 0.05
        if len(fits) >= 5:
            a = np.array(fits[-50:])
            sd = max(0.01, float(np.median(np.abs(a - np.median(a, axis=0)))) * 1.4826)
        ks_, ds_ = self.steady_arc_in_force(r)
        L.arc_piece(self.t, kr, dr, ks_, ds_, sd)
        self.steady_flush(L)

    def steady_flush(self, L):
        for row in L.log_rows:
            self.log("calib_learn", row)
        L.log_rows = []

    def steady_extra(self, r, drive_cm, turn_deg):
        """(e28, A) What the steady error can still add over a blind stretch (the error model): the values in force on the
        robot against the estimate, plus twice its sd (steady_learn.Learner.extra_cm). 0 without a learner."""
        st = self.__dict__.get("steady") or {}
        L = st.get(r.name)
        if L is None or L.A.n == 0:
            return 0.0
        return L.extra_cm(drive_cm, turn_deg, self.params.get(r.name))

    def slipping(self, r):
        """(e28, 1) r is slipping now: its wheels turn while the camera sees it stand at its last fix (slip_watch), seen
        within the robot's own lost-after time."""
        sl = r.__dict__.get("slip")
        if not SLIP_WATCH or sl is None:
            return False
        if self.t - sl["t"] <= self.lost_after(r) + self.fix_delay(r):
            return True
        # (e28) between pictures the slip lasts while its own sign of it lasts (still tilted, or a move that did not
        # move): a stuck body does not leave its spot because a picture is late; a sighting elsewhere ends it
        return self.slip_sign(r) is not None

    def slip_sign(self, r):
        """(e28, 1) Its own sign that wheels may turn without moving it: tilted now (its RAW roll / pitch over the standing
        limit), or a move of the last few seconds that did not move (slip_windows: the move-outcome check). None: no sign
        (a sighting standing still while the wheels say it drove is then an identity question, as before)."""
        if SLIP_TILT == "own":
            le = self.low_end(r)
            tw = r.__dict__.get("twatch")
            mag = max(le[2] if le is not None else 0.0,
                      tw.last if (tw is not None and tw.level is not None and tw.last is not None) else 0.0)
            if mag > self.slip_tilt_line(r):
                return "tilted"
        else:
            if self.low_end(r) is not None:
                return "tilted"
            tw = r.__dict__.get("twatch")
            if tw is not None and tw.level is not None and tw.last is not None and \
                    tw.last > SR.tilt_limits()["stand_tilt_deg"]:
                return "tilted"
        for a, b in self.__dict__.get("slip_windows", {}).get(r.name, []):
            if a <= self.t <= b + self.still_pause(r):
                return "a move that did not move"
        return None

    def slip_tilt_line(self, r):
        """(e33, MIRLT_SLIP_TILT=own; 19:05: 184 false slips an hour at 9 cm/s, the tilt crossing the fixed 2.5 deg line
        0.8 % of the time at that speed) The tilt over which a slip's "tilted" sign counts: standing or slow (its RAW speed
        under SLIP_SLOW_MMS in every row of the last 0.5 s), the standing limit as before; driving, its own driving tilt's 99.9th
        percentile (never under the standing limit), twice the standing limit until it has SLIP_TILT_MIN_N rows."""
        lim = SR.tilt_limits()["stand_tilt_deg"]
        if self.t - float(r.__dict__.get("fast_t", -1e9)) > 0.5:
            return lim                               # every row of the last 0.5 s under 2 cm/s: standing or slow
        dq = r.__dict__.get("drive_tilt") or []
        if len(dq) < SLIP_TILT_MIN_N:
            return 2.0 * lim
        c = r.__dict__.get("slip_tilt_c")
        if c is None or len(dq) - c[0] >= 100 or len(dq) < c[0]:
            c = r.slip_tilt_c = (len(dq), max(lim, float(np.percentile(dq[-SLIP_TILT_N:], SLIP_TILT_Q))))
        return c[1]

    def slip_watch(self, r, t, x, y, th, arr):
        """(e28, 1; 5 Dec 15:00-15:37: Center hung, its wheels turned 137 cm while the camera saw it move under 8 cm; the
        sighting was refused as 'did not move as its wheels did', its belief walked to (145, 155), off the board, and
        its 97 cm bubble froze Left and Right) A sighting standing at r's last accepted fix (within the camera's noise)
        while r's own pose says its wheels drove since (at least ID_MOVE_CM, the camera's own "it moved"), for SLIP_MIN_N
        sightings in a row, with a slip sign of its own (slip_sign) and no other robot within two bodies of the spot: a
        SLIP. Its pose is set to the camera's spot as it is (not projected by the wheel travel that never happened), a
        lost robot is found there, and its belief stays there while it slips (pos_raw). Returns True when the fix was
        taken this way (on_fix then stops)."""
        if r.cam is None or r.own is None or r.mode in ("gone", "out", "start"):
            return False
        sg = self.trust[r.name].cam_sd or 1.0
        noise = 2.45 * sg * math.sqrt(2.0) + 1.0
        sl = r.__dict__.get("slip")
        active = sl is not None and self.slipping(r)
        if active:
            anchor = sl["at"]
            if math.hypot(x - anchor[0], y - anchor[1]) > noise:
                # one sighting elsewhere (a misnamed one, a camera glitch) does not end it while its own sign of a slip
                # lasts: SLIP_MIN_N in a row do (the robot really drove off)
                for o in self.R.values():
                    q_ = self.pos(o) if o is not r else None
                    if q_ is not None and math.hypot(q_[0] - x, q_[1] - y) < 2 * HALF + noise:
                        # another robot's own spot (the layer gave its sighting this name): not r driving off
                        self.counts["slip_away_other"] = self.counts.get("slip_away_other", 0) + 1
                        return True
                sl["away_n"] = sl.get("away_n", 0) + 1
                if sl["away_n"] < SLIP_MIN_N and self.slip_sign(r) is not None:
                    self.counts["slip_away_ignored"] = self.counts.get("slip_away_ignored", 0) + 1
                    return True
                self.slip_end(r, "the camera sees it move away from where it slipped")
                return False
            sl["away_n"] = 0
        else:
            if sl is not None:
                self.slip_end(r, "no sighting kept it there")
            # the run of its named sightings (the layer's, refused ones too) that stood within the camera's noise of
            # this one, back to the first that did not
            h = list(r.__dict__.get("idh") or [])
            if not h or abs(h[-1][0] - t) > 1e-6:
                h.append((t, x, y, None, None))
            k = len(h) - 1
            while k > 0 and math.hypot(h[k - 1][1] - x, h[k - 1][2] - y) <= noise:
                k -= 1
            still = h[k:]
            if len(still) < SLIP_MIN_N:
                return False
            wheels = self.own_path(r, still[0][0], t)
            if wheels < max(ID_MOVE_CM, noise):
                return False
            sign = self.slip_sign(r)
            if sign != "tilted":
                # (e28, found by carry_edge: a creep judged "did not move" on a late picture started a false slip and its
                # pose was set back 15 cm) a slip STARTS only on its tilt; a move that did not move keeps one going
                return False
            anchor = (sum(e[1] for e in still) / len(still), sum(e[2] for e in still) / len(still))
            for o in self.R.values():
                if o is r or o.mode in ("gone",):
                    continue
                q = self.pos(o)
                if q is not None and math.hypot(q[0] - anchor[0], q[1] - anchor[1]) < 2 * HALF + noise:
                    return False                      # another robot by the spot: who stands there is not settled
            r.slip = sl = dict(t0=self.t, t=self.t, at=anchor, wheels=wheels, sign=sign, n=0)
            self.counts["slips_seen"] = self.counts.get("slips_seen", 0) + 1
            self.event(r, "slip", "its wheels drove %.0f cm while the camera saw it stand at %.1f, %.1f (%s): a slip; "
                       "that travel does not move it, its pose is set to the camera's spot%s" % (
                           wheels, anchor[0], anchor[1], sign, " and it is found there" if r.lost is not None else ""))
            ws_ = self.__dict__.setdefault("slip_windows", {}).setdefault(r.name, [])
            ws_.append((self.t - 1.0, self.t + 1.0))
            del ws_[:-20]
        sl["t"] = self.t
        sl["n"] += 1
        oa = (r.own[1], r.own[2])
        if math.hypot(oa[0] - x, oa[1] - y) > 0.5 * noise and r.move is None:
            # (only while it stands: an fpose under a running step moves the step's own line, and a hung robot's
            # recovery drive then runs from the wrong start; the Pi's belief is anchored either way, pos_raw)
            if self.out(r, "fpose %.2f %.2f %.2f %.2f %.2f" % (x, y, r.own[3], max(1.0, sg), 3.0)) or \
                    not POSE_REFUSAL_HONOURED:
                dx, dy = x - r.own[1], y - r.own[2]
                r.own_hist = [(a, b + dx, c + dy, d) for a, b, c, d in r.own_hist]
                r.own = (r.own[0], x, y, r.own[3]) + tuple(r.own[4:])
                r.fpose_t = self.t
                if SHAPE:
                    r.shape.anchor(self.t, x, y, r.own[3], 2.45 * sg, "slip")
                self.counts["slip_anchors"] = self.counts.get("slip_anchors", 0) + 1
        if r.lost is not None:
            L = r.lost
            self.log("lost", dict(robot=r.name, t0=round(L["t0"], 2), t1=round(arr, 2), dur_s=round(arr - L["t0"], 2),
                                  blind_cm=round(L["drive"], 1), blind_deg=round(L["turn"], 1),
                                  bubble_cm=round(r.bubble, 2), jump_cm=round(math.hypot(x - oa[0], y - oa[1]), 2),
                                  within=int(math.hypot(x - oa[0], y - oa[1]) <= r.bubble), x=round(x, 1), y=round(y, 1),
                                  fix_age_s=round(arr - t, 2)))
            self.event(r, "seen again", "slipping in place at %.1f, %.1f: the camera has had it standing there while its "
                       "wheels turned (bubble %.1f cm -> the camera's own)" % (x, y, r.bubble))
            r.lost, r.bubble = None, 0.0
            r.excursion = None
            self.counts["slip_found"] = self.counts.get("slip_found", 0) + 1
            if r.stopped_hard and (r.adj is None or r.adj["kind"] != "stop"):
                self.close_break(r)
        r.jump_n = 0
        r.pc = None
        r.cam = (t, x, y, th)
        r.cam_arr = arr
        r.cam_off = (0.0, 0.0)
        return True

    def seen_spot(self, r):
        """(e28, 1 and 2) Where the camera has been seeing r while r's own belief is elsewhere (lost, or its sighting
        refused): the mean of its last SLIP_MIN_N named sightings, all within the camera's noise of each other and taken
        within its lost-after time, with no other robot within two bodies of them. None when there is no such spot."""
        h = r.__dict__.get("idh") or []
        if len(h) < SLIP_MIN_N:
            return None
        q = h[-SLIP_MIN_N:]
        la = self.lost_after(r) + self.fix_delay(r)
        if self.t - q[-1][0] > la + 1.0:
            return None
        mx, my = sum(e[1] for e in q) / len(q), sum(e[2] for e in q) / len(q)
        sg = self.trust[r.name].cam_sd or 1.0
        noise = 2.45 * sg * math.sqrt(2.0) + 1.0
        if any(math.hypot(e[1] - mx, e[2] - my) > noise for e in q):
            return None
        for o in self.R.values():
            if o is r or o.mode in ("gone",):
                continue
            p_ = self.pos(o) if o.lost is None else ((o.cam[1], o.cam[2]) if o.cam is not None else None)
            if p_ is not None and math.hypot(p_[0] - mx, p_[1] - my) < 2 * HALF + noise:
                return None
        return (mx, my)

    def slip_end(self, r, why):
        sl = r.__dict__.get("slip")
        if sl is None:
            return
        r.slip = None
        r.slip_n = 0
        self.log("slips", dict(t=round(self.t, 2), robot=r.name, x=round(sl["at"][0], 1), y=round(sl["at"][1], 1),
                               kind="watch", L_cm=round(sl["wheels"], 1), square="", n_here=sl["n"], cam=self.cam_name(r),
                               used=sl["sign"] + "; " + why))

    def pos_raw(self, r):
        p = None
        if SLIP_WATCH and r.cam is not None and self.slipping(r):     # lost or not: a stuck body is where it slipped
            p = (r.cam[1], r.cam[2])          # (e28, 1) slipping: the wheels' travel is not motion; the camera's spot
            r.pc = (self.t, p)
            return p
        if self.ekf_live(r):
            q = r.fp.pose(self.t)                   # (e09, B2) the filter's estimate now
            p = (q[0], q[1])
            r.pc = (self.t, p)
            return p
        if r.lost is None and r.cam is not None:
            q = self.projected(r, r.cam[0], r.cam[1], r.cam[2])
            p = (q[0], q[1]) if q else (r.cam[1], r.cam[2])
            r.pc_proj = q is not None
        elif r.own is not None:
            p = (r.own[1], r.own[2])
        elif r.cam:
            p = (r.cam[1], r.cam[2])
        r.pc = (self.t, p)
        return p

    # -- camera timing (11-05c) ----------------------------------------------------------------------------------
    def camera_timing(self):
        if self.t - self.last_delay >= 1.0 and len(self.delays) >= 10:
            self.last_delay = self.t
            d = np.array(self.delays[-150:])
            self.cam_delay = float(np.median(d))
            self.cam_delay_hi = float(min(3.0, max(0.0, np.percentile(d, 90)) + 0.1))
            if self.cam_delay < -0.05:
                # (e33) the fixes' median delay is negative: they "arrive before they were taken" on the applied clock
                self.counts["neg_delay_s"] = self.counts.get("neg_delay_s", 0) + 1
        if self.t - self.last_clock >= CLOCK_EVERY_S:
            self.last_clock = self.t
            self.align_clock()
            if CAM_CLOCK == "percam":
                if CAM_SMOOTH:
                    self.align_cams_smooth()           # (e32) smoothed; its fit off the pass when the runner runs it
                else:
                    self.align_cams()
        if self.t - self.last_camlog >= 30.0 and self.delays:
            self.last_camlog = self.t
            self.log("camera", dict(t=round(self.t, 2), delay_med_s=round(self.cam_delay, 3),
                                    delay_p90_s=round(self.cam_delay_hi - 0.1, 3), lost_after_s=round(
                                        LOST_AFTER_S + self.cam_delay_hi, 2), clock_applied_s=round(self.clock, 3),
                                    clock_seen_s=round(self.clock_seen, 3) if self.clock_seen is not None else "",
                                    n=len(self.delays)))

    def align_clock(self):
        """Which time on this clock the camera's stamps mean: the shift that makes the camera's track move as the
        robots' own poses moved (displacements over ~0.5 s, the last 10 s, robots that drove). Applied only outside
        CLOCK_DEADBAND_S; never so that a fix would arrive before it was taken."""
        found = []
        lags = np.arange(-3.0, 3.001, 0.02)
        guard = OLD_CLOCK in ("hold", "guard")           # (e33) the refusals (hold: only what is logged as seen)
        for r in self.R.values():
            c = np.array([q for q in r.cam_raw if q[0] > r.cam_raw[-1][0] - 10.0]) if r.cam_raw else None
            o = np.array(r.own_hist) if len(r.own_hist) > 10 else None
            if c is None or o is None or len(c) < 20:
                continue
            if guard and self.small_moves_in(r, o[-1, 0] - 10.0, o[-1, 0]):
                # (e33; 19:05 at 215.7 min: repeated 2.9 s out-and-backs, whose speed shape repeats every leg, fitted a
                # false -2.9 s) no fit from out-and-back / creep / rescue motion
                self.counts["clock_fit_refused_motion"] = self.counts.get("clock_fit_refused_motion", 0) + 1
                continue
            # speeds over ~0.5 s (camera vs own): starts and stops line up; the own pose's pulls towards the fixes
            # (the firmware's fusion) shift positions, not when it starts and stops
            i = np.arange(0, len(c) - 6, 2)
            j = i + 5
            dt = np.maximum(0.05, c[j, 0] - c[i, 0])
            sc = np.hypot(*(c[j, 1:3] - c[i, 1:3]).T) / dt
            if sc.max() - sc.min() < 4.0 or (r.curve and sc.min() > 1.0):
                continue                     # no start or stop in the window: nothing to line up (11-05d: a curve
                                             # robot's speed changes between pieces lined up wrongly, -0.35 s)
            errs = []
            for L in lags:
                ts = c[:, 0] - L
                ok = (ts >= o[0, 0]) & (ts <= o[-1, 0])
                m = ok[i] & ok[j]
                if m.sum() < 8:
                    errs.append(np.inf)
                    continue
                ox, oy = np.interp(ts, o[:, 0], o[:, 1]), np.interp(ts, o[:, 0], o[:, 2])
                so = np.hypot(ox[j] - ox[i], oy[j] - oy[i]) / dt
                errs.append(float(np.mean(np.abs(sc - so)[m])))
            e = np.array(errs)
            fin = e[np.isfinite(e)]
            # only a clear best (a robot that changed speed or direction): a steady drive fits every shift alike
            if len(fin) > 20 and fin.min() < 0.5 * np.median(fin):
                best_ = float(lags[int(np.argmin(e))])
                if guard and abs(best_) >= lags[-1] - CLOCK_EDGE_S:
                    # (e33) a best fit at the search's edge is the search running out, not a measurement
                    self.counts["clock_fit_refused_edge"] = self.counts.get("clock_fit_refused_edge", 0) + 1
                    continue
                found.append(best_)
        if not found:
            return
        self.clock_ests.append(float(np.median(found)))
        del self.clock_ests[:-9]
        est = float(np.median(self.clock_ests))
        self.clock_seen = est
        # applied only when the last five agree (spread under 0.2 s) and lie outside the deadband
        last = self.clock_ests[-5:]
        steady = len(last) == 5 and max(last) - min(last) < 0.2
        new = est if (steady and abs(est) >= CLOCK_DEADBAND_S) else (self.clock if not steady else 0.0)
        if self.clock_min is not None:
            new = max(new, self.clock_min - 0.02) if self.clock_min > 0.02 else new
        if guard and abs(new - self.clock) > 0.05:
            if OLD_CLOCK == "hold" and CAM_SMOOTH and CAM_CLOCK == "percam" and (
                    self.clock != 0.0 or self.__dict__.get("clock_applied_once")):
                # (e33, MIRLT_OLD_CLOCK=hold) the start's value (the start's discovery, or the first value applied, guarded)
                # is kept while the per-camera smoothing runs: in the four
                # 11 Dec runs the live fit never made a needed change after the start's (its only two were the false
                # -2.9 s); what it would have done is logged
                if self.t - self.__dict__.get("clock_held_said", -1e9) >= 300.0:
                    self.clock_held_said = self.t
                    self.counts["clock_held"] = self.counts.get("clock_held", 0) + 1
                    self.event(None, "camera clock held", "the one camera clock's live fit reads %+.2f s; the start's "
                               "%+.2f s is kept (the per-camera smoothing runs; MIRLT_OLD_CLOCK=hold)" % (est, self.clock))
                return
            d_new = np.array(self.delays[-150:]) + (new - self.clock) if self.delays else None
            if d_new is not None and len(d_new) >= 10 and float(np.percentile(d_new, 10)) < -0.05:
                # (e33) a value that makes fixes arrive before they were taken is wrong whatever the fit says
                self.counts["clock_refused_negative"] = self.counts.get("clock_refused_negative", 0) + 1
                self.event(None, "camera clock refused", "a fit of %+.2f s would make fixes arrive before they were "
                           "taken (10th percentile delay %+.2f s): kept at %+.2f s" % (
                               est, float(np.percentile(d_new, 10)), self.clock))
                return
            if abs(new - self.clock) > CLOCK_JUMP_S:
                self.counts["clock_jumps"] = self.counts.get("clock_jumps", 0) + 1
                self.event(None, "CAMERA CLOCK JUMP", "the one camera clock moves %.2f s at once (%+.2f -> %+.2f s): "
                           "check the cameras' time stamps" % (new - self.clock, self.clock, new))
        if abs(new - self.clock) > 0.05:
            self.delays = [d + new - self.clock for d in self.delays]     # the same fixes, read on the new clock
            self.cam_delay_hi += new - self.clock
            for r in self.R.values():
                if r.cam is not None:
                    r.cam = (r.cam[0] - (new - self.clock),) + tuple(r.cam[1:])
            self.clock_applied_once = True               # (e33) MIRLT_OLD_CLOCK=hold holds from here on
            self.event(None, "camera clock", "the camera's time stamps are %+.2f s from this clock (from the robots' "
                       "own tracks); fixes are read %s" % (est, "with that shift" if new else "as they are (within "
                                                            "%.2f s)" % CLOCK_DEADBAND_S))
            self.clock = new

    SMALL_MOVES = ("creep", "outback", "rescue", "wiggle", "hdconfirm", "nudge", "unsure", "back off", "make room",
                   "excursion", "probe", "recover")

    def small_moves_in(self, r, t0, t1):
        """(e33) r ran an out-and-back, creep, rescue or check move at any time in [t0, t1] (its kind_hist: each move kind
        with its start, kept by roam_watch)."""
        kh = r.__dict__.get("kind_hist") or []
        for i, (ts, k) in enumerate(kh):
            te = kh[i + 1][0] if i + 1 < len(kh) else 1e18
            if te >= t0 and ts <= t1 and k and k.startswith(self.SMALL_MOVES):
                return True
        return False

    def chord_err(self, r, cam_th, t0, t1):
        """(e33, MIRLT_HEADING_SOURCES; 12:40 at 552 s: a 17 cm crawl that curved set a heading 37 deg wrong) The camera's
        chord direction cam_th over [t0, t1] against the robot's OWN chord over the same times (both are the arc's middle
        heading, so a curve cancels): (error, own turn in that stretch, own chord length), or None without own poses."""
        a, b = self.own_at(r, t0), self.own_at(r, t1)
        if a is None or b is None or a[2] is None or b[2] is None:
            return None
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        if d < 1.0:
            return None
        ch = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
        if math.cos(math.radians(ch - a[2])) < 0:
            ch = wrap180(ch + 180.0)                 # a reverse stretch: its chord runs backward
        return wrap180(cam_th - ch), abs(wrap180(b[2] - a[2])), d

    def heading_src_refused(self, r, t0, t1):
        """(e33, MIRLT_HEADING_SOURCES) Why a camera stretch [t0, t1] may not set r's heading, or None: it ended within
        HEAD_AFTER_CONTACT_S after a contact call, or began within HEAD_REV_START_S of a reverse's start."""
        if not HEADING_SOURCES:
            return None
        ct = r.__dict__.get("contact_t")
        if ct is not None and -0.5 <= t1 - ct <= HEAD_AFTER_CONTACT_S or (ct is not None and t0 <= ct <= t1):
            return "within %.1f s of a contact call" % HEAD_AFTER_CONTACT_S
        rv = r.__dict__.get("rev_t0")
        if rv is not None and t0 < rv + HEAD_REV_START_S and t1 > rv:
            return "in the first %.1f s of a reverse" % HEAD_REV_START_S
        return None

    def align_cams(self):
        """(e31, MIRLT_CAM_CLOCK; the e30 home run of 10 Dec evening: the overhead camera's pictures fitted the robots' own
        odometry 0.5-0.6 s after their stamps, the side camera's at 0) Each camera's own offset. For every robot that
        drove (its own pose moving 2 cm/s or more) and every camera with sightings of it in the last CAM_OFF_WIN_S: the
        shift (-CAM_OFF_RANGE_S..+CAM_OFF_RANGE_S, 0.05 s steps) that brings that camera's sightings nearest the robot's
        own pose (median distance; a clear best only). The last 40 such fits are kept per camera. The reference is the
        camera that fits at the smallest shift (the robots' odometry agrees with it); with fewer than two cameras fitted
        5 times, the one with the most sightings. A camera's offset is its median fit less the reference's (the robots'
        own poses and link delays shift every camera alike, so only the difference is the camera's own); applied once
        the last five agree within 0.2 s and it is CAM_OFF_DEADBAND_S or more. Measured on the stamps as they come (after
        the one camera clock). With one camera only the one camera clock (align_clock) applies."""
        lags = np.arange(-CAM_OFF_RANGE_S, CAM_OFF_RANGE_S + 0.001, 0.05)
        i0 = int(np.argmin(np.abs(lags)))

        def best(e):
            if not np.isfinite(e[i0]):
                return None
            k = int(np.argmin(e))
            return float(lags[k]) if (k == i0 or e[k] < 0.85 * e[i0]) else None

        own_fit, rel_fit, data = {}, {}, []
        for r in self.R.values():
            rcs = r.__dict__.get("cam_raw_c")
            if not rcs or len(rcs) < 2 or len(r.own_hist) < 30:
                continue
            o = np.array(r.own_hist)
            o = o[np.concatenate([[True], np.diff(o[:, 0]) > 1e-6])]     # one row per time
            if len(o) < 30:
                continue
            dt_ = np.diff(o[:, 0])
            sp = np.hypot(np.diff(o[:, 1]), np.diff(o[:, 2])) / dt_
            ts_sp = 0.5 * (o[1:, 0] + o[:-1, 0])
            cams = {}
            for ck, rows in rcs.items():
                if ck == "?":
                    continue
                c = np.array([q for q in rows if q[0] > rows[-1][0] - CAM_OFF_WIN_S]) if len(rows) >= 12 else None
                if c is None or len(c) < 12:
                    continue
                tc = c[:, 0] - self.clock
                mv = np.interp(tc, ts_sp, sp) >= 2.0
                if mv.sum() < 8:
                    continue
                cams[ck] = (tc, c[:, 1], c[:, 2], mv)
                errs = []
                for L in lags:
                    ts = tc + L
                    ok = mv & (ts >= o[0, 0]) & (ts <= o[-1, 0])
                    if ok.sum() < 8:
                        errs.append(np.inf)
                        continue
                    errs.append(float(np.median(np.hypot(np.interp(ts[ok], o[:, 0], o[:, 1]) - c[ok, 1],
                                                         np.interp(ts[ok], o[:, 0], o[:, 2]) - c[ok, 2]))))
                b = best(np.array(errs))
                if b is not None:
                    own_fit.setdefault(ck, []).append(b)
            if len(cams) >= 2:
                data.append(cams)
        for ck, v in own_fit.items():
            h_ = self.__dict__.setdefault("cam_own_fits", {}).setdefault(ck, [])
            h_.extend(v)
            del h_[:-40]
        of = {k: v for k, v in self.__dict__.get("cam_own_fits", {}).items() if len(v) >= 5}
        n_s = __import__("collections").Counter()
        for cams in data:
            for ck, q in cams.items():
                n_s[ck] += len(q[0])
        if not n_s or len(n_s) < 2:
            return
        if len(of) >= 2:
            ref = min(of, key=lambda k: (abs(float(np.median(of[k]))), -n_s.get(k, 0)))
        else:
            ref = n_s.most_common(1)[0][0]
        rel_fit = {ck: [float(np.median(v)) - float(np.median(of[ref]))] for ck, v in of.items()} if ref in of else {}
        for ck, v in rel_fit.items():
            ests = self.cam_off_ests.setdefault(ck, [])
            ests.append(float(np.median(v)))
            del ests[:-9]
            last = ests[-5:]
            if len(last) < 5 or max(last) - min(last) >= 0.2:
                continue
            est = float(np.median(last))
            new = est if abs(est) >= CAM_OFF_DEADBAND_S else 0.0
            if abs(new - self.cam_off.get(ck, 0.0)) >= 0.05:
                self.cam_off[ck] = new
                self.counts["cam_offsets"] = self.counts.get("cam_offsets", 0) + 1
                self.event(None, "camera clock", "the %s camera's pictures are %+.2f s from their time stamps (against "
                           "the %s camera, which the robots' own odometry agrees with); its fixes are read %s" % (
                               ck, est, ref, "with that shift" if new else "as they are (within %.2f s)" %
                               CAM_OFF_DEADBAND_S))

    def cam_fits(self):
        """(e32) The camera-clock fits of align_cams, vectorised over the shifts (one interpolation for all of them): for
        each robot that drove and each camera with sightings of it, the shift that brings the camera's sightings nearest
        its own pose (a clear best only). Reads copies of the histories: safe to run in the runner's own thread.
        Returns ({camera: [own-pose fits]}, {camera: sightings used})."""
        lags = np.arange(-CAM_OFF_RANGE_S, CAM_OFF_RANGE_S + 0.001, 0.05)
        i0 = int(np.argmin(np.abs(lags)))
        own_fit, n_s = {}, {}
        clock = self.clock
        for r in list(self.R.values()):
            rcs = dict(r.__dict__.get("cam_raw_c") or {})
            oh = list(r.own_hist)
            if not rcs or len(rcs) < 2 or len(oh) < 30:
                continue
            o = np.array([q[:3] for q in oh], dtype=float)
            o = o[np.concatenate([[True], np.diff(o[:, 0]) > 1e-6])]
            if len(o) < 30:
                continue
            sp = np.hypot(np.diff(o[:, 1]), np.diff(o[:, 2])) / np.diff(o[:, 0])
            ts_sp = 0.5 * (o[1:, 0] + o[:-1, 0])
            for ck, rows in rcs.items():
                rows = list(rows)
                if ck == "?" or len(rows) < 12:
                    continue
                c = np.array([q for q in rows if q[0] > rows[-1][0] - CAM_OFF_WIN_S], dtype=float)
                if len(c) < 12:
                    continue
                tc = c[:, 0] - clock
                mv = np.interp(tc, ts_sp, sp) >= 2.0
                if mv.sum() < 8:
                    continue
                n_s[ck] = n_s.get(ck, 0) + len(tc)
                ts = tc[None, :] + lags[:, None]                       # (shifts, sightings)
                ok = mv[None, :] & (ts >= o[0, 0]) & (ts <= o[-1, 0])
                fl = ts.ravel()
                d = np.hypot(np.interp(fl, o[:, 0], o[:, 1]).reshape(ts.shape) - c[None, :, 1],
                             np.interp(fl, o[:, 0], o[:, 2]).reshape(ts.shape) - c[None, :, 2])
                d = np.where(ok, d, np.nan)
                cnt = ok.sum(axis=1)
                with np.errstate(all="ignore"):
                    e = np.where(cnt >= 8, np.nanmedian(np.where(cnt[:, None] >= 8, d, 0.0), axis=1), np.inf)
                if not np.isfinite(e[i0]):
                    continue
                k = int(np.argmin(e))
                if k == i0 or e[k] < 0.85 * e[i0]:
                    own_fit.setdefault(ck, []).append(float(lags[k]))
        return own_fit, n_s

    def cam_fit_bg(self):
        """(e32) The runner's camera-clock thread: the fits computed off the planner's pass, left for the pass to apply."""
        self._cam_fit_pending = (self.t, self.cam_fits())

    def align_cams_smooth(self):
        """(e32, MIRLT_CAM_CLOCK_SMOOTH; 08:31: the real overhead offset steady at 0.65 s, the live one wandering
        0.30-0.95 s, its reference swapped once) align_cams' fits (cam_fits; from the runner's own thread when it runs
        one: cam_fit_async), each camera's relative fits kept with their time; its offset is the median of the last
        CAM_SMOOTH_S (at least CAM_SMOOTH_MIN_N; the first value set at once), then moved at most CAM_RATE_S per update
        toward it, against ONE reference
        camera chosen once (the one the robots' own odometry agrees with: the smallest median fit) and kept for the run."""
        if getattr(self, "cam_fit_async", False):
            pend = self.__dict__.pop("_cam_fit_pending", None)
            if pend is None:
                return
            own_fit, n_s = pend[1]
        else:
            own_fit, n_s = self.cam_fits()
        for ck, v in own_fit.items():
            h_ = self.__dict__.setdefault("cam_own_fits", {}).setdefault(ck, [])
            h_.extend(v)
            del h_[:-40]
        of = {k: v for k, v in self.__dict__.get("cam_own_fits", {}).items() if len(v) >= 5}
        ref = self.__dict__.get("cam_ref")
        if ref is None:
            # chosen once, from CAM_SMOOTH_MIN_N own-pose fits of every camera (the replay of 08:31 locked the wrong one
            # on 5 early fits)
            if len(of) < 2 or any(len(v) < CAM_SMOOTH_MIN_N for v in of.values()):
                return
            ref = self.cam_ref = min(of, key=lambda k: (abs(float(np.median(of[k]))), -n_s.get(k, 0)))
            self.event(None, "camera clock", "the reference camera is %s (the robots' own odometry agrees with it); kept "
                       "for the run" % ref)
        if ref not in of:
            return
        r0 = float(np.median(of[ref]))
        for ck, v in of.items():
            if ck == ref:
                continue
            fits = self.__dict__.setdefault("cam_rel_fits", {}).setdefault(ck, [])
            fits.append((self.t, float(np.median(v)) - r0))
            fits[:] = [q for q in fits if self.t - q[0] <= CAM_SMOOTH_S]
            if len(fits) < CAM_SMOOTH_MIN_N:
                continue
            est = float(np.median([q[1] for q in fits]))
            target = est if abs(est) >= CAM_OFF_DEADBAND_S else 0.0
            old = self.cam_off.get(ck, 0.0)
            first = ck not in self.__dict__.setdefault("cam_off_set", set())
            # the first value goes straight to the median of CAM_SMOOTH_MIN_N fits; later ones move CAM_RATE_S at most
            new = target if first else old + max(-CAM_RATE_S, min(CAM_RATE_S, target - old))
            if not first and abs(target - old) < CAM_RATE_S:
                new = old                               # within one step of the median: kept (no small wobbles)
            self.cam_off_set.add(ck)
            self.cam_off_log = (self.__dict__.get("cam_off_log") or []) + [(round(self.t, 1), ck, round(est, 3),
                                                                             round(new, 3))]
            del self.cam_off_log[:-500]
            if abs(new - old) >= 0.005:
                self.cam_off[ck] = round(new, 3)
                self.counts["cam_offsets"] = self.counts.get("cam_offsets", 0) + 1
                if abs(target - new) < 0.005 and abs(target - old) >= 0.005:
                    self.event(None, "camera clock", "the %s camera's pictures are %+.2f s from their time stamps "
                               "(median of %d fits over %.0f s, against the %s camera); its fixes are read with that "
                               "shift" % (ck, new, len(fits), CAM_SMOOTH_S, ref))

    def stands_still(self, r, span=1.0):
        """(e32) Its own pose moved under 0.3 cm in the last `span` s and no move runs: it stands."""
        if r.move is not None or len(r.own_hist) < 5:
            return False
        h = [q for q in r.own_hist[-60:] if q[0] >= r.own_hist[-1][0] - span]
        return len(h) >= 3 and h[-1][0] - h[0][0] >= 0.6 * span and \
            max(math.hypot(q[1] - h[0][1], q[2] - h[0][2]) for q in h) < 0.3

    def cam_bias_fix(self, r, ck, x, y, t_pic=None):
        """(e32, MIRLT_CAM_BIAS; 08:31: the overhead and side cameras 2.2 cm apart on standing robots, the 30 Oct floor
        calibrations) A sighting's position with the learned bias of its camera taken off. Learning: a standing robot
        seen by two cameras within CAM_BIAS_PAIR_S gives one pair (raw positions, its own pose); over the last CAM_BIAS_N
        pairs (at least CAM_BIAS_MIN_N) the median difference is the bias, taken off the camera whose sightings sit
        further from the robots' own poses (the other is the reference). Logged into cam_bias.csv when it moves 0.2 cm."""
        last = r.__dict__.setdefault("cam_raw_last", {})
        last[ck] = (self.t, x, y)
        if CAM_BIAS_TRACK and t_pic is not None:
            self.cam_bias_drive(r, ck, t_pic, x, y)
        if self.stands_still(r) and r.own is not None and self.t - r.__dict__.get("cam_bias_t", -1e9) >= 0.5:
            for ok_, q in last.items():
                if ok_ == ck or self.t - q[0] > CAM_BIAS_PAIR_S:
                    continue
                a, b = sorted((ck, ok_))
                pa, pb = ((x, y), q[1:]) if a == ck else (q[1:], (x, y))
                key = "%s|%s" % (a, b)
                S = self.__dict__.setdefault("cam_bias_s", {}).setdefault(key, [])
                S.append((pa[0] - pb[0], pa[1] - pb[1], math.hypot(pa[0] - r.own[1], pa[1] - r.own[2]),
                          math.hypot(pb[0] - r.own[1], pb[1] - r.own[2])))
                del S[:-CAM_BIAS_N]
                r.cam_bias_t = self.t
                if len(S) >= CAM_BIAS_MIN_N and len(S) % 5 == 0:
                    dx = float(np.median([s_[0] for s_ in S]))
                    dy = float(np.median([s_[1] for s_ in S]))
                    ea = float(np.median([s_[2] for s_ in S]))
                    eb = float(np.median([s_[3] for s_ in S]))
                    bias = self.__dict__.setdefault("cam_bias", {})
                    if abs(ea - eb) >= CAM_BIAS_CLEAR_CM:
                        # one camera clearly further from the robots' own poses: it carries the whole bias
                        off, cam_b = ((dx, dy), a) if ea > eb else ((-dx, -dy), b)
                        ref = b if cam_b == a else a
                        new_b = {cam_b: (round(off[0], 2), round(off[1], 2))}
                    else:
                        # (e32 gates: the own poses could not tell which camera was off, and the whole bias put on the
                        # right one doubled the error) no clear evidence: each camera meets the other half way
                        off, cam_b, ref = (dx, dy), a, "half way"
                        new_b = {a: (round(dx / 2, 2), round(dy / 2, 2)), b: (round(-dx / 2, 2), round(-dy / 2, 2))}
                    old = bias.get(cam_b, (0.0, 0.0))
                    for k_ in (a, b):
                        bias.pop(k_, None)
                    bias.update(new_b)
                    if math.hypot(new_b.get(cam_b, off)[0] - old[0], new_b.get(cam_b, off)[1] - old[1]) >= 0.2:
                        self.counts["cam_bias_updates"] = self.counts.get("cam_bias_updates", 0) + 1
                        self.log("cam_bias", dict(t=round(self.t, 2), camera=cam_b, reference=ref, dx_cm=round(off[0], 2),
                                                  dy_cm=round(off[1], 2), size_cm=round(math.hypot(*off), 2), pairs=len(S),
                                                  own_gap_cm="%s %.2f, %s %.2f" % (a, ea, b, eb)))
                        if math.hypot(*old) < 0.05:
                            self.event(None, "camera bias", "the %s camera's sightings sit %.1f cm (%+.1f, %+.1f) from the "
                                       "%s camera's on standing robots (%d pairs): %s from now" % (
                                           a, math.hypot(dx, dy), dx, dy, b, len(S),
                                           "taken off the %s camera's fixes" % cam_b if ref != "half way" else
                                           "each camera's fixes moved half way"))
        b_ = (self.__dict__.get("cam_bias") or {}).get(ck)
        if b_:
            return x - b_[0], y - b_[1]
        return x, y

    def cam_bias_drive(self, r, ck, t_pic, x, y):
        """(e33, MIRLT_CAM_BIAS_TRACK; 19:05: the standing-pair learner learned nothing in 4 h, the robot never stood 1 s)
        While it drives, each of the other camera's sightings between this camera's last two (at most CAM_BIAS_GAP_S
        apart) is paired with this camera's track interpolated to its picture time (each camera's own clock offset
        applied): only the gap
        ACROSS the robot's own heading is kept (a leftover timing error moves sightings along the track, not across it).
        With the robot's heading changing round the loop those across-gaps fix the whole bias vector (least squares,
        together with the standing pairs' full vectors): cam_bias_solve."""
        if r.own is None or r.lost is not None or r.mode != "move":
            return
        tc = t_pic - self.clock + float(self.cam_off.get(ck, 0.0) or 0.0)
        H = r.__dict__.setdefault("cb_hist", {})
        hk = H.setdefault(ck, [])
        hk.append((tc, x, y))
        del hk[:-40]
        if len(hk) < 2 or hk[-1][0] - hk[-2][0] > CAM_BIAS_GAP_S or hk[-1][0] <= hk[-2][0]:
            return
        (tp, xp, yp), (tn, xn, yn) = hk[-2], hk[-1]
        h = math.radians(float(r.own[3]))
        nx, ny = -math.sin(h), math.cos(h)
        done = r.__dict__.setdefault("cb_done", {})
        for ok_, ho in H.items():
            if ok_ == ck:
                continue
            A, B = sorted((ck, ok_))
            key = "%s|%s" % (A, B)
            for (to, xo, yo) in ho[-6:]:
                # the other camera's sightings between this camera's last two: this camera's track at their time
                if not (tp <= to <= tn) or to <= done.get(key, -1e18):
                    continue
                done[key] = to
                f = (to - tp) / (tn - tp)
                xi, yi = xp + f * (xn - xp), yp + f * (yn - yp)
                sg = 1.0 if A == ck else -1.0          # the pair's gap is always A minus B
                c = sg * ((xi - xo) * nx + (yi - yo) * ny)
                E = self.__dict__.setdefault("cam_bias_eq", {}).setdefault(key, [])
                E.append((nx, ny, c))
                del E[:-CAM_BIAS_DRIVE_N]
                if len(E) % 25 == 0 and len(E) >= CAM_BIAS_MIN_N:
                    self.cam_bias_solve(key)

    def cam_bias_solve(self, key):
        """(e33) The bias between two cameras (A minus B, cm) from the driving across-gaps (one equation each) and the
        standing pairs (two each), least squares; applied half way to each camera (the standing learner's rule when its
        own poses cannot say which camera is off), logged in cam_bias.csv, said when it first applies or moves 0.5 cm."""
        E = self.__dict__.get("cam_bias_eq", {}).get(key) or []
        S = self.__dict__.get("cam_bias_s", {}).get(key) or []
        rows, rhs = [], []
        for nx, ny, c in E:
            rows.append((nx, ny))
            rhs.append(c)
        for s_ in S:
            rows += [(1.0, 0.0), (0.0, 1.0)]
            rhs += [s_[0], s_[1]]
        M = np.array(rows)
        if len(rows) < CAM_BIAS_MIN_N or np.linalg.cond(M.T @ M) > 50.0:
            return                                     # headings not yet varied enough to fix both directions
        d, *_ = np.linalg.lstsq(M, np.array(rhs), rcond=None)
        res = np.array(rhs) - M @ d
        # a robust pass: the median absolute residual's 3x band, solved again (a misnamed sighting is far off)
        k = np.abs(res) <= 3.0 * max(0.3, float(np.median(np.abs(res))) * 1.4826)
        if k.sum() >= CAM_BIAS_MIN_N:
            d, *_ = np.linalg.lstsq(M[k], np.array(rhs)[k], rcond=None)
        a, b = key.split("|")
        bias = self.__dict__.setdefault("cam_bias", {})
        old = bias.get(a, (0.0, 0.0))
        bias[a] = (round(float(d[0]) / 2, 2), round(float(d[1]) / 2, 2))
        bias[b] = (round(-float(d[0]) / 2, 2), round(-float(d[1]) / 2, 2))
        self.counts["cam_bias_solved"] = self.counts.get("cam_bias_solved", 0) + 1
        self.log("cam_bias", dict(t=round(self.t, 2), pair=key, dx=round(float(d[0]), 2), dy=round(float(d[1]), 2),
                                  n_drive=len(E), n_stand=len(S), how="across the track + standing (e33)"))
        if math.hypot(bias[a][0] - old[0], bias[a][1] - old[1]) >= 0.25:
            self.event(None, "camera bias", "the %s camera's sightings sit %.1f cm (%+.1f, %+.1f) from the %s camera's "
                       "(%d across-track gaps while driving, %d standing pairs): each camera's fixes moved half way" % (
                           a, math.hypot(float(d[0]), float(d[1])), float(d[0]), float(d[1]), b, len(E), len(S)))

    def noise_gate(self, fixed):
        """(e31, MIRLT_NOISE_GATES) fixed, or the measured 99th percentile of the own-vs-camera gap of driving robots
        (the last NOISE_N fixes, at least 200) when that is larger. Refreshed once a second."""
        if not NOISE_GATES:
            return fixed
        c_ = self.__dict__.get("_ng")
        if c_ is None or self.t - c_[0] >= 1.0:
            g = self.gap_rec
            c_ = self._ng = (self.t, sorted(g)[int(0.99 * (len(g) - 1))] if len(g) >= 200 else 0.0)
        return max(fixed, c_[1])

    def offplan_gate(self, r, v):
        """(e33, MIRLT_OFFPLAN_SCATTER; 19:05: 220 off-plan halts an hour, the fleet's 99th percentile gap taken at every
        speed) The off-plan distance for r at speed v: the noise gate as before, or the 99th percentile of r's OWN
        own-vs-camera gap at speeds within OFFPLAN_BAND of v (at least OFFPLAN_MIN_N of them), whichever is larger."""
        base = self.noise_gate(OFFPLAN_CM)
        gv = r.__dict__.get("gap_v") or []
        c = r.__dict__.get("_opg")
        key = (len(gv) // 50, round(v / OFFPLAN_BAND))
        if c is not None and c[0] == key:
            return max(base, c[1])
        band = [g for vv, g in gv[-OFFPLAN_N:] if abs(vv - v) <= OFFPLAN_BAND]
        q = float(np.percentile(band, 99)) if len(band) >= OFFPLAN_MIN_N else 0.0
        r._opg = (key, q)
        return max(base, q)

    def heading(self, r):
        if self.gyro_heading and self.ekf_live(r) and r.fp.gh.heading_deg() is not None:
            return r.fp.gh.heading_deg()          # (e09, B3) the raw gyro's heading (the robot is told it too)
        if r.own is not None:
            return r.own[3]
        return r.cam[3] if r.cam and r.cam[3] is not None else 0.0

    def margin0(self, r, iso_only=False):
        """Its reservation's margin at the start of a move. (e21, 1/3) with the error shape: lost, its whole shape's reach
        (iso_only: the disc alone, the planner adding the ellipse along the path: shape_on); not lost, its own pose's
        disagreement with the camera (its moves are driven on its own pose, so they land that far off)."""
        if SHAPE:
            if r.lost is not None and SLIP_WATCH and self.slipping(r):
                ext = self.reflex_bubble(r)            # (e28, 1) slipping in place: the camera's own doubt
            elif r.lost is not None:
                ext = r.shape.iso() if (iso_only and SHAPE_PLAN) else r.bubble
            else:
                pf = r.__dict__.get("pfuse")
                ext = pf.disagree_cm if pf is not None else 0.0
            return PLAN_M0 + ext + (3.0 if r.silent else 0.0)
        return PLAN_M0 + (r.bubble if r.lost is not None else 0.0) + (3.0 if r.silent else 0.0)

    def shape_on(self, r, tr, h0=None):
        """(e21, 3) A lost robot's planned reservation carries its error shape along the path: the ellipse grown with
        every cm and degree it plans (error_shape.along_path). The traj was made with margin0(r, iso_only=True)."""
        if not (SHAPE and SHAPE_PLAN and r.lost is not None) or tr is None:
            return tr
        pts = list(zip(tr.x.tolist(), tr.y.tolist()))
        rows = r.shape.along_path(pts, h0)
        # the ellipse's centre sits back along its track: the reservation keeps the ellipse at the sample and widens its
        # disc by that offset (never less safe); the seen segment goes with it (its reach toward the other one)
        tr.set_shape([(abs(q[4]), q[1], q[2], q[3], q[5], q[6]) for q in rows])
        self.counts["shape_trajs"] = self.counts.get("shape_trajs", 0) + 1
        return tr

    # -- dead reckoning --------------------------------------------------------------------------------------------
    def grow_bubble(self, r):
        self.grow_bubble_core(r)
        if STEADY_LEARN and r.lost is not None and r.bubble:
            # (e28, A) the steady error's own share: what the values in force and the estimate's doubt can still add
            r.bubble = r.bubble + self.steady_extra(r, r.lost.get("drive", 0.0), r.lost.get("turn", 0.0))

    def grow_bubble_core(self, r):
        if SHAPE and self.blind_allow and not self.ekf_live(r) and r.lost is not None:
            r.bubble = r.shape.extent()           # (e21, 1) the one shape's largest reach (circle users read this)
            if DOUBT_BOUND:
                r.bubble = min(r.bubble, self.board_reach(r))    # (e25, fix 5) never past the board's far corner
            return
        if self.ekf_live(r):
            # (e09, B2) the filter's own uncertainty, grown by its wheels and gyro since the camera last saw it
            r.bubble = max(BLIND_BASE, r.fp.unc_cm(self.t))
            return
        L = r.lost
        if self.blind_allow and (BLIND_BUBBLE == "record" or r.__dict__.get("excursion") is not None):
            r.bubble = self.lost_radius(r)                                      # (e18, 5) its own measured record
            return
        lat = L["after_turn"] * math.sin(math.radians(BLIND_TURN_FRAC * L["turn"]))
        r.bubble = L.get("base", BLIND_BASE) + BLIND_PER_CM * L["drive"] + lat     # (e13) base: a click's accuracy

    def start_lost(self, r, why="camera lost it"):
        p = self.pos(r)
        r.lost = dict(t0=self.t, drive=0.0, turn=0.0, after_turn=0.0, at=p, n_ok=0, last=None, chain=[], ts=0.0,
                      tc=0.0, ms=0.0, mc=0.0)
        if self.blind_allow and r.cam is not None and r.own_hist:
            # (e18, 5) it has been blind since the picture of its last fix, not since now: that stretch counts (its own
            # path and turns since then; found by the dark-patch case: the error found was over the prediction)
            prev = None
            for q in r.own_hist:
                if q[0] < r.cam[0]:
                    prev = q
                    continue
                if prev is not None:
                    d_ = math.hypot(q[1] - prev[1], q[2] - prev[2])
                    a_ = abs(wrap180(q[3] - prev[3]))
                    pr = r.lost.setdefault("pre", dict(drive=0.0, ts=0.0, tc=0.0, ms=0.0, mc=0.0))
                    pr["drive"] += d_
                    k_ = "ts" if d_ / max(1e-3, q[0] - prev[0]) < OT.SPOT_V else "tc"
                    pr[k_] += a_
                    pr["m" + k_[1]] += a_ * pr["drive"]
                prev = q
        r.pc = None
        r.bubble = BLIND_BASE
        if SHAPE:
            # (e21) the error already seen: its own pose against the camera's last fix, at that picture's time (not the
            # pose-fuse's slowly decaying widening, which still carries a gap a re-seed has since settled)
            if r.cam is not None:
                oa = self.own_at(r, r.cam[0])
                ft_ = r.__dict__.get("fpose_t")
                if oa is not None and (ft_ is None or r.cam_arr is None or r.cam_arr >= ft_):
                    # its own pose and the camera's last spot disagreed by this vector: one of the two is right, so it is
                    # somewhere along it (a segment, not a disc of that radius)
                    r.shape.base = self.shape_base(r)
                    r.shape.seen(r.cam[1] - oa[0], r.cam[2] - oa[1])
            r.shape.why = why
        if not self.ekf_live(r):
            self.grow_bubble(r)                 # (e18) the stretch since its last fix counts (fixed or record)
        self.event(r, "lost", "%s at %.1f, %.1f: dead reckoning, bubble %.1f cm" % (why, p[0], p[1], r.bubble)
                   if p else why)
        if LOST_FRAMES:
            self.lost_frame(r, "lost", p, None)       # (e31b) both cameras' pictures of this moment, labelled
        if self.lost_mode == "hold" and r.mode == "move":
            r.lost_hold = True
            self.halt(r, "lost (hold mode)")
            self.trophy_break(r, "lost by the camera (cautious hold switch)")

    def reacquire(self, r, t, x, y, th, arr=None):
        """(11-05c) The fix is compared with the robot's own pose at the picture's time t. A spot further off than
        REACQUIRE_MAX_CM is believed only once the camera's spot has moved as the robot's own pose moved (offset
        unchanged within 3 cm) over VERIFY_CM of its own travel; a camera on something else (a stationary object, the
        other robot) never passes. The pose sent (fpose) is the camera's spot moved on to now by its own motion."""
        L = r.lost
        arr = t if arr is None else arr
        oa = self.own_at(r, t)
        if oa is None and r.own is not None:
            oa = r.own[1:4]
        jump = math.hypot(x - oa[0], y - oa[1]) if oa else 0.0
        lim = REACQUIRE_MAX_CM
        if SHAPE and oa is not None and jump > 1e-6:
            # (e21, 1) a spot inside its own error shape (its reach toward the spot) is where it may well be: believed
            # without the chain (the 12 cm limit stays the least)
            lim = max(REACQUIRE_MAX_CM, r.shape.support((x - oa[0]) / jump, (y - oa[1]) / jump))
        if jump > lim and oa is not None:
            off = (x - oa[0], y - oa[1])
            ch = L.setdefault("chain", [])
            if ch and math.dist(off, ch[0][1]) > 3.0:
                if self.t - r.disagree_t > 5.0:
                    r.disagree_t = self.t
                    self.counts["cam_refused"] += 1
                    self.event(r, "camera disagrees", "the camera's spot %.1f, %.1f (%.0f cm from its own pose) did "
                               "not move as its wheels did: not believed, dead reckoning on" % (x, y, jump))
                ch.clear()
            ch.append(((oa[0], oa[1]), off, t))
            travel = sum(math.dist(ch[k][0], ch[k + 1][0]) for k in range(len(ch) - 1))
            # a robot that stands still cannot show it: a steady spot for VERIFY_STILL_S is believed unless another
            # robot is (or is believed to be) there (5 Nov: the camera put Center on Right's spot)
            span = ch[-1][2] - ch[0][2]
            taken = [o.name for o in self.R.values() if o is not r and self.pos(o) is not None and
                     math.dist(self.pos(o), (x, y)) < 2 * HALF + 2.0]
            if len(ch) < 3 or (travel < VERIFY_CM and (span < VERIFY_STILL_S or len(ch) < 10 or taken)):
                if taken and span >= VERIFY_STILL_S and self.t - r.disagree_t > 5.0:
                    r.disagree_t = self.t
                    self.counts["cam_refused"] += 1
                    self.event(r, "camera disagrees", "the camera's spot %.1f, %.1f is where %s is: not believed"
                               % (x, y, taken[0]))
                return
        if ID_GUARD and jump > REACQUIRE_CM and oa is not None:
            ok_, w_ = self.id_check(r, t, x, y, None, "seen again")
            if not ok_:
                self.id_refused(r, "seen again %.0f cm from its own pose" % jump, w_)
                return
        within = jump <= r.bubble
        self.log("lost", dict(robot=r.name, t0=round(L["t0"], 2), t1=round(arr, 2), dur_s=round(arr - L["t0"], 2),
                              blind_cm=round(L["drive"], 1), blind_deg=round(L["turn"], 1),
                              bubble_cm=round(r.bubble, 2), jump_cm=round(jump, 2), within=int(within),
                              x=round(x, 1), y=round(y, 1), fix_age_s=round(arr - t, 2)))
        if L["drive"] >= 5.0:
            self.drift_add(r, jump, L["drive"], "seen again")        # (e17, 6)
        if self.blind_allow and L["drive"] >= 2.0:
            self.blind_check(r, jump, arr - t)                       # (e18, 5) predicted against found
        if LOST_FRAMES:
            self.lost_frame(r, "seen again", (x, y), L)   # (e31b) the camera's own position: the positive label
        self.event(r, "seen again", "after %.1f s, %.1f cm and %.0f deg blind: odometry was %.1f cm off at the "
                   "picture's time (bubble %.1f; the fix was %.2f s old)"
                   % (arr - L["t0"], L["drive"], L["turn"], jump, r.bubble, arr - t))
        if jump > REACQUIRE_CM:
            q = self.projected(r, t, x, y, th)
            if q is None:                       # its own pose does not reach back: the fix as it is (old behaviour)
                q = (x, y, th)
            h = q[2] if q[2] is not None else (r.own[3] if r.own else 0.0)
            self.out(r, "fpose %.2f %.2f %.2f 1.0 3.0" % (q[0], q[1], h))
            if self.refused_now(r):
                return                          # (e25b, F3) refused onto another body: still lost, nothing shifted
            if r.own is not None:               # its own track from now on is in the new frame: shift the history
                dx, dy = q[0] - r.own[1], q[1] - r.own[2]
                r.own_hist = [(a, b + dx, c + dy, d) for a, b, c, d in r.own_hist]
                r.own = (r.own[0], q[0], q[1], h) + tuple(r.own[4:])
            r.fpose_t = self.t
        r.lost, r.bubble = None, 0.0
        r.excursion = None
        r.pc = None
        if self.ekf_live(r):
            if jump > REACQUIRE_CM:
                q = self.projected(r, t, x, y, th) or (x, y, th)
                r.fp.reset(self.t, q[0], q[1], None, 1.0)
            else:
                r.fp.fix(t, x, y, th, None, "camera", now=self.t)
        if r.lost_hold:
            r.lost_hold = False
        if r.stopped_hard and (r.adj is None or r.adj["kind"] != "stop"):
            self.close_break(r)
        r.cam = (t, x, y, th)
        r.cam_arr = arr
        oa2 = self.own_at(r, t)
        r.cam_off = (x - oa2[0], y - oa2[1]) if oa2 else None

    # -- (e17) observe, then trust: the camera's corrections -------------------------------------------------------
    def own_path(self, r, ta, tb):
        """How far its own pose went between ta and tb (cm, along its FOLLOW records)."""
        d, prev = 0.0, None
        for q in r.own_hist:
            if q[0] < ta:
                prev = q
                continue
            if q[0] > tb:
                break
            if prev is not None:
                d += math.hypot(q[1] - prev[1], q[2] - prev[2])
            prev = q
        return d

    def turn_rate(self, r, win=0.5):
        """Its own heading's turn rate over the last win s (deg/s), from its FOLLOW records."""
        h = [q for q in r.own_hist if q[0] >= self.t - win]
        if len(h) < 2 or h[-1][0] - h[0][0] < 0.05:
            return 0.0
        return abs(wrap180(h[-1][3] - h[0][3])) / (h[-1][0] - h[0][0])

    def drift_add(self, r, d_cm, travel_cm, why):
        """(e17, 6) A measured correction: its own pose was d_cm off the camera after travel_cm driven since they last
        agreed. The robot's own drift record (per cm), used by the late-fix rule; also given to the tracking layer."""
        rec = r.__dict__.setdefault("drift_rec", [])
        rec.append((self.t, float(d_cm), float(travel_cm), why))
        del rec[:-40]
        fn = getattr(self, "record_fn", None)
        if fn is not None:
            try:
                fn(r.name, self.t, d_cm, travel_cm)
            except Exception:  # noqa: BLE001
                pass

    def heading_leg_watch(self, r):
        """(e26, MIRLT_HEADING_LEG_CHECK; N3: 44 cm driven on a heading 100 deg off; school: 19-26 deg gyro yaw jumps) While
        it drives forward and the camera sees it, the line through the camera's fixes over its last LEG_CM gives the way
        it really goes; its own heading at those moments is compared with it. Off by more than the line's own noise (3
        sds, at least HEAD_MIN_DEG) twice in a row: its heading is re-set from the track (an fpose at its own position,
        so nothing jumps), while it keeps driving. Logged as "heading leg"."""
        mv = r.move
        if r.lost is not None or mv.get("phase") not in ("drive", None) or mv.get("rev") or \
                (mv.get("t_drive") is None and not mv.get("curve")) or r.own is None:
            return
        if self.t - r.__dict__.get("hl_t", -1e9) < 0.3:
            return
        r.hl_t = self.t
        t_set = max(r.__dict__.get("fpose_t") or -1e9, r.__dict__.get("hl_set_t", -1e9))
        fx = [q for q in self.leg_fixes.get(r.name, []) if q[0] >= max(self.t - 4.0, t_set + 0.4)]
        if len(fx) < 4:
            return
        # the fixes over its last LEG_CM of own travel, on one piece (no turn on the spot inside)
        o1 = self.own_at(r, fx[-1][0])
        if o1 is None:
            return
        pts = []
        for q in reversed(fx):
            oa = self.own_at(r, q[0])
            if oa is None:
                break
            pts.append(q)
            if math.hypot(o1[0] - oa[0], o1[1] - oa[1]) >= self.TSV.LEG_CM:
                break
        pts.reverse()
        if len(pts) < 4:
            return
        tm = 0.5 * (pts[0][0] + pts[-1][0])
        oa, ob = self.own_at(r, pts[0][0]), self.own_at(r, pts[-1][0])
        om = self.own_at(r, tm)
        if oa is None or ob is None or om is None or abs(wrap180(ob[2] - oa[2])) > 25.0:
            return                                   # it turned inside the window: not one leg
        res = self.TSV.track_heading([(q[1], q[2]) for q in pts])
        if res is None:
            return
        th, sd = res
        span_c = math.dist(pts[0][1:], pts[-1][1:])
        span_o = math.hypot(ob[0] - oa[0], ob[1] - oa[1])
        if not self.TSV.IdentityAuthority._agree(span_c, span_o):
            return                                   # its wheels and the track disagree on how far: not a clean leg
        # its own course over the same moments (a curve's chord runs along its heading at the middle)
        own_course = math.degrees(math.atan2(ob[1] - oa[1], ob[0] - oa[0])) if math.hypot(ob[0] - oa[0], ob[1] - oa[1]) \
            > 0.5 * self.TSV.LEG_CM else om[2]
        err = wrap180(th - own_course)
        lim = max(self.TSV.HEAD_MIN_DEG, 3.0 * sd)
        if abs(err) <= lim:
            r.hl_n = 0
            return
        r.hl_n = r.__dict__.get("hl_n", 0) + 1
        if r.hl_n < 2 and abs(err) <= 2.0 * lim:
            return                                   # once is noise unless it is twice the limit
        r.hl_n = 0
        h_new = wrap180(r.own[3] + err)
        self.counts["heading_leg"] = self.counts.get("heading_leg", 0) + 1
        self.event(r, "heading leg", "the camera's track over its last %.0f cm goes %.0f deg, its own heading %.0f deg "
                   "(%.0f deg off, the line's noise %.1f deg): heading re-set to %.0f deg, driving on" % (
                       self.TSV.LEG_CM, th, own_course, err, sd, h_new))
        self.log("pose", dict(t=round(self.t, 2), robot=r.name, cam=self.cam_name(r), what="heading leg: re-set",
                              d_cm=round(err, 1), unc_cm=round(sd, 1)))
        self.out(r, "fpose %.2f %.2f %.2f 1.0 %.1f" % (r.own[1], r.own[2], h_new, max(2.0, sd)))
        r.fpose_t = self.t
        r.hl_set_t = self.t

    def blind_path_ok(self, r, d0, measured=False):
        """(e26, MIRLT_BLIND_PATH) Its committed path (the running piece's rest and the queued ones), sampled every 2 cm:
        at each point its record's 99 % error after d0 + the distance along, half its diagonal and its stopping distance
        keep inside the edge rule's room and away from every other robot's position and doubt."""
        mv = r.move
        if mv is not None and mv.get("curve") and "side" in mv and "k" in mv and all("side" in q for q in r.queue):
            segs, _ = self.curve_segs(r)
        else:
            p_, end = self.pos(r), (mv or {}).get("end")
            if p_ is None or end is None:
                return True
            L_ = math.dist(p_, end)
            segs = [(p_[0], p_[1], math.degrees(math.atan2(end[1] - p_[1], end[0] - p_[0])), 0.0, L_,
                     (mv or {}).get("v", 5.0))] if L_ > 0.2 else []
        if not segs:
            return True
        pts, s_tot = [], 0.0
        for (x, y, h, k, L, v) in segs:
            n_ = max(1, int(L / 2.0))
            for i in range(1, n_ + 1):
                ex, ey, _ = arc_at(x, y, h, k, L * i / n_)
                pts.append((float(ex), float(ey), s_tot + L * i / n_))
            s_tot += L
        v = max(0.5, max(sg[5] for sg in segs))
        others = [(self.pos(o), self.unc(o)) for o in self.R.values() if o is not r and o.mode not in ("gone",)]

        def room(x, y):
            rm = edge_dist(self.rect, x, y)
            for po, uo in others:
                if po is not None:
                    rm = min(rm, math.dist((x, y), po) - HALF - uo - REFLEX_GAP)
            return rm
        tr = self.trust[r.name]
        if measured:      # (e31, MIRLT_LATE_DRIFT) between fixes: the measured drift, not the blind-leg record
            return self.TSV.path_clear(pts, d0, lambda d: STALE_BASE_CM + STALE_PER_CM * d, room, v, HALF)
        return self.TSV.path_clear(pts, d0, lambda d: self.TSV.blind_err(tr, d), room, v, HALF)

    def drift_rate(self, r):
        """(cm of own-pose error per cm driven at its 90th percentile, corrections used); the measured prior
        BLIND_PER_CM (29 Oct, 22,000 stretches) until LATE_REC_MIN corrections after 5 cm or more of driving."""
        rec = [q for q in r.__dict__.get("drift_rec", []) if q[2] >= 5.0 and self.t - q[0] <= 900.0]
        if STALE_DOUBT == "odo":
            # (e30) one correction over the few cm since the last fix is mostly the camera's noise over a short distance
            # (that ratio's p90 is 0.34-0.41 on the 10 Dec runs while the true slope is 0.11): the noise floor
            # (STALE_BASE_CM) comes off each correction first, and the measured slope is the floor
            if len(rec) < LATE_REC_MIN:
                return STALE_PER_CM, len(rec)
            v = sorted(max(0.0, q[1] - STALE_BASE_CM) / q[2] for q in rec)
            return min(1.0, max(STALE_PER_CM, v[min(len(v) - 1, int(0.9 * len(v)))])), len(rec)
        if len(rec) < LATE_REC_MIN:
            return BLIND_PER_CM, len(rec)
        v = sorted(q[1] / q[2] for q in rec)
        return min(1.0, max(BLIND_PER_CM, v[min(len(v) - 1, int(0.9 * len(v)))])), len(rec)

    def send_fpose(self, r, t_pic, x, y, th, sig=1.0, sig_th=3.0, why="re-seed"):
        """(e17, 1e) Set the robot's pose from a camera spot taken at t_pic: moved on to now by its own motion since
        (projected; before e17 the re-seed used the picture's spot as it was, ~0.5-1 s old) and never while it turns
        (the Pi's copy of its heading is ~0.3 s old by the time the fpose lands: 13-15 deg median jump when one landed
        mid-turn in the 11 Nov home runs; at most RESEED_WAIT_MAX_S of waiting). MIRLT_RESEED_TURN=0: at once, as
        before (the picture's spot, the heading now)."""
        if not RESEED_TURN:
            h = th if th is not None else self.heading(r)
            sent_ = self.out(r, "fpose %.2f %.2f %.2f %.2f %.2f" % (x, y, h, sig, sig_th))
            return bool(sent_) or not POSE_REFUSAL_HONOURED
        if self.turn_rate(r) > RESEED_TURN_DPS or (r.move is not None and r.move.get("phase") == "turn" and
                                                    not r.move.get("curve")):
            pend = r.__dict__.get("fpose_pending")
            r.fpose_pending = dict(t_pic=t_pic, x=x, y=y, th=th, sig=sig, sig_th=sig_th, why=why,
                                   t0=pend["t0"] if pend else self.t)
            if self.t - r.fpose_pending["t0"] < RESEED_WAIT_MAX_S:
                self.counts["reseeds_deferred"] = self.counts.get("reseeds_deferred", 0) + (0 if pend else 1)
                return False
        r.fpose_pending = None
        q = self.projected(r, t_pic, x, y, th) or (x, y, th)
        h = q[2] if q[2] is not None else self.heading(r)
        if not self.out(r, "fpose %.2f %.2f %.2f %.2f %.2f" % (q[0], q[1], h, sig, sig_th)) and POSE_REFUSAL_HONOURED:
            return False                            # (e25b, F3) refused: its shape is not anchored at the refused spot
        r.fpose_t = self.t
        if SHAPE:                                   # (e21, 1) its pose set from the camera: the shape starts there
            r.shape.anchor(self.t, q[0], q[1], h, 2.45 * sig, why)
            if why == "re-seed":
                r.shape.event(self.t, "pose re-seeded")     # a re-seed can land wrong too: its measured jump
        return True

    def fpose_pending_watch(self, r):
        pend = r.__dict__.get("fpose_pending")
        if pend is not None and ID_GUARD and pend.get("why") in ("re-seed", "correction") and \
                self.turn_rate(r) <= RESEED_TURN_DPS:
            ok_, w_ = self.id_check(r, pend["t_pic"], pend["x"], pend["y"], None, "pending " + pend["why"])
            if not ok_:                                # (e22, 2) checked again when it lands: the others moved meanwhile
                r.fpose_pending = None
                self.id_refused(r, "a waiting %s" % pend["why"], w_)
                return
        if pend is not None:
            self.send_fpose(r, pend["t_pic"], pend["x"], pend["y"], pend["th"], pend["sig"], pend["sig_th"],
                            pend["why"])


    # -- (e21, Nick 12 Nov decision 2) the four stages: run, veer, found, pause and search -------------------------------
    VEER_AHEAD_CM = 0.5 * (ARC_LEN_BINS[1][0] + ARC_LEN_BINS[1][1])    # "within the next moves": the menu's middle
                                                                       # piece length (27.5 cm). Derived from the menu
    GAIN_L_CM = (2.0, 4.0, 8.0, 16.0)    # CHOSEN: the straight moves tried for room (doubling from the firmware's 2 cm
                                         # floor to two body lengths). DOE: no (any move that gains room is found)
    GAIN_EPS_CM = 0.5                    # a move "gains room" by at least this (INWARD_GAIN_CM's role, e10). Reused

    def shape_head(self, r):
        """(e21) Its heading doubt for the shape (95 %, deg): unknown (180) after a correction or a restart until the camera
        confirms it; else twice its own heading's measured sd."""
        if r.__dict__.get("head_unknown"):
            return 180.0
        return min(180.0, 2.0 * self.head_sd(r))

    def stage_of(self, r):
        """(e21, 2) Which of Nick's stages r is in now (also counted: stage_watch)."""
        if not STAGES:
            return "run"
        if r.__dict__.get("search") is not None:
            return "pause"
        if r.lost is not None:
            p = self.pos(r)
            if p is None:
                return "run"
            r.shape.hd_deg = self.shape_head(r)
            room = self.shape_room(r, p, 5.0)
            ext0 = r.shape.extent()
            f2, k2, c2 = r.shape.axes_at(r.shape.s + self.VEER_AHEAD_CM, r.shape.head_doubt_rad())
            grow = max(0.0, r.shape.iso() + max(f2, k2, c2) - ext0)
            return "veer" if room - grow < 0.0 else "run"
        ft = r.__dict__.get("found_t")
        if ft is not None:
            pf = r.__dict__.get("pfuse")
            gap = pf.disagree_cm if pf is not None else 0.0
            if gap > SR.SURE_TOL_CM or r.__dict__.get("head_unknown") or r.__dict__.get("corr_unconf") is not None:
                return "found"
            r.found_t = None
        return "run"

    def stage_watch(self, r, dt):
        st = self.stage_of(r)
        if st != r.stage:
            if r.stage in ("veer", "pause", "found") or st in ("veer", "pause", "found"):
                self.log("stages", dict(t=round(self.t, 2), robot=r.name, stage=st, was=r.stage,
                                        shape=json_s(r.shape.summary())))
            r.stage = st
        if dt > 0 and r.mode not in ("out", "gone", "start"):
            self.stage_s[st] = self.stage_s.get(st, 0.0) + dt
            ps = r.__dict__.setdefault("stage_s", {})
            ps[st] = ps.get(st, 0.0) + dt

    def found_chance(self, x, y):
        """(e21, 2) How likely the cameras read ground at (x, y) well enough to find a robot there: the best lower bound
        of any camera's position trust at that square (e20's trust map), 0 outside the readable area; 1 where no camera
        book is kept (before e20)."""
        if not self.seen_at(x, y):
            return 0.0
        b = self.camtrust
        if b is None or not CAMERA_TRUST_BOOK:
            return 1.0
        best = 0.0
        try:
            for cam in b.cameras():
                for meth in ("lights", "tags", "ml", "motion"):
                    sc = b.score(cam, meth, "position", x, y)
                    if sc["evidence"]:
                        best = max(best, sc["lower"])
        except Exception:  # noqa: BLE001
            return 1.0
        return best if best > 0 else 0.5            # a square with no checks yet: an even chance

    def veer_pick(self, r, x, y, h, tr_for):
        """(e21, 2) veer_pick_gen run to its end (no budget)."""
        g = self.veer_pick_gen(r, x, y, h, tr_for)
        while True:
            try:
                next(g)
            except StopIteration as e:
                return e.value

    def veer_pick_gen(self, r, x, y, h, tr_for):
        """(e21, 2) Veer: every menu piece scored by the room it leaves at its end, as expected: the chance the cameras
        find it there (found_chance) x the room with a fresh fix + the rest x the room with its shape grown along the
        piece; the best feasible piece is taken. Turning away from the edge also swings the cone's long axis away.
        (e29) A generator (pick_curve's budget): it yields every few scored cells and after each refused candidate."""
        sg = self.trust[r.name].cam_sd or 1.0
        cands = []
        for cell in self.cmenu.cells:
            k, L, v = self.cmenu.draw(cell)
            mx, my, _ = arc_at(x, y, h, k, 0.5 * L)
            ex, ey, eh = arc_at(x, y, h, k, L)
            ell = r.shape.along_path([(float(mx), float(my)), (float(ex), float(ey))], h)[-1]
            stop = SR.stop_cm(v)
            room_b = ES.rect_margin(self.rect, float(ex), float(ey), *ell) - HALF - stop
            room_f = ES.rect_margin(self.rect, float(ex) + r.shape.gx, float(ey) + r.shape.gy, 2.45 * sg, 0.0, 0.0,
                                    0.0) - HALF - stop      # found: where the camera would put it
            P = self.found_chance(float(ex), float(ey))
            cands.append((P * room_f + (1.0 - P) * room_b, cell, k, L, v, float(ex), float(ey), float(eh)))
            if len(cands) % 4 == 0:
                yield None
        cands.sort(key=lambda c: -c[0])
        for sc, cell, k, L, v, ex, ey, eh in cands[:24]:
            for side in self.sides(ex, ey, eh):
                tr = tr_for(k, L, v, side)
                if self.curve_ok(r, tr):
                    self.counts["veers"] = self.counts.get("veers", 0) + 1
                    return "veer", cell, k, L, v, side, tr
                yield None
        return None

    def gain_move(self, r, p, h):
        """(e21, 2) The straight move (after a turn on the spot where it may turn) that gains the most room for its
        shape, or None when NO move gains room (Nick's test for the pause). Turning on the spot never moves the shape;
        a heading in doubt (shape_head) widens it along and across the move, so with its heading unknown nothing gains."""
        r.shape.hd_deg = self.shape_head(r)
        room0 = self.shape_room(r, p, 5.0)
        turn_ok = self.can_turn_here(r)
        heads = [wrap180(h + d) for d in range(0, 360, 30)] if turn_ok else [h, wrap180(h + 180.0)]
        unconf = self.pose_unconfirmed(r)
        # its shape reaches back along its track up to b_back (stuck wheels): a move gains room for certain only past
        # that, so the lengths tried reach beyond it (derived from its record)
        bb = r.shape.axes_fit.get().get("b_back", 0.0) * r.shape.k_cal()
        Ls = tuple(self.GAIN_L_CM) + (round(1.5 * bb, 1), round(2.0 * bb, 1))
        sg = self.trust[r.name].cam_sd or 1.0
        best = []
        for hh in heads:
            back = abs(wrap180(hh - (h + 180.0))) <= 1.0 and not turn_ok
            for L in Ls:
                ex, ey = p[0] + L * math.cos(math.radians(hh)), p[1] + L * math.sin(math.radians(hh))
                ell = r.shape.along_path([(ex, ey)], hh if not back else h)[-1]
                stop = SR.stop_cm(BACK_V)
                g_blind = ES.rect_margin(self.rect, ex, ey, *ell) - HALF - stop - room0
                if g_blind < -self.GAIN_EPS_CM:
                    continue                             # never worse if the camera does not find it there
                # (Nick's veer, at the limit too) the room it expects: found there (the cameras' trust of that ground)
                # or not
                P = self.found_chance(ex, ey)
                g_found = ES.rect_margin(self.rect, ex + r.shape.gx, ey + r.shape.gy, 2.45 * sg, 0.0, 0.0, 0.0) - \
                    HALF - stop - room0
                gain = P * g_found + (1.0 - P) * g_blind
                if gain > self.GAIN_EPS_CM:
                    best.append((gain, hh, L, back))
        best.sort(key=lambda b: -b[0])
        for gain, hh, L, back in best[:12]:
            turn = 0.0 if back else wrap180(hh - h)
            hd = h if back else hh
            if back and unconf and UNCONF_REVERSE:
                continue                                 # (e19, H4) no reverse on an unconfirmed pose
            tr = Traj.move(self.t + 0.2, p, hd if not back else wrap180(h + 180.0), turn if not back else 0.0, L,
                           BACK_V, m0=self.margin0(r, iso_only=True))
            tr = self.shape_on(r, tr, h)
            if not self.keepout_ok(r, tr):
                continue
            if L > max(self.GAIN_L_CM) and not self.edge_ok(r, tr, BACK_V, away=True):
                continue                                 # a long one: its shape never worse along the whole path
            if any(clearance(tr, o.traj, now=self.t) < REFLEX_CC for o in self.others(r)):
                continue
            return dict(gain=gain, turn=turn, L=L, back=back, tr=tr, h1=hd)
        return None

    def lost_limit_step(self, r):
        """(e21, 2) Its shape (with body and stop) could reach an edge where it stands. Veer: a move that gains room, if
        there is one; else pause and search."""
        p, h = self.pos(r), self.heading(r)
        key = None
        if PLAN_BUDGET:
            # (e22, 6; the profile: a paused robot re-ran the whole 12 x 6 gain test every 50 ms tick) "no move gains" is
            # kept until something it depends on changes (its pose, heading, shape, the others' places) or new evidence
            # can have come (still_pause: one fix delay and a settle, measured)
            key = (round(p[0]), round(p[1]), round(h / 5.0), round(r.shape.s if SHAPE else 0.0),
                   round(r.shape.iso() if SHAPE else r.bubble, 1),
                   tuple((round(q[0]), round(q[1])) for q in (self.pos(o) for o in self.others(r)) if q is not None))
            gc = r.__dict__.get("gain_none")
            if gc is not None and gc[0] == key and self.t - gc[1] < self.still_pause(r):
                self.counts["gain_cached"] = self.counts.get("gain_cached", 0) + 1
                self.search_step(r)
                return False
        g = self.gain_move(r, p, h)
        if g is None and key is not None:
            r.gain_none = (key, self.t)
        if g is not None:
            if r.__dict__.get("search") is not None:
                self.search_end(r, "a move gains room again")
            mv = dict(kind="veer step", cell=None, turn=g["turn"], L=g["L"], v=BACK_V, t0=self.t, p0=p, h0=h,
                      h1=wrap180(h + g["turn"]), end=g["tr"].end, phase="turn", n=r.n_moves + 1, drive_id=None,
                      turn_id=None, t_drive=None, adj_scale=1.0, rev=g["back"])
            if abs(g["turn"]) >= 3.0:
                mv["turn_id"] = self.send_step(r, "fs %%d T %.2f -" % wrap180(h + g["turn"]))
            mv["drive_id"] = self.send_step(r, "fs %%d D %.2f %.2f %.2f %.2f %.2f %.2f %d -" % (
                p[0], p[1], g["tr"].end[0], g["tr"].end[1], wrap180(h + g["turn"]), BACK_V, 1 if g["back"] else 0))
            r.move, r.traj, r.mode, r.queue = mv, g["tr"], "move", []
            r.n_moves += 1
            self.counts["veer_steps"] = self.counts.get("veer_steps", 0) + 1
            if self.t - r.__dict__.get("veer_said", -1e9) >= 30.0:
                r.veer_said = self.t
                self.event(r, "veers", "its error shape (%s) could reach an edge here: %.0f cm %s gains %.1f cm of "
                           "room" % (shape_words(r.shape), g["L"], "back" if g["back"] else
                                     "after a %.0f deg turn" % g["turn"], g["gain"]))
            self.why_zero(r, "veer step (its shape near an edge)")
            self.pump(r)
            return True
        self.search_step(r)
        return False

    def search_window(self, r):
        """(e21, 2) How long a search runs before a person is asked: one full turn on the spot (the camera sees every side
        of it) and two fix delays (a picture taken after the turn, and the detector's answer). Derived; DOE: no."""
        return turn_s(360.0) + 2.0 * self.fix_delay(r)

    def search_step(self, r):
        """(e21, 2) Pause and search (only when NO move gains room): it turns on the spot (its shape does not move), the
        cameras and the detector look at its shape's region (search_focus, read by the tracking layer), robots near it
        hold still ONLY if they must (they are close enough for the camera to take one for the other), then a person is
        asked. It keeps turning slowly while it waits: never still."""
        p, h = self.pos(r), self.heading(r)
        se = r.__dict__.get("search")
        if se is None:
            se = r.search = dict(t0=self.t, turns=0, asked=False, held=[])
            self.counts["searches"] = self.counts.get("searches", 0) + 1
            self.event(r, "search", "no move gains room for its error shape (%s): it pauses and is searched for: it turns "
                       "on the spot, the cameras and detector look within %.0f cm of %.0f, %.0f" % (
                           shape_words(r.shape), r.shape.extent(), p[0], p[1]))
        self.search_focus[r.name] = (p[0], p[1], r.shape.extent() + HALF)
        if LIFT_SEARCH and r.__dict__.get("lifted_search") and r.lost is not None:
            # (e25b, N2) lifted: the whole board, not its old spot (4 Dec: the search stayed there for 586 s)
            x0, y0, x1, y1 = self.rect[:4]
            self.search_focus[r.name] = ((x0 + x1) / 2.0, (y0 + y1) / 2.0, math.hypot(x1 - x0, y1 - y0) / 2.0)
        # robots that MUST hold: their middle within the camera's close-pass reach of its shape (the camera could take one
        # for the other while it is found), and not themselves lost
        import tracking_layer as TL_
        brief = self.t - se["t0"] < self.search_window(r)      # "briefly": one search window, then a person is asked
        for o in self.R.values():
            if o is r or o.mode in ("out", "gone", "start") or o.lost is not None or self.pos(o) is None:
                continue
            q = self.pos(o)
            d_ = math.dist(q, p)
            reach = r.shape.support((q[0] - p[0]) / d_, (q[1] - p[1]) / d_) if d_ > 1e-6 else r.shape.extent()
            # it MUST hold only when its middle is within the camera's close-pass distance of the searched robot's
            # shape (the camera could take one for the other), and only briefly
            if brief and d_ - reach < TL_.CLOSE_CM:
                if o.name not in se["held"]:
                    se["held"].append(o.name)
                    self.counts["search_holds"] = self.counts.get("search_holds", 0) + 1
                    self.event(o, "holds for a search", "%s is being searched for %.0f cm away: it holds still while the "
                               "camera looks (it is close enough to be taken for it)" % (r.name, math.dist(self.pos(o),
                                                                                                        p)))
                o.search_hold_until = self.t + 1.0
                if o.move is not None and o.mode == "move":
                    self.halt(o, "holds still while %s is searched for" % r.name)
                    self.end_move(o)
        if not se["asked"] and self.t - se["t0"] >= self.search_window(r):
            se["asked"] = True
            if BLIND_RULE != "cap":
                self.ask_place(r)
        if self.t < r.__dict__.get("wiggle_due", 0.0):
            return
        if JOINT_ID and self.unresolved(r) and self.pair_job is None and self.t >= r.__dict__.get("id_hold_until", -1e9) \
                and self.t - r.__dict__.get("joint_try", -1e9) >= self.rescue_dwell(r):
            # (e25, D1 / D2) before another turn on the spot: who it is can be SHOWN (its light, the joint assignment,
            # a check drive the camera sees). The slid robot of the hand-move case only turned for 100 s before this
            r.joint_try = self.t
            rung = self.joint_step(r)
            if rung is not None:
                self.counts["rescue_" + rung[0]] = self.counts.get("rescue_" + rung[0], 0) + 1
                self.log("rescue", dict(t=round(self.t, 2), robot=r.name, why="searched for", rung=rung, n="",
                                        x=round(p[0], 1), y=round(p[1], 1), lost=int(r.lost is not None),
                                        shape_cm=round(r.shape.extent(), 1) if SHAPE else "", room_cm=""))
                r.wiggle_due = self.t + 1.0
                return
        # a turn on the spot never moves its shape: its corners sweep half its body round wherever it really is, so it
        # may turn while its shape keeps half a body from every edge (no stop: it does not drive)
        if RESCUE_EDGE and self.corner_near(r):
            # (e28, 3; 5 Dec 15:53: two search turns sent from a belief 22 cm in, the camera having it 7 cm from the side,
            # hung Right sideways for 2 h) a corner could reach a side at one of its estimates: a straight nudge that
            # ends no nearer any side, never a turn
            rs_ = r.__dict__.get("rescue") or dict(n=1)
            if self.rescue_nudge(r, p, h, rs_) is not None:
                se["turns"] += 1
                r.wiggle_due = self.t + 2.0 * RESCUE_NUDGE_CM / 3.0 + 1.5
                self.counts["search_nudges"] = self.counts.get("search_nudges", 0) + 1
                self.why_zero(r, "search: a straight nudge (a corner could reach a side)")
                return
        if self.shape_room(r, p, None) >= 0.0 or self.can_turn_here(r):
            mv = dict(kind="search turn", cell=None, turn=90.0, L=0.0, v=5.0, t0=self.t, p0=p, h0=h,
                      h1=wrap180(h + 90.0), end=p, phase="turn", n=r.n_moves + 1, drive_id=None, turn_id=None,
                      t_drive=None)
            mv["turn_id"] = self.send_step(r, "fs %%d T %.2f -" % wrap180(h + 90.0))
            r.move, r.mode = mv, "move"
            r.traj = Traj.stand(self.t, *p, m=self.margin0(r))
            r.n_moves += 1
            se["turns"] += 1
            r.wiggle_due = self.t + turn_s(90.0) + 0.5
            self.why_zero(r, "search: turns on the spot")
            self.pump(r)
        else:
            r.wiggle_due = self.t + 1.0
            if not r.stopped_hard:
                self.trophy_break(r, "searched for, no room to turn on the spot: stands until seen")

    def search_end(self, r, why):
        se = r.__dict__.get("search")
        if se is None:
            return
        r.search = None
        self.search_focus.pop(r.name, None)
        r.lifted_search = False                        # (e25b, N2) found: the board-wide search is over
        for n in se.get("held", []):
            o = self.R.get(n)
            if o is not None:
                o.search_hold_until = None
        self.log("searches", dict(t=round(self.t, 2), robot=r.name, dur_s=round(self.t - se["t0"], 1),
                                  turns=se["turns"], asked=int(se["asked"]), held=";".join(se["held"]), why=why))
        self.event(r, "search over", "%s after %.1f s (%d turns%s)" % (why, self.t - se["t0"], se["turns"],
                                                                      ", a person asked" if se["asked"] else ""))

    def creep_edge_ok(self, r, p, end):
        """(e21, 2: "no creep without the edge rule") a creep may not leave its shape's room to an edge worse than now."""
        if LOST_CREEP or not STAGES:
            return True
        ell = r.shape.ellipse() if r.lost is not None else (self.unc(r), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        r0 = ES.rect_margin(self.rect, p[0], p[1], *ell)
        if r.lost is not None:
            ell = r.shape.along_path([tuple(end)])[-1]
        r1 = ES.rect_margin(self.rect, end[0], end[1], *ell)
        return r1 >= min(r0, HALF + SR.stop_cm(BACK_V)) - self.GAIN_EPS_CM

    # -- (e21, decision 4) the ratchet broken on the Pi: the consistency escape -----------------------------------------
    def consistent_escape(self, r, t, x, y, oa, sigma, src, how):
        """(e21, 4; the audit's C3: once its own pose is more than its filter's gate off, the robot refuses every honest
        fix for good) The camera's sightings of r agree with each other (each within the camera's noise of their mean,
        the offset from its own pose steady, standing or driving) but not with its own pose (beyond its filter's gate),
        for more sightings than the camera's measured noise can explain (the chance of each landing that far off by noise
        alone, under ESCAPE_ALPHA together), nobody else near that spot, the camera not distrusted there: its own pose is
        wrong. True: correct it from the camera (its heading then from its next short move as the camera sees it)."""
        if how and str(how).startswith(("elimination", "wiggle")):
            return False
        sg = max(0.3, float(sigma) if sigma else (self.trust[r.name].cam_sd or 1.0))
        off = (x - oa[0], y - oa[1])
        d = math.hypot(*off)
        gate = max(3.0, self.fw_gate_cm(r))
        w = r.__dict__.setdefault("esc", [])
        if d <= gate or self.t - (r.__dict__.get("fpose_t") or -1e9) < FAR_AFTER_FPOSE_S:
            w.clear()
            return False
        rj = r.__dict__.get("fw_rej") or {}
        refused = rj.get("far")             # e21 firmware: its far refusals (old firmware: not known)
        w.append((t, off, refused))
        del w[:-24]
        w[:] = [q for q in w if t - q[0] <= 4.0]
        mx = sum(q[1][0] for q in w) / len(w)
        my = sum(q[1][1] for q in w) / len(w)
        tol = CT.AGREE_K * sg * math.sqrt(2.0)            # two sightings of one spot differ by sqrt 2 sigma
        if any(math.hypot(q[1][0] - mx, q[1][1] - my) > tol for q in w):
            w[:] = [q for q in w if math.hypot(q[1][0] - off[0], q[1][1] - off[1]) <= tol]    # a new steady offset
            return False
        dm = math.hypot(mx, my)
        if refused is not None and w[0][2] is not None and refused <= w[0][2]:
            # its filter has taken these fixes (no refusal while they came): no ratchet to break; a steady offset of a
            # driving robot is then its timing, not its pose
            self.counts["escape_no_refusal"] = self.counts.get("escape_no_refusal", 0) + 1
            return False
        if not self.standing_own(r) and r.own is not None:
            # driving: a steady offset ALONG its track can be the clock (the fix's delay against its own pose's time);
            # only what the measured delay's spread cannot explain counts (across its track timing explains nothing)
            hh = math.radians(r.own[3])
            along = abs(mx * math.cos(hh) + my * math.sin(hh))
            across = abs(-mx * math.sin(hh) + my * math.cos(hh))
            h_ = [q for q in r.own_hist if q[0] >= self.t - 1.0]
            v = math.dist(h_[0][1:3], h_[-1][1:3]) / max(0.2, h_[-1][0] - h_[0][0]) if len(h_) >= 2 else 0.0
            dt_doubt = max(0.0, self.cam_delay_hi - self.cam_delay) + CLOCK_DEADBAND_S
            dm = max(across, along - v * dt_doubt)
            # a driving robot's smaller offsets are e08's re-seed's (over POSE_AGREE_CM for POSE_AGREE_S, no proof
            # asked): the escape takes only what the far rules would hold back (beyond REACQUIRE_MAX_CM)
            if dm <= max(gate, REACQUIRE_MAX_CM):
                self.counts["escape_timing"] = self.counts.get("escape_timing", 0) + 1
                return False
        p1 = math.exp(-max(0.0, dm - gate) ** 2 / (2.0 * sg * sg)) if dm > gate else 1.0
        need = max(ESCAPE_MIN_N, int(math.ceil(math.log(ESCAPE_ALPHA) / math.log(p1))) if 0.0 < p1 < 1.0 else 10 ** 6)
        if len(w) < need:
            return False
        for o in self.R.values():
            if o is r or o.mode == "gone":
                continue
            for q in ((o.own[1], o.own[2]) if o.own else None, self.pos(o)):
                if q is not None and math.hypot(q[0] - x, q[1] - y) <= 2 * HALF + gate:
                    return False                   # another robot may be that spot: the identity rules decide
        fc = r.__dict__.get("fix_cam")
        if self.camtrust is not None and fc and fc[0] and CAMERA_TRUST_BOOK:
            # (e21 9; the hard simulator, wrong camera names seed 2: an escape onto a mirrored camera's sighting put a robot
            # in a corner, then over the edge) only a camera TRUSTED for position there may override its own pose this
            # way; an unproven one leaves it to e19's motion proof
            try:
                if self.camtrust.state(fc[0], fc[1], "position", x, y) != "trusted":
                    self.counts["escape_untrusted_camera"] = self.counts.get("escape_untrusted_camera", 0) + 1
                    return False
            except Exception:  # noqa: BLE001
                return False
        if ID_GUARD:
            # (e22, 3) e21's trusted-camera guard kept; and the sighting must be r's: inside its shape and no other's,
            # its sightings moving as its wheels did (or standing as it stood)
            ok_, w_ = self.id_check(r, t, x, y, sigma, "escape")
            if not ok_:
                self.counts["escape_id_refused"] = self.counts.get("escape_id_refused", 0) + 1
                self.id_refused(r, "the consistency escape", w_)
                return False
        w.clear()
        self.counts["consistent_escapes"] = self.counts.get("consistent_escapes", 0) + 1
        self.log("escapes", dict(t=round(self.t, 2), robot=r.name, d_cm=round(dm, 1), n=need, gate_cm=round(gate, 1),
                                 sigma_cm=round(sg, 2), standing=int(self.standing_own(r))))
        self.event(r, "consistent sightings", "the camera's last %d sightings agree with each other (within %.1f cm) and "
                   "put it %.0f cm from its own pose, beyond its filter's %.0f cm gate: its own pose is wrong (the "
                   "ratchet): set from the camera, its heading checked by its next short move" % (len(w) or need, tol,
                                                                                                    dm, gate))
        return True

    # -- (e22, Nick 13 Nov) wrong-robot sightings: who the camera saw is checked before any correction -------------------
    def id_hist_add(self, r, t, x, y):
        """(e22, 2) Every sighting the layer named r (before any rule takes or refuses it), with its own pose at the
        picture's time: the evidence for motion signatures and track continuity."""
        h = r.__dict__.setdefault("idh", [])
        oa = self.own_at(r, t)
        h.append((t, x, y, oa[0] if oa else None, oa[1] if oa else None))
        del h[:-ID_HIST_N]

    def id_check(self, r, t, x, y, sigma=None, why="correction"):
        """(e22, 2; e21: 7 of 8 per-camera-verdict falls drove 30-150 cm off because a sighting not of r was taken as
        r's) May this sighting move r's pose beyond the camera's noise? Three tests, all from evidence:
          1. shape exclusivity: shapes never overlap (the planner keeps them apart), so a sighting inside r's error shape
             and no other robot's is r's. Inside another's too: ambiguous, refused;
          2. motion signature: the chain of r's sightings that join up with this one (each step within what r can drive
             between pictures plus the camera's noise) moved as r's own wheels and gyro say r moved (within the whole
             watch's tolerance), or both stood. A chain that moved the other way (a mirrored camera) or moved while r
             stood (another robot) is refused;
          3. track continuity: r did not move since its last accepted fix, so it is where that fix put it (within the
             noise and the events it reported since): a sighting elsewhere is not r.
        Outside r's own shape it needs a moving signature that agrees (its shape may have missed a push) AND the escape's
        camera trust. Returns (ok, words)."""
        if not ID_GUARD:
            return True, "the identity guard is off"
        sg = max(0.3, float(sigma) if sigma else (self.trust[r.name].cam_sd or 1.0))
        noise = 2.45 * sg                                       # the camera's 95 % (2-D)
        o_own = self.own_at(r, t) or (r.own[1:4] if r.own is not None else None)
        # 1. shape exclusivity
        for o in self.R.values():
            if o is r or o.mode == "gone" or o.own is None:
                continue
            ox, oy = o.own[1], o.own[2]
            d_ = math.hypot(x - ox, y - oy)
            reach = (o.shape.support((x - ox) / d_, (y - oy) / d_) if d_ > 1e-6 else o.shape.extent()) if SHAPE else \
                self.unc(o)
            q = self.pos(o)
            if d_ <= reach + noise or (q is not None and math.hypot(x - q[0], y - q[1]) <= 2.0 * noise + 1.0):
                r.amb = (self.t, o.name)            # (e25, fix 2) the pair is resolved jointly (joint_step)
                self.counts["id_refused_other"] = self.counts.get("id_refused_other", 0) + 1
                return False, "the sighting lies inside %s's error shape too (%.0f cm from its own pose): ambiguous" % (
                    o.name, d_)
            # the other robot's own track: the layer gave it a sighting on this spot just now (its own pose may be the
            # wrong one, so its shape alone does not say where it is)
            for q2 in reversed(o.__dict__.get("idh", [])[-ID_MIN_N * 3:]):
                if abs(q2[0] - t) <= ID_TRACK_S and math.hypot(x - q2[1], y - q2[2]) <= noise * math.sqrt(2.0) + \
                        V_MAX * abs(q2[0] - t):
                    self.counts["id_refused_track"] = self.counts.get("id_refused_track", 0) + 1
                    return False, "%s's own track passed this spot %.1f s from this picture: ambiguous" % (
                        o.name, abs(q2[0] - t))
        inside = True
        d_own = 0.0
        if o_own is not None:
            d_own = math.hypot(x - o_own[0], y - o_own[1])
            if d_own > 1e-6 and SHAPE:
                inside = d_own <= r.shape.support((x - o_own[0]) / d_own, (y - o_own[1]) / d_own) + noise
            elif d_own > 1e-6:
                inside = d_own <= self.unc(r) + noise
        # 3. track continuity: no motion of its own since its last accepted fix
        if r.cam is not None and o_own is not None:
            oc = self.own_at(r, r.cam[0])
            if oc is not None and math.hypot(o_own[0] - oc[0], o_own[1] - oc[1]) < ID_MOVE_CM:
                ev = r.shape.ev if SHAPE else 0.0
                if math.hypot(x - r.cam[1], y - r.cam[2]) > noise * math.sqrt(2.0) + ev + 1.0:
                    self.counts["id_refused_jump"] = self.counts.get("id_refused_jump", 0) + 1
                    return False, "it has not moved since its last fix %.1f s ago, and this sighting is %.0f cm from " \
                        "it" % (self.t - r.cam[0], math.hypot(x - r.cam[1], y - r.cam[2]))
        # 2. motion signature: the chain of its sightings that join up with this one
        h = [q for q in r.__dict__.get("idh", []) if t - ID_WIN_S <= q[0] < t - 1e-6]
        chain, last = [], (t, x, y)
        for q in reversed(h):
            step = math.hypot(q[1] - last[1], q[2] - last[2])
            if step <= V_MAX * (last[0] - q[0]) + noise * math.sqrt(2.0):
                chain.append(q)
                last = q
        sig = "unknown"
        if len(chain) >= ID_MIN_N - 1 and o_own is not None:
            q0 = chain[-1]
            a = self.own_at(r, q0[0]) or ((q0[3], q0[4]) if q0[3] is not None else None)
            if a is not None:
                Do = (o_own[0] - a[0], o_own[1] - a[1])
                Dc = (x - q0[1], y - q0[2])
                Lo = math.hypot(*Do)
                tol = max(noise * math.sqrt(2.0), ID_TOL_SHARE * Lo)
                turned = ID_SIG_TURNED and (r.lost is not None or r.__dict__.get("head_unknown") is not None)
                if Lo >= ID_MOVE_CM and turned:
                    # (e28 b; pair_hand seed 3: Left carried and turned 117 deg, its own drive's 4 cm compared as a
                    # vector on its old heading, refused for 140 s) its heading is not known (lost, or a hand may have
                    # turned it): its own frame is turned by an unknown angle, so only the distance can agree
                    sig = "agree" if abs(math.hypot(*Dc) - Lo) <= tol else "disagree"
                    self.counts["id_sig_turned"] = self.counts.get("id_sig_turned", 0) + 1
                    if sig == "agree" and math.hypot(Dc[0] - Do[0], Dc[1] - Do[1]) > tol:
                        # (e28 b; pair_hand seed 1: named by distance with its heading 148 deg wrong, it later drove
                        # off on it) the direction did NOT agree: its heading is wrong, so it is not known until seen
                        r.head_unknown = self.t
                        self.counts["id_sig_turned_heading"] = self.counts.get("id_sig_turned_heading", 0) + 1
                elif Lo >= ID_MOVE_CM:
                    sig = "agree" if math.hypot(Dc[0] - Do[0], Dc[1] - Do[1]) <= tol else "disagree"
                elif math.hypot(*Dc) <= noise * math.sqrt(2.0) + ID_MOVE_CM:
                    sig = "still"
                else:
                    sig = "moved alone"
        if sig in ("disagree", "moved alone"):
            self.counts["id_refused_motion"] = self.counts.get("id_refused_motion", 0) + 1
            return False, "its sightings %s" % ("moved unlike its own wheels and gyro" if sig == "disagree" else
                                                 "moved while its own wheels say it stood")
        if sig == "unknown":
            self.counts["id_wait_chain"] = self.counts.get("id_wait_chain", 0) + 1
            return False, "too few joined-up sightings yet to check their motion (%d of %d)" % (len(chain) + 1,
                                                                                               ID_MIN_N)
        if POSE_SET_GUARD and r.__dict__.get("id_unproven") is not None and sig != "agree":
            # (e25, D1; the hand-move case with the identity light, seeds 2 and 4: 0.05 s after its light was asked a
            # robot was "seen again" on the OTHER moved robot's spot, inside its own lost bubble of 118 cm, and held
            # that pose 1.8 s until its light named it) while its identity is being proven a standing sighting inside
            # its shape proves nothing: only its light, the joint assignment, a person's click or a move of its own
            # that the sightings follow names it
            self.counts["id_refused_unproven"] = self.counts.get("id_refused_unproven", 0) + 1
            return False, "its identity is being proven (%s): a standing sighting does not name it" % (
                r.id_unproven.get("why") or "asked")
        if sig == "agree" and r.__dict__.get("id_unproven") is not None:
            r.id_unproven = None                     # its own move, followed by its sightings: proven
        if POSE_SET_GUARD and sig != "agree" and d_own > REACQUIRE_MAX_CM:
            # (e25 14; the simulator's robot the camera never sees: after 1,700 s lost, shape 91 cm, it was "seen again"
            # 60 cm away on the standing sighting of ANOTHER robot whose own track had just been dropped) "inside its
            # shape and no other's" names it only while every other robot is accounted for by a fresh sighting of its
            # own; while one is not, a standing sighting this far off may be that robot: a move of its own must show it
            for o in self.R.values():
                if o is r or o.mode in ("gone", "out", "start") or o.own is None:
                    continue
                if o.lost is not None or o.cam is None or not self.fresh(o):
                    self.counts["id_refused_other_unseen"] = self.counts.get("id_refused_other_unseen", 0) + 1
                    return False, "%s has no fresh sighting of its own, and this standing sighting is %.0f cm from " \
                        "%s's own pose: it may be %s; a move of its own must show it first" % (o.name, d_own, r.name,
                                                                                              o.name)
        if inside and sig == "still" and d_own > REACQUIRE_MAX_CM:
            # standing proves little about WHO stands there (a mirrored camera's sighting of a standing robot stands
            # too): a jump this large on a standing signature needs a camera trusted for position there (e20's book),
            # else a move of its own to prove it (the ladder makes one)
            fc = r.__dict__.get("fix_cam")
            trusted = True                             # no camera book (before e20) or no camera named: e19's rules
            if self.camtrust is not None and fc and fc[0] and CAMERA_TRUST_BOOK:
                try:
                    trusted = self.camtrust.state(fc[0], fc[1], "position", x, y) == "trusted"
                except Exception:  # noqa: BLE001
                    trusted = False
            if not trusted:
                self.counts["id_refused_still_far"] = self.counts.get("id_refused_still_far", 0) + 1
                return False, "%.0f cm from its own pose while it stands, from a camera not trusted there: a move of " \
                    "its own must show it first" % d_own
        if inside:
            r.id_proof = (self.t, x, y, "guard")
            return True, "inside its own error shape and no other robot's; its sightings %s" % (
                "moved as its wheels did" if sig == "agree" else "stood as it stood")
        if sig != "agree":
            self.counts["id_refused_outside"] = self.counts.get("id_refused_outside", 0) + 1
            return False, "outside its own error shape (%.0f cm off) with no motion to prove it" % d_own
        fc = r.__dict__.get("fix_cam")
        if self.camtrust is not None and fc and fc[0] and CAMERA_TRUST_BOOK:
            try:
                if self.camtrust.state(fc[0], fc[1], "position", x, y) == "distrusted":
                    self.counts["id_refused_outside"] = self.counts.get("id_refused_outside", 0) + 1
                    return False, "outside its own error shape and the camera is distrusted there"
            except Exception:  # noqa: BLE001
                return False, "outside its own error shape (the camera's trust unknown)"
        r.id_proof = (self.t, x, y, "guard")
        return True, "outside its own error shape (%.0f cm), but its joined-up sightings moved as its own wheels did " \
            "(a shape that missed a push), on nobody else's track, from a camera not distrusted there" % d_own

    # -- (e25, Nick 4 Dec, D1 / D2) identity proofs: its light, the joint assignment, parting a touching pair --------------
    def id_prove(self, r, why, cand=None):
        """(e25, D1) r's pose is not believed until it has proven who it is: it is treated as lost where it believes it
        is (nobody plans on that pose, the layer looks for its sighting), and the proof starts at once: its identity
        light where its firmware has one (about 2 s, no movement), else the ladder's check drive (the camera sees which
        sighting moves with its wheels)."""
        if r.mode in ("out", "gone"):
            return
        r.id_unproven = dict(t=self.t, why=why, cand=cand)
        self.counts["id_prove"] = self.counts.get("id_prove", 0) + 1
        if r.move is not None:
            self.halt(r, "its identity is checked first")
            self.end_move(r)
        if r.lost is None:
            self.start_lost(r, "%s: who it is has to be proven first" % why)
        if not self.light_ask(r, why):
            r.rescue_still = (self.t - self.rescue_dwell(r), r.own[1], r.own[2], r.own[3]) if r.own is not None else \
                None                                   # the ladder's check drive next tick, not a dwell later

    def light_can(self, r):
        """Its identity light can be asked: the switch, a camera side that looks (light_fn), firmware 2026-12-04e25 or
        newer (older firmware refuses `led` during a run and does not know `idl`: the old path, a check drive)."""
        return bool(ID_LIGHT and self.light_fn is not None and (r.fw or "") >= E25_FW and not r.silent and
                    r.mode not in ("out", "gone", "start"))

    def light_ask(self, r, why):
        """(e25, D1) Ask r for its identity light: both top lights steady white for ID_LIGHT_MS (`idl`, in place of its
        blink code), while the camera side finds the one spot whose lights stopped blinking (on_light_id answers). One
        robot at a time; it stands meanwhile (a pause for the camera, not a hold). Returns True when asked."""
        if not self.light_can(r) or self.t < self.light_busy_until or r.__dict__.get("light_wait") is not None:
            return False
        if r.move is not None:
            return False
        win = ID_LIGHT_MS / 1000.0 + self.fix_delay(r) + 0.5
        try:
            if not self.light_fn(r.name, ID_LIGHT_MS / 1000.0):
                return False
        except Exception:  # noqa: BLE001
            return False
        self.out(r, "idl %d" % ID_LIGHT_MS)
        self.light_busy_until = self.t + win
        r.light_wait = dict(t=self.t, until=self.t + win + 1.0, why=why)
        r.light_last = self.t
        r.id_hold_until = max(r.__dict__.get("id_hold_until", -1e9), self.t + win)
        self.counts["light_asked"] = self.counts.get("light_asked", 0) + 1
        self.log("identity", dict(t=round(self.t, 2), robot=r.name, what="identity light asked",
                                  why="%s: its lights go steady for %.1f s, the camera finds the spot" % (
                                      why, ID_LIGHT_MS / 1000.0)))
        self.why_zero(r, "its identity light")
        return True

    def on_light_id(self, name, t_pic, spot, words=""):
        """(e25, D1) The camera side's answer to light_ask: spot (x, y) where one spot's lights went steady, or None
        (no spot did: out of view, glare, the command lost). A found spot IS that robot (no other robot's lights were
        asked): its pose is set from it, the layer told. A robot the run believed stood on that very spot is the one
        whose pose was wrong: it proves itself next."""
        r = self.R.get(name)
        if r is None:
            return
        r.light_wait = None
        if spot is None:
            self.counts["light_none"] = self.counts.get("light_none", 0) + 1
            self.log("identity", dict(t=round(self.t, 2), robot=name, what="identity light not seen",
                                      why=words or "no spot's lights went steady"))
            return
        x, y = float(spot[0]), float(spot[1])
        self.counts["light_named"] = self.counts.get("light_named", 0) + 1
        for o in self.R.values():
            q = self.pos(o)
            if o is not r and o.lost is None and q is not None and math.hypot(x - q[0], y - q[1]) < HALF and \
                    o.mode not in ("out", "gone"):
                self.event(o, "not its sighting", "%s's identity light is lit at %.0f, %.0f, where the run had %s: %s's "
                           "pose was wrong" % (name, x, y, o.name, o.name))
                self.id_prove(o, "%s's light is lit where it was believed to stand" % name)
        self.id_proven(r, t_pic, x, y, "identity light")

    def id_proven(self, r, t_pic, x, y, how):
        """(e25) r's identity is proven for the spot (x, y): the layer is told (its track and lock start there), its pose
        is set from the camera as a correction, and it is no longer lost."""
        r.id_unproven = None
        r.amb = None
        r.id_proof = (self.t, x, y, how)
        if self.seed_fn is not None:
            try:
                self.seed_fn(r.name, t_pic, x, y, how)
            except Exception:  # noqa: BLE001
                pass
        self.log("identity", dict(t=round(self.t, 2), robot=r.name, what="identity proven", why="%s at %.0f, %.0f" % (
            how, x, y)))
        self.correct_from_camera(r, t_pic, x, y, None, self.t, how)

    def light_watch(self, r):
        """Every tick: an identity light that was never answered is closed (the camera side did not look)."""
        lw = r.__dict__.get("light_wait")
        if lw is not None and self.t > lw["until"]:
            r.light_wait = None
            self.counts["light_none"] = self.counts.get("light_none", 0) + 1
            self.log("identity", dict(t=round(self.t, 2), robot=r.name, what="identity light not answered",
                                      why="the camera side did not answer in %.1f s" % (lw["until"] - lw["t"])))

    def unresolved(self, r):
        """(e25) The run does not know who r is: lost, its identity to be proven, or its sightings refused as
        ambiguous in the last 5 s."""
        if r.mode in ("out", "gone", "start") or r.own is None:
            return False
        a = r.__dict__.get("amb")
        return r.lost is not None or r.__dict__.get("id_unproven") is not None or (a is not None and
                                                                                    self.t - a[0] <= 5.0)

    def joint_group(self, r):
        """(e25, fix 2; e22's open item) The unresolved robots and the steady sightings no resolved robot stands on.
        Returns (robots, spots) when r is one of two or more unresolved robots and there are exactly as many unclaimed
        steady sightings as unresolved robots; else (None, why)."""
        if self.spots_fn is None:
            return None, "no steady sightings are handed to the run"
        U = [o for o in self.R.values() if self.unresolved(o)]
        if r not in U:
            return None, "it is not unresolved"
        try:
            S = [(float(q[0]), float(q[1])) for q in self.spots_fn()]
        except Exception:  # noqa: BLE001
            return None, "the steady sightings could not be read"
        noise = 2.45 * max(0.3, self.trust[r.name].cam_sd or 1.0)
        S = self.spots_unclaimed(S, U, noise)
        if len(U) == 1:
            # the only unresolved robot: any steady sighting nobody else stands on may be it (its check drive shows
            # which: Nick 4 Dec, D1's fallback where there is no identity light)
            return ((U, S), "") if S else (None, "no steady sighting that nobody else stands on")
        if len(S) != len(U):
            return None, "%d unresolved robots, %d steady sightings nobody else stands on" % (len(U), len(S))
        return (U, S), ""

    def spots_unclaimed(self, S, U, noise):
        """The steady sightings that no resolved robot stands on: not within a body of a resolved robot's fresh camera
        spot, of its own pose, or of a spot another robot's identity was proven for in the last 10 s (the steady
        sightings are 1.5 s of pictures: a robot named a moment ago is still in them; the hand-move case gave the
        second robot the first one's sighting that way)."""
        out = list(S)
        for o in self.R.values():
            if o.mode in ("out", "gone"):
                continue
            pts = []
            if o not in U:
                if o.cam is not None and self.fresh(o):
                    pts.append((o.cam[1], o.cam[2]))
                if o.own is not None and o.lost is None:
                    pts.append((o.own[1], o.own[2]))
            pr = o.__dict__.get("id_proof")
            if pr is not None and self.t - pr[0] <= 10.0 and o.lost is None:
                pts.append((pr[1], pr[2]))
            for q0 in pts:
                out = [q for q in out if math.hypot(q[0] - q0[0], q[1] - q0[1]) > BODY + noise]
        return out

    def absent_watch(self):
        """(e25, D1; found by the hand-move case, seed 2: two robots carried while they stood were believed where they
        had been for 10-16 s, "fresh" because a standing robot's last fix holds) Twice a second: a robot the run
        believes STANDS somewhere the cameras show no robot, while a steady sighting stands where the run has nobody,
        was moved (or was never there): its pose is not believed until it has proven who it is. Needs both halves of
        the evidence, so a robot standing unseen on a dark patch with no stray sighting anywhere keeps its fix (e13)."""
        if not (POSE_SET_GUARD and JOINT_ID) or self.spots_fn is None or self.pair_job is not None:
            return
        try:
            S = [(float(q[0]), float(q[1])) for q in self.spots_fn()]
        except Exception:  # noqa: BLE001
            return
        if not S:
            return
        first = next(iter(self.R.values()))
        noise = 2.45 * max(0.3, self.trust[first.name].cam_sd or 1.0)
        free = self.spots_unclaimed(S, [o for o in self.R.values() if self.unresolved(o)], noise)
        if not free:
            return
        for r in self.R.values():
            if r.lost is not None or r.own is None or self.unresolved(r) or r.silent or r.mode in ("out", "gone",
                                                                                                    "start"):
                r.absent_since = None
                continue
            if any(math.hypot(q[0] - r.own[1], q[1] - r.own[2]) <= BODY + noise for q in S):
                r.absent_since = None
                continue
            a0 = r.__dict__.get("absent_since")
            if a0 is None or math.hypot(r.own[1] - a0[1], r.own[2] - a0[2]) > HALF:
                # (re)start: it must stay within half a body of one place for the whole wait, or a steady sighting
                # of it could not exist anyway (a driving robot has none)
                r.absent_since = (self.t, r.own[1], r.own[2])
            elif self.t - a0[0] >= self.rescue_dwell(r):       # the camera's answer time, the fleet's (derived)
                r.absent_since = None
                self.counts["absent_unproven"] = self.counts.get("absent_unproven", 0) + 1
                self.event(r, "not where it stood", "the cameras show no robot at %.0f, %.0f where %s is believed to "
                           "stand, and a robot nobody is believed to be at %.0f, %.0f: it was moved; it proves who it "
                           "is first" % (r.own[1], r.own[2], r.name, free[0][0], free[0][1]))
                self.id_prove(r, "no robot is seen where it stood, and one is seen where nobody is believed to be")

    def joint_step(self, r):
        """(e25, fix 2 and D2) One step of the joint resolution, the ladder's first rung for an unresolved robot:
          1. the assignment of the sightings to the robots' own poses that is shortest in total; when it beats every
             other assignment by a body width (BODY), every robot is given its sighting;
          2. else its identity light (firmware e25): the lit spot is that robot, no motion; the last robot left takes
             the last sighting;
          3. else (older firmware, or the light not seen) the pair is parted: pair_part.
        Returns the rung's words, or None (nothing to do jointly: the ladder's own rungs)."""
        g, why = self.joint_group(r)
        if g is None:
            if r.__dict__.get("joint_why") != why:
                r.joint_why = why
                if self.unresolved(r) and "only" not in why and "not unresolved" not in why:
                    self.rescue_skip(r, "no joint assignment: " + why)
            return None
        U, S = g
        if len(U) == 1 and not (r.__dict__.get("joint_left") and len(S) == 1):
            if self.light_can(r) and self.t - r.__dict__.get("light_last", -1e9) > 2.0 * self.rescue_dwell(r) + 3.0 \
                    and self.light_ask(r, "which of %d steady sightings it is" % len(S)):
                return "j: its identity light asked (which of %d steady sightings it is)" % len(S)
            return self.pair_part(r, U, S) if PAIR_PART else None
        if len(U) == 1:
            r.joint_left = None
            self.counts["joint_last"] = self.counts.get("joint_last", 0) + 1
            self.id_proven(r, self.t - self.fix_delay(r), S[0][0], S[0][1], "joint assignment (the last robot and the "
                           "last sighting)")
            return "j: the last unresolved robot takes the last steady sighting"
        import itertools as _it
        costs = []
        for perm in _it.permutations(range(len(S))):
            costs.append((sum(math.hypot(S[k][0] - u.own[1], S[k][1] - u.own[2]) for u, k in zip(U, perm)), perm))
        costs.sort()
        # the shortest assignment is evidence only while the robots' own poses are: none of them under an identity
        # check (a hand move, a refused pose set), their own poses a body apart (two 9.5 cm bodies cannot be 1 cm
        # apart: 4 Dec), and each sighting within its robot's own error shape (a robot carried 50 cm is not where its
        # wheels left it: the hand-move case named both robots WRONG on distance alone, before this rule)
        noise_ = 2.45 * max(0.3, self.trust[r.name].cam_sd or 1.0)
        sound = all(u.__dict__.get("id_unproven") is None for u in U) and all(
            math.hypot(a_.own[1] - b_.own[1], a_.own[2] - b_.own[2]) >= BODY - noise_
            for i_, a_ in enumerate(U) for b_ in U[i_ + 1:])
        if sound:
            for u, k in zip(U, costs[0][1]):
                dx, dy = S[k][0] - u.own[1], S[k][1] - u.own[2]
                dd = math.hypot(dx, dy)
                reach = (u.shape.support(dx / dd, dy / dd) if dd > 1e-6 else u.shape.extent()) if SHAPE else self.unc(u)
                if dd > reach + noise_:
                    sound = False
                    break
        if sound and costs[1][0] - costs[0][0] >= BODY:
            self.counts["joint_assigned"] = self.counts.get("joint_assigned", 0) + 1
            for u, k in zip(U, costs[0][1]):
                self.id_proven(u, self.t - self.fix_delay(u), S[k][0], S[k][1], "joint assignment")
            return "j: %d sightings assigned to %s together (clear by %.0f cm, a body is %.1f)" % (
                len(S), ", ".join(u.name for u in U), costs[1][0] - costs[0][0], BODY)
        # unclear: a physical proof. The light first (no motion)
        for u in [r] + [o for o in U if o is not r]:
            if self.light_can(u) and self.t - u.__dict__.get("light_last", -1e9) > 2.0 * self.rescue_dwell(u) + 3.0:
                if self.light_ask(u, "the joint assignment is not clear by a body width (%.0f cm)" % (
                        costs[1][0] - costs[0][0])):
                    for o in U:
                        o.joint_left = True
                    return "j: %s's identity light asked (the assignment is not clear by a body width)" % u.name
        if PAIR_PART:
            return self.pair_part(r, U, S)
        return None

    def pair_part(self, r, U, S):
        """(e25, Nick 4 Dec, D2) Touching or ambiguous robots with no light to ask: ONE robot drives straight away,
        slowly, and the others stand; the sighting that moves as its wheels did is that robot, and with two robots the
        other sighting is the other robot. Who moves and which way: nobody knows which sighting is which robot, so each
        robot's straight drive (forward, or backward) is tried from EVERY sighting, and the one with the most room in
        its worst case goes: room to the edge (less half a body, the camera's noise and its stop) and never toward
        another sighting's body. Its length: what parts two bodies for the camera (PART_CM between middles), never more
        than that worst-case room, and at least what the camera can see move (ID_MOVE_CM)."""
        if self.pair_job is not None:
            return None
        noise = 2.45 * max(0.3, self.trust[r.name].cam_sd or 1.0)
        dmin = min([math.dist(a, b) for i, a in enumerate(S) for b in S[i + 1:]] or [12.0])
        want = max(ID_MOVE_CM + 1.0, (_TL.PART_CM + 2.0 - dmin) if len(U) > 1 else self.rescue_ob_cm(r))
        best = None
        tried = self.__dict__.setdefault("pair_tried", {})
        # (e25b, F15) the heading-doubt cone for the single robot's identity drive (a robot alone with its sightings:
        # the carried robot of the audit). Applied to a pair too it chose shorter, other drives in the hand-move case
        # (pair_hand seed 8: 4 pose sets onto another body against 0); a pair keeps e25's room along its heading
        cone_on = ID_DRIVE_CONE and len(U) == 1
        for u in U:
            if u.move is not None or u.silent or u.own is None:
                continue
            if TILT_FIRST and (getattr(u, "tilted", False) or u.__dict__.get("recover") is not None or
                               self.low_end(u) is not None):
                continue                    # (e25b, F15) a hung robot's tilt recovery moves it, never an identity drive
            h = self.heading(u)
            fr = u.__dict__.get("front_now")
            hd_ = math.radians(min(60.0, max(RESCUE_WIGGLE_DEG, 2.0 * self.head_sd(u))))
            tan_hd = math.tan(hd_)
            for rev in (False, True):
                sg = -1.0 if rev else 1.0
                ux, uy = sg * math.cos(math.radians(h)), sg * math.sin(math.radians(h))
                if self.id_drive_refused(u, rev):
                    continue                # (e25b, F15) this very drive was refused for tilt here: not sent again
                room = 1e9
                cone_ = 1e9
                # the other robot, by its OWN front sensor: something right ahead (within the pair's distance) is the
                # robot it touches, so backward is away from it. Forward: only where every sighting's body is out of
                # the drive's cone, and no further than its front sensor reads free
                ahead = fr is not None and fr < dmin
                for s_ in S:
                    room = min(room, self.ray_room(s_, ux, uy) - HALF - noise - SR.stop_cm(3.0))
                    if cone_on:
                        cone_ = min(cone_, self.cone_room(u, s_, h + (180.0 if rev else 0.0), hd_, noise) - HALF -
                                    noise - SR.stop_cm(3.0))
                    if rev and ahead:
                        continue
                    # (forward is never allowed on the front sensor alone: it reads a narrow cone, and a robot beside
                    # its nose is not in it: pair_touch seed 3 drove into the other's flank that way)
                    for o_ in S:
                        if o_ is s_:
                            continue
                        ax, ay = o_[0] - s_[0], o_[1] - s_[1]
                        along = ax * ux + ay * uy
                        across = abs(-ax * uy + ay * ux)
                        # no front reading to go by: its own heading may be off (2 of its heading's sds, at least the
                        # wiggle's 20 deg): the drive's cone, not its line, must miss every other sighting's body
                        if along > 0 and across - along * tan_hd < BODY + noise:
                            room = min(room, (along - BODY - noise) * math.cos(hd_))
                        elif along <= 0 and math.hypot(ax, ay) < BODY + noise + 2.0 and -along < math.hypot(ax, ay) * \
                                math.sin(hd_):
                            room = min(room, 0.0)
                if not rev and fr is not None:
                    room = min(room, fr - 8.0)                          # its own front sensor: free this far ahead
                # (e25b, F15) the edge's room over its whole heading-doubt cone limits the length; the choice among the
                # drives that have their full length is made as e25 made it (by the room along its heading), so away
                # from the edges nothing changes (the first version ranked by the cone's room too, and the hand-move
                # case chose other movers: 1 of 8 seeds passed)
                L = min(want, room, cone_)
                if L < ID_MOVE_CM:
                    continue
                n_tr = tried.get((u.name, rev), 0)
                key = (-n_tr, L, room, 0 if rev else 1) if cone_on else (-n_tr, room, 0 if rev else 1)
                if best is None or key > best[0]:
                    best = (key, u, rev, L, ux, uy, h, room)
        if best is None:
            self.rescue_skip(r, "the pair cannot be parted yet: no straight drive of %.0f cm has room from every "
                             "sighting" % ID_MOVE_CM)
            return None
        _, u, rev, L, ux, uy, h, room = best
        tried[(u.name, rev)] = tried.get((u.name, rev), 0) + 1
        x, y = u.own[1], u.own[2]
        ex, ey = x + L * ux, y + L * uy
        mv = dict(kind="rescue pair part", cell=None, turn=0.0, L=L, v=3.0, t0=self.t, p0=(x, y), h0=h, h1=h,
                  end=(ex, ey), phase="turn", n=u.n_moves + 1, drive_id=None, turn_id=None, t_drive=None, adj_scale=1.0,
                  rev=rev)
        mv["drive_id"] = self.send_step(u, "fs %%d D %.2f %.2f %.2f %.2f %.2f %.2f %d -" % (x, y, ex, ey, h, 3.0,
                                                                                      1 if rev else 0))
        u.move, u.mode, u.queue = mv, "move", []
        u.traj = Traj.stand(self.t, x, y, m=self.margin0(u) + L)
        u.n_moves += 1
        self.pump(u)
        dur = L / 3.0 + 1.0 + 2.0 * self.fix_delay(u)
        self.pair_job = dict(mover=u.name, names=[o.name for o in U], S0=list(S), L=L, d=(ux, uy), t0=self.t,
                             until=self.t + dur, rev=rev, hd=hd_)
        for o in U:
            o.id_hold_until = max(o.__dict__.get("id_hold_until", -1e9), self.t + dur)     # the others stand, watched
            o.rescue_still = None
        self.id_watch_until = max(self.__dict__.get("id_watch_until", -1e9), self.t + dur)
        self.counts["pair_parts"] = self.counts.get("pair_parts", 0) + 1
        if len(U) == 1:
            self.event(u, "identity drive", "which of %d steady camera sightings it is: it drives straight %s %.1f cm "
                       "at 3 cm/s (room %.0f cm from every one of them); the sighting that moves is %s" % (
                           len(S), "backward" if rev else "forward", L, room, u.name))
        else:
            self.event(u, "pair parted", "%s cannot be told apart by the camera: %s drives straight %s %.1f cm at 3 "
                       "cm/s (room %.0f cm from every sighting), the other%s stand%s; the sighting that moves is %s" % (
                           " and ".join(o.name for o in U), u.name, "backward" if rev else "forward", L, room,
                           "s" if len(U) > 2 else "", "" if len(U) > 2 else "s", u.name))
        return "p: %s drives straight %s %.1f cm so the camera sees which sighting it is" % (
            u.name, "backward" if rev else "forward", L)

    ID_CONE_STEPS = 8        # the cone is checked every (its half-angle / 8): at 60 deg, every 7.5 deg. Derived from the
                             # body: a 7.5 deg miss moves a 7 cm drive's end by 0.9 cm, under the camera's noise. DOE: no

    def cone_room(self, u, s_, h, hd, noise):
        """(e25b, the audit of e25: F15) How far u could drive straight from the sighting s_ before the board's edge,
        over EVERY heading it may really have: its believed heading h +- its heading doubt hd (radians). When s_ lies
        outside u's own error shape (u can only stand there if a hand moved it, and a hand turns a robot too: the
        carried robot set down facing the edge believed 58 deg, truly 180), its heading there is unknown: every
        direction counts. Derived; DOE: no."""
        if u.own is not None:
            dx, dy = s_[0] - u.own[1], s_[1] - u.own[2]
            dd = math.hypot(dx, dy)
            reach = (u.shape.support(dx / dd, dy / dd) if dd > 1e-6 else u.shape.extent()) if SHAPE else self.unc(u)
            if dd > reach + noise or (HEADING_UNKNOWN_SAFE and u.lost is not None and dd > REACQUIRE_MAX_CM):
                # its heading there is unknown: the nearest edge any way. (e25b) A lost robot seen further from its own
                # pose than a fix may correct it without proof (REACQUIRE_MAX_CM) was moved by more than its wheels:
                # carry_edge seed 4, whose shape had grown to 44 cm, drove its identity drives on a heading 121 deg off
                return edge_dist(self.rect, *s_)
        n = self.ID_CONE_STEPS
        best = 1e9
        for k in range(-n, n + 1):
            a = math.radians(h) + hd * k / n
            best = min(best, self.ray_room(s_, math.cos(a), math.sin(a)))
        return best

    def id_drive_refused(self, u, rev):
        """(e25b, F15) Was this identity drive (u, forward / backward) refused by u's firmware for tilt, from where its
        own pose stands now (within one drive's length and the wiggle's angle)? Then it is a failed try, never re-sent:
        on 4 Dec's firmware a hung robot refuses every forward drive, and e25 re-sent the same 7 cm every 6 s."""
        if not ID_DRIVE_REFUSED or u.own is None:
            return False
        for (rv, x, y, h, L) in u.__dict__.get("id_refused_drives", []):
            if rv == rev and math.hypot(u.own[1] - x, u.own[2] - y) <= L + ID_MOVE_CM and \
                    abs(wrap180(u.own[3] - h)) <= RESCUE_WIGGLE_DEG:
                return True
        return False

    def ray_room(self, p, ux, uy):
        """How far a point at p can go along (ux, uy) before the board's edge (cm)."""
        x0, y0, x1, y1 = self.rect[:4]
        best = 1e9
        if ux > 1e-9:
            best = min(best, (x1 - p[0]) / ux)
        elif ux < -1e-9:
            best = min(best, (x0 - p[0]) / ux)
        if uy > 1e-9:
            best = min(best, (y1 - p[1]) / uy)
        elif uy < -1e-9:
            best = min(best, (y0 - p[1]) / uy)
        return max(0.0, best)

    def pair_watch(self):
        """(e25, D2) Every tick while a pair is being parted: once the mover's drive is over and the camera has
        answered, the sighting that moved along its drive (at least ID_MOVE_CM and half the length driven, within the
        motion signature's tolerance of its direction) is the mover; with two robots the sighting that stayed is the
        other one. Nothing moved (its wheels slipped, it was blocked): said, and the next try takes another drive."""
        J = self.pair_job
        if J is None or self.t < J["until"]:
            return
        self.pair_job = None
        u = self.R[J["mover"]]
        try:
            S1 = [(float(q[0]), float(q[1])) for q in self.spots_fn()]
        except Exception:  # noqa: BLE001
            S1 = []
        noise = 2.45 * max(0.3, self.trust[u.name].cam_sd or 1.0)
        tol = max(noise * math.sqrt(2.0), ID_TOL_SHARE * J["L"])
        # the robots that were resolved all along roam meanwhile: their sightings are not the pair's
        S1 = self.spots_unclaimed(S1, [self.R[n] for n in J["names"]], noise)
        near = noise * math.sqrt(2.0) + 1.0
        gone = [s0 for s0 in J["S0"] if not any(math.dist(s0, s1) <= near for s1 in S1)]     # left its spot
        new_ = [s1 for s1 in S1 if not any(math.dist(s0, s1) <= near for s0 in J["S0"])]     # a spot not there before
        # it moved about as far as the drive, and along the drive (within its heading's doubt): a sighting that went
        # another way was something else moving
        cos_min = math.cos(min(math.pi / 2.0, J.get("hd", math.radians(RESCUE_WIGGLE_DEG)) + math.atan2(
            noise * math.sqrt(2.0), max(1.0, J["L"]))))
        moved = [(s0, s1) for s0 in gone for s1 in new_
                 if max(ID_MOVE_CM, 0.5 * J["L"]) <= math.dist(s0, s1) <= J["L"] + tol and
                 ((s1[0] - s0[0]) * J["d"][0] + (s1[1] - s0[1]) * J["d"][1]) >= cos_min * math.dist(s0, s1)]
        if len(moved) != 1 or len(gone) != 1:
            self.counts["pair_part_unclear"] = self.counts.get("pair_part_unclear", 0) + 1
            self.log("identity", dict(t=round(self.t, 2), robot=u.name, what="pair part: not told apart",
                                      why="%d sightings left their spot and %d fit its %.1f cm drive (one of each "
                                          "needed): another drive next" % (len(gone), len(moved), J["L"])))
            return
        s0, s1 = moved[0]
        self.counts["pair_part_named"] = self.counts.get("pair_part_named", 0) + 1
        rest = [self.R[n] for n in J["names"] if n != u.name]
        left = [q for q in J["S0"] if q is not s0 and any(math.dist(q, z) <= near for z in S1)]
        self.id_proven(u, self.t - self.fix_delay(u), s1[0], s1[1], "pair parted (the sighting that moved with its "
                       "wheels)")
        # the line it drove IS its heading (the camera saw it): its own heading set from it, where it stands
        h_cam = math.degrees(math.atan2(s1[1] - s0[1], s1[0] - s0[0])) + (180.0 if J["rev"] else 0.0)
        if u.own is not None and math.dist(s0, s1) >= ID_MOVE_CM:
            self.event(u, "heading from its drive", "the camera saw it drive along %.0f deg; its own heading was %.0f"
                       % (wrap180(h_cam), self.heading(u)))
            self.out(u, "fpose %.2f %.2f %.2f 1.0 %.1f" % (u.own[1], u.own[2], wrap180(h_cam), 2.0 * math.degrees(
                math.atan2(noise * math.sqrt(2.0), math.dist(s0, s1)))))
            u.head_unknown = None
            u.turn_since_head = 0.0
        if len(rest) == 1 and len(left) == 1:
            self.id_proven(rest[0], self.t - self.fix_delay(rest[0]), left[0][0], left[0][1],
                           "pair parted (the sighting that stood while %s drove)" % u.name)
        else:
            for o in rest:
                o.joint_left = True

    def id_refused(self, r, why, words):
        """(e22, 2) A correction the identity guard held back: logged (identity.csv), said at most every 10 s."""
        self.counts["id_refused"] = self.counts.get("id_refused", 0) + 1
        self.log("identity", dict(t=round(self.t, 2), robot=r.name, what=why, why=words))
        if self.t - r.__dict__.get("id_said", -1e9) >= 10.0:
            r.id_said = self.t
            self.event(r, "not its sighting", "%s held back: %s" % (why, words))

    # -- (e22, 6) the Pi's speed: planning paced by its measured cost, steering never waits ---------------------------------
    def plan_budget_s(self):
        """(e22, 6) How much of a tick planning may use: the loop's 50 ms less what steering itself took in its slowest 1
        in 100 ticks (measured here, tick by tick; until 100 ticks are measured, half the loop). Derived; DOE: no."""
        bc = self.__dict__.get("budget_c")
        if bc is not None and self.t - bc[0] < 1.0:
            return bc[1]                               # worked out once a second (a sort of 2,000 numbers)
        st = self.__dict__.get("steer_s") or []
        if len(st) < 100:
            b = 0.5 * TICK_S
        else:
            hi = sorted(st)[int(0.99 * (len(st) - 1))] * self.plan_slowdown
            b = max(0.0, TICK_S - hi)
        self.budget_c = (self.t, b)
        return b

    def plan_slot(self, r):
        """(e22, 6) May r plan in this tick? The first plan of a tick always may (no robot starves), and one that waited
        last tick; another only if this tick's time so far plus planning's own measured cost (95th percentile, as slow as
        the Pi with MIRLT_PLAN_SLOWDOWN) stays in the budget. Steering (watch, reflex, adjustments, queue watch, heartbeats)
        never asks: it runs every tick."""
        if not PLAN_BUDGET or r.mode != "idle":
            return True
        if self.plans_tick == 0 or r.__dict__.get("plan_denied"):
            return True
        import time as _tm
        pe = self.__dict__.get("plan_est_c")
        if pe is None or self.t - pe[0] >= 1.0:
            pc = self.__dict__.get("plan_s") or []
            pe = self.plan_est_c = (self.t, sorted(pc)[int(0.95 * (len(pc) - 1))] if len(pc) >= 20 else 0.0)
        est = pe[1]
        if self.tick_t0 is None:
            return True
        used = (self.cpu_clock() - self.tick_t0) * self.plan_slowdown
        ok = used + est * self.plan_slowdown <= self.plan_budget_s()
        if not ok:
            self.counts["plans_deferred"] = self.counts.get("plans_deferred", 0) + 1
        return ok

    def plan_done(self, r, pt0):
        """(e22, 6) A robot's planning part of the tick ran: its cost measured (only when it planned: a move started)."""
        import time as _tm
        r.plan_denied = False
        if pt0 is None:
            return
        d = self.cpu_clock() - pt0
        if r.mode == "move" and d > 0:
            pc = self.__dict__.setdefault("plan_s", [])
            pc.append(d)
            del pc[:-400]
            self.plans_tick += 1

    def tick_done(self):
        """(e22, 6) The tick's steering time (all of it less its plans) for the budget; kept for the timing bench."""
        import time as _tm
        tot = self.cpu_clock() - self.tick_t0
        st = self.__dict__.setdefault("steer_s", [])
        pl = sum((self.__dict__.get("plan_s") or [])[-self.plans_tick:]) if self.plans_tick else 0.0
        st.append(max(0.0, tot - pl))
        del st[:-2000]
        self.tick_t0 = None                            # (e22b) between ticks nothing is deferred
    # -- (e22, Nick 13 Nov 07:03) never wait for a person: the recovery ladder ---------------------------------------------
    def coverage_learn(self):
        """(e22, 1c) The cameras' coverage, learned (not mapped): every half second each robot's square (ES grid,
        COV_CELL_CM) counts one look, and one find when a fix of it was accepted in that half second. Read by
        found_chance_learned."""
        cov = self.__dict__.setdefault("cov", {})
        for r in self.R.values():
            if r.mode in ("out", "gone", "start") or r.silent:
                continue
            p = self.pos(r)
            if p is None:
                continue
            k = (int(p[0] // COV_CELL_CM), int(p[1] // COV_CELL_CM))
            c = cov.setdefault(k, [0, 0])
            c[0] += 1
            if r.lost is None and r.cam is not None and self.t - (r.cam_arr or r.cam[0]) <= 0.5:
                c[1] += 1

    def found_chance_learned(self, x, y):
        """(e22, 1c) found_chance (e20's camera trust) times the learned share of half seconds a robot in that square
        had a fix accepted (Laplace's rule: (finds + 1) / (looks + 2), so an unvisited square counts as an even
        chance)."""
        c = self.__dict__.get("cov", {}).get((int(x // COV_CELL_CM), int(y // COV_CELL_CM)), (0, 0))
        return self.found_chance(x, y) * (c[1] + 1.0) / (c[0] + 2.0)

    def rescue_dwell(self, r):
        """(e22, 1) How long a robot may stand before the ladder moves it: long enough for the camera to answer the last
        thing it did (its fix delay at the 90th percentile, measured, twice: a picture after it stopped and the answer)
        plus the time it takes to be called lost (lost_after: measured gaps). A robot being identified (unaccounted):
        the identity steps first (the id pause: the layer's steady time, one wiggle watched and the fix delay:
        id_pause_s). Derived; DOE: no."""
        fd, la = self.fix_delay(r), self.lost_after(r)
        if DOUBT_BOUND:
            # (e25, fix 5; 4 Dec: Right, with the fewest fixes, waited 138 s between rungs while the others waited 8 s)
            # the camera answers every robot at the same speed: the wait is the FLEET's quickest measured answer, not a
            # lost robot's own long gaps (its gaps are long because it is lost)
            fds = [self.fix_delay(o) for o in self.R.values() if len(o.__dict__.get("fix_ages", [])) >= 5 and
                   o.mode not in ("out", "gone")]
            las = [self.lost_after(o) for o in self.R.values() if o.lost is None and o.cam is not None and
                   self.fresh(o) and o.mode not in ("out", "gone")]
            fd = min([fd] + fds)
            la = min([la] + las)
        d = 2.0 * fd + la
        if self.unaccounted_why(r):
            d = max(d, self.id_pause_s(r))
        return d

    def rescue_free(self, r):
        """(e22, 1) r may be moved by the ladder now: alive, heard, not tilted or recovering (its hang recovery moves it),
        not inside a pause the run itself asked for (an identity watch, a search hold, a heading measurement)."""
        if r.mode in ("out", "gone", "start") or r.silent or self.pos(r) is None or r.own is None:
            return False
        if getattr(r, "tilted", False) or r.__dict__.get("recover") is not None:
            return False
        hd = getattr(r, "held", None)
        if hd and hd.get("kind") == "silent":
            return False
        if r.battery is not None and r.battery <= self.floor:
            return False
        if self.t < r.__dict__.get("id_hold_until", -1e9) or self.t < (r.__dict__.get("search_hold_until") or -1e9):
            return False
        if self.unaccounted_why(r) and self.t < self.__dict__.get("id_watch_until", -1e9):
            if RESCUE_FAIR:
                # (e25, fix 5; 4 Dec: Left's rung every 8-14 s kept the watch open, so Right took ONE rung in its last
                # 2 h 12 min) it queues: the robots ahead of it in the queue step first, then it does
                q = self.__dict__.setdefault("id_queue", [])
                if r.name not in q:
                    q.append(r.name)
                self.rescue_skip(r, "another robot's identity move is being watched (queued, place %d)" % (
                    q.index(r.name) + 1))
            return False             # another robot's identity move is being watched: a moving sighting would confuse it
        hc = r.__dict__.get("hd_confirm")
        if hc is not None and hc.get("stage") == "measure":
            return False
        return True

    def rescue_skip(self, r, why):
        """(e25, fix 10) Why the ladder did not move r this tick: one row in rescue.csv when the reason changes, and at
        most every 30 s while it stays (the 4 Dec run's waits could not be traced: nothing said why)."""
        last = r.__dict__.get("rescue_skip_last")
        if last is not None and last[0] == why and self.t - last[1] < 30.0:
            return
        r.rescue_skip_last = (why, self.t)
        self.counts["rescue_skips"] = self.counts.get("rescue_skips", 0) + 1
        p = self.pos(r)
        self.log("rescue", dict(t=round(self.t, 2), robot=r.name, why=why, rung="-: not stepped", n="",
                                x=round(p[0], 1) if p else "", y=round(p[1], 1) if p else "",
                                lost=int(r.lost is not None), shape_cm="", room_cm=""))

    def rescue_watch(self, r):
        """(e22, 1) Every tick: a robot that has stood (idle, no move, its own pose unchanged) for rescue_dwell, for
        WHATEVER reason (held unsure at an edge, lost at its blind limit with no gaining move, searched for with no room
        to turn, waiting for a hand, a camera not trusted), takes the next rung of the ladder. Nothing waits for a
        person: the old ask-a-person way is MIRLT_SELF_RESCUE=ask."""
        if not SELF_RESCUE:
            return
        if not self.rescue_free(r):
            r.rescue_still = None
            return
        o = r.own
        st = r.__dict__.get("rescue_still")
        if st is None or (STILL_BY_POSE and (math.hypot(o[1] - st[1], o[2] - st[2]) >= ID_MOVE_CM or
                                             abs(wrap180(o[3] - st[3])) >= RESCUE_TURN_DEG)):
            # (e22b) the clock restarts only when its own pose really moved (ID_MOVE_CM, the camera's whole-watch
            # move; or a turn of half the wiggle): moves that were planned and then refused (e22's missing_cam seed
            # 1: a reverse refused every 1.5 s for 300 s) no longer restart it. Fixes that nudge its pose by less
            # than that are not motion either. MIRLT_RESCUE_STILL=idle: e22's first rule (idle ticks only)
            r.rescue_still = (self.t, o[1], o[2], o[3])
            return
        if r.mode != "idle" or r.move is not None:
            if not STILL_BY_POSE:
                r.rescue_still = None
            return
        if self.t - st[0] < self.rescue_dwell(r) or self.t < r.__dict__.get("rescue_next", -1e9):
            return
        if RESCUE_FAIR:
            q = self.__dict__.setdefault("id_queue", [])
            q[:] = [n for n in q if self.R[n].mode not in ("out", "gone") and (self.R[n].lost is not None or
                                                                                 self.unaccounted_why(self.R[n]))]
            if q and q[0] != r.name and self.unaccounted_why(r):
                o_ = self.R[q[0]]
                hd_ = self.__dict__.get("id_queue_head")
                if hd_ is None or hd_[0] != o_.name:
                    hd_ = self.id_queue_head = (o_.name, self.t)
                # the robot ahead keeps its place only while it can take it: standing free, and for one of its own
                # dwells; one that is busy (a search turn, a hold) or let its turn pass goes to the back of the queue
                if o_.mode == "idle" and o_.move is None and self.t - hd_[1] <= self.rescue_dwell(o_) + 2.0:
                    self.rescue_skip(r, "%s has waited longer for its identity move: it steps first" % q[0])
                    return
                q.append(q.pop(0))
                self.id_queue_head = None
            if r.name in q:
                q.remove(r.name)
        self.rescue_step(r, self.edge_stuck_why(r) or self.unaccounted_why(r) or (
            "lost at its blind limit" if r.lost is not None else "stood %.0f s" % (self.t - st[0])))

    def rescue_note(self, r, kind, text):
        """(e22, 1) What was a question or a call for a hand is now a note in the log (notes.csv and the events), never
        a wait: at most one a minute per robot and kind."""
        nt = r.__dict__.setdefault("notes_t", {})
        if self.t - nt.get(kind, -1e9) < NEED_HAND_SAY_S:
            return
        nt[kind] = self.t
        self.counts["notes"] = self.counts.get("notes", 0) + 1
        self.log("notes", dict(t=round(self.t, 2), robot=r.name, kind=kind, text=text))
        self.event(r, "note", "%s (no action needed: it recovers by itself)" % text)

    def rescue_step(self, r, why):
        """(e22, 1; Nick 13 Nov 07:03: "There should always be a way it can move away from the edge, find itself and
        resume running") One rung of the ladder; called again after rescue_dwell while it still stands, for ever:
          a. its heading unknown: a short out-and-back inward the camera sees (its heading from motion, the layer's
             naming; tracking_layer and e20's motion heading), else a turn on the spot (a turn never moves its middle);
          b. a straight move that GAINS room for its shape (gain_move: inward gains d of margin while the shape grows
             only by its measured cone, so once the heading is known such a move exists);
          c. none gains: the move that keeps its room (never worse if not found) toward the ground where the cameras find
             robots best (found_chance_learned, learned from this run's own fixes and e20's trust map);
          d. none of those fits (others in the way, no room): a turn on the spot, 90 deg, or a small wiggle where its
             corners could swing over an edge; then a again after the dwell.
        Resume: a fix accepted (found) or a move that fits the plan ends it (the run's own stages take over)."""
        p, h = self.pos(r), self.heading(r)
        rs = r.__dict__.get("rescue")
        if rs is None or self.t - rs.get("t_last", -1e9) > 4.0 * self.rescue_dwell(r) + 10.0:
            rs = r.rescue = dict(t0=self.t, n=0, rungs={})
            self.counts["rescues"] = self.counts.get("rescues", 0) + 1
        rs["n"] += 1
        rs["t_last"] = self.t
        r.rescue_next = self.t + 0.5
        r.rescue_still = None
        if r.__dict__.get("unsure") is not None:
            r.busy_until = self.t
        rung = None
        if JOINT_ID and self.unresolved(r):
            rung = self.joint_step(r)             # (e25, fix 2) the unresolved robots and their sightings, together
        if rung is None and r.lost is not None and self.light_can(r) and \
                self.t - r.__dict__.get("light_last", -1e9) > 2.0 * self.rescue_dwell(r) + 3.0:
            if self.light_ask(r, why):           # (e25, D1) a lost robot's light: named with no motion, every other rung
                rung = "l: its identity light asked (the camera finds the spot whose lights go steady)"
        hd_unknown = bool(r.__dict__.get("head_unknown")) or self.heading_doubt(r) is not None
        if rung is None and RESCUE_EDGE and not hd_unknown and \
                r.__dict__.get("walk_cm", 0.0) >= 2.45 * (self.trust[r.name].cam_sd or 1.0):
            rung = self.rescue_unwalk(r, p, h)       # (e28, 3) its rescue moves walked it toward a side: back first
        if rung is not None:
            pass
        elif hd_unknown:
            # the layer's inward-only drive found no direction (its heading is the unknown): straight out and back along
            # whatever its heading is, only as far as its shape's room in EVERY direction allows (never worse anywhere),
            # and at least what the camera can see move (ID_MOVE_CM)
            L = min(self.rescue_ob_cm(r), self.shape_room(r, p, 3.0) if SHAPE else
                    edge_dist(self.rect, *p) - self.unc(r) - HALF - SR.stop_cm(3.0))
            near = min([math.dist(p, self.pos(o)) - 2 * HALF - REFLEX_GAP - (o.shape.extent() if SHAPE else self.unc(o))
                        for o in self.others(r) if self.pos(o) is not None] or [1e9])
            L = min(L, near)
            if L >= ID_MOVE_CM and r.own is not None:
                x, y, hh = r.own[1], r.own[2], r.own[3]
                ex, ey = x + L * math.cos(math.radians(hh)), y + L * math.sin(math.radians(hh))
                mv = dict(kind="rescue out-and-back", cell=None, turn=0.0, L=0.0, v=3.0, t0=self.t, p0=p, h0=h, h1=h,
                          end=p, phase="drive", n=r.n_moves + 1, drive_id=None, turn_id=None, t_drive=None,
                          adj_scale=1.0, rev=False, ob_L=L)
                mv["turn_id"] = self.send_step(r, "fs %%d D %.2f %.2f %.2f %.2f %.2f %.2f 0 -" % (x, y, ex, ey, hh, 3.0))
                mv["drive_id"] = self.send_step(r, "fs %%d D %.2f %.2f %.2f %.2f %.2f %.2f 1 -" % (ex, ey, x, y, hh, 3.0))
                r.move, r.mode = mv, "move"
                r.traj = Traj.stand(self.t, *p, m=self.margin0(r) + L)
                r.n_moves += 1
                self.pump(r)
                rung = "a: out %.1f cm and back along its own heading (its shape has that room every way)" % L
        if rung is None and not hd_unknown:
            g = self.rescue_move(r, p, h)
            if g is not None:
                self.rescue_send(r, p, h, g, why)
                rung = g["rung"]
        if rung is None and not hd_unknown:
            rung = self.rescue_probe(r, p, h)
        if rung is None and BOX_ASK:
            self.ask_way_out(r, p)                     # (e22c) boxed in: the robots in its way out are asked to clear
        if rung is None and EDGE_NO_SPOT_TURN and self.corner_can_reach(r):
            rung = self.rescue_nudge(r, p, h, rs)       # (e25, fix 4) straight, never a turn, where a corner can reach
        if rung is None:
            turn_ok = self.can_turn_here(r) or (SHAPE and self.shape_room(r, p, None) >= 0.0)
            deg = 90.0 if turn_ok else RESCUE_WIGGLE_DEG * (1 if rs["n"] % 2 else -1)
            mv = dict(kind="rescue turn", cell=None, turn=deg, L=0.0, v=5.0, t0=self.t, p0=p, h0=h, h1=wrap180(h + deg),
                      end=p, phase="turn", n=r.n_moves + 1, drive_id=None, turn_id=None, t_drive=None)
            mv["turn_id"] = self.send_step(r, "fs %%d T %.2f -" % wrap180(h + deg))
            r.move, r.mode = mv, "move"
            r.traj = Traj.stand(self.t, *p, m=self.margin0(r))
            r.n_moves += 1
            self.pump(r)
            rung = "d: turn on the spot %.0f deg" % deg if turn_ok else "d: wiggle %.0f deg (no room to turn)" % deg
        rs["rungs"][rung.split(":")[0]] = rs["rungs"].get(rung.split(":")[0], 0) + 1
        self.counts["rescue_" + rung[0]] = self.counts.get("rescue_" + rung[0], 0) + 1
        self.log("rescue", dict(t=round(self.t, 2), robot=r.name, why=why, rung=rung, n=rs["n"],
                                x=round(p[0], 1), y=round(p[1], 1), lost=int(r.lost is not None),
                                shape_cm=round(r.shape.extent(), 1) if SHAPE else "",
                                room_cm=round(self.shape_room(r, p, 5.0), 1) if SHAPE else ""))
        self.why_zero(r, "self-rescue: " + rung)
        self.rescue_note(r, "self-rescue", "%s: %s (self-rescue step %d)" % (why, rung, rs["n"]))
        return rung

    def estimates(self, r):
        """(e28, 3) Every place the run holds for r: its planner position, its own pose, the camera's last accepted spot
        when fresh, and the camera's newest sighting when it differs (alt_spot)."""
        pts = [self.pos(r)]
        if r.own is not None:
            pts.append((r.own[1], r.own[2]))
        if r.cam is not None and r.lost is None and self.fresh(r):
            pts.append((r.cam[1], r.cam[2]))
        if EDGE_WORSE or RESCUE_EDGE:
            q = self.alt_spot(r)
            if q is not None:
                pts.append(q)
        return [q for q in pts if q is not None]

    def rescue_margin(self, r):
        """(e28, 3) The band in which a rescue move may not end nearer a side: the derived clearance at a stop with its
        doubt (need_cm, stops), the same rule a planned move keeps."""
        return self.need_cm(r, None, True)

    def rescue_loss(self, r, dx, dy):
        """(e28, 3) How much nearer the nearest side a straight displacement (dx, dy) would end, at the WORST of r's
        estimates that is within the margin (0.0 or less: none ends nearer; estimates outside the band do not count)."""
        m = self.rescue_margin(r)
        worst = -1e9
        for q in self.estimates(r):
            e0 = edge_dist(self.rect, *q)
            if e0 >= m + math.hypot(dx, dy):
                continue
            worst = max(worst, e0 - edge_dist(self.rect, q[0] + dx, q[1] + dy))
        return worst

    def rescue_walk(self, r, mv):
        """(e28, 3; 5 Dec 15:13-15:21: Right's out-and-backs each 'done' within 1 cm, yet its middle walked 10 cm -> -0.5 cm
        off the bottom side) After an out-and-back or rescue step ends within the margin, the camera's spot before
        against after: the walk toward the nearest side adds up (r.walk_cm); once it is over the camera's noise, the next
        rescue move is a straight step back inward by that much (rescue_nudge), and out-and-backs wait for it."""
        if not RESCUE_EDGE or r.cam is None or not self.fresh(r) or not r.cam_hist:
            return
        before = [q for q in r.cam_hist if q[0] <= mv.get("t0", self.t)]
        if not before:
            return
        q0 = before[-1]
        e0, e1 = edge_dist(self.rect, q0[1], q0[2]), edge_dist(self.rect, r.cam[1], r.cam[2])
        if e0 >= self.rescue_margin(r) + CREEP_MAX_CM:
            r.walk_cm = 0.0
            return
        r.walk_cm = max(0.0, r.__dict__.get("walk_cm", 0.0) + (e0 - e1))
        self.log("rescue", dict(t=round(self.t, 2), robot=r.name, why="walk check", rung="%s: %.1f -> %.1f cm from the "
                                "side (walked %.1f cm in all)" % (mv.get("kind"), e0, e1, r.walk_cm), n="",
                                x=round(r.cam[1], 1), y=round(r.cam[2], 1), lost=int(r.lost is not None), shape_cm="",
                                room_cm=""))

    def corner_can_reach(self, r):
        """(e25, fix 4; 4 Dec 06:39:58: the ninth turn on the spot in 3 minutes, 8.6 cm from the edge by the camera with
        its own pose 3-8 cm away, put Center's tail over) Could a corner reach the edge if r turned on the spot here?
        The nearest edge by EVERY position the run holds for it (the camera's last accepted spot, its own pose, the
        fused one), less the camera's noise (a lost robot: less its error shape's reach), is under the derived turning
        clearance (half diagonal + the camera's edge bias). Derived; DOE: no."""
        pts = [self.pos(r)]
        if r.own is not None:
            pts.append((r.own[1], r.own[2]))
        if r.cam is not None:
            pts.append((r.cam[1], r.cam[2]))
        if RESCUE_EDGE:
            q_ = self.alt_spot(r)                  # (e28, 3) the camera's newest sighting too (5 Dec: Right's search
            if q_ is not None:                     # turns were sent from a belief 22 cm in; the camera had it at 7 cm)
                pts.append(q_)
        pts = [q for q in pts if q is not None]
        if not pts:
            return True
        e = min(edge_dist(self.rect, *q) for q in pts)
        doubt = 2.45 * (self.trust[r.name].cam_sd or 1.0) if r.lost is None else max(r.bubble, r.shape.extent() if SHAPE
                                                                                   else 0.0)
        return e < SR.clearance_cm(doubt, None, self.tracking, False, None)

    def corner_near(self, r):
        """(e28, 3) Could a corner reach a side if r turned on the spot, at ANY of its estimates (estimates: belief, own
        pose, the camera's accepted and newest spots), each with the camera's own noise only (a lost robot's whole bubble
        would forbid every turn and leave it standing)? The derived turning clearance, as corner_can_reach."""
        e = min([edge_dist(self.rect, *q) for q in self.estimates(r)] or [0.0])
        return e < SR.clearance_cm(2.45 * (self.trust[r.name].cam_sd or 1.0), None, self.tracking, False, None)

    def rescue_nudge(self, r, p, h, rs):
        """(e25, fix 4) The ladder's last rung where a corner can reach the edge: a straight move, never a turn.
          1. the direction BOTH the camera and its own pose call inward (a lost robot: its own pose alone), forward
             first (its own edge guard watches the nose), as far as takes its corners clear of the edge, RESCUE_NUDGE_CM
             at least and never more than GAIN_L_CM's longest;
          2. neither way is inward by both (it stands along the edge): RESCUE_NUDGE_CM out and back along its heading
             (its distance from the edge does not change), so the camera still sees it move.
        Returns the rung's words (None: another robot's body is in the way of both: the old wiggle then)."""
        own = (r.own[1], r.own[2]) if r.own is not None else None
        cam = (r.cam[1], r.cam[2]) if (r.cam is not None and r.lost is None and self.fresh(r)) else None
        hr = math.radians(h)
        e0 = edge_dist(self.rect, *p)
        want = SR.clearance_cm(2.45 * (self.trust[r.name].cam_sd or 1.0), None, self.tracking, False, None) - e0 + 1.0
        L = max(RESCUE_NUDGE_CM, min(max(self.GAIN_L_CM), want))
        for rev in (False, True):
            if r.lost is not None or cam is None:
                # a robot the camera does not have: no net travel on a guess. It stays by where it was last seen (its
                # best guess of being found, and every cm driven blind widens its doubt): the out-and-back below
                break
            ok = self.inward_ok(own, cam, h, rev, r)
            if not ok:
                continue
            sg = -1.0 if rev else 1.0
            Lr = L if r.lost is None else RESCUE_NUDGE_CM       # lost: the shortest step (its pose is a guess)
            ex, ey = p[0] + sg * Lr * math.cos(hr), p[1] + sg * Lr * math.sin(hr)
            if edge_dist(self.rect, ex, ey) < e0:
                continue
            if RESCUE_EDGE and self.rescue_loss(r, ex - p[0], ey - p[1]) > 0.0:
                continue                         # (e28, 3) nearer a side at one of its estimates
            tr = Traj.move(self.t + 0.2, p, h if not rev else wrap180(h + 180.0), 0.0, Lr, 3.0,
                           m0=self.margin0(r, iso_only=True))
            if any(clearance_profile(tr, o.traj, now=self.t)[-1] < REFLEX_CC for o in self.others(r)):
                continue
            mv = dict(kind="rescue step", cell=None, turn=0.0, L=Lr, v=3.0, t0=self.t, p0=p, h0=h, h1=h, end=(ex, ey),
                      phase="turn", n=r.n_moves + 1, drive_id=None, turn_id=None, t_drive=None, adj_scale=1.0, rev=rev)
            mv["drive_id"] = self.send_step(r, "fs %%d D %.2f %.2f %.2f %.2f %.2f %.2f %d -" % (
                p[0], p[1], ex, ey, h, 3.0, 1 if rev else 0))
            r.move, r.traj, r.mode, r.queue = mv, tr, "move", []
            r.n_moves += 1
            self.pump(r)
            self.counts["rescue_nudges"] = self.counts.get("rescue_nudges", 0) + 1
            return "e: %.0f cm straight %s, inward by %s (no turn: a corner could reach the edge)" % (
                Lr, "back" if rev else "forward", "the camera and its own pose" if (r.lost is None and cam is not None)
                else "its own pose")
        if any(self.pos(o) is not None and math.dist(self.pos(o), p) < 2 * HALF + RESCUE_NUDGE_CM + REFLEX_GAP
               for o in self.others(r)):
            return None
        Lr = RESCUE_NUDGE_CM
        ex, ey = p[0] + Lr * math.cos(hr), p[1] + Lr * math.sin(hr)
        sg = 1.0
        if RESCUE_EDGE:
            # (e28, 3) the out leg that does not end nearer a side at ANY of its estimates (belief, own, camera)
            lf = self.rescue_loss(r, Lr * math.cos(hr), Lr * math.sin(hr))
            lb = self.rescue_loss(r, -Lr * math.cos(hr), -Lr * math.sin(hr))
            if min(lf, lb) > RESCUE_LOSS_CM:
                self.counts["rescue_edge_refused"] = self.counts.get("rescue_edge_refused", 0) + 1
                return None
            if lb < lf:
                sg, ex, ey = -1.0, p[0] - Lr * math.cos(hr), p[1] - Lr * math.sin(hr)
        elif edge_dist(self.rect, ex, ey) < e0 - 0.3:
            sg, ex, ey = -1.0, p[0] - Lr * math.cos(hr), p[1] - Lr * math.sin(hr)     # the end that is not nearer the edge
        mv = dict(kind="rescue out-and-back", cell=None, turn=0.0, L=0.0, v=3.0, t0=self.t, p0=p, h0=h, h1=h, end=p,
                  phase="drive", n=r.n_moves + 1, drive_id=None, turn_id=None, t_drive=None, adj_scale=1.0, rev=False,
                  ob_L=Lr)
        mv["turn_id"] = self.send_step(r, "fs %%d D %.2f %.2f %.2f %.2f %.2f %.2f %d -" % (p[0], p[1], ex, ey, h, 3.0,
                                                                                      0 if sg > 0 else 1))
        mv["drive_id"] = self.send_step(r, "fs %%d D %.2f %.2f %.2f %.2f %.2f %.2f %d -" % (ex, ey, p[0], p[1], h, 3.0,
                                                                                       1 if sg > 0 else 0))
        r.move, r.mode = mv, "move"
        r.traj = Traj.stand(self.t, *p, m=self.margin0(r) + Lr)
        r.n_moves += 1
        self.pump(r)
        self.counts["rescue_nudges"] = self.counts.get("rescue_nudges", 0) + 1
        return "e: %.0f cm out and back along its heading (no turn: a corner could reach the edge; neither way is " \
            "inward by both)" % Lr

    def rescue_unwalk(self, r, p, h):
        """(e28, 3) Its last rescue moves walked it r.walk_cm toward a side (the camera's spot before and after): a
        straight step along its heading, forward or back, whichever gains the most at the worst of its estimates, by
        that much plus the camera's noise. None: no way gains (along a corner's diagonal), the ladder goes on."""
        sg_ = self.trust[r.name].cam_sd or 1.0
        L = max(RESCUE_NUDGE_CM, r.walk_cm + 2.45 * sg_)
        hr = math.radians(h)
        best = None
        for rev in (False, True):
            k = -1.0 if rev else 1.0
            loss = self.rescue_loss(r, k * L * math.cos(hr), k * L * math.sin(hr))
            if best is None or loss < best[0]:
                best = (loss, rev)
        if best is None or best[0] >= -0.5 * r.walk_cm:
            return None
        rev = best[1]
        k = -1.0 if rev else 1.0
        ex, ey = p[0] + k * L * math.cos(hr), p[1] + k * L * math.sin(hr)
        tr = Traj.move(self.t + 0.2, p, h if not rev else wrap180(h + 180.0), 0.0, L, 3.0,
                       m0=self.margin0(r, iso_only=True))
        if any(clearance_profile(tr, o.traj, now=self.t)[-1] < REFLEX_CC for o in self.others(r)):
            return None
        mv = dict(kind="rescue step", cell=None, turn=0.0, L=L, v=3.0, t0=self.t, p0=p, h0=h, h1=h, end=(ex, ey),
                  phase="turn", n=r.n_moves + 1, drive_id=None, turn_id=None, t_drive=None, adj_scale=1.0, rev=rev)
        mv["drive_id"] = self.send_step(r, "fs %%d D %.2f %.2f %.2f %.2f %.2f %.2f %d -" % (
            p[0], p[1], ex, ey, h, 3.0, 1 if rev else 0))
        r.move, r.traj, r.mode, r.queue = mv, tr, "move", []
        r.n_moves += 1
        walked = r.walk_cm
        r.walk_cm = 0.0
        self.pump(r)
        self.counts["rescue_unwalks"] = self.counts.get("rescue_unwalks", 0) + 1
        return "w: %.1f cm straight %s: its rescue moves had walked it %.1f cm toward a side (the camera)" % (
            L, "back" if rev else "forward", walked)

    def rescue_probe(self, r, p, h):
        """(e22, 1a for a known heading) No move gains room or finds better ground: a short out-and-back along the
        heading (after a turn on the spot where it may turn) whose out end keeps its shape's room (never worse), so the
        camera sees it move: the motion its identity check and the whole-camera watch need to believe a sighting.
        Returns the rung's words, or None."""
        L = max(ID_MOVE_CM, self.rescue_ob_cm(r))
        room0 = self.shape_room(r, p, 3.0) if SHAPE else edge_dist(self.rect, *p) - self.unc(r) - HALF
        heads = [wrap180(h + d) for d in range(0, 360, 30)] if self.can_turn_here(r) else [h]
        best = None
        for hh in heads:
            ex, ey = p[0] + L * math.cos(math.radians(hh)), p[1] + L * math.sin(math.radians(hh))
            if SHAPE:
                g = ES.rect_margin(self.rect, ex, ey, *r.shape.along_path([(ex, ey)], hh)[-1]) - HALF - \
                    SR.stop_cm(3.0) - room0
            else:
                g = edge_dist(self.rect, ex, ey) - self.unc(r) - BLIND_PER_CM * L - HALF - room0
            if g < -self.GAIN_EPS_CM:
                continue
            if RESCUE_EDGE and self.rescue_loss(r, ex - p[0], ey - p[1]) > RESCUE_LOSS_CM:
                continue                         # (e28, 3) its out end nearer a side at one of its estimates
            tr = Traj.move(self.t + 0.2, p, hh, 0.0, L, 3.0, m0=self.margin0(r, iso_only=True))
            if not self.keepout_ok(r, tr) or any(clearance(tr, o.traj, now=self.t) < REFLEX_CC for o in self.others(r)):
                continue
            if best is None or g > best[0]:
                best = (g, hh, tr)
        if best is None:
            return None
        g, hh, tr = best
        turn = wrap180(hh - h)
        x, y = p
        ex, ey = tr.end
        mv = dict(kind="rescue out-and-back", cell=None, turn=turn, L=0.0, v=3.0, t0=self.t, p0=p, h0=h, h1=hh,
                  end=p, phase="turn" if abs(turn) >= 3.0 else "drive", n=r.n_moves + 1, drive_id=None, turn_id=None,
                  t_drive=None, adj_scale=1.0, rev=False, ob_L=L)
        if abs(turn) >= 3.0:
            self.send_step(r, "fs %%d T %.2f -" % hh)
        mv["turn_id"] = self.send_step(r, "fs %%d D %.2f %.2f %.2f %.2f %.2f %.2f 0 -" % (x, y, ex, ey, hh, 3.0))
        mv["drive_id"] = self.send_step(r, "fs %%d D %.2f %.2f %.2f %.2f %.2f %.2f 1 -" % (ex, ey, x, y, hh, 3.0))
        r.move, r.mode = mv, "move"
        r.traj = Traj.stand(self.t, *p, m=self.margin0(r) + L)
        r.n_moves += 1
        self.pump(r)
        return "a: out %.1f cm and back after a %.0f deg turn (its shape's room kept), so the camera sees it move" % (
            L, turn)

    def rescue_ob_cm(self, r):
        """(e22, 1a) The out-and-back's length: what the camera's measured noise needs to show a heading and to name the
        robot (the layer's own sound length, 2 x 3 sigmas + 1 cm: camera_test_step's), derived."""
        sg = self.trust[r.name].cam_sd or 1.0
        return 2.0 * 3.0 * sg + 1.0

    def rescue_move(self, r, p, h):
        """(e22, 1b/1c) The best straight move for the ladder: one that gains room for its shape (gain_move's own
        expected-room score), else one that keeps its room (never worse if the camera does not find it there) and goes
        toward better coverage (found_chance_learned). Forward first (its own edge guard watches the nose); a reverse
        only where its pose is confirmed or the reverse ends further in. None: no such move fits now."""
        g = self.gain_move(r, p, h)
        if g is not None:
            g["rung"] = "b: %.0f cm %s, gains %.1f cm of room" % (g["L"], "back" if g["back"] else "forward after a "
                                                                   "%.0f deg turn" % g["turn"], g["gain"])
            return g
        if SHAPE:
            r.shape.hd_deg = self.shape_head(r)
        room0 = self.shape_room(r, p, 5.0) if SHAPE else edge_dist(self.rect, *p) - self.unc(r) - HALF
        turn_ok = self.can_turn_here(r)
        heads = [wrap180(h + d) for d in range(0, 360, 30)] if turn_ok else [h]
        f0 = self.found_chance_learned(*p)
        best = []
        for hh in heads:
            for L in self.GAIN_L_CM:
                ex, ey = p[0] + L * math.cos(math.radians(hh)), p[1] + L * math.sin(math.radians(hh))
                if SHAPE:
                    ell = r.shape.along_path([(ex, ey)], hh)[-1]
                    g_blind = ES.rect_margin(self.rect, ex, ey, *ell) - HALF - SR.stop_cm(BACK_V) - room0
                else:
                    g_blind = edge_dist(self.rect, ex, ey) - self.unc(r) - BLIND_PER_CM * L - HALF - room0
                if g_blind < -self.GAIN_EPS_CM:
                    continue
                f1 = self.found_chance_learned(ex, ey)
                if f1 > f0 + 1e-3:
                    best.append((f1 - f0, hh, L))
        best.sort(key=lambda b: -b[0])
        for df, hh, L in best[:8]:
            turn = wrap180(hh - h)
            tr = Traj.move(self.t + 0.2 + (turn_s(turn) if abs(turn) >= 3 else 0.0), p, hh, 0.0, L, BACK_V,
                           m0=self.margin0(r, iso_only=True))
            if SHAPE:
                tr = self.shape_on(r, tr, h)
            if not self.keepout_ok(r, tr):
                continue
            if any(clearance(tr, o.traj, now=self.t) < REFLEX_CC for o in self.others(r)):
                continue
            return dict(gain=0.0, turn=turn, L=L, back=False, tr=tr, h1=hh,
                        rung="c: %.0f cm toward better camera coverage (found chance %.2f -> %.2f), its room kept" % (
                            L, f0, f0 + df))
        return None

    def rescue_send(self, r, p, h, g, why):
        """(e22, 1) Send the ladder's straight move (a turn on the spot first where it turns)."""
        mv = dict(kind="rescue step", cell=None, turn=g["turn"], L=g["L"], v=BACK_V, t0=self.t, p0=p, h0=h,
                  h1=wrap180(h + g["turn"]), end=g["tr"].end, phase="turn", n=r.n_moves + 1, drive_id=None,
                  turn_id=None, t_drive=None, adj_scale=1.0, rev=g["back"])
        if abs(g["turn"]) >= 3.0:
            mv["turn_id"] = self.send_step(r, "fs %%d T %.2f -" % wrap180(h + g["turn"]))
        mv["drive_id"] = self.send_step(r, "fs %%d D %.2f %.2f %.2f %.2f %.2f %.2f %d -" % (
            p[0], p[1], g["tr"].end[0], g["tr"].end[1], wrap180(h + g["turn"]), BACK_V, 1 if g["back"] else 0))
        r.move, r.traj, r.mode, r.queue = mv, g["tr"], "move", []
        r.n_moves += 1
        self.pump(r)

    def fw_gate_cm(self, r):
        """Its filter's gate now (cm): 4 of its own stated sds (FOLLOW pos_sd_cm), at least 3 cm; FIX_GATE_CM when its
        sd is not known."""
        sd = r.__dict__.get("fw_sd")
        return max(3.0, 4.0 * sd) if sd is not None else FIX_GATE_CM

    def cam_heading_for(self, r):
        """(e21, 4) The heading of the camera's spot for 'inward by both': the camera's own heading where its source has a
        good one, else a fresh motion heading, else its own heading only while that is not in doubt (no correction,
        restart or escape since, the camera having confirmed it); None: not known."""
        if r.cam is not None and r.cam[3] is not None and \
                CAM_HEAD_SD.get(str((r.__dict__.get("fix_cam") or ("", "", ""))[1] or ""), 90.0) <= HD_CONFIRM_DEG:
            return r.cam[3]
        mh = r.__dict__.get("mh")
        if mh is not None and self.t - mh.get("t_ctrl", -1e9) <= 2.0:
            o_then = self.own_at(r, mh["t"])
            if r.own is not None and o_then is not None and o_then[2] is not None:
                return wrap180(mh["th"] + wrap180(r.own[3] - o_then[2]))
        if r.__dict__.get("head_unknown") or r.__dict__.get("hd_confirm") is not None:
            return None
        return self.heading(r)

    def inward_ok(self, own, cam, h, rev, r):
        """'Inward by both' (safety_rules.inward_agreed); (e21, 4) each position with its own heading."""
        if INWARD_TWO:
            return SR.inward_agreed(self.rect, own, cam, h, reverse=rev, heading_cam=self.cam_heading_for(r))
        return SR.inward_agreed(self.rect, own, cam, h, reverse=rev)

    # -- (e19, audit H4) no far jump without motion proof ------------------------------------------------------------
    def stated_doubt(self, r):
        """(e19) The robot's own 95 % doubt about its position (cm): its lost bubble (the fleet record's prediction, the
        same model whether the loss was planned or not), else its fused uncertainty, and never less than what its record
        predicts for the distance it drove since its own pose and the camera last agreed."""
        d = r.bubble if r.lost is not None else self.unc(r)
        try:
            trav = self.own_path(r, r.__dict__.get("agree_t", self.t - 60.0), self.t)
            d = max(d, self.trust[r.name].radius(trav))
        except Exception:  # noqa: BLE001
            pass
        return float(d)

    def proof_limit(self, r, sigma=None):
        """(e19) How far a correction may move r's pose without motion proof: its stated doubt and the camera's measured
        noise (PROOF_K sigmas) together."""
        sg = float(sigma) if sigma else 1.0
        return math.hypot(self.stated_doubt(r), PROOF_K * sg)

    def own_dist(self, r, t, x, y):
        oa = self.own_at(r, t)
        if oa is None and r.own is not None:
            oa = r.own[1:4]
        return math.hypot(x - oa[0], y - oa[1]) if oa else 0.0

    def within_doubt(self, r, t, x, y, sigma=None):
        return self.own_dist(r, t, x, y) <= self.proof_limit(r, sigma)

    def proof_start(self, r, t, x, y, sigma):
        """(e19, H4) A named sighting beyond its doubt: r drives a short straight out-and-back (its length from the
        camera's noise, never guessed) and the controller watches whether THAT sighting goes out and comes back with it
        (proof_watch). Asked again after a pause when it is unclear or not safe; nothing is corrected meanwhile."""
        if r.move is not None or self.t < r.__dict__.get("proof_next", -1e9):
            return None
        sg = max(0.3, float(sigma) if sigma else 1.0)
        L = max(2.0, 4.0 * sg * math.sqrt(2.0 / 3.0) / 0.75)      # as the layer's out-and-back: 4 sigmas over 3 pictures
        v = max(2.0, min(5.0, L / 1.5))
        req = dict(kind="outback", L=L, v=v, spots=[(x, y)], sig=sg, win=2.0 * L / v + 4.0)
        d = self.own_dist(r, t, x, y)
        ok = self.outback(r, "its named sighting is %.0f cm from its own pose, beyond its doubt (%.1f cm): motion proof "
                          "before any correction" % (d, self.proof_limit(r, sigma)), req)
        r.proof_next = self.t + 5.0 * (1 + r.__dict__.get("proof_tries", 0))
        r.proof_tries = r.__dict__.get("proof_tries", 0) + 1
        self.counts["proofs_asked"] = self.counts.get("proofs_asked", 0) + 1
        if ok:
            r.proof = dict(t0=self.t, x=x, y=y, sig=sg, L=float(r.move.get("ob_L", L)) if r.move else L,
                           win=float(req["win"]) + self.fix_delay(r), pts=[])
        return None

    def settle_due(self, r):
        """(e28, 2) Should r settle a belief-against-camera disagreement near an edge now? Standing (idle, no move), not
        tilted or hung, not already proving or settling, a still pause since its last try, and its belief and the camera
        apart (alt_spot) with either place within the edge rule's reach of a side (the band where the worse of the two
        decides its moves)."""
        if not EDGE_SETTLE or r.mode != "idle" or r.move is not None or getattr(r, "tilted", False) or \
                r.__dict__.get("proof") is not None or r.silent or r.own is None:
            return None
        if r.lost is not None or r.__dict__.get("head_unknown") is not None or self.heading_doubt(r) is not None:
            # (found by carry_edge on e28: a carried robot set down facing the edge, lost, drove its "inward" test leg
            # toward the edge on the heading a hand had turned) a lost robot, or one whose heading is unknown or in
            # doubt: the identity and heading checks see to it first
            return None
        if self.t < r.__dict__.get("settle_next", -1e9):
            return None
        q = self.alt_spot(r)
        p = self.pos(r)
        if q is None or p is None:
            return None
        band = self.need_cm(r, None, True) + CREEP_MAX_CM + math.dist(p, q)
        if min(edge_dist(self.rect, *p), edge_dist(self.rect, *q)) > band:
            return None
        return q

    def settle_by_agreement(self, r, q):
        """(e35, MIRLT_SETTLE_AGREE; 14 Dec home run: 7 identity out-and-backs, each found Right 0.0-0.2 cm off) The
        belief-vs-camera gap is settled WITHOUT a test move when the camera's spot can only be r: its last
        SETTLE_AGREE_N named sightings (fresh, projected to now) agree with each other within the camera's noise, and no
        other robot (its belief or its camera spot) is within the gap + a body + 2.45 sigma of that spot. Then the
        camera is right (the identity guard still checks it: correct_from_camera). True when corrected."""
        h = [e for e in (r.__dict__.get("idh") or [])[-SETTLE_AGREE_N:]
             if self.t - e[0] <= self.lost_after(r) + self.fix_delay(r) + 1.0]
        if len(h) < SETTLE_AGREE_N:
            return False
        sg = self.trust[r.name].cam_sd or 1.0
        qs = [self.projected(r, e[0], e[1], e[2]) or (e[1], e[2]) for e in h]
        lim = 2.45 * sg * math.sqrt(2.0) + 1.0
        if max(math.dist(a[:2], b[:2]) for a in qs for b in qs) > lim:
            return False
        p = self.pos(r)
        reach = math.dist(p, q) + BODY + 2.45 * sg
        for o in self.R.values():
            if o is r or o.mode == "gone":
                continue
            for sp in (self.pos(o), (o.cam[1], o.cam[2]) if o.cam is not None else None):
                if sp is not None and math.dist(sp, q) < reach:
                    return False
        res = self.correct_from_camera(r, h[-1][0], q[0], q[1], None, self.t,
                                       "its last %d sightings agree and no other robot is near: the camera's spot is "
                                       "its own (no test move)" % len(h))
        r.settle_next = self.t + self.still_pause(r)
        if res is None and self.refused_now(r):
            return False
        self.counts["settles_by_agreement"] = self.counts.get("settles_by_agreement", 0) + 1
        self.event(r, "settled", "belief %.1f, %.1f and camera %.1f, %.1f (%.0f cm apart): %d fresh sightings agree "
                   "and no other robot is near: corrected to the camera, no out-and-back" % (
                       p[0], p[1], q[0], q[1], math.dist(p, q), len(h)))
        return True

    def settle_start(self, r, q):
        """(e28, 2; Nick 9 Dec: 'settle it with a tiny test move: whichever estimate moved the way the robot actually did
        wins') A short out-and-back along its own heading whose out leg goes further in (or along the side) at BOTH
        places, its belief and the camera's spot (outback's inward rule over both spots; the edge rule bounds it); the
        camera's sighting going out and back with it proves the camera right (proof_watch corrects its pose); a sighting
        that stays put while it drives is not r (alt_reject: its belief wins). Its length: the camera's noise over three
        pictures (as proof_start)."""
        sg = self.trust[r.name].cam_sd or 1.0
        L = max(2.0, 4.0 * sg * math.sqrt(2.0 / 3.0) / 0.75)
        v = max(2.0, min(5.0, L / 1.5))
        p = self.pos(r)
        req = dict(kind="outback", L=L, v=v, spots=[tuple(p), tuple(q)], sig=sg, win=2.0 * L / v + 4.0, same_body=True)
        r.settle_next = self.t + self.still_pause(r) + 5.0 * (1 + r.__dict__.get("settle_tries", 0))
        r.settle_tries = r.__dict__.get("settle_tries", 0) + 1
        ok = self.outback(r, "its belief %.1f, %.1f and the camera's %.1f, %.1f are %.0f cm apart near an edge: a test "
                          "move settles which is right" % (p[0], p[1], q[0], q[1], math.dist(p, q)), req)
        self.counts["settles_asked"] = self.counts.get("settles_asked", 0) + 1
        if ok:
            self.counts["settles"] = self.counts.get("settles", 0) + 1
            r.proof = dict(t0=self.t, x=q[0], y=q[1], sig=sg, L=float(r.move.get("ob_L", L)) if r.move else L,
                           win=float(req["win"]) + self.fix_delay(r), pts=[], settle=True)
        return ok

    def proof_watch(self, r, t, x, y):
        pf = r.__dict__.get("proof")
        if pf is None:
            return
        if t >= pf["t0"]:
            pf["pts"].append((t, x, y))
        if self.t - pf["t0"] < pf["win"]:
            return
        r.proof = None
        pts = pf["pts"]
        # (e19, robust: not the farthest few) WHEN it was out comes from its own pose (the time its own track was
        # farthest from where it started); the camera's sightings around that time (a quarter of the drive's time either
        # side) must be out by half the drive and 3 camera sigmas over their count (median), and the sightings after it
        # came back must be back (median within half the drive)
        own = [q for q in r.own_hist if q[0] >= pf["t0"] - 0.5]
        if own:
            o0 = own[0]
            t_far = max(own, key=lambda q: math.hypot(q[1] - o0[1], q[2] - o0[2]))[0]
        else:
            t_far = pf["t0"] + pf["L"] / 3.0
        half = max(0.4, 0.25 * pf["win"] / 2.0)
        mid = sorted(math.hypot(q[1] - pf["x"], q[2] - pf["y"]) for q in pts if abs(q[0] - t_far) <= half)
        end = sorted(math.hypot(q[1] - pf["x"], q[2] - pf["y"]) for q in pts if q[0] >= t_far + 2.0 * half)
        thr = max(0.5 * pf["L"], 3.0 * pf["sig"] / math.sqrt(max(1, len(mid))))
        out_ok = bool(mid) and mid[len(mid) // 2] >= thr
        back_ok = bool(end) and end[len(end) // 2] <= 0.5 * pf["L"] + 2.0 * pf["sig"]
        if out_ok and back_ok:
            last = pts[-3:]
            mx, my = sum(q[1] for q in last) / len(last), sum(q[2] for q in last) / len(last)
            self.counts["proofs_passed"] = self.counts.get("proofs_passed", 0) + 1
            r.proof_tries = 0
            self.correct_from_camera(r, t, mx, my, None, self.t, "wiggle (named far, proven by its out-and-back)")
        else:
            self.counts["proofs_failed"] = self.counts.get("proofs_failed", 0) + 1
            if pf.get("settle") and out_ok is False and mid and mid[len(mid) // 2] < 0.25 * pf["L"]:
                # (e28, 2) its wheels drove out and back and that sighting did not move: it is not r; its belief wins
                r.alt_reject = (pf["x"], pf["y"])
                self.counts["settles_belief"] = self.counts.get("settles_belief", 0) + 1
                self.event(r, "test move", "the camera's spot %.1f, %.1f stayed put while it drove out and back: not r; "
                           "its own belief stands" % (pf["x"], pf["y"]))
            self.event(r, "proof unclear", "its named sighting did not go out and back with its drive (middle %.1f cm, "
                       "end %.1f cm, need %.1f): no correction" % (mid[len(mid) // 2] if mid else 0.0,
                                                                     end[len(end) // 2] if end else 0.0, thr))

    # -- (e19, audit finding 11 / hard simulator #8) a restart re-establishes the pose and asks for a heading check -----
    BOOT_POSE_AFTER_S = 1.0  # (e19) its pose is sent this long after its follow run starts again (the run must be up to
                             # take an fpose). Chosen; DOE: no (any delay past the run's start works)

    def on_restart(self, r):
        """(e19) The runner saw its boot id change: whatever it knew is gone (its pose and heading come from a fresh
        gyro). Its best position now (a fresh camera fix, else where the run last had it) and its last heading are kept
        for boot_watch; its heading is treated as unknown (a heading check is asked, and e18's "keep its own heading"
        rule no longer rates it as good evidence)."""
        p = (r.cam[1], r.cam[2]) if (r.cam is not None and self.fresh(r) and r.lost is None) else self.pos(r)
        r.boot_pose = dict(t=self.t, p=p, h=self.heading(r), due=None)
        r.boot_id = (r.__dict__.get("boot_id") or 0) + 1      # (e34) its raw_hz is set again (raw_rate_watch)
        if ID_AUTHORITY:
            self.idauth.reset(r.name, self.t, "it restarted")                      # (e26)
        if SHAPE:
            r.shape.event(self.t, "restart")       # (e21, 1) a restart widens its shape by the largest measured jump
        r.turn_since_head = 1e3
        r.hd_confirm = dict(t=self.t, why="it restarted: its heading after the boot is not known", tries=0, stage=None)
        self.counts["restarts_seen"] = self.counts.get("restarts_seen", 0) + 1

    def follow_again(self, r):
        """(e19) Its follow run started again after a restart: its pose goes out BOOT_POSE_AFTER_S later."""
        bp = r.__dict__.get("boot_pose")
        if bp is not None:
            bp["due"] = self.t + self.BOOT_POSE_AFTER_S

    def boot_watch(self, r):
        bp = r.__dict__.get("boot_pose")
        if bp is None or bp.get("due") is None or self.t < bp["due"] or bp.get("p") is None:
            return
        r.boot_pose = None
        p = (r.cam[1], r.cam[2]) if (r.cam is not None and self.fresh(r) and r.lost is None) else bp["p"]
        self.out(r, "fpose %.2f %.2f %.2f %.2f %.2f" % (p[0], p[1], bp["h"], max(1.0, self.unc(r)), 90.0))
        if self.refused_now(r):
            return                              # (e25b, F3) refused onto another body: its identity is proven first
        r.fpose_t = self.t
        if r.own is not None:
            r.own = (r.own[0], p[0], p[1], bp["h"]) + tuple(r.own[4:])
        if r.__dict__.get("hd_confirm") is None:
            r.hd_confirm = dict(t=self.t, why="it restarted: its heading after the boot is not known", tries=0,
                                stage=None)
        self.counts["boot_poses"] = self.counts.get("boot_poses", 0) + 1
        self.event(r, "pose after restart", "its pose is set to %.1f, %.1f (%s) with its last heading %.0f deg, marked "
                   "unknown: a heading check (a short crawl the camera measures) comes next" % (
                       p[0], p[1], "the camera" if p is not bp["p"] else "where the run last had it", bp["h"]))

    def camera_test_step(self, want):
        """(e19, audit 10) The camera as a whole is not trusted and these robots have shown nothing since: one of them
        (idle, level, heard, with room by its own pose and doubt) drives a short straight out-and-back so the camera's
        motion can be checked against its own (tracking_layer._whole_watch). One at a time, at most every derived pause.
        Never still while the camera is in doubt: this is also how the run finds out it is right again."""
        if not want or self.t < self.__dict__.get("cam_test_next", -1e9):
            return False
        busy = [o for o in self.R.values() if o.move is not None and o.move.get("kind") == "outback"]
        if busy:
            return False
        L = 2.0 * 3.0 * 1.0 + 1.0           # twice WHOLE_MOVE_CM (3 sigmas of the lights' 1 cm), and a margin: 7 cm
        for n in want:
            r = self.R.get(n)
            if r is None or r.mode != "idle" or r.move is not None or r.silent or r.own is None or self.stuck(r):
                continue
            p, h = (r.own[1], r.own[2]), r.own[3]
            room = edge_dist(self.rect, p[0] + L * math.cos(math.radians(h)), p[1] + L * math.sin(math.radians(h)))
            if room < HALF + self.stated_doubt(r):
                continue
            if any(self.pos(o) is not None and math.dist(self.pos(o), p) < 2 * HALF + L + REFLEX_GAP + self.unc(o)
                   for o in self.R.values() if o is not r and o.mode != "gone"):
                continue
            req = dict(kind="outback", L=L, v=3.0, spots=[p], sig=1.0, win=2.0 * L / 3.0 + 2.0)
            if self.outback(r, "camera test: the camera is not trusted; its motion is checked against this drive", req):
                self.cam_test_next = self.t + 2.0 * L / 3.0 + self.still_pause(r)
                self.counts["camera_tests"] = self.counts.get("camera_tests", 0) + 1
                return True
        self.cam_test_next = self.t + 1.0
        return False

    def pose_unconfirmed(self, r):
        """(e19, audit H4) Its pose rests on a camera correction or re-seed its own move has not confirmed yet, or it is
        stuck (its last moves did not move: its wheels may turn while its body hangs)."""
        if ID_GUARD and MOTION_PROOF:
            # (e22; measured seeds 3 and 6: two reverses off the edge with the robot's OWN pose 16 and 34 cm from the
            # camera's while the identity guard held the correction back) the robot drives in its own frame: while its
            # own pose and the camera disagree by more than its own filter would accept, its frame is off, and a reverse
            # (no rear sensor) could go anywhere that far
            pf = r.__dict__.get("pfuse")
            if pf is not None and pf.disagree_cm > max(SR.SURE_TOL_CM, self.fw_gate_cm(r)) and r.lost is None:
                return True
        return MOTION_PROOF and (r.__dict__.get("corr_unconf") is not None or self.stuck(r))

    def reverse_ok(self, r, res):
        """(e19, audit H4: 7 of 7 falls in the hard simulator were reverses of hung robots on a wrong pose; e19's stress
        re-run, seed 1: a 12 cm back-out along a track shifted by a re-seed, after moves that did not move) a reverse
        that ends nearer an edge than it starts is refused while its pose is unconfirmed (no rear sensor)."""
        try:
            tr = res[5]
            rev = "back" in str(res[0]) or "reverse" in str(res[0])
        except (IndexError, TypeError):
            return True
        p = self.pos(r)
        if not UNCONF_REVERSE or not rev or p is None or not self.pose_unconfirmed(r):
            return True             # (e21) switched off: the shape's edge rule alone carries a reverse's margin
        if edge_dist(self.rect, *tr.end) < edge_dist(self.rect, *p):
            self.counts["unconf_back_refused"] = self.counts.get("unconf_back_refused", 0) + 1
            self.event(r, "reverse refused", "a %s toward an edge on a pose its own move has not confirmed (%s): not "
                       "driven" % (res[0], "it is stuck" if self.stuck(r) else "after a camera correction"))
            return False
        return True

    def correction_confirmed(self, r, why):
        """(e19, H4) Its own move, seen by the camera, agrees with the corrected pose: reverses toward an edge are
        allowed again and the correction's measured drift is recorded (it may widen the gate now)."""
        cu = r.__dict__.get("corr_unconf")
        if cu is None:
            return
        r.corr_unconf = None
        if cu.get("drift") is not None:
            self.drift_add(r, *cu["drift"])
        self.event(r, "correction confirmed", why)

    def correct_from_camera(self, r, t, x, y, th, arr, how, src=None):
        """(e17, 1d/1e; home 11 Nov: Left held 84 min 48 cm from where the camera saw it standing) The tracking layer
        named this sighting by elimination (a steady sighting nobody else can claim, this robot standing and
        unaccounted) or by its wiggle: the evidence wins. Its pose is set from the camera at once (fpose: the robot's
        own filter would refuse a far fix), its filter re-seeded, lost / doubt cleared. Said "CORRECTED", never
        "moved in": its wheels did not move. A large correction also asks the camera to confirm its heading."""
        oa = self.own_at(r, t)
        if oa is None and r.own is not None:
            oa = r.own[1:4]
        d = math.hypot(x - oa[0], y - oa[1]) if oa else 0.0
        proven_ = any(k in str(how) for k in ("wiggle", "out-and-back", "identity light", "joint", "pair parted"))
        if proven_:
            r.id_proof = (self.t, x, y, str(how))     # (e25) its identity was proven for this spot: the pose set may go
        if ID_GUARD and d > REACQUIRE_CM and not proven_:
            ok_, w_ = self.id_check(r, t, x, y, None, "correction (%s)" % how)    # (e22, 2) is it r's sighting?
            if not ok_:
                self.id_refused(r, "a %.0f cm correction (%s)" % (d, how), w_)
                return None
        travel = self.own_path(r, r.__dict__.get("agree_t", t - 60.0), t)
        if r.lost is not None:
            travel = max(travel, r.lost.get("drive", 0.0))
        proven = proven_
        if MOTION_PROOF and not proven:
            # (e19, H4) not motion-proven: no reverse toward an edge and no gate widening until its own move confirms it
            r.corr_unconf = dict(t=self.t, how=how, d=d, drift=(d, travel, "camera correction (%s)" % how))
        else:
            r.corr_unconf = None
            self.drift_add(r, d, travel, "camera correction (%s)" % how)
        self.send_fpose(r, t, x, y, None, 1.0, 3.0, "correction")
        if self.refused_now(r):
            return None                         # (e25b, F3) refused onto another body: nothing here changes
        if r.own is not None:                   # its own track from now on is in the new frame: shift the history
            q = self.projected(r, t, x, y, None) or (x, y, None)
            dx, dy = q[0] - r.own[1], q[1] - r.own[2]
            r.own_hist = [(a, b + dx, c + dy, e) for a, b, c, e in r.own_hist]
            r.own = (r.own[0], q[0], q[1]) + tuple(r.own[3:])
        r.fpose_t = self.t
        was_lost = r.lost is not None
        r.lost, r.bubble, r.lost_hold, r.jump_n = None, 0.0, False, 0
        r.pc = None
        if r.fp is not None and r.fp.started:
            r.fp.reset(self.t, x, y, None, 1.0)
        r.__dict__.pop("pfuse", None)           # the old disagreement is settled by the correction
        r.__dict__.pop("pagree", None)
        r.cam = (t, x, y, th)
        r.cam_arr = arr
        r.cam_off = (0.0, 0.0)
        r.cam_hist.append((t, x, y))
        r.agree_prev = r.__dict__.get("agree_t", t - 10.0)      # (e25b, N3) for the wheel check below
        r.agree_t = t
        r.corrected = dict(t=self.t, d_cm=d, x=x, y=y, how=how)
        if r.__dict__.get("place_asked") is not None or r.__dict__.get("hd_drive") is not None:
            r.hd_drive = None
            r.place_asked = None
            fn = getattr(self, "place_cancel_fn", None)
            if fn is not None:
                try:
                    fn(r.name)
                except Exception:  # noqa: BLE001
                    pass
        if HEADING_CONFIRM and d > REACQUIRE_MAX_CM and r.__dict__.get("hd_confirm") is None:
            r.hd_confirm = dict(t=self.t, why="its own pose was %.0f cm off" % d, tries=0, stage=None)
        if CONSISTENT_ESCAPE and d > REACQUIRE_MAX_CM:
            # (e21, 4; 11 Nov 08:58: Right corrected, kept heading 14 deg, drove the wrong way) a pose this far off may
            # have a heading 180 deg off too: unknown until the camera sees its next short move
            r.head_unknown = self.t
        if SHAPE:
            r.shape.anchor(self.t, r.own[1] if r.own else x, r.own[2] if r.own else y, None, 2.45, "corrected")
        if r.stopped_hard and (r.adj is None or r.adj["kind"] != "stop"):
            self.close_break(r)
        self.counts["camera_corrections"] = self.counts.get("camera_corrections", 0) + 1
        self.log("corrections", dict(t=round(self.t, 2), robot=r.name, how=how, d_cm=round(d, 1),
                                     travel_cm=round(travel, 1), x=round(x, 1), y=round(y, 1),
                                     own_x=round(oa[0], 1) if oa else "", own_y=round(oa[1], 1) if oa else "",
                                     was_lost=int(was_lost), unsure=int(r.__dict__.get("unsure") is not None)))
        wtxt = "its wheels did not move"
        if WHEELS_CHECK:
            # (e25b, N3; 4 Dec 5656-5698 s: "wheels did not move" written three times while Right's wheels drove 44 cm on
            # a heading 100 deg wrong) its raw wheel travel since its own pose last agreed with the camera
            wd_ = self.wheels_since(r, r.__dict__.get("agree_prev", t - 10.0))
            if wd_ is not None and wd_ >= ID_MOVE_CM:
                wtxt = "its wheels drove %.0f cm meanwhile (its heading may be wrong)" % wd_
                if d > REACQUIRE_MAX_CM:
                    r.head_unknown = self.t       # a far correction while its wheels drove: its heading is suspect
                self.counts["corrections_wheels_drove"] = self.counts.get("corrections_wheels_drove", 0) + 1
            elif wd_ is None:
                wtxt = "its wheel travel is not known (no RAW rows)"
        self.event(r, "CORRECTED", "the camera sees %s standing at %.0f, %.0f (%s); its own pose was %.1f cm off and "
                   "%s: its pose is set from the camera (a correction, not a move)" % (
                       r.name, x, y, "the only steady sighting nobody else can claim" if how == "elimination" else
                       "the sighting that went out and came back with its own drive" if "out-and-back" in str(how) else
                       "the layer has named it all along, beyond its own filter's 6 cm gate" if how == "named far" else
                       "its sightings agreed with each other, not with its own pose: the ratchet broken" if
                       how == "consistent" else
                       "the spot whose lights went steady when its identity light was asked" if "identity light" in
                       str(how) else
                       "the sightings of one picture assigned to the unresolved robots together" if "joint" in str(how)
                       else "told apart when one of the pair backed away and the other stood" if "pair parted" in
                       str(how) else
                       "the sighting that turned when it wiggled", d, wtxt))

    def far_named(self, r, t, x, y, oa, src):
        """(e18, the replay of all home runs: 11 Nov 08:26, Center named all along but 31 cm from its own pose for 86 s,
        held, then a false REJOINED; its filter refused every fix past its 6 cm gate) True when the layer has named r
        for STEADY (1 s, 3 fixes) at an offset beyond FIX_GATE_CM from its own pose that stays put (within 3 camera
        sigmas), r standing (its own pose did not move), and no other robot's position or own pose is on that spot."""
        off = (x - oa[0], y - oa[1])
        far = r.__dict__.setdefault("far", [])
        if math.hypot(*off) <= FIX_GATE_CM or not self.standing_own(r) or \
                self.t - (r.__dict__.get("fpose_t") or -1e9) < FAR_AFTER_FPOSE_S:
            # (e18b, found by the e17 comparison re-run, seed 2 at 1 s late fixes: a re-seed landed and 0.1 s later this
            # rule "corrected" it again from offsets measured against its pose BEFORE the re-seed; the robot then hung
            # 0.8 cm over the edge) offsets count only once its own pose has settled after any fpose
            far.clear()
            return False
        far.append((t, off))
        del far[:-12]
        far[:] = [q for q in far if t - q[0] <= 1.5]
        if len(far) < 3 or far[-1][0] - far[0][0] < 1.0:
            return False
        mx = sum(q[1][0] for q in far) / len(far)
        my = sum(q[1][1] for q in far) / len(far)
        if any(math.hypot(q[1][0] - mx, q[1][1] - my) > 3.0 * 1.5 for q in far):
            return False
        for o in self.R.values():
            if o is r or o.mode == "gone":
                continue
            for q in ((o.own[1], o.own[2]) if o.own else None, self.pos(o)):
                if q is not None and math.hypot(q[0] - x, q[1] - y) <= FIX_GATE_CM:
                    return False          # another robot may be that spot: the identity rules decide, not this
        far.clear()
        self.counts["far_named"] = self.counts.get("far_named", 0) + 1
        return True

    def standing_own(self, r, win=1.0):
        """Its own pose did not move (under STAND_CM, STAND_DEG) over the last win s (FOLLOW records reach that far)."""
        h = [q for q in r.own_hist if q[0] >= self.t - win]
        if len(h) < 3 or h[-1][0] - h[0][0] < 0.6 * win:
            return False
        return all(math.hypot(q[1] - h[0][1], q[2] - h[0][2]) < STAND_CM and abs(wrap180(q[3] - h[0][3])) < STAND_DEG
                   for q in h)

    def head_sd(self, r):
        """(e18) Its own heading's doubt (deg): HEAD_SD0 after its heading was last set, plus HEAD_SD_PER_90 per 90 deg
        turned since (the gyro's measured per-turn error)."""
        return HEAD_SD0 + HEAD_SD_PER_90 * r.__dict__.get("turn_since_head", 0.0) / 90.0

    def unaccounted_why(self, r):
        """(e17) Why the run cannot account for r now (lost, held, unsure near an edge, needs a hand), or None: the
        tracking layer's elimination looks for its steady sighting."""
        if r.mode in ("out", "gone", "start"):
            return None
        if r.lost is not None:
            return "lost"
        if getattr(r, "held", None):
            return "held: %s" % r.held.get("kind")
        if r.__dict__.get("unsure") is not None:
            return "unsure near an edge"
        if r.name in (self.__dict__.get("need_hand") or {}):
            return "needs a hand"
        return None

    def on_elim_revoked(self, ev):
        """(e17) The layer took back an elimination (the spot stayed while r drove): r is lost again (dead reckoning,
        the blind rule) until the camera has it."""
        r = self.R.get(ev.get("robot"))
        if r is None:
            return
        self.counts["corrections_revoked"] = self.counts.get("corrections_revoked", 0) + 1
        self.event(r, "correction revoked", "the camera spot at %.0f, %.0f stayed while %s drove: it was not %s" % (
            ev["x"], ev["y"], r.name, r.name))
        if r.lost is None:
            self.start_lost(r, "its camera spot was not it")

    # -- (e17, 2) no driving blind on late fixes ------------------------------------------------------------------
    def fix_delay(self, r):
        a = sorted(r.__dict__.get("fix_ages", [])[-40:])
        if len(a) < 5:
            return max(0.2, self.cam_delay_hi)
        return a[min(len(a) - 1, int(0.9 * len(a)))]

    def late_fix_watch(self, r):
        """(e17, 2; home 11 Nov 11:39: Left drove ~50 cm on its own guess while the fixes arrived ~1 s late) Every tick
        while it drives: by the time the next fix lands (its own measured fix delay, 90th percentile) its own pose may
        be off by BLIND_BASE + its drift rate (measured, per cm) x the distance driven since the newest picture. When
        that could pass the room it has (the nearest edge less its half diagonal, the nearest robot less both), it
        slows to what keeps it inside, and under LATE_SLOW_MIN of its speed it waits (fspd 0) for a fix; the next
        piece is not queued meanwhile. Back to full speed when a fix makes the sum fit again."""
        late = r.__dict__.get("late")
        mv = r.move
        ok = LATE_FIX and r.mode == "move" and mv is not None and r.lost is None and r.cam is not None and \
            not r.silent and r.new_fw and mv.get("t_drive") is not None and mv.get("phase") == "drive" and \
            not str(mv.get("kind", "")).startswith(("wiggle", "nudge", "hdconfirm", "unsure", "recover", "probe", "creep",
                                                     "outback", "excursion", "make room")) and not mv.get("blind")
        if not ok or r.adj is not None:
            if late is not None and (mv is None or r.mode != "move"):
                r.late = None
            elif late is not None and not ok and r.adj is None:
                # the drive it slowed is over (a coast, a turn, a halt): its next part runs at its own speed
                r.late = None
                r.scale = 1.0
                self.control(r, "fspd 1.00", "fspd")
            return
        p = self.pos(r)
        if p is None:
            return
        v = max(0.5, mv["v"])
        delay = self.fix_delay(r)
        d_since = self.own_path(r, r.cam[0], self.t)
        rate, n_rec = self.drift_rate(r)
        h = math.radians(self.heading(r))
        ahead = (p[0] + math.cos(h) * v * delay, p[1] + math.sin(h) * v * delay)
        room = min(edge_dist(self.rect, *p), edge_dist(self.rect, *ahead)) - HALF
        gap_body = float("inf")
        for o in self.R.values():
            if o is r or o.mode in ("gone",):
                continue
            po = self.pos(o)
            if po is not None:
                room = min(room, math.dist(p, po) - 2 * HALF - REFLEX_GAP)
                gap_body = min(gap_body, math.dist(p, po) - HARD_CC)
        err_full = BLIND_BASE + rate * (d_since + v * delay)
        base_ = BLIND_BASE
        measured_ = LATE_DRIFT == "measured" and STALE_DOUBT == "odo"
        if measured_:
            # (e31, MIRLT_LATE_DRIFT; the e30 home run: 284 slow-downs on the odometry-trust record's 0.3-1.1 cm per cm)
            # the measured drift between camera fixes, 1.66 cm + 0.113 cm per cm (tools/analysis/drift_rate.py)
            rate, base_ = STALE_PER_CM, STALE_BASE_CM
            err_full = base_ + rate * (d_since + v * delay)
        elif DRIFT_RECORD:
            # (e26, N10) its own measured odometry record, not correction sizes (15-20 x too high on 4 Dec)
            err_full = self.TSV.blind_err(self.trust[r.name], d_since + v * delay)
            rate = max(1e-3, (err_full - self.TSV.blind_err(self.trust[r.name], 0.0)) / max(1.0, d_since + v * delay))
        if BLIND_PATH and self.blind_path_ok(r, d_since, measured=measured_):
            # (e26) the safe blind distance along its path: a late fix changes nothing while its predicted error along
            # the rest of its committed path keeps clear of every edge and robot
            if late is not None:
                r.late = None
                r.scale = 1.0
                self.control(r, "fspd 1.00", "fspd")
                self.counts["late_resumed"] = self.counts.get("late_resumed", 0) + 1
            return
        if late is None and err_full <= room:
            return
        if late is not None and err_full <= 0.8 * room:
            r.late = None
            r.scale = 1.0
            self.control(r, "fspd 1.00", "fspd")
            self.counts["late_resumed"] = self.counts.get("late_resumed", 0) + 1
            self.log("late_fix", dict(t=round(self.t, 2), robot=r.name, what="full speed", err_cm=round(err_full, 1),
                                      room_cm=round(room, 1), delay_s=round(delay, 2), rate=round(rate, 3)))
            return
        allowed = (room - base_) / max(1e-6, rate) - d_since
        scale = max(0.0, min(1.0, allowed / max(1e-6, v * delay)))
        if scale < LATE_SLOW_MIN:
            scale = 0.0
            # (the room where it is now; read only here: the bench's cost model counts every edge test)
            # Not while any robot's identity is in doubt (test_e25b's hand-move case: a robot crawling on while two
            # were being told apart delayed their naming from under 120 s to 315 s): the stop as before
            # and only while its newest picture is where its own pose says it was (no further from its own pose now
            # than it has driven since, plus the camera's noise): late is then only late, not a sighting that moved
            if LATE_CRAWL and not any(self.unaccounted_why(o_) for o_ in self.R.values() if o_.mode != "gone") and \
                    r.own is not None and math.dist(r.own[1:3], r.cam[1:3]) <= d_since + 2.45 * (
                        self.trust[r.name].cam_sd or 1.0) and \
                    CREEP_V_MIN * delay + base_ <= min(edge_dist(self.rect, *p) - HALF, gap_body):
                # (e37, MIRLT_LATE_CRAWL) on at the firmware's slowest: what that crawl covers in one fix delay, with
                # its base error, fits the room to the edge and keeps the bodies apart (HARD_CC). Derived; DOE: no
                scale = max(LATE_SLOW_MIN, min(1.0, CREEP_V_MIN / v))
                self.counts["late_crawls"] = self.counts.get("late_crawls", 0) + 1
        if self.never_still and late is not None and self.t - late.get("t0", late["t"]) >= self.still_pause(r):
            # (e17, Nick 12 Nov) a pause, not a stop: on at its slowest (never under the firmware's 2 cm/s floor)
            scale = max(scale, LATE_SLOW_MIN, min(1.0, CREEP_V_MIN / v))
        if late is not None and abs(scale - late["scale"]) < 0.1:
            return
        if FLOW_FIXES and late is None and scale >= 0.99:
            return                  # (coord) a "slow to 100 %" changes nothing: no late state, the next piece still queued
        if late is None:
            self.counts["late_slowed" if scale > 0 else "late_waited"] = self.counts.get(
                "late_slowed" if scale > 0 else "late_waited", 0) + 1
            self.event(r, "late fixes", "%s: fixes arrive %.2f s late and its own pose may be %.1f cm off by then "
                       "(%.1f cm driven since the newest picture, drift %.2f cm per cm%s); room %.1f cm" % (
                           "waits for a fix" if scale == 0 else "slows to %.0f %%" % (100 * scale), delay, err_full,
                           d_since, rate, " (measured 10 Dec slope)" if measured_ else
                           (" measured over %d corrections" % n_rec if n_rec >= LATE_REC_MIN else
                            " (its odometry-trust record)" if DRIFT_RECORD else " (prior)"), room))
        r.late = dict(t=self.t, scale=scale, t0=late.get("t0", self.t) if late else self.t)
        r.scale = scale
        self.control(r, "fspd %.2f" % scale, "fspd")
        self.why_zero(r, "late fixes: waits for the camera") if scale == 0 else None
        self.log("late_fix", dict(t=round(self.t, 2), robot=r.name, what="scale %.2f" % scale,
                                  err_cm=round(err_full, 1), room_cm=round(room, 1), delay_s=round(delay, 2),
                                  rate=round(rate, 3), d_since_cm=round(d_since, 1)))

    # -- (e17, Nick 12 Nov) never still: creep toward safety and being found --------------------------------------
    def still_pause(self, r):
        """The longest a held robot stands between creeps: one fix delay (90th percentile, measured) for a picture
        taken after it stopped, plus half a second for the camera to settle. Derived; no DOE."""
        return self.fix_delay(r) + 0.5

    def yield_pause(self, r):
        """(e37, MIRLT_YIELD_NOW; three robots in the simulator and on 10-11 Dec: a robot for which no piece fitted
        stood still_pause before EVERY creep, 157 of 981 stops began right after a creep) The pause before a never-still
        creep, as long as its pose needs: still_pause exists for a picture taken after it stopped; when a search from
        this stand has already found nothing, it is not lost, hung or held, its heading and identity are not in doubt,
        and its newest fix is fresh and within the camera's own noise (2.45 sd, the line remeasure uses) of its own
        pose, a new picture would tell it nothing: no pause, it yields by creeping at once. Derived; DOE: no."""
        full = self.still_pause(r)
        if not YIELD_NOW:
            return full
        nf = r.__dict__.get("nofit_t")
        if nf is None or r.__dict__.get("still_since") is None or nf < r.still_since - 0.01:
            return full
        if r.lost is not None or r.__dict__.get("hd_confirm") is not None or r.__dict__.get("head_unknown") is not None \
                or getattr(r, "tilted", False) or r.__dict__.get("recover") is not None or self.unaccounted_why(r) or \
                r.cam is None or r.own is None or not self.fresh(r):
            return full
        if math.dist(r.own[1:3], r.cam[1:3]) > 2.45 * (self.trust[r.name].cam_sd or 1.0):
            return full
        self.counts["yield_now"] = self.counts.get("yield_now", 0) + 1
        return 0.0

    def creep_target(self, r, p):
        """Its best guess of safety AND being found: back into the readable area (its last fix well inside, or the
        nearest readable spot) when it is outside it; else the middle of the board (furthest from every edge, where
        every camera sees)."""
        ws = self.ws
        if ws is not None and getattr(ws, "limited", False) and ws.edge_dist(*p) < 0.0:
            t_ = r.__dict__.get("last_in") or ws.nearest_allowed(p[0], p[1], HALF)
            if t_ is not None and LOST_PRIORITY:
                # (e18, 4) the nearest readable point no other robot is using
                taken = [self.pos(o) for o in self.R.values() if o is not r and self.pos(o) is not None and
                         o.mode != "gone"]
                if any(math.dist(q, t_[:2]) < PLAN_CC for q in taken):
                    for k in range(1, 6):
                        c_ = ws.nearest_allowed(p[0], p[1], HALF + 4.0 * k)
                        if c_ is not None and not any(math.dist(q, c_) < PLAN_CC for q in taken):
                            t_ = c_
                            break
            if t_ is not None:
                return tuple(t_[:2]), "back into the area the camera reads"
        b = getattr(self.rect, "board", None) or self.rect
        x0, y0, x1, y1 = (float(v) for v in tuple(b)[:4])
        mid = ((x0 + x1) / 2.0, (y0 + y1) / 2.0)
        if edge_dist(self.rect, *p) >= EDGE_CC + CREEP_MAX_CM:
            # already well clear of every edge: safety now means room from the others (several robots creeping to
            # the middle would crowd it): away from the nearest robot, kept clear of the edges
            near = [(math.dist(p, self.pos(o)), self.pos(o)) for o in self.R.values()
                    if o is not r and self.pos(o) is not None and o.mode != "gone"]
            if near:
                d, q = min(near)
                if d > 0.5:
                    tx = p[0] + (p[0] - q[0]) / d * 20.0
                    ty = p[1] + (p[1] - q[1]) / d * 20.0
                    m = EDGE_CC + CREEP_MAX_CM
                    return (min(max(tx, x0 + m), x1 - m), min(max(ty, y0 + m), y1 - m)), \
                        "away from %s, clear of the edges" % min(
                            (o for o in self.R.values() if o is not r and self.pos(o) == q), key=lambda o: 0).name
        return mid, "toward the middle of the board"

    def creep_step(self, r, why):
        """(e17, Nick 12 Nov: "Movement should never settle at 0 ... It's okay if they fall") A small slow move toward
        creep_target from its best position (the camera's when fresh, else its fused / own), step and speed scaled down
        by its uncertainty (UNC0 / (UNC0 + unc)). Reverses when the target is behind it (no turn), else turns on the
        spot first. Keeps the reflex gap to the others' plans (other bearings tried, 45 and 90 deg off); no edge rule
        (a fall is allowed while experimenting). Returns True when a move was sent."""
        p = (r.cam[1], r.cam[2]) if (r.cam is not None and r.lost is None and self.fresh(r)) else self.pos(r)
        if p is None or r.silent:
            return False
        if CREEP_TRACK and self.track_creep(r, p, why):
            return True                     # (e29) near a side: straight back along the camera's track
        h = self.heading(r)
        tgt, words = self.creep_target(r, p)
        dist = math.dist(p, tgt)
        unc = r.bubble if r.lost is not None else self.unc(r)
        f = CREEP_UNC0_CM / (CREEP_UNC0_CM + max(0.0, unc))
        L = max(CREEP_MIN_CM, min(CREEP_MAX_CM * f, max(CREEP_MIN_CM, dist)))
        v = max(CREEP_V_MIN, BACK_V * f)
        brg = math.degrees(math.atan2(tgt[1] - p[1], tgt[0] - p[0])) if dist > 0.5 else h
        near = [(math.dist(p, self.pos(o)), self.pos(o)) for o in self.R.values()
                if o is not r and self.pos(o) is not None and o.mode != "gone"]
        away = None
        if near:
            d0, q0 = min(near)
            if d0 > 0.5:
                away = math.degrees(math.atan2(p[1] - q0[1], p[0] - q0[0]))
        tries = [(brg, off) for off in (0.0, 45.0, -45.0, 90.0, -90.0, 135.0, -135.0, 180.0)]
        if away is not None:
            tries.append((away, None))         # last: straight away from the nearest robot, even inside a reservation
        doubt = self.heading_doubt(r) if DOUBT_NEIGHBOUR else None
        dmode = ""
        if doubt is not None and near:
            # (e18, Nick 12 Nov decision 3) its heading is in doubt and a robot is within reach of a creep
            d0, q0 = min(near)
            o0 = next(o for o in self.R.values() if o is not r and self.pos(o) == q0)
            u0, ur = self.unc(o0), self.unc(r)
            if d0 < PLAN_CC + L + u0:
                if self.confirmed(o0):
                    # the camera has the neighbour: wait for room, unless a creep straight away cannot close the gap
                    # whatever its real heading (doubt under 90 deg: going "away" never closes it; any direction: as
                    # long as the step is shorter than the gap's spare)
                    Ls = L if doubt < 90.0 else d0 - (2 * HALF + REFLEX_GAP) - u0 - ur
                    if Ls >= CREEP_MIN_CM and away is not None:
                        L = min(L, Ls)
                        tries = [(away, 0.0)]
                        words = "straight away from %s (the camera has it; even its worst heading keeps the gap)" % \
                            o0.name
                        dmode = "away"
                        self.counts["doubt_away"] = self.counts.get("doubt_away", 0) + 1
                    elif self.doubt_deadlock(r, o0):
                        r.hd_confirm = None                 # (e21) both wait for each other: this one plans as before
                        return False
                    else:
                        r.busy_until = self.t + self.still_pause(r)
                        r.still_since = self.t              # looked again after the derived pause
                        self.counts["doubt_waits"] = self.counts.get("doubt_waits", 0) + 1
                        if self.t - r.__dict__.get("doubt_said", -1e9) >= 30.0:
                            r.doubt_said = self.t
                            self.event(r, "waits for room", "%s: its heading is in doubt and %s (the camera has it) is "
                                       "%.0f cm away: no creep is safe on any heading; it waits for room" % (
                                           why, o0.name, d0))
                        self.why_zero(r, "waits for room (heading in doubt beside %s)" % o0.name)
                        return False
                else:
                    # the neighbour is not confirmed: creep cautiously (half the step, the slowest speed) away from where
                    # it was last believed to be
                    ql = (o0.cam[1], o0.cam[2]) if o0.cam is not None else q0
                    if math.dist(p, ql) > 0.5:
                        aw = math.degrees(math.atan2(p[1] - ql[1], p[0] - ql[0]))
                        L = max(CREEP_MIN_CM, CAUTIOUS_SHARE * L)
                        v = CREEP_V_MIN
                        tries = [(aw, 0.0), (aw, 30.0), (aw, -30.0), (aw, None)]
                        words = "cautiously away from where %s was last believed to be (%.0f, %.0f)" % (
                            o0.name, ql[0], ql[1])
                        dmode = "cautious"
                        self.counts["doubt_cautious"] = self.counts.get("doubt_cautious", 0) + 1
        unconf = self.pose_unconfirmed(r)
        for base, off in tries:
            b_ = wrap180(base + (off or 0.0))
            back = abs(wrap180(b_ - (h + 180.0))) <= 60.0
            turn = 0.0 if back else wrap180(b_ - h)
            hd = wrap180(h + 180.0) if back else wrap180(h + turn)
            if HEADING_UNKNOWN_SAFE and abs(turn) >= 3.0 and r.__dict__.get("head_unknown") is not None and \
                    self.corner_can_reach(r):
                # (e25b; carry_edge seed 4: a creep turned on the spot 3.9 cm from the edge, after its pose was
                # corrected, and put a corner over) no turn on the spot where a corner can reach, as the ladder (fix 4),
                # while its heading is unknown (for every creep, a lost robot in a corner stood 728 s: lost_long seed 1)
                self.counts["creep_turn_refused"] = self.counts.get("creep_turn_refused", 0) + 1
                continue
            if HEADING_UNKNOWN_SAFE and r.__dict__.get("head_unknown") is not None and \
                    edge_dist(self.rect, *p) - L < HALF + SR.stop_cm(v) + 2.45 * (self.trust[r.name].cam_sd or 1.0):
                # (e25b) its heading is unknown since a far correction: a creep only where the step in ANY direction
                # keeps its body, its stop and the camera's noise on the board (as the heading-confirm crawl)
                self.counts["creep_heading_unknown"] = self.counts.get("creep_heading_unknown", 0) + 1
                continue
            tr = Traj.move(self.t + 0.2 + (turn_s(turn) if turn else 0.0), p, hd, 0.0, L, v, m0=self.margin0(r))
            if not self.creep_edge_ok(r, p, tr.end):
                self.counts["creep_edge_refused"] = self.counts.get("creep_edge_refused", 0) + 1
                continue                       # (e21, 2) no creep without the edge rule
            if FLOW_FIXES and edge_dist(self.rect, *tr.end) < edge_dist(self.rect, *p) - 0.5:
                self.counts["creep_outward_refused"] = self.counts.get("creep_outward_refused", 0) + 1
                continue                       # (coord) net-inward: a creep never ends nearer an edge (10 Dec: undone)
            if UNCONF_REVERSE and back and unconf and edge_dist(self.rect, *tr.end) < edge_dist(self.rect, *p):
                # (e19, audit H4: 5 of the 7 falls were "creep back" after a wrong correction) its pose is not
                # confirmed: no reverse toward an edge (no rear sensor); it turns first instead
                self.counts["unconf_back_refused"] = self.counts.get("unconf_back_refused", 0) + 1
                continue
            if off is None:
                # its start is already inside another robot's reservation (every bearing "blocked"): moving away
                # widens the gap to every robot, so it goes (the reflex still watches)
                end = tr.end
                if math.dist(end, q0) < d0 + 0.5 * L or any(math.dist(end, q) < dq - 0.1 for dq, q in near):
                    continue
            elif any(clearance_profile(tr, o.traj, now=self.t)[-1] < REFLEX_CC for o in self.others(r)):
                continue
            elif CREEP_RESERVED and any(clearance(tr, o.traj, now=self.t) < REFLEX_CC for o in self.others(r)):
                # (e26; 4 Dec 21:52: a creep touched a robot) checked against every other robot's reserved path at
                # every sample time, not its end alone
                self.counts["creep_reservation_refused"] = self.counts.get("creep_reservation_refused", 0) + 1
                continue
            if PARKED_KEEPOUT and not self.parked_ok(r, tr):
                # (e26d; simulator, e26d_parked_case seeds 2, 4, 5: the never-still creep "toward the middle of the
                # board" drove into a parked robot) a creep keeps a parked robot's keep-out as every planned move does
                self.counts["creep_parked_refused"] = self.counts.get("creep_parked_refused", 0) + 1
                continue
            kind = "creep back" if back else "creep"
            mv = dict(kind=kind, cell=None, turn=turn, L=L, v=v, t0=self.t, p0=p, h0=h, h1=wrap180(h + turn),
                      end=tr.end, phase="turn", n=r.n_moves + 1, drive_id=None, turn_id=None, t_drive=None,
                      adj_scale=1.0, rev=back)
            if abs(turn) >= 3.0:
                mv["turn_id"] = self.send_step(r, "fs %%d T %.2f -" % wrap180(h + turn))
            mv["drive_id"] = self.send_step(r, "fs %%d D %.2f %.2f %.2f %.2f %.2f %.2f %d -" % (
                p[0], p[1], tr.end[0], tr.end[1], wrap180(h + turn), v, 1 if back else 0))
            r.move, r.traj, r.mode, r.queue = mv, tr, "move", []
            r.n_moves += 1
            r.creep_n = r.__dict__.get("creep_n", 0) + 1
            self.counts["creeps"] = self.counts.get("creeps", 0) + 1
            last = r.__dict__.get("creep_said", -1e9)
            if self.t - last >= 30.0:
                r.creep_said = self.t
                self.event(r, "creeps", "%s: %.0f cm at %.1f cm/s %s (%s; its doubt %.1f cm)" % (
                    why, L, v, words, "reversing" if back else "turning %.0f deg first" % turn, unc))
            self.log("creep", dict(t=round(self.t, 2), robot=r.name, why=why, L_cm=round(L, 1), v=round(v, 1),
                                   unc_cm=round(unc, 1), x=round(p[0], 1), y=round(p[1], 1), tx=round(tgt[0], 1),
                                   ty=round(tgt[1], 1), off_deg=off if off is not None else "away", back=int(back),
                                   doubt=dmode))
            self.why_zero(r, "creep (%s)" % why)
            self.pump(r)
            return True
        r.busy_until = self.t + 0.5                     # every way is another robot's: a brief pause
        if self.recovering(r):
            self.ask_room(r, p, tgt)                    # (e18, 4) a lost robot first: the one in its way moves
        return False

    def track_creep(self, r, p, why):
        """(e29, MIRLT_CREEP_TRACK; 10 Dec: Right's heading was 90-135 deg wrong near a side and its never-still creeps,
        aimed by that heading, walked it 43 cm to the bottom side where it hung 20 min) Near a side, a creep goes back
        the way the CAMERA saw it come: a straight reverse with no turn retraces the robot's last forward drive whatever
        its heading belief, because the robot reverses along its own body. Taken only when (1) the camera's track over
        the last TRACK_S shows it came from further in, (2) its own wheels drove forward over that stretch and its gyro
        turned under TRACK_TURN_DEG (so the reverse runs back over it), (3) the reversed stretch keeps the others'
        reservations. Returns True when sent."""
        if r.lost is not None or r.cam is None or not self.fresh(r) or r.own is None:
            return False
        if self.t - max(r.__dict__.get("lifted_t", -1e9), r.__dict__.get("kidnap_t", -1e9)) < TRACK_S:
            return False                    # (e29 audit, e28-item8: after a hand move the track is not its own drive)
        e_now = edge_dist(self.rect, *p)
        unc = self.unc(r)
        if unc > e_now:
            return False                    # (e29 audit) its doubt reaches the side: no reverse on a track it may not be on
        f = CREEP_UNC0_CM / (CREEP_UNC0_CM + max(0.0, unc))
        if e_now > self.need_cm(r, None, True) + CREEP_MAX_CM:
            return False                    # not near a side: the usual creep
        hist = [q for q in r.cam_hist if self.t - TRACK_S <= q[0] <= r.cam[0] - 0.3]
        best = None
        for q in hist:                      # the oldest sighting further in that its last straight stretch reaches
            oa, ob = self.own_at(r, q[0]), r.own[1:4]
            if oa is None or oa[2] is None:
                continue
            if abs(wrap180(ob[2] - oa[2])) > TRACK_TURN_DEG:
                continue                    # it turned since: a reverse would not retrace it
            hr = math.radians(ob[2])
            fwd = (ob[0] - oa[0]) * math.cos(hr) + (ob[1] - oa[1]) * math.sin(hr)
            if fwd < CREEP_MIN_CM or edge_dist(self.rect, q[1], q[2]) <= e_now + 1.0:
                continue                    # it did not drive forward to here, or that spot is no further in
            dc = math.hypot(p[0] - q[1], p[1] - q[2])
            if abs(dc - fwd) > max(TRACK_AGREE_CM, 0.3 * fwd):
                continue                    # (e29 audit) the camera's stretch is not what its wheels drove (a hand moved it,
                                            # a slip): reversing would not retrace it
            best = q
            break
        if best is None:
            return False
        d = math.dist(p, best[1:3])
        L = max(CREEP_MIN_CM, min(CREEP_MAX_CM * f, d))
        v = max(CREEP_V_MIN, BACK_V * f)
        ux, uy = (best[1] - p[0]) / d, (best[2] - p[1]) / d
        bear = math.degrees(math.atan2(uy, ux))
        tr = Traj.move(self.t + 0.2, p, bear, 0.0, L, v, m0=self.margin0(r))
        if edge_dist(self.rect, *tr.end) <= e_now:
            return False                    # never ends nearer a side (the rescue rule, MIRLT_RESCUE_EDGE's)
        if any(clearance(tr, o.traj, now=self.t) < REFLEX_CC for o in self.others(r)):
            self.counts["track_creep_blocked"] = self.counts.get("track_creep_blocked", 0) + 1
            return False
        q0 = self.pos(r) or p
        h = self.heading(r)
        hr = math.radians(h)
        x1, y1 = q0[0] - L * math.cos(hr), q0[1] - L * math.sin(hr)   # in its own frame: straight back, no turn
        mv = dict(kind="creep back", cell=None, turn=0.0, L=L, v=v, t0=self.t, p0=p, h0=h, h1=h, end=tr.end,
                  phase="turn", n=r.n_moves + 1, drive_id=None, turn_id=None, t_drive=None, adj_scale=1.0, rev=True,
                  track=True)
        mv["drive_id"] = self.send_step(r, "fs %%d D %.2f %.2f %.2f %.2f %.2f %.2f 1 -" % (q0[0], q0[1], x1, y1, h, v))
        r.move, r.traj, r.mode, r.queue = mv, tr, "move", []
        r.n_moves += 1
        self.counts["creeps"] = self.counts.get("creeps", 0) + 1
        self.counts["track_creeps"] = self.counts.get("track_creeps", 0) + 1
        self.log("creep", dict(t=round(self.t, 2), robot=r.name, why=why, L_cm=round(L, 1), v=round(v, 1),
                               unc_cm=round(unc, 1), x=round(p[0], 1), y=round(p[1], 1), tx=round(best[1], 1),
                               ty=round(best[2], 1), off_deg="track", back=1, doubt="camera track"))
        if self.t - r.__dict__.get("creep_said", -1e9) >= 30.0:
            r.creep_said = self.t
            self.event(r, "creeps", "%s: %.0f cm straight back along the camera's track (to %.0f, %.0f; %.1f cm from "
                       "the side), whatever its heading" % (why, L, best[1], best[2], e_now))
        self.why_zero(r, "creep (%s)" % why)
        self.pump(r)
        return True

    def side_heading_watch(self, r):
        """(e29, MIRLT_SIDE_HEADING; 10 Dec: Right's heading 90-135 deg wrong near a side) A trusted camera's heading
        (the motion heading of a camera trusted for heading, r.mh, moved on by its own turn since) more than
        SIDE_HEADING_DEG off its own: its heading is set from the camera (fpose at the camera's spot) at once, not left
        to the firmware's filter, which refuses a fix that far off."""
        mh = r.__dict__.get("mh")
        if mh is None or mh.get("hd_checked") or self.t - mh.get("t_ctrl", -1e9) > 1.0 or r.own is None or \
                r.lost is None and r.cam is None:
            return
        mh["hd_checked"] = True
        if getattr(r, "tilted", False) or r.__dict__.get("recover") is not None:
            return                          # hung: its tilt recovery's own rules
        o_then = self.own_at(r, mh["t"])
        if o_then is None or o_then[2] is None or float(mh.get("sigma") or 99.0) > SIDE_HEADING_SIGMA:
            return
        cam_now = wrap180(mh["th"] + wrap180(r.own[3] - o_then[2]))
        if HEADING_SOURCES and mh.get("t0") is not None:
            why_ = self.heading_src_refused(r, mh["t0"], mh["t"])
            ce = self.chord_err(r, mh["th"], mh["t0"], mh["t"])
            if why_ is None and ce is not None and ce[1] > HEAD_CHORD_TURN_DEG:
                cam_now = wrap180(self.heading(r) + ce[0])       # its own chord over the same curve: corrected
            if why_:
                self.counts["heading_src_refused"] = self.counts.get("heading_src_refused", 0) + 1
                self.log("heading", dict(t=round(self.t, 2), robot=r.name, kind="side reset", what="refused: " + why_,
                                         cam=mh.get("cam"), cam_deg=round(cam_now, 1), own_deg=round(self.heading(r), 1),
                                         L_cm=mh.get("L"), sigma=mh.get("sigma")))
                return
        d = wrap180(cam_now - self.heading(r))
        if abs(d) <= SIDE_HEADING_DEG or self.t - r.__dict__.get("hd_reset_t", -1e9) < SIDE_HEADING_GAP_S:
            return
        if HEADING_CHECK == "derived":
            why = self.side_reset_refused(r, mh, cam_now)
            if why:
                self.counts["heading_resets_refused"] = self.counts.get("heading_resets_refused", 0) + 1
                self.log("heading", dict(t=round(self.t, 2), robot=r.name, what="side reset refused: " + why,
                                         cam=mh.get("cam"), cam_deg=round(cam_now, 1), own_deg=round(self.heading(r), 1),
                                         L_cm=mh.get("L"), sigma=mh.get("sigma")))
                return
        r.hd_reset_t = self.t
        self.counts["heading_resets"] = self.counts.get("heading_resets", 0) + 1
        x, y = (r.cam[1], r.cam[2]) if (r.cam is not None and r.lost is None) else self.pos(r)
        tp = r.cam[0] if r.cam is not None else self.t
        e_ = edge_dist(self.rect, x, y)
        if self.send_fpose(r, tp, x, y, cam_now, 1.0, max(3.0, float(mh.get("sigma") or 5.0)), "heading reset"):
            r.__dict__.pop("head_unknown", None)
            self.event(r, "heading reset", "the camera sees it head %.0f deg, its own heading said %.0f (%.0f deg off, "
                       "%.0f cm from the nearest side): set from the camera" % (cam_now, self.heading(r), d, e_))

    def side_reset_refused(self, r, mh, cam_now):
        """(e32, MIRLT_HEADING_GATE=derived; 08:31: a wrong 161 deg reset from 1.1 cm of a one-wheel pivot, 4 of 5
        resets ~180 deg) Why a camera's motion heading may not reset its heading, or None: its stretch shorter than
        SIDE_MIN_CM or 8 of the camera's noise sigmas; its own wheels did not drive it FORWARD that far, straight (own
        turn under 15 deg); a wheel stalled during it; the other camera's fresh motion heading disagreeing."""
        L = float(mh.get("L") or 0.0)
        sg = None
        try:
            sg = self.mheading.sigma_cam(mh.get("cam")) if getattr(self, "mheading", None) is not None else None
        except Exception:  # noqa: BLE001
            sg = None
        need = max(SIDE_MIN_CM, 8.0 * float(sg or 0.0))
        if L < need:
            return "a %.1f cm stretch (needs %.1f cm)" % (L, need)
        t0, t1 = mh.get("t0"), mh.get("t")
        if t0 is not None and t1 is not None:
            a, b = self.own_at(r, t0), self.own_at(r, t1)
            if a is not None and b is not None and a[2] is not None and b[2] is not None:
                hr = math.radians(a[2])
                fwd = (b[0] - a[0]) * math.cos(hr) + (b[1] - a[1]) * math.sin(hr)
                if fwd < 0.8 * need:
                    return "its own wheels drove it %.1f cm forward in that stretch (needs %.1f)" % (fwd, 0.8 * need)
                if abs(wrap180(b[2] - a[2])) > 15.0:
                    return "it turned %.0f deg in that stretch (a pivot, not a straight drive)" % abs(wrap180(b[2] - a[2]))
            st = r.__dict__.get("stall_st") or {}
            if st.get("t0") is not None and st.get("kind") and st["t0"] <= t1 and (st.get("t_last") or t1) >= t0:
                return "a wheel stalled during that stretch (%s)" % st["kind"]
        for ck, m in (r.__dict__.get("mh_cam") or {}).items():
            if ck == mh.get("cam") or self.t - m.get("t_ctrl", -1e9) > MH_FRESH_S:
                continue
            o_ = self.own_at(r, m["t"])
            if o_ is None or o_[2] is None or r.own is None:
                continue
            other = wrap180(m["th"] + wrap180(r.own[3] - o_[2]))
            lim = max(SIDE_AGREE_DEG, 3.0 * math.hypot(float(m.get("sigma") or 0.0), float(mh.get("sigma") or 0.0)))
            if abs(wrap180(other - cam_now)) > lim:
                return "the %s camera sees it head %.0f deg, the %s camera %.0f" % (ck, other, mh.get("cam"), cam_now)
        return None

    def edge_guard_heading(self, r, info):
        """(e29, MIRLT_SIDE_HEADING) Its own edge guard saw a drop AHEAD (a step failed 'plywood edge'): its nose points
        at a side. When its heading points away from the nearest side (over 90 deg from that side's outward direction)
        its heading is wrong: set to face that side (doubt 45 deg) and confirmed by a camera crawl before it plans on it."""
        p = (r.cam[1], r.cam[2]) if (r.cam is not None and r.lost is None) else self.pos(r)
        if p is None:
            return
        if getattr(r, "tilted", False) or r.__dict__.get("recover") is not None:
            return                          # hung: its tilt recovery's own rules (a corner hang's low end is not a side's)
        x0, y0, x1, y1 = float(self.rect[0]), float(self.rect[1]), float(self.rect[2]), float(self.rect[3])
        sides = sorted([(p[0] - x0, 180.0), (x1 - p[0], 0.0), (p[1] - y0, -90.0), (y1 - p[1], 90.0)])
        dist, normal = sides[0]
        reach = BODY + FOLLOW_LOOK_CM_E29
        if dist > reach or sides[1][0] <= reach:
            return                          # no side within its guard's reach, or a corner (two sides: which one?)
        h = self.heading(r)
        off = wrap180(h - normal)
        self.counts["edge_guard_evidence"] = self.counts.get("edge_guard_evidence", 0) + 1
        if abs(off) <= 90.0:
            return                          # its heading agrees: facing that side
        self.counts["edge_guard_heading"] = self.counts.get("edge_guard_heading", 0) + 1
        if self.send_fpose(r, r.cam[0] if r.cam is not None else self.t, p[0], p[1], normal, 1.0, 45.0,
                           "edge guard heading"):
            if r.__dict__.get("hd_confirm") is None:
                r.hd_confirm = dict(t=self.t, why="its edge guard saw a drop ahead while its heading pointed %.0f deg "
                                    "away from the nearest side" % abs(off), tries=0, stage=None)
            self.event(r, "heading doubted", "its edge guard saw a drop ahead (%s) %.0f cm from a side, but its heading "
                       "%.0f pointed %.0f deg away from it: set to face that side (%.0f), confirmed by the camera next" % (
                           info[:40], dist, h, abs(off), normal))

    STUCK_N = 2              # (e19, H5) this many moves in a row that did not move = stuck (one can be the camera's
                             # noise). Chosen; DOE: no (any small count works: it only decides who may take the token)

    def stuck(self, r):
        """(e19, audit H5/H6) r cannot move now: tilted, inside a tilt recovery, or its last STUCK_N moves did not
        move (fast_done's verdict: the camera and its own sensors saw no motion)."""
        return bool(getattr(r, "tilted", False) or r.__dict__.get("recover") is not None or
                    r.__dict__.get("nomove_n", 0) >= self.STUCK_N)

    def id_pause_s(self, r):
        """(e19) How long an unnamed robot pauses while it is being identified: the layer's steady time, one wiggle's
        watch (1.6 x its length) and the fix's delay with half a second to settle. Derived; DOE: no."""
        import tracking_layer as TL_
        fd = self.fix_delay(r)
        if DOUBT_BOUND:      # (e25, fix 5) the fleet's quickest measured answer, not a lost robot's own long gaps
            fd = min([fd] + [self.fix_delay(o) for o in self.R.values() if len(o.__dict__.get("fix_ages", [])) >= 5 and
                             o.mode not in ("out", "gone")])
        return TL_.STEADY_S + 1.6 * TL_.WIGGLE_S + fd + 0.5

    def never_still_watch(self, r):
        """(e17) Every tick: a robot that has stood idle longer than still_pause (held at an edge, unsure, needing a
        hand, waiting for a heading check's room, put down at an edge, tilted with no way back, outside the readable
        area with no return found) creeps. Not while it waits for a heading check's measurement or a short pause the
        run asked for itself under that pause; never one that is silent, parked, out, or at its battery floor."""
        if not self.unaccounted_why(r):
            r.id_pause_from = None              # (e19) accounted again: a later loss pauses again
        if not self.never_still or r.mode != "idle" or r.move is not None:
            r.still_since = None
            return
        if r.__dict__.get("still_since") is None:
            r.still_since = self.t
            return
        if r.silent or getattr(r, "held", None) or (r.battery is not None and r.battery <= self.floor) or \
                self.pos(r) is None:
            return
        hc = r.__dict__.get("hd_confirm")
        if hc is not None and hc.get("stage") == "measure":
            return
        if HANG_GROW and getattr(r, "tilted", False) and self.tilt_recovery:
            return                  # (e19, H6) tilted: its recovery rounds move it (a creep would be refused while tilted)
        if self.t < r.__dict__.get("id_hold_until", -1e9):
            return                  # (e18) a measurement pause: the layer watches its identity move (bounded)
        if STAGES and not LOST_CREEP and (r.__dict__.get("search") is not None or (
                r.lost is not None and self.blind_stop(r, self.pos(r), 5.0))):
            return                  # (e21, 2) at its blind limit the veer step or the search moves it, never a creep
        if self.t < (r.__dict__.get("search_hold_until") or -1e9):
            return                  # (e21, 2) holding still while a robot near it is searched for
        if self.unaccounted_why(r) and self.t < self.__dict__.get("id_watch_until", -1e9):
            # (e18, found by the identity batch) while ANY robot's identity move is watched, no other unaccounted robot
            # creeps: its moving sighting read as "the one that turned" and named the wrong robot (a swap)
            return
        if TRAIN_PURSUIT and COORD == "train" and r.curve and r.__dict__.get("pc_gen") is not None and \
                r.lost is None and not getattr(r, "tilted", False):
            # (e30, MIRLT_TRAIN_PURSUIT) its search for the next piece is still going (paused for the tick's budget):
            # it is planned first next tick; a creep now would throw that search away and stand it again
            self.counts["creep_waits_search"] = self.counts.get("creep_waits_search", 0) + 1
            return
        yp = self.yield_pause(r)
        if self.t - r.still_since < yp:
            return
        why = self.edge_stuck_why(r) or self.unaccounted_why(r) or (
            "waits for room to check its heading" if hc is not None else
            "yields (no piece fits)" if (YIELD_NOW and yp == 0.0) else "stood still")
        if self.unaccounted_why(r):
            # (e18, found by the identity batch) two or more robots unaccounted: ONE creeps at a time (the one that crept
            # longest ago), so every creep shows the camera which sighting is which. Before: both crept toward the
            # middle together, the camera saw two spots follow two own poses alike, and the reacquire's motion check
            # took the other robot's spot (a swap in both e17 and e18 runs)
            un = [o for o in self.R.values() if o.mode not in ("out", "gone", "start") and self.unaccounted_why(o)]
            if ID_PAUSE and len(un) >= 2:
                # (e19, MIRLT_ID_PAUSE; Nick's answer pending) while it is being identified it pauses: the camera needs
                # its spot steady (STEADY_S) and one identity move watched; then never still resumes
                if r.__dict__.get("id_pause_from") is None:
                    r.id_pause_from = self.t
                if self.t - r.id_pause_from < self.id_pause_s(r):
                    self.counts["id_pauses"] = self.counts.get("id_pauses", 0) + 1
                    return
            if len(un) >= 2 and not self.stuck(r):
                # (e19, audit H5: the hard simulator's 311 s stand, skew seed 2: Right refused in 5,794 of 5,912 ticks
                # because hung Left re-crept in vain and so held the token for good) the token stands only while its
                # holder's creep is really under way: a holder that is stuck (tilted, recovering, or its last moves did
                # not move), idle again, or out releases it at once
                tok = self.__dict__.get("creep_token")
                holder = self.R.get(tok[0]) if tok is not None else None
                if tok is not None and tok[0] != r.name and self.t < tok[1] and holder is not None and \
                        not self.stuck(holder) and holder.move is not None and \
                        str(holder.move.get("kind", "")).startswith("creep"):
                    return
                # only robots that can creep now take turns (a held, silent, battery-floor or stuck robot never takes
                # a turn: the e18 stress re-run found Center starved 22 min behind a held Left); and none waits more
                # than three of its pauses for its turn
                able = [o for o in un if o.mode == "idle" and o.move is None and not o.silent and
                        not getattr(o, "held", None) and self.pos(o) is not None and not self.stuck(o) and
                        not (o.battery is not None and o.battery <= self.floor)]
                first = min(able or [r], key=lambda o: (o.__dict__.get("creep_last", -1e9), o.rank))
                if first is not r and self.t - r.still_since < 3.0 * self.still_pause(r):
                    return
        if TRAIN_PURSUIT and COORD == "train" and r.curve and r.lost is None and not getattr(r, "tilted", False) and \
                r.__dict__.get("recover") is None and hc is None and r.__dict__.get("head_unknown") is None and \
                not self.unaccounted_why(r) and self.train_crawl(r):
            # (its heading in doubt or its identity unproven: the creep's own rules for those, e18 / e25b)
            r.still_since = None                # (e30) back onto the loop by pursuit, not a creep
            return
        if self.creep_step(r, why):
            r.still_since = None
            r.creep_last = self.t
            if r.move is not None and not self.stuck(r):           # (e19, H5) a stuck robot never takes the token
                mv = r.move
                self.creep_token = (r.name, self.t + turn_s(mv.get("turn", 0.0)) + drive_s(mv.get("L", 0.0),
                                                                                         mv.get("v", 2.0)) +
                                    self.fix_delay(r) + 0.5)

    # -- (e17, 2) a camera-confirmed heading after a heading re-set --------------------------------------------------
    def heading_confirm_step(self, r):
        """After an off-plan heading re-set (or a large correction), the next move is a short slow straight crawl
        whose direction the camera measures: within HD_CONFIRM_DEG of its own heading = confirmed; else its heading is
        set from the camera (standing: nothing turns under the fpose) and checked again. The crawl's length is derived
        from the camera's noise on this robot (sqrt 2 x sigma / sqrt n / tan(HD_CONFIRM_DEG / 2), n fixes averaged at
        each end), 6-12 cm, and made only where that length in ANY direction keeps the derived edge clearance and the
        other robots' gap (its heading is what is in doubt). No room: the next move is planned as before, said."""
        hc = r.hd_confirm
        p = self.pos(r)
        if HDC_UNSTICK:
            if hc.get("stage") == "crawl" and (r.move is None or r.move.get("kind") != "hdconfirm"):
                # (e33; 19:05 at 67.6 min: the crawl was ended by a halt for a cross-timed dropped piece, end_move ran
                # without hdconfirm_over, and the check stood at "crawl" for 2.9 h, blocking every roaming piece)
                self.hdc_crawl_ended(r, "no crawl is running (it was ended from outside)")
                return
            if self.hdc_blocked_too_long(r, hc):
                return
        if hc.get("stage") is None and self.mh_settles(r, hc):
            return                                  # (e20, 2) its own driving since the doubt already measured it
        if hc.get("stage") is None:
            if not self.fresh(r) or r.cam is None:
                r.busy_until = self.t + 0.3
                return
            c0 = [q for q in r.cam_hist if q[0] >= self.t - 1.5 and q[0] >= hc.get("t_idle", hc["t"])]
            if len(c0) < 2:
                hc.setdefault("t_idle", self.t)
                r.busy_until = self.t + 0.3
                return
            sx = sum(q[1] for q in c0) / len(c0)
            sy = sum(q[2] for q in c0) / len(c0)
            sd = math.sqrt(sum((q[1] - sx) ** 2 + (q[2] - sy) ** 2 for q in c0) / len(c0))
            sig = max(0.3, sd)
            L = min(HD_CONFIRM_MAX_CM, max(6.0, math.sqrt(2.0) * sig / math.sqrt(3.0) /
                                           math.tan(math.radians(HD_CONFIRM_DEG / 2.0))))
            need = self.need_cm(r, BACK_V, True) + L
            crowd = any(math.dist(self.pos(o), p) < PLAN_CC + L for o in self.R.values()
                        if o is not r and self.pos(o) is not None and o.mode != "gone")
            if crowd and HEADING_HAZARD:
                # (e28, 7; 5 Dec: Left's check waited 3 h for room beside hung Center, 24 cm away) the room a crawl in ANY
                # direction really has: the bodies' circles, the other's doubt and the out-and-back's gap; the crawl is
                # shortened to it down to what the camera can still measure (ID_MOVE_CM), never longer than derived above
                room = min(math.dist(self.pos(o), p) - 2 * HALF - OB_GAP_CM - (self.unc(o) if o.lost is None else
                                                                                 self.reflex_bubble(o))
                           for o in self.R.values() if o is not r and self.pos(o) is not None and o.mode != "gone")
                if room >= max(ID_MOVE_CM, 3.0):
                    L = min(L, room)
                    need = self.need_cm(r, BACK_V, True) + L
                    crowd = False
                    self.counts["hd_confirm_short"] = self.counts.get("hd_confirm_short", 0) + 1
            if crowd and self.doubt_deadlock(r):
                r.hd_confirm = None                     # (e21) both wait for each other: this one plans as before
                return
            if crowd:
                # another robot within reach of a crawl in some direction: it waits for room (they roam on); a move
                # on a doubtful heading next to a robot is how 08:48 pushed Right off the board
                if not hc.get("said_wait"):
                    hc["said_wait"] = True
                    self.counts["hd_confirm_waits"] = self.counts.get("hd_confirm_waits", 0) + 1
                    self.event(r, "heading check waits", "its heading is in doubt (%s) and a robot is within %.0f cm: "
                               "it stands until there is room for a %.0f cm check" % (hc["why"], PLAN_CC + L, L))
                r.busy_until = self.t + 1.0
                return
            if edge_dist(self.rect, *p) < need:
                r.hd_confirm = None
                self.counts["hd_confirm_no_room"] = self.counts.get("hd_confirm_no_room", 0) + 1
                self.event(r, "heading not confirmed", "no room for a %.0f cm heading check here (near an edge): the "
                           "next move is planned as before (the edge rule with its doubt)" % L)
                return
            h = self.heading(r)
            tr = Traj.move(self.t + 0.2, p, h, 0.0, L, BACK_V, m0=self.margin0(r) + L)
            mv = dict(kind="hdconfirm", cell=None, turn=0.0, L=L, v=BACK_V, t0=self.t, p0=p, h0=h, h1=h,
                      end=tr.end, phase="turn", n=r.n_moves + 1, drive_id=None, turn_id=None, t_drive=None,
                      adj_scale=1.0, rev=False)
            mv["drive_id"] = self.send_step(r, "fs %%d D %.2f %.2f %.2f %.2f %.2f %.2f 0 -" % (
                p[0], p[1], tr.end[0], tr.end[1], h, BACK_V))
            # (e28 b; night seed 4: shortened crawls of 3-5 cm set headings from a line the camera's noise could not
            # resolve, 5 points of driving lost) what this crawl can resolve: its derived precision at this length
            prec = 2.0 * math.degrees(math.atan(math.sqrt(2.0) * sig / math.sqrt(3.0) / max(L, 1e-3)))
            hc.update(stage="crawl", c0=(sx, sy), L=L, h_own=h, prec=prec,
                      t_c0=sum(q[0] for q in c0) / len(c0))       # (e33) when the start was seen
            r.move, r.traj, r.mode = mv, tr, "move"
            r.n_moves += 1
            self.counts["hd_confirm_crawls"] = self.counts.get("hd_confirm_crawls", 0) + 1
            self.pump(r)
            return
        if hc["stage"] == "measure":
            c1 = [q for q in r.cam_hist if q[0] >= hc["t_end"] - 0.05]
            if len(c1) < 2 and self.t - hc["t_end"] < 3.0:
                r.busy_until = self.t + 0.2
                return
            if not c1:
                hc["stage"] = None
                hc["tries"] += 1
                return
            ex = sum(q[1] for q in c1) / len(c1)
            ey = sum(q[2] for q in c1) / len(c1)
            moved = math.hypot(ex - hc["c0"][0], ey - hc["c0"][1])
            hc["tries"] += 1
            if moved < 0.5 * hc["L"]:
                self.event(r, "heading not confirmed", "the camera saw it move only %.1f cm of %.0f" % (moved, hc["L"]))
                if hc["tries"] >= 3:
                    r.hd_confirm = None
                else:
                    hc["stage"] = None
                return
            cam_h = math.degrees(math.atan2(ey - hc["c0"][1], ex - hc["c0"][0]))
            err = wrap180(cam_h - hc["h_own"])
            if HEADING_SOURCES and hc.get("t_c0") is not None:
                t_c1 = sum(q[0] for q in c1) / len(c1)
                why_ = self.heading_src_refused(r, hc["t_c0"], t_c1)
                ce = self.chord_err(r, cam_h, hc["t_c0"], t_c1)
                if why_ is None and moved > hc["L"] + max(3.0, 0.25 * hc["L"]):
                    why_ = "the camera saw it go %.1f cm on a %.0f cm crawl (pushed or a stale start)" % (moved, hc["L"])
                if why_:
                    self.counts["heading_src_refused"] = self.counts.get("heading_src_refused", 0) + 1
                    self.log("heading", dict(t=round(self.t, 2), robot=r.name, kind="confirm crawl",
                                             what="refused: " + why_, moved_cm=round(moved, 1), in_a_row=hc["tries"]))
                    hc["stage"] = None
                    if hc["tries"] >= HDC_MAX_CRAWLS:
                        r.hd_confirm = None
                    return
                if ce is not None and ce[1] > HEAD_CHORD_TURN_DEG:
                    err = ce[0]                         # (e33) the crawl curved: against its own chord
                    self.counts["heading_chord_corrected"] = self.counts.get("heading_chord_corrected", 0) + 1
            self.log("heading", dict(t=round(self.t, 2), robot=r.name, kind="confirm crawl", err_deg=round(err, 1),
                                     moved_cm=round(moved, 1), in_a_row=hc["tries"]))
            if HEADING_HAZARD and hc.get("prec", 0.0) > HD_CONFIRM_DEG and abs(err) <= hc["prec"]:
                # (e28 b) a shortened crawl that cannot tell its heading from the camera's line within its own
                # precision: neither confirmed nor set; it is checked again (a full crawl once there is room)
                hc["stage"] = None
                if hc["tries"] >= 3:
                    r.hd_confirm = None                 # as the other unfinished checks: planned as before
                self.counts["hd_confirm_unresolved"] = self.counts.get("hd_confirm_unresolved", 0) + 1
                return
            if abs(err) <= HD_CONFIRM_DEG:
                r.hd_confirm = None
                r.head_unknown = None                   # (e21) the camera saw its heading
                self.counts["hd_confirmed"] = self.counts.get("hd_confirmed", 0) + 1
                self.event(r, "heading confirmed", "a %.0f cm crawl: the camera saw it go %.0f deg, its own heading "
                           "%.0f (%.1f off)" % (moved, cam_h, hc["h_own"], err))
                return
            h = wrap180(self.heading(r) + err)
            self.out(r, "fpose %.2f %.2f %.2f 1.0 3.0" % (ex, ey, h))
            r.fpose_t = self.t
            r.head_unknown = None                       # (e21) set from what the camera saw
            if abs(err) >= 90.0:
                self.counts["heading_flips_caught"] = self.counts.get("heading_flips_caught", 0) + 1
            self.counts["hd_confirm_set"] = self.counts.get("hd_confirm_set", 0) + 1
            self.event(r, "heading set", "a %.0f cm crawl: the camera saw it go %.0f deg, its own heading said %.0f: "
                       "its heading set from the camera and checked again" % (moved, cam_h, hc["h_own"]))
            if hc["tries"] >= 3:
                r.hd_confirm = None
            else:
                hc["stage"] = None
                hc["t_idle"] = self.t + 0.3

    def hdc_crawl_ended(self, r, why):
        """(e33, MIRLT_HDCHECK_UNSTICK) A heading-check crawl that ended without its own report (a halt, end_move, a
        restart): the check starts again from the top, counted as one of its HDC_MAX_CRAWLS crawls; after that many the
        robot plans as before with the doubt in the edge rule (the e17 rule for checks that could not finish)."""
        hc = r.__dict__.get("hd_confirm")
        if hc is None:
            return
        hc["tries"] = hc.get("tries", 0) + 1
        hc["stage"] = None
        hc.pop("c0", None)
        hc["t_idle"] = self.t + 0.3
        self.counts["hd_confirm_unstuck"] = self.counts.get("hd_confirm_unstuck", 0) + 1
        if hc["tries"] >= HDC_MAX_CRAWLS:
            r.hd_confirm = None
            self.event(r, "heading not confirmed", "its check crawl ended from outside (%s), %d crawls tried: the next "
                       "move is planned as before (the edge rule with its doubt)" % (why, hc["tries"]))
        else:
            self.event(r, "heading check again", "its check crawl ended from outside (%s): the check starts again "
                       "(crawl %d of at most %d)" % (why, hc["tries"] + 1, HDC_MAX_CRAWLS))

    def hdc_blocked_too_long(self, r, hc):
        """(e33) A heading doubt may hold back roaming at most half the robot's derived no-roaming time (roam_n_s): then
        the check is dropped and it plans as before with the doubt in the edge rule. True when dropped."""
        lim = 0.5 * self.roam_n_s(r)
        if self.t - hc.get("t", self.t) <= lim:
            return False
        r.hd_confirm = None
        self.counts["hd_confirm_timeboxed"] = self.counts.get("hd_confirm_timeboxed", 0) + 1
        self.event(r, "heading not confirmed", "its heading check has held back roaming for %.0f s (half its derived "
                   "no-roaming limit): the next move is planned as before (the edge rule with its doubt)" % (
                       self.t - hc.get("t", self.t)))
        return True

    # -- (e33) no roaming piece for N ------------------------------------------------------------------------------
    def roam_n_s(self, r):
        """(e33) N: how long a robot may go without a roaming piece before it is said and pushed. ROAM_N_FLOOR_S (derived
        from the 11 Dec runs' normal gaps), or ROAM_N_K x its own 99.9th percentile gap once it has 200."""
        g = r.__dict__.get("roam_gaps") or []
        if len(g) >= 200:
            s_ = sorted(g)
            return max(ROAM_N_FLOOR_S, ROAM_N_K * s_[int(0.999 * (len(s_) - 1))])
        return ROAM_N_FLOOR_S

    def roam_watch(self, r):
        """(e33, MIRLT_ROAM_ALARM; 19:05: Right made only creeps and out-and-backs for 2.9 h and no alarm fired because
        the creeps kept it moving) Each tick: a roaming piece running (ROAM_KINDS) sets roam_last; a gap that ends is
        kept (roam_gaps); time since the last roaming piece past roam_n_s is said once, logged with what held it back
        (roam.csv), pushed, and a heading check still pending is dropped (the doubt stays in the edge rule)."""
        mv = r.move
        k_ = str(mv.get("kind", "")) if mv is not None else ""
        if mv is not None and mv.get("rev") and mv.get("t_drive") is not None:
            r.rev_t0 = mv["t_drive"]                 # (e33) a reverse's start (heading_src_refused)
        kh = r.__dict__.setdefault("kind_hist", [])
        if not kh or kh[-1][1] != k_:
            kh.append((self.t, k_))           # (e33) what it ran when (the old clock's motion refusal reads it)
            del kh[:-400]
        if r.__dict__.get("roam_last") is None:
            r.roam_last = self.t
        if r.mode in ("out", "gone") or r.__dict__.get("wheel_failed"):
            r.roam_last = self.t
            return
        if mv is not None and str(mv.get("kind", "")).startswith(ROAM_KINDS):
            gap = self.t - r.roam_last
            if gap > 0.5:
                g = r.__dict__.setdefault("roam_gaps", [])
                g.append(gap)
                del g[:-2000]
            r.roam_gap_max = max(r.__dict__.get("roam_gap_max", 0.0), gap)
            r.roam_last = self.t
            if r.__dict__.get("roam_alarm") is not None:
                self.event(r, "roaming again", "a roaming piece after %.0f s without one" % gap)
                self.log("roam", dict(t=round(self.t, 2), robot=r.name, what="roaming again", gap_s=round(gap, 1),
                                      n_s=round(self.roam_n_s(r), 1), held_by=""))
                r.roam_alarm = None
            return
        gap = self.t - r.roam_last
        r.roam_gap_open = gap
        n_s = self.roam_n_s(r)
        if not ROAM_ALARM or gap <= n_s or r.__dict__.get("roam_alarm") is not None:
            return
        held = [k for k in ("hd_confirm", "unsure", "make_room", "probe_ret", "recover", "hd_drive", "held", "late",
                            "back_off", "head_unknown") if r.__dict__.get(k) is not None]
        if r.lost is not None:
            held.append("lost")
        if getattr(r, "tilted", False):
            held.append("tilted")
        hc = r.__dict__.get("hd_confirm")
        r.roam_alarm = self.t
        self.counts["roam_alarms"] = self.counts.get("roam_alarms", 0) + 1
        words = "%s has made no roaming piece for %.0f s (limit %.0f s, from its normal gaps); held by: %s%s" % (
            r.name, gap, n_s, ", ".join(held) or "nothing named", (" (heading check at stage %s: dropped, it plans with "
                                                                    "the doubt in the edge rule)" % hc.get("stage"))
            if hc is not None else "")
        self.event(r, "NOT ROAMING", words)
        self.log("roam", dict(t=round(self.t, 2), robot=r.name, what="not roaming", gap_s=round(gap, 1),
                              n_s=round(n_s, 1), held_by=";".join(held)))
        if hc is not None:
            r.hd_confirm = None
        try:
            import notify as NT
            NT.push("%s: NOT ROAMING" % r.name, words, tag="hang")
        except Exception:  # noqa: BLE001  (a push never stops a run)
            pass

    def hdconfirm_over(self, r, mv, state):
        r.move = None
        r.mode = "idle"
        for st in r.steps.values():
            if st["status"] in ("queued_local", "sent", "acked", "started"):
                st["status"] = "dropped"
        hc = r.__dict__.get("hd_confirm")
        if hc is None:
            return
        if "c0" not in hc:                       # (e21) a new check was asked while this crawl ran: it starts afresh
            hc["stage"] = None
            return
        hc["stage"] = "measure"
        hc["t_end"] = self.t
        r.busy_until = self.t + 0.2

    # -- (e20) learned camera trust and heading from motion -------------------------------------------------------------
    def learn_weight(self, r, x, y):
        """(e20, Nick: the odometry record must not learn from a camera that is not trusted for that job and area) The
        weight of the camera that made r's last fix for teaching r's odometry record: 1 when no camera is named (as e19)
        or MIRLT_ODO_LEARN_TRUST=e19; else its trust for position at (x, y) (0 unless trusted)."""
        fc = r.__dict__.get("fix_cam")
        if ODO_LEARN == "e19" or self.camtrust is None or not fc or fc[0] is None:
            return 1.0
        return self.camtrust.teach_weight(fc[0], fc[1], "position", x, y, fc[2])

    def motion_heading(self, r, t, x, y, cam=None, method=None, light=None):
        """(e20, 2) Heading from motion on every camera: while r drives straight on its own command (forward or back), the
        camera's line of sightings gives its heading (camera_trust.MotionHeading, its precision from that camera's
        measured noise across the line and the distance). Each finished stretch is (a) evidence for that camera's
        heading trust against its own gyro heading while that is sure, (b) a heading source: kept for the next fix when
        the camera is trusted for heading there, and (c) what settles a heading in doubt without a crawl."""
        fc = (cam, method or "motion", light) if cam is not None else (r.__dict__.get("fix_cam") or (None, "motion", None))
        cam = fc[0] or "camera"
        key = cam if fc[1] in ("motion", None) else "%s/%s" % (cam, fc[1])
        mv = r.move
        sign = 0
        if mv is not None and mv.get("phase") == "drive" and r.lost is None and (
                not mv.get("curve") or abs(mv.get("k", 0.0)) < 1e-3) and r.own is not None and r.own[4] == "drive":
            sign = -1 if mv.get("rev") else 1
        if sign and MOTION_SIGN_OWN:
            sign = self.own_sign(r, sign)            # (e28 b) the leg it is on now, by its own track
        claim = CT.CLAIM_POS_CM.get(fc[1], 1.0)
        res = self.mheading.feed(r.name, key, t, x, y, sign, r.own[3] if r.own is not None else None, claim)
        if res is None:
            return None
        res["light"] = fc[2]
        res["cam"] = cam
        self.counts["motion_headings"] = self.counts.get("motion_headings", 0) + 1
        own = self.own_at(r, res["t"])
        hsd = self.head_sd(r)
        book = self.camtrust
        st = "legacy"
        if book is not None and fc[0] is not None:
            # usable only from a camera trusted for heading AND for position there (a motion heading is made of its
            # positions: a mirrored or bumped picture is caught by the position checks first)
            st = book.state(fc[0], "motion-heading", "heading", x, y, fc[2])
            if st == "trusted" and book.state(fc[0], fc[1], "position", x, y, fc[2]) != "trusted":
                st = "unproven"
        if own is not None and own[2] is not None:
            err = wrap180(res["th"] - own[2])
            res["err_own"] = round(err, 1)
            tight = CT.HEAD_K * math.hypot(res["sigma"], HEAD_SD0)    # its own heading as sure as it ever is
            loose = CT.HEAD_K * math.hypot(res["sigma"], hsd)         # ... as sure as it is now
            if book is not None and fc[0] is not None and r.__dict__.get("hd_confirm") is None:
                # an agreement inside the tight band is evidence for the camera whatever the gyro's doubt (a wrong
                # camera lands there about 2 x tight / 360 of the time); a disagreement is evidence against it only
                # while its own heading is SURE (doubt within what the crawl calls confirmed, HD_CONFIRM_DEG)
                if abs(err) <= tight:
                    book.observe(fc[0], "motion-heading", "heading", x, y, True, 1.0, fc[2], self.t,
                                 "its own gyro heading")
                elif hsd <= HD_CONFIRM_DEG and abs(err) > loose:
                    book.observe(fc[0], "motion-heading", "heading", x, y, False, 1.0, fc[2], self.t,
                                 "its own gyro heading")
            if st == "trusted" and abs(err) <= tight and res["sigma"] <= HD_CONFIRM_DEG / 2.0 and \
                    r.__dict__.get("hd_confirm") is None:
                # a free heading check from its own driving (never still): its heading is confirmed as by a crawl
                r.turn_since_head = 0.0
                r.head_unknown = None                   # (e21) the camera saw its heading by its own driving
                self.counts["heading_confirmed_by_motion"] = self.counts.get("heading_confirmed_by_motion", 0) + 1
        if CONSISTENT_ESCAPE and r.__dict__.get("head_unknown") is not None and st != "distrusted" and \
                res.get("err_own") is not None and res["sigma"] <= HD_CONFIRM_DEG and \
                r.__dict__.get("hd_confirm") is None:
            # (e21, 4) its heading unknown after a correction: its next short move as the camera saw it settles it, a
            # 180 deg flip included (Right, 11 Nov 08:58: corrected, kept 14 deg, drove the wrong way)
            e_ = abs(res["err_own"])
            if e_ <= CT.HEAD_K * math.hypot(res["sigma"], HEAD_SD0):
                r.head_unknown = None
                self.counts["head_unknown_confirmed"] = self.counts.get("head_unknown_confirmed", 0) + 1
            elif e_ >= 90.0 and r.own is not None:
                o_then = self.own_at(r, t)
                h_now = wrap180(res["th"] + wrap180(r.own[3] - (o_then[2] if o_then and o_then[2] is not None
                                                                else r.own[3])))
                self.out(r, "fpose %.2f %.2f %.2f 1.0 %.1f" % (r.own[1], r.own[2], h_now, max(3.0, res["sigma"])))
                r.fpose_t = self.t
                r.head_unknown = None
                r.turn_since_head = 0.0
                self.counts["heading_flips_caught"] = self.counts.get("heading_flips_caught", 0) + 1
                self.event(r, "heading flipped", "after its correction the camera saw it drive %.0f deg while its own "
                           "heading said %.0f deg off that: its heading set from the camera's view of its move" % (
                               res["th"], e_))
        res["state"] = st
        if st == "trusted" and book is not None:  # (an unnamed camera, as before e20: nothing changes)
            r.mh = dict(res, t_ctrl=self.t)
            r.__dict__.setdefault("mh_cam", {})[res.get("cam")] = r.mh     # (e32) each camera's latest
        self.log("motion_heading", dict(t=round(self.t, 2), robot=r.name, cam=cam, th=res["th"], sigma=res["sigma"],
                                        L=res["L"], n=res["n"], err_own=res.get("err_own"), state=st))
        return res

    def mh_settles(self, r, hc):
        """(e20, 2) A heading in doubt settled by a motion heading measured after the doubt began, from a camera trusted
        for heading there, precise enough for what the crawl would measure (sigma under HD_CONFIRM_DEG / 2, the crawl's
        own design): confirmed (within HD_CONFIRM_DEG of its own) or set from it. Returns True when settled."""
        if not MOTION_HEADING:
            return False
        mh = r.__dict__.get("mh")
        if mh is None or mh["t_ctrl"] < hc["t"] or self.t - mh["t_ctrl"] > MH_FRESH_S or \
                mh["sigma"] > HD_CONFIRM_DEG / 2.0 or mh.get("state") != "trusted":
            return False
        own = r.own[3] if r.own is not None else None
        if own is None:
            return False
        # its own heading has turned since the stretch: the stretch's error carried to now
        o_then = self.own_at(r, mh["t"])
        err = wrap180(mh["th"] - (o_then[2] if o_then is not None and o_then[2] is not None else own))
        if HEADING_SOURCES and mh.get("t0") is not None:
            if self.heading_src_refused(r, mh["t0"], mh["t"]):
                self.counts["heading_src_refused"] = self.counts.get("heading_src_refused", 0) + 1
                return False
            ce = self.chord_err(r, mh["th"], mh["t0"], mh["t"])
            if ce is not None and ce[1] > HEAD_CHORD_TURN_DEG:
                err = ce[0]                             # (e33) a curved stretch: against its own chord
                self.counts["heading_chord_corrected"] = self.counts.get("heading_chord_corrected", 0) + 1
        r.hd_confirm = None
        r.head_unknown = None                       # (e21) the camera saw its heading by its own driving
        if abs(err) >= 90.0:
            self.counts["heading_flips_caught"] = self.counts.get("heading_flips_caught", 0) + 1
        self.counts["hd_settled_by_motion"] = self.counts.get("hd_settled_by_motion", 0) + 1
        if abs(err) <= HD_CONFIRM_DEG:
            self.counts["hd_confirmed"] = self.counts.get("hd_confirmed", 0) + 1
            self.event(r, "heading confirmed", "by its own driving: camera %s saw it go %.0f deg over %.0f cm (+-%.1f deg), "
                       "its own heading %.1f off; no crawl needed" % (mh["cam"], mh["th"], mh["L"], mh["sigma"], err))
            return True
        p = self.pos(r)
        h = wrap180(own + err)
        if p is not None:
            self.out(r, "fpose %.2f %.2f %.2f 1.0 %.2f" % (p[0], p[1], h, max(1.0, mh["sigma"])))
            r.fpose_t = self.t
        self.counts["hd_confirm_set"] = self.counts.get("hd_confirm_set", 0) + 1
        self.event(r, "heading set", "by its own driving: camera %s saw it go %.0f deg over %.0f cm (+-%.1f deg), its "
                   "own heading was %.0f deg off: set from the camera; no crawl needed" % (
                       mh["cam"], mh["th"], mh["L"], mh["sigma"], err))
        return True

    def mh_for_fix(self, name, max_age=1.0):
        """(e20, 2) (heading, sigma) to send with this robot's next fix: a fresh motion heading of a camera trusted for
        heading (its stretch ended within max_age s), moved on by its own turn since; else None."""
        r = self.R.get(name)
        mh = r.__dict__.get("mh") if r is not None else None
        if not MOTION_HEADING or mh is None or self.t - mh["t_ctrl"] > max_age or mh.get("sent"):
            return None
        o_then = self.own_at(r, mh["t"])
        if r.own is None or o_then is None or o_then[2] is None:
            return None
        mh["sent"] = True
        return wrap180(mh["th"] + wrap180(r.own[3] - o_then[2])), mh["sigma"]

    # -- (e18, Nick 12 Nov decision 5) each robot's odometry trust and the blind-drive allowance ------------------
    def trust_fix(self, r, t, x, y, oa):
        """An accepted camera fix: its trust record's shadows are checked against it; standing, the scatter of its
        sightings is its camera noise (the model's base)."""
        tru = self.trust.get(r.name)
        if tru is None:
            return
        w = self.learn_weight(r, x, y)
        if w <= 0.0:
            self.counts["odo_learn_refused"] = self.counts.get("odo_learn_refused", 0) + 1
            return                                  # (e20) a camera not trusted for position here teaches nothing
        tru.fix(t, x, y, oa[2] if oa is not None else self.heading(r), w=w)
        if self.t - r.__dict__.get("noise_t", -1e9) >= 5.0 and self.standing(r) and r.own is not None:
            # only pictures taken after its own pose last moved (a fix ~0.5 s old may still show it driving)
            t_still = r.own_hist[0][0] if r.own_hist else t
            for q in reversed(r.own_hist):
                if math.hypot(q[1] - r.own[1], q[2] - r.own[2]) > 0.3 or abs(wrap180(q[3] - r.own[3])) > 1.0:
                    t_still = q[0]
                    break
            h = [q for q in r.cam_hist if q[0] >= max(t - 3.0, t_still + 0.1)]
            if len(h) >= 6:
                r.noise_t = self.t
                mx = sum(q[1] for q in h) / len(h)
                my = sum(q[2] for q in h) / len(h)
                tru.noise(math.sqrt(sum((q[1] - mx) ** 2 + (q[2] - my) ** 2 for q in h) / (2.0 * len(h))))

    def lost_radius(self, r):
        """Its possible error now (cm) after its blind stretch so far: its own record's prediction (odo_trust),
        started from its doubt when the camera lost it (a click's accuracy when a person placed it)."""
        L = r.lost
        tru = self.trust[r.name]
        pr = L.get("pre") or dict(drive=0.0, ts=0.0, tc=0.0, ms=0.0, mc=0.0)
        # (e18) blind since the picture of its last fix, not since now: that stretch (pre) counts first
        s_ = pr["drive"] + L.get("drive", 0.0)
        ts, tc = pr["ts"] + L.get("ts", 0.0), pr["tc"] + L.get("tc", 0.0)
        ms = pr["ms"] + L.get("ms", 0.0) + pr["drive"] * L.get("ts", 0.0)
        mc = pr["mc"] + L.get("mc", 0.0) + pr["drive"] * L.get("tc", 0.0)
        return tru.radius(s_, ts, tc, s_ * ts - ms, s_ * tc - mc, base=L.get("base"))

    def blind_check(self, r, act, fix_age):
        """Seen again: what its record predicted against the error the camera found (the model's own check)."""
        L = r.lost
        tru = self.trust[r.name]
        pred = self.lost_radius(r)
        ex = r.__dict__.get("excursion")
        cpos = r.cam[1:3] if r.cam is not None else (None, None)
        w = self.learn_weight(r, *cpos)
        if w <= 0.0:
            # (e20, e19's open problem) the error was "found" by a camera not trusted for position there: the record does
            # not learn from it (a missing or mirrored camera widened k_cal x7 in e19's reading)
            self.counts["blind_checks_refused"] = self.counts.get("blind_checks_refused", 0) + 1
            self.event(r, "blind check not learnt", "after its blind stretch the camera found %.1f cm, but camera %s is "
                       "not trusted for position there: its odometry record does not learn from it" % (
                           act, (r.__dict__.get("fix_cam") or ("?",))[0]))
            return
        chk = tru.check(pred, act, kind="excursion" if ex is not None else "seen again", t=self.t, w=w)
        self.counts["blind_checked"] = self.counts.get("blind_checked", 0) + 1
        if not chk["within"]:
            self.counts["blind_outside"] = self.counts.get("blind_outside", 0) + 1
        pr = L.get("pre") or {}
        row = dict(t=round(self.t, 2), robot=r.name, blind_cm=round(L.get("drive", 0.0) + pr.get("drive", 0.0), 1),
                   spot_deg=round(L.get("ts", 0.0), 1), curve_deg=round(L.get("tc", 0.0), 1), pred_cm=round(pred, 2),
                   act_cm=round(act, 2), within=chk["within"], k_cal=round(tru.k_cal, 3), excursion=int(ex is not None),
                   fix_age_s=round(fix_age, 2))
        self.log("blind_checks", row)
        if ex is not None:
            ex.update(act_cm=round(act, 2), pred_end_cm=round(pred, 2), within=chk["within"])
        self.event(r, "blind check", "after %.0f cm blind its record predicted %.1f cm, the camera found %.1f cm (%s; "
                   "model now x%.2f)" % (row["blind_cm"], pred, act, "inside" if chk["within"] else "OUTSIDE",
                                         tru.k_cal))

    def board_edge(self, x, y):
        """Room to the board's own edge (the setup's outline): unseen ground inside it is table, not an edge."""
        b = getattr(self.ws, "board", None) if self.ws is not None else None
        return edge_dist(tuple(b) if b is not None else tuple(self.rect)[:4], x, y)

    def seen_at(self, x, y):
        """True where the camera reads (the workspace's proven / readable ground, a body's half width in)."""
        if self.ws is None:
            return True
        return self.ws.edge_dist(x, y) >= 0.0

    def blind_leg(self, r, pts, speed=None, why="planned leg", log=True):
        """(e18, 5) May r drive this leg [(x, y[, heading])] where the camera may not see it? Its record's predicted
        error at every point (from its doubt now) + body + stop against the board's edges, the other robots (their
        doubt) and a way back (the leg ends where the camera reads)."""
        tru = self.trust[r.name]
        others = [(self.pos(o)[0], self.pos(o)[1], self.unc(o) + self.pinned_extra(o)) for o in self.R.values()
                  if o is not r and o.mode != "gone" and self.pos(o) is not None]
        res = tru.allow(pts, self.board_edge, self.seen_at, others, HALF, SR.stop_cm(speed), REFLEX_GAP,
                        base=self.unc(r) if r.lost is None else r.bubble)
        if log:
            self.counts["blind_legs_ok" if res["ok"] else "blind_legs_refused"] = self.counts.get(
                "blind_legs_ok" if res["ok"] else "blind_legs_refused", 0) + 1
        return res

    def blind_fallback(self, r, tr, xs, ys, mar, speed):
        """edge_ok's last word (e18, 5): a path refused only because it crosses ground the camera does not read may
        still go if the robot's record allows it as a blind leg (free roam's curves through an unreadable patch). The
        path's end (or its loop disc) must keep the usual clearance where the camera reads."""
        if not self.blind_allow or self.ws is None or r.lost is not None or r.silent or not len(xs) or \
                r.__dict__.get("hd_confirm") is not None:
            return False
        if mar[-1] < 0:
            return False
        if all(self.seen_at(float(x), float(y)) for x, y in zip(xs, ys)):
            return False                        # refused for another reason than unseen ground
        p = self.pos(r)
        pts = ([tuple(p)] if p is not None else []) + [(float(x), float(y)) for x, y in zip(xs, ys)]
        res = self.blind_leg(r, pts, speed, log=False)
        key = "blind_curves_ok" if res["ok"] else "blind_curves_refused"
        self.counts[key] = self.counts.get(key, 0) + 1
        if res["ok"]:
            tr.blind = res
        return res["ok"]

    def excursion_begin(self, r, mv, res, kind):
        """A move whose path the record allowed blind: watched as an excursion until the camera has it again."""
        ex = dict(t=round(self.t, 2), robot=r.name, kind=kind, allowed=1, r_max=res["r_max"], r_end=res.get("r_end"),
                  blind_cm=res["blind_cm"], worst_cm=res["worst_cm"], depth_cm=res.get("depth_cm"),
                  want_cm=res.get("want_cm"), act_cm=None, within=None)
        r.excursion = ex
        mv["blind"] = ex
        self.excursions.append(ex)
        self.counts["excursions"] = self.counts.get("excursions", 0) + 1
        self.log("excursions", dict(ex, what="started"))

    def blind_excursion(self, r, target, want_cm=None, v=None, why="asked"):
        """(e18, 5) Out to `target` (or want_cm toward it) where the camera may not see, turn round, back: allowed only
        as deep as r's record keeps every point's predicted error inside the margins with the way back where the camera
        reads. Returns dict(ok, depth_cm, want_cm, why, ...) (refused: ok False, nothing sent)."""
        p, h = self.pos(r), self.heading(r)
        if p is None or r.mode != "idle" or r.lost is not None or r.silent:
            return dict(ok=False, why="not standing where the camera has it", depth_cm=0.0)
        v = v or BACK_V
        brg = math.degrees(math.atan2(target[1] - p[1], target[0] - p[0]))
        want = float(want_cm if want_cm is not None else math.dist(p, target))
        tru = self.trust[r.name]
        others = [(self.pos(o)[0], self.pos(o)[1], self.unc(o) + self.pinned_extra(o)) for o in self.R.values()
                  if o is not r and o.mode != "gone" and self.pos(o) is not None]
        depth, res = tru.max_depth(p[0], p[1], brg, want, self.board_edge, self.seen_at, others, HALF,
                                   SR.stop_cm(v), REFLEX_GAP, base=self.unc(r))
        row = dict(t=round(self.t, 2), robot=r.name, kind="excursion", want_cm=round(want, 1),
                   depth_cm=round(depth, 1), why=why, r40=round(tru.radius(40.0), 2), k_cal=round(tru.k_cal, 3))
        if depth < EXC_MIN_CM or res is None:
            row.update(allowed=0, what="refused")
            self.log("excursions", row)
            self.counts["excursions_refused"] = self.counts.get("excursions_refused", 0) + 1
            self.excursions.append(dict(row, robot=r.name))
            self.event(r, "blind leg refused", "%s: out %.0f cm toward %.0f, %.0f: its record (%s) allows %.1f cm" % (
                why, want, target[0], target[1], tru.words(), depth))
            return dict(ok=False, why="its record allows %.1f cm" % depth, depth_cm=depth, want_cm=want)
        res = dict(res, depth_cm=round(depth, 1), want_cm=round(want, 1))
        own = (r.own[1], r.own[2], r.own[3]) if r.own is not None else (p[0], p[1], h)
        dx, dy = own[0] - p[0], own[1] - p[1]           # its own frame (the firmware drives in it)
        ex_, ey_ = p[0] + depth * math.cos(math.radians(brg)), p[1] + depth * math.sin(math.radians(brg))
        tr = Traj.move(self.t + 0.2 + turn_s(wrap180(brg - h)), p, brg, 0.0, depth, v, m0=self.margin0(r) +
                       res["r_max"])
        mv = dict(kind="excursion", cell=None, turn=wrap180(brg - h), L=0.0, v=v, t0=self.t, p0=p, h0=h, h1=brg,
                  end=p, phase="turn", n=r.n_moves + 1, drive_id=None, turn_id=None, t_drive=None, adj_scale=1.0,
                  rev=False)
        if abs(wrap180(brg - h)) >= 3.0:
            self.send_step(r, "fs %%d T %.2f -" % wrap180(brg + (own[2] - h)))
        self.send_step(r, "fs %%d D %.2f %.2f %.2f %.2f %.2f %.2f 0 -" % (own[0], own[1], ex_ + dx, ey_ + dy,
                                                                          wrap180(brg + (own[2] - h)), v))
        self.send_step(r, "fs %%d T %.2f -" % wrap180(brg + 180.0 + (own[2] - h)))
        mv["drive_id"] = self.send_step(r, "fs %%d D %.2f %.2f %.2f %.2f %.2f %.2f 0 -" % (
            ex_ + dx, ey_ + dy, own[0], own[1], wrap180(brg + 180.0 + (own[2] - h)), v))
        r.move, r.traj, r.mode = mv, tr, "move"
        r.n_moves += 1
        self.excursion_begin(r, mv, res, "excursion" + (" (shortened)" if depth < want - 0.5 else ""))
        if depth < want - 0.5:
            self.counts["excursions_shortened"] = self.counts.get("excursions_shortened", 0) + 1
        self.event(r, "blind leg", "%s: out %.1f cm of %.0f toward %.0f, %.0f and back (its record: %s); predicted "
                   "error at most %.1f cm" % (why, depth, want, target[0], target[1], tru.words(), res["r_max"]))
        self.pump(r)
        return dict(res, ok=True, depth_cm=depth, want_cm=want)

    # -- (e18, Nick 12 Nov decision 1) the out-and-back identity drive -----------------------------------------------
    def outback(self, r, why, req):
        """The tracking layer cannot tell which candidate sighting r is and a wiggle could not either: r drives straight
        out req["L"] cm at req["v"] and back on its own pose (the layer watches which sighting went out and came back).
        Only where that drive cannot make bodies touch at ANY candidate (each candidate's circle grown by the drive
        keeps OB_GAP_CM from every other candidate and every robot the camera has now): shortened to fit, refused under
        the layer's own minimum (returns False). Falls are allowed (Nick 12 Nov), a candidate on an edge still is not
        driven over it: the drive needs half the body + its length to the edge."""
        if not OUTBACK_ID or r.mode in ("out", "gone", "start") or r.silent or r.own is None:
            return False
        spots = list(req.get("spots") or [])
        L, v = float(req["L"]), float(req["v"])
        seen = [(o.cam[1], o.cam[2]) for o in self.R.values() if o is not r and o.cam is not None and
                o.mode != "gone" and self.fresh(o)]
        h0 = r.own[3]
        sign = 1
        room = L
        if OB_INWARD and spots and any(edge_dist(self.rect, sx, sy) - HALF - 0.5 < L for sx, sy in spots):
            # (e19, Nick 12 Nov: "half over an edge: an inward-only out-and-back: yes") near or over an edge at some
            # candidate: a straight drive along its own heading, forward or back, that takes EVERY candidate further in
            # (never toward an edge, never reversing toward one); its room is then only the other bodies'
            # its heading's own doubt counts (2 x head_sd, a 95 % bound; a heading check pending: any direction)
            dd = 180.0 if self.heading_doubt(r) is not None else min(180.0, 2.0 * self.head_sd(r))
            sign = 0
            for sg in (1, -1):
                if dd >= 90.0:
                    break
                ok_ = True
                for hh in (h0 - dd, h0, h0 + dd):
                    ux, uy = sg * math.cos(math.radians(hh)), sg * math.sin(math.radians(hh))
                    if not all(edge_dist(self.rect, sx + L * ux, sy + L * uy) >= edge_dist(self.rect, sx, sy) + 0.25 * L
                               for sx, sy in spots):
                        ok_ = False
                        break
                if ok_:
                    sign = sg
                    break
            if sign:
                self.counts["outback_inward"] = self.counts.get("outback_inward", 0) + 1
        for sx, sy in spots:
            if not (OB_INWARD and sign and any(edge_dist(self.rect, a, b) - HALF - 0.5 < L for a, b in spots)):
                room = min(room, edge_dist(self.rect, sx, sy) - HALF - 0.5)
            # (e28, 2) a settle test's spots are two guesses of ONE body (its belief and the camera's): not each other's
            for q in seen + ([s_ for s_ in spots if s_ != (sx, sy)] if not req.get("same_body") else []):
                d = math.dist(q, (sx, sy))
                if d > 0.5:
                    room = min(room, d - 2 * HALF - OB_GAP_CM)
        if sign == 0:
            room = -1.0
        elif RESCUE_EDGE and r.own is not None:
            # (e28, 3) within the margin its out leg never ends nearer a side at any of its estimates: the other way
            # round, else not driven
            Lc = min(L, max(room, 0.0)) if room > 0 else L
            loss = {sg_: self.rescue_loss(r, sg_ * Lc * math.cos(math.radians(h0)), sg_ * Lc * math.sin(math.radians(h0)))
                    for sg_ in (1, -1)}
            if loss[sign] > RESCUE_LOSS_CM:
                if loss[-sign] <= RESCUE_LOSS_CM and not (OB_INWARD and sign != 1):
                    sign = -sign
                else:
                    self.counts["rescue_edge_refused"] = self.counts.get("rescue_edge_refused", 0) + 1
                    room = -1.0
        need = float(req.get("L_need") or 0.0)
        if need and room < need:
            # (e19, audit H3) never shortened below what the camera's noise needs: a shorter drive cannot be told from
            # noise (the audit: named wrong in 33 of 200 at detector noise). Refused, said; the layer tries again later
            self.counts["outback_no_room"] = self.counts.get("outback_no_room", 0) + 1
            self.event(r, "identity drive", "%s: the camera's noise needs %.1f cm out and back; only %.1f cm of room at "
                       "every place the camera might have it: not driven (nothing guessed)" % (why, need, max(0.0, room)))
            return False
        if room < OB_MIN_CM_ROBOT:
            self.counts["outback_unsafe"] = self.counts.get("outback_unsafe", 0) + 1
            self.event(r, "identity drive", "%s: no %.0f cm out-and-back is safe at every place the camera might have "
                       "it (room %.1f cm)" % (why, OB_MIN_CM_ROBOT, max(0.0, room)))
            return False
        L = min(L, room)
        if r.move is not None:
            self.halt(r, "identity out-and-back")
            self.end_move(r)
        x, y, h = r.own[1], r.own[2], r.own[3]
        sg_ = -1 if sign == -1 else 1
        ex, ey = x + sg_ * L * math.cos(math.radians(h)), y + sg_ * L * math.sin(math.radians(h))
        p = self.pos(r) or (x, y)
        mv = dict(kind="outback", cell=None, turn=0.0, L=0.0, v=v, t0=self.t, p0=p, h0=h, h1=h, end=p, phase="drive",
                  n=r.n_moves + 1, drive_id=None, turn_id=None, t_drive=None, adj_scale=1.0, rev=sg_ < 0, ob_L=L)
        mv["turn_id"] = self.send_step(r, "fs %%d D %.2f %.2f %.2f %.2f %.2f %.2f %d -" % (x, y, ex, ey, h, v,
                                                                                         0 if sg_ > 0 else 1))
        mv["drive_id"] = self.send_step(r, "fs %%d D %.2f %.2f %.2f %.2f %.2f %.2f %d -" % (ex, ey, x, y, h, v,
                                                                                          1 if sg_ > 0 else 0))
        r.move, r.mode = mv, "move"
        r.traj = Traj.stand(self.t, *p, m=self.margin0(r) + L)
        r.n_moves += 1
        r.busy_until = self.t + 2.0 * L / v + 1.0
        r.id_hold_until = self.t + float(req.get("win", 2.0 * L / v + 4.0)) + self.fix_delay(r)
        self.id_watch_until = max(self.__dict__.get("id_watch_until", -1e9), r.id_hold_until)
        self.counts["outbacks"] = self.counts.get("outbacks", 0) + 1
        self.event(r, "identity drive", "%s: out %.1f cm and back at %.1f cm/s, so the camera sees which sighting moves "
                   "(its camera noise %.2f cm)" % (why, L, v, req.get("sig", 0.0)))
        self.why_zero(r, "identity out-and-back")
        self.pump(r)
        return True

    # -- (e18, Nick 12 Nov decision 3) a doubtful heading beside another robot ---------------------------------------
    def heading_doubt(self, r):
        """Degrees its heading may be off, or None when it is trusted: a heading check pending (after a large correction
        or an off-plan re-set) is any direction."""
        if r.__dict__.get("hd_confirm") is not None:
            return DOUBT_DEG_UNKNOWN
        return None

    def confirmed(self, o):
        """The camera has o now (a fresh fix, accounted for)."""
        return o.cam is not None and o.lost is None and self.fresh(o) and self.unaccounted_why(o) is None and \
            not o.silent

    # -- (e18, Nick 12 Nov decision 4) lost robots first ----------------------------------------------------------
    def recovering(self, r):
        """Lost by the camera, outside the readable area, or waiting to be found: it goes first."""
        if r.mode in ("out", "gone", "start"):
            return False
        return r.lost is not None or self.strayed(r) or r.name in (self.__dict__.get("need_hand") or {})

    def prio(self, r):
        """Lower is first (the robots' order); a recovering robot before everyone (MIRLT_LOST_PRIORITY)."""
        return r.rank - 100 if (LOST_PRIORITY and self.recovering(r)) else r.rank

    def ask_room(self, r, p, tgt):
        """A recovering robot's way to being found is blocked: the standing robot nearest its line (that is not
        recovering itself) is asked to make room (make_room_step)."""
        if not LOST_PRIORITY or p is None or tgt is None:
            return None
        L = math.dist(p, tgt)
        if L < 0.5:
            return None
        ux, uy = (tgt[0] - p[0]) / L, (tgt[1] - p[1]) / L
        w = 2 * HALF + REFLEX_GAP + (r.bubble if r.lost is not None else self.unc(r))
        best = None
        for o in self.R.values():
            if o is r or o.mode in ("out", "gone", "start") or self.recovering(o) or self.pos(o) is None:
                continue
            q = self.pos(o)
            a = (q[0] - p[0]) * ux + (q[1] - p[1]) * uy
            if a < -w or a > L + w:
                continue
            d = abs(-(q[0] - p[0]) * uy + (q[1] - p[1]) * ux)
            if d < w + self.unc(o) and (best is None or a < best[0]):
                best = (a, o, d)
        if best is None:
            return None
        o = best[1]
        if o.__dict__.get("make_room") is None:
            o.make_room = dict(t=self.t, for_=r.name, a=tuple(p), b=tuple(tgt), w=w + ROOM_CLEAR_CM + self.unc(o))
            self.counts["room_asked"] = self.counts.get("room_asked", 0) + 1
            self.event(o, "makes room", "%s is lost / being found and its way to %.0f, %.0f passes here: %s moves out "
                       "of its way first" % (r.name, tgt[0], tgt[1], o.name))
        return o

    def ask_way_out(self, r, p):
        """(e22c, Nick 13 Nov ~10:00: two robots stood for a long time and boxed the third into a corner; only the
        cornered one was ever moved) r has no move that gains room: of the straight ways out (every 30 deg, BOX_CORRIDOR_N
        body widths long, ending on the board with its body inside), the one with the fewest robots in it (then the one
        ending farthest from an edge) is its way out, and EVERY robot in it, nearest first, is asked to step out of it
        (make_room_step), held or not; asked again at each rung until the corridor is open. Returns the robots asked."""
        if p is None:
            return []
        w = 2 * HALF + REFLEX_GAP + (r.shape.extent() if SHAPE else self.unc(r))
        Lc = BOX_CORRIDOR_N * 2 * HALF + w
        best = None
        for k in range(12):
            a_ = math.radians(30.0 * k)
            ux, uy = math.cos(a_), math.sin(a_)
            end = (p[0] + Lc * ux, p[1] + Lc * uy)
            ed = edge_dist(self.rect, *end)
            if ed < HALF + 1.0:
                continue
            bl = []
            for o in self.R.values():
                if o is r or o.mode in ("out", "gone", "start") or self.pos(o) is None:
                    continue
                q = self.pos(o)
                al = (q[0] - p[0]) * ux + (q[1] - p[1]) * uy
                if al < 0.0 or al > Lc + w:
                    continue
                d = abs(-(q[0] - p[0]) * uy + (q[1] - p[1]) * ux)
                if d < w + (o.shape.extent() if SHAPE else self.unc(o)):
                    bl.append((al, o))
            key = (len(bl), -ed)
            if best is None or key < best[0]:
                best = (key, end, sorted(bl, key=lambda z: z[0]))
        if best is None or not best[2]:
            return []
        asked = []
        for al, o in best[2]:
            mr = o.__dict__.get("make_room")
            if mr is None or mr.get("for_") != r.name:
                o.make_room = dict(t=self.t, for_=r.name, a=tuple(p), b=tuple(best[1]),
                                   w=w + ROOM_CLEAR_CM + (o.shape.extent() if SHAPE else self.unc(o)), boxed=True)
                self.counts["room_asked_boxed"] = self.counts.get("room_asked_boxed", 0) + 1
                self.event(o, "makes room", "%s has no move that gains room and its way out to %.0f, %.0f passes here: "
                           "%s steps out of it" % (r.name, best[1][0], best[1][1], o.name))
            else:
                mr["t"] = self.t                       # still in the way: asked again (the 30 s limit restarts)
            o.busy_until = min(o.busy_until, self.t)
            asked.append(o.name)
        self.log("rescue", dict(t=round(self.t, 2), robot=r.name, why="boxed in", rung="ask: " + ",".join(asked),
                                n=(r.__dict__.get("rescue") or {}).get("n", 0), x=round(p[0], 1), y=round(p[1], 1),
                                lost=int(r.lost is not None), shape_cm="", room_cm=""))
        return asked

    def make_room_step(self, o):
        """o steps sideways out of a recovering robot's corridor (the side it is already on), as far as the corridor's
        half width needs; the usual plan checks (edges with its doubt, the others' reservations). True when sent."""
        mr = o.make_room
        if self.t - mr["t"] > 30.0:
            o.make_room = None
            return False
        rr = self.R.get(mr["for_"])
        if rr is None or not (self.recovering(rr) or mr.get("boxed")):
            o.make_room = None
            return False
        p, h = self.pos(o), self.heading(o)
        a, b = mr["a"], mr["b"]
        L = max(1e-6, math.dist(a, b))
        ux, uy = (b[0] - a[0]) / L, (b[1] - a[1]) / L
        side = -(p[0] - a[0]) * uy + (p[1] - a[1]) * ux
        sg = 1.0 if side >= 0 else -1.0
        need = mr["w"] - abs(side)
        if need <= 0:
            o.make_room = None
            return False
        tries = [(sg, 0.0), (-sg, 0.0)]
        if mr.get("boxed"):
            tries += [(sg, 1.0), (-sg, 1.0)]           # (e22c) sideways and away from the boxed robot, 45 deg
        for s_, aw in tries:
            nx, ny = -uy * s_ + ux * aw, ux * s_ + uy * aw
            nn = math.hypot(nx, ny)
            nx, ny = nx / nn, ny / nn
            brg = math.degrees(math.atan2(ny, nx))
            dist_ = (need + 1.0 if s_ == sg else mr["w"] + abs(side) + 1.0) * (math.sqrt(2.0) if aw else 1.0)
            back = abs(wrap180(brg - (h + 180.0))) <= 60.0 and not mr.get("boxed")   # (e22c) for a boxed robot:
            # forward only, its front sensor watching (e22's 25 runs: a make-room reverse, no rear sensor, met it)
            turn = 0.0 if back else wrap180(brg - h)
            hd = wrap180(h + 180.0) if back else wrap180(h + turn)
            tr = Traj.move(self.t + 0.2 + (turn_s(turn) if turn else 0.0), p, hd, 0.0, dist_, BACK_V,
                           m0=self.margin0(o))
            # (e22c) a boxed robot is right beside it and may be turning: its body is never ignored (e22's 25 runs,
            # wrong names 1 and missing camera 1: a make-room reverse ignored it and touched it). A lost one's
            # believed spot may be far off, so e18's lost requests still ignore it
            if not self.feasible(o, tr, ignore=() if mr.get("boxed") else (rr.name,)):
                continue
            kind = "make room back" if back else "make room"
            mv = dict(kind=kind, cell=None, turn=turn, L=dist_, v=BACK_V, t0=self.t, p0=p, h0=h, h1=wrap180(h + turn),
                      end=tr.end, phase="turn", n=o.n_moves + 1, drive_id=None, turn_id=None, t_drive=None,
                      adj_scale=1.0, rev=back)
            if abs(turn) >= 3.0:
                mv["turn_id"] = self.send_step(o, "fs %%d T %.2f -" % wrap180(h + turn))
            mv["drive_id"] = self.send_step(o, "fs %%d D %.2f %.2f %.2f %.2f %.2f %.2f %d -" % (
                p[0], p[1], tr.end[0], tr.end[1], wrap180(h + turn), BACK_V, 1 if back else 0))
            o.move, o.traj, o.mode = mv, tr, "move"
            o.n_moves += 1
            o.make_room = None
            self.counts["room_made"] = self.counts.get("room_made", 0) + 1
            self.pump(o)
            return True
        if not mr.get("boxed"):
            o.busy_until = self.t + 0.5
        # (e22c) for a boxed robot no side step fits: it goes on with its own steps (its heading check, its plan), which
        # may move it anyway; holding it here kept a restarted robot from its heading check for 15 min (restart seed 1)
        return False

    # -- (e18, Nick 12 Nov decision 6) every calibration correction saved at any end ---------------------------------
    def ratio_fit(self, r, kind, val):
        """A measured ratio (camera / asked) for a straight drive or a turn on the spot."""
        f = r.__dict__.setdefault("ratio_fits", {}).setdefault(kind, [])
        f.append(float(val))
        del f[:-400]

    def drive_ratio(self, r, mv):
        """(e18, 6) A straight stop-turn drive that ended: the camera's distance over its own wheels' count between the
        first and last fix of the drive (RAW: the wheels alone, no fix fused in) -> the straight-drive ratio."""
        if not mv.get("L") or mv["L"] < RATIO_MIN_CM or mv.get("t_drive") is None or mv.get("rev") or \
                mv.get("blind") or mv.get("curve") or self.t - r.__dict__.get("raw_prev_t", -1e9) > 1.0:
            return
        h = [q for q in r.cam_hist if q[0] >= mv["t_drive"] - 0.05]
        if len(h) < 3:
            return
        a, b = h[0], h[-1]
        own = self.trust[r.name].dist(a[0], b[0])
        if own is None or own < RATIO_MIN_CM:
            return
        self.ratio_fit(r, "drive", math.dist(a[1:3], b[1:3]) / own)

    @staticmethod
    def ratio_summary(vals):
        """(median, 95 % half-width of the median, n) as arc_summary does."""
        v = sorted(vals)
        n = len(v)
        if n < 3:
            return None
        med = v[n // 2]
        mad = sorted(abs(x - med) for x in v)[n // 2] * 1.4826
        return med, 1.96 * 1.2533 * mad / math.sqrt(n), n

    def corrections(self, r):
        """Every correction this run measured for r with the agreement rule's verdict: [dict(param, now, new, ok,
        words)]. Curves: arc_k_scale / arc_d_scale (arc_save's rule); straight drives: wheel_scale; turns on the spot:
        gyro_scale (each: at least ARC_FIT_MIN, the median's 95 % half-width under ARC_FIT_CI, the new value 0.8-1.25,
        and its value in use heard back)."""
        out = []
        for kind, param in (("drive", "wheel_scale"), ("turn", "gyro_scale")):
            vals = (r.__dict__.get("ratio_fits") or {}).get(kind) or []
            sm = self.ratio_summary(vals)
            if sm is None:
                continue
            med, hw, n = sm
            cur = (self.params.get(r.name) or {}).get(param)
            new = cur * med if cur is not None else None
            ok = n >= ARC_FIT_MIN and hw <= ARC_FIT_CI and cur is not None and 0.8 <= med <= 1.25
            out.append(dict(param=param, ratio=round(med, 4), hw=round(hw, 4), n=n, now=cur,
                            new=round(new, 4) if new is not None else None, ok=bool(ok),
                            words="%s from %d %s: x%.3f (+-%.3f)%s" % (
                                param, n, "straight drives" if kind == "drive" else "turns", med, hw,
                                "" if cur is not None else "; its value in use was not heard back")))
        return out

    def save_corrections(self, why="the run ends"):
        """(e18, 6) At ANY end (time cap, Stop / Ctrl+C, an error): every correction this run measured, saved on each
        robot that is still in the run by the existing agreement rules (curves: arc_save; straight drives and turns:
        corrections()); a correction that does not agree is said and left. Returns [dict] for the run's meta; the host
        saves the odometry records (odo_trust) itself."""
        done = []
        if STEADY_LEARN and STEADY_SAVE_RUNNING:
            # (e28, A; Nick 9 Dec: the arc calibration was never saved: ARC_FIT_CI 0.03 rejected a 7-12 % spread) the
            # running estimate is the one owner: saved on the Pi by the host (steady_learn.json) and on each robot at the
            # next start (corr save); nothing here is all-or-nothing
            for r in self.R.values():
                L = (self.__dict__.get("steady") or {}).get(r.name)
                if L is None or r.mode == "gone":
                    continue
                w_ = self.cal_refused(r.name)
                if w_:
                    self.event(r, "calibration", "NOT saved: %s (MIRLT_CAL_SAVE_GUARD)" % w_)   # (e31b)
                    continue
                v = L.values()
                for param in ("wheel_scale", "gyro_scale", "arc_k_scale", "arc_d_scale"):
                    val, sd = v[param]
                    c = dict(param=param, robot=r.name, why=why, new=round(val, 4), sd=round(sd, 4), ok=True,
                             now=(self.params.get(r.name) or {}).get(param), n=L.A.n if "arc" not in param else L.arc.n,
                             pool=False, words="%s %.4f +- %.4f (running estimate, %d updates)" % (
                                 param, val, sd, L.A.n if "arc" not in param else L.arc.n))
                    self.log("calibration_end", dict(c, t=round(self.t, 2)))
                    done.append(c)
                self.event(r, "calibration", "steady error, running estimate: wheel %.4f +- %.4f (backward %.4f), gyro "
                           "%.4f +- %.4f, curves k %.3f d %.3f: saved on the Pi, %s"
                           % (v["wheel_scale"][0], v["wheel_scale"][1], v["wheel_scale_rev"][0], v["gyro_scale"][0],
                              v["gyro_scale"][1], v["arc_k_scale"][0], v["arc_d_scale"][0],
                              # (e31b) the words say what happens: with MIRLT_STEADY_LEARN=log (the default) nothing is
                              # ever sent to the robot (the battery-out run's "loaded on the robot" alarmed for nothing)
                              "loaded on the robot at the next start" if SG.value("MIRLT_STEADY_LEARN") == "learn" else
                              "logged only (MIRLT_STEADY_LEARN=%s: never sent to the robot)" % SG.value("MIRLT_STEADY_LEARN")))
            return done
        for r in self.R.values():
            if r.mode in ("gone",):
                continue
            if self.cal_refused(r.name):
                self.event(r, "calibration", "NOT saved: %s (MIRLT_CAL_SAVE_GUARD)" % self.cal_refused(r.name))
                continue
            if r.mode not in ("out",) and (SAVE_CAL_AT_END or SG.flag("MIRLT_ARC_SAVE_AT_END")):
                try:
                    self.arc_save(r)
                except Exception:  # noqa: BLE001
                    pass
            if not SAVE_CAL_AT_END:
                continue
            for c in self.corrections(r):
                c.update(robot=r.name, why=why)
                if WHEEL_OWNER == "pool":
                    # (e19, audit 7) ONE owner: the measurement goes to the robot's pool on the Pi (the host adds it:
                    # freeroam.Runner.end_save); the next start saves the pooled value on the robot only when it differs
                    # from the value in use by more than its own error bar
                    c["pool"] = bool(c["new"] is not None and c["n"] >= ARC_FIT_MIN)
                    self.event(r, "calibration", c["words"] + (": added to its pool on the Pi (the next start saves "
                               "it on the robot if the pool is sure and it differs past its error bar)" if c["pool"]
                               else ": too few, or its value in use not heard: not pooled"))
                    self.log("calibration_end", dict(c, t=round(self.t, 2)))
                    done.append(c)
                    continue
                if c["ok"] and r.mode not in ("out",):
                    self.out(r, "set %s %.4f" % (c["param"], c["new"]))
                    self.out(r, "save")
                    self.event(r, "calibration saved", c["words"] + ": %s %.4f -> %.4f, saved on the robot (%s)" % (
                        c["param"], c["now"], c["new"], why))
                else:
                    self.event(r, "calibration", c["words"] + ": NOT saved (%s)" % (
                        "it is out of the run" if c["ok"] else "too few, too spread or its value not heard"))
                self.log("calibration_end", dict(c, t=round(self.t, 2)))
                done.append(c)
        return done

    # -- moves ---------------------------------------------------------------------------------------------------
    def others(self, r):
        return [o for o in self.R.values() if o is not r and o.traj is not None and o.mode != "gone"]

    def unc(self, r):
        """(11-05h) Its pose uncertainty now (cm): the camera's error, the bubble when lost, the camera's staleness
        and the clock's doubt (the measured delay's upper end) at its planned speed. (e29, MIRLT_PASS_FAST) worked out
        once per robot during a curve search (nothing it reads changes while the candidates are checked)."""
        um = self.__dict__.get("_unc_memo")
        if um is not None:
            v = um.get(r.name)
            if v is None:
                v = um[r.name] = self._unc(r)
            return v
        return self._unc(r)

    def _unc(self, r):
        import observe as OB
        age = (self.t - (r.cam_arr if r.cam_arr is not None else r.cam[0])) if (r.cam is not None and r.lost is None) \
            else 0.0
        if SLIP_WATCH and r.cam is not None and self.slipping(r):
            # (e28, 1) slipping in place: the body stays where the camera had it, whatever its wheels count
            return OB.uncertainty_cm(PLAN_M0, 0.0, 0.0, 10.0, 0.0)
        if STAND_TRUST and STAND_UNC and r.lost is None and self.standing(r):
            # (e16, 9b; home 11 Nov: Center "cannot tell whether it is clear of the edge" 22 cm from it) a robot that
            # has not moved since its last fix cannot have gone anywhere: the fix's age adds nothing while it stands
            # (e13b kept the fix fresh but this term still grew at 10 cm/s: 2 s without a picture = 20 cm of doubt)
            age = 0.0
        u = OB.uncertainty_cm(PLAN_M0, r.bubble if r.lost else 0.0, age, 10.0, 0.0)
        if DOUBT_BOUND and age > 0.0 and r.cam is not None and r.lost is None:
            # (e25, fix 5; 4 Dec: Right "unsure", no fix accepted, 10 cm of doubt a second: 213-468 cm on a 122 cm
            # board, a whole-board obstacle that stopped Center's creeps 85 cm away) the staleness term is what its own
            # wheels could have covered since that fix: its own path since, plus its top speed for one fix delay (the
            # part of the path its FOLLOW rows have not shown yet). A robot whose wheels stood cannot have gone anywhere
            trav = self.own_path(r, r.cam[0], self.t) + V_MAX * min(age, self.cam_delay_hi)
            if STALE_DOUBT == "odo" and r.own is not None and self.t - r.own[0] <= 1.0:
                # (coord, MIRLT_STALE_DOUBT) its position is the fix moved on by its own odometry (projected): what can
                # be wrong is the odometry's drift over the path since the fix (BLIND_PER_CM, measured p95) and the
                # motion its rows have not shown yet (the age of its own pose at its top speed), not the whole path
                trav = STALE_PER_CM * self.own_path(r, r.cam[0], self.t) + V_MAX * min(age, max(0.0, self.t - r.own[0]))
                # (e30) the measured slope (STALE_PER_CM, 10 Dec runs) in place of the 29 Oct record (0.07)
            u = min(u, OB.uncertainty_cm(PLAN_M0, 0.0, 0.0, 10.0, 0.0) + trav)
        if self.ekf_live(r):
            u = r.fp.unc_cm(self.t)                 # (e09, B2) the filter's: staleness and blind driving inside it
        pf = r.__dict__.get("pfuse")
        # (e08, A1) its own pose vs the camera: the disagreement widens the uncertainty AT ONCE (no 2 s wait)
        u = u + (pf.unc_extra() if (pf is not None and r.lost is None) else 0.0)
        if SMOOTH_CORRECT:
            sm = r.__dict__.get("sm")
            u = u + (sm.get("left", 0.0) if sm else 0.0)   # (e26) a correction not yet blended in is doubt
        if DOUBT_BOUND:
            u = min(u, self.board_reach(r))         # (e25, fix 5) it is on the board: no doubt reaches past its far corner
        return u

    def board_reach(self, r):
        """(e25, fix 5) The furthest a robot on the board can be from where r believes it is: the distance from its pose
        to the board's furthest corner (a pose off the board: the board's diagonal). No doubt or error shape is larger."""
        x0, y0, x1, y1 = self.rect[:4]
        p = (r.own[1], r.own[2]) if r.own is not None else ((r.cam[1], r.cam[2]) if r.cam is not None else None)
        diag = math.hypot(x1 - x0, y1 - y0)
        if p is None:
            return diag
        return min(diag, max(math.hypot(p[0] - cx, p[1] - cy) for cx in (x0, x1) for cy in (y0, y1)))

    # -- (e08, A2) the derived edge rule on the whole swept path ----------------------------------------------------
    def need_cm(self, r, speed=None, stops_here=False, unc=None):
        """The derived edge clearance for r now (safety_rules.clearance_cm): half diagonal + its uncertainty + its stop
        distance where it stops + the camera's edge bias for this tracking."""
        u_ = self.unc(r) if unc is None else unc
        if self.__dict__.get("edge_policy") not in (None, "home"):
            u_ = u_ * SR.edge_policy_factor(self.edge_policy)     # (e34) the site's edge policy (table8: between)
        return SR.clearance_cm(u_, speed, self.tracking, stops_here, self.lead_tab.get(r.name))

    def alt_spot(self, r):
        """(e28, 2) The camera's own idea of where r is when it differs from r's belief: a lost robot's seen spot
        (seen_spot), else its last two named sightings (refused ones too: the identity guard refuses beyond 15 cm), each
        moved on to now by its own motion since, agreeing with each other within the camera's noise, more than
        REACQUIRE_CM from its belief. None when they agree, or when a settle test showed that spot is not r
        (alt_reject, until the camera sees it somewhere else)."""
        p = self.pos(r)
        if p is None:
            return None
        if r.lost is not None:
            q = self.seen_spot(r)
        else:
            h = [e for e in (r.__dict__.get("idh") or [])[-2:] if self.t - e[0] <= self.lost_after(r) +
                 self.fix_delay(r) + 1.0]
            if len(h) < 2:
                return None
            qs = [self.projected(r, e[0], e[1], e[2]) or (e[1], e[2]) for e in h]
            sg = self.trust[r.name].cam_sd or 1.0
            if math.dist(qs[0][:2], qs[1][:2]) > 2.45 * sg * math.sqrt(2.0) + 1.0:
                return None
            q = qs[1][:2]
        if q is None or math.dist(q, p) <= REACQUIRE_CM:
            return None
        rj = r.__dict__.get("alt_reject")
        if rj is not None:
            if math.dist(q, rj) <= 2.45 * (self.trust[r.name].cam_sd or 1.0) * math.sqrt(2.0) + 1.0:
                return None
            r.alt_reject = None
        return (float(q[0]), float(q[1]))

    def edge_ok(self, r, tr, speed=None, away=False, stops=True, _alt=None):
        """(e28, 2; 5 Dec: Center drove 30 cm blind to the side while its camera sighting was refused, Right drove on a
        wrong own position, 15-24 cm apart: two of three hangs) With MIRLT_EDGE_WORSE, near an edge the move must pass
        the edge rule at BOTH places: where r believes it is, and where the camera has it (alt_spot: the same path moved
        there, with the camera's own doubt). Away from the edges (both places further than the rule's reach plus the
        move) nothing changes."""
        ok = self.edge_ok_one(r, tr, speed, away, stops)
        if not ok or not EDGE_WORSE or self.edge_rule == "fixed":
            return ok
        q = self.alt_spot(r)
        p = self.pos(r)
        if q is None or p is None:
            return ok
        dx, dy = q[0] - p[0], q[1] - p[1]
        reach = float(np.max(np.hypot(tr.x - p[0], tr.y - p[1]))) if len(tr.x) else 0.0
        near = self.need_cm(r, speed, True) + reach + math.hypot(dx, dy)
        if min(edge_dist(self.rect, *p), edge_dist(self.rect, *q)) > near:
            return ok
        tr2 = Traj.__new__(Traj)
        tr2.__dict__.update(tr.__dict__)
        tr2.x, tr2.y = tr.x + dx, tr.y + dy
        if getattr(tr, "loop_c", None) is not None:
            tr2.loop_c = (tr.loop_c[0] + dx, tr.loop_c[1] + dy)
        if getattr(tr, "end", None) is not None:
            tr2.end = (tr.end[0] + dx, tr.end[1] + dy)
        pc0 = r.pc
        r.pc = (self.t, q)
        try:
            ok2 = self.edge_ok_one(r, tr2, speed, away, stops, alt=True)
        finally:
            r.pc = pc0
        if not ok2:
            self.counts["edge_worse_refused"] = self.counts.get("edge_worse_refused", 0) + 1
            r.worse_t = self.t
        return ok2

    def edge_ok_one(self, r, tr, speed=None, away=False, stops=True, alt=False):
        """(e08, A2) Every sample of the move (turns on the spot: the body circle covers any heading; a curve's loop disc:
        its rim) keeps the derived clearance from every edge, the uncertainty growing with the plan's own execution
        margin (and the bubble when lost); the stop distance at its end (stops=False: a curve piece runs on into its
        loop disc, which is checked with the stop distance on its rim). A robot already inside the clearance (or away)
        may only take a move whose margin never gets worse and ends better. Fixed rule: the old checks."""
        if self.edge_rule == "fixed":
            if not self.invariant_ok(r, tr):
                return False
            if not getattr(tr, "loop_c", None) is not None and edge_dist(self.rect, *tr.end) < EDGE_CC + (
                    r.bubble if r.lost else 0.0):
                return False
            return True
        u0 = self.unc(r) if not alt else 2.45 * (self.trust[r.name].cam_sd or 1.0)   # (e28, 2) at the camera's spot
        p = self.pos(r)
        loop = getattr(tr, "loop_c", None) is not None
        xs, ys, ms = (tr.x[:-1], tr.y[:-1], tr.m[:-1]) if loop else (tr.x, tr.y, tr.m)
        grow = ms - (ms[0] if len(ms) else PLAN_M0)
        mar = []
        n = len(xs)
        shp = SHAPE and r.lost is not None and not self.ekf_live(r) and not alt
        if shp:
            # (e21, 1) lost: its error shape's reach toward each edge at every sample (the cone grown along this path),
            # not a circle of its largest reach
            along = r.shape.along_path([(float(a), float(b)) for a, b in zip(xs, ys)])
            if p is not None:
                mar.append(ES.rect_margin(self.rect, p[0], p[1], *r.shape.ellipse()) -
                           self.need_cm(r, None, False, PLAN_M0))
            for k in range(n):
                need = self.need_cm(r, speed, False, PLAN_M0 + max(0.0, float(grow[k])))
                mar.append(ES.rect_margin(self.rect, float(xs[k]), float(ys[k]), *along[k]) - need)
        else:
            if p is not None:
                mar.append(edge_dist(self.rect, *p) - self.need_cm(r, None, False, u0))
            if n and PLAN_BUDGET:
                # (e22, 6) every sample at once: need_cm is the half body + the camera bias + the doubt, linear in it
                base = self.need_cm(r, speed, False, 0.0)
                mar.extend((edge_dist_v(self.rect, xs, ys) - base - np.maximum(0.0, u0 + np.maximum(0.0, grow)))
                           .tolist())
            else:
                for k in range(n):
                    need = self.need_cm(r, speed, False, u0 + max(0.0, float(grow[k])))
                    mar.append(edge_dist(self.rect, xs[k], ys[k]) - need)
        if stops and not loop and n:
            # its stopping distance: the overrun carries on along the move's last direction (the path is extended by
            # it, so an inward move's overrun counts as inward and an outward one's as outward)
            px, py = (xs[-2], ys[-2]) if n >= 2 else (p if p is not None else (xs[-1], ys[-1]))
            dx, dy = xs[-1] - px, ys[-1] - py
            L = math.hypot(dx, dy)
            if L > 1e-6:
                sc = SR.stop_cm(speed, self.lead_tab.get(r.name)) / L
                ex, ey = xs[-1] + dx * sc, ys[-1] + dy * sc
                if shp:
                    mar.append(ES.rect_margin(self.rect, float(ex), float(ey), *along[-1]) -
                               self.need_cm(r, speed, False, PLAN_M0 + max(0.0, float(grow[-1]))))
                else:
                    mar.append(edge_dist(self.rect, ex, ey) - self.need_cm(r, speed, False,
                                                                           u0 + max(0.0, float(grow[-1]))))
        if loop:
            c = tr.loop_c        # the loop disc's rim: where it may coast and brake, any direction: the stop added
            if shp:
                e_ = along[-1] if n else r.shape.ellipse()
                need = self.need_cm(r, speed, True, PLAN_M0 + max(0.0, float(tr.m[-1] - LOOP_R - (ms[0] if len(ms)
                                                                                                    else 0))))
                mar.append(ES.rect_margin(self.rect, float(c[0]), float(c[1]), *e_) - LOOP_R - need)
            else:
                need = self.need_cm(r, speed, True, u0 + max(0.0, float(tr.m[-1] - LOOP_R - (ms[0] if len(ms) else 0))))
                mar.append(edge_dist(self.rect, *c) - LOOP_R - need)
        m0 = mar[0]
        if not away and m0 >= 0:
            ok = min(mar) >= 0
        else:
            # the shrink rule (observe.path_ok's, with the derived clearance): never worse, and ends better
            ok = all(m >= min(0.0, m0) - 0.5 for m in mar) and (mar[-1] >= 0 or mar[-1] > m0 + 0.5)
        if not ok and not alt and self.blind_fallback(r, tr, xs, ys, mar, speed):
            ok = True                                   # (e18, 5) a blind leg its own record allows
        if not ok:
            self.counts["edge_refused"] = self.counts.get("edge_refused", 0) + 1
            return False
        # the keep-outs and the possible-locations circle (observe.path_ok) stay as they were
        if not self.invariant_ok(r, tr, edge=False):
            return False
        return True

    def turn_need(self, r):
        """A turn on the spot: its corners sweep the body circle: the derived clearance without a stop (fixed: 9.2)."""
        if self.edge_rule == "fixed":
            return TURN_EDGE_CC + (r.bubble if r.lost else 0.0)
        return self.need_cm(r, None, False)

    def end_need(self, r, speed=None):
        """Where a move ends (a park spot, the reflex's new end): the derived clearance with the stop (fixed: 16)."""
        if self.edge_rule == "fixed":
            return EDGE_CC + (r.bubble if r.lost else 0.0)
        return self.need_cm(r, speed, True)

    def invariant_ok(self, r, tr, edge=True):
        """(11-05h, Nick 21:14, hard invariant) The possible-locations circle (half diagonal + its uncertainty, grown
        per cm when lost) never overlaps the board's edge (every side a drop, home too) or a keep-out anywhere along
        the move's samples, the turn's sweep included; a robot already overlapping may only shrink it."""
        import observe as OB
        pts = [(float(x), float(y)) for x, y in zip(tr.x, tr.y)]
        p = self.pos(r)
        if p is not None:
            pts = [tuple(p)] + pts
        kos = [(q["x"], q["y"], q["r"]) for q in self.keepouts if q.get("owner") != r.name]
        rect = self.rect if edge else (-1e6, -1e6, 1e6, 1e6)      # (e08) the edges: edge_ok's derived rule
        ok, why = OB.path_ok(pts, self.unc(r), rect, kos, BLIND_PER_CM if r.lost is not None else 0.0)
        if not ok:
            self.counts["invariant_refused"] = self.counts.get("invariant_refused", 0) + 1
        return ok

    def feasible(self, r, tr, edge_extra=0.0, gap_relax=0.0, ignore=(), away=False):
        """away: a robot that already stands too close may still take a move that never brings it closer (each
        sample at least its start's clearance - 0.5 cm) and ends clear (the escape and yield rungs)."""
        if self.edge_rule == "fixed":
            if not self.invariant_ok(r, tr):
                return False
            e = tr.end
            if edge_dist(self.rect, e[0], e[1]) < EDGE_CC + edge_extra + (r.bubble if r.lost else 0.0):
                return False
        else:
            spd = getattr(tr, "v", None)
            if not self.edge_ok(r, tr, spd, away=away):
                return False
            e = tr.end
            if edge_extra and edge_dist(self.rect, e[0], e[1]) < self.end_need(r) + edge_extra:
                return False
        if not self.keepout_ok(r, tr):
            return False
        for o in self.others(r):
            if o.name in ignore:
                need = REFLEX_CC
                ob = Traj.stand(self.t, *self.pos(o), m=self.margin0(o))
            else:
                need = PLAN_CC - gap_relax
                ob = o.traj
            if self.pinned(o) and self.pos(o) is not None:
                # (e16, 8b) held or stuck at an edge: a fixed obstacle where it stands, with its doubt, whatever its own
                # reservation says (home 08:48: Center pushed a held Right off the board)
                ob = Traj.stand(self.t, *self.pos(o), m=self.margin0(o) + self.pinned_extra(o))
                need = max(need, REFLEX_CC)
            if not away:
                if clearance(tr, ob, now=self.t) < need:
                    return False
                continue
            prof = clearance_profile(tr, ob, now=self.t)
            if prof[-1] < need:
                return False
            if (prof < np.minimum(need, prof[0] - 0.5)).any():
                return False
        return True

    def keepout_ok(self, r, tr):
        """(11-05c) Every sample of the move keeps its circle KEEP_GAP from every discovered keep-out; a robot that
        already stands too close may take a move that never brings it closer and ends clear (backing away)."""
        kos = [q for q in self.keepouts if q.get("owner") != r.name]     # (11-05h) not its own tilt spot
        if not kos:
            return True
        k = np.array([(q["x"], q["y"], q["r"]) for q in kos])
        d = np.hypot(tr.x[:, None] - k[None, :, 0], tr.y[:, None] - k[None, :, 1]) - k[None, :, 2] - tr.m[:, None] \
            - HALF - KEEP_GAP + PLAN_M0
        dm = d.min(axis=1)
        if (dm >= 0).all():
            return True
        return bool(dm[-1] >= 0 and (dm >= np.minimum(0.0, dm[0] - 0.5)).all())

    def parked_ok(self, r, tr):
        """(e26d) keepout_ok's rule against the parked robots' keep-outs alone (the creep's check: every other keep-out
        is left to the rules the creep had before)."""
        kos = [q for q in self.keepouts if q.get("parked")]
        if not kos:
            return True
        k = np.array([(q["x"], q["y"], q["r"]) for q in kos])
        d = np.hypot(tr.x[:, None] - k[None, :, 0], tr.y[:, None] - k[None, :, 1]) - k[None, :, 2] - tr.m[:, None] \
            - HALF - KEEP_GAP + PLAN_M0
        dm = d.min(axis=1)
        if (dm >= 0).all():
            return True
        return bool(dm[-1] >= dm[0] - 1e-6 and (dm >= np.minimum(0.0, dm[0] - 0.5)).all())

    def clear_ahead(self, r, d):
        """(e31, MIRLT_FRONT_FLOOR) The camera's picture has nothing d cm ahead of r's front: no other robot's middle
        within its body circle + 15 cm of the point d ahead (and between), no keep-out there, the board's edge further
        than d + half a body + 3 cm along its heading."""
        p, h = self.pos(r), self.heading(r)
        if p is None or h is None or r.lost is not None:
            return False
        u = (math.cos(math.radians(h)), math.sin(math.radians(h)))
        for s_ in (0.5, 1.0):
            f = (p[0] + u[0] * (BODY / 2 + s_ * d), p[1] + u[1] * (BODY / 2 + s_ * d))
            for o in self.R.values():
                q = self.pos(o)
                if o is not r and q is not None and math.dist(q, f) < HALF + 15.0:
                    return False
            if any(math.dist((q["x"], q["y"]), f) < q["r"] + 3.0 for q in self.keepouts):
                return False
        e = (p[0] + u[0] * (BODY / 2 + d + 3.0), p[1] + u[1] * (BODY / 2 + d + 3.0))
        return edge_dist(self.rect, *e) > 0.0

    def floor_learn(self, r, d):
        """(e31) A front reading under FLOOR_MAX_CM while it drives with nothing ahead by the camera is its own floor
        (the tilted sensor reading the board): kept with the 15 cm cell it was read in; the band (5th-95th percentile,
        1 cm either side) once FLOOR_MIN_N readings from FLOOR_MIN_CELLS cells; then the firmware's follow_look_cm is
        pushed under the band (never under safe_front_cm) so it stops stopping on its own floor."""
        if not self.clear_ahead(r, d):
            return
        p = self.pos(r)
        fl = r.__dict__.setdefault("floor_rd", [])
        fl.append((round(d, 1), (int(p[0] // 15), int(p[1] // 15))))
        del fl[:-400]
        if len(fl) < FLOOR_MIN_N or len({c for _, c in fl}) < FLOOR_MIN_CELLS:
            return
        v = sorted(x for x, _ in fl)
        lo, hi = v[int(0.05 * (len(v) - 1))] - 1.0, v[int(0.95 * (len(v) - 1))] + 1.0
        r.floor_band = (lo, hi)
        want = round(max(SAFE_FRONT_CM, min(FOLLOW_LOOK_CM, lo - 1.0)) * 2) / 2.0
        if abs(want - r.__dict__.get("look_sent", FOLLOW_LOOK_CM)) >= 0.5 and \
                self.t - r.__dict__.get("look_sent_t", -1e9) >= 30.0:
            r.look_sent, r.look_sent_t = want, self.t
            self.out(r, "set follow_look_cm %.1f" % want)
            self.counts["floor_look_pushed"] = self.counts.get("floor_look_pushed", 0) + 1
            self.event(r, "own floor", "its front sensor reads its own floor at %.1f-%.1f cm with nothing ahead (%d "
                       "readings, %d places): its drive's front stop set to %.1f cm" % (
                           lo, hi, len(fl), len({c for _, c in fl}), want))

    def floor_stop(self, r, d, info):
        """(e31) A front stop that is its own floor: the camera has nothing ahead and the reading is inside its learned
        band, or (no band yet) the zones read like a floor: 4 or more of the 5 between 8 and 20 cm within 6 cm of each
        other (the 10 Dec evening run: 15.7 12.1 11.9 11.7 11.3 on a clear board)."""
        if not FRONT_FLOOR or not self.clear_ahead(r, d):
            return False
        b = r.__dict__.get("floor_band")
        if b is not None and b[0] - 1.0 <= d <= b[1] + 1.0:
            return True
        import re as _re
        m = _re.search(r"zones ([-0-9. ]+)", info)
        if m:
            z = [float(x) for x in m.group(1).split() if x]
            zz = sorted(x for x in z if 8.0 <= x <= 20.0)
            if len(zz) >= 4 and any(zz[i + 3] - zz[i] <= 6.0 for i in range(len(zz) - 3)):
                return True
        return False

    def felt(self, r, info):
        """(11-05c) Its own front sensor (or edge guard) stopped a step: where the thing it felt is. Next to another
        robot's known spot it is that robot (no keep-out); otherwise a keep-out for the rest of the run (discovered:
        a wall, an object, a robot the camera does not see), cleared again only if a robot's camera track later
        drives through it. The next move backs away."""
        p, h = self.pos(r), self.heading(r)
        if p is None:
            return
        import re as _re
        m = _re.search(r"obstacle (-?[0-9.]+) cm", info)
        d = max(0.0, float(m.group(1))) if m else 1.0
        u = (math.cos(math.radians(h)), math.sin(math.radians(h)))
        if "tilted" in info and HANG_GROW:
            # (e19, H6) tilted at an edge: the drop is the nearest edge, wherever the nose points (it may have backed
            # or turned over it): felt outward from its middle, so its forward-inward try is not blocked by its own spot
            ia = math.radians(SR.inward_heading(self.rect, *p))
            u = (-math.cos(ia), -math.sin(ia))
        f = (p[0] + u[0] * (BODY / 2 + d), p[1] + u[1] * (BODY / 2 + d))
        if m and "tilted" not in info and "stall" not in info and self.floor_stop(r, d, info):
            # (e31, MIRLT_FRONT_FLOOR; the 10 Dec evening 8-h run: Center's front stops at 10.5 and 11.2 cm on a clear
            # board, kept out for the rest of the run) its own floor: no keep-out, no back-off; the reading teaches it
            self.counts["floor_stops"] = self.counts.get("floor_stops", 0) + 1
            self.floor_learn(r, d)
            self.event(r, "floor, not an obstacle", "its front stop at %.1f cm: the camera has nothing ahead and the "
                       "reading is its own floor (%s): no keep-out, it drives on" % (
                           d, "band %.1f-%.1f cm" % r.floor_band if r.__dict__.get("floor_band") else "zones alike"))
            r.back_off = None
            return
        r.back_off = dict(t=self.t, h=h, edge=("edge" in info or "tilted" in info) and not m)   # (e16) edge stops
        self.counts["front_stops"] += 1
        who = [o.name for o in self.R.values() if o is not r and self.pos(o) is not None and
               math.dist(self.pos(o), f) < HALF + 3.0]
        if PARKED_REID and not who and m and "tilted" not in info and not ("edge" in info and not m):
            o_ = self.parked_found_by_touch(r, f, u)
            if o_ is not None:
                who = [o_.name]
        src = "edge guard" if "edge" in info and not m else "front sensor"
        if "tilted" in info:
            src = "tilt"
        if src == "edge guard" and " line" in info:
            # (e08, A5; Nick 6 Nov: surface marks logged, nothing else) a line-sensor trip the bottom zone does not
            # confirm, with the camera putting the robot well inside the board, is a mark on the surface: logged, no
            # keep-out (observe.edge_trip_kind, the rule run_plan uses)
            import observe as OB
            cam_e = edge_dist(self.rect, r.cam[1], r.cam[2]) if (r.cam is not None and self.fresh(r)) else None
            # (e10, run 2 incident b) the camera's distance less the fused pose's uncertainty: 9.4 cm in with 6 cm of
            # doubt is not "well inside" (MIRLT_MARK_UNC=0: the camera's distance alone, as before)
            u_m = self.unc(r) if (self.mark_unc and cam_e is not None) else 0.0
            kind = OB.edge_trip_kind(True, False, cam_e - u_m if cam_e is not None else None,
                                     0.0 if cam_e is not None else None)
            if self.mark_unc and kind == "edge" and cam_e is not None and cam_e > OB.SURFACE_MARK_CAM_CM:
                self.counts["marks_deferred"] = self.counts.get("marks_deferred", 0) + 1
                self.event(r, "edge, not a mark", "its line sensors saw dark %.0f cm inside the board by the camera, "
                           "but the position is only sure to %.0f cm: treated as the edge" % (cam_e, u_m))
            self.log("surface_marks", dict(t=round(self.t, 2), robot=r.name, x=round(f[0], 1), y=round(f[1], 1),
                                           cam_edge_cm=round(cam_e, 1) if cam_e is not None else "", kind=kind,
                                           info=info, unc_cm=round(u_m, 2)))
            if kind == "surface_mark":
                self.counts["surface_marks"] = self.counts.get("surface_marks", 0) + 1
                self.event(r, "surface mark", "its line sensors saw dark %.0f cm inside the board by the camera, the "
                           "bottom zone saw floor: a mark on the surface, logged (nothing mapped)" % cam_e)
                return
        hd_bad = DROP_GUARDED and (r.lost is not None or r.__dict__.get("head_unknown") is not None or
                                   r.__dict__.get("corr_unconf") is not None or r.__dict__.get("hd_confirm") is not None)
        if self.ws is not None and src == "edge guard" and hd_bad:
            # (e25b, N1: drop strips along a heading 100 deg wrong put the board's edge a median 14.6 cm away against a
            # real 49) its heading is not confirmed: the drop is not mapped (the keep-out below still keeps it away)
            self.counts["drops_unmapped"] = self.counts.get("drops_unmapped", 0) + 1
            self.event(r, "drop felt, not mapped", "its edge guard felt a drop, but its heading is not confirmed (%s): "
                       "the workspace map is not changed" % ("lost" if r.lost is not None else "after a correction"))
        elif self.ws is not None and src == "edge guard":
            # (e10, C2) the proven workspace: a drop felt there, never proven again this run
            reach = BOTTOM_REACH_CM if "bottom" in info else LINE_REACH_CM
            if DROP_GUARDED:
                # (e25b, N1) shallow: as deep as the felt line could be off (its position doubt at 95 %) and one cell,
                # not a fixed 30 cm (derived; DOE: no)
                k = self.ws.drop_at(p[0], p[1], h, reach, depth_cm=self.ws.cell + 2.45 * max(
                    self.trust[r.name].cam_sd or 1.0, self.unc(r) / 2.45))
            else:
                k = self.ws.drop_at(p[0], p[1], h, reach)
            if k:
                self.event(r, "drop felt", "its %s felt a drop %.0f cm ahead at %.1f, %.1f: %d cells of the workspace "
                           "marked as a drop" % ("bottom zone" if "bottom" in info else "line sensors", reach, p[0],
                                                 p[1], k))
        if who:
            self.event(r, "felt a robot", "%s stopped it %.1f cm ahead at %.1f, %.1f: that is %s (no keep-out)" % (
                src, d, f[0], f[1], who[0]))
            return
        self.wall_check(r, f, src, h)
        # (e08, A6, one rule with run_plan: safety_rules.keepout_confirmed) a second felt point near an earlier one
        # (still on the map or faded) confirms it; a real drop, edge or tilt is confirmed at once; a single sensor-only
        # stop is unconfirmed and fades after safety_rules.UNCONFIRMED_S
        hist = self.__dict__.setdefault("felt_hist", [])
        before = any(math.dist((hx, hy), f) < SR.CONFIRM_NEAR_CM for hx, hy in hist)
        hist.append((f[0], f[1]))
        del hist[:-400]
        conf = SR.keepout_confirmed(src, felt_before=before)
        if FRONT_FLOOR and src == "front sensor":
            # (e31; the 10 Dec evening run: two false stalls and floor readings made permanent keep-outs) the front
            # sensor alone (a stall included) never makes a keep-out for the run: it fades after UNCONFIRMED_S unless
            # the camera sees the thing, and a camera track through it clears it sooner
            conf = False
        for q in self.keepouts:
            if math.dist((q["x"], q["y"]), f) < 1.0 or (conf and not q.get("confirmed", True) and
                                                        math.dist((q["x"], q["y"]), f) < SR.CONFIRM_NEAR_CM):
                if conf and not q.get("confirmed", True):
                    q["confirmed"] = True
                    self.log("keepouts", dict(q, what="confirmed (felt again)"))
                if math.dist((q["x"], q["y"]), f) < 1.0:
                    return
        q = dict(x=round(f[0], 1), y=round(f[1], 1), r=KEEP_R, t=round(self.t, 2), robot=r.name, src=src,
                 edge_cm=round(edge_dist(self.rect, *f), 1), d_cm=d, confirmed=conf)
        self.keepouts.append(q)
        self.counts["keepouts"] += 1
        self.log("keepouts", dict(q, what="found"))
        self.event(r, "keep-out", "%s felt something %.1f cm ahead at %.1f, %.1f (%.1f cm inside the board's edge): %s"
                   % (src, d, f[0], f[1], q["edge_cm"], "kept out of for the rest of the run (confirmed)" if conf or
                      self.keepout_rule == "permanent" else "unconfirmed: fades in %.0f s unless felt again"
                      % SR.UNCONFIRMED_S))

    def wall_check(self, r, f, src, h=None):
        """(11-05c) Discover, don't pre-map: a thing felt inside the edge band (closer to a side than a planned body's
        face can be, EDGE_CC - HALF) is that side's real wall or edge: the side moves in to it for the rest of the run
        (never out; at most WALL_MAX_IN, beyond that it is an object, a keep-out only)."""
        x0, y0, x1, y1 = self.rect if self.ws is None else self.ws.board
        sides = [(f[0] - x0, 0), (f[1] - y0, 1), (x1 - f[0], 2), (y1 - f[1], 3)]
        d, k = min(sides)
        if d < WALL_MIN_IN or d > EDGE_CC - HALF or d > WALL_MAX_IN:
            return
        if h is not None:                    # only when it faced that side (a glancing touch says little)
            normal = (180.0, -90.0, 0.0, 90.0)[k]
            if abs(wrap180(h - normal)) > 35.0:
                return
        # two felt points on the same side at about the same depth (+-3 cm), 15 cm or more apart along it
        pend = self.__dict__.setdefault("wall_pend", {}).setdefault(k, [])
        twin = [q for q in pend if abs(q[0] - d) <= 3.0 and abs(q[1] - f[1 - k % 2]) >= 15.0]
        pend.append((d, f[1 - k % 2]))
        if not twin:
            self.event(r, "wall?", "its %s felt something %.1f cm inside the %s side: one more there and that side "
                       "moves in" % (src, d, ("x_min", "y_min", "x_max", "y_max")[k]))
            return
        d = min(d, min(q[0] for q in twin))
        rect = list(self.rect if self.ws is None else self.ws.board)
        rect[k] = rect[k] + d if k < 2 else rect[k] - d
        if self.ws is not None:
            # (e10, C2) the proven workspace: every cell past the felt side is a drop from now on
            self.ws.cut_side(k, rect[k])
            self.ws.board = tuple(rect)
        else:
            self.rect = tuple(rect)
        self.log("keepouts", dict(x=round(f[0], 1), y=round(f[1], 1), r=0.0, t=round(self.t, 2), robot=r.name, src=src,
                                  edge_cm=round(d, 1), d_cm="", what="wall: the %s side moved in %.1f cm" % (
                                      ("x_min", "y_min", "x_max", "y_max")[k], d)))
        self.event(r, "wall found", "its %s felt the board's %s side %.1f cm inside where the calibration has it: "
                   "board now x %.1f-%.1f, y %.1f-%.1f cm" % (src, ("x_min", "y_min", "x_max", "y_max")[k], d,
                                                             *[rect[i] for i in (0, 2, 1, 3)]))

    def clear_keepouts(self):
        """A keep-out a robot's verified camera track drives through was not a fixed thing (a robot the camera did not
        see then, a hand): dropped."""
        for q in list(self.keepouts):
            # (e08, A6) unconfirmed (one sensor-only stop) keep-outs fade after safety_rules.UNCONFIRMED_S
            if not SR.keepout_alive(q, self.t, self.keepout_rule):
                self.keepouts.remove(q)
                self.counts["keepouts_faded"] = self.counts.get("keepouts_faded", 0) + 1
                self.log("keepouts", dict(q, what="faded (unconfirmed for %.0f s)" % SR.UNCONFIRMED_S))
        for r in self.R.values():
            if r.lost is not None or not self.fresh(r) or r.mode in ("out", "gone"):
                continue
            p = self.pos(r)
            if DROP_GUARDED and self.ws is not None and r.cam is not None and hasattr(self.ws, "clear_drops"):
                # (e25b, N1) its camera track crossed cells marked as a drop: its body stood there, so they are table
                k = self.ws.clear_drops(r.cam[1], r.cam[2], max(0.0, HALF - 2.45 * (self.trust[r.name].cam_sd or 1.0)))
                if k:
                    self.counts["drops_cleared"] = self.counts.get("drops_cleared", 0) + k
                    self.event(r, "drop cleared", "its camera track went through %d cells marked as a drop at %.1f, "
                               "%.1f: they are table" % (k, r.cam[1], r.cam[2]))
            for q in list(self.keepouts):
                if q.get("parked"):
                    continue            # (e26d) a parked robot's keep-out moves with its own sightings (on_parked_seen)
                if q.get("owner"):
                    # (11-05h) a tilted robot's own keep-out: dropped once it has left it (backed off, level again)
                    if q["owner"] == r.name and math.dist(p, (q["x"], q["y"])) > q["r"] + 5.0 and \
                            not getattr(r, "tilted", False):
                        self.keepouts.remove(q)
                        self.log("keepouts", dict(q, what="%s left its tilt spot" % r.name))
                    continue
                if math.dist(p, (q["x"], q["y"])) < HALF - 1.0 and self.t - q["t"] > 2.0:
                    self.keepouts.remove(q)
                    self.log("keepouts", dict(q, what="cleared by %s's camera track" % r.name))
                    self.event(r, "keep-out cleared", "its camera track went through the keep-out at %.1f, %.1f"
                               % (q["x"], q["y"]))

    def track_backout(self, r):
        """(e16, item 7; Nick 11 Nov 08:45: "it can still back up but it's not, it's just still") A robot at an edge
        came in over ground it has just driven: it reverses along its own recorded track (observe.track_back_target)
        to the first point of it where the derived edge rule is met (its clearance with its error sum and the stop
        where it ends: end_need), as one straight chord that stays on the track. The reverse is checked against the
        others' reservations (with a held robot's doubt, 8b) and the keep-outs. A curved track gives a shorter chord
        and it goes on from its end (the trail keeps only what is still behind it). None: no track behind it, or it is
        blocked: the caller holds and asks (never gives up)."""
        import observe as OB
        p, h = self.pos(r), self.heading(r)
        tr_ = getattr(r, "trail", None)
        if p is None or tr_ is None or len(tr_.pts) < 2:
            self.event(r, "no track to back out on", "its own track behind it is not recorded: it holds")
            return None
        need = self.end_need(r, BACK_V)
        e_now = edge_dist(self.rect, *p)
        tgt = OB.track_back_target(tr_.pts, p, h, lambda q: edge_dist(self.rect, *q) >= need,
                                   tol_cm=OB.TRAIL_TOL_CM + (r.bubble if r.lost else 0.0),
                                   keep_fn=(lambda q: edge_dist(self.rect, *q) >= e_now - 0.5) if BACKOUT_ON_BOARD
                                   else None)
        if tgt is None or tgt["L"] < 1.0:
            self.counts["track_back_none"] = self.counts.get("track_back_none", 0) + 1
            return None
        L = tgt["L"]
        tr = Traj.move(self.t + 0.2, p, wrap180(h + 180.0), 0.0, L, BACK_V, m0=self.margin0(r))
        tr.track_back = True
        if not self.keepout_ok(r, tr):
            self.event(r, "track back blocked", "a keep-out lies on its own track behind it: it holds")
            return None
        for o in self.others(r):
            ob = o.traj
            if self.pinned(o):
                ob = Traj.stand(self.t, *self.pos(o), m=self.margin0(o) + self.pinned_extra(o))
            if clearance(tr, ob, now=self.t) < REFLEX_CC:
                self.counts["track_back_blocked"] = self.counts.get("track_back_blocked", 0) + 1
                self.event(r, "track back blocked", "%s is on or near its own track behind it: it holds" % o.name)
                return None
        k = tgt["k"]
        if not self.reverse_ok(r, ("reverse", None, 0.0, L, BACK_V, tr)):
            return None                    # (e19, H4) its track rests on an unconfirmed pose and leads toward an edge
        tr_.pts = tr_.pts[:k + 1]          # what is still behind it once it has reversed there
        self.counts["track_backs"] = self.counts.get("track_backs", 0) + 1
        self.log("track_back", dict(t=round(self.t, 2), robot=r.name, x=round(p[0], 1), y=round(p[1], 1),
                                    L_cm=L, need_cm=round(need, 2), edge_cm=round(edge_dist(self.rect, *p), 2),
                                    cleared=int(tgt["cleared"])))
        self.event(r, "backs out along its track", "%s (the edge rule needs %.1f cm from the edge; it is %.1f cm)" % (
            tgt["words"], need, edge_dist(self.rect, *p)))
        self.fallback(r, 0, "reverse", "an edge stop: back along its own track (proven table), then re-plan")
        if not tgt["cleared"]:
            r.back_off = dict(t=self.t, h=h, edge=True)        # not clear yet: the next chord after this one
        return "reverse", None, 0.0, L, BACK_V, tr

    # -- (e16, 8c) pushes and collisions ---------------------------------------------------------------------------
    def contact(self, r, why, src):
        """A contact: logged (contact.csv, event), and every robot near r (within a reflex gap plus what it covers at top
        speed in the reflex's reaction time, plus a pinned robot's doubt) is stopped and backs away; r too if it drives."""
        self.counts["contacts"] = self.counts.get("contacts", 0) + 1
        r.contact_t = self.t                         # (e33) no heading from the next HEAD_AFTER_CONTACT_S
        p = self.pos(r)
        reach = PLAN_CC + V_MAX * HARD_T_S
        near = [o for o in self.R.values() if o is not r and o.mode not in ("out", "gone") and p is not None and
                self.pos(o) is not None and math.dist(p, self.pos(o)) <= reach + self.pinned_extra(o)]
        stopped = []
        for o in near + [r]:
            if o.move is not None:
                self.halt(o, "contact at %s: %s" % (r.name, why))
                self.end_move(o)
                o.back_off = dict(t=self.t, h=self.heading(o), edge=False)
                o.busy_until = self.t + 0.5
                stopped.append(o.name)
        self.log("contact", dict(t=round(self.t, 2), robot=r.name, src=src, why=why,
                                 x=round(p[0], 1) if p else "", y=round(p[1], 1) if p else "",
                                 near=";".join(o.name for o in near), stopped=";".join(stopped)))
        self.event(r, "contact", "%s (%s); stopped: %s" % (why, src, ", ".join(stopped) or "nobody was moving"))

    def contact_watch(self, r):
        """(e16, 8c) Every half second. Standing (not commanded): its camera spot moving past its own measured noise,
        sustained (observe.moved_in_evidence, the same test as a hand's move) is a push. Driving: its camera progress
        over PROGRESS_WIN_S under PROGRESS_MIN of its own wheels' is pushing or blocked: it stops and backs off."""
        if r.mode in ("out", "gone", "start") or r.cam is None or r.lost is not None or not self.fresh(r):
            return
        import observe as OB
        cw = r.__dict__.setdefault("cwatch", dict(fx=[], t_idle=None))
        if r.mode == "idle" and r.move is None:
            if cw["t_idle"] is None:
                cw.update(t_idle=self.t, fx=[])
            if self.t - cw["t_idle"] < 1.0:
                return                                 # settling after its last move
            fx = cw["fx"]
            if not fx or fx[-1][2] != r.cam[0]:
                fx.append((r.cam[1], r.cam[2], r.cam[0]))
                del fx[:-60]
            if len(fx) >= 8:
                ok, ev = OB.moved_in_evidence([f[:2] for f in fx[:-3]][-30:], [f[:2] for f in fx], k_sigma=CONTACT_K)
                if ok:
                    cw.update(t_idle=self.t, fx=[])
                    self.contact(r, "moved while standing (nothing commanded): " + ev, "camera")
            return
        cw["t_idle"] = None
        mv = r.move
        if mv is None or mv.get("phase") != "drive" or len(r.cam_hist) < 3 or len(r.own_hist) < 3 or \
                mv.get("t_drive") is None or self.t - mv["t_drive"] < PROGRESS_WIN_S:
            cw["slow"] = 0
            return
        c1, o1 = r.cam_hist[-1], r.own_hist[-1]
        ch = [q for q in r.cam_hist if q[0] >= c1[0] - PROGRESS_WIN_S]
        oh = [q for q in r.own_hist if q[0] >= o1[0] - PROGRESS_WIN_S]
        if len(ch) < 3 or len(oh) < 3 or ch[-1][0] - ch[0][0] < 0.7 * PROGRESS_WIN_S:
            return
        wheel = math.hypot(oh[-1][1] - oh[0][1], oh[-1][2] - oh[0][2])
        cam = math.hypot(ch[-1][1] - ch[0][1], ch[-1][2] - ch[0][2])
        if wheel < 4.0 * math.sqrt(2.0) * 1.0:        # its wheels' travel must clear the camera's noise (1 cm sigma)
            return
        cw["slow"] = cw.get("slow", 0) + 1 if cam < PROGRESS_MIN * wheel else 0
        if cw["slow"] >= PROGRESS_N:
            cw["slow"] = 0
            self.contact(r, "its camera progress %.1f cm against its wheels' %.1f cm in %.1f s: pushing or blocked" % (
                cam, wheel, PROGRESS_WIN_S), "progress")

    def on_raw_motion(self, name, t, ax, ay, lifted=None):
        """(e16, 8c, 8a) The robot's accelerometer (RAW ax, ay in g) and its own lift flag: a jolt while standing (a
        robot or a hand hit it) is a contact; a lift is the evidence that a person moved it (moved in)."""
        r = self.R.get(name)
        if r is None or ax is None or ay is None:
            return
        if lifted:
            r.lifted_t = self.t
        if not CONTACT_WATCH:
            return
        hist = r.__dict__.setdefault("acc_hist", [])
        if r.mode != "idle" or r.move is not None:
            del hist[:]
            r.__dict__.pop("acc_sorted", None)
            return
        a = math.hypot(ax, ay)
        if PASS_FAST:
            srt = r.__dict__.get("acc_sorted")
            if srt is None or len(srt) != len(hist):
                srt = r.acc_sorted = sorted(hist)
            while len(hist) > 199:                      # e28's base: the last 199 rows before this one
                old_ = hist.pop(0)
                del srt[bisect.bisect_left(srt, old_)]
            med, sig = self._acc_stats(r, hist)        # (e29) the same median and MAD, kept sorted as rows come
            hist.append(a)
            bisect.insort(srt, a)
            if med is None:
                return
        else:
            hist.append(a)
            del hist[:-200]
            if len(hist) < 30:
                return
            base = sorted(hist[:-1])
            med = base[len(base) // 2]
            dev = sorted(abs(v - med) for v in base)
            sig = 1.4826 * dev[len(dev) // 2]
        if abs(a - med) > max(IMPACT_K * sig, IMPACT_FLOOR_G):
            del hist[:]
            r.__dict__.pop("acc_sorted", None)
            self.contact(r, "a jolt of %.2f g while standing (its noise %.3f g)" % (abs(a - med), sig), "accelerometer")

    @staticmethod
    def _acc_stats(r, hist):
        """(e29, MIRLT_PASS_FAST) The standing jolt check's median and 1.4826 x MAD of the rows kept so far (before the
        new one), as e28's sorts give them, from a list kept sorted: the median by index, the MAD by walking out from
        it. None before 29 rows."""
        srt = r.__dict__.get("acc_sorted")
        if srt is None or len(srt) != len(hist):
            srt = r.acc_sorted = sorted(hist)
        n = len(srt)
        if n < 29:
            return None, None
        med = srt[n // 2]
        # the k-th smallest |v - med| (k = n // 2): merge the two sides of the median
        k = n // 2
        lo, hi = n // 2 - 1, n // 2
        d = 0.0
        for _ in range(k + 1):
            dl = med - srt[lo] if lo >= 0 else float("inf")
            dh = srt[hi] - med if hi < n else float("inf")
            if dl <= dh:
                d, lo = dl, lo - 1
            else:
                d, hi = dh, hi + 1
        return med, 1.4826 * d

    def pinned(self, r):
        """(e16, 8b) Held or stuck at an edge (waiting for a hand, unsure and holding, tilted), or rejoined and not yet
        driven away: every other robot plans round it as a fixed obstacle, with its doubt."""
        if not PINNED_OBSTACLE or r.mode in ("gone",):
            return False
        if r.name in (self.__dict__.get("need_hand") or {}) or self.edge_stuck_why(r) is not None:
            return True
        if getattr(r, "tilted", False) or getattr(r, "held", None):
            return True
        rj = r.__dict__.get("rejoined_at")
        if rj is not None:
            p = self.pos(r)
            if p is not None and math.dist(p, rj) <= HALF:
                return True
            r.rejoined_at = None
        return False

    def pinned_extra(self, r):
        """(e16, 8b) How much wider a pinned robot is kept: its own uncertainty beyond the plan's margin, and at least
        the distance between where its own pose and the camera put it (home 08:48: 3.4-6.8 cm), so it is kept clear
        wherever of the two it really is."""
        if not self.pinned(r):
            return 0.0
        d = 0.0
        if r.own is not None and r.cam is not None and not (SLIP_WATCH and self.slipping(r)):
            # ((e28, 1) slipping: its own pose walks with wheels that do not move it; the camera's spot is where it is)
            d = math.hypot(r.own[1] - r.cam[1], r.own[2] - r.cam[2])
        return max(0.0, self.unc(r) - PLAN_M0, d)

    def back_move(self, r, Ls=BACK_CM, why="its own front stop", inward=False):
        res = self._back_move(r, Ls, why, inward)
        if res is not None and not self.reverse_ok(r, res):
            return None                    # (e19, H4) no reverse toward an edge on an unconfirmed pose
        return res

    def _back_move(self, r, Ls=BACK_CM, why="its own front stop", inward=False):
        """Straight backwards (firmware rev drive: no front check; no rear sensor, so short and slow) along its
        heading: the longest of Ls that keeps the others' reservations and the keep-outs. inward: only if it ends
        further from the edge than it starts."""
        p, h = self.pos(r), self.heading(r)
        import observe as OB
        # (11-05h, 4'; Nick 21:11) a reverse only over space shown safe by evidence that fits its uncertainty: its own
        # breadcrumb trail (no camera needed), or a fresh camera fix showing room behind; else none (the ladder's
        # turn on the spot then forward is the "look before backing")
        e0 = edge_dist(self.rect, *p)
        others = [self.pos(o) for o in self.others(r) if self.pos(o) is not None]
        kos = [(q["x"], q["y"], q["r"]) for q in self.keepouts if q.get("owner") != r.name]
        fresh = r.cam is not None and self.fresh(r) and r.lost is None
        fm = getattr(r, "fmem", None)
        for L in Ls:
            if fm is not None and fm.same("back off" if not inward else "reverse", -1, L, p[0], p[1]):
                continue                               # (3b) failed here before: not repeated unchanged
            how, L_ok, why_ = OB.back_out_plan(L, trail=getattr(r, "trail", None), bubble_cm=r.bubble if r.lost
                                               else 0.0, cam=(p[0], p[1], h) if fresh else None,
                                               cam_age_s=0.0 if fresh else None, rect=self.rect, others=others,
                                               keepouts=kos)
            if how not in ("reverse_trail", "reverse_camera") or L_ok < L - 0.5:
                self.counts["reverse_refused"] = self.counts.get("reverse_refused", 0) + 1
                continue
            tr = Traj.move(self.t + 0.2, p, wrap180(h + 180.0), 0.0, L, BACK_V, m0=self.margin0(r))
            e1 = edge_dist(self.rect, *tr.end)
            # backwards is blind: away from the edges by the turn margin, or (inward) at least further in than now.
            # (e08, A2) not inward: the derived clearance with its stop where it ends
            far = TURN_EDGE_CC + (r.bubble if r.lost else 0.0) if self.edge_rule == "fixed" else \
                self.end_need(r, BACK_V)
            if e1 < (HALF + 1.0 + (r.bubble if r.lost else 0.0) if inward else far) or \
                    (inward and e1 < e0 + (INWARD_GAIN_CM if Ls == CORNER_BACK_CM else 1.0)):
                continue
            if not self.keepout_ok(r, tr) or not self.invariant_ok(r, tr):
                continue
            if self.edge_rule != "fixed" and not self.edge_ok(r, tr, BACK_V, away=inward):
                continue                     # (e08, A2) blind backing: the derived rule on its whole path too
            if all(clearance_profile(tr, o.traj, now=self.t)[-1] >= REFLEX_CC for o in self.others(r)):
                return ("back off" if not inward else "reverse"), None, 0.0, L, BACK_V, tr
        return None

    def make(self, r, turn, L, v, t0=None):
        p, h = self.pos(r), self.heading(r)
        if SHAPE and SHAPE_PLAN and r.lost is not None:      # (e21, 3) the shape grows along the path itself
            tr = Traj.move(self.t + 0.2 if t0 is None else t0, p, h, turn, L, v, m0=self.margin0(r, iso_only=True))
            return self.shape_on(r, tr, h)
        grow = BLIND_PER_CM if r.lost is not None else 0.0
        return Traj.move(self.t + 0.2 if t0 is None else t0, p, h, turn, L, v, m0=self.margin0(r), bubble_grow=grow)

    def can_turn_here(self, r):
        p = self.pos(r)
        return edge_dist(self.rect, *p) >= self.turn_need(r)

    def try_probe(self, r):
        """(e10, C2, the probe-ahead setting) A robot standing near ground nobody has proven (the camera cannot see it,
        a dark patch, past the typed board) drives slowly straight into it from proven ground: the planner lets the move
        through a temporary corridor (PROBE cells) which the robot's own bottom zone and line sensors guard; what its
        wheels roll over is proven (felt), a drop it feels is marked. Returns a stop-turn move or None."""
        ws = self.ws
        if ws is None or not self.probe_ahead or r.lost is not None or getattr(r, "tilted", False) or \
                self.t - r.__dict__.get("probe_t", -1e9) < PROBE_EVERY_S:
            return None
        p, h = self.pos(r), self.heading(r)
        if p is None or h is None:
            return None
        r.probe_t = self.t
        fr = ws.frontier(p[0], p[1], PROBE_REACH_CM)
        if not fr:
            return None
        turn_ok = self.can_turn_here(r)
        step = max(1, len(fr) // 16)
        for d, ux, uy, di, dj in fr[::step][:16]:
            dx, dy = -float(di), -float(dj)
            T = (ux + dx * PROBE_IN_CM, uy + dy * PROBE_IN_CM)
            L = math.dist(p, T)
            if L < 6.0 or L > PROBE_MAX_L:
                continue
            hd = math.degrees(math.atan2(T[1] - p[1], T[0] - p[0]))
            if abs(wrap180(hd - math.degrees(math.atan2(dy, dx)))) > 35.0:
                continue                         # it must meet the unknown ground nearly head-on (its sensors look ahead)
            turn = wrap180(hd - h)
            if abs(turn) >= 3.0 and not turn_ok:
                continue
            # the corridor: from 15 cm before the unknown ground to the probe's end, as wide as the edge rule asks along
            # a path this long (its doubt grows with the length: PLAN_M_MAX) plus its stop
            cells = ws.provisional(ux - dx * 15.0, uy - dy * 15.0, T[0], T[1],
                                   self.end_need(r, PROBE_V) + PLAN_M_MAX + 2.0)
            tr = self.make(r, turn, L, PROBE_V)
            ok = self.feasible(r, tr)
            if not ok:
                self.counts["probe_refused"] = self.counts.get("probe_refused", 0) + 1
            if ok:
                r.probe_cells = cells
                self.counts["probes"] = self.counts.get("probes", 0) + 1
                self.fallback(r, 0, "probe", "probes %.0f cm into ground nobody has proven (%.0f, %.0f), at %.0f cm/s"
                              % (PROBE_IN_CM, T[0], T[1], PROBE_V))
                return "probe", None, turn, L, PROBE_V, tr
            ws.clear_provisional(cells)
        return None

    def probe_over(self, r):
        """(e10, C2) A probe that is over, by any path (done, an edge felt, halted, lost from view): what its wheels
        rolled over is proven, the rest of its corridor unknown again, and it comes back the way it went."""
        pa = r.__dict__.get("probe_active")
        if pa is None or (r.mode == "move" and r.move is not None and r.move.get("kind") == "probe"):
            return
        r.probe_active = None
        self.felt_mark(r)
        if self.ws is not None:
            self.ws.clear_provisional(pa["cells"])
        r.probe_ret = dict(p0=pa["p0"])

    def probe_return(self, r):
        """(e10, C2) After a probe: straight back (reversing) along the strip it just proved, towards where it started;
        the strip is felt table and the start was proven. Only the keep-outs and the others' plans are checked; when
        another robot's plan holds the far end, a shorter way back (at least to seen ground); tried again while it is
        still out on unproven ground."""
        ret = r.__dict__.get("probe_ret")
        self.counts["probe_return_tries"] = self.counts.get("probe_return_tries", 0) + 1
        p, h = self.pos(r), self.heading(r)
        if ret is None or ret.get("p0") is None or p is None or h is None:
            r.probe_ret = None
            return None
        Lf = math.dist(p, ret["p0"])
        ret["tries"] = ret.get("tries", 0) + 1
        if Lf < 2.0 or (ret["tries"] > 20 and self.ws is not None and self.ws.state(*p) == 1):
            r.probe_ret = None                       # back on seen ground: the usual rules from here
            return None
        for L in sorted({Lf, 0.75 * Lf, 0.5 * Lf, min(Lf, 20.0)}, reverse=True):
            tr = Traj.move(self.t + 0.2, p, wrap180(h + 180.0), 0.0, L, BACK_V, m0=self.margin0(r))
            if not self.keepout_ok(r, tr):
                continue
            if any(clearance_profile(tr, o.traj, now=self.t)[-1] < REFLEX_CC for o in self.others(r)):
                continue
            r.probe_ret = None if L >= Lf - 0.5 else dict(p0=ret["p0"])
            self.fallback(r, 0, "probe return", "back %.0f cm along the strip it just proved" % L)
            return "probe return", None, 0.0, L, BACK_V, tr
        return None

    def felt_mark(self, r):
        """(e10, C2) The ground under a robot's wheels since the last mark is table (it did not hang or fall there)."""
        if self.ws is None or r.mode in ("out", "gone", "start") or getattr(r, "tilted", False):
            return
        p = self.pos(r)
        if p is None:
            return
        last = r.__dict__.get("felt_p")
        r.felt_p = p
        if last is None or math.dist(last, p) < 1.0 or math.dist(last, p) > 15.0:
            return
        if self.ws.proven(*p) and self.ws.proven(*last) and self.ws.state(*p) != 4 and self.ws.state(*last) != 4:
            return
        n = self.ws.felt_strip(last[0], last[1], p[0], p[1], FELT_HALF_W, self.unc(r) * 0.5)
        if n and (r.move or {}).get("kind") == "probe":
            self.ws.probe_cells += n

    def pick(self, r):
        """Menu first; then the fallback ladder. Returns (kind, cell, turn, L, v, traj), None, or (e22, 6) DEFER: the
        tick's planning time ran out part way; the same search resumes next tick where it stopped (steering never waits
        on it). MIRLT_PLAN_BUDGET=every_tick: the whole search in one tick (e21)."""
        g = r.__dict__.get("pick_gen")
        if g is not None and (self.t - r.pick_gen_t > 1.0 or r.mode != "idle"):
            g = None                                   # stale: its robot did something else meanwhile
        if g is None:
            g = r.pick_gen = self._pick_gen(r)
            r.pick_gen_t = self.t
        try:
            next(g)
        except StopIteration as e:
            r.pick_gen = None
            return e.value
        self.counts["picks_deferred"] = self.counts.get("picks_deferred", 0) + 1
        return DEFER

    def plan_over(self):
        """(e22, 6) This tick's planning time is used up (as slow as the Pi with MIRLT_PLAN_SLOWDOWN)."""
        if not PLAN_BUDGET:
            return False
        import time as _tm
        return self.tick_t0 is not None and (self.cpu_clock() - self.tick_t0) * self.plan_slowdown > self.plan_budget_s()

    def _pick_gen(self, r):
        """pick's search, a generator: it yields where the tick's planning time ran out (plan_over)."""
        if False:
            yield
        p, h = self.pos(r), self.heading(r)
        turn_ok = self.can_turn_here(r)
        if self.drill > 0 and turn_ok and self.rng.random() < self.drill:
            for cell in self.menu.order(r.name, free=True):
                turn, L, v = self.menu.draw(cell)
                if self.plan_over():
                    yield
                tr = self.make(r, turn, L, v)
                e = tr.end
                if edge_dist(self.rect, *e) >= EDGE_CC and all(
                        math.dist(e, self.pos(o)) >= PLAN_CC + 5 for o in self.R.values()
                        if o is not r and self.pos(o) is not None):
                    return "drill", cell, turn, L, v, tr
        free = self.rng.random() < FREE_SHARE
        if turn_ok:
            for cell in self.menu.order(r.name, free=free):
                turn, L, v = self.menu.draw(cell)
                if self.plan_over():
                    yield
                tr = self.make(r, turn, L, v)
                if self.feasible(r, tr):
                    return ("free" if free else "menu"), cell, turn, L, v, tr
        why = "no menu move fits" if turn_ok else "too near an edge to turn on the spot"
        # rung 1: off-menu, any heading, the longest that fits (shorter than the menu's least too)
        best = None
        for L in (70, 50, 35, 22, 14, 8, 5):
            hs = list(range(-180, 180, 15)) if turn_ok else [0]
            self.rng.shuffle(hs)
            for d in hs:
                if self.plan_over():
                    yield
                tr = self.make(r, d, L, 7.5)
                if self.feasible(r, tr):
                    best = ("off-menu", None, d, L, 7.5, tr)
                    break
            if best:
                break
        if best:
            self.fallback(r, 1, "off-menu", why)
            return best
        # rung 2: escape to open space (board centre side), the longest feasible length, gap relaxed to the reflex's
        cx, cy = (self.rect[0] + self.rect[2]) / 2, (self.rect[1] + self.rect[3]) / 2
        h_c = math.degrees(math.atan2(cy - p[1], cx - p[0]))
        for dh in (0, 30, -30, 60, -60, 90, -90, 120, -120, 180):
            d = wrap180(h_c + dh - h) if turn_ok else 0.0
            for L in (40, 25, 15, 8, 4):
                if self.plan_over():
                    yield
                tr = self.make(r, d, L, 5.0)
                if self.feasible(r, tr, gap_relax=PLAN_CC - REFLEX_CC, away=True):
                    self.fallback(r, 2, "escape", why + "; off-menu too")
                    return "escape", None, d, L, 5.0, tr
            if not turn_ok:
                break
        # deadlock: holding next to another holding robot -> the lower-priority one yields (others as they stand now)
        if r.hold_n >= 3:
            near = [o for o in self.R.values() if o is not r and o.mode in ("idle", "move") and o.hold_n >= 3 and
                    math.dist(self.pos(o), p) < 45.0]
            if near and all(self.prio(o) < self.prio(r) for o in near):
                ign = tuple(o.name for o in near)
                q = self.pos(near[0])
                h_a = math.degrees(math.atan2(p[1] - q[1], p[0] - q[0]))
                for dh in (0, 35, -35, 70, -70, 110, -110):
                    d = wrap180(h_a + dh - h) if turn_ok else 0.0
                    for L in (30, 18, 10, 5):
                        if self.plan_over():
                            yield
                        tr = self.make(r, d, L, 5.0)
                        if self.feasible(r, tr, gap_relax=PLAN_CC - REFLEX_CC, ignore=ign, away=True):
                            self.fallback(r, 3, "yield", "deadlock with %s: the lower-priority one moves away" %
                                          ", ".join(ign))
                            return "yield", None, d, L, 5.0, tr
        # rung 3: a holding turn on the spot (never leaves its own circle; only with that circle clear of everyone)
        room = all(math.dist(self.pos(o), p) >= HARD_CC + 1.0 + self.margin0(o) for o in self.R.values()
                   if o is not r and self.pos(o) is not None)
        if turn_ok and room:
            r.hold_sign = -r.hold_sign
            d = 40.0 * r.hold_sign
            tr = Traj.move(self.t + 0.2, p, h, d, 0.0, 5.0, m0=self.margin0(r))
            self.fallback(r, 4, "holding turn", why + "; no off-menu or escape move either")
            return "holding", None, d, 0.0, 5.0, tr
        if not turn_ok:
            # (11-05c) the edge trap (5 Nov: Right stood 3 min 7 cm from the edge): reverse away from the edge, else
            # turn to face the board's middle where the corners still clear the edge
            res = self.back_move(r, Ls=CORNER_BACK_CM, inward=True)
            if res is not None:
                self.fallback(r, 5, "reverse", why + ": backs away from the edge")
                return res
            if edge_dist(self.rect, *p) >= EDGE_TURN_MIN + (r.bubble if r.lost else 0.0) and room and \
                    self.keepout_ok(r, Traj.stand(self.t, *p, m=self.margin0(r))):
                d = wrap180(h_c - h)
                tr = Traj.move(self.t + 0.2, p, h, d, 0.0, 5.0, m0=self.margin0(r))
                self.fallback(r, 5, "edge turn", why + ": turns to face the middle (corners stay inside)")
                return "edge turn", None, d, 0.0, 5.0, tr
            res = self.corner_shuffle(r, p, h) if self.shuffle else None
            if res is not None:
                return res
        self.fallback(r, 6, "stand", "nothing fits and no room to turn on the spot: stands (trophy break)")
        return None

    def corner_shuffle(self, r, p, h):
        """(e10, C4) The corner trap's last rung. A robot a few cm from two sides, facing along neither, can find no
        move under the circle rules: a turn on the spot needs its whole half-diagonal circle clear, and every straight
        move loses room on one side (the e09 hung-robot case with the filter in charge stood for minutes in a corner).
        Here the body's FOUR CORNERS are checked exactly (the square, not the circle round it) through a small turn and
        a short slow drive, forward or back, kept SHUFFLE_MARGIN_CM + its uncertainty inside every side; the move must
        gain room (its middle further from the nearest side, or as far and further from the next one). Not when lost."""
        if r.lost is not None or p is None or h is None:
            return None
        m = SHUFFLE_MARGIN_CM + self.unc(r)

        def cmin(x, y, th):
            c, s_ = math.cos(math.radians(th)), math.sin(math.radians(th))
            b = BODY / 2.0
            return min(edge_dist(self.rect, x + c * a - s_ * q, y + s_ * a + c * q)
                       for a, q in ((b, b), (-b, b), (-b, -b), (b, -b)))

        def two(x, y):
            d = sorted((x - self.rect[0], self.rect[2] - x, y - self.rect[1], self.rect[3] - y))
            return d[0], d[1]
        e0, s0 = two(*p)
        # a body already closer than that may only move with every corner never worse than now (0.2 cm noise)
        m = min(m, cmin(p[0], p[1], h) - 0.2)
        best = None
        for dh in (0, 15, -15, 30, -30, 45, -45, 60, -60, 75, -75, 90, -90):
            n = max(1, int(abs(dh) / 3))
            if any(cmin(p[0], p[1], h + dh * k / n) < m for k in range(n + 1)):
                continue
            h1 = wrap180(h + dh)
            for sg in (1.0, -1.0):
                for L in (8.0, 6.0, 4.0, 3.0, 2.0):
                    ux, uy = sg * math.cos(math.radians(h1)), sg * math.sin(math.radians(h1))
                    k_ = int(L / 0.5)
                    if any(cmin(p[0] + ux * L * i / k_, p[1] + uy * L * i / k_, h1) < m for i in range(1, k_ + 1)):
                        continue
                    e1, s1 = two(p[0] + ux * L, p[1] + uy * L)
                    if not (e1 >= e0 + 0.3 or (e1 >= e0 - 0.05 and s1 >= s0 + 1.0)):
                        continue
                    score = 10.0 * (e1 - e0) + (s1 - s0) - 0.02 * abs(dh)
                    if best is None or score > best[0]:
                        best = (score, dh, sg, L)
        if best is None:
            return None
        _, dh, sg, L = best
        h1 = wrap180(h + dh)
        tr = Traj.move(self.t + 0.2, p, h1 if sg > 0 else wrap180(h1 + 180.0), 0.0, L, BACK_V, m0=self.margin0(r))
        if not self.keepout_ok(r, tr) or any(clearance_profile(tr, o.traj, now=self.t)[-1] < REFLEX_CC
                                             for o in self.others(r)):
            return None
        kind = "shuffle" if sg > 0 else "shuffle back"
        self.fallback(r, 5, kind, "corner trap: a %+.0f deg turn and %.0f cm %s, its corners kept %.1f cm inside" % (
            dh, L, "forward" if sg > 0 else "back", m))
        return kind, None, dh, L, BACK_V, tr

    def fallback(self, r, level, kind, why):
        self.counts["fallback"][kind] = self.counts["fallback"].get(kind, 0) + 1
        self.log("fallbacks", dict(t=round(self.t, 2), robot=r.name, level=level, kind=kind, why=why))

    def pose_agree(self, r, own, cam, th):
        """(11-05h, protection 1; the 4 h home run: Center's own pose 17 cm off the camera's, the plan from the camera,
        the drive from its own pose: into the x = 0 edge) Own pose vs camera (at the picture's time) over
        observe.POSE_AGREE_CM for POSE_AGREE_S: the robot is stopped and its pose re-seeded from the camera (fpose)
        before any further move."""
        import observe as OB
        w = r.__dict__.setdefault("pagree", OB.PoseAgree())
        ev = w.feed(self.t, own, cam, 0.0)
        if not ev:
            return
        self.counts["reseeds"] = self.counts.get("reseeds", 0) + 1
        h = th if th is not None else self.heading(r)
        self.event(r, "pose re-seeded", "its own pose was %.1f cm from the camera's for %.0f s: stopped, pose set from "
                   "the camera before any further move (observed)" % (ev["d_cm"], ev["for_s"]))
        if r.move is not None:
            self.halt(r, "own pose off the camera's")
            self.end_move(r)
        self.out(r, "fpose %.2f %.2f %.2f %.2f %.2f" % (cam[0], cam[1], h, 1.0, 3.0))
        r.cam_off = (0.0, 0.0)
        r.busy_until = max(r.busy_until, self.t + 1.0)

    def pose_fuse(self, r, own, cam, th, t_pic=None, src_=None):
        """(e08, A1; 6 Nov run 1: Center's move 46 was planned 1.9 s after its own pose and the camera disagreed by 4.6
        cm, under the 2 s rule, and swung its front over the edge) Own pose vs camera, both at the picture's time: the
        disagreement widens its position uncertainty AT ONCE (unc(), so every plan and the edge rule see it), the next
        piece is planned from the fused position (plan_next), and when two fixes in a row agree with each other over
        POSE_AGREE_CM the robot's pose is re-seeded from the camera without stopping it. Logged (pose.csv)."""
        pf = r.__dict__.setdefault("pfuse", SR.PoseFuse(self.pose_rule))
        before = pf.disagree_cm
        if NOISE_GATES and own is not None and cam is not None and r.mode == "move" and r.lost is None:
            self.gap_rec.append(math.hypot(own[0] - cam[0], own[1] - cam[1]))     # (e31) the noise the gates sit above
            if len(self.gap_rec) > NOISE_N:
                del self.gap_rec[:NOISE_N // 4]
            if OFFPLAN_SCATTER:
                # (e33) this robot's own gaps with its speed (the off-plan line by speed band: offplan_gate)
                mv_ = r.move
                v_ = float(mv_.get("v", 0.0)) * (r.scale if r.scale > 0 else 1.0) if mv_ is not None else 0.0
                gv = r.__dict__.setdefault("gap_v", [])
                gv.append((v_, math.hypot(own[0] - cam[0], own[1] - cam[1])))
                if len(gv) > OFFPLAN_N + 200:
                    del gv[:200]
        ev = pf.feed(self.t, own, cam, 0.0)
        d = pf.disagree_cm
        if d > SR.SURE_TOL_CM and before <= SR.SURE_TOL_CM:
            self.counts["pose_doubts"] = self.counts.get("pose_doubts", 0) + 1
            self.log("pose", dict(t=round(self.t, 2), robot=r.name, cam=self.cam_name(r), what="doubt", d_cm=round(d, 2),
                                  unc_cm=round(self.unc(r), 2)))
        if not ev:
            return
        if not self.camera_proven:
            self.counts["reseeds_waiting"] = self.counts.get("reseeds_waiting", 0) + 1
            return                  # (e09) not before the camera is proven (a wrong camera name would pull every pose)
        if ID_GUARD and t_pic is not None:
            ok_, w_ = self.id_check(r, t_pic, cam[0], cam[1], None, "re-seed")   # (e22, 2) is it r's sighting?
            if not ok_:
                self.id_refused(r, "a re-seed %.1f cm" % ev["d_cm"], w_)
                return
        self.counts["reseeds"] = self.counts.get("reseeds", 0) + 1
        h = th if th is not None else self.heading(r)
        q = self.projected(r, self.t, cam[0], cam[1], h) or (cam[0], cam[1], h)
        if t_pic is not None:       # (e17, 6) a measured drift: ev d_cm after its own driving since they last agreed
            self.drift_add(r, ev["d_cm"], self.own_path(r, r.__dict__.get("agree_t", t_pic - 10.0), t_pic), "re-seed")
        self.event(r, "pose re-seeded", "its own pose was %.1f cm from the camera's: uncertainty "
                   "widened at once; still off after %.0f s: pose set from the camera without stopping (observed)" % (
                       ev["d_cm"], ev["for_s"]))
        if MOTION_PROOF and ev["d_cm"] > self.proof_limit(r):
            r.corr_unconf = dict(t=self.t, how="re-seed", d=ev["d_cm"], drift=None)   # (e19, H4) until its move confirms
        self.log("pose", dict(t=round(self.t, 2), robot=r.name, cam=self.cam_name(r), what="reseed", d_cm=ev["d_cm"],
                              unc_cm=round(self.unc(r), 2)))
        if RESEED_HEADING_KEEP and th is not None and self.standing_own(r) and \
                CAM_HEAD_SD.get(str(src_ or "").split(":")[-1], 90.0) >= self.head_sd(r):
            # (e18, the replay: re-seeds to standing robots jumped the heading 16-64 deg, worse in 4 of 6 checked) its own
            # heading is better evidence than the camera's here: the re-seed sets its position only
            th = None
            self.counts["reseed_heading_kept"] = self.counts.get("reseed_heading_kept", 0) + 1
        elif th is not None:
            r.turn_since_head = 0.0
        if RESEED_TURN and t_pic is not None:
            # (e17, 1e) from the picture's time, projected to now, never landing mid-turn (send_fpose)
            self.send_fpose(r, t_pic, cam[0], cam[1], th, 1.0, 3.0, "re-seed")
        else:
            self.out(r, "fpose %.2f %.2f %.2f %.2f %.2f" % (q[0], q[1], self.heading(r) if th is None else
                                                           (q[2] if q[2] is not None else h), 1.0, 3.0))
        r.cam_off = (0.0, 0.0)

    def on_raw_evidence(self, name, t, ax, front_cm, line_c):
        """(11-05h, 3') The robot's own sensors during a move, for the move's outcome: the accelerometer's jolts and
        vibration (ax), the front range (dC_cm), the middle line sensor."""
        r = self.R.get(name)
        if r is None or r.move is None:
            return
        ev = r.move.setdefault("ev", dict(ax=[], front=[], line=[]))
        ev["ax"].append(ax)
        ev["front"].append(front_cm)
        ev["line"].append(line_c)
        for k in ("ax", "front", "line"):
            del ev[k][:-400]

    def on_raw(self, name, t, roll, pitch, v_cms):
        """(11-05h, protection 2) The robot's own roll / pitch (RAW rows): a STANDING tilt over observe.STAND_TILT_DEG
        for STAND_TILT_S (Center sat at 3.4 deg, under the 5 deg tilt stop, for 64 min) is a hazard: a keep-out where
        it is, its move ended, and it may only back away when the camera shows room behind (else it stands, said)."""
        r = self.R.get(name)
        if r is None:
            return
        import observe as OB
        w = r.__dict__.setdefault("twatch", OB.TiltWatch())
        ev = w.feed(t, roll, pitch, v_cms)
        if w.level is not None and SLIP_TILT == "own":
            # (e33) its own driving tilt noise, and its speed now (the slip's tilt sign reads both)
            r.v_raw = (t, abs(float(v_cms or 0.0)))
            if abs(float(v_cms or 0.0)) >= SLIP_SLOW_MMS:
                dq = r.__dict__.setdefault("drive_tilt", [])
                dq.append(max(abs(roll - w.level[0]), abs(pitch - w.level[1])))     # as TiltWatch.last reads it
                if len(dq) > SLIP_TILT_N + 500:
                    del dq[:500]
                r.fast_t = t                         # (e33) its last row at speed
        if w.level is not None:
            # (e25) its signed roll and pitch from its level, the last half second: which END is low (low_end)
            q = r.__dict__.setdefault("tilt_rp", [])
            q.append((t, roll - w.level[0], pitch - w.level[1]))
            del q[:-5]
        if getattr(r, "tilted", False) and w.level is not None and w.last <= w.lim and r.move is None and \
                r.__dict__.get("recover") is not None and r.recover.get("i", 0) > 0:
            self.recovered(r, "its tilt back to %.1f deg" % w.last)        # (e08, A3)
        if not ev:
            return
        self.counts["tilt_hazards"] = self.counts.get("tilt_hazards", 0) + 1
        if r.move is not None:
            self.halt(r, "standing tilt")
            self.end_move(r)
        self.tilt_trip(r, "standing tilt %.1f deg for %.1f s (a wheel over an edge?)" % (ev["dev_deg"], ev["for_s"]))

    # -- (e09, Phase B) the filter, the tracking layer's evidence, pictures --------------------------------------------
    GAP_FWD_S = 1.0          # CHOSEN: in a camera gap the filter's position goes to the robot this often (as a fix)
    GAP_FWD_MAX_CM = 8.0     # CHOSEN: ... only while the filter's uncertainty is under this (its dead reckoning beat
                             # the robot's own: 1.5 against 2.3 cm after 10 s on the 5 Nov logs)
    GYRO_FIX_S = 5.0         # CHOSEN: B3: the gyro heading goes to a standing robot at most this often ...
    GYRO_FIX_DEG = 1.0       # ... when its own heading is this far off it

    def ekf_live(self, r):
        """The filter is in charge of r's pose: pose_source "ekf", started, and its RAW rows flowing (a robot whose RAW
        stopped falls back to the one-step blend until they come again)."""
        fp = r.fp
        return self.pose_source == "ekf" and fp is not None and fp.started and fp.last_raw_t is not None and \
            self.t - fp.last_raw_t < 1.0

    def fp_fix(self, r, t, x, y, th, sigma=None, src=None):
        if r.fp is None:
            return                  # (the filter is made by the robot's first RAW row: no RAW, no filter)
        res = r.fp.fix(t, x, y, th, sigma, src or "camera", now=self.t, hold_disagree=not self.camera_proven)
        # (e09) a fix the filter held back (a disagreement while the camera is not proven) is not sent to the robot
        r.fix_used = bool(res is None or res.get("used", True)) or self.pose_source != "ekf"
        if res and res.get("disagree_cm", 0.0) > 0 and res.get("d2", 0.0) > FP.GATE_D2:
            self.counts["ekf_disagree"] = self.counts.get("ekf_disagree", 0) + 1
        r.pc = None

    def on_raw_full(self, name, t, v_cms, w_dps, gz_dps=None, still=None, ax=None, front_cm=None, line=None):
        """(e09, B2) One RAW row in true units (raw_units): the robot's wheels, raw gyro rate, accelerometer, front and
        line sensors, for its filter."""
        r = self.R.get(name)
        if r is None:
            return                  # (the filter runs in both pose sources: in "blend" beside it, logged only)
        if r.fp is None:
            r.fp = FP.FusedPose(r.name, gyro_heading=self.gyro_heading)
            if r.cam is not None:
                r.fp.start(r.cam[0], r.cam[1], r.cam[2], r.cam[3] if r.cam[3] is not None else self.heading(r),
                           1.0, 10.0 if r.cam[3] is not None else 30.0)
        r.fp.raw(t, v_cms, w_dps, gz_dps, still, ax, front_cm, line)
        if STEADY_LEARN:
            self.steady_raw(r, t, v_cms, w_dps, gz_dps)
        try:
            lv = [float(v) for v in (line or ()) if v is not None]
        except (TypeError, ValueError):
            lv = []
        if len(lv) == 3:
            r.line_now = (t, lv)                     # (e25b, N4) what its line sensors read now
            self.lift_watch(r, t, lv, still)
        pt_ = r.__dict__.get("wheel_prev_t")
        if v_cms is not None and pt_ is not None and 0.0 < t - pt_ < 0.5:
            # (e25b, N3) its raw wheel travel (cm), whatever its pose says: "its wheels did not move" is checked on it
            w_ = r.__dict__.setdefault("wheel_log", [])
            cum = (w_[-1][1] if w_ else 0.0) + abs(float(v_cms)) * (t - pt_)
            w_.append((self.t, cum))
            del w_[:-600]
        r.wheel_prev_t = t
        if front_cm is not None:
            try:
                r.front_now = float(front_cm)       # (e25, D2) what its front sensor reads now (pair_part)
            except (TypeError, ValueError):
                pass
            else:
                if FRONT_FLOOR and r.mode == "move" and 0.0 < r.front_now < FLOOR_MAX_CM:
                    self.floor_learn(r, r.front_now)
        if r.fp.started and r.fp.gh.th is None and r.own is not None:
            r.fp.gh.set(r.own[3])
        r.pc = None
        if self.blind_allow:
            # (e18, 5) its own wheels and yaw rate drive its trust record's shadows (pure odometry, no fix fused in)
            pt = r.__dict__.get("raw_prev_t")
            if pt is not None and 0.0 < t - pt < 0.5 and v_cms is not None and w_dps is not None:
                self.trust[name].motion(t, float(v_cms) * (t - pt), float(w_dps) * (t - pt))
            r.raw_prev_t = t

    def lift_watch(self, r, t, lv, still):
        """(e25b, N2; 4 Dec 21:36: Right lifted, its line sensors 650 / 654 / 605 against a floor of 48-57, its own
        "lifted" flag never fired on firmware 2026-11-05d, and it stayed unfound for 593 s in plain view) All three line
        sensors off the floor while its wheels stand, then all three on the floor again within LIFT_MAX_S: a person
        lifted it and put it down. It is a lift (lifted_t, as the robot's own flag), and with MIRLT_LIFT_SEARCH its
        pose is not believed: it is lost, its heading unknown, and searched for over the whole board until found."""
        import fused_pose as FPm
        off = all(v > FPm.LINE_DROP for v in lv)
        on = all(v <= FPm.LINE_DROP for v in lv)
        lw = r.__dict__.get("lift_w")
        if off and still and lw is None:
            r.lift_w = t
        elif lw is not None and (not still and not off):
            r.lift_w = None                          # it drove off the floor: an edge or a hang, not a hand
        elif lw is not None and on:
            r.lift_w = None
            if t - lw <= LIFT_MAX_S and not getattr(r, "tilted", False):
                r.lifted_t = self.t
                self.counts["lifts_seen"] = self.counts.get("lifts_seen", 0) + 1
                if ID_AUTHORITY:
                    self.idauth.reset(r.name, self.t, "lifted (its line sensors)")     # (e26)
                self.event(r, "lifted", "its line sensors left the floor for %.1f s while its wheels stood: a person "
                           "lifted it and put it down" % (t - lw))
                if LIFT_SEARCH:
                    self.lift_search(r)
        elif lw is not None and t - lw > LIFT_MAX_S:
            r.lift_w = None

    def lift_search(self, r):
        """(e25b, N2) A lifted robot may be anywhere on the board: it is lost, and the cameras look at the whole board
        for it (search_focus) until it is found."""
        self.counts["lift_searches"] = self.counts.get("lift_searches", 0) + 1
        x0, y0, x1, y1 = self.rect[:4]
        self.search_focus[r.name] = ((x0 + x1) / 2.0, (y0 + y1) / 2.0, math.hypot(x1 - x0, y1 - y0) / 2.0)
        if r.move is not None:
            self.halt(r, "lifted")
            self.end_move(r)
        r.lifted_search = True
        r.head_unknown = self.t                        # a hand turns what it carries: its heading is not known either
        if r.lost is None:
            # lost, not "to be proven": a steady sighting nobody else can claim still names it (on firmware 2026-11-05d
            # a proof first left the carry_edge robot unnamed: 2 of 4 seeds)
            self.start_lost(r, "lifted by a person (its own line sensors): searched for over the whole board")

    def wheels_since(self, r, t0):
        """(e25b, N3) How far its wheels turned (raw RAW rows, cm) since t0; None when no RAW rows."""
        w_ = r.__dict__.get("wheel_log") or []
        if not w_:
            return None
        before = [q for q in w_ if q[0] <= t0]
        base = before[-1][1] if before else w_[0][1]
        return w_[-1][1] - base

    def gap_forward(self, r):
        """(e09, B2) In a camera gap the robot's own pose drifts by its wheels and library yaw; the filter's (wheels, raw
        gyro, learned wheel scale) drifts less: sent to the robot as a fix every GAP_FWD_S while it is sure enough."""
        if self.fix_fn is None or not self.ekf_live(r) or r.lost is None or self.t - r.gap_fwd_t < self.GAP_FWD_S or \
                not self.camera_proven:
            return                  # (not while the camera is not proven: the filter may have taken its picture)
        u = r.fp.unc_cm(self.t)
        if u is None or u > self.GAP_FWD_MAX_CM:
            return
        q = r.fp.pose(self.t)
        r.gap_fwd_t = self.t
        self.counts["gap_forwards"] = self.counts.get("gap_forwards", 0) + 1
        self.fix_fn(r.name, self.t, q[0], q[1])

    def gyro_watch(self, r):
        """(e09, B3, switch gyro_heading, OFF by default) A standing robot whose own heading (library yaw x gyro_scale)
        is off the raw gyro's heading is told the gyro's (fpose: its own position kept)."""
        if not self.gyro_heading or not self.ekf_live(r) or r.own is None or r.mode != "idle":
            return
        h = r.fp.gh.heading_deg()
        if h is None or self.t - r.gyro_fix_t < self.GYRO_FIX_S or abs(wrap180(h - r.own[3])) < self.GYRO_FIX_DEG:
            return
        r.gyro_fix_t = self.t
        self.counts["gyro_heading_fixes"] = self.counts.get("gyro_heading_fixes", 0) + 1
        self.out(r, "fpose %.2f %.2f %.2f %.2f %.2f" % (r.own[1], r.own[2], h, 1.0, 1.0))

    def identity_wiggle(self, r, why="identity", spots=None, req=None):
        """(e09, B1 wiggle first) The tracking layer cannot tell r from a robot it passed closely: r wiggles on its spot
        (the find-me wiggle) so the camera's turning outline names it. (e17, 1b) spots: the camera's candidate spots
        when r is unaccounted for (its own pose may be far off): it wiggles, held or not, only where a turn on the spot
        is safe at EVERY candidate (each spot TURN_EDGE_CC in from the edges, no other robot within PLAN_CC)."""
        if r.mode in ("out", "gone", "start"):
            return False
        if req is not None and req.get("kind") == "outback":
            return self.outback(r, why, req)           # (e18, 1) the layer's out-and-back
        if spots:
            # a turn on the spot sweeps only its own circle (HALF): safe where every candidate spot is TURN_EDGE_CC in
            # from the edges and no robot the camera has now (fresh) is within two circles and the reflex gap
            seen = [(o.cam[1], o.cam[2]) for o in self.R.values() if o is not r and o.cam is not None and
                    o.mode != "gone" and self.fresh(o)]
            for sx, sy in spots:
                if edge_dist(self.rect, sx, sy) < TURN_EDGE_CC or any(
                        0.5 < math.dist(q, (sx, sy)) < 2 * HALF + REFLEX_GAP for q in seen + [
                            s_ for s_ in spots if s_ != (sx, sy)]):
                    self.counts["identity_wiggle_unsafe"] = self.counts.get("identity_wiggle_unsafe", 0) + 1
                    self.event(r, "identity wiggle", "%s: not safe at every place the camera might have it: it stands"
                               % why)
                    return False
            if r.move is not None:
                self.halt(r, "identity wiggle")
                self.end_move(r)
            self.counts["identity_wiggles"] = self.counts.get("identity_wiggles", 0) + 1
            self.event(r, "identity wiggle", why)
            r.wiggle_due = 0.0
            self.find_me(r, safe_checked=True)
            # (e18, found by its simulator case) it stands while the layer watches (a lost robot that roamed on after its
            # wiggle was named from where it HAD wiggled, the correction revoked, and later a wrong elimination)
            r.id_hold_until = self.t + 1.6 * 2.5 + self.fix_delay(r) + 0.5
            self.id_watch_until = max(self.__dict__.get("id_watch_until", -1e9), r.id_hold_until)
            return True
        if getattr(r, "held", None):
            return
        if r.move is not None and r.move.get("kind") == "wiggle":
            return
        self.counts["identity_wiggles"] = self.counts.get("identity_wiggles", 0) + 1
        self.event(r, "identity wiggle", why)
        if r.move is not None:
            self.halt(r, "identity wiggle")
            self.end_move(r)
        r.wiggle_due = 0.0
        r.busy_until = self.t
        if r.mode == "idle" and self.pos(r) is not None:
            self.find_me(r)
        else:
            r.want_wiggle = self.t

    def phantom_checker(self):
        """(coord, MIRLT_PHANTOM_CHECK) The run's phantom-object checker (phantom.Checker), made on first use."""
        pc = self.__dict__.get("phantom")
        if pc is None:
            import phantom as PH
            pc = self.phantom = PH.Checker()
        return pc

    def phantom_watch(self, r):
        """(coord, MIRLT_PHANTOM_CHECK) Every tick, for a robot the camera has: its front reading against the suspects
        in front of it (LOOK), and its wheels against the camera beside a suspect (TOUCH). A confirmed suspect becomes a
        keep-out for everyone (as a camera object was before); a phantom is deleted."""
        pc = self.__dict__.get("phantom")
        if pc is None or not pc.sus or r.lost is not None or r.mode in ("out", "gone", "start") or r.silent:
            return
        p = self.pos(r)
        if p is None:
            return
        res = []
        oth = [q for q in (self.pos(o) for o in self.R.values() if o is not r and o.mode != "gone") if q is not None]
        if r.__dict__.get("front_now") is not None and r.mode == "move":
            res += pc.look(self.t, p[0], p[1], self.heading(r), r.front_now, unc=min(3.0, self.unc(r)), others=oth)
        if int(self.t * 4) != int((self.t - 0.05) * 4):
            import phantom as PH
            # the wheels and the camera over the SAME moments (the pictures' own times: a fix is ~0.5-1 s old), as
            # displacements (a curve's chord for both)
            h_ = [q for q in r.cam_hist if q[0] >= self.t - PH.TOUCH_S - self.fix_delay(r)]
            wh = cam = 0.0
            if len(h_) >= 2 and h_[-1][0] - h_[0][0] >= 0.8 * PH.TOUCH_S:
                oa, ob = self.own_at(r, h_[0][0]), self.own_at(r, h_[-1][0])
                if oa is not None and ob is not None:
                    wh, cam = math.dist(oa[:2], ob[:2]), math.dist(h_[0][1:], h_[-1][1:])
                    if wh > 1.2 * V_MAX * (h_[-1][0] - h_[0][0]):
                        wh = cam = 0.0          # faster than its wheels can go: a pose set, not driving
            mv_ = r.move
            back = bool(mv_ and (mv_.get("rev") or str(mv_.get("kind", "")).startswith(("back", "reverse", "creep back"))))
            res += pc.touch(self.t, p[0], p[1], wh, cam, slipping=self.slipping(r),
                            h=wrap180(self.heading(r) + (180.0 if back else 0.0)), others=oth)
        for sp, st in res:
            self.counts["phantom_" + st] = self.counts.get("phantom_" + st, 0) + 1
            self.log("keepouts", dict(x=round(sp.x, 1), y=round(sp.y, 1), r=sp.r, t=round(self.t, 2), robot=r.name,
                                      src=sp.src, what="suspect %d %s (%s)" % (sp.id, st, sp.how)))
            if st == "confirmed":
                q = dict(x=sp.x, y=sp.y, r=sp.r, t=round(self.t, 2), robot=r.name, src="camera object confirmed by "
                         + r.name, edge_cm=round(edge_dist(self.rect, sp.x, sp.y), 1), d_cm=0.0, owner=None,
                         confirmed=True)
                self.keepouts.append(q)
                self.event(r, "camera object", "suspect %d at %.0f, %.0f confirmed (%s): kept out" % (
                    sp.id, sp.x, sp.y, sp.how))

    def on_obstacle(self, ob):
        """(e09, B1 brick watch) Something new stands on the table (the camera's "what changed" watch): a confirmed
        keep-out for every robot (the camera saw it: safety_rules.keepout_confirmed)."""
        if CLEARANCE == "wide" and hasattr(self, "out_moved_to"):
            self.out_moved_to(ob)                       # (e32) maybe a parked robot a hand has moved
        if PHANTOM_CHECK:
            # (coord, MIRLT_PHANTOM_CHECK; Nick 10 Dec 14:22) a suspect the robots check (phantom.py), not a keep-out
            sp = self.phantom_checker().add(float(ob["x"]), float(ob["y"]), float(ob.get("r", 6.0)), self.t,
                                            str(ob.get("src", "camera: new object")))
            self.counts["camera_objects"] = self.counts.get("camera_objects", 0) + 1
            self.log("keepouts", dict(x=round(sp.x, 1), y=round(sp.y, 1), r=sp.r, t=round(self.t, 2), robot="-",
                                      src=sp.src, what="suspect %d: the robots check it (MIRLT_PHANTOM_CHECK)" % sp.id))
            return
        q = dict(x=float(ob["x"]), y=float(ob["y"]), r=float(ob.get("r", 6.0)), t=round(self.t, 2), robot="-",
                 src=str(ob.get("src", "camera: new object")), edge_cm=round(edge_dist(self.rect, ob["x"], ob["y"]), 1),
                 d_cm=0.0, owner=None, confirmed=True)
        self.counts["camera_objects"] = self.counts.get("camera_objects", 0) + 1
        if SG.value("MIRLT_CAMERA_OBJECTS") == "log":
            # (e29c, home 10 Dec: 46 "new objects" in 5 min on a bare board (wood grain), 83 % of the failed curve
            # searches; Nick 10 Dec: the home board has nothing on it) logged, never kept out
            self.log("keepouts", dict(q, what="new object seen by the camera: logged, not kept out (MIRLT_CAMERA_OBJECTS=log)"))
            self.event(None, "camera object", "something new at %.0f, %.0f: logged, not kept out" % (q["x"], q["y"]))
            return
        self.keepouts.append(q)
        self.log("keepouts", dict(q, what="new object seen by the camera"))
        self.event(None, "camera object", "something new at %.0f, %.0f: kept out" % (q["x"], q["y"]))

    @staticmethod
    def obstacle_from_points(points, grow=0.0):
        """(e26d) The camera bridge's polygon obstacle (brickwatch.py: points [[x, y], ...], no centre) as one keep-out
        circle: (x, y, r) with the centre the corners' mean and r out to the furthest corner (+ grow), or None."""
        try:
            pts = [(float(p[0]), float(p[1])) for p in points]
        except (TypeError, ValueError, IndexError):
            return None
        pts = [p for p in pts if math.isfinite(p[0]) and math.isfinite(p[1])]
        if not pts:
            return None
        cx, cy = sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts)
        return cx, cy, max(math.hypot(p[0] - cx, p[1] - cy) for p in pts) + grow

    def parked_r(self, sd_cm=None):
        """(e26d) A parked robot's keep-out radius: its body's half diagonal (however it is turned) plus 2.45 x the
        camera's doubt on its spot (the 95 % circle of a 2-D normal; the default doubt is the camera's own trust
        record's) plus the reach of a roaming robot's front stop past its own circle (PARKED_FRONT_REACH)."""
        sd = sd_cm
        if sd is None:
            try:
                sd = float(next(iter(self.trust.values())).cam_sd or 1.0)
            except Exception:   # noqa: BLE001
                sd = 1.0
        return HALF + 2.45 * max(0.3, float(sd)) + PARKED_FRONT_REACH

    def on_parked(self, name, x, y, why, sd_cm=None):
        """(e26d, MIRLT_PARKED_KEEPOUT; home 5 Dec: Center kept out at calibration, parked at (89, 40), nothing planned
        round it, Right stuck nose to it for 464 s) A robot the start kept out stands on the board: a confirmed
        keep-out for every robot at its camera spot (its body plus its doubt) for the whole run. Returns the keep-out."""
        if not PARKED_KEEPOUT or name in self.R:
            return None
        self.keepouts[:] = [q for q in self.keepouts if q.get("parked") != name]
        q = dict(x=round(float(x), 1), y=round(float(y), 1), r=round(self.parked_r(sd_cm), 2), t=round(self.t, 2),
                 robot=name, src="parked robot (kept out at the start: %s)" % why,
                 edge_cm=round(edge_dist(self.rect, x, y), 1), d_cm=0.0, owner=None, confirmed=True, parked=name)
        self.keepouts.append(q)
        self.__dict__.setdefault("parked_start", {})[name] = dict(why=why, pend=None, moves=0)
        self.counts["parked_keepouts"] = self.counts.get("parked_keepouts", 0) + 1
        self.log("keepouts", dict(q, what="parked robot: kept out by everyone"))
        self.event(None, "parked robot", "%s stands parked at %.1f, %.1f (%s): kept out by every robot (%.1f cm round "
                   "it) for the run; it moves when the camera sees it move" % (name, q["x"], q["y"], why, q["r"]))
        return q

    def on_parked_seen(self, name, x, y, sd_cm=None):
        """(e26d) A camera sighting named for a parked robot. Its keep-out moves when two sightings in a row
        (PARKED_SAME_CM apart at most) put it further from its keep-out's centre than the camera's doubt. A sighting on
        a roaming robot's body is that robot's, not the parked one's: ignored. Returns "moved", "same", "pending" or
        why it was ignored."""
        q = next((k for k in self.keepouts if k.get("parked") == name), None)
        if q is None:
            return "no keep-out"
        x, y = float(x), float(y)
        for o in self.R.values():
            p = self.pos(o)
            if o.mode not in ("out", "gone") and p is not None and math.hypot(x - p[0], y - p[1]) < BODY:
                return "on %s's body" % o.name
        noise = 2.45 * max(0.3, float(sd_cm) if sd_cm is not None else 1.0)
        st = self.__dict__.setdefault("parked_start", {}).setdefault(name, dict(why="", pend=None, moves=0))
        if math.hypot(x - q["x"], y - q["y"]) <= noise:
            st["pend"] = None
            return "same"
        pend = st.get("pend")
        if pend is None or math.hypot(x - pend[0], y - pend[1]) > PARKED_SAME_CM:
            st["pend"] = (x, y)
            return "pending"
        nx, ny = (x + pend[0]) / 2.0, (y + pend[1]) / 2.0
        old = (q["x"], q["y"])
        q.update(x=round(nx, 1), y=round(ny, 1), t=round(self.t, 2), edge_cm=round(edge_dist(self.rect, nx, ny), 1),
                 r=round(self.parked_r(sd_cm), 2))
        st["pend"] = None
        st["moves"] += 1
        self.log("keepouts", dict(q, what="parked robot moved (camera) from %.1f, %.1f" % old))
        self.event(None, "parked robot", "%s moved: the camera has it at %.1f, %.1f (it was at %.1f, %.1f): its keep-out "
                   "moved with it" % (name, nx, ny, old[0], old[1]))
        return "moved"

    def end_zeros(self, why=""):
        """(e26d, MIRLT_ZEROS_END; 5 Dec: Right's last 467 s were never written) Every speed-zero stretch still open
        at the run's end is closed and written into zeros.csv. Returns how many."""
        if not ZEROS_END:
            return 0
        n = 0
        for r in self.R.values():
            if getattr(r, "zero", None) is not None:
                r.zero["why"] = "%s (still open at the run's end%s)" % (r.zero["why"], ": " + why if why else "")
                self.close_zero(r)
                n += 1
        return n

    def on_parked_moved(self, ev):
        """(e09, B1 parked watch) A robot whose wheels stood still was moved (pushed, picked up and put down): its pose
        is taken from the camera (the evidence wins), its filter re-seeded, the moment logged and a picture asked."""
        r = self.R.get(ev.get("robot"))
        if r is None:
            return
        self.counts["parked_moved"] = self.counts.get("parked_moved", 0) + 1
        if POSE_SET_GUARD:
            # (e25, fix 1; 06:45:23: this rule put Left on Right's body one second after the guard had refused that very
            # sighting) the same proof as any sighting: a move no larger than another robot's bump moves one (PUSH_MAX_CM,
            # measured) to a spot on nobody else's body, shape or track is taken; anything else was a hand (or another
            # robot's sighting): not believed until the robot has proven who it is (its light, else a check drive)
            d_ = float(ev.get("d_cm", 0.0))
            x_, y_ = float(ev["x"]), float(ev["y"])
            why_ = None
            noise = 2.45 * max(0.3, self.trust[r.name].cam_sd or 1.0)
            for o in self.R.values():
                if o is r or o.mode == "gone" or o.own is None:
                    continue
                dd = math.hypot(x_ - o.own[1], y_ - o.own[2])
                reach = (o.shape.support((x_ - o.own[1]) / dd, (y_ - o.own[2]) / dd) if dd > 1e-6 else
                         o.shape.extent()) if SHAPE else self.unc(o)
                q = self.pos(o)
                if dd <= reach + noise or (q is not None and math.hypot(x_ - q[0], y_ - q[1]) < BODY):
                    why_ = "the spot is inside %s's error shape too" % o.name
                    break
            if why_ is None and d_ > PUSH_MAX_CM + noise:
                why_ = "%.1f cm is further than a robot's bump moves one (%.1f cm): a hand moved it, or it is another " \
                    "robot's sighting" % (d_, PUSH_MAX_CM)
            if why_ is not None:
                self.counts["parked_moved_unproven"] = self.counts.get("parked_moved_unproven", 0) + 1
                self.log("identity", dict(t=round(self.t, 2), robot=r.name, what="moved while parked %.1f cm" % d_,
                                          why="not believed yet: %s" % why_))
                self.event(r, "moved while parked", "the camera saw a sighting named %s move %.1f cm while its wheels "
                           "stood: %s. Its pose is NOT set; it proves who it is first" % (r.name, d_, why_))
                self.id_prove(r, "moved while parked %.1f cm" % d_, (x_, y_))
                self.want_picture(r, "moved while parked")
                return
            r.id_proof = (self.t, x_, y_, "a bump's distance, on nobody else's spot")
        self.event(r, "moved while parked", "the camera saw it move %.1f cm while its wheels stood: its pose is set "
                   "from the camera" % ev.get("d_cm", 0.0))
        h = self.heading(r)
        self.out(r, "fpose %.2f %.2f %.2f %.2f %.2f" % (ev["x"], ev["y"], h, 1.0, 5.0))
        if self.refused_now(r):
            return                              # (e25b, F3) refused onto another body: its filter is not reset there
        r.fpose_t = self.t
        if r.fp is not None and r.fp.started:
            r.fp.reset(self.t, ev["x"], ev["y"], None, 1.0)
        r.cam_off = (0.0, 0.0)
        r.pc = None
        self.want_picture(r, "moved while parked")

    def lost_frame(self, r, what, p, L):
        """(e31b, MIRLT_LOST_FRAMES; Nick 10 Dec 21:53: "save frames when cameras can't find [robots]") Both cameras'
        newest pictures (the host's frame saver) and a row in lost_frames.csv with the label for the detector: "lost":
        its own position, good to LABEL_BASE_CM + LABEL_PER_CM per cm driven since its last fix; "seen again": the
        camera's position (and how far its own was off). At most one a robot every LOST_FRAME_EVERY_S."""
        last = self.__dict__.setdefault("lost_frame_t", {})
        if self.t - last.get(r.name, -1e9) < LOST_FRAME_EVERY_S:
            self.counts["lost_frames_skipped"] = self.counts.get("lost_frames_skipped", 0) + 1
            return
        last[r.name] = self.t
        drv = float((L or r.lost or {}).get("drive", 0.0) or 0.0)
        h = self.heading(r)
        own = (r.own[1], r.own[2]) if r.own is not None else p
        self.log("lost_frames", dict(t=round(self.t, 2), robot=r.name, what=what,
                                     x=round(p[0], 1) if p else "", y=round(p[1], 1) if p else "",
                                     heading=round(h, 1) if h is not None else "",
                                     label=("camera" if what == "seen again" else "odometry"),
                                     label_sd_cm=round(1.0 if what == "seen again" else LABEL_BASE_CM + LABEL_PER_CM * drv,
                                                       2),
                                     own_x=round(own[0], 1) if own else "", own_y=round(own[1], 1) if own else "",
                                     driven_blind_cm=round(drv, 1),
                                     cam_last_x=round(r.cam[1], 1) if r.cam else "",
                                     cam_last_y=round(r.cam[2], 1) if r.cam else ""))
        self.pictures.append(dict(t=round(self.t, 2), robot=r.name, why="lost-frame %s" % what))
        self.counts["lost_frames"] = self.counts.get("lost_frames", 0) + 1

    def want_picture(self, r, why):
        """(e09, B4) The host saves a camera picture of this moment into the session folder. (e10) At most one a robot
        each picture_every_s (Claude's default 60 s; e09 took 38-83 in a 9 min run with a parked robot)."""
        key = r.name if r else "-"
        last = self.__dict__.setdefault("picture_t", {})
        if self.picture_every_s > 0 and self.t - last.get(key, -1e9) < self.picture_every_s:
            self.counts["pictures_skipped"] = self.counts.get("pictures_skipped", 0) + 1
            return
        last[key] = self.t
        self.pictures.append(dict(t=round(self.t, 2), robot=r.name if r else "-", why=why))
        self.counts["pictures"] = self.counts.get("pictures", 0) + 1

    def take_pictures(self):
        p, self.pictures = self.pictures, []
        return p

    def border_fire(self, r, info):
        """(e08, Nick 7 Nov) the robots' own 6 cm virtual border is left as it is; how often it fires is counted and
        logged (the evidence to remove it one day: 0 in the 5 Nov 4 h run and the 6 Nov run)."""
        self.counts["border_fires"] = self.counts.get("border_fires", 0) + 1
        self.event(r, "virtual border", "its own border stopped the step (%s)" % info)

    def tilt_trip(self, r, info):
        """(11-05h, Nick 5 Nov 20:46: a robot seen tilted at the board's edge) Its own tilt stop ended the step: the
        spot just ahead is a discovered edge (a keep-out, as a front stop's), and the next move is a straight back-off,
        never forward (firmware 2026-11-05d refuses anything else while it is tilted; older firmware ends its follow
        run). Until it has backed away nothing else is planned for it."""
        self.counts["tilt_trips"] = self.counts.get("tilt_trips", 0) + 1
        r.tilt_cause = self.tilt_cause(r)        # (e19, H6) before felt(): a robot that backed over felt it BEHIND
        ag = self.tilt_against(r) if TILT_ROBOT_AWAY else None
        r.tilt_against_ = (ag.name, self.t) if ag is not None else None
        if ag is not None:
            # (e25b, N6; 4 Dec 9238-9257 s: Right tilted 6.2 deg on Center, 25 cm from any edge, was told "at the board's
            # edge" and drove its low-end drive into Center) it is tilted against another robot, not over an edge: no
            # edge keep-out; its first try drives straight away from that robot
            self.counts["tilt_against_robot"] = self.counts.get("tilt_against_robot", 0) + 1
            self.event(r, "tilt stop", "its own tilt stop ended the step (%s): tilted against %s (%.0f cm away, %.0f cm "
                       "from the nearest edge): it drives straight away from %s" % (
                           info, ag.name, math.dist(self.pos(r), self.pos(ag)), edge_dist(self.rect, *self.pos(r)),
                           ag.name))
        else:
            self.event(r, "tilt stop", "its own tilt stop ended the step (%s): kept out %s, %s" % (
                info, "at the nearest edge" if HANG_GROW else "ahead",
                "drives forward away" if r.tilt_cause == "reverse" and HANG_GROW else "backs straight away"))
            self.felt(r, "obstacle 0.0 cm (tilted)")
        p = self.pos(r)
        if p is not None:
            # (11-05h; Nick 21:38: nobody touched Center at 19:28, yet it moved while Left's front sensor read "Center"
            # 6.4 cm ahead) a tilted robot at an edge is kept out by the OTHERS with its whole body and a margin, so no
            # robot nudges it over; its own back-off may still leave (keep-outs allow moves that never get closer)
            q = dict(x=round(p[0], 1), y=round(p[1], 1), r=HALF + PLAN_GAP, t=round(self.t, 2), robot=r.name,
                     src="tilted robot", edge_cm=round(edge_dist(self.rect, *p), 1), d_cm=0.0, owner=r.name,
                     confirmed=True)
            self.keepouts.append(q)
            self.log("keepouts", dict(q, what="tilted robot kept clear by the others"))
        r.back_off = dict(t=self.t, h=self.heading(r), edge=True)
        r.tilted = True

    def tilt_against(self, r):
        """(e25b, N6) The robot r is touching (or next to) when it tilts, if any: another robot whose middle is within a
        body and the camera's noise of r's (two 9.5 cm bodies side by side are 9.5 cm apart), and r further from every
        edge than its body reaches (else it is the edge). Derived; DOE: no."""
        p = self.pos(r)
        if p is None or edge_dist(self.rect, *p) < HALF:
            return None
        noise = 2.45 * max(0.3, self.trust[r.name].cam_sd or 1.0) * math.sqrt(2.0)
        best = None
        for o in self.R.values():
            if o is r or o.mode in ("out", "gone"):
                continue
            q = self.pos(o)
            if q is not None and math.dist(p, q) <= BODY + noise and (best is None or math.dist(p, q) < best[0]):
                best = (math.dist(p, q), o)
        return best[1] if best else None

    def recover_away_robot(self, r, p, h, sc, since, fm):
        """(e25b, N6) Tilted against another robot: the straight drive away from it (backward when it is ahead, forward
        when it is behind), the tilt stop raised for that step, never toward an edge closer than the body's reach."""
        ta = r.__dict__.get("tilt_against_")
        o = self.R.get(ta[0]) if ta else None
        q = self.pos(o) if o is not None else None
        if q is None:
            return None, "no robot it tilted against"
        hr = math.radians(h)
        along = (q[0] - p[0]) * math.cos(hr) + (q[1] - p[1]) * math.sin(hr)
        if abs(along) < 0.3 * math.dist(p, q):
            return None, "%s is beside it: no straight drive goes away from it" % o.name
        rev = along > 0.0
        sg = -1.0 if rev else 1.0
        L = self.RECOVER_L * sc
        ex, ey = p[0] + sg * L * math.cos(hr), p[1] + sg * L * math.sin(hr)
        if edge_dist(self.rect, ex, ey) < HALF + 1.0:
            return None, "away from %s would put its body over an edge" % o.name
        if fm.same("recover:away_robot", -1 if rev else 1, L, p[0], p[1], since=since):
            return None, "the same drive just failed here"
        tr = Traj.move(self.t + 0.2, p, wrap180(h + 180.0) if rev else h, 0.0, L, BACK_V, m0=self.margin0(r))
        lim, raise_to = self.tilt_raise(r)
        self.out(r, "set tilt_stop_deg %g" % raise_to)
        mv = self.recover_send(r, "away_robot", p, h, 0.0, L, tr, rev=rev, end=(ex, ey))
        mv["restore_tilt"] = lim
        self.counts["tilt_away_robot"] = self.counts.get("tilt_away_robot", 0) + 1
        self.event(r, "tilt recovery", "tilted against %s: drives straight %s %.0f cm, away from it" % (
            o.name, "backward" if rev else "forward", L))
        return True, ""

    def tilt_cause(self, r):
        """(e19, audit H6) What tilted it: "reverse" (it backed over), "turn_left" / "turn_right", "forward", or None
        (unknown): the move running now, else the one that ended in the last 2 s."""
        mv = r.move
        if mv is not None:
            d = dict(rev=bool(mv.get("rev")), turn=float(mv.get("turn") or 0.0), phase=mv.get("phase"))
        else:
            d = r.__dict__.get("last_mv")
            if d is None or self.t - d["t"] > 2.0:
                return None
        if d.get("phase") == "turn" and abs(d.get("turn") or 0.0) >= 3.0:
            return "turn_left" if d["turn"] > 0 else "turn_right"
        return "reverse" if d.get("rev") else "forward"

    def start_move(self, r):
        res = None
        tilted = getattr(r, "tilted", False)
        if tilted and self.tilt_recovery:
            r.back_off = None
            return self.recover_step(r)            # (e08, A3) the recovery tries, never towards the drop
        if r.back_off is not None:
            bo_, r.back_off = r.back_off, None
            res = self.track_backout(r) if (EDGE_BACKOUT and bo_.get("edge")) else None   # (e16, 7) its own track
            if res is None:
                res = self.back_move(r)
            if res is None and tilted:
                res = self.back_move(r, inward=True)       # (11-05h) tilted at the edge: any back-off that gains room
            if res is not None and not self.reverse_ok(r, res):
                res = None                                 # (e19, H4) no reverse toward an edge on an unconfirmed pose
            if res is not None:
                self.counts["backoffs"] += 1
                self.fallback(r, 0, "back off", "its own front stop: backs away before anything else (never the "
                                                "same heading again)")
                r.tilted = False
        if res is None and tilted:
            # (11-05h) tilted and no room to back: it stands (never a forward move or a turn); said, and tried again
            r.back_off = dict(t=self.t, h=self.heading(r))
            r.busy_until = self.t + 1.0
            if not r.stopped_hard:
                self.trophy_break(r, "tilted and no room to back away: stands until it can back off")
            return
        if res is None and r.__dict__.get("probe_ret"):
            res = self.probe_return(r)                 # (e10, C2) back from a probe
        if res is None:
            res = self.try_probe(r)                    # (e10, C2) the probe-ahead setting (off by default)
        if res is None:
            res = self.pick(r)
            if res is DEFER:
                r.busy_until = self.t                  # (e22, 6) its search goes on next tick
                return
        if res is None and EDGE_BACKOUT:
            res = self.track_backout(r)                # (e16, 7) back along its own track, then re-plan
        if res is None:
            r.busy_until = self.t + 1.0
            if not r.stopped_hard:
                self.trophy_break(r, "nothing fits from a spot too near the edge to turn")
            return
        if r.stopped_hard and (r.adj is None or r.adj["kind"] != "stop"):
            self.close_break(r)          # it moves again: the full stop (if any) ends here
        kind, cell, turn, L, v, tr = res
        self.why_zero(r, kind if kind in ("back off", "reverse", "edge turn", "holding") else
                      "stop-turn (turns on the spot)")
        r.hold_n = r.hold_n + 1 if kind == "holding" else 0
        if cell is not None:
            self.menu.use(cell, r.name)
        p, h = self.pos(r), self.heading(r)
        h1 = wrap180(h + turn)
        rev = kind in ("back off", "reverse", "shuffle back", "probe return", "stray return back")
        mv = dict(kind=kind, cell=cell, turn=turn, L=L, v=v, t0=self.t, p0=p, h0=h, h1=h1, end=tr.end,
                  phase="turn", n=r.n_moves + 1, drive_id=None, turn_id=None, t_drive=None, adj_scale=1.0, rev=rev,
                  track_back=bool(getattr(tr, "track_back", False)))
        if abs(turn) >= 3.0:
            mv["turn_id"] = self.send_step(r, "fs %%d T %.2f -" % h1)
        if L > 0:
            ex, ey = tr.end
            lead = 0.0 if rev else SR.stop_lead_for(self.lead_tab.get(r.name), v, L)
            if lead > 0:
                # (e08, A5) its stop lead (from its calibration): sent that much short so it rests on the planned end
                ex, ey = p[0] + (ex - p[0]) * (L - lead) / L, p[1] + (ey - p[1]) * (L - lead) / L
                mv["lead_cm"] = round(lead, 2)
                self.counts["leads_used"] = self.counts.get("leads_used", 0) + 1
            mv["drive_id"] = self.send_step(r, "fs %%d D %.2f %.2f %.2f %.2f %.2f %.2f %d -" % (
                p[0], p[1], ex, ey, h1, v, 1 if rev else 0))
        else:
            mv["phase"] = "turn"
        if self.empty_move(r, mv, p, kind):
            return
        if kind == "probe":
            r.probe_active = dict(cells=r.__dict__.pop("probe_cells", []), p0=p, t=self.t)
        r.move, r.traj, r.mode = mv, tr, "move"
        r.n_moves += 1
        r.scale = 1.0
        if getattr(tr, "blind", None):
            self.excursion_begin(r, mv, tr.blind, "blind " + kind)      # (e18, 5)
        self.pump(r)

    def empty_move(self, r, mv, p, kind):
        """(e10, C4) An EMPTY move (a turn under 3 deg and no drive: an "edge turn" for a robot that already faces the
        middle) sends nothing, so it used to wait for the 15 s slow-move timeout and be picked again: the e09 hung-robot
        case with the filter in charge stood 30 s this way. It ends at once; the robot picks again after a short pause
        (another robot's path may have moved on by then). True when the move was empty."""
        if mv["turn_id"] is not None or mv["drive_id"] is not None:
            return False
        self.counts["empty_moves"] = self.counts.get("empty_moves", 0) + 1
        if p is not None:
            r.traj = Traj.stand(self.t, *p, m=self.margin0(r))
        r.busy_until = self.t + EMPTY_MOVE_PAUSE_S
        if not r.stopped_hard:
            self.trophy_break(r, "%s: already facing that way, nothing to send; picks again" % kind)
        return True

    def step_over(self, r, sid, state, info):
        mv = r.move
        if mv is None:
            return
        if mv.get("kind") == "nudge":
            if sid == mv.get("drive_id") and state in ("done", "failed", "dropped"):
                self.nudge_over(r, mv, state)
            return
        if mv.get("kind") == "hdconfirm":                  # (e17, 2) the heading-confirm crawl ended
            if sid == mv.get("drive_id") and state in ("done", "failed", "dropped"):
                self.hdconfirm_over(r, mv, state)
            return
        if mv.get("curve"):
            return self.curve_step_over(r, sid, state, info)
        last = mv["drive_id"] or mv["turn_id"]
        if state == "done" and sid != last:
            return
        result = "done" if state == "done" else ("%s: %s" % (state, info))
        p = self.pos(r)
        end_err = math.dist(p, mv["end"]) if p and state == "done" else ""
        self.log("moves", dict(t=round(mv["t0"], 2), robot=r.name, n=mv["n"], kind=mv["kind"],
                               cell=Menu.label(mv["cell"]) if mv["cell"] else "",
                               turn_deg=round(mv["turn"], 1), length_cm=round(mv["L"], 1), speed=mv["v"],
                               x0=round(mv["p0"][0], 1), y0=round(mv["p0"][1], 1),
                               x1=round(mv["end"][0], 1), y1=round(mv["end"][1], 1),
                               est_s=round(turn_s(mv["turn"]) + (drive_s(mv["L"], mv["v"]) if mv["L"] else 0), 2),
                               dur_s=round(self.t - mv["t0"], 2), result=result,
                               end_err_cm=round(end_err, 2) if end_err != "" else "",
                               # (CLAUDE.md, 5 Nov: surface features found from the robots' own data) the robot's own
                               # pose against the camera where the move ended, with the camera's position: later tools
                               # can map where odometry disagrees (seams, bumps, slippery patches); no map is made here
                               # (11-05c) own pose at the PICTURE's time, not now (the fix is ~0.45 s old on the Pi)
                               own_vs_cam_cm=round(math.dist(self.own_at(r, r.cam[0])[:2], (r.cam[1], r.cam[2])), 2)
                               if (r.own and r.cam and r.lost is None and self.own_at(r, r.cam[0])) else "",
                               cam_x=round(r.cam[1], 1) if r.cam else "", cam_y=round(r.cam[2], 1) if r.cam else "",
                               style="stopturn", curvature=""))
        if state == "done" and self.fast_done(r, mv):
            state, info = "failed", "done without moving"
        if state == "done" and SAVE_CAL_AT_END:
            self.drive_ratio(r, mv)                     # (e18, 6) camera against its own wheels on a straight drive
        if str(mv["kind"]).startswith("recover"):
            self.recover_result(r, mv, state, info)
        if ID_DRIVE_REFUSED and mv["kind"] == "rescue pair part" and state != "done" and (
                "tilt" in info or "plywood edge" in info):
            # ((e25b, the night run's N7: 4 of 7 identity drives to a hung Right "failed: plywood edge") the edge guard
            # refusing it counts too)
            # (e25b, F15) the identity drive was refused (or stopped) for tilt: a failed try, remembered where its own
            # pose stood, never sent again from there; the pair job is over now (nothing moved for the camera to see)
            q = r.__dict__.setdefault("id_refused_drives", [])
            q.append((bool(mv.get("rev")), mv["p0"][0], mv["p0"][1], mv["h0"], float(mv.get("L") or 0.0)))
            del q[:-6]
            self.counts["id_drive_refused_tilt"] = self.counts.get("id_drive_refused_tilt", 0) + 1
            self.log("identity", dict(t=round(self.t, 2), robot=r.name, what="identity drive refused for tilt",
                                      why="%s: a failed try, not sent again from here; its tilt recovery goes first" %
                                      info[:80]))
            if self.pair_job is not None and self.pair_job.get("mover") == r.name:
                for n_ in self.pair_job.get("names", []):
                    o_ = self.R.get(n_)
                    if o_ is not None:
                        o_.id_hold_until = self.t          # the others need not stand for a drive that did not happen
                self.pair_job = None
        if state != "done":
            if "virtual border" in info:
                self.border_fire(r, info)
            if "tilted" in info:
                self.tilt_trip(r, info)
            elif "obstacle" in info or "plywood edge" in info:
                self.event(r, "front stop", "its own %s stopped the step: %s" % (
                    "front sensor" if "obstacle" in info else "edge guard", info))
                if SIDE_HEADING and "plywood edge" in info and not mv.get("rev"):
                    self.edge_guard_heading(r, info)        # (e29) the guard's drop ahead says where its nose points
                self.felt(r, info)
            elif "watchdog" in info:
                self.event(r, "watchdog", "its watchdog stopped the step (nothing heard from the Pi)")
            elif state == "failed":
                self.event(r, "step failed", info)
        self.end_move(r)

    ACCEL_JOLT_G = 0.03      # (3') the accelerometer "felt it roll": a jolt this far from its median (g) during the
                             # move. Chosen (no measured rolling vibration yet). DOE note: yes, RAW ax standing vs
                             # rolling vs wheels slipping on the bench sets it
    LINE_CHANGE = 15.0       # the middle line sensor's reading moved this much over the move (its noise ~5)

    def fast_done(self, r, mv):
        """(11-05h, 3' and 3b; Nick 21:11) A move reported done: did it happen? observe.move_outcome fuses the wheels
        (its own pose), the accelerometer, the front range, the line sensor, the time it took and, only when fresh, the
        camera; physical impossibility decides alone (Left's 4,289 reverses 'done in 0.05 s'). Not moved = a failure,
        remembered (FailMemory) so the same action is never repeated unchanged; failures piling up at one spot
        escalate. Moved with the camera blind but its own sensors agreeing: accepted, the bubble grown."""
        import observe as OB
        est = turn_s(mv["turn"]) + (drive_s(mv["L"], mv["v"]) if mv["L"] else 0.0)
        t_end = (mv.get("t_ends") or {}).get(mv.get("drive_id") or mv.get("turn_id")) if PASS_CLOCK else None
        t_end = self.t if t_end is None else t_end      # (e29) the robot's own end of its last step
        took = t_end - mv.get("t_drive", mv["t0"]) if mv.get("t_drive") else t_end - mv["t0"]
        if not mv["L"]:
            return False
        own0 = self.own_at(r, mv.get("t_drive") or mv["t0"])
        wheel = math.dist(own0[:2], (r.own[1], r.own[2])) if (own0 and r.own) else None
        cam_moved = None
        fresh = r.cam is not None and self.fresh(r) and r.lost is None
        if fresh and r.cam_hist:
            before = [q for q in r.cam_hist if q[0] <= mv["t0"]]
            q0 = before[-1] if before else r.cam_hist[0]
            cam_moved = math.dist(q0[1:], (r.cam[1], r.cam[2]))
        ev = mv.get("ev") or {}
        acc = None
        if len(ev.get("ax") or []) >= 5:
            a = sorted(ev["ax"])
            med = a[len(a) // 2]
            acc = max(abs(v - med) for v in a) >= self.ACCEL_JOLT_G
        fr = [v for v in ev.get("front") or [] if v is not None and 0 < v < 60]
        fchg = (fr[0] - fr[-1]) if len(fr) >= 4 else None
        fexp = (mv["L"] if not mv.get("rev") and mv["kind"] not in ("back off", "reverse") else -mv["L"]) \
            if fchg is not None else None
        ln = [v for v in ev.get("line") or [] if v is not None]
        lchg = (max(ln) - min(ln) >= self.LINE_CHANGE) if len(ln) >= 5 else None
        out = OB.move_outcome(mv["L"], took, wheel_cm=wheel, accel_rolling=acc, front_change_cm=fchg,
                              front_expect_cm=fexp, line_changed=lchg, cam_moved_cm=cam_moved, cam_fresh=fresh,
                              robot_info=mv.get("info", ""))
        mv["outcome"] = out
        if out["verdict"] == "moved":
            if out["blind_ok"] and r.lost is not None:
                self.grow_bubble(r)
            r.fast_n = 0
            r.nomove_n = 0                      # (e19, H5) moving again: not stuck
            if r.__dict__.get("corr_unconf") is not None and "camera" in (out.get("used") or []):
                self.correction_confirmed(r, "its %.0f cm %s moved where the camera saw it go" % (mv["L"], mv["kind"]))
            return False
        r.nomove_n = r.__dict__.get("nomove_n", 0) + 1
        self.counts["fast_done"] = self.counts.get("fast_done", 0) + 1
        p = self.pos(r) or (mv["p0"][0], mv["p0"][1])
        fm = r.__dict__.setdefault("fmem", OB.FailMemory())
        fm.add(self.t, mv["kind"], -1 if mv["kind"] in ("back off", "reverse") else 1, mv["L"], p[0], p[1])
        self.event(r, "did not move", "move %d (%s %.0f cm) reported done in %.2f s (expected %.1f): %s: counted as "
                   "NOT done; never repeated unchanged" % (mv["n"], mv["kind"], mv["L"], took, est, out["words"]))
        if SLIP_TAG:
            self.slip(r, mv, p, out)
        if fm.escalate(p[0], p[1]):
            self.hazard(r, p, "%d moves failed here" % OB.FailMemory.ESCALATE_N)
        return True

    def doubt_deadlock(self, r, o=None):
        """(e21; the hard simulator, measured seed 4: Left and Center stood 221 s, each with its heading in doubt, each
        waiting for room from the other) True when a robot near r also waits with its heading in doubt, both have waited
        at least a still pause, and r is the one that gives way (the lower priority, then the later name): r then drops
        its heading check and plans as before (e17's "no room" way), so the other can go."""
        hc = r.__dict__.get("hd_confirm")
        if hc is None:
            return False
        hc.setdefault("wait_since", self.t)
        cands = [o] if o is not None else [q for q in self.R.values() if q is not r and self.pos(q) is not None and
                                           math.dist(self.pos(q), self.pos(r)) < PLAN_CC + HD_CONFIRM_MAX_CM]
        for q in cands:
            if q is None or self.t - hc["wait_since"] < self.still_pause(r):
                continue
            qc = q.__dict__.get("hd_confirm")
            if q.__dict__.get("search") is not None or q.lost is not None or getattr(q, "held", None) or (
                    qc is None and q.mode == "idle" and q.__dict__.get("still_since") is not None and
                    self.t - q.still_since >= self.still_pause(q)):
                pass                                     # it is not going to make room: r gives way
            elif qc is None or q.mode != "idle" or self.t - qc.get("wait_since", self.t) < self.still_pause(q):
                continue
            elif (self.prio(r), r.name) < (self.prio(q), q.name):
                continue                                 # both wait with a doubt: the other one gives way
            self.counts["doubt_deadlocks_broken"] = self.counts.get("doubt_deadlocks_broken", 0) + 1
            self.event(r, "heading not confirmed", "%s also waits for room to check its heading: %s gives way and plans "
                       "as before (the edge rule with its doubt)" % (q.name, r.name))
            return True
        return False

    def cam_name(self, r):
        """(e21) The camera that made r's last fix (its name for the logs; "" when none is named)."""
        fc = r.__dict__.get("fix_cam")
        return (fc[0] or "") if fc else ""

    def slip(self, r, mv, p, out):
        """(Nick 12 Nov 21:38) Its own evidence (wheels, accelerometer, line sensors, the camera) says the move did not
        move: a SLIP. (1) The tracking layer is told (slip_windows): its camera's sightings over the move do not count
        against that camera's trust in that square (one camera cannot tell a slip from its own error). (2) Its own pose
        is corrected from the camera at once (a fresh fix; position only). (3) The spot is counted per 30 cm square; a
        square that keeps causing slips is a surface feature (logged and said), never a reason to distrust the camera."""
        t0 = mv.get("t_drive") or mv.get("t0") or (self.t - 2.0)
        ws = self.__dict__.setdefault("slip_windows", {}).setdefault(r.name, [])
        ws.append((t0 - 0.5, self.t + 0.5))
        del ws[:-20]
        self.counts["slips_tagged"] = self.counts.get("slips_tagged", 0) + 1
        if r.cam is not None and self.fresh(r) and r.lost is None and r.own is not None and \
                (not ID_GUARD or r.cam[0] >= t0):
            # (e22) only a picture taken during the move that did not move: the body is where it showed it (an older
            # fix, kept "fresh" because the robot stood, says where it was before the move began)
            oa = self.own_at(r, r.cam[0]) or r.own[1:4]
            gap = math.hypot(r.cam[1] - oa[0], r.cam[2] - oa[1])
            sg = self.trust[r.name].cam_sd or 1.0
            if gap > 2.45 * sg:
                # (e22) the body did not move since that picture (a slip): its spot holds now as it is. Projecting it by
                # its own pose's motion since (send_fpose's way) would add the very wheel travel that never happened
                # (traced: 12-24 cm wrong re-seeds after slips in the hard simulator)
                t_now = self.t if ID_GUARD else r.cam[0]
                if self.send_fpose(r, t_now, r.cam[1], r.cam[2], None, 1.0, 3.0, "slip"):
                    self.counts["slip_corrections"] = self.counts.get("slip_corrections", 0) + 1
                    r.__dict__.pop("pfuse", None)          # the disagreement the slip made is settled
        sq = (int(p[0] // CT.AREA_CM), int(p[1] // CT.AREA_CM))
        spots = self.__dict__.setdefault("slip_spots", {})
        spots[sq] = spots.get(sq, 0) + 1
        self.log("slips", dict(t=round(self.t, 2), robot=r.name, x=round(p[0], 1), y=round(p[1], 1), kind=mv["kind"],
                               L_cm=round(mv["L"], 1), square="%d,%d" % sq, n_here=spots[sq], cam=self.cam_name(r),
                               used=";".join(out.get("used") or [])))
        if spots[sq] == SLIP_SPOT_N:
            self.counts["slip_spots"] = self.counts.get("slip_spots", 0) + 1
            self.event(r, "surface feature", "%d moves have slipped in the 30 cm square at %.0f-%.0f, %.0f-%.0f cm: a "
                       "slippery or bumpy spot (logged in slips.csv; the camera is not blamed for it)" % (
                           spots[sq], sq[0] * CT.AREA_CM, (sq[0] + 1) * CT.AREA_CM, sq[1] * CT.AREA_CM,
                           (sq[1] + 1) * CT.AREA_CM))

    def hazard(self, r, p, why):
        import observe as OB
        """(11-05h, 3b) Failures piling up at one spot: a keep-out there for everyone, its pose re-seeded from the
        camera when it has a fresh fix (else a find-me), and a full stop said, instead of the same action again."""
        q = dict(x=round(p[0], 1), y=round(p[1], 1), r=KEEP_R * 3, t=round(self.t, 2), robot=r.name, src="hazard",
                 edge_cm=round(edge_dist(self.rect, *p), 1), d_cm=0.0, confirmed=True)
        self.keepouts.append(q)
        self.log("keepouts", dict(q, what="hazard: " + why))
        self.counts["hazards"] = self.counts.get("hazards", 0) + 1
        self.event(r, "hazard", "%s at %.0f, %.0f: kept out for everyone; %s" % (
            why, p[0], p[1], "its pose re-seeded from the camera" if (r.cam and self.fresh(r)) else "find-me"))
        if r.cam is not None and self.fresh(r):
            self.out(r, "fpose %.2f %.2f %.2f %.2f %.2f" % (r.cam[1], r.cam[2], self.heading(r), 1.0, 3.0))
        r.fmem = OB.FailMemory()       # a fresh start after the hazard is marked
        r.busy_until = self.t + 2.0
        if not r.stopped_hard:
            self.trophy_break(r, "hazard: " + why)

    def end_move(self, r):
        p = self.pos(r)
        if RESCUE_EDGE and r.move is not None and str(r.move.get("kind", "")).startswith(
                ("rescue out-and-back", "rescue step", "outback", "creep")):
            self.rescue_walk(r, r.move)         # (e28, 3) did it walk toward a side?
        hdc_cut = HDC_UNSTICK and r.move is not None and r.move.get("kind") == "hdconfirm" and \
            (r.__dict__.get("hd_confirm") or {}).get("stage") == "crawl"
        if r.move is not None:
            mv_ = r.move                        # (e19, H6) what it was doing, for "the opposite of what tilted it"
            r.last_mv = dict(t=self.t, rev=bool(mv_.get("rev")), turn=float(mv_.get("turn") or 0.0),
                             phase=mv_.get("phase"), kind=str(mv_.get("kind", "")))
        if r.move is not None and r.move.get("restore_tilt") is not None:
            # (e08, A3) a pivot ran with the tilt stop raised: back to the run's limit
            self.out(r, "set tilt_stop_deg %g" % r.move["restore_tilt"])
            r.move["restore_tilt"] = None
        r.move = None
        r.queue, r.coast = [], None
        r.controls = [c for c in r.controls if c["kind"] != "farc"]   # (11-05d) a bend for a piece that is over
        if r.adj is not None:
            self.close_adj(r, "move ended")
        r.scale = 1.0
        for st in r.steps.values():
            if st["status"] in ("queued_local", "sent", "acked", "started"):
                st["status"] = "dropped"
        if p is not None:
            r.traj = Traj.stand(self.t, *p, m=self.margin0(r))
        if r.mode == "move":
            r.mode = "idle"
        r.busy_until = self.t + PAUSE_S
        if r.mode == "parking":
            self.parked(r)
        if hdc_cut:
            self.hdc_crawl_ended(r, "ended by a halt")      # (e33) the crawl ended from outside: the check starts again

    def halt(self, r, why):
        self.why_zero(r, "halt: " + why)
        self.control(r, "halt", "halt")
        self.event(r, "halt", why)


    # -- (e08, A3) tilt recovery ----------------------------------------------------------------------------------
    RECOVER_L = 8.0          # cm: each reverse try (BACK_CM's longest)
    RECOVER_RETRY_S = 20.0   # a robot that has tried everything holds this long, then tries again from the start (the
                             # camera, its tilt or a person may have changed things). Chosen; no DOE

    def low_end(self, r):
        """(e25, Nick 4 Dec, D3) Which end of r is LOW, from its own roll and pitch (the mean of its last half second):
        (ahead, left, deg): a unit vector in its own frame toward its low end, and the tilt. None when it is level (under
        the standing-tilt limit) or its RAW rows are older than 1 s. The low end is the end over the edge: the drive
        that frees it goes the other way."""
        q = [e for e in r.__dict__.get("tilt_rp", []) if self.t - e[0] <= 1.0]
        if not q:
            return None
        roll = sum(e[1] for e in q) / len(q)
        pitch = sum(e[2] for e in q) / len(q)
        nose_up, left_low = PITCH_NOSE_UP * pitch, ROLL_LEFT_LOW * roll
        mag = math.hypot(nose_up, left_low)
        if mag <= SR.tilt_limits()["stand_tilt_deg"]:
            return None
        return (-nose_up / mag, left_low / mag, mag)

    def tilt_raise(self, r):
        """(e25, D3) The tilt stop for one recovery step: the tilt measured now + RECOVER_TILT_MARGIN_DEG (a worse tilt
        still stops it), with no fixed cap (MIRLT_TILT_RAISE measured; cap9: never over e08's 9 deg, which refused every
        try at the 4 Dec hang of 11.3)."""
        lim = SR.tilt_limits()["tilt_stop_deg"]
        dev = self.tilt_dev(r)
        raise_to = (dev if dev is not None else lim) + SR.RECOVER_TILT_MARGIN_DEG
        if not TILT_RAISE_MEASURED:
            raise_to = min(SR.RECOVER_TILT_CAP, raise_to)
        return lim, max(lim, raise_to)

    def floor_side(self, r, fwd):
        """(e25b, N4) Its own sensors say the side it would drive to is floor: driving forward, all three line sensors
        (under its nose) read the floor in the last second. Backward: no sensor looks there (None)."""
        if not fwd:
            return None
        ln = r.__dict__.get("line_now")
        if ln is None or self.t - ln[0] > 1.0:
            return None
        import fused_pose as FPm
        return all(v <= FPm.LINE_DROP for v in ln[1])

    def recover_keepout_ok(self, r, tr, t_ev=None, floor_fwd=False):
        """(e25, D3; 4 Dec round 1: the 8 cm forward try ended 1.0-1.4 cm short of clear of the keep-out its own tilt had
        just placed, and of an edge-guard one) A recovery move and the keep-outs: the ones this same tilt event placed
        (r's own, since the event began) are not counted, and it may leave any other keep-out it stands in without ending
        clear of it, as long as it never gets closer."""
        if not TILT_LOW_END:
            return self.keepout_ok(r, tr)
        t0 = (t_ev if t_ev is not None else self.t) - 1.0
        kos = [q for q in self.keepouts if q.get("owner") != r.name and not (q.get("robot") == r.name and
                                                                               float(q.get("t", 0.0)) >= t0)]
        if floor_fwd and HUNG_OWN_SENSORS and len(tr.x) > 1:
            # (e25b, N4; 4 Dec: keep-outs placed ahead along a wrong heading refused the right escape 109 rounds) its
            # line sensors read floor ahead: a keep-out on that side (ahead of its middle, along the drive) is not where
            # an edge is; it does not block this drive
            ux, uy = tr.x[-1] - tr.x[0], tr.y[-1] - tr.y[0]
            kos = [q for q in kos if (q["x"] - tr.x[0]) * ux + (q["y"] - tr.y[0]) * uy <= 0.0]
        if not kos:
            return True
        k = np.array([(q["x"], q["y"], q["r"]) for q in kos])
        d = np.hypot(tr.x[:, None] - k[None, :, 0], tr.y[:, None] - k[None, :, 1]) - k[None, :, 2] - tr.m[:, None] \
            - HALF - KEEP_GAP + PLAN_M0
        return bool(((d >= 0) | (d >= d[0][None, :] - 0.5)).all())

    def recover_blocked(self, r, tr):
        """(e25, D3) Is another robot in a recovery move's way? Each other robot where the run has it, a body and the
        reflex gap round it (REFLEX_CC between middles), NOT its whole error shape: a lost robot's doubt half a board
        away kept a hung robot from its 8 cm back onto the board (the corner-out case, seed 2: every reverse skipped,
        "another robot is in the way", with the nearest robot 90 cm off). MIRLT_TILT_LOW_END=0: the shapes, as e19."""
        if not TILT_LOW_END:
            return any(clearance_profile(tr, o.traj, now=self.t)[-1] < REFLEX_CC for o in self.others(r))
        for o in self.others(r):
            q = self.pos(o)
            if q is not None and float(np.min(np.hypot(tr.x - q[0], tr.y - q[1]))) < REFLEX_CC:
                return True
        return False

    def recover_low_end(self, r, p, h, sc, since, fm):
        """(e25, Nick 4 Dec, D3) The first try of every round: a straight drive AWAY from its low end, judged from its
        own pitch (the tail low: forward; the nose low: backward), with no camera agreement needed. Skipped (said why)
        only when pitch carries under TILT_PITCH_SHARE of the tilt, when the same try just failed here, when another
        robot is in the way, or while a fresh camera fix AND its own pose BOTH say that drive ends nearer the edge
        (then either the pitch sign or both poses are wrong: the contradiction is logged and the other tries go on;
        the school table is raised, and the pitch sign is not bench-checked yet). No camera, or the two disagreeing
        with each other: the tilt decides alone."""
        le = self.low_end(r)
        if le is None:
            return None, "its own tilt reading is level or older than 1 s"
        if abs(le[0]) < TILT_PITCH_SHARE:
            return None, "its low end is mostly to one side (pitch carries %.0f %% of the tilt)" % (100 * abs(le[0]))
        fwd = le[0] < 0.0
        sg = 1.0 if fwd else -1.0
        hr = math.radians(h)
        L = self.RECOVER_L * sc
        ex, ey = p[0] + sg * L * math.cos(hr), p[1] + sg * L * math.sin(hr)
        rc = r.recover or {}
        own = (r.own[1], r.own[2]) if r.own is not None else None
        cam = (r.cam[1], r.cam[2]) if (r.cam is not None and self.fresh(r) and r.lost is None) else None
        if own is not None and cam is not None and not (HEADING_UNKNOWN_SAFE and r.__dict__.get("head_unknown")
                                                        is not None):
            # ((e25b) with its heading unknown since a far correction both "ends nearer the edge" judgements rest on that
            # heading: the tilt, read in its own frame, decides alone)
            outs = []
            for q in (own, cam):
                qe = (q[0] + sg * L * math.cos(hr), q[1] + sg * L * math.sin(hr))
                outs.append(edge_dist(self.rect, *qe) < edge_dist(self.rect, *q) - 1.0)
            if all(outs):
                self.counts["tilt_low_end_contradicted"] = self.counts.get("tilt_low_end_contradicted", 0) + 1
                return None, "its tilt says drive %s, but the camera and its own pose both say that ends nearer the " \
                    "edge: not driven against both; the other tries go on" % ("forward" if fwd else "backward")
        if fm.same("recover:low_end", 1 if fwd else -1, L, p[0], p[1], since=since):
            return None, "the same drive just failed here"
        hd = h if fwd else wrap180(h + 180.0)
        tr = Traj.move(self.t + 0.2, p, hd, 0.0, L, BACK_V, m0=self.margin0(r))
        if self.recover_blocked(r, tr):
            return None, "another robot is in the way"
        floor_ = self.floor_side(r, fwd) if HUNG_OWN_SENSORS else None
        if not self.recover_keepout_ok(r, tr, rc.get("t_ev"), floor_fwd=bool(floor_)):
            return None, "it would drive closer to a keep-out"
        if floor_ and HUNG_OWN_SENSORS:
            self.counts["recover_floor_trusted"] = self.counts.get("recover_floor_trusted", 0) + 1
        lim, raise_to = self.tilt_raise(r)
        self.out(r, "set tilt_stop_deg %g" % raise_to)
        mv = self.recover_send(r, "low_end", p, h, 0.0, L, tr, rev=not fwd, end=(ex, ey))
        mv["restore_tilt"] = lim
        rc["low_end_sent"] = True                         # (e30) a later round knows this drive did not free it
        self.counts["tilt_low_end"] = self.counts.get("tilt_low_end", 0) + 1
        self.event(r, "tilt recovery", "its %s is low (pitch %.1f, roll %.1f deg from level): drives straight %s %.0f cm,"
                   " away from its low end" % ("tail" if fwd else "nose", PITCH_NOSE_UP * le[0] * -le[2],
                                               ROLL_LEFT_LOW * le[1] * le[2], "forward" if fwd else "backward", L))
        return True, ""

    def tilt_dev(self, r):
        w = r.__dict__.get("twatch")
        return (w.last if (w is not None and w.level is not None) else None)

    def recover_step(self, r):
        """(e08, A3; 6 Nov run 1: Center tilted 6.1 deg at the x = 0 edge, "no room to back away: stands", its 8 cm
        reverse "did NOT move") The next try of safety_rules.tilt_recovery_tries, each one logged (recovery.csv):
        straight back when backing goes inward by the camera and its own pose (or its trail), even when the general
        room check says no room; then a reverse one wheel's worth to each side; then a short inward pivot by the gyro
        with the tilt stop raised to the tilt now + 2 deg for that step only; hold only when nothing safe remains."""
        p, h = self.pos(r), self.heading(r)
        if p is None:
            return
        rc = r.__dict__.get("recover")
        if rc is not None and rc.get("hold_until") and self.t < rc["hold_until"]:
            r.busy_until = self.t + 1.0
            return
        if rc is None or rc.get("hold_until"):
            if rc is None:
                r.low_end_fails = 0                       # (e30) a new hang: its low-end drive not yet tried
                if r.__dict__.get("escape_raised"):
                    import observe as OB_
                    self.out(r, "set tilt_escape_cm %.1f" % OB_.tilt_escape_cm())   # (e30) back to the derived escape
                    r.escape_raised = None
            own = (r.own[1], r.own[2]) if r.own is not None else None
            fresh = r.cam is not None and self.fresh(r) and r.lost is None
            cam = (r.cam[1], r.cam[2]) if fresh else None
            trail_ok = bool(getattr(r, "trail", None) and r.trail.reverse_ok(self.RECOVER_L, r.bubble if r.lost
                                                                              else 0.0)[0])
            back_in = SR.inward_agreed(self.rect, own, cam if cam is not None else (own if trail_ok else None), h,
                                       reverse=True)
            if MOTION_PROOF and r.__dict__.get("corr_unconf") is not None:
                back_in = False         # (e19, H4) "backing goes inward" rests on an unconfirmed correction: not trusted
            inward = SR.inward_heading(self.rect, *(cam or own or p))
            n_ = (rc or {}).get("n", 0) + 1
            if HANG_GROW:
                tries_ = SR.tilt_recovery_tries_e19(h, inward, back_in, cause=r.__dict__.get("tilt_cause"))
            else:
                tries_ = SR.tilt_recovery_tries(h, inward, back_in)
            if SIDE_STALL and TILT_LOW_END and rc is not None and rc.get("low_end_sent") and \
                    getattr(r, "tilted", False):
                r.low_end_fails = r.__dict__.get("low_end_fails", 0) + 1   # (e30) last round's low-end drive left it hung
            if TILT_LOW_END:
                tries_ = ["low_end"] + list(tries_)       # (e25, D3) away from its low end first, every round
                lf = r.__dict__.get("low_end_fails", 0)
                if SIDE_STALL and lf >= 1:
                    # (e30, MIRLT_SIDE_STALL; home 10 Dec run 2: four tail-low forward drives of 16-24 cm, none freed it)
                    # the drive away from its low end failed: a pivot first (a different wheel carries it, the body settles
                    # on another support), then the drive away again, then the other pivot; the side alternates each
                    # round. (A rock toward the low end was tried in the simulator and dropped: with its middle 2 cm in,
                    # 2.5 cm toward the drop was a fall in 4 of 4 seeds; recover_rock is kept, unused)
                    rest = [t_ for t_ in tries_ if t_ not in ("low_end", "pivot_left", "pivot_right")]
                    piv = ["pivot_left", "pivot_right"] if lf % 2 == 1 else ["pivot_right", "pivot_left"]
                    tries_ = [piv[0], "low_end", piv[1]] + rest
                    self.counts["tilt_alt_rounds"] = self.counts.get("tilt_alt_rounds", 0) + 1
                    # (home 10 Dec run 2: every low-end drive and pivot ended "plywood edge ... bottom": the raised nose
                    # reads a drop, and the escape past that guard (tilt_escape_cm, 6.4 cm of its own wheels' travel)
                    # was used up by wheels spinning in place) a longer escape each failed round, up to a body length
                    import observe as OB_
                    esc = min(TILT_ESCAPE_MAX_CM, OB_.tilt_escape_cm() + 4.75 * lf)
                    self.out(r, "set tilt_escape_cm %.1f" % esc)
                    r.escape_raised = esc
            if TILT_ROBOT_AWAY and r.__dict__.get("tilt_against_") is not None:
                tries_ = ["away_robot"] + list(tries_)    # (e25b, N6) tilted against a robot: away from it first
            if TILT_HEADING:
                self.tilt_heading_check(r, cam or own or p)   # (e28 b) its tilt against its heading, every round
            rc = dict(t0=self.t, tries=tries_, i=0, n=n_, inward=inward, back_in=back_in, trail=trail_ok,
                      scale=SR.recover_scale(n_) if HANG_GROW else 1.0,
                      t_ev=(rc or {}).get("t_ev", self.t))
            r.recover = rc
            self.event(r, "tilt recovery", "tilted %s at %.1f, %.1f (%.1f cm from the edge): tries %s (backing goes "
                       "inward: %s, by %s)" % ("%.1f deg" % self.tilt_dev(r) if self.tilt_dev(r) is not None else "",
                                               p[0], p[1], edge_dist(self.rect, *p), ", ".join(rc["tries"]),
                                               "yes" if back_in else "no", "camera and own pose" if cam else
                                               "its trail" if trail_ok else "nothing"))
        while rc["i"] < len(rc["tries"]):
            name = rc["tries"][rc["i"]]
            if HUNG_TRIES and rc["i"] >= 1 and not rc.get("side_small") and fw_before_e25(r.__dict__.get("fw")):
                le_ = self.low_end(r)
                if le_ is not None and abs(le_[0]) < TILT_PITCH_SHARE:
                    # (e28 b; tip_corner_6.5 on firmware 2026-11-05d: hung SIDE-low, its four 14 cm reverses each ran 3 s
                    # and none moved it, 25 s to level) a side-low hang is freed by working the low side's wheel: the
                    # tilt-ranked small try goes before the tries planned on its heading. Only on firmware before e25: from
                    # e25 the low-end drive and the tilt escape free it sooner (tip_corner_11.5 on e28: 10 s -> 31 s)
                    rc["side_small"] = True
                    if self.hung_small_try(r, rc):
                        return
            rc["i"] += 1
            r.__dict__["recover_why"] = None
            res = self.recover_move(r, name, p, h)
            if res == "hold":
                break
            if res is None:
                why_ = r.__dict__.get("recover_why")        # (e25, fix 10) why this try was skipped
                self.log("recovery", dict(t=round(self.t, 2), robot=r.name, n=rc["n"], attempt=name, result=(
                    "not safe from here: skipped" + (" (%s)" % why_ if why_ else ""))[:160],
                    x=round(p[0], 1), y=round(p[1], 1),
                                          tilt=self.tilt_dev(r) if self.tilt_dev(r) is not None else ""))
                continue
            return
        # nothing safe remains: hold, said (and asked when a person is there); tried again later. (e19, H6: never give
        # up, never still) one derived pause, then a new round with longer / wider moves
        if HUNG_TRIES and self.hung_small_try(r, rc):
            # (e28, 4; Nick 9 Dec: "it's okay if they fall"; the home edge is a step) no 'safe' try was left: one small
            # try anyway, ranked by its own tilt; then the brief pause and a new round
            rc["hold_until"] = self.t + self.still_pause(r)
            r.busy_until = self.t + 1.0
            return
        rc["hold_until"] = self.t + (self.still_pause(r) if HANG_GROW else self.RECOVER_RETRY_S)
        r.busy_until = self.t + 1.0
        self.counts["recover_holds"] = self.counts.get("recover_holds", 0) + 1
        self.log("recovery", dict(t=round(self.t, 2), robot=r.name, n=rc["n"], attempt="hold", result="nothing safe "
                                  "remains", x=round(p[0], 1), y=round(p[1], 1),
                                  tilt=self.tilt_dev(r) if self.tilt_dev(r) is not None else ""))
        if not r.stopped_hard:
            self.trophy_break(r, "tilted at the edge and no safe way out remains: holds (tries again in %.0f s)"
                              % (rc["hold_until"] - self.t))
        self.ask(r, "%s is tilted at the board's edge and could not back away safely. Please lift it back onto the "
                 "board, or say it is fine." % r.name, ("I moved it back", "Leave it"))

    HUNG_TRIES_ALL = (("forward", 1.0, 0.0), ("reverse", -1.0, 0.0), ("forward_left", 1.0, 1.0),
                      ("forward_right", 1.0, -1.0), ("reverse_left", -1.0, 1.0), ("reverse_right", -1.0, -1.0),
                      ("pivot_left", 0.0, 1.0), ("pivot_right", 0.0, -1.0))

    def own_sign(self, r, sign):
        """(e28 b; carry_edge seed 2: an out-and-back's BACK leg read as forward (the move's own rev flag is its out
        leg's), its camera line 180 deg off, and 'heading flipped' set its heading 174 deg wrong) Forward (+1) or back
        (-1) by its own track over the last half second against its own heading; the move's flag when it has not
        moved 0.3 cm (the camera's own noise is larger)."""
        h = [q for q in r.own_hist if r.own_hist and r.own_hist[-1][0] - q[0] <= 0.5]
        if len(h) < 2:
            return sign
        dx, dy = h[-1][1] - h[0][1], h[-1][2] - h[0][2]
        hr = math.radians(h[-1][3])
        pr = dx * math.cos(hr) + dy * math.sin(hr)
        return sign if abs(pr) < 0.3 else (1 if pr > 0 else -1)

    def tilt_heading_check(self, r, p):
        """(e28 b; carry_edge seeds 2 and 3: carried, its heading 60-120 deg wrong for minutes, hung at the edge, its
        'forward' try (planned on that heading, called inward) drove it along or over the edge) A robot hung within half
        its body plus the bumper's lip (and the camera's noise) of an edge has its LOW END toward that edge: its low end
        in its own frame (hung_low_end) and the edge's outward direction at its spot give the heading it must have. Its
        own heading more than TILT_HEADING_DEG from that: its heading is not known (head_unknown), so every try judged on
        that heading waits and the tilt decides alone (MIRLT_HEADING_UNKNOWN_SAFE). Returns the implied heading or None."""
        if p is None or r.own is None:
            return None
        sg = self.trust[r.name].cam_sd or 1.0
        if edge_dist(self.rect, *p) > BODY_HALF_LEN + BUMPER_LIP_CM + 2.45 * sg:
            return None
        le = self.hung_low_end(r)
        if le is None or le[2] <= 0.0:
            return None                           # no tilt reading (a cause alone says nothing about the side)
        e0 = edge_dist(self.rect, *p)
        reach = BODY_HALF_LEN + BUMPER_LIP_CM + 2.45 * sg
        outs = []
        if isinstance(self.rect, (tuple, list)) and len(self.rect) == 4:
            # (e28 b; tip_corner: hung over a CORNER, the nearest edge's normal is 45 deg from its low end) every edge
            # within reach, and the corner between two of them, is a direction its low end may point
            x0_, y0_, x1_, y1_ = self.rect
            for d_, a_ in ((p[0] - x0_, 180.0), (x1_ - p[0], 0.0), (p[1] - y0_, -90.0), (y1_ - p[1], 90.0)):
                if d_ <= reach:
                    outs.append(a_)
            if len(outs) == 2:
                outs.append(wrap180(outs[0] + wrap180(outs[1] - outs[0]) / 2.0))
        else:
            gx = edge_dist(self.rect, p[0] + 0.5, p[1]) - edge_dist(self.rect, p[0] - 0.5, p[1])
            gy = edge_dist(self.rect, p[0], p[1] + 0.5) - edge_dist(self.rect, p[0], p[1] - 0.5)
            if math.hypot(gx, gy) > 1e-6:
                outs.append(math.degrees(math.atan2(-gy, -gx)))
        if not outs:
            return None
        body = math.degrees(math.atan2(le[1], le[0]))
        imps = [wrap180(o_ - body) for o_ in outs]
        h_imp = min(imps, key=lambda h_: abs(wrap180(r.own[3] - h_)))   # doubted only when it fits NONE of them
        err = abs(wrap180(r.own[3] - h_imp))
        if err > TILT_HEADING_DEG and r.__dict__.get("head_unknown") is None:
            r.head_unknown = self.t
            self.counts["tilt_heading_doubts"] = self.counts.get("tilt_heading_doubts", 0) + 1
            self.event(r, "heading doubted", "hung %.1f cm from the edge with its low end at %.0f deg in its own frame: "
                       "its heading must be about %.0f, its own says %.0f (%.0f off): its heading is not known; the tilt "
                       "decides its tries" % (e0, body, h_imp, r.own[3], err))
        return h_imp

    def hung_tries_ranked(self, r):
        """(e28, 4) Every small try in r's OWN frame, ranked by its best guess of where the board is: the opposite of its
        low end (low_end: its own roll and pitch; no heading needed). A drive's score is how much its direction in the
        body frame (ahead, left; a line ONE_SIDE_CM to one side) points away from the low end; a pivot's is a small
        constant (it moves no wheel far, but it changes which wheels carry it), so it comes after the drives that point
        at the board and before the ones that point at the drop. No tilt reading: the order above."""
        le = self.hung_low_end(r)
        out = []
        for name, fwd, side in self.HUNG_TRIES_ALL:
            if fwd == 0.0:
                sc = 0.05
            else:
                L = BODY_HALF_LEN + BUMPER_LIP_CM
                ax, ay = fwd * L, side * SR.ONE_SIDE_CM
                n = math.hypot(ax, ay)
                sc = (-(le[0] * ax + le[1] * ay) / n) if le is not None else (0.5 if fwd > 0 else 0.4)
            out.append((sc, name, fwd, side))
        out.sort(key=lambda q: -q[0])
        return out

    def hung_low_end(self, r):
        """(e28 b; carry_edge seed 1: a forward drive tilted it 4.9 deg nose-low at the edge, the small try came 0.15 s
        later, low_end's mean over its last second was mostly level rows (under the standing limit: None) and the
        no-reading order sent it FORWARD, over the edge) Its low end for ranking the small tries: (1) low_end; (2) the
        mean of only its TILTED rows of the last second (over the standing limit: the spell it is in now); (3) what
        tilted it (tilt_cause): a forward drive put its nose over (low end ahead), a reverse its tail; (4) None. A
        pitch under the standing limit takes its fore-aft part from the cause too (hung_fore_aft)."""
        lim = SR.tilt_limits()["stand_tilt_deg"]
        cause = r.__dict__.get("tilt_cause")
        cs = 1.0 if cause == "forward" else -1.0 if cause == "reverse" else 0.0
        le = self.low_end(r)
        if le is not None:
            return self.hung_fore_aft(le, cs, lim)
        q = []
        for e in r.__dict__.get("tilt_rp", []):
            if self.t - e[0] <= 1.0:
                nu, ll = PITCH_NOSE_UP * e[2], ROLL_LEFT_LOW * e[1]
                if math.hypot(nu, ll) > lim:
                    q.append((nu, ll))
        if q:
            nu, ll = sum(v[0] for v in q) / len(q), sum(v[1] for v in q) / len(q)
            mag = math.hypot(nu, ll)
            if mag > lim:
                return self.hung_fore_aft((-nu / mag, ll / mag, mag), cs, lim)
        if cs:
            return (cs, 0.0, 0.0)
        return None

    @staticmethod
    def hung_fore_aft(le, cs, lim):
        """(e28 b; carry_edge seed 3: hung right-side low, pitch 0.2 deg, forward_left ranked over reverse_left by that
        0.2 deg, and it drove its low front corner over) A pitch under the standing-tilt limit does not say which END is
        low (the level jitter): the fore-aft part comes from what tilted it instead (a forward drive: its front is over,
        half the weight of a full reading), and with no cause it counts as neither."""
        a, l_, mag = le
        if abs(a) * mag >= lim:
            return le
        a = 0.5 * cs
        n = math.hypot(a, l_)
        return (a / n, l_ / n, mag) if n > 1e-9 else le

    def hung_small_try(self, r, rc):
        """(e28, 4; 5 Dec: Right hung side-low on the left side for 2 h 0 min with ONE move: its low-end drive skipped by
        TILT_PITCH_SHARE, every other try skipped as 'heading unknown') No 'safe' try is left: one small try anyway,
        in its own frame: the best-ranked try (hung_tries_ranked) that has not failed in this round, the tilt stop raised
        for that step as every recovery step. Its length: half the body plus the bumper's lip (the most a hung end can be
        over while its middle is on the board). A pivot turns PIVOT_DEG. Another robot's body in the way: the next try.
        Returns True when a try was sent."""
        if r.own is None or r.silent or r.move is not None:
            return False
        import observe as OB
        fm = r.__dict__.setdefault("fmem", OB.FailMemory())
        x, y, th = r.own[1], r.own[2], r.own[3]
        p = self.pos(r) or (x, y)
        tried = rc.setdefault("small_tried", [])
        ranked = self.hung_tries_ranked(r)
        order = [q for q in ranked if q[1] not in tried] + [q for q in ranked if q[1] in tried]
        L = BODY_HALF_LEN + BUMPER_LIP_CM
        hr = math.radians(th)
        for sc, name, fwd, side in order:
            if fwd == 0.0:
                if any(self.pos(o) is not None and math.dist(self.pos(o), p) < HARD_CC + 1.0 for o in self.others(r)):
                    continue
                h1 = wrap180(th + side * SR.PIVOT_DEG)
                tr = Traj.move(self.t + 0.2, p, th, side * SR.PIVOT_DEG, 0.0, 5.0, m0=self.margin0(r))
                lim, raise_to = self.tilt_raise(r)
                self.out(r, "set tilt_stop_deg %g" % raise_to)
                mv = self.recover_send(r, "small:" + name, p, th, side * SR.PIVOT_DEG, 0.0, tr)
                mv["restore_tilt"] = lim
            else:
                ax, ay = fwd * L, side * SR.ONE_SIDE_CM
                dx, dy = ax * math.cos(hr) - ay * math.sin(hr), ax * math.sin(hr) + ay * math.cos(hr)
                ex, ey = x + dx, y + dy
                hd = math.degrees(math.atan2(dy, dx)) if fwd > 0 else math.degrees(math.atan2(-dy, -dx))
                tr = Traj.move(self.t + 0.2, p, hd if fwd > 0 else wrap180(hd + 180.0), 0.0, math.hypot(dx, dy),
                               BACK_V, m0=self.margin0(r))
                if self.recover_blocked(r, tr):
                    continue
                lim, raise_to = self.tilt_raise(r)
                self.out(r, "set tilt_stop_deg %g" % raise_to)
                mv = self.recover_send_own(r, "small:" + name, (x, y), hd, (ex, ey), fwd < 0, tr, p)
                mv["restore_tilt"] = lim
            if name in tried:
                tried.remove(name)
            tried.append(name)
            self.counts["hung_small_tries"] = self.counts.get("hung_small_tries", 0) + 1
            self.log("recovery", dict(t=round(self.t, 2), robot=r.name, n=rc.get("n", 0), attempt="small:" + name,
                                      result="sent anyway (no 'safe' try left; ranked %.2f by its tilt)" % sc,
                                      x=round(p[0], 1), y=round(p[1], 1),
                                      tilt=self.tilt_dev(r) if self.tilt_dev(r) is not None else ""))
            return True
        return False

    def recover_send_own(self, r, name, a, h, end, rev, tr, p):
        """(e28, 4) A recovery drive given in the robot's OWN frame (its own pose a -> end, heading h of the line), so it
        needs no heading from the camera or the run."""
        if r.stopped_hard and (r.adj is None or r.adj["kind"] != "stop"):
            self.close_break(r)
        L = math.dist(a, end)
        mv = dict(kind="recover:" + name, cell=None, turn=0.0, L=L, v=BACK_V, t0=self.t, p0=p, h0=h, h1=h,
                  end=tr.end, phase="turn", n=r.n_moves + 1, drive_id=None, turn_id=None, t_drive=None,
                  adj_scale=1.0, rev=rev)
        mv["drive_id"] = self.send_step(r, "fs %%d D %.2f %.2f %.2f %.2f %.2f %.2f %d -" % (
            a[0], a[1], end[0], end[1], h, BACK_V, 1 if rev else 0))
        r.move, r.traj, r.mode = mv, tr, "move"
        r.n_moves += 1
        self.why_zero(r, "tilt recovery: " + name)
        self.counts["recover_tries"] = self.counts.get("recover_tries", 0) + 1
        self.pump(r)
        return mv

    def recover_move(self, r, name, p, h):
        """One try: sends it and returns True, or None when that try is not safe from here."""
        import observe as OB
        fm = r.__dict__.setdefault("fmem", OB.FailMemory())
        if name == "hold":
            return "hold"
        sc = float((r.recover or {}).get("scale", 1.0))          # (e19, H6) this round's growth
        since = (r.recover or {}).get("t0") if HANG_GROW else None   # (e19, H6) failures count from this round on
        def no(why):
            r.__dict__["recover_why"] = why          # (e25, fix 10) the reason goes into recovery.csv
            return None
        if name == "low_end":
            ok_, why_ = self.recover_low_end(r, p, h, sc, since, fm)
            return True if ok_ else no(why_)
        if name == "away_robot":
            ok_, why_ = self.recover_away_robot(r, p, h, sc, since, fm)
            return True if ok_ else no(why_)
        if name == "rock":
            return self.recover_rock(r, p, h, fm, since) or no("no tilt reading to rock by, or the same rock just failed")
        if HEADING_UNKNOWN_SAFE and r.__dict__.get("head_unknown") is not None and \
                not (SIDE_STALL and name.startswith("pivot") and r.__dict__.get("low_end_fails", 0) >= 1):
            # ((e30) after its drive away from its low end failed, a pivot (which does not depend on its heading) is
            # tried whatever its heading; before that, e25b's rule: no turn on the spot near an edge)
            # (e25b; carry_edge seed 4: a forward try on a heading 113 deg off after a hand turned it, the tilt stop
            # raised, and it went over) its heading is unknown since a far correction: only the drive judged in its own
            # frame (away from its low end) is tried; the others wait for its heading
            return no("its heading is unknown since a correction (a hand may have turned it): only the drive away from "
                      "its low end, judged in its own frame")
        if name.startswith("forward"):
            return self.recover_forward(r, name, p, h, sc, since, fm)
        if name.startswith("reverse"):
            if not r.recover.get("back_in"):
                return no("backing does not go inward by the camera and its own pose")
            le_ = self.low_end(r) if TILT_LOW_END else None
            if le_ is not None and le_[0] <= -TILT_PITCH_SHARE:
                return no("its own pitch says its tail is the low end: backing would drive it further over")
            hr = math.radians(h)
            ux, uy = math.cos(hr), math.sin(hr)
            side = {"reverse_left": 1.0, "reverse_right": -1.0}.get(name, 0.0)

            def end_of(L_):
                return p[0] - L_ * ux - side * SR.ONE_SIDE_CM * sc * uy, p[1] - L_ * uy + side * SR.ONE_SIDE_CM * sc * ux
            L = self.RECOVER_L * sc
            ex, ey = end_of(L)
            e0, e1 = edge_dist(self.rect, *p), edge_dist(self.rect, ex, ey)
            if e1 < EDGE_TURN_MIN + 0.5:
                # (e10, C4) near a corner the fixed length can leave it just short of turning room (the e09 hung-robot
                # case: freed 7.1 cm from a side, 7.7 needed, so it stood): up to RECOVER_EXTRA_CM further, the length
                # that ends furthest in
                for k in range(1, int(RECOVER_EXTRA_CM / 0.5) + 1):
                    q = end_of(self.RECOVER_L + 0.5 * k)
                    eq = edge_dist(self.rect, *q)
                    if eq > e1 + 0.05:
                        L, (ex, ey), e1 = self.RECOVER_L + 0.5 * k, q, eq
            # inward only: it ends further in, with its body on the board (not the general room check)
            if e1 < e0 + 1.0 or e1 < HALF + 1.0 + (r.bubble if r.lost else 0.0):
                return no("it would not end further in with its body on the board (%.1f cm from the edge now, %.1f "
                          "after)" % (e0, e1))
            if fm.same("recover:" + name, -1, L, p[0], p[1], since=since):
                return no("the same drive just failed here")
            tr = Traj.move(self.t + 0.2, p, wrap180(h + 180.0), 0.0, math.dist(p, (ex, ey)), BACK_V,
                           m0=self.margin0(r))
            if not self.recover_keepout_ok(r, tr, r.recover.get("t_ev")):
                return no("a keep-out is in the way")
            if self.recover_blocked(r, tr):
                return no("another robot is in the way")
            mv = self.recover_send(r, name, p, h, 0.0, math.dist(p, (ex, ey)), tr, rev=True, end=(ex, ey))
            return True
        if name.startswith("pivot"):
            sg = 1.0 if name == "pivot_left" else -1.0
            pdeg = SR.PIVOT_DEG * sc
            if fm.same("recover:" + name, 1, pdeg, p[0], p[1], since=since):
                return no("the same pivot just failed here")
            if any(math.dist(self.pos(o), p) < HARD_CC + 1.0 for o in self.R.values() if o is not r and
                   self.pos(o) is not None):
                return no("another robot is within a body of it")
            lim, raise_to = self.tilt_raise(r)
            self.out(r, "set tilt_stop_deg %g" % raise_to)
            tr = Traj.move(self.t + 0.2, p, h, sg * pdeg, 0.0, 5.0, m0=self.margin0(r))
            mv = self.recover_send(r, name, p, h, sg * pdeg, 0.0, tr)
            mv["restore_tilt"] = lim
            return True
        return None

    ROCK_CM = 2.5            # (e30) CHOSEN: the rock toward the low end before the drive away again (a quarter body).
                             # DOE: yes (against hang time and falls, with the hang's depth)

    def recover_rock(self, r, p, h, fm, since):
        """(e30, MIRLT_SIDE_STALL) A short drive TOWARD its low end (ROCK_CM), the tilt stop raised: it settles the body on
        a different support (the caster, the bumper's lip) so the next drive away from the low end grips. Home: a fall is
        a failure to count, not a danger (Nick 10 Dec), so this harder move is allowed after the drive away failed."""
        le = self.low_end(r)
        if le is None or abs(le[0]) < TILT_PITCH_SHARE:
            return None
        toward_fwd = le[0] > 0.0                  # nose low: forward is toward it
        if fm.same("recover:rock", 1 if toward_fwd else -1, self.ROCK_CM, p[0], p[1], since=since):
            return None
        hd = h if toward_fwd else wrap180(h + 180.0)
        ex, ey = p[0] + self.ROCK_CM * math.cos(math.radians(hd)), p[1] + self.ROCK_CM * math.sin(math.radians(hd))
        tr = Traj.move(self.t + 0.2, p, hd, 0.0, self.ROCK_CM, BACK_V, m0=self.margin0(r))
        lim, raise_to = self.tilt_raise(r)
        self.out(r, "set tilt_stop_deg %g" % raise_to)
        mv = self.recover_send(r, "rock", p, h, 0.0, self.ROCK_CM, tr, rev=not toward_fwd, end=(ex, ey))
        mv["restore_tilt"] = lim
        self.counts["tilt_rocks"] = self.counts.get("tilt_rocks", 0) + 1
        self.event(r, "tilt recovery", "its drive away from its low end did not free it: a %.1f cm rock %s, toward its "
                   "low end, then the drive away again" % (self.ROCK_CM, "forward" if toward_fwd else "backward"))
        return True

    def recover_forward(self, r, name, p, h, sc, since, fm):
        """(e19, audit H6: "a robot that BACKED over the edge has no way out") A forward try: straight ahead, or a
        line ONE_SIDE_CM x the round's growth to one side (one wheel works harder), only when it ends further in with
        its body on the board, and with the tilt stop raised to the tilt now + RECOVER_TILT_MARGIN_DEG for that step
        only (as the pivot: the firmware refuses a forward step only while the tilt is over its stop). Returns True
        when sent, None when not safe from here."""
        hr = math.radians(h)
        ux, uy = math.cos(hr), math.sin(hr)
        side = {"forward_left": 1.0, "forward_right": -1.0}.get(name, 0.0)
        L = self.RECOVER_L * sc
        ex, ey = p[0] + L * ux - side * SR.ONE_SIDE_CM * sc * uy, p[1] + L * uy + side * SR.ONE_SIDE_CM * sc * ux
        e0, e1 = edge_dist(self.rect, *p), edge_dist(self.rect, ex, ey)
        def no(why):
            r.__dict__["recover_why"] = why
            return None
        le_ = self.low_end(r) if TILT_LOW_END else None
        if le_ is not None and le_[0] >= TILT_PITCH_SHARE:
            return no("its own pitch says its nose is the low end: forward would drive it further over")
        harder = SIDE_STALL and r.__dict__.get("low_end_fails", 0) >= 1
        if e1 < e0 + 1.0 or (e1 < HALF + 1.0 + (r.bubble if r.lost else 0.0) and not harder):
            # ((e30) after a failed low-end drive a forward try that ends further in is taken even when its body would
            # not yet be wholly on the board: the next round goes on from there)
            return no("it would not end further in with its body on the board (%.1f cm from the edge now, %.1f after)"
                      % (e0, e1))
        if fm.same("recover:" + name, 1, L, p[0], p[1], since=since):
            return no("the same drive just failed here")
        hd = math.degrees(math.atan2(ey - p[1], ex - p[0]))
        tr = Traj.move(self.t + 0.2, p, hd, 0.0, math.dist(p, (ex, ey)), BACK_V, m0=self.margin0(r))
        if not self.recover_keepout_ok(r, tr, (r.recover or {}).get("t_ev"),
                                       floor_fwd=bool(HUNG_OWN_SENSORS and self.floor_side(r, True))):
            return no("a keep-out is in the way")
        if self.recover_blocked(r, tr):
            return no("another robot is in the way")
        lim, raise_to = self.tilt_raise(r)
        self.out(r, "set tilt_stop_deg %g" % raise_to)
        mv = self.recover_send(r, name, p, h, 0.0, math.dist(p, (ex, ey)), tr, rev=False, end=(ex, ey))
        mv["restore_tilt"] = lim
        return True

    def recover_send(self, r, name, p, h, turn, L, tr, rev=False, end=None):
        if r.stopped_hard and (r.adj is None or r.adj["kind"] != "stop"):
            self.close_break(r)
        h1 = wrap180(h + turn)
        mv = dict(kind="recover:" + name, cell=None, turn=turn, L=L, v=BACK_V, t0=self.t, p0=p, h0=h, h1=h1,
                  end=end or tr.end, phase="turn", n=r.n_moves + 1, drive_id=None, turn_id=None, t_drive=None,
                  adj_scale=1.0, rev=rev)
        if abs(turn) >= 3.0:
            mv["turn_id"] = self.send_step(r, "fs %%d T %.2f -" % h1)
        if L > 0:
            ex, ey = end or tr.end
            mv["drive_id"] = self.send_step(r, "fs %%d D %.2f %.2f %.2f %.2f %.2f %.2f %d -" % (
                p[0], p[1], ex, ey, h1, BACK_V, 1 if rev else 0))
        r.move, r.traj, r.mode = mv, tr, "move"
        r.n_moves += 1
        self.why_zero(r, "tilt recovery: " + name)
        self.counts["recover_tries"] = self.counts.get("recover_tries", 0) + 1
        self.pump(r)
        return mv

    def recover_result(self, r, mv, state, info):
        import observe as OB
        rc = r.__dict__.get("recover") or {}
        out = mv.get("outcome") or {}
        moved = state == "done" and out.get("verdict", "moved") == "moved"
        p = self.pos(r) or mv["p0"]
        self.log("recovery", dict(t=round(self.t, 2), robot=r.name, n=rc.get("n", 0), attempt=mv["kind"][8:],
                                  result=("moved" if moved else "did not move: %s" % (out.get("words") or info))[:120],
                                  x=round(p[0], 1), y=round(p[1], 1),
                                  tilt=self.tilt_dev(r) if self.tilt_dev(r) is not None else ""))
        if not moved:
            fm = r.__dict__.setdefault("fmem", OB.FailMemory())
            fm.add(self.t, mv["kind"], -1 if mv.get("rev") else 1, mv["L"] or abs(mv["turn"]), mv["p0"][0],
                   mv["p0"][1])
            return
        dev = self.tilt_dev(r)
        if mv.get("rev") and (dev is None or dev <= SR.tilt_limits()["stand_tilt_deg"]):
            self.recovered(r, "backed off inward (%s)" % mv["kind"][8:])
        elif str(mv["kind"]).startswith("recover:forward") and (dev is None or
                                                                 dev <= SR.tilt_limits()["stand_tilt_deg"]):
            self.recovered(r, "drove forward inward (%s)" % mv["kind"][8:])     # (e19, H6)
        elif mv["kind"] == "recover:low_end" and (dev is None or dev <= SR.tilt_limits()["stand_tilt_deg"]):
            self.recovered(r, "drove %s, away from its low end" % ("backward" if mv.get("rev") else "forward"))

    def recovered(self, r, how):
        r.tilted = False
        r.recover = None
        r.tilt_against_ = None
        if r.__dict__.get("escape_raised"):
            import observe as OB_
            self.out(r, "set tilt_escape_cm %.1f" % OB_.tilt_escape_cm())   # (e30) level: back to the derived escape
            r.escape_raised = None
        r.low_end_fails = 0
        self.counts["recovered"] = self.counts.get("recovered", 0) + 1
        self.event(r, "tilt recovered", "level again: %s" % how)
        self.log("recovery", dict(t=round(self.t, 2), robot=r.name, n=0, attempt="level", result=how,
                                  x=round(self.pos(r)[0], 1) if self.pos(r) else "",
                                  y=round(self.pos(r)[1], 1) if self.pos(r) else "", tilt=self.tilt_dev(r) or ""))

    # -- (e08, A2) sure / unsure near an edge ------------------------------------------------------------------------
    UNSURE_RECHECK_S = 2.0
    PERSON_SAYS_S = 60.0     # a person's answer stands this long at that spot (3 cm). Chosen; no DOE

    def attended_live(self):
        """(e16, 8d; home 08:4x: "Is it near the edge?" asked 5 times with nobody there) Attended, and nobody has left a
        question unanswered for ASK_WAIT_S: else the run decides by itself, as an unattended run does
        (MIRLT_ASK_UNATTENDED=1: as before). An answer makes it attended again."""
        if not self.attended or SELF_RESCUE:
            return False              # (e22, 1) nothing waits for a person's answer: questions are notes
        if ASK_UNATTENDED:
            return True
        return not self.__dict__.get("nobody_answers")

    def question_watch(self, r):
        """(e16, 8d) A question open longer than ASK_WAIT_S with no answer: nobody is watching. Said once, closed, and
        the run decides by itself from then on (until a person answers a question)."""
        q = r.__dict__.get("question")
        if not q or ASK_UNATTENDED or self.__dict__.get("nobody_answers"):
            return
        if self.t - r.__dict__.get("question_t", self.t) >= ASK_WAIT_S:
            self.nobody_answers = True
            self.counts["unanswered"] = self.counts.get("unanswered", 0) + 1
            self.event(r, "nobody answered", "no answer in %.0f s: the run decides by itself (as unattended) from now "
                       "on; an answer to a later question makes it ask again" % ASK_WAIT_S)
            self.close_question(r, "nobody answered: the run decided by itself")

    def ask(self, r, text, choices):
        """A question for a person: Mission Control's question card when the run is attended, else said and logged."""
        open_q = r.__dict__.get("question")
        if open_q is not None:
            return open_q
        if not self.attended_live():
            self.event(r, "decides by itself", "(not asked: nobody is answering) " + text)
            return None
        self.counts["questions"] = self.counts.get("questions", 0) + 1
        qid = None
        if self.attended and self.asks is not None:
            qid = self.asks.ask(r.name, text, choices)
        self.event(r, "question", ("asked: " if qid else "(not attended: logged only) ") + text)
        r.question = qid or "logged"
        r.question_t = self.t
        return r.question

    def answered(self, r):
        q = r.__dict__.get("question")
        if not q or q == "logged" or self.asks is None:
            return None
        a = self.asks.answer(q)
        if a is not None:
            r.question = None
            self.nobody_answers = False          # (e16, 8d) someone is there again
            self.event(r, "answer", "the person answered: %s" % a)
        return a

    def close_question(self, r, why):
        q = r.__dict__.get("question")
        if q and q != "logged" and self.asks is not None:
            self.asks.close(q, why)
        r.question = None

    def edge_watch(self, r):
        """(e08, A2) Every half second: is the software sure where r is relative to the edge? Logged on every change
        (edge_judgement.csv). Unsure (near an edge, and the camera is stale or its own pose disagrees with it): with a
        person there it is held and asked; alone it moves inward only along a direction both the camera and its own
        pose call inward, or holds; it never guesses outward."""
        if r.mode not in ("idle", "move") or getattr(r, "held", None) or getattr(r, "tilted", False):
            return
        p = self.pos(r)
        if SELF_RESCUE and r.lost is not None and r.__dict__.get("unsure") is not None:
            # (e22, 1; harsh seed 3: a robot unsure at an edge, then lost, stood 1,342 s: the edge judgement stops while
            # it is lost, so "unsure" never cleared and its hold took every tick before the lost robot's own stages)
            r.unsure = None
            self.counts["unsure_cleared_lost"] = self.counts.get("unsure_cleared_lost", 0) + 1
            self.log("edge_judgement", dict(t=round(self.t, 2), robot=r.name, state="lost", why="lost: its blind "
                                            "stages decide", margin_cm="", need_cm="", unc_cm="", disagree_cm="",
                                            cam_fresh=0, x=round(p[0], 1) if p else "", y=round(p[1], 1) if p else ""))
        if p is None or r.lost is not None:
            return
        pf = r.__dict__.get("pfuse")
        dis = pf.disagree_cm if pf is not None else 0.0
        need = self.turn_need(r)
        margin = edge_dist(self.rect, *p) - need
        said = r.__dict__.get("person_says")
        if said and self.t - said[1] < self.PERSON_SAYS_S and math.dist(said[2], p) < 3.0:
            j = dict(state="clear" if said[0] == "clear" else "sure_near", why="a person said so %.0f s ago" % (
                self.t - said[1]))
        else:
            j = SR.edge_judgement(margin, self.fresh(r), dis, tol=self.noise_gate(SR.SURE_TOL_CM))
        st = r.__dict__.get("edge_state")
        if j["state"] != st:
            r.edge_state = j["state"]
            self.log("edge_judgement", dict(t=round(self.t, 2), robot=r.name, state=j["state"], why=j["why"],
                                            margin_cm=round(margin, 2), need_cm=round(need, 2),
                                            unc_cm=round(self.unc(r), 2), disagree_cm=round(dis, 2),
                                            cam_fresh=int(self.fresh(r)), x=round(p[0], 1), y=round(p[1], 1)))
            self.counts.setdefault("judgements", {})
            self.counts["judgements"][j["state"]] = self.counts["judgements"].get(j["state"], 0) + 1
            if st == "unsure":
                self.close_question(r, "settled by the evidence: %s" % j["why"])
                r.unsure = None
                if r.stopped_hard and (r.adj is None or r.adj["kind"] != "stop"):
                    self.close_break(r)
        if j["state"] != "unsure":
            return
        if r.__dict__.get("unsure") is None:
            r.unsure = dict(t=self.t, why=j["why"], tried=0)
            self.event(r, "unsure near an edge", j["why"])
            mv = r.move
            # a move that ends further from the edges than it starts (a back-off, a reverse, an escape, its own inward
            # step) is never interrupted; one heading outward is stopped
            # (e10, run 2 incident a) "ends further in" by where it really goes, not by the plan's end (Right's planned
            # end was 32 cm in; it was heading for the edge)
            end_now = self.predicted_end(r) if mv is not None else None
            if r.mode == "move" and mv is not None and not str(mv["kind"]).startswith(("unsure", "recover")) and \
                    edge_dist(self.rect, *end_now) <= edge_dist(self.rect, *p) + 0.5:
                room_ = None
                if OFFPLAN_STEER and mv.get("curve") and mv.get("t_drive") is not None and mv["phase"] == "drive":
                    # (e34) the disagreement matters only if the rest, driven from where it really is (both spots,
                    # its bubble, its stopping distance), could break the edge rule: else it steers on
                    c_, e_, _ = self.course(r)
                    ok_, room_, _ = self.steer_room(r, p, c_ if e_ is not None else self.heading(r))
                    room_ = room_ if ok_ else None
                if room_ is not None:
                    self.counts["unsure_steered"] = self.counts.get("unsure_steered", 0) + 1
                    self.event(r, "unsure near an edge", "steered on: its pieces from where it really is keep "
                               "%.1f cm of room to the edge rule" % room_)
                else:
                    self.halt(r, "unsure near an edge")
                    self.end_move(r)
            if self.attended_live():
                self.ask(r, "%s may be near the board's edge (%s). Is it near the edge?" % (r.name, j["why"]),
                         ("It is near the edge", "It is clear of the edge"))
            else:
                self.want_picture(r, "unsure near an edge (%s)" % j["why"])     # (e09, B4: Nick 7 Nov)
        a = self.answered(r)
        if a is not None:
            r.person_says = ("clear" if "clear" in a.lower() else "near", self.t, p)
        self.question_watch(r)                   # (e16, 8d)

    def unsure_step(self, r):
        """An idle robot that is unsure near an edge and alone: one short move that goes inward by BOTH the camera and
        its own pose (backwards first: it came from there), else it holds and checks again."""
        u = r.unsure
        self.question_watch(r)                          # (e16, 8d) nobody answering: it decides by itself
        if self.attended_live():
            r.busy_until = self.t + self.UNSURE_RECHECK_S
            if not r.stopped_hard:
                self.trophy_break(r, "unsure near an edge: held while a person is asked")
            return
        own = (r.own[1], r.own[2]) if r.own is not None else None
        cam = (r.cam[1], r.cam[2]) if (r.cam is not None and self.fresh(r) and self.camera_proven) else None
        p, h = self.pos(r), self.heading(r)
        if HEADING_CONFIRM and r.__dict__.get("hd_confirm") is not None and p is not None and any(
                math.dist(self.pos(o), p) < PLAN_CC + 6.0 for o in self.R.values()
                if o is not r and self.pos(o) is not None and o.mode != "gone"):
            # (e17, 2; 08:48) its heading is in doubt and a robot is near: no heading-dependent step (the reverse
            # that went toward Right); it holds and checks again
            r.busy_until = self.t + self.UNSURE_RECHECK_S
            self.counts["unsure_heading_doubt_holds"] = self.counts.get("unsure_heading_doubt_holds", 0) + 1
            if not r.stopped_hard:
                self.trophy_break(r, "unsure near an edge with its heading in doubt and a robot near: holds")
            return
        for rev in (True, False):
            if not self.inward_ok(own, cam, h, rev, r):
                continue
            L = 6.0
            tr = Traj.move(self.t + 0.2, p, wrap180(h + 180.0) if rev else h, 0.0, L, BACK_V, m0=self.margin0(r))
            if edge_dist(self.rect, *tr.end) <= edge_dist(self.rect, *p) + 1.0 or not self.keepout_ok(r, tr):
                continue
            if any(clearance_profile(tr, o.traj, now=self.t)[-1] < REFLEX_CC for o in self.others(r)):
                continue
            mv = dict(kind="unsure: inward", cell=None, turn=0.0, L=L, v=BACK_V, t0=self.t, p0=p, h0=h, h1=h,
                      end=tr.end, phase="turn", n=r.n_moves + 1, drive_id=None, turn_id=None, t_drive=None,
                      adj_scale=1.0, rev=rev)
            mv["drive_id"] = self.send_step(r, "fs %%d D %.2f %.2f %.2f %.2f %.2f %.2f %d -" % (
                p[0], p[1], tr.end[0], tr.end[1], h, BACK_V, 1 if rev else 0))
            r.move, r.traj, r.mode = mv, tr, "move"
            r.n_moves += 1
            u["tried"] += 1
            self.counts["unsure_inward"] = self.counts.get("unsure_inward", 0) + 1
            self.event(r, "unsure near an edge", "moves %.0f cm %s: inward by the camera and its own pose" % (
                L, "back" if rev else "forward"))
            self.pump(r)
            return
        if EDGE_BACKOUT:
            res_t = self.track_backout(r)       # (e16, 7/8d) back along its own track: ground it has proven
            if res_t is not None:
                u["tried"] += 1
                self.stopturn_move(r, res_t)
                return
        r.busy_until = self.t + self.UNSURE_RECHECK_S
        self.counts["unsure_holds"] = self.counts.get("unsure_holds", 0) + 1
        if not r.stopped_hard:
            self.trophy_break(r, "unsure near an edge and no direction both the camera and its own pose call inward: "
                                 "holds and checks again")

    # -- (e08, A7) held robots: never out of the run --------------------------------------------------------------
    def hold_robot(self, r, kind, why):
        """A robot that is silent for long, or whose heading is not known: held as an obstacle where the camera sees it,
        checked again every safety_rules.CHECK_EVERY_S, rejoins when the camera and its own pose agree again."""
        if getattr(r, "held", None) and r.held["kind"] == kind:
            return
        p = self.pos(r)
        r.held = dict(kind=kind, why=why, t=self.t, check=self.t + 1.0, agree_since=None, n=0)
        if r.move is not None:
            self.halt(r, "held: " + why)
            self.end_move(r)
        if p is not None:
            r.traj = Traj.stand(self.t, *p, m=self.margin0(r) + 1.0)
        self.counts["held"] = self.counts.get("held", 0) + 1
        self.event(r, "held", "%s: held as an obstacle where the camera sees it, checked again every %.0f s; it "
                   "rejoins when the camera and its own pose agree" % (why, SR.CHECK_EVERY_S))

    def held_check(self, r):
        hd = r.held
        t = self.t
        if r.cam is not None and self.fresh(r):
            r.traj = Traj.stand(t, r.cam[1], r.cam[2], m=self.margin0(r) + 1.0)
        heard = r.heard is not None and t - r.heard < 2.0 and not r.silent
        fresh = r.cam is not None and self.fresh(r)
        pf = r.__dict__.get("pfuse")
        agree = heard and fresh and r.own is not None and t - r.own[0] < 1.0 and \
            (pf is None or pf.disagree_cm <= SR.SURE_TOL_CM)
        if hd["kind"] == "heading":
            if r.move is not None:
                return
            if agree and hd.get("heading_ok"):
                return self.rejoin(r, "its heading measured by a %.0f cm nudge the camera saw" % hd["nudged"])
            if t < hd["check"]:
                return
            hd["check"] = t + SR.CHECK_EVERY_S
            hd["n"] += 1
            if not (heard and fresh):
                self.log("held", dict(t=round(t, 2), robot=r.name, kind="heading", check=hd["n"], result="not heard"
                                      " or not seen"))
                return
            return self.heading_nudge(r)
        # silent
        if not agree:
            hd["agree_since"] = None
            if heard and fresh and r.own is not None and pf is not None and pf.disagree_cm > SR.SURE_TOL_CM and \
                    t >= hd["check"]:
                hd["check"] = t + 5.0
                if self.out(r, "fpose %.2f %.2f %.2f 1.0 3.0" % (r.cam[1], r.cam[2], self.heading(r))) or \
                        not POSE_REFUSAL_HONOURED:
                    self.event(r, "held", "heard again; its own pose %.1f cm off the camera's: re-seeded from the "
                               "camera" % pf.disagree_cm)
            elif t >= hd["check"]:
                hd["check"] = t + SR.CHECK_EVERY_S
                hd["n"] += 1
                self.log("held", dict(t=round(t, 2), robot=r.name, kind=hd["kind"], check=hd["n"],
                                      result="heard" if heard else "still silent"))
                if heard:
                    self.out(r, "status")
            return
        if hd["agree_since"] is None:
            hd["agree_since"] = t
        if t - hd["agree_since"] >= SR.AGREE_FOR_S:
            self.rejoin(r, "heard again; camera and its own pose agree for %.0f s" % SR.AGREE_FOR_S)

    def rejoin(self, r, why):
        hd = r.held
        r.held = None
        r.mode = "idle"
        r.busy_until = self.t + 0.5
        self.counts["rejoined"] = self.counts.get("rejoined", 0) + 1
        self.log("held", dict(t=round(self.t, 2), robot=r.name, kind=hd["kind"] if hd else "", check="",
                              result="rejoined after %.0f s: %s" % (self.t - (hd["t"] if hd else self.t), why)))
        self.event(r, "rejoined", "%s (held %.0f s)" % (why, self.t - (hd["t"] if hd else self.t)))

    def heading_nudge(self, r):
        """A held robot whose heading is not known (its heading crawl failed): a 6 cm nudge the camera watches, only
        where 6 cm in ANY direction keeps the derived clearance (the heading is not known)."""
        import observe as OB
        p = (r.cam[1], r.cam[2])
        need = self.need_cm(r, BACK_V, True) + OB.NUDGE_CM
        if edge_dist(self.rect, *p) < need or any(math.dist(self.pos(o), p) < PLAN_CC + OB.NUDGE_CM
                                                  for o in self.R.values() if o is not r and self.pos(o) is not None):
            self.log("held", dict(t=round(self.t, 2), robot=r.name, kind="heading", check=r.held["n"],
                                  result="no room for a nudge in every direction here (%.0f cm from the edge)"
                                  % edge_dist(self.rect, *p)))
            return
        h = self.heading(r)
        tr = Traj.move(self.t + 0.2, p, h, 0.0, OB.NUDGE_CM, BACK_V, m0=self.margin0(r) + OB.NUDGE_CM)
        mv = dict(kind="nudge", cell=None, turn=0.0, L=OB.NUDGE_CM, v=BACK_V, t0=self.t, p0=p, h0=h, h1=h,
                  end=tr.end, phase="turn", n=r.n_moves + 1, drive_id=None, turn_id=None, t_drive=None,
                  adj_scale=1.0, rev=False, cam0=(r.cam[1], r.cam[2], h))
        mv["drive_id"] = self.send_step(r, "fs %%d D %.2f %.2f %.2f %.2f %.2f %.2f 0 -" % (
            p[0], p[1], tr.end[0], tr.end[1], h, BACK_V))
        r.move, r.traj = mv, tr
        r.n_moves += 1
        self.pump(r)

    def nudge_over(self, r, mv, state):
        """The heading nudge ended: the camera's motion direction is the heading (observe.heading_offset); fpose."""
        import observe as OB
        r.move = None
        for st in r.steps.values():
            if st["status"] in ("queued_local", "sent", "acked", "started"):
                st["status"] = "dropped"
        if r.cam is None or not self.fresh(r):
            return
        res = OB.heading_offset(mv["cam0"], (r.cam[1], r.cam[2], mv["cam0"][2]))
        self.log("held", dict(t=round(self.t, 2), robot=r.name, kind="heading", check=r.held["n"] if r.held else "",
                              result="nudge %s: %s" % (state, "camera saw %.1f cm" % res[2] if res else
                                                       "the camera saw under 3 cm")))
        if res is None:
            return
        snapped, raw, moved = res
        h = wrap180(mv["cam0"][2] + raw)
        self.out(r, "fpose %.2f %.2f %.2f 1.0 3.0" % (r.cam[1], r.cam[2], h))
        if self.refused_now(r):
            return                              # (e25b, F3) refused onto another body: its own pose is not overwritten
        r.own = (self.t, r.cam[1], r.cam[2], h) + tuple((r.own or (0, 0, 0, 0, "idle", 0))[4:])
        if r.held is not None:
            r.held["heading_ok"] = True
            r.held["nudged"] = moved
        self.event(r, "heading found", "a %.0f cm nudge: the camera saw it go towards %.0f deg (its own idea was %.0f):"
                   " its heading set" % (moved, h, mv["cam0"][2]))

    # -- (e08, A5) heading watch ----------------------------------------------------------------------------------
    def heading_check(self, r, x, y):
        """The robot's OWN heading checked against the direction the camera sees it drive, on every straight stretch
        (observe.HeadingWatch, run_plan's watch): two disagreeing checks in a row re-set its heading (fpose) from the
        motion. Heading lost after a restart or a sleep was seen 5 times (7 Nov audit)."""
        import observe as OB
        if not self.heading_watch or r.own is None:
            return
        w = r.__dict__.setdefault("hwatch", OB.HeadingWatch())
        mv = r.move
        sign = 0
        if mv is not None and mv["phase"] == "drive" and r.lost is None and (not mv.get("curve") or
                                                                              abs(mv.get("k", 0.0)) < 1e-3):
            sign = -1 if mv.get("rev") else 1
            if MOTION_SIGN_OWN:
                sign = self.own_sign(r, sign)        # (e28 b) the leg it is on now, by its own track
        ev = w.feed(self.t, (x, y, r.own[3]), r.own[3], sign)
        if not ev:
            return
        self.counts.setdefault("heading", {})
        self.counts["heading"][ev["kind"]] = self.counts["heading"].get(ev["kind"], 0) + 1
        if ev["kind"] == "heading_ok":
            return
        self.log("heading", dict(t=round(self.t, 2), robot=r.name, **{k: v for k, v in ev.items()}))
        if ev["kind"] == "heading_relearned":
            h = wrap180(r.own[3] + ev["new_deg"])
            r.hwatch = OB.HeadingWatch()
            self.out(r, "fpose %.2f %.2f %.2f 1.0 3.0" % (x, y, h))
            self.event(r, "heading re-set", "twice in a row it drove %.0f deg off its own heading (camera): its heading "
                       "set to %.0f" % (ev["err_deg"], h))
            if HEADING_CONFIRM:     # (e17, 2) the next move waits for a camera-confirmed heading
                r.hd_confirm = dict(t=self.t, why="heading re-set (%.0f deg)" % ev["err_deg"], tries=0, stage=None)
            if r.move is not None:
                self.halt(r, "heading re-set")
                self.end_move(r)

    # -- trophy breaks (full stops) ----------------------------------------------------------------------------
    def trophy_break(self, r, why):
        self.counts["breaks"] += 1
        r.stopped_hard = dict(t=self.t, why=why)
        self.why_zero(r, "trophy break: " + why)
        self.event(r, "trophy break", why)

    def close_break(self, r):
        b = r.stopped_hard
        if b:
            self.log("breaks", dict(t=round(b["t"], 2), robot=r.name, why=b["why"], dur_s=round(self.t - b["t"], 2)))
        r.stopped_hard = None

    # -- the reflex --------------------------------------------------------------------------------------------
    def motion(self, r, scale=None, steer=None):
        """(p, u, v, rem): where it is now (camera, moved on by the fix's age), unit direction, speed, cm left."""
        p = self.pos(r)
        mv = r.move
        if p is None or mv is None or mv["phase"] != "drive" or r.lost_hold:
            return p, (0.0, 0.0), 0.0, 0.0
        if r.own is not None and (r.own[4] != "drive" or self.t - r.own[0] > 0.6):
            return p, (0.0, 0.0), 0.0, 0.0
        end = steer if steer is not None else mv["end"]
        dx, dy = end[0] - p[0], end[1] - p[1]
        rem = math.hypot(dx, dy)
        if rem < 0.5:
            return p, (0.0, 0.0), 0.0, 0.0
        u = (dx / rem, dy / rem)
        v = mv["v"] * (r.scale if scale is None else scale)
        if r.cam and r.lost is None and not getattr(r, "pc_proj", False):   # (11-05c) a projected pos is now already
            age = max(0.0, self.t - r.cam[0])
            adv = min(rem, v * age)
            p = (p[0] + u[0] * adv, p[1] + u[1] * adv)
            rem -= adv
        return p, u, v, rem

    @staticmethod
    def path(m, H=REFLEX_H_S, dt=REFLEX_STEP_S):
        p, u, v, rem = m
        ts = np.arange(0.0, H + 1e-9, dt)
        s = np.minimum(v * ts, rem)
        return np.stack([p[0] + u[0] * s, p[1] + u[1] * s], axis=1), ts

    def pair_min(self, ma, mb):
        """Closest predicted distance and when; a pair that is not closing in (its closest is now, or within 0.3 cm
        of now) comes back as +inf: moving apart is the cure, never a reason to stop."""
        pa, ts = (ma, np.arange(0.0, REFLEX_H_S + 1e-9, REFLEX_STEP_S)) if isinstance(ma, np.ndarray) else self.path(ma)
        pb = mb if isinstance(mb, np.ndarray) else self.path(mb)[0]
        d = np.hypot(pa[:, 0] - pb[:, 0], pa[:, 1] - pb[:, 1])
        k = int(np.argmin(d))
        if d[k] >= d[0] - 0.3:
            return float("inf"), float(ts[k])
        return float(d[k]), float(ts[k])

    def pred(self, o):
        """(11-05d) A robot's predicted motion: a curve robot's positions over REFLEX_H_S, else the motion tuple."""
        return self.curve_pts(o)[0] if (o.curve and (o.move is None or o.move.get("curve"))) else self.motion(o)

    def need(self, a, b):
        if SHAPE and SHAPE_PLAN and (a.lost or b.lost):
            # (e21, 3) each lost robot's error shape: its reach toward the other one, not its largest reach
            pa, pb = self.pos(a), self.pos(b)
            if pa is not None and pb is not None and math.dist(pa, pb) > 1e-6:
                d = math.dist(pa, pb)
                ux, uy = (pb[0] - pa[0]) / d, (pb[1] - pa[1]) / d
                ra = max(0.0, a.shape.support(ux, uy)) if a.lost else 0.0
                rb = max(0.0, b.shape.support(-ux, -uy)) if b.lost else 0.0
                if SLIP_WATCH:                   # (e28, 1) a lost robot the camera keeps seeing: small, checked twice
                    ra = min(ra, self.reflex_bubble(a)) if a.lost else ra
                    rb = min(rb, self.reflex_bubble(b)) if b.lost else rb
                return REFLEX_CC + ra + rb + self.pinned_extra(a) + self.pinned_extra(b)
        return REFLEX_CC + self.reflex_bubble(a) + self.reflex_bubble(b) + \
            self.pinned_extra(a) + self.pinned_extra(b)          # (e16, 8b) a pinned robot's doubt

    def reflex_bubble(self, r):
        """A lost robot's bubble as the others' reflex counts it. (e28, 1; 5 Dec: Center's 97 cm bubble round a belief
        off the board froze Left and Right for 36 min while the camera saw Center standing still at the left side) A
        lost robot the camera keeps seeing at one spot (seen_spot) is checked TWICE, each time small: at its belief with
        the camera's own reach (REACQUIRE_MAX_CM), and standing at that spot (worst_for). MIRLT_SLIP_WATCH=off: its whole
        bubble, as e26d."""
        if r.lost is None:
            return 0.0
        if SLIP_WATCH and self.slipping(r):
            return min(r.bubble, 2.45 * (self.trust[r.name].cam_sd or 1.0))   # slipping in place where the camera had it
        if SLIP_WATCH and self.seen_spot(r) is not None:
            return min(r.bubble, REACQUIRE_MAX_CM)
        return r.bubble

    def worst_for(self, r, mr, skip=(), hedge=True):
        """The worst predicted (gap - need) of r's motion mr against everyone else's: each other robot both as
        commanded and standing where the camera has it (a robot that stopped answering, a stop not yet reported)."""
        worst, who, tmin = float("inf"), None, None
        for o in self.R.values():
            if o is r or o.name in skip or self.pos(o) is None or o.mode in ("gone",):
                continue
            mo = self.pred(o)
            d, tm = self.pair_min(mr, mo)
            if hedge and self.moving(o):
                d2, tm2 = self.pair_min(mr, (self.pos(o), (0.0, 0.0), 0.0, 0.0))
                if d2 < d:
                    d, tm = d2, tm2
            if SLIP_WATCH and o.lost is not None:
                sp_ = self.seen_spot(o)               # (e28, 1) where the camera keeps seeing it: standing there too
                if sp_ is not None:
                    d3, tm3 = self.pair_min(mr, (sp_, (0.0, 0.0), 0.0, 0.0))
                    if d3 < d:
                        d, tm = d3, tm3
            g = d - self.need(r, o)
            if g < worst:
                worst, who, tmin = g, o, tm
        return worst, who, tmin

    def reflex(self):
        movers = [r for r in self.R.values() if r.mode in ("move", "parking") and r.move is not None]
        if not movers:
            return
        seen = set()
        for r in sorted(movers, key=lambda q: -self.prio(q)):     # lowest priority first ((e18, 4) the lost first)
            if r.adj is not None:
                continue
            if r.curve and r.move is not None and r.move.get("curve"):
                if not self.moving(r):
                    continue
                mr = self.curve_pts(r)[0]
            else:
                mr = self.motion(r)
                if mr[2] <= 0:
                    continue
            g, o, tm = self.worst_for(r, mr, hedge=True)
            if o is None or g >= 0 or (r.name, o.name) in seen:
                continue
            seen.add((o.name, r.name))
            # who acts: the lower-priority mover (r is the lower one unless o moves and ranks lower)
            actors = [r]
            if self.moving(o) and o.adj is None and (o.move is not None):
                actors = sorted([r, o], key=lambda q: -self.prio(q))   # the lower-priority mover first
            pred_before = g + self.need(r, o)
            done = False
            for a in actors:
                if a.curve and a.move is not None and a.move.get("curve"):
                    ok = self.try_adjust_curve(a, o if a is r else r, pred_before)
                else:
                    ok = self.try_adjust(a, o if a is r else r, pred_before)
                if ok:
                    done = True
                    break
            if done:
                continue
            a = actors[0]
            if a.curve and a.move is not None and a.move.get("curve"):
                if pred_before < HARD_CC + self.reflex_bubble(r) + self.reflex_bubble(o) + \
                        self.pinned_extra(r) + self.pinned_extra(o) and tm <= HARD_T_S:
                    self.curve_stop(a, o if a is r else r, pred_before)
                continue
            hard = pred_before < HARD_CC + self.reflex_bubble(r) + self.reflex_bubble(o) + \
                self.pinned_extra(r) + self.pinned_extra(o) and tm <= HARD_T_S
            if hard:
                self.apply(a, o if a is r else r, "stop", 0.0, None, pred_before, pred_before)
            else:
                self.replan(a, o if a is r else r, pred_before)

    def try_adjust(self, a, other, pred_before, speeds=True):
        """Speed first (only against a robot that moves: slowing towards one that stands only delays it), then a
        steer; the first that keeps every predicted gap is applied. False: none does."""
        cands = []
        other_moves = self.moving(other)
        for s in (SPEED_OPTIONS if (speeds and other_moves) else ()):
            if a.move["v"] * s > V_MAX or abs(s - a.scale) < 0.01:
                continue
            cands.append(("speed", s, None))
        p, u, v, rem = self.motion(a)
        if rem > 3.0:
            h = math.degrees(math.atan2(u[1], u[0]))
            for dh in STEER_OPTIONS:
                hh = math.radians(h + dh)
                L = min(rem, 30.0)
                end = (p[0] + math.cos(hh) * L, p[1] + math.sin(hh) * L)
                if edge_dist(self.rect, *end) < self.end_need(a):
                    continue
                cands.append(("steer", 1.0, end))
        for kind, s, end in cands:
            m = self.motion(a, scale=s, steer=end)
            g, o2, _ = self.worst_for(a, m)
            if g >= 0.5:
                if kind == "steer":
                    tr = Traj.move(self.t, p, h, 0.0, math.dist(p, end), a.move["v"], m0=self.margin0(a))
                    tr.end = end
                    if not self.feasible(a, tr, gap_relax=PLAN_CC - REFLEX_CC):
                        continue
                self.apply(a, other, kind, s, end, pred_before, g + self.need(a, o2) if o2 else 99.0)
                return True
        return False

    def apply(self, a, other, kind, scale, end, pred_before, pred_after):
        self.ev_id += 1
        method = "fspd" if a.new_fw else "reissue"
        if kind == "steer":
            method = "fsteer" if a.new_fw else "reissue"
        ev = dict(id=self.ev_id, t=self.t, actor=a.name, other=other.name, kind=kind, scale=scale,
                  steer=end, pred_before=pred_before, pred_after=pred_after, method=method, clear_since=None,
                  min_cc=float("inf"))
        a.adj = ev
        self.counts["reflex"][kind] = self.counts["reflex"].get(kind, 0) + 1
        if kind == "stop":
            self.trophy_break(a, "reflex hard stop: %s predicted %.1f cm from %s in %.1f s" % (
                a.name, pred_before, other.name, HARD_T_S))
        self.send_motion(a, scale, end)
        a.scale = scale
        if end is not None:
            a.move["end"] = end
            a.move["h1"] = math.degrees(math.atan2(end[1] - self.pos(a)[1], end[0] - self.pos(a)[0]))
        self.retraj(a)

    def replan(self, a, other, pred_before):
        """Neither a speed nor a steer keeps the gap: this drive ends and the planner picks a new move from here (a
        turn on the spot first: the wheels keep turning). Logged as a reflex event of kind replan."""
        self.ev_id += 1
        self.counts["reflex"]["replan"] = self.counts["reflex"].get("replan", 0) + 1
        mc = math.dist(self.pos(a), self.pos(other))
        self.log("reflex", dict(id=self.ev_id, t=round(self.t, 2), actor=a.name, other=other.name, kind="replan",
                                scale="", steer="", pred_before=round(pred_before, 2), pred_after="",
                                method="halt+new move", dur_s=0.0, actual_min_cc=round(mc, 2),
                                outcome="kept" if mc >= REFLEX_CC - 1.0 else (
                                    "closer than the gap, no touch" if mc >= HARD_CC else "circles touched"),
                                closed="replanned"))
        self.halt(a, "reflex: no speed or steer keeps %.1f cm from %s: new move" % (REFLEX_CC, other.name))
        self.end_move(a)
        a.busy_until = self.t

    def send_motion(self, a, scale, end):
        if a.new_fw:
            if end is not None:
                self.control(a, "fsteer %.2f %.2f" % end, "fsteer")
            else:
                self.control(a, "fspd %.2f" % scale, "fspd")
            return
        # older firmware: halt, then the rest of the drive as a new step at the new speed / to the new end
        self.control(a, "halt", "halt")
        mv = a.move
        for st in a.steps.values():
            if st["status"] in ("queued_local", "sent", "acked", "started"):
                st["status"] = "dropped"
        if scale <= 0.0:
            mv["drive_id"] = None
            mv["paused"] = True
            return
        p = self.pos(a)
        tgt = end if end is not None else mv["end"]
        h = math.degrees(math.atan2(tgt[1] - p[1], tgt[0] - p[0]))
        mv["drive_id"] = self.send_step(a, "fs %%d D %.2f %.2f %.2f %.2f %.2f %.2f 0 -" % (
            p[0], p[1], tgt[0], tgt[1], h, max(2.5, mv["v"] * scale)))
        mv["phase"] = "drive"
        self.pump(a)

    def retraj(self, a):
        mv = a.move
        p = self.pos(a)
        if mv is None or p is None:
            return
        L = math.dist(p, mv["end"])
        v = max(0.5, mv["v"] * a.scale)
        if a.scale <= 0.0:
            tr = Traj([(self.t, self.t + 3.0, p[0], p[1], self.margin0(a), SLACK0_S)])
            tr2 = Traj.move(self.t + 3.0, p, mv["h1"], 0.0, L, mv["v"], m0=self.margin0(a))
            a.traj = Traj(np.vstack([np.stack([tr.lo, tr.hi, tr.x, tr.y, tr.m, tr.sl], 1),
                                     np.stack([tr2.lo, tr2.hi, tr2.x, tr2.y, tr2.m, tr2.sl], 1)]))
            a.traj.end = mv["end"]
            return
        h = math.degrees(math.atan2(mv["end"][1] - p[1], mv["end"][0] - p[0]))
        a.traj = Traj.move(self.t, p, h, 0.0, L, v, m0=self.margin0(a))

    def adj_watch(self):
        for a in self.R.values():
            ev = a.adj
            if ev is None:
                continue
            o = self.R[ev["other"]]
            pa, po = self.pos(a), self.pos(o)
            if pa and po:
                ev["min_cc"] = min(ev["min_cc"], math.dist(pa, po))
            if a.move is None:
                self.close_adj(a, "move ended")
                continue
            if a.curve and a.move.get("curve"):
                self.adj_watch_curve(a, ev)
                continue
            if ev["kind"] == "steer":
                self.close_adj(a, "steered")
                continue
            m = self.motion(a, scale=1.0)
            if a.move.get("paused"):
                p = self.pos(a)
                m = (p, m[1], a.move["v"], math.dist(p, a.move["end"])) if m[2] == 0 else m
                if m[2] == 0:
                    p = self.pos(a)
                    e = a.move["end"]
                    rem = math.dist(p, e)
                    u = ((e[0] - p[0]) / rem, (e[1] - p[1]) / rem) if rem > 0.5 else (0.0, 0.0)
                    m = (p, u, a.move["v"], rem)
            g, _, _ = self.worst_for(a, m)
            if ev["kind"] == "stop" and g < 2.0 and self.t - ev["t"] >= 0.6:
                # a full stop lasts only until the planner has a move that goes away (Nick: no stops)
                o = self.R[ev["other"]]
                self.halt(a, "after the hard stop: a new move away from %s" % o.name)
                self.end_move(a)
                a.busy_until = self.t
                continue
            if g >= 2.0:
                if ev["clear_since"] is None:
                    ev["clear_since"] = self.t
                elif self.t - ev["clear_since"] >= CLEAR_HOLD_S:
                    a.scale = 1.0
                    if a.new_fw:
                        self.control(a, "fspd 1.00", "fspd")
                    else:
                        if a.move.get("paused"):
                            a.move.pop("paused", None)
                        self.send_motion(a, 1.0, None)
                    self.retraj(a)
                    self.close_adj(a, "clear")
            else:
                ev["clear_since"] = None
                if ev["kind"] == "speed" and self.t - ev["t"] > 0.4:
                    gc, oc, tm = self.worst_for(a, self.motion(a))
                    if gc < 0 and oc is not None:
                        # the speed in force no longer keeps the gap: escalate (steer, then a new move; a hard stop
                        # only when the circles would touch within HARD_T_S)
                        pb = gc + self.need(a, oc)
                        self.close_adj(a, "escalated")
                        if pb < HARD_CC and tm <= HARD_T_S:
                            self.apply(a, oc, "stop", 0.0, None, pb, pb)
                        elif not self.try_adjust(a, oc, pb):
                            self.replan(a, oc, pb)

    def close_adj(self, a, why):
        ev = a.adj
        a.adj = None
        if ev is None:
            return
        if ev["kind"] == "stop":
            self.close_break(a)
        mc = ev["min_cc"]
        out = "kept" if mc >= REFLEX_CC - 1.0 else ("closer than the gap, no touch" if mc >= HARD_CC else
                                                     "circles touched")
        self.log("reflex", dict(id=ev["id"], t=round(ev["t"], 2), actor=ev["actor"], other=ev["other"],
                                kind=ev["kind"], scale=ev["scale"],
                                steer="" if ev["steer"] is None else "%.1f;%.1f" % tuple(ev["steer"]),
                                pred_before=round(ev["pred_before"], 2), pred_after=round(min(ev["pred_after"], 99), 2),
                                method=ev["method"], dur_s=round(self.t - ev["t"], 2),
                                actual_min_cc=round(mc, 2) if mc < 1e9 else "", outcome=out, closed=why))

    # -- (11-05d) continuous curves --------------------------------------------------------------------------------
    def uses_curves(self, r):
        return self.motion_style == "curves" and bool(r.fw) and r.fw >= ARC_FW

    def why_zero(self, r, why):
        r.zero_why = (why, self.t)
        if why.startswith(("no curve fits from a stand", "train: holds its place")):
            r.nofit_t = self.t              # (e37, MIRLT_YIELD_NOW) a search from this stand found nothing

    def curve_ok(self, r, tr, gap_relax=0.0, away=False, ignore=(), edge_away=False):
        """A curve plan (samples + loop disc) keeps the edges (every sample's middle LOOP_EDGE in, plus its margin
        beyond the base; the loop disc inside), the keep-outs and everyone's reservations. away: a robot already too
        close to an edge or another robot may take it if it never gets closer and ends clear."""
        if self.edge_rule != "fixed":
            if not self.edge_ok(r, tr, getattr(tr, "v", None), away=(away or edge_away), stops=False):
                return self._why("edge rule")
        else:
            if not self.invariant_ok(r, tr):
                return self._why("keep-outs / possible places")
            x0, y0, x1, y1 = self.rect
            bub = r.bubble if r.lost else 0.0
            xs, ys, ms = tr.x[:-1], tr.y[:-1], tr.m[:-1]
            if len(xs):
                ed = edge_dist_v(self.rect, xs, ys) - (ms - PLAN_M0)
                need = LOOP_EDGE + bub
                if away or edge_away:
                    need = np.minimum(need, ed[0] - 0.5)
                if (ed < need).any():
                    return self._why("edge (fixed rule)")
            c = tr.loop_c
            if c is not None and edge_dist(self.rect, *c) - (tr.m[-1] - LOOP_R - PLAN_M0) < LOOP_R + LOOP_EDGE + bub:
                return self._why("loop disc at the edge")
        if not self.keepout_ok(r, tr):
            return self._why("keep-outs")
        for o in self.others(r):
            if o.name in ignore:
                continue
            need = PLAN_CC - gap_relax
            if not away:
                if clearance(tr, o.traj, now=self.t) < need:
                    return self._why("robot " + o.name)
                continue
            prof = clearance_profile(tr, o.traj, now=self.t)
            if prof[-1] < need or (prof < np.minimum(need, prof[0] - 0.5)).any():
                return self._why("robot " + o.name)
        return True

    def _why(self, what):
        """(e29, MIRLT_CURVE_WHY) A candidate curve refused: counted for the search in progress (pick_curve). False."""
        cw = self.__dict__.get("_cw")
        if cw is not None:
            cw[what] = cw.get(what, 0) + 1
        return False

    def sides(self, x, y, h):
        """Loop sides, the one whose loop centre is further from the edges first."""
        a, b = loop_centre(x, y, h, 1), loop_centre(x, y, h, -1)
        return (1, -1) if edge_dist(self.rect, *a) >= edge_dist(self.rect, *b) else (-1, 1)

    def pick_curve(self, r, x, y, h, t0, v0=0.0, loop_side=None, budget=False):
        """The next piece from (x, y, h) at t0 (_pick_curve_gen). (e29, MIRLT_CURVE_BUDGET; 10 Dec: a robot for which
        nothing fitted searched ~500 candidates in one pass, 9-40 s of the Pi's time while every other robot waited)
        budget=True: the search stops when this tick's planning time (CURVE_BUDGET_S of the Pi's time) is used up and
        returns DEFER; the next call from the same spot goes on where it stopped (its candidate order kept). (e29,
        MIRLT_CURVE_WHY) a search that ends with nothing logs why every candidate failed (curve_search.csv)."""
        key = (loop_side, r.lost is not None, r.mode)
        st = r.__dict__.get("pc_gen")
        if not (budget and CURVE_BUDGET) or st is None or st[0] != key or math.hypot(x - st[5][0], y - st[5][1]) > \
                CURVE_RESUME_CM or abs(wrap180(h - st[5][2])) > CURVE_RESUME_DEG:
            st = [key, None, [x, y, h, t0], {}, 0, (x, y, h), self.t]
            st[1] = self._pick_curve_gen(r, st[2], v0, loop_side)
        st[2][:] = [x, y, h, t0]
        cw0, self._cw = self.__dict__.get("_cw"), st[3]
        urgent_w0 = self.work_clock() if (URGENT_SEARCH and budget and r.move is None) else None
        um0 = self.__dict__.get("_unc_memo")
        if PASS_FAST:
            self._unc_memo = {}
        try:
            while True:
                try:
                    out = next(st[1])
                except StopIteration as e:
                    r.pc_gen = None
                    if budget and CURVE_BUDGET:
                        sh = self.__dict__.get("search_hist")
                        if sh is None:
                            import collections as _co
                            sh = self.search_hist = _co.deque(maxlen=200)
                        sh.append(self.t - st[6])         # (e29) how long a search took, pauses and all (h_s)
                    if e.value is None:
                        self.curve_fail_why(r, x, y, h, st[4] + 1, st[3])
                    return e.value
                st[4] += 1
                if budget and CURVE_BUDGET and (self.search_over() if urgent_w0 is None else
                                                self.work_clock() - urgent_w0 > CURVE_BUDGET_S):
                    # (e30, MIRLT_TRAIN_PURSUIT) a robot with nothing to drive (start_curve) is urgent: its own budget
                    # from where its search starts in this tick, not what is left of the tick's
                    r.pc_gen = st
                    self.counts["curve_search_paused"] = self.counts.get("curve_search_paused", 0) + 1
                    return DEFER
        finally:
            self._cw = cw0
            self._unc_memo = um0

    def search_over(self):
        """(e29) This tick's planning time is used up: CURVE_BUDGET_S of the Pi's time since the tick started (work_clock:
        this machine's clock x plan_slowdown; 0 in the simulators: never over)."""
        if not self.plan_slowdown or self.__dict__.get("tick_w0") is None:
            return False
        return self.work_clock() - self.tick_w0 > CURVE_BUDGET_S

    def work_clock(self):
        """(e29) The Pi's time for budgets: this machine's perf_counter x plan_slowdown (the timing bench sets its own)."""
        return self.cpu_clock() * (self.plan_slowdown or 1.0)

    def cpu_clock(self):
        """(e32) This machine's clock for the planner's own budgets (perf_counter). The coord bench's deterministic
        timing (e29_pass_bench --timing model) replaces it with its modelled work, so a seed gives the same run."""
        import time as _tm
        return _tm.perf_counter()

    def curve_fail_why(self, r, x, y, h, n, why):
        """(e29, MIRLT_CURVE_WHY) A curve search that found nothing: how many candidates, and why each failed (edge rule,
        keep-outs, which robot's reservation), with the robot's doubt; logged and counted. After CURVE_REMEASURE_N such
        searches in a row, its pose is measured again from a fresh camera fix (remeasure)."""
        self.counts["curve_search_failed"] = self.counts.get("curve_search_failed", 0) + 1
        if not CURVE_WHY:
            return
        top = sorted(why.items(), key=lambda kv: -kv[1])
        self.log("curve_search", dict(t=round(self.t, 2), robot=r.name, x=round(x, 1), y=round(y, 1), h=round(h, 1),
                                      candidates=n, unc_cm=round(self.unc(r), 2), lost=r.lost is not None,
                                      edge_cm=round(edge_dist(self.rect, x, y), 1),
                                      why="; ".join("%s %d" % kv for kv in top) or "none checked"))
        r.curve_fails = r.__dict__.get("curve_fails", 0) + 1
        if r.curve_fails >= CURVE_REMEASURE_N:
            r.curve_fails = 0
            self.remeasure(r, "%d curve searches in a row found nothing (%s)" % (
                CURVE_REMEASURE_N, ", ".join(k for k, _ in top[:2]) or "none checked"))

    def remeasure(self, r, why):
        """(e29) Its pose measured again before the next search: a fresh, trusted camera fix sets position (and the
        camera's heading when it has one) through the usual guarded pose set; no fresh fix: a picture is asked for."""
        self.counts["remeasures"] = self.counts.get("remeasures", 0) + 1
        r.__dict__.pop("curve_fail", None)
        if getattr(r, "tilted", False) or r.__dict__.get("recover") is not None or getattr(r, "held", None):
            return False                    # hung or held: its own rules (the camera's spot of a tilted body is not it)
        oa = r.own[1:3] if r.own is not None else None
        sg = self.trust[r.name].cam_sd or 1.0
        if r.cam is not None and oa is not None and math.dist(oa, r.cam[1:3]) <= 2.45 * sg:
            self.event(r, "re-measure", "%s: the camera agrees with its pose (within its noise): nothing to set" % why)
            return False
        if r.cam is not None and self.fresh(r) and r.lost is None and r.mode == "idle" and r.move is None:
            th = r.cam[3] if r.cam[3] is not None else None
            if self.send_fpose(r, r.cam[0], r.cam[1], r.cam[2], th, 1.0, 3.0 if th is not None else 10.0,
                               "re-measure"):
                self.event(r, "re-measured", "%s: its pose set from the camera (%.1f, %.1f%s)" % (
                    why, r.cam[1], r.cam[2], "" if th is None else ", %.0f deg" % th))
                return True
        self.event(r, "re-measure", "%s: no fresh camera fix to set it from; a picture asked for" % why)
        try:
            self.want_picture(r, "re-measure: " + why[:40])
        except Exception:  # noqa: BLE001
            pass
        return False

    def _pick_curve_gen(self, r, P, v0=0.0, loop_side=None):
        """The next piece from (x, y, h) at t0: the menu (least-used first), then off-menu (gentler / shorter), then
        the loop in its own reserved disc (loop_side: the side reserved now), then an escape that never gets closer.
        Returns (kind, cell, k, L, v, side, traj) or None. (e29) A generator: it yields after every candidate it
        checks (pick_curve may stop there and go on next pass); P: [x, y, h, t0], read afresh after every pause (a
        robot that coasts on or whose fix moved it a little goes on with the candidates not yet tried, from where it is)."""
        x, y, h = P[0], P[1], P[2]
        shp = SHAPE and SHAPE_PLAN and r.lost is not None    # (e21, 3) the shape grows along each piece
        m0 = self.margin0(r, iso_only=shp)
        grow = BLIND_PER_CM if (r.lost is not None and not shp) else 0.0
        find_me = r.lost is not None and (r.bubble > BUBBLE_CAP if BLIND_RULE == "cap" else
                                          self.blind_stop(r, (x, y), max(v0, 5.0)))
        # starting closer to an edge than a curve may go (after a stop there): curves that never get closer to it
        ea = EDGE_AWAY and edge_dist(self.rect, x, y) < (LOOP_EDGE if self.edge_rule == "fixed" else
                                                          self.turn_need(r) - (r.bubble if r.lost else 0.0)) + 3.0 + \
            (r.bubble if r.lost else 0.0)

        def tr_for(k, L, v, side):
            tr_ = curve_traj(P[3], [(x, y, h, k, L, v)], side, m0=m0, bubble_grow=grow)
            return self.shape_on(r, tr_, h) if shp else tr_
        if not find_me and STAGES and r.lost is not None and self.stage_of(r) == "veer":
            res_v = yield from self.veer_pick_gen(r, x, y, h, tr_for)   # (e21, 2) veer: the move that gains the most room
            if res_v is not None:
                return res_v
        r.hold_on_lane = False
        no_escape = False
        if not find_me and COORD != "menu":
            res_c = yield from self.coord_pick_gen(r, P, tr_for, ea)   # (coord) the strategy's pieces first
            if res_c is not None:
                return res_c
            x, y, h = P[0], P[1], P[2]
            if TRAIN_HOLD and COORD == "train" and r.lost is None and self.on_lane(r, x, y, h):
                # (e31b, MIRLT_TRAIN_HOLD) on the loop or a lane and every loop / lane / crawl piece refused (a robot
                # ahead): it holds its place there (start_curve) instead of circling or escaping into the middle; rolling
                # on a coast it may still circle (stopping from a roll is worse) but never escapes inward
                if v0 < 1.0 and HOLD_MODE == "hold":
                    r.hold_on_lane = True
                    return None
                no_escape = True
        if not find_me and not (TRAIN_LANES and COORD == "train" and r.lost is None):
            # (e30, MIRLT_TRAIN_LANES) a train robot that is not lost skips the menu's long search (its lanes and crawl
            # were tried): the loop in its own disc and the escape below are its last tries
            free = self.rng.random() < FREE_SHARE
            for cell in self.cmenu.order(r.name, free=free):
                k, L, v = self.cmenu.draw(cell)
                if SPEED_RULE:
                    v = self.speed_limit(r, x, y, h, k, L, v)      # (e26) never over the curve, accuracy, edge limits
                ex, ey, eh = arc_at(x, y, h, k, L)
                for side in self.sides(float(ex), float(ey), float(eh)):
                    tr = tr_for(k, L, v, side)
                    ok_ = self.curve_ok(r, tr, edge_away=ea)
                    if not ok_:
                        yield None
                        x, y, h = P[0], P[1], P[2]
                    if ok_:
                        return ("free" if free else "menu"), cell, k, L, v, side, tr
            for L in (14.0, 8.0):
                ks = [kk * sg for kk in (1 / 40.0, 1 / 20.0, 1 / 12.0) for sg in (1, -1)]
                self.rng.shuffle(ks)
                for k in [0.0] + ks:
                    ex, ey, eh = arc_at(x, y, h, k, L)
                    for side in self.sides(float(ex), float(ey), float(eh)):
                        tr = tr_for(k, L, 5.0, side)
                        ok_ = self.curve_ok(r, tr, edge_away=ea)
                        if not ok_:
                            yield None
                            x, y, h = P[0], P[1], P[2]
                        if ok_:
                            self.fallback(r, 1, "off-menu curve", "no menu curve fits")
                            return "off-menu", None, k, L, 5.0, side, tr
        # the loop: round its own reserved disc (the last piece's end reserved it), a quarter circle at a time
        sides = (loop_side,) if loop_side else self.sides(x, y, h)
        for side in sides:
            k = side / LOOP_R
            L = math.pi * LOOP_R / 2
            v = min(5.0 if not find_me else 4.0, v_cap(k))
            tr = tr_for(k, L, v, side)
            ok_ = bool(loop_side) or self.curve_ok(r, tr, gap_relax=PLAN_CC - REFLEX_CC, away=True)
            if not ok_:
                yield None
                x, y, h = P[0], P[1], P[2]
            if ok_:
                self.counts["loops"] += 1
                self.fallback(r, 4 if not find_me else 6, "find-me loop" if find_me else "loop",
                              "lost, bubble %.1f cm: circles in its own disc until seen" % r.bubble if find_me else
                              "nothing else fits: circles in its own reserved disc (never stops)")
                return ("loop" if not find_me else "find-me loop"), None, k, L, v, side, tr
        # escape: any curve that never brings it closer to an edge or anyone and ends clear
        for k in (() if no_escape else (0.0, 1 / 25.0, -1 / 25.0, 1 / 12.0, -1 / 12.0, 1 / 8.0, -1 / 8.0)):
            for L in (20.0, 10.0, 5.0):
                ex, ey, eh = arc_at(x, y, h, k, L)
                for side in self.sides(float(ex), float(ey), float(eh)):
                    tr = tr_for(k, L, 4.0, side)
                    ok_ = self.curve_ok(r, tr, gap_relax=PLAN_CC - REFLEX_CC, away=True)
                    if not ok_:
                        yield None
                        x, y, h = P[0], P[1], P[2]
                    if ok_:
                        self.fallback(r, 2, "escape curve", "nothing else fits: a curve that only moves away")
                        return "escape", None, k, L, 4.0, side, tr
        if GIVE_WAY and not find_me and r.lost is None and self.edge_rule != "fixed" and \
                r.__dict__.get("hd_confirm") is None and r.__dict__.get("head_unknown") is None and \
                not getattr(r, "tilted", False) and not self.unaccounted_why(r):
            res_g = yield from self.give_way_gen(r, P, m0)
            if res_g is not None:
                return res_g
        return None

    def give_way_ok(self, r, tr):
        """(e37, MIRLT_GIVE_WAY) A give-way arc's own rule: the edge rule as for any move that ends in a stop (no loop
        disc; its stopping distance at its end), the keep-outs, and every other robot's reservation never nearer than
        the reflex gap (REFLEX_CC with both margins: the escape rung's end rule, here along the whole arc). Returns its
        smallest clearance to the others' reservations (cm), or False."""
        if not self.edge_ok(r, tr, getattr(tr, "v", None), away=False, stops=True):
            return self._why("edge rule")
        if not self.keepout_ok(r, tr):
            return self._why("keep-outs")
        worst = 1e9
        for o in self.others(r):
            c_ = clearance(tr, o.traj, now=self.t)
            if c_ < REFLEX_CC:
                return self._why("robot " + o.name)
            worst = min(worst, c_)
        return worst

    def give_way_gen(self, r, P, m0):
        """(e37, MIRLT_GIVE_WAY; three robots, the simulator and 10-11 Dec: a robot for which no piece fitted stood,
        then crept by a turn on the spot and a short straight, three pauses a creep) The last rung of the curve search:
        a short slow arc that reserves no loop disc (it ends in a stop, like a creep; what it rolls on in its coast is
        reserved with it), taken when it keeps the edge rule and the reflex gap to every reservation; of the arcs that
        fit at the longest length that has one, the one whose smallest clearance to the others is largest (the
        velocity that stays furthest outside every other robot's reserved space, as reciprocal avoidance picks it).
        It drives as a curve piece, so the search for the next piece goes on from its end while it moves."""
        x, y, h = P[0], P[1], P[2]
        v = GIVE_V
        roll = v * self.coast_s()
        for L in GIVE_L:
            best = None
            for k in GIVE_K:
                side = 1 if k >= 0 else -1
                tr = curve_traj(P[3], [(x, y, h, k, L + roll, v)], side, m0=m0, tail=False)
                self._coord_kind = "give way"
                c_ = self.give_way_ok(r, tr)
                self._coord_kind = None
                if c_ is False:
                    yield None
                    x, y, h = P[0], P[1], P[2]
                    continue
                if best is None or c_ > best[0]:
                    best = (c_, k, side, tr)
            if best is not None:
                self.counts["give_ways"] = self.counts.get("give_ways", 0) + 1
                self.fallback(r, 2, "give way", "nothing else fits: a short slow arc out of the way (%.0f cm clear of "
                              "every reservation)" % min(best[0], 999.0))
                return "give way", None, best[1], L, v, best[2], best[3]
        return None

    def wheel_stall(self, r, hist):
        """(e30) its wheels drove while the camera saw it stand. (e31, MIRLT_STALL_NET; the 10 Dec evening run: Center's
        small out-and-back creeps and pivots read as stalls, 3.2 cm of wheel PATH against 0.9 cm of camera NET travel,
        and trapped it at the x=0 side) like with like: its own NET travel between the first and the last picture's
        times (its own pose at those picture times, so the camera's lag is in both) against the camera's NET travel
        (the median of the first three and of the last three sightings: one noisy fix does not decide), a stall when
        its own net travel is at least STALL_WHEELS_CM and 4 camera noise sigmas and the camera's is under a quarter of
        it; never on a creep, a reverse, a back-off, a rescue or an inward step (they go out and back on purpose).
        net: path: e30's check (own path against the camera's net travel)."""
        if not STALL_NET:
            return math.dist(hist[0][1:3], hist[-1][1:3]) < 1.0 and \
                self.own_path(r, hist[0][0], hist[-1][0]) >= STALL_WHEELS_CM
        if str((r.move or {}).get("kind", "")).startswith(("creep", "reverse", "back off", "rescue", "unsure", "loop",
                                                           "escape", "yield")):
            return False
        if STALL_SORTED:
            # (e35; 14 Dec home run: 36 stuck halts, all false: both cameras saw Right move, "wheels 12.9 cm, camera
            # 12.9 cm") the sightings in the order they were TAKEN: cam_hist is in arrival order, and with two cameras of
            # different lag a late sighting from the start of the window sits among the newest, so the medians of the
            # "first three" and "last three" could be the same place while the robot drove 10-20 cm
            hist = sorted(hist, key=lambda q: q[0])
        a, b = self.own_at(r, hist[0][0]), self.own_at(r, hist[-1][0])
        if a is None or b is None:
            return False
        own_net = math.hypot(b[0] - a[0], b[1] - a[1])
        med = lambda q: (float(np.median([z[1] for z in q])), float(np.median([z[2] for z in q])))
        cam_net = math.dist(med(hist[:3]), med(hist[-3:]))
        sg = self.trust[r.name].cam_sd or 1.0
        stall = own_net >= max(STALL_WHEELS_CM, 4.0 * sg) and cam_net < 0.25 * own_net
        if stall and STALL_SORTED:
            # (e35) the camera's own travel over the window (first to last sighting) must also be small: a robot the
            # camera saw move past a quarter of its wheels' path is not stuck, whatever the medians say
            ends = math.dist(hist[0][1:3], hist[-1][1:3])
            if ends >= max(0.25 * self.own_path(r, hist[0][0], hist[-1][0]), 4.0 * sg):
                self.counts["stall_vetoed_moving"] = self.counts.get("stall_vetoed_moving", 0) + 1
                return False
        return stall

    def stall_back(self, r, hist):
        """(e30, MIRLT_SIDE_STALL; home 10 Dec run 2: Center 'stuck' 13 times in 80 s at one spot, its front sensor at
        11-14 cm, then hung tail-low over the right side for minutes) A stall (wheels on, the camera saw under 1 cm of
        motion) within SIDE_STALL_CM of a side backs straight out at once (the back-off: along its own track, else a
        straight reverse that ends further in), before a hang; a second stall within STALL_SPOT_CM of an earlier one
        (STALL_MEMORY_S) is something in front when its front sensor reads under STALL_FRONT_CM: felt as an obstacle (a
        keep-out its camera track can clear) and backed away from, so the next piece does not drive into it again;
        with nothing in front it only backs away (a slip or a seam is not an object)."""
        p = (hist[-1][1], hist[-1][2])
        e = edge_dist(self.rect, *p)
        sh = [q for q in r.__dict__.get("stall_hist", []) if self.t - q[0] <= STALL_MEMORY_S]
        again = sum(1 for q in sh if math.dist(q[1], p) <= STALL_SPOT_CM)
        sh.append((self.t, p))
        r.stall_hist = sh
        h = self.heading(r)
        if e <= SIDE_STALL_CM:
            hr = math.radians(h)
            back_in = edge_dist(self.rect, p[0] - 6.0 * math.cos(hr), p[1] - 6.0 * math.sin(hr)) > e
            self.counts["side_stalls"] = self.counts.get("side_stalls", 0) + 1
            if back_in:
                r.back_off = dict(t=self.t, h=h, edge=True)
                r.coast = None
                self.event(r, "side stall", "stalled %.1f cm from a side (wheels on, the camera saw no motion): backs "
                           "straight out along its track at once" % e)
                self.why_zero(r, "side stall: backs out")
                return
            self.event(r, "side stall", "stalled %.1f cm from a side facing inward: something in front of it" % e)
        if again >= 1 or e <= SIDE_STALL_CM:
            fr = r.__dict__.get("front_now")
            if fr is not None and (fr > STALL_FRONT_CM or (FRONT_FLOOR and self.clear_ahead(r, fr) and (
                    r.__dict__.get("floor_band") is None or fr >= r.floor_band[0] - 1.0))):
                # (e31) a reading the camera has nothing for (its floor) is not something in front either
                # (e30) nothing in front by its own sensor: a slip or a seam under its wheels, not an object (the bench's
                # slips made keep-outs on the loop): backed away from, no keep-out
                r.back_off = dict(t=self.t, h=h, edge=False)
                r.coast = None
                self.counts["stall_backed"] = self.counts.get("stall_backed", 0) + 1
                self.why_zero(r, "stall: backs off (nothing in front)")
                return
            self.counts["stall_felt"] = self.counts.get("stall_felt", 0) + 1
            self.felt(r, "stall: obstacle 0.5 cm ahead (wheels on, the camera saw no motion; %d stalls here)" %
                      (again + 1))
            r.coast = None

    def on_lane(self, r, x, y, h):
        """(e31b) Is (x, y) on the train's loop or one of its lanes (within HOLD_BAND_CM)?"""
        cz = self.__dict__.get("coord")
        lanes = list(getattr(cz, "lanes", None) or []) if cz is not None else []
        if not lanes and cz is not None and getattr(cz, "routes", None):
            lanes = [cz.routes.get(r.name)] if cz.routes.get(r.name) is not None else []
        for lane in lanes:
            try:
                d = lane.project(x, y, h)[3]
            except TypeError:
                d = lane.project(x, y)[3]
            if d <= HOLD_BAND_CM:
                return True
        return False

    def train_crawl(self, r):
        """(e30, MIRLT_TRAIN_PURSUIT) A train robot that stood its still pause: the coordinator's pieces from where it
        is (the loop, its inner lanes, the slow crawl that never gets nearer an edge or a robot), checked in full now
        (no budget: one robot's few candidates). True when a piece was sent."""
        p, h = self.pos(r), self.heading(r)
        if p is None or h is None or r.silent:
            return False
        P = [p[0], p[1], h, self.t + 0.2]
        m0 = self.margin0(r)

        def tr_for(k, L, v, side):
            return curve_traj(P[3], [(p[0], p[1], h, k, L, v)], side, m0=m0)
        ea = EDGE_AWAY and edge_dist(self.rect, *p) < self.turn_need(r) + 3.0
        g = self.coord_pick_gen(r, P, tr_for, ea)
        try:
            while True:
                next(g)
        except StopIteration as e:
            res = e.value
        if res is None:
            self.counts["train_crawl_none"] = self.counts.get("train_crawl_none", 0) + 1
            return False
        kind, cell, k, L, v, side, tr = res
        if r.stopped_hard and (r.adj is None or r.adj["kind"] != "stop"):
            self.close_break(r)
        r.coast = None
        r.pc_gen = None
        mv = self.send_piece(r, kind, cell, k, L, v, side, p[0], p[1], h, self.t + 0.2)
        r.move, r.queue, r.mode = mv, [], "move"
        r.hold_n = 0
        self.retraj_curve(r)
        self.pump(r)
        self.counts["train_crawls"] = self.counts.get("train_crawls", 0) + 1
        self.why_zero(r, "train: back onto the loop after a stand")
        return True

    def coord_pick_gen(self, r, P, tr_for, ea):
        """(coord, MIRLT_COORD) The coordination strategy's candidate pieces (coord.Coordinator.candidates: a route
        piece at the strategy's speed, then slower; or spread's best-scored fan), each checked as every piece is
        (curve_ok: the edge rule, the keep-outs, everyone's reservations). None: none fits, the menu goes on."""
        import coord as CO
        cz = self.__dict__.get("coord")
        if cz is None:
            cz = self.coord = CO.Coordinator(COORD, self.rect, list(self.R), lanes=TRAIN_LANES,
                                             inset_derived=SG.value("MIRLT_LOOP_INSET") == "derived",
                                             slots=SG.flag("MIRLT_TRAIN_SLOTS"))     # (e31)
        x, y, h = P[0], P[1], P[2]

        def vfun(k, L):
            v_ = min(V_ACC_CMS, v_cap(k))
            if SPEED_RULE:
                v_ = min(v_, self.speed_limit(r, x, y, h, k, L, v_))
            return v_
        for cand in cz.candidates(self, r, x, y, h, vfun, arc_at, edge_dist):
            kind, k, L, v, side = cand[:5]
            relaxed = len(cand) > 5 and cand[5]        # (e30, MIRLT_TRAIN_LANES) the crawl: taken like the escape
            ex, ey, eh = arc_at(x, y, h, k, L)
            sd = side if side else self.sides(float(ex), float(ey), float(eh))[0]
            tr = tr_for(k, L, v, sd)
            if kind == "route" and cz.inset_derived and r.lost is None and getattr(tr, "loop_c", None) is not None \
                    and len(tr.m):
                # (e31, MIRLT_LOOP_INSET) what the edge rule needs at this loop piece's loop disc (edge_ok_one's last
                # check: its doubt, the margin grown along the piece, the stop on the disc's rim)
                cz.note_need_val(self.t, self.need_cm(r, v, True, self.unc(r) + max(0.0, float(tr.m[-1] - LOOP_R -
                                                                                              tr.m[0]))))
            self._coord_kind = kind          # (e31) the candidate being checked (the bench's refusal count)
            ok_ = self.curve_ok(r, tr, gap_relax=PLAN_CC - REFLEX_CC, away=True) if relaxed else \
                self.curve_ok(r, tr, edge_away=ea)
            self._coord_kind = None
            if ok_:
                self.counts["coord_pieces"] = self.counts.get("coord_pieces", 0) + 1
                return kind, None, k, L, v, sd, tr
            yield None
        self.counts["coord_miss"] = self.counts.get("coord_miss", 0) + 1
        return None

    def speed_limit(self, r, x, y, h, k, L, v):
        """(e26, MIRLT_SPEED_RULE) The piece's speed: the menu's, but never over the lowest of the curve's limit
        (v_cap), the accuracy limit (V_ACC_CMS, a DOE) and the edge's stopping limit (the speed whose stopping distance,
        half the diagonal and the robot's doubt fit the room to the edge at the piece's nearest point). Never under the
        firmware's 2 cm/s floor (CREEP_V_MIN): where even that does not fit, the edge rule refuses the piece."""
        n_ = max(2, int(L / 3.0))
        xs, ys, _ = arc_at(x, y, h, k, np.linspace(0.0, L, n_))
        d = float(np.min(edge_dist_v(self.rect, np.atleast_1d(xs), np.atleast_1d(ys))))
        room = d - HALF - self.unc(r)
        ve = 0.0
        if room > 0:
            a_, b_ = 1.0 / (2.0 * ACCEL), 0.05
            ve = (-b_ + math.sqrt(b_ * b_ + 4.0 * a_ * room)) / (2.0 * a_)
        lim = min(v_cap(k), V_ACC_CMS, ve)
        pc = self.__dict__.get("phantom") if PHANTOM_CHECK else None
        if pc is not None and pc.near_touch(np.atleast_1d(xs), np.atleast_1d(ys)):
            import phantom as PH
            lim = min(lim, PH.TOUCH_V)                 # (coord) the touch pass over a suspect: slowly
            self.counts["phantom_touch_pieces"] = self.counts.get("phantom_touch_pieces", 0) + 1
        if v > lim:
            self.counts["speed_limited"] = self.counts.get("speed_limited", 0) + 1
        if ROAM_FAST and (r.fw or "") >= E25_FW:
            # (e26) only on firmware with the low-end tilt rule (2026-12-04e25): on 2026-11-05d the simulator's falls
            # rose with the fastest speed (roam 1 h: 1 fall, menu speeds: 0); older firmware keeps the menu's speed
            # (e26, Nick 5 Dec 05:50: "start eliminating slowdowns ... trusting our calibrated commands") the fastest the
            # limits allow, not the menu's speed bin (the menu still balances curvature and length)
            return max(CREEP_V_MIN, lim)
        return max(CREEP_V_MIN, min(v, lim))

    def pass_p95(self):
        """(e29) The 95th percentile of the last H_WIN passes (the time between ticks), refreshed once a second; None
        before 20 passes."""
        ph = self.__dict__.get("pass_hist")
        if not ph or len(ph) < 20:
            return None
        c_ = self.__dict__.get("p95_c")
        if c_ is None or self.t - c_[0] >= 1.0:
            v = sorted(ph)
            c_ = self.p95_c = (self.t, v[int(0.95 * (len(v) - 1))])
        return c_[1]

    def pass_p95_or0(self):
        p = self.pass_p95()
        return 0.0 if p is None else p

    def h_s(self):
        """(e29, MIRLT_HORIZON) The committed time kept ahead of every curve robot. measured: H_PASS_K x the 95th
        percentile pass + the 90th percentile of how long a curve search takes (search_p90) + H_LAT_S, never under e26's H_S
        (3 s: a fast Pi plans exactly as before) nor over H_MAX_S; fixed: H_S (e26)."""
        if not HORIZON_MEASURED:
            return H_S
        p = self.pass_p95()
        if p is None:
            return H_S
        return min(H_MAX_S, max(H_S, H_PASS_K * p + self.search_p90() + H_LAT_S))

    def search_p90(self):
        """(e29) The 90th percentile of how long the last 200 curve searches took, pauses included (a paused search
        books the next piece that much later), refreshed once a second; 0 before 10 searches."""
        sh = self.__dict__.get("search_hist")
        if not sh or len(sh) < 10:
            return 0.0
        c_ = self.__dict__.get("s90_c")
        if c_ is None or self.t - c_[0] >= 1.0:
            v = sorted(sh)
            c_ = self.s90_c = (self.t, v[int(0.9 * (len(v) - 1))])
        return c_[1]

    def h_qmax(self):
        """(e29) Pieces queued at most: H_QMAX, more for a long horizon (the firmware's queue holds 8)."""
        h = self.h_s()
        return H_QMAX if h <= H_S else min(7, H_QMAX + int(math.ceil((h - H_S) / 1.5)))

    def coast_s(self):
        """(e29, MIRLT_HORIZON) How long a robot coasts on at the end of what it was sent (the firmware's arc_coast_ms,
        set by coast_sync): a slow pass's 95th percentile + H_LAT_S, between the firmware's 0.8 s and COAST_MAX_S."""
        return self.__dict__.get("coast_now", COAST_S)

    def coast_sync(self):
        """(e29) The coast follows the measured pass: each robot told (set arc_coast_ms) when it changes by a quarter."""
        if not HORIZON_MEASURED:
            return
        p = self.pass_p95()
        if p is None:
            return
        want = min(COAST_MAX_S, max(COAST_S, p + H_LAT_S))
        now_ = self.coast_s()
        if abs(want - now_) < 0.25 * now_:
            return
        self.coast_now = want
        self.counts["coast_set"] = self.counts.get("coast_set", 0) + 1
        for r in self.R.values():
            if r.mode not in ("out", "gone"):
                self.out(r, "set arc_coast_ms %d" % int(round(want * 1000.0)))
        self.log("pose", dict(t=round(self.t, 2), robot="", cam="", what="coast and horizon from the measured pass",
                              d_cm=round(self.h_s(), 2), unc_cm=round(want, 2)))

    def committed_s(self, r):
        """(e26) Seconds of planned motion still on the robot: the rest of the running piece and the queued ones."""
        mv = r.move
        if mv is None:
            return 0.0
        v_ = max(0.5, mv["v"] * (r.scale if r.scale > 0 else 1.0))
        done = (self.t - mv["t_drive"]) * v_ if mv.get("t_drive") is not None else 0.0
        s_ = max(0.0, mv["L"] - done) / v_
        return s_ + sum(q["L"] / max(0.5, q["v"]) for q in r.queue)

    def plan_order(self):
        """(e26, MIRLT_PLAN_ORDER) Lost, held and needs-a-hand robots first (the least able to dodge), then the robot
        with the least time committed."""
        rs = list(self.R.values())
        if not HELD_FIRST:
            return rs
        return sorted(rs, key=lambda r: (0 if (r.lost is not None or getattr(r, "held", None)) else 1,
                                         self.committed_s(r) if r.move is not None else 0.0))

    def send_piece(self, r, kind, cell, k, L, v, side, x, y, h, t0):
        sid = self.send_step(r, "fs %%d R %.2f %.2f %.2f %.5f %.2f %.2f -" % (x, y, h, k, L, v))
        ex, ey, eh = arc_at(x, y, h, k, L)
        if cell is not None:
            self.cmenu.use(cell, r.name)
        self.counts["pieces"] += 1
        r.n_moves += 1
        return dict(kind=kind, cell=cell, turn=0.0, L=L, v=v, t0=self.t, p0=(x, y), h0=h, h1=float(eh),
                    end=(float(ex), float(ey)), phase="queued", n=r.n_moves, drive_id=sid, turn_id=None, t_drive=None,
                    adj_scale=1.0, rev=False, curve=True, k=k, side=side, x=x, y=y, h=h, t_plan=t0)

    def start_curve(self, r):
        """A curve robot with no piece running (the start, a coast after the last piece, a dodge, after a stop):
        the next piece from where it will be in a moment."""
        p, h = self.pos(r), self.heading(r)
        if getattr(r, "tilted", False) and self.tilt_recovery:
            r.back_off = None
            r.coast = None
            return self.recover_step(r)            # (e08, A3) the recovery tries, never towards the drop
        if r.back_off is not None:
            # its own front check STOPPED it (no dodge): back straight off first, as in stop-turn (a speed-zero moment)
            bo_, r.back_off = r.back_off, None
            res = self.track_backout(r) if (EDGE_BACKOUT and bo_.get("edge")) else None   # (e16, 7) its own track
            if res is None:
                res = self.back_move(r)
            if res is None and getattr(r, "tilted", False):
                res = self.back_move(r, inward=True)       # (11-05h) tilted at the edge: any back-off that gains room
            if res is not None:
                self.counts["backoffs"] += 1
                self.fallback(r, 0, "back off", "its own front stop: backs away before anything else")
                self.stopturn_move(r, res)
                self.why_zero(r, "back off after its own front stop")
                r.tilted = False
                return
            if getattr(r, "tilted", False):
                # (11-05h) tilted and no room to back: stand (never forward), tried again
                r.back_off = dict(t=self.t, h=self.heading(r))
                r.busy_until = self.t + 1.0
                if not r.stopped_hard:
                    self.trophy_break(r, "tilted and no room to back away: stands until it can back off")
                return
        co = r.coast if (r.coast and self.t - r.coast["t"] < self.coast_s()) else None
        lead = 0.3
        if r.__dict__.get("probe_ret"):
            res_r = self.probe_return(r)               # (e10, C2) back from a probe
            if res_r is not None:
                r.coast = None
                self.stopturn_move(r, res_r)
                return
        if self.probe_ahead:
            res_p = self.try_probe(r)                  # (e10, C2) the probe-ahead setting (off by default): curve
            if res_p is not None:                      # robots rarely stand, so it is tried between pieces too
                r.coast = None
                self.stopturn_move(r, res_p)
                return
        if co:
            ex, ey, eh = arc_at(p[0], p[1], h, co["k"], co["v"] * lead)
            x, y, h1, v0 = float(ex), float(ey), float(eh), co["v"]
        else:
            x, y, h1, v0 = p[0], p[1], h, 0.0
            lead = 0.2
        # (e25, fix 6; 4 Dec: the planner's pass was 1.34 s (median) all run, 27 times its aim, and the robots' 1.5 s
        # watchdog cut 352 of 3,673 moves) a standing robot for which no curve fits searched all ~240 candidate curves
        # again EVERY tick (profiled with two robots lost: 99.6 % of the pass). A search that found nothing is repeated
        # only when something it depends on changed (its pose, its lost state and shape, where the others are, the
        # keep-outs), or after one ladder dwell (the menu draws differ)
        memo_key = None
        if PLAN_MEMO and co is None:
            memo_key = (round(x), round(y), round(h1 / 5.0), r.lost is not None,
                        round(r.shape.extent() / 2.0) if (SHAPE and r.lost is not None) else 0,
                        tuple(sorted((o.name, round(q[0] / 2.0), round(q[1] / 2.0), o.move is not None)
                                     for o in self.R.values() if o is not r for q in (self.pos(o),) if q is not None)),
                        len(self.keepouts))
            m_ = r.__dict__.get("curve_fail")
            if m_ is not None and m_[0] == memo_key and self.t - m_[1] < self.rescue_dwell(r):
                self.counts["curve_search_skipped"] = self.counts.get("curve_search_skipped", 0) + 1
                res = None
            else:
                res = self.pick_curve(r, x, y, h1, self.t + lead, v0, budget=True)
                if res is not DEFER:
                    r.curve_fail = (memo_key, self.t) if res is None else None
        else:
            res = self.pick_curve(r, x, y, h1, self.t + lead, v0, budget=True)
        if res is DEFER:
            r.busy_until = self.t              # (e29) its search goes on next tick, where it stopped
            return
        if res is None and co is None and TRAIN_HOLD and r.__dict__.get("hold_on_lane"):
            # (e31b) it holds its place on the loop: the next pass tries again (the never-still rule's pause, then
            # train_crawl, still moves a robot that holds long)
            r.busy_until = self.t
            if r.__dict__.get("hold_t") is None or self.t - r.hold_t > 2.0:
                self.fallback(r, 3, "hold on loop", "every loop and lane piece refused: holds its place on the loop")
                self.counts["train_holds"] = self.counts.get("train_holds", 0) + 1
            r.hold_t = self.t
            self.why_zero(r, "train: holds its place on the loop (a robot ahead)")
            return
        if res is None:
            if co is not None:
                # nothing fits from the coast: a loop the way it is curving (it is rolling; stopping is worse)
                side = 1 if co["k"] >= 0 else -1
                for sd in (side, -side):
                    k, L = sd / LOOP_R, math.pi * LOOP_R / 2
                    tr = curve_traj(self.t + lead, [(x, y, h1, k, L, 4.0)], sd, m0=self.margin0(r))
                    if self.curve_ok(r, tr, gap_relax=PLAN_CC - HARD_CC, away=True):
                        res = ("loop", None, k, L, min(4.0, v_cap(k)), sd, tr)
                        self.fallback(r, 5, "loop (forced)", "nothing fits from the coast: loops on (never closer)")
                        break
            if res is None and STAGES and r.lost is not None and not getattr(r, "tilted", False):
                # (e21, 2) lost and no curve fits: a straight move that gains room for its shape (veer), else the pause
                # and search; never a stand by default
                r.coast = None
                self.lost_limit_step(r)
                return
            if res is None:
                # standing and no curve fits (an edge, a trap at the start): the stop-turn ladder (reverse, edge turn)
                r.coast = None
                self.why_zero(r, "no curve fits from a stand: stop-turn rung")
                res2 = self.pick(r)
                if res2 is DEFER:
                    r.busy_until = self.t              # (e22, 6) its search goes on next tick
                    return
                if res2 is None and EDGE_BACKOUT:
                    res2 = self.track_backout(r)       # (e16, 7: home 08:48) back along its own track, then re-plan
                if res2 is None:
                    r.busy_until = self.t + 1.0
                    if not r.stopped_hard:
                        self.trophy_break(r, "nothing fits from a spot too near the edge to turn")
                    return
                self.stopturn_move(r, res2)
                return
        kind, cell, k, L, v, side, tr = res
        if r.stopped_hard and (r.adj is None or r.adj["kind"] != "stop"):
            self.close_break(r)
        r.coast = None
        mv = self.send_piece(r, kind, cell, k, L, v, side, x, y, h1, self.t + lead)
        if tr is not None and getattr(tr, "blind", None):
            self.excursion_begin(r, mv, tr.blind, "blind curve")       # (e18, 5)
        r.move, r.queue, r.mode = mv, [], "move"
        r.hold_n = 0
        self.retraj_curve(r)
        self.pump(r)

    # -- (e10, the 7 Nov run 2 incident) the queue watch ---------------------------------------------------------
    def course(self, r):
        """The way r really goes: the camera's track over the last COURSE_S against its own pose's track over the same
        moments (both bend alike on a curve, so the difference is its own heading's error). Returns (deg, err_deg,
        source): its own heading turned by the error ("camera"), else the filter's heading, else its own (err None)."""
        if HEADING_CHECK == "derived" and r.lost is None and r.cam is not None and self.fresh(r):
            # (e32) the 3 s track; a 1.5 s reading only when it is far past any noise (a flipped heading: e21's 08:58
            # case was caught on 3 of 6 seeds on the 3 s track alone, 5 of 6 with this)
            short = self._course_win(r, COURSE_S)
            if short is not None and abs(short[1]) >= HEAD_FAST_DEG:
                return short
            long_ = self._course_win(r, HEAD_COURSE_S)
            if long_ is not None:
                return long_
        elif r.lost is None and r.cam is not None and self.fresh(r):
            c_ = self._course_win(r, COURSE_S)
            if c_ is not None:
                return c_
        if self.ekf_live(r):
            q = r.fp.pose(self.t)
            if q is not None:
                return float(q[2]), None, "filter"
        return self.heading(r), None, "own"

    def _course_win(self, r, S):
        """course() over the camera track of the last S seconds, or None (too few fixes, too short a chord)."""
        if True:
            h = [q for q in r.cam_hist if q[0] >= self.t - S]
            if len(h) >= 4 and math.dist(h[0][1:], h[-1][1:]) >= COURSE_MIN_CM:
                a = ((h[0][1] + h[1][1]) / 2, (h[0][2] + h[1][2]) / 2, (h[0][0] + h[1][0]) / 2)
                b = ((h[-1][1] + h[-2][1]) / 2, (h[-1][2] + h[-2][2]) / 2, (h[-1][0] + h[-2][0]) / 2)
                oa, ob = self.own_at(r, a[2]), self.own_at(r, b[2])
                dc = (b[0] - a[0], b[1] - a[1])
                if oa is not None and ob is not None:
                    do = (ob[0] - oa[0], ob[1] - oa[1])
                    if math.hypot(*do) >= 0.6 * math.hypot(*dc) and math.hypot(*dc) >= 0.6 * COURSE_MIN_CM:
                        err = wrap180(math.degrees(math.atan2(dc[1], dc[0]) - math.atan2(do[1], do[0])))
                        return wrap180(self.heading(r) + err), err, "camera"
        return None

    def course_gate(self, fixed, q):
        """(e32, MIRLT_HEADING_GATE=derived) fixed, or the q-th quantile of the course check's own recent readings
        (HEAD_GATE_N, at least 200) when that is larger: noise alone does not cross it (as the noise gates)."""
        if HEADING_CHECK != "derived":
            return fixed
        ce = self.__dict__.get("course_errs") or []
        if len(ce) < 200:
            return fixed
        c_ = self.__dict__.get("_cg")
        if c_ is None or self.t - c_[0] >= 1.0 or c_[1] != q:
            v = sorted(ce)[int(q * (len(ce) - 1))]
            c_ = self._cg = (self.t, q, v)
        return min(max(fixed, c_[2]), HEAD_FAST_DEG / 2.0)     # never above 30 deg: a wrong heading is not noise

    def off_track(self, mv, x, y, v_now, t_at):
        """How far (x, y) is ACROSS the running piece's path, at t_at (cm): a straight's side distance, a curve's
        distance from its circle (along the path does not count: the firmware ends the piece by its length)."""
        done = min(mv["L"], max(0.0, (t_at - mv["t_drive"]) * v_now))
        k = mv["k"]
        if abs(k) < 1e-4:
            hr = math.radians(mv["h"])
            return abs(math.cos(hr) * (y - mv["y"]) - math.sin(hr) * (x - mv["x"]))
        hr, R = math.radians(mv["h"]), 1.0 / abs(k)
        sg = 1.0 if k > 0 else -1.0
        cx, cy = mv["x"] - math.sin(hr) * sg * R, mv["y"] + math.cos(hr) * sg * R
        ex, ey, _ = arc_at(mv["x"], mv["y"], mv["h"], k, done)
        return min(abs(math.hypot(x - cx, y - cy) - R) + max(0.0, math.dist((x, y), (float(ex), float(ey))) - 2 * R),
                   math.dist((x, y), (float(ex), float(ey))))

    def real_segs(self, r, p, c):
        """The running piece's rest and its queued pieces, chained from where r really is (p) the way it really goes
        (c): where they would take it (curve_segs chains the queued ones from their PLANNED starts)."""
        mv = r.move
        sc = r.scale if r.scale > 0 else 1.0
        v = mv["v"] * sc
        done = (self.t - mv["t_drive"]) * max(0.5, v)
        rem = max(0.0, mv["L"] - done)
        x, y, h = p[0], p[1], c
        segs = []
        for k, L, vv in [(mv["k"], rem, v)] + [(q["k"], q["L"], q["v"] * sc) for q in r.queue]:
            if L > 0.2:
                segs.append((x, y, h, k, L, vv))
                ex, ey, eh = arc_at(x, y, h, k, L)
                x, y, h = float(ex), float(ey), float(eh)
        return segs, (r.queue[-1]["side"] if r.queue else mv["side"])

    def real_chain_end(self, r, p=None):
        """(e34) Where r's running piece and its queued pieces really end, chained from where it is (the fused
        position) the way it really goes (the camera's course when it has one): (x, y, heading) or None."""
        p = p if p is not None else self.pos(r)
        if p is None or r.move is None:
            return None
        c, err, _ = self.course(r)
        if err is None:
            c = self.heading(r)
        segs, _ = self.real_segs(r, p, c)
        if not segs:
            return (float(p[0]), float(p[1]), float(c))
        x, y, h, k, L, _ = segs[-1]
        ex, ey, eh = arc_at(x, y, h, k, L)
        return (float(ex), float(ey), float(eh))

    def steer_room(self, r, p, c):
        """(e34, MIRLT_OFFPLAN_STEER) Does the rest of r's pieces, driven from where it really is, keep the planner's
        own edge rule (steer_margin) at the fused position AND at the camera's own spot (alt_spot, with the camera's
        doubt), with its doubt now (unc, at the site's edge policy) and its stopping distance in the loop it coasts
        into? Returns (ok, room cm, segs)."""
        segs, side = self.real_segs(r, p, c)
        sp = r.move["v"] * (r.scale if r.scale > 0 else 1.0) if r.move is not None else None
        f_ = SR.edge_policy_factor(self.__dict__.get("edge_policy"))
        lt = self.lead_tab.get(r.name)
        ok, room = steer_margin(self.rect, p, segs, self.unc(r) * f_, sp, side, self.tracking, lt)
        q = self.alt_spot(r) if EDGE_WORSE else None
        if q is not None and segs:
            dx, dy = q[0] - p[0], q[1] - p[1]
            segs2 = [(x + dx, y + dy, h, k, L, v) for (x, y, h, k, L, v) in segs]
            ok2, room2 = steer_margin(self.rect, q, segs2, 2.45 * (self.trust[r.name].cam_sd or 1.0) * f_, sp, side,
                                      self.tracking, lt)
            ok, room = ok and ok2, min(room, room2)
        return ok, room, segs

    def queue_watch(self, r):
        """(e10, run 2 incident a, c) Every tick while a curve piece runs: is r where the piece says (the fused
        position, and the camera's own fix at its time: ACROSS the path, OFFPLAN_CM for OFFPLAN_S)? Do the piece's rest
        and the pieces queued behind it keep the edge rule from where it really is, the way it really goes? If not,
        the queued pieces are dropped and the piece re-aimed from the fused position (farc), or, with its own heading
        off the camera's course or too little of the piece left, it is stopped (its heading re-set first) and the next
        piece planned from where it stands. A long straight is checked all along against the camera this way."""
        mv = r.move
        if not self.queue_watch_on or mv is None or not mv.get("curve") or mv.get("t_drive") is None or \
                mv["phase"] != "drive" or r.lost is not None or r.silent or r.mode != "move":
            return
        if str(mv["kind"]).startswith(("probe", "recover", "unsure", "shuffle")):
            return
        p = self.pos(r)
        if p is None:
            return
        v_now = max(0.5, mv["v"] * (r.scale if r.scale > 0 else 1.0))
        d = self.off_track(mv, p[0], p[1], v_now, self.t)
        if r.cam is not None and self.fresh(r) and r.cam[0] >= mv["t_drive"]:
            d = max(d, self.off_track(mv, r.cam[1], r.cam[2], v_now, r.cam[0]))
        why = None
        if d > (self.offplan_gate(r, v_now) if OFFPLAN_SCATTER else self.noise_gate(OFFPLAN_CM)):
            mv.setdefault("qw_off_t", self.t)
            if self.t - mv["qw_off_t"] >= OFFPLAN_S:
                why = "off its piece by %.1f cm (the fused position)" % d
        else:
            mv.pop("qw_off_t", None)
        c, err, src = self.course(r)
        if err is not None and HEADING_CHECK == "derived" and abs(err) < HEAD_FAST_DEG:
            # (a reading past HEAD_FAST_DEG is a wrong heading, not noise: kept out of the noise record, or a robot
            # driving with a flipped heading would raise its own line to 180 deg)
            ce = self.__dict__.setdefault("course_errs", [])
            ce.append(abs(err))
            del ce[:-HEAD_GATE_N]
        # its own heading off the camera's course by COURSE_ERR_DEG for COURSE_ERR_S: the rest of the piece and the
        # queued ones are checked from where it really is, the way it really goes
        if err is not None and abs(err) >= self.course_gate(COURSE_ERR_DEG, 0.95):
            mv.setdefault("qw_err_t", self.t)
        else:
            mv.pop("qw_err_t", None)
        if why is None and mv.get("qw_err_t") is not None and self.t - mv["qw_err_t"] >= COURSE_ERR_S:
            segs, side = self.real_segs(r, p, c)
            if segs:
                tr = curve_traj(self.t, segs, side, m0=self.margin0(r))
                n_ref = self.counts.get("edge_refused", 0)
                ok = self.edge_ok(r, tr, getattr(tr, "v", None), away=True, stops=False)
                self.counts["edge_refused"] = n_ref
                if not ok:
                    why = "its piece%s from where it really is (going %.0f deg) would break the edge rule" % (
                        " and the %d queued" % len(r.queue) if r.queue else "", c)
        if why is None:
            return
        if self.t - mv.get("qw_t", -1e9) < 1.0:
            return
        mv["qw_t"] = self.t
        self.counts["queue_watch"] = self.counts.get("queue_watch", 0) + 1
        nq = len(r.queue)
        dropped_q = list(r.queue)
        for q in r.queue:
            st = r.steps.get(q["drive_id"])
            if st and st["status"] in ("queued_local", "sent", "acked", "started"):
                st["status"] = "dropped"
        r.queue = []
        own_h = self.heading(r)
        herr = abs(err) if err is not None else 0.0
        left_s = (mv["L"] - (self.t - mv["t_drive"]) * v_now) / v_now
        self.log("pose", dict(t=round(self.t, 2), robot=r.name, cam=self.cam_name(r), what="queue watch: " + why, d_cm=round(d, 2),
                              unc_cm=round(self.unc(r), 2)))
        if herr > self.course_gate(COURSE_RESET_DEG, 0.99):
            # its own heading is wrong (the piece runs in its own frame): set it from the camera's course, stop, and
            # plan the next piece from where it stands
            self.counts["queue_heading_resets"] = self.counts.get("queue_heading_resets", 0) + 1
            self.out(r, "fpose %.2f %.2f %.2f 1.0 3.0" % (p[0], p[1], c))
            if HEADING_CONFIRM:     # (e17, 2) the next move waits for a camera-confirmed heading
                r.hd_confirm = dict(t=self.t, why="off-plan heading re-set (%.0f deg)" % herr, tries=0, stage=None)
            self.event(r, "off plan", "%s; %d queued dropped; its own heading %.0f deg, the camera sees it go %.0f: "
                       "heading re-set, stopped, re-planned from where it is" % (why, nq, own_h, c))
            self.halt(r, "off plan: heading re-set")
            self.end_move(r)
            return
        res = self.pick_curve(r, p[0], p[1], c, self.t) if left_s > FARC_MIN_S else None
        if res is None and OFFPLAN_STEER and why.startswith("off its piece"):
            # (e34, MIRLT_OFFPLAN_STEER; 11 Dec 19:05: 155 of these halts in 67.6 min, each a 0.2-0.4 s stop) no re-aim
            # (too little of the piece left, or none found): steer, don't stop. The robot's queued pieces are dropped
            # without a stop (`hold`), the running piece finishes and the next one is handed over from where it really
            # ends (plan_next), unless the rest driven from where it really is (the fused spot and the camera's spot,
            # its doubt, its stopping distance in the loop it coasts into) could break the edge rule: only then halt
            ok_, room, segs_ = self.steer_room(r, p, c)
            if ok_ and (not segs_ or self.invariant_ok(r, curve_traj(self.t, segs_, mv["side"], m0=self.margin0(r)),
                                                       edge=False)):
                self.counts["offplan_steered"] = self.counts.get("offplan_steered", 0) + 1
                if nq:
                    self.control(r, "hold 0", "hold")
                    # (e34) a dropped piece the robot had already started (the hold and its start crossed) is taken
                    # on as the running piece instead of halted (on_step): kept here a few seconds
                    r.steer_dropped = dict(t=self.t, q={q["drive_id"]: q for q in dropped_q})
                mv["off_plan"] = True
                mv.pop("qw_off_t", None)
                self.event(r, "off plan", "%s; %d queued dropped without a stop: steered on, the next piece from where "
                           "it really is (%.1f cm of room to the edge rule from there)" % (why, nq, room))
                self.retraj_curve(r)
                return
            self.counts["offplan_edge"] = self.counts.get("offplan_edge", 0) + 1
            why += " (from where it really is the rest could break the edge rule: %.1f cm of room)" % room
        if res is None:
            self.event(r, "off plan", "%s; %d queued dropped: stopped, re-planned from where it is" % (why, nq))
            self.halt(r, "off plan")
            self.end_move(r)
            return
        kind, cell, k, L, v, side, _ = res
        self.counts["reaimed"] = self.counts.get("reaimed", 0) + 1
        self.event(r, "off plan", "%s; %d queued dropped: re-aimed from the fused position (farc, no stop)" % (why, nq))
        self.control(r, "farc %.5f %.1f" % (k, L), "farc")
        ex, ey, eh = arc_at(p[0], p[1], c, k, L)
        mv.update(k=k, L=L, x=p[0], y=p[1], h=c, end=(float(ex), float(ey)), h1=float(eh), side=side, t_drive=self.t,
                  kind=mv["kind"] + "+offplan")
        mv.pop("qw_off_t", None)
        if cell is not None:
            self.cmenu.use(cell, r.name)
        self.retraj_curve(r)

    def predicted_end(self, r):
        """(e10) Where the running piece really ends: its rest from the fused position the way it really goes."""
        mv, p = r.move, self.pos(r)
        if mv is None or p is None or not self.queue_watch_on or not mv.get("curve") or mv.get("t_drive") is None:
            return mv["end"] if mv is not None else p
        c, err, _ = self.course(r)
        if err is None:
            c = self.heading(r)
        segs, _ = self.real_segs(r, p, c)
        if not segs:
            return p
        x, y, h, k, L, _ = segs[0]
        ex, ey, _ = arc_at(x, y, h, k, L)
        return float(ex), float(ey)

    def start_check(self, r):
        """(e10, run 2 incident d) Before its first move: a robot whose middle is not START_EDGE_CM inside the board by
        the camera (over the edge, or too near it to turn) is held with a plain message, checked again every 2 s,
        and starts once it is START_CLEAR_CM in (a person moved it). True: it may start."""
        if not self.start_edge or r.__dict__.get("start_ok"):
            return True
        if r.cam is None or not self.fresh(r):
            p = self.pos(r)
            if p is None:
                return False
        else:
            p = (r.cam[1], r.cam[2])
        # (e13) where the workspace is limited to the readable area, the start check judges the table's own edge; a
        # robot outside the readable area is the stray return's (it comes back), not a robot at an edge
        lim = self.ws is not None and getattr(self.ws, "limited", False)
        ed = (lambda x_, y_: self.ws.edge_dist(x_, y_, raw=True)) if lim else (lambda x_, y_: edge_dist(self.rect, x_, y_))
        e = ed(*p)
        h = r.cam[3] if (r.cam is not None and r.cam[3] is not None) else (self.heading(r) if r.own is not None else None)
        if h is None:
            ec = e - HALF                    # heading unknown: the body's circle
        else:
            hr = math.radians(h)
            ec = min(ed(p[0] + a * math.cos(hr) - b * math.sin(hr),
                        p[1] + a * math.sin(hr) + b * math.cos(hr))
                     for a in (-BODY / 2, BODY / 2) for b in (-BODY / 2, BODY / 2))
        held = r.__dict__.get("start_held")
        rec = r.__dict__.get("start_recovering")
        if ec >= (START_CLEAR_CM if (held or rec) else START_CORNER_CM) and not (rec and getattr(r, "tilted", False)):
            r.start_ok = True
            if held:
                self.event(r, "start check", "now %.0f cm inside the board's edge: it starts" % e)
                self.close_break(r)
            elif rec:
                self.counts["start_freed"] = self.counts.get("start_freed", 0) + 1
                self.event(r, "start check", "freed itself: now %.0f cm inside the board's edge, it starts" % e)
            return True
        if self.start_mode == "recover" and self.tilt_recovery and not held:
            # (Nick 7 Nov) first it tries to free itself, as a robot that tilts at an edge during a run does
            # (recover_step: straight back when backing is inward by the camera and its own pose, then a reverse to
            # each side, then a short inward pivot); recover_step itself holds and asks a person when nothing safe
            # remains, and tries again later
            if not rec:
                r.start_recovering = self.t
                self.counts["start_recover"] = self.counts.get("start_recover", 0) + 1
                where = "its middle is over the edge" if e < 0 else ("part of its body is over the edge" if ec < 0
                                                                     else "it is right at the edge")
                self.event(r, "start check", "%s starts at the board's edge: %s (the camera puts its middle %.1f cm "
                           "from the edge). It tries to free itself first (backing straight inward if the camera and "
                           "its own pose agree that is inward); a person is asked only if that fails." % (
                               r.name, where, e))
            dev = self.tilt_dev(r)
            if dev is not None and dev > SR.tilt_limits()["stand_tilt_deg"]:
                return True                  # it reads a tilt: hung; its tilt watch starts the same recovery as in a run
            if not getattr(r, "tilted", False):
                if r.__dict__.get("start_tried"):
                    # its recovery said it backed off but it is still at the edge (a hung robot's wheels turn, its
                    # body stays): from here the run's own edge rules take it, as for a robot hung during a run (the
                    # edge trap's reverse, the corner shuffle, the unsure step: none of them ever goes outward)
                    r.start_ok = True
                    self.event(r, "start check", "its recovery tries are done and it is still %.0f cm from the edge: "
                               "the run's own edge rules take it from here" % e)
                    return True
                r.start_tried = True
                r.tilted = True              # the recovery tries run through start_move / start_curve
                r.back_off = dict(t=self.t, h=self.heading(r))
            return True
        if not held:
            r.start_held = self.t
            self.counts["start_held"] = self.counts.get("start_held", 0) + 1
            where = "its middle is over the edge" if e < 0 else ("part of its body is over the edge" if ec < 0 else
                                                                 "it is right at the edge")
            msg = ("%s starts at the board's edge: %s (the camera puts its middle %.1f cm from the edge). It will not "
                   "move. Please move it a hand's width (10 cm) onto the board; it starts by itself once it is there." % (
                       r.name, where, e))
            self.event(r, "start check", msg)
            self.trophy_break(r, "starts at the edge: held until moved in")
            if self.attended:
                self.ask(r, msg, ("I moved it in", ))
            else:
                self.want_picture(r, "starts at the edge")
        r.busy_until = self.t + 2.0
        return False

    def plan_next(self, r):
        """While a piece runs: the next one from its planned end, queued on the robot so they run into each other."""
        mv = r.move
        if (r.__dict__.get("late") is not None and not (FLOW_FIXES and r.late.get("scale", 0.0) > 0.0)) or \
                r.__dict__.get("hd_confirm") is not None:
            return                  # (e17, 2) slowed / waiting on late fixes, or its heading in doubt: nothing queued
                                    # (coord, MIRLT_FLOW_FIXES: slowed but still driving, the next piece is queued)
        v_now = max(0.5, mv["v"] * (r.scale if r.scale > 0 else 1.0))
        real_end = None             # (e34) set when off plan and steering on
        if self.pose_rule != "wait2s" and mv.get("t_drive") is not None:
            # (e08, A1) the next piece is chained from this one's PLANNED end only while the robot is where the plan
            # says (the fused position: the camera, latency-compensated); off it by more than SURE_TOL_CM, nothing is
            # queued: the piece runs out (coast) and the next one starts from where the robot really is
            done = (self.t - mv["t_drive"]) * v_now
            ex, ey, _ = arc_at(mv["x"], mv["y"], mv["h"], mv["k"], min(mv["L"], max(0.0, done)))
            p = self.pos(r)
            off_ = math.hypot(p[0] - float(ex), p[1] - float(ey)) if p is not None else 0.0
            if FLOW_FIXES and p is not None:
                # (coord) only ACROSS its path counts (simulator: 84 % of off-plan stops were along it, under 4 cm
                # across: timing, which the reservations' slack covers; the firmware ends a piece by its length)
                off_ = self.off_track(mv, p[0], p[1], v_now, self.t)
            if p is not None and off_ > SR.SURE_TOL_CM + PLAN_M0:
                if not mv.get("off_plan"):
                    mv["off_plan"] = True
                    self.counts["off_plan"] = self.counts.get("off_plan", 0) + 1
                    self.log("pose", dict(t=round(self.t, 2), robot=r.name, cam=self.cam_name(r), what="off plan: next piece from the "
                                          "fused position", d_cm=round(math.hypot(p[0] - float(ex), p[1] - float(ey)), 2),
                                          unc_cm=round(self.unc(r), 2)))
                if not OFFPLAN_HANDOVER:
                    return
                # (e34, MIRLT_OFFPLAN_STEER) the next piece handed over from where the robot REALLY ends (its running
                # piece and the queued ones chained from the fused position, the way it really goes), so it does not
                # run out and stand while the next piece is planned
                real_end = self.real_chain_end(r, p)
                if real_end is None:
                    return
        if mv.get("t_drive") is not None:
            t_end = mv["t_drive"] + mv["L"] / v_now
        else:
            t_end = self.t + 0.3 + mv["L"] / v_now
        t_end = max(t_end, self.t + 0.2)
        if HORIZON:
            t_end += sum(q["L"] / max(0.5, q["v"]) for q in r.queue)     # (e26) after every piece already queued
        last = r.queue[-1] if r.queue else mv
        x, y, h = last["end"][0], last["end"][1], last["h1"]
        if OFFPLAN_HANDOVER and real_end is not None:
            x, y, h = real_end
            self.counts["offplan_handover"] = self.counts.get("offplan_handover", 0) + 1
        res = self.pick_curve(r, x, y, h, t_end, mv["v"], loop_side=None, budget=True)
        if res is DEFER:
            # (e29) the search goes on next tick (the robot still has its horizon to drive)
            if not (YIELD_LOOP or GIVE_WAY):
                return              # e29-e35: nothing else (not even the pass's percentile is read: its cache)
            lead_ = (self.pass_p95() or TICK_S) + H_LAT_S
            soon_ = r.lost is None and t_end - self.t <= lead_ and not (OFFPLAN_HANDOVER and real_end)
            if GIVE_WAY and soon_ and last.get("kind") == "give way":
                # (e37) a give-way arc about to end while the search is paused: the next give-way arc from its end,
                # checked in full now (ten candidates), so it does not run out and stand; the search starts again
                g_ = self.give_way_gen(r, [x, y, h, t_end], self.margin0(r))
                try:
                    while True:
                        next(g_)
                except StopIteration as e_:
                    res = e_.value
                if res is None:
                    return
                r.pc_gen = None
            elif not (YIELD_LOOP and soon_) or last.get("kind") == "give way":
                return
            else:
                # (e37, MIRLT_YIELD_LOOP; simulator, three robots: 60 % of the pieces that ran out did so while this
                # search was paused for the pass's budget) what it has left to drive is shorter than one more pass and
                # the link's latency: it circles in its own reserved disc meanwhile, as when nothing fits (never
                # stops); the search starts again from the loop's end
                r.pc_gen = None
                res = None
                self.counts["yield_loops"] = self.counts.get("yield_loops", 0) + 1
        if res is None and last.get("kind") == "give way":
            return                  # (e37) a give-way arc reserved no loop disc to circle in: it ends in its stop
        if res is None:
            side = last["side"]
            k, L = side / LOOP_R, math.pi * LOOP_R / 2
            res = ("loop", None, k, L, min(5.0, v_cap(k)), side, None)
            self.counts["loops"] += 1
            self.fallback(r, 4, "loop", "nothing fits: circles in its own reserved disc (never stops)")
        kind, cell, k, L, v, side, tr_n = res
        nx = self.send_piece(r, kind, cell, k, L, v, side, x, y, h, t_end)
        if tr_n is not None and getattr(tr_n, "blind", None):
            self.excursion_begin(r, nx, tr_n.blind, "blind curve (queued)")     # (e18, 5)
        r.queue.append(nx)
        self.retraj_curve(r)
        self.pump(r)

    def curve_segs(self, r, scale=None):
        """The rest of r's curve plan as segments from where it is now: (x, y, h, k, L, v) ..., and its loop side."""
        p, h = self.pos(r), self.heading(r)
        mv = r.move
        sc = r.scale if scale is None else scale
        if mv is None:
            co = r.coast
            if co and self.t - co["t"] < self.coast_s():
                return [(p[0], p[1], h, co["k"], co["v"] * max(0.0, self.coast_s() - (self.t - co["t"])), co["v"])], \
                    (1 if co["k"] >= 0 else -1)
            return [], 1
        v = mv["v"] * sc
        done = (self.t - mv["t_drive"]) * v if mv.get("t_drive") is not None else 0.0
        rem = max(0.0, mv["L"] - done)
        segs = [(p[0], p[1], h, mv["k"], rem, v)] if rem > 0.2 else []
        side = mv["side"]
        for q in r.queue:
            segs.append((q["x"], q["y"], q["h"], q["k"], q["L"], q["v"] * sc))
            side = q["side"]
        return segs, side

    def retraj_curve(self, r):
        p = self.pos(r)
        segs, side = self.curve_segs(r)
        if not segs:
            r.traj = Traj.stand(self.t, *p, m=self.margin0(r))
            return
        last_ = r.queue[-1] if r.queue else r.move
        if GIVE_WAY and last_ is not None and last_.get("kind") == "give way":
            # (e37) a give-way arc reserves no loop disc: its path, what it rolls on in its coast, and its stop
            x_, y_, h_, k_, L_, v_ = segs[-1]
            segs = segs[:-1] + [(x_, y_, h_, k_, L_ + max(0.5, v_) * self.coast_s(), v_)]
            r.traj = curve_traj(self.t, segs, side, m0=self.margin0(r), tail=False)
            return
        r.traj = curve_traj(self.t, segs, side, m0=self.margin0(r),
                            bubble_grow=BLIND_PER_CM if r.lost is not None else 0.0)

    def curve_pts(self, r, scale=None, bend=None, H=REFLEX_H_S, dt=REFLEX_STEP_S):
        """Where a curve robot will be over the next H s (positions every dt): its pieces in order, then its loop;
        bend = (k, L): the running piece bent now (farc) to curvature k for L cm, then its loop that way."""
        ts = np.arange(0.0, H + 1e-9, dt)
        p, h = self.pos(r), self.heading(r)
        mv = r.move
        coasting = bool(r.coast and self.t - r.coast["t"] < self.coast_s())
        if (mv is None and not coasting) or (mv is not None and mv["phase"] != "drive" and not coasting) or \
                r.lost_hold:
            return np.tile(np.array(p, float), (len(ts), 1)), 0.0
        sc = r.scale if scale is None else scale
        if mv is None or mv["phase"] != "drive":
            v = r.coast["v"]
            sched = [(r.coast["k"], v * max(0.0, self.coast_s() - (self.t - r.coast["t"])))]
            side = 1 if r.coast["k"] >= 0 else -1
        else:
            v = mv["v"] * sc
            if bend is not None:
                sched = [(bend[0], bend[1])]
                side = 1 if bend[0] >= 0 else -1
            else:
                done = (self.t - mv["t_drive"]) * v if mv.get("t_drive") is not None else 0.0
                sched = [(mv["k"], max(0.0, mv["L"] - done))] + [(q["k"], q["L"]) for q in r.queue]
                side = (r.queue[-1] if r.queue else mv)["side"]
        sched.append((side / LOOP_R, 1e9))
        s_all = v * ts
        out = np.empty((len(ts), 2))
        x, y, hh, s0 = p[0], p[1], h, 0.0
        j = 0
        for k, L in sched:
            sel = (s_all >= s0 - 1e-9) & (s_all <= s0 + L + 1e-9)
            idx = np.nonzero(sel)[0]
            if len(idx):
                xs, ys, _ = arc_at(x, y, hh, k, s_all[idx] - s0)
                out[idx, 0], out[idx, 1] = xs, ys
            ex, ey, eh = arc_at(x, y, hh, k, min(L, s_all[-1] - s0 + 1.0) if L > 1e8 else L)
            x, y, hh = float(ex), float(ey), float(eh)
            s0 += L
            j += 1
            if s0 > s_all[-1]:
                break
        return out, v

    def try_adjust_curve(self, a, other, pred_before):
        """A curve robot's avoidance: slower (never under v_min) or faster, then a bend (farc, smallest first), then a
        bend at the slowest; the first that keeps every predicted gap (and, for a bend, the edges, the keep-outs and the
        others' reservations at the reflex's gap) is applied. Nothing keeps it: the bend that leaves the most room (no
        stop) unless the circles would touch within HARD_T_S."""
        mv = a.move
        if mv is None:
            return False
        v = mv["v"]
        other_moves = self.moving(other)
        cands = []
        if other_moves:
            for sfac in SPEED_OPTIONS:
                sc = max(sfac, self.v_min / max(v, 0.1))
                if v * sc > v_cap(mv["k"]) or abs(sc - a.scale) < 0.01 or (sc < 1 and v * a.scale <= self.v_min):
                    continue
                cands.append(("speed", sc, None))
        for kk in AVOID_K:
            cands.append(("bend", a.scale, (kk, 25.0)))
        for kk in AVOID_K:
            cands.append(("bend", max(self.v_min / max(v, 0.1), 0.0) if v > self.v_min else a.scale, (kk, 25.0)))
        best = None
        p, h = self.pos(a), self.heading(a)
        for kind, sc, bend in cands:
            pts, vv = self.curve_pts(a, scale=sc, bend=bend)
            g, o2, tm = self.worst_for(a, pts)
            ok_geo = True
            if bend is not None:
                side = 1 if bend[0] >= 0 else -1
                tr = curve_traj(self.t, [(p[0], p[1], h, bend[0], bend[1], max(0.5, v * sc))], side,
                                m0=self.margin0(a))
                ok_geo = self.curve_ok(a, tr, gap_relax=PLAN_CC - REFLEX_CC, away=True)
            if ok_geo and (best is None or g > best[0]):
                best = (g, kind, sc, bend, o2)
            if g >= 0.5 and ok_geo:
                self.apply_curve(a, other, kind, sc, bend, pred_before, g + self.need(a, o2) if o2 else 99.0)
                return True
        if best is not None:
            g, kind, sc, bend, o2 = best
            hard = g + (self.need(a, o2) if o2 else REFLEX_CC) < HARD_CC
            if not hard:
                self.apply_curve(a, other, kind + " (best)", sc, bend, pred_before,
                                 g + self.need(a, o2) if o2 else 99.0)
                return True
        return False

    def apply_curve(self, a, other, kind, scale, bend, pred_before, pred_after):
        self.ev_id += 1
        ev = dict(id=self.ev_id, t=self.t, actor=a.name, other=other.name, kind=kind, scale=scale,
                  steer=None, pred_before=pred_before, pred_after=pred_after,
                  method="farc" if bend else "fspd", clear_since=None, min_cc=float("inf"), bend=bend)
        a.adj = ev
        key = "bend" if bend else "speed"
        self.counts["reflex"][key] = self.counts["reflex"].get(key, 0) + 1
        if abs(scale - a.scale) > 0.005:
            self.control(a, "fspd %.2f" % scale, "fspd")
            a.scale = scale
        if bend is not None:
            p, h = self.pos(a), self.heading(a)
            self.control(a, "farc %.5f %.1f" % bend, "farc")
            mv = a.move
            for q in a.queue:
                st = a.steps.get(q["drive_id"])
                if st:
                    st["status"] = "dropped"
            a.queue = []
            ex, ey, eh = arc_at(p[0], p[1], h, bend[0], bend[1])
            mv.update(k=bend[0], L=bend[1], x=p[0], y=p[1], h=h, end=(float(ex), float(ey)), h1=float(eh),
                      side=1 if bend[0] >= 0 else -1, t_drive=self.t, kind=mv["kind"] + "+bend")
        self.retraj_curve(a)

    def arc_fit(self, r, mv):
        """(11-05d) The curves' calibration, discovered from the run (CLAUDE.md: discover, don't pre-map): the camera's
        spots along a finished curve piece fitted with a circle (its last 80 %: the start bends from the last piece);
        k ratio = the fitted curvature / the one asked, length ratio = the camera's arc (angle swept x radius) / the
        length asked. Logged (arcfit.csv); medians are saved on the robot when it parks (arc_save)."""
        pts, r.arc_pts = r.arc_pts, []
        k, L = mv["k"], mv["L"]
        if "bend" in mv["kind"]:
            return
        f = fit_arc_points(pts, k, L)
        if f is None:
            return
        kr, dr, R = f
        r.arc_fits.append((kr, dr))
        if STEADY_LEARN:
            self.steady_arc(r, kr, None)                          # (e28, A) its curvature joins the running estimate
        if CURVE_LIVE:
            self.curve_live(r, kr, dr)
        self.log("arcfit", dict(t=round(self.t, 2), robot=r.name, k=round(k, 5), L=round(L, 1), v=round(mv["v"], 2),
                                R_fit=round(R, 2), k_ratio=round(kr, 4), length_ratio=round(dr, 4), n=len(pts)))

    def curve_live(self, r, kr, dr):
        """(e19, Nick 12 Nov) One fitted curve piece: the robot's own response (the fit over the scale in use when it
        drove) joins this session's fleet record; the fleet's median is applied LIVE to every robot (set, never saved)
        once it is sure (arc_agree's rule: ARC_FIT_MIN pieces, 95 % half-width under ARC_FIT_CI) and it differs from
        the value in use by more than its own half-width. A robot gets its own median only when its pieces differ from
        the rest's (Mann-Whitney U, two-sided p < CURVE_OWN_P, both sides ARC_FIT_MIN pieces)."""
        use = r.__dict__.get("arc_live") or r.arc_scales or (1.0, 1.0)
        r.__dict__.setdefault("arc_resp", []).append((kr / use[0], dr / use[1]))
        allr = [(o, q) for o in self.R.values() for q in o.__dict__.get("arc_resp", [])]
        if len(allr) < ARC_FIT_MIN or len(allr) % 5:
            return
        for o in self.R.values():
            if o.mode in ("gone", "out") or not o.curve:
                continue
            own = o.__dict__.get("arc_resp", [])
            rest = [q for oo, q in allr if oo is not o]
            src, pts = "the fleet's", [q for _, q in allr]
            if len(own) >= ARC_FIT_MIN and len(rest) >= ARC_FIT_MIN:
                try:
                    from scipy.stats import mannwhitneyu
                    pv = float(mannwhitneyu([q[0] for q in own], [q[0] for q in rest], alternative="two-sided").pvalue)
                except Exception:  # noqa: BLE001
                    pv = 1.0
                if pv < CURVE_OWN_P:
                    src, pts = "its own (p %.3f against the rest)" % pv, own
            res = arc_summary(pts)
            if res is None:
                continue
            fk, hk, fd, hd, n = res
            ok, ks, ds = arc_agree(res, (1.0, 1.0))
            cur = o.__dict__.get("arc_live") or o.arc_scales or (1.0, 1.0)
            # the change is real only past the estimate's own half-width (in scale units: hw / f^2)
            if not ok or (abs(ks - cur[0]) <= hk / fk ** 2 and abs(ds - cur[1]) <= hd / fd ** 2):
                continue
            o.arc_live = (round(ks, 4), round(ds, 4))
            self.out(o, "set arc_k_scale %.4f" % ks)
            self.out(o, "set arc_d_scale %.4f" % ds)
            self.counts["curve_live_sets"] = self.counts.get("curve_live_sets", 0) + 1
            self.event(o, "curves live", "%s curve response this session from %d pieces: curvature x%.3f (+-%.3f), "
                       "length x%.3f (+-%.3f): arc_k_scale %.4f -> %.4f, arc_d_scale %.4f -> %.4f, set for this run "
                       "(not saved)" % (src, n, fk, hk, fd, hd, cur[0], ks, cur[1], ds))

    def arc_result(self, r):
        """(median k ratio, its 95 % half-width, median length ratio, its half-width, n) or None."""
        return arc_summary(r.arc_fits)

    def adj_watch_curve(self, a, ev):
        o = self.R[ev["other"]]
        if ev["kind"] == "stop" and self.t - ev["t"] >= 0.6:
            pts, _ = self.curve_pts(a, scale=1.0)
            if self.worst_for(a, pts)[0] < 2.0:
                # a full stop lasts only until a new piece goes away (as in stop-turn): from the stand
                self.halt(a, "after the hard stop: a new piece away from %s" % o.name)
                self.end_move(a)
                a.busy_until = self.t
                return
        if ev.get("bend") is not None and abs(ev["scale"] - 1.0) < 0.01:
            self.close_adj(a, "bent")
            return
        pts, _ = self.curve_pts(a, scale=1.0)
        g, _, _ = self.worst_for(a, pts)
        if g >= 2.0:
            if ev["clear_since"] is None:
                ev["clear_since"] = self.t
            elif self.t - ev["clear_since"] >= CLEAR_HOLD_S:
                a.scale = 1.0
                self.control(a, "fspd 1.00", "fspd")
                self.retraj_curve(a)
                self.close_adj(a, "clear")
        else:
            ev["clear_since"] = None
            if self.t - ev["t"] > 0.4:
                pts, _ = self.curve_pts(a)
                gc, oc, tm = self.worst_for(a, pts)
                if gc < 0 and oc is not None:
                    pb = gc + self.need(a, oc)
                    self.close_adj(a, "escalated")
                    if not self.try_adjust_curve(a, oc, pb) and pb < HARD_CC and tm <= HARD_T_S:
                        self.curve_stop(a, oc, pb)

    def curve_stop(self, a, other, pred):
        """The last resort: nothing keeps the circles apart within HARD_T_S: fspd 0 (a speed-zero moment, logged)."""
        self.ev_id += 1
        ev = dict(id=self.ev_id, t=self.t, actor=a.name, other=other.name, kind="stop", scale=0.0, steer=None,
                  pred_before=pred, pred_after=pred, method="fspd", clear_since=None, min_cc=float("inf"), bend=None)
        a.adj = ev
        self.counts["reflex"]["stop"] = self.counts["reflex"].get("stop", 0) + 1
        self.trophy_break(a, "reflex hard stop: %s predicted %.1f cm from %s in %.1f s" % (a.name, pred, other.name,
                                                                                           HARD_T_S))
        self.why_zero(a, "reflex hard stop")
        self.control(a, "fspd 0.00", "fspd")
        a.scale = 0.0
        self.retraj_curve(a)

    def moving(self, o):
        if o.curve and (o.move is None or o.move.get("curve")):
            return o.move is not None and o.move["phase"] == "drive" and o.scale > 0 or bool(
                o.coast and self.t - o.coast["t"] < self.coast_s())
        return self.motion(o)[2] > 0

    def stopturn_move(self, r, res):
        """A stop-turn move (T + D steps) for a curve robot that cannot curve from where it stands."""
        kind, cell, turn, L, v, tr = res
        p, h = self.pos(r), self.heading(r)
        h1 = wrap180(h + turn)
        rev = kind in ("back off", "reverse", "shuffle back", "probe return", "stray return back")
        mv = dict(kind=kind, cell=None, turn=turn, L=L, v=v, t0=self.t, p0=p, h0=h, h1=h1, end=tr.end,
                  phase="turn", n=r.n_moves + 1, drive_id=None, turn_id=None, t_drive=None, adj_scale=1.0, rev=rev,
                  track_back=bool(getattr(tr, "track_back", False)))
        if abs(turn) >= 3.0:
            mv["turn_id"] = self.send_step(r, "fs %%d T %.2f -" % h1)
        if L > 0:
            mv["drive_id"] = self.send_step(r, "fs %%d D %.2f %.2f %.2f %.2f %.2f %.2f %d -" % (
                p[0], p[1], tr.end[0], tr.end[1], h1, v, 1 if rev else 0))
        if self.empty_move(r, mv, p, kind):
            return
        if kind == "probe":
            r.probe_active = dict(cells=r.__dict__.pop("probe_cells", []), p0=p, t=self.t)
        r.move, r.traj, r.mode, r.queue = mv, tr, "move", []
        r.n_moves += 1
        self.why_zero(r, "%s (stop-turn rung: no curve fits from there)" % kind)
        self.pump(r)

    def curve_step_over(self, r, sid, state, info):
        """A curve piece ended: done -> the queued piece runs on (no stop) or the robot coasts and the next piece is
        planned at once; dodged -> a keep-out (felt) and the next piece from the dodge; anything else stopped it."""
        mv = r.move
        if mv is None:
            return
        if sid != mv.get("drive_id"):
            if state in ("failed", "dropped"):
                r.queue = [q for q in r.queue if q["drive_id"] != sid]
            return
        p = self.pos(r)
        self.log("moves", dict(t=round(mv["t0"], 2), robot=r.name, n=mv["n"], kind=mv["kind"],
                               cell=CurveMenu.label(mv["cell"]) if mv["cell"] else "",
                               turn_deg=round(math.degrees(mv["k"] * mv["L"]), 1), length_cm=round(mv["L"], 1),
                               speed=round(mv["v"], 2), x0=round(mv["x"], 1), y0=round(mv["y"], 1),
                               x1=round(mv["end"][0], 1), y1=round(mv["end"][1], 1),
                               est_s=round(mv["L"] / max(0.5, mv["v"]), 2), dur_s=round(self.t - mv["t0"], 2),
                               result="done" if state == "done" else "%s: %s" % (state, info),
                               end_err_cm=round(math.dist(p, mv["end"]), 2) if p and state == "done" else "",
                               own_vs_cam_cm="", cam_x=round(r.cam[1], 1) if r.cam else "",
                               cam_y=round(r.cam[2], 1) if r.cam else "", style="curve",
                               curvature=round(mv["k"], 5)))
        if state == "done":
            if STEADY_LEARN:
                self.steady_piece(r, mv)               # (e28, A) the piece's length, from its own wheels
            self.arc_fit(r, mv)
            if r.queue:
                nx = r.queue.pop(0)
                nx["phase"], nx["t0"] = "drive", self.t
                if nx.get("t_drive") is None:
                    nx["t_drive"] = self.t
                r.move = nx
                self.retraj_curve(r)
                return
            r.coast = dict(t=self.t, k=mv["k"], v=max(2.0, mv["v"] * (r.scale if r.scale > 0 else 1.0)), dodge=False)
            self.why_zero(r, "coast ran out (the next piece was late)")
        elif state == "failed" and "dodged" in info:
            self.counts["dodges"] += 1
            self.event(r, "dodge", "its own front check: %s (no stop)" % info)
            k = DODGE_K if "left" in info else -DODGE_K
            self.felt(r, info.replace("dodged obstacle", "obstacle"))
            r.back_off = None
            r.coast = dict(t=self.t, k=k, v=4.0, dodge=True)
            self.why_zero(r, "dodge coast ran out")
        else:
            r.coast = None
            if "virtual border" in info:
                self.border_fire(r, info)
            if STALL_GUARD and info.startswith("stall "):
                # (e32) firmware 2026-12-11e32's stall cut ended the step
                self.stall_cut(r, "both" if "both" in info else "left" if "left" in info else "right", "firmware",
                               ended=True)
            elif "tilted" in info:
                self.tilt_trip(r, info)
                self.why_zero(r, "its own tilt stop")
            elif "obstacle" in info or "plywood edge" in info:
                self.event(r, "front stop", "its own %s stopped the step: %s" % (
                    "front sensor" if "obstacle" in info else "edge guard", info))
                if SIDE_HEADING and "plywood edge" in info and not mv.get("rev"):
                    self.edge_guard_heading(r, info)        # (e29) the guard's drop ahead says where its nose points
                self.felt(r, info)
                self.why_zero(r, "its own %s" % ("front stop" if "obstacle" in info else "edge guard"))
            elif "watchdog" in info:
                self.event(r, "watchdog", "its watchdog stopped the step (nothing heard from the Pi)")
                self.why_zero(r, "watchdog (nothing heard from the Pi)")
            elif state == "failed":
                self.event(r, "step failed", info)
                self.why_zero(r, "step failed: %s" % info[:40])
        for q in r.queue:
            st = r.steps.get(q["drive_id"])
            if st and st["status"] in ("queued_local", "sent", "acked", "started"):
                st["status"] = "dropped"
        r.queue = []
        r.move = None
        r.controls = [c for c in r.controls if c["kind"] != "farc"]   # a bend for the piece that ended: not resent
        if r.adj is not None:
            self.close_adj(r, "move ended")
        if r.coast is None:
            r.scale = 1.0
        if r.mode == "move":
            r.mode = "idle"
        r.busy_until = self.t
        self.retraj_curve(r)

    # -- battery, parking ----------------------------------------------------------------------------------------
    # -- (e31b) a failed wheel; the calibration guard ---------------------------------------------------------------
    def on_wheels(self, name, t, wl_rpm, wr_rpm, step_on, cmd=None):
        """(e31b, MIRLT_WHEEL_FAIL) One RAW row's wheel speeds while a step runs (step_on): counted into the robot's
        current WHEEL_WIN_S window (each wheel turning = over 1 rpm); a full window is judged in the next tick.
        (e32) Every row also goes to the stall guard first (stall_watch, MIRLT_STALL_GUARD)."""
        if STALL_GUARD:
            r0 = self.R.get(name)
            if r0 is not None:
                if cmd is not None:
                    r0.cmd_cols = True             # (e33) its firmware sends the commanded rpm (2026-12-12e33)
                self.stall_watch(r0, t, wl_rpm, wr_rpm, step_on, cmd)
        if not WHEEL_FAIL:
            return
        r = self.R.get(name)
        if r is None or not step_on or r.mode in ("out", "gone") or r.__dict__.get("wheel_failed"):
            return
        w = r.__dict__.get("wheel_win")
        if w is None or t - w["t_last"] > 5.0:
            # a new window (one after a long break starts afresh: the time counted is time with steps running)
            w = r.wheel_win = dict(t0=t, t_last=t, run_s=0.0, n=0, l=0, r=0)
        w["run_s"] += min(0.2, max(0.0, t - w["t_last"]))
        w["t_last"] = t
        w["n"] += 1
        w["l"] += abs(wl_rpm) > 1.0
        w["r"] += abs(wr_rpm) > 1.0
        if w["run_s"] >= WHEEL_WIN_S and w["n"] >= 50:
            if WHEEL_BLOCKED_SKIP and r.__dict__.get("blocked_t", -1e9) >= self.t - (t - w["t0"]) - 1.0 and \
                    max(w["l"], w["r"]) / w["n"] < WHEEL_MOVING_MIN:
                # (e31c-2, the 11 Dec 08:31 analysis: Left's left encoder froze while its right wheel turned and the
                # gyro showed it pivoting, 19-25 cm from Center with front stops seeing Center's face: a REAL stall)
                # only a window where BOTH wheels were held is excused; one wheel frozen while the other turns is judged
                # (e31c, home 11 Dec 08:31: Left pressed against the parked Center, its drives timing out and its
                # front sensor 10 cm from Center, was called a failed wheel) a window in which the robot was held
                # (a front stop, a contact, a tilt) says nothing about its wheels: not judged
                self.log("wheels", dict(t=round(self.t, 2), robot=r.name, left_share=round(w["l"] / w["n"], 3),
                                        right_share=round(w["r"] / w["n"], 3), ratio=-1, rows=w["n"], skipped="held"))
            else:
                r.wheel_strikes_due = (w["l"] / w["n"], w["r"] / w["n"], w["n"])
            r.wheel_win = None

    def stall_watch(self, r, t, wl, wr, step_on, cmd=None):
        """(e32, MIRLT_STALL_GUARD) One RAW row while it drives: one wheel under STALL_RPM while the other turns at
        STALL_OTHER_RPM or more (a jammed or failing wheel, or one side pressed against something), or both under
        STALL_RPM (pushing against something hard, or both held). Lasting STALL_GUARD_S (derived from healthy wheels):
        stall_cut. Not judged: no step running, the piece slowed under 0.3, its first STALL_SPINUP_S, a pivot's inner
        wheel (curvature past 0.7 of the half track), a tilted robot or a tilt recovery (pushing up an edge on purpose).
        The episode's length less STALL_GRACE_S is counted as stall-seconds (counts["stall_s"]) either way."""
        mv = r.move
        st = r.__dict__.setdefault("stall_st", dict(kind=None, t0=None, acted=False, t_last=None))
        kind = None
        co = r.__dict__.get("coast")
        t_on = None if mv is None else (mv.get("t_drive") if mv.get("t_drive") is not None else mv.get("t0"))
        stepping = step_on and mv is not None and mv.get("phase") in ("drive", "turn") and \
            t - float(t if t_on is None else t_on) >= STALL_SPINUP_S
        # a coast only while the robot itself says it coasts (its FOLLOW state, fresh): the Pi's own coast record
        # outlives the robot's (a coast that ended "nothing queued" brakes the wheels: not a stall)
        own_ = r.own
        coasting = co is not None and own_ is not None and len(own_) > 4 and own_[4] in ("coast", "dodge") and \
            self.t - float(own_[0]) <= 0.5 and t - float(t if co.get("t") is None else co["t"]) >= STALL_SPINUP_S
        if (stepping or coasting) and r.mode not in ("out", "gone") and \
                r.scale > 0.3 and not getattr(r, "tilted", False) and r.__dict__.get("recover") is None:
            a, b = abs(wl), abs(wr)
            if a < STALL_RPM and b < STALL_RPM:
                kind = "both"
            elif a < STALL_RPM and b >= STALL_OTHER_RPM:
                kind = "left"
            elif b < STALL_RPM and a >= STALL_OTHER_RPM:
                kind = "right"
            kk = float((mv if stepping else co).get("k") or 0.0) * HALF_TRACK
            if (kind == "left" and kk > 0.7) or (kind == "right" and kk < -0.7):
                kind = None                       # a pivot about that wheel: it is commanded (nearly) still
            if STALL_CMD and kind is not None:
                kind = self.stall_cmd_kind(r, kind, a, b, cmd)
        if kind != st["kind"] or (st["t_last"] is not None and t - st["t_last"] > 0.5):
            if st["kind"] is not None and st["t0"] is not None:
                ln = (st["t_last"] or st["t0"]) - st["t0"]
                self.counts["stall_s"] = round(self.counts.get("stall_s", 0.0) + max(0.0, ln - STALL_GRACE_S), 2)
            st.update(kind=kind, t0=t if kind else None, acted=False)
        st["t_last"] = t
        if kind and not st["acted"] and t - st["t0"] >= STALL_GUARD_S:
            st["acted"] = True
            self.stall_cut(r, kind, "its own wheel rows", t - st["t0"])

    def stall_cmd_kind(self, r, kind, a, b, cmd):
        """(e33, MIRLT_STALL_CMD; 19:05: 5 of 5 Pi calls were the commanded-still inner wheel of a tight turn) What the Pi
        may call with what it knows of the command: a wheel is judged only while it was commanded >= STALL_CMD_RPM (the
        firmware's stall_min_rpm); with no commanded rpm from this robot (firmware before 2026-12-12e33, or "nan": no
        setDrive command in the last 250 ms) no single-wheel call at all (the firmware's own cut, which knows the
        command, stays); "both" stays a call (pushing with both wheels held) unless the command is known and neither
        wheel was commanded to turn."""
        cl, cr = (cmd if cmd is not None else (None, None))
        known = cl is not None and cr is not None and cl == cl and cr == cr       # (nan != nan)
        if kind == "both":
            if known and abs(cl) < STALL_CMD_RPM and abs(cr) < STALL_CMD_RPM:
                return None
            return kind
        if not known:
            if not r.__dict__.get("cmd_cols"):
                self.counts["stall_single_no_cmd"] = self.counts.get("stall_single_no_cmd", 0) + 1
            return None
        c_ = cl if kind == "left" else cr
        if abs(c_) < STALL_CMD_RPM:
            return None                           # commanded (nearly) still: not a stall
        return kind

    def stall_cut(self, r, kind, src, length=None, ended=False):
        """(e32) A stall: the drive stops at once (unless the firmware's cut already ended the step: ended), it backs off
        a little, and the same push is not tried again: with both wheels held or something within reach ahead (its
        front sensor, another robot within contact range) the thing is felt (felt: a keep-out unless it is another
        robot, whose reservation keeps the next plan off it; the back-off turns the next piece away). The same wheel
        stalling STALL_FAIL_N times (STALL_FAIL_N_FW by the firmware's cut) within STALL_FAIL_WIN_S is a FAILED WHEEL
        (wheel_failed: said, pushed, parked). Logged into stalls.csv."""
        p, h = self.pos(r), self.heading(r)
        fw = src == "firmware"
        hist = [q for q in r.__dict__.get("stall_hist2", []) if self.t - q[0] <= STALL_FAIL_WIN_S]
        hist.append((self.t, kind, fw))
        r.stall_hist2 = hist
        self.counts["stall_cuts"] = self.counts.get("stall_cuts", 0) + 1
        self.counts["stall_cuts_fw" if fw else "stall_cuts_pi"] = self.counts.get(
            "stall_cuts_fw" if fw else "stall_cuts_pi", 0) + 1
        if not fw and kind in ("left", "right"):
            self.counts["stall_cuts_pi_single"] = self.counts.get("stall_cuts_pi_single", 0) + 1     # (e33)
        near = [o.name for o in self.R.values() if o is not r and o.mode != "gone" and p is not None and
                self.pos(o) is not None and math.dist(self.pos(o), p) < HARD_CC + 3.0]
        fr = r.__dict__.get("front_now")
        ahead = fr is not None and fr < FRONT_STOP_CM + 3.0     # its face within ~3 cm of something
        self.log("stalls", dict(t=round(self.t, 2), robot=r.name, kind=kind, src=src,
                                length_s=round(length, 2) if length is not None else "",
                                x=round(p[0], 1) if p else "", y=round(p[1], 1) if p else "", h=round(h or 0.0),
                                front_cm=round(fr, 1) if fr is not None else "", near=";".join(near),
                                move=str((r.move or {}).get("kind", "")), n_recent=len(hist)))
        same = [q for q in hist if q[1] == kind]
        n_fw = sum(1 for q in same if q[2])
        n_pi = len(same) - n_fw
        n_fw_lim = STALL_FAIL_N_FW_E33 if STALL_CMD else STALL_FAIL_N_FW     # (e33)
        if kind in ("left", "right") and WHEEL_FAIL and not r.__dict__.get("wheel_failed") and (
                n_pi >= STALL_FAIL_N or n_fw >= n_fw_lim or n_pi + n_fw >= n_fw_lim):
            self.wheel_failed(r, kind, 0.0, 1.0, words="%s's %s WHEEL HAS FAILED: it stalled %d times in %.0f s while "
                              "the other wheel turned (%s). It is parked where it stands for the rest of the run, as an "
                              "obstacle; its calibration and odometry record are not saved. Check the wheel by hand "
                              "(something jammed, a loose connector) before the next run." % (
                                  r.name, kind.upper(), len(same), STALL_FAIL_WIN_S,
                                  "the firmware's stall cut" if n_fw >= n_pi else "its own wheel rows"))
            return
        self.event(r, "STALL", "%s %s for %s (%s)%s: stopped at once, backs off%s" % (
            "both wheels held" if kind == "both" else "its %s wheel not turning" % kind,
            "while the other turned" if kind != "both" else "", "%.1f s" % length if length is not None else "the cut",
            src, (", %s within reach" % ", ".join(near)) if near else (", something %.0f cm ahead" % fr if ahead else ""),
            ", the same push is not tried again" if (kind == "both" or near or ahead) else ""))
        if not ended and r.move is not None:
            self.halt(r, "stall")
            self.end_move(r)
        r.coast = None
        if kind == "both" or ahead or near:
            self.felt(r, "stall: obstacle 0.5 cm ahead (%s)" % src)     # no keep-out next to a robot (felt's rule)
        if r.__dict__.get("back_off") is None:
            r.back_off = dict(t=self.t, h=h, edge=False)
        self.why_zero(r, "stall: backs off")

    def wheel_judge(self, r):
        """(e31b) A closed wheel window: the slower wheel's turning share under WHEEL_DEAD_RATIO of the faster one's
        (which turned at least WHEEL_MOVING_MIN) is a strike; WHEEL_STRIKES in a row is a failed wheel."""
        sl, sr, n = r.wheel_strikes_due
        r.wheel_strikes_due = None
        hi, lo = max(sl, sr), min(sl, sr)
        ratio = lo / hi if hi > 0 else 1.0
        self.log("wheels", dict(t=round(self.t, 2), robot=r.name, left_share=round(sl, 3), right_share=round(sr, 3),
                                ratio=round(ratio, 3), rows=n))
        if hi >= WHEEL_MOVING_MIN and ratio <= WHEEL_DEAD_RATIO:
            r.wheel_strikes = r.__dict__.get("wheel_strikes", 0) + 1
        elif hi >= WHEEL_MOVING_MIN:
            r.wheel_strikes = 0
        if r.__dict__.get("wheel_strikes", 0) >= WHEEL_STRIKES:
            self.wheel_failed(r, "right" if sr < sl else "left", sl, sr)

    def wheel_failed(self, r, side, sl, sr, words=None):
        """(e31b) Said loudly, pushed, parked where it stands (an obstacle for the others, asleep once its run ends),
        and no calibration saved for it at the end. (e32) words: the stall guard's own reason."""
        r.wheel_failed = side
        self.counts["wheel_failed"] = self.counts.get("wheel_failed", 0) + 1
        words = words or ("%s's %s WHEEL HAS FAILED: over the last %d windows of driving it turned %.0f %% of the time against "
                 "the other wheel's %.0f %% (a healthy pair never under %.0f %% of each other). It is parked where it "
                 "stands for the rest of the run, as an obstacle; its calibration is not saved. Check the wheel by hand "
                 "(something jammed, a loose connector) before the next run." % (
                     r.name, side.upper(), WHEEL_STRIKES, 100 * min(sl, sr), 100 * max(sl, sr), 100 * 0.56))
        self.event(r, "WHEEL FAILED", words)
        self.quiet_push = True
        try:
            import notify as NT
            NT.push("%s: FAILED WHEEL (%s)" % (r.name, side), words, tag="wheel")
            if r.move is not None:
                self.halt(r, "failed wheel")
                self.end_move(r)
            r.out_why = "%s wheel failed" % side
            self.parked(r)
        finally:
            self.quiet_push = False

    def cal_refused(self, name):
        """(e31b, MIRLT_CAL_SAVE_GUARD) Why this robot's calibration must not be saved at the end, or None: a failed
        wheel, or more than CAL_FAIL_SHARE of its finished steps failed (at least CAL_MIN_STEPS)."""
        if not CAL_SAVE_GUARD:
            return None
        r = self.R.get(name)
        if r is None:
            return None
        if r.__dict__.get("wheel_failed"):
            return "its %s wheel failed in this run" % r.wheel_failed
        d, f = r.__dict__.get("step_counts", [0, 0])
        if d + f >= CAL_MIN_STEPS and f > CAL_FAIL_SHARE * (d + f):
            return "%d of its %d finished steps failed (over %.0f %%)" % (f, d + f, 100 * CAL_FAIL_SHARE)
        return None

    def out_follow(self, r):
        """(e32, MIRLT_ROBOT_CLEARANCE=wide; found by the e32 gates: Left parked for a failed wheel, then slid by a hand
        70 cm, Right drove into it at the spot the Pi no longer knew) A parked (out) robot's stand reservation follows
        the camera: two fresh sightings in a row agreeing within PARKED_SAME_CM and further than the camera's doubt from
        where it was reserved move the reservation there (as on_parked_seen does for a robot parked at the start)."""
        if r.cam is None or not self.fresh(r) or r.traj is None:
            return
        x, y = float(r.cam[1]), float(r.cam[2])
        try:
            x0, y0 = float(r.traj.x[0]), float(r.traj.y[0])
        except (AttributeError, IndexError, TypeError):
            return
        if math.hypot(x - x0, y - y0) <= 2.45 * max(0.3, float(self.trust[r.name].cam_sd or 1.0)) + 1.0:
            r.__dict__.pop("out_pend", None)
            return
        pend = r.__dict__.get("out_pend")
        if pend is None or pend[0] == r.cam[0]:
            r.out_pend = (r.cam[0], x, y)
            return
        if math.hypot(x - pend[1], y - pend[2]) > PARKED_SAME_CM:
            r.out_pend = (r.cam[0], x, y)
            return
        m = float(np.max(r.traj.m)) if getattr(r.traj, "m", None) is not None else self.margin0(r) + 1.0
        r.traj = Traj.stand(self.t, x, y, m=m)
        r.__dict__.pop("out_pend", None)
        self.counts["out_moved"] = self.counts.get("out_moved", 0) + 1
        self.event(r, "parked robot moved", "the camera sees parked %s at %.1f, %.1f, %.1f cm from where it was kept "
                   "clear: kept clear there now" % (r.name, x, y, math.hypot(x - x0, y - y0)))

    def parked_found_by_touch(self, r, f, u):
        """(e33, MIRLT_PARKED_REID; the e32 contacts gate: Left parked for a failed wheel, slid by a hand, never seen
        again (a standing robot makes no motion in the picture), and Right drove into it at the spot the Pi did not
        know, 3-5 times) r's front sensor or a stall felt something at f, where no robot is known, twice at one spot
        (within a body, PARKED_TOUCH_S): a parked (out) robot with no fresh sighting is taken to stand there (its middle
        half a body beyond the face felt), its stand reservation moved there; the oldest-unseen first. Returns that
        robot or None."""
        cand = [o for o in self.R.values() if o is not r and o.mode == "out" and o.traj is not None and not self.fresh(o)]
        if not cand:
            return None
        o = min(cand, key=lambda q: q.cam[0] if q.cam is not None else -1e9)
        x, y = f[0] + u[0] * HALF, f[1] + u[1] * HALF
        if edge_dist(self.rect, x, y) < 0.0:
            return None
        try:
            x0, y0 = float(o.traj.x[0]), float(o.traj.y[0])
            m_ = float(np.max(o.traj.m))
        except (AttributeError, IndexError, TypeError, ValueError):
            return None
        if math.hypot(x - x0, y - y0) < BODY:
            return o                                      # already kept there
        # (e33 gates: a single felt spot moved the reservation onto false front readings all over the board, 12 contacts
        # where the real robot then stood unkept) two touches at one spot (within a body) in PARKED_TOUCH_S: a body
        # stays where it is, a false reading does not repeat at the same place
        pend = [q for q in self.__dict__.get("park_touch", []) if self.t - q[0] <= PARKED_TOUCH_S]
        agree = [q for q in pend if math.hypot(q[1] - x, q[2] - y) < BODY]
        pend.append((self.t, x, y))
        self.park_touch = pend[-20:]
        if not agree:
            self.counts["parked_touch_pending"] = self.counts.get("parked_touch_pending", 0) + 1
            return None
        x, y = (x + agree[-1][1]) / 2.0, (y + agree[-1][2]) / 2.0
        o.traj = Traj.stand(self.t, x, y, m=m_)
        self.counts["parked_found_by_touch"] = self.counts.get("parked_found_by_touch", 0) + 1
        self.event(o, "parked robot moved", "%s felt something at %.1f, %.1f where no robot is known, while parked %s "
                   "has not been seen (kept clear %.0f cm away): taken to be %s, kept clear there" % (
                       r.name, f[0], f[1], o.name, math.hypot(x - x0, y - y0), o.name))
        return o

    def out_moved_to(self, ob):
        """(e32, MIRLT_ROBOT_CLEARANCE=wide; found by the e32 gates: Left parked for a failed wheel, slid by a hand, no
        longer named by the camera, and Center drove into it 7 times) A new robot-sized object the camera reports (an
        unclaimed sighting that stands) while a parked robot has no fresh sighting of its own and none of the roaming
        robots is there: that parked robot, moved. Its stand reservation is moved there (the oldest-unseen parked robot
        first); its own sightings move it again when it is named (out_follow). True when one was moved."""
        x, y = float(ob["x"]), float(ob["y"])
        r_ob = float(ob.get("r", 6.0))
        if r_ob > 2.0 * HALF:
            return False                                # larger than a robot: something else
        for o in self.R.values():
            p = self.pos(o)
            if o.mode not in ("out", "gone") and p is not None and math.hypot(x - p[0], y - p[1]) < BODY:
                return False                            # a roaming robot's own body
        cand = [o for o in self.R.values() if o.mode == "out" and o.traj is not None and not self.fresh(o)]
        if not cand:
            return False
        o = min(cand, key=lambda q: q.cam[0] if q.cam is not None else -1e9)
        x0, y0 = float(o.traj.x[0]), float(o.traj.y[0])
        if math.hypot(x - x0, y - y0) < 3.0:
            return False
        m = float(np.max(o.traj.m))
        o.traj = Traj.stand(self.t, x, y, m=m)
        self.counts["out_moved"] = self.counts.get("out_moved", 0) + 1
        self.event(o, "parked robot moved", "a new robot-sized object at %.1f, %.1f while parked %s has no sighting of "
                   "its own (it was kept clear %.0f cm away): taken to be %s, moved; kept clear there" % (
                       x, y, o.name, math.hypot(x - x0, y - y0), o.name))
        return True

    def odo_refused(self, name, checkpoint=False):
        """(e32, MIRLT_ODO_SAVE_GUARD) Why this robot's odometry record must not be saved now, or None: cal_refused's
        reasons (a failed wheel, mostly failed drives), and for a checkpoint also a stall in the last STALL_FAIL_WIN_S or
        a wheel window already struck (its wheel may be failing: its record would learn the failure)."""
        why = self.cal_refused(name) if CAL_SAVE_GUARD else None
        r = self.R.get(name)
        if r is None:
            return why
        if why is None and r.__dict__.get("wheel_failed"):
            why = "its %s wheel failed in this run" % r.wheel_failed
        if why is None and checkpoint:
            if any(self.t - q[0] <= STALL_FAIL_WIN_S for q in r.__dict__.get("stall_hist2", [])):
                why = "a wheel stalled in the last %.0f s" % STALL_FAIL_WIN_S
            elif r.__dict__.get("wheel_strikes", 0) > 0:
                why = "a wheel window was struck (one wheel turning far less than the other)"
        return why

    def pocket_spot(self, r):
        """(e31b, MIRLT_PARK_OFF_LOOP; the battery-out run parked both robots on the loop's line) The free corner pocket
        outside the loop's rounded corner nearest r: on the corner's diagonal, the body's corner POCKET_CLEAR_CM from
        both sides; used only when it is further from the loop than the train's spacing floor (two bodies + gap) and no
        other robot is in or parked in it. Returns (turn, L, traj) or None. The drive there keeps only the others'
        reservations (it crosses the loop's edge band on purpose: the home board, a fall is a failure, not danger)."""
        import coord as CO
        p = self.pos(r)
        h = self.heading(r)
        if p is None or h is None:
            return None
        if PARK_ON_BOARD:
            # (e35; the 14 Dec home run aimed at (112.6, 112.6) on a 103.3 cm board, and on table8 at (-9.3, -9.3): with
            # the proven workspace self.rect is its OUTER search limit, board + 20 cm) the corners of the board itself,
            # as park_spot uses; the pocket kept at least the edge rule's end room (its doubt and stop) from both sides
            x0, y0, x1, y1 = (float(v) for v in (self.ws.board if self.ws is not None else tuple(self.rect)[:4]))
        else:
            x0, y0, x1, y1 = (float(v) for v in tuple(self.rect)[:4])
        cz = self.__dict__.get("coord")
        inset = float(getattr(cz, "inset", None) or CO.INSET) if cz is not None else float(CO.INSET)
        rc = float(CO.LOOP_RC)
        d = HALF + POCKET_CLEAR_CM                  # the body's half diagonal (however it stands) + the clearance
        if PARK_ON_BOARD and self.edge_rule != "fixed":
            d = max(d, self.end_need(r, 5.0))       # (e35) the derived rule where a move ends (doubt + stop at 5 cm/s)
        cands = []
        # (e35) with the edge rule's room, the pocket's depth is stepped in until its drive passes the rule (the plan's
        # execution margin grows along the drive): 0-8 cm further in, 2 cm steps (CHOSEN: only the search's
        # resolution; DOE: no)
        steps = (0.0, 2.0, 4.0, 6.0, 8.0) if PARK_ON_BOARD else (0.0,)
        for (cx, sx), (cy, sy), dd in ((a, b, e) for a in ((x0, 1), (x1, -1)) for b in ((y0, 1), (y1, -1))
                                       for e in steps):
            if True:
                q = (cx + sx * (d + dd), cy + sy * (d + dd))
                ac = (cx + sx * (inset + rc), cy + sy * (inset + rc))      # the loop's corner arc's centre
                gap = math.dist(q, ac) - rc                                 # from the loop line
                if gap < REFLEX_CC:
                    continue                    # the loop's robots would pass closer than the reflex's own gap
                if any(math.dist(q, self.pos(o)) < 2 * HALF + 4.0 for o in self.R.values()
                       if o is not r and self.pos(o) is not None):
                    continue
                cands.append((math.dist(q, p) + 3.0 * dd, q))
        for _, q in sorted(cands):
            L = math.dist(q, p)
            if L > 120.0:
                continue
            turn = wrap180(math.degrees(math.atan2(q[1] - p[1], q[0] - p[0])) - h) if L > 1 else 0.0
            tr = self.make(r, turn, L, 5.0)
            if PARK_ON_BOARD and (min(q[0] - x0, x1 - q[0], q[1] - y0, y1 - q[1]) < HALF
                                  or (self.edge_rule != "fixed" and not self.edge_ok(r, tr, 5.0))):
                self.counts["pocket_edge_refused"] = self.counts.get("pocket_edge_refused", 0) + 1
                continue                        # (e35) the drive there must keep the edge rule like any other move
            if all(min(clearance_profile(tr, o.traj, now=self.t)) >= REFLEX_CC for o in self.others(r)
                   if getattr(o, "traj", None) is not None):
                return turn, L, tr
        return None

    def park_spot(self, r):
        p = self.pos(r)
        if p is None:
            return None
        if PARK_OFF_LOOP and COORD == "train":
            sp_ = self.pocket_spot(r)
            if sp_ is not None:
                self.counts["park_pocket"] = self.counts.get("park_pocket", 0) + 1
                return sp_
        x0, y0, x1, y1 = self.rect if self.ws is None else self.ws.board
        k = PARK_EDGE_CC if self.edge_rule == "fixed" else self.end_need(r, 5.0) + 3.0
        cands = []
        for i in range(48):
            f = i / 48.0
            per = 2 * (x1 - x0 - 2 * k) + 2 * (y1 - y0 - 2 * k)
            s = f * per
            w, hgt = x1 - x0 - 2 * k, y1 - y0 - 2 * k
            if s < w:
                q = (x0 + k + s, y0 + k)
            elif s < w + hgt:
                q = (x1 - k, y0 + k + s - w)
            elif s < 2 * w + hgt:
                q = (x1 - k - (s - w - hgt), y1 - k)
            else:
                q = (x0 + k, y1 - k - (s - 2 * w - hgt))
            cands.append(q)
        cands.sort(key=lambda q: math.dist(q, p))
        h = self.heading(r)
        for q in cands[:24]:
            L = math.dist(q, p)
            if L > 90:
                continue
            d = wrap180(math.degrees(math.atan2(q[1] - p[1], q[0] - p[0])) - h) if L > 1 else 0.0
            if L > 1 and not self.can_turn_here(r):
                continue
            tr = self.make(r, d, L, 5.0)
            if all(math.dist(q, self.pos(o)) > PLAN_CC + 8 for o in self.R.values()
                   if o is not r and self.pos(o) is not None) and self.feasible(r, tr):
                return d, L, tr
        return None

    def go_park(self, r, why):
        self.event(r, "parking", why)
        self.why_zero(r, "parking (battery)")
        sp = self.park_spot(r)
        r.mode = "parking"
        if sp is None:
            self.event(r, "parking", "no free spot by an edge reachable now: parks where it stands")
            self.parked(r)
            return
        d, L, tr = sp
        p, h = self.pos(r), self.heading(r)
        h1 = wrap180(h + d)
        mv = dict(kind="park", cell=None, turn=d, L=L, v=5.0, t0=self.t, p0=p, h0=h, h1=h1, end=tr.end,
                  phase="turn", n=r.n_moves + 1, drive_id=None, turn_id=None, t_drive=None)
        if abs(d) >= 3.0:
            mv["turn_id"] = self.send_step(r, "fs %%d T %.2f -" % h1)
        mv["drive_id"] = self.send_step(r, "fs %%d D %.2f %.2f %.2f %.2f %.2f 5.00 0 -" % (
            p[0], p[1], tr.end[0], tr.end[1], h1))
        r.move, r.traj = mv, tr
        self.pump(r)

    # -- (e13) no pictures: a limit per robot from its risk ----------------------------------------------------------
    def on_camera_state(self, state, t=None):
        """The bridge's frame watch: "no_pictures" (no new picture from the camera) or "pictures" (back)."""
        t = self.t if t is None else t
        if state == "no_pictures":
            if self.__dict__.get("nopic_since") is None:
                self.nopic_since = t
        else:
            self.nopic_since = None
            for r in self.R.values():
                if r.__dict__.get("nopic") is not None:
                    self.nopic_release(r, "pictures again")

    def nopic_release(self, r, why):
        st = r.nopic
        r.nopic = None
        if st and st.get("held"):
            r.busy_until = self.t + 0.5
            self.close_break(r)
        if st and st.get("slowed") and r.new_fw and r.mode == "move":
            self.control(r, "fspd 1.00", "fspd")
        self.log("picture_limit", dict(t=round(self.t, 2), robot=r.name, gap_s="", limit_s="", room_cm="",
                                       closing_cms="", action="released: " + why))

    def no_picture_watch(self, r):
        """(e13, replaces e12's fixed 3 s) While the camera sends no pictures: this robot's own limit
        (safety_rules.no_picture_limit: its speed, heading, uncertainty and the room to the edge rule's clearance; a
        robot standing in the middle has none, one driving at an edge almost none). At NOPIC_SLOW_SHARE of it a moving
        robot is slowed to half speed, at the limit it is held (halted) until pictures come back. Every limit used is
        logged (picture_limit.csv) and said once per gap per robot."""
        since = self.__dict__.get("nopic_since")
        if since is None or r.mode in ("out", "gone", "start"):
            return
        last = r.cam_arr if r.cam_arr is not None else (r.cam[0] if r.cam is not None else since)
        gap = self.t - min(last, self.t)          # since its last camera fix
        p, h = self.pos(r), self.heading(r)
        if p is None:
            return
        v = (r.move.get("v", 0.0) * max(0.0, r.scale)) if (r.mode == "move" and r.move is not None and
                                                           r.move.get("phase") != "turn") else 0.0
        lim = SR.no_picture_limit(p[0], p[1], h, v, self.unc(r), self.rect, tracking=self.tracking)
        st = r.__dict__.get("nopic")
        if st is None:
            st = r.nopic = dict(t0=self.t, said=False, slowed=False, held=False, min_limit=lim["limit_s"])
        st["min_limit"] = min(st["min_limit"], lim["limit_s"])
        act = None
        if gap >= lim["limit_s"] and not st["held"] and r.mode == "move":
            act = "held"
            st["held"] = True
            self.halt(r, "no camera pictures for %.1f s, over its limit of %.1f s (%s)" % (gap, lim["limit_s"],
                                                                                         lim["words"]))
            self.end_move(r)
            self.trophy_break(r, "no camera pictures: held until they come back")
        elif gap >= lim["slow_s"] and not st["slowed"] and not st["held"] and r.mode == "move" and r.new_fw:
            act = "slowed"
            st["slowed"] = True
            self.control(r, "fspd 0.50", "fspd")
        if st["held"] or (r.mode != "move" and gap >= 0.0 and lim["limit_s"] != float("inf")):
            r.busy_until = max(r.busy_until, self.t + 0.5)       # no new move until pictures come back
            if r.mode != "move" and not st["held"]:
                st["held"] = True
                act = act or "held"
        if act is not None or not st["said"]:
            st["said"] = True
            self.counts["nopic_" + (act or "watched")] = self.counts.get("nopic_" + (act or "watched"), 0) + 1
            self.log("picture_limit", dict(t=round(self.t, 2), robot=r.name, gap_s=round(gap, 2),
                                           limit_s=lim["limit_s"], room_cm=lim["room_cm"],
                                           closing_cms=lim["closing_cms"], action=act or "watched"))
            self.event(r, "no pictures", "NO CAMERA PICTURES for %.1f s: %s's limit %s (%s)%s" % (
                gap, r.name, "none" if lim["limit_s"] == float("inf") else "%.1f s" % lim["limit_s"], lim["words"],
                {"held": ": HELD until pictures come back", "slowed": ": slowed to half speed"}.get(act, "")))

    # -- (e13) the readable area: a robot that strays out comes back --------------------------------------------
    def strayed(self, r):
        """True when the workspace is limited to the readable area (school) and r's middle is outside it while still
        on table ground (the table's own edge is the edge rules' job, not this)."""
        ws = self.ws
        if not STRAY_RETURN or ws is None or not getattr(ws, "limited", False):
            return False
        if r.__dict__.get("excursion") is not None and r.move is not None:
            return False                       # (e18, 5) on a blind leg its record allowed
        p = self.pos(r)
        if p is None:
            return False
        return ws.edge_dist(*p) < 0.0 and ws.edge_dist(*p, raw=True) >= HALF * 0.5

    def stray_return(self, r):
        """(e13) Back into the readable area along ground the robot has just driven: towards its last camera fix well
        inside (else the nearest readable spot). Straight back (reversing) when it faces away from there, else a turn
        on the spot when the table round it is proven (raw field: seen or felt, the readable limit ignored) and then
        forward. Slow (BACK_V); the others' plans and the keep-outs are kept; the edge rule uses the raw table. Returns
        a stop-turn move or None (tried again in a second)."""
        ws = self.ws
        p, h = self.pos(r), self.heading(r)
        if p is None or h is None:
            return None
        tgt = r.__dict__.get("last_in") or ws.nearest_allowed(p[0], p[1], HALF)
        if tgt is None:
            return None
        L = math.dist(p, tgt)
        if L < 1.0:
            tgt = ws.nearest_allowed(p[0], p[1], HALF + 2.0) or tgt
            L = math.dist(p, tgt)
        L = min(L + 2.0, 120.0)                # a little past the target: well inside
        brg = math.degrees(math.atan2(tgt[1] - p[1], tgt[0] - p[0]))
        back = abs(wrap180(brg - (h + 180.0))) <= 30.0
        cands = []
        if back:
            cands.append(("stray return back", 0.0, wrap180(h + 180.0)))
        if ws.edge_dist(*p, raw=True) >= HALF + 1.0:      # its turning circle on table it has proven
            cands.append(("stray return", wrap180(brg - h), brg))
        self.counts["stray_tries"] = self.counts.get("stray_tries", 0) + 1
        for kind, turn, hd in cands:
            for L_ in (L, 0.6 * L):
                tr = Traj.move(self.t + 0.2, p, hd, 0.0, L_, BACK_V, m0=self.margin0(r))
                xs = [p[0] + math.cos(math.radians(hd)) * L_ * k / 10.0 for k in range(11)]
                ys = [p[1] + math.sin(math.radians(hd)) * L_ * k / 10.0 for k in range(11)]
                if min(ws.edge_dist(x_, y_, raw=True) for x_, y_ in zip(xs, ys)) < HALF + 0.5 + (
                        r.bubble if r.lost else 0.0) * 0.5:
                    continue
                if not self.keepout_ok(r, tr):
                    continue
                if any(clearance_profile(tr, o.traj, now=self.t)[-1] < REFLEX_CC for o in self.others(r)):
                    self.ask_room(r, p, tgt)            # (e18, 4) the lost robot first
                    continue
                if kind == "stray return back":
                    tr = Traj.move(self.t + 0.2, p, wrap180(h + 180.0), 0.0, L_, BACK_V, m0=self.margin0(r))
                self.counts["stray_returns"] = self.counts.get("stray_returns", 0) + 1
                self.event(r, "stray return", "outside the area the camera reads at %.0f, %.0f: comes back %.0f cm "
                           "towards %.0f, %.0f (%s), at %.0f cm/s" % (
                               p[0], p[1], L_, tgt[0], tgt[1], "reversing along its track" if turn == 0.0 and
                               kind.endswith("back") else "turning on the spot first", BACK_V))
                self.fallback(r, 0, kind, "back into the readable area")
                return kind, None, turn, L_, BACK_V, tr
        return None

    # -- (e12) one robot at an edge never holds up the others ---------------------------------------------------
    def edge_stuck_why(self, r):
        """Why r stands held at an edge waiting for a person (None: it is not)."""
        if r.mode in ("out", "gone"):
            return None
        if r.__dict__.get("start_held") and not r.__dict__.get("start_ok"):
            return "it was put down at the board's edge and has not been moved in"
        rc = r.__dict__.get("recover")
        if rc is not None and rc.get("hold_until"):
            return "it tilted at the board's edge and found no safe way back"
        if r.__dict__.get("unsure") is not None and r.mode == "idle":
            return "the run cannot tell whether it is clear of the edge and holds it there"
        return None

    def edge_park_watch(self, r):
        """Every half second: a robot held at an edge (edge_stuck_why) for EDGE_PARK_S in a row is parked there (True).
        (e13) With EDGE_PARK off (the default): never parked by a timer; need_hand_watch instead."""
        if not EDGE_PARK:
            return self.need_hand_watch(r)
        why = self.edge_stuck_why(r)
        if why is None:
            r.edge_stuck_since = None
            return False
        if r.__dict__.get("edge_stuck_since") is None:
            r.edge_stuck_since = self.t
            return False
        if self.t - r.edge_stuck_since < EDGE_PARK_S:
            return False
        self.park_at_edge(r, why)
        return True

    def need_hand_watch(self, r):
        """(e13, Nick 10 Nov: robots never give up) A robot held at an edge stays in the run, still and safe (its start
        check, recovery or unsure step keep checking it as before). The moment it is held it says LOUDLY that it needs a
        hand (event NEEDS A HAND, repeated every NEED_HAND_SAY_S while it lasts, in self.need_hand for the state file and
        Mission Control); once moved back in (the checks pass: the camera sees it inside, or its pose clears the edge
        rule) it rejoins by itself and that is said. Its own battery floor still parks it (True), so a home run whose
        other robots are out can end by the battery or the time cap, never held open by it."""
        why = self.edge_stuck_why(r)
        nh = self.__dict__.setdefault("need_hand", {})
        rec = nh.get(r.name)
        if SELF_RESCUE and rec is None:
            # (e22, 1) never a call for a hand: a note; the ladder (rescue_watch) moves it
            if why is not None:
                self.rescue_note(r, "would have asked for a hand", why)
            if r.battery is not None and r.battery <= self.floor and why is not None:
                r.out_why = "battery %d %% at the edge" % r.battery
                self.parked(r)
                return True
            return False
        if why is None:
            r.edge_stuck_since = None
        elif r.__dict__.get("edge_stuck_since") is None:
            r.edge_stuck_since = self.t
        if why is not None and rec is None and r.__dict__.get("unsure") is not None and \
                not r.__dict__.get("start_held") and self.t - r.edge_stuck_since < 2 * self.UNSURE_RECHECK_S:
            return False       # unsure: it checks again itself first (twice its own re-check time), then asks
        if rec is not None and why is not None and r.move is not None:
            rec["self_moved"] = True           # (e16, 8a) it drove by itself while still held (its own way out)
        if rec is not None and r.cam is not None and self.fresh(r):
            fx = rec.setdefault("fixes", [])
            if not fx or fx[-1][2] != r.cam[0]:
                fx.append((r.cam[1], r.cam[2], r.cam[0]))
                del fx[:-200]
        if why is None:
            if rec is not None:
                if REJOIN_EVIDENCE:
                    # (e16, 8a; home 08:48: "REJOINED ... moved in" 1 s after NEEDS A HAND, nobody there) the reason it
                    # was held went away; that alone is not a hand. Evidence: its own drive out (it freed itself and
                    # stands clear), a lift / put-down, or the camera seeing it move past its own noise, sustained
                    p_ = self.pos(r)
                    clear_ = p_ is not None and edge_dist(self.rect, *p_) >= self.end_need(r)
                    # (e17) a move it made itself since it asked (a creep, never-still) counts as its own way out too
                    own_ = (bool(rec.get("self_moved")) or (self.never_still and r.__dict__.get("creep_n", 0) >
                                                             rec.get("creep_n", 0))) and clear_
                    held_fx = [f for f in rec.get("fixes", []) if f[2] <= rec["t0"] + 2.0] or rec.get("fixes", [])[:5]
                    new_fx = [f for f in rec.get("fixes", []) if f[2] > rec["t0"] + 2.0]
                    import observe as OB
                    ok_, ev_ = OB.moved_in_evidence([f[:2] for f in held_fx], [f[:2] for f in new_fx],
                                                    k_sigma=MOVED_IN_K, lifted=bool(r.__dict__.get("lifted_t", -1e9)
                                                                                     > rec["t0"]))
                    corr = r.__dict__.get("corrected")
                    lifted_ = bool(r.__dict__.get("lifted_t", -1e9) > rec["t0"])
                    if CAMERA_CORRECT and corr is not None and corr["t"] >= rec["t0"] - 1.0 and not lifted_:
                        # (e17, 1d) the camera found it where it stood all along: its pose was corrected, nobody moved
                        # it. Never "moved in" (the home runs' 10 false REJOINED); it carries on from the camera's spot
                        nh.pop(r.name, None)
                        self.counts["corrected_rejoins"] = self.counts.get("corrected_rejoins", 0) + 1
                        r.rejoined_at = self.pos(r)
                        self.event(r, "CORRECTED", "nobody moved %s: the camera found it at %.0f, %.0f (its own pose "
                                   "was %.0f cm off); its pose corrected, it carries on (held %.0f s%s)" % (
                                       r.name, corr["x"], corr["y"], corr["d_cm"], self.t - rec["t0"],
                                       ", creeping meanwhile" if rec.get("self_moved") else ""))
                        return False
                    if own_:
                        nh.pop(r.name, None)
                        self.counts["freed_itself"] = self.counts.get("freed_itself", 0) + 1
                        self.event(r, "FREED ITSELF", "%s drove itself clear of the edge rule (%.0f s after asking for a "
                                   "hand): the run goes on" % (r.name, self.t - rec["t0"]))
                        return False
                    if not (ok_ and clear_):
                        if rec.get("why_wait") != ev_:
                            rec["why_wait"] = ev_
                            self.counts["rejoin_refused"] = self.counts.get("rejoin_refused", 0) + 1
                            self.log("rejoin_check", dict(t=round(self.t, 2), robot=r.name, moved=int(ok_),
                                                          clear=int(clear_), why=ev_))
                        return False           # still held: no evidence a person moved it (8b keeps it pinned)
                    rec["evidence"] = ev_
                nh.pop(r.name, None)
                self.counts["hand_rejoined"] = self.counts.get("hand_rejoined", 0) + 1
                r.rejoined_at = self.pos(r)    # (8b) pinned until it has driven away from there
                self.event(r, "REJOINED", "%s was moved in and rejoins the run by itself (it waited %.0f s for a hand%s)"
                           % (r.name, self.t - rec["t0"], ("; " + rec["evidence"]) if rec.get("evidence") else ""))
            return False
        p = self.pos(r)
        if rec is None:
            d, side = self.edge_side(p) if p is not None else (None, "an edge")
            words = ("%s NEEDS A HAND%s: %s. It stays still and safe and keeps checking; move it a hand's width (10 cm) "
                     "onto the board and it rejoins by itself. The others carry on." % (
                         r.name, (" at %.0f, %.0f (%.0f cm from %s)" % (p[0], p[1], d, side)) if p is not None else "",
                         why))
            rec = dict(creep_n=r.__dict__.get("creep_n", 0), robot=r.name, x=round(p[0], 1) if p else None,
                       y=round(p[1], 1) if p else None,
                       edge_cm=round(d, 1) if d is not None else None, side=side, why=why, t0=round(self.t, 1),
                       said=self.t, words=words, n_moves=r.n_moves)
            nh[r.name] = rec
            self.counts["need_hand"] = self.counts.get("need_hand", 0) + 1
            self.event(r, "NEEDS A HAND", words)
        elif self.t - rec["said"] >= NEED_HAND_SAY_S:
            rec["said"] = self.t
            self.event(r, "NEEDS A HAND", "still waiting (%.0f s): %s" % (self.t - rec["t0"], rec["words"]))
        if r.battery is not None and r.battery <= self.floor:
            nh.pop(r.name, None)
            r.out_why = "battery %d %% while waiting for a hand at the edge" % r.battery
            self.close_question(r, "its battery reached the floor")
            self.parked(r)                 # sleeps (park_sleep) where it stands: its own battery rule
            return True
        return False

    def needs_hand(self):
        """(e13) [record] of robots now waiting for a hand at an edge."""
        return list((self.__dict__.get("need_hand") or {}).values())

    def edge_side(self, p):
        """(distance to the nearest edge of the typed board, words for that edge)."""
        b = getattr(self.rect, "board", None) or self.rect
        x0, y0, x1, y1 = (float(v) for v in tuple(b)[:4])
        sides = [(p[0] - x0, "the x = %.0f edge" % x0), (x1 - p[0], "the x = %.0f edge" % x1),
                 (p[1] - y0, "the y = %.0f edge" % y0), (y1 - p[1], "the y = %.0f edge" % y1)]
        return min(sides)

    def park_at_edge(self, r, why):
        p = self.pos(r)
        r.mode, r.out_why = "out", "held at an edge (%s)" % why
        if p is not None:
            r.traj = Traj.stand(self.t, *p, m=self.margin0(r) + 1.0)
        r.move = None
        self.out(r, "stop")
        self.close_question(r, "parked at the edge for the rest of the run")
        d, side = self.edge_side(p) if p is not None else (None, "an edge")
        dw = edge_dist(self.rect, *p) if p is not None else None
        ws_words = ("; %.0f cm from the edge of the ground proven safe" % dw) if (
            dw is not None and d is not None and abs(dw - d) > 3.0) else ""
        words = ("%s IS PARKED AT THE BOARD'S EDGE%s: %s for %.0f s. It stays still for the rest of this run and the "
                 "others carry on. SOMEONE MUST MOVE IT a hand's width onto the board before the next run." % (
                     r.name, (" at %.0f, %.0f (%.0f cm from %s%s)" % (p[0], p[1], d, side, ws_words))
                     if p is not None else "", why, self.t - (r.__dict__.get("edge_stuck_since") or self.t)))
        rec = dict(robot=r.name, x=round(p[0], 1) if p else None, y=round(p[1], 1) if p else None,
                   edge_cm=round(d, 1) if d is not None else None, side=side, why=why, t=round(self.t, 1), words=words)
        self.__dict__.setdefault("edge_parked", []).append(rec)
        self.counts["edge_parked"] = self.counts.get("edge_parked", 0) + 1
        self.event(r, "PARKED AT AN EDGE", words)

    def parked(self, r):
        p = self.pos(r)
        r.mode = "out"
        r.out_why = r.out_why or "battery"
        if p is not None:
            # (e32, MIRLT_ROBOT_CLEARANCE=wide) a parked robot is kept a front stop's reach further (PARKED_FRONT_REACH, as a
            # robot parked at the start): no roaming robot's nose is planned close enough to press on it
            r.traj = Traj.stand(self.t, *p, m=self.margin0(r) + 1.0 + (PARKED_FRONT_REACH if CLEARANCE == "wide" else 0.0))
        self.out(r, "stop")
        self.arc_save(r)
        if self.park_sleep and SLEEP_CONFIRM:
            # (e31b) the firmware refuses `sleep` while its run is still going: sleep follows the run's end (sleep_watch)
            r.sleep_job = dict(t0=self.t, next=self.t + SLEEP_RETRY_S, tries=0, ended=False, sent=None, asleep=False)
        elif self.park_sleep:
            self.out(r, "sleep 0")
        self.event(r, "out", "parked at %s and stopped (%s)" % ("%.1f, %.1f" % p if p else "?", r.out_why))
        if not getattr(self, "quiet_push", False):
            import notify as NT
            NT.push("%s parked" % r.name, "parked at %s (%s)" % ("%.0f, %.0f" % p if p else "?", r.out_why), tag="park")

    # -- (e31b) battery floor first, confirmed sleep --------------------------------------------------------------
    def park_due(self, r):
        """(e31b, MIRLT_PARK_FIRST; the battery-out run: Center stood 36 min at its floor and never parked) A robot at or
        under the floor that is not already parking or out, and can be told: it parks now, before any other branch."""
        return r.battery is not None and r.battery <= self.floor and r.mode in ("idle",) and not r.silent and \
            not getattr(r, "held", None) and r.move is None

    def on_runend(self, name):
        """(e31b) Its follow run ended (RUNEND): a parked robot may now be put to sleep."""
        r = self.R.get(name)
        if r is not None and r.__dict__.get("sleep_job") is not None:
            r.sleep_job["ended"] = True
            r.sleep_job["next"] = self.t

    def on_busy(self, name):
        """(e31b) The robot answered 'busy: send stop first' to a sleep: its run had not ended; stop again."""
        r = self.R.get(name)
        if r is not None and r.__dict__.get("sleep_job") is not None:
            j = r.sleep_job
            j["ended"] = False
            j["busy"] = j.get("busy", 0) + 1
            j["next"] = self.t
            self.counts["sleep_busy"] = self.counts.get("sleep_busy", 0) + 1

    def on_sleep_said(self, name):
        """(e31b) The robot said it is going to sleep."""
        r = self.R.get(name)
        if r is not None and r.__dict__.get("sleep_job") is not None and not r.sleep_job["asleep"]:
            r.sleep_job["asleep"] = True
            self.counts["slept"] = self.counts.get("slept", 0) + 1
            self.event(r, "asleep", "it said it is sleeping (%d tries, %.0f s after parking)" % (
                r.sleep_job["tries"], self.t - r.sleep_job["t0"]))

    def sleep_watch(self, r):
        """(e31b, MIRLT_SLEEP_CONFIRM) A parked robot: 'stop' until its run has ended, then 'sleep 0', each again every
        SLEEP_RETRY_S, until it says it sleeps or goes silent (a sleeping robot sends nothing)."""
        j = r.sleep_job
        if j["asleep"]:
            return
        if r.silent and j["sent"] is not None:
            j["asleep"] = True
            self.counts["slept"] = self.counts.get("slept", 0) + 1
            self.event(r, "asleep", "silent after its sleep (%d tries, %.0f s after parking)" % (
                j["tries"], self.t - j["t0"]))
            return
        if self.t < j["next"]:
            return
        j["tries"] += 1
        j["next"] = self.t + SLEEP_RETRY_S
        if j["ended"] or j["tries"] >= 3:
            # its run has ended (RUNEND), or no RUNEND came after two stops: try the sleep (a 'busy' answer stops again)
            self.out(r, "sleep 0")
            j["sent"] = self.t
        else:
            self.out(r, "stop")

    def arc_save(self, r):
        """(11-05d) A parked curve robot: the curves' calibration from this run saved on it (set + save, as the
        calibration's values), when there are ARC_FIT_MIN fitted pieces and both medians are within ARC_FIT_CI.
        Switch: arc_save (freeroam.py --no-arc-save)."""
        if self.cal_refused(r.name):
            return                              # (e31b) a failed wheel / mostly failed drives: nothing saved on it
        res = self.arc_result(r) if r.curve else None
        if res is None:
            return
        kr, kh, dr, dh, n = res
        cur = r.arc_scales or (1.0, 1.0)
        ok, ks, ds = arc_agree(res, cur)
        words = ("curves' calibration from %d pieces: curvature x%.3f (+-%.3f), length x%.3f (+-%.3f) of what was asked"
                 "; arc_k_scale %.4f -> %.4f, arc_d_scale %.4f -> %.4f%s" % (
                     n, kr, kh, dr, dh, cur[0], ks, cur[1], ds, "" if r.arc_scales else " (its values in use were "
                     "not heard: taken as 1)"))
        self.log("arcfit", dict(t=round(self.t, 2), robot=r.name, k="median", L="", v="", R_fit="", k_ratio=round(kr, 4),
                                length_ratio=round(dr, 4), n=n))
        if ok and not CURVE_SCALE_SAVE:
            # (e18, the coordinator's replay: the curve response moves by session for all three robots together, and
            # Left's 1.0736 came from one session; Nick has not decided) measured and logged, not saved on the robot
            self.event(r, "arc calibration", words + ": NOT saved (curve scales are held until Nick decides: "
                       "MIRLT_CURVE_SCALE_SAVE=1 saves them)")
            return
        if ok and getattr(self, "arc_save_on", True):
            self.out(r, "set arc_k_scale %.4f" % ks)
            self.out(r, "set arc_d_scale %.4f" % ds)
            self.out(r, "save")
            self.event(r, "arc calibration", words + ": saved on the robot")
        else:
            self.event(r, "arc calibration", words + (": NOT saved (%s)" % (
                "switched off" if ok else "too few pieces or too spread")))

    # -- every tick ----------------------------------------------------------------------------------------------
    def raw_rate_watch(self, r):
        """(e34, MIRLT_RAW_RATE=fleet; six robots: on the Pi their RAW rows alone would take over half the planner's
        core) Once per robot per power-on: its raw_hz set so the whole fleet's rows take at most RAW_ROW_SHARE of the
        planner's time, from the measured cost of one row on this computer (row_cost_s, set by the host: the runner's
        own timing, the bench's model). A laptop keeps the firmware's 50 a second; the Pi with six robots gets ~20."""
        if RAW_RATE != "fleet" or r.silent:
            return
        cost = self.__dict__.get("row_cost_s")
        if not cost:
            return
        boot = r.__dict__.get("boot_id")
        if r.__dict__.get("raw_hz_boot", "-") == boot:
            return
        n = sum(1 for q in self.R.values() if q.mode not in ("out", "gone"))
        hz = RAW_ROW_SHARE / (max(1, n) * float(cost) * RAW_HZ_DELIVERED)
        hz = int(max(RAW_HZ_MIN, min(RAW_HZ_MAX, math.floor(hz))))
        r.raw_hz_boot = boot
        r.raw_hz = hz
        if hz < RAW_HZ_MAX:
            self.out(r, "set raw_hz %d" % hz)
            self.event(r, "raw rate", "its RAW rows at %d a second (from 50): %d robots x %.2f ms a row here keep the "
                       "rows under %.0f %% of the planner's time" % (hz, n, 1000.0 * float(cost), 100 * RAW_ROW_SHARE))
        self.counts["raw_hz"] = hz

    def tick(self, t):
        import time as _tm
        self.tick_t0 = self.cpu_clock()           # (e22, 6) this tick's own clock: planning is paced by it
        self.tick_w0 = self.work_clock()            # (e29) the curve searches' budget (search_over)
        self.plans_tick = 0
        ES.EPOCH[0] += 1                             # (e22, 6) the shape fit is read once a tick
        tp_ = self.__dict__.get("t_tick_prev", self.t) if PASS_CLOCK else self.t
        dt_ = t - tp_ if self.t_start is not None else 0.0     # (e29) the time since the last TICK (drain moves self.t)
        self.t_tick_prev = t
        if dt_ > 0 and self.t_start is not None:
            ph = self.__dict__.get("pass_hist")
            if ph is None:
                import collections as _co
                ph = self.pass_hist = _co.deque(maxlen=H_WIN)
            ph.append(dt_)                          # (e29) the passes measured for the horizon
        self.t = t
        if WD_STRETCH and dt_ > 0:
            self.pass_watch(dt_)
        if self.t_start is None:
            self.t_start = t
        for r in self.R.values():
            self.watch(r)
            if RAW_RATE == "fleet":
                self.raw_rate_watch(r)                 # (e34) the fleet's RAW rate from its size and the row cost
            if STAGES:
                self.stage_watch(r, dt_)               # (e21, 2) which stage each robot is in, timed
        self.camera_timing()
        if self.keepouts and int(t * 2) != int((t - 0.05) * 2):
            self.clear_keepouts()
        if self.pair_job is not None:
            self.pair_watch()                          # (e25, D2) a pair being parted: who moved
        if int(t * 2) != int((t - 0.05) * 2):
            self.absent_watch()                        # (e25, D1) a standing robot that is not where it stood
        self.reflex()
        self.adj_watch()
        half = int(t * 2) != int((t - 0.05) * 2)
        for r in self.plan_order():
            if PARK_FIRST and self.park_due(r):
                self.go_park(r, "battery %d %% (floor %d %%)" % (r.battery, self.floor))   # (e31b) before anything
            if r.__dict__.get("sleep_job") is not None:
                self.sleep_watch(r)                    # (e31b) a parked robot: sleep once its run has ended
            if CLEARANCE == "wide" and r.mode == "out":
                self.out_follow(r)                     # (e32) a parked robot's reservation follows the camera
            if r.__dict__.get("wheel_strikes_due"):
                self.wheel_judge(r)                    # (e31b) a wheel window just closed
            if r.__dict__.get("fpose_pending") is not None:
                self.fpose_pending_watch(r)            # (e17, 1e) a re-seed waiting for the turn to end
            self.boot_watch(r)                         # (e19) after a restart: its pose sent, its heading checked
            self.roam_watch(r)                         # (e33) no roaming piece for N: said, pushed (MIRLT_ROAM_ALARM)
            self.late_fix_watch(r)                    # (e17, 2) late fixes: slow or wait
            if PHANTOM_CHECK:
                self.phantom_watch(r)                  # (coord) look at / touch the camera's suspect objects
            self.gap_forward(r)                        # (e09, B2) the filter's position to the robot in camera gaps
            self.gyro_watch(r)                         # (e09, B3) switch, off by default
            if getattr(r, "want_wiggle", None) is not None and r.mode == "idle" and self.pos(r) is not None:
                r.want_wiggle = None
                r.wiggle_due = 0.0
                self.find_me(r)
            if getattr(r, "held", None):
                self.held_check(r)                     # (e08, A7) held as an obstacle, checked, rejoins
                if BOX_ASK and SELF_RESCUE and getattr(r, "held", None) and r.mode == "idle" and r.move is None \
                        and not r.silent and self.pos(r) is not None and not getattr(r, "tilted", False):
                    # (e22c, Nick 13 Nov ~10:00) a held robot is never a wall for good: it makes room when asked, and
                    # it takes the ladder's rungs like any standing robot
                    if r.__dict__.get("make_room") is not None and t >= r.busy_until:
                        self.make_room_step(r)
                    if r.move is None:
                        self.rescue_watch(r)
                if r.mode not in ("gone",):
                    self.pump(r)
                continue
            if r.__dict__.get("probe_active") is not None:
                self.probe_over(r)                     # (e10, C2) every tick: the return before any other move
            if EDGE_SETTLE and r.mode == "idle" and r.move is None:
                q_ = self.settle_due(r)                # (e28, 2) belief and camera apart near an edge: a test move
                if q_ is not None and not (SETTLE_AGREE and self.settle_by_agreement(r, q_)):
                    self.settle_start(r, q_)
            plan_free = self.plan_slot(r)              # (e22, 6) planning paced by its measured cost; steering above
            pt0 = self.cpu_clock() if plan_free else None     # and below always runs
            if half:
                self.edge_watch(r)                     # (e08, A2) sure / unsure near an edge
                if SIDE_HEADING:
                    self.side_heading_watch(r)         # (e29) a trusted camera heading 30 deg off: reset
                self.felt_mark(r)                      # (e10, C2) the proven workspace grows under its wheels
                if NOPIC_RULE and self.__dict__.get("nopic_since") is not None:
                    self.no_picture_watch(r)           # (e13) no pictures: this robot's own risk-based limit
                if CONTACT_WATCH:
                    self.contact_watch(r)              # (e16, 8c) pushed while standing, or blocked while driving
                if self.edge_park_watch(r):            # (e12) held at an edge too long: parked, the others go on
                    continue
            if not plan_free and r.mode == "idle":
                r.plan_denied = True                   # (e22, 6) its plan waits for the next tick (it goes first then)
            elif r.mode == "idle" and t >= r.busy_until and self.pos(r) is not None and not r.silent and \
                    not self.start_check(r):
                pass                                   # (e10, run 2 incident d) put down over or at an edge: held
                                                       # (before anything else, the unsure-near-an-edge step too)
            elif TILT_FIRST and r.mode == "idle" and t >= r.busy_until and self.pos(r) is not None and not r.silent \
                    and getattr(r, "tilted", False) and self.tilt_recovery:
                self.start_move(r)                     # (e25b, F15) hung: its tilt recovery before any rescue or identity
                                                       # rung, lost or not (start_move -> recover_step)
            elif r.mode == "idle" and t < r.__dict__.get("id_hold_until", -1e9):
                pass                                   # (e18) standing while the layer watches its identity move
            elif r.mode == "idle" and t < (r.__dict__.get("search_hold_until") or -1e9):
                pass                                   # (e21, 2) it must hold still while a robot near it is searched for
            elif r.mode == "idle" and t >= r.busy_until and r.__dict__.get("make_room") is not None and not r.silent \
                    and self.pos(r) is not None and not getattr(r, "tilted", False) and self.make_room_step(r):
                pass                                   # (e18, 4) out of a lost robot's way first
            elif r.mode == "idle" and r.__dict__.get("hd_drive") is not None and not r.silent:
                self.ask_heading_click(r)              # (e13) its heading from a second click: it waits for it
                r.busy_until = t + 0.5
            elif r.mode == "idle" and t >= r.busy_until and r.__dict__.get("hd_confirm") is not None and \
                    not r.silent and r.lost is None and self.pos(r) is not None and not getattr(r, "tilted", False) \
                    and r.__dict__.get("unsure") is None:
                self.heading_confirm_step(r)           # (e17, 2) a camera-confirmed heading before the next move
            elif r.mode == "idle" and t >= r.busy_until and not r.silent and self.pos(r) is not None and \
                    not getattr(r, "tilted", False) and self.strayed(r):
                res_s = self.stray_return(r)           # (e13) outside the readable area: back along ground it drove
                if res_s is not None:
                    r.coast = None
                    self.stopturn_move(r, res_s)
                else:
                    r.busy_until = t + 1.0
            elif r.mode == "idle" and t >= r.busy_until and r.__dict__.get("probe_ret") and not r.silent and \
                    self.pos(r) is not None and not getattr(r, "tilted", False):
                res_r = self.probe_return(r)           # (e10, C2) back from a probe first, lost or not (the camera
                if res_r is not None:                  # may not see there: it retraces its own path)
                    r.coast = None
                    self.stopturn_move(r, res_r)
                else:
                    r.busy_until = t + 0.5
            elif r.mode == "idle" and t >= r.busy_until and r.__dict__.get("unsure") and not r.silent and \
                    self.pos(r) is not None and not getattr(r, "tilted", False):
                self.unsure_step(r)
            elif r.mode == "idle" and t >= r.busy_until and self.pos(r) is not None and not r.silent and r.curve and \
                    not r.lost_hold and not (r.battery is not None and r.battery <= self.floor) and \
                    not (r.lost is not None and (r.bubble > 2 * BUBBLE_CAP if BLIND_RULE == "cap" else
                                                 self.blind_stop(r, self.pos(r), 5.0))):
                self.start_curve(r)                    # (11-05d) never waits: from the coast or the stand
            elif r.mode == "idle" and t >= r.busy_until and self.pos(r) is not None and not r.silent:
                if r.lost is not None and STAGES and BLIND_RULE != "cap" and self.blind_stop(r, self.pos(r), 5.0):
                    self.lost_limit_step(r)            # (e21, 2) veer if any move gains room, else pause and search
                elif r.lost is not None and (r.bubble > BUBBLE_CAP if BLIND_RULE == "cap" else
                                             self.blind_stop(r, self.pos(r), 5.0)):
                    if BLIND_RULE != "cap":
                        self.ask_place(r)              # (e13, Nick 12:56) a person clicks it on a picture
                    if self.never_still and t - r.__dict__.get("creep_t", -1e9) >= self.still_pause(r):
                        r.creep_t = t                  # (e17) creeps toward being found, never stands
                        if not self.creep_step(r, "lost at its blind limit"):
                            self.find_me(r)
                    else:
                        self.find_me(r)
                elif r.battery is not None and r.battery <= self.floor:
                    r.out_why = "battery %d %%" % r.battery
                    self.go_park(r, "battery %d %% (floor %d %%)" % (r.battery, self.floor))
                elif not r.lost_hold:
                    self.start_move(r)
            if r.__dict__.get("search") is not None and r.lost is None:
                self.search_end(r, "found")            # (a move that gains room ends it too: lost_limit_step)
            if plan_free:
                self.never_still_watch(r)              # (e17, Nick 12 Nov) held robots creep, never settle at 0
                self.light_watch(r)                    # (e25) an identity light nobody answered
                self.rescue_watch(r)                   # (e22, 1) never wait for a person: the ladder, after a dwell
                self.plan_done(r, pt0)
            if HEADING_LEG and r.mode == "move" and r.move is not None and not r.silent:
                self.heading_leg_watch(r)              # (e26) its heading against the camera's track, while driving
            if r.curve and r.mode == "move" and r.move is not None and r.move.get("curve") and not r.silent:
                self.queue_watch(r)                    # (e10, run 2 incident a, c) every tick: still on plan?
            if r.curve and r.mode == "move" and r.move is not None and r.move.get("curve") and not r.silent and \
                    (not r.queue or (HORIZON and len(r.queue) < self.h_qmax() and self.committed_s(r) < self.h_s() and
                                     r.move.get("t_drive") is not None)):
                self.plan_next(r)                      # (11-05d) the next piece queued while this one runs; (e26) and
                                                       # more, until H_S of motion is committed
            if r.mode not in ("gone",):
                self.pump(r)
            if r.mode not in ("out", "gone", "start") and t - r.last_sent > HEARTBEAT_S and \
                    not getattr(self, "link_separate", False):           # (e26) the link process sends them
                self.out(r, "status")
                r.last_status = t
            elif r.mode not in ("gone", "start") and t - r.last_status > STATUS_S:
                self.out(r, "status")
                r.last_status = t
        if HORIZON_MEASURED and int(t) != int(t - max(dt_, 0.05)):
            self.coast_sync()                          # (e29) once a second
        if t - self.last_motion >= 0.5:
            self.last_motion = t
            self.motion_row()
            if SELF_RESCUE:
                self.coverage_learn()                  # (e22, 1c) where the cameras find robots, learned
        if PLAN_BUDGET:
            self.tick_done()

    def watch(self, r):
        if r.mode in ("out", "gone", "start") or getattr(r, "held", None):
            return
        t = self.t
        # silence
        if r.heard is not None and t - r.heard > SILENT_S and not r.silent:
            r.silent, r.silent_t = True, t
            self.event(r, "silent", "nothing heard for %.0f s: kept as an obstacle where the camera sees it" % SILENT_S)
            p = self.pos(r)
            if p:
                r.traj = Traj.stand(t, *p, m=self.margin0(r))
        if r.silent:
            if r.cam is not None and self.fresh(r):
                r.traj = Traj.stand(t, r.cam[1], r.cam[2], m=self.margin0(r))
            if t - r.silent_t > OUT_SILENT_S:
                if self.silent_out:
                    r.mode, r.out_why = "out", "silent"
                    self.event(r, "out", "silent for %.0f s: out of the run (an obstacle where it is)" % OUT_SILENT_S)
                else:
                    # (e08, A7, Nick 30 Oct "no robot permanently out") held, checked, rejoins
                    self.hold_robot(r, "silent", "silent for %.0f s" % OUT_SILENT_S)
            return
        # nothing from the robot for a moment while it should be moving: it may have stopped where the camera has it
        if r.own is not None and t - r.own[0] > 1.0 and r.mode == "move" and r.cam is not None and \
                not getattr(r, "stale_cover", False):
            r.stale_cover = True
            r.traj = concat(Traj.stand(t, r.cam[1], r.cam[2], m=self.margin0(r)), r.traj) if r.traj is not None \
                else Traj.stand(t, r.cam[1], r.cam[2], m=self.margin0(r))
        elif r.own is not None and t - r.own[0] <= 1.0:
            r.stale_cover = False
        # lost by the camera
        if r.lost is None and r.cam is not None and not self.fresh(r):
            self.start_lost(r)
        if r.mode == "move" and r.move is not None and r.move.get("kind") not in ("stray return", "stray return back",
                                                                               "probe", "probe return") \
                and STRAY_RETURN and self.strayed(r):
            # (e13, e12's school practice: robots roamed past x 254 cm, where the camera cannot read, and stood lost)
            self.ease_stop(r, "outside the area the camera reads") if r.lost is not None else \
                self.halt(r, "outside the area the camera reads: comes back first")
            if r.lost is None:
                self.end_move(r)
            return
        if r.lost is not None and r.mode == "move" and r.move is not None:
            p = self.pos(r)
            if r.move.get("curve"):
                # (11-05d) a curve robot's plans carry the bubble in their edge margins and it loops in its own disc
                # when the bubble passes BUBBLE_CAP (find-me loop): it eases to a stop only when far more lost
                if p and (r.bubble > 2 * BUBBLE_CAP if BLIND_RULE == "cap" else
                          self.blind_stop(r, p, r.move.get("v", 5.0) * max(r.scale, 0.0))):
                    self.ease_stop(r, "bubble %.1f cm" % r.bubble)
            elif p and ((r.bubble > BUBBLE_CAP or edge_dist(self.rect, *p) - r.bubble < TURN_EDGE_CC)
                        if BLIND_RULE == "cap" else self.blind_stop(r, p, r.move.get("v", 5.0) * max(r.scale, 0.0))) \
                    and r.move["kind"] not in ("wiggle", "probe", "probe return", "outback") and \
                    not (SELF_RESCUE and r.move["kind"] in SHAPE_CHECKED_KINDS):
                # (e18) an out-and-back is checked safe at every place the camera might have it (its own pose may be far
                # off: found by its simulator batch, where a robot whose own pose said "off the board" was eased to a
                # stop the moment its identity drive began)
                # (e10) a probe goes out of the camera's view on purpose, and its return retraces the strip it proved
                self.ease_stop(r, "bubble %.1f cm" % r.bubble)
        # stuck: driving, wheels on, no camera travel
        mv = r.move
        if mv is not None and mv["phase"] == "drive" and r.scale > 0.3 and r.lost is None and mv.get("t_drive") and \
                t - mv["t_drive"] > STUCK_S + 1.0:
            hist = [q for q in r.cam_hist if q[0] > t - STUCK_S]
            if len(hist) >= 5 and math.dist(hist[0][1:], hist[-1][1:]) < 1.0 and r.own and r.own[4] in ("drive",
                                                                                                         "curve"):
                self.event(r, "stuck", "drive commanded, the camera saw it move %.1f cm in %.0f s: new move" % (
                    math.dist(hist[0][1:], hist[-1][1:]), STUCK_S))
                self.halt(r, "stuck")
                self.end_move(r)
                if SIDE_STALL:
                    self.stall_back(r, hist)
        # (e30, MIRLT_SIDE_STALL) the wheels' own travel against the camera over the last STUCK_S, whatever piece runs
        # (a curve robot's 1.4 s pieces never reach the stuck check above, which times one piece)
        if SIDE_STALL and r.move is not None and r.lost is None and not getattr(r, "tilted", False) and \
                r.__dict__.get("recover") is None and t - r.__dict__.get("wstall_t", -1e9) > STUCK_S and \
                r.own is not None and r.own[4] in ("drive", "curve") and not str(r.move.get("kind", "")).startswith(
                    ("recover", "rescue", "outback", "wiggle", "hdconfirm")):
            hist = [q for q in r.cam_hist if q[0] > t - STUCK_S]
            if len(hist) >= 5 and self.wheel_stall(r, hist):
                r.wstall_t = t
                self.counts["wheel_stalls"] = self.counts.get("wheel_stalls", 0) + 1
                self.event(r, "stuck", "its wheels drove %.1f cm while the camera saw it move %.1f cm in %.0f s: new move"
                           % (self.own_path(r, hist[0][0], hist[-1][0]), math.dist(hist[0][1:3], hist[-1][1:3]), STUCK_S))
                self.halt(r, "stuck")
                self.end_move(r)
                self.stall_back(r, hist)
                mv = None
        # (11-05d) a curve piece well past its time (off its path, slowed, bent): re-aimed from where it is with a new
        # piece (farc), no stop
        if REAIM and mv is not None and mv.get("curve") and mv.get("t_drive") is not None and r.scale > 0 and \
                t - mv["t_drive"] > 1.5 * mv["L"] / max(0.5, mv["v"] * r.scale) + 3.0 and r.lost is None:
            p, h = self.pos(r), self.heading(r)
            res = self.pick_curve(r, p[0], p[1], h, t)
            if res is not None:
                kind, cell, k, L, v, side, _ = res
                self.event(r, "overdue piece", "piece %d ran %.0f s (planned %.0f): re-aimed from where it is "
                           "(farc, no stop)" % (mv["drive_id"], t - mv["t_drive"], mv["L"] / max(0.5, mv["v"])))
                self.control(r, "farc %.5f %.1f" % (k, L), "farc")
                for q in r.queue:
                    st = r.steps.get(q["drive_id"])
                    if st:
                        st["status"] = "dropped"
                r.queue = []
                ex, ey, eh = arc_at(p[0], p[1], h, k, L)
                mv.update(k=k, L=L, x=p[0], y=p[1], h=h, end=(float(ex), float(ey)), h1=float(eh), side=side,
                          t_drive=t, t0=t, kind=mv["kind"] + "+reaimed")
                if cell is not None:
                    self.cmenu.use(cell, r.name)
                self.counts["reaimed"] = self.counts.get("reaimed", 0) + 1
                self.retraj_curve(r)
        # a move that takes far too long
        if mv is not None:
            est = turn_s(mv["turn"]) + (drive_s(mv["L"], mv["v"]) if mv["L"] else 0.0)
            if t - mv["t0"] > 3.0 * est + 15.0 and not mv.get("paused"):
                self.event(r, "slow move", "move %d took %.0f s (estimate %.0f): ended (%s, scale %.2f, own %s)" % (
                    mv["n"], t - mv["t0"], est, mv["kind"], r.scale, r.own[4] if r.own else "-"))
                self.halt(r, "move timed out")
                self.end_move(r)

    # -- (e13, Nick 12:56) a person clicks the held robot on a camera's picture ----------------------------------------
    def ask_place(self, r):
        """Held because its error sum could reach an edge: ask for a click (once per hold; place_fn set by the host:
        the request file for Mission Control and the terminal's line). Said loudly either way."""
        if SELF_RESCUE:
            # (e22, 1) no click asked for: a note; the ladder moves it (rescue_watch)
            self.rescue_note(r, "would have asked for a click", "its possible error could reach an edge here")
            return
        if r.__dict__.get("place_asked"):
            return
        r.place_asked = self.t
        p = self.pos(r)
        self.counts["place_asked"] = self.counts.get("place_asked", 0) + 1
        self.event(r, "NEEDS A HAND", "%s holds: its possible error could reach an edge. Click it on any camera's "
                   "picture in Mission Control (or put it on a sticker and click that point on the map): it moves again "
                   "from there" % r.name)
        fn = getattr(self, "place_fn", None)
        if fn is not None:
            try:
                fn(r.name, p)
            except Exception:  # noqa: BLE001
                pass

    def heading_drive_cm(self, r, p, sig, v=5.0):
        """(e13, Nick 13:01) How far it may drive straight to show its heading: as far as the fresh error sum (sig, grown
        0.07 cm per cm driven) + half the body + its stop stay inside the edge rule in ANY direction (its heading is
        the unknown): L = (edge distance - sig - half diagonal - stop) / (1 + 0.07). The longer, the better the heading
        (+- atan(sig sqrt 2 / L))."""
        e = edge_dist(self.rect, *p)
        L = (e - sig - HALF - SR.stop_cm(v)) / (1.0 + BLIND_PER_CM)
        for o in self.others(r):             # never into another robot's spot: the circles kept apart
            q = self.pos(o)
            if q is not None:
                L = min(L, math.dist(p, q) - 2 * HALF - PLAN_GAP - sig)
        return max(0.0, L)

    def ask_heading_click(self, r):
        hd = r.__dict__.get("hd_drive")
        if hd is None or hd.get("asked"):
            return
        hd["asked"] = self.t
        r.place_asked = self.t
        self.event(r, "NEEDS A HAND", "%s drove %.0f cm straight to show its heading: click it again on a picture "
                   "(or confirm the motion detector's spot): the line between the clicks is its heading" % (
                       r.name, hd["L"]))
        fn = getattr(self, "place_fn", None)
        if fn is not None:
            try:
                fn(r.name, hd["p0"], stage="heading", first=hd["p0"], drive_cm=hd["L"], sigma_cm=hd["sig"])
            except TypeError:
                fn(r.name, hd["p0"])
            except Exception:  # noqa: BLE001
                pass

    def on_place(self, name, ans):
        """A person's click (place_click answer: x, y, sigma_cm, heading or None): the robot's position is set there and
        its error sum restarts at the click's own accuracy; the heading too if the nose was clicked (else its gyro's
        heading, whose doubt keeps growing slowly). The next camera fix's residual is logged by the host."""
        r = self.R.get(name)
        if r is None:
            return
        x, y, sig = float(ans["x"]), float(ans["y"]), float(ans["sigma_cm"])
        h = ans.get("heading")
        h = float(h) if h is not None else self.heading(r)
        if ans.get("stage") == "heading":
            r.hd_drive = None
            if ans.get("heading") is not None:
                self.event(r, "heading from two clicks", "%.0f deg +- %.1f (clicks %.1f cm apart)" % (
                    h, ans.get("heading_pm") or 0.0, ans.get("drive_seen_cm") or 0.0))
                self.counts["heading_clicks"] = self.counts.get("heading_clicks", 0) + 1
        own0 = (r.own[1], r.own[2]) if r.own is not None else None
        r.place = dict(t=self.t, x=x, y=y, own=own0, how=ans.get("how", "click"))
        if SHAPE:
            r.shape.anchor(self.t, x, y, h, sig, "placed by a click")      # (e21, 1) the click's own accuracy
        r.id_proof = (self.t, x, y, "a person's click")      # (e25) a person named this robot's spot
        r.id_unproven = None
        self.out(r, "fpose %.2f %.2f %.2f %.2f %.2f" % (x, y, h, max(1.0, sig), 3.0 if ans.get("heading") is not None
                                                        else 10.0))
        if self.refused_now(r):
            return                              # (e25b, F3) a click on another robot's body: refused, said
        if r.own is not None:
            r.own = (r.own[0], x, y, h) + tuple(r.own[4:])
        if r.lost is not None:
            r.lost.update(base=sig, drive=0.0, turn=0.0, after_turn=0.0, at=(x, y))
        r.bubble = sig
        r.pc = None
        try:
            if r.fp is not None:
                self.fp_fix(r, self.t, x, y, ans.get("heading"), sig, "click")
        except Exception:  # noqa: BLE001
            pass
        r.place_asked = None
        r.busy_until = self.t
        if r.stopped_hard:
            self.close_break(r)
        if ans.get("stage", "position") == "position" and HEADING_CLICKS:
            # (Nick 13:01) its heading: a straight drive as long as is safe, then a second click
            L = self.heading_drive_cm(r, (x, y), sig)
            if L >= 2.0 * sig:               # shorter, the two clicks could not tell a heading at all (+- > 35 deg)
                tr = Traj.move(self.t + 0.2, (x, y), h, 0.0, L, BACK_V, m0=self.margin0(r))
                if all(clearance_profile(tr, o.traj, now=self.t)[-1] >= REFLEX_CC for o in self.others(r)):
                    r.hd_drive = dict(p0=(x, y), L=L, sig=sig, t=self.t)
                    mv = dict(kind="heading drive", cell=None, turn=0.0, L=L, v=BACK_V, t0=self.t, p0=(x, y), h0=h,
                              h1=h, end=tr.end, phase="turn", n=r.n_moves + 1, drive_id=None, turn_id=None,
                              t_drive=None, adj_scale=1.0, rev=False)
                    mv["drive_id"] = self.send_step(r, "fs %%d D %.2f %.2f %.2f %.2f %.2f %.2f 0 -" % (
                        x, y, tr.end[0], tr.end[1], h, BACK_V))
                    r.move, r.traj, r.mode = mv, tr, "move"
                    r.n_moves += 1
                    self.event(r, "heading drive", "%.1f cm straight (the most its fresh +- %.1f cm and body allow): "
                               "its heading will be +- %.0f deg from the two clicks" % (
                                   L, sig, math.degrees(math.atan(sig * math.sqrt(2) / L))))
                    self.pump(r)
        self.counts["placed"] = self.counts.get("placed", 0) + 1
        self.event(r, "placed by a click", "%s set at %.1f, %.1f (+- %.1f cm%s, %s): it moves again with a new running "
                   "total" % (r.name, x, y, sig, ", heading %.0f deg" % h if ans.get("heading") is not None else "",
                              ans.get("how", "click")))

    def blind_stop(self, r, p, v=5.0):
        """(e13, CLAUDE.md "never give up") True when this lost robot's whole possible error could reach an edge: its
        bubble (grown with every cm and degree blind) + half its body + its stop at speed v, against its distance to the
        nearest edge (or unproven ground). Until then it keeps moving on its own wheels and gyro."""
        if p is None or r.lost is None:
            return False
        self.counts["blind_checks"] = self.counts.get("blind_checks", 0) + 1
        if SHAPE and not self.ekf_live(r):
            return self.shape_room(r, p, v) < 0.0          # (e21, 1) the shape's reach toward each edge, not a circle
        if r.__dict__.get("excursion") is not None:
            # (e18, 5) a blind leg its record allowed: the board's own edges (the leg was checked against them with its
            # predicted error at every point; unseen ground is not an edge)
            return self.board_edge(*p) - r.bubble < HALF + SR.stop_cm(max(0.0, v) if v and v > 0.3 else None)
        return edge_dist(self.rect, *p) - r.bubble < HALF + SR.stop_cm(max(0.0, v) if v and v > 0.3 else None)

    def shape_room(self, r, p, v=5.0, ell=None):
        """(e21, 1) Room left (cm) for r's error shape centred at p: its reach toward each edge less half its body and its
        stop at speed v. Under 0: its possible error could reach an edge."""
        ell = ell or r.shape.ellipse()
        rect = self.rect
        if r.__dict__.get("excursion") is not None:
            b = getattr(self.ws, "board", None) if self.ws is not None else None
            rect = tuple(b) if b is not None else tuple(self.rect)[:4]
        return ES.rect_margin(rect, p[0], p[1], *ell) - HALF - SR.stop_cm(max(0.0, v) if v and v > 0.3 else None)

    def ease_stop(self, r, why):
        self.why_zero(r, "lost: eases to a stop (%s)" % why)
        if r.new_fw:
            self.control(r, "fspd 0.30", "fspd")
        self.halt(r, "eases to a stop: " + why)
        self.event(r, "find me", "bubble too big (%s): eases to a stop, then wiggles" % why)
        self.end_move(r)

    def find_me(self, r, safe_checked=False):
        if self.t < r.wiggle_due:
            return
        if not safe_checked and not self.can_turn_here(r):
            r.wiggle_due = self.t + 3.0
            if not r.stopped_hard:
                self.trophy_break(r, "lost near an edge: stands until seen")
            return
        p, h = self.pos(r), self.heading(r)
        mv = dict(kind="wiggle", cell=None, turn=WIGGLE_DEG, L=0.0, v=5.0, t0=self.t, p0=p, h0=h, h1=h, end=p,
                  phase="turn", n=r.n_moves + 1, drive_id=None, turn_id=None, t_drive=None)
        self.send_step(r, "fs %%d T %.2f -" % wrap180(h + WIGGLE_DEG))
        self.send_step(r, "fs %%d T %.2f -" % wrap180(h - WIGGLE_DEG))
        mv["turn_id"] = self.send_step(r, "fs %%d T %.2f -" % wrap180(h))
        r.move, r.mode = mv, "move"
        r.traj = Traj.stand(self.t, *p, m=self.margin0(r))
        r.n_moves += 1
        r.wiggle_due = self.t + 4.0
        self.fallback(r, 6, "find-me wiggle", "lost, bubble %.1f cm over %.0f" % (r.bubble, BUBBLE_CAP))
        self.why_zero(r, "find-me wiggle (lost)")
        self.pump(r)

    def motion_row(self):
        for r in self.R.values():
            h = [q for q in r.own_hist if q[0] >= self.t - 0.6]
            trans = anym = 0
            if r.own is not None and self.t - r.own[0] < 1.0 and len(h) >= 2 and r.mode not in ("out", "gone"):
                d = math.dist(h[0][1:3], h[-1][1:3])
                dth = abs(wrap180(h[-1][3] - h[0][3]))
                dt = max(0.1, h[-1][0] - h[0][0])
                trans = int(d / dt >= 1.0)
                anym = int(trans or dth / dt >= 4.0)
            self.zero_watch(r, trans)
            p = self.pos(r)
            self.log("motion", dict(t=round(self.t, 2), robot=r.name, any=anym, translating=trans,
                                    x=round(p[0], 1) if p else "", y=round(p[1], 1) if p else "",
                                    bubble=round(r.bubble, 2) if r.lost else 0.0, mode=r.mode,
                                    lost=int(r.lost is not None), battery=r.battery if r.battery is not None else "",
                                    style="curve" if r.curve else "stopturn"))

    def zero_watch(self, r, trans):
        """(11-05d) Speed-zero moments from the robot's own wheels (FOLLOW, 10 a second): its speed under 1 cm/s
        (translating 0) while in the roam; each one logged (zeros.csv) with why: the latest reason the controller
        noted in the 3 s before (a stop-turn move, a reverse, a hard stop, the watchdog, a coast that ran out ...)."""
        if r.mode in ("out", "gone", "start") or r.own is None or self.t - r.own[0] > 1.0:
            if r.zero is not None:
                self.close_zero(r)
            return
        if not trans and r.zero is None:
            zw = r.zero_why
            why = zw[0] if zw and self.t - zw[1] <= 3.0 else ("stop-turn (turns on the spot)" if not r.curve else
                                                             "unexplained")
            r.zero = dict(t=self.t, why=why)
        elif trans and r.zero is not None:
            self.close_zero(r)

    def close_zero(self, r):
        z = r.zero
        r.zero = None
        dur = self.t - z["t"]
        r.zeros.append((z["t"], dur, z["why"]))
        key = z["why"].split(":")[0].split(" (")[0]
        self.counts["zeros"][key] = self.counts["zeros"].get(key, 0) + 1
        self.log("zeros", dict(t=round(z["t"], 2), robot=r.name, style="curve" if r.curve else "stopturn",
                               dur_s=round(dur, 2), why=z["why"]))

    def begin(self, name, held=None):
        """The robot is following (run follow) and seen: it joins the roam. held: (e08, A7) "heading" when its heading
        crawl failed: it joins held as an obstacle, and a nudge the camera watches finds its heading."""
        r = self.R[name]
        r.mode = "idle"
        if held:
            self.hold_robot(r, held, "its heading is not known (the heading crawl failed)" if held == "heading" else
                            str(held))
        r.curve = self.uses_curves(r)
        r.zero_why = ("the start (standing)", self.t + 1.0)
        self.event(r, "motion", "curves (continuous: firmware %s)" % r.fw if r.curve else
                   "stop-turn-drive (%s)" % ("chosen" if self.motion_style == "stopturn" else
                                            "firmware %s is older than %s" % (r.fw or "?", ARC_FW)))
        p = self.pos(r)
        if p:
            r.traj = Traj.stand(self.t, *p, m=self.margin0(r))

    def sent(self, name):
        """The runner forwarded something to this robot outside the controller (a camera fix): heartbeat met."""
        r = self.R.get(name)
        if r is not None:
            r.last_sent = self.t

    def all_out(self):
        return all(r.mode in ("out", "gone") for r in self.R.values())
