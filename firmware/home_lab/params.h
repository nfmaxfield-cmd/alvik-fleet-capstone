// Tunable settings for every experiment.
// Change them here (then re-upload), or live from the laptop console with
//   set <name> <value>      e.g.  set lf_base_rpm 40
// Live changes last until the robot is switched off.
#pragma once

struct Param {
  const char* name;
  float value;
  const char* help;
};

// Starting values are reasonable guesses, not measurements. The sensor
// explorer and your first runs should replace the threshold guesses.
Param PARAMS[] = {
  // --- turn test ---
  {"turn_n",          12,   "turns per run"},
  {"turn_deg",        90,   "size of each turn, degrees"},
  {"turn_alt",         0,   "0 = always turn left, 1 = alternate left/right"},
  {"turn_method",      1,   "0 = library rotate(), 1 = IMU-feedback turn"},
  {"turn_max_rpm",    40,   "IMU turn: top wheel speed"},
  {"turn_min_rpm",    10,   "IMU turn: slowest wheel speed near the target"},
  {"turn_kp",        1.0,   "IMU turn: wheel rpm per degree of heading error"},
  {"turn_tol_deg",   1.5,   "IMU turn: done when within this many degrees..."},
  {"turn_hold_ms",    80,   "...for this long"},
  {"turn_timeout_ms",5000,  "give up on a turn after this long"},
  {"settle_ms",      400,   "wait after a turn before reading the final heading"},
  {"turn_gap_ms",    300,   "pause between turns"},

  // --- line following (lap test and grid test) ---
  {"lf_base_rpm",     30,   "cruise wheel speed (motor max is 70)"},
  {"lf_kp",           30,   "steering rpm per unit of line error"},
  {"lf_kd",          0.5,   "steering rpm per unit/s of error change"},
  {"lf_max_corr",     25,   "cap on steering correction, rpm"},
  {"lf_line_thr",    300,   "a line sensor above this is on tape (check with sensor_explorer)"},
  {"lf_lost_ms",     500,   "stop if no sensor sees tape for this long"},
  {"lf_trace",         0,   "1 = also log every control step (50/s) for tuning"},

  // --- lap marker (a colored sticker on the tape) ---
  {"lap_n",            3,   "laps to time after the first marker crossing"},
  {"lap_min_ms",    3000,   "ignore the marker for this long after a lap"},
  {"mk_h_lo",        340,   "marker hue window start, degrees (red wraps past 0)"},
  {"mk_h_hi",         20,   "marker hue window end, degrees"},
  {"mk_s_min",      0.40,   "marker minimum saturation"},
  {"mk_v_min",      0.15,   "marker minimum brightness (keep well above black tape's reading, or tape noise looks red)"},
  {"mk_samples",       3,   "consecutive matching readings to count a marker"},

  // --- grid test ---
  {"grid_mode",        0,   "0 = stop at every node (lab style), 1 = drive through straight nodes"},
  {"grid_stop_ms",   300,   "stop-mode pause at each node (the lab navigator settles 0.3 s)"},
  {"grid_center_cm", 3.5,   "distance from line sensors to wheel axle: how far to roll before turning"},
  {"grid_ignore_cm",   5,   "after a node, ignore crossings for this distance"},
  {"grid_cross_samples", 2, "consecutive all-dark readings to count a crossing"},

  // --- straight-line test (E2) ---
  {"straight_cm",     60,   "straight test: distance to drive, cm"},
  {"straight_rpm",     0,   "straight test: 0 = library move(), otherwise both wheels at this rpm"},

  // --- demo routines (open floor, no tape) ---
  {"demo_route",       0,   "0 = by robot name, 1 = L route (Left's), 2 = circle (Center's), 3 = square"},
  {"square_cm",       50,   "square route: side length, cm"},
  {"square_laps",      1,   "square route: laps (left turns, ends where it started)"},
  {"demo_a_cm",       30,   "first straight leg, cm"},
  {"demo_b_cm",       30,   "Left: leg after the right turn, cm"},
  {"demo_r_cm",       20,   "Center: circle radius, cm"},
  {"demo_speed_cms",   8,   "Center: speed around the circle, cm/s (max about 12)"},
  {"demo_circle_lead_deg", 3, "Center: stop the circle this many degrees early (it coasts)"},

  // --- own pose (survey and follow): wheel distance + gyro heading, camera fixes blended in ---
  {"drive_kct",        3,   "straight drives: degrees of steering per cm off the line"},
  {"drive_max_corr",   8,   "straight drives: most steering away from the line's heading, degrees"},
  {"drive_kh",         4,   "straight drives: turn rate (deg/s) per degree of heading error"},
  {"drive_accel",     20,   "straight drives: speed-up and slow-down, cm/s per s"},
  {"pose_q_cm",     0.01,   "own pose: position variance added per cm driven (cm^2/cm)"},
  {"pose_q_deg",   0.003,   "own pose: heading variance added per degree turned (deg^2/deg)"},
  {"pose_q_dps",   0.002,   "own pose: heading variance added per second (deg^2/s, gyro drift)"},
  {"fix_max_age_ms", 1500,  "follow: ignore a camera fix older than this (2026-11-12e21: 1500, the measured fix delay's 95th percentile 1.39 s on 11 Nov; the Pi sends its own measured value; 1000 before)"},
  {"fix_gate",         4,   "follow: ignore a fix further than this many standard deviations (and 3 cm) from the own pose"},
  {"pose_sd_per_cm", 0.095, "own pose (2026-11-12e21): its position sd grows this much per cm driven, linearly (the measured record: sideways error 0.232 cm per cm at 95 %, / 2.45); 0 = the old pose_q_cm growth (variance per cm)"},
  {"pose_hist_ms",  3840,   "own pose (2026-11-12e21): how far back the pose history is used for a fix (at most 3840: 96 x 40 ms); 1280 = the old 32-entry history"},
  {"fix_escape_n",     0,   "follow (2026-11-12e21): after this many fixes in a row refused as too far whose offsets agree with each other (within fix_gate camera sigmas), the own pose is wrong: it takes the camera's offset; 0 = never (the old ratchet). 2026-11-13e22 (Nick 13 Nov): 0 for the first flash, the Pi's escape only (the robot cannot check who the camera saw; the Pi can); 5 = e21's own escape"},

  // --- survey drive (camera self-calibration) ---
  {"survey_size_cm",  80,   "survey: legs 10,10,20,20,... cm; stops before a leg longer than this"},
  {"survey_clear_cm", 10,   "survey: end a leg early if something is closer than this ahead, then drive back"},
  {"survey_cms",      10,   "survey: driving speed, cm/s"},

  // --- step follower (laptop sends steps from plan.json) ---
  {"tof_recess_cm",  0.25,  "front distance sensor sits this far behind the front face (to be measured)"},
  {"tof_ahead_cm",   4.5,   "front distance sensor sits this far ahead of the wheel axle (turning centre); 9.5 cm body / 2 - tof_recess_cm"},
  {"tof_min_cm",       2,   "front distance sensor: readings below this are not trusted"},
  {"tof_ms",          66,   "approach: read the front distance sensor this often (it updates about 15 times a second)"},
  {"tof_lag_ms",      33,   "approach: a reading is this old on average when read (half a frame; to be measured)"},
  {"front_margin_cm",  2,   "follow: stop if the front reading is this much below what the map expects"},
  {"front_confirm_ms", 100, "survey/follow: the front reading must stay too close this long (2 sensor frames) to stop"},
  {"follow_look_cm",  12,   "follow: straight drives stop for anything in the robot's path closer than this (all 5 zones)"},
  {"path_half_cm",  5.25,   "survey/follow: half the width of the robot's path checked ahead (half the body + 0.5 cm)"},
  {"front_end_cm",     2,   "follow drives: check the path only as far as the step still goes, plus this"},
  {"fuse_from_cm",    10,   "approach: average readings below this (reading + wheel distance = board position)"},
  {"follow_log_hz",   10,   "follow: FOLLOW records per second"},
  {"follow_quiet_ms", 1500, "follow: say so when nothing has come from the laptop for this long"},
  {"follow_wd_ms",      0,  "follow: (2026-11-05b) heartbeat watchdog: a step brakes and fails (watchdog) when nothing has come from the laptop for this long; 0 = off"},
  // firmware 2026-10-28a (one system): front stops counted in sensor readings; the arc step; the dance
  {"obs_n",            0,   "follow/survey: a front stop needs this many readings in a row too close (new readings, ~15 a second; 0 = front_confirm_ms as before)"},
  {"arc_kr",           2,   "follow arc (step C): heading correction towards the circle, deg per cm off its radius (at most 20 deg)"},
  // firmware 2026-11-05c (continuous curves: follow step R, farc, coast, dodge)
  {"arc_k_scale",      1,   "curves (step R): curvature asked x this (calibration, saved with save; 1 = as asked)"},
  {"arc_d_scale",      1,   "curves (step R): length asked x this (calibration, saved with save; 1 = as asked)"},
  {"arc_kct",          3,   "curves (step R, straight pieces): degrees of steering per cm off the path (at most 20)"},
  {"arc_coast_ms",   800,   "curves: nothing queued at an R piece's end: go on round the same curve this long, then brake (0 = brake at once)"},
  {"arc_vmin",         2,   "curves: slowest coast speed, cm/s"},
  // firmware 2026-12-10e29 (the 10 Dec home run: robots stopped after every move when the Pi's pass outlasted the horizon)
  {"arc_coast_slow",   1,   "curves: 1 = the coast slows from the piece's speed to arc_vmin over arc_coast_ms instead of running at full speed, then brakes from arc_vmin (0 = 2026-11-05c: full speed, then brake)"},
  {"arc_dodge_r",      6,   "curves: front check in an R piece: dodge on a curve of this radius (cm) away from the nearer side instead of stopping (0 = stop as before)"},
  {"arc_dodge_cms",    4,   "curves: dodge speed, cm/s"},
  {"arc_dodge_stop_cm", 4,  "curves: while dodging or coasting, brake if anything is this close ahead (cm)"},
  {"dance_rpm",       30,   "dance (step Z, `run dance`): wheel speed for its spins and wiggles"},

  // --- sensor stream ---
  {"stream_hz",       20,   "sensor stream rate"},

  // --- data set logging (every experiment except stream) ---
  {"raw_hz",          50,   "full sensor log rate during runs, per second (0 = off)"},
  {"sync_flash",       1,   "1 = flash both lights white at the start and end of each run, for lining up video"},
  {"sync_ms",        300,   "how long each sync flash stays on, ms (at least 3 camera frames)"},
  {"settle_start_ms", 500,  "pause before the start flash so the robot is still"},
  {"settle_end_ms",  1000,  "stand still this long at the end of a run, before the end flash (camera, gyro and end-pose checks see it at rest)"},
  {"start_nudge_cm",   2,   "turn/demo/straight/survey runs: roll this far forward and back after the start flash, so the camera sees which way the robot faces (0 = off)"},
  {"blink_codes",      1,   "1 = blink the robot's own light pattern during runs, so the camera can find and name it"},
  {"blink_code",       0,   "0 = pattern from the name (Left 1, Center 2, Right 3, others 4 pulses), or 1..4"},
  // --- light pattern on top for the camera (lights.h; tools/lights). OFF unless lights_mode is set ---
  {"lights_mode",      0,   "top light pattern: 0 = off, 1 = three LEDs in an L on GPIO pins (holder), 2 = Modulino Pixels strip (Qwiic)"},
  {"lights_seq",       0,   "L pattern: side LED cycle (160 ms slots) 0 = steady, 1 = 0111, 2 = 0011, 3 = 0101, 4 = 0001; differ for robots with the same holder"},
  {"lights_pin_c",    19,   "L pattern: Nano pin of the corner LED (19 = A2; pin numbers as for sw_left_pin; -1 = not wired)"},
  {"lights_pin_f",    20,   "L pattern: Nano pin of the front LED (20 = A3)"},
  {"lights_pin_s",    24,   "L pattern: Nano pin of the side LED (24 = A7)"},
  {"lights_strip_code", 0,  "strip: code 1..5 (0 = from the name: Left 1, Center 2, Right 3, any other name 4)"},
  {"lights_strip_bri", 10,  "strip: brightness 0..100 (low: a saturated LED blooms over its dark neighbours)"},
  {"lights_idle",      0,   "1 = pattern on from power-on, also between runs; 0 = only during runs (like the blink code)"},
  {"calib_blink_ms", 3000,  "calibration run: how long to stand still blinking its code before moving"},
  {"calib_roll_cm",   15,   "calibration run: roll this far forward and back (camera: heading and wheel distance scale), in the direction with most room it saw while spinning; shorter if there is less room"},
  {"calib_roll_min_cm", 5,  "calibration run: shortest roll worth making; with less room than this (+ safe_front_cm + calib_margin_cm) every way it does not roll"},
  {"calib_look_share", 0.5, "calibration look (2026-12-04e25): a direction is blocked at a range only where at least this share of the front readings that way lie at or inside it (the floor reads 10-16 cm on and off); 0 = the nearest single reading, as before. Chosen; DOE: yes"},
  {"calib_look_share_cam", 0.9, "... and where the laptop's cap covers the heading (the camera cleared it): this share (only readings that repeat in nearly every frame outvote the camera). Chosen; DOE: yes"},
  {"calib_margin_cm",  3,   "calibration run: keep this much more than safe_front_cm between the end of the roll and the nearest thing ahead"},
  {"calib_spin_r_cm",  8,   "calibration run: no spin if something is closer than this to its turning centre (corners sweep ~6.7 cm)"},
  {"calib_spin_deg", 720,   "calibration run: spin in place this far left, then back right (gyro scale, light offset, front sensor sweep: where to roll); 0 = skip"},
  {"calib_spin_rpm",  15,   "calibration run: wheel speed while spinning (15 = about 34 deg/s, 11 s a turn)"},
  {"calib_still_ms", 1000,  "calibration run: stand still this long after each roll and before/after each spin (gyro bias, camera pictures)"},

  // --- per-robot corrections (corr.h): saved on the robot, survive power-off; change with corr, not set, or
  //     set them and then `save` (2026-11-05a: what the calibration run does) ---
  // Out of the box (corr reset): 1, 0, 1. Every change is logged as a CORR record.
  {"gyro_scale",     1.0,   "turns: real turning / what the gyro counts (1.075 = the gyro misses 7.5% of every turn; same meaning as calib.py's gyro_scale)"},
  {"gyro_drift_dps", 0.0,   "turns: how fast the gyro's heading creeps while standing still, deg/s, left + (run gyro measures it)"},
  {"wheel_scale",    1.0,   "driving: real cm per wheel-counted cm (0.976 = it drove 97.6 of 100 cm; same meaning as calib.py's wheel_scale)"},
  {"gyro_check_s",    30,   "gyro run: stand still this long, measuring how fast the heading creeps"},

  // --- safety ---
  {"safe_front_cm",    7,   "stop if something is closer than this in front (0 = off)"},
  {"safe_lift",        1,   "1 = stop if the robot reports being lifted (0 = off, if it false-trips)"},
  {"tilt_stop_deg",    5,   "stop driving and refuse go / turn legs when pitch or roll is this far from its level (taken at the compass check), deg (0 = off; motion.h TILT)"},
  {"tilt_ms",        300,   "the tilt must last this long, ms"},
  {"level_max_deg",   20,   "(2026-12-05e26d) a level is taken only when the accelerometer is within this of straight down and near 1 g (still); 0 = no check (e25). Chosen: about 3x the flat board's worst (2.2 deg own offset + 4.1 deg driving); DOE no"},
  // --- (2026-12-04e25) tilt recovery by the low end (motion.h tilt::driveAllowed; home 4 Dec: hung tail-out 4 min) ---
  {"tilt_recover",     1,   "while tilted over its stop: 1 = the straight drive AWAY from its low end may start and run (tail low: forward; nose or a side low: backward); 0 = only a backward drive (firmware up to 2026-11-13e22)"},
  {"tilt_pitch_sign", -1,   "the sign of pitch a RAISED NOSE reads: -1 (inferred from the 4 Dec run; the e25 bench check settles it) or 1"},
  {"tilt_recover_share", 0.5, "its low end is the nose or the tail only when pitch carries at least this share of the tilt (else a side: backward only). Chosen; DOE: yes (the tilt-recovery DOE, corner-out)"},
  // --- (2026-12-09e28) the tilt escape past its own front edge guard (motion.h tilt::escapeEdge; home 5 Dec: 1,564 forward
  //     escapes refused by the robot's own edge guard while its nose was raised, tail low) ---
  {"tilt_escape_edge", 1,   "while tilted over its stop with the TAIL low (tilt::lowEnd -1), a straight FORWARD drive may pass the plywood edge guard (edge.h: a raised nose lifts the line sensors and the bottom zone off the wood, which reads as a drop) for at most tilt_escape_cm of its own travel; 0 = the guard always stops it (firmware up to 2026-12-05e26d)"},
  {"tilt_escape_min_deg", 4.1, "the tilt escape applies only over this tilt from its level: the largest tilt the robots read while driving on the plywood (motion.h TILT: 210,000 RAW rows, 2026-10-24/25), so driving never counts as a hang. Measured, not chosen; DOE: no"},
  {"tilt_escape_cm", 7.2,   "the most a forward drive travels past the edge guard while tail-low: half the body (4.75 cm: the most a tail can hang over while the axle is on the board) + the bumper's lip (1.0 cm, chosen) + the stopping distance at the 5 cm/s recovery speed (1.45 cm, the Pi's safety_rules.stop_cm). The Pi sends its own derived value at every run start. DOE: yes (bench: tail over 1 / 2 / 4 cm at the home step)"},
  // --- plywood edge guard (edge.h): OFF until tools/edge_check.py has the E0c edge rows ---
  {"safe_edge",        0,   "stop before an open plywood edge while driving forward: 0 = off, 1 = line sensors, 2 = distance sensor's bottom zone, 3 = both (backing up is blind)"},
  {"edge_dir",         0,   "line cue: +1 = readings go up past an edge, -1 = down, 0 = either way (from tools/edge_check.py)"},
  {"edge_thr",       400,   "line cue: a sensor this far from its learned plywood level (in edge_dir) is past the edge (placeholder)"},
  {"edge_max",         0,   "line cue: ...but no further than this (0 = no limit; set when tape moves the reading further than the edge)"},
  {"edge_n",           3,   "line cue: this many checks in a row (5-10 ms apart) before stopping"},
  {"edge_learn_ms",  300,   "line cue: learn each sensor's plywood level for this long at the start of a run, standing still"},
  {"edge_min_rpm",     2,   "edge guard: active only while the wheels average more than this forward (rpm)"},
  {"edge_bot_cm",     13,   "bottom-zone cue: the floor ahead has dropped away when the bottom zone reads more than this (placeholder)"},
  {"edge_bot_ms",    100,   "bottom-zone cue: ...for this long (2 sensor frames)"},

  // --- nose bumper switches, home dock, touch probe (switches.h, dock.h): OFF until the bumper is fitted ---
  // The bracket numbers (bump_*, bumper_cm) come from hardware/dock/dock_params.py (Arduino's CAD model of the
  // Alvik + the printed bracket); keep them equal to it. sw_gap_cm is still ASSUMED until E00e.
  {"sw_on",            0,   "nose bumper switches fitted and wired: 0 = no (dock/touch refuse to run, RAW swL/swR = -1), 1 = yes"},
  {"sw_left_pin",     17,   "left nose switch: Nano ESP32 pin, IDE numbering 'By Arduino pin' (17 = A0; D5 = 5, A1..A7 = 18..24); switch between the pin and GND, pressed = LOW"},
  {"sw_right_pin",    18,   "right nose switch: Nano ESP32 pin (18 = A1)"},
  {"sw_debounce_ms",   4,   "a switch must read the same this long to count (lever switches chatter 1-5 ms)"},
  {"bumper_cm",        0,   "nose bracket fitted: it sticks out this far in front of the shell, cm (1.34 = the printed one; 0 = none): the calibration's spin and roll keep this much more room"},
  {"bump_ahead_cm", 6.10,   "wheel axle (turning centre) to the bracket's front face, cm (dock_params.py BUMP_AHEAD_MM / 10)"},
  {"bump_half_cm",  4.27,   "each switch's lever touches this far left/right of the centre line, cm (dock_params.py SWITCH_LATERAL_MM / 10)"},
  {"sw_gap_cm",     0.02,   "the bracket face is still this far from what it touches when a lever clicks, cm (ASSUMED lever travel: E00e)"},
  {"dock_rpm",         6,   "dock/touch: creeping speed, wheel rpm (6 = about 1.1 cm/s)"},
  {"dock_press_rpm",   2,   "dock: the clicked side's wheel keeps pushing this gently while the other side pivots in"},
  {"dock_pivot_rpm",   5,   "dock: the other wheel's speed while it pivots"},
  {"dock_seat_ms",   250,   "dock: after both click, both wheels push at dock_press_rpm this long so the face sits flush"},
  {"dock_max_cm",     40,   "dock/touch: give up if no switch clicks within this much wheel travel (wheels slip while the funnel turns the robot)"},
  {"dock_pivot_ms", 6000,   "dock: give up if the second switch has not clicked this long after the first"},
  {"dock_still_ms", 3000,   "dock: stand still, docked, this long (gyro drift at a known heading)"},
  {"dock_drift_max_dps", 0.5, "dock: a heading drift above this while docked is not used (something moved it)"},
  {"dock_back_cm",     8,   "dock run: back out this far at the end (0 = stay docked, e.g. to tape-measure it)"},
  {"dock_n",           1,   "dock run: dockings per run (each after backing out dock_back_cm; 0 back-out = 1 docking)"},
  {"stripe_thr",     300,   "dock stripe: a line sensor this far from its level at the start of the creep is on the stripe"},
  {"stripe_dir",       1,   "dock stripe: +1 = readings go up on it (dark), -1 = down, 0 = either way"},
  {"dock_twist_deg", 0.5,   "dock: a heading change this big before the first click means the funnel has started turning the robot (twist_at_cm)"},
  {"stripe_on",        0,   "dock: 1 = learn and log the floor stripe (dock version 1 only; version 2 has none)"},
  {"posts_n",          1,   "posts run: measurements per run (back off posts_back_cm after each)"},
  {"posts_back_cm",    6,   "posts run: back off this far after each measurement"},
  {"posts_max_cm",    12,   "posts run: give up after this much creep with no click (miss both: start 2-8 cm from the posts)"},
  {"posts_pivot_max_deg", 8, "posts: a lever that has not clicked after the robot has pivoted this far has missed its post"},
  {"touch_back_cm",    2,   "touch run: back off this far after each click"},
  {"touch_n",          1,   "touch run: touches per run (back off touch_back_cm, wait, creep again)"},
  // Firmware 2026-10-25b (Nick, 2026-10-25: "one attachment in total with switches in the back"): the switches,
  // the ID lights and the charging pads sit on one attachment at the robot's BACK, so the front distance sensor
  // and the front line sensors (edge guard) stay clear. The robot then backs into what it touches.
  {"sw_back",          0,   "the switch attachment is at the BACK: 1 = dock / touch / posts creep backwards into the wall and leave forwards (switch faces e02_back_face_cm behind the axle); 0 = the old nose bracket (front)"},
  {"e02_back_face_cm", 6.10, "wheel axle to the back attachment's face, cm (6.10 = hardware/dock/build_attachment_v3.py's rear bar: the nose bracket mirrored, 47.6 + 13.4 mm; a design number until a printed one is tape-measured)"},

  // --- E02 accuracy experiment (e02.h, firmware 2026-10-21a/b; docs/data-formats.md "E02") ---
  // Boards, floor frame (the camera's): the x board runs along x (a line y = e02_xboard_cm), the y board along y
  // (x = e02_yboard_cm); side = which side of the robot the board is on (-1: lower y / lower x, +1: higher).
  {"e02_xboard_side",  0,   "E02: the x board (along x) is at the low-y end (0 or -1) or the high-y end (1) of the plywood"},
  {"e02_yboard_side",  0,   "E02: the y board (along y) is at the low-x end (0 or -1) or the high-x end (1)"},
  {"e02_xboard_cm",    0,   "E02: the x board's face (the side the robot touches) is the line y = this, floor cm (camera-measured)"},
  {"e02_yboard_cm",    0,   "E02: the y board's face is the line x = this, floor cm (camera-measured)"},
  {"e02_xboard_deg",   0,   "E02: the x board's face is turned this far from the x axis, deg (left +; 0 = along it)"},
  {"e02_yboard_deg",   0,   "E02: the y board's face is turned this far from the y axis, deg (left +; 0 = along it)"},
  {"e02_face_cm",      0,   "E02: wheel axle to the front face that touches the board, cm (0 = bump_ahead_cm with the nose bracket (bumper_cm > 0), else tof_ahead_cm + tof_recess_cm)"},
  {"e02_find_max_cm", 60,   "find: give up if no bump within this much creep (less when the pose says the board is nearer: + e02_find_margin_cm)"},
  {"e02_find_margin_cm", 25, "find: creep at most this much past where its own pose says the board is (a route without corrections ends 10-25 cm off)"},
  {"e02_find_tol_cm",  8,   "find: a bump this much SOONER than its own pose says the board is fails the find (another robot in the way?); a later one can only be the board"},
  {"e02_find_tol_pct", 20,  "find: tolerance and creep margin grow by this % of the distance driven since the pose was last set (camera fix or find): dead reckoning without corrections drifts"},
  {"e02_find_slow_cm", 10,  "find: drive at e02_cms until this far from where it believes the board is, then creep"},
  {"e02_find_stage_cm", 25, "find (pose known): first go to the point this far from both board faces, so both approaches are short (0 = off)"},
  {"e02_find_back_cm", 8,   "find: back off this far from each board after squaring up (8 keeps the board beyond safe_front_cm); reverse find: drive forward this far off it"},
  {"e02_find_reverse", 0,   "find: 1 = back into each board (switches at the back: needs sw_on 1 and sw_back 1, and a pose: else nose first as 0); 0 = nose first (bare front face)"},
  {"e02_find_turn_cm", 30,  "reverse find: a board further than this (axle to its face, by the pose) is first approached nose first (front sensor, edge guard) to this far, then it turns round; nearer (the staging point is 25), it turns its back to it and backs in (chosen)"},
  {"e02_find_back_margin_cm", 3, "reverse find: back at most this much (+ e02_find_tol_pct of the travel since the pose was set; but the axle never within e02_find_keep_cm of the board's line) past where the pose says the board is, then stop: no board behind (backing is blind; chosen)"},
  {"e02_find_keep_cm",  2,  "reverse find: backing in, the axle never comes nearer the board's line than this (second layer after the look; chosen: 5.5 keeps the rear caster, 4.1 cm behind the axle, on a plywood edge at the line, but fails more finds)"},
  {"e02_find_see_cm",  20,  "reverse find: facing the board before backing in, the front sensor must see it no further than the map puts it + this (+ slack), else the find fails: a removed board (chosen)"},
  {"e02_route",        1,   "E02 route: 1 = straight e02_straight_cm, 2 = L e02_l_cm / turn / e02_l_cm, 3 = square e02_square_cm; out to the far point, pause, back"},
  {"e02_mode",         0,   "E02: 0 = drive the route on its own sensors, 1 = camera-steered (drives only the go / turn legs the laptop sends)"},
  {"e02_pause_ms", 1000,    "E02: stand still this long at the far point"},
  {"e02_cms",         10,   "E02: driving speed on the route, cm/s"},
  {"e02_straight_cm", 100,  "E02 route 1: length, cm"},
  {"e02_l_cm",        30,   "E02 route 2: each leg of the L, cm"},
  {"e02_l_turn",       0,   "E02 route 2: the L's turn, 0 = towards the plywood's middle (away from the x board), -1 = right (as E01), +1 = left"},
  {"e02_square_cm",   50,   "E02 route 3: side, cm (far point = the opposite corner)"},
  {"e02_square_turn",  0,   "E02 route 3: the square's turns, 0 = towards the plywood's middle (away from the x board), -1 = right, +1 = left"},
  {"e02_start_x",   -999,   "E02 mode 0: drive to this floor x before the route (-999 = start where it is)"},
  {"e02_start_y",   -999,   "E02 mode 0: ... and this floor y"},
  {"e02_route_deg", -999,   "E02 mode 0: floor heading the route starts along, deg (-999 = away from the y board)"},
  {"e02_route_gyro_scale", -999, "E02 mode 0: at the route's start (after the transit and the start turn) switch gyro_scale to this (-999 = keep): the condition's corrections cover the route only"},
  {"e02_route_gyro_drift_dps", -999, "E02 mode 0: ... and gyro_drift_dps to this (-999 = keep)"},
  {"e02_route_wheel_scale", -999, "E02 mode 0: ... and wheel_scale to this (-999 = keep)"},
  {"e02_transit_max_cm", 90, "E02: refuse a drive to the start spot longer than this; mode 1: transit allowance in the travel cap"},
  {"e02_margin_cm",   30,   "E02: stop the run if the wheels travel more than transit + route + this"},
  {"e02_leg_pause_ms", 0,   "E02 mode 0: stand still this long after every turn and straight (camera fixes arrive while still; KC)"},
  {"e02_redo_cm",   1.0,   "E02 mode 0: at the far point and the end, drive there once more if the pose (after the pause's camera fixes) says it is further off than this (KC; 0 = never)"},
  {"e02_quiet_ms", 20000,   "E02 mode 1: end the run (failed) if nothing comes from the laptop for this long"},
  {"e02_go_max_cm",  110,   "E02 mode 1: longest go leg, cm"},
  {"e02_back_max_cm", 10,   "E02 mode 1: longest backwards go leg, cm (backing up is blind to the edge guard)"},
  {"border_cm",        0,   "virtual border (e02.h): the robot's own check, its centre this far inside an open edge, cm (0 = off; the laptop sets it)"},
  {"border_seek",      0,   "1 = this leg looks for the edge on purpose: forwards passes the virtual border (the laptop sets it per leg)"},
  {"e02_open_x_cm",  -999,  "the open edge along x is the line x = this, floor cm (-999 = none; the laptop sets it)"},
  // four-sided border (border.h, firmware 2026-10-27a): the table's rectangle and each side's kind (0 barrier,
  // 1 open, 2 partly open: only bd_lo_* .. bd_hi_* along it is open); bd_on 0 = the older two-edge border
  {"bd_on",            0,   "1 = the four-sided virtual border (border.h) from bd_*; 0 = the older two-edge one"},
  {"bd_x0",            0,   "four-sided border: the table's side x = this, floor cm"},
  {"bd_x1",            0,   "four-sided border: the table's side x = this (the high one), floor cm"},
  {"bd_y0",            0,   "four-sided border: the table's side y = this, floor cm"},
  {"bd_y1",            0,   "four-sided border: the table's side y = this (the high one), floor cm"},
  {"bd_k_x0",          0,   "kind of side x0: 0 barrier, 1 open edge, 2 partly open (bd_lo_x0..bd_hi_x0 along y)"},
  {"bd_k_x1",          0,   "kind of side x1: 0 barrier, 1 open edge, 2 partly open (bd_lo_x1..bd_hi_x1 along y)"},
  {"bd_k_y0",          0,   "kind of side y0: 0 barrier, 1 open edge, 2 partly open (bd_lo_y0..bd_hi_y0 along x)"},
  {"bd_k_y1",          0,   "kind of side y1: 0 barrier, 1 open edge, 2 partly open (bd_lo_y1..bd_hi_y1 along x)"},
  {"bd_lo_x0",         0,   "partly open side x0: its open stretch starts at y = this"},
  {"bd_hi_x0",         0,   "partly open side x0: its open stretch ends at y = this"},
  {"bd_lo_x1",         0,   "partly open side x1: its open stretch starts at y = this"},
  {"bd_hi_x1",         0,   "partly open side x1: its open stretch ends at y = this"},
  {"bd_lo_y0",         0,   "partly open side y0: its open stretch starts at x = this"},
  {"bd_hi_y0",         0,   "partly open side y0: its open stretch ends at x = this"},
  {"bd_lo_y1",         0,   "partly open side y1: its open stretch starts at x = this"},
  {"bd_hi_y1",         0,   "partly open side y1: its open stretch ends at x = this"},
  {"e02_open_y_cm",  -999,  "the open edge along y is the line y = this, floor cm (-999 = none; the laptop sets it)"},
  {"sleep_awake_s",   20,   "sleep: how long it stays awake at each check-in, s (the laptop may wake it then)"},
  {"stm_stale_ms",  2000,   "motor board check (power.h): no new sensor reading for this long = 'motor board not answering' (the IMU comes every ~10 ms; 0 = off)"},
  {"e02_fix_k",      0.5,   "camera fix during an e02 run: the pose moves this fraction of the way to the camera's (1 = replace: K; 0.5 = halfway: KC); a fix while idle always replaces"},
  {"e02_fix_still_ms", 300, "camera fix: used only if the wheels have been still this long (the picture shows where it is now)"},
  {"bump_creep_cms",   5,   "bump: creeping speed into a board, cm/s"},
  {"bump_stall_frac", 0.4,  "bump: wheels 'stalled' when their measured speed is below this fraction of the commanded speed"},
  {"bump_stall_ms",   80,   "bump: stalled this long, with a jolt just before, = a bump"},
  {"bump_stall_only_ms", 250, "bump: stalled this long with no jolt = a bump too"},
  {"bump_jolt_g",   0.15,   "bump: a jolt = the accelerometer's driving-axis reading this far (g) from its running level (real creep vibration: sd ~0.05 g, 1-in-100 ~0.13 g)"},
  {"bump_jolt_win_ms", 120, "bump: a jolt counts for a stall starting up to this long after it"},
  {"bump_spinup_ms",  400,  "bump: no stall or jolt checks this long after the creep starts (wheels speeding up)"},
  {"bump_touch_cm",  1.5,   "bump: the front sensor's middle zones at most this far = the face is on the board (real, 2026-10-22: 0.2-0.8 cm pressed; 0 = cue off)"},
  {"bump_touch_ms",  150,   "bump: ... for this long (the sensor gives ~15 readings a second)"},
  {"bump_far_cm",     15,   "bump: a stall while the front sensor sees something further than this (and under 100 cm) is not a board: the find fails"},
  {"push_rpm",         8,   "push-to-square: both wheels push this gently after a bump"},
  {"push_ms",       1500,   "push-to-square: at most this long"},
  {"push_min_ms",    400,   "push-to-square: at least this long"},
  {"push_still_deg", 0.3,   "push-to-square: square once the heading changes less than this in 250 ms"},
  // (2026-12-11e32) the stall cut (motion.h stallcut): a follow step ends when a wheel commanded at least stall_min_rpm
  // turns under stall_frac of it for stall_cut_ms. 700 ms: the Pi's replay of the 10-11 Dec logs (blind to the
  // command) found healthy wheels' zero readings up to 0.94 s (99.9th percentile), mostly pivots this rule does not
  // judge; chosen, DOE: yes (false cuts per hour against stall time, on the board)
  {"stall_cut_ms",    700,  "stall cut: a wheel stalled this long ends the follow step (0 = off)"},
  {"stall_min_rpm",     5,  "stall cut: only a wheel commanded at least this fast is judged (a pivot's inner wheel is not)"},
  {"stall_frac",     0.25,  "stall cut: 'stalled' = measured under this fraction of the command (or the wrong way)"},
  {"stall_spinup_ms", 400,  "stall cut: not judged this long after a wheel's command starts or changes sign (bump_spinup_ms)"},
};

const int N_PARAMS = sizeof(PARAMS) / sizeof(PARAMS[0]);

// Route for the grid test: one letter per tape crossing.
// S = straight, L = left, R = right, E = end (stop on that crossing).
// Change live with:  route SLSRE
String gRoute = "SSLSE";

Param* findParam(const String& name) {
  for (int i = 0; i < N_PARAMS; i++) {
    if (name.equalsIgnoreCase(PARAMS[i].name)) return &PARAMS[i];
  }
  return nullptr;
}

// P("lf_kp") returns the current value. A typo returns 0 and logs a warning.
float P(const char* name);
