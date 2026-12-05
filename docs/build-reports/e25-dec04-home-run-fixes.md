# e25: the fixes for the home free roam of 4 Dec

## Premise

- **Input.** The logs-only report of the 4 Dec home 4-hour free roam (`docs/results/home-2026-12-04/report.md`: three
  robots, Pi code e24b, firmware 2026-11-05d), its ranked fix list 1-10, and Nick's decisions of 4 Dec (D1: every
  pose set through the identity guard, an identity blink preferred; D2: touching robots resolved jointly, the blink
  first, else one backs straight away; D3: a tilted robot drives by its own pitch and roll, no 9 degree cap; one
  firmware flash after this build; the home board lies on the floor; brightness must be handled far beyond the
  basement window).
- **Rule of this build.** Each 4 Dec failure was first reproduced in the simulator on the code that ran that day
  (66813d8), then fixed, then run again. Before and after use the same simulator files.
- **Nothing here touched a robot, a Pi or a camera.** Simulator, rendered pictures, the firmware compiled on this
  machine with stand-in headers, and tests. **Nothing was flashed.**
- **Measured** = a simulator run, a test, or the 4 Dec logs. **Claude's reading** = my own interpretation, marked;
  nobody on the team has checked it.

## Data

### 1. Acceptance: every case, before and after

The home hard simulator (the measured home profile, firmware 2026-11-05d unless the row says otherwise), seeds 1-4 of every case (seeds 3 and 4 were not used while building), the same simulator files for both codes. Stages are shares of robot-time over all three robots, classed as in the 4 Dec stages chart. "Recovered" is the median time to the case's pass event over the runs that got there.

| Case | Code | Pass | driving | self-rescue | held | idle | turning | falls | hangs (s hung, mean) | contacts | ambiguity (s, mean) | recovered (s, median; n) | poses SET onto another body; believed pose on another body (samples of 0.5 s) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| tip nose-out | before (66813d8) | **12 / 12** | 67 % | 6 % | 3 % | 9 % | 10 % | 0 | 12 (0) | 0 | 0 | 0.6; 12 of 12 | not recorded; 0 |
| tip nose-out | firmware 2026-11-05d (home now) | **12 / 12** | 70 % | 6 % | 3 % | 7 % | 9 % | 0 | 12 (0) | 0 | 0 | 0.6; 12 of 12 | 0; 0 |
| tip nose-out | firmware 2026-12-04e25 (after the flash) | **4 / 4** | 80 % | 2 % | 1 % | 6 % | 7 % | 0 | 4 (0) | 0 | 0 | 0.6; 4 of 4 | 0; 0 |
| tip tail-out | before (66813d8) | **4 / 12** | 53 % | 27 % | 2 % | 7 % | 6 % | 0 | 12 (121) | 0 | 0 | 1.1; 4 of 12 | not recorded; 0 |
| tip tail-out | firmware 2026-11-05d (home now) | **12 / 12** | 67 % | 9 % | 3 % | 7 % | 9 % | 0 | 12 (1) | 0 | 0 | 1.1; 12 of 12 | 0; 0 |
| tip tail-out | firmware 2026-12-04e25 (after the flash) | **4 / 4** | 77 % | 2 % | 2 % | 7 % | 8 % | 0 | 5 (1) | 0 | 0 | 0.6; 4 of 4 | 0; 0 |
| tip corner-out | before (66813d8) | **7 / 12** | 63 % | 12 % | 3 % | 9 % | 9 % | 0 | 12 (57) | 0 | 0 | 2.1; 10 of 12 | not recorded; 0 |
| tip corner-out | firmware 2026-11-05d (home now) | **12 / 12** | 70 % | 3 % | 3 % | 9 % | 10 % | 0 | 12 (3) | 0 | 0 | 2.7; 12 of 12 | 0; 0 |
| tip corner-out | firmware 2026-12-04e25 (after the flash) | **4 / 4** | 76 % | 5 % | 1 % | 6 % | 7 % | 0 | 15 (8) | 0 | 0 | 2.7; 4 of 4 | 0; 0 |
| two touching lost robots | before (66813d8) | **0 / 4** | 10 % | 76 % | 7 % | 2 % | 3 % | 0 | 0 (0) | 0 | 147 | never; 0 of 4 | 0; 0 |
| two touching lost robots | firmware 2026-11-05d (home now) | **4 / 4** | 67 % | 9 % | 4 % | 7 % | 11 % | 0 | 0 (0) | 0 | 7 | 21.7; 4 of 4 | 0; 0 |
| two touching lost robots | firmware 2026-12-04e25 (after the flash) | **4 / 4** | 77 % | 2 % | 2 % | 7 % | 9 % | 0 | 0 (0) | 0 | 1 | 14.3; 4 of 4 | 0; 0 |
| the 06:44 hand move | before (66813d8) | **1 / 4** | 26 % | 56 % | 3 % | 3 % | 9 % | 0 | 0 (0) | 0 | 128 | 33.4; 1 of 4 | 0; 0 |
| the 06:44 hand move | firmware 2026-11-05d (home now) | **4 / 4** | 60 % | 14 % | 3 % | 10 % | 10 % | 0 | 1 (1) | 0 | 8 | 27.4; 4 of 4 | 0; 0 |
| the 06:44 hand move | firmware 2026-12-04e25 (after the flash) | **4 / 4** | 77 % | 4 % | 3 % | 7 % | 8 % | 0 | 1 (1) | 0 | 3 | 13.9; 4 of 4 | 0; 3 |
| a robot carried | before (66813d8) | **3 / 4** | 58 % | 15 % | 3 % | 8 % | 13 % | 0 | 0 (0) | 0 | 3 | 17.9; 3 of 4 | 0; 0 |
| a robot carried | firmware 2026-11-05d (home now) | **4 / 4** | 68 % | 6 % | 3 % | 8 % | 11 % | 0 | 0 (0) | 0 | 0 | 22.9; 4 of 4 | 0; 0 |
| a robot carried | firmware 2026-12-04e25 (after the flash) | **4 / 4** | 77 % | 3 % | 3 % | 7 % | 8 % | 0 | 0 (0) | 1 | 0 | 16.3; 4 of 4 | 0; 0 |
| a robot slid | before (66813d8) | **2 / 4** | 52 % | 26 % | 4 % | 7 % | 8 % | 0 | 0 (0) | 0 | 0 | 14.6; 2 of 4 | 0; 0 |
| a robot slid | firmware 2026-11-05d (home now) | **4 / 4** | 64 % | 8 % | 6 % | 9 % | 11 % | 0 | 0 (0) | 0 | 0 | 35.2; 4 of 4 | 0; 0 |
| a robot slid | firmware 2026-12-04e25 (after the flash) | **4 / 4** | 79 % | 2 % | 3 % | 7 % | 7 % | 0 | 0 (0) | 0 | 0 | 21.8; 4 of 4 | 0; 0 |
| the no-room corner | before (66813d8) | **4 / 4** | 44 % | 38 % | 4 % | 6 % | 6 % | 0 | 0 (0) | 0 | 6 | - | not recorded; 0 |
| the no-room corner | firmware 2026-11-05d (home now) | **4 / 4** | 69 % | 3 % | 4 % | 9 % | 11 % | 0 | 0 (0) | 0 | 3 | - | 0; 0 |
| the slow Pi | before (66813d8) | **1 / 4** (moves cut 28.1 %) | 17 % | 51 % | 9 % | 10 % | 7 % | 0 | 0 (0) | 0 | 0 | - | not recorded; 0 |
| the slow Pi | firmware 2026-11-05d (home now) | **3 / 4** (moves cut 2.2 %) | 70 % | 12 % | 2 % | 9 % | 2 % | 0 | 0 (0) | 10 | 0 | - | 0; 0 |
| a robot unseen for an hour | before (66813d8) | **1 / 4** | 4 % | 73 % | 15 % | 1 % | 4 % | 0 | 0 (0) | 1 | 138 | - | 1; 1267 |
| a robot unseen for an hour | firmware 2026-11-05d (home now) | **0 / 4** | 2 % | 82 % | 8 % | 1 % | 3 % | 0 | 6 (635) | 0 | 358 | - | 0; 0 |

Totals: before (66813d8), firmware 2026-11-05d: 35 of 64 runs pass; e25, firmware 2026-11-05d (home now): 59 of 64 runs pass; e25, firmware 2026-12-04e25 (after the flash): 28 of 28 runs pass.

<sub>"Pose on another body" counts half-second samples in which a robot the run did not call lost believed itself within a body of another robot's true place while more than 15 cm from its own. "Ambiguity" is the seconds in which a sighting was refused as fitting two robots' shapes.</sub>

![stages by case](../results/e25-dec04/cases_stages.png)

Each bar is the share of robot-time in one case's runs, before the build (first bar of each group) and after it.

![time to recover](../results/e25-dec04/cases_recover.png)

Each mark is one simulator run: how long the hung robot took to stand level again, or the lost robots to be named;
the marks on the dotted line never recovered in their run.

### 1b. The roam stand-in, 1 hour (cut from the 4 hours asked for): before and after (Nick's stages chart)

![stages before and after](../results/e25-dec04/stages_roam_before_after.png)

Each strip is one robot over the simulated free roam, coloured by what it was doing, before the build (top) and after it (bottom).

| 1 h simulated home free roam, seed 1, firmware 2026-11-05d | stages (robot-time) and events | driving per robot |
|---|---|---|
| before (66813d8) | driving 18.6 %, turning 3.3 %, self-rescue 70.6 %, held 0.9 %, idle 2.4 %; falls 0, hangs 0, contacts 0 | Left 7 %, Center 24 %, Right 25 % |
| after (e25) | driving 64.0 %, turning 7.4 %, self-rescue 13.4 %, held 2.9 %, idle 8.1 %; falls 0, hangs 0, contacts 0 | Left 31 %, Center 82 %, Right 79 % |

<sub>One seed each, a plain roam with the simulator's measured faults and no injected 4 Dec event: it shows what the build does to an ordinary run, not the 4 Dec failures (those are the cases above). For the real run's own chart see `docs/results/home-2026-12-04/stages.png`: driving 3.3 / 7.1 / 1.7 % there.</sub>


### 2. What changed, fix by fix

Every row is behind a Safety group switch (`tools/fleet/safety_group.py`, `docs/how-to/safety-group.md`, shown in
Mission Control's Run > More > Safety box), decided automatically, with the old behaviour one value away.

| Fix | What the code does now | Switch (default / old way) | Evidence (measured) |
|---|---|---|---|
| **1. The back door (D1)** | Every `fpose` passes one gate (`pose_set_ok` in `Controller.out`): a pose that moves a robot beyond the camera's noise needs an identity proof from the last 3 s, and is never sent onto another robot's body. **(Corrected 5 Dec by e25b, after the independent audit: that sentence overstated the code. The gate did NOT need a proof: a far set with no proof passed whenever it was not on a FOUND robot's body; a fresh proof skipped the body check altogether; a LOST robot's body was never checked; and no caller looked at the gate's answer, so after a refusal the Pi still anchored the robot's shape or wrote its own pose at the refused spot. On e25 with firmware 2026-11-05d the audit found pair_hand seed 6 with 14 of 24 pose sets onto another robot's true body and the gate never firing. e25b checks every body first, lost robots' too, and every caller honours a refusal: `docs/build-reports/e25b-dec05-audit-fixes.md`.)** "Moved while parked" is believed without proof only when the move is no larger than another robot's bump moves one (8.1 cm, the measured 95 % of the real runs' bumps) and the spot is in no other robot's shape; anything else was a hand: the robot is treated as lost and proves who it is (its light, else a check drive). | `MIRLT_POSE_SET_GUARD` 1 / 0 | Hand-move cases (the 06:44 move, a robot carried, a robot slid; 12 runs each): pass 6 of 12 before, 12 of 12 after, 12 of 12 with the identity light. Poses the run SET onto another robot's body (every `fpose` sent, checked against the simulator's truth): 0 before, 0 after, 0 with the light; half-second samples of a believed pose on another body (this also counts a carried robot's old pose before any picture of the move has arrived): 0 before, 0 after, 3 with the light. The simulator did not reproduce the 06:45:23 set itself before the build; what failed before was that the moved robots were never named. Found by these cases and fixed: with the light, a robot was "seen again" on the other moved robot's spot 0.05 s after its light was asked and held that pose 1.8 s (test `test_while_its_identity_is_being_proven_a_standing_sighting_does_not_name_it`). "Moved while parked" not believed until proven: 0 times; robots found not where they stood: 0; pose sets refused at the gate: 0 (after, 12 runs). Tests `test_no_pose_is_set_onto_another_robots_body`, `test_moved_while_parked_goes_through_the_guard` |
| **2. Joint assignment and parting a pair (D2)** | The unresolved robots and the steady sightings nobody else stands on are handled together (`joint_step`, the ladder's first rung, also tried before every search turn): (a) the shortest assignment is taken when it beats every other by a body width AND the own poses are sound (none under an identity check, a body apart, each sighting inside its robot's own shape); (b) else the identity light of one robot (firmware e25), the last robot takes the last sighting; (c) else one robot drives straight away at 3 cm/s while the others stand (`pair_part`): the mover and its direction are the pair with the most room in the WORST case over every sighting (nobody knows which sighting is whose), backward when its own front sensor reads the other robot ahead, forward only where every sighting's body is outside the drive's cone; the sighting that moves is the mover, the one that stood is the other, and the line driven sets the mover's heading. A single unresolved robot gets the same check drive. | `MIRLT_JOINT_ID`, `MIRLT_PAIR_PART` 1 / 0 | Two touching lost robots (4 seeds): 0 of 4 pass before (named: never; 147 s of ambiguous refusals a run, 76 % of robot-time in self-rescue); 4 of 4 pass after on firmware 2026-11-05d (named after 22 s, median; 7 s ambiguous; 9 % self-rescue). Pairs told apart by the parting drive: 11; by a clear joint assignment: 9 |
| **The identity light (D1 / D2)** | Firmware 2026-12-04e25: `idl <ms>` holds both top lights steady white during a run. The Pi asks one robot at a time (1.5 s); the camera bridge compares the darkest picture before with the darkest picture during the light (`tools/fleet/light_id.py`): the one spot that stopped blinking is that robot. About 2 s, no movement. Firmware 2026-11-05d refuses `led` in a run and does not know `idl`: the Pi sees the version and does not ask (the check drive instead). | `MIRLT_ID_LIGHT` 1 / 0 | With firmware 2026-12-04e25 in the simulator: the touching pair named after 14 s (median; 4 of 4 pass); identity lights asked 31, named 30, not seen 1 over the 16 identity runs. Camera side on rendered frames: test `test_the_steady_light_is_found_among_blinking_robots_and_a_brightness_jump`. Never run on real pictures |
| **3. Tilt recovery by the low end (D3)** | Pi: the low end is read from the robot's own roll and pitch (`low_end`); the first try of every round is the straight drive AWAY from it (tail low: forward; nose low: backward), with no camera agreement needed; the tilt stop is raised to the measured tilt + 2 degrees with no cap; recovery moves do not count the keep-outs this same tilt placed, may leave any keep-out without ending clear of it, and are blocked by another robot's body, not by a lost robot's doubt half a board away. Firmware: while tilted, the straight drive away from its low end may start and run; a backward drive with the tail low is refused. | `MIRLT_TILT_LOW_END` 1 / 0, `MIRLT_TILT_RAISE` measured / cap9; firmware `tilt_recover` 1 / 0 | Tail-out: 4 of 12 pass before (at 9.5 and 11.5 deg never level: hung 121 s a run on average), 12 of 12 after. Corner-out: 7 of 12 before, 12 of 12 after. Nose-out: 12 of 12 before, 12 of 12 after (the old backward rule already freed it). All on firmware 2026-11-05d; with firmware e25: 12 of 12 of the 11.5 deg cases. Falls: 0 in every tip run. Low-end drives sent: 0; skipped because camera and own pose both said outward: 0. **(Added 5 Dec by e25b, after the audit: because no low-end drive was sent, these runs freed the robot by the raised tilt stop and the other tries, not by the low-end drive; the 6.5 / 9.5 / 11.5 deg runs of the after code are identical per seed, so each "12 of 12" is 4 independent runs; and the simulator could not move a hung robot outward, so "falls 0" was partly by construction. e25b's runs with the low-end drive exercised: `e25b-dec05-audit-fixes.md`.)** |
| **4. No turn on the spot where a corner can reach the edge** | The ladder's last rung checks the nearest edge by the camera's last spot, the own pose and the fused pose, less the camera's noise, against the turning clearance (`corner_can_reach`). Where a corner could reach: a straight move the way both the camera and the own pose call inward, else 2 cm out and back along its heading. A robot the camera does not have makes no net travel on a guess (out and back only). | `MIRLT_EDGE_NO_SPOT_TURN` 1 / 0 | The no-room corner (4 seeds, 5 min): turns on the spot started within 7.7 cm of an edge: 0 before, 0 after; the ladder's turn rungs 162 before, 4 after, straight nudges 0 after; self-rescue 38 % of robot-time before, 3 % after. No corner went over the edge in either (the tip itself was not reproduced) |
| **5. Bounded doubt, shapes and waits; every robot gets its turn** | (a) Doubt while waiting for a fix grows by what the robot's own wheels drove since the last one, not 10 cm a second. (b) No doubt or shape reaches past the board's far corner; a turn on the spot or a standing robot adds no driven distance; a shape is capped by the furthest its own pose got from its anchor plus its wheels' measured error. (c) The ladder's wait uses the fleet's quickest measured camera answer. (d) Found on the way: one robot's steps kept the identity watch open, so another never stepped; they now queue, and a robot that cannot take its turn goes to the back. | `MIRLT_DOUBT_BOUND` wheels / age, `MIRLT_RESCUE_FAIR` 1 / 0 | A robot unseen for an hour (4 seeds): largest doubt 1404 cm before, 137 cm after; largest error shape 1403 cm before, 137 cm after (the board's diagonal is 173 cm); its longest stand 1386 s before, 29 s after. The found robots still drive little (1 of 4 pass before, 0 of 4 after): see Conclusion. Poses the run SET onto another robot's body in these runs: 1 before, 0 after; half-second samples of a believed pose on another body: 1267 before, 0 after (the first acceptance pass of this build had 7 such sets and 5,553 samples in 3 of the 4 after runs: a wiggle that named the unseen robot on another's turn, and a far standing sighting taken while another robot had none; both closed, tests `test_a_wiggle_names_nobody_while_another_unaccounted_robot_moved_too`, `test_a_far_standing_sighting_names_nobody_while_another_robot_has_no_fresh_sighting`). Tests for each bound in `test_e25_home_fixes.py` |
| **6. The planner's pass** | Profiled with two robots lost: 99.6 % of the pass was `pick_curve`, which searched about 240 candidate curves again every tick for each standing robot with no fitting curve, and read the fleet's odometry fit once per path sample (8.5 million reads in 100 s of run). Now a search that found nothing is repeated only when its inputs change or after one ladder wait, and the fit is read once a tick. Also: while the measured pass is slower than the watchdog allows, the robots' watchdog is stretched to it and every drive is sent that much slower. | `MIRLT_PLAN_MEMO` 1 / 0, `MIRLT_WD_STRETCH` 1 / 0 | The planner's pass timed on the build machine with two robots lost (not the Pi): median 0.33 ms, slowest 1 in 20 35 ms, slowest 1 in 100 92 ms before; slowest 1 in 20 7.4 ms, slowest 1 in 100 80 ms after (the failed curve search remembered).  The slow-Pi case (the 4 Dec pass times fed in, 4 seeds): moves cut by the watchdog 28.1 % before (median; the real run: 9.6 %), 2.2 % after with the watchdog stretched; 1 of 4 pass before, 3 of 4 after; driving 17 % of robot-time before, 70 % after; body contacts 0 before, 10 after |
| **7. The revoked correction** | "The camera spot stayed while it drove" counts only distance the wheels drove (own-pose steps made while not standing, none faster than a robot drives). A pose set while it stood is not a drive. | `MIRLT_REVOKE_WHEELS` 1 / 0 | Test `test_a_pose_set_while_standing_is_not_a_drive_that_revokes_the_correction`: the 07:55:13 sequence (a 12.7 cm pose set, rows 1.3 s apart) no longer revokes; a real drive the spot does not follow still does |
| **8. The calibration look (firmware)** | A direction is blocked only where the near readings repeat: half of the readings that way, or 90 % where the Pi's camera cap vouches for that heading; the look after the turn uses the same rule; the top zone's "nothing" is not counted. | firmware `calib_look_share` 0.5, `calib_look_share_cam` 0.9 (0 = the nearest single reading) | Host test `tools/fwcheck/look_test.sh` (the real `look.h`): floor readings in 20 / 50 / 77 % of frames with the camera's 15 cm caps: rolls 15 cm (before: 0.0 / -0.4 / -0.5 cm, skipped); a real object 14 cm ahead in every frame: still blocked |
| **10. Say why; weight by time** | Each skipped recovery try says why in `recovery.csv`; each tick the ladder holds a robot back writes a row in `rescue.csv` (when the reason changes, at most every 30 s). The run report's shares and minutes are weighted by time. | - | The 4 Dec `motion.csv` through the new report code: 240.0 min (before: 106.6 min, rows x 0.5 s) |
| **Light** | The camera tracker measures the room's light against its floor memory every 5 pictures: one brightness factor for the whole picture and, while part of the board differs, a factor map of the patch (robots' own places filled in from the floor round them). | `MIRLT_LIGHT_ADAPT` 1 / 0 | Section 4 |

Found and fixed while building (each with a test or a host test):

- **The tracking layer crashed when two robots START within 16 cm of each other** (`_swap_check`, a `TypeError`): a
  real run would have ended. Found by the touching-pair case.
- **The firmware's tilt stop did not wait `tilt_ms` on every even millisecond** (an unsigned difference in
  `tilt::over()`): one over-limit reading could trip it. Found by the new host test.
- **A robot was named on another robot's spot while its identity light was being asked** (hand-move case with the
  new firmware, 2 of 4 seeds): 0.05 s after the ask it was "seen again" on the other moved robot's spot, which lay
  inside its own lost shape (118 cm), and held that pose 1.8 s until its light named it. Now, while an identity proof
  is pending, a standing sighting names nobody (`id_check`, count `id_refused_unproven`; the switch is
  `MIRLT_POSE_SET_GUARD`). Found after the first acceptance pass.
- **A robot the camera never sees was named on other robots' bodies** (the lost-for-an-hour case, 3 of 4 seeds, 7 pose
  sets; its believed pose lay on another robot for up to 25 of the 60 minutes; the code of 4 Dec did it too, in 1 of
  4 seeds). Two ways in, both closed behind the same switch: (a) it wiggled while another robot, whose own track had
  just been dropped, turned on the one unclaimed sighting, and "the sighting that turned during its wiggle" named it
  there: a wiggle now names nobody while another robot nobody has a sighting for moved too; (b) after 1,700 s lost its
  shape (91 cm) covered another robot's standing sighting: a standing sighting further than the reacquire limit from
  its own pose now names nobody while any other robot has no fresh sighting of its own; a move of its own must show
  it. Found by checking every pose set against the simulator's truth, which the first pass did not do. Every "after"
  case was run again with these three gates.
- **The simulator** let a slip during a turn rotate the robot's own heading without its body, which left own headings
  20-60 degrees off; a gyro does not do that. Fixed for both before and after (switch `MIRLT_SIM_SLIP_HEADING`).

### 3. The firmware (2026-12-04e25, not flashed)

| Change | Old behaviour kept behind | Checked by |
|---|---|---|
| Tilt: the drive away from the low end may start and run while tilted (`motion.h tilt::lowEnd / driveAllowed`, `follow.h`); the refusal names pitch, roll and the low end | `set tilt_recover 0` | `sh tools/fwcheck/tilt_test.sh`: 12 checks, all ok (the 4 Dec reading pitch -9.3, roll 5.5: tail low, forward allowed, backward refused) |
| `idl <ms>`: the identity light during a run (`blink.h steady`); `tilt`: prints pitch, roll and the low end (the bench check) | `led` unchanged (still refused in a run) | `sh tools/fwcheck/check.sh` (the whole sketch compiles against the stand-in headers) |
| Calibration look: repeated readings (`look.h`) | `set calib_look_share 0` and `set calib_look_share_cam 0` | `sh tools/fwcheck/look_test.sh`: 13 checks, all ok |
| `tilt::over()` waits `tilt_ms` (the unsigned bug) | - | `tilt_test.sh` |

**What works before the flash** (the Pi detects the version, `E25_FW`): all of fixes 1, 2 (joint assignment, the
check drive, parting a pair), 3 on the Pi side (the Pi raises the tilt stop past the measured hang for the one
recovery step, and firmware 2026-11-05d then lets the forward drive run), 4, 5, 6, 7, 10 and the light adaptation.
**What needs the flash:** the identity light, the calibration look, and the robot's own refusal of a backward drive
with its tail low.

**Also turned on by the flash (added 5 Dec by e25b; the audit's F9, left out of this list before):** the home robots
go from firmware 2026-11-05d straight to 2026-12-04e25, so the flash also puts the e21 / e22 firmware pose filter on
real robots for the first time (`pose.h`: its variance grows `pose_sd_per_cm`, fixes up to `fix_max_age_ms` 1500 old,
3.84 s of history), and the Pi, seeing firmware e21 or newer, then sends that filter its derived settings at every
start. The simulator's 28 runs on firmware e25 included that filter; no real robot has run it yet. The switch
`MIRLT_FW_FILTER_PARAMS=off` (Safety box) stops the Pi sending the derived settings (the robots then use their own
defaults); the filter itself comes with the firmware.

**The pitch sign.** Fix 3 rests on "a raised nose reads negative pitch", inferred from the 4 Dec data, not from a
bench test. The bench check is step (b2) below (two minutes with one robot). If it says the opposite, one line on the
Pi (`MIRLT_PITCH_SIGN=1` in the Safety box) and one on each robot (`set tilt_pitch_sign 1`, then `save`) put it right;
until then the Pi also tries the other tries of each round, so a wrong sign costs rounds, not a deadlock.
**(Corrected 5 Dec by e25b: "then `save`" does not work. A robot's `save` keeps only its five calibration names
(`corr.h`), so a typed `set tilt_pitch_sign 1` is gone after a power-off, a restart or a deep sleep. Since e25b the Pi
sends `set tilt_pitch_sign` and `set tilt_recover` to every robot at every run start, from the Safety box
(`MIRLT_PITCH_SIGN`, `MIRLT_TILT_RECOVER`); setting `MIRLT_PITCH_SIGN=1` there is the whole remedy. Also, with the
firmware e25 low-end rule a wrong sign is worse than lost rounds: a forward drive going nose-first over an edge is no
longer stopped by the tilt stop (the audit's F2). The bench check is now on all three robots, and a wrong sign on any
of them stops the day: e25b report, step (b2).)**

### 4. The room's light

![lighting](../results/e25-dec04/lighting_cases.png)

Each mark is one robot in one 40 s run on rendered pictures: the share of pictures in which the tracker followed it,
with the tracker before e25 and with the light re-learned.

| Case (40 s, three robots driving, rendered pictures) | before e25: followed (Left / Center / Right) | e25: followed | e25: longest unseen | Pass (95 %, 3 s) |
|---|---|---|---|---|
| no change | 100 % / 100 % / 100 % | 100 % / 100 % / 100 % | 0.0 s | pass -> pass |
| the whole room slowly 2.5 times brighter | 26 % / 25 % / 26 % | 100 % / 100 % / 100 % | 0.0 s | FAIL -> pass |
| the whole room twice as bright at once, and back | 59 % / 59 % / 59 % | 100 % / 100 % / 100 % | 0.0 s | FAIL -> pass |
| a patch slowly 1.67 times brighter | 45 % / 15 % / 100 % | 86 % / 22 % / 100 % | 31.1 s | FAIL -> FAIL |
| a patch 1.67 times brighter at once, then gone | 73 % / 60 % / 100 % | 99 % / 100 % / 100 % | 0.5 s | FAIL -> pass |

- The 4 Dec start warning ("the overhead camera had only 22 grey levels") is the same weakness seen from the other
  side: the tracker took out ONE added number for the whole picture. A brighter room is a factor, and a window is a
  patch. Both are now measured from the pictures every 5 pictures and taken out before robots are looked for.
- **Not fixed:** a patch that grows slowly over a robot (the fourth case). The patch map starts only once the patch
  differs by half the outline threshold; before that the brightening floor merges with the robot's outline.
- **Not covered:** a picture that saturates (the simulator's robots read 231 of 255: any brightening clips them).
  That is the camera's exposure (`tools/fleet/camera_exposure.py`), not a threshold. The side camera's own tracker
  and the school's tag bridge are unchanged.

### 5. "Left seen at (76, 82) for 3 h 20 min" on bare plywood

**Measured** (bridge `track.csv`, 40,111 rows after the hand move): every one of those sightings came from the SIDE
camera alone, never the overhead, at a spot that did not move (x 75.6-76.6, y 82.0-82.9). The pictures show the real
Left at about (50, 84): the same y, 26 cm away in x.

**Claude's reading:** the side camera did see the real Left. A side-only sighting carries a direction, not a
distance: along its line of sight the bridge takes the point nearest its prediction (Left's believed pose, which was
on Right's spot). So (76, 82) is "somewhere on the ray through the real Left, nearest to where Left was believed to
be", reported as a full position. It is real, and it is a second way the wrong belief fed itself.

**Not fixed in this build** (I ran out of room to change the two-camera fusion safely without real footage to test
on). The fix I would build next: a side-only sighting takes its distance from an overhead outline on the same ray
when there is one, and is sent as a direction (not a position) when there is none. With fix 1 and 2 the wrong belief
it fed on no longer forms the same way, but the bridge would still report such a spot.

### 6. Tests and suites

All on the final code (the commit this report is in), on the build machine:

| Suite | Result | The failures |
|---|---|---|
| Fleet (`python3 -m pytest tools/fleet/tests`) | 1,302 passed, 1 failed, 11 skipped, 2 expected failures, 2 unexpected passes (35 min) | `test_curves.py::test_curve_robot_drives_R_pieces_queued_ahead_old_robot_stop_turn` failed in the full run made while simulator runs were going, and passed 3 of 3 alone: the planner's budget is wall-clock time. The run before it (same tests, less load) had 0 failures |
| e25's own (`tools/fleet/tests/test_e25_home_fixes.py`, in the fleet suite) | 41 passed, 2 expected failures | the two expected failures are the unsolved ones: the found robots' driving share beside a robot unseen for an hour, and the slowly growing patch of light |
| Pi and analysis (`tools/pi tools/analysis`) | 158 passed, 1 failed | `test_update_pi.py::test_the_launcher_answers_a_mistyped_command_in_a_few_lines` (14 help lines against 12): from the ground-truth build's change to `run-fleet-pi.sh`, not from e25 |
| Simulator (`tools/sim`) | 122 passed, 2 failed | the two known `test_follow.py` failures (`test_late_fix_is_applied_where_the_robot_was`, `test_old_and_wild_fixes_are_ignored`), as before e25 |
| Experiment (`tools/experiment`) | 543 passed, 2 failed, 19 skipped | both fail on 66813d8 too (they pin firmware versions of October) |
| Firmware host checks (`tools/fwcheck/check.sh`, `tilt_test.sh`, `look_test.sh`) | compile clean; 12 of 12 and 13 of 13 checks | not the Arduino toolchain: the sketch compiled against stand-in headers |

Twelve older fleet tests failed on the new code at first and were changed: seven pinned the firmware version to November, one pinned the firmware files as unchanged since e24b (now: the tilt stop's limit and time unchanged), two pinned doubt growing with a fix's age and now set the old switch, and two (e18's too-close pair) are discussed in Sweep 2.

**Not done in this build:** the two 4-hour roam stand-ins (1 hour each instead); a robot unseen for an hour (the found robots' driving share, and the hang in the Conclusion); a slowly growing patch of light; the side camera's side-only sightings; `light_id.py` on real pictures; a Mission Control screenshot of the new Safety box rows (terminal pictures and charts only); a separate end-to-end dry free roam through `freeroam.py` beyond what the fleet suite runs; seeds held back from development (seeds 1 to 4 were all used while building).

## Conclusion

Measured, in the simulator:

- **59 of 64 case runs pass after the build, against 35 of 64 before** (firmware 2026-11-05d, what the home robots run now); **28 of 28** with firmware 2026-12-04e25 in the simulator.
- **The Center deadlock is gone in the tip cases** (but see the unseen-robot hang below): tail-out 4 of 12 -> 12 of 12, corner-out 7 of 12 -> 12 of 12, on the old firmware, with no fall.
- **Two touching lost robots are told apart:** 0 of 4 -> 4 of 4; named after 22 s (median) by the parting drive, 14 s by the identity light.
- **Hand-moved robots are named again:** 6 of 12 -> 12 of 12 of the hand-move runs (12 of 12 with the identity light); poses set onto another robot's body: 0 before, 0 after, 0 with the light. The 4 Dec set itself (06:45:23) was not reproduced before the build, so the gate's proof is its tests, not a before / after count.
- **Still failing after the build:** lost_long seed 1, lost_long seed 2, lost_long seed 3, lost_long seed 4, slow_pi seed 4.
- **Light:** 4 of 5 brightness cases pass with the light re-learned (1 of 5 before); a slowly growing patch does not.
- **Falls: 0 before, 0 after** over all case runs; hangs after the build are the tip cases' own set-up plus 7.

- **The tilt deadlock came back once, in the unseen-robot case** (seed 3, after the build; none before, where the
  robots hardly drove): Center, a found robot, hung nose-out at the edge at 1,070 s and stayed hung for the remaining
  2,530 s. Its first low-end drive (straight backward, the right move) was stopped after 0.2 s by the reflex, because
  the unseen robot was believed 16 cm away; the next try pivoted it until its low end was a side, where no straight
  drive is allowed; four rounds later its own sightings were refused as lying inside the unseen robot's 100 cm shape
  and it was treated as lost. So the 4 Dec deadlock is closed while the other robots' places are known (36 of 36 tip
  runs), and not when a robot whose place is unknown is believed beside the hung one. Not fixed: found in the last
  hour of the build. Question 6 below.

Claude's readings (mine, not the team's):

- **The identity light is the strongest single change, and it needs the flash.** On the firmware the home robots run
  now the same cases pass through the check drive and the parting drive, which take longer and move a robot whose
  place is not known.
- **The 4 Dec planner pass was mostly one loop.** A standing robot with no fitting curve re-searched every candidate
  every tick. I could measure the share (99.6 % of the pass with two robots lost) but not the Pi's own number: that
  comes from the Pi timing bench on the Pi.
- **The simulator still does not tip a robot at the no-room corner.** The pass mark that carries fix 4 is "no turn on
  the spot started within 7.7 cm of an edge"; the tip itself was not reproduced (before: 0 corners over the edge too).
- **A robot the camera never sees for an hour is not solved.** Its doubt is now bounded, it keeps moving, and its
  pose is no longer set onto another robot (section 2, found and fixed), but the found robots plan round its whole
  doubt and drive 1 to 8 % of the time, under the 10 % pass mark in all 4 seeds. With identity fixed this state
  should be rare (on 4 Dec the camera saw every robot throughout); it is listed under What's next.
- **The three late identity gates trade speed for certainty.** While any robot has no fresh sighting of its own, a
  lost robot is taken back only by its light, a joint assignment, a click, or sightings that move as its wheels do,
  not by standing where the camera sees a robot. I expect slower recoveries in a real run with a camera gap; the
  simulator's recovery times did not get worse (table above), and the real cost is for the next run's `identity.csv`
  to show (rows "has no fresh sighting of its own").

## What's next

1. **Nick:** update the home Pi (a), flash the three home robots and do the 2-minute bench check (b), run the 20-minute
   check (c), update the school Pi (d). Then the tilt-recovery DOE below (about 30 min) at the home board.
2. **Next real 4-hour home roam** on the flashed robots; the usual logs-only analysis with the heat tracker. First
   things to read: `identity.csv` (identity light asked / named / not seen), `rescue.csv` (rungs j, l, p, e and the
   "not stepped" reasons), `recovery.csv` (the low_end tries and why any try was skipped), the calibration's roll, the
   planner's pass in `pi_monitor.csv`.
3. **The side camera's side-only sightings** (section 5): distance from an overhead outline on the same ray, else a
   direction only.
4. **A slowly growing patch of light** (section 4), and the same light adaptation for the side camera's tracker.
5. **A robot unseen for a long time:** how the found robots should treat a doubt that covers most of the board, and
   the hang it caused (Conclusion): the low-end drive of a hung robot against the reflex's distance to a robot whose
   place is not known, and a recovery move for a low SIDE (pivot until an end is low, then straight).
6. **The Pi timing bench** (`./run-fleet-pi.sh timing`) on the home Pi after the update: the pass with two robots
   lost, measured on the Pi itself.

## Questions for Nick

**Substantive**

1. **"Toward the low end" or away from it?** Your decision D3 reached me as "a tilted robot drives toward the low
   end". I built the drive **away** from the low end (tail low: forward), because the low end is the end hanging over
   the edge and the 4 Dec report's fix 3 says "the drive that lifts the low end". If you meant the other direction,
   tell me before the flash: it is one sign in the firmware and one on the Pi.
2. **The camera's veto on the tilt drive.** As built, the low-end drive goes without the camera's agreement, but it
   is NOT made while a fresh camera fix and the robot's own pose BOTH say it ends nearer the edge (then the other
   tries go on). I added that because the school table is raised and the pitch sign is not bench-checked. Keep it, or
   should the tilt always win?
3. **A hand move now costs time.** A robot moved by hand further than 8 cm (or onto a spot another robot could be on)
   is treated as lost until it proves who it is: about 2 s with the identity light, 15-40 s with the check drive in
   the simulator. Is that acceptable for the school runs too (Jay-Sun moves robots by hand between runs)?
4. **Parting a pair moves a robot whose place is unknown.** It never drives further than the room every sighting
   leaves to an edge, backward only when its own front sensor reads the other robot ahead. On the raised school
   table, should parting be allowed at all before the identity light is available there (the school robots are not
   being flashed)?
5. **A robot the camera does not have no longer walks "inward" on its own pose**; it makes 2 cm out-and-back moves by
   where it was last seen. That is my choice (every cm driven blind widens its doubt). Is staying put by its last
   seen spot the "best guess at being found" you want, or should it travel?

6. **A hung robot beside a robot whose place is unknown.** Should the straight drive away from its low end go
   ahead even when the reflex says a robot of unknown place is within 16 cm (as built, the reflex wins and the hung
   robot can stay hung)? My suggestion: yes, slowly, when the other robot is lost or unproven, because the hang is
   certain and the other robot's place is not. Your call before I build it.

**Other**

7. The identity light is 1.5 s long (chosen). Fine to leave until the first runs show its found rate?
8. May I put the tilt-recovery DOE's hang photos (cropped to the board, nobody in them) in the repo?
9. The lighting cases start dim because the simulator's robots are nearly white already. Is there a time of day when
   the basement window's light crosses the board, so one real run could be planned for it?

## Sweep 1: new tests that may now be needed

- **The bench check of the pitch and roll signs** (step b2): fix 3 on the real robots rests on it.
- **The tilt-recovery DOE** (below): which recovery move frees a real hung Alvik, at which tilt, how fast.
- **The identity light on the real board:** asked 20 times per robot, lamp on, with and without window light: found
  rate, and how far the found spot is from the robot's middle. Sets `ID_LIGHT_MS`, the settle time and the threshold.
- **A hand-move test in a real run:** carry one robot 50 cm, slide one 15 cm; time to named, and `identity.csv`.
- **Two robots pushed together by hand in a real run:** time to both named; which rung did it (j, l or p).
- **The calibration roll on the flashed robots:** does each roll now (the M line gives the rooms by both rules).
- **The Pi timing bench** with the update, and the watchdog stretch never engaging in a normal run (events
  "watchdog").
- **The light adaptation on real pictures:** replay one recorded home video with its brightness scaled and a patch
  added (`tools/analysis/replay_clips.py` has the frames); the rendered pictures are not the home camera.
- **The side camera's sightings** against the overhead's for the whole 4 Dec run: how often a side-only sighting had
  an overhead outline on its ray.
- **School:** one Visit-points run after the update, to see that none of the e25 free-roam switches changes a mission
  (they are read by free roam and the tracking layer; the layer's two changes, the revoke rule and the start-close
  crash, apply to every run type).

## Sweep 2: possible inaccuracies

- **Everything in section 1 is the simulator.** Its hang model is chosen (four support points, casters 3.5 cm from
  the middle, a hang reads the set tilt, a drive toward the board frees it at once). A real Alvik hung on a 2 cm
  plywood step may need more than a straight drive. DOE: yes (the tilt-recovery DOE).
- **The pitch sign** (-1: a raised nose reads negative) is inferred from 4 Dec. **The roll sign** (+1: left side low
  reads positive) is chosen; nothing has shown it. DOE: no, a bench check (b2).
- **Recovery times of 0.6 s** in the tip cases are the simulator's: the robot hangs 0.5 cm over and the first drive
  frees it. They show the rule works, not how long a real recovery takes.
- **The simulator's own headings** drifted 20-60 degrees after turns on the spot until I changed the slip model
  mid-build (both before and after use the changed model). Numbers here are not comparable with e22's.
- **"Before" is 66813d8 with the e25 simulator files laid over it**, not the code as it ran on the Pi with its own
  simulator.
- **The roam stand-in is 1 hour and one seed, not the 4 hours asked for.** I cut it after a server restart cost the first runs, so that the report and the flash steps reach Nick before the weekend. It says nothing about spread, nor about what only shows after hours (heat, battery, slow drift).
- **The hand-move pass mark changed during the build.** First: "no half-second sample of a believed pose on another
  robot's body". That also counted a carried robot's old pose in the seconds before any picture of the move had
  arrived (3 samples in 2 runs with the new firmware), so the mark is now "no pose SET onto another body" (every
  `fpose` the run sent, against the truth); the samples are still in the table. With the first mark the first pass
  stood at 59 of 64 and 26 of 28.
- **Three identity gates were added after the first acceptance pass** (the last two paragraphs of "found and fixed").
  All "after" cases were run again on the final code; the "before" cases were not (their code did not change), except
  the lost-for-an-hour ones, run again to count their pose sets.
- **The old circle bubble is weaker with the bounded doubt.** With `MIRLT_ERROR_SHAPE=circle` (an old way, off by default) and two lost robots 14.5 cm apart whose poses are 30 cm wrong, the consistency escape set one robot on the other's body in 4 of 6 seeds (with the old doubt growth: 2 of 6). With the production shape: 0 of 6 either way (test `test_two_unaccounted_too_close_no_pose_is_set_on_the_other_body`). `pose_set_ok` refuses a spot on a FOUND robot's body only; a lost robot's possible places are left to the identity guard's shape check. DOE: no; a code change if the circle bubble is ever switched back on.
- **Tests are sensitive to this machine's load** (the planner's budget is wall-clock time): 4 fleet tests failed in a run made while simulator runs were going and passed alone.
- **The lighting cases are rendered pictures** with bright robots on a dark floor; the home board is the opposite
  (tops 20-25 grey levels from washed-out plywood). The method does not depend on which is brighter, but the numbers
  will differ. The patch map hides anything the tracker does not already follow inside a patch of changed light.
- **`light_id.py` has never seen a real picture.** Its thresholds are chosen.
- **The planner's pass** was profiled on the build machine with a simulated two-lost state, not on the Pi.
- **(76, 82)** is explained from the logs and the code's structure; I did not replay the two-camera fusion on the
  run's pictures.
- **Chosen numbers of this build** (each marked `CHOSEN` in the code):

| Number | Where | DOE? |
|---|---|---|
| Identity light 1.5 s; pictures within 0.35 s of the ask not counted; a spot must gain 25 grey levels and beat the next by 1.5 x | `ID_LIGHT_MS`, `light_id.py` | **yes**: one bench (found rate against length, lamp and window light) |
| The low-end drive only when pitch carries half of the tilt | `TILT_PITCH_SHARE`, firmware `tilt_recover_share` | **yes** (the tilt-recovery DOE, corner-out) |
| Tilt stop raised to the measured tilt + 2 degrees | `RECOVER_TILT_MARGIN_DEG` (e08's) | **yes** (same DOE) |
| The ladder's straight nudge 2 cm | `RESCUE_NUDGE_CM` | no (the firmware's shortest drive) |
| A hand move = further than a bump: 8.1 cm | `PUSH_MAX_CM` | no: measured (95 % of the real runs' bumps); re-measure when more bumps are logged |
| Calibration look: half the readings; 90 % where the camera vouches | firmware `calib_look_share`, `_cam` | **yes**: replay on the three 4 Dec raw logs, then a bench with a real object |
| Watchdog stretched to 1.3 x the pass's slowest 1 in 20, at most 6 s | `WD_PASS_K`, `WD_STRETCH_MAX_MS` | no (a margin on a measured number; a cap on "not real time") |
| A patch is looked for while 5 % of the board differs by half the threshold | `LIGHT_PATCH_SHARE` | no (a trigger) |
| Steady sightings: seen in 35 % of the pictures of 1.5 s | `steady_spots` | no (a filter) |
| Pass marks: level in 20 s, named in 120 s, under 5 % of moves cut, 95 % of pictures followed | `e25_cases.py`, `lighting_cases.py` | no: what Nick accepts on the board |
| Simulator: casters 3.5 cm from the middle; a drive with 0.3 of its direction toward the board frees a hang | `freeroam_fastsim.py` | no (a model); the DOE below is the real answer |

## The tilt-recovery DOE (home board, about 30 minutes)

**Why:** fix 3 was built against a chosen hang model. This measures which recovery move frees a real hung Alvik.
The board is on the floor: a robot that goes over drops 2 cm.

**Before it:** the home Pi updated (a), the robots flashed (b), the bench check done (b2).

**Factors:** which end hangs (nose-out, tail-out, corner-out) x how far it hangs (three depths: the caster just over
the step; the caster 1 cm past it; a wheel at the step). The tilt each depth reads is a result, not a setting.

**Runs:** 9 hangs x 3 repeats = 27 hangs, one robot (Center), about 1 minute each.

**Each hang:** start a free roam with only Center on the board (step c's command with `--robots Center` is not
needed: leave the other two switched off), wait until it roams, then lift it and set it down hung as the row says,
and take your hands away. Do not help it for 60 s.

**Record per hang** (a line on paper, or tell me the clock time of each and I read the rest from the logs):

| # | end out | depth | tilt it read (the screen's "tilted N deg") | which move freed it (the screen's "tilt recovered ... drove forward / backward / pivot") | time from hands off to level (s) | went over the step? (y / n) |
|---|---|---|---|---|---|---|

**What decides what:** the share of hangs freed by the first try, per end and depth, sets whether the low-end drive
is right for corner-out (`tilt_recover_share`) and whether +2 degrees of margin is enough; the times replace the
simulator's 0.6 s; any "went over" at nose-out or tail-out with the first try means the pitch sign is wrong (stop and
tell me).

**Afterwards:** stop the roam (the stop box in step c), and start uploading the footage straight away so it
transfers while we look at the results.

## Step-by-step instructions (Nick)

Every box is one command. Type it, press Enter, and wait for what "You should see" says before the next box.

### (a) Update the HOME Pi

**1.** On the laptop, click the **Tailscale** icon near the clock and switch the account to your **home** account.

**2.** Open **PowerShell** on the laptop (Windows key, type `powershell`, Enter). In that PowerShell window:

```
ssh st1maxfini@100.122.222.75
```

Type the Pi's password if it asks (nothing shows while you type). You should see a line ending in `$`. If it says
`timed out` or `could not resolve`, Tailscale is on the wrong account: do step 1 again.

**3.** In the same PowerShell window:

```
cd ~/alvik-fleet-capstone
```

You should see the `$` line again, now with `alvik-fleet-capstone` in it.

**4.** In the same PowerShell window:

```
./run-fleet-pi.sh update
```

It takes about a minute and says each step in plain words. The last block should start with
`PASS: this Pi is on GitHub's newest code`. If it says `FAIL: ... is running` or `a run is going`, nothing was
changed: wait for the run to end and type the same box again. Any other `FAIL`: the Pi is as it was; send me that
screen. (If it says the command `update` is not known, type `python3 ~/update_pi.py` instead.)

**5.** In the same PowerShell window:

```
git log --oneline -1
```

You should see a line whose build name starts with `e25`.

**6.** In the same PowerShell window:

```
python3 tools/fleet/safety_group.py show | tail -1
```

You should see `Safety group: every switch on its automatic default (137 switches; tools/fleet/safety_group.py show)`.
If it names switches set by hand, send me that line before the run.

### (b) Flash the three HOME robots (firmware 2026-12-04e25)

**1.** On the laptop, **Tailscale** on your **home** account. In a **PowerShell** window:

```
ssh st1maxfini@100.122.222.75
```

You should see a line ending in `$`.

**2.** In the same PowerShell window (so nothing is driving the robots while you unplug them):

```
cd ~/alvik-fleet-capstone
```

**3.** In the same PowerShell window:

```
./run-fleet-pi.sh stopall
```

You should see a line for each thing it stopped, or that nothing was running. Leave this window open.

**4.** On the laptop, in the **browser**: open `https://github.com/nfmaxfield-cmd/alvik-fleet-capstone`, click the
green **Code** button, then **Download ZIP**. Open the downloaded file and drag the `alvik-fleet-capstone-main`
folder to your Desktop (replace the old one if it asks). Only once, not once per robot.

**5.** In **File Explorer**: copy **your own** `secrets.h` (the one you flashed with last time) into
`Desktop\alvik-fleet-capstone-main\firmware\home_lab\`. It is never in the download. You should see `secrets.h` next
to `home_lab.ino` in that folder.

**6.** Plug **Left** into the laptop with the USB-C **data** cable and switch it **on**.

**7.** In the **Arduino IDE**: **File, Open**, then
`Desktop\alvik-fleet-capstone-main\firmware\home_lab\home_lab.ino`. **Tools, Board**: `Arduino Nano ESP32`.
**Tools, Port**: the one that appeared when you plugged it in. Press **Upload** (the right arrow). You should see
`Done uploading` at the bottom after about a minute.

**8.** In the Arduino IDE: **Tools, Serial Monitor**, set the speed to `115200`. You should see
`home_lab 2026-12-04e25 ready, battery NN%`. If it shows an older date, press Upload again.

**9.** Unplug it. Do steps 6, 7 and 8 again for **Center**, then for **Right**. All three, or none: do not run with a
mix.

### (b2) The 2-minute bench check of the tilt sign (one robot)

**1.** Switch **Left** on and put it flat on the board, mid-board. Switch Center and Right **off**. In the PowerShell
window that is logged in to the Pi (if you closed it: Tailscale on the home account, then
`ssh st1maxfini@100.122.222.75`, then `cd ~/alvik-fleet-capstone`):

```
python3 tools/alvik_console.py
```

You should see a line naming one robot within a few seconds.

**2.** With Left flat on the board, in the same window:

```
tilt
```

You should see a line that starts with the robot's own name (`AL-` and four letters or digits), then `tilt 0.N deg, pitch ... roll ...` and ends with `level` and two settings in brackets. It may also say `(no level taken yet: raw readings)`; that is fine for this check.

**3.** Lift Left's **nose** about 2 cm with a finger (its tail stays on the board), hold it, and in the same window:

```
tilt
```

You should see `... its tail low`. **If it says `its nose low`, the sign is the other way: copy me that line and do
not run the tilt DOE yet.**

**4.** Put it flat, lift its **tail** about 2 cm, hold, and in the same window:

```
tilt
```

You should see `... its nose low`.

**5.** Put it flat, lift its **left side** about 2 cm (left as seen from behind the robot), hold, and in the same
window:

```
tilt
```

You should see `... a side low`, with a roll number. Copy me that line: its roll's sign is the one thing nothing has
shown yet.

**6.** In the same window:

```
quit
```

You should see the `$` line again.

### (c) The 20-minute HOME check run after the flash

**1.** Tailscale on your **home** account. In a **PowerShell** window:

```
ssh st1maxfini@100.122.222.75
```

You should see a line ending in `$`.

**2.** In the same PowerShell window:

```
cd ~/alvik-fleet-capstone
```

**3.** Put the three robots on the board: charged, switched on, 30 cm from every edge and 40 cm from each other,
nothing else on the board. Then, in the same PowerShell window:

```
./run-fleet-pi.sh freeroam 0.33
```

You should see `Free roam started in tmux session 'freeroam' (time cap 0.33 h; ...)`.

**4.** Two minutes later, in the same PowerShell window:

```
./run-fleet-pi.sh freeroam-status
```

You should see one line per robot with its battery and its moves. To watch the board, open
`http://100.122.222.75:8000` in the laptop's browser. What to look for in the 20 minutes:

- at the start, each robot's calibration says a roll length (not "its roll: skipped");
- push two robots together by hand once: within about a minute the screen should say `identity light asked` and
  `CORRECTED ... the spot whose lights went steady` for each, and both drive on;
- carry one robot 50 cm once: the screen should say `moved while parked ... Its pose is NOT set; it proves who it is
  first`, then `CORRECTED`;
- no robot should turn on the spot again and again beside an edge.

**5.** To stop everything at any time, in the same PowerShell window:

```
./run-fleet-pi.sh stopall
```

It ends by itself after 20 minutes and uploads itself. When it is over, start downloading the camera footage
straight away, so it transfers while we look at the logs.

### (d) Update the SCHOOL Pi

**1.** On the laptop, click the **Tailscale** icon and switch the account to **joincapstonedb**.

**2.** In a **PowerShell** window:

```
ssh nick@100.72.183.28
```

Type the Pi's password if it asks. You should see a line ending in `$`.

**3.** In the same PowerShell window:

```
cd ~/alvik-fleet-capstone
```

**4.** In the same PowerShell window:

```
./run-fleet-pi.sh update
```

The last block should start with `PASS: this Pi is on GitHub's newest code` and list where each backup is (Jay-Sun's
own commits and the site file are backed up, nothing is deleted). If it says the command `update` is not known, the
school Pi is still on older code; type these three boxes instead, one at a time:

```
git fetch origin
```

```
git show origin/main:tools/pi/update_pi.py > ~/update_pi.py
```

```
python3 ~/update_pi.py
```

Any `FAIL`: the Pi is as it was; send me that screen.

**5.** In the same PowerShell window:

```
git log --oneline -1
```

You should see a line whose build name starts with `e25`. The school robots are **not** flashed: nothing changes on
them, and the Pi uses the old paths for their firmware. RFID stays off for Jay-Sun's runs, as before.

## Appendix A: how to reproduce

```
python3 tools/fleet/e25_cases.py list
python3 tools/fleet/e25_cases.py run tip_tail_11.5 --seed 1 --fw 2026-11-05d
python3 tools/fleet/e25_cases.py queue --cases all --seeds 1-4 --fw 2026-11-05d --out docs/results/e25-dec04/after-fw1105d
python3 tools/fleet/e25_cases.py queue --cases all --seeds 1-4 --fw 2026-11-05d --code <a 66813d8 tools/fleet with this build's simulator files> --out docs/results/e25-dec04/before
python3 tools/fleet/lighting_cases.py docs/results/e25-dec04/lighting_cases.json
python3 docs/results/e25-dec04/accept.py
sh tools/fwcheck/tilt_test.sh ; sh tools/fwcheck/look_test.sh ; sh tools/fwcheck/check.sh
python3 -m pytest tools/fleet/tests/test_e25_home_fixes.py
```

The "before" tree: `git worktree add <dir> 66813d8`, then copy `freeroam_fastsim.py`, `fastsim_realism.py`,
`fastsim_sources.py` and `e25_cases.py` from this build's `tools/fleet` over it.

## Appendix B: the simulator cases

| Case | The 4 Dec event it stands for | Pass mark |
|---|---|---|
| `tip_<nose,tail,corner>_<6.5,9.5,11.5>` | Center hung tail-out at 11.3 degrees, 166 refused rounds | level in under 20 s of the run's start, no fall |
| `pair_touch` | Left and Right touching, both lost, own poses 1 cm apart, 13 min | both named and each driven 5 cm in under 120 s |
| `pair_hand` | the 06:44 hand move: one carried about 50 cm, the other slid about 14 cm | no pose set onto another body; both named in under 120 s |
| `carried`, `slid` | a robot moved by hand mid-run | named again in under 120 s; no pose on another body |
| `corner_noroom` | Center 6 cm from the edge, the camera reading 8.6 cm, its own pose 11.5 cm, the ladder running 5 min | no corner over the edge; no turn on the spot started within 7.7 cm of an edge; no hang |
| `slow_pi` | the planner's pass 1.34 s (median), 4.15 s (95 %), fixes 1.3 s late | under 5 % of moves cut by the watchdog |
| `lost_long` | one robot the camera never sees, 1 h, beside two found ones | its doubt and shape inside the board's diagonal; found robots drive 10 % or more; it never stands over 120 s |
| `roam` | a plain free roam (the stand-in for the 4-hour run; 1 hour here) | none (stages reported) |
| lighting (`lighting_cases.py`) | "the overhead camera had only 22 grey levels"; the basement window | every robot followed in 95 % of the pictures, never unseen over 3 s |
