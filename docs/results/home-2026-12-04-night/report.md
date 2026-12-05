# Home, 4 Dec 19:18-23:18: the 4-hour free roam on e25 Pi code with 5 Nov firmware

## Premise

Three robots (Left, Center, Right) on the home board (4 x 4 ft plywood lying on the floor: an edge is a step, not a
drop), unattended, curves, Pi code e25 (de7c1bf), robots still on firmware 2026-11-05d. So e25's Pi-side fixes were on
and its firmware changes (tilt recovery by the low end on the robot, the identity light, the calibration look) were
not. Compared throughout with the morning run on e24b (`docs/results/home-2026-12-04/report.md`, "the morning").
Known before this analysis: at about 21:35 Right hung at about (45, 126), and Nick was advised to put it in the middle
by hand. Data: the run folder from the release freeroam-20261204-191242-freeroam (logs and its 312 pictures); nothing
was run on robots, the Pi or the cameras.

**Measured** = read from the logs or pictures. **Inferred** = worked out from the logs plus the code, marked.
**Claude's reading** = my own interpretation, marked; nobody on the team has checked it.

**Clock.** Run time 0 is the first roaming row, **19:18:05** local (the status check and calibration ran 19:12-19:18).
Every "s" time below is run time; every clock time is local.

## Data

### 1. Stages over the 4 hours

| all three robots, share of robot-time | morning (e24b) | night (e25 Pi) | e25 simulator stand-in (1 h, seed 1) |
|---|---|---|---|
| driving (roaming moves) | 2.7 % | **12.6 %** | - |
| creeping (4-5 cm "never still" moves) | 1.4 % | 6.0 % | - |
| **driving as the morning chart counted it** (both rows above) | **4.1 %** | **18.6 %** | **64.0 %** |
| turning on the spot (roaming) | 2.2 % | 9.9 % | 7.4 % |
| self-rescue (ladder, search, tilt recovery) | 52.4 % | 21.9 % | 13.4 % |
| held (lost or in a full stop, standing) | 33.6 % | 15.2 % | 2.9 % |
| idle (standing between moves) | 7.7 % | **34.4 %** | 8.1 % |
| rows the run counted the robot lost (Left / Center / Right) | 77.5 / 31.7 / 94.6 % | **0.9 / 0.6 / 6.9 %** | - |

<sub>stages_chart.py; per robot in `stages_table.md`. The simulator column is e25's build report, section 1b. "Driving"
here splits the morning's class in two: a creep is a 4-5 cm move a standing robot makes so it is never still.</sub>

![stages](stages.png)

Each strip is one robot over the 4 hours, coloured by what it was doing (morning on top, night below); the bottom
panel is how long the planner's slow passes took against its 0.05 s aim and the 1.5 s robot watchdog.

Driving rose 4.5 times and self-rescue more than halved, but the night reached under a third of the simulator's 64 %.
The gap is mostly **idle**: robots standing between moves (section 8).

### 2. Falls, hangs and contacts

| | morning | night (measured unless marked) |
|---|---|---|
| Falls off the board | 0 | 0 |
| Hangs (tilt over 4 deg for more than 0.3 s; tilt_episodes.py) | 1: Center, tail over the left edge, 11.3 deg, 4 min 11 s | **2.** (a) **Right at the y = 122 edge, 20:53:49-21:36:10, 42 min 20 s**, 3.5-5.6 deg, ended by Nick's hand. (b) Right mid-board at (36, 61), 21:52:05-21:52:36 (31 s), 6.7 deg, after backing into Center (contact jolts on both at 9238 s): it ended without a hand |
| Edge-guard and tilt stops | 9, all Center | front stops 11 (Right 9), drops felt 8 (all Right), tilt stops 18 (all Right) |
| Robot against robot | 1 collision, then 13 min 25 s touching | 3 jolts with the other robot near (9238 s Center-Right, 9268 s, 11505 s Right-Left); reflex 18 events, 17 kept their distance, 1 "circles touched"; centres under 15 cm apart for 57 s in all (bridge/track.csv) |
| Jolts logged | 19 | 10 |

**How Right got there** (events.csv, moves.csv, raw.csv): from 20:51:52 to 20:53:22 Right went from (66, 85) to
(50, 124) by the camera. Its own wheels drove 44 cm forward in that time (raw.csv: own x from -16 to -60 cm), while the
run wrote three times "its own pose was 13-17 cm off and its wheels did not move: a correction, not a move" (5656,
5673, 5698 s) and "piece 685 ran 15 s (planned 1)" (5716 s). The camera's track points at about 112 degrees; the run
placed its drop marks along -141 to -143 degrees (workspace.json), about 105 degrees off. **Inferred:** the run's
heading for Right was about 100 degrees wrong while it drove out; the camera's own motion heading read the opposite
direction (-37 / -54 degrees at 5728 s, motion_heading.csv).

**Which end was over.** Its own pitch read 5 degrees nose-down from level, and its **right front line sensor read 444
(floor: 48-55) for the whole hang** (raw.csv). Both say the nose was over the step. **Measured, and it settles the
morning's open question:** with `MIRLT_PITCH_SIGN -1`, a raised pitch reading means nose low on these robots (two
independent sensors agree).

![right hang](right_hang.png)

Top: Right's distance inside the y = 122 edge by the camera and by the run's belief; bottom: its tilt and every
tilt-recovery try, with why each was skipped.

| The 42-minute deadlock, round by round (recovery.csv, 169 rounds) | count |
|---|---|
| Forward tries skipped: "its own pitch says its nose is the low end" (correct) | 166 |
| The low-end drive (backward: correct) skipped: "it would drive closer to a keep-out" | 109 |
| The low-end drive skipped: "the camera and its own pose both say that ends nearer the edge" (both were wrong) | 17 |
| The low-end drive sent (planned 12-24 cm) | 17: 7 "done" without moving (end 11-20 cm from the plan), 10 cut by the watchdog |
| Pivots sent: "turn timed out" | 155 |
| "Please lift it back onto the board" (not asked: nobody answers unattended runs) | 169 |
| Identity drives sent to the hung robot (pair part, forward 5-6 cm) | 7, 4 stopped by its own edge guard |

The keep-outs that blocked the backward drive were the edge guard's own: "felt something 1.0 cm ahead at (42.0, 116.9)"
and "(40.8, 122.6)" (5730, 5740 s), placed ahead along the wrong heading, so on the board side, behind the robot.
e25's rule ignores only keep-outs placed by the same tilt. **Claude's reading:** the low-end rule picked the right
direction every round; the wrong heading put the obstacle there. Whether the backward drive could have freed it is
not shown: the 17 that ran did not move it. In the 21:33:51 picture its body overhangs the top edge (screenshot below):
it may have rested on the plywood's edge with too little wheel grip.

**The second tilt** (21:52): Right backed into Center at (36, 61). Its nose read low, so the low-end drive went
backward, further into Center ("did NOT move", 9257 s), and the screen said "tilted at the board's edge" 40 cm from any
edge. **Claude's reading:** a robot riding up on another robot has its HIGH end on the obstacle; driving away from the
low end is wrong there.

### 3. Touching pairs and identity checks

| | morning | night |
|---|---|---|
| Sightings refused as fitting two robots ("ambiguous") | 1,218 | **2** |
| Joint assignments (one picture's sightings named together) | 0 | 14 (rescue.csv rung j), 32 corrections "joint assignment" |
| Identity drives (pair part, out-and-back) | 2 | 15 pair-part rows, 22 identity drives, 2 "pair parted", 18 identity wiggles; "identity proven" 32 |
| Pose sets onto another robot's body (each correction against the bridge's other robots) | Left set onto Right, 06:45:23 | **0 of 335**; each correction lay a median 1.0 cm (95 %: 2.0 cm) from the bridge's position for that name |
| Wrong-looking assignment | - | 5524 s: Left and Right named at (59, 64) and (54, 67), 5.8 cm apart, less than one 9.5 cm body ("clear by 11 cm"); 200 s later Right drove out over the edge on its wrong heading. Link not established |

<sub>The morning's figures are from its report. "Median" = the middle value; "95 %" = 95 of 100 values are at or below it.</sub>

### 4. Hand moves (found in the data, not assumed)

| What | Evidence |
|---|---|
| **Right was lifted at 21:36:10** (8285.2 s) | All three line sensors 650 / 654 / 605 (floor 48-57), bottom range 11.7 cm, pitch -5.7, roll 4.0; its tilt eased first at 8281.1 s (a hand on it). Down and level by 8286.2 s; touched again at 8288.8 s (roll -6.3, line sensors 70-233); still from 8289.3 s (raw.csv) |
| **Where it was put** | About (45, 103), 19-23 cm inside the y = 122 edge, not the middle (61, 61): the bridge's first sighting after the move (44.9, 102.8 at 21:46:04) and the 21:38:38 picture (my fit of the picture: about (47, 99), plus or minus 4 cm) |
| **Left was not moved** | Its camera track runs on through the move (88.8, 93.3 at 8284.0 s; 89.4, 93.5 at 8285.9 s), its line sensors stayed on the floor and its bottom range at 6.5 cm. One 0.07 g jolt at 8283 s, logged at the same planner tick as Right's (contact.csv), fits a bump through the board. It was driving slow loops at about 1.5 cm/s around (80-99, 76-94) |
| Other hand moves | None: no other stretch with all line sensors off the floor or the bottom range over 15 cm (one 0.4 s bottom-range spike on Center at 9252 s, line sensors on the floor: the front of Right, which was against it) |
| The robots' "lifted" flag | Never fired (again, as in the morning) |
| **What the run did after** | The bridge marked Right "predicted", then lost, at its old spot from 8285.8 s and **did not name it again for 593 s** (to 21:46:04), while it stood in plain view (21:38:38 picture). The run kept it at the edge: 54 "2 cm out and back" rescue moves at (39-43, 125-127), its search "within 14 cm of 43, 127". At 21:46:04 the side camera named it; "seen again 19 cm from its own pose", then three consistent sightings, "CORRECTED ... set from the camera", "correction confirmed" 10 s later. e25's "moved while parked" check never ran: it needs a sighting first |

![hand move](../../screenshots/2026-12-05/night1204-problem-right-hung-then-handmoved-unrecognised.png)

Left: Right hung over the top edge at 21:33:51; right: at 21:38:38, after Nick moved it (the left-hand robot), while
the run still placed it at the edge.

### 5. The ladder and self-rescue against useful driving

| | morning | night |
|---|---|---|
| Self-rescue share of robot-time | 52.4 % | 21.9 % (Right 34.2 %: the hang and the 593 s unrecognised) |
| Turn-on-the-spot rungs (d) | 2,112 of 2,177 steps (97 %) | 208 of 712 (29 %); "2 cm out and back, no turn" (e) 236; moves that gain room (b) 211 |
| Useful driving | about 18 % (*Claude's reading*: a sum of stretches) | **12.6 %** roaming moves measured, 18.6 % with creeps (morning, same classes: 2.7 % and 4.1 %) |
| Simulator prediction for e25 | - | 64 % driving (one 1 h seed) |

**Claude's reading:** the like-for-like change is 4.1 % to 18.6 %. The morning's "18 %" was a looser count of stretches
in which robots were roaming, not of time spent driving, so it should not be set against the night's 18.6 %.

### 6. Doubt bounds

| Largest value | morning | night |
|---|---|---|
| Error-shape reach (motion.csv bubble) | Left 149, Center 251, Right 56 cm | Left 15.7, Center 15.7, **Right 37.7 cm** (after the hand move) |
| Doubt in edge judgements (unc) | 468 (Right), 1,109 (Left) cm | 17, 45, 31 cm |
| Largest shape in a ladder step | 250 cm | 37.6 cm |

Every bound held; nothing grew past the board.

### 7. The planner and the Pi

| | morning | night |
|---|---|---|
| Planner pass (slowest 1 in 20, every 2 s): median / 95 % / max | 1.34 / 4.15 / 8.70 s | **2.46 / 4.91 / 7.68 s**; over 1.5 s in 83 % of readings |
| Moves cut by the watchdog | 352 of 3,673 (9.6 %); 76 of 94 menu moves | **75 of 3,285 (2.3 %)**; 13 of 90 menu moves |
| What the stretch cost | - | the watchdog stretched to 3.7-5.3 s and **every drive sent at 28-41 % of its speed** (381 watchdog notes) |
| Fix delay, picture to planner (camera.csv), median / 90 % | 0.95 / 1.66 s | **1.61 / 2.30 s** |
| Fixes the old firmware refused (follow.csv) | 51-74 % | **80-83 %** (Left 5,792, Center 5,918, Right 5,650) |
| Moves "done" in 0.00 s; moves "did NOT move" | 53; 163 | **258; 629** |
| Cores 0 / 1 / 2 / 3, median | 97 / 100 / 88 / 85 % | 97 / 100 / 89 / 87 % |
| Temperature median / max; minutes at 80 C or more | 79.9 / 82.3 C; 103 | 78.9 / 81.3 C; 10 |
| Throttled; pictures a second | never; 25 | never; 25 |

Heat-tracker row and reading added. Heat did not decide either run.

### 8. Stoppage, ranked by time lost

| Why a robot's speed was zero (zeros.csv, robot-seconds of 43,200) | night | morning |
|---|---|---|
| **no curve fits from a stand** | **14,524 s (33.6 %)** | 5,154 s |
| **"unexplained"** (the run's own logger has no reason) | **12,042 s (27.9 %)** | 1,331 s |
| tilt recovery (Right's hang) | 1,918 s | - |
| self-rescue steps | 1,753 s | 1,499 s |
| late fixes: waits for the camera | 1,443 s | 143 s |
| trophy breaks (full stops) | 736 s | 7,951 s |
| all speed-zero time | 33,786 s (78.2 %) | 18,897 s (43.7 %; the morning's turns on the spot counted as moving) |

| Full stops (breaks.csv), longest in total | night |
|---|---|
| "hazard: 3 moves failed here" | 7,569 s, 104 stops (Center 2,852, Left 2,621, Right 2,096); 311 hazard keep-outs placed on the robots' own spots |
| "unsure near an edge and no direction both call inward" | 3,637 s, 225 stops |
| "tilted at the edge, no safe way out" (Right) | 1,381 s, 167 stops |

### 9. The edge the run used

![phantom edges](phantom_edges.png)

Each dot is a robot's place when the run judged its edge state, coloured by how far it thought "the edge" was; the
shaded strips are the drop marks this run added.

The run's edge is the nearest ground that is not proven table (`edge_dist` on the proven workspace), and drop cells
from earlier runs are loaded from the site's saved map. **Measured:** the median distance to "the edge" in the run's
640 judgements was **14.6 cm, against 49.3 cm to the board's real sides**; in 83 % of them the run's edge was more than
10 cm nearer (morning: 37 %). The saved map added 594 drop cells at the start (the morning: 349); by the end 22 % of the
board was not proven table (workspace.json: 77.9 % proven). This run's drops are 12 x 30 cm strips along a heading that
was about 100 degrees wrong, 4 cm inside the board at (43, 118), and they will be loaded next run. **Inferred:** a robot
in the middle of the board was "near an edge" much of the time, which feeds "unsure near an edge" holds, the edge
margins every curve must keep ("no curve fits from a stand"), and the 2 cm out-and-back rung. Where the older drop
cells lie is not in the run folder (the map is on the Pi).

### 10. The calibration roll

Still skipped, 3 of 3: "rolls allowed: 15 cm" (Right: 6-15 cm) by the camera, then "skipped (no direction had room for
5 cm)"; the look-around's room per direction 9.2-12.7 cm (morning 9.5-13.0) (191242-L0/calib_look.csv). As expected: the
fix is in the e25 firmware (repeated readings in `look.h`), not flashed. All three started "heading not known".

### 11. The e25 Pi-side fixes: worked, did not trigger, failed

| Fix (e25 report numbering) | Verdict | Evidence |
|---|---|---|
| 1. Pose sets through the identity guard | **Worked where it ran** | 0 of 335 corrections onto another robot's body; the morning's back door not seen. Its hand-move path never ran (section 4) |
| 2. Joint assignment and parting a pair | **Worked** | ambiguous refusals 2 (1,218); 14 joint assignments, 32 "identity proven"; no touching pair lasted (57 s under 15 cm in 4 h). One assignment named two robots 5.8 cm apart (section 3) |
| 3. Tilt recovery by the low end (Pi side) | **Right direction, failed to free** | sign correct by two sensors; 109 of its rounds blocked by keep-outs a wrong heading placed; 17 sent, none moved the robot; wrong for a robot on a robot (section 2) |
| 4. No turn on the spot near an edge | **Worked in the ladder, not elsewhere** | rung d 208 (2,112); but a creep's "turning 66 deg first" at the edge (5740.7 s) and a recovery pivot (5748 s) came just before the tilt (e25b's 07b335f covers the creep only while the heading is unknown; here it was believed known) |
| 5. Bounded doubt, shapes and waits | **Worked** | section 6 |
| 6. Planner memo; watchdog stretch | **Memo: no gain on the Pi** (pass 2.46 s against 1.34 s). **Stretch: worked as built** (cuts 2.3 %) **at a cost** (drives at 28-41 % speed, fixes 1.6 s late, 80-83 % refused) | section 7 |
| 7. Revoked correction needs wheels | **Did not trigger** | 0 "correction revoked" |
| 10. Say why | **Partly** | every skipped recovery try has a reason; 12,042 s of speed zero is still "unexplained" |
| Light adaptation | **No fault seen; one gap** | lighting check: overhead "robots 6 grey levels from the board"; the bridge named each robot in nearly every picture, but did not find the hand-moved robot for 593 s |
| Calibration look, identity light, robot-side tilt rule | **Not on the robots** (firmware) | section 10 |

### 12. New faults

| # | Fault | Time, robot | Evidence (file, rows) |
|---|---|---|---|
| N1 | **Drop marks persist and pile up**: never cleared, saved per site, 30 cm deep along the run's heading, even a wrong one; 22 % of the board not proven table at the end; the run's edge a median 14.6 cm away against 49.3 cm | whole run | edge_judgement.csv (640 rows), workspace.json (events; 594 saved cells loaded), screen.txt 3040-5054 (8 "drop felt") |
| N2 | **A hand-moved robot in plain view not found for 593 s**; the search stayed at its old spot | Right, 8285-8879 s | bridge/track.csv (status "predicted", then "lost", 1,008 rows), searches.csv (586.1 s, 0 turns), rescue.csv (54 rows "e: 2 cm out and back"), pictures 213838_* |
| N3 | **Heading about 100 degrees wrong while driving 44 cm toward an edge, unseen**; "its wheels did not move" written while they drove | Right, 5627-5730 s | raw.csv (own x -16 to -60 cm), events.csv 5656 / 5673 / 5698 s ("CORRECTED ... wheels did not move"), 5716 s (piece ran 15 s), workspace.json drop headings -141 to -150 |
| N4 | **Keep-outs placed ahead along a wrong heading block the correct escape** | Right, 5730-8274 s | events.csv 5730.3, 5740.7 s (keep-outs at (42.0, 116.9), (40.8, 122.6)); recovery.csv 109 rows "closer to a keep-out" |
| N5 | **A beached robot cannot be freed by the Pi**, and nobody is told | Right, 5748-8285 s | moves.csv 17 rows recover:low_end (7 done without moving, 10 watchdog); events.csv 169 "Please lift it back" with "(not asked: nobody is answering)" |
| N6 | **Robot-on-robot tilt treated as an edge hang**; the low-end drive went into the other robot | Right / Center, 9236-9271 s | events.csv 9238 (contact), 9241.8 (tilt stop 6.2 deg at (36, 61)), 9250.8 ("nose is low"), 9256.9 (did NOT move) |
| N7 | **Identity drives sent to a hung robot** (forward over the edge) | Right, 6019-6897 s | moves.csv 7 "rescue pair part", 4 "failed: plywood edge" (e25b's MIRLT_TILT_FIRST is meant to stop this) |
| N8 | **Moves reported done without moving**: 258 in 0.00 s, 629 "did NOT move", 157 hazards, 311 hazard keep-outs | all | moves.csv, events.csv; cause not established. *Claude's reading:* drives sent at 28-41 % speed (a 5 cm creep at about 1 cm/s) are one suspect |
| N9 | **"Unexplained" speed zero**: 12,042 robot-seconds, 859 stretches, median 10 s, longest 130 s | all | zeros.csv |
| N10 | **The run's drift estimate is 15-20 times the measured one**: "drift 1.00 cm per cm measured over 3-7 corrections" in 564 of 1,013 late-fix rows, against about 0.05 cm per cm measured (section 13) | all, from 913 s | late_fix.csv (rate 1.0), events.csv ("late fixes") |
| N11 | **The camera's board outline may be off at y = 122**: Right's middle read 3-5 cm past the edge for 42 min at 3.5-5 degrees of tilt; in the 21:33:51 picture the body overhangs but the middle looks inside | Right, 5744-8285 s | bridge/track.csv (y 126-127), raw.csv (tilt). *Claude's reading*, from a picture fit of plus or minus 4 cm |

## Conclusion

1. **e25's Pi changes fixed most of the morning's failures.** Lost-robot time fell from 32-95 % to 1-7 % of rows,
   ambiguous refusals from 1,218 to 2, error shapes from 250 cm to 38 cm, watchdog cuts from 9.6 % to 2.3 %, and no
   pose was set onto another robot. Driving went from 4.1 % to 18.6 % of robot-time (measured).
2. **It reached under a third of the simulator's 64 %.** The time went to standing: "no curve fits from a stand" (34 %
   of robot-time) and "unexplained" (28 %). *Claude's reading:* two measured causes feed that: the run believed the
   edge was a median 14.6 cm away when it was 49 cm away (N1), and its drift estimate was 15-20 times the measured one
   (N10), so fewer curves fit and more robots waited for fixes. The planner's slower pass (2.46 s) and the drives at
   28-41 % speed add to it.
3. **Right's 42-minute hang began with a heading the run never caught** (N3), and the run's own reactions locked it in:
   drop marks and keep-outs put on the board side (N1, N4), the escape refused 109 times, and the robot beached where
   no drive freed it (N5). The low-end rule itself picked the right direction every round, and the pitch sign is now
   confirmed by the line sensors.
4. **The hand move was a single lift of Right at 21:36:10; Left was not moved.** Right was put about 20 cm inside the
   edge, not in the middle. The run then lost it for 593 s in plain view (N2): every e25 hand-move tool waits for a
   sighting, and the bridge looked only where Right had been.
5. **The calibration roll skip continues** (firmware; the flash fixes it if `look.h` behaves on the board).

## What this means

### (1) For e25b (being built now)

Ranked by Claude, by how much robot-time or safety each costs:

| # | Change | Why (this run) |
|---|---|---|
| 1 | **Drop marks: never saved on an unconfirmed heading, cleared when a camera track crosses them (as keep-outs are), shallower than 30 cm; plus a one-off reset of the home site map before Saturday** | N1: the edge a median 14.6 cm away; 22 % of the board not proven table |
| 2 | **A lift seen by the robot's own sensors (all line sensors off the floor, bottom range jump) starts a whole-board search for the unclaimed sighting**, not one at the old spot | N2: 593 s lost in plain view; the "lifted" flag never fires on firmware 2026-11-05d |
| 3 | **A hung robot's keep-out check trusts its own sensors**: a keep-out on the side its line sensors say is floor does not block the low-end drive | N4: 109 blocked rounds |
| 4 | **Tilt next to another robot: drive away from that robot**, not away from the low end; say "against Center", not "at the board's edge" | N6 |
| 5 | **"Its wheels did not move" checked against the raw wheel counts** before a correction moves position only | N3 |
| 6 | Confirm that MIRLT_TILT_FIRST stops identity drives to a hung robot on the board (it should; N7) | N7 |
| 7 | A way to tell Nick when a robot needs a hand in an unattended run (a phone push or a sound) | N5: 169 "please lift" lines nobody saw |

The pitch sign (`MIRLT_PITCH_SIGN -1`) is confirmed for these robots by two sensors: the e25b bench check before the
flash can be one robot as a cross-check rather than the only evidence.

### (2) For the tracking audit and the e26 rewrite (`docs/build-plans/e26-plan.md`)

**13. Blind dead reckoning, measured.** The camera seldom dropped a robot for real (lost.csv: 27 dropouts, 0-11 cm
blind; blind_checks.csv: 4 of 6 inside the model, the two misses during Right's hang, when wheels spun on the step). So
blind driving was measured from the camera instead. At 1,133 moments the robot's wheels-and-gyro track was lined up
with the camera, then carried forward on wheels and gyro alone and compared with the camera ("virtual dropouts",
blind_reckoning.py).

| Wheels drove since the camera's last position | samples | median error | 90 % | 99 % | share over half a body (4.75 cm) |
|---|---|---|---|---|---|
| 0-2 cm (the camera's own noise) | 19,464 | 0.6 cm | 2.5 cm | 3.9 cm | 0 % |
| 5-10 cm | 34,949 | 1.7 cm | 4.1 cm | 5.8 cm | 6 % |
| 15-20 cm | 36,479 | 2.5 cm | 4.9 cm | 7.0 cm | 11 % |
| 30-40 cm | 65,411 | 3.2 cm | 6.9 cm | 10.7 cm | 24 % |
| 60-80 cm | 82,412 | 4.0 cm | 7.6 cm | 12.4 cm | 38 % |

<sub>"99 %" = 99 of 100 samples are at or under this error. Nearby starts overlap, so the samples are not independent.
Full table and per robot: Appendix A.</sub>

![dead reckoning](blind_reckoning.png)

Each line is how far one robot's wheels-and-gyro position drifted from the camera's, by how far it had driven blind.

- **Against e26's target ("half a body 99 % of the time")**: met only to about 5 cm blind, and the camera's own noise
  is already 3.9 cm at the 99 % mark. Half the time the error stays under half a body for 80 cm, and 90 % of the time
  for about 15-20 cm. *Claude's reading:* e26's safe blind distance should be set from the 99 % mark of this curve
  per robot and per surface (as odo_trust already intends), and the camera's noise floor must be counted before the
  drift; the run's own "1.00 cm per cm" estimate (N10) is wrong by more than ten times.
- Right drifts most (99 %: 12.7 cm at 40-60 cm against 9.5-11.1 for the others).
- Odometry is worthless while a robot is hung (wheels spin on the step): blind checks off by 16 and 31 cm then.

**Stoppage causes ranked by time lost:** section 8. For e26: (1) "no curve fits from a stand", 14,524 robot-seconds;
(2) "unexplained", 12,042 (the logger must give a reason before e26 can rank them); (3) hazards after "did not move",
7,569 s of full stops; (4) "unsure near an edge", 3,637 s. *Claude's reading:* (1) and (4) depend on the edge the run
believes in, so N1 should be fixed before e26's planning audit measures them.

**Path conflicts:** few, and cheap. Centres under 15 cm for 57 s in 4 h; 3 robot-robot jolts; 18 reflex events (17
kept the gap); 286 creeps "away from" another robot; 12 "waits for room"; 57 s of "halt: reflex". *Claude's reading:*
for e26's planner the cost at home is robots standing, not robots meeting; the one real contact (Right backing into
Center, 21:52) came from a creep, not a planned path.

## Sweep 1: new tests that may now be needed

- Simulator: a saved site map with drop strips along wrong headings; pass: a robot in the board's middle is never
  "near an edge" and the strips clear once robots drive over them.
- Simulator: a robot lifted and put down 20-60 cm away with no sighting near its old spot; pass: named again within
  the time e25's hand-move cases allow.
- Simulator: a robot whose own heading is 100 degrees off while it drives toward an edge, with fixes 1.6 s late; pass:
  the heading is caught before its line sensors find the edge.
- Simulator: a hung robot with edge-guard keep-outs placed on its inward side; pass: the low-end drive is sent.
- Simulator: a robot backing into another until it tilts 5-7 degrees; pass: it drives away from the other robot.
- Bench: one robot with its middle on the plywood edge (beached), nose out: does a backward drive at full speed free
  it, and at what overhang does it stop working.
- Bench: drives at 28-41 % speed on old firmware: how many report done without moving (N8).
- Logs-only: rerun blind_reckoning.py on the morning run and the 13 Nov run to see whether the curve holds per robot.
- The camera's y = 122 line against a ruler at three places (N11).

## Sweep 2: possible inaccuracies

- **Right's real heading** (about 112 degrees) comes from the camera's travel direction plus forward wheel speed, not
  from a heading measurement. The "100 degrees wrong" could be 70-130.
- **Where Right was put** comes from a straight-line fit of two pictures (plus or minus 4 cm) and the bridge's first
  sighting 9.8 minutes later. If it moved in between, the spot is off by at most its 54 out-and-back moves (net about
  0 cm by its own wheels).
- **"Left was not moved"** rests on its camera track and sensors at 2 s spacing; a slide under about 1 cm would not show.
- **The phantom-edge figures** use margin + need as the run's edge distance (true by the code at e25b; the e25 code may
  differ in other functions, not in this one). Where the old drop cells lie is unknown.
- **Virtual dropouts** are an upper bound: the line-up uses 20 cm of track (chosen) and a 4 cm fit check (chosen); camera
  delay and noise are inside every error. DOE: no, these shape the measurement only. The wheel factor 0.02976 cm per
  degree was measured on one stretch of Right's data; a 2 % error in it adds about 1.6 cm at 80 cm.
- **The stage classes** keep the morning's 30 s gap (chosen; DOE: no) and count a translating row with no move logged as
  driving. Creeps are matched by their logged duration + 0.6 s (chosen).
- **The simulator's 64 %** is one seed of a 1 h stand-in, not a prediction with a spread.
- **"Unexplained" and "no curve fits"** are the run's own labels; they were not checked row by row.
- **Chosen numbers in the code that this run touched:** the drop strip's 30 cm depth and 12 cm width
  (`proven_workspace.drop_at`): DOE no, replace with the camera's edge where it has one. The watchdog stretch's speed
  scaling: DOE no, it follows the measured pass. The late-fix drift cap at 1.00 cm per cm: DOE no, derive from
  blind_reckoning-type measurements. The tilt stop of 4 degrees: a DOE could set it (the hang read 3.5-5.6).

## Questions for Nick

**Substantive**

1. Before Saturday's flash runs, may the home site map (the saved drop marks) be reset? It would mean deleting one file
   on the Pi; e25b's report would give the exact steps.
2. For an unattended run, how should a robot that needs a hand reach you (a phone notification, a sound from the Pi,
   nothing)? Right waited 42 minutes.
3. Did you see where Right's nose pointed when you lifted it? The sensors say nose over the edge.

**Other**

4. Has the home board or the overhead camera moved since 30 Oct (the board outline's date)? N11 suggests the y = 122
   line may be a few cm off.
5. When you put Right down at 21:36, did you aim for the middle? The data put it about 20 cm inside the top edge.

## Appendix A: dead reckoning, full table and per robot

| Wheels drove blind | samples | median | 90 % | 99 % | over 4.75 cm |
|---|---|---|---|---|---|
| 0-2 cm | 19,464 | 0.6 | 2.5 | 3.9 | 0 % |
| 2-5 cm | 19,551 | 1.3 | 3.6 | 4.8 | 1 % |
| 5-10 cm | 34,949 | 1.7 | 4.1 | 5.8 | 6 % |
| 10-15 cm | 32,208 | 2.2 | 4.3 | 6.0 | 6 % |
| 15-20 cm | 36,479 | 2.5 | 4.9 | 7.0 | 11 % |
| 20-30 cm | 68,247 | 3.0 | 5.7 | 8.8 | 20 % |
| 30-40 cm | 65,411 | 3.2 | 6.9 | 10.7 | 24 % |
| 40-60 cm | 115,782 | 3.5 | 7.2 | 11.4 | 31 % |
| 60-80 cm | 82,412 | 4.0 | 7.6 | 12.4 | 38 % |

Per robot, median / 99 % (cm): Left 0-2 cm 0.5 / 3.0, 20-30 cm 2.2 / 8.4, 40-60 cm 2.9 / 9.5; Center 0.6 / 3.7,
2.9 / 8.0, 3.7 / 11.1; Right 0.6 / 4.1, 3.7 / 9.2, 3.7 / 12.7. Starts: Left 461, Center 376, Right 296; Right's hang
and hand move (5600-8900 s) left out.

## Appendix B: scripts and how to reproduce

All take the unzipped run folder; run with `python3 -I`.

| Script | What it gives |
|---|---|
| `stages_chart.py MORNING_RUN NIGHT_RUN stages.png stages_table.md 8285` | section 1's classes, table and chart |
| `night_metrics.py RUN` | sections 2, 3, 6, 7 and 8's counts (works on the morning run too) |
| `tilt_episodes.py RUN 4.0 1796429885.25` | every stretch over 4 degrees (v2 of the morning's script) |
| `right_hang_chart.py RUN right_hang.png` | section 2's chart |
| `phantom_edges.py RUN phantom_edges.png` | section 9's chart and figures |
| `blind_reckoning.py RUN blind_reckoning.png 1796429885.25 Right:5600-8900` | section 13 and Appendix A |
| `python3 tools/analysis/heat_tracker.py RUN --cooling="none (no cover)"` | the heat-tracker row |

## Appendix C: detail behind the tables

- **Right's timeline** (s, local): 5627 (20:51:52) at (66, 85) by the camera; 5656-5698 three "CORRECTED ... wheels did
  not move"; 5716 a piece ran 15 s; 5730 (20:53:35) a menu drive planned inward stopped by its edge guard at the edge;
  5740.7 a creep "toward the middle, turning 66 deg first", stopped by its edge guard; 5744.6 tilt stop (3.8 deg for 2
  s); 5748 a recovery pivot "failed: tilted 5.8 deg"; then 169 rounds to 8274; 8281.1 tilt eases (hand); 8285.2 lifted;
  8285.8 bridge "predicted"; 8878.9 (21:46:04) named again by the side camera; 8885 its first creep from the true spot.
- **Raw readings at the lift** (raw.csv, Right): 8284.7 s line 49/55/484, bottom 7.4; 8285.2 s line 650/654/605,
  bottom 11.7, pitch -5.7, roll 4.0; 8285.7 s line 150/117/71; 8286.2 s line 56/56/53, pitch -0.65.
- **During the hang**: pitch 3.4-4.4 against a level of -1.3, roll 2.5-3.0 against -0.2; line sensors 47-50 / 53-56 /
  444-468 (left, centre, right).
- **Edge judgements** and the drop strips: phantom_edges.py prints the totals; the strips this run added are at
  (43.4, 117.9) 60 cells, (42.2, 123.7) 26, (52.7, 131.8) 27, (60.7, 140.7) 26, (64.4, 143.7) 3, (52.2, 134.0) 3,
  (41.6, 124.8) 11, (40.9, 122.9) 2 (workspace.json; the last four off the board because Right's own pose drifted
  while its wheels spun).
- **Moves**: 3,285 sent, 3,042 done, 155 "turn timed out" (all Right's pivots while hung), 75 cut by the watchdog;
  kinds: creep 1,515, creep back 474, rescue step 208, rescue out-and-back 206, rescue turn 204, escape 160, recovery
  pivots 164, reverse 97, menu 90, loop 79.
- **Battery**: 98 % at the start, 36-38 % at the end (runinfo.csv).
