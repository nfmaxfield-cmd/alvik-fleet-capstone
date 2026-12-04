# Home, 4 Dec 06:07-10:07: the 4-hour free roam on e24b code with 5 Nov firmware

## Premise

Three robots (Left, Center, Right) on the home board, unattended, curves, Pi code 670e2ef (the same code as 479aeb7
apart from one test), robots on firmware 2026-11-05d (never flashed with e21 / e22). Nick watched parts of it: Center
tipped over the left edge and looped, Left and Right stood close together, he lifted Center and separated the pair,
and the screen ended in a long self-rescue loop. Data: the run folder from the release
freeroam-20261204-060211-freeroam (logs, its 162 pictures); nothing was run on robots, the Pi or the cameras.

**Measured** = read from the logs or pictures. **Inferred** = worked out from the logs plus the code, marked.
**Claude's reading** = my own interpretation, marked; nobody on the team has checked it.

**Clock.** Run time 0 in every log and on the screen is the first roaming row, **06:07:26** local (not 06:02:44: the
status check and the calibration ran from 06:02:11 to 06:07). So the tip-over is run time 1957 s = 06:40:03, and Nick's
hands are on the board at 2205-2210 s = 06:44:11-16 (the 06:44:15 picture shows him there). His "about 06:46-06:51" is
that moment.

## Data

### 1. Stages over the 4 hours

| | Left | Center | Right | source |
|---|---|---|---|---|
| **4 Dec: wheels turning, by rows** (the 13 Nov way) | **29.5 %** | **34.5 %** | **2.1 %** | motion.csv, as the run's own report |
| 13 Nov (e21): wheels turning, by rows | 2.0 % | 3.2 % | 70.1 % | home-2026-11-13/report.md |
| 4 Dec: wheels turning, by time | 26.7 % | 28.8 % | 4.0 % | motion.csv, each row weighted by its length |
| 4 Dec: **driving** (not turning on the spot) | 3.3 % | 7.1 % | 1.7 % | stages_chart.py |
| turning on the spot while roaming | 0.7 % | 4.2 % | 1.6 % | |
| in self-rescue (ladder, search, tilt recovery) | 84.9 % | 69.9 % | 2.5 % | |
| held (lost or in a full stop, standing) | 7.0 % | 5.8 % | 88.2 % | |
| idle (standing between moves) | 4.1 % | 13.0 % | 6.0 % | |
| driving in the first 23 minutes (to 06:30:48) | 36.9 % | 16.5 % | 17.8 % | motion.csv |
| last time it drove | 07:05 | 09:11 | 07:55 (one 2 cm identity drive) | motion.csv |

<sub>"By rows" counts log rows; "by time" weights each row by how long it lasted. They differ because the planner
wrote a row about every 0.97 s instead of every 0.5 s (section 7), and unevenly. The run's own report says "107 min of
roaming" for the same reason: it multiplied the row count by 0.5 s. The run was 240 minutes. I could not recompute 13 Nov
by time (its run folder is not here), so the like-for-like comparison is the "by rows" line.</sub>

![stages](stages.png)

Top: what each robot was doing over the run, and bottom: how long the planner's slow passes took against its 0.05 s aim
and the 1.5 s after which a robot's own watchdog stops it.

The wheels turned far more than on 13 Nov, but it was turning on the spot. Of 2,177 self-rescue steps, 2,112 (97 %)
were rung d, a turn or a 20-degree wiggle on the spot; 63 were a move that gains room; 2 were the out-and-back identity
drive (rescue.csv).

### 2. Center's tip-over (06:40:03 to 06:44:14)

| What | Result |
|---|---|
| Before it | From 06:36:46 Center stayed 6-18 cm from the left edge for 3 minutes, "unsure near an edge" (camera and own pose 3-8 cm apart). Its last three creeps toward the middle (06:39:43, :50, :56) were each cut short within a second by the reflex "for Right", which was 85-88 cm away (reflex.csv rows 8-10). **Measured** |
| The move that tipped it | 06:39:58: self-rescue step 9, rung d, "wiggle 20 deg (no room to turn)": a 20-degree turn on the spot with its middle 8.6 cm from the edge by the camera (a corner reaches 6.7 cm out). The turn ended "tilted 8.2 deg"; standing tilt 11.3 degrees. It was the ninth self-rescue turn on the spot along that edge in 3 minutes. **Measured** |
| Which end went over | The tail. Its nose pointed inward (own heading 3-4 degrees, toward +x) and rose 9.3 degrees: the front range zones stopped seeing the floor, the bottom zone went from 7.4 to 14.5 cm, the front-left line sensor lifted. **Inferred** from four of its own sensors; the pitch sign was worked out from this run's data (appendix B), not from a bench test |
| The loop | 166 rounds in 250.5 s, about one every 1.5 s: (1) the Pi offers a turn on the spot; (2) the robot refuses: "tilted 11.3 deg: only a backward drive is allowed"; (3) the three forward tries: "not safe from here: skipped"; (4) backing: not offered, "backing goes inward: no" (correct: backing went off the board); (5) hold, "tries again in 1 s". **Measured** (recovery.csv, moves.csv) |
| Why the turn was refused | Firmware 2026-11-05d (and every later one) allows only a straight reverse while the tilt is over the tilt stop (follow.h). The Pi raises that stop for one recovery step to the tilt now + 2 degrees, but never above 9.0 degrees (RECOVER_TILT_CAP, chosen from the 25 Oct hang at 9.7-10.2 degrees). This hang read 11.3. **Measured** |
| Why the forward tries were skipped | Round 1: its own keep-outs. The tilt keep-out it had just placed 4.7 cm behind it, and an edge-guard keep-out from 3 minutes earlier, each demand that the drive END about 13.5 cm clear of them; the 8 cm try ended 1.0-1.4 cm short (replayed with the run's own arithmetic, forward_veto.py). Rounds 2-166 (12-24 cm tries): **not established**: the replay does not reproduce the refusal and the log gives no reason per try. A forward try that had been sent would have been refused by the robot anyway (11.3 over the 9.0 cap) |
| A fall? | No. The board lies on the floor (pictures); the tail hung over the plywood step with the wheels on the board, for 4 min 11 s, until Nick lifted it. **Measured**: its middle stayed 7.9 cm inside by the camera |
| Falls, hangs and contacts all run | Falls off the board: 0. Hangs: 1 (this one; tilt_episodes.py finds no other stretch over 4 degrees except the hand move). Edge-guard stops: 9, all Center. Robot against robot: 1 collision (06:30:49, Right into Left, a 0.50 g jolt on Right), then 13 minutes standing 13-15 cm centre to centre (bodies touching or within a centimetre). Jolts logged: 19 |

![center tip](center_tip.png)

Top: Center's distance from the left edge by the camera and by its own pose, with each self-rescue turn on the spot
marked; bottom: its tilt against the 4-degree stop and the 9-degree cap, with every recovery turn the robot refused.

### 3. Left and Right

| What | Result (measured unless marked) |
|---|---|
| How they met | 06:30:49: Right drove into Left. Right's own pose was 23-37 cm from where the camera had it ("fixes arrive 3.08 s late", "a dropped piece 203 started") |
| How long they stood | 06:30:49 to 06:44:14, 13 min 25 s, 13-15 cm apart (bridge/track.csv; the 06:39:07 picture). In that time Left's wheels turned 1.3 % of the time and Right's 6.9 %; neither drove (0.0 % and 1.7 %) |
| What the camera bridge saw | Both, named, in nearly every picture: Left "seen" in 48,755 and Right in 50,181 of 50,435 pictures over the run |
| What the run did with those sightings | Refused them: 1,057 times for Left "the sighting lies inside Right's error shape too: ambiguous", 161 for Right the same way round (identity.csv). The two own poses were 1-4 cm apart at times, which two 9.5 cm bodies cannot be |
| The ladder in those 13 minutes | Left 14 steps, Right 17, all rung d: a 90-degree turn or a 20-degree wiggle on the spot. The out-and-back identity drive: 0 |
| The hand move, 06:44:14 | By the robots' own sensors **Left** was the one carried (bottom range 69 cm, line sensors 766: off the floor) and Right was slid about 14 cm (bottom range never over 10.7 cm). Nick remembers moving Right; either way they ended about 50 cm apart (06:45:23 picture: about (45, 95) and (96, 63)). The robots' "lifted" flag never fired, for any of the three |
| After it: Left | At 06:45:23 the "moved while parked" rule set Left's pose to (93, 62), which is where **Right** stood. One second earlier the identity guard had refused that same sighting as ambiguous. From then on the run believed Left was on Right's spot, 25-27 cm from where the bridge had it and over 50 cm from where the pictures show it |
| After it: Right | Lost to the end. Its true sighting lay 13 cm from its own pose but exactly on Left's believed pose, so it was refused. At 07:55:13 its identity drive worked: "CORRECTED: the camera sees Right standing at 91, 64" (true). One second later: "correction revoked: the camera spot stayed while Right drove: it was not Right". Lost again, error shape 52 cm, for the last 2 h 12 min |
| The bridge itself | It named the robot at (92, 63) Right (correct), and reported Left "seen" by the side camera at about (76, 82) for 3 h 20 min. The three pictures taken after the move show bare plywood there |
| Never still? | Left: yes in the letter (ladder steps 8-14 s apart, 880 turns), no in effect (it never drove again after 07:05). Right: no. Its ladder stepped every 138 s from 06:44 to 07:55, then once in the last 2 h 12 min; its longest stand-still was 6,916 s |

![belief](belief_vs_camera.png)

Top: how far the run's belief of each robot's position was from the camera bridge's position for the same name, and
bottom: how far the run's error shape for each robot reached, against the board's 122 cm side.

### 4. The late-run loop ("wiggle, no room to turn")

| Robot | From | What it was stuck on (measured) |
|---|---|---|
| Left | 08:04 to the end (2 h 03 min); in the ladder from 06:45 | Lost, with its believed pose on Right's spot. 538 wiggles; its error shape grew from 21 to 149 cm, about 0.24 cm a wiggle, past the board's 122 cm. "Room" for its shape: -84 to -132 cm |
| Center | 08:38 to the end (1 h 29 min) | Not lost, camera and pose within 1 cm, standing 9-16 cm from the bottom edge near (26, 10). 707 wiggles 6-7 s apart. Room for its shape: -2 to -3 cm. No drive after 09:11 |
| Right | 06:37 to the end (3 h 30 min) | Held: "unsure near an edge" for 78 minutes while standing 25 cm from the nearest edge, then lost. 188 moves all run because its ladder took 53 steps in all |

"No room to turn" means the robot's error shape plus its body does not fit between it and the nearest edge or robot
(rescue_step, shape_room below 0). Then the ladder may only wiggle 20 degrees.

**Time lost.** After 06:30:49 (the collision), Left drove 0.1 % of the time and Right 0.0-1.7 %; that is 3 h 37 min of
the 4 hours for those two. Center was out for 65 minutes (the hang, then lost until 07:44:51 after being lifted), ran
for about an hour, then looped for the last 89 minutes: 2 h 34 min in all. Taken together the three robots did useful
roaming for about 18 % of the robot-hours (Claude's reading: 132 minutes, the sum of the stretches above, against 12 robot-hours).

### 5. The calibration roll

All three robots: "rolls allowed: 15 cm" in every direction (the Pi, from the camera), then "its roll: skipped (no
direction had room for 5 cm)". **Measured:** the robot's own look-around refused it. While it spun, its front sensor
read 10-16 cm in every direction: each zone read under 20 cm in 20-77 % of the spin readings (calib_tof.py), with the
nearest edge 30-44 cm away and no robot nearer. The firmware keeps the NEAREST reading per direction (look.h), found
9.5-13.0 cm of "room" every way (CALIB_LOOK room8), and a roll needs room - 7 - 3 >= 5 cm. The Pi's caps can only
shorten a roll, never allow one. **Inferred:** the readings are the floor: firmware comments and the 29 Oct report
already describe single zones flicking between 10-16 cm and 70-150 cm on empty plywood, and the drive stop got a
"two readings in a row" guard for it (obs_n). The calibration look never did. The screen's wording blames room; the
real reason is the sensor. Cost: no wheel scale and no heading from the roll, so all three started "heading not known:
heading crawl first".

### 6. The old firmware

| What | Result (measured unless marked) |
|---|---|
| What the Pi sent | The Pi checks the version: the e21 filter settings (pose_sd_per_cm, fix_max_age_ms, fix_escape_n) go only to firmware 2026-11-12e21 or newer (on_fw). None were sent. Nothing was sent that the old firmware does not know |
| What the old firmware did with camera fixes | It throws away a fix more than 1.0 s old (fixed; e21 firmware takes the Pi's measured value and keeps a longer pose history). Fixes reached the Pi 1.04-2.03 s after their picture (median per robot); 52-76 % were already over 1.0 s old. The robots refused **Left 1,800 of 2,838 (63 %), Center 5,382 of 10,609 (51 %), Right 422 of 567 (74 %)** (follow.csv); the old firmware does not say why |
| What followed | Each robot drove mostly on its own wheels and gyro, so its pose drifted from the camera's (Right 23-37 cm off at the collision) |
| Tilt | The "only a backward drive while tilted" rule is the same in 2026-11-05d and in the e22 firmware. Flashing would not have changed the deadlock |
| Anything broken by assuming newer firmware | Not found. One thing the Pi could not know: the refusal reasons, which only e21 firmware reports |
| Not explained | 53 moves "reported done in 0.00 s" without moving (creeps, rescue steps). Only 7 fit "its own pose was already past the line's end". Cause not established |

### 7. The Pi

| | median | 95 % | max |
|---|---|---|---|
| core 0 (recorder) | 97 % | 100 | 100 |
| core 1 (planner) | 100 % | 100 | 100 |
| cores 2 and 3 (bridge) | 88 % / 85 % | 92 / 90 | 100 |
| planner pass (aim 0.05 s) | 1.34 s | 4.15 s | 8.70 s |
| picture lag at the recorder, overhead / side | 0.05 / 0.06 s | 0.08 / 0.09 | 6.5 (at start-up) |
| fix delay, picture to planner | 0.95 s | 1.66 s (the 90 % mark) | 5.48 s |
| temperature | 79.9 C | 80.8 | 82.3 |

<sub>pi_monitor.csv, 6,987 readings 2 s apart; camera.csv for the fix delay. Each planner reading is itself "95 of 100
passes in the last 2 s were at or under this"; the row gives the median, 95 % mark and maximum of those readings.</sub>

The planner's pass was about 27 times its aim all run, and above the robots' 1.5 s watchdog much of the time: the
watchdog cut **352 of 3,673 moves**, among them 76 of the 94 menu (roaming) moves. The soft temperature limit was
active in 3 readings; the clock was never throttled; 25 pictures a second were handled throughout. Heat-tracker row
and reading added (79.9 / 82.3 C, 103 min at 80 C or more; 13 Nov: 79.4 / 81.8 C).

## Conclusion

Conclusions 1-3 and 5-7 rest on measurements; where a step is my own reading it says so.

1. **This was the 13 Nov failure again in a new form.** On 13 Nov two robots were held and never looked at; on 4 Dec
   the ladder kept two robots turning on the spot for hours and held the third. The camera bridge saw the robots
   throughout, both times. Driving was 3.3 %, 7.1 % and 1.7 % of the run.
2. **Center's deadlock had three locks, and the self-rescue ladder set it up.** The ladder's rung d turns a robot on
   the spot exactly where it has "no room to turn"; the ninth such turn in 3 minutes put the tail over. Then: the robot allows only
   a reverse while tilted (reverse was outward); the Pi may raise the tilt stop only to 9 degrees (the hang was 11.3);
   and the Pi's own forward escape was refused by keep-outs it had just placed (round 1; later rounds not established).
   *Claude's reading:* the robot's rule assumes the nose is over the edge. The robot itself knows which end is low
   from its accelerometer, so the right rule is "the drive that lowers the low end's side is allowed", with no camera
   needed. The camera's inward direction agreed here, and was right.
3. **Left and Right could not be told apart because every identity tool in the ladder needs what two touching robots
   do not have.** The out-and-back is made only where no body can touch; a move that gains room does not exist next to
   another robot's shape; a turn on the spot does not move the middle the camera tracks; and shape exclusivity refuses
   a sighting that fits two shapes, with no tie-break. e22's own report named this ("the all-lost deadlock ... assign
   the sightings of one picture jointly", What's next 2) and the hung robot (What's next 3). Neither was built in e23,
   e24 or e24b, which were school fixes.
4. **The identity guard has a back door.** "Moved while parked" (e09 code) sets a pose from the camera with no
   identity check. It put Left on Right's body one second after the guard had refused that sighting. *Claude's
   reading:* this is the most dangerous finding. A robot that believes it stands 50 cm from where it is was kept from
   driving off the board only because its error shape left it no move.
5. **Three numbers grow without limit and each one froze robots.** (a) A robot that is "unsure" and gets no fix adds
   10 cm of doubt a second: Right's reached 213-468 cm on a 122 cm board, which made it an obstacle the whole board
   wide and stopped Center's creeps away from the edge (measured: 25 of the run's 29 reflex events stopped Center for a
   robot 80-105 cm away, 22 of them for Right). (b) A lost robot's error shape grows with every wiggle: Left's to 149 cm, Center's to
   250 cm. So each rescue step leaves less room for the next. (c) The ladder's wait is "derived" from the robot's own
   fix delay: Right, with the fewest fixes, waited 138 s between steps while the others waited 8 s (*inferred* from the
   constant spacing).
6. **The calibration roll skip is a firmware bug, not a room problem**: one floor reading in the look-around vetoes the
   roll the camera had cleared.
7. **Old firmware cost half the camera fixes, and the slow Pi is why.** The fixes were late because the planner's pass
   took 1.3 s; the old firmware then discarded the late ones. Flashing e22 firmware would accept more of them; it would
   not fix the tilt deadlock, the identity failures or the planner's speed.

## What's next: ranked fixes for the next build

| # | Fix | Evidence | Can the simulator produce it today? | Simulator case to add |
|---|---|---|---|---|
| 1 | **Close the back door:** "moved while parked" (and every other pose set) goes through the identity guard | Left set onto Right's body, 06:45:23 | Not found: no case carries a robot mid-run | Two robots 15 cm apart; one is lifted and put down 50 cm away while the other is slid 15 cm; pass: no robot's pose is set onto another body |
| 2 | **Joint assignment and a way apart for touching robots:** assign one picture's sightings to the robots together; when two shapes overlap, one robot at a time backs straight away along the line between them, slowly, watched by the camera (e22 What's next 2) | At least 1,218 "ambiguous" refusals; 13 min touching; 0 identity drives | Partly (wrong-names runs reach all-lost), not touching robots | Two robots touching, both lost, own poses 1 cm apart; pass: both named and driving in under 2 minutes |
| 3 | **Tilt recovery by the low end:** allow the drive that lifts the low end (from the robot's own pitch and roll); the Pi's raise follows the measured tilt, with no fixed 9-degree cap; recovery moves ignore keep-outs placed by this same tilt | 166 refused rounds; 11.3 against 9.0; replay | No: the simulator's hang always reads 6.5 degrees, under the cap, and it does not model which end is over | A robot tipped over an edge (a) nose out, (b) tail out, (c) corner out after a turn, at 6.5, 9.5 and 11.5 degrees; pass: level again in under 20 s in each |
| 4 | **No turn on the spot where a corner can reach the edge:** rung d near an edge becomes a straight move along the direction both the camera and the own pose call inward | The ninth turn in 3 minutes, at 8.6 cm, tipped Center | Yes with --trap and --edge-physics, but not as a pass / fail check | Robot 8 cm from an edge, unsure by 4 cm, ladder running for 5 minutes; pass: no corner over the edge |
| 5 | **Bound the three growing numbers:** doubt and error shapes clipped to the board and to what the robot's wheels could have covered; a standing robot's shape does not grow on a wiggle; the ladder's wait capped by the fleet's, not the robot's own, fix delay | Right 468 cm; Left 149 cm; 138 s waits | Partly: shapes grow in long runs; nothing checks them against the board | "The no room to turn corner": one robot lost for 2 hours beside a found one; pass: the found one keeps roaming and the lost one's shape never exceeds the board |
| 6 | **The planner's pass under the watchdog:** profile the pass on this run's state (three robots, two lost) and fix it; until then stretch the watchdog and heartbeat so a slow pass does not cut moves | 1.34 s median; 352 moves cut, 76 of 94 menu moves | Yes: MIRLT_PLAN_SLOWDOWN and --cam-delay | Replay at a 1.3 s pass and a 1-2 s fix delay with the old-firmware filter; pass: under 5 % of moves cut |
| 7 | **The revoked correction:** "the spot stayed while it drove" must check that the robot's wheels really turned | Right's true correction revoked at 07:55:14 | Not found | An identity drive whose follow-up move is refused by the robot; pass: the correction stands |
| 8 | **Calibration look:** a direction counts as blocked only on repeated readings (as obs_n does for drives), and the camera's clear room outvotes a single sensor | 3 of 3 rolls skipped | No (the free-roam simulator has phantom stops, not the calibration look) | A calibration on empty board with floor readings of 10-16 cm in 30-70 % of frames; pass: it rolls |
| 9 | **Flash the home robots with e22 firmware** (after 3 and 8 are in it) | 51-74 % of fixes refused as old | Yes: MIRLT_SIM_FW_FILTER=firmware against e21 | Covered by 6's case run with both filters |
| 10 | **Say why:** each skipped recovery try and each tick the ladder is not free logs its reason; the run's report weights by time | Rounds 2-166 and Right's waits could not be traced; "107 min" | - | - |

The ranking is Claude's: 1 first because it is the one that can drive a robot off the board; 2-5 are the three
failures Nick saw; 6 sits under all of them.

## Sweep 1: new tests that may now be needed

- The seven simulator cases in the table above.
- A bench test of the pitch sign: tip one Alvik nose-down and tail-down by hand for 5 s each and read pitch and ax.
  Conclusion 2 and fix 3 depend on it.
- A bench test of the hang: one robot with its tail over the plywood step at home; does a forward drive free it, and
  at what tilt.
- The planner's pass timed on the Pi with two robots lost (the Pi timing bench, with this run's state loaded).
- The calibration look replayed on these three raw logs with a "two readings in a row" rule: would all three have
  rolled.
- The identity log against the pictures for the whole run: how many of the 1,519 refusals refused the right robot.
- The "lifted" flag: three hand lifts with the robot logging, since it never fired here.
- The side camera on bare plywood at about (76, 82): what the bridge is tracking there.

## Sweep 2: possible inaccuracies

- **The pitch sign** (tail over, nose up) comes from a weak correlation in this run (r = -0.09 and -0.06) plus three
  sensors that agree. <sub>r is a correlation from -1 to +1; values this near 0 mean a faint link, here between
  speeding up forward and the accelerometer's x reading.</sub> If the bench test says the opposite, the nose was over,
  backing was right, and the Pi's heading for Center was about 180 degrees wrong: a different and worse fault.
- **The forward tries**: the cause is replayed for round 1 only. The run's heading is not logged; I used the robot's
  own (3.9 degrees). A sweep shows keep-outs would refuse every round at a heading under about -15 or over about 35
  degrees.
- **Board positions read off pictures** use my own straight-line fit of three robots (about 5 cm), so "about 50 cm"
  and "bare plywood at (76, 82)" carry that error.
- **Who was carried**: from the sensors, not from Nick. If the robots' names were swapped on the bodies this would be
  wrong; nothing suggests that.
- **The stage classes** use a 30 s gap to join ladder steps into a stretch (chosen; DOE: no, it only sorts rows, and
  the "wheels turning" and "driving" lines do not depend on it). Right's 138 s waits therefore count as held.
- **13 Nov "by rows"** has the same row-length bias as 4 Dec's; neither is a true share of time.
- **"About 18 % useful roaming"** is a sum of stretches, not a measured quantity.
- **Right's 138 s wait** is explained from the code and the constant spacing, not from a logged value.
- **The 10 cm/s doubt growth and the 9-degree cap** are chosen numbers in the code (the cap already carries "DOE:
  yes"). Should a DOE set them? The cap: no, replace it with the measured tilt (fix 3). The growth rate: no, derive it
  from each robot's own top speed and whether its wheels turned (fix 5).
- **Chosen numbers in the fixes**: "under 2 minutes", "under 20 s", "under 5 % of moves cut" are pass marks I picked
  for the simulator cases. A DOE is not the tool for a pass mark; they should come from what Nick will accept on the
  board (question 3).
- **Firmware refusal counts** include refusals for being too far, not only too old; the old firmware does not split
  them.

## Questions for Nick

**Substantive**

1. Which robot did you carry at 06:44, and which did you slide? The sensors say Left was carried. It decides how the
   "after the hand move" story is told, not the fixes.
2. Tilt recovery (fix 3): may a tilted robot drive forward when its own sensors say its tail is the low end, without
   waiting for the camera to agree? That needs a firmware change and a flash.
3. For two touching, lost robots (fix 2): is "one backs straight away slowly, the other stands, the camera watches" an
   acceptable move even though the backing robot's heading is not confirmed? It can cost a fall at an edge.
4. Fix 1 changes what happens when you move a robot by hand mid-run: its new place would need the same proof as any
   sighting (a short identity drive) before it is believed. Is a 10-20 s wait after a hand move acceptable?
5. Flash the home robots now with e22 firmware (more fixes accepted), or wait for the firmware with the tilt and
   calibration fixes so there is one flash?

**Other**

6. Is the home board always on the floor, as in these pictures? I counted an edge as a 2 cm step, not a table drop.
7. May run pictures cropped to the board go in the public repo, as the one added here? I left out the 06:44:15
   picture because you are in it.
8. The home lighting warnings at the start (overhead 22 grey levels, side camera found 2 of 3 robots): was anything
   different from 13 Nov (lamp, blinds, time of day)?

## Appendix A: scripts and how to reproduce

All take the unzipped run folder; run with `python3 -I`.

| Script | What it gives |
|---|---|
| `stages_chart.py RUN stages.png stages_table.md` | section 1's classes, table and chart |
| `belief_chart.py RUN belief_vs_camera.png` | section 3's chart |
| `center_tip_chart.py RUN center_tip.png` | section 2's chart |
| `tilt_episodes.py RUN 4.0` | every stretch a robot was over 4 degrees from level |
| `accel_sign.py RUN` | the pitch sign evidence |
| `forward_veto.py REPO RUN` | the keep-out replay of Center's forward tries (imports the repo's own constants; run without -I) |
| `calib_tof.py RUN` | the front sensor's readings during the calibration spins |
| `python3 tools/analysis/heat_tracker.py RUN --cooling="none (no cover)"` | the heat-tracker row |

## Appendix B: the detail behind the tables

- **Pitch sign.** At the hang: pitch -9.3, roll 5.5, ax -0.158 g (asin 0.158 = 9.1 degrees). Over the whole run,
  speeding up forward goes with ax below zero (Center r -0.09 over 22,213 rows, Left -0.06 over 6,671), which is the
  convention where a raised nose also reads ax below zero. Before the tip the three middle front zones read the floor
  at 10-16 cm on and off; after it they read a steady 21-27 cm.
- **Center's timeline** (run s): 1772 edge guard at (5.9, 47.8); 1777, 1788, 1807 "moved while parked" 7.1, 3.0,
  4.0 cm; 1856 edge guard again, then "CORRECTED ... 6.6 cm off"; 1928 a reverse creep that ended nearer the edge
  (from 14.2 to 9.7 cm; the creep took the bearing 135 degrees off the one to the middle); 1936-1950 three creeps cut
  by the reflex; 1952.2 the rescue turn; 1956.9 tilt stop; 2207.6 level (lifted).
- **Creeps near an edge.** 69 of the 225 creeps started within 20 cm of an edge went 90 degrees or more away from
  their own target bearing, while the screen said "toward the middle of the board".
- **The reflex and Right.** unc() adds 10 cm/s x the age of the last accepted fix for a robot that is neither lost nor
  counted as standing; a "pinned" robot (unsure at an edge) is then kept clear by that whole amount (pinned_extra).
  edge_judgement.csv: Right "unsure", unc 468 cm at 1812 s and 213 cm at 1890 s.
- **Right's hold.** zeros.csv: one full stop from 1759 s lasting 4,708 s, "unsure near an edge and no direction both
  the camera and its own pose call inward".
- **The ladder's rungs** (rescue.csv): Left d 880, b 3, a 2; Center d 1,189, b 50; Right d 43, b 10.
- **Battery**: 97 / 95 / 96 % at the roam's start, 38 / 35 / 36 % at the end.
- **Moves**: 3,673 sent, 3,124 done, 352 cut by the watchdog, 166 refused for tilt, 21 front stops, 8 edge stops.
