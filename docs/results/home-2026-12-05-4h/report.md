# Home, 5 Dec 13:54-17:54: the 4-hour run on e26d (three robots, firmware 2026-12-04e25)

**Measured** means read from the logs or pictures. **Inferred** means worked out from the logs plus the code, and is
marked. ***Claude's reading*** is my own conclusion, marked; nobody on the team has checked it.

## Headline numbers for Report 12

1. "Over the four hours the robots were driving about 37 % of the time. The old code got 19 %, but this morning's
   20-minute run got 60 %." (stages_table.md: 18.6 -> 59.6 -> 37.3 %)
2. "Almost a third of all robot-time, a robot was hung on the edge: three hangs, about 3 hours 50 minutes added up."
   (raw.csv, tilt over 4 deg for 0.3 s or more: 13,911 of 43,200 robot-seconds)
3. "With one robot roaming, the planner took about a tenth of a second a pass. With two it took over two seconds, so
   the camera fixes reached it late." (pi_monitor.csv: 0.11 s against 2.3 s; camera.csv: 1.3-1.6 s median delay in
   the first 45 min)
4. "Center thought it was a metre and a half away, off the board. The camera had it at the left edge the whole time;
   its wheels spun about 1.4 m while it stayed put." (motion.csv against bridge/track.csv: 156 cm apart; raw.csv:
   137 cm of wheel turning)
5. "After I put Center back at 15:37 it was found in 20 seconds, then drove over 90 % of the time for the last two
   hours." (events.csv; stages_table.md hours 3-4: 96.7 % and 91.2 %)
6. "Right's last hang lasted two hours, and the software sent it one move in that whole time. So the 'never stand
   still' rule broke." (moves.csv: 1 move, 7,229 s)
7. "No falls, no robot hit another robot, and none of the 363 edge checks thought the edge was more than 10 cm closer
   than it really was." (raw.csv, events.csv, edge_judgement.csv)

## Premise

- **Setup.** Run 20261205-134837-freeroam. Pi on main 34528d0 (e26d). All three robots on firmware 2026-12-04e25,
  power-cycled while flat. Board: 4 x 4 ft plywood on the floor, so an edge is a step, not a drop. L1 calibrated all
  three ("3 of 3").
- **Compared with** this morning's 20-minute run (e26, two robots roaming, Center kept out) and the 4 Dec night (e25
  Pi, old firmware, 3 robots, 4 h).
- **Read only.** Nothing was run on robots, the Pi or the cameras.
- **Clock.** Run time 0 is the screen's 0.0 s, **13:53:55.7**, so Nick's status times line up. The first roaming row
  is 3.1 s later.

## Data

### 1. Stages and the planner

![stages](../../screenshots/2026-12-05/home1205-4h-problem-chart-stages-4h.png)

Each strip is one robot over 4 hours, coloured by what it was doing. The black bars are hangs. Underneath are the
planner's pass time and how late camera fixes reached it.

| Share of robot-time | night, 4 h | morning, 20 min | **this run, 4 h** | first 20 min | hour 1 | hour 2 | hour 3 | hour 4 |
|---|---|---|---|---|---|---|---|---|
| driving | 12.6 % | 56.6 % | **28.9 %** | 37.8 % | 38.8 % | 12.0 % | 33.8 % | 31.0 % |
| driving + creeping | 18.6 % | 59.6 % | **37.3 %** | 41.7 % | 43.5 % | 20.6 % | 45.1 % | 40.0 % |
| self-rescue (includes hangs) | 21.9 % | 22.7 % | **44.6 %** | 22.7 % | 31.7 % | 66.2 % | 37.3 % | 43.1 % |

<sub>stages_chart.py v3, with the classes unchanged since v1. Per-robot rows are in `stages_table.md`. In hours 3-4:
Center 91-97 %, Left 29-39 % (almost all creeps), Right 0 %.</sub>

![planner](../../screenshots/2026-12-05/home1205-4h-problem-chart-planner-vs-roaming-robots.png)

Each dot is two minutes of the run. The planner's pass time jumps about twentyfold when a second robot is roaming.

| Robots roaming | none | one | two | three |
|---|---|---|---|---|
| Planner pass (median of each 2-minute window) | 0.045 s | 0.11 s | **2.3 s** | 3.4 s |

<sub>"Median" = the middle value. pi_monitor.csv, 120 windows.</sub>

- **0-45 min (Left and Right roaming):** passes of 2.5 s. Fixes reached the planner a median 1.3-1.6 s late
  (camera.csv). The late-fix rule slowed robots 206 times, median delay 2.38 s; this is when Right dropped to 35 % at
  1,878 s. Watchdog cuts: 11 in the run, all before 2,210 s.
- **45-104 min (nobody roaming):** passes of 0.05 s.
- **After the hand moves (two roaming):** slow again.
- **Last 2 hours (Center alone roaming):** passes of 0.1-0.6 s.

### 2. The three hangs

![hangs](../../screenshots/2026-12-05/home1205-4h-problem-chart-hangs-belief-vs-camera.png)

Each panel compares how far the run believed the robot was from the nearest side (dashed) with what the camera saw
(black). Grey is the gap between the two; the shading is when the robot was tilted.

![pictures](../../screenshots/2026-12-05/home1205-4h-problem-overhead-center-and-right-hung-at-the-left-side.jpg)

Left picture, 15:13: Center hung over the left side. Right picture, 16:03: Right hung over the left side.

| Hang | When (run s) | Where (camera) | Belief against camera just before | How it started |
|---|---|---|---|---|
| **Center** | 509-6,211 (95 min) | (9, 95), left side | 14.7-22 cm apart during the drive in, 450-456 s | It drove 30 cm blind to the side while its camera sighting was refused ("not its sighting", "camera disagrees ... not believed"). Then a creep that first turned it -89 deg on the spot, 8.8 cm from the side, tipped it |
| **Right** | 5,230-6,209 (16 min) | (21, 0), bottom side | under 2 cm | Frozen by lost Center (section 4), its only moves were 2 cm out-and-back rescue steps. They walked its middle from 10 cm to -0.5 cm from the side over 8 min, then it tipped |
| **Right** | 7,174-end (2 h 0 min) | (7, 71), left side | 15-24 cm | A drive on a wrong own position, the camera held back again. Then two "search turns" on the spot, sent from where it believed it was (22 cm from the side), tipped it sideways |

**Why "no safe way out" held** (measured, with sensor reasoning inferred):

- **Center, 509-4,011 s.** Pitch -12 deg, bottom range 16 cm (normally 7.8), top range 122-191 cm: nose up, tail low,
  so the pitch-sign setting (-1) agreed. The run chose the right direction, forward, 330 times. All 1,564 forward-type
  tries were **refused in 0.0-0.6 s by Center's own edge guard** ("plywood edge ... line/bottom"). *Inferred:* a raised
  nose lifts the bottom range above its 11 cm drop limit and the line sensors off the wood, so the guard sees a drop
  ahead. Reversing was correctly skipped because it ends nearer the side. The forward drive was **refused, not failed**.
- **Center, 4,012-6,211 s.** A pivot slid it 5.6 cm further off; the tilt went to 7.7 deg with the line sensors back on
  the floor. The Pi then started 1,002 forward drives and stopped each at once ("bubble too big: eases to a stop"). The
  wheels still turned 137 cm in total while the camera saw it move under 8 cm. Its believed spot walked off the board.
- **Right, bottom side.** Pitch -15 deg, bottom range 22 cm: tail low again. Of the 590 rounds that chose the forward
  drive, 477 were stopped by the reflex because of **Center's lost bubble** (the real Center was 90+ cm away); 111 were
  sent and refused by Right's own edge guard in 0.2 s; 0 ran.
- **Right, left side.** Roll 10 deg, pitch 3-4 deg: its side was low. The low-end drive needs pitch to carry half the
  tilt (a chosen threshold); here pitch carried 24-45 %, so it was skipped. Every other try was skipped as "heading
  unknown since a correction (a hand may have turned it)". 2,911 rounds and one move in 2 hours. The never-still creep
  is switched off while a robot is tilted (HANG_GROW).

### 3. Edge passes

![map](../../screenshots/2026-12-05/home1205-4h-problem-chart-map-hangs-and-lost-center.png)

Where each robot drove (by camera), where each one hung, and Center's believed path heading off the board while it
was lost.

36 stretches with a robot's middle under 6.7 cm (half its diagonal) from a side; 33 belong to a hang. The other three:
Center at 11,710 s (6.5 cm, belief-camera gap 3.7 cm); Right at 4,759 s and 4,801 s (6.4 cm, the start of its
out-and-back walk). All three hangs were on the x = 0 and y = 0 sides.

### 4. Lost Center, its bubble, and the reflex

- **Center was lost for 2,257 s (15.7 %).** Its believed spot moved (28, 102) -> (88, 129) -> (137, 151) -> (145, 155);
  the bubble grew 15 -> 67 -> 95 -> 97 cm. The camera kept it inside x -0.7 to 7.2 cm, y 86-95 the whole time; its
  sighting was held back as "outside its own error shape (156 cm off) with no motion to prove it". At Nick's 100-minute
  check, "top-right corner, off the board" was the belief only.
- **The reflex.** 1,063 of the reflex's 1,082 rows (98 %) came in 15:01-15:37, all Left or Right reacting to Center.
  The closest real distance in those rows was a median 144 cm (minimum 66 cm), so they were phantom. Up to 6,000 s:
  1,822 trophy breaks and 803 re-plans. Neither Left nor Right made a single roaming move in that 36-minute window.
- **Lost episodes.** lost.csv: 29 episodes (325 s); the jump when seen again was a median 1.8 cm, at most 24.6 cm; 28 of
  29 inside the bubble.

### 5. Hand moves (found in the data)

| | Center | Right |
|---|---|---|
| Lifted | 15:37:27 (6,211.5 s), "line sensors left the floor 0.2 s" | 15:37:29 (6,212.9 s), 0.3 s |
| From -> to (camera) | (5, 87) -> (24, 87) | (22, 0) -> (18, 25) |
| Found again | 20 s ("CORRECTED", 139 cm) | 13 s (identity out-and-back, 29 cm) |
| After | Roaming from 6,236 s; 93-99 % driving for 2 h 10 min | Creeps, then roaming 6,600-7,150 s (72 %); hung again at 7,174 s |

Recognition worked: on the night run, Right sat unrecognised for 593 s after being moved. Recovery held for Center but
not for Right.

### 6. The camera object at (80, 32)

"camera-3", 23 cm2, confirmed by the brick watch at 13:53:56 and kept out with a 4.6 cm radius; six more appeared in
the first 38 s. No robot was within 29 cm of the spot, and in the 13:54:10 overhead picture there is nothing there.

![object](../../screenshots/2026-12-05/home1205-4h-problem-overhead-camera-object-80-32-nothing-there.jpg)

Board spots marked on the 13:54:10 picture; nothing is visible at (80, 32).

Left's camera track drove through it at 2,835 s and cleared it; all seven were cleared by robots driving through them.
*Inferred:* false objects from the brick watch's floor memory in poor light (robots 8 grey levels from the board; fine
is 30), taken while the robots stood on their start spots: four of the seven lie 10-14 cm from a start spot or where a
robot had stood 8-25 s earlier. e26d's obstacle reading did what it was built to do; the input was false.

### 7. Other rules and measures

- **Drop-mark rule (e25b): held.** 1,670 drops felt, all with the heading unconfirmed, 0 mapped; 96.0 % of the board
  proven (the rest is the grid haircut). Phantom edges: 0 of 363 checks more than 10 cm too near.
- **e26d.** Parked keep-out: not triggered. Link heartbeats from the start: 0 cuts at the start, but 11 later during
  2-8.7 s passes (*inferred:* longer than the link's 3 s grace). Open zeros at the end: written (45 s). Bad level: not
  triggered.
- **Left's heading doubt.** From 14:53 (3,603 s) Left's heading was in doubt and the check never ran: 0 roaming moves
  for 3 hours, 1,927 creeps, 4,704 s in "hazard: 3 moves failed here" stops. *Claude's reading:* the heading check only
  starts from "idle, no hold", and the hazard stops and the creep loop kept it from getting there.
- **Dead reckoning** (blind_reckoning.py v3, hangs left out), error against the camera:

  | Driven blind | median | 99 % |
  |---|---|---|
  | 5-10 cm | 1.3 cm | 5.4 cm |
  | 20-30 cm | 2.3 cm | 8.9 cm |
  | 60-80 cm | 5.0 cm | 18.6 cm |

  <sub>"99 %" = 99 of 100 samples are at or under it. Nearby start points overlap, so the samples aren't independent.</sub>

  The same as the morning and the night. The real failure was the 137 cm of wheels spinning in place, which dead
  reckoning can't see.

  ![dead reckoning](../../screenshots/2026-12-05/home1205-4h-feature-chart-dead-reckoning.png)

  Each line is how far a robot's wheel-and-gyro position drifted from the camera's, by distance driven blind; grey is
  the night's 99 % mark.

- **Battery:** 98 % at the start; ending Left 36 %, Center 27 %, Right 34 %.
- **Heat:** 78.9 C median, 81.3 C max, 7 min at 80 C or more, never throttled (heat-tracker row added).

### 8. Comparison

| | night (4 h, e25, old fw) | morning (20 min, e26) | **this run (4 h, e26d)** | this run, first 20 min |
|---|---|---|---|---|
| Driving + creeping | 18.6 % | 59.6 % | **37.3 %** | 41.7 % |
| Speed when moving, median | 1.59 cm/s | 7.9 cm/s | 3.5 (Center 8.0; Left, Right mostly creeps 3.0-3.4) | 4.4 cm/s |
| Picture to planner, median | 1.61 s | 0.79 s | 0.52 s (1.3-1.6 s in the first 45 min) | 1.60 s |
| Fixes refused by robots | 80-83 % | 0.5 / 4.3 % | 1.0-1.7 % | 8.7-13.6 % (mostly "too old") |
| Watchdog cuts | 75 (2.3 %) | 2 (0.4 %) | 11 of 7,372 (0.15 %) | 7 (1.4 %) |
| Planner, slowest pass per reading, median | 2.46 s | 1.59 s | 0.56 s | 2.85 s |
| Biggest stoppage | no curve fits, 33.6 % | stuck at parked Center, 19.6 % | **hangs, 32.2 %** | Center's hang |
| Falls / hangs | 0 / 2 (42 min) | 0 / 0 | **0 / 3 (3 h 52 min)** | 0 / 1 |
| Robot-robot contacts | 3 jolts with a robot near | 0 | 0 | 0 |
| Identity: ambiguous; position set onto another robot | 2; 0 of 335 | 0; 0 | 2; 0 of 27 | - |

## Conclusion

1. **The run degraded because of chains, not one fault** (measured spans; *Claude's reading* on the links): two roaming
   robots saturated the planner and made fixes 2+ s late; wrong own positions with the camera held back put Center at
   the side, and a turn there hung it; the hung robot's forward escape was blocked by its own edge guard; its spinning
   wheels sent its belief off the board, and its giant bubble froze Left and Right; frozen Right's out-and-backs walked
   it off the bottom; after the hand moves, a wrong position plus a turn on the spot hung Right sideways, where the Pi
   had no allowed move for 2 hours. Separately, Left's heading check never ran for 3 hours.
2. **What worked** (measured): Center's two hours after the hand move at 8 cm/s; recognising the hand moves (13-20 s);
   no phantom edges; the drop-mark rule; no contacts; no falls; 3 of 3 calibrated.

| Causes by robot-time lost (*Claude's ranking*; spans measured) | Robot-seconds |
|---|---|
| 1. Left's heading never re-checked: 0 roaming moves after 3,593 s | about 10,800 (2,171 overlaps #4) |
| 2. Right's side hang: no allowed move | 7,229 |
| 3. Center's hang: own edge guard refusing the raised nose, then slipping wheels | 5,702 |
| 4. Lost Center's bubble freezing Left and Right | about 3,360 not counted elsewhere |
| 5. Right's bottom hang | 979 |
| 6. Planner saturation (2.5 s passes, 206 slow-downs, 11 cuts) | upstream of #3 and #5; not priced |

By safety (*Claude's ranking*): (1) a wrong own position kept while the camera's right one was refused near a side
(2 of 3 hangs; the night's N3 again); (2) rescue out-and-backs and turns on the spot sent close to a side; (3) wheel
slip not caught; (4) the tilt escape's correct direction refused by the robot's own edge guard; (5) a side-low hang
with no allowed move (never-still broken).

## What this means for the next build (***Claude's reading***)

- **The usable-area audit's quick fixes.** The outer-limit bug bit here: an identity out-and-back was sent at 6,219 s
  from a believed spot 2.8 cm from the bottom side, and Center wiggled from a believed (145, 155). Fix it first. The
  grid haircut neither caused nor prevented these hangs (all on the x = 0 and y = 0 sides).
- **e27** (one margin, about 3 cm larger): fine to merge, but it wouldn't have stopped these hangs: two came from
  beliefs 15-22 cm inside the edge, one from rescue steps that don't use the margin.
- **Build e28** (after the quick fixes):
  1. Near a side, plan with the worse of the belief and the camera ("the evidence wins").
  2. Rescue out-and-backs and turns never end nearer a side within the margin.
  3. Catch slip: wheels turning while the camera sees no motion; a robot the camera sees isn't lost to the others.
  4. The tilt escape may pass the robot's own front edge guard while the tilt says tail low (firmware).
  5. A side-low hang gets small tries instead of nothing.
  6. The heading check runs through hazard stops.
  7. Profile the planner with two robots roaming.

## Sweep 1: new tests that may now be needed

- Simulator: a robot tilted tail-low at a step with its front edge guard reading a drop. Pass: it drives off forward.
- Simulator: a side-low hang (roll 10 deg). Pass: at least one small try every pause; never a 2-hour stand.
- Simulator: a hung robot whose wheels spin while the camera sees it still. Pass: slip flagged, bubble capped by the
  camera, the others keep roaming.
- Simulator: out-and-backs 10 cm from a side. Pass: its middle never gets nearer the side.
- Simulator: a wrong own position 20 cm inside a side, camera correct, identity guard holding. Pass: no drive or turn
  toward the side.
- Unit: `ray_room` and the invariant check against the real board, not board + 20 cm.
- Simulator: heading doubt plus repeated hazard stops. Pass: the heading check runs within a bounded time.
- Pi: profile the planner with 1 against 2 roaming robots.
- Brick watch: dim light with robots leaving their start spots. Pass: no false objects.

## Sweep 2: possible inaccuracies

- Hang tilt limit (4 deg for 0.3 s): reused, chosen. DOE: no, it only finds stretches.
- Tail low against nose low is inferred from the range readings plus the -1 pitch sign (bench-checked this morning on
  all three robots).
- The 137 cm of wheel turning uses the night's 0.02976 cm per degree, not re-measured.
- The camera's x near the left side may carry the lights tracker's about 5 cm edge bias.
- Planner against robots roaming is correlation over 2-minute windows; only 4 windows had three robots roaming. The
  cause (pairwise reservations) is inferred, not profiled.
- The robot-time ranking counts "no roaming move" as lost, though Left still crept. Overlaps are estimated.
- Camera objects as shadows or uncovered floor: inferred from one 640 x 480 picture, 14 s later.
- Chosen numbers this run touched: TILT_PITCH_SHARE 0.5 decided Right's 2-hour skip (DOE: yes, the tilt-recovery DOE);
  the edge guard's 11 cm bottom-range drop limit refused the raised nose (DOE: yes, a bench tilt at known angles); the
  link's 3 s grace ALIVE_S (DOE: no, derive from measured passes); the stage classes' 30 s gap (DOE: no).

## Questions for Nick

**Substantive**

1. Right sat sideways on the left side for 2 hours with no move allowed. When nothing is "safe", should it (a) keep
   making small tries anyway ("it's okay if they fall"; the edge here is a step) (recommended), (b) hold and ask, or
   (c) something else?
2. Center and Right both had the right escape refused by their own edge guard, because a raised nose looks like a drop.
   May the tilt escape pass that guard while the tilt says tail low? It's a firmware safety rule, so asking first.
3. Near a side, should the run plan with whichever of its belief and the camera puts the robot nearer the edge? Twice
   this run the camera was right and was refused.
4. Is it OK to put the audit's quick fixes and e27 on main before the next run?

**Other**

5. Between 14:15 and 14:37 Left logged nine jolts of 0.2-0.5 g while standing, with no robot within 55 cm. Was anyone
   near the board?
6. At the start, was there anything on the board around (80, 32), or was the light low?
7. Did you see Right hung on the left side from 15:53 to the end?
8. At 15:37, did you put Center about 20 cm in from the left side and Right about 25 cm up from the bottom?

## Appendix A: scripts

All take the unzipped run folder and run with `python3 -I`. RUN = 20261205-134837-freeroam, NIGHT =
20261204-191242-freeroam, MORNING = 20261205-113832-freeroam.

| Script (docs/results/home-2026-12-05-4h/) | Gives |
|---|---|
| `stages_chart.py NIGHT MORNING RUN out.png stages_table.md` (v3) | Sections 1 and 8 |
| `fourh_metrics.py RUN` (v1) | Sections 2-5 |
| `fourh_charts.py RUN outdir` (v1) | The planner, hangs and map charts |
| `blind_reckoning.py RUN out.png 1796496835.67 Center:460-6260,Right:5150-6260,Right:7140-14500` (v3) | Dead reckoning |
| `../home-2026-12-05-e26/run_metrics.py REPO RUN [1200]` | Speeds, fix ages, refusals, watchdog, zeros |
| `../home-2026-12-04-night/tilt_episodes.py RUN 4.0 1796496835.67` | The hang list |
| `python3 tools/analysis/heat_tracker.py RUN --cooling="none (no cover)"` | The heat row |

## Appendix B: timeline (run s / local time)

- 0 (13:53:56): seven false camera objects kept out.
- 450-456 (14:01): Center drives 30 cm blind to the left side.
- 509 (14:02:25): Center hung.
- 1,876 (14:25): Right slowed to 35 % (fix 2.16 s late).
- 2,700 (14:39): the planner speeds up (one robot roaming).
- 3,593 (14:53): Left's last roaming move.
- 4,012 (15:00:48): Center slides further.
- 4,040-6,211: Center lost; 1,063 phantom reflex reactions.
- 4,740-5,230 (15:13-15:21): Right walks off the bottom; hung at 5,230.
- 6,211-6,213 (15:37:27-29): hand moves.
- 7,174 (15:53:29): Right hung on the left side until 14,403 (17:54).
