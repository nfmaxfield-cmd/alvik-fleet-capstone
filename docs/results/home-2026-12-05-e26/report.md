# Home, 5 Dec 11:42-12:02: the first real run of e26 (20 min, firmware 2026-12-04e25)

**Measured** = read from the logs or pictures. **Inferred** = worked out from the logs plus the code, marked.
**Claude's reading** = my own conclusion, marked; nobody on the team has checked it.

## Headline numbers for Report 12

Said the way I'd say them out loud. "Before" is the first 20 minutes of the 4 Dec night run (old code, old firmware),
so both sides are 20 minutes long.

1. "Before, the robots were actually driving about 14 % of the time. Today the two robots that ran were driving about
   60 % of the time." (stages_table.md: 13.7 % -> 59.6 %, driving + creeping, motion.csv)
2. "When they did move, they used to crawl at about 1.6 cm a second. Now it's about 7.9, so roughly five times faster."
   (raw.csv wheel speed, median while moving: 1.65 -> 7.91 cm/s; the overhead camera agrees, 7.3-7.6 cm/s)
3. "The robots used to throw away almost 4 out of 5 camera fixes we sent them. Today they threw away 1 to 4 out of a
   hundred." (follow.csv: 77.5-77.9 % -> 0.5 % Left, 4.3 % Right)
4. "The safety timer used to cut off 8 % of moves. Today it cut off 2 out of 498, and both were in the first two
   seconds." (moves.csv: 18 of 221 -> 2 of 498)
5. "The planner's slowest step went from about 4.5 seconds to about 1.6, but we predicted half a second, so the Pi is
   still what's holding us back." (pi_monitor.csv, slowest pass per 2 s reading, median: 4.47 -> 1.59 s; predicted 0.51 s)
6. "After we reset the saved map, the robots' idea of where the edge is matched the real board. Before, 83 % of the
   edge checks thought the edge was more than 10 cm closer than it was. Today that was zero." (edge_judgement.csv,
   whole night: 529 of 640; today 0 of 56)
7. "The longest a free robot just sat there went from over a minute to about 10 seconds." (motion.csv, longest stand
   of a robot that wasn't stuck: 68.3 -> 10.1 s)
8. "No falls and no tilts. But one robot never joined because of a bad calibration reading, and another one got stuck
   against it for almost 8 minutes." (raw.csv: 0 tilt stretches over 4 deg; events.csv 725-1189 s)

## Premise

Pi code main 3f31a52 (e26, its audit, e26b, e26c). All three home robots flashed to 2026-12-04e25 today, tilt bench
check passed, the home site's saved drop map reset (`ws-reset`), nobody touched a robot. Home board: 4 x 4 ft plywood
on the floor (an edge is a step, not a drop). The Pi's dry run earlier: planner loop median 229 ms, 95 % 753 ms;
timing bench: Pi factor 3.8, e26 planner core 37 % busy.

Compared with (a) the 4 Dec night on e25 code and old firmware (`docs/results/home-2026-12-04-night/report.md`),
whole and cut to its first 20 minutes, on the same stage classes; and (b) e26's simulator predictions (build report and
audit): driving 52-61 %, about 5 cm/s, refusals 17 % (old firmware) / 3 % (new), 0 watchdog cuts, longest stand about
8 s, no falls or contacts.

Data: the run folder of release freeroam-20261205-113832-freeroam. Nothing was run on robots, the Pi or the cameras.
**Clock:** run time 0 is the first roaming row, **11:42:44.7** local. Every "s" is run time.

## Data

### 1. Stages: what each robot was doing

![stages](../../screenshots/2026-12-05/home1205-problem-chart-stages-night-vs-e26.png)

Each strip is one robot over 20 minutes, coloured by what it was doing (the night's first 20 minutes on top, today
below); the bottom panel is the planner's slowest pass in each 2-second reading.

| share of robot-time | night, 4 h | night, first 20 min | **today** (2 robots that roamed) | today, first 12 min (before Right stuck) | e26 simulator |
|---|---|---|---|---|---|
| driving (roaming moves) | 12.6 % | 9.4 % | **56.6 %** | 65.2 % | - |
| creeping (never-still moves) | 6.0 % | 4.3 % | 3.1 % | 4.6 % | - |
| **driving + creeping** | **18.6 %** | **13.7 %** | **59.6 %** | **69.7 %** | **52-61 %** |
| turning on the spot | 9.9 % | 13.2 % | 3.8 % | 5.4 % | 23.7 % |
| self-rescue | 21.9 % | 14.8 % | 22.7 % (Right stuck) | 6.4 % | - |
| held | 15.2 % | 16.6 % | 1.0 % | 0.6 % | 2.9 % |
| idle | 34.4 % | 41.7 % | 12.8 % | 17.9 % | 9.1 % |

<sub>stages_chart.py v2 (the night report's classes, unchanged); per robot in `stages_table.md`. With Center counted
as a robot standing all run, today's driving + creeping is 39.8 %. Left alone: 73.6 %; Right: 45.7 %.</sub>

### 2. Speed, fixes and the watchdog

| | night, first 20 min | **today** | e26 prediction |
|---|---|---|---|
| Speed when moving, median / 90 % (own wheels, true units) | 1.65 / 1.81 cm/s | **7.91 / 9.01 cm/s** | about 5 cm/s |
| Fix age when forwarded, median / 99 % | e25 sent the oldest: 4.4 / 8.2 s | **0.24-0.25 / 0.50-0.65 s** (the newest) | 0.4 / 0.9 s |
| Picture to planner (camera.csv), median | 2.36 s | 0.79 s | - |
| Fixes refused by the robots | 77.5-77.9 % | **0.5 % Left, 4.3 % Right** (Right: 51 of 65 "too far") | 17 % old fw / 3 % new fw |
| Moves cut by the robots' watchdog | 18 of 221 (8.1 %) | **2 of 498 (0.4 %)**, at 0.0 and 1.3 s | 0 |

<sub>run_metrics.py. Speed from raw.csv's v_cms through tools/raw_units.py; the overhead camera gives 7.3-7.6 cm/s
over 1 s windows. Fix age = the Pi's clock when the fix was sent minus the picture's time.</sub>

The two cuts came at the very start, while the first planner pass took 5.4 s (pi_monitor.csv, the 7 s reading).
*Inferred:* the link process only sends heartbeats while the planner has stamped a pass in the last 3 s, so the first
long pass left the robots unheard. After that: 0 cuts, through passes of up to 3.4 s.

### 3. The planner loop on the real Pi

| Planner pass (pi_monitor.csv, every 2 s) | night, first 20 min | today, first 12 min | today, after 725 s | today, all | Predicted |
|---|---|---|---|---|---|
| median pass in a reading | 4.47 s | 0.85 s | 1.68 s | **1.52 s** | dry run 0.23 s |
| slowest pass in a reading, median / 95 % | 4.47 / 6.46 s | 1.33 / 2.73 s | 1.68 / 2.34 s | **1.59 / 2.59 s** | 0.51 s (simulator) |
| readings with the slowest pass over 1.5 s | - | 44 % | 72 % | 55 % | - |
| planner process CPU (cpu.csv), median | - | - | - | **99 % of its core** | 37 % (bench) |

Cores 0 and 1 sat at 100 % (recorder plus frame saver; planner); the camera bridge's two cores at 86-89 %. The pass
roughly doubled once Right was stuck; the controller counted 71,462 edge refusals and 39,782 invariant refusals of
candidate pieces (state.json). *Claude's reading:* the planner core is saturated on the real Pi with real cameras and
robots. The dry run (simulated camera) and the bench under-predict it 3-6 times, and a robot that cannot move makes it
worse, because every tick searches for it again.

### 4. Stoppage, ranked by time lost

| Why a roaming robot's speed was zero (zeros.csv + motion.csv), of 2,379 robot-s | today | night, first 20 min (3 robots, 3,568 robot-s) |
|---|---|---|
| **Right stuck at parked Center** (still open at the end: zeros.csv never wrote it) | **467 s (19.6 %)** | - |
| no curve fits from a stand | 275 s (11.6 %), 42 times | 1,059 s (29.7 %) |
| "unexplained" (the logger has no reason) | 71 s (3.0 %), 39 times | 1,372 s (38.4 %) |
| self-rescue steps | 43 s | 160 s |
| trophy breaks: "unsure near an edge and no direction both call inward" | 31 s (11 stops) | 63 s |
| halts (off plan, stuck) | 12 s | 15 s |
| creeps "the run cannot tell whether it is clear of the edge" | 3 s | 281 s |
| **all speed-zero time** | **925 s (38.9 %); 459 s (19.3 %) without the stuck stretch** | 3,108 s (87.1 %) |

<sub>run_metrics.py. "Open at the end" = from Right's last translating row to the end. zero_watch only writes a
stretch when it closes, and the run's end never closes it (freeroam_core.zero_watch / close_zero).</sub>

### 5. Center's exit, and Right's stuck loop

![map](../../screenshots/2026-12-05/home1205-problem-chart-map-parked-center-and-edge-pass.png)

Where Left and Right drove, where Center stood all run, and where Right's front sensor kept finding it.

![terminal](../../screenshots/2026-12-05/home1205-problem-terminal-center-calibration-tilted-88deg-kept-out.png)

The start's own lines: Center's calibration stopped after 3 s, L1 still says PASS, Center is kept out.

**Center never joined the roam (measured).** In L1 its calibration ended after 2,968 ms with
`stopped:tilted 88.7 deg` (113832-L0/runend.csv). Its own sensors at that moment: roll 0.45, pitch 2.17 deg,
-0.977 g down, line sensors on the floor, wheels never turned (raw.csv, 112 rows). The camera had it 0.4 cm from where
it started, so it was standing level. It was kept out, "parked where it is" at (89.2, 39.9), and was never in the free
roam: the bridge followed Left and Right only, and the stop at the end went to Left and Right.

*Inferred, how:* the firmware's tilt stop measures against a level taken once per power-on, at the first compass
check (`calibrateYawSign` -> `tilt::level()`, motion.h). Center's run number was BB00-4 (three runs earlier on this
power-on) and its compass sign was already set (-1; Left's and Right's were 0 and came out +1). So its level came from
an earlier run on this power-on, and it is off by about 89 degrees, as if Center was on its side when that run started.
Which earlier run is not in this folder.

**Right's stuck loop (measured).** From 725 s (11:54:50) to the end, 464 s, Right stood at about (75.8, 35.2) with
parked Center 14 cm away, centre to centre. Bodies are 9.5 cm, so the gap was about 4-5 cm; its front sensor read
5.3-5.7 cm. It made 154 moves in that time: every creep, rescue step, rescue turn and menu move failed "obstacle 5.5 cm
ahead" in 0.0 s, even the ones that turned away first. Every back-off (133) was refused by the Pi: "a back off toward
an edge on a pose its own move has not confirmed (it is stuck)". The back-off would have ended about 2 cm nearer the
y = 0 side, from 35 cm away. Its pictures (below) show it nose to Center.

![pictures](../../screenshots/2026-12-05/home1205-problem-overhead-right-against-parked-center-and-left-at-edge.png)

Left: Right stuck at parked Center at 11:56:31. Right: Left at the bottom (y = 0) side at 11:52:05.

**Why nothing planned around Center** (measured from the bridge, inferred from the code): the camera bridge saw it.
At 11:42:33 its brick watch confirmed two "new objects" at (86.0, 36.3) and (92.4, 40.8), 13 and 20 cm2, the two halves
of Center (bridge.txt). The free roam never kept them out: there is no "camera object" event and no keep-out. The
bridge sends `{"type": "obstacle", "points": [...]}` (brickwatch.py), and freeroam.py only takes an obstacle that has a
`"center"` key. And a robot the ladder kept out is not handed to the free roam as an obstacle at all.

*Claude's reading:* three separate gaps lined up: a stale level on one robot, no keep-out for a robot left parked on
the board, and an all-or-nothing back-off rule ("nearer an edge" at all, not "too near"). Fixing any one of them would
have avoided the 464 s.

### 6. Safety: falls, tilts, contacts and edges

| | night, 4 h | night, first 20 min | today |
|---|---|---|---|
| Falls / hangs (tilt over 4 deg for 0.3 s; tilt_episodes.py) | 0 / 2 | 0 / 0 | **0 / 0** |
| Tilt stops, drops felt | 18, 8 | - | **0, 0** |
| Front stops (events.csv) | 11 | - | 153: Right 148, all at Center; Left 5 |
| Jolts (accelerometer) | 10 | - | 7 (6 Left), all "while standing, nobody moving", none within 42 cm of another robot |
| Closest centres: Left-Right / to parked Center | - | - | 17.8 cm / Left 9.7 cm, Right 12.5 cm |
| Robot's middle to a side: closest (overhead camera) | - | 15.1 cm | **Left 4.7 cm** (side camera 3.0), Right 12.1 cm |

**Edge behaviour.** The edge rule keeps a robot's middle 12.7 cm in along a path. Left's middle was under that in
2.0 % of its overhead sightings, and under 6.7 cm (half its diagonal) in 0.47 %, all in one pass: 546-556 s, at about
9 cm/s along the y = 0 side, ending 4.7 cm in at (46, 5). Just before, its own position was about 20 cm off and its
heading 29-60 deg off (events 549.1-552.3 s: "off plan: heading re-set", "lost: the camera's spot jumped 20 cm",
"would break the edge rule"), while the identity guard held back the camera's re-seed ("not its sighting"). Its line
sensors read the floor (48-57) the whole time and its tilt stayed under 2.3 deg (raw.csv). The night's robots never
came within 15 cm of a side. *Claude's reading:* a near miss of the night's N3 kind (wrong own position, fast drive),
caught by the queue watch only after the fact. The camera's line for the side may also be 1-2 cm off: the night's N11,
and today's side-camera bias of about 6 cm (bridge_summary.json).

**Tilt.** No tilt stretch over 4 deg on Left or Right, in the roam or in L1 (tilt_episodes.py on raw.csv and
113832-L0/raw.csv). The only tilt event was Center's false 88.7 deg.

### 7. Identity

| | night, 4 h | today |
|---|---|---|
| Sightings refused as fitting two robots | 2 | 0 |
| Positions set onto another robot's body | 0 of 335 | 0: two corrections (Right, 46-51 s), 54-56 cm from Left, 68-73 cm from Center |
| Sightings named Left or Right within 6 cm of parked Center | - | 0 of 21,132 |
| Camera re-seeds held back ("its sightings moved unlike its own wheels and gyro") | - | 17; Right's grew from 15 to 28 cm over 126-137 s while its own heading was 57 deg off |
| "Moved while parked" | - | 8, all Right, 3.0-3.5 cm, 6 of them while stuck at Center |

*Claude's reading:* no swap, and Center's body was never mistaken for either robot. Twice the identity guard let a
wrong heading keep a wrong position (Right 126-137 s, Left 552 s). The 3 cm "moved while parked" while stuck fits the
camera's blob of Right merging with Center's.

### 8. Identity light, link process, calibration roll, curve calibration

- **Identity light:** at the start every robot was found by its lights, with both cameras agreeing on its heading
  within 1-4 deg (L0/L1). The e25 identity light (asked when two robots are ambiguous) never ran: nothing was ambiguous.
- **Link process:** heartbeats came from it all run (state.json `heartbeats: link process`; no "link process stopped"
  line). The only watchdog cuts were the two at the start (section 2). At shutdown, again "11 leaked semaphore objects"
  (screen.txt; e27 fixes it): cosmetic.
- **Calibration roll (firmware e25's repeated readings):** partly fixed. The look before the roll now sees 17-110 cm
  of room per direction (the night: 9-13 cm, and all three skipped). Right rolled 6.0 cm ("short"). Left still
  skipped: after turning toward its best direction (35.6 cm by the look), the live reading said 10.0 cm, under 5 cm
  once the front margin is taken off (113832-L0/calib_look.csv). Center never got that far. The logs don't show why
  the live reading differs from the look.
- **Curve (arc) calibration:** measured, not saved. Left: 49 pieces, curvature x0.992 (+-0.068), length x1.113
  (+-0.078). Right: 23 pieces, x0.950 (+-0.125), x1.092 (+-0.117). The save rule needs both "+-" under 0.03 (chosen,
  ARC_FIT_CI). *Inferred:* at Left's spread (about 22 % per piece) it would take about 300 pieces to pass. Both robots
  drove their curves 9-11 % longer than asked, which fits the 72 "off its piece by 4-9 cm" stops.

### 9. Blind dead reckoning (virtual dropouts) and real dropouts

![dead reckoning](../../screenshots/2026-12-05/home1205-feature-chart-dead-reckoning-vs-night.png)

Each line is how far a robot's wheels-and-gyro position drifted from the camera's, by how far it had driven blind; the
grey dashed line is the night's 99 % mark.

| Wheels drove blind | today: median / 99 % | night: median / 99 % |
|---|---|---|
| 0-2 cm (the camera's own noise) | 0.7 / 3.7 cm | 0.6 / 3.9 cm |
| 5-10 cm | 1.3 / 4.9 cm | 1.7 / 5.8 cm |
| 20-30 cm | 2.4 / 7.7 cm | 3.0 / 8.8 cm |
| 40-60 cm | 4.2 / 13.5 cm | 3.5 / 11.4 cm |
| 60-80 cm | 6.2 / 17.0 cm | 4.0 / 12.4 cm |

<sub>"99 %" = 99 of 100 samples are at or under this error. Nearby starts overlap, so the samples are not independent.
blind_reckoning.py v2: 295 starts (Left 184, Right 111), Right's stuck stretch left out. Full table: Appendix A.</sub>

Half a body (4.75 cm) 99 % of the time holds to about 5-10 cm blind, as on the night. Short blind stretches drift less
than on the night, long ones more. Real dropouts: 4 (lost.csv; 0-21 cm blind, all inside the stated error bubble). One
blind check after 40.8 cm blind: predicted 14.3 cm, found 0.8 cm. *Claude's reading:* faster, curvier drives drift
more per cm after about 30 cm. odo_trust's per-robot record (Left now 120 samples, "model x1.28") should learn this,
rather than a fixed curve.

### 10. The phantom edge after the reset

![phantom edges](../../screenshots/2026-12-05/home1205-feature-chart-phantom-edges-gone-after-reset.png)

Each dot is one edge judgement: on the dashed line the run's edge is the real side; under it, the run thought the edge
was nearer than it was.

The reset worked (measured): "no saved workspace for this site", 0 cm2 of drop, 96.0 % of the board proven table
(night: 594 saved drop cells, 77.9 %). In 56 judgements the run's edge was a median 17.3 cm away, against 18.2 cm to
the real side; none was more than 10 cm nearer (night: 529 of 640, median 14.6 against 49.3 cm). The robots used the
whole board (map above), and "no curve fits from a stand" fell from 29.7 % to 11.6 % of robot-time.

### 11. Pi heat

75.5 C median, 78.9 C max, never at 80 C, never throttled (heat-tracker row added, cooling "none (no cover)"). It was
still rising about 0.1 C a minute at the end. Heat did not decide this run. The heat tracker's "picture age 13.7 s" is
the frame saver on core 0 receiving pictures up to 18 s late (perf.csv); tracking was not late (bridge lag median
0.06 s). So the run's evidence pictures may be a few seconds older than their names.

### 12. e26's claims on real hardware

| Claim (build report, audit) | Real | Verdict |
|---|---|---|
| Driving 52-61 % | 59.6 % of the two that roamed (69.7 % before Right got stuck); 39.8 % counting Center | **Held** (with two robots) |
| About 5 cm/s when moving | 7.9 cm/s | **Held, faster** |
| Fix age forwarded 0.4 / 0.9 s | 0.24 / 0.5-0.65 s | **Held** |
| Refusals 17 % (old fw), 3 % (new fw) | 0.5 % and 4.3 % | **Held** |
| 0 watchdog cuts (link process) | 2 at the start, 0 after | **Held after the start** |
| Planner pass 0.05 s median, 0.51 s slowest; core 37 % (bench) | 1.52 s, 1.59 s; core at 99 % | **Did not hold** |
| Longest stand about 8 s | free robots 10.1 s (Left), 8.0 s (Right); Right stuck 461 s | **Held for free robots; failed for a blocked one** |
| Idle about 9 % | 12.8 % | Close |
| Turning on the spot 23.7 % (the largest loss left) | 3.8 % | Better than predicted |
| No falls or contacts | 0 falls, 0 tilts, 0 robot-robot contacts | **Held**; one edge near miss (4.7 cm) |
| Old firmware refused (e26b) | all three on 2026-12-04e25, `old_fw: []` | Not tested |
| Planning fallback off on new firmware | `e26_planning_fallback: false` | **Held** |

## Conclusion

1. **e26 did what it was built for, on real hardware** (measured). Against the night's first 20 minutes: driving went
   from 13.7 % to 59.6 % of robot-time, speed from 1.65 to 7.9 cm/s, refused fixes from 78 % to under 5 %, watchdog
   cuts from 8 % to 0.4 %, and a free robot's longest stand from 68 s to 10 s, with no falls, tilts or contacts.
2. **The planner core is still saturated** (measured): about 1.5 s a pass, against 0.05 s predicted and 0.23 s in the
   dry run. The link process hid it from the watchdog after the start, but not from the plans (72 "off plan" stops).
3. **The run lost one robot before it started, and most of a second robot to that** (measured). Center's false
   88.7 deg tilt kept it out, nothing kept the others away from it, and Right was stuck against it for 464 s (19.6 % of
   the roaming robots' time) while the back-off rule refused every way out.
4. **The map reset removed the phantom edges** (measured), so the robots now use the band near the edges. One pass of
   Left came within 4.7 cm of a side on a wrong position (measured): the edge rule now meets real edges more often.
5. *Claude's reading:* the next real losses, in order, are the saturated planner; a parked or stuck robot (the
   all-or-nothing back-off and the missing keep-out); and wrong own headings holding back camera corrections.

## What's next

Ranked by Claude by robot-time or safety at stake. e27 is being built; items it may already cover say "check e27".

| # | What | Why (this run) |
|---|---|---|
| 1 | **Center: switch it off and on while it stands flat on the board**; then `tilt` in alvik_console should say `level` | Its stored level is about 89 deg off (section 5); the level is retaken only at the first compass check after power-on |
| 2 | **Keep a parked or kept-out robot out of everyone's way**: freeroam.py reads the bridge's obstacle message (`points`, no `center`), and every robot the ladder kept out becomes a keep-out at its camera spot | 464 s stuck; the bridge saw Center at 11:42:33 |
| 3 | **The back-off rule by risk, not all-or-nothing**: allow a back-off while its end stays outside the edge rule with the robot's doubt (CLAUDE.md "derived, risk-based thresholds"); also allow a front-blocked robot to turn on the spot | 133 refusals from 35 cm in |
| 4 | **Profile the planner on the real Pi during a real run** (check e27) | about 1.5 s a pass, core at 99 % |
| 5 | **The run's end closes open speed-zero stretches** (zeros.csv) | 467 s missing from the log |
| 6 | **L1 says loudly when a robot is kept out** ("2 of 3 calibrated", not "PASS") | Center's exit was one line |
| 7 | A wrong own heading should not hold back the camera's re-seed for 11 s (identity guard) | Right 126-137 s, Left 552 s |
| 8 | The link process sends heartbeats from its start, not from the first stamped pass (check e27) | the 2 cuts at 0.0 and 1.3 s |

## Sweep 1: new tests that may now be needed

- Simulator: one robot kept out and parked mid-board. Pass: no roaming robot's front sensor ever finds it, and no
  stand goes over the never-still limit.
- Unit: freeroam.py takes the bridge's real obstacle message (`type`, `points`, no `center`) and keeps it out.
- Simulator: a robot nose to an obstacle 35 cm from an edge, its last moves failed. Pass: it backs off.
- Unit: the run's end writes the open zeros.csv stretch.
- Firmware bench: power on a robot on its side, start a run, then put it flat. Pass: the tilt stop does not fire (or
  the run refuses with a clear line).
- Pi: a 5-minute real run with a profiler on the planner, compared with the dry run's 229 ms.
- Simulator: the link process at the run's start with a 5 s first pass. Pass: 0 watchdog cuts.
- Logs-only: replay Left's 549-556 s pass in the simulator (wrong heading, re-seed held back, 9 cm/s along a side).
- Bench: the calibration's live front reading after its turn, against a tape (Left's 10.0 cm against the look's 35.6).
- The camera's y = 0 line against a ruler at three places (Left read 4.7 cm overhead, 3.0 cm side, line sensors on wood).

## Sweep 2: possible inaccuracies

- **"Before" is the night's first 20 minutes**, with three robots on old firmware; today had two robots. Fewer robots
  means fewer conflicts, so part of the driving gain may be the robot count. DOE: no; a 3-robot run settles it.
- **Center's stale level** is inferred from the code, its run number (BB00-4) and its compass sign; the earlier runs
  are not in this folder. Whether pitch or roll is off is not shown.
- **Right's gap to Center (4-5 cm)** comes from camera centres and a 9.5 cm body; the front sensor's 5.5 cm agrees.
- **Speeds** use tools/raw_units.py's 1.08 report factor (measured earlier, not today); the camera agrees within 5 %.
- **Planner pass** is pi_monitor.csv's per-2-s reading. The dry run's 229 ms may be a different statistic (that
  report's "planner loop ms"); the table compares like rows only.
- **Edge distances** use the camera's board outline from 30 Oct. The side camera reads about 6 cm off the overhead
  (bridge_summary.json side_bias_cm -6.05, -2.26), so the side's "3.0 cm" is less trustworthy than the overhead's
  "4.7 cm".
- **Virtual dropouts** are an upper bound: the line-up uses 20 cm of track (chosen) and a 4 cm fit check (chosen), and
  camera noise is in every error. The wheel factor 0.02976 cm per degree is the night's, not re-measured. DOE: no
  (measurement settings).
- **The stage classes** keep the 30 s gap (chosen; DOE no). Right's stuck time counts as self-rescue, because its
  failed rescue steps were logged every few seconds.
- **The evidence pictures** may be seconds older than their names (frame saver up to 18 s late).
- **Chosen numbers this run touched:** ARC_FIT_CI 0.03 and ARC_FIT_MIN 15 (the curve save): DOE no, derive the needed
  spread from the off-plan error it causes. The back-off rule's "any nearer an edge" is not a number: replace it with
  the derived edge rule. The tilt stop (4 deg, 300 ms): a DOE could set it (no tilts today to inform it). The link
  process's 3 s ALIVE_S: DOE no, derive it from the watchdog's 1.5 s and the measured first pass.

## Questions for Nick

**Substantive**

1. What did Center do between its flash, the tilt check and this run? Its log says three runs had already started on
   that power-on, and one of them took its "level" while it was tipped about 90 degrees (on its side, or in your
   hand?). Switching it off and on while it's flat on the board before the next run should clear it.
2. When a robot is kept out at calibration and stays on the board, what should the run do: (a) treat it as an
   obstacle and roam around it (my recommendation: it keeps the run going), (b) stop and ask you to lift it off, or
   (c) refuse to start?
3. Right refused to back off 133 times, because the back-off ended about 2 cm nearer an edge that was 35 cm away. May
   the rule become risk-based (allowed while the end stays outside the edge rule with its doubt)? It's a safety rule,
   so I'm asking first.
4. The planner takes about 1.5 s a pass on the real Pi, against 0.23 s in the dry run. Is it OK if the next steps
   include a 5-minute real run with a profiler running on the Pi? I'd give you the exact steps.

**Other**

5. Were you watching at about 11:52? Left came within about 5 cm of the bottom side at 9 cm/s. Did any of it hang over?
6. Did anything bump the board? Left logged 6 jolts while standing, none near another robot.
7. At the start the lighting check warned that the side camera saw only 1 of 3 robots (4 grey levels). Was a lamp on,
   or were the blinds open?

## Appendix A: dead reckoning, full table

| Wheels drove blind | samples | median | 90 % | 99 % | over 4.75 cm |
|---|---|---|---|---|---|
| 0-2 cm | 2,155 | 0.7 | 2.1 | 3.7 | 0 % |
| 2-5 cm | 2,387 | 1.0 | 2.7 | 4.1 | 0 % |
| 5-10 cm | 3,067 | 1.3 | 3.3 | 4.9 | 1 % |
| 10-15 cm | 2,726 | 1.3 | 3.4 | 5.6 | 3 % |
| 15-20 cm | 2,889 | 1.9 | 3.9 | 6.7 | 4 % |
| 20-30 cm | 5,792 | 2.4 | 5.0 | 7.7 | 12 % |
| 30-40 cm | 5,658 | 3.0 | 6.7 | 10.7 | 29 % |
| 40-60 cm | 8,424 | 4.2 | 8.7 | 13.5 | 43 % |
| 60-80 cm | 8,822 | 6.2 | 11.7 | 17.0 | 65 % |

Per robot, median / 99 % (cm): Left 0-2 cm 0.7 / 3.7, 20-30 cm 2.1 / 7.1, 40-60 cm 3.5 / 13.0; Right 0.7 / 3.7,
3.0 / 8.7, 5.3 / 14.3.

## Appendix B: scripts and how to reproduce

All take the unzipped run folder; run with `python3 -I`. NIGHT = 20261204-191242-freeroam, RUN = 20261205-113832-freeroam.

| Script | What it gives |
|---|---|
| `stages_chart.py NIGHT RUN out.png stages_table.md` | section 1's classes, table and chart |
| `run_metrics.py REPO RUN 0 Right:725-1190` (and `REPO NIGHT 1189.4`) | sections 2, 4, 6, 7 |
| `map_chart.py RUN out.png` | section 5's map |
| `phantom_edges.py NIGHT RUN out.png` | section 10 |
| `blind_reckoning.py RUN out.png 1796488964.67 Right:720-1190` | section 9, Appendix A |
| `../home-2026-12-04-night/tilt_episodes.py RUN 4.0 1796488964.67` (patched by hand to skip robots not in the run) | section 6's tilt line |
| `python3 tools/analysis/heat_tracker.py RUN --cooling="none (no cover)"` | the heat-tracker row |

## Appendix C: detail

- **Timeline, Right** (s): 0 joins at (33.8, 72.0); 46.5 and 50.6 "CORRECTED" 15-18 cm (its own position wrong after
  the start); 84.7 lost for 7.4 s, seen again 0.8 cm off; 126-137 re-seeds of 15-28 cm held back, its heading 57 deg
  off, set at 141.7 by a 26 cm crawl; 717.5 an escape "dodged obstacle 7.6 cm ahead" next to Center; 725.2 first
  "obstacle 6.9 cm ahead"; 728.3 first "reverse refused"; 1189.4 stop.
- **Timeline, Left** (s): 0.0 and 1.3 watchdog cuts; 466-497 front stops 2.3-2.5 cm from Center (keep-outs at 86-88,
  30-32); 546-556 the pass along y = 0 (section 6); 1189.4 stop.
- **Center in L1** (113832-L0/raw.csv): step 0 throughout, wheels -1.6 / 8.8 deg unchanged, yaw 61.33, bottom range
  7.6-7.8 cm, line sensors 50-56.
- **Moves**: 498 sent, 339 done, 153 front stops, 2 watchdog cuts, 1 stop command. Kinds: menu 197, creep 121, rescue
  step 61, escape 26, free 22, "unsure: inward" 19. Fallbacks: escape curve 28, loop 15, off-menu 13, back off 3.
- **Battery**: Left 97 -> 91 %, Right 91 -> 86 % in 20 min (battery.csv).
- **Lighting at the start**: overhead 23 grey levels (fine from 30), side "1 of 3 robots, 4 grey levels". The bridge
  still named both robots in 7,365-7,367 of 7,373 frames (bridge_summary.json).
