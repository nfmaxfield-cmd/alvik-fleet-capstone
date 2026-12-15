# Home free roam: 20261215-061804-freeroam-dryrun

## Premise

Three robots move at the same time, all the time, on the home board until each battery reaches 15 % (or 0.1 h). Moves come from a balanced menu of turn x length x speed; every move is planned as a reservation in space and time; a reflex on every camera frame changes speed or steers before anything stops. **Simulator run** (tools/sim/fleet_sim.py), not the robots. Seed 33484.

Motion style: **curves** (5 Nov 16:06: curves = robots on firmware 2026-11-05c drive continuous curving pieces from a menu of curvature x length x speed and never stop on purpose; robots on older firmware, or the stopturn choice, stop, turn on the spot and drive; the menu chart below counts the stop-turn moves only).

Motion actually used: Center curves (continuous: firmware 2026-12-12e33); Five curves (continuous: firmware 2026-12-12e33); Four curves (continuous: firmware 2026-12-12e33); Left curves (continuous: firmware 2026-12-12e33); Right curves (continuous: firmware 2026-12-12e33); Six curves (continuous: firmware 2026-12-12e33) (source events.csv).

## Data

**The trophy: moving at the same time** (3 min of roaming; source motion.csv).

| | any motion (wheels turning, turns on the spot count) | translating (driving) |
|---|---|---|
| at least 2 robots moving | 98.6 % (3 min) | 98.6 % (3 min) |
| all 3 moving | 98.6 % (3 min) | 97.8 % (3 min) |
| every robot still in the run moving | 58.6 % | 28.1 % |

| robot | minutes in the run | any motion | translating | longest stand-still | stand-stills over 3 s |
|---|---|---|---|---|---|
| Center | 3 | 93.7 % | 82.6 % | 5.4 s | 1 |
| Five | 3 | 95.9 % | 95.4 % | 4.3 s | 1 |
| Four | 3 | 84.9 % | 68.9 % | 6.1 s | 3 |
| Left | 3 | 73.5 % | 67.5 % | 28.9 s | 3 |
| Right | 3 | 95.7 % | 87.4 % | 1.0 s | 0 |
| Six | 3 | 95.2 % | 85.1 % | 2.2 s | 0 |

![motion](chart_motion.png)

Dark green is the share of each minute with all three robots moving; the paler bands are fewer.

**Never stops** (motion style: curves; speed > 0 = the robot's own wheels show 1 cm/s or more over 0.6 s, every 0.5 s, motion.csv; speed-zero moments and why: zeros.csv).

| robot | style | speed > 0 | speed-zero moments | per hour | the main reasons |
|---|---|---|---|---|---|
| Center | curve | 83.2 % | 15 | 301 | menu 4, creep 3, unexplained 2, self-rescue 2 |
| Five | curve | 95.3 % | 7 | 140 | unexplained 4, the start 1, free 1, trophy break 1 |
| Four | curve | 69.0 % | 23 | 462 | menu 7, creep 3, unexplained 3, self-rescue 2 |
| Left | curve | 69.6 % | 13 | 261 | menu 3, unexplained 2, no curve fits from a stand 2, creep 2 |
| Right | curve | 87.0 % | 17 | 341 | menu 5, creep 4, unexplained 3, self-rescue 2 |
| Six | curve | 84.8 % | 20 | 401 | menu 8, back off after its own front stop 3, unexplained 3, no curve fits from a stand 2 |

Speed > 0 at the same time: at least 2 robots 98.7 %, all 3 98.1 % of the time.

**Moves**: 486 (306 finished). By kind: route join 168, menu 47, route 45, loop 39, route crawl 34, unbunch 26, creep 24, escape 23, rescue step 15, rescue turn 15, back off 14, route lane 10, free 7, creep back 5, search turn 5, rescue out-and-back 3, lane join 2, wiggle 2, veer step 1, rescue pair part 1.

![menu](chart_menu.png)

Each box counts finished moves of one turn, length and speed; even shading means an even menu (0 of 112 cells used; fewest 0, most 0).

**Fallbacks** (no menu move fitted; fallbacks.csv): loop 48, escape curve 29, back off 14, find-me wiggle 2.

**Reflex events** (reflex.csv): stop 1, replan 1; outcomes: kept 2. Full stops (trophy breaks, breaks.csv): 2: Right reflex hard stop: Right predicted 35.0 cm from Center in 1.2 s (1 s); Five searched for, no room to turn on the spot: stands until seen (4 s).

| id | time s | robot | other | change | predicted before | after | closest seen | method | outcome |
|---|---|---|---|---|---|---|---|---|---|
| 1 | 1797333627.66 | Right | Center | full stop | 35.05 | 35.05 | 35.78 | fspd | kept |
| 2 | 1797333663.78 | Left | Four | new move | 14.84 |  | 17.9 | halt+new move | kept |

![reflex](chart_reflex.png)

Each mark is one time the reflex changed a robot's speed or direction; marks above the dashed line never let the bodies' circles touch.

**Discovered** (keepouts.csv): 57 keep-outs felt by the robots' own sensors (1 cleared again when a robot's camera track drove through), 0 wall findings.

| x cm | y cm | felt by | how | inside the edge cm |
|---|---|---|---|---|
| 218.3 | 32.8 | Six | front sensor | 24.2 |
| 22.1 | 139.7 | Four | front sensor | 22.1 |
| 218.8 | 70.3 | Six | front sensor | 23.7 |
| 35.2 | 142.5 | Four | front sensor | 35.2 |
| 210.4 | 138.7 | Six | front sensor | 32.1 |
| 209.7 | 140.5 | Six | front sensor | 32.8 |
| 217.4 | 53.9 | Center | front sensor | 25.1 |
| 69.9 | 143.2 | Five | front sensor | 69.9 |
| 160.4 | 138.1 | Six | front sensor | 82.1 |
| 218.1 | 29.5 | Right | front sensor | 24.4 |
| 18.0 | 141.8 | Four | front sensor | 18.0 |
| 19.7 | 139.9 | Four | front sensor | 19.7 |
| 218.2 | 116.8 | Six | front sensor | 24.3 |
| 219.1 | 117.5 | Six | front sensor | 23.4 |
| 26.5 | 141.1 | Four | front sensor | 26.5 |
| 138.7 | 138.1 | Center | front sensor | 103.8 |
| 219.7 | 96.9 | Six | front sensor | 22.8 |
| 62.2 | 142.0 | Four | front sensor | 62.2 |
| 63.6 | 139.8 | Four | front sensor | 63.6 |
| 63.5 | 140.9 | Four | front sensor | 63.5 |

**Camera timing** (camera.csv, measured during the run): fixes arrive 0.25 s after the picture (median; 90 % within 0.43 s); a robot counts as lost when no fix newer than 1.13 s; the camera's clock matches this one (alignment -0.10 s, inside the deadband).

**Lost by the camera** (lost.csv): 2 episodes, 22 s in all; the odometry's jump when seen again: median 1.6 cm, largest 1.6 cm; 2 of 2 inside the bubble.

![lost](chart_lost.png)

Each dot is one time the camera lost a robot: how far it drove unseen, and how far its own idea of where it was turned out to be off; dots under the line were inside the safety bubble's straight-line rule.

![battery](chart_battery.png)

Each line is one robot's charge; it parks when its line reaches the dashed 10 % mark.

**How each robot finished**: still roaming at the end. The run ended: the time cap (0.1 h).

## Conclusion

- At least two robots moved at the same time for 3 minutes (98.6 % of the run); all three for 3 minutes (98.6 %), counting turns on the spot; driving alone: 98.6 % and 97.8 %.
- Full stops (trophy breaks): 2. Reflex changes: 2 (speed 0, steer 0, new move 1).
- Closest approaches: no reflex event let the bodies' circles touch.

## Next

- Compare this run's estimated and real move times (moves.csv est_s against dur_s) and set the reservation slack from them.
- Lost-tag jumps against the bubble rule: if any fell outside, widen BLIND_TURN_FRAC or BUBBLE_CAP.
- The DOE rows in docs/doe-backlog.md (edge margin, gaps, free share, reflex horizon) from this run's logs.
