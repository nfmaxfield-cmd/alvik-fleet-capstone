# Jay-Sun's 5 Visit points runs at the school table, 30 Nov 2026: which 23 Nov faults came back on the same code?

Logs-only analysis of the 5 run folders `20261130-*-visit-robots` from the school Pi and the Pi's git state. Nothing was run on robots, Pis or cameras, and no code was changed. M = measured in the logs; I = inferred; "my reading" = this analysis's reading of the e24 build report or of the code, not something that was run.

## 1. Premise

The 23 Nov analysis (`../school-2026-11-23/report.md`) listed the faults of that day, and e24 (`../../build-reports/e24-nov24-school-and-usability.md`) built fixes for them in the simulator. e24 is not on the school Pi. On 30 Nov Jay-Sun ran 5 starts on the same code as 23 Nov, so the day is a second sample of the old code: which faults recur, would e24's fixes (by its own report) have changed the outcome, and what do the two days together give for the semester report?

## 2. Data

### 2.1 What ran

- **Code (M):** every run's `session.json` says `1fa268e` (e23c `294d937` plus Jay-Sun's local commits; camera 2 on; capture 10 a second). One recorder process all afternoon.
- **Robots (M):** one robot in every run, named Alpha by the run each time: AL-E7DC (tag 3) in runs 1 and 3, AL-EB54 (tag 4) in runs 2, 4 and 5. The camera saw 0 other roof tags at each start. **No two-robot run was made.**
- **Lists (M):** 40 points each. Runs 1 and 2: P40 down to P01. Runs 3 and 4: the same mixed order (P06, P17, P39, P01, ...). Run 5: P01 up to P40 with a 30 s stop at each point (5 s in the others). 10 cm/s in all.
- **RFID (M):** no file named `*rfid*` in any folder or raw zip, no `rfid` or `--jay-requested` in any run's command line, and the `other` column of every `sources.csv` sums to 0. The only "RFID" words in the logs are the Pi's host name and a note about pins. The RFID input stayed off.

![Points asked and points credited, 23 Nov beside 30 Nov](points_23_vs_30.png)

Each row is one start: the grey bar is the points asked and the blue bar the points credited; on 30 Nov two one-robot runs finished with 38 to 40 points and two ended at 11 and 9.

### 2.2 Run table

"Credited" = stops the run counted. Each was checked against the camera's median position during the stop: 133 of the 135 credited stops had camera reads in the stop, median 2.4 cm from the point, largest 4.8 cm (M). The other two (run 5, P07 and P09) were credited on a 0.1 s stop record; the camera in the 3 s before put the robot 3.4 and 3.6 cm from them (M).

| # | Start | Robot found | List asked | Credited / asked | How it ended | Root cause |
|---|---|---|---|---|---|---|
| 1 | 14:24 | AL-E7DC, tag 3 | P40 to P01 | 40/40 | done 709 s (planned 604) | completed; never held. Both pictures went dark for 2 to 4 s at 571 s, the run paused and went on |
| 2 | 14:41 | AL-EB54, tag 4 | P40 to P01 | 38/40 | done 747 s (planned 604) | Tilt stop on the flat table at 16 s, 3.6 cm from P12: the spot was kept out and P12 later skipped ("no room to turn"). P11: the robot stood 3.0 cm from it for its 5 s, but the stop's "done" report never arrived, so no credit and no line |
| 3 | 15:04 | AL-E7DC, tag 3 | mixed order | 11/40 | stopped by hand at 835 s | At 256 s the camera guard set the robot's heading from the camera in the middle of a turn, three times in 10 s: held. After it rejoined, it was held again 6 times for "nothing moved on for 20 s" while it was driving (section 2.3) |
| 4 | 15:24 | AL-EB54, tag 4 | mixed order | 37/40 | done 1668 s (planned 1030) | Tilt stop while turning at P37 (577 s): P07 skipped "boxed in". Camera guard in a turn (625 s), a standing turn-back toward the edge, held at 10.5 cm from the y = 0 edge. Then held 7 more times, 6 of them while driving. P30 lost like P11 above. Tilt stop on arriving at P26: its stop was judged 13.5 cm off, refused |
| 5 | 16:13 | AL-EB54, tag 4 | P01 to P40, 30 s stops | 9/40 | "every robot is out" at 847 s | Standing at P04, 12.3 cm from the edge, the camera lost it for 1.1 s: held, 4 times in a row. After that every 30 s stop was cut at 20 s by "nothing moved on for 20 s" (7 times); the 11th hold ended the run (I: the 10-rejoin cap, after 10 rejoins) |

Totals (M): 5 of 5 starts drove; 135 of 200 points credited; 2 runs never held (78 of 80 points), 3 runs held 7, 8 and 11 times (57 of 120). No crash, no start hang, no contact.

### 2.3 The fault that decided runs 3, 4 and 5

![Points credited against run time, with the held stretches](progress_and_holds_30.png)

Each line climbs one step per credited point and each shaded stretch is a time the robot was held; runs 1 and 2 climb steadily, and in runs 3 to 5 progress nearly stops once the first hold has happened.

- **The rule (M, read in `run_plan.py` at the Pi's `294d937`):** after a robot rejoins, if no step finishes for 20 s (`REJOIN_STALL_S = 20.0`, marked "chosen"), it is held again. The watch is switched on at a rejoin and nothing switches it off again until it fires.
- **What it did (M):** 20 times on 30 Nov. 12 of the 20 fired while the robot's own pose was moving at 8.1 to 9.5 cm/s: 8 on legs of 164 to 276 cm (16 to 28 s of driving at 10 cm/s) and 4 exactly 20.0 s after a rejoin whose re-plan alone had taken 14.5 to 15.5 s. 7 fired 20 s into run 5's 30 s stops, and 1 while the robot waited for a re-plan after a tilt stop.
- **Cost (M):** 340 s, 416 s and 376 s held (41 %, 25 % and 44 % of runs 3, 4, 5). Each hold lasts longer than the last (22, 32, 53, then about 72 s).
- **On 23 Nov (M):** the same line appeared 22 times, mostly with a robot that really was not moving, so it read as part of the two-robot thrash. With one robot and long legs it shows as a fault of its own.
- **In e24 (my reading of the code on main, `453e81c`):** `rejoin_stall` and `retry_later` are the same text as on the Pi; e24 removes the 10-rejoin cap that ended run 5 but not this rule.

![The run's own lines round one hold](terminal_rejoin_hold_1524.png)

The 15:24 run's own terminal lines: the robot credits P11 and P09, starts a 189 cm leg at 762.6 s and is held at 781.9 s, still driving.

### 2.4 Which 23 Nov faults recurred

| Fault of 23 Nov | 30 Nov, same code | Would e24's fix have changed the outcome? (my reading of its report) |
|---|---|---|
| Thrash with held robots | **Recurred, in a one-robot form** (M): runs 3, 4, 5 (section 2.3); 26 holds, 18.9 min held of 80 | **Partly.** The cap that ended run 5 is gone, and "a standing robot stays" would likely have avoided the first holds of runs 3 and 4 (both began with a turn-back of a standing robot). The 20 s rule is unchanged, so any first hold would still start the loop |
| Gyro yaw jumps | **Did not recur** (M): 0 jumps over 5° in 179 120 raw rows | Not tested by this day |
| Heading errors after turns | **Recurred, another cause** (M): 9 times the camera guard set a robot's pose from the camera on heading alone (place agreed within 0.8 cm); in 6 the robot's own heading had turned 26° to 66° in the second before, the other 3 followed within 3 s. After the first one in run 3 the recovery drive ended 10.5 cm from where it aimed | **Partly.** e24 checks heading after every turn and says the disagreement in degrees; the guard that resets heading during a turn is the same code |
| Slow planning | **Recurred** (M): 46 of 46 re-plans over the 2 s budget, median 5.0 s, longest 15.6 s; first plans 8.6 to 18.5 s | **Partly.** By e24's bench small re-plans are 3 to 6 times quicker (17 of the 46 planned 4 points or fewer, 3.0 to 4.9 s). The 13 that took 13 to 16 s followed a rejoin, the case e24 says is still slow |
| Refused points not retried | **Recurred** (M): P26 (run 4, 13.5 cm) and P04 (run 5, 7.0 cm) refused, P12 and P07 skipped; none tried again | **Yes for P26**, likely not for P12 (its kept-out circle would still be there); P04's run ended first |
| Naming faults (N3) | **Did not recur** (M): 5 of 5 named right, pins agreed. One robot each, so the two-robot case was not exercised | Not tested by this day |
| Lost points (N4) | **Recurred, another cause** (M): P11 (run 2) and P30 (run 4): the stop's "done" report never arrived; the robot stood 3.0 and 1.2 cm from the point | **Yes**: e24's ledger gives every such point a line and one more try |
| Card space | **Still falling** (M): 0.84 to 0.73 GB over the five runs; "No GitHub token", nothing cleared. Guard at 0.55 GB | **Yes**: finished runs move to the USB drive by themselves |
| AL-EB54's calibration | **Still not applied** (M): wheel_scale 0.9790, gyro_scale 1.0750, drift 0 in all three of its runs, the same as AL-E7DC | **Yes**: a calibrated robot is sent its own corrections |
| Plates, edges, contact | **No contact** (M): closest keep-out 10.6 cm (middle outlet box, run 3), closest edge 10.5 cm (y = 0, run 4, after the standing turn-back). A middle under 4.75 cm has the body over the line | The 10.5 cm came from a turn-back of a standing robot, which e24 stops |
| "0.0 cm" wording (N5) | **Recurred** (M): 2 lines say "disagree by 0.0 cm", 7 more say 0.3 to 0.8 cm; all 9 were heading | **Wording yes**, cause no (row 3) |
| Second Ctrl+C (N6) | **Recurred** (M): run 3 has no `mission_summary.json`, `pose_timeline.csv` or `line_check.png`; the run's own exports were written this time | **Yes** |
| Pause step far from its point (N7) | **Recurred once** (M): P26 in run 4, after the tilt stop's 10 cm back-off | **Yes** |
| Watchdog line (N8) | 28 lines, 0 to 10 a run (M); all in waits and holds | No change needed (e24 traced it as a notice) |

New on 30 Nov:

- **N9. The 20 s rule holds a healthy robot** (section 2.3).
- **N10. Tilt stops on the flat table, AL-EB54 only (M).** Three on 30 Nov ("tilted 4.5, 4.1, 4.4°"; limit 4° for 0.3 s): driving at 10 cm/s 3.6 cm from P12, starting a turn at P37, and coming to a stop at P26. Its raw pitch rose 4.3 to 4.9° from its standing pitch each time; 14 to 30 cm from the nearest keep-out, 48 cm or more from an edge. A fourth is in the 23 Nov logs (18:35 run, 6.4°, also at P26), which the 23 Nov report did not count. AL-E7DC's largest tilt from standing on 30 Nov was 3.3°. Standing at those points AL-EB54 is level (within 0.5° in 20 stops). Each trip keeps an 8 cm circle out, and each cost a point (P12, P07, P26; P26 on 23 Nov). I: cause not known; the robot rocks nose-up as it brakes or starts a turn and its limit has under 1° of room.
- **N11. A stop cut by a hold is credited with a 0.1 s stop record (run 5, M).** P05 to P10 were credited at the first step after a rejoin, two of them "odometry only". The camera puts the robot within 5.5 cm of each point for 50 to 110 s, and a held robot creeps up to 6 cm ("never still"), so those stops were neither 30 s nor still.
- **N12. The time limit line was wrong (run 4, M):** "goes on to 1320 s at most"; the run ended at 1668 s.

### 2.5 The Pi

Median over each run, plan time only (M). 30 Nov had one robot in every run, so the like-for-like column is 23 Nov's two finished one-robot runs.

| | 30 Nov (5 runs, one robot) | 23 Nov, one robot (17:54, 18:35) | 23 Nov, two robots (8 runs of 40) |
|---|---|---|---|
| Core 0 (recorder) busy | 100 % in every run | 100 % | 100 % |
| Recorder's share of core 0 | 93 to 97 % | 96 to 97 % | 92 to 94 % |
| Core 1 (planner) busy | 36 to 99 % | 35 to 57 % | 66 to 100 % |
| Cores 2 / 3 (tag bridge) busy | 87 to 95 / 78 to 93 % | 87 to 91 / 87 to 89 % | 90 to 100 % |
| Camera 1 pictures read a second | 2.9 to 5.3 | 3.4, 4.9 | 1.2 to 1.7 |
| Camera 2 pictures read a second | 6.8 to 8.7 | 6.7, 8.6 | 2.6 to 4.1 |
| Picture age when read, camera 1: median / 95 % | 0.24 to 0.29 / 0.40 to 0.62 s | 0.24 to 0.29 / 0.40 to 0.56 s | 0.37 to 0.52 / 0.89 to 1.29 s |
| Camera 1 pictures over 1 s old | 0 to 0.4 % | 0 to 0.7 % | 3.4 to 13.0 % |
| Oldest picture read | 1.6 s | 1.8 s | 4.1 s |
| Robot over 1 s without a fix | 0.2 to 1.1 % of the run | 0 to 1.7 % | 23 to 41 % (the robot seen less) |
| Re-plan time: median per run / longest | 3.2 to 14.6 s / 15.6 s | 3.4, 6.6 s / 8.7 s | 4.2 to 13.9 s / 32.9 s |
| First plan, 40 points | 8.6 to 18.5 s | 8.6, 10.3 s | 14.6 to 23.5 s (78 to 81 s crossed lists) |
| Temperature: median / 95 % (highest of the day 84.7 °C on both days) | 82.3 to 82.8 / 83.3 to 83.8 °C | 82.3 to 82.8 / 83.8 °C | 81.8 to 83.3 / 82.8 to 84.2 °C |
| Readings under the soft temperature limit | 55 to 96 % | 74 to 90 % | 37 to 97 % |
| Hard throttling | never | never | never |
| Processor clock, median | 1677 to 1775 MHz | 1726 MHz | 1726 to 1800 MHz |

<sub>Median: the middle value when the readings are put in order. 95 %: 95 of 100 readings were at or under it.</sub>

- **The Pi behaved as on 23 Nov with one robot (M).** Same core 0 at 100 %, same picture rates, same temperature. Nothing here says the Pi caused the holds: the robot was over 1 s without a fix about 1 % of the time.
- **Re-plan time follows the points planned (M):** 3.1 s + 0.35 s a point over the 46 re-plans (23 Nov: 5.0 s + 0.31 s). The slow ones are the whole-rest-of-list re-plans after a rejoin (29 to 34 points, 13.4 to 15.6 s), and those are what push a rejoined robot past the 20 s rule.

<sub>The line is a least-squares fit: the straight line with the smallest squared distances to the points. Scatter round it 1.5 s (standard deviation: the typical distance of a point from the line).</sub>

### 2.6 Turn-backs: moving against standing

| | 30 Nov (5 runs, 80 min) | 23 Nov (13 runs, 102 min) |
|---|---|---|
| Turn-backs called | 5 | 36 |
| Per minute of run | 0.06 | 0.35 |
| Robot moving / standing when called | 0 / 5 | 11 / 25 |
| Really turned and drove back | 3 | 16 (13 standing) |
| Stayed (standing in its stop at a point) | 12 | 24 |
| Camera losses of a moving robot that had a turn-back | 0 of 4 | 3 of 223 |

<sub>"Moving" = over 3 cm/s by the robot's own pose in the 0.6 s round the moment (the 23 Nov report's number).</sub>

M: every turn-back on 30 Nov was of a standing robot (turning or waiting), and two of the three that drove back began the holds of runs 3 and 4. The camera lost a robot 23 times in 80 minutes (median 1.25 s, longest 3.8 s), against 6.3 a minute per robot with two robots on 23 Nov.

### 2.7 Numbers for the semester report, 23 and 30 Nov pooled

![Stop accuracy and re-plan time, both days](stops_and_replans_23_30.png)

The left panel counts how far each credited stop was from its point on each day, and the right panel shows every re-plan's time against how many points it planned; nearly all stops are within 4 cm, and no re-plan was inside the 2 s budget.

| Number | Value (M) | Source |
|---|---|---|
| Stop accuracy | **Median 2.5 cm, 95 % within 3.9 cm, largest 5.8 cm**, over 441 credited stops (308 + 133) | Camera's median position during each credited stop against the point's typed place; `digest.json` of both days, `pooled30.json` |
| Points reached per two-robot run | **23 Nov only: 209 of 320 over eight 40-point runs** (36, 40, 8, 39, 37, 17, 14, 18; median 27); the four that finished by themselves reached 36 to 40. 30 Nov had no two-robot run | 23 Nov report's run table; `pooled30.json` "two_robot_40" |
| Points reached per one-robot run | 216 of 320 over eight 40-point runs (40, 2, 39 on 23 Nov; 40, 38, 11, 37, 9 on 30 Nov; median 37.5). Never-held runs: 40, 39, 40, 38 | `pooled30.json` "one_robot_40_both" |
| Contacts | **1 confirmed** (23 Nov 12:19, zone 1 outlet plate) and 1 that cannot be ruled out (23 Nov 14:33, 4.7 cm) in 18 runs that drove, 182 min of plan time, 258 robot-minutes. 30 Nov: 0; closest 10.6 cm (keep-out), 10.5 cm (edge) | Camera track against the site file's rectangles and edges; 23 Nov report section 2.7, section 2.4 here |
| Re-plan time | **Median 7.8 s, 95 % within 17.7 s, longest 32.9 s; 160 of 160 over the 2 s budget.** One robot (30 Nov): 3.1 s + 0.35 s a point | `coordinator.jsonl` replan events of both days; `extra30.json` "pool" |
| Pi temperature | **Median 82.8 °C, 95 % within 83.8 °C, highest 84.7 °C** over 5389 readings while plans ran; under the soft temperature limit in 81 % of readings; never hard-throttled | `cpu.csv` and `pi_monitor.csv` of both days; `extra30.json` "pool", `pi.json` |

## 3. Conclusion

These are the analysis's own conclusions from the logs, not something the team has agreed.

1. **A one-robot run on this code is good until its first hold and poor after it.** The two runs never held reached 78 of 80 points in about 12 minutes each; the three that were held once reached 57 of 120.
2. **The cause after the first hold is one rule with a fixed 20 s** (N9), not the Pi, the cameras or the robots: it held a robot that was driving 12 times. e24 does not change it, so e24 on the Pi would still loop after any hold (my reading of the code; not run).
3. **The first holds came from three things:** the camera guard resetting heading in a turn (runs 3 and 4), a turn-back of a standing robot (runs 3 and 4), and a 1 s camera loss while standing 12 cm from an edge (run 5). e24's "a standing robot stays" covers the second and probably the third; nothing covers the first.
4. **Seven of the 23 Nov faults asked about came back** (table 2.4: thrash, heading after turns, slow planning, refused points, lost points, card space, AL-EB54's calibration); yaw jumps, the naming fault and contact did not appear in five one-robot runs, which does not show they are gone.
5. **AL-EB54's tilt limit is too close to how it moves on a flat table** (N10): 4 trips in two days, each costing a point.
6. **The stop accuracy holds up across both days and both robots:** median 2.5 cm, nothing credited over 5.8 cm.
7. **The Pi with one robot was the same as on 23 Nov,** hot (82.8 °C) but never hard-throttled, with every re-plan over budget.

## 4. What's next

1. **Change the 20 s rule before e24 goes on the Pi:** judge "stuck" against the time the step in progress should take, and stop watching once steps finish again. A simulator case first (Sweep 1, test 1).
2. **Take heading out of the camera guard while a robot turns,** or compare only after the turn has ended (e24's after-turn check already does the second).
3. **Set the tilt limit per robot from its own tilt on flat ground,** and look at what AL-EB54 does at P26.
4. **Then update the Pi to e24** and run one robot on the mixed list and one two-robot 20 + 20; the first things to read are the number of holds and whether any follows a rejoin.
5. **Card:** set up the GitHub token or run `./run-fleet-pi.sh space --move`; at 0.02 to 0.04 GB a run the guard (0.55 GB) is about 5 to 9 runs away.
6. **Correct the 23 Nov report's tilt-stop count** (two, not one) if Nick wants that report amended.

## 5. Sweep 1: tests that may now be needed

1. Simulator, one robot: a hold, then (a) a 250 cm leg, (b) a 30 s stop, (c) a 15 s re-plan after the rejoin. The robot must not be held again in any of them. Run on e23c and on e24.
2. Simulator: camera heading 0.5 to 1 s late during a 120° turn at 60 to 90°/s. No pose reset in the turn.
3. Simulator: a stop's "done" report dropped. The point is credited from the camera's record of the stop, or gets a line and a retry.
4. A tilt bench for each robot on a flat table: drive, brake and turn 50 times, record the largest tilt from standing. Then the same at P26.
5. Simulator: a 30 s stop cut by a hold. What is written to `stops.csv`, and is the stop made again?
6. Simulator: a robot standing 12 cm from an edge loses the camera for 1.1 s. No hold on e24.
7. A real two-robot 20 + 20 after the changes: 30 Nov gave no two-robot data.
8. The time-limit line of a run whose re-plans push its end later than the first extension.
9. Replay the 23 Nov two-robot runs' 22 "nothing moved on" holds with the new rule: how many were real stalls?

## 6. Sweep 2: possible inaccuracies

1. **The camera is the only truth.** The check of each stop uses the camera track the run credited from. The background refit of two runs warns that the reference tags sit 8.5 cm from where their ids say; the frame was not re-checked here.
2. **"Would e24 have changed it" is a reading of e24's report and code,** not a run. e24's own numbers are from the simulator.
3. **"Moving" (3 cm/s) and "turning" (own heading changed 20° or more in the last second) are chosen** to sort events. No designed experiment needed: the moving cases are at 8 to 9.5 cm/s and the turning ones at 26° to 66°, far from the lines.
4. **`REJOIN_STALL_S = 20 s` is a chosen number in the code.** It should not be set by a designed experiment: it should come from the step in progress (its planned time) and the measured re-plan time.
5. **The tilt limit (4° for 0.3 s) is a chosen number in the firmware settings.** A designed experiment is sensible here: limit by robot, with test 4's flat-table tilts as the data.
6. **The camera guard's 25° and 1 s are chosen numbers in the code.** A designed experiment is listed for them in the code's own note; the first step is cheaper: do not compare heading in a turn.
7. **Tilt "rise" uses the run's median standing pitch as level;** the firmware's own reference may differ by a few tenths of a degree (it reported 4.1 to 4.5°, the raw rows give 4.3 to 4.9°).
8. **Why run 3 was stopped by hand is not in the logs.** The loop is the analysis's reading.
9. **Five runs, one robot each, two robots unevenly used** (AL-EB54 in three). Differences between the robots other than the tilt trips cannot be read from this.
10. **The pooled re-plan and temperature numbers mix one- and two-robot runs;** the pooled stop accuracy mixes both robots and both cameras. The two-robot points number is 23 Nov alone.
11. **The 23 Nov columns** are from that report and its JSON files; only the counts in `extra30.json` were recomputed from the 23 Nov folders.
12. **Picture age and rates are the tag bridge's;** the capture rate itself is not logged (as on 23 Nov).

## 7. Questions for Nick

**Substantive**

1. The 20 s rule (N9) is not touched by e24. Should it be changed before e24 goes on the school Pi, or should e24 go on first so the next session shows it on its own?
2. The tilt limit is a safety number. Is a limit per robot, taken from its own flat-table tilt, acceptable, or should 4° stay and AL-EB54 be looked at by hand first?
3. Is anything on the table at P12, P26 or P37 (thick stickers, tape, a seam) that could rock AL-EB54?
4. Run 5's 30 s stops: for Jay-Sun's data, does a stop count if it was cut by a hold and the robot crept up to 6 cm while held? If not, cut stops need to be made again and marked in `stops.csv`.
5. For the semester report, are the two-robot numbers to be quoted from 23 Nov alone (30 Nov has none), or held until a two-robot session on e24?

**Other**

6. Was only one robot available on 30 Nov, or were the one-robot runs chosen?
7. Were the two dark pictures (14:35 and 15:47) the room lights?
8. Should the 23 Nov report be amended for the second tilt stop (18:35, P26), or is the note here enough?
9. The heat tracker rows say "none known (case cover on)" for cooling. Is that right for the school Pi on 30 Nov?

## Appendix A. Per-run numbers (M)

| # | Start | Holds | Held s (% of run) | "Nothing moved on" holds (while driving) | Re-plans | Re-plan median / longest s | Camera 1 / 2 pictures a second | Camera-guard resets (all on heading) | Tilt stops | Turn-backs (moving / standing) | Watchdog lines | Card GB start / end |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 14:24 | 0 | 0 | 0 | 2 | 3.2 / 3.3 | 4.9 / 8.7 | 0 | 0 | 0 / 0 | 1 | 0.84 / 0.82 |
| 2 | 14:41 | 0 | 0 | 0 | 7 | 5.8 / 12.6 | 3.6 / 7.3 | 2 | 1 | 0 / 2 | 0 | 0.82 / 0.80 |
| 3 | 15:04 | 7 | 340 (41 %) | 6 (6) | 12 | 14.6 / 15.6 | 2.9 / 6.8 | 5 | 0 | 0 / 1 | 8 | 0.80 / 0.79 |
| 4 | 15:24 | 8 | 416 (25 %) | 7 (6) | 14 | 4.8 / 11.4 | 3.9 / 7.6 | 2 | 2 | 0 / 1 | 9 | 0.79 / 0.75 |
| 5 | 16:13 | 11 | 376 (44 %) | 7 (0; all in 30 s stops) | 11 | 3.9 / 14.8 | 5.3 / 8.6 | 0 | 0 | 0 / 1 | 10 | 0.75 / 0.73 |

## Appendix B. The tilt stops (M)

| Run | Robot | Run time | Said | Raw pitch rise from standing | What it was doing | Where (camera) | Nearest point | Nearest keep-out / edge | Cost |
|---|---|---|---|---|---|---|---|---|---|
| 30 Nov 14:41 | AL-EB54 | 16.1 s | 4.5° | 4.3° | driving at 9.7 cm/s | (181, 103) | P12, 3.6 cm | 13.7 / 64 cm | P12 skipped |
| 30 Nov 15:24 | AL-EB54 | 576.8 s | 4.1° | 4.9° | starting a turn | (348, 109) | P37, 2.0 cm | 21.3 / 48 cm | P07 skipped ("boxed in") |
| 30 Nov 15:24 | AL-EB54 | 1396.4 s | 4.4° | 4.6° | just stopped | (225, 51) | P26, 2.4 cm | 30.5 / 51 cm | P26 refused |
| 23 Nov 18:35 | AL-EB54 | 448 s | 6.4° | 6.1° | (not traced) | (229, 52) | P26 | - | P26 refused (19.1 cm) |

Rows 3° or more from standing: AL-EB54 6, 49 and 0 in its three runs; AL-E7DC 0 and 2.

## Appendix C. Other checks (M)

- **Track error:** camera distance over wheel distance on drive steps of 15 cm or more: 1.038 (AL-E7DC, run 1; run 3 had only 3 such steps), 1.037, 1.030, 1.027 (AL-EB54). Both still count about 3 to 4 % less than the camera sees, as on 23 Nov.
- **Own heading against the camera's while standing:** median 0.2 to 0.3° in every run; one stretch over 10° (run 3 at 727 s, 58°), straight after a camera-guard reset.
- **Stop tolerance:** 5.5 to 7.9 cm over 137 judged stops.
- **Stand-in numbers, one robot:** camera losses 0.3 a minute, median 1.25 s, 90 % under 1.52 s, longest 3.8 s (23 Nov one robot: 0.8 a minute).

## Appendix D. Files

All scripts ran as `python3 -I <script> <run folders>` from outside the data; nothing was written into it. Reused unchanged from `../school-2026-11-23/`: `digest23.py` → `digest.json`, `pi23.py` → `pi.json`, `veers23.py` → `veers.json`, `track_err.py` → `track_err.json`, `yawjump.py` → `yawjump.json`, `heading_err.py` → `heading_err.json`. In this folder:

- `standin30.py` → `standin.json`: a copy of `standin.py` that does not stop when there is no two-robot run.
- `extra30.py` → `extra30.json`: the RFID check, holds, the 20 s rule's context, tilt stops, lost points, camera-guard resets, word counts, both days; the pooled re-plan and temperature numbers.
- `pooled30.py` → `pooled30.json`: section 2.7.
- `charts30.py`, `terminal30.py`: the four pictures (copies in `../../screenshots/2026-12-03/`).

Heat tracker rows for the 5 sessions are in `../heat-tracker.md` (cooling: none known, case cover on), with a line under "Readings".
