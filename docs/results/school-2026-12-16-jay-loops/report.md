# 16 Dec 2026 school runs (Jay-Sun's RFID loop experiment): analysis

Data: 14 Mission Control Visit-points run folders from the school Pi (`logs/mission-control-school-conference/runs/20261216-*`),
copied to Nick's PC on 17 Dec. Scripts and outputs in this folder (`inventory.py`, `metrics.py`, `lag.py`, `stops_true.py`,
`charts.py`). Analysis by a Fable agent, 17 Dec; conclusions about causes are the analysis' own, not the team's.

## Premise
Jay-Sun drove one robot at a time around 30-minute rectangle and back-and-forth loops on the 396 x 168 cm conference
table (Visit points, 15 cm/s). Four of the seven long runs ended "every robot is out (none heard again within 90 s)".
Why, and what must the next build fix?

## Conclusion
- **No robot went silent, died or crashed, and the Pi didn't fail.** The four runs were ended by the school Pi's own
  code: a cap of 10 rejoins per robot per run. The 11th hold makes the robot "not rejoinable" and the run ends with a
  misleading "90 s" message.
- **The school Pi runs old code.** Every `session.json` says commit `1fa268e`: e23c (19 Nov) plus Jay-Sun's local
  commits, the same as on 30 Nov. Nothing from e24 to e35 is deployed there.
- **Most holds were false.** Of 77 holds, 13 were real (12 pose disagreements, 1 blind robot near an edge). The other
  64 were a stuck-after-rejoin watch that fires after any re-plan (e23c `rejoin_stall()`; e24b replaced it).
- **The real trigger is a timing error in the camera guard, and it's still in e35.** `cam_guard()` compares a picture
  0.25–0.33 s old (median) with the robot's pose now; at 15 cm/s that alone passes its 6 cm limit. At the picture's own
  time the two agree (−0.8 cm median).
- **One near-edge event came from the same error.** 145714 at 53.5 s: a reset pushed the pose back 8.6 cm. The robot
  drove about 10.6 cm past P33 toward y = 0 and stopped with its body about 4.4 cm from the edge. The firmware edge
  guard refused three forward drives. No fall, no tilt, no lift.

## Data

### Inventory
All runs: slot "Alpha", 15 cm/s, dwell 0.1 s. Rectangle = P18 → P40 → P33 → P13; back-and-forth = P02 ↔ P31.

| Folder | Robot | Loop | Visits planned | Visits recorded | Run time | Ending |
|---|---|---|---|---|---|---|
| 145714 | AL-EB54 | rectangle | 18 | 17 | 846 s | done (trial) |
| 161245 | AL-EB54 | rectangle | 80 | 80 | 1536 s | done |
| 171214 | AL-EB54 | rectangle | 97 | 53 | 1694 s | rejoin cap |
| 174942 | AL-EB54 | back-and-forth | 65 | 11 | 932 s | rejoin cap |
| 181923, 181958, 182102 | none | none | none | 0 | 0 | refused: Pi card 0.54 GB free, floor 0.55 |
| 182428 | AL-EB54 | rectangle | 97 | 6 | 142 s driving | held; battery 20 % refused at re-check; Stop |
| 184347 | AL-EB54 | rectangle | 97 | 0 | none | Stop (battery 15 %; robot swapped) |
| 184907 | AL-E7DC | rectangle | 97 | 70 | 1786 s | Stop; no summary written |
| 192439 | AL-E7DC | back-and-forth | 65 | 65 | 1778 s | done, 0 holds |
| 201216 | AL-E7DC | rectangle | 97 | 39 | 1364 s | rejoin cap |
| 204345 | AL-E7DC | back-and-forth | 65 | 33 | 400 s | "done" early: P02 dropped as a hazard |
| 205641 | AL-E7DC | back-and-forth | 93 | 15 | 1059 s | rejoin cap |

- **Intended six, inferred from loop shape and length:** 161245, 171214 and 174942 (AL-EB54); 184907, 192439 and
  201216 (AL-E7DC). Only 161245 and 192439 completed.
- Which antenna layout each run used isn't in the logs.

### Driving continuity
Robots' own wheel readings (`raw.csv`). Standing = under 1 cm/s and under 4°/s; a stop = 0.5 s or more standing.

| Run | Robot | % driving | Stops per hour | Median drive | Longest drive | Time held |
|---|---|---|---|---|---|---|
| 161245 | EB54 | 73.1 | 286 | 12.1 s | 19.8 s | 12 s |
| 171214 | EB54 | 47.8 | 242 | 7.9 s | 19.9 s | 553 s |
| 174942 | EB54 | 29.6 | 166 | 2.0 s | 26.2 s | 547 s |
| 184907 | E7DC | 60.8 | 252 | 10.4 s | 19.8 s | 350 s |
| 192439 | E7DC | 82.2 | 168 | 25.1 s | 26.3 s | 0 s |
| 201216 | E7DC | 44.8 | 227 | 4.7 s | 31.1 s | 495 s |
| 205641 | E7DC | 35.4 | 190 | 2.1 s | 26.3 s | 551 s |

- A leg takes 11–25 s, so about 20–26 s is the most an unbroken drive can be. The clean runs reach it.
- Most stops in the clean runs are the wait after each turn for the camera to agree, about 1 s each.

![Run timeline](timeline_runs.png)
Each run is a row, and orange bars are holds; the four runs the code ended stop at their 11th hold.

### Stop accuracy
Re-measured from pictures taken after the wheels read under 1 cm/s (`stops_true.py`). With a 0.1 s dwell, the run's own
"miss" uses a picture from before the stop.

| | Stops | Median | 95th percentile* |
|---|---|---|---|
| Both robots (204345 left out) | 114 | 4.1 cm | 5.8 cm |
| 9 Nov, one robot | 140 | 1.1 cm | 2.2 cm |
| 30 Nov, two robots | 441 | 2.5 cm | 3.9 cm |

<sub>*95th percentile: 95 of every 100 stops were closer than this.</sub>

- The miss is past the point, along the approach: 3–4 cm on legs driven at 15 cm/s, and 1.3 cm at P33, the only point
  finished at 5 cm/s.
- The stop lead is calibrated only at 5 and 10 cm/s.

![Pose reset offsets](pose_reset_offsets.png)
At a first reset the robot's own pose is ahead of the camera's along the drive, and at the next reset it's behind:
the picture is older than the pose it's compared with.

### Safety
0 falls, 0 lifts, 0 tilts over 4° for 0.3 s or more, 1 edge-margin violation (above). Camera losses lasted 1.0–2.1 s
and were driven through on odometry: blind drives of 6–16 cm, with 1–2.5 cm median error when the camera saw the robot
again.

### Other faults in the logs
- No frames saved: the USB drive had 16 GB free and frames need 20 GB.
- Nothing uploaded: no GitHub token on the school Pi.
- The Pi ran at 82–85 °C and was throttled all day, in the good runs as well as the bad.
- The time limit was 900 s for plans of 1005–1868 s.
- Pressing Stop cut off the wrap-up, so 182428 and 184907 have no summary.

## Ranked fixes
1. Deploy the current build to the school Pi, keeping Jay-Sun's three local commits. This brings the rejoin cap off,
   the e24b stall rule, the wrap-up guard and the plan-based time limit.
2. `cam_guard()`: compare with the pose at the picture's time; derive the limit from the measured scatter (now a chosen
   6 cm / 1 s, and a designed experiment could set it: 4/6/8 cm × 0.5/1/2 s).
3. A guard reset must carry the picture forward by what the robot drove since it was taken.
4. A hazard from three refused drives must be re-checked and the point retried; never say "done" with visits dropped.
5. One battery rule for both start and rejoin.
6. Measure stop accuracy only from pictures taken after the wheels stop; calibrate the stop lead at the speed driven.
7. Make the start screen warn about frames not saved, no upload token and a full card.
8. Replace the fixed `REJOIN_WAIT_S = 90` with waiting while the robot still answers.

Items 2–8 are being built as e36.

## What's next
- Install e36 on the school Pi, after freeing the card and the USB drive and setting the GitHub token.
- Repeat the cut-short runs (171214, 174942, 201216, and the P02 ↔ P31 pair) with Jay-Sun, if his data still needs them.

## Sweep 1: new tests that may now be needed
- Simulator: one robot at 15 cm/s with pictures 0.3–0.5 s old; expect no guard resets or holds over 30 minutes.
- Simulator: a rejoin followed by re-plans at 20, 60 and 400 s; expect no false hold.
- Simulator: a short-lived obstacle at a visit point; the point must come back.
- Simulator: start under the battery floor, then one hold.
- Real table: a 10-minute run with a dwell of 1 s or more, to measure stop accuracy properly at 15 cm/s, and the stop
  lead at 15 cm/s for both robots.
- Real table: spin a robot on the spot to check the roof tag sits over its turn centre (the stop numbers assume it).

## Sweep 2: possible inaccuracies
- Which six runs were intended is inferred, not logged.
- The 64 false holds are counted from the hold message; the mechanism was confirmed in code and in 171214 only.
- Stop accuracy covers 114 of 334 stops, weighted toward longer pauses, and uses a different method from 9 and 30 Nov.
- Picture age is measured to the end of detection; the time to reach the planner isn't included.
- The split of stops by cause uses ±1 s windows chosen for this analysis.
- Tilt is measured against each run's median, not the firmware's own reference.
- Chosen numbers still in the code: the guard's 6 cm and 1 s, "3 in a minute", the 6 cm hazard radius and 3 failures,
  `REJOIN_WAIT_S` 90, retry waits, and the 900 s limit. The guard pair is worth a designed experiment; the rest should
  be derived from data or removed.
- The match to e23c is by log text and the repo's notes; commit `1fa268e` isn't in this repo.
