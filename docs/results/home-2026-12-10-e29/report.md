# Home run 10 Dec 2026 (e29): what's left once the planner is fast

Run `20261210-131258-freeroam`: software e29 (a5764c8), firmware still 2026-12-09e28, 3 robots, 20 min, no falls or
hangs. Compared with the morning's e28 run `20261210-090937-freeroam` ([report](../home-2026-12-10-e28/report.md)).
Scripts and outputs are in this folder.

## Premise
e29 was built so a slow planner pass slows the robots instead of stopping them. Two questions: did its predictions
hold on the real Pi, and what still stops the robots (edges, or robots crowding each other)?

## Data

![Time driving](../../screenshots/2026-12-10/home1210b-feature-chart-time-driving-e28-vs-e29.png)
*Share of each robot's time driving, e28 morning run vs e29 run (first 20 min of each; source: robots' STEP/FOLLOW
logs).* Every robot drives far more on e29, and Right is close to continuous.

| | e28 (first 20 min) | e29 (20 min) |
|---|---|---|
| Driving, Left / Center / Right | 14 / 10 / 9 % | **37 / 49 / 68 %** (avg 51 %) |
| Longest stretch without a stand (whole e28 run) | 17 / 10 / 12 s | **5 / 32 / 111 s** |
| Wait from a stand's start to the next step (median) | 9.5 s | 2.1 s |
| Watchdog cuts | 57 | 0 |
| False "did not move in 0.00 s" | 124 | 0 |
| Fixes refused | 65.7 % | 0.8 % |
| Within half a body of the camera | 78.6 % | **99.50 %** (Right 98.81 %) |

![Standing by cause](../../screenshots/2026-12-10/home1210b-problem-chart-standing-by-cause-e28-vs-e29.png)
*Standing time by cause, in minutes per robot-hour (source: stops_e29.py on both runs' logs).* Waiting for the Pi
almost disappeared; most of the standing left is "no curve fits", waiting to creep.

- **No curve fits, then creep: 64 % of e29's standing.**
  - Left made **zero menu moves** in 20 minutes: 225 creeps plus a few rescue steps, all along the bottom strip.
  - Its creep-backs undo its creeps: forward creeps lost 34 cm of edge room in total and the reverses gained 30 cm.
- **Pass time on the Pi:**
  - Time-weighted median about 0.42 s (bench predicted 0.41 s).
  - 95 % about 1.1 s.
  - 15 % of passes over 0.5 s, holding 44 % of the run's time.
  - The refit Pi factor is **×50**, not ×31.35. At ×50 the bench predicts 52 % driving; the real run drove 51 %.

![Failed searches](../../screenshots/2026-12-10/home1210b-problem-chart-failed-searches-map.png)
*Where the 256 failed curve searches happened on the board, coloured by robot (source: curve_search.csv).* Almost all
of them sit along the y = 0 side, 15–45 cm from the edge.

- **Why searches failed (256: Left 199, Center 37, Right 20):**
  - **Other robots: 0.**
  - Replayed with the keep-outs alive at each moment:
    - **83 %:** the edge allowed some curves, and false camera keep-outs refused the rest.
    - **16 %:** the edge alone refused everything.
    - **2 %:** not explained.
- **The keep-outs were false.** The camera reported 46 "new objects" (3–8 cm across) between 13:15 and 13:20, all over
  the board. A median of 29 were alive at each failed search. The overhead picture shows bare plywood, so they're wood
  grain, not objects. The bridge sent no such objects on e28.
- **Late-fix holds that do nothing:** 53 of the 60 "slows to 100 %" events didn't slow anything. Reading the code, they
  probably still stop the next piece from being queued. That would explain some of the 48 "coast ran out" stops; the
  mechanism isn't tested.
- **Hard stops:** 11, none between two robots. 9 were brief "unsure near an edge" holds and 2 were "3 moves failed
  here". One of those two is missing from breaks.csv.
- **Camera lag:** picture to the bridge's answer is a median of 0.47 s (90th percentile 0.97 s). The bridge handled 3.3
  pictures a second and skipped 87 %, with cores 0 and 1 at 100 %.
- **Heat:** 76.9 °C median, 79.9 °C max, no throttling.

<sub>Time-weighted median: the pass length that half the run's time is spent inside. Real pass figures are estimated
from 2-second summaries (pi_monitor.csv); the Pi logs no per-pass list.</sub>

## Conclusion (Claude's, from the logs)
- e29's speed work did what it promised on the Pi: watchdog cuts, stale fixes and false verdicts are gone, and accuracy
  is at target.
- Driving is at 51 %, short of 60 %, because of false camera keep-outs near the sides, creeps that undo themselves, and
  late-fix holds that block the next piece.
- Robots crowding each other caused none of the failed searches in this run.

## What's next
1. Stop false camera keep-outs at home: switch the new-object keep-outs off or require them to be confirmed, and let
   them fade faster.
2. Make creeps net-inward: a creep-back must never undo the last creep.
3. No late-fix hold when it changes nothing; one error model for both the trigger and the slowdown.
4. Log refusal reasons for successful searches too, and separate keep-outs from the edge rule in curve_search.csv.
5. Take Mission Control's error-shape writing off the planner pass (29 % of slow-pass time); set the bench to ×50.

## Sweep 1: new tests that may now be needed
- A late-fix test: a scale of 1.0 sets no "late" state, and the next piece is still queued.
- A creep test: a creep followed by a creep-back ends farther from the edge.
- The brick watch on a plain textured board in the simulator: no new objects should appear.
- Every hazard writes its row to breaks.csv.
- Camera-heading steadiness before a heading reset (Left was flipped ±55° within 4.5 s).
- A bench test that includes the error-shape writing in the pass time.

## Sweep 2: possible inaccuracies
- **Pass median and 95 %** are estimates from 2-second summaries.
- **The ×50 factor** comes from 2 seeds and folds in work the bench doesn't time. Refit it on the next real run; a DOE
  isn't the right tool.
- **The replay** uses the menu's bin ends and middles, not the live random draws.
- **"No curve fits" stands** are inferred from a creep starting within 1 s.
- **The coast-ran-out link to late fixes** comes from reading the code: 21 of 48 had a late-fix row in the 15 s before.
- **Accuracy** is flattered somewhat: the robot's pose is corrected from the same camera fixes it's compared with.
- **Chosen numbers:**
  - Analysis thresholds (0.5 s minimum stand, 1 cm/s driving, 15 s link window): no DOE needed.
  - still_pause, LOOP_R 10 cm and the 5 cm camera edge bias set the edge band: a DOE is worth it.
