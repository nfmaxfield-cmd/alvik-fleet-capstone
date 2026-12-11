# Home run 10 Dec evening (e30): what bunches the robots, and why the cameras disagree

Run `20261210-193619-freeroam`: software e30 (b336423), firmware 2026-12-10e29, 3 robots, 45 min, ended at the time
cap, no falls. Compared with the e29 afternoon run (`../home-2026-12-10-e29/report.md`: 20 min, e28 firmware, the
menu, no loop). Scripts and outputs are in this folder.

## Premise
e30 made the shared counter-clockwise loop (20 cm in from the edges) the home default. Nick, watching: "They seem to be
doing very well. Sometimes they seem to all drive toward a single point and they end up bunched up." Four questions:
how continuous was the driving, what makes the robots bunch, does the edge rule fit the loop, and what are the off-plan
stops, the late-fix slow-downs and the accuracy drop?

## Data

| | e29 run (20 min) | e30 run (45 min) |
|---|---|---|
| Driving, Left / Center / Right | 37 / 49 / 68 % | **86 / 81 / 77 %** |
| Longest stretch without a stand | 5 / 32 / 111 s | **215 / 100 / 129 s** |
| Stands per robot-hour, L / C / R | 711 / 629 / 459 | **188 / 227 / 272** |
| Any pair under 40 cm | 9 % of the time | **46 %** |
| All three within 60 cm | 3 % | **28 %** |
| Failed curve searches | 256 | 1,231 (edge rule 60 %, other robots 40 %, keep-outs 0.4 %) |
| Off-plan stops | 16 | **281** |
| Within half a body of the camera | 99.5 % | **94.8 %** |
| Battery | 15–18 % an hour | 16 % an hour |

![Time on loop](../../screenshots/2026-12-10/home1210c-problem-chart-time-on-loop.png)
*Move time by what the planner sent, and where the camera saw each robot (source: moves.csv, camera_track.csv).* About
a fifth of the move time was on the loop or a lane; circling in place and escape curves took half.

![Bunching map](../../screenshots/2026-12-10/home1210c-problem-chart-bunching-map.png)
*Where two robots were closer than 40 cm and what started it, e29 against e30, with the loop and lanes drawn (source:
camera_track.csv, fallbacks.csv, breaks.csv, moves.csv).* On e30 most bunches began right after a robot found no route
piece and circled in place, in the middle of the board.

- **Bunching:** 244 bunches (median 5 s, longest 40 s).
  - 206 began just after a robot of the pair found no route piece and fell back to circling or an escape.
  - 17 began with a robot of the pair standing.
  - Only 3 began with a merge onto the loop.
  - They happen in the middle of the board (median 35 cm from the nearest side), not on the loop.

![Edge need vs loop](../../screenshots/2026-12-10/home1210c-problem-chart-edge-need-vs-loop.png)
*The edge rule's needed distance against the loop's 20 cm, and the own-vs-camera gap that widens it, e29 against e30
(source: edge_judgement.csv).* On e30 the edge rule needed more than the loop's 20 cm in 16 % of judgements, and the
own-vs-camera gap was twice e29's.

- **Edge rule against the loop:**
  - The edge rule needed a median of 18.0 cm (90th percentile 20.8 cm).
  - 101 "unsure near an edge" judgements, all from the own-vs-camera gap passing 3 cm; 94 of them within 5 cm of the
    loop.
  - 36 of the 38 hard stops were these holds.
- **Off-plan stops:**
  - 211 were triggered at 4–9.6 cm off the planned piece. That's inside the camera's own scatter while driving (the
    own-vs-camera gap is 4.8 cm at the 95th percentile and 6.3 cm at the 99th).
  - 206 of the 281 ended in a stop, costing 181 robot-seconds.

![Camera time offset](../../screenshots/2026-12-10/home1210c-problem-chart-overhead-camera-time-offset.png)
*Each camera's median distance from the robot's own pose against a shift of its time stamp (source: camera_track.csv
against follow.csv, while driving).* In the evening the overhead camera's pictures fit 0.5–0.6 s after their stamps;
the side camera's, and the afternoon's, fit at 0.

- **The overhead camera's clock:**
  - Its pictures were about 0.55 s older than stamped, for all three robots. The side camera's were not.
  - Overhead against side at the same instant: 2.5 cm (afternoon 0.8 cm).
  - That explains the doubled own-vs-camera gap, most "unsure" holds, most off-plan stops and the accuracy drop.
  - The likely cause is frames queued on the Pi (the bridge handled 5.1 pictures a second and skipped 76 %). Not
    proven.
- **Late-fix rule:** it used the odometry-trust record, 0.3–1.1 cm per cm (median 0.66), not e30's measured 0.113. That
  meant 241 slow-downs and 26 waits, 407 robot-seconds in all (5 % of robot-time).
- **Pi and heat:** pass 95th percentile about 1.0 s. Heat 79.4 °C median, 81.8 °C max, 10 minutes at 80 °C or more,
  never throttled.

<sub>95th / 99th percentile: 95 / 99 of 100 values are smaller. Pass times are estimated from 2-second
summaries.</sub>

## Conclusion (Claude's, from the logs)
- e30 drives 77–86 % of the time with long unbroken stretches, but the robots are rarely on the loop itself.
- **Bunching** is in the middle of the board: a robot that can't fit a loop piece circles in place or escapes inward,
  and the robots in there block each other's plans.
- **One timing fault explains a lot:** the overhead camera's pictures were about 0.55 s older than stamped. That drove
  the doubled own-vs-camera gap, the "unsure" holds, most off-plan stops and part of the edge rule's need.
- The late-fix rule still runs on a drift rate three to ten times the measured one.

## What's next (for the rebuild after the battery-out run's analysis; e31 is paused as work in progress)
1. Learn each camera's own time offset from the robots' odometry (built on branch e31: `MIRLT_CAM_CLOCK`), and log each
   camera's frame age in the bridge to find the cause.
2. Set the off-plan and "unsure" thresholds from the measured own-vs-camera noise (e31: `MIRLT_NOISE_GATES`).
3. Keep blocked robots on the loop instead of in the middle. Spacing on the loop alone didn't reduce bunching in the
   simulator.
4. Settle the late-fix drift with a short real A/B run.

## Sweep 1: new tests that may now be needed
- A per-camera time-stamp check logged every run.
- A simulator case with the overhead camera stamped 0.5 s early (built: `coord_bench --cam-lag`).
- A test that a robot with no loop piece never ends up in the middle of the board.
- Bunching measures in every bench run (built).
- A test that the late-fix line names where its rate came from.

## Sweep 2: possible inaccuracies
- **The 0.55 s offset** is fitted against the robots' own poses, which the fixes themselves pull. The overhead against
  side comparison agrees, but the queue-delay cause is a guess.
- **Bunch causes** take the first rule that applies within a chosen 5 s window.
- **Pass times** are estimates.
- **The e29 comparison** is a 20-minute run on other firmware and another strategy.
- **Definitions (no DOE):** the 40 cm bunch distance, the 60 cm triple and the 3 cm loop tolerance.
- **Thresholds to derive from measured noise rather than a DOE** (e31 does this): the 3 cm "unsure" tolerance and the
  4 cm off-plan trigger.
