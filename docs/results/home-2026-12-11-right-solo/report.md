# Home run 11 Dec 12:40 (e31c-2): Right alone, the best case for continuous driving

Run `20261211-124014-freeroam`: software e31c-2 (a8dbd45), firmware e29, Right alone for 30 min (time cap). Left and
Center were off the board with intermittent dead wheels. No falls. Compared per roaming robot-hour with e31b (08:31, 2
roamers + parked Center) and e30 (10 Dec, 3 robots). Scripts and outputs are in this folder.

## Premise
With one healthy robot and an empty board, how close does the program get to "done"? Also: was the camera clock behind
the early "slip" calls Nick saw, and are Right's wheels healthy?

## Data

| | e30 | e31b | **Right alone** |
|---|---|---|---|
| Driving share | 77–86 % | 81–83 % | **97.9 %** |
| Speed while driving (median) | 4.0–4.3 cm/s | 2.6–4.3 cm/s | **8.9 cm/s** |
| Longest unbroken drive | 215 s | 201 s | **456 s** |
| Stands per robot-hour | 188–272 | about 240 | **20** |
| Hard stops per robot-hour | 16.9 | 10.9 | 10.0 (5 holds, 2.2 s in all) |
| Overhead / side within half a body | 94.1 / 99.5 % | 95.3 / 99.3 % | **97.0 / 99.7 %** |
| Pass 95th percentile | 534 ms | 136 ms | **52 ms** |
| Slip calls per robot-hour | 2.7 | 2.7 | **248** |

![Interruptions](../../screenshots/2026-12-11/home1211b-feature-chart-interruptions-three-runs.png)
*Interruptions per roaming robot-hour in three home runs (source: each run's events.csv, breaks.csv,
edge_judgement.csv).* Everything is level with or below e31b except off-plan halts and slip calls.

![Camera clock](../../screenshots/2026-12-11/home1211b-feature-chart-camera-clock-steady.png)
*How late the overhead camera's pictures are against the side camera's, applied live against measured afterwards per
minute (source: camera_track.csv against follow.csv; events.csv).* The live correction now follows the measurements
closely.

- **Camera clock:**
  - It settled in 55 s and held steady at 0.20–0.30 s, within 0.05 s of the measured value in 26 of 30 minutes.
  - No reference swap.
  - The overhead camera went from 84 % within half a body before the first correction to 97.5 % after it.

![Slip calls](../../screenshots/2026-12-11/home1211b-problem-chart-slip-calls-camera-saw-it-drive.png)
*Each slip call by Right's own wheel travel against the side camera's travel over the 2 s before, with random driving
moments in grey (source: events.csv, raw.csv, camera_track.csv).* The slip calls sit among normal driving: the camera
saw Right move.

- **Slip calls: 124, false, and not the clock.**
  - They came at about 4 a minute all run, before and after the clock corrections.
  - In 121 of them the camera saw Right drive normally. 116 had a "tilted" sign: at twice the usual speed, Right's tilt
    reading crossed the 2.5° line.
  - Cost: small.
- **Camera accuracy:** a position bias learned per 30 cm square would lift the overhead from 96.8 % to 98.8 %. Part of
  what it learns along a one-way loop is leftover timing, not position. The gap between the cameras with Right
  standing still was 1.7 cm (was 2.2 cm).

![Heading noise](../../screenshots/2026-12-11/home1211b-problem-chart-heading-check-noise-solo.png)
*Share of steady-driving seconds whose heading check reads above each value, with 1.5 s and 3 s of camera track
(source: camera_track.csv against follow.csv).* At the 15° re-set line, 3 s of track cuts false readings about
threefold.

![U-turn](../../screenshots/2026-12-11/home1211b-problem-chart-u-turn-after-spot-turn.png)
*Both cameras' track of Right against its own pose, 515–534 s (source: camera_track.csv, follow.csv).* The cameras show
a clockwise loop toward the bottom edge while Right's own pose went the other way.

- **The heading chain:**
  - At 520 s a heading was set from the chord of a curved crawl. A spot turn and a drive then circled about 220°
    toward the bottom edge.
  - Right's own position was 24 cm off for about 10 s, and its true camera sightings were refused.
  - It ended 13 cm from the edge. No fall.
  - A second, wrong reset came right after a contact call during a tight turn.
- **Right's wheels are healthy:** no stall of 3 s or more, and the two wheels balanced within 0 % straight-line. The
  health check still did nothing ("no wheel rows").
- **Edge holds:** 5, totalling 2.2 s. The edge rule needed more than the loop's 20 cm in 4 % of judgements (e30: 16 %).
- **Heat and battery:** 79.4 °C max, no throttle. Battery 17.8 % an hour at the faster speed.

<sub>Robot-hour: one roaming robot for one hour. 95th percentile: 95 of 100 values are smaller.</sub>

## Conclusion (Claude's, from the logs)
- **Alone, the program meets most of "done":** 98 % driving, 0.4 % standing, no tilts or falls, and the side camera at
  99.7 %.
- **The overhead camera, at 97 %, is the one target missed.**
- **The camera clock is solved on this run.**
- **The slip calls are false,** caused by speed shaking the tilt reading.
- **The real problem is a heading set from a curved crawl,** which can send a robot the wrong way.
- These are best-case figures, not three-robot figures.

## What's next
1. **Slip rule:** count tilt only while standing or slow, or measure it against the robot's own driving noise. The
   camera-stand test should compare like windows.
2. **Heading:**
   - No heading set from a curved chord, from the first 0.5 s of a reverse, or right after a contact call.
   - Replay the 520–531 s case on the bench.
3. **Overhead accuracy:** learn the camera bias across and along the track separately, so it doesn't absorb timing.
4. **Off-plan trigger:** derived from speed and scatter (128 short halts per robot-hour now).
5. **Three robots:** a working health check, stall protection (e32), dance-tested robots, then a 20–30 minute run.

## Sweep 1: new tests that may now be needed
- No slip calls at 9 cm/s from normal tilt noise.
- A curved-crawl chord is not taken as a heading.
- Replay the U-turn on the deterministic bench.
- No heading reset at the start of a reverse or after a contact call.
- No contact call on a tight turn with nothing near.
- The health check never passes with "no wheel rows".
- Camera bias learned on a one-way loop doesn't absorb timing.

## Sweep 2: possible inaccuracies
- **Accuracy and bias** are measured against a fused pose that uses the cameras.
- **The slip replay** is approximate.
- **cam_sd isn't logged.**
- **Wheel track and wheel size** come from the drawing.
- **The U-turn's cause** is Claude's reading.
- **These are best-case figures** from one robot, a fast run, 30 min.
- **Thresholds to derive from data rather than a DOE:** the 2.5° slip tilt line, the 15° heading reset, the 1.5 s
  course window and the off-plan trigger.
- **Analysis definitions (no DOE):** the 2 s window and "half the travel".
