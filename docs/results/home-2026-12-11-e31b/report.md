# Home run 11 Dec 08:31 (e31b): did e31 help, and was Left's wheel really fine?

Run `20261211-083107-freeroam`: software e31b (8f8aecf), firmware e29. Left and Right roamed for 22 min. Center was
parked from the start (calibration failed, dead right wheel). The run ended in the parking crash at 1325.6 s (fixed in
e31c). It is compared with the e30 evening run (45 min, 3 robots) per roaming robot-hour. Scripts and outputs are in
this folder.

## Premise
Four questions: did e31's features help, how did the two roamers handle the parked Center, why did the 16–24° heading
re-sets happen, and what else went wrong?

## Data

| | e30 (L / C / R) | e31b (L / R) |
|---|---|---|
| Driving share | 86 / 81 / 77 % | 81 / 83 % |
| Longest unbroken drive | 215 / 100 / 129 s | 201 / 180 s |
| Standing time per robot-hour | 469 s | **300 s** |
| Hard stops per robot-hour | 16.9 | **10.9** |
| Overhead camera within half a body | 94.1 % | 95.3 % (96.9 % while the clock was steady) |
| Side camera within half a body | 99.5 % | 99.3 % |
| Pass 95th percentile (median) | 534 ms | **136 ms** |
| Late-fix slow-downs per robot-hour | 126 | **24.5** |
| Max heat | 81.8 °C | 80.3 °C (no throttle flag) |

![Interruptions](../../screenshots/2026-12-11/home1211a-feature-chart-interruptions-e30-vs-e31b.png)
*Interruptions per roaming robot-hour, e31b against e30 (source: events.csv, breaks.csv, edge_judgement.csv,
late_fix.csv).* Every kind fell; late-fix slow-downs and stall calls fell most.

- **Noise gates:** "off its piece" stops fell from 94 to 33 per robot-hour, and "unsure" holds from 16 to 9.5.
- **Net stall check:** false stall calls fell from 36.5 to 4.1 per robot-hour.
- **Front floor:** it learned each robot's floor band, and no false keep-out was kept for the run.
- **The parked Center:**
  - Its keep-out sat within 2.5 cm of where Center really was.
  - Neither roamer touched it: the closest middle-to-middle distances were 18.1 and 16.4 cm.
  - Left and Right were under 40 cm apart 28.7 % of the time.

![Camera clock](../../screenshots/2026-12-11/home1211a-feature-chart-camera-clock.png)
*How late the overhead camera's pictures are compared with the side camera's: measured afterwards from the logs against
what the run applied live (source: camera_track.csv against follow.csv; events.csv).* The real offset sat near 0.65 s
all run, while the applied value wandered from 0.30 to 0.95 s.

- **Camera clock:**
  - The real offset was steady at about 0.65 s. The live correction wandered from 0.30 to 0.95 s and swapped its
    reference camera once.
  - A fixed 0.6 s would have done slightly better.
  - Fitting the clock takes 72 % of the time inside the rare slow passes.
- **The cameras disagree by 2.2 cm even when the robots stand still.** That's a position error between the two floor
  calibrations (from 30 Oct), not timing, and it's what keeps the overhead camera under 99 %. This corrects the e30
  report.

![Heading check noise](../../screenshots/2026-12-11/home1211a-problem-chart-heading-check-noise.png)
*The heading check's reading every second of driving while nothing is wrong, with the run's 1.5 s track against a 3 s
track (source: camera_track.csv against follow.csv).* With 1.5 s the 95th percentile already crosses the 15° re-set
line; with 3 s it stays well under.

- **Heading re-sets:**
  - 20 in all, with errors of 15–33°, 19 of them while the robot was turning.
  - The course check uses only 1.5 s of camera track, a 4–6 cm chord, and a fixed 15° line.
  - Noise alone crosses that line in 5.4 % of driving seconds. A 3 s track would cut that to 1 %.

![Left wheel](../../screenshots/2026-12-11/home1211a-problem-chart-left-wheel-stall.png)
*Left's own wheel speeds, gyro and distance to the parked Center, 1100–1330 s (source: raw.csv, camera_track.csv).*
The left wheel sits at 0 rpm from 1262 s while the right wheel turns and the gyro shows the robot pivoting, 19–25 cm
from Center.

- **Left's "failed left wheel" was real** (Claude's conclusion, correcting the earlier reading):
  - From 1262 s its left encoder never moved, while the right wheel turned 1,048°.
  - The gyro shows the body pivoting on the left wheel, and the camera confirms it.
  - Left was 19–25 cm from Center, so not pressed against it; its front stops saw Center's face. There was an earlier
    7 s freeze at 1119 s.
  - The 09:45 run then failed Left's calibration with "spin timed out", the same as Center's dead wheel.
- **A wrong 161° heading reset at 1123 s:** the side camera judged Left's heading from 1.1 cm of motion while Left
  pivoted on the stalled wheel.
- **Other problems:**
  - The health check did nothing: the firmware refused its turns.
  - No phone pushes: no ntfy topic was set.
  - Left's odometry-trust record was saved even though its wheel failed.

<sub>Robot-hour: one roaming robot for one hour. 95th percentile: 95 of 100 values are smaller.</sub>

## Conclusion (Claude's, from the logs)
- The e31 features did what they were built for: fewer stops and holds, almost no false stall calls, no kept false
  keep-outs, and faster passes.
- The clock correction is jumpy.
- The heading re-sets are noise in a too-short check.
- The accuracy gap is a 2.2 cm calibration error between the cameras.
- **Two of the three robots now have wheel faults.**

## What's next
1. **Wheels:**
   - Dance-test and cool-down-test Left and Center.
   - The wheel check excuses a window only when both wheels were held (done: e31c-2, a8dbd45).
   - Make the health check work.
   - No odometry-trust save for a robot with a failed wheel.
   - Stall protection, so a robot never keeps pushing.
2. **Heading check:** a 3 s track with a noise-derived threshold. Side-camera resets need enough motion, both cameras
   agreeing, and forward driving.
3. **Camera clock:** smoothed, rate-limited, no reference swap, and fitted outside the planner's pass.
4. **Camera position bias:** fix it by recalibration, or learn it online.
5. **A 20-minute rerun** with three checked robots and phone pushes set up.

## Sweep 1: new tests that may now be needed
- Replay Left's rows through the e31c-2 wheel check.
- A wheel that stalls, frees itself and stalls again.
- A side-camera heading reset from short motion during a one-wheel pivot.
- The clock against a constant noisy offset.
- Course-check false re-sets per hour at 1.5 s and 3 s.
- The camera-to-camera bias measured every run.
- The health check against firmware that refuses turns.

## Sweep 2: possible inaccuracies
- **The pivot check** uses a 9.6 cm track and 3.4 cm wheel from the Alvik drawing. A measurement would be better than a
  DOE.
- **The course errors** are rebuilt from follow.csv and matched the live values in only about 5 of 18 events.
- **The offsets** are fitted against fused poses.
- **The comparison** sets 2 roamers plus a parked robot against 3 roamers.
- **Live values that should be derived from data, not set by a DOE:** the course window 1.5 s and the 15° reset.
- **The wheel ratio 0.28** can now be re-derived from a second real failure.
