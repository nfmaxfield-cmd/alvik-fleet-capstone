# Home battery-out run, 10–11 Dec (e30): a wheel stopped, the parking failed, the cameras stopped

Run `20261210-214834-freeroam`: Pi code e30 (b336423), firmware 2026-12-10e29, `MIRLT_SIDE_STALL=0`, 8 h cap. Driving
started at 21:53 with every battery at 68 % (not full). Nick stopped it by hand at 05:10 after 437 min. Scripts and
outputs are in this folder.

## Premise
The plan was to roam until each robot parked at 10 %. The questions:
- How do the others handle the first parked robot?
- Does anything wear down over the hours?
- Are both cameras being used?
- How much does the Pi keep up with?

Four more came from the run itself: why Center never parked, why the cameras stopped, whether parked robots should
sleep, and whether the overhead camera's time offset was back.

## Data

| Time (from 21:53) | What happened |
|---|---|
| 1,122–2,019 s | Center lost for 15 min: the camera could not tell it from Right after they met. |
| **2,036 s (22:27)** | **Center's right wheel stops turning and never turns again.** |
| 11,792 s (01:10) | Left parks at 24.6, 23.5 (10 %). |
| 12,128 s (01:16) | Right parks at 23.8, 71.1 (10 %). |
| ~13,660 s (01:41) | Center reaches 10 % and stands idle. It **never parks**. |
| 14,223–15,820 s | The last battery reports: 1–2 %. |
| **23,014 s (04:17)** | **Both cameras stop**: the recorder process ended. |

![Battery over the night](../../screenshots/2026-12-11/battery-problem-chart-battery-over-the-night.png)
*Battery per robot over the night (source: battery.csv).* Left and Right parked at 10 % and then drained to 1–2 %
because they never went to sleep; Center never parked at all.

![Center's right wheel](../../screenshots/2026-12-11/battery-problem-chart-center-right-wheel-stopped.png)
*How often each wheel turned, every 5 min (source: raw.csv).* Left's and Right's two wheels turn together all night;
Center's right wheel (dashed) never turns again after 34 minutes.

1. **Center was broken for 6½ of the 7 hours.**
   - From 22:27 its right wheel read 0 rpm while the left kept turning.
   - After that: 750 drive time-outs and about 300 "stuck" events.
   - It pivoted on the dead wheel near the bottom side for hours.
   - Nothing named the fault.
   - At the end the run saved a calibration learned from that broken driving.
2. **Center never parked at 10 %.** The park call is the last of about 20 branches in the idle loop, so an earlier
   branch held it silently. A simulator rebuild didn't reproduce the failure, so the exact branch is unproven.
3. **Parked robots never slept.** "Stop" and "sleep" are sent back to back, and the firmware refuses sleep while a run is
   going. Left and Right drained about 14 % an hour after parking, down to 1–2 %.
4. **The others against a parked robot.** The evidence is thin:
   - Right alone with Left parked, for 336 s: it drove 97 % of the time and came no closer than 27 cm.
   - Both park spots sit on the shared loop line.
   - The stuck Center was the real stress test: pairs with Center were under 40 cm apart about 27 % of the time, the
     longest bunch lasted 305 s, and robots tilted against each other 3 times.
5. **Until Left parked:**
   - Driving: Left 72 %, Center 24 %, Right 69 %.
   - Longest stretch without a stand: 199 / 107 / 192 s.
   - Hard stops: 149 (106 "unsure near an edge").
   - Bunching (a pair under 40 cm): 62 % of the time.
   - Falls: 0. Tilt trips: 8, all robot against robot, all recovered.
   - Within half a body of the camera: 91–94 %.

![Over the hours](../../screenshots/2026-12-11/battery-chart-performance-over-the-hours.png)
*Per 30 minutes until the second robot parked (source: raw.csv, events.csv, camera_track.csv against follow.csv,
pi_monitor.csv).* Nothing wore down over the hours; the overhead camera runs about 0.4 s later than the side camera all
night.

6. **No wear-down over 3+ hours:**
   - Left and Right drove 53–87 % in every half hour.
   - Hard stops: 11–30 per half hour.
   - Pass 95th percentile: 0.44–0.77 s.
   - Heat crept from 77 to 80 °C.
   - Accuracy stayed flat.
7. **The overhead camera's late stamps are steady.**
   - Its sightings fit the robot's own pose best when shifted +0.6 to +0.8 s; the side camera's at +0.2 to +0.3 s.
   - Within half a body, unshifted: overhead 80–86 %, side 98–99 %.

![Which camera saw each robot](../../screenshots/2026-12-11/battery-chart-which-camera-saw-each-robot.png)
*Share of each robot's time seen by both cameras, one, or neither (source: camera_track.csv).* Both cameras saw Left
and Right most of the time; Center was seen by the side alone a fifth of the time and by neither almost a fifth.

8. **Cameras.**
   - Wherever the overhead saw a robot, the side camera saw it too (over 88 % of the time in every square with data).
   - The limit is the Pi: the bridge skipped 73 % of the pictures it was offered, and two cores ran at about 100 %.
   - Start contrast: overhead 22–47 grey levels, side 7–11 (fine from 30).

![Cameras stop](../../screenshots/2026-12-11/battery-problem-chart-cameras-stop-0417.png)
*Robot sightings a second per camera (source: camera_track.csv).* Both end together at 04:17 when the recorder stopped.

9. **The recorder died at 04:17.**
   - The bridge logged "stream closed", then "Connection refused" for 54 min.
   - Not heat, disk or memory.
   - The cause is unproven (USB reset or a crash?). Nothing restarted the recorder.
   - Nothing was driving by then, so the robots lost nothing.
10. **Machine-learning frames.** 553 event pictures were saved, but none for the 64 lost episodes, where the detector
    needs them most. The detector model is still not installed.
11. **Heat:** 79.4 °C median, 82.3 °C max, 70 min at 80 °C or above, never throttled.

<sub>95th percentile: 95 of 100 values are at or under it. Best time shift: the shift of a camera's time stamps that
gives the smallest median distance to the robot's own pose.</sub>

## Conclusion (Claude's, from the logs)
- The battery-out test didn't happen as planned: Center's right wheel failed at 34 minutes and was never flagged.
- Parking at the floor is broken twice over: Center never parked, and parked robots never slept, so the cells ran flat.
- Parked robots sit on the loop.
- Nothing wore down over 3+ hours.
- The overhead camera's late stamps are the main reason for the accuracy gap.
- The Pi's throughput, not camera coverage, limits the cameras.
- A dead recorder isn't restarted.

## What's next
1. Check Center's right wheel by hand.
2. Don't use the calibration saved for Center at the end of this run.
3. Charge all three robots to full.
4. Build e31 resumed:
   - wheel-failure detection;
   - parking first in the idle loop, off the loop, with sleep after a confirmed stop;
   - blocked robots hold on the loop;
   - recorder restart and per-camera frame age;
   - L0 retry;
   - lost-moment frames for the detector;
   - a plan for a real A/B of the late-fix drift.

## Sweep 1: new tests that may now be needed
- A one-wheel-stopped simulator fault, flagged with a phone push.
- Every idle robot at the floor parks within a set number of ticks.
- Sleep is sent only after a confirmed stop.
- Park spots lie off the loop.
- A recorder-death fault that gets restarted.
- No calibration is saved for a robot with a stalled wheel.
- Lost moments save frames from both cameras.

## Sweep 2: possible inaccuracies
- **Center's park failure and the no-sleep cause** are inferred from absent events and drain rates.
- **The recorder's death** has no direct log.
- **Time offsets** are fitted against fused poses, in 0.1 s steps, using Left and Right only.
- **Center's "driving"** after 22:27 is mostly one-wheel pivoting.
- **Battery percentages** are the firmware's estimate.
- **Cooling** is assumed (bare Pi).
- **Analysis definitions (no DOE needed):** 40 cm bunch distance, 0.5 s coverage gap, 30-minute bins.
