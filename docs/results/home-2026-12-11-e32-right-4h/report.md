# Home run 11 Dec 19:05 (e32): Right alone for 4 hours

Run `20261211-190551-freeroam`: software e32 (1d45c2b), firmware 2026-12-11e32, Right alone, 4.0 h (time cap). No falls
and no tilts. Compared with the 12:40 run (Right alone, 30 min, e31c-2). Scripts and outputs are in this folder.

## Premise
The proof run: does continuous driving hold for 4 hours, and does each e32 feature work on the real board?

## Data

![Four hours](../../screenshots/2026-12-11/home1211c-problem-chart-four-hours-roaming-then-stuck.png)
*Share of each half hour by kind of move, with the robot's own-wheel driving share (source: moves.csv, raw.csv).* Right
roamed for 67.6 min, then made only creeps and out-and-backs.

| | 12:40 (30 min) | **Roaming, 0–67.6 min** | Stuck, 67.6–240 min |
|---|---|---|---|
| Driving | 97.9 % | **98.8 %** at 8.9 cm/s | 72 % at 2.5 cm/s, no roaming |
| Longest drive | 456 s | **1,451 s** | 78 s |
| Stands per hour | 20 | **6.2** | 394 |
| Overhead / side within half a body | 97.0 / 99.7 % | **98.1 / 99.8 %** | 91.5 / 91.7 % |

<sub>Within half a body: the camera's sighting is within 4.75 cm of the robot's own fused pose.</sub>

- **Nothing physical wore down:**
  - wheel balance straight-line 0.0 % in every half hour;
  - heat max 79.9 °C, throttle flags 0x0 at start and end;
  - pass 95th percentile 46–60 ms;
  - battery 17 % an hour (96 → 28 %).

![False stalls](../../screenshots/2026-12-11/home1211c-problem-chart-false-stall-calls-inner-wheel.png)
*Both wheels' rpm and the gyro around each STALL call (source: stalls.csv, raw.csv).* Each time the left wheel was the
still inner wheel of a tight turn, and it turned again right after the halt.

- **Stall protection: 5 Pi calls, all false. 0 firmware cuts.**
  - Each call was the inner wheel standing still in a tight escape or loop turn. The firmware's own cut, which knows
    the commanded speed, never fired.
  - Two calls came 85 s apart; one more within 2 minutes would have parked a healthy Right as a "failed wheel".

![Healthy stops](../../screenshots/2026-12-11/home1211c-problem-chart-healthy-one-wheel-stops-vs-guard.png)
*How long one wheel read still while the other turned, over 4 h of a healthy robot (source: raw.csv).* Seven healthy
stops lasted 1.0–1.5 s, past the guard's 1.0 s limit.

- **Health dance:** passed at the start, both wheels tested (449 rows). It's the first health check that really
  checked the wheels.

![Clock](../../screenshots/2026-12-11/home1211c-problem-chart-camera-clock-jump-accuracy.png)
*Accuracy and both camera clocks per 10 min (source: camera_track.csv against follow.csv, camera.csv, events.csv).*
Accuracy held at 99–100 % until the old one-camera clock jumped at 215.7 min.

- **Camera clocks:**
  - The new smoothing tracked the measured offset in 8 of 8 windows while roaming. It wandered during the tiny creeps.
  - The **old one-camera clock** locked onto a false −2.9 s fit at the edge of its search, while Right repeated small
    out-and-backs. Accuracy fell to about 45 % for the last 25 minutes, followed by false verdicts and keep-outs.
- **The deadlock** (Claude's reading of code and logs):
  1. At 67.6 min a 44° heading re-set asked for a heading check.
  2. Its check crawl was ended by a halt from a cross-timed dropped piece.
  3. The check stayed at stage "crawl" for good. That stage has no branch and no timeout, and it blocks roaming.
  4. Never-still creeps kept Right moving, so no hang alarm fired.
- **Heading gate:**
  - 5 re-sets while roaming (4.4 per hour), 0 side-camera resets made, 51 refused.
  - No U-turn; Right's own pose was never more than 10 cm from the camera's.
- **Camera bias learning didn't learn anything** (no events, no file). Offline, the cameras' standing gap was 0.8 cm.
  A bias per 30 cm square would lift the overhead camera to 99.0 %.
- **Slip calls:** still false, 184 per hour while roaming. A tilt gate would cut them about 130-fold.
- **Smaller faults:**
  - 54 lost piece or step reports;
  - 1 watchdog stop;
  - heading.csv refusal rows lose their text (a missing column).

## Conclusion (Claude's, from the logs)
- **The first 67.6 min are the best roaming yet:** 98.8 % driving, a 24-minute unbroken drive, 6 stands an hour, and
  98 / 99.8 % accuracy.
- **The 4-hour proof failed on two software faults,** not hardware or heat: a heading check left stuck, and the old
  one-camera clock locking onto a false fit.
- **The stall guard calls tight-turn inner wheels stalls.**
- **The health dance works.**
- **Camera bias learning didn't run.**

## What's next (build e33)
1. **Heading-check deadlock:**
   - Any end of a crawl resets the check.
   - A stage with no crawl running restarts the check.
   - A heading doubt can't block roaming beyond a few checks.
   - An alarm and push for "no roaming for N minutes".
   - Replay this run's case on the bench.
2. **Stall guard:** judge a wheel only when it was commanded at least 5 rpm. The firmware logs its commanded rpm in the
   RAW rows. Until then, no Pi single-wheel calls.
3. **Old one-camera clock:** refuse values that make fixes arrive before they were taken, and fits at the search's edge.
   Don't fit on out-and-backs. Or switch it off while the per-camera smoothing runs.
4. **Heading, open from 12:40:** no heading from a curved chord, the start of a reverse, or right after a contact
   call. Re-identify a parked robot moved by hand.
5. **The rest:**
   - the slip tilt gate;
   - the off-plan trigger from speed and scatter;
   - camera bias learned along and across the track, and finding out why it never learned.

Then a 30-minute run, then the 4-hour proof again.

## Sweep 1: new tests that may now be needed
- A crawl ended by a dropped piece doesn't leave the heading check stuck.
- Roaming always returns.
- The old clock never applies a value that makes fixes arrive before they were taken, on out-and-back motion.
- No stall call on an inner wheel commanded under 5 rpm (replay the 5 calls).
- The bias learner learns from brief standing.
- The heading.csv rows keep their text.
- A hang alarm on "moving but not roaming".

## Sweep 2: possible inaccuracies
- **Accuracy** is measured against a fused pose that uses the cameras.
- **The deadlock's cause** is Claude's reading, not yet confirmed on the bench.
- **"Commanded under 5 rpm"** is inferred from the firmware cut and the gyro.
- **One robot, one run.**
- **Chosen numbers where a DOE on the board is worth it:** `STALL_GUARD_S` 1.0 s (healthy stops reach 1.49 s), 3
  calls in 120 s, the 5 cm side-reset minimum.
- **Numbers that should be derived from data instead:** the old clock's ±3 s search, its 5-fit rule, the 2.5° slip tilt
  line.
