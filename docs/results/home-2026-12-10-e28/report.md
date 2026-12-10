# Home run 10 Dec 2026 (e28): why the robots stop after every move

Run folder: `20261210-090937-freeroam` (home board, three robots, firmware 2026-12-09e28, software e28 + audit fixes
A1/A2). Roaming 09:14:55–10:18:10 (63 min), stopped by hand to analyse and rebuild. Scripts and their output are in
this folder; charts are in `docs/screenshots/2026-12-10/`.

## Premise
e28 was built to cut the fall risks of the 5 Dec 4-hour run and to start learning each robot's steady odometry error.
Nick watched the robots stop after every move and asked why.

## Data
| | Left | Center | Right |
|---|---|---|---|
| Time standing | most of the run (81 % over the three robots) | lost ~21 min to false "did not move" hazards | hung 09:57:42–10:17:25 at the bottom side, lifted by Nick at 10:17:24 |

- **Planner pass: median 6.9 s** with three robots roaming (the e28 gate's mark is 0.5 s). Each move is booked only as
  far as the horizon reaches, so when a pass takes 6.9 s the horizon runs out and the robot stops and waits.
  Knock-on: 55 watchdog cuts, fixes forwarded 2.8 s late, 52–75 % of fixes refused by the robots as too old.
- **Where the slow passes spent their time** (pass_profile.txt): reading the robots' raw lines into the filter
  (numpy inverses) 46 %, camera fixes 26 %, the tick 26 % (of which the edge check's distance call 13.9 %).
- **Stale clock:** the pass's time stamp was taken before the slow part, so a step that did run looked like it lasted
  "0.00 s" — 124 false "did not move" verdicts, each turned into a hazard.
- **Right's heading** was 90–135° wrong; the never-still creeps walked it 43 cm to the bottom side, where it hung.
  55 hung tries, none freed it. The tilt escape never triggered (no row met forward + tail-low > 4.1°).
- **Slip watch:** 1 real, 14 false. **Edge-worse settle:** never triggered. **Falls / contacts:** none.
- **Learned values:** the learner's gyro is in integrated-rate units; the robots' library yaw is 0.913–0.926 × that
  (177 / 107 / 38 turns). Learned ≈0.99 is therefore the 1.075 already in force, not a change. Saving it as it stands
  would put back an ~8 % heading error.
- **Left's calibration look:** its roll was skipped because the live front check read the floor (33 of 73 frames under
  20 cm after the turn) — the floor reading, not a real obstacle (fixed on branch `rollfix`).

<sub>Median: the middle value when all passes are sorted; half were slower.</sub>

## Conclusion
The stop-go is a speed problem in the planner on the Pi, not a robot or camera problem: the robots are told to stop
because the next move is not ready in time. Fixing the pass time (and the stale clock it causes) should remove most of
the standing. Right's hang is a separate heading problem near a side. *(Claude's conclusion from the logs.)*

## What's next (in order)
1. Speed up the pass: batch raw lines per robot per pass, scalar updates in place of numpy inverses, cached edge
   distances. Gate: three-robot pass ≤ 1 s median in the simulator on Pi-like load.
2. Take the pass clock after the slow part; time steps by the robot's own step time.
3. Book moves further ahead and let the firmware carry on smoothly at the end of the horizon, so a slow pass slows a
   robot instead of stopping it.
4. Heading near a side: a trusted camera heading > 30° off resets the heading; creeps go back along the camera track.
5. Steady learner: log-only until the units are converted (done: `MIRLT_STEADY_LEARN=log`, e28c).

## Sweep 1 — new tests that may now be needed
- A pass-time test under three-robot load that fails at today's 6.9 s.
- A test that a slow pass never produces a "0.00 s" step verdict.
- A units test: learned gyro converted by library yaw / rate before any save.

## Sweep 2 — possible inaccuracies
- The 0.5 s and 1 s pass marks are chosen, not derived; a DOE on horizon length vs pass time should set them.
- The 81 % standing share counts a robot as standing at under 0.5 cm/s (chosen).
- The profile samples only passes slower than 0.5 s, so fast passes' costs are not in the shares.
- The library-yaw ratio is a median over turns; Right's 38 turns make its value the least sure.
