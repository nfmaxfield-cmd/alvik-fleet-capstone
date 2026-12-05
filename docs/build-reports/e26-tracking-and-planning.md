# e26: tracking and planning rebuilt for smooth, continuous motion (5 Dec 2026)

Step 4 of `docs/build-plans/e26-plan.md`: build the tracking audit's and the planning audit's recommended designs.
Everything below is offline (the simulator and the test suites); nothing touched a robot, a Pi or a camera. Every
replaced behaviour is behind a Safety-group switch with the old way one value away.

**Measured** = from a simulator run or a test here. **Estimate** = the build machine x 5 (the Pi factor, never
measured; Nick's step 1 measures it). **Claude's reading** = my own conclusion, not the team's.

## Premise

The goal (e26 plan, Nick 4 Dec): drop robots on an unknown table, point cameras at it, click four corners, and the
fleet calibrates itself and keeps track of every robot continuously and accurately, driving smoothly at the fastest
speed its accuracy allows, never in the same place at the same time, never stopping without a real, measured reason.

The audits found (4 Dec night run, e25 on the Pi): one free-roam process pinned to one core carried about 1.6 cores
of work, so its pass took 2.46 s (slowest pass per 2 s reading); fixes reached the robots 1.8 s old and 80-83 % were
refused; the watchdog was stretched and every drive slowed to 1.6 cm/s; robots drove 18.6 % of the time.

**Nick's answers, 5 Dec 2026, 05:50** (quoted as the coordinator passed them on; they are this build's defaults):

1. *School edge margin:* "derive it from a fall risk of about 1 in 1,000 edge moves, using the measured position error
   and stopping distance. Make the risk level a Safety group value (chosen; DOE note), and report the resulting margin
   in cm next to today's hand-set margin."
2. *Accuracy target:* "while seen, the robot is camera-checked to within half a body 99 % of the time; while blind,
   it carries an honest error bound kept clear of every edge." And: "I'm ready for us to start eliminating slowdowns
   and stops wherever possible, trusting our calibrated commands. Figure out how to make that possible."
3. *School Visit points:* Jay-Sun is essentially done with his thesis and agrees to switch to Nick's needs: choose
   whatever best serves smooth, fast, continuous driving; the only deliberate stops are brief ones to mark arrival; a
   point inside the edge margin is reached at the nearest safe spot and counted, with the offset logged; the old
   Visit-points behaviour behind a switch; RFID stays OFF for any Jay-Sun run.

## Data

### 1. The simulator now reproduces the night (step 0; gates G11 / P11)

`tools/fleet/e26_sim.py` puts the night on the hard simulator: the delay chain (4.5 sightings a robot a second, picture
age median 0.35 s / 90 % 0.60 s), fixes and robot rows read only between the controller's passes, the real forward
rule, heavy-tailed camera noise (median 0.6, 99 % 3.9 cm), dead-reckoning drift fitted to the night's blind curve
(99 %: 4.7 cm at 7.5 cm, 12.3 cm at 70 cm; night 5.8 / 12.4), gyro yaw jumps, hand moves, the night's drop map (8
strips + the 4,700 cm2 of drop the night held, reconstructed along the sides), and the Pi's loop from a CPU model
(`tools/fleet/e26_timing.py`: each part's measured cost x 5; a core over 100 % is saturated and runs the night's
measured pass).

| e25b code on the night simulator (4 seeds x 30 min) | Night, measured | Simulator | Gate (S6 / P11) |
|---|---|---|---|
| Planner pass (slowest per 2 s reading), median | 2.46 s | 2.39 s | pass (+-30 %) |
| Fix age when forwarded, median | 1.83-1.88 s | 1.96 s | - |
| Picture to planner, 90 % | 3.69 s | 3.70 s | - |
| Speed when moving (own wheels), median | 1.6 cm/s | 1.86 cm/s | pass (+-30 %) |
| Fixes refused by the robots | 80-83 % | 93.7 % | **fail by 0.7 points** (+-10) |
| Driving share | 18.6 % | 29.3 % | **fail** (+-5 points) |

<sub>"Median" = the middle value; "90 %" = 90 of 100 values are at or under it.</sub>

The delay chain and the slow drives are reproduced; the simulator is **optimistic by about 11 points of driving**.
*Claude's reading:* the night lost about 10 % of its robot-time to one incident the simulator does not have (Right's
wrong heading and 42-minute hang, N3), and its idle share (34.4 %) is matched (34.6 %); the gap is in self-rescue and
held time. e26's before/after numbers below are on this same simulator, so they compare like with like, but absolute
driving shares are likely high.

### 2. Before and after, the night simulator (4 seeds x 30 min, old firmware 2026-11-05d)

![night before after](../screenshots/2026-12-05/e26-feature-chart-night-before-after.png)

Each dot is one 30-minute simulated night; e26 drives more of the time, about 2.7 times faster, on fixes 0.4 s old
instead of 2 s.

| Measure | e25b | after step 1 (newest fix) | after step 2 (CPU) | **e26** |
|---|---|---|---|---|
| Driving share | 29.3 % | 31.0 % | 52.4 % | **47.9 %** |
| Speed when moving, median | 1.86 cm/s | 2.02 | 5.23 | **5.03 cm/s** |
| Planner pass, median (slowest per 2 s) | 1.65 s (2.39) | 1.6 (2.39) | 0.05 (0.5) | **0.05 s (0.51)** |
| Fix age when forwarded, median / 99 % | 1.96 / 7.9 s | 0.5 / 1.3 | 0.4 / 1.0 | **0.4 / 0.9 s** |
| Fixes refused by the robots | 93.7 % | 18.2 % | 14.8 % | **16.2 %** (mostly the 3 cm gate) |
| Drives scaled for the watchdog | x 0.27 | x 0.25 | x 1.0 | **x 1.0** |
| Moves cut by the watchdog | 9.9 % | - | - | **0 %** |
| Idle (standing, nothing queued) | 34.6 % | 34.8 % | 9.5 % | **8.6 %** |
| "Late fixes" waits / slow-downs | 393 / 255 | - | - | **87 / 580** |
| Body contacts, falls | 0, 0 | 0, 0 | 0, 0 | **0, 0** |
| Hangs (seconds hung) | 2 | - | - | **9 (one of 615 s, seed 1)** |

Steps 1 and 2 are each with the later e26 parts switched to their old way (runs in `docs/results/e26-dec05/runs/`).
The loop fix (step 2: refits 830 -> 69 in the same run, frames in their own process) is where most of the gain is, as
the planning audit predicted.

### 3. Every gate, before and after

GATES_TABLE

### 4. What is left of the stops and slow-downs (Nick's answer 2)

![stops by reason](../screenshots/2026-12-05/e26-problem-chart-stops-left-by-reason.png)

Each bar is how many times a robot's speed fell to zero for that reason in the four simulated nights; e26 makes many
more, shorter moves, so its counts are higher while its standing time is far lower.

STOPS_TABLE

### 5. What changed (each behind a switch; old behaviour one value away)

SWITCH_TABLE

## Conclusion

CONCLUSION

## What's next

NEXT

## Questions for Nick

QUESTIONS

## Sweep 1: new tests that may now be needed

SWEEP1

## Sweep 2: possible inaccuracies

SWEEP2

## Nick's steps

STEPS

## Appendix A: how to reproduce

APPX_A

## Appendix B: the CPU model and the Pi factor

APPX_B
