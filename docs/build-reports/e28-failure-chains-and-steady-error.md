# e28: the 5 Dec 4-hour run's failure chains, and steady odometry error

**Measured** = read from simulator runs, tests or logs. ***Claude's reading*** = my own conclusion, marked; nobody on
the team has checked it.

Status: branch `e28` (6ade56c), **not merged to main**: four of seven gates fail. Item 8 (the usable-area audit's quick
fixes and e27) is on `e28-item8` (7da6d41), built on top of e28.

## Headline

1. **e28 is built and pushed but not merged.** Four of the seven gates fail; three of those depend on one simulator
   change (point 3).
2. **The steady error is mostly the gyro.** On all three robots, in all three runs, the gyro misses 6-8 % of every turn
   (gyro_scale 1.06-1.08). Center and Right ran on "out of the box" values (1.0). e28 learns this and loads it on the
   robot at every start.
3. **The simulator's wheel readings were wrong, and fixing them changed the baseline.** Its RAW speed was the speed at
   one instant divided by a fixed 0.1 s, while rows come 0.10-0.15 s apart, so counted distance read up to 50 % high on
   some rows. The learner could not converge until this was fixed. After the fix the night sim drives about 2.7 points
   less, and carry_edge and pair_hand fail on 4 seeds that pass on main's RAW model.
4. **What works in the simulator:** a robot slipping while tilted stays where the camera sees it and the others keep
   driving (slip_seen 0/3 -> 3/3); a tail-low robot escapes past its own edge guard on the new firmware; a side-low hang
   never stands longer than 1.8 s.

## Premise

- Nick, 9 Dec 14:10: "Build e28 first, then run." A hung robot keeps making small tries ("it's okay if they fall"). The
  tilt escape may pass the front edge guard only while tail-low, for a capped distance. Near an edge, plan with the worse
  of belief and camera, settle it with a test move, and catch slip.
- Nick, 9 Dec 14:18: "Let's get steady error as close to 0 as possible."
- The run this answers: `docs/results/home-2026-12-05-4h/report.md`.
- Before = e28's code with every e28 switch at its old value, firmware 2026-12-04e25. After = defaults on firmware
  2026-12-09e28. Main's own code was also run for the night sim and the hand-move cases. Nothing ran on robots, the Pi
  or the cameras.

## Data

### 1. What was built (each behind a Safety group switch; the old way is one value away)

| # | Switch (default / old) | What it does now |
|---|---|---|
| 1 | `MIRLT_SLIP_WATCH` camera / off | Camera sees the robot standing at its last fix for 3 sightings, its wheels drove at least the camera's "it moved" distance, and it is tilted: a slip. Its belief stays at the camera's spot, a lost robot is found there, and while it slips its doubt, reflex bubble, width and reservation are the camera's own. A lost robot the camera keeps seeing at one spot is small for the others' reflex. |
| 2 | `MIRLT_EDGE_WORSE` worse / belief | Near an edge, every move must pass the edge rule both where the robot believes it is and at the camera's newest sighting, refused or not. |
| 2 | `MIRLT_EDGE_SETTLE` 1 / 0 | A tiny out-and-back, out leg inward at both places: if the sighting moves with it the camera wins, else the belief wins. Not for a lost robot or one whose heading is unknown. |
| 3 | `MIRLT_RESCUE_EDGE` inward / old | Within the margin, out-and-backs, steps and nudges never end nearer a side at any estimate; a search turn near a side becomes a straight nudge; a walk toward a side the camera sees is stepped back. |
| 4 | `MIRLT_HUNG_TRIES` always / hold | No "safe" try left: one small try per pause anyway, in the robot's own frame, ranked by its tilt (side-low included). |
| 5 | `MIRLT_TILT_ESCAPE_EDGE` 1 / 0, firmware **2026-12-09e28** | Tilted over 4.1 deg with the tail low: a straight forward drive passes the front edge guard for at most 7.2 cm (half the body 4.75 + bumper lip 1.0, chosen + stop at 5 cm/s 1.45). |
| 6 | `MIRLT_PASS_PROFILE` slow / off | A stack sampler writes the top functions of every planner pass over 0.5 s to `pass_profile.txt`. Curve reservations now built as whole arrays (tested identical). |
| 7 | `MIRLT_HEADING_HAZARD` 1 / 0 | Beside a standing robot, the heading check's crawl is shortened to the real room. |
| A/B | `MIRLT_STEADY_LEARN` learn / off, `MIRLT_STEADY_SAVE` running / ci | A running Kalman estimate per robot and surface (section 4), stored in `steady_learn.json` on the Pi, sent and saved on the robot at every start, logged to `calib_learn.csv`. Replaces the ARC_FIT_CI all-or-nothing save. |

47 e28 unit tests and the firmware host tests pass.

### 2. Simulator cases (3 seeds each)

| Case (5 Dec chain) | Before | After |
|---|---|---|
| tail_step: tail-low at the step, guard reads a drop | 3/3 level in 4.3-6.5 s (guard trips 2) | 3/3 level in 0.8-3.9 s (1 escape, 0 trips) |
| side_hang: side-low (roll) | 3/3, longest stand 2.3-3.2 s, 0 tries | 3/3, longest stand 0.2-1.8 s, 1-2 small tries |
| slip_seen: wheels spin, camera sees it still | **0/3** (slip never seen; 1-4 phantom reflex stops) | **3/3** (belief within 1.6-3.6 cm; 0 phantom stops) |
| ob_side: out-and-backs 10 cm from a side | 3/3 | 3/3 |
| wrong_pos: own pose 20 cm inside, camera right | 3/3 | 3/3 |
| hd_hazard: heading doubt beside a stuck robot | 3/3 (check in 2.6-5.4 s) | 3/3 (same) |
| Falls in all of the above | 0 | 0 |

ob_side, wrong_pos and hd_hazard pass before as well, so they do not reproduce the 5 Dec failure (the simulator is
gentler than the board); those changes rest on their unit tests.

**Existing gates on firmware e28** (current code, new RAW model): pair_hand 7/8 (seed 5: 1 fall); carry_edge 5/8
(seeds 1-3: 1 fall each); tip nose/tail/corner 12/12; e26d parked case 0 front-finds in 9 of 10 runs; 1-hour roam
70.1 % driving, 0 falls, 0 contacts. On main's RAW model, carry_edge seeds 1-3 and pair_hand seed 5 all pass; with every
e28 switch at its old value, carry_edge seeds 1-3 also pass on the new model. So the falls come from e28's switches
together on the new model; turning any one off fixes at most one of seeds 1 and 2.

### 3. Planner (item 6)

![planner](../screenshots/2026-12-09/e28-feature-chart-planner-work-by-robots-roaming.png)

How much the planner works per simulated minute, and its slowest 5 % of passes, against how many robots roam, for main
and e28: both stay far below the Pi's 5 Dec numbers.

| Robots roaming | 1 | 2 | 3 |
|---|---|---|---|
| Median pass, Pi-scaled, main / e28 | 0.002 / 0.002 s | 0.004 / 0.004 s | 0.006 / 0.005 s |
| 95th percentile, Pi-scaled, main / e28 | 0.006 / 0.007 s | 0.022 / 0.018 s | 0.096 / 0.055 s |

<sub>"95th percentile" = 95 of 100 passes are at or under it.</sub>

***Claude's reading:*** the Pi's 2.3 s passes come from something the simulator does not have. The pass profiler will
show the cause on the next real run.

### 4. Steady error: the baseline from the logs (the "before" number)

The learner is the same code the Pi runs. Inputs: raw wheel angles and raw gyro yaw (not the robot's own fused pose);
camera chains with a waypoint every 10 cm, 20-80 cm long; each chain's own heading error and the camera's lag removed;
tilt and lift rows and the 4-hour run's hangs left out.

| Run, robot | wheel_scale fwd | wheel rev | gyro_scale | drift deg/s (driving) | camera lag s | arc_k | arc_d | track cm |
|---|---|---|---|---|---|---|---|---|
| 4 Dec night Left | 1.021 +- 0.006 | 1.02 +- 0.05 | 1.078 +- 0.004 | -0.02 +- 0.03 | 0.27 | 0.83 | 1.10 | 9.45 |
| 4 Dec night Center | 1.019 +- 0.011 | 1.01 +- 0.05 | 1.068 +- 0.015 | -0.11 +- 0.11 | 0.07 | 0.89 | 1.06 | 9.50 |
| 4 Dec night Right | 1.024 +- 0.013 | 1.00 +- 0.05 | 1.061 +- 0.028 | -0.19 +- 0.22 | 0.12 | 0.88 | 1.08 | 9.77 |
| 5 Dec 20 min Left | 1.014 +- 0.002 | 1.03 +- 0.03 | 1.079 +- 0.003 | 0.02 +- 0.05 | 0.23 | 1.03 | 0.93 | 9.41 |
| 5 Dec 20 min Right | 1.014 +- 0.003 | 1.02 +- 0.03 | 1.067 +- 0.004 | 0.09 +- 0.07 | 0.21 | 0.99 | 0.97 | 9.50 |
| 5 Dec 4 h Left | 1.008 +- 0.004 | 0.998 +- 0.005 | 1.078 +- 0.005 | -0.07 +- 0.03 | 0.05 | 0.93 | 0.96 | 9.31 |
| 5 Dec 4 h Center | 1.004 +- 0.002 | 0.997 +- 0.03 | 1.078 +- 0.002 | -0.08 +- 0.02 | 0.08 | 1.01 | 0.98 | 9.22 |
| 5 Dec 4 h Right | 1.008 +- 0.002 | 1.010 +- 0.006 | 1.084 +- 0.003 | -0.08 +- 0.03 | 0.09 | 0.99 | 1.04 | 9.31 |

<sub>"+-" = one standard deviation of the estimate. Left/right wheel asymmetry is under 0.9 % on every robot (in the
JSON). Track width is 9.2-9.8 cm against the firmware's 8.9; it does not enter the pose, because heading is the gyro's.</sub>

- **Stable across runs:** gyro_scale, 1.06-1.08 everywhere.
- **Not stable:** wheel scale moves 1-2 % between runs, more than its +- allows, and so does the camera's lag
  (0.05-0.27 s). ***Claude's reading:*** part of the wheel difference is the lag.

![steady](../screenshots/2026-12-09/e28-steady-chart-dead-reckoning-before-after.png)

Each panel is one robot's dead-reckoning error against the camera by distance driven blind, as counted (solid) and with
its steady error removed (dashed, learned on the other half of each run): Left's whole curve drops; Center's and Right's
medians drop but their tails do not.

| 20-80 cm blind, three runs pooled | median | 90 % | 99 % | steady share of the error |
|---|---|---|---|---|
| Left | 2.87 -> 1.86 cm | 6.26 -> 4.52 | 10.4 -> 8.6 | 46 % |
| Center | 3.77 -> 3.24 | 7.89 -> 7.61 | 13.1 -> 14.3 | 7 % |
| Right | 3.79 -> 3.36 | 8.16 -> 7.31 | 13.7 -> 14.8 | 13 % |

<sub>"Steady share" = 1 - (RMS after / RMS before)^2, the part of the squared error the correction removes (RMS = root
mean square, a typical size of the error). Samples overlap, so the 99 % marks rest on few independent stretches.</sub>

Projected 99 % blind error after correction at 20-80 cm: 8.6 cm for Left; about 14 cm for Center and Right, whose tails
are random, not steady.

### 5. The steady-error gate (simulator, injected errors)

Injected: wheel +3 / -2 / +1 %; gyro reads 7 / -5 / 3 % off; curve length +10 / -6 / +8 %. After 30 min: wheel scale
within 0.5 % in 8 of 9 robot-seeds (Right seed 3: -0.69 %); gyro scale within 0.35 % in 9 of 9; arc_d 0.1-8.8 % off,
not converged. ***Claude's reading:*** arc_d's piece-by-piece wheel count misplaces where a piece starts and ends on the
robot; on real logs arc_d comes from the camera's circle fits instead.

### 6. Gates

| Gate | Result | Verdict |
|---|---|---|
| 0 falls in the simulator cases | e28's 7 cases: 0 in 21 runs; but on the new simulator carry_edge 5/8 with 3 falls, pair_hand 7/8 with 1 fall (main 8/8, 7/8); on main's RAW model all those seeds pass | **FAIL** |
| No hung robot standing past its brief pause | side_hang longest 0.2-1.8 s against a 3.6-4.7 s limit | PASS |
| Planner, 2 roaming, <= 0.5 s median (x3.8 Pi) | 0.004 s before and after; the Pi's 2.3 s is not reproduced offline | PASS (not meaningful) |
| Home night sim driving >= e26d's | same simulator as main: e28 62.2 % mean vs main 61.7 % (seed 1: 0.1 point under) | PASS on the mean |
| Full fleet suite | 1,410 passed, 9 failed; 7 fixed and re-run; the hand-move test seed 3 still fails on the new RAW model; full suite not re-run | **FAIL** |
| Steady error converges (wheel 0.5 %, gyro 1 %, 30 min) | 2 of 3 seeds; arc_d not converged | **FAIL** |
| Firmware host tests and syntax | all pass | PASS |

## Conclusion

1. **The 5 Dec chains are addressed in code and checked offline** (measured): slip seen and anchored (0/3 -> 3/3);
   tail-low escape on the new firmware (guard trips 2 -> 0); side-low hangs keep trying (stands 2.3-3.2 -> 0.2-1.8 s);
   the rescue and worse-of rules rest on unit tests.
2. **The steady error is mostly the gyro (-7 %) plus the camera's lag** (measured). Loading the learned values at every
   start is the biggest single lever. ***Claude's reading:*** Center's and Right's tails are slip, bumps and the camera,
   not steady error.
3. **e28 is not ready to merge** (measured): 4 falls in the hand-move cases under the corrected simulator, the hand-move
   test seed 3, and the steady gate (seed 3, arc_d).

## What's next

1. Find which e28 interaction drops carried robots near an edge on the counted RAW model (carry_edge seeds 1-3,
   pair_hand seed 5), re-run the gates, merge.
2. arc_d from the robot's own step start and stop times (FOLLOW rows).
3. Item 8 waits on Nick (`e28-item8`; its tests pass).
4. Once merged: flash, run with the pass profiler on, then the UMBmark and tape tests.

## Nick's steps (after e28 is merged to main; not before)

The full step list (Pi update, reflash all three robots to `2026-12-09e28` from a new zip with `secrets.h` in place and
line 45 checked, firmware check with `status`, tilt check, the run, and the UMBmark and tape tests) is walked through
live in chat at the time, one command per box.

## Sweep 1: new tests that may now be needed

- Simulator: carry_edge and pair_hand on the counted RAW model with each pair of e28 switches off (the falls need two at once).
- A harder simulator for ob_side, wrong_pos and hd_hazard, so they fail on the old code.
- arc_d from robot step times, against injected curve length.
- Bench: the tilt escape at the home step, tail over 1 / 2 / 4 cm. Pass: it drives on, then stops at a real drop ahead.
- Real run: does `pass_profile.txt` name the 2.3 s cost?
- Logs-only: the steady baseline on every home run since 11 Nov, to set the process noise from run-to-run spread.
- The full fleet suite again after the last fixes.

## Sweep 2: possible inaccuracies

- The simulator's counted-RAW model changes every baseline (night -2.7 points, hand-move seeds); its realism against
  the robots is not measured. DOE: no; check it against real RAW logs.
- Chosen numbers: bumper lip 1.0 cm (DOE: yes, the bench tilt test); learner random-walk noise (DOE: no, derive from
  run-to-run spread); chain waypoint 10 cm and length 20-80 cm (no); SLIP_MIN_N 3 and RESCUE_LOSS_CM 0.3 (reused); the
  steady gate's 0.5 % / 1 % (DOE: yes, the UMBmark against the simulator); case pass marks SLIP_POS_CM 8, SIDE_TOL_CM
  1.0, 2 x still pause + 1 s (no).
- The Pi factor 3.8 is from one bench, not re-measured.
- Baseline: drift modelled only while driving; the camera's sd (0.9 cm) taken from the tracking audit; "steady share"
  uses RMS; curve scales assume the robots ran with arc scales 1.0 / 1.0.
- Item 8 is untested on the board: grid cell 2.5975 cm, drop decay after 3 runs (chosen), scale check on 3 standard errors.

## Questions for Nick

**Substantive**

1. Keep item 8 (the audit's quick fixes and e27) or drop it? It is ready on `e28-item8`.
2. Send the learned gyro_scale to the robots at the next start, before e28 is merged? It is the single biggest steady
   error (-7 %) and stable across runs.
3. Keep the corrected simulator wheel model (recommended) and fix the falls, or set `MIRLT_SIM_RAW_COUNTED=0`?

**Other**

4. Can the UMBmark and tape session happen before the flash, so there is a measured "before"?
5. Is the home board where it was on 5 Dec (the camera lag changed between runs)?

## Appendix: scripts and files

- Simulator cases and gates: `tools/fleet/e28_cases.py`, `tools/fleet/e28_gates.sh`, `tools/fleet/e28_planner_profile.py`.
- Steady error: `tools/fleet/steady_learn.py`; `docs/results/e28-steady/steady_baseline.py` (v2, `python3 -I`) and
  `steady_baseline.json`.
- Pass profiler: `tools/fleet/pass_profile.py`. Gate results: `docs/results/e28/gates/gate_results.json`.
- Firmware: `firmware/home_lab/` (2026-12-09e28); host test `tools/fwcheck/tilt_test.sh`.
- Tests: `tools/fleet/tests/test_e28.py`; `test_e28_item8.py` on `e28-item8`.

## Update, 10 Dec: the fix pass and the merge (e28 16-24, merged to main at 6a07497)

Every gate passed on the final code; e28 was merged to main. `e28-item8` (the usable-area quick fixes and e27) stays
unmerged, waiting on Nick.

| Gate | Result | Verdict |
|---|---|---|
| 0 falls in the simulator cases | e28 cases 7 x 3 seeds: 0 falls; carry_edge 8/8, pair_hand 8/8, tip nose/tail/corner 12/12, all 0 falls; 1-hour roam 73.5 % driving, 0 falls, 0 contacts; hand-move test seed 3 (old firmware) passes | PASS |
| No hung robot standing past its brief pause | side_hang longest stand 1.2 / 1.8 / 0.2 s against 3.6 / 4.2 / 4.7 s | PASS |
| Planner, 2 roaming, <= 0.5 s median (x3.8 Pi) | 0.003 s median, 0.015 s at the 95th percentile | PASS |
| Home night sim driving >= e26d's | main's simulator, 12 seeds: 59.7 % vs 59.4 %; paired difference +0.3 points, standard error 1.9 (no real difference either way); corrected simulator mean 62.7 % | PASS (a tie) |
| Steady error: wheel 0.5 %, gyro 1 %, 30 min | 3/3 seeds; worst wheel -0.48 %, gyro within 0.35 % | PASS |
| Full fleet suite | 1,425 passed, 1 failed (a save-at-every-ending test under load; passes alone twice), 11 skipped | PASS but that flake |
| Firmware host tests | pass | PASS |

<sub>"Standard error" = how far a difference could be off by chance alone.</sub>

**What changed since the report (each behind its own Safety group switch; tests in `test_e28.py`, 29 pass):**

- **Carried robots that fell had four causes, each traced:**
  1. A hung robot's first small try went forward over the edge: tries are now ranked from the tilted rows only, or
     from what tilted it (e28 16, 17).
  2. An out-and-back's reverse leg was read as forward and reset a heading 174 deg wrong: forward or back now comes
     from the robot's own track (`MIRLT_MOTION_SIGN`, e28 20).
  3. A robot turned 117 deg by a carry was refused its own sightings for 140 s: while lost or heading unknown the
     identity check compares distance only, and a direction that still disagrees marks the heading unknown
     (`MIRLT_ID_SIG_TURNED`, e28 18, 21).
  4. A heading check inferred from a hang's low end was tried and switched off: corner hangs break its premise
     (`MIRLT_TILT_HEADING`, kept, off).
- **Night driving:** a shortened heading check no longer sets a heading it cannot resolve at its length (night seed 4
  53.8 -> 59.0 %, e28 22).
- **Curve length (arc_d):** measured on the robot's own pose over its own FOLLOW span, with the curve scales in force,
  re-aimed pieces skipped; the simulator applies the scales the Pi sets. Left and Right now -0.6 to +3.6 %; Center still
  +5.5 to +6.3 % (about 1.3 % traced to the simulator's pieces, 1 % to the Pi-side span, the rest unexplained).
- **Old firmware:** a side-low hang's tilt-ranked small try comes first (tip_corner_6.5: 25 -> 19 s); not applied on
  e28 firmware.
- **Tests:** two curve tests that read the machine's clock now run with the paced search off.

**Open:** Center's arc_d; the night-driving pass is a tie; `MIRLT_TILT_HEADING` off pending a bench hang over each side
and corner; `TILT_HEADING_DEG` 30 deg is chosen (a bench test should set it).
