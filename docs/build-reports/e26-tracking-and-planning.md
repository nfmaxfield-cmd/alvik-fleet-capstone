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

Each dot is one 30-minute simulated night; e26 drives more of the time, about 2.8 times faster, on fixes 0.4 s old
instead of 2 s.

| Measure | e25b | after step 1 (newest fix) | after step 2 (CPU) | **e26** |
|---|---|---|---|---|
| Driving share | 29.3 % | 31.0 % | 52.4 % | **51.6 %** |
| Speed when moving, median | 1.86 cm/s | 2.02 | 5.23 | **5.15 cm/s** |
| Planner pass, median (slowest per 2 s) | 1.65 s (2.39) | 1.6 (2.39) | 0.05 (0.5) | **0.05 s (0.51)** |
| Fix age when forwarded, median / 99 % | 1.96 / 7.9 s | 0.5 / 1.3 | 0.4 / 1.0 | **0.4 / 0.9 s** |
| Fixes refused by the robots | 93.7 % | 18.2 % | 14.8 % | **16.7 %** (mostly the 3 cm gate) |
| Drives scaled for the watchdog | x 0.27 | x 0.25 | x 1.0 | **x 1.0** |
| Moves cut by the watchdog | 9.9 % | - | - | **0 %** |
| Idle (standing, nothing queued) | 34.6 % | 34.8 % | 9.5 % | **9.1 %** |
| "Late fixes" waits / slow-downs | 393 / 255 | - | - | **122 / 520** |
| Body contacts, falls | 0, 0 | 0, 0 | 0, 0 | **0, 0** |
| Hangs; longest stand | 2; 66 s | - | - | **0; 8 s** |

Steps 1 and 2 are each with the later e26 parts switched to their old way (runs in `docs/results/e26-dec05/runs/`).
The e26 column is the final code (simulated robots on the 11-05 firmware family, as on 4 Dec: menu speeds, see
section 5). An earlier e26 version with smooth corrections on and the fastest speed on old firmware hung one robot for
615 s and made more falls in the hand-move cases; both are now off there (section 5).
The loop fix (step 2: refits 830 -> 69 in the same run, frames in their own process) is where most of the gain is, as
the planning audit predicted.

### 3. Every gate, before and after

"Before" = e25b (8d78abb) and "after" = e26, the same simulator and seeds. Marks are the audits' (chosen; DOE notes
in the audits). Hand-move cases: 8 seeds each. Runs: `docs/results/e26-dec05/runs/gates`, `gates.json`.

| Gate | Mark | Before (e25b) | After (e26) | Met? |
|---|---|---|---|---|
| G1 latency | picture to planner 90 % <= 0.6 s; forwarded fix 99 % <= 0.9 s; refusals <= 5 % | 3.70 s; 7.9 s; 93.7 % | 0.80 s; 0.91 s; 16.7 % | **No** (close on the first two; refusals are the robots' 3 cm gate against a drifting own pose) |
| G2 seen accuracy | 99 % within 4.75 cm, 10 cm inside open edges | 12.9 cm | 6.8 cm (median 1.35) | **No** |
| G3 honest bound | 98.5-99.5 % of re-sightings inside the stated bound | 77.6 % | 89.4 % (one seed 61 %) | **No** |
| G4 swaps | 0 pose sets onto another body | old fw 1 (pair_hand) / new fw 1 | old fw **0** / new fw **4** (pair_hand) | **No** (new firmware) |
| G5 re-find after a hand move (pair_hand, the later of the two) | new fw median <= 10 s, max <= 30 s; old fw max <= 60 s | new: median 16.9 s, max 28.5, 1 run never; old: max 189 s, 1 never | new: median 19.7 s, max 32.9, 1 never; old: max 276 s, 2 never | **No** |
| G6 dropouts | 0 "late fixes" waits | 393 | 122 | **No** (down 69 %) |
| G7 smooth | no planner-pose step over 1 cm a tick; 0 holds from a correction | - | smoothing built, **off** (it caused wrong pose sets) | **No** |
| G8 heading | 25 deg jump caught within 10 cm, 100 deg within 5 cm | caught at all: 5 of 20 | check off: 16 of 20 (median about 80 cm); check on: 18 of 20 (about 40 cm); none within the mark | **No** |
| G9 tracking CPU | service <= 60 % of a core | - | the separate service was not built (section 5) | **Not built** |
| G10 regression | tip 4 / 4; slow-Pi contacts 0 | tip nose / tail / corner 4 / 4 / 3 (e25b report) | 4 / 4 / 3; slow Pi (night simulator) 0 contacts, 1 fall | **Partly** (corner as e25b; a fall) |
| G11 / P11 validity | e25b reproduces the night | pass 2.39 s, speed 1.86 cm/s pass; driving 29 % (18.6 %) fail | - | **Partly** |
| P1 CPU | planner core <= 70 % | 164 % (estimate) | 71 % (estimate; Pi bench pending) | **Borderline** |
| P2 continuous | idle with nothing queued <= 2 % | 34.6 % | 9.1 % | **No** (down 74 %) |
| P3 never meeting | 0 contacts | night 0 | night 0; horizon executor 0 conflicts in 8 runs (closest centres 26.9 cm against 26.9) | **Yes** in the night; hand cases: 3 contacts in 1 old-firmware run |
| P4 driving share | home sim >= 80 %; school one robot 38 / 40 points in 15 min | 29 % | free roam 51.6 %; the horizon executor alone 87 %; school one robot 6 and 14 points | **No** |
| P5 speed | no drive scaled for the watchdog | x 0.27 | x 1.0 | **Yes** |
| P6 re-plan | local re-plan 99 % <= 0.25 s (Pi) | school runs 7.8 s median | executor cycle 99 % 4-17 ms here (20-85 ms Pi estimate) | **Yes** (simulated executor; not wired into run_plan) |
| P7 watchdog | 0 moves cut with the slow-Pi passes | 13-18 % cut (night simulator) | 0-0.3 % | **Yes** (0.3 % in one seed) |
| P8 edges | 0 falls, 0 hangs from planned paths | night 0 falls, 2 hangs | night 0 / 0; but 1 fall in pair_hand and 1 in slow_pi (old firmware) | **No** |
| P9 never still | no free robot standing past its derived pause | 548 stands over 5 s, longest 66 s | 29, longest 8.1 s | **Mostly** |
| P10 stops | school stop error median <= 3 cm, 99 % <= 5.5 cm | - | median 1.1-2.5 cm, 99 % 1.3-3.9 cm | **Yes** (executor) |

<sub>"99 %" = 99 of 100 values are at or under it. The hand-move cases are chaotic: changing any one switch changes
which seeds pass (Sweep 2), so 8 seeds tell a trend, not a verdict.</sub>

**Regression cases (after, one simulator case at a time):**

| Case | Old firmware (2026-11-05d) | New firmware (2026-12-04e25) | e25b (report) |
|---|---|---|---|
| pair_hand (8) | 4 / 8, 0 sets onto another body, 1 fall, 3 contacts | **7 / 8**, 4 sets, 0 falls | old 6 / 8 (1 set), new 5 / 8 (1 set, 2 falls) |
| carry_edge (8) | **2 / 8** (two hangs of 191 and 238 s) | 8 / 8 | old 5 / 8, new 8 / 8 |
| carried (8) | 7 / 8, 0 falls | 3 / 3 | 3 / 3 |
| pair_touch, slid, corner_noroom (3 each) | 9 / 9 (fastest-speed build) | 8 / 9 (corner_noroom 2 / 3) | 12 / 12 |
| tip nose / tail / corner 11.5 deg | 4 / 4, 4 / 4, 3 / 4 | - | 4 / 4, 4 / 4, 3 / 4 |
| roam 1 h | driving 56.9 %, 0 falls, 3 hangs | 73.2 %, 0 falls | 63 %, 0 falls |
| lost_long 1 h | fails (found robots drove 1.3 / 7.5 %) | - | fails |
| slow_pi (night simulator, 4) | 3 / 4 (1 fall); moves cut 0-0.3 % | - | 0 / 4 (13-18 % cut) |

The test suites: the full fleet suite on the e26 code found 13 failures (1,340 passed, 11 skipped); two were real e26
bugs (the link process's join delayed `stop` at an ending by 1-2 s; a curve move without a side crashed the blind-path
check), both fixed; the rest tested e25-or-earlier mechanisms that e26 replaced, and now run them on their old switches
(`tools/fleet/tests/e26_old.py`, each saying so). The eight affected files rerun: 216 passed, 1 xfailed, 1 xpassed.
`test_e26.py`: 13 passed. The full suite was not rerun end to end after the fixes (38 minutes).

### 4. What is left of the stops and slow-downs (Nick's answer 2)

![stops by reason](../screenshots/2026-12-05/e26-problem-chart-stops-left-by-reason.png)

Each bar is how many times a robot's speed fell to zero for that reason in the four simulated nights; e26 makes many
more, shorter moves, so its counts are higher while its standing time is far lower.

| Cause (night simulator, all robots) | e25b | e26 | Its measured reason, and what removes it |
|---|---|---|---|
| Stop-turn rung (no curve fits from a stand: reverse, edge turn) | 983 | 3,184 | The night's drop map (phantom edges, N1) leaves too little room for a curve; e26 makes more, shorter moves, so more of them start from a stand. Removed by clearing phantom drops (`ws-reset`, e25b) and by the horizon executor's own search (built, not yet driving the free roam) |
| Never-still creeps | 168 | 719 | Robots held or unsure creep; each creep stands briefly between steps. Fewer with fewer holds |
| Reverses / back-offs | 111 | 241 | The front stop and edge trap; measured, needed |
| Late fixes (waits) | 372 | 164 | The path's predicted error reaches an edge or another robot's doubt; the room counted to other robots is the cautious part (planned reservations already keep them apart) |
| Self-rescue | 93 | 113 | Lost robots' ladder |
| Turning on the spot | 7.7 % of time | 23.7 % | The menu's square-up turns before curves from a stand: the largest remaining loss of driving time |

Standing time itself fell: idle 34.6 -> 9.1 %, held 9.8 -> 2.9 %, stands over 5 s 548 -> 29.

### 5. What changed (each behind a switch; old behaviour one value away)

| Change | Switch (default / old) | Default decided by |
|---|---|---|
| The newest fix of each batch forwarded per robot (e25b: the oldest, 1.8 s old) | `MIRLT_FIX_FORWARD` newest / oldest | night sim: refusals 94 -> 18 % |
| The odometry record refitted only when 10 % of its rows are new; the pooled fit once for the fleet | `MIRLT_REFIT` own-samples / every-5-fleet | 830 -> 69 refits, same run |
| Frames saved by their own process on the recorder's core (`frames_proc.py`) | `MIRLT_FRAMES_IN` recorder / planner | planning audit (27 % of a core, estimate) |
| Heartbeats from a link process while the planner is alive (`link_process.py`); no watchdog stretch, no drive scaling | `MIRLT_LINK_PROCESS` separate / in-loop (`MIRLT_WD_STRETCH` not applied with it) | night sim: 0 % moves cut, drives x 1.0 |
| Drift since the last fix from the robot's own record (odo_trust), not correction sizes (N10) | `MIRLT_DRIFT_MODEL` record / corrections | tracking audit (15-20 x too high) |
| A late fix changes nothing while the path's predicted error keeps clear of edges and robots | `MIRLT_BLIND_PATH` path / late_fix | night sim: waits 393 -> 87 |
| One identity authority (own motion against each camera track; kidnap, lift, swap) | `MIRLT_ID_AUTHORITY` **paths (off)** / one | hand cases: it named fewer robots |
| Heading re-set from the camera's track while driving | `MIRLT_HEADING_LEG_CHECK` **0 (off)** / 1 | G8 not met; once re-set a correct heading |
| Corrections blended 1 cm a tick, the rest counted as doubt | `MIRLT_SMOOTH_CORRECT` **jump (off)** / blend | pair_hand: 42 sets onto another body with it |
| Up to 3 s of pieces committed ahead (H_S, H_QMAX 4) | `MIRLT_PLANNER` horizon / menu | night sim |
| Each piece's speed under the curve, accuracy (10 cm/s, a DOE) and edge-stop limits | `MIRLT_SPEED_RULE` accuracy / menu | - |
| The fastest speed the rule allows (Nick 5 Dec, answer 2) | `MIRLT_ROAM_SPEED` fastest / menu | Nick's answer |
| Lost and held robots plan first | `MIRLT_PLAN_ORDER` held-first / as-listed | planning audit |
| Creeps checked against every reserved path at every time | `MIRLT_CREEP_RESERVED` 1 / 0 | 4 Dec 21:52 contact |
| School margin from an accepted fall risk (Nick's answer 1) | `MIRLT_SCHOOL_FALL_RISK` 0.001 / hand (13 cm) | Nick's answer |
| A drop site keeps a larger margin | `MIRLT_SITE_MARGIN` derived / 0 | planning audit |
| Free roam's aim | `MIRLT_ROAM_AIM` menu / least-visited | Nick's open question (kept) |
| School Visit points by the horizon executor | `MIRLT_VISIT_EXEC` **plan** / horizon | not wired into run_plan yet |

New files: `tools/fleet/e26_sim.py`, `e26_timing.py`, `e26_gates.sh`, `tracker_service.py`, `link_process.py`,
`frames_proc.py`, `horizon_planner.py` (from the audit's prototype), `tools/fleet/tests/test_e26.py`,
`tools/fleet/sim_profiles/night-2026-12-04-drops.json`. Changed: `freeroam_core.py` (freeroam-2026-12-05e26),
`freeroam.py` (runner e26), `odo_trust.py` (e26), `safety_group.py` (e26; 170 switches), `docs/how-to/safety-group.md`.
**Firmware: unchanged** (the optional tau blend, yaw-jump guard, lifted flag and lease were not built), so no flash.

## Conclusion

1. **The loop was the brake, and it is off (measured in the simulator).** Fixing the odometry refits and moving frame
   saving off the planner's core take the planner's pass from about 1.6 s to 0.05 s (estimate for the Pi until the bench);
   with the newest fix forwarded, fixes reach the robots 0.4 s old instead of 2 s, the watchdog is never stretched, drives
   run at their own speed (1.9 -> 5.2 cm/s) and robots drive 29 -> 52 % of the time on the night simulator.
2. **Most of tracking option B is built but off by default, because the simulator showed each part making the
   hand-move cases worse** (*my conclusion, not the team's*): the identity authority named fewer robots, smoothing made
   42 pose sets onto another robot's body, the heading check caught jumps late and once re-set a right heading. They are
   in place behind their switches for the next build; the drift record and the blind path are on (late-fix waits 393 ->
   122).
3. **The planner's horizon runs inside today's free-roam controller** (up to 3 s queued, speed by rule, held robots
   first, reserved creeps); the standalone receding-horizon executor meets the never-meeting, re-plan and stop-accuracy
   gates (0 conflicts, cycle under 0.1 s, stop error 99 % under 4 cm) but is not yet the free roam's or run_plan's planner.
4. **Most gates are not met yet** (table in section 3): the ones about loop speed and the watchdog are (P5, P6, P7,
   P10, P3 in the night), the ones about identity, heading and accuracy are not.
5. **A risk to flag:** on old firmware (2026-11-05d) the e26 simulator shows a few falls and long carry_edge hangs that
   e25b's did not (pair_hand 1 fall; slow_pi 1 fall; carry_edge 2 / 8). On firmware 2026-12-04e25 it shows none.
   *My conclusion:* run e26 at home only once the three home robots are on 2026-12-04e25 (step (b)).
6. **Nick's answer 1:** the school margin from a 1-in-1,000 fall risk is **11.9 cm** from a robot's middle to a drop
   edge at 5 cm/s and **14.0 cm** at 10 cm/s (half diagonal 6.7 cm + the measured camera error's one-sided 99.9 % 4.3 cm +
   the stopping distance), against today's hand-set **13.0 cm** (`edge_in_cm`). Points inside it (P04, P26) are reached at
   the nearest safe spot and counted with the offset logged, in the executor.

## What's next

1. Nick's steps below: the Pi bench (the real Pi factor) and a 5-minute dry run, the flash check, then a 20-minute
   home run on new firmware.
2. Hand moves (open item 1): the identity authority's evidence rules and smoothing need a design that does not trade
   naming for swaps; the hand cases need 32+ seeds per variant (they are chaotic at 8).
3. Drive the free roam with the horizon executor itself (today's menu still searches from a stand: the stop-turn
   rung and 24 % turning are the largest remaining losses), and wire the executor into run_plan for Visit points
   (MIRLT_VISIT_EXEC), with the visit goals tuned (6-14 points in 15 min is far under the 38 / 40 mark).
4. The 3 cm refusal gate on old firmware (G1) and the seen accuracy (G2) point at the firmware filter: the one flash
   with e21's filter, a tau blend and the yaw-jump guard (not built here) is the next firmware step.
5. The DOEs: V_ACC (the "full speed" cap, 10 cm/s chosen), H_S, the stop distance per speed, the identity windows.
6. Not built: the separate tracking process (G9), the firmware tau / yaw guard / lifted flag / lease.

## Questions for Nick

**Substantive**

1. On old firmware the e26 simulator shows a few falls and long hangs that e25b did not; on firmware 2026-12-04e25 none.
   May e26 run at home only after the three robots are flashed to 2026-12-04e25 (step (b))?
2. The identity authority, smoothing and the heading check are built but off because they made the hand-move cases
   worse in the simulator. Keep them off until a next build redesigns them, or would you rather run one of them on the
   real board to see?
3. With your answer 2, free-roam pieces run at the fastest allowed speed (10 cm/s cap, a DOE) on new firmware, which
   drops the menu's spread of speeds the curve calibration learns from. Is losing that spread fine, or should one piece
   in N keep the menu's speed?
4. School: the derived margin is 11.9-14.0 cm (by speed) against today's 13 cm. Use the derived one at school from the
   next run (it is the default for the executor; run_plan still uses edge_in_cm until the executor is wired in)?

**Other**

5. The separate tracking process was not built (the loop fix took most of the latency out). Fine to leave it until the
   Pi bench shows whether the planner's core has room?
6. Free roam's aim (menu balance against least-visited) stays as before: still open from the planning audit.

## Sweep 1: new tests that may now be needed

- Simulator: the hand-move cases at 32 seeds per variant (8 seeds are chaotic: one switch flips which seeds pass).
- Simulator: the old-firmware falls (pair_hand seed with a fall, slow_pi seed 2, carried seed 2 of an earlier run):
  a trace of the last moves before each fall.
- Simulator: the 1-hour roam and lost_long on new firmware with the final code (lost_long new firmware not run).
- Simulator: the school23 stand-in (run_plan, unchanged by e26) was not rerun; rerun it once to confirm shared modules
  (odo_trust's refit rule) changed nothing at school.
- Pi: `e26_timing.py bench` (the factor) and a dry free roam's loop pass (P1 for real).
- Pi: the link process on real robots: a planner stall of 2-5 s (e.g. Ctrl+Z in the tmux window) must end every robot
  on its committed move with no watchdog cut, and a stall over 3 s must let the watchdog brake.
- Bench: stopping distance at 5 / 7.5 / 10 / 12 cm/s (the edge-stop speed limit and the school margin rest on 20 cm/s2).
- Logs-only: the next real run's speed-zero reasons (zeros.csv) against this simulator's table.
- Unit: a test that the frames process saves and stops on a full drive (only a stream smoke test was run).

## Sweep 2: possible inaccuracies

- **The Pi factor x 5 is an estimate**; every Pi pass, CPU share and "estimate" rests on it. At a factor of 7 the e26
  planner core is about 100 % again. DOE: no, measure it (step (a) 7).
- **The simulator is optimistic by about 11 points of driving** on e25b (29 % against the night's 18.6 %); absolute
  driving shares in this report are likely high; before/after differences are like for like.
- **The night's drop map is partly reconstructed**: 8 strips measured, the rest (594 cells from earlier runs) put at
  random along the sides to the measured 4,700 cm2 (chosen; DOE no).
- **Drift 0.8 deg per sqrt(cm)** is fitted to one night's camera-against-camera curve (DOE no; learned per robot by
  odo_trust in the real code).
- **The 1-in-1,000 school margin** uses the camera's error mixture fitted to two numbers (median 0.6, 99 % 3.9 cm) and
  a stop distance from the firmware's 20 cm/s2 acceleration (not measured; DOE: measure at the bench).
- **V_ACC 10 cm/s, H_S 3 s, H_QMAX 4, the identity windows (2 s, 4 cm, 2 matches), KIDNAP_CM 12, LEG_CM 6, SMOOTH_STEP
  1 cm, the frames process's nice 10, the link's ALIVE_S 3 s, the brief arrival stop 0.5 s, REFIT_FRAC 10 %** are
  chosen; V_ACC, H_S, the identity windows and SMOOTH_STEP: DOE yes; the rest: no.
- **The tip and pair_touch / slid / corner_noroom old-firmware rows** ran before the firmware gate on the fastest speed
  (section 3); they were not rerun on the final code.
- **The G8 "after" runs** ran with smoothing on (then the default); the heading check does not use the smoothed pose,
  but it was not rerun.
- **"Speed-zero moments"** are counts of transitions, not time; e26 makes more, shorter moves, so its counts rise while
  its standing time falls.
- **The horizon executor follows its plan perfectly** (tracking error only inside e99); its stop errors are the plan's
  own, not a robot's.
- **School throughput (6-14 points in 15 min)** is the executor's untuned goal search; not a measured school result.
- **Refusals at 16.7 %** are the old firmware's 3 cm gate against its own pose; with the night's drift fitted at 0.8
  deg per sqrt(cm) the own pose drifts more than the real robots may (the fit includes camera noise twice).

## Nick's steps

(Checked against the code and corrected by the independent audit, `docs/audits/e26-audit.md`, 5 Dec.)
These replace earlier builds' steps. Every box is one command: type it, press Enter, and wait for what "You should
see" says before the next box. Do them in this order: (a), (b), (c), (d), (e).

**The firmware did not change in e26.** But e26 should run at home only on firmware 2026-12-04e25 (Conclusion 5):
step (b) checks each robot and flashes it only if it is older.

### (a) Update the HOME Pi, then a 5-minute dry run and the timing bench (no robots needed)

**1.** On the laptop, click the **Tailscale** icon near the clock and switch the account to your **home** account.

**2.** Open **PowerShell** on the laptop (Windows key, type `powershell`, Enter). In that PowerShell window:

```
ssh st1maxfini@100.122.222.75
```

Type the Pi's password if it asks (nothing shows while you type). You should see a line ending in `$`. If it says
`timed out` or `could not resolve`, Tailscale is on the wrong account: do step 1 again.

**3.** In the same PowerShell window:

```
cd ~/alvik-fleet-capstone
```

You should see the `$` line again, now with `alvik-fleet-capstone` in it.

**4.** In the same PowerShell window:

```
./run-fleet-pi.sh update
```

It takes about a minute. The last block should start with `PASS: this Pi is on GitHub's newest code` (or `PASS: this
Pi already has GitHub's newest code ... Nothing was changed.`). Any `FAIL`: the Pi is as it was; send me that screen.

**5.** In the same PowerShell window:

```
git log --oneline -1
```

You should see a line whose words start with `e26`.

**6.** In the same PowerShell window:

```
python3 tools/fleet/safety_group.py show | tail -1
```

You should see `Safety group: every switch on its automatic default (171 switches; tools/fleet/safety_group.py show)`.
If it names switches set by hand, send me that line before going on.

**7.** The timing bench (under a minute; nothing moves, no robot needs to be on). In the same PowerShell window:

```
python3 tools/fleet/e26_timing.py bench --out ~/e26_pi_bench.json
```

You should see `This machine is N x slower than the build machine (the Pi factor; the reports assumed 5).`, a line
`Ratios of the pieces: [...]`, then `e25b (one loop): planner core NN % busy` and `e26 (split): planner core NN % busy`,
and `Saved: ...`. Copy me those lines.

**8.** The 5-minute dry run (simulated robots and a simulated camera; nothing moves, the robots can stay off). In the
same PowerShell window:

```
FLEET_DRY=1 ./run-fleet-pi.sh freeroam 0.08
```

You should see `Free roam started in tmux session 'freeroam' ...`.

**9.** About 2 minutes later, in the same PowerShell window:

```
./run-fleet-pi.sh freeroam-status
```

You should see one line per simulated robot with its moves going up. After 5 minutes it ends by itself.

**10.** When it has ended (about 6 minutes after step 8), in the same PowerShell window:

```
python3 tools/pi/pi_monitor.py report "$(ls -d logs/*-freeroam-dryrun | tail -1)" | grep "planner loop"
```

You should see one line starting `| planner loop ms (95 % of passes) |` with three numbers (median, 95 %, max). Copy
me that line: a median under 250 means the loop fix works on the Pi (e25b on the night: 2456).

### (b) Check each HOME robot's firmware, and flash 2026-12-04e25 where it is older

**1.** Tailscale on your **home** account. In a **PowerShell** window:

```
ssh st1maxfini@100.122.222.75
```

You should see a line ending in `$`.

**2.** In the same PowerShell window:

```
cd ~/alvik-fleet-capstone
```

**3.** In the same PowerShell window (so nothing drives the robots meanwhile):

```
./run-fleet-pi.sh stopall
```

You should see a line for each thing it stopped, or that nothing was running.

**4.** Switch all three robots on, on the board. In the same PowerShell window:

```
python3 tools/alvik_console.py
```

You should see a line for each robot within a few seconds.

**5.** In the same window:

```
status
```

You should see one line per robot with `(firmware ...)`. If all three say `firmware 2026-12-04e25`, type `quit`, press
Enter, and skip to (c). Otherwise note which robots show an older date, then:

```
quit
```

You should see the `$` line again.

**6.** For each robot with an older date: in **File Explorer**, copy `secrets.h` from your last flash folder
(`Desktop\alvik-fleet-capstone-main\firmware\home_lab`) onto the **Desktop**. In the **browser**, open
`https://github.com/nfmaxfield-cmd/alvik-fleet-capstone`, click the green **Code** button, then **Download ZIP**, and drag
the `alvik-fleet-capstone-main` folder from the downloaded file to the Desktop (replace the old one if asked). Copy
`secrets.h` from the Desktop into `Desktop\alvik-fleet-capstone-main\firmware\home_lab\`: you should see it next
to `home_lab.ino`.

**7.** Plug the robot into the laptop with the USB-C **data** cable and switch it on. In the **Arduino IDE**: **File,
Open**, `Desktop\alvik-fleet-capstone-main\firmware\home_lab\home_lab.ino`; **Tools, Board**: `Arduino Nano ESP32`;
**Tools, Port**: the one that appeared. Press **Upload** (the right arrow). You should see `Done uploading` after about
a minute.

**8.** In the Arduino IDE: **Tools, Serial Monitor**, speed `115200`. You should see `home_lab 2026-12-04e25 ready,
battery NN%`. Unplug it, and do steps 7 and 8 for the next robot with an older date. All three on 2026-12-04e25, or
do not do (d).

### (c) The tilt check (only for a robot flashed in (b), or never checked since its flash; otherwise skip to (d))

The e25b report's step (b2) is the check; it is unchanged. Per robot, with only that robot switched on, mid-board:

```
./run-fleet-pi.sh stopall
```

You should see a line for each thing it stopped, or that nothing was running.

```
python3 tools/alvik_console.py
```

You should see a line naming one robot within a few seconds.

```
tilt
```

Flat: you should see `level`. Then lift its nose about 2 cm with a finger and type `tilt` again: you should see
`its tail low`. Lift its tail instead and type `tilt`: you should see `its nose low`. Then:

```
quit
```

You should see the `$` line again. **Stop if any robot says `its nose low` with its nose lifted**, and send me its lines.

### (d) The 20-minute HOME run

**1.** Tailscale on your **home** account. In a **PowerShell** window:

```
ssh st1maxfini@100.122.222.75
```

You should see a line ending in `$`.

**2.** In the same PowerShell window:

```
cd ~/alvik-fleet-capstone
```

**2b. ASK NICK FIRST (Claude: do not tell him to type this until he has said yes; skip it if he already did it after
the e25b report).** This sets aside the home board's saved map of "drop" strips (the 4 Dec night saved strips along a
wrong heading; the e26 simulator's largest remaining cause of stops is those phantom edges). The old map is renamed,
not deleted. In the same PowerShell window:

```
./run-fleet-pi.sh ws-reset home
```

You should see `The saved workspace map of site home was set aside as ...` (or `No saved workspace map ...: nothing
to reset.`, which is fine too). If it says `A run is going`, nothing was changed: stop the run first.

**3.** Put the three robots on the board: charged, switched on, 30 cm from every edge and 40 cm from each other,
nothing else on the board. In the same PowerShell window:

```
./run-fleet-pi.sh freeroam 0.33
```

You should see `Free roam started in tmux session 'freeroam' (time cap 0.33 h; each robot parks at 10 % battery).`

**4.** Two minutes later, in the same PowerShell window:

```
./run-fleet-pi.sh freeroam-status
```

You should see one line per robot with its battery, its moves and `firmware 2026-12-04e25`, and a line
`heartbeats from the link process`. (e26b, Nick 5 Dec: a robot on old or unknown firmware now stops the start: step 3 then
ends with `NOT STARTED: <robot> on firmware older than 2026-12-04e25 ...` and nothing moves; flash that robot (b) and
start (d) again.) Watch the board at `http://100.122.222.75:8000` in
the laptop's browser. During the 20 minutes the robots should drive most of the time at a walking-snail pace of about
5 cm/s or more (e25b: about 1.6 cm/s); do not move any robot by hand in this run (hand moves are the open problem).

**5.** To stop everything at any time, in the same PowerShell window:

```
./run-fleet-pi.sh stopall
```

It ends by itself after 20 minutes and uploads itself. **When it is over, start downloading the camera footage
straight away**, so it transfers while we look at the logs.

### (e) Update the SCHOOL Pi

**1.** On the laptop, click the **Tailscale** icon and switch the account to **joincapstonedb**.

**2.** In a **PowerShell** window:

```
ssh nick@100.72.183.28
```

Type the Pi's password if it asks. You should see a line ending in `$`.

**3.** In the same PowerShell window:

```
cd ~/alvik-fleet-capstone
```

**4.** In the same PowerShell window:

```
./run-fleet-pi.sh update
```

The last block should start with `PASS: this Pi is on GitHub's newest code` (or `... already has ... Nothing was
changed.`). Any `FAIL`: the Pi is as it was; send me that screen.

**5.** In the same PowerShell window:

```
git log --oneline -1
```

You should see a line whose words start with `e26`. Visit points still run on run_plan's planner (the new executor is
not wired in yet); RFID stays off for Jay-Sun's runs, as before.

## Appendix A: how to reproduce

Simulator only; one run at a time. `BEFORE` is a git worktree of e25b (`git worktree add /tmp/e25b 8d78abb`).

```
python3 tools/fleet/e26_sim.py validate --code /tmp/e25b/tools/fleet --seeds 1-4 --out logs/e26/valid-e25b
python3 tools/fleet/e26_sim.py run night --seed 1 --out logs/e26/after
python3 tools/fleet/e26_sim.py run yaw25 --seed 1 --out logs/e26/g8 --env MIRLT_HEADING_LEG_CHECK=1
python3 tools/fleet/e25_cases.py queue --cases pair_hand,carry_edge --seeds 1-8 --fw 2026-11-05d --out logs/e26/hand
tools/fleet/e26_gates.sh logs/e26/gates /tmp/e25b/tools/fleet
python3 tools/fleet/horizon_planner.py --mode visit --robots 2 --minutes 15 --seed 1 --points tools/fleet/sites/school-conference-points.csv --site-margin derived
python3 -I docs/results/e26-dec05/gates_table.py logs/e26/gates logs/e26/horizon docs/results/e26-dec05
python3 -m pytest -q tools/fleet/tests/test_e26.py
```

The runs behind every number: `docs/results/e26-dec05/runs/` (step1-newest, step2-cpu, step3-tracking, valid-e25b,
before-e25b-hand, gates/, final/, horizon/) and `docs/results/e26-dec05/gates.json`.

## Appendix B: the CPU model and the Pi factor

`tools/fleet/e26_timing.py` holds the parts measured by the planning audit on the build machine (share of one core
over the free roam's wall time: robot rows 4.4 %, fixes 4.3 %, tick 4.2 %, odometry refits 14.4 %, frame threads
5.4 %), multiplied by the Pi factor (5, an ESTIMATE):

| Planner core (Pi estimate) | e25b | e26 |
|---|---|---|
| Tick | 21 % | 21 % |
| Robot rows | 22 % | 22 % |
| Fixes (tracking layer) | 22 % | 22 % |
| Odometry refits | 72 % | 6 % (69 refits against 830, measured in the same run) |
| Frame threads | 27 % | 0 (own process, recorder's core) |
| **Total** | **164 % (saturated)** | **71 %** |

A saturated core's pass is not predictable from its parts (it is set by the backlog), so the simulator then uses the
night's measured pass (the loop's reads: median 1.67 s, 90 % 3.80 s; the Pi monitor's "slowest pass per 2 s" of the
same night: 2.46 s). An unsaturated core's pass is its tick work over the share of the core left, never under 50 ms,
with one cycle in 20 running a full curve search (0.10-0.35 s, estimate). The bench on this machine: factor 0.8
against the audit's build machine (`docs/results/e26-dec05/bench-build-machine.json`). Nick's step (a) 7 measures the
real factor; at a factor of 7 the e26 core would be at about 100 % again (Sweep 2).
