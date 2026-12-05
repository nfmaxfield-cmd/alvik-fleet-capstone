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

These replace earlier builds' steps. Every box is one command: type it, press Enter, and wait for what "You should
see" says before the next box. Do them in this order: (a), (b), (c), (d), (e).

**The firmware did not change in e26: there is nothing to flash.** The robots keep whatever firmware they run now.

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

You should see `Safety group: every switch on its automatic default (170 switches; tools/fleet/safety_group.py show)`.
If it names switches set by hand, send me that line before going on.

**7.** The timing bench (about 2 minutes; nothing moves, no robot needs to be on). In the same PowerShell window:

```
python3 tools/fleet/e26_timing.py bench --out ~/e26_pi_bench.json
```

You should see `This machine is N x slower than the build machine` (the Pi factor: the reports assumed 5), then one
line each for `e25b (one loop)` and `e26 (split)` with how busy the planner's core would be. Copy me those lines.

**8.** The 5-minute dry run (simulated robots, the real cameras; nothing moves). In the same PowerShell window:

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

### (b) Flash the robots: not needed (the firmware did not change)

### (c) The tilt check (only if any robot was flashed since the last check; otherwise skip to (d))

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

**3.** Put the three robots on the board: charged, switched on, 30 cm from every edge and 40 cm from each other,
nothing else on the board. In the same PowerShell window:

```
./run-fleet-pi.sh freeroam 0.33
```

You should see `Free roam started in tmux session 'freeroam' (time cap 0.33 h; ...)` and a line saying
`Heartbeats from the link process`.

**4.** Two minutes later, in the same PowerShell window:

```
./run-fleet-pi.sh freeroam-status
```

You should see one line per robot with its battery and its moves. Watch the board at `http://100.122.222.75:8000` in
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

APPX_A

## Appendix B: the CPU model and the Pi factor

APPX_B
