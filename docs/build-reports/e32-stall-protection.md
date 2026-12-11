# Build e32: stall protection, a working health check, steadier clock and headings, repeatable bench

Branch `e32` (not merged). Firmware **2026-12-11e32**, so the robots need reflashing. Simulator and real logs only;
nothing tested on the board yet.

## Premise
On 11 Dec two robots got intermittent single-wheel failures: Center's right wheel, and Left's left wheel at 1262 s of
the 08:31 run. The likely cause is long stalls and pushing (unproven). The 08:31 and 12:40 analyses also found five more
problems:
- the health check did nothing, because the firmware refused its turns before calibration;
- Left's odometry record was saved after its wheel failed;
- the camera clock wandered;
- heading resets came from noise;
- the two cameras disagree by about 2 cm.

## Data

![Real stall replay](../screenshots/2026-12-11/e32-feature-chart-real-stall-replay.png)
*Stall time per robot in three real runs, as run and as e32 would have cut it (source: the runs' raw.csv wheel rows,
replayed by tools/analysis/stall_seconds.py).* Center's dead wheel and Left's stalls almost disappear; healthy robots
are untouched.

| Real logs, replayed | Stall seconds as run | With e32 (firmware cut + Pi guard) |
|---|---|---|
| 08:31 Left | 43 s | 12 s, parked as a failed wheel at 1312 s |
| Battery run, Center (dead wheel) | 5,533 s | 11 s, parked at 2047 s |
| Healthy robots (6 robot-runs) | 3–29 per robot-hour | unchanged, never parked |
| All robots | 5,797 s | 232 s (−96 %) |

<sub>Stall-second: time a wheel was told to turn but read under 1 rpm, minus the first 0.3 s of each stall. Healthy
wheels' zero readings last at most 0.94 s (99.9th percentile: 999 of 1,000 are shorter), so the Pi acts after
1.0 s.</sub>

**Simulator gates.** 3 robots, 20 min, 6 seeds, every real fault on. The faults include Left's wheel jamming 6 s in every
51 s, robots blocking each other's bodies, and a 2.2 cm camera bias. The bench is now repeatable: the same seed gives the
same run. "e31" is e32 with every e32 switch on its old way and firmware e29.

| Gate | e31 | e32 |
|---|---|---|
| Stall seconds per robot-hour | 46.7 | **4.3** (PASS) |
| Falls | 0 | 0 (PASS) |
| Robot-against-robot contacts | 0 | **4** (FAIL) |
| Driving, robots not parked | 67.6 % | 64.9 % (PASS, −2.7 points) |
| Driving without the jam fault | 65.6 % | 65.9 % (PASS) |
| Pass 95th percentile ≤ 1.0 s | 0.82–1.01 s | 0.48–0.76 s (PASS) |
| Within half a body of the truth, without the jam | 88.1 % | 90.9 % |

- **Contacts:** all four have the same cause. A robot parked for its wheel is slid by the bench's "hand" fault, the
  tracking stops naming it, and the planner keeps its old spot clear instead.
- **Camera clock, replayed on the 08:31 logs:** e32 sits within 0.1 s of the true 0.65 s 96 % of the time (e31: 86 %).
  It takes about 4 min to settle.
- **Tests:** 1,549 passed, 4 failed.
  - 2 pass when run alone.
  - 2 also failed before this build.
  - `test_e32.py`: 29 tests, all passing.

## Conclusion (Claude's own, not tested on the board)
- Stall protection would have cut about 96 % of real stall time. It catches both failing wheels within a minute, and no
  healthy robot is parked.
- The contacts gate isn't met while a parked robot is moved by hand.
- The camera clock is steadier and no longer slows the planner's pass.

## What changed (each behind a switch in `tools/fleet/safety_group.py`)
- **Firmware stall cut** (`2026-12-11e32`, switch `MIRLT_FW_STALL_CUT`): a wheel commanded to turn that barely turns
  for 0.7 s ends the step.
- **`MIRLT_STALL_GUARD`** (Pi side):
  - A stall of 1.0 s or more stops the drive and backs the robot off a little.
  - If something is ahead or a robot is in contact range, the push isn't tried again.
  - Repeated stalls of the same wheel mark it failed: the robot is parked and you get a push.
- **`MIRLT_ROBOT_CLEARANCE`:** more room round parked robots, and their no-go zone follows the camera.
- **`MIRLT_HEALTH_WHEELS=dance`:** the health check is a 20 rpm dance the firmware accepts before calibration. Each
  wheel must turn both ways. No wheel data now fails the check.
- **`MIRLT_ODO_SAVE_GUARD`:** no odometry save for a robot that stalled recently or has a failed wheel.
- **`MIRLT_CAM_CLOCK_SMOOTH`:**
  - The clock fit runs in its own thread, so it no longer slows the planner's pass.
  - The offset is the median over 3 minutes, against one reference camera.
  - It moves in 0.05 s steps.
- **`MIRLT_HEADING_GATE`:**
  - The course check uses 3 s of camera track, with a threshold from measured noise, capped at 30°.
  - A side-camera reset needs at least 5 cm of straight forward driving and both cameras agreeing.
- **`MIRLT_CAM_BIAS=learn`:** the gap between the cameras is learned from standing robots.
- **`MIRLT_USB_WATCH`:**
  - When the cameras go silent, it checks the USB devices and pushes "replug or reboot".
  - It reads the Pi's heat and power flags at the start and end of a run.
- **Bench:** repeatable timing, plus new faults (wheel jam, body blocking, camera bias, the firmware cut).

## What's next
1. Reflash, then a 20-minute home run.
2. The 12:40 findings not yet built:
   - false slip calls at speed;
   - no heading from a curved chord, from the start of a reverse, or after a contact call;
   - the off-plan trigger from speed and scatter;
   - camera bias split along and across the track.
3. Re-name a parked robot that a hand has moved, so the contacts gate passes.
4. Measure the firmware cut's false-cut rate on the board.

## Sweep 1: new tests that may now be needed
- False stall cuts per hour on healthy robots, on firmware e32.
- A parked robot moved by hand gets re-identified.
- The health dance against real wheel rows.
- The clock replay on the 12:40 run.
- Camera bias with a real overhead/side pair.
- The USB watch with a camera unplugged.

## Sweep 2: possible inaccuracies
- **The firmware replay can't see the commanded speeds,** so it overstates false cuts.
- **Chosen numbers where a DOE on the board is worth it:** `stall_cut_ms` 700, the 2-minute stall window, the 5 cm
  side-reset minimum.
- **Chosen numbers where a DOE isn't needed:** the 1.0 cm camera-bias margin, the 20 rpm dance, the 60° fast heading, the
  3-minute clock window and its 0.05 s step.
- **The bench's modelled pass cost** comes from a fit on one machine (R² 0.56): it's fine for ranking builds but only
  rough in absolute time.
- **"e31" is e32 with its switches off,** not the real e31 code.
- **The simulated faults** mirror the real failures, but they are not measured fault rates.
