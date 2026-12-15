# Home run 14 Dec 14:03 (e32): Right alone, 3.7 h to the battery floor

Run `20261214-140334-freeroam`: Pi code e32 (1d45c2b), firmware 2026-12-11e32, Right alone. Roaming ran 14:16–18:01 ET (224.4 min) and ended at the 15 % battery floor, before the 4-hour cap. Bright daytime room (an attempt at 13:37 stopped on low camera contrast; the room was then darkened). Compared with the 11 Dec 19:05 e32 run (smooth for its first 67.6 min) and the 11 Dec 12:40 run. Scripts and outputs are in this folder (`RUN_ME.txt`).

## Premise
Can e32 drive continuously for hours in a bright daytime room, and what are the brief stops Nick saw?

## Data

**1. Driving** (robot's own wheels; same thresholds as `e32_4h.py` and `drive_compare.py`)

| | 12:40 (30 min) | 11 Dec, first 67.6 min | **14 Dec, whole 224 min** | 14 Dec, first 67.6 min |
|---|---|---|---|---|
| Driving | 97.9 % | 98.8 % | **99.1 %** | 99.0 % |
| Stands per hour | 20 | 6.2 | **3.2** | 4.4 |
| Median unbroken drive | 166 s | 522 s | **470 s** | 367 s |
| Longest unbroken drive | 456 s | 1,451 s | **3,729 s** | 1,698 s |

Per 30 min: 98.4–99.6 % driving, 0–12 stands an hour (worst: 60–90 min), median speed 9.0 cm/s throughout. Unlike 11 Dec, nothing got worse as the run went on.

**2. Brief pauses** (own speed under 1 cm/s and turning under 4 °/s, for 0.15 s or more)

![pauses by cause](../../screenshots/2026-12-14/home1214-feature-chart-pauses-per-hour-by-cause.png)
*Pauses per hour by what happened just before each one (source: raw.csv, events.csv; e34 replay).* Today had fewer pauses than either 11 Dec run, but most of today's came right after an off-plan halt.

- **25.7 pauses an hour (96 in all):** 87 lasted 0.15–0.5 s (median 0.20 s); 7 were 3.4–4.2 s stands, each at an identity out-and-back. (11 Dec's smooth 67.6 min: 36.4 an hour, median 0.27 s.)

| Cause | Pauses per hour |
|---|---|
| Off-plan halt | 14.7 (57 %) |
| False wheels-against-camera calls (stuck halts 2.9, slip calls 2.4, contact 1.1) | 6.4 |
| Identity out-and-back | 2.1 |
| Between pieces, no event | 1.9 |
| Start-up | 0.3 |

- Off-plan halts came at the same rate as 11 Dec (124.6 against 141.1 an hour), but more of them became visible pauses (55 of 466, against 9 of 159).
- **Under e34's rule:** all 464 judgeable off-plan halts steer on instead of stopping. That's about 11 pauses an hour if every off-plan pause disappears (e34's own assumption, so optimistic).
- **The bright room did not raise** off-plan halts, camera scatter (overhead median 1.29 cm against 2.07) or lost spells (one, 0.1 s).

**3. Software faults**
- **Heading-check deadlock: didn't happen.** No stall calls, hard stops, wheel-failed calls or old-clock jump. The per-camera clock smoothing tracked the measured offset (except 190–200 min).
- **Slip calls:** 656 (175 an hour), 652 false. The worst rate was in the first 67.6 min (283/h), while the calibration was settling.
- **Stuck halts:** 36 (9.6 an hour, against 0.9 on 11 Dec), all false: both cameras saw Right move.
- **7 identity out-and-backs** (11 Dec: none), each triggered by a 4–7 cm gap near the x ≈ 23–31 side. Each found Right only 0.0–0.2 cm off, at about 7.5 s per check.
- **4 contact halts**, one probably false.
- **The start discovery read a false board scale.**
  - It found the camera measuring 18 % longer than the wheels (11 Dec: 0.997). It shrank every camera position by 1.18 and set the board to 103.3 × 103.3 cm.
  - The gyro disagreed in the same test move (72.7° against the camera's 89.9°), and a gyro doesn't scale with board size.
  - It saved gyro_scale 1.1048 to the robot. The online learner then pulled wheel_scale from 1.04 to 0.857 to fit the shrunk frame (logged on the Pi, not sent to the robot).

![learner](../../screenshots/2026-12-14/home1214-problem-chart-calibration-chasing-false-start-scale.png)
*The run's online calibration over time (source: calib_learn.csv).* The straight-line and curve scales spent the first 95 minutes adjusting to the false start scale, then held steady.

- **The battery park target was off the board.** The corner-pocket spot was cut from the workspace's outer search area (board + 20 cm), not the board: target (112.6, 112.6), 9.3 cm outside the board the run used. Right's line sensors felt the drop and stopped it at (106.5, 105.2). No fall. This bug doesn't depend on the scale fault: it would aim 9.3 cm past a 122 cm board too.

![park](../../screenshots/2026-12-14/home1214-problem-chart-park-target-outside-board.png)
*The battery park drive at 224 min (source: moves.csv, follow.csv, events.csv).* The target lay outside the board, and only the robot's own edge guard stopped it.

**4. Camera accuracy and lighting**
- **Within half a body (4.75 cm), every half hour:** overhead 99.8–99.9 %, side 100.0 % (11 Dec smooth stretch: 97–99 % and 99.7–99.9 %). *Within half a body: the camera's sighting is within 4.75 cm of the robot's own fused position.* In the camera's own units (undoing the false scale), the figures are overhead 99.1–99.7 % and side 99.8–100 %.
- **Lighting at the start:** the overhead camera saw Right only 10 grey levels from the board (11 Dec: 18; needs about 30) and didn't find it; the side camera saw it at 26.

![sightings](../../screenshots/2026-12-14/home1214-problem-chart-overhead-camera-sees-right-less-often.png)
*Camera sightings of Right per second, per half hour (source: camera_track.csv).* The overhead camera saw Right less than half as often as on 11 Dec, and got worse as the afternoon went on.

- Overhead gaps over the 1.12 s "lost" limit covered 54 % of the run (longest 23 s). The side camera had none, so together there were no gaps. Pictures were processed at 25–26 a second throughout: the drop wasn't Pi load.

**5. Falls, tilts, hands, battery, heat**
- Falls 0 (the park drive was the only edge event). Tilts 0 (max 3.8°, under the 4° stop). No hands in the logs.
- Battery 91 % → 15 % in 3.74 h (18.6–23.0 % an hour; 11 Dec 16.4–18.9 %, not like-for-like).
- Heat: 77.4 °C median, 79.9 °C max, no throttling. Heat tracker row, chart and reading added (`--cooling=unknown`).

## Conclusion (Claude's reading, from logs and code)
- **e32 met the driving part of the "done" bar on this run:** 99.1 % driving, no hands, no tilts, no hangs, 99 %+ within half a body. The one fall risk, the park drive, was caught by the robot's own sensors.
- **The short stops Nick saw are mostly off-plan halts (57 %)**, plus false stuck and slip calls and identity out-and-backs. e34's steer rule should remove the biggest share.
- **The bright room cost overhead sightings, not accuracy.** The side camera covered every gap.
- **Two real bugs:** the start discovery's false board rescale, and the park target cut from the outer search area.

## What's next
1. **Park target:** cut the pocket from the board itself (`ws.board`), check the drive against the edge rule, add a simulator test. This matters more on the 8 × 8 ft table's bigger fall.
2. **Start scale:** refuse a board rescale when the gyro disagrees with the camera's turn. Undo Right's saved gyro_scale 1.1048 and the logged wheel_scale 0.857 before the next run.
3. **False calls:** the false stuck halts and the identity out-and-backs, then e34 on the home board.
4. **Lighting:** aim for 30 grey levels on the overhead camera (less light on the board, or a darker top on the robot).

## Appendix
- Scripts (commands in `RUN_ME.txt`): `drive_compare_1214.py`, `pauses_1214.py`, `camera_1214.py`, `faults_1214.py`, `charts_1214.py`. `offplan_replay_1214.py` is a copy of e34's replay with the run's own board. The 11 Dec scripts (`e32_4h.py`, `solo_analysis.py`, `slips_check.py`) ran unchanged; outputs saved as `*_on_1214*`.
- Checks: the copied replay reproduces e34's 11 Dec figure (32 pauses an hour, 24 after). Under e34's pause definition (speed under 0.3 cm/s), today's pauses are 9.9 an hour against the 25.7 above.
- Screenshots: 5 in `docs/screenshots/2026-12-14/`, with lines in `docs/screenshots/index.md`.

## Sweep 1: new tests that may now be needed
- Simulator: battery parking with a camera-proven workspace; the park target must stay inside the board, including after a board rescale.
- Start discovery with dropped or late robot reports: no board rescale when the gyro and the camera's turn disagree.
- Stuck check fed with sparse overhead and steady side sightings (today's pattern): no halt when both cameras show movement.
- Identity out-and-back trigger while driving at 9 cm/s near the edge band: fresh sightings shouldn't trigger it.
- A low-contrast overhead case in the simulator (about 2 sightings a second).

## Sweep 2: possible inaccuracies
- **Pause causes** are matched by time window (1.2 s before to 1.0 s after the start; 0.5 s after the end for longer pauses). These are chosen numbers that only sort pauses, so no DOE is needed. A cause can be a coincidence: slip calls come about 3 times a minute.
- **The e34 estimate (~11 an hour)** assumes a steered robot doesn't pause and checks only the running piece; it's optimistic.
- **Accuracy units:** distances are in the shrunk frame; the conversion assumes the camera calibration matches 11 Dec's. Real centimetres are unknown until the board and camera are checked.
- **The false-scale conclusion** rests on the gyro disagreement and the learner settling near 1.04/1.18; the cause of the short discovery reports wasn't found.
- **The park bug** comes from reading code and the matching 112.6 target; the fix isn't tested.
- **Unexplained:** with the frame scaled by 1.18, Right's stop point would be about 125 cm in camera units, past a 122 cm board, yet it didn't fall. The calibration corners may not sit on the plywood edges.
- **Stuck-call verification** uses a chosen "half the control ratio" threshold (no DOE needed); camera travel is scaled from sighting spans.
- **The overhead offset of 0.0 s at 190–200 min** may slightly lower that window's overhead accuracy.
- **Cooling** wasn't recorded. **Faded daylight** as the cause of falling sighting rates is a guess (sunset ~16:14), not measured.
