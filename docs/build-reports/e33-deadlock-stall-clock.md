# Build e33: the 4-hour run's deadlock, false stall calls, the old camera clock, headings, slips

Branch `e33` (not merged to main). Firmware 2026-12-12e33, so the robots need reflashing. Simulator and real-log replays only; nothing has run on the board yet.

## Premise
The 19:05 run (Right alone, e32) roamed better than ever for 67.6 min, then failed on software, not hardware:
- **Deadlock:** a heading check got stuck at its "crawl" stage and blocked roaming for 2.9 h. The creeps kept Right moving, so no hang alarm fired.
- **Stall guard:** all 5 of its calls were false. Each was the inner wheel of a tight turn, which the firmware had told to stand still.
- **Old camera clock:** it locked onto a false −2.9 s at 215.7 min, and accuracy dropped to about 45 %.
- **Still open from the 12:40 run:** bad headings, 184 false slip calls an hour, 220 off-plan halts an hour, and camera bias learning that never learned.

## Data

**Bench gates.** 20-min simulator runs, 6 seeds each, every fault on, plus two new cases: the 67.6-min deadlock replayed, and tight turns whose inner wheel is told to go under 3 rpm. "e32's way" means the e33 code with every e33 switch set back to its old way, on firmware e32.

| Gate | e32's way, 1 robot / 3 robots | **e33, 1 robot / 3 robots** | Result |
|---|---|---|---|
| Longest time without a roaming piece (limit N = 130 s) | 300–720 s / up to 1,047 s; every run over | **max 126 s** / 56–298 s; 3 of 18 robot-runs over | 1 robot PASS, 3 robots **FAIL** |
| False stall calls on healthy robots | 9 / 46; a healthy Right parked as a "failed wheel" twice | **0 / 0** | PASS |
| Jammed wheel still found | — / found | — / found in 6 of 6 | PASS |
| Clock values applied that make fixes arrive before they were taken | 0 / 0 | 0 / 0 | PASS* |
| Falls | **1** / 0 | 0 / 0 | PASS |
| Driving share (robots not parked) | 47.6 % / 54.0 % | **74.6 % / 63.9 %** | PASS |
| Planner pass, 95th percentile ≤ 1.0 s | 0.04 / 0.54 s | 0.05 / 0.65 s | PASS |
| Robot-against-robot contacts | 0 / 0 | 0 / **6** (seed 2: 5, seed 4: 1) | not a listed gate, but worse |

<sub>*The bench doesn't recreate the clock trap, so the real-log replay below is the evidence for the clock. 95th percentile: 95 of 100 passes are faster.</sub>

**Real-log replays:**
- **Deadlock, on the actual e32 controller code:** Right went 574 s and 272 s without roaming. On e33, 38 s and 60 s.
- **Stall guard, every RAW row of the 19:05 run:** the e32 rule finds all 5 real false calls. The e33 rule makes 0 single-wheel calls.
- **Slip calls:** the rebuilt e32 rule reproduces 313 of the 19:05 run's 335 calls and 122 of the 12:40 run's 124. e33's rule keeps 42 and 5, 7 to 24 times fewer.
- **Old clock:** in the 19:05 logs, none of its confident fits (30 of them, whether roaming or stuck) landed within 0.3 s of the start's value. Most sat at the edge of its ±3 s search. All 10 from the stuck period came during out-and-backs or creeps.
- **Lost reports:** 50 of the 54 lost piece or step reports came within 1.5 s of a gap in the RAW rows. Chance would put about 26 % there. The cause is the Wi-Fi link dropping packets (0.92 % of RAW rows were lost), and the controller already recovers from these.

**Tests:** 1,583 passed, 1 failed, 11 skipped, 2 expected failures, 2 unexpected passes, run one file at a time. The one failure is `test_e31 clear_board_floor`. It fails when run alone too, and it also failed in e32's final suite. `test_e33.py`: 30 tests, all passing.

## Conclusion (the build's own reading, not tested on the board)
- **Deadlock:** fixed. It fails on e32 and passes on e33. Any crawl that gets cut off now restarts the check. A heading doubt gets at most 3 crawls and can hold up roaming for at most 65 s. A robot that stops roaming for 130 s anyway sends a phone push.
- **Stall guard:** no more false calls on healthy robots. The jammed wheel is still caught by the firmware's own cut.
- **Old clock:** it now keeps the start's value while the per-camera smoothing runs. The data says its live fit can't be trusted on this board.
- **Slips:** the real-log replay shows far fewer false slip calls. The simulator can't produce them, so the replay is the only evidence.
- **Still open:**
  - The three-robot pin, beside a parked robot near an edge. e32's way does this too.
  - Contacts with a parked robot a hand has moved. The simulated camera can't see a robot that isn't moving.
  - Off-plan halts weren't reduced on the bench: about the same per driving hour.
  - The new across-the-track camera bias learner passes its unit test but never solved in the simulator.

## What changed (each behind a switch in `tools/fleet/safety_group.py`; `docs/how-to/safety-group.md` regenerated)
- **`MIRLT_HDCHECK_UNSTICK`:** any crawl that ends from outside restarts the heading check. Limits: 3 crawls, and half of N.
- **`MIRLT_ROAM_ALARM`:** no roaming piece for N is shown on screen, logged in `roam.csv` with what held it back, pushed to the phone, and any pending heading check is dropped.
  - N is 130 s, derived from the 11 Dec runs' normal gaps between roaming pieces.
  - Once a robot has 200 gaps of its own, N becomes at least 3 times its own longest-but-one-in-a-thousand gap.
- **`MIRLT_STALL_CMD`:**
  - Every RAW row now also carries the speed the firmware told each wheel to turn, in two new columns `cl_rpm, cr_rpm`. They're added after `raw_n`, so old logs still read.
  - The Pi judges a wheel only when it was told at least 5 rpm, and makes no single-wheel calls for robots on older firmware.
  - 3 firmware stall cuts in 2 minutes now mark a failed wheel. That's derived: there were 0 firmware cuts in 4 h on the healthy Right.
- **`MIRLT_OLD_CLOCK=hold`:**
  - `guard` is the other choice: live, but it refuses negative delays, fits at the search edge and fits from out-and-backs, and warns on jumps over 0.5 s.
  - `e32` is the old way.
- **`MIRLT_HEADING_SOURCES`:**
  - No heading is taken from the first 0.5 s of a reverse, or within 1.5 s of a contact call.
  - A curved stretch is compared against the robot's own path over the same time, so a curve no longer reads as a heading error.
- **`MIRLT_SLIP_TILT=own`:** a slip's tilt only counts past the robot's own driving tilt noise, unless it's standing or slow.
- **`MIRLT_OFFPLAN_SCATTER`:** the off-plan line comes from the robot's own pose-vs-camera scatter at its current speed.
- **`MIRLT_CAM_BIAS_TRACK`:** the bias is learned while driving too, using only the across-the-track part of the gap.
- **`MIRLT_PARKED_REID`:** tried and left off by default. Over 6 seeds it made no difference to contacts (7 with it on, 6 off). It's one switch away as `touch`.
- **Bench additions:**
  - `--robots 1`, which puts every fault on Right.
  - `--case hdc@FRAC`, the deadlock replay.
  - `--tight R`, tight-turn spells.
  - `--e33-cases`, both cases together.
- **Smaller fixes:**
  - `heading.csv` names all its columns up front, so refusal rows keep their text.
  - `stall_seconds.py --commanded` for the next real run.
- **Tests edited:**
  - The stall tests in `test_e32` are pinned to `MIRLT_STALL_CMD=0`, and its firmware-version check now accepts any later version.
  - One `test_e18` case is pinned to the old heading check. Its creeps only happened because the check was stuck.
- **Version bumps:** freeroam-2026-12-12e33, runner, safety group, fastsim, both benches, stall-seconds, firmware 2026-12-12e33.
- **No CLAUDE.md rules changed.**

## What's next
1. Reflash, then a 30-minute home run with Right alone.
2. Run `stall_seconds.py --commanded --healthy-limits` on that run to re-derive the 1.0 s stall limit from commanded stretches. Then the 4-hour proof again.
3. Fix the three-robot pin, beside a parked robot near an edge. Two quick fixes were tried. Opening the planner's wider "menu" search made it worse (656 s), and creeping toward the middle didn't help and added contacts.
4. Fix parked-robot tracking. A robot standing still makes no motion in the picture, and a misnamed sighting moves its keep-clear zone back to the old spot.

## Appendix A: gate list (fail on e32 / pass on e33)
- **Deadlock replay:** 1 robot FAIL → PASS. On the actual e32 code: 574 s and 272 s without roaming.
- **No permanent loss of roaming:** 1 robot PASS. 3 robots: 3 of 18 robot-runs over N (the pin above).
- **0 false stall calls:** FAIL (55 calls) → PASS (0).
- **Negative-delay clock:** PASS on both (bench). Real replay: e33 never moves off the start's value.
- **Slip calls far lower:** real replay 313→42 and 122→5. The bench shows 0 on both, so it can't judge this.
- **Driving not worse:** PASS. **0 falls:** PASS (e32's way had 1). **Pass 95th percentile ≤ 1.0 s:** PASS. **e28–e32 tests:** pass, apart from the known e31 failure.

## Appendix B: files
- **Code:**
  - `tools/fleet/freeroam_core.py`, `freeroam.py`, `safety_group.py`
  - `tools/fleet/freeroam_fastsim.py`, `coord_bench.py`, `e29_pass_bench.py`
  - `tools/analysis/stall_seconds.py`
  - `firmware/home_lab/rawlog.h`, `pose.h`, `home_lab.ino`
- **Tests:** `tools/fleet/tests/test_e33.py`
- **Results:** `docs/results/e33/`
  - Gates: `gates/`, `gate_summary.txt`
  - Replays: `stall_replay.*`, `slip_replay.*`, `clock_trap_replay.*`
  - Other: `roam_gaps.*`, `lost_reports.*`, `e32_real_code_deadlock.txt`, `suite_final.txt`
- **Screenshots:** `docs/screenshots/2026-12-12/`: five `e33-feature-chart-*` charts and one terminal picture.

## Sweep 1: new tests that may now be needed
- The board's commanded-rpm columns, read through the real runner on a live link that mixes old and new firmware.
- A clock-trap case on the bench (it currently works from the real logs only).
- Re-finding a parked robot with a simulated camera that can see robots standing still.
- The across-the-track bias learner on a simulator with two named cameras.
- A three-robot test where a robot is pinned beside a parked one.
- Off-plan halts per driving hour on a real run.

## Sweep 2: possible inaccuracies
- **Accuracy and bias** are still measured against a pose that itself uses the cameras.
- **The stall replay is approximate:** the run's escape pieces aren't logged in `moves.csv`, so they're replayed as non-pivot pieces. That gives one extra "both wheels" call in both versions.
- **The clock replay** uses the 9-a-second FOLLOW poses. It shows the fits sit at the edge, but it doesn't reproduce the 5-in-a-row lock itself.
- **The bench can't produce slips or off-plan scatter.**
- **N = 130 s** comes from one- and two-robot runs.
- **"e32's way"** is e33 with its switches set back, except for the deadlock check, which also ran on the actual e32 code.
- **Chosen numbers:**
  - Worth a design of experiment on the board: 1.5 s after a contact, 0.5 s reverse start, twice the standing limit before 500 rows.
  - No experiment needed: the ×2 alarm margin, 3× its own gap, the 2 cm/s slow band, the 2 cm/s speed band, the 2-minute two-touch window, the 0.3 s pairing gap.
- **Derived numbers:** 3 firmware cuts (from 0 healthy cuts in 4 h), the 10° chord turn, and the slip line at its own 99.9th percentile.
