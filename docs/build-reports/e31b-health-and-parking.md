# Build e31b: health monitoring and parking (branch `e31`, not merged)

Branch `e31` at 7eb9e31; main unchanged. Simulator and logs only; no firmware change. Builds on the e31 work in
progress (per-camera clock, noise gates, front-sensor floor, net stall check).

## Premise
The battery-out run of 10–11 Dec ([report](../results/home-2026-12-10-e30-battery/report.md)) showed four failures
the software didn't see or handle: a dead wheel, a robot that never parked, parked robots that never slept, and a
recorder that died. The e30 run showed bunching in the middle of the board. Nick (11 Dec 05:47) asked for:
- sleep after a confirmed stop, and a free-roam floor of 15 %;
- Center's calibration reverted, with saves refused for broken robots;
- the dead-wheel data used as fault data;
- health monitoring with phone pushes;
- every real failure as a simulator fault;
- no added complexity, a look at the Pi's vision load, and a pre-run health check.

## Data

![Gate runs per seed](../screenshots/2026-12-11/e31b-chart-gate-runs-per-seed.png)
*Driving, hard stops and two robots under 40 cm per seed, for main, e31b and the two "hold on the loop" variants
(simulator, 8 seeds × 20 min, every real fault on; source: coord_bench.py).* No build reaches 65 % driving on every
seed; both hold variants drove less than e30's behaviour.

| Gate (8 seeds, every fault on) | main (e30) | e31b (hold off) | e31b final |
|---|---|---|---|
| Driving ≥ 65 % on every seed | FAIL: 45–64 % (mean 58.8) | FAIL: 35–63 % (mean 57.1) | FAIL: 37–52 % (mean 45.6) |
| Falls | 0 | 1 | 0 |
| Hard stops | 146 | 116 | 114 |
| A pair under 40 cm | 49.5 % | 43.3 % | 55.2 % |
| Pass 95th percentile ≤ 1.0 s | FAIL (4 of 8) | FAIL | FAIL |

- **The bench is too noisy to rank builds this close.**
  - Paired reruns of the same seed swung by up to 35 points: seed 3 gave 24 % on one run and 62 % on the next.
  - The bench times passes by measured CPU × 50, so its results depend on machine load.
- **Holding on the loop** made things worse in both forms tried:

  | Form | Driving | Pair under 40 cm |
  |---|---|---|
  | hold | 46.5 % | 50 % |
  | no escape on the loop | 51.7 % | 47 % |
  | e30's circle and escape (kept as the default) | 57.1 % | 43 % |

![Failed-wheel replay](../screenshots/2026-12-11/e31b-feature-chart-failed-wheel-check-replay.png)
*The slower wheel's turning share over the faster's, per 30 s of driving (source: the battery-out run's real wheel rows
through the new check).* Healthy wheels stay near 1; Center's dead wheel drops to 0 and is flagged about a minute after
it died.

![Dead-wheel scenario](../screenshots/2026-12-11/e31b-feature-chart-dead-wheel-scenario.png)
*The other robots' driving and bunching per seed, main against e31b, with e31b's detection time (simulator,
`--dead-wheel Center@0.2`).* With the dead robot parked, the others drive more and bunch less.

- **Dead wheel:**
  - In the simulator it was flagged on 6 of 6 seeds and the robot parked as an obstacle. The others drove 53–61 %
    (main 40–59 %) and bunched 27–44 % of the time (main 55–63 %). 0 falls.
  - On the real rows, the check flags Center's wheel about a minute after it died. Healthy wheels never went under
    0.56; the dead one never went over 0.35.
- **Battery:**
  - Every robot parked at 15 % on every seed (12 of 12); 7 of the 12 parks used a corner pocket off the loop.
  - The parked robots went to sleep. The last to park is covered by the after-run sleep.
- **Tests:**
  - 1,513 passed, 8 failed.
  - 5 of the 8 pass when run alone.
  - The other 3 already failed or were flaky before this build: two e25b hand-move cases and the e31 floor test.

## Conclusion (Claude's own, not yet checked on the board)
The health pieces work, in the simulator and on the replayed real data:
- the failed-wheel check;
- parking checked first;
- confirmed sleep;
- off-loop park spots;
- the calibration guard;
- the recorder restart;
- the start-up retry;
- the phone pushes.

The traffic gate isn't met by any build once every real fault is in the simulator, and the bench is too noisy to tell
e31b from main. Holding on the loop doesn't fix bunching.

## What changed (each behind a switch in `tools/fleet/safety_group.py`)
**New switches:**
- `MIRLT_PARK_FIRST`: the battery floor is checked first, every tick.
- `MIRLT_SLEEP_CONFIRM`: sleep is sent only after the robot confirms its stop, retried every 3 s.
- `MIRLT_PARK_OFF_LOOP`: park in a free corner pocket off the loop.
- `MIRLT_WHEEL_FAIL`: a wheel turning under 0.28 of the other, two 30 s windows in a row, counts as failed. The robot is
  announced, pushed, parked and put to sleep.
- `MIRLT_CAL_SAVE_GUARD`: no end-of-run calibration saves for a robot with a failed wheel or more than 30 % of steps
  failed.
- `MIRLT_LOST_FRAMES`: both cameras' pictures at every lost and seen-again moment, plus `lost_frames.csv` with labels
  for the detector.
- `MIRLT_REC_RESTART`: both cameras silent for 10 s restarts the recorder, at most once a minute, pushed.
- `MIRLT_L0_RETRY`: two more looks at the start, then the run starts with the robots found.
- `MIRLT_HEALTH_CHECK`: before calibration, each robot turns 30° each way to check both wheels and its battery.
- `MIRLT_TRAIN_HOLD` (off): hold on the loop.

**Other changes:**
- Free-roam battery floor 10 → 15 %.
- `notify.py`: ntfy phone pushes. The topic comes from `~/.config/mirlt/ntfy.json`; without one, pushes are only logged.
- The camera bridge logs each camera's picture age. `MIRLT_SIDE_MAX_HZ` sets the side camera's rate.
- `cal_revert.py` restores a robot's calibration from before a run.
- New simulator faults: dead wheel, dead camera, battery, and the front-sensor floor share.
- `test_e31b.py`: 15 tests, including a replay of the real dead-wheel rows.

The one-wheel "limp to a park spot" mode wasn't built: a one-wheel drive needs its own move model, so the robot parks
where it stands instead.

## Late-fix drift: real A/B plan
- **Design:** four 20-minute runs, record / measured / measured / record (the ABBA order cancels battery and heat
  drift).
- **Rule:** adopt `measured` if driving rises by 5 points or more, accuracy drops by no more than 1 point, and there are
  no more falls.

## What's next
1. Make the bench deterministic (a modelled pass cost instead of CPU × 50), or gate on 16 seeds with a confidence
   interval.
2. A short real run of e31b to check the health pieces on the board.
3. Bunching: try inner lanes as waiting bays.
4. Detector training off the Pi, on the night's 12 GB of frames.
5. A real A/B of the side camera's rate, 5 against 10 a second.

## Sweep 1: new tests that may now be needed
- A deterministic bench mode.
- The health check against a simulated start-up bench (untested on robots; `MIRLT_HEALTH_CHECK=0` turns it off).
- The recorder restart through the real launcher in dry mode.
- Pocket parking with every pocket taken.
- The last robot to park sleeping after the run ends.
- `lost_frames.csv` rows joined to the saved pictures.

## Sweep 2: possible inaccuracies
- **The wheel-fail ratio 0.28** comes from one failure. More real failures will set it better than a DOE would.
- **The 30 s window and 2 strikes** are chosen. A DOE from logs, weighing false alarms against detection time, is worth
  it.
- **The 30 % failed-step share** is the midpoint of one run's values. DOE: no.
- **The pocket clearance, sleep retry, frame rate limit, restart timings, start retries and health-turn angle** are
  chosen. DOE: no.
- **The simulated dead wheel** is an ideal pivot; a real jammed wheel may slip.
- **The 18 s dead camera** assumes the restart works on the Pi.
- **The health check** can't see a robot that sends no wheel rows while idle.
- **All gate verdicts** are subject to the bench noise above.
