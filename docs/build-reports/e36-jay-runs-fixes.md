# e36: fixes for Jay-Sun's school Visit points runs of 16 Dec

Build of 17 Dec 2026, branch `e36`. Offline only: logs, simulator, pytest. Nothing here has met a real table.

## Premise

Four of the seven long Visit points runs at the school on 16 Dec ended with "every robot is out (none heard again
within 90 s)". The task: find what ended them, make sure a run never ends because robots went quiet, and fix the
top-ranked problems from the analysis of the same runs (`docs/results/school-2026-12-16-jay-loops/report.md` on main).

## Data

**1. No robot went silent.** Logs of the four runs (`tools/analysis/e36_run_ends.py`):

| Run | Ended after | Holds / rejoins | Battery start to end | Longest gap between robot records | Restarts | Worst WiFi | Picture lag, 95th pct |
|---|---|---|---|---|---|---|---|
| 17:12 | 28 min | 11 / 10 | 42 to 32 % | 13.2 s | 0 | -60 dBm | 2.0 s |
| 17:49 | 16 min | 11 / 10 | 30 to 25 % | 13.0 s | 0 | -56 dBm | 2.0 s |
| 20:12 | 23 min | 11 / 10 | 53 to 42 % | 12.1 s | 0 | -56 dBm | 2.0 s |
| 20:56 | 18 min | 11 / 10 | 34 to 26 % | 8.5 s | 0 | -55 dBm | 2.0 s |

- In every run, the robot's last record came within a few seconds of the end.
- The battery floor was 25 %.
- The Pi's median temperature was 81–83 °C in every run of the day.

**2. What ended them.** Each run ended at the robot's 11th hold, straight after its 10th rejoin.

- The Pi's terminal wording matches the code from before e24 (24 Nov), and its file versions go up to e23 (19 Nov).
- That build capped rejoins at 10 and printed the "90 s" line when the cap was hit.
- The cap has been off by default since e24.

![Rejoins counted through each run](../screenshots/2026-12-17/e36-problem-chart-runs-ended-at-the-rejoin-cap.png)

The four runs that printed the "90 s" line each stop at their 10th rejoin; the other six ended another way.

**3. Why the robot was held so often.**

- **The first hold in every run** was "camera and its own pose disagreed 3 times in a minute". The camera check
  compared the newest picture with the pose *now*. Pictures were 0.25–0.33 s old (median); at 15 cm/s that age alone
  is 4–8 cm, against a 6 cm limit.
- **After that,** the 19 Nov build's fixed 20 s "nothing moved on after it rejoined" rule held the robot again while
  it was driving. That accounts for 64 of the 77 holds, from the analysis.

![Camera against own pose, now and at picture time](../screenshots/2026-12-17/e36-problem-chart-camera-vs-pose-now-and-at-picture-time.png)

At the picture's own time, the camera and the robot agree within about 2.5 cm. Compared with the pose now, the
check saw 6–13 cm and reset the pose, and the next reset often swung the other way.

**4. The starts that failed.**

| Start | What happened |
|---|---|
| 18:19, 18:19, 18:21 | Refused: the Pi's card had 0.54 GB free against a 0.55 GB floor. |
| 18:24 | Started with the robot at 21 %, under the floor. Held at 124 s, then refused at every re-check for the same battery until stopped by hand. |
| 18:43 | Stopped by hand 30 s after the start (battery 15 %). |
| 18:49 | Ran 31 min and was stopped by hand. |

**5. What e36 changes.** Each change is behind a switch in the safety group, with the old way kept.

| Change | Switch (default / old) |
|---|---|
| **A run never ends because robots are quiet, held or out.** Every minute, in the terminal and in Mission Control's alerts, it says which robots are silent, since when, and the likely cause from their last battery and WiFi readings. A robot that answers again is checked and picks up its list. | `MIRLT_QUIET_NEVER_END` 1 / 0 |
| **The run ends, and says why, in three cases:** every robot is under the battery floor and was refused for it; rejoining is switched off; or the others are done and no point is left waiting for the held robot. Stop and the time limit end it as before. | same switch |
| **The camera check carries the picture forward** by what the robot drove since it was taken, then compares. A picture from before the last reset is ignored. | `MIRLT_CAM_GUARD_COMPARE` picture / now |
| **The camera check's limit is measured** from the run's own driving comparisons: median + 5 robust sd once there are 50 samples, between 3 and 12 cm. It's 6 cm until then. | `MIRLT_CAM_GUARD_LIMIT` measured / fixed |
| **A reset sets the carried-forward picture's position,** not where the old picture showed the robot. | `MIRLT_CAM_GUARD_RESET` carried / picture |
| **A step answered "done" faster than it can be driven** is re-planned, but no longer counts toward marking the place as a hazard. | `MIRLT_HAZARD_EVIDENCE` place / any |
| **A robot the start let run under the battery floor** is not refused for the floor at a re-check. | `MIRLT_BATTERY_RECHECK` start / floor |
| **A stop at a point is measured** from pictures carried forward to the moment the stop began. | `MIRLT_POINT_FIX_TIME` stop / arrival |
| **Mission Control shows the commit it runs** and, in red, how many commits it is behind GitHub's main. | not a safety switch; `MIRLT_MC_FETCH=0` stops the background check |

**6. Simulator, before and after** (school table, one robot, 15 cm/s):

| Case | Before | After |
|---|---|---|
| Pictures 0.5 s old, 12 points | 182 camera-check starts, 4 resets, 2 holds | 1 start, 0 resets, 0 holds |
| Pictures 0.45 s old, 90 points, 27 min | not run | 4 starts, 0 resets, 0 holds |
| WiFi cut for 150 s | not obtained (start-up failed under load) | waits, names the robot each minute, rejoins, done |

![Terminal lines of the silence run](../screenshots/2026-12-17/e36-feature-terminal-silent-robot-waited-for-and-rejoins.png)

The run names the silent robot every minute and doesn't end, and the robot rejoins and finishes its list.

**Tests**

- 15 new tests (`tools/fleet/tests/test_e36_jay_runs.py`); each fix is also checked with its switch set to the old way.
- Full fleet suite, run once before the last three commits: 1644 passed, 12 failed.
  - 1 failure was this build's, now fixed.
  - 9 pass when rerun alone.
  - 2 fail the same way on unchanged main (`test_e22_no_standing` wake test, `test_e31` clear-board test).
- `tools/sim/tests` was not run.

## Conclusion

- **Not silence:** the four runs were ended by a 10-rejoin cap in a build from 19 Nov, not by silence, battery, WiFi
  or robot restarts.
- **Behind main:** the school Pi was about four weeks behind main.
- **What fed the cap:** comparing old pictures with the pose now at 15 cm/s, then that build's 20 s rule.
- **What e36 does:** the current code already had the cap off. e36 removes the remaining ways a quiet robot could end
  a run, and fixes the camera check that started the chain.

*The build's own conclusions, not the team's:*
- Updating the school Pi is the largest single fix, larger than any code change here.
- The Pi's heat and picture lag probably made the holds more frequent: 2 s at the 95th percentile in all four ended
  runs, against 0.2–0.6 s in the three that finished cleanly. That's a correlation across eight runs, not a tested
  cause.

## What's next

- **Update the school Pi,** then run one attended Visit points loop at 15 cm/s. Check for:
  - zero camera-check holds;
  - the build line reading "up to date";
  - the measured camera-check limit landing near 4–5 cm.
- **Not done in this build,** in rank order (continued after this report; see the addendum if present):
  1. the hazard re-check and "never plan a visit to the point the robot is on";
  2. the stop lead at the tour speed;
  3. start-screen warnings.
- **Simulator cases not run** (two have unit tests only):
  - a start under the battery floor followed by a hold (unit test only);
  - a short-lived obstacle at a visit point;
  - a rejoin followed by re-plans at 20, 60 and 400 s (unit test only).

**Questions for Nick, substantive:**
1. Two robots, one dead for good, and a point on its list the other robot couldn't take: the run now ends once the
   other robot has done all it can, with the miss listed. Should it instead wait for the dead robot until Stop or the
   time limit?
2. The school USB drive had 16.4 GB free against the 20 GB the frames need, and the card 0.5–0.8 GB. Clear the drive
   before the next session?

**Other:**
3. Is 15 cm/s the speed to keep for the tours? The stop lead is calibrated at 5 and 10 cm/s only.

## Sweep 1: new tests that may now be needed

- A real-table run at 15 cm/s with the new camera check: holds, resets, and the limit it measures.
- The e24b "stuck after a rejoin" rule on a real table; it has only met the simulator.
- A robot that really goes flat mid-run: does the "likely a flat battery" wording fit, and does it rejoin after a
  battery swap?
- Mission Control's quiet alerts and build line in a browser; the build line has a unit test only.
- The Pi update from a 19 Nov build with three local commits (rehearsed in e24 on a clone, not for this state).
- The full suite on an idle machine, since nine failures here were load-related.

## Sweep 2: possible inaccuracies

**Assumptions and reused numbers**
- The Pi's build date is inferred from terminal wording and file version strings, not from a commit hash in the logs.
  The separate analysis names commit 1fa268e plus three local commits; this build didn't check that.
- The picture-time agreement (−0.8 cm median) and the 64 of 77 false holds are the analysis's numbers, reused here,
  not recomputed.
- The simulator's picture age is a constant delay. The real one varies: 0.25–0.5 s, with 2 s stalls.
- The carried-forward positions rest on the robot's own odometry over 0.3–0.5 s. That error is assumed to be well
  under 1 cm but wasn't measured.
- "A refusal is not a hazard" treats every instant "done" as coming from the robot. A real obstacle that makes the
  firmware refuse at once would no longer be marked.

**Chosen numbers, and whether a designed experiment (DOE) should set them**

| Number | Value | DOE? |
|---|---|---|
| `GUARD_FIT_SDS` and `CAM_GUARD_S` | 5 sd, 1 s | Yes: 4, 5 and 6 sd × 0.5, 1 and 2 s, scored on false resets and distance driven on a wrong pose. |
| `GUARD_FIT_MIN_N`, `GUARD_FIT_MOVED_CM` | 50 samples, 0.5 cm | No: they only pick when and which samples count. |
| Camera-check limit floor and ceiling | 3 cm, 12 cm | No. The 3 cm floor is the robot's fix gate, taken from a code note; read it from the robot instead. The 12 cm ceiling is an existing chosen number. |
| `QUIET_BATTERY_NEAR`, `QUIET_TOGETHER_S`, `WIFI_WEAK_DBM` | 5 %, 2 s, −75 dBm | No: they only word a likely cause. Better: record the battery % at which each robot actually stops answering. |
| `QUIET_SAY_EVERY_S`, `BUILD_CHECK_S` | 60 s each | No: display rates only. |
