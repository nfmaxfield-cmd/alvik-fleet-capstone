# e24b: fixes for the audit of e24 and for the 30 Nov school runs (4 Dec)

Built on `aaabf43`. Simulator, real logs replayed, and page tests only. Nothing was run on robots, Pis or cameras.
**No firmware changed: nothing to flash.** The tilt limit is not changed. RFID is not an input anywhere in this
build and stays off for Jay-Sun's runs.

## Premise

Two things asked for this pass. An independent audit of e24 (3 Dec) found six important gaps and a list of small
ones. The analysis of Jay-Sun's five runs of 30 Nov (`docs/results/school-2026-11-30/report.md`) found four new
faults (N9 to N12), one of which, a fixed 20 s rule, decided three of the five runs and is not touched by e24. The
task: fix each with a test that fails on e24, keep every old way behind a switch, replay the fixes on the real
logs where the logs can show it, and correct the e24 report where it said more than its data.

## Data

### 1. What changed

Every changed behaviour keeps its old way behind a switch in `tools/fleet/safety_group.py` (122 switches now, 7
new, all decided automatically; `docs/how-to/safety-group.md`). Tests are in
`tools/fleet/tests/test_e24b_audit_fixes.py` (23) and `tools/pi/tests/test_update_pi.py` (3 new) unless named.

| Item | What happens now | Old way (switch) | Evidence |
|---|---|---|---|
| 1. The page with a frozen server (audit 1) | Every request the page makes gives up after a time taken from its own poll period (2 s for the two polls, 4 s for STOP) and counts as a miss, so the red "not answering" band shows. The bar says "STOP sent" only after Mission Control has answered; before that "Asking ... no answer yet", and with no answer "STOP may NOT have reached the robots" with how to stop from the Pi | `MIRLT_MC_FETCH_TIMEOUT=0` | Playwright with the server frozen by SIGSTOP, before and after (section 2); 5 screenshots |
| 2. A stop not at its point, no re-plan after (audit 2) | A point counts as "in a list" only while its steps are not done. A stop that was driven and not counted gets its line at once and one retry at the end of the list; the end card gives the real reason (the cm), not "the run was stopped" | `MIRLT_POINT_LISTED=order` | test `a_stop_not_at_the_point_with_no_new_plan...`; simulator case "stops pushed off their points" (section 3) |
| 3. N9: the 20 s rule | "Stuck after a rejoin" is judged from the step in progress: its own planned time x 1.57 + 6.2 s (how much longer real steps took than planned, section 4), and a robot the camera (else its wheels) shows moving toward its target is never stuck. With no step in progress at all: 18.7 s. The watch ends once the rejoined robot finishes a step | `MIRLT_REJOIN_STALL=fixed` | 5 tests; replay on the real logs: 30 Nov 20 holds before, 0 now (section 4) |
| 4. N11: a stop cut by a hold | A robot held in the middle of its stop makes the whole stop again when it rejoins. A stop that lasted less than was asked is never credited: it is a row with `cut = 1` in `stops.csv`, a line in the end card, and is made again at the end of the list | `MIRLT_STOP_CUT=credit` | 3 tests; simulator case "30 s stops" (section 3) |
| 5. N12 and audit 5: the time limit | The Visit points limit is the larger of the plan's (4 x its first plan) and the one asked for (900 s from Mission Control). Past it the run goes on while points can still be reached and the robots are getting on, and the line says what will end it. Where the older rule applies, its "goes on to N s" line is said again each time a new plan moves it, with the one number that is fixed | `MIRLT_VISIT_LIMIT_FLOOR=plan` | 2 tests |
| 6. Audit 3: the heading check | Its numbers are measured on the real turns (section 5): the bound is the largest heading disagreement that stood in the logs (80.9 degrees) x 1.15; a leg waits for a fresh camera heading when its room at that bound is within the body, the stopping room and the 1.7 cm a leg strays by itself; tolerance 5.3 degrees (3 x the measured spread); the camera heading is compared with the robot's own 0.34 s earlier (the measured picture age); pictures that still show the heading from before the turn are not used; with no heading picture for 4.1 s it drives and is checked on the way. The check now sees the site's plates (e24 read the wrong list). The camera guard no longer judges heading while the robot turns | `MIRLT_HEAD_BOUND=jump`, `MIRLT_GUARD_IN_TURN=compare` | 5 tests; replay on 720 real turns and 13 real guard resets (section 5) |
| 7. Audit 4: a driving robot the camera loses (D1) | The room its doubt has left is measured to keep-outs, plates and held robots' outlines as well as edges (in the direction of each); its stopping room uses the speed it has now; the slow speed is sent again at each new step while it is still unseen | `MIRLT_BLIND_KEEPOUT=edges` | 2 tests |
| 8. Audit 6: the e24 report | A section "e24b corrections" at the end of `e24-nov24-school-and-usability.md`: 13 rows, each naming the place, what it says and what the data supports | - | the section |
| 9. Small items | The update: an update cut off after its stash is found by the next one and its choices carried; Mission Control open but silent is never taken as "no run"; the words name the command that was typed; nothing is listed as kept that was just put back; a Pi on another branch gets main backed up. The planner keeps its base map. No `preexec_fn` from the threaded server. The USB move's words say what its check does. `[chosen]` marks on five numbers. A typed order with an unknown sticker refuses the Start and names it (page and server); "Run again" keeps the last order that really started; messages move off the phone's list chooser | `MIRLT_SIGINT_CHILD=preexec` for the launcher change | 6 tests; update rehearsed 5 ways (section 6); Playwright (section 2) |
| 10. N10: tilt | **The limit is unchanged.** Every run now records, per robot, its standing roll and pitch and how far it tilts from them while moving (`tilt_record` in `run_plan_summary.json`, `tilt_record.json` in the run folder, the 8 largest moments with what it was doing and where) | a record only | test `each_robots_tilt_..._is_recorded_and_nothing_acts_on_it` |

Found while building (not in either input), fixed and tested:

- e24's heading check and blind rule read the map's obstacle list; the school's outlet plates are in its keep-out
  list. So on a real map neither counted plates. Both do now.
- A stop carried over from the plan before (the robot stands in it while a new plan comes in) was called "in no
  robot's list" 10 s before it was credited (simulator, 30 s stops).
- A robot halted in its stop for longer than 60 s (everyone holds while another robot is checked again) was given
  0.1 s of stop afterwards. It now makes the whole stop again at once.
- "Pause after turns" was written again on every loop while the heading check waited (229 "pauses" for 4 points).

### 2. The page with the server frozen (Playwright, practice mode)

Same script on both versions (`docs/results/e24b-audit-fixes/frozen_stop_case.js`): a practice run, the server
frozen with SIGSTOP so requests hang, STOP pressed, the server thawed.

| Moment | e24 (453e81c) | e24b |
|---|---|---|
| Order "P01,P99" typed, Start pressed | "Practice started": a run with every point shared out | "Not started: ... No such sticker here: P99"; nothing starts |
| Server asked directly for "P01,P99" | Starts a run that refuses itself; button then "Run again: P01, P99" | Refused before anything starts; "Run again" keeps the last real order |
| Phone, list sheet open, a message shown | The message lies over the sheet | The message is at the top |
| Frozen for 7 s | No red band | Red band: "Mission Control is not answering since ..." with the Pi's stop command |
| STOP pressed, 1.5 s later | "STOP sent to every robot: waiting for each to confirm" | "Asking Mission Control to stop every robot: no answer yet" |
| 6 s after STOP | Still "STOP sent to every robot" | "STOP may NOT have reached the robots ... (no answer in 4 s)" and how to stop from the Pi |
| Said "STOP sent" while frozen | yes | no |
| Thawed, STOP pressed | - | "Stopping... Alpha: stopping, Bravo: stopping"; run ended, end card shown |

<sub>The server answers `/api/start` in 5 to 36 ms when it is well (60 requests in these runs), against the 2 s
after which the page gives up.</sub>

![e24b's page 6 s after STOP with the server frozen](../screenshots/2026-12-04/e24b-feature-stop-may-not-have-reached.png)

The page with the server frozen and STOP pressed: the red band and the bar both say the STOP may not have got through and give the Pi's command.

### 3. Acceptance in the simulator

Before = e24 (`453e81c`), after = this build (`2dcb259`, the code as acceptance started), on the school stand-in
(`school23`), two robots, 10 cm/s, one simulator run at a time.

| Case | Seed | Code | Points reached of asked | Last line | Run time (s) | Re-plans | Times held out | Held again for "nothing moved on" | Stops not at the point / tried again | Short stops credited | Heading checks: waited / corrected | Nearest keep-out / edge (cm) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 4 + 4 points, a list per robot | 5 | before | 8 of 8 | done | 88 | 0 | 0 | 0 | 0 / 0 | 0 | 11: 0 / 0 | 12.7 / 13.5 |
| 4 + 4 points, a list per robot | 5 | after | 8 of 8 | done | 89 | 0 | 0 | 0 | 0 / 0 | 0 | 12: 3 / 0 | 12.8 / 13.4 |
| 20 + 20 points, a list per robot | 5 | before | 40 of 40 | done | 322 | 0 | 0 | 0 | 0 / 0 | 0 | 41: 3 / 0 | 12.0 / 13.4 |
| 20 + 20 points, a list per robot | 5 | after | 40 of 40 | done | 353 | 17 | 1 | 0 | 0 / 0 | 0 | 43: 8 / 0 | 11.9 / 13.4 |
| 20 + 20 points, a list per robot | 41 | before | 40 of 40 | done | 317 | 0 | 0 | 0 | 0 / 0 | 0 | 40: 3 / 0 | 11.3 / 14.1 |
| 20 + 20 points, a list per robot | 41 | after | 40 of 40 | done | 328 | 0 | 0 | 0 | 0 / 0 | 0 | 43: 11 / 0 | 11.3 / 14.1 |
| 20 + 20, each list in the other robot's half | 32 | before | 40 of 40 | done | 335 | 0 | 0 | 0 | 0 / 0 | 0 | 43: 2 / 0 | 11.6 / 13.4 |
| 20 + 20, each list in the other robot's half | 32 | after | 40 of 40 | done | 341 | 0 | 0 | 0 | 0 / 0 | 0 | 47: 6 / 0 | 11.6 / 13.5 |
| 20 + 20, each list in the other robot's half | 42 | before | 40 of 40 | done | 332 | 0 | 0 | 0 | 0 / 0 | 0 | 42: 5 / 0 | 11.6 / 13.4 |
| 20 + 20, each list in the other robot's half | 42 | after | 40 of 40 | done | 396 | 5 | 2 | 0 | 0 / 0 | 0 | 46: 10 / 0 | 11.6 / 13.4 |
| 4 + 4, stops pushed 9 cm off their points (not reached), no re-plan after | 41 | before | 8 of 8 | done | 92 | 5 | 0 | 0 | 1 / 1 | 0 | 11: 0 / 0 | 11.9 / 14.6 |
| 4 + 4, stops pushed 9 cm off their points (not reached), no re-plan after | 41 | after | 8 of 8 | done | 100 | 5 | 0 | 0 | 1 / 1 | 0 | 14: 3 / 0 | 12.0 / 14.1 |
| 4 + 4, stops pushed 9 cm off their points (not reached), no re-plan after | 42 | before | 8 of 8 | done | 100 | 8 | 0 | 0 | 0 / 0 | 0 | 10: 0 / 0 | 9.0 / 13.4 |
| 4 + 4, stops pushed 9 cm off their points (not reached), no re-plan after | 42 | after | 8 of 8 | done | 101 | 8 | 0 | 0 | 0 / 0 | 0 | 13: 3 / 0 | 7.8 / 13.4 |
| Alpha restarts 30 s in, then drives 150 to 350 cm legs (the 30 Nov pattern) | 41 | before | 6 of 6 | done | 418 | 19 | 4 | 3 | 0 / 2 | 1 | 20: 2 / 0 | 11.4 / 17.7 |
| Alpha restarts 30 s in, then drives 150 to 350 cm legs (the 30 Nov pattern) | 41 | after | 6 of 6 | done | 333 | 6 | 2 | 0 | 0 / 1 | 0 | 14: 4 / 0 | 11.3 / 18.3 |
| Alpha restarts 30 s in, then drives 150 to 350 cm legs (the 30 Nov pattern) | 42 | before | 2 of 6 | Ended: 2 of 6 points reached | 156 | 12 | 2 | 1 | 1 / 1 | 0 | 5: 1 / 0 | 16.3 / 30.7 |
| Alpha restarts 30 s in, then drives 150 to 350 cm legs (the 30 Nov pattern) | 42 | after | 6 of 6 | done | 304 | 3 | 1 | 0 | 0 / 0 | 0 | 15: 4 / 1 | 11.4 / 17.4 |
| 3 + 3 with 30 s stops, Alpha restarts 30 s in (a hold in the middle of stops) | 41 | before | 5 of 6 | Ended: 5 of 6 points reached | 230 | 6 | 2 | 1 | 0 / 0 | 1 | 8: 0 / 0 | 12.3 / 18.4 |
| 3 + 3 with 30 s stops, Alpha restarts 30 s in (a hold in the middle of stops) | 41 | after | 6 of 6 | done | 269 | 5 | 1 | 0 | 0 / 1 | 0 | 13: 2 / 0 | 11.7 / 18.8 |
| 3 + 3 with 30 s stops, Alpha restarts 30 s in (a hold in the middle of stops) | 42 | before | 5 of 6 | Ended: 5 of 6 points reached | 428 | 19 | 5 | 4 | 0 / 1 | 1 | 13: 1 / 1 | 11.9 / 17.8 |
| 3 + 3 with 30 s stops, Alpha restarts 30 s in (a hold in the middle of stops) | 42 | after | 6 of 6 | done | 275 | 5 | 1 | 0 | 0 / 1 | 0 | 14: 3 / 2 | 11.8 / 17.8 |
| 4 + 4, a 25 degree gyro jump at Alpha's turn (40 s in) | 5 | before | 8 of 8 | done | 89 | 0 | 0 | 0 | 0 / 0 | 0 | 11: 0 / 1 | 12.7 / 13.4 |
| 4 + 4, a 25 degree gyro jump at Alpha's turn (40 s in) | 5 | after | 8 of 8 | done | 90 | 0 | 0 | 0 | 0 / 0 | 0 | 14: 2 / 2 | 12.7 / 13.4 |
| 4 + 4, a 25 degree gyro jump at Alpha's turn (40 s in) | 41 | before | 8 of 8 | done | 89 | 0 | 0 | 0 | 0 / 0 | 0 | 11: 1 / 1 | 12.3 / 14.0 |
| 4 + 4, a 25 degree gyro jump at Alpha's turn (40 s in) | 41 | after | 8 of 8 | done | 89 | 0 | 0 | 0 | 0 / 0 | 0 | 13: 3 / 1 | 12.3 / 14.1 |

![Every acceptance run, before and after](../results/e24b-audit-fixes/acceptance_runs.png)

Each mark is one simulator run (orange triangle: e24, blue circle: e24b), points reached above and run time below: the two versions differ in the two restart cases, where e24 was held again for "nothing moved on", credited short stops and missed points.

<sub>26 runs: 7 cases, 2 seeds each (41 and 42 are new; 5 and 32 were used by e24 and the audit), except 4 + 4
with one seed. Cut from the plan: the second 4 + 4 seed, because the server restart cost four hours and the plain
list is the least informative case. "Points reached" counts points a robot truly stopped at, by the simulator's own
positions. Two runs per case say what happened in those runs; they are not a prediction.</sub>

What the rows show, case by case:

- **Restart, then long legs (N9):** e24 was held again for "nothing moved on" 3 times and once, took 19 and 12
  re-plans, credited one short stop, and one run ended with 2 of 6 points. e24b: never held for it, 6 of 6 twice.
- **30 s stops with a restart (N9 and N11):** e24 was held again 1 and 4 times, credited one 0.1 s stop in each
  run and ended with 5 of 6 twice. e24b: no short stop credited (the cut stop is written as cut and made again),
  6 of 6 twice.
- **Gyro jump:** both versions find and correct the jump (e24 already did). e24b made one extra correction in one
  run (7.1 degrees, straight after the first one's re-turn) and two in the 30 s-stop run of seed 42: the remaining
  false corrections of section 5, seen in the simulator too.
- **Stops pushed off their points:** this case did not separate the versions. The push also made new plans (5
  and 8 re-plans), and e24 retries a missed point when a new plan follows; the plain case (no new plan) did not
  come up in these four runs. It did in a trial run on e24b before the queue (P21 stood 9.1 cm off with no new plan
  after: line at once, retried at the end, 8 of 8) and in the audit's own run on e24 (two points lost, "done").
  The evidence that e24 fails the plain case is the unit test and the audit's run, not this table.
- **4 + 4, 20 + 20, crossed:** every point reached on both. e24b waits for heading pictures at 6 to 11 of about
  45 turns (e24: 2 to 5) and its two clean long runs took 6 and 11 s longer (2 to 3 %).
- **Two e24b long runs were not clean** (20 + 20 seed 5: a turn-back, 17 re-plans, 31 s longer; crossed seed 42:
  two holds, 64 s longer). Both came from the older blind rule ("its possible-locations circle"), with a learned
  doubt of 33 cm and 98.6 cm after about 8 and 5 cm driven unseen; in the second run a camera fix 20 cm from the
  robot had been taken into its odometry record 21 s earlier. That rule and that record are unchanged since e24,
  and e24's four long runs did not meet it. *My reading, not checked:* this is the stand-in's chance (where a
  loss or a wrong fix falls), but 2 of 4 against 0 of 4 does not rule out that e24b makes it more likely. It is in
  Sweep 1 and the questions.

### 4. N9 on the real logs

![Step time against its plan, with the two rules](../results/e24b-audit-fixes/step_time_and_stall_rule.png)

Each grey dot is one real step (its planned time across, the time it took up); each orange cross is a step that was in progress when the 20 s rule held the robot: every cross lies inside what steps of that length normally take, and under the blue line that replaces the rule.

- **The numbers (M: measured):** 2,156 steps started and finished in the 18 school runs that drove. Steps of 1 s or
  more took at most 1.57 times their plan in 99 of 100 cases; the largest overrun was 6.2 s; 99 of 100 steps
  started within 18.7 s of being sent (`step_times.json`).
- **Replay (M):** the run's own records (steps, own pose, camera track, re-plan times) were fed to the new rule
  for every stretch between a rejoin and a "nothing moved on" hold. 30 Nov: 20 holds before (6, 7 and 7 in runs
  3, 4 and 5), **0 now**. 23 Nov: 5 before, 1 now, and that one had no step in progress and a robot that did not
  move (a real stall) (`stall_replay30.json`, `stall_replay23.json`).

<sub>After the old rule's hold the real run went another way, so each stretch is judged only up to that
moment.</sub>

### 5. The heading check and the camera guard on the real logs

![The heading check on the real turns, e24 beside e24b](../results/e24b-audit-fixes/heading_check_replay.png)

Each dot is one real turn: across, the true difference between the camera's and the robot's heading afterwards; up, what the check read; coloured marks are turns the check would have corrected, and the ones in the middle column are headings that were right.

| | e24's numbers | e24b |
|---|---|---|
| Real turns finished / with a reading from the check | 720 / 676 | 720 / 676 |
| Tolerance | 4.4 degrees (from the bridge's default) | 5.3 degrees (3 x the measured spread, 1.78) |
| Turns it would correct | 62 | 40 |
| ... where the heading truly was off (**true**) | 28 | 24 |
| ... where the heading was right (**false**) | 31 | 13 |
| ... no truth to judge by (fewer than 3 pictures after) | 3 | 3 |
| True differences of 9 degrees or more that it corrects | 6 of 6 | 6 of 6 |

<sub>Truth: the median of camera minus own heading over the pictures taken after the turn, each against the robot's
own heading at the picture's time. Spread: the robust sigma, 1.4826 x the median distance from the median.
The 5 true corrections e24b no longer makes were of 4.9 to 6.5 degrees (it gains one of 6.3); the 13 false ones it still makes read 5.4 to 7.0 degrees.</sub>

- **Every heading disagreement that stood (M):** 13 stretches of 1 s or more with both headings steady and 10
  degrees or more apart. The five largest (80.9, 59.0, 58.2, 46.4 and 40.4 degrees) all followed a camera guard
  reset from an old picture in a turn; the audit's 46.6 is the fourth. The gyro jumps are 27 to 30.
- **The camera guard (M):** 13 resets on heading alone in the two days (9 on 30 Nov, as that report found). With
  e24b's rule 12 of the 13 would not have been made, all 9 of 30 Nov among them. The one left followed a wrong
  reset by more than 4 s.
- **Picture age (M):** 0.34 s median, 0.73 s for 95 of 100, 4.07 s the oldest, over 65,204 pictures.

### 6. The update, rehearsed on a mirror of the school Pi

The mirror is rebuilt from the Pi's own git state sent with the 30 Nov runs (`pi-mirror/pi-git-30nov.txt`: the
same as on 23 Nov) and Jay-Sun's three changes as patches; "GitHub" is a copy of this repo
(`update_rehearsal_e24b.sh`; outputs in `update-rehearsal/`).

| Case | Result |
|---|---|
| The first-time steps exactly as below | PASS. The backup branch holds the Pi's old commit with Jay-Sun's 3 commits; the edited site file is byte-identical in the backup folder; both `.bak` files and the camera names file untouched; the next `./run-fleet-pi.sh update` says "already" |
| Cut off right after its stash, typed again | The second run says an earlier update was interrupted, carries the choice from its stash (`capture.fps = 15`), PASS |
| Typed in the wrong folder | FAIL, nothing changed; the advice names `python3 ~/update_pi.py` |
| Mission Control's port open, nothing answering | FAIL after 3 tries, nothing changed: "it cannot be told whether a run is going" |
| GitHub's newest code does not compile | FAIL; the Pi is back exactly (same commit, the uncommitted edit back in its file); no line lists a stash or file that was put back |

<sub>The mirror's uncommitted edit is a guess (capture 10 to 15): the Pi's state file says the site file is
edited, not how.</sub>

### 7. Tests

| Suite | Result on this build |
|---|---|
| Fleet (`tools/fleet/tests`) | 1261 passed, 11 skipped, 2 passed that are marked as expected to fail, 1 failed, in 35 min 30 s. The one failure was `test_e12`'s check that `interrupted` is the last column of `stops.csv`; this build appends two columns after it. The check was corrected (commit `e24b 14`) and the test passes alone; the whole suite was not run a second time |
| Pi (`tools/pi/tests`) | 143 passed |
| Analysis (`tools/analysis`) | 16 passed |
| Simulator (`tools/sim/tests`) | 122 passed, 2 failed: the two in `test_follow.py` that failed before e24 |

New tests: 23 in `tools/fleet/tests/test_e24b_audit_fixes.py` and 3 in `tools/pi/tests/test_update_pi.py`. Run
against e24 (`453e81c`): 23 of 23 and 3 of 3 fail. Three older tests were changed because the behaviour they
pinned changed on purpose: e24's "turn driven again" test gets its pair of pictures (the wider bound makes that leg
wait), e23's "dwell finished at the point" test uses a whole stop (a 0.1 s stop is a cut stop now), and e24's
launch test looks for the wrapper instead of `preexec_fn`. `test_e22_no_standing`'s 31 cm test (flaky 2 to 3 times
in 12 on both versions, by the audit) passed in this run.

## Conclusion

- Each of the ten items has a change, a switch for the old way where behaviour changed, and a test that fails on
  e24, or a recorded run.
- On the real logs the two rules that cost the most on 30 Nov would not have fired: the 20 s rule (20 holds to 0)
  and the camera guard's heading reset in a turn (9 of 9).
- The heading check on real turns makes fewer than half the wrong corrections it did (13 against 31), and still
  about 1 turn in 50 would be corrected when its heading was right.
- In the simulator the two restart cases went from 18 of 24 points on e24 (held again 9 times, 3 short stops
  credited) to 24 of 24 on e24b; the other cases reached every point on both. Two of e24b's four long runs had a
  turn-back or holds from an older rule that I could not tie to this build or clear it of.
- *My own conclusions, not the team's:* (1) the 80.9 degree bound makes almost every leg wait for its heading
  pictures after a turn (about 1 s a turn in the replay); it is the right default only until the guard fix is
  seen to hold on the table. (2) The "false" heading corrections are small (5.4 to 7.0 degrees) and cost one
  re-turn each; they are a time cost, not a safety one. (3) e24's own acceptance never exercised the plain
  not-reached case, the frozen page or a plate in the heading check; simulator cases need to be made from each
  real fault, not only from the faults the build expects.

**Not done, and why**

- **The plain not-reached case was not shown against e24 in the acceptance table** (the simulator case made new
  plans); the unit test, a trial run and the audit's run carry it.
- **Acceptance was cut** from the plan by one case-seed (4 + 4, second seed) after the server restart.
- **The fleet suite was not run a second time** after the one test correction; that test passes alone.
- **The two unclean long runs were not traced to the end** (why the odometry record's doubt reached 98.6 cm);
  no change was made to that rule or record.
- **The audit's remaining small items not touched:** the start crawl's second 3 cm in a direction not yet known,
  the card scan at every real start, and `MIRLT_MOVE_NESTED` read outside the safety group (the audit itself
  called these minor or arguable).
- **The home Pi's update was not rehearsed on the home Pi's own state** (not known here); the school Pi's was.
- No firmware change was needed, so none was made. The tilt limit is unchanged on purpose.

## What's next

1. Today: update the home Pi (steps below) and start the 4-hour free roam.
2. Update the school Pi (steps below) before Jay-Sun's next session (see question 10 first); then one one-robot mixed list and one
   two-robot 20 + 20. First things to read afterwards: holds after a rejoin, `turn_heading` in the summary (waits
   and corrections), any `cut` rows in `stops.csv`, and `tilt_record.json` for AL-EB54.
3. Nick's answers to the questions below.
4. After that session: the usual logs-only analysis with the heat tracker, and the measured numbers of this build
   (step times, heading spread, picture age) worked out again with the new runs.

## (a) HOME Pi: check, update, start the 4-hour free roam (Nick)

Every box is one command. Type it, press Enter, and wait for what "You should see" says before the next box.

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

**4.** In the same PowerShell window (this only looks; nothing changes):

```
git log --oneline -1
```

You should see one line: a 7-character code and a build name (for example `e21` or `e22`). Whatever it says is
fine; it tells us where the home Pi was. Copy that line for me.

**5.** In the same PowerShell window (this only looks):

```
git status --short
```

You should see nothing, or a few lines starting with `M` or `??`. Either is fine: the update backs up everything
that is only on this Pi. Copy the lines for me if there are any.

**6.** In the same PowerShell window:

```
git fetch origin
```

You should see a few lines ending with `main -> origin/main`, or nothing. Nothing on the Pi has changed yet. If it
says `fatal` or `Could not resolve host`, the Pi has no internet: stop here and send me that screen.

**7.** In the same PowerShell window:

```
git show origin/main:tools/pi/update_pi.py > ~/update_pi.py
```

You should see only the `$` line again. If it says `fatal: path ... does not exist`, step 6 did not finish: do step
6 again.

**8.** In the same PowerShell window:

```
python3 ~/update_pi.py
```

It takes about a minute and says each step in plain words. The last block should start with
`PASS: this Pi is on GitHub's newest code` and list where each backup is. Nothing is deleted.

- If it says `FAIL: ... is running ...` or `a run is going`: nothing was changed. Wait for the run to end, then type
  the box of step 8 again.
- If it says `FAIL: Mission Control is open but did not answer`: nothing was changed. Type the box of step 8 again
  after a minute.
- Any other `FAIL`: the Pi is as it was before. Do not type anything else; send me that screen.

**9.** In the same PowerShell window:

```
git log --oneline -1
```

You should see a line whose build name starts with `e24b`.

**10.** In the same PowerShell window:

```
python3 tools/fleet/safety_group.py show | tail -1
```

You should see `Safety group: every switch on its automatic default (122 switches; tools/fleet/safety_group.py show)`.
If it names switches set by hand, send me that line before the run.

**11.** Put the three robots on the board: charged, switched on, 30 cm from every edge and 40 cm from each other,
nothing else on the board. Then, in the same PowerShell window:

```
./run-fleet-pi.sh freeroam 4
```

You should see `Free roam started in tmux session 'freeroam' (time cap 4 h; each robot parks at 10 % battery)` and
`You can close this window and switch Tailscale: it keeps running on the Pi.` If it says `A run is going` or
`A free roam is already running`, send me that screen.

**12.** Five minutes later, in the same PowerShell window:

```
./run-fleet-pi.sh freeroam-status
```

You should see `Free roam ...: N min` and one line per robot with its battery and how many moves it has made. To
watch the board, open `http://100.122.222.75:8000` in the laptop's browser. You can close PowerShell now; the run
keeps going on the Pi.

**To stop everything at any time** (the same PowerShell window, after steps 2 and 3 if you closed it):

```
./run-fleet-pi.sh stopall
```

**Sending me the run.** It ends by itself after 4 hours or when every robot has parked at 10 %, and uploads itself
to GitHub. When it is over, do steps 1 to 3 again, then in the same PowerShell window:

```
./run-fleet-pi.sh freeroam-status
```

You should see a line starting with `ENDED:` and the run's name (`freeroam-<date>-<time>-freeroam`). Copy the last
15 lines of that screen into the chat: they hold the run's name and whether the upload went through. Charge the
robots straight after the run.

Firmware: nothing changed in e24b, nothing to flash. The run's start-up lines say which firmware each robot has.

## (b) SCHOOL Pi: the first update (Nick)

This first update is longer than the next ones, because the update command is not on the Pi yet. After it, an
update is steps 1 to 3 and then `./run-fleet-pi.sh update`.

**1.** On the laptop, click the **Tailscale** icon near the clock and switch the account to **joincapstonedb**.

**2.** Open **PowerShell** on the laptop. In that PowerShell window:

```
ssh nick@100.72.183.28
```

Type the Pi's password if it asks. You should see a line ending in `$`. If it says `timed out` or
`could not resolve`, Tailscale is on the wrong account: do step 1 again.

**3.** In the same PowerShell window:

```
cd ~/alvik-fleet-capstone
```

You should see the `$` line again, now with `alvik-fleet-capstone` in it.

**4.** In the same PowerShell window:

```
git fetch origin
```

You should see a few lines ending with `main -> origin/main`, or nothing. Nothing on the Pi has changed yet. If it
says `fatal` or `Could not resolve host`, the Pi has no internet: stop here and send me that screen.

**5.** In the same PowerShell window:

```
git show origin/main:tools/pi/update_pi.py > ~/update_pi.py
```

You should see only the `$` line again. If it says `fatal: path ... does not exist`, step 4 did not finish: do step
4 again.

**6.** In the same PowerShell window:

```
python3 ~/update_pi.py
```

It takes about a minute and says each step: closing Mission Control, getting GitHub's newest code, backing up
everything that is only on this Pi (Jay-Sun's three changes and the edited site file), putting the code on GitHub's
newest, checking the result. The last block should start with `PASS: this Pi is on GitHub's newest code`, then
`3 commits made on this Pi are not on GitHub; they are kept on the branch pi-backup-...`, then where each backup
is. Nothing is deleted.

- If it says `FAIL: Mission Control is running Visit points` (or another run's name): nothing was changed. Wait for
  the run to end or press STOP in Mission Control, then type the box of step 6 again.
- If it says `FAIL: Mission Control is open but did not answer`: nothing was changed. Type the box of step 6 again
  after a minute.
- Any other `FAIL`: the Pi is as it was before. Do not type anything else; send me that screen.

**7.** In the same PowerShell window:

```
./run-fleet-pi.sh local
```

Among the lines you should see `Camera 2 (side): ON. Capture rate: 10 a second` or `... 15 a second` (which one
depends on the edit that was on the Pi; the reason in brackets after it may differ). If camera 2 says `off`, send
me that screen before a run.

**8.** In the same PowerShell window:

```
python3 tools/fleet/safety_group.py show | tail -1
```

You should see `Safety group: every switch on its automatic default (122 switches; tools/fleet/safety_group.py show)`.

**9.** In the same PowerShell window:

```
./run-fleet-pi.sh mc
```

You should see a line with `:8095` in it. If step 6 said it started Mission Control again, this says it is already
open: that is fine.

**10.** In the laptop's browser (still on the **joincapstonedb** Tailscale account), open
`http://100.72.183.28:8095/`. You should see Mission Control with the table's map first. Choose **Visit points**
and you should see a box "Type the order" under the map.

Firmware: nothing changed, nothing to flash.

## Questions for Nick

**Substantive**

1. **The time limit.** Built as: the larger of 4 x the plan and the 900 s asked for, and past it the run goes on
   while points can still be reached and a point or a step was finished within 4 x the plan's time per point. A run
   with every robot held and nobody helping still ends at that limit. Keep this, or no time limit at all for Visit
   points (only Stop ends it)?
2. **The tilt limit (N10).** Unchanged at 4 degrees for 0.3 s. AL-EB54 trips it on the flat table (4.3 to 4.9
   degrees from standing, four times in two days). From the next session each run records every robot's own tilt.
   Is a limit per robot, taken from its own record, acceptable for a safety number, or should 4 degrees stay and
   AL-EB54 be looked at by hand first? Is anything on the table at P12, P26 or P37?
3. **A cut 30 s stop and Jay-Sun's data.** Built as: a stop cut short is never a visit; it is made again (at once
   when the robot rejoins, else at the end of the list) and the cut one is a row with `cut = 1` in `stops.csv`. So
   a point can have a cut row and a whole row, and the robot stood at it twice. Is that right for his data, or
   should a cut stop end the point (no second stop), or should the cut rows be left out of `stops.csv`?
4. **The heading bound.** Built as 80.9 degrees x 1.15 = 93, the largest disagreement in the logs. All five over 40
   degrees came from the camera guard resetting heading in a turn, which this build stops. With 93 nearly every leg
   waits about a second for its heading pictures after a turn. Keep 93 until a school session shows the guard fix
   holding, then go back to the gyro jumps (30 measured, x 1.15 = 35)? Or go to 35 now?
5. **A lone robot under the battery floor** finishes its list (the e24 report's question said the opposite).
   Should it stop instead?
6. **A stop kept as one after a short halt.** A robot halted in its stop for under 60 s that did not move 2 cm
   keeps it as one stop marked `interrupted` (since e12). Over 60 s it now makes the whole stop again. Is 60 s
   right for Jay-Sun's 30 s stops, or should any halt in a stop make it again?

**Other**

7. The home Pi's `git log` and `git status` lines from steps 4 and 5 above: which build was it on?
8. What is the uncommitted edit to the school site file on the school Pi? The update keeps it either way; knowing
   it tells which capture rate step 7 should show.
9. e24's still-open questions (Q-c, Q-e, Q-f, New 1 to New 5) are unchanged by this build.
10. Two of e24b's four long simulator runs had a turn-back or holds because a robot's learned odometry doubt
    jumped to 33 and 98.6 cm (an older rule, unchanged). Do you want that traced before the school Pi is updated,
    or is one school session on e24b the quicker test?
11. Should the "false" heading corrections that remain (about 1 turn in 50, each one extra turn) be reduced
    further by waiting for a third picture, at about 0.2 s more per checked turn? (DOE: yes, pictures 2 / 3 / 4
    against false and missed corrections, on the recorded turns.)

## Sweep 1: new tests that may now be needed

- **On the school table:** a one-robot mixed list with a deliberate hold (cover the robot's tag for 5 s near an
  edge), then watch for any hold after the rejoin; a 30 s-stop list with the same; a two-robot 20 + 20.
- **The frozen page on the real Pi:** freeze is hard to make by hand; pulling the laptop off Tailscale mid-run
  shows the same band and STOP wording.
- **Heading check waits on the Pi:** `turn_heading` in the summary: how many turns waited and for how long with
  the 93 degree bound, against the replay's 1.0 s median.
- **The older blind rule and the odometry record:** a simulator test that puts one camera fix 20 cm off into a
  robot's record on both versions and then loses the camera for a second: does the doubt jump to tens of cm, and
  does e24b differ from e24? (Two of e24b's four long acceptance runs met this; none of e24's.)
- **The blind rule beside a plate:** a robot passing a plate at the planned clearance while the camera loses it,
  in the simulator with the school's loss lengths (the stand-in has losses, but no run here put one beside a
  plate on purpose).
- **The slow speed sent again:** a simulator run that checks the robot's true speed on the leg after a blind
  slow-down (the unit test checks the command, not the speed).
- **An update interrupted at other moments** (during the checkout, during the checks): only "right after the
  stash" was rehearsed.
- **The update on the home Pi's real state:** rehearsed for the school Pi's state only.
- **The tilt record against the firmware's own tilt number** on a robot that trips: the record uses raw rows, the
  firmware its own reference.
- **A stop cut twice** (cut, made again, cut again): the second cut is reported as missed; not run.
- **Page tests inside pytest** (still Playwright scripts in the results folder).

## Sweep 2: possible inaccuracies

- **The replays use the logs of runs that went another way.** The stall replay judges each stretch only up to the
  old hold. The heading replay runs the check on turns after which the real robot drove on; with the check in
  force some legs would have waited instead.
- **Picture arrival times are rebuilt** from the bridge's detection times (the run does not log them); a picture
  with no match is given the median age.
- **"Truth" for a heading is the camera's** median after the turn. A camera heading that is itself wrong (tag
  read at a slant) counts as truth.
- **The mirror's uncommitted edit is a guess** (capture 10 to 15).
- **The simulator stand-in is 23 Nov's two-robot day**; one-robot runs lose the camera far less often.
- **Two seeds per acceptance case** (one for 4 + 4). They say what happened in those runs.
- **The page was run in practice mode** in a desktop Chromium at 1366 x 768 and 390 x 844, not on a phone.
- **The 4 hours the server was down** split this build in two sittings; the acceptance "after" code is the commit
  the queue started on (`2dcb259`), and only documents, charts and scripts changed after it.

Numbers in this build, each marked in the code:

| Number | Value | Where | Kind | DOE? |
|---|---|---|---|---|
| Step may take | plan x 1.57 + 6.2 s | `run_plan.py` STEP_TIME_RATIO, STEP_TIME_OVER_S | measured (2,156 real steps) | No: measure again with new runs |
| Nobody with a step in progress = stuck after | 18.7 s | STEP_START_WAIT_S | measured (99 of 100 steps had started) | No |
| Motion looked for over / counts from | 3 s / 1 cm or 3 degrees | STALL_WINDOW_S, STALL_MOVE_CM, STALL_MOVE_DEG | chosen | No: the robots held by mistake moved 24 cm or more in such a window |
| A stop is whole when short by at most | 0.3 s | STOP_SHORT_S | chosen from data (whole stops were 0.01 s short at most, cut ones lasted 0.1 s) | No |
| Heading error a turn may hide | 80.9 degrees x 1.15 | HEAD_ERR_MEASURED_DEG, HEAD_ERR_MARGIN_X | measured x chosen margin | No for the margin; the bound itself is question 4 |
| Heading tolerance | 3 x 1.78 = 5.3 degrees | TURN_HEAD_SIGMA_MEAS_DEG | measured (659 real turns) | No; pictures per check: **yes** (question 11) |
| Picture age used in the comparison | 0.34 s | TURN_HEAD_AGE_S | measured (65,204 pictures) | No |
| A picture can be "old" for / wait for a heading picture | 4.1 s | TURN_HEAD_OLDEST_S | measured (the oldest picture read) | No |
| Margin on a leg's room | 1.7 cm | `safety_rules.TRACK_P95_CM` | measured (5 Nov home run) | No: measure per site |
| Guard: heading "has moved" over | half its 25 degree limit, within 4.1 s | `heading_moved` | derived from two existing numbers | No |
| Page: a poll gives up after / STOP after / other requests | 2 s / 4 s / 20 s | `mission_control_table.html` REQ_TIMEOUT_MS ... | chosen (one, two and ten poll periods; the server answers in under 40 ms) | No |
| Update asks Mission Control | 3 times, 4 s each | `update_pi.py` ASK_TRIES | chosen | No |
| Tilt record: "standing" under | 0.5 cm/s and 2 degrees/s | TILT_STAND_CMS, TILT_STAND_DPS | chosen (they only sort rows) | No |
| Stop kept as one after a halt of under | 60 s (since e12) | DWELL_KEEP_S | chosen | Question 6 |
| `[chosen]` marks added to existing numbers | 2 x tolerance, 0.25 s, 1 s, 0.1, 0.95 | DWELL_AT_X, YAW_WATCH_GAP_S, YAW_SENT_BACK_S, BLIND_SLOW_MIN_SCALE, BLIND_SLOW_SAME | chosen | No (guards) |

## Appendix A: how to reproduce

- Page: `frozen_stop_case.js BASE OUT MC_PID TAG` against Mission Control in practice mode (`--dry`); results in
  `page/`.
- Real-log replays (run as `python3 -I <script> ...` from outside the data): `step_times.py`,
  `stall_replay.py <repo> <run folders>`, `heading_replay.py <repo> <run folders>`.
- Acceptance: `run_case.py <repo> <out> "<name>:<seed>:<options>"` (its header lists the options; new here:
  `nudge=`, `hold=`, `dwell=`), then `acceptance_table.py <out> acceptance`.
- Update rehearsal: `update_rehearsal_e24b.sh <scratch folder> first|interrupted|wrongfolder|silent|badcode`.
- Charts: `charts.py`. Screenshots: `docs/screenshots/2026-12-04/e24b-*` (15 pictures: 9 of the page, 3 of
  terminal lines, 3 charts).

## Appendix B: Claude's review of this build

- **The first simulator runs found four faults of my own first version**, listed under "Found while building" and
  in commit `2dcb259`: the keep-out rule used the error shape's largest reach instead of its reach toward the
  plate (two needless turn-backs in one run), and three more. Fixed before acceptance.
- **The rehearsal found one:** the wrong-folder advice still named the launcher. Fixed.
- **The heading check still corrects right headings** (13 of 676 real turns). I stopped at the measured tolerance
  instead of widening it until none were left, because 5 small true ones (4.9 to 6.5 degrees) are already lost
  at 5.3.
- **The bound of 93 degrees is the instruction taken literally** ("all heading disagreements"). Its cause is fixed
  in the same build, so it is probably too wide; it is question 4, not a silent choice.
- **What I could not check here:** anything on a real Pi, the home Pi's state, the phone in a hand, and whether
  the tilt record's numbers match the firmware's.
