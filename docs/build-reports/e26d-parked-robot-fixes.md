# e26d: parked-robot fixes (home 5 Dec)

## Premise
On 5 Dec, Center's calibration stopped after 3 s with "tilted 88.7 deg" while it stood level (its own reading was
2.2 deg from straight down, line sensors on the floor): its stored level came from an earlier run on that power-on.
L1 still said PASS. Center stayed parked at (89, 40), and nothing planned around it: the bridge's obstacle message has
no "center" key, and the ladder never handed kept-out robots to the free roam. Right stood nose to Center for 464 s,
and those last 467 s never reached zeros.csv. The run also had two watchdog cuts, at 0.0 s and 1.3 s, during a 5.4 s
first planner pass. (docs/results/home-2026-12-05-e26/report.md)

## What changed (Safety group switch: default / old)
| Fix | Switch | What it does now |
|---|---|---|
| Parked robot is a keep-out | `MIRLT_PARKED_KEEPOUT` camera / off | A robot the start keeps out and leaves on the board becomes a keep-out for the whole run: body (6.7 cm) + 2.45 x the camera's doubt + 5.0 cm (the distance a front sensor's stop reaches past a robot's circle). The camera bridge follows it; two sightings in a row move it; the keep-moving creep stays out of it too. |
| Bridge obstacle read | `MIRLT_OBSTACLE_POINTS` 1 / 0 | `{"type":"obstacle","points":[...]}` becomes a keep-out (centre of the points, out to the furthest corner). |
| Open zeros at the end | `MIRLT_ZEROS_END` 1 / 0 | Open stretches are written, marked "still open at the run's end". |
| Kept out, loudly | `MIRLT_KEPT_OUT_LOUD` 1 / 0 | "L1 PASS, 1 KEPT OUT: 2 of 3 calibrated" plus "!! Center kept out (reason: what to do)", also in state.json and freeroam-status. |
| Heartbeats from the start | `MIRLT_LINK_START` start / first-pass | The planner sends heartbeats until the link process is up; then they continue through the first pass for at most 8.7 s (the longest pass measured on the Pi). If the planner's process dies, the heartbeats stop; if the first pass runs past 8.7 s, they stop too. |
| Bad level | `MIRLT_BAD_LEVEL` relevel / off | A tilt stop the robot's own accelerometer contradicts means its stored level is wrong. Firmware e26d: the Pi sends `level` and calibrates once more. Older firmware: the robot is kept out with the exact fix. |

Firmware `2026-12-05e26d` (written, host-tested, NOT flashed, not needed today): a level is accepted only within 20 deg
of gravity and near 1 g; the calibration takes its level again at its start; a new `level` command. `level_max_deg 0`
gives e25's behaviour.

## Tests
- Simulator case (`tools/fleet/e26d_parked_case.py`, 4 simulated minutes, Left starting 20 cm nose-on to the parked
  robot): with e26d, 0 front-sensor finds of the parked robot on 10 of 10 runs (5 seeds at each of 2 spots: Center's
  real (89, 40) and mid-board (61, 61)); longest stand 23.5 s against the 120 s never-still limit; two 15-minute runs,
  0 finds. With the switch off: 1-4 finds on every run.
- `test_e26d.py`: 22 pass. e26, e26 audit, e25b, Safety group suites: 104 pass, 1 fail; launcher suites: 229 pass,
  1 skipped, 1 fail. Both failures (`test_e18_safety_blind::test_two_robots_unaccounted...`, `test_curves.py`, flaky)
  also fail on unchanged main.
- Firmware syntax check and host tests (tilt, border, look, pose): pass.
- Night simulator, seed 1: identical to main on every measure (driving 52.6 %, 0 % watchdog cuts, 0 contacts).

![front-sensor finds](../screenshots/2026-12-05/e26d-feature-parked-robot-front-finds-before-after.png)

Without the keep-out a roaming robot's front sensor finds the parked robot in every simulated run; with it, never.

## What's open
- The bridge following a parked robot is tested offline only. On the real board, check that Center's camera spot is
  never handed to Left or Right. *Next if wrong:* `MIRLT_PARKED_KEEPOUT=off`, or keep the keep-out without following.
- The `level` re-take needs the e26d flash; until then a robot with a bad level is kept out and told what to do.
- The back-off rule is unchanged (waiting on Nick). The e27 branch is untouched.

## Nick's Pi steps
1. On the laptop, click the **Tailscale** icon near the clock and switch to your **home** account.
2. In **PowerShell**: `ssh st1maxfini@100.122.222.75` -- you should see a line ending in `$`.
3. In the same window: `cd ~/alvik-fleet-capstone`
4. In the same window: `./run-fleet-pi.sh update` -- the last part should start with `PASS`.
5. In the same window: `git log --oneline -1` -- a line with `e26d` in it.
6. Before the run, switch **Center** off and on while it sits flat on the board. No reflash is needed.

## Sweep 1: new tests that may now be needed
- The bridge following a parked robot on recorded footage, in the dry chain (`--dry-chain`).
- A simulator case where a hand moves the parked robot during the run (does its keep-out follow it?).
- A bench check of the e26d firmware's `level` once flashed: hold the robot tipped, send `level`: it should refuse.

## Sweep 2: possible inaccuracies
- Parked keep-out size: 2.45 x the camera's doubt is a 95 % circle (<sub>2.45 is the radius that holds 95 % of a
  two-dimensional normal error, in units of its spread</sub>); the 5.0 cm front-stop reach is derived from the
  firmware's 7 cm stop distance. DOE: no.
- `FIRST_PASS_S` 8.7 s: derived from the longest pass measured on the Pi (4 Dec); re-derive as more passes are recorded.
- `UP_WAIT_S` 20 s: chosen; matters only if the link process fails to start. DOE: no.
- Bad-level limits: accelerometer within 6.5 deg of straight down is derived (2.2 deg own offset + 4.1 deg while
  driving); the 20 deg level limit and the 0.85-1.15 g "standing still" band are chosen. DOE: not worth it (a real tilt
  also shows on the accelerometer).
- Simulator start "20 cm nose-on" is a stress choice, not taken from the 5 Dec run; the 120 s never-still limit is
  reused from the e25 cases (chosen there).
