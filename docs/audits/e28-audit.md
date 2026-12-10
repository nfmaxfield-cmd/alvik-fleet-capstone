# Independent audit of e28 (as merged on main at 6a07497 + 34424cc)

Auditor: a separate Claude session that did not build e28. Offline only: no robots, Pi, cameras or SSH. Item 8 (the
usable-area quick fixes and e27) was not on main when this finished and is not covered.

## Verdict: go with conditions for the next home run

The e28 safety mechanisms are bounded as claimed, or nearly so, apart from the open firmware points below. The
steady-error save to the robots never worked (the firmware refused every `corr save`); that is fixed and pushed
(fc56313), so the **next** start is the first that writes learned values into the robots' flash.

Conditions:
1. **Check today's learned values before the next start.** At the end of today's run, look in `steady_learn.json` on
   the Pi. The 5 Dec baseline from the logs was gyro_scale 1.06-1.085 and wheel_scale 1.00-1.03. If any robot is outside
   that range, set `MIRLT_STEADY_LEARN=off` for the next run (if wrong: delete that robot's entry and re-learn).
2. **Leave `MIRLT_PITCH_SIGN` alone.** It was bench-checked on all three robots (5 Dec, and again 10 Dec). With e28 the
   edge guard is no longer a backstop if the pitch sign is wrong (F3).
3. **Count the firmware's "tilt escape" lines in today's log.** Any while the robot wasn't hung (a bump) gets reported
   before the next run.

Today's run is not affected by the push (the Pi wasn't updated), and because of F1 it uses each robot's old saved values.

## Findings, ranked

| # | Severity | Finding | Status |
|---|---|---|---|
| F1 | High (didn't work, and the log said it did) | `steady_start` sent `corr save` after `run follow`; the firmware refuses `corr` while a run is going ("M,busy: send stop first"), so no learned value ever reached a robot, while the event said "sent and saved". Dry runs send nothing, so the simulator never ran this path. | **Fixed** (A1) |
| F2 | Medium | `Learner.commands()` wrote to flash after one accepted update (`min_n=1`), with no Pi-side limits or certainty check. | **Fixed** (A2) |
| F3 | Medium (firmware) | With a wrong pitch sign, a nose-low hang reads as tail-low; the edge guard is now skipped for up to 7.2 cm per drive, and nothing checks the pitch sign while running. | Open; covered by the bench checks |
| F4 | Low-medium (firmware) | The 7.2 cm limit is measured on the robot's combined pose (which takes camera fixes), not the wheels' own travel; a backward fix raises it. It resets per drive, not per hang. | Open; firmware change needed |
| F5 | Low (firmware) | In `shouldAbort` the escape is an `else if` that skips the plywood edge check **and** the front-obstacle check after it. The Pi checks robots in the way, not fixed obstacles. | Open |
| F6 | Low (firmware) | The escape doesn't wait for `over()`: any tail-low reading over 4.1 deg while driving forward drops the guard during the first `tilt_ms` (300 ms), so a bump is enough. With `tilt_stop_deg 0`, `tilt::last` is never refreshed (the Pi always sends 4.0). | Open |
| F7 | Low | `tilt_escape_edge`, `tilt_escape_cm`, `tilt_pitch_sign` are sent at the start but never read back; only matters for a rollback whose message is lost. | Open |
| F8 | By design | Hung tries "always" can push a robot further off when the tilt points the wrong way (corner hangs, wrong pitch sign, no tilt reading and no cause: "forward" first). No edge check, per Nick's 9 Dec "it's okay if they fall". Try length 5.75 cm, under the 7.2 cm escape limit. | Accepted; question 3 |
| F9 | Low | The settle test move's out leg goes inward at both estimates when either is within its length of an edge; otherwise it keeps half a body + 0.5 cm, no allowance for stop distance or doubt. With `EDGE_SETTLE=1` and `RESCUE_EDGE=old` together it may move toward an edge. | Open (switch combination) |
| F10 | Low | `rescue_unwalk`'s step length has no upper limit; its end is checked against robots and nearby estimates, not the full edge rule. | Open |
| F11 | Low | While marked slipping, a robot's position stays at the camera's spot; if it regains grip between pictures that lasts at most `lost_after` + one fix delay. | Accepted |
| F12 | Pre-existing | The discovery step's pooled `corr save` (since e19) is also sent after `run follow` and refused the same way; the steady learner is now a second owner of wheel_scale and gyro_scale. | Open |
| F13 | Process | e28 was merged with no independent audit; the report said "47 unit tests" but `test_e28.py` has 29; `observe.tilt_escape_cm` says "about 6.4 cm" but works out to 7.15 (sent as 7.2). | Noted |

## 1. Safety on the real board

- **Tilt escape:** only straight forward drives (`driveLine`), only tail-low, only over 4.1 deg, only while
  `tilt_escape_edge > 0`; limit 7.2 cm (4.75 + 1.0 chosen + 1.45 stop). Host test 14/14. Not safe if the pitch sign is
  wrong (F3); during a bump the guard is off for 300 ms (F6); the limit is per drive and can be stretched (F4).
- **Hung tries "always":** can drive a robot further off (F8), by design.
- **Slip watch:** starts only on the robot's own tilt plus 3 still camera sightings with no other robot by the spot; the
  only e28 case that reproduces its real failure.
- **Edge-worse:** runs the edge check again at the camera's spot with the camera's doubt; never less restrictive. The
  settle move can only go toward an edge in F9's case.
- **Rescue-edge:** out-and-backs, steps, nudges and search turns all pass `rescue_loss` over every estimate within the
  margin; the gap is F10.
- **Steady learner:** `steady_gate` drops a stretch on any slip sign or tilt, recovery, lift or hand move within 5 s,
  lost robot or identity doubt; stretches 20-240 cm with gaps of at most 10 s; a chi-square outlier check (99.9 %)
  rejects stretches that disagree. A gyro_scale learned during slip isn't biased (the gyro measures real body turn);
  wheel_scale is, and a wheel spinning on flat ground starts no slip (it needs tilt), so only the outlier check protects
  it. Limits now on the Pi (A2) and in the firmware (0.8-1.25). Reversible: `corr reset` or `unsave` on the robot, and
  delete or rename its entry in `steady_learn.json`; the start event records the values in use before each save.

## 2. Gate claims under the rules audit's N1 (simulator realism) and N2 (a gate must fail before the fix)

| Case / gate | Before (re-run) | After | N2 | N1 |
|---|---|---|---|---|
| slip_seen | **FAIL** (no slip seen, 1 false reflex stop) | PASS (2.2 cm) | **reproduces** | not checked against the real run |
| tail_step | PASS (level in 4.3 s, 2 guard trips) | PASS (0.8 s, 1 escape) | does not reproduce | - |
| side_hang | PASS (2.8 s against 3.6 s) | PASS (1.2 s) | does not reproduce | - |
| ob_side, wrong_pos, hd_hazard | pass | pass | do not reproduce | - |
| carry_edge 1-3, pair_hand 5 | - | PASS (0 falls) | regression checks | - |
| Night driving share | - | 59.7 % (simulator) | - | **not meaningful** (real 28.9 % driving, 37.3 % with creeps) |
| Planner time per pass | - | 0.003 s | - | **not meaningful** (real Pi 2.3 s with two roaming) |
| Steady-error convergence | - | 3/3 | made-up injected errors | simulator wheel readings never compared with real logs |

Claims that rest only on unit tests (plus the firmware host test): the tilt escape's `shouldAbort` ordering and travel
limit; hung tries "always"; edge-worse and the settle test; rescue-edge; heading-hazard; the motion-sign and
turned-robot identity fixes; the steady save to the robot (no test before A1).

## 3. What `corr save` writes, and how to reset it

ESP32 `Preferences`, namespace `"corr"`: float keys `wheel_scale`, `gyro_scale`, `arc_k_scale`, `arc_d_scale`, plus text
`src`; one key per `corr save`; firmware limits 0.8-1.25; gyro_drift_dps not sent. Loaded at every power-on and wake.
`MIRLT_CURVE_FLASH_RESET` resets the curve scales to 1.0 at the next start, then the learner writes them again (two extra
flash writes per start). Reset: `corr reset` (factory values) or `unsave` / `defaults` (clears the store); both refused
while running, so send `stop` first.

## What was fixed (fc56313, on main)

- **A1** (`MIRLT_STEADY_LEARN`; runner `freeroam-runner-2026-12-10e28a`): `steady_start(live)` now runs after the curve
  reset and before `run follow`, while the robots are idle; it reads back `wheel_scale` and `gyro_scale` and reports any
  value "not taken"; each event names the values in use before.
- **A2** (`steady-learn-2026-12-10a`): a value is written only when it is inside the firmware's limits (`SAVE_LIMITS`,
  from corr.h) and differs from the value in use by more than 2 standard deviations (the e19 pooled-save rule); each
  skipped value says why.
- Tests: `tools/fleet/tests/test_e28_audit.py` (9 pass), with a fake firmware that has the same "busy while running"
  rule; they reproduce F1 (N2). Re-run alongside: `test_e28.py` (29), runner suites (124).

## Sweep 1: new tests that may now be needed

- A pitch-sign check at every start from the accelerometer, and a bench hang with the sign deliberately flipped.
- A firmware host test of `shouldAbort`: does the obstacle check still run during an escape, does the travel limit hold
  under camera fixes?
- A simulator case of a wheel spinning on flat ground (no tilt) feeding the learner.
- A live test of the start sequence on one robot: `corr save`, then `saved`, confirming the values.
- The next real run through the realism check (N1) before any simulator gate counts.
- Simulator cases for tail_step, side_hang, ob_side, wrong_pos and hd_hazard that fail on the old code.

## Sweep 2: possible inaccuracies

- Pitch sign -1: bench checks reported on 5 and 10 Dec (not seen by the auditor). DOE: no; repeat the bench check.
- The 2-standard-deviation save rule: copied from e19, not derived for flash writes. DOE: no; set from run-to-run spread.
- The learner's drift allowance (`Q_PER_H`): chosen. Derive from run-to-run spread.
- The 1.0 cm bumper lip in the 7.2 cm limit: chosen. DOE: yes (bench tilt test with the tail over by 1 / 2 / 4 cm).
- N2 re-runs used seed 1 only; the full fleet suite and night simulation were not re-run.
- F12 was found by reading the code, not tested.

## Questions for Nick

**Substantive**
1. With A1, the next start writes today's learned gyro, wheel and curve values to the robots' flash for the first time.
   Go ahead, or `MIRLT_STEADY_LEARN=off` until you've seen today's numbers?
2. Should F3-F6 (escape limit on the wheels' own travel, the obstacle check kept during an escape, a pitch-sign check
   from the accelerometer) go into the next firmware? Each means a reflash.
3. When a hung robot has no tilt reading, its small tries go forward first. Should they use the camera's inward
   direction when its heading is trusted?

**Other**
4. Switch off the discovery step's pooled calibration save (F12) now that the learner owns those values?
5. Read back the tilt settings at the start (F7), keeping a robot that doesn't answer out of the run?
