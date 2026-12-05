# e25b: fixes for the independent audit of e25 (5 Dec, before the home flash)

## Premise

An independent audit of build e25 (`/home/claude/work/audit-e25/FINDINGS.md`, two sessions, 4 Dec) found three things
to fix before Nick flashes the three home robots on Saturday 5 Dec, and several smaller ones:

- **F15:** a robot carried by hand and put down 12 cm from an edge, facing it, hung there for the rest of the run
  (248 s): its identity drive went forward over the edge and was re-sent every 6 s; its tilt recovery never ran.
- **F8 / F2:** the robot's `save` keeps only its five calibration numbers, so the e25 report's remedy for a wrong
  pitch sign ("`set tilt_pitch_sign 1`, then `save`") is lost at every power-off; and with the e25 firmware a wrong
  sign lets a forward drive go nose-first over an edge without the tilt stop.
- **F3:** the pose-set gate did not need a proof (as the report said), did not check lost robots, and nobody
  honoured its refusals; in the hand-move case, seed 6, 14 of 24 pose sets went onto another robot's body.
- The overnight home run of 4 Dec (`docs/results/home-2026-12-04-night/report.md`, its "(1) For e25b" list), added
  during this pass: drop marks saved along a wrong heading (N1), a lifted robot unfound for 593 s in plain view (N2),
  "its wheels did not move" written while they drove (N3), keep-outs blocking a hung robot's escape (N4), a tilt
  against another robot treated as an edge (N6), identity drives sent to a hung robot (N7).
- Minor: the slow-Pi case's pass mark ignored body contacts; the tip cases never exercised the low-end drive (and
  three tilt values were one run three times); the simulator's hand moves never turned a robot.

Everything below is offline: the hard simulator (`tools/fleet/e25_cases.py`) and the test suites. Nothing touched a
robot, a Pi or a camera. Every change keeps the old behaviour behind a switch in the Safety group.

## Data

All runs: the hard simulator, one case at a time. "Before" is e25 (de7c1bf) with **this build's simulator** (the
stricter hang model below), so before and after face the same physics; "after" is e25b. Pass marks are the e25
cases' (CHOSEN in e25; DOE: no, they are what Nick accepts on the board). Full table: `docs/results/e25b-dec05/acceptance.md`; the runs (JSON) in `docs/results/e25b-dec05/runs`. The acceptance runs were made on commit 41b3cef; the one later code change (1899e51, a creep's turn near an edge) was checked on carry_edge 1, 3, 4, pair_hand 3, 8, tip_corner 4 and lost_long 1: the same results, lost_long as below.

### 1. F15: a carried robot put down at an edge (new case `carry_edge`, 4 seeds, both firmware)

| | e25, firmware 2026-11-05d | e25b, firmware 2026-11-05d | e25, firmware 2026-12-04e25 | e25b, firmware 2026-12-04e25 |
|---|---|---|---|---|
| Pass (longest hang under 20 s, named in 120 s, no fall) | 3 / 4 | 3 / 4 | 3 / 4 | **4 / 4** |
| Longest hang, per seed (s) | **248.0**, 0, 0.1, 0 | 3.2, 0, 0.1, 0 | **90.4**, 0, 0, 0 | 0, 0.4, 0, 0 |
| Named after, per seed (s) | 15.2, 17.4, 10.8, 17.9 | 15.2, 50.8, **131.3**, 17.9 | 3.6, 17.4, 15.2, 10.2 | 15.2, 13.0, 15.2, 10.2 |
| Falls | 0 | 0 | 1 | 0 |

![carry_edge](../results/e25b-dec05/carry_edge_longest_hang.png)

*Each dot is one simulated run; on e25 seed 1 hangs 248 s (old firmware) and 90 s with a fall (new firmware), on
e25b no hang lasts longer than 3.2 s.*

- Seed 1 on the firmware the home robots run now reproduces the audit exactly (248.0 s, the same 7 cm forward drive
  re-sent at 111.5, 117.9, 124.3, 131.2, 137.8 s). On e25b it hangs 3.2 s and its tilt recovery frees it.
- **Not fixed: seed 3 on firmware 2026-11-05d is named after 131 s, 11 s over the mark** (no hang). With the
  heading-doubt cone the identity drive from 12 cm off the edge has no room in every direction it could face, so
  the robot waits for another proof; e25 named it at 10.8 s by a forward drive on a heading that happened to be
  right. On firmware 2026-12-04e25 its light names it in 15 s.

### 2. F8: the tilt settings now come from the Pi at every run start

`safe_cmds` (free roam, also on every robot restart) and `guard_cmds` (missions) now end with
`set tilt_pitch_sign <MIRLT_PITCH_SIGN>` and `set tilt_recover <MIRLT_TILT_RECOVER>` (defaults -1 and 1). Old firmware:
its `set` handler (home_lab.ino at 18fe4e6, the same lines in e25) looks the name up first and, finding nothing,
answers `M,no parameter called tilt_pitch_sign (type params)` and returns before any value is written; the Pi's
read-back of the safety layers does not include these two names, so an old robot is not held out of a run.
Screenshot: `e25b-feature-tilt-settings-sent-at-every-run-start.png`. The e25 report's "then `save`" is corrected
in place.

### 3. F3: pose sets onto another robot's body (case `pair_hand`, seeds 1-8)

| Pose sets onto another robot's true body (pass) | e25, fw 2026-11-05d | e25b, fw 2026-11-05d | e25, fw 2026-12-04e25 | e25b, fw 2026-12-04e25 |
|---|---|---|---|---|
| Hand moves without a turn (as the audit ran them) | 15, all in seed 6 (7 / 8) | **21, all in seed 6** (6 / 8) | 0 (8 / 8) | 0 (8 / 8) |
| Hand moves that turn the robot (this build's simulator) | 1, seed 6 (5 / 8) | 2, seed 6 (6 / 8) | 1 (5 / 8) | 1 (6 / 8) |

![pair_hand](../results/e25b-dec05/pair_hand_wrong_pose_sets.png)

*Each dot is one run's count of pose sets that landed on another robot's real body: on the old firmware seed 6 has
almost all of them, before and after; with the identity light (new firmware) none.*

**F3 is not fixed on the old firmware.** The three changes the audit asked for are in and tested (bodies checked
before any proof; a lost robot's last sighting counts; every caller honours a refusal), but seed 6's wrong sets do
not come through them. Tracing all 25 of e25b's pose sets in seed 6 (the audit's `fposetrace.py`): after the hand
move the camera layer's names for Left and Right are swapped, and from then on nine different paths (corrections
from the camera, a slip's re-seed, a hazard's re-seed, "seen again", the consistency escape, a joint assignment that
confirms the swap) each set a pose to "its own" sighting, which is really the other robot. The gate compares a set
with where the run believes the other robots are; when the names are swapped, those beliefs are swapped too, so no
body check can see it. One more try (no re-seed or consistency escape while another robot is unknown) made seed 6
worse (25 sets) and was taken out. **With firmware 2026-12-04e25 the identity light names the robots: 1 such set in 16 runs (seed 1 with hand turns, one
set 7.5 s after the move; e25 had 1 too), against 23 on the old firmware.**

The audit's suggestion to block pose sets on a lost robot's *believed* pose is kept behind
`MIRLT_POSE_SET_LOST_BELIEF=1` and off by default: in the touching pair the two believed poses (1 cm apart) lie on the
other robot's true spot, and it refused every correct set (seeds 3 and 8 failed with 4 wrong sets each).

### 4. Minor items

| Item | Change | Result |
|---|---|---|
| Slow Pi pass mark (F5) | Pass needs 0 body contacts and 0 falls too | e25 and e25b alike (identical runs): 2 of 4 pass; seed 2 has 10 contacts (fails now), seed 4 7.4 % of moves cut |
| Tip cases (F1, F11, F14) | The tip cases start with half a second of hung RAW rows (the robot hung while running, its level already taken); a hung body now also moves when driven TOWARD its low end (it can fall) | Low-end drives sent: 0 in e25's 36 acceptance runs; now 16 drives in 12 runs on fw 2026-11-05d (e25's code on the same simulator: 4). Falls: e25 1 (nose-out), e25b 0. Pass: tail 4 / 4, nose 4 / 4, **corner 3 / 4** (fw 2026-11-05d) and **2 / 4** (fw 2026-12-04e25; e25 2 / 4): corner-out takes 30-68 s in the seeds that fail. The 6.5 and 11.5 deg runs are identical per seed: each "4 / 4" is 4 independent runs, not 12 |
| Hand moves turn the robot (F12) | A carried robot is put down at any heading, a slid one turns +-20 deg (`MIRLT_SIM_HAND_TURN=0`: never) | Used in the pair_hand runs above and the regression runs below |
| Launcher help test | 1bc6c72 put `tape100` and `umbmark` in the short help: 14 lines | `test_update_pi.py` passes |

### 5. Regression: the other cases on e25b (3 seeds each; roam and lost_long 1 seed)

| Case | fw 2026-11-05d | fw 2026-12-04e25 |
|---|---|---|
| pair_touch, carried, slid, corner_noroom | 12 / 12 pass, 0 falls, 0 pose sets onto another body | 12 / 12 pass, 0 falls, 0 pose sets onto another body |
| roam (1 h, seed 1) | driving 63 %, self-rescue 13 %, falls / hangs / contacts 0 (e25: 64 / 13 %) | not run (cut for time) |
| lost_long (1 h, seed 1) | fails as on e25 (the found robots drive under 10 %); longest stand 29 s, as e25 | not run (cut for time) |

Found by this pass and fixed: the first version of the heading-unknown rule refused every creep's turn near an edge,
and the lost robot in the corner stood **728 s** (e25: 29 s); the rule now applies only while the robot's heading is
unknown (commit 1899e51), and the stand is 29 s again.

### 6. What changed (each behind a switch; old behaviour one value away)

| Change | Switch (default / old) |
|---|---|
| A tilted robot takes its tilt recovery before any self-rescue or identity rung, lost or not; a hung robot is never chosen for an identity drive | `MIRLT_TILT_FIRST` 1 / 0 |
| The single robot's identity drive is only as long as the room to the edge over its whole heading-doubt cone; a sighting outside its error shape counts every direction | `MIRLT_ID_DRIVE_CONE` 1 / 0 |
| An identity drive refused or stopped for tilt is a failed try, remembered where it stood, never re-sent from there | `MIRLT_ID_DRIVE_REFUSED` 1 / 0 |
| With its heading unknown after a far correction: of the recovery tries only the low-end drive (its own frame), no creep turn where a corner can reach, no creep that could leave the board in some direction | `MIRLT_HEADING_UNKNOWN_SAFE` 1 / 0 |
| A reverse along its own track never ends nearer the edge than it starts | `MIRLT_BACKOUT_ON_BOARD` 1 / 0 |
| `set tilt_pitch_sign` and `set tilt_recover` sent at every run start and robot restart | `MIRLT_TILT_PARAMS_PUSH` 1 / 0, `MIRLT_TILT_RECOVER` 1 / 0, `MIRLT_PITCH_SIGN` -1 / 1 |
| Pose sets: every other robot's body checked BEFORE any proof; a lost robot's last sighting counts; only a physical proof (light, own motion, click) may take a spot only a lost robot's belief sits on | `MIRLT_POSE_SET_BODY_FIRST` 1 / 0 |
| A lost robot's believed pose blocks pose sets too (the audit's suggestion; off, see section 3) | `MIRLT_POSE_SET_LOST_BELIEF` 0 / 1 |
| Every caller honours a refused pose set (no shape anchor, own pose, filter reset, "found" at the refused spot) | `MIRLT_POSE_REFUSAL_HONOURED` 1 / 0 |
| Simulator only: a hung body moves when driven toward its low end; tip cases start with hung RAW rows; hand moves turn | `MIRLT_SIM_HANG_OUTWARD`, `MIRLT_SIM_HANG_ROWS`, `MIRLT_SIM_HAND_TURN` (not safety switches) |

Files: `tools/fleet/freeroam_core.py` (freeroam-2026-12-05e25b), `freeroam.py`, `mission_run.py`, `observe.py`,
`safety_group.py` (152 switches), `freeroam_fastsim.py`, `e25_cases.py`, tests `tools/fleet/tests/test_e25b_audit_fixes.py`
(each fails on e25's way: the switch at its old value), `tools/pi/tests/test_update_pi.py`; `docs/how-to/safety-group.md`
regenerated; the e25 report corrected in place (fix 1's claim, fix 3's evidence, the firmware filter, "then save").

### 7. The overnight run's items (added during this pass; final code e681f12)

| Item (night report) | What e25b does now | Switch (default / old) | Evidence |
|---|---|---|---|
| N1 drop marks | A drop felt by the edge guard is mapped only while the heading is confirmed (not lost, no correction pending), as deep as the position doubt (about 5 cm, not 30), and a robot's camera track through drop cells clears them. `./run-fleet-pi.sh ws-reset [site]` sets the saved map aside (step a7, **ask Nick first**) | `MIRLT_DROP_MARKS` guarded / e10 | Tests only (`test_n1_*`): the simulator cases run without a saved workspace |
| N2 lift | All three line sensors off the floor with the wheels standing, then on it within 3 s, is a lift: logged ("lifted"). The board-wide search for it is behind a switch, **off**: in the simulator it left carry_edge seed 4 never named (named in 18 s without it) | `MIRLT_LIFT_SEARCH` 0 / 1 | With it on: carried 4 / 4, carry_edge 2 / 4; off: carried 3 / 3, carry_edge 3 / 4. The 593 s case itself is not fixed (open) |
| N3 wheels | A correction says how far the raw wheels drove since the robot's own pose last agreed with the camera; a far one made while they drove marks its heading unknown | `MIRLT_WHEELS_CHECK` 1 / 0 | Test `test_n3_*` |
| N4 keep-outs | A hung robot whose three line sensors read floor is not stopped by a keep-out ahead from its forward recovery drives | `MIRLT_HUNG_OWN_SENSORS` 1 / 0 | Test `test_n4_*`; tip cases unchanged (below) |
| N6 robot tilt | Tilted while touching another robot, its body clear of every edge: said "tilted against Center", no edge keep-out, first try straight away from that robot | `MIRLT_TILT_ROBOT_AWAY` 1 / 0 | Test `test_n6_*` (the simulator has no robot-on-robot tilt) |
| N7 identity drive to a hung robot | `MIRLT_TILT_FIRST` now also skips a robot whose own tilt reads a hang (not only one flagged tilted), and a drive the edge guard refused counts as failed like a tilt refusal | `MIRLT_TILT_FIRST`, `MIRLT_ID_DRIVE_REFUSED` | Test `test_n7_*`; carry_edge (8 runs): no identity drive refused for tilt or by the edge guard, no hang over 3.2 s |

**Final gate, code e681f12 (one simulator case at a time; `docs/results/e25b-dec05/runs-final`):**

| Case | fw 2026-11-05d | fw 2026-12-04e25 |
|---|---|---|
| carry_edge | 3 / 4 (seed 3 named at 131 s; no hang over 3.2 s, 0 falls) | 4 / 4 |
| pair_hand, hand turns | 6 / 8, 1 pose set onto another body (seed 6), 0 falls | **5 / 8**, 1 set, 2 falls (e25 on the same simulator: 5 / 8, 1 set, 2 falls; e25b at 41b3cef: 6 / 8) |
| tip 11.5 deg nose / tail / corner | 4 / 4, 4 / 4, 3 / 4; 0 falls; 16 low-end drives | not rerun |
| pair_touch, carried, slid, corner_noroom | 12 / 12, 0 falls, 0 sets onto another body | not rerun |

The drop from 6 to 5 of 8 (pair_hand on the new firmware, seed 5: one robot never named) came with commit 1899e51,
which limited the creep's no-turn rule to robots whose heading is unknown; the rule for every robot had made a lost
robot stand 728 s (lost_long). It is back to e25's level, not below it.

### 8. Test suites

On 1899e51 (before the overnight items), one suite at a time: e25 + e25b tests 64 passed, 2 xfailed; Pi and analysis
159 passed (the launcher help test fixed); simulator 122 passed, 2 failed (the known `test_follow` pair); fleet 1322
passed, 4 failed, 11 skipped: the e24b tilt-limit guard (fixed: it now checks the limit, not the whole file),
`test_e18_safety_blind`'s no-swap test (flaky on e25 itself: 4 of 5 runs fail at 3.34 cm; left as it was), and
`test_curves` and `test_e19`'s stop path (each passes run alone). On the final code e681f12: the e25b, e25, e24b and
launcher test files, 107 passed, 2 xfailed; the full fleet suite was not run again (38 minutes) for time.

## Conclusion

- **F15 is fixed** for the case the audit built: no hang over 3.2 s in 8 runs (was 248 s and 90 s on seed 1). One
  seed on the old firmware is named 11 s late (open, below).
- **F8 is fixed:** the sign and the rule come from the Pi at every start; a typed `set` is no longer needed and
  `save` was never the answer. **The bench check on all three robots is now the gate for the free roam** (step b2).
- **F3 is NOT fixed on firmware 2026-11-05d.** The gate now does what the e25 report claimed, but in seed 6 the camera
  layer swaps the two moved robots' names and the wrong sets come through nine ordinary correction paths that trust
  those names. With the identity light (firmware 2026-12-04e25) there is 1 in 16 runs (e25: 1). *My conclusion (not the
  team's): the flash is the real fix for the hand-move problem, so (b) and (b2) come before any hand-move test in (c).*
- **The tip cases now exercise the low-end drive** (16 drives sent in 12 runs; 0 in e25's acceptance) and **corner-out still fails 1-2 of 4**
  (30-68 s to level). That is the tilt-recovery DOE's question, not a regression (e25 code: 2 of 4 too).
- The slow-Pi case now fails seed 2 for its 10 body contacts, on e25 and e25b alike: the stretched watchdog's
  contacts are real and unfixed.
- **The overnight run's items** N1, N3, N4, N6, N7 are in, each behind a switch and tested; **N2 (the lifted robot
  found board-wide) is detected but its search is off by default** because it made the simulator's carried-to-the-edge
  case worse. N5 (telling Nick when a robot needs a hand) was not asked for in this pass.

## What's next

1. Nick: (a), (b), (b2) on all three robots, then (c). A wrong sign on any robot stops the day before (c).
2. Hand-move naming on old firmware (seed 6): the tracking layer's name after a hand move should not be trusted by
   the correction paths until a physical proof; this needs a design, not a patch (Question 1).
3. carry_edge seed 3 on old firmware (named at 131 s): a check drive along the edge (sideways to the doubt cone) would
   have room; not built.
4. Corner-out tip and the slow-Pi contacts: the tilt-recovery DOE and a slow-Pi contact trace.
5. The 1-hour roam and lost_long on firmware 2026-12-04e25 were cut for time; run them before a long roam on new firmware.
6. N2: a simulator case of the night's lift (put down 20 cm inside the edge, nothing near its old spot) and a search
   that names it without the carry_edge regression; then turn `MIRLT_LIFT_SEARCH` on.
7. The pair_hand seed 5 trade-off on new firmware (the creep's turn rule): one rule for both cases.

## Questions for Nick

**Substantive**
1. The hand-move swap on old firmware (F3): after the flash the identity light handles it. Is it worth building the
   tracking-layer fix for robots still on old firmware (the school robots), or do we flash the school robots instead?
2. The audit's "block a lost robot's believed pose" is behind a switch and off because it made the touching pair
   worse in the simulator. Agree to keep it off?
3. If the bench check shows a wrong sign on one robot only (a board mounted differently), the Pi sends one sign to all.
   Should the sign become per robot (learned from the bench check), or is one robot reading the other way a fault to fix on the robot?
4. The drop-map reset (step a7): may Claude tell you to set the home board's saved drop map aside before Saturday's
   run? Without it the run believes the edge is much nearer than it is.

**Other**
5. The 1-hour roam on new firmware was not rerun; fine to rely on e25's 1-hour run (76 % driving) until (c)?
6. School: no free roam on e25b until the school robots are flashed and bench-checked. Is that the rule you want for Jay-Sun's side too (his runs are Visit points, which are not affected)?

## Sweep 1: new tests that may now be needed

- A real-robot check that firmware 2026-11-05d answers `set tilt_pitch_sign -1` with "no parameter" and keeps running
  (read from the code only; never sent to a robot).
- carry_edge with the robot put down facing along the edge and at a corner (only "facing it" was run).
- pair_hand with more seeds (8 is few: one seed decides the whole F3 verdict).
- A tracking-layer test: after a hand move of two touching robots, no correction path may follow a swapped name.
- The tip cases with the wrong pitch sign (the audit's `custom.py wrongsign`) on e25b, now that a hung body can fall outward.
- lost_long and the 1-hour roam on firmware 2026-12-04e25.

- A simulator case with a saved workspace map holding wrong drop strips (N1), and one of a robot tilted against another (N6).
- A real-robot check of the lift detector: the line sensors off the floor for a put-down, and not for a hang or a seam.

## Sweep 2: possible inaccuracies

- **Simulator physics, chosen:** a hung body moves outward when the drive's direction is over 0.3 toward its low end
  (CHOSEN, as the inward 0.3 of e25; DOE: yes, the tilt-recovery DOE measures what a real hung robot does). The tip
  cases' half second of hung RAW rows assumes the Pi had its level before the hang (true on 4 Dec; DOE: no).
- **Hand turns:** carried robots any heading, slid +-20 deg (CHOSEN test spread; DOE: no).
- **`ID_CONE_STEPS` 8** (the cone checked every half-angle / 8): derived from the camera's noise; DOE: no.
- **"Heading unknown"** rests on e21's `head_unknown` flag (set by a correction over 12 cm); a smaller correction that
  still came with a hand's turn is not caught.
- **Before runs** are e25 with this build's simulator, not e25's own acceptance runs; the stored e25 numbers differ
  where the simulator changed (tip cases, hand turns).
- **Pass marks** are e25's (CHOSEN; DOE: no). carry_edge's "named in 120 s" decides its one failure (131 s).
- **The pitch sign -1** is still inferred from one tilt episode on 4 Dec (n = 1) until the bench check.
- **F3's root cause** (swapped layer names) is my reading of one traced seed, not a proven general cause.
- **`LIFT_MAX_S` 3 s** (a lift: off the floor and back within this): CHOSEN from one real lift (about 1 s); DOE: no.
- **The drop mark's depth** (one cell + the 95 % position doubt) is derived; that the real drop lies within it is an
  assumption the night's data did not test.
- **"Line sensors read floor"** uses the filter's `LINE_DROP` 200 (CHOSEN in e09 from the 6 Nov edge rows; DOE: no).
- **The simulator's carried robot reads no floor for 0.8 s** (CHOSEN; DOE: no).

## Step-by-step instructions (Nick, Saturday 5 Dec)

These replace the steps in the e25 report. Every box is one command: type it, press Enter, and wait for what "You
should see" says before the next box. Do them in this order: (a), (b), (b2), (c). (d) can be done any time.

### (a) Update the HOME Pi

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

It takes about a minute and says each step in plain words. The last block should start with
`PASS: this Pi is on GitHub's newest code`. It may instead say
`PASS: this Pi already has GitHub's newest code (...). Nothing was changed.`: that is fine too, go on. If it says
`FAIL: ... is running` or `a run is going`, nothing was changed: wait for the run to end and type the same box again.
Any other `FAIL`: the Pi is as it was; send me that screen.

**5.** In the same PowerShell window:

```
git log --oneline -1
```

You should see a line whose build name starts with `e25b`.

**6.** In the same PowerShell window:

```
python3 tools/fleet/safety_group.py show | tail -1
```

You should see `Safety group: every switch on its automatic default (152 switches; tools/fleet/safety_group.py show)`.
If it names switches set by hand, send me that line before going on.

**7. ASK NICK FIRST (Claude: do not tell him to type this until he has said yes).** This sets aside the home board's
saved map of "drop" strips. The overnight run of 4 Dec saved strips along a wrong heading, and runs since believe the
board's edge is much nearer than it is (a median 14.6 cm against a real 49 cm). The old map is renamed, not deleted.
In the same PowerShell window:

```
./run-fleet-pi.sh ws-reset home
```

You should see `The saved workspace map of site home was set aside as ...` (or `No saved workspace map ...: nothing
to reset.`, which is fine too). If it says `A run is going`, nothing was changed: stop the run first.

### (b) Flash the three HOME robots (firmware 2026-12-04e25)

**1.** On the laptop, **Tailscale** on your **home** account. In a **PowerShell** window:

```
ssh st1maxfini@100.122.222.75
```

You should see a line ending in `$`.

**2.** In the same PowerShell window:

```
cd ~/alvik-fleet-capstone
```

**3.** In the same PowerShell window (so nothing drives the robots while you plug them in):

```
./run-fleet-pi.sh stopall
```

You should see a line for each thing it stopped, or that nothing was running. Leave this window open.

**4.** In **File Explorer**, open the folder you flashed from last time (`Desktop\alvik-fleet-capstone-main\firmware\home_lab`),
right-click `secrets.h`, **Copy**, and paste it on the **Desktop** itself. You should see `secrets.h` on the Desktop.
(It holds the WiFi password; the download below never has it, and replacing the old folder could lose it.)

**5.** On the laptop, in the **browser**: open `https://github.com/nfmaxfield-cmd/alvik-fleet-capstone`, click the
green **Code** button, then **Download ZIP**. Open the downloaded file and drag the `alvik-fleet-capstone-main`
folder to your Desktop (replace the old one if it asks). Only once, not once per robot.

**6.** In **File Explorer**: copy `secrets.h` from the Desktop into
`Desktop\alvik-fleet-capstone-main\firmware\home_lab\`. You should see `secrets.h` next to `home_lab.ino` in that folder.

**7.** Plug **Left** into the laptop with the USB-C **data** cable and switch it **on**.

**8.** In the **Arduino IDE**: **File, Open**, then
`Desktop\alvik-fleet-capstone-main\firmware\home_lab\home_lab.ino`. **Tools, Board**: `Arduino Nano ESP32`.
**Tools, Port**: the one that appeared when you plugged it in. Press **Upload** (the right arrow). You should see
`Done uploading` at the bottom after about a minute.

**9.** In the Arduino IDE: **Tools, Serial Monitor**, set the speed to `115200`. You should see
`home_lab 2026-12-04e25 ready, battery NN%`. If it shows an older date, press Upload again.

**10.** Unplug it. Do steps 7, 8 and 9 again for **Center**, then for **Right**. All three, or none: do not run with a
mix.

Good to know: this flash also turns on the robots' own pose filter of 12-13 Nov (never run on a real robot before;
the simulator includes it). If the 20-minute run in (c) shows robots refusing the camera's fixes, the switch
`MIRLT_FW_FILTER_PARAMS=off` is the first thing to try; tell me before changing it.

### (b2) The tilt bench check, on ALL THREE robots (about 2 minutes each)

The low-end tilt rule needs every robot to read pitch the same way. The overnight run's line sensors already confirm
the sign the Pi uses (-1) for these robots; this check is the cross-check on each robot after the flash, because a
robot that reads it the other way could drive nose-first off an edge without its tilt stop catching it. All three,
one at a time.

**1.** Switch **Left** on and put it flat on the board, mid-board. Switch Center and Right **off**. In the PowerShell
window that is logged in to the Pi (if you closed it: Tailscale on the **home** account, then the next two boxes):

```
ssh st1maxfini@100.122.222.75
```

```
cd ~/alvik-fleet-capstone
```

```
./run-fleet-pi.sh stopall
```

You should see a line for each thing it stopped, or that nothing was running (the console below needs the robots'
port free).

**2.** In the same PowerShell window:

```
python3 tools/alvik_console.py
```

You should see a line naming one robot within a few seconds.

**3.** With the robot flat on the board, in the same window:

```
tilt
```

You should see a line that starts with the robot's own name (`AL-` and four letters or digits), then
`tilt 0.N deg, pitch ... roll ...`, and ends with `level` and two settings in brackets. It may also say
`(no level taken yet: raw readings)`; that is fine. If it does not say `level` while flat, copy me that line and go on.

**4.** Lift the robot's **nose** about 2 cm with a finger (its tail stays on the board), hold it, and in the same window:

```
tilt
```

You should see `... its tail low`.

**5.** Put it flat, lift its **tail** about 2 cm, hold, and in the same window:

```
tilt
```

You should see `... its nose low`.

**6.** Put it flat, lift its **left side** about 2 cm (left as seen from behind the robot), hold, and in the same
window:

```
tilt
```

You should see `... a side low`, with a roll number. Copy me that line.

**7.** In the same window:

```
quit
```

You should see the `$` line again.

**8.** Switch that robot **off**. Do steps 2 to 7 again with only **Center** on, then with only **Right** on.

**STOP here if any robot said `its nose low` in step 4 or `its tail low` in step 5** (the sign is the other way on
that robot). Do not do (c); send me the three robots' lines. Nothing else needs changing on the robots.

### (c) The 20-minute HOME check run (after (b) and (b2) on all three)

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
nothing else on the board. Then, in the same PowerShell window:

```
./run-fleet-pi.sh freeroam 0.33
```

You should see `Free roam started in tmux session 'freeroam' (time cap 0.33 h; each robot parks at 10 % battery).`

**4.** Two minutes later, in the same PowerShell window:

```
./run-fleet-pi.sh freeroam-status
```

You should see one line per robot with its battery and its moves. To watch the board, open
`http://100.122.222.75:8000` in the laptop's browser. During the 20 minutes:

- push two robots together by hand once, and let go;
- carry one robot 50 cm once and put it down mid-board, at least 25 cm from every edge (not facing an edge);
- no robot should turn on the spot again and again beside an edge.

**5.** About a minute after the push, in the same PowerShell window:

```
grep -c "identity light asked" "$(ls -d logs/*-freeroam | tail -1)/identity.csv"
```

You should see a number of 1 or more: how many times a robot was asked for its identity light. The line itself is
written in the run's `identity.csv` file (in the newest `logs/...-freeroam` folder), not on the screen. A `0`, or
`No such file`, after a push: tell me.

**6.** To stop everything at any time, in the same PowerShell window:

```
./run-fleet-pi.sh stopall
```

It ends by itself after 20 minutes and uploads itself. When it is over, start downloading the camera footage
straight away, so it transfers while we look at the logs.

### (d) Update the SCHOOL Pi

**No free roam at school on this code until the school robots are flashed to 2026-12-04e25 and pass the (b2) bench
check.** Visit points (Jay-Sun's runs) are fine on it.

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

The last block should start with `PASS: this Pi is on GitHub's newest code` (or `PASS: this Pi already has
GitHub's newest code ... Nothing was changed.`) and list where each backup is (Jay-Sun's own commits and the site file
are backed up, nothing is deleted). Any `FAIL`: the Pi is as it was; send me that screen.

**5.** In the same PowerShell window:

```
git log --oneline -1
```

You should see a line whose build name starts with `e25b`. The school robots are not flashed: the new tilt settings
the Pi now sends at each start are unknown words to their firmware, which answers `no parameter called ...` and
changes nothing. RFID stays off for Jay-Sun's runs, as before.

## Appendix A: how to reproduce

```
python3 tools/fleet/e25_cases.py run carry_edge --seed 1 --fw 2026-11-05d
python3 tools/fleet/e25_cases.py run carry_edge --seed 1 --fw 2026-11-05d --env MIRLT_TILT_FIRST=0 --env MIRLT_ID_DRIVE_CONE=0 --env MIRLT_ID_DRIVE_REFUSED=0
python3 tools/fleet/e25_cases.py run pair_hand --seed 6 --fw 2026-11-05d --env MIRLT_SIM_HAND_TURN=0
python3 docs/results/e25b-dec05/charts.py docs/results/e25b-dec05/runs docs/results/e25b-dec05
python3 -m pytest tools/fleet/tests/test_e25b_audit_fixes.py
```

"Before" runs: a copy of e25 (de7c1bf) `tools/` with this build's `freeroam_fastsim.py`, `fastsim_realism.py` and
`fastsim_sources.py` over it, passed as `--code`. The audit's trace scripts (`fposetrace.py`, `carrytrace.py`) were
used as they are, pointed at this tree.
