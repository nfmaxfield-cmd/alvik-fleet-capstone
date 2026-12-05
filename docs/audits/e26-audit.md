# e26 independent audit (step 4b of `docs/build-plans/e26-plan.md`, 5 Dec 2026)

## Verdict

**Today's home run (3 robots, home board, firmware 2026-12-04e25, e26 defaults): GO WITH CONDITIONS.**

1. All three robots must show `firmware 2026-12-04e25` (step (b)), and `./run-fleet-pi.sh freeroam-status` must show
   `heartbeats from the link process` and no `!! OLD FIRMWARE` line (step (d) 4).
2. The Pi's dry run (step (a) 10) must show a planner loop median under 250 ms. If it does not, the planner core is
   saturated again (the Pi factor is an estimate) and the run should wait.
3. No hand moves in this run (the report's own condition; hand moves are still the weak case).

**School (step (e), update only): GO for the update.** Visit points still run on run_plan; on the school stand-in
(`school23`, 2 robots x 4 points, seed 1) e25b and e26 gave the same run (done in 98 / 95 s, the same point P23 not
reached, closest open edge 8.7 cm, no contact), so the shared odometry refit change showed nothing at school. The
school's derived margin, site margin and Visit executor are **not wired** into any run (F5): a school run is as e25b's.

Nothing here touched a robot, a Pi or a camera: code reading, the simulators and the test suites only.
**Measured** = from a run or a test here. **Claude's reading** = my own conclusion, not the team's.

## Premise

e26 rebuilt tracking and planning (`docs/build-reports/e26-tracking-and-planning.md`). Nick runs it on the home robots
this afternoon. This audit checks e26's claims instead of trusting them, with today's configuration first: safety
(falls, contacts, edges, tilt, the fastest-speed rule, never still, the link process and watchdog, stop at shutdown),
the old-firmware case, the report's numbers and switches, Nick's steps, the test suites, and the three parts e26
switched off.

## Findings, ranked

| # | Finding | Severity for today | Status |
|---|---|---|---|
| F1 | A robot still on 2026-11-05d (a missed flash), or one whose firmware is not known, was **not flagged anywhere** and ran e26's planning, which the simulator shows is worse than e25b on old firmware (pair_hand 4 / 8 with 1 fall and 3 contacts; carry_edge 2 / 8; e25b: 6 / 8 and 5 / 8). Only the fastest speed was gated. | High if a flash was missed | **Fixed** (MIRLT_OLD_FW) |
| F2 | If the link process died or failed to start, the watchdog stretch stayed off (it read `LINK_SEPARATE` once at import), and a dead link process was never noticed: in-loop heartbeats stayed off, so every robot's watchdog would brake every move whenever a planner pass ran past 1.5 s. Safe (robots stop) but it breaks never-still. | Medium | **Fixed** |
| F3 | Frames process: `snapshot` waited up to 2 s for an answer from a nice-10 process on the recorder's busy core, inside the planner's loop, at exactly the moments the controller asks for pictures (unsure near an edge, a parked robot moved). | Medium | **Fixed** (no wait) |
| F4 | Ctrl+C (`stopall`, `freeroam-stop`) also reached the link process, which printed a `KeyboardInterrupt` traceback into the run's window; a planner killed outright left an idle link process behind. Stops were not affected. | Low | **Fixed** |
| F5 | Three e26 switches are read by **no run**: `MIRLT_SCHOOL_FALL_RISK`, `MIRLT_SITE_MARGIN` (only the simulated executor `horizon_planner.py` has its own flags) and `MIRLT_ROAM_AIM` (`least-visited` is not built). The report lists them as live behaviours with an old way "one value away"; changing them does nothing. (`MIRLT_VISIT_EXEC` already said so.) | None today; matters at school | **Documented** in the Safety group, its page and Mission Control's box; wiring is open |
| F6 | Nick's steps: (d) 3 said the `Heartbeats from the link process` line appears in PowerShell (it is inside tmux); the bench takes seconds, not 2 minutes, and prints a `Ratios` line; the dry run uses a simulated camera, not the real ones; the switch count is now 171; `ws-reset` (the e25b step marked ASK NICK FIRST, which clears the phantom drops that the report names as the largest cause of stops) had been dropped. | Low | **Fixed** in the report |
| F7 | Full fleet suite: 5 failures in one end-to-end run. 4 pass when rerun alone (the suite ran while I edited the same files, on a loaded 2-core machine). The 5th, the 11 Nov 08:58 heading-flip test, is a single chaotic seed: over seeds 1-25 e25b missed the flip 3 times and e26 2 times. | Low | Test made multi-seed |
| F8 | Report numbers that did not reproduce: the night simulator's "longest stand 8 s" (my old-firmware rerun: 40.5 s in one seed); "0 contacts" in the night with a closest gap of 0.02 cm (my rerun 0.06 cm, old firmware; 3.6 cm on new firmware). Everything else reproduced within the seeds' spread. | Info | Open (Sweep 1) |
| F9 | The tip-corner case on new firmware (not run by e26): e26 1 / 4 within the 20 s mark, e25b 2 / 4; both level in 5-43 s, no falls. Equal within 4 seeds; neither meets the mark. | Info | Open |
| F10 | Two simulator-suite tests (`tools/sim/tests/test_follow.py`: late fix, old fix) fail on e25b too: not e26. | Info | Open |

## What I fixed (commits on main)

| Commit | What |
|---|---|
| `ccd7d2a` | F1, F2: `freeroam_core.fw_before_e25` (old **or unknown** firmware counts as old: fail safe); at the start each such robot is named in a `!! OLD FIRMWARE` line, an event, `state.json` and every `freeroam-status`; with `MIRLT_OLD_FW=e25b` (default) e26's planning parts (horizon, speed rule, held-first, blind path, drift record, reserved creeps) go back to e25b's way for the whole fleet for that run (`flag`: the warning only). The watchdog stretch follows the runner's own link state; a dead link process hands heartbeats back to the planner's pass at once. Tests: `tools/fleet/tests/test_e26_audit.py`. |
| `603fd48` | F4: the link process ignores SIGINT (ends on the planner's stop flag) and ends when its parent is gone; `freeroam-status` says where the heartbeats come from. |
| `21aeb3d` | F3: frames snapshot without waiting; F6: Nick's steps corrected in the e26 report. |
| `f028537` | F5: the three unwired switches say so; the old-firmware screenshot. |
| `b486f65` | F7: the heading-flip test over seeds 1-6. |

Versions: `freeroam-2026-12-05e26a`, `freeroam-runner-2026-12-05e26a`, `link-process-2026-12-05e26a`,
`frames-proc-2026-12-05e26a`, `safety-group-2026-12-05e26a` (171 switches).

![old firmware flagged](../screenshots/2026-12-05/e26audit-feature-terminal-old-firmware-flagged.png)

A dry run with one simulated robot on 2026-11-05d: the start and `freeroam-status` both name it, and say e26's planning
runs e25b's way for that run.

**Why the fallback is the default (measured, simulator, old firmware 2026-11-05d, 8 seeds a case):**

| Case | e26 as built | e26 + MIRLT_OLD_FW=e25b | e25b (e26 report) |
|---|---|---|---|
| pair_hand | 4 / 8, 1 fall, 3 contacts | **6 / 8**, 0 falls, 1 contact | 6 / 8 |
| carry_edge | 2 / 8, two runs over 130 s to recover | **4 / 8**, 0 falls | 5 / 8 |

<sub>"4 / 8" = runs that met the case's pass mark (re-found in time, no fall, no contact). 8 seeds are chaotic (the
e26 report's own note), so these are a direction, not a verdict.</sub>

## What I checked and found right

**Safety on today's configuration (e26 defaults, firmware 2026-12-04e25, home):**

- *Falls, contacts, edges (measured).* Night simulator, new firmware, 4 seeds x 30 min: 0 falls, 0 hangs, 0 contacts,
  closest gap 3.6 cm, watchdog cuts 0 %. Hand-move cases, new firmware, 8 seeds: pair_hand 7 / 8, carry_edge 8 / 8,
  0 falls, 0 contacts (matches the report's 7 / 8 and 8 / 8). Tip nose / tail 4 / 4 each, no falls.
- *Fastest-speed rule.* Only where `r.fw >= "2026-12-04e25"`; a robot with no firmware heard has `r.fw = None`, compared
  as `""`, so it never gets it (test added). With the fallback on, the speed rule itself is off (e25b's menu speeds).
  The edge-stop limit inside the rule keeps the stopping distance (20 cm/s2, an estimate) plus doubt inside the room
  to the edge.
- *Tilt rule.* e26 does not touch it: the tilt settings are still sent at every start (`safe_cmds`, e25b F8); the
  firmware's `tilt` answers match step (c).
- *Never still.* Night simulator, new firmware: 5 stands over 5 s in 4 runs, longest 7.5 s. (Old firmware: one
  40.5 s stand in seed 3, F8.)
- *Link process and watchdog.* Heartbeats (`status`, every 0.5 s) only while the planner stamped a pass in the last
  3 s; any packet feeds the firmware's watchdog (`net::lastRx`), so a planner stalled over 3 s is braked 1.5 s later
  as before; a robot drives at most its committed pieces (the same 0.8 s coast at a queue's end as e25b). Planner
  killed outright: heartbeats stop within 3 s and (now) the process ends. Link process dead: now noticed (F2).
- *Stop at shutdown.* Dry runs here: time cap, Ctrl+C to the whole process group: `Every robot is sent stop (Left,
  Center, Right), before anything is saved`, the link's flag cleared first; no traceback after F4.
- *Old behaviour one value away.* The hard simulator, seed 3, 6 minutes, firmware 2026-12-04e25: e25b (`8d78abb`) and
  e26 with every e26 switch on its old value gave **identical** results (266 moves, the same gaps, edges, stops).
- *The three switched-off parts* (identity authority, smoothing, heading check): each is read only behind its switch
  (`ID_AUTHORITY`, `SMOOTH_CORRECT`, `HEADING_LEG`); `fix_gate_ok` returns True when off; `pos()` returns e25b's
  `pos_raw` when smoothing is off. The identical-run check above covers them.
- *Switches.* Every e26 switch is in `safety_group.py`, `docs/how-to/safety-group.md` (regenerated) and Mission
  Control's Safety box (built from `SG.SWITCHES`). Defaults match the report's section 5.

**The report's numbers (rerun, final code, night simulator, 4 seeds x 30 min):**

| Measure | Report, e26 (old firmware) | Rerun, old firmware | Rerun, new firmware (today) |
|---|---|---|---|
| Driving share | 51.6 % | 54.9 % | 61.0 % |
| Speed when moving, median | 5.15 cm/s | 4.77 | 5.13 |
| Fixes refused | 16.7 % | 10.0 % | 3.0 % |
| Forwarded fix age, median / 99 % | 0.4 / 0.91 s | 0.4 / 0.91 | 0.4 / 0.93 |
| Moves cut by the watchdog | 0 % | 0 % | 0 % |
| Falls, hangs, contacts | 0, 0, 0 | 0, 0, 0 | 0, 0, 0 |
| Stands over 5 s; longest | 29; 8.1 s | 10; 40.5 s | 5; 7.5 s |

<sub>Each value is the mean of the 4 seeds' values (the median within a run for speed and fix age).</sub>

**Nick's steps** were checked against the code: every command exists (`update`, `freeroam`, `freeroam-status`,
`stopall`, `ws-reset`, `e26_timing.py bench`, `pi_monitor.py report`, `alvik_console.py` with `status`, `tilt`,
`quit`); the bench, the dry run through `run-fleet-pi.sh freeroam-run`, the Pi monitor's `planner loop ms (95 % of
passes)` row, `ws-reset` and `freeroam-status` were run here and print what the steps now say. Every block starts
with Tailscale and SSH, one command per box.

**Test suites (this machine):**

| Suite | Result |
|---|---|
| Fleet, full, end to end (`tools/fleet/tests`, 34 min) | 1,348 passed, 5 failed, 11 skipped, 2 xfailed, 2 xpassed. 4 of the 5 pass alone; the 5th fixed (F7) |
| e26 files after the fixes (`test_e26`, `test_e26_audit`, `test_e18_safety_blind`, `test_e23_school_fixes`) | 104 passed |
| Pi and analysis (`tools/pi/tests`, `tools/analysis/tests`) | 159 passed |
| Simulator (`tools/sim/tests`) | 122 passed, 2 failed (also on e25b, F10) |

## What's open

1. **Hand moves on any firmware** (the report's open item 1): today's run should have none.
2. **The fallback is a whole-fleet switch, not per robot**: one old robot puts all three on e25b's planning. Per-robot
   planning would need the horizon and speed rule split by robot (a redesign: not done).
3. **Wire or remove** the school margin, site margin and roam-aim switches (F5) before they are relied on.
4. **The Pi factor** (bench) and the stop distance (20 cm/s2) are still estimates; the bench's piece ratios here
   spread 0.6-3.9 x, so one factor may not describe the Pi.
5. The `slow_pi` hard-simulator case does not model the link process, so on e26 it shows 15-23 % watchdog cuts that the
   real layout does not have (the night simulator models it: 0 %). Model it there or retire the case for e26.
6. The two `test_follow.py` failures (F10) predate e26.

## Questions for Nick

**Substantive**

1. When a robot on old firmware is found at the start, the run now goes on with e25b's planning for all three robots
   and a warning (MIRLT_OLD_FW=e25b). Would you rather it refuse to start until every robot is flashed?

**Other**

2. The step for `ws-reset` is back, marked ASK NICK FIRST. Did you already run it after the e25b report?

## Sweep 1: new tests that may now be needed

- A real-Pi check of the link process: kill it (`pkill -f spawn_main` in a second window) during a dry run and see
  `!! The link process stopped` and in-loop heartbeats.
- The old-firmware fallback at 32 seeds a case (8 are chaotic), and with a mixed fleet (one old robot of three).
- The night simulator's never-still measure on old firmware over more seeds (the 40.5 s stand).
- The closest-gap tail: near-contacts under 1 cm on old firmware (0.02-0.06 cm) traced to their last moves.
- `slow_pi` in the hard simulator with the link process modelled.
- The school stand-in (`school23`) over more seeds and the crossed lists (one seed here).

## Sweep 2: possible inaccuracies

- **The fallback default rests on 8 seeds a case** (simulator, chaotic); a DOE: no, more seeds.
- **The fallback's switch list** (six planning parts) is my choice; the newest-fix forwarding, the refit rule, the
  frames process and the link process stay on for old firmware because they are loop speed, not behaviour
  (Claude's reading). DOE: no.
- **"Unknown firmware is old"** is chosen as fail safe; a robot whose status line was lost at the start would put the
  fleet on e25b's planning for the run. DOE: no.
- **The heading-flip test's 5 of 6** is chosen (e26 measured 5 / 6 on seeds 1-6, e25b 4 / 6). DOE: no.
- **The identical-run check** is one seed of the hard simulator (6 minutes), not the night simulator.
- **The rerun numbers** are this machine's (2 cores, shared with the suite while running); the CPU model's Pi factor
  (5) and the stop distance (20 cm/s2) are the report's estimates, unchanged.
- **run.json's Safety-group snapshot** is taken before the old-firmware check, so a fallback run's run.json still lists
  e26's defaults; the fallback is recorded in events.csv (`old firmware`) and state.json (`e26_planning_fallback`).
- **The suite's 5 failures** ran while I edited files; 4 passed alone, so they are counted as load or edit effects,
  not proven flaky.
