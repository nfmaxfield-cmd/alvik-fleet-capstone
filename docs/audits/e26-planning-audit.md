# e26 path-planning audit (step 3 of `docs/build-plans/e26-plan.md`, 5 Dec 2026)

Report only: no fleet code changed. Nothing was run on robots, Pis or cameras. Scripts and the prototype:
`docs/audits/e26-planning/` (read only on the run folders, `python3 -I`). It uses the tracking audit's numbers
(`docs/audits/e26-tracking-audit.md`, "TA" below) and its gates G1-G11.

**Measured** = read from logs, code or an offline run. **Inferred** = worked out from them, marked. **Claude's reading**
= my own interpretation, marked; nobody on the team has checked it. "Pi estimate" = this machine's CPU time x 5 (the
factor the earlier reports used; it has never been measured on the Pi, see Sweep 2).

## Premise

The goal: robots drive continuously, at the fastest speed their accuracy allows, on paths planned ahead that may cross
but are never occupied by two robots at once; never still, never given up; home free roam and school Visit points; the
Pi first. This audit asks how planning works today, what it costs, which stoppage it owns, and what e26 should build.

Evidence: the 4 Dec night run (e25 Pi, firmware 2026-11-05d, 3 robots, 4 h), the 4 Dec morning, Jay-Sun's school runs
of 23 and 30 Nov (18 runs), the e25 / e25b build reports, the code at `23a37b4`, and offline runs of the same code on
the simulator and the full free-roam host (`freeroam.py run --dry`).

## Data

### 1. How planning works today

**Home free roam** (`freeroam.py` + `freeroam_core.py`): one process, one loop, pinned to one core (`run-fleet-pi.sh:233`,
layout B: core 1; cpu.csv: "1" in 7,120 of 7,120 rows). Each pass: `drain()` (robot rows), `fixes()` (camera fixes,
tracking layer), `c.tick()`, `pictures()`, then sleep to 50 ms if time is left (`freeroam.py:1031-1066`). The tick
(`freeroam_core.py:9177`) runs steering for every robot, then for each idle robot one decision, paced by its measured cost
(`plan_slot :3040`): a **curve piece** from a balanced menu of 84 cells (7 curvatures x 3 lengths x 4 speeds, `:213-218`)
tried least-used first, then off-menu, a loop, an escape (`pick_curve :7925`), each candidate checked against the edges,
keep-outs and every other robot's reserved trajectory (`curve_ok :7882`, `edge_ok :5121`, `clearance`); one more piece
is queued while one runs (`plan_next :8361`). When nothing fits: the stop-turn ladder (`pick`), the self-rescue ladder,
creeps for never-still (`creep_step :4041`, 2-8 cm). A reflex adjusts speeds or bends when predicted circles close
(`reflex :7636`). The firmware follows the queued arcs from its own pose (`follow.h:408`) and brakes when the Pi is silent
for `follow_wd_ms` (1.5 s, `follow.h:118-124`); since e25, a slow pass stretches that watchdog and scales every drive down
by the same factor (`pass_watch :1151`).

**School Visit points** (`run_plan.py` + `planner.py`): a different planner. A 1 cm occupancy grid, Dijkstra, string
pulling, turn-in-place + straight legs, robots timed one after another against a 0.1 s reservation table, every priority
order tried (`planner.py:1-37`, `schedule :1212`). Any event re-plans the remaining list (`obstacle_replan :2485`) against
a 2 s budget (`:83`).

**What it costs.** Measured on the Pi: the loop pass (slowest 1 in 20, every 2 s) median **2.46 s**, 95 % 4.91 s, over
1.5 s in 83 % of readings; the free-roam process at 99.5 % of its core all night; cores 97 / 100 / 89 / 87 %; load 7.3
(pi_monitor.csv, cpu.csv; `pi_load.py`).

![pass time and cpu](../screenshots/2026-12-05/e26planaudit-problem-chart-pass-time-and-cpu.png)

On the Pi the pass was about 2.5 s however many robots needed a plan, and offline the free-roam process's parts add up to
more than the one core it is pinned to.

| Where a pass's CPU goes (offline, measured; Pi estimate x 5) | this machine | Pi estimate, share of one core | Source |
|---|---|---|---|
| Robot rows in (`drain`: RAW to the filter, FOLLOW, odometry record) | 4.4 % | 22 % | `dry_split.py` |
| Camera fixes in (`fixes`: tracking layer) | 4.3 % | 22 % | same |
| The controller tick (steering + all planning) | 4.2 % | 21 % | same |
| **Odometry record refits** (quantile regression by linprog, its own thread, same core): 599 refits in 180 s, 43 ms each | 14.4 % | **72 %** | same; `odo_trust.py:344-405` |
| Frame-saving threads (two MJPEG streams, 25 + 29 pictures/s) | 5.4 % | 27 % | `gil_test.py` |
| **Sum** | 33 % | **~164 %** | |

<sub>Shares are CPU seconds over wall seconds of the roam. The refit runs once every 5 new samples of the POOLED fleet
record (`REFIT_N :87`), so each robot refits the same ~360 pooled rows (state.json: 360 samples) about once a second;
the linprog alone costs 1.95 / 3.4 / 13.7 ms at 50 / 150 / 450 rows here (`bench_fits.py`).</sub>

Planning functions in the simulator's controller (cProfile, `prof_sim.py`, 0.25 h, 3 robots; per call on this machine,
profiler included): `pick_curve` 692 calls, 23 ms each (15.8 s); `plan_next` 832, 12 ms; `edge_ok` 68,310, 0.11 ms;
`queue_watch` 42,898, 0.08 ms; outside the tick, the fits: linprog 8.3 calls a second (6 ms each), `mannwhitneyu` 6.5 a
second (`prof_prefill.py`). The sim's tick: median 0.6 ms, 95 % 1.4 ms (Pi estimate 3 / 7 ms).

**Why a pass takes 2.46 s (inferred, strong):** the pass is the same with 0, 1, 2 or 3 robots waiting for a plan (medians
2.43 / 2.47 / 2.46 / 2.56 s, `pass_vs_state.py`), so the curve search is not what sets it. The one pinned core carries
about 1.6 cores' worth of work (table): the loop never sleeps, and with a near-full core each pass drains a backlog that
grew during the last one, so its length settles far above the work any one decision needs (a queue near saturation).
The odometry refits are the largest single part. *Claude's reading:* the Pi factor is unmeasured; with a factor of 3 the
core is still full (~100 %).

### 2. Stoppage and slow motion, ranked, and who owns it

![stoppage by owner](../screenshots/2026-12-05/e26planaudit-problem-chart-stoppage-by-owner.png)

The two largest causes belong to planning: robots standing because no curve fitted, and robots idle with nothing queued
while the Pi's loop decided.

| # | Cause (night 4 Dec; robot-s of 43,200) | Measured | Mechanism | Owner | Removed by tracking (TA) or e25b N1? |
|---|---|---|---|---|---|
| 1 | **"No curve fits from a stand"** | 14,524 s, 1,061 stretches; robot idle 80 % of it | Every candidate refused: 1,340,156 edge refusals in 4 h (state.json). The real room was there: robots stood a median **32.3 cm** from the board's real side, 25 cm or more 91 % of the time; another robot's centre was within 40 cm 80 % of the time (`gaps_and_room.py`) | Planning (search, margins) | **Partly** (inferred): N1's phantom edges (median 14.6 cm believed vs 49 cm real) and TA's honest bound shrink the margins; the reservation crowding and the one-piece search remain |
| 2 | **"Unexplained": idle, nothing queued** | 12,042 s; robot's own state idle 74 %, nothing queued (`stoppage.py`) | Decision latency: a move's end to the next move's start, median **7.75 s**, 90 % 15.8 s, 29,070 robot-s in all (overlapping 1, 2, 4); 1,515 creeps each followed by a mean 8.9 s gap | Planning loop (pass time, pacing, dwell timers) | **No** (TA's own process frees ~22 %, not enough) |
| 3 | **Drives slowed to fit the stretched watchdog** | Driving 18.6 % of robot-time at a median **1.6 cm/s** (RAW, own wheels) against 5 cm/s sent; 28-41 % speed scale (381 notes) | `pass_watch` scales every drive by 1.5 s / stretched watchdog | Planning loop | No |
| 4 | **Hazards after "did not move"** (full stops, overlap 1-2) | 7,569 s, 104 stops; 629 moves "did NOT move", 258 "done" in 0.00 s | *Claude's reading* (night report N8): drives at 1-2 cm/s report done without moving, three failures make a hazard keep-out on the robot's own spot | Planning loop (via 3) | No |
| 5 | **"Unsure near an edge"** (full stops) | 3,637 s, 225 stops | The believed edge (N1) and the doubt (`unc`) | Edge belief + tracking | **Mostly** (inferred) |
| 6 | Tilt recovery (Right's hang) | 1,918 s | Wrong heading (N3), keep-outs behind (N4) | Tracking / e25b | **Yes** (TA G8, e25b N4) |
| 7 | Self-rescue steps, trophy breaks, halts, reverse rungs, creeps standing | 1,753 + 736 + 411 + 203 + 624 s | Ladder dwells and full stops after a failed search | Planning | No |
| 8 | Late fixes: waits for the camera | 1,443 s | Drift model 15-20 x too high (N10) | Tracking | **Yes** (TA design 3-4, G6) |
| - | Path conflicts | 57 s centres under 15 cm in 4 h; 3 jolts; 1 contact (a creep, 21:52) | Rare | Planning | - |

<sub>"Median" = the middle value; "90 %" = 90 of 100 values are at or under it. Rows 1-8 come from zeros.csv and
breaks.csv, which overlap (a full stop is also speed zero), so they are not summed.</sub>

![speed](../screenshots/2026-12-05/e26planaudit-problem-chart-speed-home-vs-school.png)

At home the robots crawled at about 1.6 cm/s when they moved; at school, with the same firmware, legs ran at 9 cm/s.

**School Visit points** (school reports 23 / 30 Nov, `school_motion.py`): re-plans median **7.8 s**, 95 % 17.7 s, longest
32.9 s, 160 of 160 over the 2 s budget, growing 3.1 s + 0.35 s a point (one robot); the slow ones re-plan the whole rest of
the list after a rejoin. Robots translated 12-49 % of robot-time per run (dwells at points included), legs at 9 cm/s. The
costliest losses: holds after a rejoin (340-416 s a run on 30 Nov; e24b changed the 20 s rule), the thrash of two robots
with a held one (run 7: Bravo held 21 of 22 min), refused points never retried (P26 at 13.5 cm, P04 at 7.0 cm).

## Conclusion

1. **Home robots are slow because of the loop, not the planner's search (inferred, strong).** One core carries ~1.6
   cores of work, so a pass takes 2.46 s; that stretches the watchdog, scales drives to a median 1.6 cm/s, and leaves
   robots idle a median 7.75 s between moves. The odometry refits alone are about 72 % of a Pi core (estimate).
2. **Today's free-roam planner decides one short piece at a time** and searches again from a stand; with 3 robots close
   together and phantom edges, every candidate failed for 14,524 robot-s although the real room was there.
3. **Planning owns about 30,000 robot-s of the night's 33,786 s at speed zero** (causes 1, 2, 7; *Claude's reading*; the
   run's labels overlap little in zeros.csv) plus the slow driving (3, 4). Tracking (TA) and e25b remove causes 6 and 8
   (3,361 s), most of the full stops in 5 and part of 1.
4. **Path conflicts are rare and cheap**; the cost at home is standing, not meeting (night report). At school it is
   re-plan time and holds.
5. **School re-plans cost 3-33 s** because any event re-times the whole remaining list on the Pi.

## Recommended design for e26 planning

### Alternatives (detail in Appendix C)

| | A. Fix the loop, keep the menu | **B. Receding-horizon space-time planner (recommended)** | C. Velocity obstacles / ORCA | D. Joint search (CBS, joint MPC) |
|---|---|---|---|---|
| What | Own processes, refit fix, heartbeat apart, no stretch; menu + ladder as today | Each robot always holds 3 s of committed, reserved trajectory ending in a safe stop; extended at its tip by a short search over continuous-curvature pieces; prioritized against a space-time reservation table | Each robot steers toward a goal; velocities chosen outside the others' velocity cones each tick | All robots' paths found together, optimal |
| Never meeting | Reservations per piece, reflex | **By construction**: every sample checked against every reserved sample at the same time; stops reserved | Not guaranteed (latency, unicycle, deadlocks) | By construction |
| Continuous motion | Still one piece at a time; searches from a stand | Next piece planned 3 s before it is needed | Continuous, but stalls in symmetric meetings | Re-plan spikes |
| Speed | Menu bins | Per sample: min(curvature cap, accuracy cap (DOE), edge stop rule) | Per tick | Any |
| CPU on the Pi | Lowest change | Measured: ~1 % of a core here (~5 % Pi est.), cycle 95 % 6.5 ms (~33 ms Pi) | Lowest | Unbounded; hard to explain |
| School | Unchanged planner | The same executor; the Visit route as a guide | Poor for exact stops | Fine for 2 robots, slow re-plans |
| Prototype result | - | Home 3 robots, 4 seeds x 20 min: driving **86-87 %**, 7 cm/s mean, **0 conflicts**; school 2 robots: 91-96 %, 0 conflicts, stop error median 1.7-2.8 cm | - | - |

**Why B (Claude's reading, not chosen by least work):** it is the only option that makes the planning cost and the
robots' motion independent (a slow Pi pass no longer stops a robot: its next 3 s are already on it), guarantees "never
both there at once" with the measured tracking bound in the separation, sets speed from accuracy and edge distance per
sample, and serves both sites with one executor. From A it takes the loop fixes (needed anyway); from C the reflex stays
as a last-resort layer; D is unnecessary for 2-3 robots once B's priorities and make-room rule work.

![prototype](../screenshots/2026-12-05/e26planaudit-feature-chart-horizon-prototype.png)

Planned ahead in space and time, the prototype kept robots driving 86-96 % of the time with no conflicts, at a planning
cost far under today's pass.

### The design (B), concrete

1. **Processes and cores.** Split free roam into: (a) the **link process** (robot UDP in and out, heartbeats at 5 Hz, the
   committed queue sent ahead; tiny, never waits on planning); (b) the **tracking service** (TA design 1); (c) the
   **planner service** (this design), each with its own loop. The odometry record refits **once per robot per N new own
   samples or on a failed check, never per fleet sample, and the pooled fit once for the fleet** (today 3 x the same fit,
   ~1 a second each; est. 72 % of a core → under 5 %). Frame saving moves out of the planner's core (into the recorder,
   which already reads the streams).
2. **Committed horizon.** Every robot always has `H` seconds (3 s in the prototype: over the 1.5 s watchdog plus one slow
   cycle) of trajectory committed: samples every 0.1 s (x, y, heading, speed), ending in a planned brake to a **reserved
   stop**. Firmware gets the pieces as today's `fs ... R` arcs (several queued). A robot that hears nothing more drives
   to its reserved stop and stands there: a planned, safe place, not a brake mid-path.
3. **Extension at the tip** (every 0.25 s cycle, for any robot with less than `H` committed): a depth-limited search over
   pieces (the menu's 7 curvatures x 2-3 lengths; curvature change limited between pieces so the path is
   continuous-curvature, clothoid joins in e26; turn on the spot allowed only from a stand), scored by progress to the
   goal and speed, cheapest first; the first feasible one is taken; up to 4 pieces a cycle.
4. **Space-time reservation table.** Each candidate's samples are checked against every other robot's reserved samples
   **at the same times**, and its stop spot against everything they reserve after it. Separation = both half diagonals
   + gap + each robot's own 99 % tracking bound from the tracking service (TA T-seen / T-blind), so a lost robot's
   growing bound widens its reservation automatically. Paths cross freely when the times differ.
5. **Speed profile.** Per sample: v = min(curvature cap `v_cap(k)`, **accuracy cap `v_acc`** (the DOE: the fastest speed
   whose cross-track and stop errors keep the tracker's 99 % bound), **edge cap** (the speed whose measured stopping
   distance + half diagonal + e99 + the site margin fits the room to the edge)). Slows only where the measured risk is.
6. **Priorities.** Lost, held and needs-a-hand robots plan first (least able to dodge), then the robot with the least time
   committed. A robot that cannot extend keeps its reserved stop and retries every cycle at 0.6 x, then 0.35 x speed and
   shorter pieces; after a derived wait (its committed time and the others' plans, not a fixed timer) it takes a nearby
   side goal and the robot in its way is asked to yield (today's make-room rung, now planned).
7. **Goals.** Free roam: the least-visited reachable cell of the proven workspace (coverage; the menu's balance becomes a
   scoring term, so the curve calibration still gets every cell). Visit points: the mission's order; the existing planner
   gives the route skeleton once (its cached grid and Dijkstra, e24), and the executor tracks it; the stop is planned into
   the trajectory (speed falls so the reserved stop lands on the point), the dwell is reserved standing. **A re-plan is
   local** (the next pieces), never the whole list; the whole-route re-order runs in the background.
8. **Never still, never give up.** Held, unsure, lost and needs-a-hand robots are planned by the same planner with their
   grown bound and a slow speed toward safety / being found (today's never-still goals); creeps go through the
   reservation table (the 21:52 contact came from an unplanned creep). Hung robots stay with tilt recovery and are reserved
   as obstacles with their bound. No timer removes a robot.
9. **The 1.5 s watchdog.** Old firmware: kept at 1.5 s, **no stretch and no speed scaling**: the link process's heartbeats
   no longer depend on the planner, and the queue holds 3 s. New firmware (the one flash, with TA's): a **lease**: a
   queued piece is valid until a time the Pi sets; with no word past it the robot finishes the committed pieces to their
   planned stop instead of braking where it is. The watchdog then fires only when the Pi or WiFi is really gone.
10. **School's raised table.** The site margin is derived from the risk Nick accepts (e.g. the tracker's 99.9 % bound at
   a drop edge instead of 99 %, plus the measured stop distance), larger than at home; speed falls only within reach of an
   edge. A point inside the margin is approached to the nearest allowed spot or skipped with a line, and retried later
   (Jay-Sun's crediting rule decides which; question 3).
11. **CPU budget (Pi first).** Prototype, 3 robots: 1 % of this machine's core (Pi est. ~5 %); cycle median 1.1 ms, 95 %
   6.5 ms, slowest 30-70 ms (Pi est. 6 / 33 / 150-350 ms). The 3 s horizon absorbs the slowest cycles. The Pi's four
   cores are already 85-100 % busy, so the refit fix and moving frame saving must come first (about 1 core freed, est.);
   **the laptop option** = the planner service over UDP from a laptop (horizon absorbs WiFi delay), measured by the same
   gates if P1 fails on the Pi.

### Behind switches (Safety group; defaults on, old behaviour kept)

`MIRLT_PLANNER` (horizon / menu: today's `pick_curve`, ladder, creeps), `MIRLT_VISIT_EXEC` (horizon / plan: run_plan's
whole-list re-plans), `MIRLT_LINK_PROCESS` (separate / in-loop heartbeats), `MIRLT_PLAN_PROCESS` (separate / in-loop),
`MIRLT_REFIT` (own-samples / every-5-fleet), `MIRLT_FRAMES_IN` (recorder / planner), `MIRLT_WD_STRETCH` (kept, default
off under the horizon), `MIRLT_LEASE` (firmware lease / watchdog brake), `MIRLT_SPEED_RULE` (accuracy / menu bins),
`MIRLT_CREEP_RESERVED` (creeps through the table / as today), `MIRLT_SITE_MARGIN` (derived / 0). Firmware: `lease 0` = old.

### Simulator changes (with TA's S1-S6)

- **SP1 CPU and process model:** each process's work from the measured per-part costs (table, section 1) on a core
  budget, so the simulator shows a saturated loop (2.46 s pass) for e25 code before any e26 number counts.
- **SP2 Firmware queue and lease:** the simulated firmware runs several queued arcs, the lease and the old watchdog.
- **SP3 Phantom edges:** the saved drop map of the night (N1) loaded; robots 20-40 cm apart in a 122 cm board.
- **SP4 School profile:** 396 x 168 cm, drop edges (a fall is real), the 40-point list, 2 robots crossing lists, a hold and
  a rejoin, 2-30 s dwells.
- **SP5 Crowding cases:** head-on, crossing lanes, a held robot in a gap, a lost robot with a growing bound, a hung robot.
- **SP6 Speed-dependent tracking error:** cross-track and stop error growing with speed (from the DOE), so "full speed" is
  tested, not assumed.
- **Validity (P11):** e25 code on the new simulator reproduces the night's pass (2.46 s ± 30 %), speed when moving (1.6
  cm/s ± 30 %) and driving share (18.6 % ± 5 points).

### Acceptance gates (chosen marks; with TA's G1-G11)

| Gate | Pass |
|---|---|
| P1 CPU | Planner service ≤ 25 % of one Pi core, 3 robots, cycle 99 % ≤ 0.5 s (Pi dry run); planner core ≤ 70 % in all with refits and frames moved |
| P2 continuous | Committed time ahead never under 1.5 s while driving; "idle, nothing queued" ≤ 2 % of robot-time; 0 robots waiting for a decision more than one cycle (0.25 s) |
| P3 never meeting | 0 reservation violations (centres under the separation at the same time) and 0 body contacts: sim 16 seeds x 1 h home, 8 seeds school; real 4 h run 0 contacts |
| P4 driving share | Home sim ≥ 80 % translating (prototype 86-87 %); real home ≥ 60 %; school sim one robot ≥ 38 / 40 points in ≤ 15 min |
| P5 speed | Speed when moving ≥ 90 % of the speed the DOE allows at that spot (median); no drive scaled for the watchdog |
| P6 re-plan | School: a local re-plan ≤ 0.25 s (99 %) on the Pi; 0 holds caused by re-plan time; refused points retried |
| P7 watchdog | 0 moves cut by the watchdog with the Pi at the measured pass distribution (sim, old and new firmware) |
| P8 edges | Every sample keeps half diagonal + e99 + site margin + stop distance; 0 falls, 0 hangs from planned paths (sim); school margin ≥ home |
| P9 never still | No free robot standing longer than its derived pause; held / lost robots' moves reserved; 0 creep contacts |
| P10 stops | School stop error median ≤ 3 cm, 99 % ≤ 5.5 cm (the camera's credit radius) |
| P11 sim validity | SP1-SP6 and the validity check pass first |

## Which chosen numbers need a DOE

| Number | Value | DOE? |
|---|---|---|
| Accuracy speed cap `v_acc` (speed against cross-track and stop error) | 5-12 cm/s | **Yes**: Nick's "full speed" (speed x surface x robot) |
| Gap between reserved bodies | 4.0 cm (PLAN_GAP) | **Yes**: contacts and near passes against driving share |
| Horizon `H`, cycle | 3 s, 0.25 s | **Yes** (H: standing after a Pi stall against re-plan freedom); cycle no (CPU) |
| Curvature change per piece, piece lengths | 1/20 per cm, 12 / 24 cm | **Yes**: cross-track error and smoothness against CPU |
| Speed fallbacks | 1.0 / 0.6 / 0.35 | No: replaced by the derived speed cap once the DOE runs |
| Make-room wait | 8 cycles (prototype) | No: derived from committed time and the others' plans |
| Stop distance, brake | 20 cm/s² assumed | No: **measure** per speed (bench) |
| School site margin | (Nick's risk level) | No: derived from the tracker's 99.9 % bound and the measured stop |
| Gates P1-P11 marks | | No: acceptance marks (Nick may change) |

## What's next

1. e26 builds the loop fixes first (link process, refit rule, frames out), since they free the core everything else needs;
   then SP1-SP6, the planner service, Visit executor, lease firmware; gates P1-P11 with TA's G1-G11.
2. Before e26's numbers count: the Pi's own factor (`tools/pi/plan_timing_bench.py`, `dry_split.py` on the Pi) and a
   stop-distance bench at 5 / 7.5 / 10 / 12 cm/s.
3. The DOE for `v_acc` once the tracker service runs (speed x surface, both sites).

## Questions for Nick

**Substantive**

1. The school margin: what fall risk is acceptable at the raised table (e.g. the tracker's 99.9 % bound at a drop edge,
   about 1 in 1,000 near-edge moments)? It sets how close to the edge robots go at full speed.
2. Free roam's goal: is "the least-visited reachable spot" the right aim, or should roam keep the curve menu's balance as
   the main aim (it feeds the curve calibration)? The design keeps both, weighted.
3. School points inside the edge margin (P04 at 13 cm, P26): approach to the nearest allowed spot and credit it, or skip
   with a line and retry? This touches Jay-Sun's data, so his rule decides.

**Other**

4. May e26's first Pi step be a 5-minute dry run plus the timing bench (no robots) to measure the Pi factor?
5. Fine to move frame saving into the recorder process (one fewer copy of each stream on the planner's core)?

## Sweep 1: new tests that may now be needed

- Pi: `plan_timing_bench.py` and `dry_split.py` on the Pi (the x5 factor); the free-roam core with refits fixed.
- Simulator: SP1 must reproduce a 2.46 s pass from the measured parts before e26 numbers count.
- Simulator: a Pi stall of 2-10 s with the horizon: every robot ends on its reserved stop, 0 contacts, 0 edge breaches.
- Simulator: a lease expiry mid-curve on new firmware and a watchdog brake on old firmware.
- Simulator: three robots inside 60 x 60 cm, a held robot in the gap: no deadlock longer than the derived wait.
- Simulator: school crossed lists with a rejoin: local re-plan time and holds.
- Bench: stop distance at each speed, both surfaces; cross-track error against speed (the DOE's first block).
- Logs-only: rerun `stoppage.py` and `gaps_and_room.py` on the morning and 13 Nov runs.
- Logs-only: the "no curve fits" stretches split by the refusing check (edge, keep-out, reservation) once e26 logs it.

## Sweep 2: possible inaccuracies

- **The Pi factor x 5** is the earlier reports' estimate, never measured; every "Pi estimate" rests on it. DOE: no,
  measure it.
- **The saturation explanation of 2.46 s is inferred**: the pass is flat against robot state and the parts exceed a core
  offline, but the Pi's per-part split was not measured. The real run has work the dry run lacks (real sightings, lights).
- **The dry run's refit rate** (3.3 a second) comes from a 3-minute simulator run; the night's real rate was not logged.
- **Frame-thread cost** comes from a local stream of random 90 KB parts, not real JPEGs from camrec.
- **Ownership of stoppage** is my reading from the run's labels, follow.csv states and code; categories overlap. "Partly"
  for cause 1 is not quantified: the night has no log of which check refused each candidate.
- **The prototype** follows its plan perfectly (tracking error only inside e99), uses chosen numbers (gap 4 cm, H 3 s,
  pieces 12 / 24 cm, brake 20 cm/s², reaction 0.05 s), circles not squares, no firmware or network model, no real edges
  beyond a rectangle. Its visit throughput is untuned (greedy goal score, no route skeleton): 18-35 points in 20 min for
  two robots; it shows safety and CPU, not school throughput. Closest centres 26.7 cm against a 26.9 cm separation:
  sampling between 0.1 s samples (a reserved-sample check must interpolate).
- **The e99 used (4.75 cm)** is TA's target, not a measured bound; at 2 cm the prototype drove 90 %, at 8 cm 83 %.
- **School "translating" share** includes intended dwells, so it is not comparable with home's.
- **Chosen numbers** are listed with their DOE answer in the table above.

## Appendix A: measurements and scripts (`docs/audits/e26-planning/`)

| Script | Gives |
|---|---|
| `pi_load.py RUN` | Pi loop pass, cores, process CPU and pinning (pi_monitor.csv, cpu.csv) |
| `pass_vs_state.py RUN T0` | the pass against robots standing / lost / translating |
| `stoppage.py RUN T0` | speed-zero robot-s by reason; robot's own state during them |
| `gaps_and_room.py RUN T0` | move-to-move gaps; real side distance and neighbour distance during stops |
| `school_motion.py REPO DIRS` | school runs' translating / turning / standing and speed |
| `prof_sim.py`, `prof_prefill.py` | simulator profile; fits' call rates and costs (empty / filled record) |
| `dry_split.py`, `gil_test.py` + `mjpeg_server.py`, `bench_fits.py` | the full host split by stage; frame threads; fit costs |
| `proto_horizon.py` | the prototype (results: `proto_results.jsonl`) |
| `charts.py` | the four charts |

Night pass by half hour (s): 4.10, 2.65, 2.39, 2.01, 2.01, 2.34, 2.51, 2.49. By robots translating 0 / 1 / 2 / 3:
2.71 / 2.33 / 2.00 / 1.65 s. Speed when moving (RAW, true units): median 1.59, 75 % 1.70, 90 % 1.92 cm/s; moving 21 %
of rows. Move gaps after: creep 13,535 s (1,514), creep back 4,088, rescue turn 1,994, rescue step 1,958, recover 1,668,
rescue out-and-back 1,618, escape 1,261, menu 749 (54, mean 13.9 s). Prototype (proto_results.jsonl): roam e99 4.75,
seeds 1-4: driving 86.3-86.9 %, 6.84-7.11 cm/s mean, 7.9-8.2 cm/s when driving, cycle 95 % 6.2-6.7 ms, 0 conflicts,
closest centres 26.94 cm, edge clearance ≥ 11.55 cm; visit margin 0 / 4 cm: driving 92-96 / 91-93 %, 0 conflicts, refused
points 0 / 2.

## Appendix B: code map

| Part | Where |
|---|---|
| Loop, intake, heartbeat feed | `tools/fleet/freeroam.py:477` (drain), `:700` (fixes), `:1031-1066` (loop, sleep) |
| Tick and pacing | `freeroam_core.py:9177` (tick), `:3025-3085` (budget, slot), `:1151` (pass_watch: watchdog stretch) |
| Curves | `:7882` curve_ok, `:7925` pick_curve, `:8000` start_curve (memo), `:8361` plan_next, `:213-218` menu |
| Edges, reservations | `:5121` edge_ok, `:5217` invariant_ok, `:700-787` clearance, `:87-92` gaps |
| Reflex, never still, creep | `:7636` reflex, `:4199` never_still_watch, `:4041` creep_step |
| Odometry record refits | `odo_trust.py:87` REFIT_N, `:344` fit, `:104` _qreg; async set `freeroam.py:947` |
| Firmware | `firmware/home_lab/follow.h:118-124` (watchdog brake), `:526` (no new step), `:408` (R pieces) |
| Visit planner | `planner.py:1-37`, `:1212` schedule, `:2005` make_plan, `:2485` obstacle_replan, `:83` budget |
| Core layout | `tools/pi/core_layout.py:21-23`, `run-fleet-pi.sh:233` |

## Appendix C: alternatives, detail

- **A (fix the loop, keep the menu)** removes causes 2-4 (the stretch, the slow drives, most decision latency) and is
  part of B anyway. It keeps the one-piece-at-a-time decision from a stand, the failed searches (cause 1) and creeps
  with gaps; robots would still stop to think after each piece.
- **C (velocity obstacles / ORCA)** is cheap and smooth, but its guarantees assume holonomic, reciprocal agents with
  current positions; with 0.35 s fix age, unicycle robots and hard edges it can deadlock or graze, and it gives no
  reserved stop when the Pi stalls. It stays only as today's reflex.
- **D (joint search: conflict-based search, joint MPC)** finds optimal joint paths; for 2-3 robots it is affordable on a
  laptop but its re-plan time varies widely on the Pi and it is harder to explain in a report. B's prioritized
  reservations with make-room solve the cases seen (conflicts were rare).
- **Firmware-side following** already exists (arcs followed from the robot's own pose); the gain is the lease (item 9),
  not a new follower.
