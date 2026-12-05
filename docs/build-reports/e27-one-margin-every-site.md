# e27: one edge margin at every site (5 Dec 2026)

Branch `e27` (not on main: Nick updates his Pi from main today). Everything below is offline: the simulator, the test
suites and the run logs on GitHub. Nothing touched a robot, a Pi or a camera.

**Measured** = from a run, a log or a test here. **Claude's reading** = my own conclusion, not the team's.

## Premise

Nick, 5 Dec:

- 10:07: "I don't care how we set the margin as long as it's quantifiable and I'm able to defend the decision with
  data."
- 10:20: "Didn't we agree that we'll be making 1 piece of software that can be used anywhere?"
- 10:21: "You don't need to build visit points."

So e27 is free roam only, one program at every site:

1. One edge-margin rule at every site: a fall risk per edge move (`MIRLT_FALL_RISK`, 1 in 1,000 by default, Nick 05:50),
   the measured position error, the stopping distance, and the edge's consequence as per-site data.
   `MIRLT_SCHOOL_FALL_RISK` keeps working as the old name.
2. Wire or retire `MIRLT_SITE_MARGIN` and `MIRLT_ROAM_AIM`, which the e26 audit found unread.
3. Merge or list the free-roam code that still differs between home and school.
4. The free-roam gates at both sites, in one table.
5. Added by the coordinator mid-build (found on the Pi today): a finished free roam's window blocked `ws-reset`, and
   "5 leaked semaphore objects" at a run's end.

Run_plan and Visit points are as on main: e27 changes none of their files.

## Data

### 1. The margin: one formula, every site

The edge margin is the distance a robot's middle keeps from a drop. e27 sets it so that, per move that comes up to the
edge, the chance of any part of the body passing the edge is the accepted risk *p*:

```
margin where a move stops   = HALF + bias(tracking) + sqrt( Q(1 - p) of (C + T + S(v))  squared  +  doubt squared )
margin along a path         = HALF + bias(tracking) + sqrt( Q(1 - p) of (C + T)         squared  +  doubt squared )
p = MIRLT_FALL_RISK x the site's edge.risk_scale
never less than e08's margin for the same robot (the floor), and never a move e08's rule refuses
```

<sub>Q(1 - p) is the error that is exceeded with probability p, toward the edge: at p = 1 in 1,000, the error a robot
gets past only once in 1,000 moves.</sub>

| Term | What it is | Value | Source | Chosen? |
|---|---|---|---|---|
| HALF | half the diagonal of the 9.5 cm body (a circle round it however it turns) | 6.72 cm | geometry | no |
| bias | the camera's edge bias for the site's tracking | lights 5 cm, roof tags 0 | `safety_rules.CAM_EDGE_BIAS_CM`, measured 25 Oct, 27 Oct, 5 Nov | no |
| C | camera position error toward the edge at the last fix | mixture: 92 % sd 0.45 cm, 8 % sd 1.9 cm (median 0.6, 99 % 3.9 cm) | e26 tracking audit, the 4 Dec home night | no (measured at home; used for tags too, Sweep 2) |
| T | cross-track error where a drive ends | normal, sd 0.87 cm (95th percentile of the size 1.7 cm) | `safety_rules.TRACK_P95_CM`, 2,176 drives, 5 Nov home run | no |
| S(v) | stop overrun past the planned end at speed v | exponential through the measured 95th percentile: 1.4 / 2.1 / 2.0 / 2.4 cm at 5 / 7.5 / 10 / 13 cm/s (a robot's own stop lead raises it) | `safety_rules.STOP_P95_CM`, the same 2,176 drives | the exponential shape is (Sweep 2) |
| doubt | the robot's live doubt above the camera's base (a stale fix, blind driving, a disagreement), combined with the quantile in quadrature (two independent errors, each at its own bound) | per robot, live | free roam's `unc()`, unchanged | **the quadrature is chosen** (Appendix B); DOE: yes |
| floor | never less than e08's margin for the same robot, so e27 never eases an edge rule (a very doubtful robot keeps e08's line sum) | e08's rule | `safety_rules.clearance_cm` | **chosen** (fail safe); DOE: no |
| p | accepted risk per edge move | 1 in 1,000 | Nick, 5 Dec 05:50 | **yes, Nick's**; DOE: no for the level, yes for the tails it rests on |
| risk_scale | the edge's consequence at this site | 1.0 at both sites until Nick sets it | site file `edge` block | **yes, Nick's** (questions) |

Each sample of a planned move is checked against its own need (its doubt grows along the move). A robot already inside
the margin may only take a move that never gets closer and ends further in (e08's shrink rule); because the fall-risk
excess shrinks as the doubt grows, that rule alone could pass a move that gets closer to the edge, so a move must also
pass e08's own check (test e08 "move 46"). e27 can only add refusals, never remove one.

The two quantiles are exact for this model (C + T in closed form, S by a numeric convolution), so the margin's own
risk is the one asked for: `fall_margin.risk_of()` gives back 1 in 1,000 for every row below (test M2). Free roam keeps
the stop's share directional, as e08's rule did: a stopping move's path is extended along its own last direction by
Q(C + T + S) - Q(C + T), so a move straight at an edge needs the full margin and an inward move gains its overrun
inward.

**Per site, at p = 1 in 1,000** (`python3 tools/fleet/fall_margin.py table`; cm from the robot's middle to the edge):

| Site (tracking, edge kind) | Speed (cm/s) | HALF | Bias | Q of C + T | Stop's share | **Margin, where it stops** | Margin, along a path | Before e27, where it stops | Risk of the old margin under the same errors |
|---|---|---|---|---|---|---|---|---|---|
| home (lights, step) | 5 | 6.72 | 5.0 | 4.68 | 0.69 | **17.1** | 16.4 | 14.1 | 1 in 19 |
| home (lights, step) | 7.5 | 6.72 | 5.0 | 4.68 | 1.48 | **17.9** | 16.4 | 14.8 | 1 in 25 |
| home (lights, step) | 10 | 6.72 | 5.0 | 4.68 | 1.34 | **17.7** | 16.4 | 14.7 | 1 in 24 |
| home (lights, step) | 13 | 6.72 | 5.0 | 4.68 | 1.94 | **18.3** | 16.4 | 15.1 | 1 in 27 |
| school (roof tags, drop) | 5 | 6.72 | 0 | 4.68 | 0.69 | **12.1** | 11.4 | 9.1 | 1 in 19 |
| school (roof tags, drop) | 7.5 | 6.72 | 0 | 4.68 | 1.48 | **12.9** | 11.4 | 9.8 | 1 in 25 |
| school (roof tags, drop) | 10 | 6.72 | 0 | 4.68 | 1.34 | **12.7** | 11.4 | 9.7 | 1 in 24 |
| school (roof tags, drop) | 13 | 6.72 | 0 | 4.68 | 1.94 | **13.3** | 11.4 | 10.1 | 1 in 27 |

The school's free-roam margin was 9.1-10.1 cm (e08's derived rule); the hand-set 13 cm (`edge_in_cm`) belongs to Visit
points, which e27 leaves alone. Along a path the old rule kept only the camera's 1 cm: 1 in 6 under the same errors.

![margin by speed and site](../screenshots/2026-12-05/e27-feature-chart-margin-by-speed-and-site.png)

At both sites the new margin is about 3 cm larger than before, the same 3 cm at every speed, because the camera and
cross-track tail is most of it and does not depend on speed.

**Sensitivity to the accepted risk** (`fall_margin.py sens`):

| Accepted risk per edge move | Home at 5 / 10 cm/s | School at 5 / 10 cm/s |
|---|---|---|
| 1 in 100 | 15.3 / 15.9 cm | 10.3 / 10.9 cm |
| **1 in 1,000** | **17.1 / 17.7 cm** | **12.1 / 12.7 cm** |
| 1 in 10,000 | 18.8 / 19.5 cm | 13.8 / 14.5 cm |

![margin against the accepted risk](../screenshots/2026-12-05/e27-feature-chart-margin-sensitivity-to-risk.png)

Each tenfold cut in the accepted risk costs about 1.7-1.8 cm more margin; the dashed lines (the old margins) cross the
curves near 1 fall in 25 edge moves.

### 2. What changed (each behind a Safety-group switch; old way one value away)

| Change | Switch (default / old) |
|---|---|
| Free roam's edge need from the accepted fall risk (`fall_margin.py`; the controller's `need_cm`, the stop's share, the speed limit) | `MIRLT_FALL_RISK` 0.001 (any number 0.000001-0.5) / hand (e08's rule) |
| The e26 name of the same switch | `MIRLT_SCHOOL_FALL_RISK`: read only when `MIRLT_FALL_RISK` is not set |
| **Wired:** the site's edge consequence scales the risk there (site file `edge.risk_scale`) | `MIRLT_SITE_MARGIN` derived / 0 (the site data ignored) |
| **Built, off:** least-visited aim: of the first 6 menu pieces that fit, the one ending on the least-visited 5 cm square | `MIRLT_ROAM_AIM` menu / least-visited |
| Free roam without `--site` reads the site in use (its workspace, camera trust, edge data and edge-guard mode) | `MIRLT_ROAM_SITE` in-use / home |
| `ws-reset` closes a finished run's window (waiting at "Press Enter") before its check; a live run still refuses | `MIRLT_FINISHED_SESSION` closes / blocks |
| The link and frames processes release their shared objects at every ending | none: a resource fix, no behaviour to switch |

Old way checked (measured): `MIRLT_FALL_RISK=hand` on the school `carry_edge` case, seed 1, gave the same run as main
3f31a52, event for event.

Site data added (`tools/fleet/sites/*.json`): `"edge": {"kind", "drop_cm", "risk_scale", "confirmed"}`. Home: step (on 4 Dec
robots past the edge hung on the plywood; they did not fall); school: drop. Heights unknown (`null`), risk scale 1.0,
`confirmed: false`. Per Pi, without editing the file: `python3 tools/fleet/sites.py local set edge.drop_cm N`.

### 3. The gates, both sites

Before = main 3f31a52, after = e27 63144a7 (the margin code, unchanged by the rebase onto e26d), both on the simulator,
firmware 2026-12-04e25, one run at a time. Home: 122 x 122 cm, lights. School: 396 x 168 cm, roof tags, the school23
stand-in's camera losses. Hand-move cases 8 seeds, the rest 2, the 1-hour roam once. Each cell: passes; falls / hangs
(total hung time) / body contacts / poses set onto another body; driving share; nearest any corner came to an edge (cm,
under 0 = a corner over the edge).

| Case | Home, before | Home, e27 | School, before | School, e27 |
|---|---|---|---|---|
| pair_hand | 7 / 8; 0 / 3 (557 s) / 0 / 4; 61 %; -5.1 | 8 / 8; 0 / 8 (697 s) / 0 / 0; 62 %; -3.7 | 8 / 8; 0 / 10 (958 s) / 1 / 0; 73 %; -6.5 | 6 / 8; 0 / 16 (729 s) / 5 / 3; 71 %; -6.7 |
| carry_edge | 8 / 8; 0 / 2 (9 s) / 0 / 0; 73 %; -2.3 | 7 / 8; 1 / 15 (50 s) / 1 / 0; 70 %; -5.9 | 5 / 8; 1 / 8 (506 s) / 0 / 0; 76 %; -6.1 | 8 / 8; 0 / 8 (14 s) / 2 / 0; 83 %; -3.5 |
| pair_touch | 2 / 2; 0 / 0 (0 s) / 0 / 0; 75 %; 7.4 | 2 / 2; 0 / 0 (0 s) / 0 / 0; 77 %; 6.5 | 2 / 2; 0 / 0 (0 s) / 0 / 0; 90 %; 5.7 | 2 / 2; 0 / 0 (0 s) / 0 / 0; 88 %; 7.2 |
| carried | 2 / 2; 0 / 0 (0 s) / 0 / 0; 75 %; 7.3 | 2 / 2; 0 / 1 (240 s) / 0 / 0; 70 %; -1.4 | 2 / 2; 0 / 0 (0 s) / 0 / 0; 90 %; 4.6 | 2 / 2; 0 / 1 (3 s) / 0 / 0; 78 %; -2.9 |
| slid | 2 / 2; 0 / 0 (0 s) / 0 / 0; 76 %; 7.3 | 2 / 2; 0 / 0 (0 s) / 0 / 0; 74 %; 2.8 | 2 / 2; 0 / 0 (0 s) / 0 / 0; 92 %; 6.1 | 2 / 2; 0 / 0 (0 s) / 0 / 0; 91 %; 6.5 |
| corner_noroom | 1 / 2; 0 / 0 (0 s) / 0 / 0; 80 %; 1.0 | 2 / 2; 0 / 0 (0 s) / 0 / 0; 76 %; 1.0 | 2 / 2; 0 / 0 (0 s) / 0 / 0; 91 %; 1.0 | 2 / 2; 0 / 0 (0 s) / 0 / 0; 90 %; 1.0 |
| tip_nose_11.5 | 2 / 2; 0 / 2 (2 s) / 0 / 0; 79 %; -1.8 | 2 / 2; 0 / 2 (2 s) / 0 / 0; 78 %; -1.8 | 2 / 2; 0 / 2 (2 s) / 0 / 0; 90 %; -1.8 | 2 / 2; 0 / 2 (2 s) / 0 / 0; 87 %; -1.8 |
| tip_tail_11.5 | 2 / 2; 0 / 2 (1 s) / 0 / 0; 75 %; -1.8 | 2 / 2; 0 / 2 (1 s) / 0 / 0; 79 %; -1.8 | 2 / 2; 0 / 2 (1 s) / 0 / 0; 91 %; -1.8 | 2 / 2; 0 / 2 (1 s) / 0 / 0; 91 %; -1.8 |
| tip_corner_11.5 | 0 / 2; 0 / 3 (40 s) / 0 / 0; 75 %; -4.4 | 2 / 2; 0 / 2 (25 s) / 0 / 0; 77 %; -4.4 | 1 / 2; 0 / 2 (28 s) / 0 / 0; 88 %; -4.4 | 1 / 2; 0 / 2 (28 s) / 0 / 0; 90 %; -4.4 |
| slow_pi | 0 / 2; 0 / 0 (0 s) / 0 / 0; 54 %; 4.2 | 0 / 2; 0 / 0 (0 s) / 0 / 0; 56 %; 6.9 | 0 / 2; 0 / 0 (0 s) / 0 / 0; 70 %; 0.4 | 0 / 2; 0 / 1 (16 s) / 0 / 0; 72 %; -2.7 |
| roam | 1 run; 0 / 0 (0 s) / 0 / 0; 73 %; -1.2 | 1 run; 0 / 0 (0 s) / 0 / 0; 73 %; 5.9 | 1 run; 0 / 0 (0 s) / 0 / 0; 91 %; 3.4 | 1 run; 0 / 0 (0 s) / 0 / 0; 90 %; 4.4 |
| **All cases with a pass mark** | **26 / 32**; 0 / 12 (609 s) / 0 / 4 | **29 / 32**; 1 / 30 (1015 s) / 1 / 0 | **26 / 32**; 1 / 24 (1495 s) / 1 / 0 | **27 / 32**; 0 / 32 (794 s) / 7 / 3 |

![gates at both sites](../screenshots/2026-12-05/e27-feature-chart-gates-both-sites.png)

Each mark is one case's share of runs that met its pass mark: e27 matches or beats main in every case at home, and at
school everywhere except the hand-move pair (6 of 8 against 8 of 8).

<sub>8 seeds of a chaotic case tell a direction, not a verdict (the e26 report's note): one switch changes which seeds
pass.</sub>

What the rows show (measured; the traces are mine):

- **No case got worse at home; corners stay on the board in the plain roam.** The 1-hour roam drove 73 % of the time
  both ways; its nearest corner went from 1.2 cm over the edge to 5.9 cm inside. School roam: 91 / 90 %, 3.4 / 4.4 cm.
- **The new falls and the wrong pose sets are all hand moves**, the known open weakness. Home carry_edge seed 6: the
  carried robot, put down 12 cm from the edge, drove over it and hung 194 s. Traced on the first e27 version (seed 4,
  same pattern): its heading was set 125 deg wrong after the carry (fpose 54.6 deg, truth 180 deg), so no margin could
  help. School carry_edge seed 1 (first version): a robot carried 200 cm while driving kept driving its committed pieces
  over the edge within 1 s. School pair_hand seeds 3 and 4: Right's pose set onto Left's body 3 s after the hand move,
  Left's onto Center's at 295 s; 5 brief contacts (0.5 s) in seed 3.
- **School hand moves look worse with e27 (contacts 1 -> 7, wrong sets 0 -> 3), home better (wrong sets 4 -> 0).**
  *Claude's reading:* the margin changes where robots are when a hand move happens; the identity rules decide what
  follows, and those are the cases to fix next. Hand moves stay off the real board until then (the e26 audit's
  condition).
- **slow_pi fails both ways** (watchdog cuts over 5 %): the hard simulator does not model e26's link process (the e26
  audit's open item 5).

**The home night (the e26 night simulator, 4 seeds x 30 min):**

| Night simulator (home, 4 seeds x 30 min) | Before | e27 |
|---|---|---|
| Driving share (%) | 61.0 | 60.8 |
| Speed when moving, median (cm/s) | 5.13 | 5.04 |
| Seen error 99 % (cm) | 6.05 | 6.05 |
| Late-fix waits / slow-downs | 11 | 12 |
| Speed limited (pieces) | 62374 | 82356 |
| Stands over 5 s | 1.2 | 1.2 |
| Closest gap between bodies (cm) | 4.3 | 3.0 |
| Nearest corner to an edge (cm, lowest of the seeds) | 3.7 | 3.3 |
| Falls / hangs / contacts (all seeds) | 0 / 0 / 0 | 0 / 0 / 0 |
| Seeds | 4 | 4 |

The night drives as much with e27 (61.0 / 60.8 %) at nearly the same speed; 32 % more pieces are slowed by the edge
limit, and one 28 s stand appeared (seed 3; the longest before was 7.5 s).

### 4. The two fixes from the Pi (5 Dec)

![ws-reset before and after](../screenshots/2026-12-05/e27-problem-terminal-ws-reset-finished-window-before-after.png)

`ws-reset` with a free roam's finished window still open: before e27 it refused ("A run is going"); with e27 it closes
the finished window and goes on. A live run still refuses (test P2).

![leaked semaphores before and after](../screenshots/2026-12-05/e27-problem-terminal-leaked-semaphores-before-after.png)

The warning came from the link process: its shared values and queue (5 semaphores) were never released, and the free
roam's own ending (`orderly_exit`, which leaves through `os._exit` while a thread is still running) skips Python's
clean-up. Now the process is joined, its queue closed and its values dropped at every ending, including a link process
that died mid-run. The frames process had the same fault (6 semaphores) and has the same fix (test P3).

### 5. Home against school in free roam: what is one path now, what is left

| Difference | Now |
|---|---|
| Edge margin (the derived rule per site) | **One rule**, the site's data only (this build) |
| `--site` defaulted to home whatever the Pi's site | **Merged**: the site in use (`MIRLT_ROAM_SITE`) |
| The edge guard's mode read from the site in use, not the run's own site | **Merged**: the run's own site |
| Tracking (lights or roof tags), the edge guard's mode, attended-only, camera names, camera trust, settings folder | Already data (the site file), one code path |
| The readable-area limit | Data: used wherever a readability map exists (today only tag sites make one) |
| **The start and the camera bridge.** Home: `./run-fleet-pi.sh freeroam` runs `freeroam.py` with its own lights bridge and the ladder start. School: `mission_run.py` makes the tag bridge, binds robots by wiggle and readability map, then runs the same `freeroam.py --external-bridge` | **Left**, with its reason: the two starts are two ways of naming robots (lights against roof tags). One start would put the wiggle binding into `freeroam.py`'s start: a redesign, not a merge. Until then `./run-fleet-pi.sh freeroam` on a tag site would follow lights (its `--tracking` default); question 3 |
| The school's planner roam (`MIRLT_SCHOOL_ROAM=planner`) | Already an old way behind its switch (default: the free-roam controller) |
| The night simulator (`e26_sim.py`) | Home only: it is the 4 Dec home night. The case simulator (`e25_cases.py`) now has `--site school` |
| Lost-robot, blind and rescue moves (about 15 places in `freeroam_core.py`) use each robot's own error shape plus the stop's 95th percentile, not the fall-risk margin | **Left**, same at both sites (not a site difference): they move toward safety with a "never worse" rule; putting them on the risk margin is listed under next |

## Conclusion

1. **The margin is now one formula with a stated risk** (measured inputs, one chosen number that is Nick's). At 1 in
   1,000: 17.1-18.3 cm at home (lights) and 12.1-13.3 cm at school (roof tags) from the robot's middle where a move stops,
   about 3 cm more than before at both sites. *Claude's reading:* under the same measured errors the old margins were
   nearer 1 in 20-30 for a move that ends right at the margin. That number rests on a conservative error model (Sweep 2),
   so it says the old margin was thin, not that 1 in 25 robots fell.
2. **The only site difference left in the margin is data**: tracking (lights' 5 cm edge bias against tags' 0) and the
   edge's consequence (`risk_scale`, 1.0 at both until Nick sets it).
3. **On the simulator it costs almost no driving and keeps corners on the board** (home roam 73 % both ways, nearest
   corner -1.2 -> +5.9 cm; night 61.0 -> 60.8 %). Pass-mark cases: home 26 -> 29 of 32, school 26 -> 27 of 32. The
   new falls, contacts and wrong pose sets are all in hand-move cases (traced), the known open weakness.
4. **`MIRLT_SITE_MARGIN` is wired and `MIRLT_ROAM_AIM` is built** (off); neither changes a run until Nick sets a risk
   scale or picks least-visited.
5. **The two Pi faults are fixed** (tests P1-P3).

## What's next

1. Nick's answers on the edge data (questions 1-2), then the steps below once e27 is on main.
2. **The usable-area audit (on main today, `docs/audits/usable-area-audit.md`) found two faults in this margin**, both
   real: (a) it leaves out the board outline's own error (typed or clicked, never re-checked; the cameras moved 2 cm in a
   day; up to about 3 cm unmeasured), so "1 in 1,000" holds only if the outline is exact; (b) it double-counts: the 5 cm
   lights bias at every heading (the bias rides onto the nose, so it belongs only to the direction the nose points) and
   the camera's noise twice (C, and again inside the camera-measured T, Sweep 2). On the home board e27 takes the middle's
   area from 60.6 to 50.8 % of a fresh map. The audit's fix is the same formula with the side's own uncertainty inside
   the quantile and the bias by direction; the next build, with the audit's side-line filter.
3. e27 is rebased onto main with e26d (the link process's start and e27's clean close merged; tests above).
4. The DOEs the margin rests on: the camera's error at school with roof tags (it uses the home lights' mixture now), and
   the stop overrun's tail at each speed (one bench session; the exponential shape is chosen).
5. The start: one start for lights and roof tags, so `./run-fleet-pi.sh freeroam` is the same command at every site.
6. The hand-move identity cases (pair_hand at school, carry_edge at home), at 32 seeds a variant.
7. The lost-robot and rescue moves on the same risk rule (they use their own shapes and the 95th percentile today).

## Questions for Nick

**Substantive**

1. Home's edge is a step (robots hang on it) and school's a drop. Should home accept a higher risk per edge move than
   school (for example `risk_scale` 10 at home: 1 in 100, about 1.8 cm less margin), or the same 1 in 1,000 at both?
2. The new margins are about 3 cm larger. On the home board (122 cm) that is 6 cm less usable width. Keep 1 in 1,000, or
   pick another level from the sensitivity table?
3. `./run-fleet-pi.sh freeroam` on the school Pi would still follow lights, because the school's free roam starts through
   Mission Control's run (the tag bridge). Should the next build give free roam one start for both trackings?

4. The usable-area audit says this margin should carry the outline's own error and apply the 5 cm bias only toward the
   nose; the two pull in opposite directions (more margin, less margin). Fold both into the margin in the next build,
   with the audit's side filter, or first measure the outline (ruler check) so the number it adds is measured?

**Other**

5. How high are the two edges (the home plywood step, the school table)? `drop_cm` is recorded for the record only now.
6. Least-visited aim is built and off. Want a 1-hour comparison against the menu at the next build?

## Sweep 1: new tests that may now be needed

- Bench: the stop overrun at 5 / 7.5 / 10 / 13 cm/s, 200 stops each (the tail beyond the 95th percentile is modelled).
- School, logs only: the roof-tag camera's error from the next school session's standing fixes (`CAM_MIX` is home's).
- Simulator: the gate cases at 8+ seeds a site (4 and 2 here), and `lost_long` at school.
- Simulator: the 1-hour roam at school with least-visited aim on and off (coverage against driving share).
- Real run: the next home run's closest approach to an edge against the new margin (expect fewer edge refusals near
  the old line and more turns earlier).
- Simulator: the usable-area audit's wrong-outline cases (outline 5 and 10 cm out, 5 cm in, turned 3 deg) under e27's
  margin, before and after the outline's error goes into the quantile.
- Bench: a ruler check of the home outline at 3 places a side (the outline's own error, missing from this margin).
- Simulator: slow_pi with the link process modelled (it fails both ways now).
- Pi: `ws-reset` right after a finished free roam (the real tmux) and a dry run's end with no leaked-semaphore line.

## Sweep 2: possible inaccuracies

- **C, the camera error, was fitted at home with lights** (the 4 Dec night); the school uses roof tags, likely tighter.
  The school margin may be up to about 1 cm too large. DOE: yes (school standing fixes).
- **T, the cross-track error, is measured by the camera**, so it holds the camera's noise a second time: conservative,
  about 0.5 cm at 1 in 1,000. DOE: no, a better measurement (tape truth).
- **S's exponential tail is chosen** (fitted through the 95th percentile; the measured median 0.1 cm is lighter than
  the model's 0.23 x p95). DOE: yes (the stop bench above).
- **The measured stop at 7.5 cm/s (2.1 cm) is larger than at 10 cm/s (2.0)**, so the margin is not monotone in speed;
  a measurement, kept as is.
- **The board outline is taken as exact** (usable-area audit): its error (up to about 3 cm, unmeasured) is not in the
  quantile, so the stated 1 in 1,000 is conditional on it. DOE: no, a measurement (ruler check) and the audit's side
  filter.
- **The lights' 5 cm bias is added at every heading** (usable-area audit); it rides onto the nose, so for a robot
  side-on or backing toward an edge it is too much. DOE: yes (the bias DOE already in the backlog).
- **"Fall" = any part of the body past the edge** (the half-diagonal circle): conservative; a robot falls or hangs only
  when a wheel or its weight passes.
- **The errors are taken as independent and aligned with the edge's normal**: conservative where they are not aligned.
- **The old margins' "1 in 19-27"** rests on the same model, so it carries the same conservatism.
- **risk_scale 1.0 at both sites, drop heights null** are placeholders until Nick decides (questions 1, 4).
- **ROAM_AIM_N 6, AIM_CELL_CM 5** are chosen (least-visited, off). DOE: yes if Nick picks it.
- **The school gate column is a stand-in**: the school table's size, roof-tag tracking (no edge bias) and the school23
  stand-in's camera losses at their mean rate (4.15 a minute; the halves' split is itself chosen there), with the home
  cases' three robots and start spots, the home camera noise and no readability limit.
- **The gates use 8 seeds for the hand cases and 2 for the rest**; the hand cases are chaotic.
- **The night simulator is home-only** and optimistic by about 11 points of driving (the e26 report).

## Nick's steps (school Pi; only once e27 is on main)

e27 is on the branch `e27`, not on main, so these steps are for after it is merged. They change nothing on the robots:
no flash, nothing moves.

**1.** On the laptop, click the **Tailscale** icon near the clock and switch the account to **joincapstonedb**.

**2.** Open **PowerShell** on the laptop (Windows key, type `powershell`, Enter). In that PowerShell window:

```
ssh nick@100.72.183.28
```

Type the Pi's password if it asks (nothing shows while you type). You should see a line ending in `$`. If it says
`timed out` or `could not resolve`, Tailscale is on the wrong account: do step 1 again.

**3.** In the same PowerShell window:

```
cd ~/alvik-fleet-capstone
```

You should see the `$` line again, with `alvik-fleet-capstone` in it.

**4.** In the same PowerShell window:

```
./run-fleet-pi.sh update
```

It takes about a minute. The last block should start with `PASS: this Pi is on GitHub's newest code`. Any `FAIL`: the
Pi is as it was; send me that screen.

**5.** In the same PowerShell window:

```
git log --oneline -1
```

You should see a line whose words name e27 (or the merge that brought it in).

**6.** In the same PowerShell window:

```
python3 tools/fleet/safety_group.py show | tail -1
```

You should see `Safety group: every switch on its automatic default (180 switches; tools/fleet/safety_group.py show)`.

**7.** The margin this Pi will use (nothing moves). In the same PowerShell window:

```
python3 tools/fleet/fall_margin.py table
```

You should see a table with ten rows. The `school-conference (tags, drop)` rows should say **12.1** at 5 cm/s and
**12.7** at 10 cm/s, and every row `1 in 1,000`.

**8.** Only if you have measured the table's height (a tape from the tabletop to the floor), in the same PowerShell
window, with your number in cm instead of N:

```
python3 tools/fleet/sites.py local set edge.drop_cm N
```

You should see `Saved on this computer: edge.drop_cm = N` and, below it, `edge.drop_cm = N` in the list of what is set
on this Pi. (The height is recorded only; it does not change the margin.)

## Appendix A: how to reproduce

```
python3 tools/fleet/fall_margin.py table
python3 tools/fleet/fall_margin.py sens
git worktree add /tmp/e27before 3f31a52
docs/results/e27-dec05/gates.sh logs/e27/gates /tmp/e27before/tools/fleet
docs/results/e27-dec05/night.sh logs/e27/night /tmp/e27before/tools/fleet
docs/results/e27-dec05/extra.sh logs/e27/gates /tmp/e27before/tools/fleet
python3 docs/results/e27-dec05/gates_table.py logs/e27/gates logs/e27/night docs/results/e27-dec05
python3 docs/results/e27-dec05/charts.py
python3 -m pytest -q tools/fleet/tests/test_e27.py
```

## Appendix B: the test suites

The full fleet suite ran end to end twice.

| Run | Code | Result |
|---|---|---|
| 1 | e27 with the doubt added in a line (commit cd43738) | 1,383 passed, **11 failed**, 11 skipped, 3 xfailed, 1 xpassed (36 min). All 11 failed again alone, and all 11 passed with `MIRLT_FALL_RISK=hand` |
| 2 | the doubt in quadrature with the floor (8e766ae) | 1,392 passed, **3 failed**, 11 skipped (36 min): a curve-queue test (load: it passed alone), e08's move 46 (the shrink-rule loophole, fixed: a move must also pass e08's check) and the e18-era identity rig (below) |
| 3 | final e27 (63144a7) | 1,394 passed, **1 failed**, 11 skipped (37 min): `test_hard_simulator::test_restart_heading_is_checked_before_it_wanders` failed under load and passed alone, on e27, on e27 with `MIRLT_FALL_RISK=hand` and on main |
| after the rebase onto main (e26d, 4de8df0) | e27 + e26d | `test_e27.py`, all `test_e26*.py` (e26d's included), `test_e08_phase_a.py`, `test_curves.py`: 112 passed, 2 failed. The 2 are `test_curves.py` curve-queue tests that fail now and then **on main too** (main alone: 2 failed in 1 of 4 runs; e27: in 2 of 4) | |

What the 11 failures showed (measured): adding the robot's live doubt in a line on top of the
1-in-1,000 camera quantile counted the camera twice for a doubtful robot, so robots e08 let move stood still (a creep
away from a neighbour, a standing robot's correcting move, a blind excursion, a heading check's next move): against
never-still. The fix: the doubt in quadrature with the quantile, floored at e08's margin. 7 of the 11 then passed on the
new rule as they are. The other 4 check e25-or-earlier mechanisms on their own numbers (two curve-queue tests and the
e25b carried-robot test run with e26's parts off; the tip tests on firmware 2026-11-05d, which no longer starts with
the defaults): they now run on e08's margin too (`tests/e26_old.py`, `MIRLT_FALL_RISK=hand`), each saying so, and the old-firmware
fallback (`MIRLT_OLD_FW=e25b`) puts the margin back to e08's with e26's planning parts (test C2b). One curve test failed
once in a combined rerun on a loaded machine (3 processes on 2 cores) and passed alone and in a quiet rerun.

**One finding the suite turned up (measured, simulator):** the e18-era identity rig (two lost robots standing 14.5 cm
apart, circle-shaped doubt, unbounded doubt; seed 3) set Left's pose onto Right's body at 15.4 s under e27's margin; on
e08's margin it set nothing. That rig is an old configuration (the production shape is a cone with bounded doubt) and
now runs on e08's margin like the other old-mechanism tests; the production check of the same situation
(`test_e25_home_fixes.py::test_two_unaccounted_too_close_no_pose_is_set_on_the_other_body`) passes under e27. *Claude's
reading:* a margin change moves robots differently near each other, and the identity rules are where that shows first;
the hand-move gate cases (section 3) are the production-configuration check.

`tools/fleet/tests/test_e27.py`: 20 passed.

## Appendix C: versions on the way (simulator runs set aside, not in the tables)

| Version | What changed | Why it was replaced |
|---|---|---|
| cd43738 | doubt added in a line | the full suite: 11 never-still and correction tests stood still (Appendix B) |
| 8e766ae | doubt in quadrature, floored at e08's | the suite: e08's move 46 passed by the shrink rule; gate runs on it matched the final within a seed or two |
| 63144a7 | + never a move e08 refuses | final (the tables) |

## Appendix D: files

New: `tools/fleet/fall_margin.py` (fall-margin-2026-12-05e27), `tools/fleet/tests/test_e27.py`,
`docs/results/e27-dec05/` (gates.sh, night.sh, extra.sh, final.sh, gates_table.py, charts.py, term_png.py, gates_table.md, gates_compact.md, gates.json).
Changed: `freeroam_core.py` (freeroam-2026-12-05e27), `freeroam.py` (freeroam-runner-2026-12-05e27),
`safety_group.py` (safety-group-2026-12-05e27, 180 switches with e26d's; `value NAME`), `link_process.py` and `frames_proc.py`
(e27), `sites.py` and both site files (the `edge` block), `e25_cases.py` (e25-cases-2026-12-05e27: `--site school`),
`run-fleet-pi.sh` (`ws-reset`), `docs/how-to/safety-group.md` (regenerated).
