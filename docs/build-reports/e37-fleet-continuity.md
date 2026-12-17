# e37: fleet continuity (two and three robots)

Branch `e37`, 17 Dec 2026. Simulator and logs only. Conclusions marked (agent) are the build's own, not the team's.

## Premise

- **One robot alone drives continuously.** 14 Dec: 99.1 % driving, 3 stops an hour, median unbroken drive 470 s.
- **Two or three robots are broken up every few seconds.** 10–11 Dec: 77–86 % driving, 187–273 stops an hour, median
  drive 3.7–6.9 s.

This build asks why, fixes the largest causes it can, and keeps safety.

Metric, the same as the home reports:
- Standing = under 1 cm/s and under 4°/s in the robot's own wheel rows.
- A stop = 0.5 s or more standing; blips under 0.3 s are merged.
- A gap of over 1 s without rows counts as a stop.

<sub>Median: the middle value. p95: the value 95 % of cases stay under.</sub>

## Data

**1. The bench.** `tools/fleet/e37_bench.py` measures every stop with that metric and gives it a cause from the
controller's own log. It works on both simulator runs and real run folders. On the real 11 Dec 08:31 run it gives:
- 81.3 / 83.4 % driving;
- 242 / 226 stops an hour;
- median drive 6.9 / 4.3 s.

These match the weekly report's numbers.

**2. The simulator reproduces the problem.** Three robots on the home board, 6 runs of 20 min each, code before e37:
- 72.7 % driving;
- 248 stops per robot-hour;
- median unbroken drive 4.0 s.

**3. Why they stop.**

![stops by cause](../screenshots/2026-12-17/e37-stops-by-cause-3-robots.png)

Robots waiting for each other and moves refused near an edge are the largest groups in the simulator; in the real
10 Dec run, edge-rule refusals dominate.

| Cause (stops per robot-hour) | Sim before | Sim e37 | Real 10 Dec 20:57 (3 robots, e30) | Real 11 Dec 08:31 (2 robots, e31b) |
|---|---|---|---|---|
| Waits for another robot | 64 | 58 | 23 | 1 |
| Lost / waits for a camera fix | 40 | 16 | 1 | 3 |
| No move fits (edge rule) | 35 | 26 | 181 | 27 |
| Heading check / re-set | 32 | 29 | 17 | 57 |
| Off-plan halt | 18 | 17 | 55 | 33 |
| Gap in the robot's own reports | 16 | 19 | - | - |
| Self-rescue / creep | 10 | 12 | 46 | 46 |
| Front stop / reflex | 8 | 9 | 42 | 22 |

What the traces show behind the two largest groups:
- **Every planned move must end with a free circle to loop in** (a 10 cm disc beside its end). On the 122 cm board,
  another robot's reserved space or the edge rule often blocks that circle.
- **When the robot runs out of planned moves, it stands still.** It waited one camera-fix delay plus 0.5 s before
  every never-still creep.
- **A creep is a turn on the spot and then a short straight,** with a pause before each part.
- **60 % of the times a robot ran out of moves,** the search for its next move was paused, because the planning pass
  had used up its time budget.

**4. What was built.** Each is a switch in `tools/fleet/safety_group.py`, with the old behaviour kept behind it.

| Switch | Default | What it does |
|---|---|---|
| `MIRLT_YIELD_NOW` | on | When the search for a move fails and the fresh camera fix agrees with the robot's own pose, the robot creeps right away, with no pause first. |
| `MIRLT_YIELD_LOOP` | on | When a robot's search is paused and its planned moves are about to run out, it circles inside its own reserved space instead of stopping. |
| `MIRLT_LATE_CRAWL` | on | When camera fixes arrive late, the robot crawls at 2 cm/s instead of stopping. It only does this when the crawl stays clear of the edge and the nearest robot, no robot's identity is in doubt, and the newest picture agrees with its own pose. |
| `MIRLT_GIVE_WAY` | off (tried, not kept) | A short, slow arc with no loop circle at its end, aimed as far as possible from every other robot's reserved space (the reciprocal-avoidance idea). |

**5. Gates.** Simulator, 20 min a run. "Before" = the four switches off, which reproduces the old code exactly.

| Setting | Runs | Driving % | Stops per robot-hour | Median unbroken drive | Falls | Contacts |
|---|---|---|---|---|---|---|
| Home, 3 robots, before | 6 | 72.7 | 248 | 4.0 s | 0 | 1 |
| Home, 3 robots, e37 | 6 | 79.9 | 211 | 4.8 s | 0 | 0 |
| Home, 2 robots, before | 4 | 76.4 | 240 | 3.2 s | 0 | 1 |
| Home, 2 robots, e37 | 4 | 81.3 | 201 | 5.7 s | 0 | 0 |
| Home, 1 robot, before | 2 | 84.7 | 188 | 7.4 s | 0 | 0 |
| Home, 1 robot, e37 | 2 | 83.3 | 207 | 4.2 s | 0 | 0 |
| Table8, 6 robots, before | 2 | 62.3 | 278 | 4.5 s | 0 | 0 |
| Table8, 6 robots, e37 | 2 | 64.7 | 204 | 4.5 s | 0 | 0 |
| Home, 3 robots, e34 fault set, before | 2 | 57.6 | 290 | 2.5 s | 1 | 2 |
| Home, 3 robots, e34 fault set, e37 | 2 | 61.0 | 382 | 2.2 s | 0 | 2 |

![every robot](../screenshots/2026-12-17/e37-every-robot-before-after.png)

Each dot is one robot in one run. In every run, one robot of the three does far worse than the other two; e37 lifts
the middle robot without closing that gap.

![drive lengths](../screenshots/2026-12-17/e37-unbroken-drive-lengths.png)

With e37, more of the driving time comes in longer unbroken stretches, but the line is still far from a solo run's.

Each switch on its own (3 robots, seeds 1–2; before: 74.9 % driving, 243 stops, 4.5 s median drive):

| Configuration | Driving % | Stops per robot-hour | Median drive |
|---|---|---|---|
| Yield-now only | 80.8 | 221 | 8.0 s |
| Yield-loop only | 79.0 | 223 | 5.5 s |
| Late-crawl only | 79.2 | 220 | 5.5 s |
| All three (e37) | 84.2 | 173 | 10.1 s |
| All three plus give-way | 80.9 | 215 | 7.1 s |

**Planner pass time** on the modelled Pi with 6 robots: 2.02 s p95 before, 2.16 s with e37. Not addressed; it still
fails the 1.0 s target.

**Tests**
- `test_e37.py`: 16 passed.
- Full suite: 1811 passed, 11 failed. Results in `docs/results/e37/suite_final.txt`.
  - 5 are the known site failures.
  - 4 passed when rerun alone.
  - 2 were caused by the late-fix crawl and are pinned to the old way.
- The full suite was not run again after the last code change; four affected files were (98 passed).

## Conclusion

- **The simulator shows the same break-up as the real runs,** so it can be used to work on it. (agent)
- **e37 is a modest gain, not the fix.** With three robots:
  - driving +7 points;
  - 15 % fewer stops;
  - median drive 4.0 → 4.8 s;
  - no falls, and contacts down from 1 to 0 in the plain gates.

  The continuity target is not reached.
- **Three results go the wrong way:**
  - One robot alone does slightly worse (2 seeds only).
  - With the e34 fault set, stops rise from 290 to 382 per robot-hour (2 seeds), though driving rises and the fall
    goes away.
  - The `pair_hand` case (a robot moved by hand, on old firmware) passes 3 of 8 seeds with the late-fix crawl,
    against 4 of 8 without. Open item.
- **The give-way arc did worse** than the other three switches without it. Its arcs end with no circle to loop in,
  so the robot runs out of moves again. It stays behind its switch, off.
- **The remaining cause is structural (agent).** On a 122 cm board with these reserved spaces, robots can't get past
  a stopped robot. So any single robot's stop (a heading check, an off-plan halt, an identity check) also stops the
  robots behind it. More yielding won't remove that.

## What's next

1. A 30-minute three-robot home run on branch `e37`, then `e37_bench.py real` on it, compared with the 10–11 Dec numbers.
2. Rework the reserved space itself: the loop circle every move must end with. Options to compare:
   - a smaller or shared end space for robots following each other around the loop;
   - conflict-based search over the next few moves of all robots at once.
3. The single-robot stops that hold up the others: heading checks and off-plan halts with another robot nearby.
4. The 6-robot planner pass (2 s p95 against a 1.0 s target).
5. Decide on the late-fix crawl after item 1 and a wider check of hand-move cases.

## Sweep 1: new tests that may now be needed

- The full suite once more on the final commit, alone on the machine.
- The gates at more seeds. The 1-robot, fault-set and table8 rows have 2 seeds each; the fault-set stop rise needs 6
  or more.
- The hand-move cases (`pair_hand`, `carry_edge`) on current firmware with the late-fix crawl on, 8 seeds each.
- A 4-hour simulator run with three robots for falls and contacts; 20-minute runs can't show rare ones.
- A test, kept in the suite, that the four switches off give the same run as the old code (checked once by hand here).
- A check of the stop classifier against hand-labelled stops from one real run.

## Sweep 2: possible inaccuracies

- **Simulator against real:** the simulator's one-robot run is 85 % driving and 188 stops an hour; the real one is
  99 % and 3. The simulator's single-robot faults are harsher than the real robots now, so its absolute numbers are
  pessimistic, and the gain on the board may differ.
- **The real comparison is old code:** the 10–11 Dec runs used e30 and e31b. No multi-robot real run exists on
  e33–e35 code.
- **Row times:** real `raw.csv` rows are stamped when they reach the Pi, while in the simulator the bench uses each
  row's own time. The "gap in the robot's reports" stops (16–19 per robot-hour) may be a simulator artefact.
- **Cause labels** are assigned by keyword rules from log text. "Edge rule" and "another robot" are split by which
  one refused more candidate moves, and the edge rule is checked first, so edge stops are over-counted.
- **The 10 Dec 20:57 run** is 13.9 minutes long, with Center driving 25 % of the time. It isn't the run the weekly
  77–86 % figures came from.
- **Seed noise:** robots in the same setting differ by 20–30 points of driving, so 2-seed rows are indications only.
- **Chosen numbers, and whether a designed experiment (DOE) should set them:**
  - `GIVE_V` 4 cm/s and `GIVE_L` 8 / 5 cm (give-way arc, off): chosen. DOE: yes, if the arc is revived.
  - `LOOK_BACK_S` 1.5 s (how far before a stop the bench looks for its cause): chosen. DOE: no; it only helps label
    stops.
  - Yield-now's agreement line (2.45 camera sd) and yield-loop's lead (pass p95 + 0.3 s latency) reuse existing
    derived values. DOE: no.
  - Late-crawl uses the existing `LATE_SLOW_MIN` 0.2 and the firmware's 2 cm/s floor. DOE: together with
    `LATE_SLOW_MIN`, as the code already notes.

## Merge note (17 Dec)

Merged into main with e36 on Nick's OK. The late-fix crawl (`MIRLT_LATE_CRAWL`) ships **off** by default until a real
three-robot home run shows it helps. It's the switch behind the `pair_hand` hand-move case falling from 4 of 8 seeds
to 3 of 8. Turn it on with `MIRLT_LATE_CRAWL=1`. The other two switches (`MIRLT_YIELD_NOW`, `MIRLT_YIELD_LOOP`) stay on.
