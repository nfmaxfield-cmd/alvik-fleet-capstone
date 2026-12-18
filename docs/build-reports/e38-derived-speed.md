# e38: the drive speed as a data decision

Build of 17 Dec 2026, branch `e38`. Offline only: logs, simulator, pytest. Nothing here has met a real table.

## Premise
Visit points drove at a typed speed. On 16 Dec the tours were typed at 15 cm/s and stopped 4.1 cm from their points
at the median and 5.8 cm at the 95th percentile*. Nick, 17 Dec: "The speed should be a data decision, not arbitrary."
The target is requirement R1: median within 2 cm and 95th percentile within 3 cm of the commanded point.

<sub>*95th percentile: 95 of every 100 stops were closer than this.</sub>

## Data

**1. The wheels can't do 15 cm/s.** The firmware clamps each wheel at 70 rpm (`pose.h` `setDrive`): 12.46 cm/s on
34 mm wheels. In run 192439 of 16 Dec (typed 15), the raw odometry shows 11.1 cm/s at the median while driving and
12.1 cm/s at the 90th percentile.

**2. Most of the 16 Dec miss is a steady offset.** Take off each robot's usual offset at each point, found from its
other stops there. The same 112 stops then sit at 0.4 cm at the median and 2.0 cm at the 95th percentile.

![16 Dec stops](../screenshots/2026-12-17/e38-real-16dec-stops-raw-vs-offset-removed.png)

Each line shows what share of the 16 Dec stops (robots' camera positions after the wheels stopped) ended within a
given distance of their point; taking off the usual offset moves almost all of them inside R1.

**3. Calibration legs don't show the mission's miss.** The 5 Nov school calibration measured 0.3 cm of overrun at
5 cm/s and 0.5 cm at 10 cm/s. Mission stops missed by 1.1–4.1 cm at the median (9 Nov, 30 Nov, 16 Dec).

**4. Simulator ladder** (school table, one robot, two ladder runs pooled, 96 stops):

| Speed | Stops | Lead | Median | 95th | Median bound† | 95th bound† | R1 |
|---|---|---|---|---|---|---|---|
| 5 cm/s | 38 | 1.02 cm | 0.24 | 0.50 | 0.27 | 0.73 | met |
| 7.5 cm/s | 18 | 1.21 cm | 0.40 | 0.77 | 0.46 | 1.40 | met |
| 10 cm/s | 20 | 1.36 cm | 0.34 | 0.64 | 0.52 | 1.51 | met |
| 12 cm/s | 20 | 1.14 cm | 0.29 | 0.93 | 0.59 | 1.81 | met |

<sub>†Bound: the value the true median or 95th percentile is below, with 95 % confidence. Fewer stops give a wider
bound.</sub>

- After the first ladder run alone, there were 8 stops at 12 cm/s. The 95th-percentile bound at 12 cm/s was 5.59 cm,
  so the derived speed was 10 cm/s.
- With 20 stops, that bound fell to 1.81 cm and the derived speed rose to 12 cm/s.
- In the first ladder run, 17 legs ended at P02, beside a keep-out. Those legs were finished at 5 cm/s whatever their
  level.

![Ladder record](../screenshots/2026-12-17/e38-sim-ladder-stop-error-by-speed.png)

Each dot is one simulated stop's distance from its point after the lead correction; the two lines are the upper
bounds, which must stay under R1's limits.

**5. Simulator tour, before and after** (same 20 stops, same seed):

| Tour | Median miss | 95th percentile | Time, first to last stop | R1 |
|---|---|---|---|---|
| Typed 15 cm/s, two-speed stop lead (before) | 2.8 cm | 3.0 cm | 241.5 s | not met |
| Derived 12 cm/s, ladder's measured lead (e38) | 0.35 cm | 0.82 cm | 245.9 s | met |

In the typed tour, most of the miss was sideways (2.4–2.9 cm).

![Before and after](../screenshots/2026-12-17/e38-sim-tour-typed15-vs-derived.png)

Each line shows what share of a simulated tour's stops ended within a given distance of their point; the
derived-speed tour is inside R1 and takes the same time.

**Tests:**
- `tools/fleet/tests/test_e38_derived_speed.py`: 18 tests, all pass. They fail on main, which has no `speed_ladder.py`.
- 13 existing test files that touch the changed code pass.
  - One e23 test failed once while a simulator run held its port; it passed when rerun alone.
  - `test_e11_school_fixes.py` was edited: the Start screen's speed default is now 0, meaning "from the data",
    instead of 10.
- The full fleet suite was not run.

## Conclusion
These are the build's own conclusions, not the team's.

- **Typing 15 cm/s bought no speed.** The robots drove about 11–12.5 cm/s. In the simulator, the typed-15 tour took the
  same time as the 12 cm/s tour and stopped worse.
- **R1 looks reachable near the top speed on the real table,** once the lead is measured at the speed actually driven.
  This rests on data item 2, which is optimistic (see Sweep 2).
- **The ladder has to be driven the way missions drive.** That's why it's a Visit points tour, not a `calib_run.py`
  phase, which departs from the brief.

What was built:

- **Record.** Every stop at a point is logged with:
  - its arrival speed;
  - its miss along and across the approach;
  - the lead it was sent with;
  - the picture age.

  Each finished Visit points run adds its stops to `speed_ladder.json`, keyed by the robot's WiFi name, beside
  `stop_leads.json`. Picture age and the camera guard's measured limit are kept per site.
- **Ladder.** `mission_run.py --speed-ladder N`, or `./run-fleet-pi.sh speed-ladder P11,P13,P18 [N] [dry]`.
  - Each leg is driven at 5, 7.5, 10 or 12 cm/s, in random blocks.
  - Points inside the edge rule's room are left out.
  - The plan says which arrival speeds it will really measure.
- **Derived speed.** Per robot, the fastest speed whose bounds meet R1, interpolated between levels to 0.5 cm/s.
  - It's never over the camera guard's limit or the firmware's ceiling.
  - The existing slow-end rule still finishes legs near edges at 5 cm/s.
  - The reason is said in the terminal, written to `speed_choice.json`, and shown in Mission Control's run bar.
- **Fallbacks.**
  - With no ladder stops, a robot drives at the fastest speed its lead was calibrated at, and says so.
  - A typed speed is used as typed, with a warning when it breaks R1 or is faster than the wheels can go.
- **Lead.** A lead measured by the ladder is used without the old 1.5 cm cap.
- **Switches** (safety group):
  - `MIRLT_VISIT_SPEED` (derived / ladder / typed; typed is the old way);
  - `MIRLT_STOP_APPROACH_LOG`.
- **Simulator.** `--stop-coast NAME=TAU,CV` gives each robot's brake its own run-down time.
- **Start screen.** Speed 0 means "from each robot's measured stops".

**How many stops per level:**
- 59 stops give a 95th-percentile bound that assumes nothing about the scatter's shape (0.95^59 ≤ 0.05).
- With fewer stops, the bound comes from a fitted lognormal shape and widens as the count falls.
- Stops pool across runs.

## What's next
1. Update the school Pi and run the ladder on the school table.
2. Set the saved Start-screen speed on the school Pi to 0. A saved 10 or 15 stays a typed override.
3. Give the home site typed points, so Visit points and the ladder can run there. There's no home-board gate for that
   reason.
4. Decide whether a speed typed above 12.46 cm/s should be refused or held to the ceiling. Today it only gets a warning.

## Sweep 1: new tests that may now be needed
- A real ladder run per robot, then a tour at the derived speed, checked against R1.
- Two robots in one ladder run: per-robot speeds alongside the mirror sync and the 8 cm net.
- A simulated robot that fails R1 at the top level, end to end. Unit tests cover this; the gates don't.
- `./run-fleet-pi.sh speed-ladder` and its `show` on a real Pi. Only a syntax check was done.
- The camera-guard cap with real picture ages: 0.25–0.5 s, against the simulator's 0.03 s.
- Whether the simulator clamps wheels at 70 rpm the way the firmware does.
- A Mission Control page test for the speed line and the 0 field. No page screenshot was taken.

## Sweep 2: possible inaccuracies
- **Data item 2 is optimistic.** A per-point offset also absorbs camera bias at that point; a per-speed lead won't.
- **The 12.46 cm/s ceiling** was checked against one 16 Dec run only.
- **The simulator's stop model** (0.25 s run-down, ±30 %) is [chosen], not measured, and its lead barely grows with
  speed. A DOE isn't useful here; the real ladder replaces it.
- **The lognormal shape** used under 59 stops is an assumption, and it gets very wide under about 15 stops.
- **Between levels,** the bounds are joined by straight lines.
- **The record is keyed by robot, not by robot and site,** so a school record would be used at home.
- **The ladder's edge filter** knows edges but not keep-outs. The plan check catches keep-outs after planning.
- **Gate tour times** come from one seed each.

**Chosen numbers, and whether a DOE should set each:**

| Number | Value | DOE? |
|---|---|---|
| Ladder levels | 5 / 7.5 / 10 / 12 cm/s | This is the designed experiment. A level at 11 cm/s may be worth adding. |
| Confidence | 95 % | No; a convention. |
| Minimum leg length | 25 cm | Yes: leg length (15 / 25 / 50 cm) as a second factor. |
| Ladder dwell | 2 s | No. |
| Stops per level | at least 5; newest 400 kept | No. |
| Offset chart | points with fewer than 4 stops left out | No. |
