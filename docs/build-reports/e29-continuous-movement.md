# Build e29: keep the robots driving when the planner is slow

Branch e29 (b430732), merged to main by fast-forward on 10 Dec. Simulator and logs only.

## Premise
On 10 Dec the robots stood 81 % of the time and stopped after every move. The planner's pass (read the robots' lines
and the camera fixes, then plan) had a median of 6.9 s with three robots. The moves booked ahead ran out before the
next pass, so the robots stopped. Knock-on effects: 55 watchdog cuts, 52–75 % of fixes refused as too old, and 124
false "did not move in 0.00 s" verdicts.

## Data

![Planner pass length, before and after e29](../screenshots/2026-12-10/e29-pass-time-cdf.png)
*How long each planner pass would take on the Pi (simulator, 3 robots, 10 min, seed 4, scaled ×31.4 to the Pi; source:
`e29_pass_bench.py`).* Half of main's passes take over 1 s; 99 % of e29's are under 1 s.

![Share of time driving](../screenshots/2026-12-10/e29-driving-over-time.png)
*Share of robot-time spent driving in each 10 s (same set-up and source).* Main drives 22 % of the time and e29 66 %,
though e29 still has dips.

**Pass-time gate** (3 robots, 10 simulated minutes, seed 4, scaled to the Pi): main **fails** with a median of 1.15 s
(3.54 s time-weighted); e29 **passes** with 0.04 s (0.41 s time-weighted).

**Simulator, 10 minutes, 3 robots:**

| | main, seeds 1–3 | e29, seeds 1–3 | e29, seed 4 (gate) |
|---|---|---|---|
| Time driving | 27.7 / 16.6 / 11.0 % | 58.5 / 59.8 / 62.9 % | 66.3 % |
| Pass time, 95th percentile | 2.6–6.2 s | 0.53–0.59 s | 0.52 s |
| Watchdog cuts | 12 / 5 / 13 | 0 | 0 |
| Fixes refused | 86–93 % | 17–22 % | 19 % |
| False "0.00 s" verdicts | 6 / 16 / 11 | 0–2 | 0 |

There were no falls or contacts. With e29's code on the old firmware, driving was 55.8 % (seed 1).

**Scale to the Pi: ×31.35, derived.** On 10 Dec the Pi spent 3.11 ms on each robot line the planner read in its pass;
this container spends 0.099 ms on the same lines through the same code. At ×31, main's simulated numbers look like the
real run (22 % driving, watchdog cuts, ~86 % of fixes refused). At ×3.8 or ×10, main passes the gate.

<sub>Time-weighted median: the pass length that half the run's time is spent inside. 95th percentile: 95 % of passes
are shorter than this.</sub>

## What changed (old behaviour kept behind a switch for each)
1. **Speed** (`MIRLT_PASS_FAST`, `MIRLT_RAW_BATCH`, `MIRLT_CURVE_BUDGET`):
   - one filter update per robot per pass instead of one per line;
   - closed-form maths and running minima and medians;
   - scipy loaded at start-up;
   - curve searches pause after 0.3 s of Pi time and resume in the next pass.
2. **Clock** (`MIRLT_PASS_CLOCK`): each robot line is handled at the time it arrived, and a step is timed by the
   robot's own clock. A slow pass can no longer produce a "0.00 s" verdict.
3. **Continuous motion** (`MIRLT_HORIZON`):
   - The horizon is 2 × the 95th-percentile pass + the 90th-percentile search time + 0.3 s, between 3 s and 12 s.
   - The link process sends heartbeats over the whole horizon.
   - Firmware **2026-12-10e29** slows to 2 cm/s along the same curve at the end of the booked moves instead of
     braking. The coast lasts 0.8–3 s, set by the Pi.
   - A robot only counts as lost once it has gone without a fix for longer than a slow pass.
4. **Heading near a side** (`MIRLT_SIDE_HEADING`, `MIRLT_CREEP_TRACK`):
   - A trusted camera heading more than 30° off resets the heading.
   - An edge-guard trip with the heading pointing away from the side is evidence the heading is wrong.
   - Creeps near a side reverse along the camera's track. They never end nearer a side, and are refused after a hand
     move or when the robot's doubt reaches the side (the e28-item8 finding).
5. **Failed curve searches** (`MIRLT_CURVE_WHY`): every failure is logged in `curve_search.csv` with what was tried and
   why it was refused. After two failures in a row, the robot's pose is re-measured, but only when the camera and the
   robot's own pose really disagree.

**Tests:** full suite 1,453 passed, 1 load-sensitive failure (passes alone, 3 of 3), 18 new tests in `test_e29.py`.

## Conclusion (Claude's own, from the simulator)
The stop-go was the Pi's pass time, and the fix works in the simulator: driving roughly tripled to ~60 %, watchdog cuts
fell to 0 and fix refusals to ~20 %. The target of 60 % driving is met on average, not on every seed. The main open
question is whether the ×31 scale still holds on the Pi with the new code.

## What's next
1. A short home run (about 20 min). Compare the real pass time with the predicted ~0.4 s, and read
   `curve_search.csv`.
2. If driving is still under 60 %: pre-screen the curve candidates against the edge rule all at once.
3. Then the 4-hour proof run.

## Sweep 1: new tests that may now be needed
- Refit the ×31 factor from the next real run's pass profile and compare it with the bench's prediction.
- A bench check of the coast slow-down on a real robot.
- A track creep after a slip.
- A heading reset where the camera's own heading is wrong.
- Two robots searching near one edge at the same time.
- Make `test_restart_heading_is_checked_before_it_wanders` robust to machine load.

## Sweep 2: possible inaccuracies
- **The ×31.35 factor** assumes the cost per line doesn't depend on backlog, and folds in the Pi's other threads. The
  next real run tests it; a DOE isn't the right tool.
- **The simulator varies about ±3 points of driving** between runs.
- **Chosen numbers where a DOE should decide:** search budget 0.3 s, horizon multiplier 2, longest coast 3 s,
  heading-reset 30°, the gate's 1.0 s.
- **Chosen numbers where a DOE isn't needed:**
  - 12 s horizon cap;
  - 0.25 s merge span;
  - 10° camera-heading trust;
  - 3 s between heading resets;
  - 10 s creep window;
  - resume radius 3 cm / 15°;
  - re-measure after 2 failures.
- **Approximation:** the merged filter update is a little less confident than a per-line update would be.
- **"Driving"** in the simulator means moving faster than 0.3 cm/s.
