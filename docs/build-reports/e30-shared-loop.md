# Build e30: shared loop by default, fewer stands, the near-side stall

Merged to main as 82135ab. Simulator and logs only. No firmware change.

## Premise
The coordination analysis ([coord-analysis.md](coord-analysis.md)) made the shared loop the home default. Every
strategy still stopped every 8–12 s, though, and reached 60 % driving only on average. In real run 2 of 10 Dec,
Center got stuck and then hung at the right side for minutes. And the drift between camera fixes was unsettled:
0.07 cm per cm (the old record) against 0.41–0.55 (what the late-fix rule used).

## Data

![Driving and pass time per seed](../screenshots/2026-12-10/e30-driving-and-pass-time-per-seed.png)
*Driving share and planner pass time per seed for main, the coordination decision alone, and e30 (simulator, 3 robots,
20 min, faults and 46 false camera objects on, Pi ×50; source: coord_bench.py).* e30 drives 68–72 % on seeds 1–4
against main's 42–49 %, with every pass's 95th percentile under 0.6 s.

| Gate (seeds 1–4) | main's defaults | Loop decision alone | **e30** |
|---|---|---|---|
| Driving ≥ 60 % on every seed | FAIL: 42–49 % | FAIL: 48–61 % | **PASS: 68.5–72.2 %** |
| Slowest robot's driving | 37–48 % | 37–59 % | 60–65 % |
| Falls | 0 | 0 | **0** |
| Longest unbroken drive | 21–34 s | 46–73 s | 72–135 s |
| Stops per robot-hour | 452–505 | 303–356 | **235–247** |
| Pass 95th percentile ≤ 1.0 s | 0.73–0.97 s | 0.68–0.87 s | **0.49–0.58 s** |
| Rejoin without hands within 2 min | FAIL (bump 162 s) | pass | **FAIL on seed 4** (restart 135 s); the rest 0–24 s |

On extra seeds 5–8, driving was 73 / 74 / **55** / 67 %. On seed 7 the pass time was 1.04 s and a camera-loss rejoin
took 166 s.

![Stops by cause](../screenshots/2026-12-10/e30-stops-by-cause.png)
*Stops per robot-hour by the reason the planner gave (seeds 1–4; source: coord_bench.py).* Creeps after a stand drop
from about 290 an hour to 38; late-fix waits are now the largest cause.

![Drift between fixes](../screenshots/2026-12-10/e30-drift-between-fixes.png)
*How far the robots' own position drifts from the camera's, by distance driven since the last picture (real home runs
of 10 Dec on e29; source: tools/analysis/drift_rate.py).* The error grows about 0.11 cm per cm driven, close to the old
0.07 and far from 0.41–0.55.

- **Drift:** 1.66 cm + **0.113 cm per cm** (53,520 windows; 95 % range on the slope 0.109–0.117). The 0.41–0.55 came
  from dividing the camera's own noise by a few centimetres of driving.
- **Run 2's stall** was about 31 cm from every side, with the front sensor reading 11–14 cm, so something was in front
  of Center. Its later hang at the right side failed because the edge guard's 6.4 cm escape was used up by wheels
  spinning in place.
- **Tests:** 1,488 passed and 4 failed under load. All 4 pass alone. Three are known load-flaky; one is new to that
  list.

<sub>95th percentile: 95 % of values are smaller. Slope range: from resampling the windows 200 times.</sub>

## Conclusion (Claude's, from the simulator and logs)
The loop works only together with the stand fixes. Most standing had been a robot idle while its next-piece search was
paused, after which a creep threw that search away. Removing that took driving from 48–61 % to 68–72 %. The drift is
settled at 0.113 cm per cm. The passing lanes did not raise robots' time actually on the loop, which is still
40–50 %.

## What changed (each behind a switch in the Safety group)
- **New defaults:** `MIRLT_COORD=train`, `MIRLT_FLOW_FIXES=1`, `MIRLT_STALE_DOUBT=odo`. These are not set per site, so
  they also apply at school until changed.
- **`MIRLT_TRAIN_LANES`:** inner lanes 6, 12 and 18 cm further in, then a safe 6 cm crawl.
- **`MIRLT_TRAIN_PURSUIT`:** a paused search is never interrupted by a creep, and a robot that stood too long crawls
  back onto the loop.
- **Drift:** 0.113 cm per cm, measured by `drift_rate.py`.
- **`MIRLT_SIDE_STALL`:**
  - A stall (wheels moving while the camera sees under 1 cm in 3 s) within 15 cm of a side backs out at once.
  - A repeated stall with the front sensor reading under 20 cm becomes a keep-out.
  - A failed low-end drive leads to a pivot next round.
  - The escape past the edge guard grows by 4.75 cm per failed round, up to 16 cm.
- **Speed:** steady_fix finds its rows by bisection.
- **Bench:** coord_bench uses the e25 hang model.

## What's next
1. Real runs at home: 20 min; then, if there are no falls and driving is at least 60 %, 45 min; then the 4-hour
   proof.
2. Late-fix waits: check the simulator's 2.5–3.5 s fix lag against the real one.
3. Seed 7's slow passes, from lost robots and identity work.
4. The restart rejoin (135 s on seed 4).

## Sweep 1: new tests that may now be needed
- The passing lanes on the real board, with a robot standing on the loop.
- `drift_rate.py` again after any firmware or calibration change.
- A real stall against an object, checking the front-sensor keep-out.
- A tilt bench test for the longer escape (tail 1, 2 and 4 cm over).
- Real fix lag against the simulator's.
- A near-side stall case that triggers on every seed (the current one triggers 1 time in 4).
- Whether the newly load-flaky e19 test is only load-flaky.

## Sweep 2: possible inaccuracies
- **Thin, noisy evidence:** the simulator varies ±8 points for the same seed, and there are only 4 gate seeds.
- **The ×50 factor** comes from one refit.
- **The hang model changed** mid-build, from e08 to e25.
- **The stubborn-hang case** was built to need a pivot.
- **The drift time shift** was searched for rather than read from the clocks.
- **Chosen numbers where a DOE should decide:** lanes 6/12/18 cm with the 20 cm inset, the 16 cm escape cap, and the
  15 cm side-stall band.
- **Definitions (no DOE):** a 6 cm crawl at 3 cm/s, 3 cm of wheel travel counting as a stall, the 20 cm front reading,
  and the 10 cm same-spot distance with its 2-minute memory.
