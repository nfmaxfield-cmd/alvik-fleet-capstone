# Coordinating three robots for continuous driving (analysis, 10 Dec)

Branch `coord` (2623524). Simulator only: 3 robots, 20 min per run, Pi timing ×50, firmware e29, 3 seeds per row, five
faults injected per run (slip, camera loss, bump, hand move, restart). Charts are in `docs/screenshots/2026-12-10/coord-*`.

## Premise
Nick dropped "free" movement as a goal on 10 Dec: continuous driving without falling off is the win, as fast as
accuracy allows. In the real e29 run of 10 Dec the robots drove 51 % of the time. Other robots caused none of the 256
failed curve searches; false camera objects caused 83 % and edges alone 16 %. Nick also asked for camera objects to be
checked by sight and touch instead of believed.

## Data

![Driving by strategy](../screenshots/2026-12-10/coord-driving-by-strategy.png)
*Share of robot-time driving for each coordination strategy, with and without the fixes and false objects (simulator,
3 seeds each; source: coord_bench.py).* False objects cut every strategy to about a quarter; with them gone and the
fixes on, the shared loop at 20 cm drives most.

| Condition | Strategy | Driving % (range) | Longest drive | Stops / robot-h | Falls (3 runs) | Rejoin median | Needed hands |
|---|---|---|---|---|---|---|---|
| Before, false objects kept out | any | 24–26 | 16–28 s | 492–525 | 0–1 | 36–80 s | 11–13 / 15 |
| Before, no false objects | menu (now) | 46.9 (44–49) | 38 s | 476 | 0 | 57 s | 0 / 15 |
| Fixes on | menu (now) | 45.7 (44–49) | 49 s | 362 | 1 | 31 s | 1 / 15 |
| Fixes on | spread | 52.9 (49–55) | 56 s | 350 | 1 | 18 s | 1 / 15 |
| Fixes on | lanes | 54.7 (51–61) | 61 s | 303 | 0 | 2 s | 3 / 15 |
| Fixes on | separate crossing paths | 32.7 (15–46) | 35 s | 300 | 0 | 15 s | 5 / 15 |
| **Fixes on** | **shared loop, 20 cm in** | **60.5 (50–67)** | **96 s** | **313** | **0** | **6 s** | **1 / 15** |

"Fixes" means:
- `MIRLT_FLOW_FIXES`: no "slows to 100 %" hold, a slowed robot still gets its next piece, "off plan" judged only
  across its path, creeps never end nearer an edge.
- `MIRLT_STALE_DOUBT=odo`: the late-fix doubt uses the measured drift of 0.07 cm per cm instead of 0.41–0.55.
- False camera objects only logged (e29c).

- **Every strategy still stops every 8–12 s.** 36–58 % of the stops are stand-then-creep, 11–24 % late-fix waits, and
  6–9 % booked pieces running out.
- **The shared loop** gives the longest drives and the fastest rejoin. Its robots are on the loop only 40–50 % of the
  time, though: a robot standing on the loop blocks the one behind it.
- **Edge inset sweep (16–32 cm):** 20 cm drove most with no falls. 24 and 28 cm each had one fall, apparently from a
  recovery move rather than the loop itself (not confirmed).
- **Phantom check (Nick's look-then-touch idea):**
  - On a board with only phantom objects, driving was unchanged within noise, and 65–70 % of phantoms were dismissed
    in 20 min (3.5–8 min each).
  - With 4 real objects added: 24 of 33 real objects confirmed, 2 wrongly dismissed, 26 phantoms falsely confirmed
    (18 of them within 10 cm of a real object).
  - Pi pass time at the 95th percentile rose from 0.9 s to 1.1–1.3 s.

<sub>Range: the lowest and highest of the 3 seeds.</sub>

## Conclusion (Claude's, from the simulator)
How the robots share space matters less than what stops each robot on its own. A fixed shared loop helps most because
it never points a robot at an edge or a dead end. 60 % driving is reached only on average, so it needs the robot-level
fixes plus fewer stand-then-creep and late-fix stops. The phantom check works in principle but is too slow and too
costly to switch on at home yet.

## Decision (Claude, under Nick's 10 Dec hand-over) and next build (e30)
- **The home default becomes the shared loop** at 20 cm, counter-clockwise, spacing by speed, with `MIRLT_FLOW_FIXES=1`
  and `MIRLT_STALE_DOUBT=odo`. The menu and every old behaviour stay behind their switches.
- **Phantom check:** finished but left off at home. At the school table it will be tried with a camera-side filter
  first.
- **e30 also takes on:**
  - book the next piece before a robot comes to a stand;
  - a way round a robot standing on the loop;
  - a stall within about 15 cm of a side (wheels turning, no camera motion) tracks back at once, before it hangs (run 2
    of 10 Dec);
  - settle the drift rate from the logs.

## Sweep 1: new tests that may now be needed
- A follower passing a stalled robot on the loop.
- A stall near a side tracks back before a hang.
- Drift rate from straight drives against the camera.
- The next piece really queued while a robot is slowed, with real firmware timing.
- The phantom check against real wood-grain objects and a 3 cm block.
- The cause of the falls in the 24 cm and 28 cm loop runs.

## Sweep 2: possible inaccuracies
- **Thin evidence:** the ×50 Pi factor comes from 2 seeds, and seeds vary ±8 points with 3 per row.
- **The simulated false objects never fade**, unlike the real ones (24 % here against 51 % in the real run).
- **Real objects are modelled crudely.**
- **Chosen numbers where a DOE should decide:**
  - loop inset 20 cm;
  - full speed at 85 % of the even gap;
  - pursuit piece 14 cm and look-ahead 16 cm;
  - the phantom check's look range of 32 cm, 3 clear readings, 5 cm tolerance and 4 cm/s touch speed.
- **Definitions (no DOE):** moving over 0.3 cm/s; a stop is 0.25 s or more; "needed hands" means not driving again
  within 2 min.
