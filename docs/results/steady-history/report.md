# Steady odometry error across every home run since 11 Nov (logs only, 10 Dec)

**Measured** = read from the logs. ***Claude's reading*** = my own conclusion. Scripts, JSON and charts in this folder
(commit b6ca40c); five pictures in `docs/screenshots/2026-12-10/`.

## Headline numbers

- "Our robots already had gyro 1.075 on them. The gyro's only off by about half a percent now, so that part's done."
- "The wheels read a bit short, somewhere between 1 and 4 percent. Two ways of measuring it don't agree yet, so the tape
  test decides."
- "The best we can hope for blind, 99 % of the time, is about 4 cm at 20 cm, 5 cm at 50 cm and 7 cm at 80 cm for Left
  and Right. Center's about 4, 8 and 9. That's the number to aim at."
- "Most of what's left is the camera, mainly the heading the robot starts with, not the wheels."
- "Center's curve problem in the sim is the estimator's, not Center's. With no errors put in, every robot comes out 4-5 %
  off."

## Premise

Nick, 9 Dec 14:18: "Let's get steady error as close to 0 as possible." Runs: 11 Nov 08:26 and 08:58, 13 Nov, 4 Dec
morning and night, 5 Dec 11:38, 5 Dec 4 h (the three 13 Nov 08:09/08:20/08:34 releases are aborted starts with no robot
logs). Method: e28's steady_baseline v2, per run, per 30-minute window and per half run. Wheel scales are in firmware
units (what `corr save wheel_scale` takes).

**Correction to the e28 report (measured):** the robots were never on "out of the box" values. param.csv shows all three
ran every run with **gyro_scale 1.075 and wheel_scale 0.979 in force** (checked: own heading = raw yaw x 1.075; own
distance = 0.979 x the library's wheel count).

## Data

**1. The values over time** (whole runs with at least 8 camera chains)

| | Left | Center | Right | In force |
|---|---|---|---|---|
| gyro_scale | 1.076-1.079 | 1.066-1.080 | 1.064-1.082 | 1.075 |
| wheel_scale, forward | 1.010-1.025 | 1.007-1.032 | 1.012-1.032 | 0.979 |
| Camera lag (s) | 0.05-0.27 | 0.08-0.20 | -0.04 to 0.23 | - |
| Curve length, camera's own fit | 1.009 x asked | 1.042 | 1.013 | - |
| Track width (cm) | 9.2-9.8 | 9.2-9.8 | 9.2-9.8 | 8.9 |

Left/right asymmetry under 1 % on every robot; backward wheel scale and gyro drift too noisy to use.

- **Stable:** gyro_scale (window-to-window and run-to-run differences no bigger than its error bars), track, asymmetry.
- **Varies:** camera lag (about 0.06-0.08 s per sqrt-hour in a run, about 0.1 s run to run); Center's wheel scale
  (0.4 % per sqrt-hour in a run, 0.9 % run to run). Left's and Right's run-to-run wheel spread is within their error bars.
- **Covariates** (54 windows; p = the chance of a slope this big from noise alone): gyro_scale rises 0.31 % per cm/s of
  driving speed (p = 0.001; the only result surviving correction for about 25 tests). Battery: nothing for wheel or gyro
  (p >= 0.35). Pi temperature: nothing (75-81 C range). e25 runs show 1.5 % lower wheel scale (p = 0.007, two runs only).
- **The camera lag does not explain the run-to-run wheel differences** (fixing the lag changes the spread by 0.1 % or less).

**2. Two measures of the wheel scale disagree.** The learner says the in-force 0.979 is 3-5 % low; the blind
dead-reckoning test's along-track error changes sign at roughly 0.99-1.005.

**3. Blind error, 99 % mark at 20 / 50 / 80 cm** (same starting points throughout; end sighting compared at the
measured lag)

| | Left | Center | Right |
|---|---|---|---|
| Out of the box (1.0 everywhere) | 6.7 / 9.5 / 12.8 | 7.7 / 12.6 / 17.7 | 6.4 / 9.9 / 17.6 |
| As the robots ran | 6.0 / 7.6 / 11.0 | 5.9 / 8.7 / 10.3 | 5.2 / 8.3 / 13.4 |
| + e28's learned wheel and gyro (from the other half) | 5.9 / 7.7 / 10.5 | 6.4 / 10.0 / 11.6 | 5.2 / 8.6 / 15.7 |
| + the camera lag known at the start | 5.8 / 6.6 / 8.4 | 6.3 / 9.5 / 11.9 | 4.7 / 6.3 / 8.3 |
| **Floor** (lowest line, end sighting's camera noise taken off) | **3.9 / 5.1 / 7.1** | **4.4 / 7.6 / 9.3** | **4.2 / 5.3 / 7.5** |

![floor](../../screenshots/2026-12-10/steady-history-chart-blind-error-floor.png)

Each robot's 99 % blind error by distance, as run and after each correction: the camera lag is the biggest step for
Left and Right.

- A standing robot jitters 0.33-0.41 cm per axis on camera; the two cameras disagree by 0.6-1.2 cm per axis.
- The learner's random odometry term is 0 in every run: the wheels' and gyro's own random error is below what the
  camera can see.
- At 60-80 cm, sideways error (2.2-3.2 cm RMS) beats along-track (1.6-2.1 cm): the floor is the starting heading,
  taken from 20 cm of camera track.
- The learned gyro drift makes the tails worse; e28 doesn't send it, which is right.

**4. Curve length (arc_d).** Real logs: Center's camera-fitted pieces run 4.2 % long, but with the in-force wheel
mismatch removed its own curve factor is 1.013 +- 0.010 (Left 0.982, Right 0.965): **Center has no curve bias of its
own.** Simulator, seed 1, with **no injected error**: arc_d ends +5.1 / +4.3 / +4.3 % off for all three robots, so **the
bias is the method's**; injected longer curves happened to cancel it for Left and Right.

## Conclusion

1. The steady error left on the robots is small: the gyro is within about 0.5 % of 1.075. What remains is the wheel
   scale (1-4 % low; the measures disagree) and **the camera's lag**, the biggest lever for Left and Right at 80 cm
   (10.5 -> 8.4 cm and 15.7 -> 8.3 cm).
2. ***Claude's reading:*** the floor is the camera (the position and heading a robot starts blind with), not the odometry.
3. Process noise derived from the data: wheel_scale 0.004 per sqrt-hour in a run (learner has 0.002), plus 0.009 at
   each start for Center (0.001 Left and Right); camera lag 0.07 s per sqrt-hour (learner 0.02), 0.1 s at each start;
   gyro_scale no change found (0.003 is a fine ceiling); don't learn or use gyro drift. ***Claude's reading:*** Q should
   accrue over run hours, not calendar hours.
4. ***Claude's reading:*** the arc_d fix: measure a whole curve move with wheel count x learned wheel scale; store the
   curve factor relative to the learned wheel scale (else loading a new wheel_scale double-corrects); feed the camera's
   circle-fit length in as a second measurement; in the simulator gate, take each piece's true length from the
   simulator and require the no-injection case within +-1 %.

## What's next

1. Tape / UMBmark test to settle the wheel scale before e28 loads around 1.01-1.02.
2. Use the learned camera lag when timing fixes on the Pi.
3. Rebuild the arc_d estimator (conclusion 4).
4. Make gyro_scale depend on turn rate, or check it on the bench at two speeds.

## Sweep 1: new tests that may now be needed

- Simulator: arc_d with no injected error, seeds 1-3; pass within +-1 %.
- Bench: gyro_scale at slow and fast turn rates.
- Tape / UMBmark: forward wheel_scale against both measures.
- Logs: start-heading error against the length of camera track it's fitted on (does 40 cm cut the floor?).
- Pass the robots' in-force values to the audit's new `commands()`; without them it compares against firmware defaults (1.0).
- Re-run the gate case with MIRLT_CURVE_LIVE=0 so the switch really reaches the run.

## Sweep 2: possible inaccuracies

- Hang and hand-move windows taken from the reports by hand; contact moments left out +-3 s.
- Few legs on 13 Nov and the 4 Dec morning; the floor pools only 5 / 4 / 3 runs.
- Dropout samples overlap; the 99 % marks rest on 700-2,200 starts per robot.
- The floor's camera correction uses one camera's sd from the two-camera disagreement (an approximation).
- Chosen numbers (DOE: no, they shape the measurement): 30-minute window, 8-leg minimum, 3 s standing stretch, +-3 s
  contact margin.
- The e25 wheel effect rests on two runs; the night's 1.6 cm/s median speed looks low and is unchecked; piece matching
  may clip pieces in the 5 Dec 4 h run; simulator variants ran once, seed 1.

## Questions for Nick

**Substantive**
1. Load the learned wheel scale now, or wait for the tape test? (Recommended: wait; the two measures disagree.)
2. Should the Pi apply the learned camera lag to fix timing? It's the biggest single gain for Left and Right.
3. Go ahead with the arc_d redesign?
4. Make gyro_scale depend on speed?

**Other**
5. Did anything about the camera or Pi change between the 4 Dec night (lag 0.27 s) and the 5 Dec 4-hour run (0.05 s)?
6. Who set 1.075 / 0.979 on the robots, and from which calibration (probably the 5 Nov school calibration)?
