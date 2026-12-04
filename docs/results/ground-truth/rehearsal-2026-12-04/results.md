# Ground truth by tape measure: results

**PRACTICE DATA: simulated robots and a simulated tape measure. Not a result.**

Sessions: `t100`, `umb3`, `umbw`. Analysis gt_analyze-2026-12-04a, arithmetic gt_math-2026-12-04a.
29 runs measured, 0 did not count.

## Premise

The instructor asked for ground truth that the cameras did not measure. A tape measure is that: Nick measured where each robot stopped; nothing below uses a camera to get a tape number. The camera's own reading of the same runs is shown beside it where pictures were saved.

## Data

### 100 cm straight drive

| Robot | Drive | Runs | Tape, cm (mean ± SD) | Robot's odometry, cm | Camera, cm | Odometry vs tape | Camera vs tape | Odometry vs camera |
|---|---|---|---|---|---|---|---|---|
| Left | gyro-held | 5 | 99.10 ± 0.06 | 100.01 ± 0.02 | 98.52 ± 0.09 (5 runs) | +0.92 % | -0.59 % | +1.52 % |

<sub>SD (standard deviation): how much the runs differ from one another; about two thirds of runs fall within one SD of the mean. "Odometry vs tape +1 %" means the robot believed it drove 1 % further than it did.</sub>

![100 cm runs by tape, odometry and camera](tape100_runs.png)

Each run's distance by the tape measure, by the robot's own wheel count and, where pictures were saved, by the camera; the dashed line is the 100 cm asked for.

### UMBmark squares

| Robot | Turns | Runs cw / ccw | Centre cw (x, y) cm | Centre ccw (x, y) cm | E_max,syst cm | Spread cm | alpha deg | beta deg | E_b | E_d |
|---|---|---|---|---|---|---|---|---|---|---|
| Center | gyro | 3 / 3 | +0.60, +0.79 | +0.48, -0.32 | 0.99 | 0.31 | -0.39 (y: -0.40) | -0.04 (y: -0.17) | 0.9957 | 0.9998 |
| Center | wheel-only | 3 / 3 | -7.32, -10.65 | -5.47, +6.57 | 12.92 | 1.70 | +4.58 (y: +6.17) | +0.66 (y: +1.46) | 1.0536 | 1.0026 |
| Left | gyro | 3 / 3 | -0.30, -0.33 | +0.01, -0.07 | 0.45 | 0.18 | +0.10 (y: +0.09) | +0.11 (y: +0.14) | 1.0012 | 1.0004 |
| Right | gyro | 3 / 3 | -1.34, -1.07 | -0.04, -0.10 | 1.71 | 0.28 | +0.49 (y: +0.35) | +0.46 (y: +0.42) | 1.0055 | 1.0018 |

<sub>x = ahead of the start, y = to its left, in cm; each point is the tape's position minus the robot's own end pose. **Centre** (centre of gravity): the average end point of the runs driven one way. **E_max,syst**: the larger of the two centres' distances from zero, Borenstein's one-number measure of repeatable (systematic) error. **Spread**: the furthest any one run lies from its centre, the non-repeatable part. **alpha**: the heading error made at every corner (positive = it turns too little); **beta**: the heading picked up along every side (positive = it bends left); each is worked out from the x values and again from the y values (in brackets), and the two should agree. **E_b** = real / nominal wheelbase = 90 / (90 - alpha); **E_d** = right / left wheel diameter. With gyro turns E_b and E_d are not wheel numbers: see the next table.</sub>

With the turns made on the gyro, the same two numbers read as gyro errors:

| Robot | gyro_scale now | Real turn per 90 deg asked | gyro_scale the tape suggests | Drift along the sides, deg/s | Centres resolved? |
|---|---|---|---|---|---|
| Center | 1.000 | 90.39 deg | 1.0043 | -0.006 | yes |
| Left | 1.000 | 89.90 deg | 0.9988 | +0.016 | yes |
| Right | 1.000 | 89.51 deg | 0.9945 | +0.063 | yes |

<sub>Standard error: the spread of the runs divided by the square root of how many there were; a centre less than two standard errors from zero could be chance.</sub>

With wheel-only turns (Borenstein's own conditions) they are wheel numbers:

| Robot | Real wheelbase, cm (nominal 8.9) | Right / left wheel diameter | Centres resolved? |
|---|---|---|---|
| Center | 9.38 | 1.0026 | yes |

![UMBmark end-point clusters](umbmark_clusters.png)

Each dot is one square: how far from its own belief the tape found the robot; the two colours are the two directions and the crosses their averages.

Camera column: no pictures saved.

## Conclusion

_Worked out by the analysis program from the numbers above (its reading, not yet the team's)._

- **Left, 100 cm:** the tape says 99.1 cm; the robot's odometry says 100.0 cm (+0.9 %); the camera says 98.5 cm (-0.6 %). Of the wheel-against-camera difference (+1.5 %), the tape puts +0.9 % on the wheels and -0.6 % on the camera. A wheel_scale of 0.9909 (now 1.000) would make its odometry agree with the tape.
- **Center, squares on the gyro:** repeatable error E_max,syst 1.0 cm after a 40 cm square. It turns 90.4 deg for every 90 asked (gyro scale), and picks up -0.04 deg along each side (drift). 
- **Center, squares on the wheels alone:** E_max,syst 12.9 cm; wheelbase 9.38 cm against 8.9 nominal (E_b 1.0536); right wheel 1.0026 x the left (E_d). 
- **Left, squares on the gyro:** repeatable error E_max,syst 0.4 cm after a 40 cm square. It turns 89.9 deg for every 90 asked (gyro scale), and picks up +0.11 deg along each side (drift). 
- **Right, squares on the gyro:** repeatable error E_max,syst 1.7 cm after a 40 cm square. It turns 89.5 deg for every 90 asked (gyro scale), and picks up +0.46 deg along each side (drift). 

## What's next

- Nick and the team read the numbers above and decide whether any correction (wheel_scale, gyro_scale) is saved on a robot; nothing was changed on the robots by this test.
- A correction that is saved is checked by repeating the same runs: E_max,syst should fall.

## Sweep 1: new tests that may now be needed

- The same squares after any saved correction (the before / after is Borenstein's proof that it worked).
- Wheel-only squares on the robots that only ran gyro squares, if their wheel numbers matter for the report.
- The 100 cm drive at 5 and 13 cm/s if wheel error against speed is wanted by tape (a designed experiment).
- The same tests on the school table (another surface: tyre slip differs).

## Sweep 2: possible inaccuracies in what this relied on

- **The tape readings** are to about 1 mm by hand; three readings give the pose. A robot that was not flat against the tape at the start shifts every reading of that run (the start heading does not change a square's return position, the start position does, one for one).
- **Body size 9.5 x 9.5 cm** (assumed from the fleet's maps, not re-measured): it enters the heading (corner difference / width) and the few-mm step from the corner to the robot's middle. Next step if wrong: measure the body, rerun this analysis with the right numbers (the typed readings are kept).
- **The robot's middle is taken as the mid-point between its wheels** (assumed). If the axle sits ahead or behind, a turned robot's middle shifts by that offset x the sine of its turn.
- **Nominal wheelbase 8.9 cm** (data sheet). E_b is a ratio and does not depend on it; E_d does, weakly.
- **alpha and beta assume small angles and only two error sources.** When the x and y versions differ by more than their scatter, something else is acting (slip at the corners, a caster effect, the surface).
- **Gyro squares do not show wheel errors**: the heading is held on the gyro along every side, so unequal wheels are steered out. Their beta is gyro drift (deg/s x the time per side), not E_d.
- **That the library's rotate() uses the wheels alone** is our reading of the library; the TURN records' own wheel-counted and gyro-counted angles are both saved, so it can be checked from the data.
- **The camera column** uses the run's first and last still pictures and the overhead calibration at the robot's top (3.7 cm); the median of the run's pictures is taken as the empty board. It is a rough reading, not the fleet's tracker.
- **Chosen numbers** (each with whether a designed experiment should set it): square side rounded down to 5 cm (DOE no: bounded by the board and the clearance rule); speed 10 cm/s (DOE yes if error against speed is wanted); 3 runs each way (DOE no: the standard error above says when more are needed); 2 pictures a second, 1 s / 1.5 s standing (DOE no).

