# Ground truth by tape measure: method, results table, analysis

**Status (4 Dec 2026): built and rehearsed in the simulator; not yet run on the robots.** Nick runs it at home on
Sat 5 Dec (`docs/how-to/ground-truth-umbmark.md`). The tables below are blank until then; `results.md` from the session
drops into them. Written for Report 12.

## Premise

The instructor asked, four times, for ground truth that is independent of the cameras. Everything the project has
measured about the robots' accuracy so far used the overhead camera as the reference, including the roughly 4 %
difference between distance by the wheels and distance by the camera, which the camera cannot settle about itself.
A tape measure can. Two tests:

1. **100 cm straight drive.** One robot drives 100 cm five times; the distance is measured by tape and compared with
   the robot's own odometry and with the camera. This says how much of the wheel-against-camera difference belongs
   to the wheels and how much to the camera.
2. **UMBmark** (Borenstein and Feng, 1996). Each robot drives a square clockwise and counter-clockwise; where it stops
   is measured by tape. The two clusters of end points separate the error made at every corner from the error made
   along every side.

## Method

### The board and the paths

The home board is 4 x 4 ft (122 cm) of plywood on the floor; an edge is a step down. Borenstein used a 4 m square.

- **Square side 40 cm.** Derived, not picked: the largest side (in 5 cm steps) for which the robot's middle stays
  clear of every edge by its half diagonal (6.7 cm) + its measured stopping distance at 10 cm/s (2.0 cm, 95th
  percentile of 2,176 drives) + the measured drift of a robot driving without the camera (2 cm + 0.07 cm per cm
  driven, here 120 cm): 19.1 cm needed, 21 cm available. A 45 cm square would leave 16 cm. `gt_math.square_side_cm()`.
- **One start mark for both directions**, at the middle of the board's width: the clockwise square lies to the
  robot's right, the counter-clockwise one to its left. The robot is placed the same way every time, so a wrong
  placement cannot send it at an edge, and no path crosses the tape (tape under the front line sensors can read as an
  edge).
- **The 100 cm drive runs along the board's diagonal**: parallel to an edge it would start and end 11 cm from one;
  on the diagonal both ends are 25.6 cm from the nearest edges (17.7 cm needed).
- Speed 10 cm/s. Directions alternate (left, right, left, ...), so battery sag and warming do not fall on one
  direction.

### What Nick measures

The start mark is a strip of masking tape with two pen marks 9.5 cm apart. The robot stands with its back against the
tape's edge and its back corners on the pen marks. After a square, three tape readings to 1 mm:

1. left back corner, distance in front of the tape's edge;
2. right back corner, distance in front of the tape's edge;
3. left back corner, distance to the right of its pen mark, along the tape.

Readings 1 and 2 give how far forward it is and, from their difference over the robot's width, its heading; reading 3
gives sideways. The program converts them to the position of the robot's middle (`gt_math.pose_from_corners()`).
After the 100 cm drive: two readings, each pen mark straight to the same back corner; their mean is the distance,
their difference the heading.

### How the robots drive, and what that does to UMBmark

Firmware 2026-11-05d (not reflashed); only its commands are used.

| Mode | Sides | Corners | What the result means |
|---|---|---|---|
| **gyro** (default; how the fleet drives) | step follower: distance from the wheels, heading held on the gyro | on the gyro | The fleet's real dead-reckoning error after a square. A corner error is **gyro scale**, not wheelbase. Unequal wheels are steered out by the gyro and do not show; an error along the sides is **gyro drift**. |
| **wheels** (optional; Borenstein's conditions) | the library's `move()`, closed on the wheel encoders | the library's `rotate()`, closed on the wheel encoders | Classical UMBmark: corner error = **wheelbase** (E_b), side error = **unequal wheel diameters** (E_d). |

Neither square test sees a wheel-size error common to both wheels (a too-long square still closes): that is what the
100 cm drive measures.

### The arithmetic

For each run, epsilon = (where the tape found the robot) - (where the robot's own odometry said it was), x ahead and y
to the left of the start, in cm. Per robot and direction, the centre of gravity (x_cg, y_cg) is the mean of the
epsilons. With L the square's side and b the nominal wheelbase (8.9 cm):

- E_max,syst = the larger of the two centres' distances from zero;
- alpha = (x_cg,cw + x_cg,ccw) / (-4L), beta = (x_cg,cw - x_cg,ccw) / (-4L) (radians); both again from y as a
  cross-check: alpha = (y_cg,cw - y_cg,ccw) / (-4L), beta = (y_cg,cw + y_cg,ccw) / (-4L);
- E_b = 90 / (90 - alpha in degrees); E_d = (R + b/2) / (R - b/2) with R = (L/2) / sin(beta/2);
- gyro mode: real turn per 90 asked = 90 - alpha; suggested gyro_scale = current x (90 - alpha) / 90; drift = beta /
  (time per side).

<sub>**Centre of gravity**: the average end point of the runs driven one way. **E_max,syst**: Borenstein's one-number
measure of repeatable (systematic) error. **alpha**: the heading error made at every corner, the same way relative to
the turn (positive = turns too little). **beta**: the heading picked up along every side, in the same rotational sense
whichever way the square is driven (positive = bends left). **E_b**: real wheelbase / nominal. **E_d**: right wheel
diameter / left. **Spread**: how far single runs lie from their centre; the non-repeatable part. **Standard error**:
the spread divided by the square root of the number of runs; a centre closer to zero than two standard errors could
be chance, and the results say so.</sub>

The signs were checked against a wheel-by-wheel model: a simulated robot with a known wheelbase error and wheel ratio
drives the squares and the formulas return those two numbers (`tools/groundtruth/tests`, six combinations).

### How many runs

Borenstein: 5 each way. Here: **3 each way on all three robots** (18 squares, about 35 minutes with the measuring), plus
5 straight drives on one robot. Five each way on three robots is about 55 minutes of squares alone. The average of 3 is
1.3 times less sure than the average of 5; the results state each centre's standard error and whether it is resolved,
and a second session for a robot is pooled with the first.

## Results (blank until the 5 Dec session)

### 100 cm straight drive

| Robot | Runs | Tape, cm (mean ± SD) | Robot's odometry, cm | Camera, cm | Odometry vs tape | Camera vs tape | Odometry vs camera | wheel_scale now -> by tape |
|---|---|---|---|---|---|---|---|---|
| Left | | | | | | | | |

### UMBmark, gyro turns (the fleet's way)

| Robot | Runs cw / ccw | Centre cw (x, y) cm | Centre ccw (x, y) cm | E_max,syst cm | Spread cm | alpha deg (x / y) | beta deg (x / y) | Real turn per 90 | gyro_scale now -> by tape | Resolved? |
|---|---|---|---|---|---|---|---|---|---|---|
| Left | | | | | | | | | | |
| Center | | | | | | | | | | |
| Right | | | | | | | | | | |

### UMBmark, wheel-only (optional)

| Robot | Runs cw / ccw | Centre cw cm | Centre ccw cm | E_max,syst cm | alpha deg | beta deg | E_b | Real wheelbase cm | E_d | Resolved? |
|---|---|---|---|---|---|---|---|---|---|---|
| | | | | | | | | | | |

## The analysis the session produces

`python3 tools/groundtruth/gt_analyze.py <session folder> [more sessions]` (run automatically at the end of each test)
writes into the session folder:

- `results.md`: the tables above filled in, a conclusion per robot in plain words (marked as the program's reading),
  what's next, and the two sweeps;
- `results.json`: every number;
- `tape100_runs.png`: each straight run's distance by tape, odometry and camera;
- `umbmark_clusters.png`: one panel per robot, every square's end point against the robot's belief, both directions.

To put a real session into this folder for the report:

```
python3 tools/groundtruth/gt_analyze.py logs/<tape100 session> logs/<umbmark session> --out docs/results/ground-truth/2026-12-05
```

The rehearsal's output (simulated robots and a simulated tape measure, **not a result**) is in `rehearsal-2026-12-04/`.
It shows the form the real results will take.

## Sweep 1: tests that may be needed next

- The same squares after any correction is saved on a robot (E_max,syst before and after is Borenstein's proof).
- Wheel-only squares on Center and Right if their wheel numbers are wanted.
- The 100 cm drive at 5 and 13 cm/s (wheel error against speed, by tape): a designed experiment.
- Both tests on the school table (another surface).
- A check of the body size and of where the axle sits in the body (one tape measurement per robot).

## Sweep 2: what this relies on that could be wrong

- **Hand readings** to about 1 mm; a robot not flat on its mark at the start shifts that run one for one.
- **Body 9.5 x 9.5 cm and the axle at the body's middle**: assumed from the fleet's maps. Next step if wrong: measure,
  rerun the analysis (the typed readings are kept).
- **Nominal wheelbase 8.9 cm**: data sheet. E_b does not depend on it; E_d does, weakly.
- **The library's `rotate()` uses the wheels alone**: our reading of the library, not verified on the robot. The TURN
  records keep both the wheel-counted and the gyro-counted angle of every corner, so the data will show it.
- **The clearance rule's drift number (0.07 cm per cm)** was measured on gyro-held drives. Wheel-only squares can
  drift more; they are optional and attended, and the robots' edge guard is on.
- **Small-angle, two-error model**: when alpha or beta from x and from y disagree by more than their scatter, a third
  effect is acting (slip at the corners, the caster, the surface).
- **The camera column** is a rough reading from the run's first and last pictures, not the fleet's tracker.
- **Simulator**: the rehearsal's robots have invented errors; `run turn` was added to the simulator for this build and
  mirrors the firmware source, which was not run on a robot here.
- **Chosen numbers** (code: `[chosen]`): side rounded down to 5 cm (DOE: no, bounded by the board); speed 10 cm/s
  (DOE: yes if error against speed is wanted); 3 runs each way (DOE: no, the standard error decides); 2 pictures a
  second, 1 s standing before and 1.5 s after (DOE: no); command resend 0.4 s x 4 and step time limit 2.5 x nominal +
  8 s (DOE: no, limits).

## Files

| What | Where |
|---|---|
| Nick's steps | `docs/how-to/ground-truth-umbmark.md` |
| Runner | `tools/groundtruth/gt_run.py` (`./run-fleet-pi.sh tape100`, `umbmark`, `gt-mark`, `gt-upload`) |
| Arithmetic | `tools/groundtruth/gt_math.py` |
| Analysis | `tools/groundtruth/gt_analyze.py` |
| Pictures in the how-to | `tools/groundtruth/gt_diagram.py` |
| Tests | `tools/groundtruth/tests/` |
