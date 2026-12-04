# Ground truth by tape measure: the 100 cm drive and the UMBmark squares (home)

Two tests whose answer comes from a tape measure, not from the cameras (the instructor's request). You put down two
strips of masking tape once, then for every run: put the robot on the tape, press **Enter**, wait, measure, type.
The robots keep firmware 2026-11-05d: nothing is flashed.

**How long:** about **50 minutes** in all.

| Part | Time |
|---|---|
| Log in, update, tape on the board | about 10 min |
| 100 cm drive: Left, 5 runs | about 6 min |
| Squares: Left, Center, Right, 3 each way (18 runs, about 1.8 min each with the measuring) | about 35 min |
| Optional: wheel-only squares, one robot, 3 each way | + about 13 min |

Borenstein's method uses 5 squares each way. Three robots at 5 each way would be about 55 minutes of squares alone, so the
default is **3 each way on all three robots**: the average of 3 runs is only a little less sure than the average of 5
(its uncertainty is 1.3 times larger), and seeing all three robots matters more for the report. The results say for
each robot whether 3 were enough; if not, run that robot again and both sessions are counted together.

**You need:** masking tape, a pen, a pencil, a tape measure that reads centimetres, the three robots charged.

Every box is **one command**: type it exactly, press **Enter**, and wait for "You should see" before the next box.

- **PowerShell on your PC**: the Windows key, type `powershell`, press Enter.
- **The Pi window**: the same PowerShell window after you have logged in to the Pi (step 2). Its lines end in `$`.

**To stop a robot at any moment** (any of these):

- in the Pi window where the test runs, hold **Ctrl** and press **C**; or
- pick the robot up (it stops when lifted); or
- open a **second** PowerShell window, log in to the Pi as in step 2, type `cd ~/alvik-fleet-capstone`, press Enter,
  then type:

```
./run-fleet-pi.sh stopall
```

---

## Part 1: log in and update

**1.** On your PC, switch Tailscale to your **home** account (the Tailscale icon by the clock, your home account, wait
for "Connected").

**2.** PowerShell on your PC:

```
ssh st1maxfini@100.122.222.75
```

You should see: a line ending in `$` (the Pi window). If it asks for a password, type the Pi's password and press Enter.

**3.** The Pi window:

```
cd ~/alvik-fleet-capstone
```

You should see: the line now ends in `~/alvik-fleet-capstone $`.

**4.** The Pi window:

```
git pull
```

You should see: a list of changed files ending with a line like `... files changed`, or `Already up to date.`
(If it complains instead, this does the same job, in the Pi window: `python3 ~/update_pi.py` and wait for `PASS`.)

**5.** The Pi window:

```
./run-fleet-pi.sh mc-stop
```

You should see: Mission Control closed, or that it was not open. (Only one program can talk to the robots at a time.)

---

## Part 2: the tape (once)

**6.** The Pi window. This prints the same numbers as the picture below, worked out for the board:

```
./run-fleet-pi.sh gt-mark
```

You should see: "Where the tape goes", then the SQUARE mark and the STRAIGHT mark with their distances.

![Where the two strips of tape go](img/ground-truth-tape-layout.png)

The board from above with both strips of tape, the two squares, the 100 cm line, and how far each path stays from an
edge.

Stand at one edge of the board. That is the **near edge**; the edge on your left is the **left edge**.

**7. The SQUARE mark.**

1. Measure **36.2 cm** in from the near edge, at two places about 20 cm apart near the middle of the board, and make
   two pencil dots.
2. Stick a strip of masking tape about 20 cm long so that its **far edge** (the edge away from you) runs through the
   two dots, roughly centred on the board's middle (61 cm from the left edge).
3. On the tape's far edge make two **pen marks**: one **56.2 cm** and one **65.8 cm** from the board's left edge. They
   are 9.5 cm apart: the robot's two back corners.

**8. The STRAIGHT mark.**

1. From the near-left corner, measure **44.6 cm** along the near edge and make a pencil dot at the edge. Do the same
   along the left edge.
2. Lay the tape measure from one dot to the other. Stick a strip of masking tape about 20 cm long along it, in the
   middle, with the tape lying on the **corner's side** of that line (so the tape's edge away from the corner is the
   line between the dots).
3. On that edge, make a pen mark at the middle (**31.5 cm** from each dot), then one pen mark **4.75 cm** either side of
   it. The two outer marks are the robot's back corners.

**How a robot stands on a mark:** its **back flat against the tape's edge**, its two back corners on the two pen
marks, facing away from the tape. On the square mark it faces away from you; on the straight mark it faces the far
corner.

![The start position and the three readings](img/ground-truth-what-to-measure.png)

Left: the robot on its mark. Right: the three distances you measure when it has stopped.

---

## Part 3: the robots

**9.** Switch on Left, Center and Right. Keep them **off the board** for now (only the robot being tested may be on it:
the others would be seen as obstacles).

**10.** The Pi window:

```
./run-fleet-pi.sh check
```

You should see: one line per robot with `firmware 2026-11-05d` and its battery. A robot that is missing is asleep or
off: slide its power switch off and on, wait for its lights, and send the command again.

**11. (Optional, for the camera's reading beside the tape.)** The Pi window:

```
./run-fleet-pi.sh rec
```

You should see: `Recorder starting`, then pictures arriving. Without this the tests still run; only the camera column
stays empty.

---

## Part 4: the 100 cm drive (Left, 5 runs, about 6 minutes)

**12.** The Pi window:

```
./run-fleet-pi.sh tape100 Left
```

You should see: `Robots heard: ...`, Left's firmware and battery, then (only the first time after it was switched on)
a request to stand it near the **middle** of the board for a 4-second compass wiggle. Do that and press **Enter**.

Then, five times:

1. It says `Put Left on the STRAIGHT mark ...`. Place it (back against the tape, corners on the pen marks, facing
   the far corner), take your hands away, press **Enter**.
2. It drives 100 cm along the diagonal (about 12 seconds) and stops. **Do not touch it yet.**
3. It asks two things. Measure each with the tape measure and type the number, then **Enter**:
   - from the **LEFT pen mark** straight to the robot's **LEFT back corner**;
   - from the **RIGHT pen mark** straight to the robot's **RIGHT back corner**.

   Centimetres with one decimal, like `99.3`.
4. It answers `Noted: it travelled ... cm by the tape`, and what the robot itself believes.

If you touched the robot or mis-measured, type `r` and Enter at a question: that run does not count and it goes on.
At the end you should see `RESULTS`, a line like `Left 100 cm: tape ... cm, its odometry ... cm`, then
`Uploading ...` and the upload finishing.

---

## Part 5: the squares (all three robots, 3 each way, about 35 minutes)

**13.** The Pi window:

```
./run-fleet-pi.sh umbmark
```

You should see: `Plan: Left x 6; Center x 6; Right x 6. About 35 minutes`. It takes the robots one at a time, Left
first. For each robot, six times:

1. It says `Left, run 1 of 6: a 40 cm square to its LEFT` (or RIGHT) and `Put Left on the SQUARE mark ...`. Place it
   (back against the tape, corners on the pen marks, facing away from you), hands away, press **Enter**. The start
   position is the same for both directions.
2. It drives the square (about 45 seconds) and stops close to where it started. **Do not touch it yet.**
3. It asks three things (the picture above). Type each number, then **Enter**:
   - **1 of 3:** the **LEFT back corner**: how far **in front of** the tape's edge. If the corner is behind the edge
     (over the tape), type it with a minus sign, like `-1.2`.
   - **2 of 3:** the **RIGHT back corner**: how far in front of the tape's edge (behind: minus).
   - **3 of 3:** the **LEFT back corner**: how far to the **right** of its pen mark, measured along the tape (to the
     left: minus).
4. It answers `Noted: its middle is ... cm ahead and ... cm to the left ...`. If that is plainly not what you see, the
   next run is unaffected; tell Claude which run afterwards.

When a robot's six runs are done it says `Left is finished. Take it off the board ...`. Take it off, press **Enter**,
and it goes on to Center, then Right. At the end you should see `RESULTS` with one line per robot
(`E_max,syst ... cm`), then `Uploading ...`.

**One robot only, or more runs:** `./run-fleet-pi.sh umbmark Center` runs Center alone; `./run-fleet-pi.sh umbmark Left 5`
gives Left 5 runs each way. A second session for the same robot is added to the first in the results.

**14. (Optional, 13 minutes.) Wheel-only squares on one robot.** The squares above turn on the gyro, the way the fleet
drives. This drives the same square on the wheel encoders alone (Borenstein's own conditions), which is what tells
wheelbase and wheel-size errors apart. It drifts more: **stay by the board**. The Pi window:

```
./run-fleet-pi.sh umbmark Left wheels
```

You should see: the same questions; each square takes about 75 seconds because every side and corner is its own short
run (the lights flash between them).

---

## If a robot heads for an edge

Each path was laid out to keep the robot's middle at least 21 cm from every edge (it needs 19 cm: its body, its
stopping distance and the drift measured on these robots), and each robot's own edge guard and tilt stop are switched
on before it moves. If one still heads for an edge:

1. Stop it: **Ctrl+C** in the Pi window, or pick it up, or `./run-fleet-pi.sh stopall` in a second window.
2. The program says `This run does NOT count` and finishes with the runs measured so far (they are saved and
   uploaded).
3. Put the robot back in the middle of the board and start the same command again. Tell Claude what happened: a robot
   that leaves a 40 cm square that far is itself a result.

If the robot stops by itself with `plywood edge`, its own guard saw an edge (or a dark mark it took for one): that run
does not count, the program carries on with the next. Lift the robot back to its mark when asked.

## What gets saved

Everything is in one folder on the Pi, `logs/<date-time>-groundtruth-tape100` (or `-umbmark`), and is uploaded to
GitHub when the test ends (a release named `groundtruth-...`): what you typed (`gt_runs.csv`), the robots' own
records, the pictures if the recorder was on, and `results.md` with the tables and two charts. If the upload fails,
nothing is lost; in the Pi window:

```
./run-fleet-pi.sh gt-upload
```

You should see: `Uploading logs/...` and the upload finishing.

## Practising first (nothing moves)

The Pi window; simulated robots and a simulated tape measure answer the questions by themselves:

```
FLEET_DRY=1 ./run-fleet-pi.sh umbmark Left 1
```

You should see: the same words as the real run, `(the simulated tape measure)` after each number, and `Practice run:
nothing is uploaded.`

## What the turns mean for the result

The robots turn on their gyro. In Borenstein's test the turns are made on the wheels, and a heading error at every
corner means the wheelbase number is wrong. With gyro turns the same error means the **gyro's scale** is off instead,
and the straight sides, held on the gyro's heading, hide unequal wheels altogether. So step 13 measures the fleet's real
dead reckoning (how far off its own belief is after a square) and its gyro scale; step 14 is the one that measures
the wheels themselves. The method and every number are in `docs/results/ground-truth/README.md`.
