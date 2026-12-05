# e26 tracking audit (step 2 of `docs/build-plans/e26-plan.md`, 5 Dec 2026)

Report only: no fleet code changed. Nothing was run on robots, Pis or cameras. Scripts: `docs/audits/e26-tracking/`
(read only, `python3 -I`, each takes a run folder).

**Measured** = read from logs or code. **Inferred** = worked out from logs plus code, marked. **Claude's reading** =
my own interpretation, marked; nobody on the team has checked it.

## Premise

The goal (e26 plan): once a robot is located and calibrated it stays tracked: never swapped; known to half its body
(4.75 cm) 99 % of the time; found again within seconds; a dropout shorter than the measured safe blind distance costs no
stop or slow-down; a re-found robot gets a smooth correction, never a hold. This audit asks how tracking works today,
how it loses robots, what is achievable with the measured noise, and what e26 should build.

Evidence: the home runs of 4 Dec (morning e24b, night e25 Pi; both on firmware 2026-11-05d), Jay-Sun's school runs of 23
and 30 Nov (Mission Control, roof tags, the same firmware family), e25 and e25b's build reports, and the code at
`8d78abb`.

## Data

### 1. How tracking works today, end to end

```
overhead camera 25/s --+                                        robot poses (UDP 5011, for prediction)
side camera 29/s ------+--> camrec /live --> cam_bridge.py  <---------------------------------------+
                                             floor-memory tracker; processes 2.5 pictures/s,         |
                                             skips 90 % "behind" (35,753 of 354,181 overnight)       |
                                                  | one fix per camera per robot, UDP 5010           |
                                                  v                                                  |
freeroam.py main loop, ONE thread:  drain() -> fixes() -> c.tick() [planner, slow] -> pictures()     |
   fixes(): every fix that queued during the last tick, as one batch:                                |
     tracking_layer.feed   names (6 cm gate + growth, contested 2.5 cm, close pass, wiggle /         |
                           out-and-back, joint assignment, identity light on new firmware)           |
     freeroam_core.on_fix  corrections, re-seeds, the Pi's consistency escape, late_fix_watch,      |
                           odo_trust shadows, FusedPose (EKF) in SHADOW only                         |
     forward ONE fix per robot per batch: the OLDEST picture   --WiFi-->  firmware pose.h            |
                                                                          blend k = var/(var+s^2);   |
                                                                          refuses > 1.0 s old,       |
                                                                          > 1.28 s history,          |
                                                                          > max(4 sd, 3 cm) off      |
   planner's pose: camera spot projected by the robot's own pose since  <-- FOLLOW 9/s, RAW ---------+
```

| Stage (overnight; morning in brackets) | median | 90 % | Source |
|---|---|---|---|
| Newest picture's age when the run reads it (camera + bridge + UDP) | **0.35 s** (0.33) | 0.60 s (0.58) | `latency_split.py` |
| Time between the run's reads of the camera (the main loop) | **1.67 s** (0.55) | 3.80 s (1.69) | same |
| Picture to planner, every fix | 1.54 s (1.13) | 3.69 s (3.05) | `latency_and_loss.py`; camera.csv's own: 1.61 s |
| Age of the fix forwarded to the robot | **1.83-1.88 s** (0.62-2.13) | - | `forwarded_age.py` |
| Robot telemetry (FOLLOW) | 9 rows/s per robot | | follow.csv |

<sub>"Median" = the middle value; "90 %" = 90 of 100 values are at or under it. Each row of the table is measured.</sub>

![fix delay by stage](../screenshots/2026-12-05/e26audit-problem-chart-fix-delay-by-stage.png)

Each line is how old a fix is at one stage, as a share of all reads; the camera's part (blue) is fast, and the run's own
loop (green, orange) adds the rest.

Code: the loop `freeroam.py:1031-1037`; the batch, sorted oldest first, `freeroam.py:789`; the forward rule (first fix of a
batch per robot, the rest skipped by `FIX_HZ`) `freeroam.py:819-835`, `FIX_HZ` at `:73`; the planner's pose
`freeroam_core.py:1623-1635`; the EKF in shadow by default `fused_pose.py:50` (`MIRLT_POSE_SOURCE=blend`, read from
`os.environ`, not through the Safety group); old firmware limits at `18fe4e6:firmware/home_lab/params.h:77-78` and
`pose.h:37` (1.0 s, 4 sd, 32 x 40 ms).

### 2. Every way the system loses or confuses a robot, ranked by measured cost

![loss ranking](../screenshots/2026-12-05/e26audit-problem-chart-loss-ranking.png)

Each dot is the robot-time one failure mode cost; the scale is logarithmic, so the top item is about ten times the next.

| # | Mode | Measured cost | Mechanism (evidence) | Fixed today? |
|---|---|---|---|---|
| 1 | **Names swapped after a hand move (F3 class)** | Morning: Left set onto Right's body 06:45:23, then Left and Right drove 0-1.7 % of the rest of the run: **up to 23,640 robot-s** (upper bound: edge holds share it). Simulator: seed 6, 21 wrong pose sets on old firmware (e25b) | The camera layer's names swap; nine correction paths trust the layer's name; the body gate compares believed poses, which are swapped too (e25b section 3) | **No** on old firmware; the identity light: 1 set in 16 runs |
| 2 | **Wrong heading unseen (N3)** | 2,541 robot-s hang (5744-8285 s) plus 22 % of the board marked not-table by drop strips on that heading (N1) | Heading ~100 deg off for 44 cm of wheel travel; the camera saw the motion; three "wheels did not move" corrections moved position only | Partly (e25b's wheels check, drop marks on confirmed headings) |
| 3 | **Drift estimate 15-20 x too high (N10) + late fixes** | 1,443 s at speed zero "waits for the camera"; late_fix.csv: about 2,080 s waiting and 6,400 s slowed (time between rows, capped 30 s) | `drift_rate` = 90th percentile of correction size / travel, capped at 1.0 (`freeroam_core.py:1938-1945`): 564 of 1,013 rows at 1.00; predicted error median 13.4 cm against 4.4 cm room | No |
| 4 | **Hand-moved robot unfound (N2)** | 593 s in plain view, 54 rescue moves at the old spot | Every hand-move tool waits for a sighting near the old spot; `MIRLT_LIFT_SEARCH` built in e25b, off | Detected, search off |
| 5 | **Fixes refused by the old firmware (80-83 %)** | Not separable: it feeds #3 and the Pi's 297 "consistent" corrections (median 6.1 cm jump, 90 %: 11.4 cm) | **Inferred, main cause: the forward rule** (section 3) | No |
| 6 | Real camera dropouts | 27 in 4 h, 223 s, 0-11 cm blind; 25 of 27 inside the model | Fine as is | - |
| - | "Unexplained" speed zero | 12,042 s; 6,641 s idle, 5,401 s with a move under way (`unexplained.py`) | No reason logged; not attributable to tracking from the logs | For the planning audit |

<sub>Costs are measured robot-seconds from the reports and logs named; attributions in column 4 are measured unless marked.</sub>

### 3. Two root causes under several symptoms

**(a) The forward rule, not the firmware, makes the refusals (inferred, strong).** The school runs ran the same 1.0 s
firmware limit (param.csv, `fix_max_age_ms 1000`) and refused **0.1-2.4 %**; the home free roam refused **51-83 %**.
Replaying freeroam's rule (forward the first, i.e. oldest, fix of each batch) predicts 72-73 % of forwarded fixes over
1.0 s overnight (measured 80-83 %; the rest fits WiFi time and the 3 cm gate) and 46-63 % in the morning (measured
51-74 %). Forwarding the **newest** fix instead: **0.2-0.3 %** over 1.0 s. Even the e21 firmware's 1.5 s limit would
refuse 61 % under today's rule.

![refusals](../screenshots/2026-12-05/e26audit-problem-chart-fix-refusals-home-vs-school.png)

Each dot is one robot in one run; at school almost nothing was refused, at home most was, and the hollow rings (the
replay) sit close to the home dots.

**(b) The drift model learns from the wrong thing.** `drift_rate` divides each correction's size by the distance driven
since the last agreement. Corrections are mostly caused by refused fixes, camera noise and identity re-seeds, not by
drift: the median ratio was 1.01 cm per cm (156 corrections after 5 cm or more). The measured dead-reckoning curve
(night report section 13) grows about 0.1 cm per cm on top of the camera's 3.9 cm 99 % noise. odo_trust already
measures it the right way (shadow dead reckoning, quantile regression; `odo_trust.py:78-85`); the late-fix rule ignores it.

![drift](../screenshots/2026-12-05/e26audit-problem-chart-drift-assumed-vs-measured.png)

The coloured lines are the measured error by distance driven blind; the red dashed line is what the run assumed, ten times
steeper.

**Heading is the weakest state.** The bridge sent 1 travel heading in 4 h (bridge_summary.json: Left 0, Right 1, Center 0).
The camera's motion heading (motion_heading.csv, 3,318 rows) disagreed with the robot's own by a median 20 deg (90 %: 75
deg; 269 over 90 deg), so it is rarely trusted. The firmware blend moves position only when it refuses the heading. At
school, four gyro yaw jumps of 19-26 deg in 13 runs (23 Nov N1) and 9 heading resets mid-turn (30 Nov).

## Conclusion

1. **Most of the home tracking loss is self-made latency (inferred, strong).** The camera's part is 0.35 s; the run's
   single loop adds 1.2-1.5 s, then forwards the oldest fix, which the robot refuses. School, with the same firmware,
   shows what the camera chain can do.
2. **The second error is a wrong drift model** (N10), which turned fresh-enough fixes into "late" stops and slow drives.
3. **The costliest failure is identity after a hand move** (F3 class, up to 23,640 robot-s in one run); the fault is
   structural (nine paths trust a layer name), so patches have not closed it on old firmware.
4. **Heading is not observed** by anything the run trusts while driving, which let N3 drive 44 cm on a heading 100 deg off.
5. **Real dropouts are short** (0-11 cm blind): driving through them is achievable now.

## Targets: what is achievable with the measured noise (Claude's reading; needs Nick's decision)

| Nick's target | Achievable? | Proposed measurable target |
|---|---|---|
| Never swapped | Yes, by design (one identity authority, proofs) | 0 pose sets onto another robot's body (sim and real) |
| Half a body (4.75 cm) 99 % of the time | **While seen: yes, narrowly** (camera noise 3.9 cm at 99 %, leaving ~0.85 cm for prediction over a 0.35 s fix age). **Blind: no past ~5 cm** (99 %: 5.8 cm at 5-10 cm, 12.4 cm at 60-80 cm). Near open edges the outline rides 5-9 cm onto the nose (cam_bridge.py:66), so not there either | **T-seen:** 99 % of the fused pose's innovations (its prediction at picture time against the fix) within 4.75 cm, per robot, 10 cm or more inside open edges. **T-blind:** the stated 99 % bound is honest (98.5-99.5 % of re-sightings inside it) and the planner keeps bound + half diagonal + stopping distance inside the edge. **T-truth:** the camera against a ruler at 9 marked points (tools/groundtruth), 99 % within 4.75 cm |
| Found again within seconds | Yes for dropouts (named on the first picture back, ~0.4 s); hand moves need the lift search | Dropout re-named within 1 s of being visible (99 %); hand move: new firmware median 10 s, max 30 s; old firmware max 60 s |
| No stop or slow-down for a dropout shorter than the safe blind distance | Yes | ≥ 95 % of planned speed through such dropouts; 0 "late fixes" stops |
| A smooth correction, never a hold | Yes | No step over 1 cm per tick in the planner's pose for corrections under the gate; 0 holds caused by a correction |

<sub>"Innovation" = the gap between where the filter expected the robot at the picture's time and where the camera saw
it; it includes the camera's own noise, so meeting the target bounds the true error from above.</sub>

**Decision for Nick:** "half a body 99 %" cannot hold blind past about 5 cm and cannot be checked against the camera
alone below the camera's own 3.9 cm. My proposal: it means T-seen while a camera sees the robot, T-blind while none does,
and T-truth once as a check of the camera.

**The safe blind distance is a map, not a number.** From the 99 % curve (my fit: e99(d) ≈ 3.9 + 1.0 x sqrt(d) cm, within
1 cm of the measured bins from 25 to 70 cm and up to 1.4 cm too high below that, so on the safe side), the half
diagonal 6.7 cm and stopping distance s (about 1 cm assumed here): a robot may drive d cm blind while e99(d) + 6.7 + s
stays under its clearance toward the edge. In the board's middle (median 49 cm from a side) that is over 10 m; 20 cm
from an edge about 70 cm; 12 cm from an edge almost none.

## Recommended design for e26 tracking

### Alternatives (detail in Appendix C)

| | A. Patch the chain | **B. Tracking service + EKF in charge (recommended)** | C. Particle filter / multi-hypothesis tracker | D. EKF on the robot |
|---|---|---|---|---|
| What | Newest-fix forwarding, odo_trust drift in late_fix, flash e21 | Own process: layer + per-robot EKF at picture rate; one identity authority; path-aware blind distance; smooth correction | Per-robot particles, joint probabilistic association | Firmware fuses wheels, gyro, fixes at 100 Hz |
| Latency | Fixed for fixes; planner still sees 1.7 s old state | Fixed for both | Fixed if in its own process | Best on the robot |
| Heading | Still position-only in firmware | Observed through motion (EKF cross-covariance) and a leg check | Observed, multimodal | Observed |
| Swaps | Unchanged (nine paths) | Closed by construction | Closed | Not addressed (no identity on robot) |
| Hand moves | Unchanged | Kidnap test + global search | Natural (re-spread particles) | Not addressed |
| CPU on a Pi at 97-100 % | none | ~10-20 % of a core (inferred) | more; hard to bound | none on Pi |
| Proof it works | - | the EKF beat every source on 25 Oct (5.1 cm after 40 s blind, vs 19.2 cm) | none here | none; flash needed per change |

**Why B (Claude's reading, not chosen by least work):** it removes each measured root cause (loop latency, the drift
model, unobserved heading, identity by layer name) with parts already proven in this repo (`tools/fusion/ekf.py`,
`odo_trust`, the light), and its numbers can be gated in the simulator. From C it borrows N-best identity hypotheses and
a global re-search; D's smooth blend goes into the firmware.

### The design (B), concrete

1. **Tracking service** (`tools/fleet/tracker_service.py`, its own process): takes the bridge's sightings and a copy of
   every robot's RAW/FOLLOW, runs the tracking layer and one filter per robot at picture rate, and publishes a snapshot
   at 10-20 Hz (pose, 99 % ellipse, heading sd, identity confidence, last fix age). The run reads the newest snapshot each
   tick; nothing waits for the planner. It forwards the **newest** fix per robot (at most every 0.2 s) to the firmware.
2. **Per-robot EKF in charge** (`fused_pose.FusedPose`, state x, y, heading, v, w, gyro bias, wheel and turn scale):
   late fixes replayed from its 4 s state history; heavy-tailed camera noise (measured: median 0.6, 99 % 3.9 cm) per
   camera with its learned bias (side camera -5.9 / -2.4 cm measured); wheels, raw gyro, zero-velocity, line sensors,
   jolts. The robot's own pose becomes an odometry input, not the truth.
3. **One drift model per robot, per surface** (odo_trust's 99 % record: a + b x sqrt(d) + c x degrees turned), learned
   from shadow dead reckoning, never from correction sizes; it sets the EKF's process noise, so the filter's 99 % bound and
   the record agree, and is checked at every real re-sighting. Board cells split only when the record shows they differ
   (odo_trust's p < 0.01 rule). Replaces `drift_rate` (N10).
4. **Safe blind distance along the planned path:** at plan time each point checks e99(blind so far + along path) + half
   diagonal + stopping distance against its clearance. Inside it, a dropout changes nothing; the late-fix slow-down goes.
5. **One identity authority:** each camera track carries N-best name hypotheses from a global assignment over the whole
   picture (least total Mahalanobis cost). Every pose update or correction (all nine paths of F3) calls
   `identity.ok(track, name)`, which needs a proven name at 0.99 or more with a margin. A close pass, a lift, a robot restart
   or a new track resets the name to evidence. Proofs: the light (new firmware); passive motion signature (each track's
   motion against each robot's wheels over 2-3 s: every drive is a proof); the out-and-back (old firmware, active).
6. **Lift and kidnap:** the lift detector (e25b `lift_watch`) or two fixes in a row past the 99.9 % gate while the wheels
   stand mark the robot kidnapped: its filter spreads over the readable board, every unclaimed steady sighting anywhere is
   a candidate, and a proof names it. `MIRLT_LIFT_SEARCH` on once the sim case passes.
7. **Heading observability:** the EKF updates heading from the position track; after every turn the first 5-10 cm of
   the next leg is checked (lateral innovation) and a mismatch resets heading from the track (catches 25 deg yaw jumps
   and N3's 100 deg). Firmware: a yaw-jump guard (library yaw against integrated gz).
8. **Smooth correction:** fresh fixes keep the robot's own error near 1 cm, so corrections stay small. A large one
   (after a dropout) re-plans from the corrected pose with a curvature-limited join; new firmware spreads a fix over
   `tau` ms (`fix ... tau`) instead of a jump. Never a hold.
9. **Firmware (the one flash):** e21's filter (age limit from the Pi, 3.84 s history, linear sd) and e25 (light, tilt),
   plus `tau`, the yaw-jump guard, the lifted flag from the line sensors. Old firmware keeps working: the Pi sends newest
   fixes and ignores `tau`.

**Behind switches** (Safety group, defaults on, old behaviour kept): `MIRLT_TRACKER_SERVICE` (in-loop), `MIRLT_FIX_FORWARD`
(newest / oldest), `MIRLT_POSE_SOURCE` (ekf / blend; moved into `safety_group.py`), `MIRLT_DRIFT_MODEL` (record /
corrections), `MIRLT_BLIND_PATH` (path / late_fix; `MIRLT_LATE_FIX` kept), `MIRLT_ID_AUTHORITY` (one / paths),
`MIRLT_LIFT_SEARCH`, `MIRLT_SMOOTH_CORRECT` (blend / jump), `MIRLT_HEADING_LEG_CHECK`; firmware `tau 0` = old.

### Simulator changes (before any e26 number counts)

- **S1 Latency chain:** the bridge at its measured rate (2.5 pictures/s, skipping when behind), the run reading fixes
  only between ticks (tick from the measured pass distribution), the real forward rule. Today: 12 fixes/s, 0.12-0.2 s,
  straight into `on_fix` (`freeroam_fastsim.py:1151-1156`).
- **S2 Camera noise:** heavy-tailed (median 0.6, 99 % 3.9 cm), per-camera bias, 5-9 cm onto the nose at open edges.
  Today: Gaussian 0.5 cm.
- **S3 Drift:** per robot, reproducing the night's curve (99 %: 5.8 cm at 5-10 cm, 12.4 cm at 60-80 cm), with patches.
- **S4 Heading faults:** 19-26 deg yaw jumps at turn starts; a 100 deg wrong heading while driving.
- **S5 Hand moves:** lifts put down anywhere in view (incl. 20 cm from an edge, turned); pair_hand 32 seeds.
- **S6 Validity gate:** e25 code on the new simulator must reproduce the night within ±5 points of driving (18.6 %)
  and ±10 points of refusals (80-83 %). The old simulator predicted 64 %.

### Acceptance gates (chosen marks; DOE notes in the next section)

| Gate | Pass |
|---|---|
| G1 latency | picture to filter 90 % ≤ 0.6 s; forwarded fix age 99 % ≤ 0.9 s; refusals ≤ 5 % on old firmware |
| G2 seen accuracy | innovation 99 % ≤ 4.75 cm per robot, 10 cm or more inside open edges (sim; then a real run) |
| G3 honest bound | 98.5-99.5 % of re-sightings inside the stated 99 % bound (sim 16 seeds; real ≥ 200 re-sightings) |
| G4 swaps | 0 pose sets onto another body: pair_hand 32 seeds x both firmware, carry_edge, 1 h roam x 4 seeds; real 4 h run |
| G5 re-find | dropout re-named ≤ 1 s after visible (99 %); hand move: new firmware median ≤ 10 s, max ≤ 30 s; old ≤ 60 s |
| G6 dropouts | ≥ 95 % of planned speed through dropouts of 0.5-10 s inside the safe blind distance; 0 "late fixes" stops |
| G7 smooth | no planner-pose step over 1 cm per tick under the gate; 0 holds from a correction |
| G8 heading | 25 deg yaw jump caught within 10 cm; 100 deg wrong heading within 5 cm (20 seeds each) |
| G9 CPU | tracking service ≤ 60 % of one core, 3 robots, 2 cameras (Pi dry run); bridge rate no lower than now |
| G10 e09 regression | the EKF in charge: tip cases 4 / 4, slow-Pi contacts 0 (e09's rehearsal faults) |
| G11 sim validity | S6 passes first |

## Which chosen numbers need a DOE

| Number | Value | DOE? |
|---|---|---|
| Identity confidence to allow a correction | 0.99, with a margin | **Yes**: swaps caught against waits per hour |
| Smooth-correction time `tau` | 0.5-1 s | **Yes**: cross-track error against jerk and edge approach |
| Innovation gate / kidnap test | 99.9 %, 2 fixes | **Yes**: false kidnaps per hour against time to detect |
| Bridge picture rate against CPU | 2.5/s now | **Yes**: fix age against planner pass time |
| CLOSE_CM 16 / PART_CM 22 (existing) | | Yes (already listed in e09) |
| Coverage level (99 %) | Nick's target | No: Nick's decision |
| Forward interval 0.2 s, heading leg 5-10 cm, cell split rule | | No: derived from noise or rate |
| Gates G1-G11 marks | | No: acceptance marks (Nick may change) |

## What's next

1. The path-planning audit (step 3) uses: fix age 0.35-0.6 s once decoupled, the safe-blind-distance map, and the
   "unexplained" 12,042 s (needs reasons logged).
2. e26 builds S1-S6 first, then the service and EKF, identity authority, drift record, blind map, smooth correction,
   firmware `tau` / yaw guard / lift flag; gates G1-G11.
3. Nick, once: the ruler check of the camera (T-truth) and the decision on the target's meaning.

## Questions for Nick

**Substantive**

1. Is "half a body 99 %" to mean T-seen while the camera sees a robot, T-blind (an honest bound the planner keeps clear
   of edges) while none does, and T-truth as a one-off camera check? Blind past about 5 cm it is not reachable.
2. The newest-fix forwarding is a one-line change that would likely cut home refusals from ~80 % to under 5 % on the
   firmware the robots have now. Should it go in ahead of e26 (e.g. for Saturday's run), or only inside e26?
3. With the EKF in charge, the robot's own pose becomes an input. e09 put it in shadow after a hung robot stood after
   its recovery and two robots touched; G10 re-tests that. Agree to make it the default if G10 passes?

**Other**

4. The ruler check needs about 9 marked points on the home board; is that fine to do at the flash?
5. Fine to move `MIRLT_POSE_SOURCE` into the Safety group (it bypasses it now)?

## Sweep 1: new tests that may now be needed

- Logs-only: rerun `forwarded_age.py` on the 13 Nov and earlier home runs, to confirm the forward rule explains refusals there too.
- Simulator: S1's latency chain against the night's measured stages (validity gate).
- Simulator: the nine F3 correction paths each fed a swapped name; pass: `identity.ok` refuses every one.
- Simulator: a robot lifted and put down 20-60 cm away, turned, out of its old gate (N2) with both firmware.
- Simulator: yaw jumps at turn starts and a 100 deg wrong heading (G8).
- Bench: one robot, fixes forwarded newest-first on old firmware: refusal rate (should match school's).
- Real: the camera against a ruler at 9 points (T-truth), centre and near each open edge.
- Real: per-camera bias (side camera -5.9 / -2.4 cm) re-measured after the flash.

## Sweep 2: possible inaccuracies

- **The forward-rule cause is inferred** from a replay that ignores WiFi time and clock offset; it explains 72 of 80-83 %
  overnight, not all. The gate refusals (3 cm) are not counted separately on old firmware (no reason columns).
- **The morning swap cost (23,640 s) is an upper bound**: Left and Right also had edge holds and a touching pair after the
  06:30 collision. DOE: no.
- **The dead-reckoning curve is the camera against the camera** (night report: overlapping samples, a chosen 20 cm line-up
  and 4 cm fit check; DOE no). Its 0-2 cm bin (3.9 cm) is camera noise plus line-up error, so the true camera noise may be lower.
- **e99(d) ≈ 3.9 + sqrt(d)** is my fit to one night on one board (DOE no; e26 learns it per robot). The stopping
  distance of about 1 cm in the worked examples is assumed, not measured (DOE no: measure it at each speed).
- **Late-fix time slowed / waiting** (6,400 / 2,080 s) counts time between rows, capped at 30 s (chosen; DOE no).
- **"Up to 10-20 % of a core"** for the service is an estimate from the EKF's size, not measured (G9 measures it).
- **School and home differ in more than the forward rule** (tags at 10 pictures/s, one robot, run_plan instead of
  freeroam); the comparison shows the firmware is not the limit, not that the rule is the only difference.
- **The camera's edge riding 5-9 cm** is from the E02 notes (cam_bridge.py:66), not re-measured.
- **Chosen gate marks** (G1-G11): acceptance marks, DOE no; the identity confidence, `tau`, kidnap gate and bridge rate:
  DOE yes (table above).

## Appendix A: measurements (scripts in `docs/audits/e26-tracking/`)

| Script | Gives |
|---|---|
| `latency_and_loss.py RUN` | delays, sources, bridge statuses, firmware used / refused, late_fix, corrections, lost, identity, zero-speed reasons |
| `latency_split.py RUN` | the loop's batches against the newest and oldest picture |
| `forwarded_age.py RUN` | the forward rule replayed; share over 1.0 / 1.5 s |
| `unexplained.py RUN` | the "unexplained" stretches by mode |
| `charts.py MORNING NIGHT SCHOOL30 OUT` | the four charts |

Overnight, measured: fixes per robot 4.4-4.6 a second (side 98,825, overhead 95,628, lights 226, lock 2); bridge
statuses Left 100 % seen, Center 99.8 %, Right 97.0 % (2.8 % lost: the hand move); firmware used / refused Left 1,487 /
5,792, Center 1,385 / 5,918, Right 1,191 / 5,650; firmware's own sd median 0.71 cm (99 %: 1.26 cm, so its 4-sd gate is
3 cm in practice); corrections 335 (consistent 297, joint 32, named far 6), median 6.1 cm; identity.csv 433 "consistency
escape" lines; lost.csv 27 dropouts, median 5.6 s, longest 48.6 s, blind 0-10.8 cm; blind_checks 6, 4 inside (the 2
misses during Right's hang). School 30 Nov: firmware refused 0.1, 0.8, 2.4, 0.9, 1.5 % (runs 1-5).

## Appendix B: code map

| Part | Where |
|---|---|
| Camera bridge | `tools/fleet/cam_bridge.py` (sigmas `:63-70`, `Bridge.after_picture` `:410`) |
| Tracking layer (names) | `tools/fleet/tracking_layer.py` (gate `:71`, contested `:76`, close pass `:78`, `feed` `:531`, `_eliminate` `:1144`, `_assign` `:1756`) |
| Fix intake and forward | `tools/fleet/freeroam.py:700-835`, loop `:1031-1037` |
| Corrections, late fixes, drift | `tools/fleet/freeroam_core.py` (`on_fix` `:1275`, `drift_add` `:1925`, `drift_rate` `:1938`, `late_fix_watch` `:3923`, `blind_check` `:4581`, `lift_watch` `:6160`) |
| Filter | `tools/fleet/fused_pose.py`, `tools/fusion/ekf.py` |
| Odometry record | `tools/fleet/odo_trust.py` (prior `:78-79`, quantile fit `:85`) |
| Firmware filter | `firmware/home_lab/pose.h` (e21 on main; robots run 2026-11-05d: `18fe4e6`) |
| Simulator camera | `tools/fleet/freeroam_fastsim.py:1151-1156`, firmware filter `:1207-1240` |

## Appendix C: alternatives, detail

- **A (patch)** fixes refusals and N10 in days, but keeps two estimators (firmware pose and the Pi's corrections), heading
  position-only in the firmware, the planner reading state up to 1.7 s old, and identity through nine paths. Good as a
  stop-gap (Question 2), not as e26.
- **C (particles / MHT)** handles hand moves and the cube's four-fold heading ambiguity naturally, but on a Pi already at
  97-100 % on two cores its cost is hard to bound, and its behaviour is harder to explain in a report. B takes its two
  useful parts (N-best names, global re-search) at a fraction of the cost.
- **D (robot EKF)** removes WiFi from the loop but cannot know identity, needs a flash for every tuning change, and logs
  less. Its smooth blend is in B's firmware change.
