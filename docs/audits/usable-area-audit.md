# Usable-area audit: how the fleet decides where robots may drive (5 Dec 2026)

**Measured** = read from logs or code. **Inferred** = worked out from logs plus code. ***Claude's reading*** = my own
conclusion, marked. Nobody on the team has checked it.

## Premise

Nick (5 Dec 13:52): "Let's audit how the program determines usable area." The goal (e26 plan): drop robots on an
unknown table, click four corners, and the fleet finds and keeps its true usable area from all its signals, with one
rule at every site and per-site data only.

Code: main 34528d0 and origin/e27 (63144a7). Runs (read only): 4 Dec morning 20261204-060211-freeroam, 4 Dec night
20261204-191242-freeroam, 5 Dec on e26 after `ws-reset` 20261205-113832-freeroam, and the school reports (18, 23 and
30 Nov). Script: `docs/audits/usable-area/area_audit.py`; its numbers are in `area_audit_output.json`. Nothing was run
on robots, the Pi or the cameras.

## Summary

1. Whether a point is drivable is decided by a 2.5 cm grid over the board outline (`proven_workspace.py`). The outline
   is the typed board size (122 x 122 cm) placed through the corners clicked on 30 Oct. It is never re-checked in a run.
2. The only discovered inputs are drop marks, felt strips, keep-outs, wall finds and the start drive's scale check.
   The outline, its size and the site's edge data are typed or clicked.
3. On the 4 Dec night the believed edge was a median 35 cm nearer than the real side, all 4 hours. Robots 45-62 cm from
   every side stood still for "edge" reasons 45 % of the time, against 4-12 % after today's reset.
4. Saved drop marks piled up across runs and never decayed: 2,181, then 3,712, then 4,700 cm2.
5. Today 96 % of the board was proven; the missing 4 % is the grid shaving 2.0 cm off the x = 122 and y = 122 sides.
6. **Latent safety bug:** several functions read the map's outer limit (board + 20 cm) as if it were the board
   (`ray_room`, the fixed-rule curve check, the invariant's edge check). On the night, identity drives were sent with
   "room 13-15 cm" from a sighting already past the real side.
7. The two cameras' frames drifted 2 cm apart within one day (side camera offset 4.4 -> 6.3 -> 6.5 cm). The night's
   start-drive scale check read 7 % and did not act on it.
8. N11 is not settled: Right's middle at 126.3 cm while hung fits a correct outline once the lights tracker's 5 cm edge
   bias is taken off. The logs can't separate the two.
9. e27's "1 in 1,000" margin leaves out the outline's own error. It adds 3.7 cm along paths and cuts where a robot's
   middle may be from 60.6 % to 50.8 % of the board.
10. The margin double-counts in places: the 5 cm camera bias at every heading, and camera noise twice.
11. Recommended: each side is a fitted line with its own uncertainty, updated by every signal (cameras re-checking the
    outline live, line sensors, bottom range, tilt, ground driven over); that uncertainty goes into the one fall-risk
    margin, and evidence decays.

## Data

### 1. What decides "this point is drivable", in order

| # | Layer (where in the code) | What sets it | Discovered or by hand |
|---|---|---|---|
| 1 | **Board outline** `(0, 0, 122, 122)`: ladder state default (`ladder.py:1108`), `HOME_BOARD` (`freeroam.py:72`); school: site `table` 396.2 x 167.6 | Typed size. The camera's cm frame comes from the 30 Oct corner clicks (home) or the corner and side tags 20-25 (school) | **Hand** (clicked or typed). Never re-checked in a run |
| 2 | Start drive's scale check (`start_discovery.py:363`) | Camera distance against wheel distance; acts only past max(6 %, 3 standard errors) (`SCALE_TOL`, line 50) | Discovered. Night: 1.071 +- 0.036, not acted on. Today: 1.016 +- 0.010 |
| 3 | Wall find (`freeroam_core.py:5678-5713`) | Two felt points on one side, 15 cm or more apart; the side moves **in, never out** | Discovered, one-way |
| 4 | **Proven map** (`proven_workspace.py`) | Board grown 20 cm (`GROW_CM`, line 36), 2.5 cm cells (line 35) | - |
| 4a | SEEN (`see`, line 185) | Cells **wholly** inside the outline (`_mask_rect(whole=True)`, line 78). Real runs pass no camera coverage or dark patches (`freeroam.py:295`; only the fast simulator does) | Hand (the outline) |
| 4b | FELT (`felt_strip`, line 215) | Wheels' strip, narrowed by doubt. Beyond the outline only if a probe runs; `--probe-ahead` is off by default | Discovered |
| 4c | DROP (`drop_at`, line 244; caller `freeroam_core.py:5627-5650`) | Edge guard trip. Before e25b: a 12 x 30 cm strip along the believed heading. e25b: a confirmed heading only, about one cell + 2.45 x camera sd deep | Discovered |
| 4d | Saved map (`merge_saved`, line 438) | FELT and DROP cells from earlier runs, if the outline agrees within 3 cm. No decay; `ws-reset` sets the file aside | Discovered, **persistent** |
| 4e | Drops cleared (`clear_drops`, line 265) | A camera track over the cell | Discovered (e25b) |
| 4f | Readable limit (`limit_to`, line 94; `freeroam.py:303`) | School: plan only where roof tags read | Discovered |
| 5 | **Edge distance** (`edge_dist`, `proven_workspace.py:324`; `freeroam_core.py:609`) | Distance to the nearest cell that isn't proven, interpolated between cell centres | Derived |
| 6 | **Need** (`safety_rules.clearance_cm`, line 123; e27 `fall_margin.need_cm`) | e08: half diagonal 6.72 + doubt (>= 1) + stop + camera bias 5 (lights). e27: half diagonal + bias + the (1 - p) quantile of camera, cross-track and stop error, extra doubt added in quadrature (the square root of the sum of squares), never less than e08's | Measured terms + p (Nick's) + 5 cm bias (measured, a DOE is open) |
| 7 | `edge_ok` (`freeroam_core.py:5396`) | Every sample: edge distance >= need. A robot already inside the band may take only moves that never get worse and end better. Blind leg: the odometry record | Derived |
| 8 | **Keep-outs** (`keepout_ok`, line 5549, `KEEP_GAP` 1 cm) | Felt (front sensor or edge guard; an unconfirmed one fades after 15 s), hazard (3 failed moves), tilted robot, **parked robot** (e26d, line 6617), **camera object** (line 6582; the polygon read is e26d's) | Discovered |
| 9 | Site data | `edge_in_cm` 13 (school visit points), typed keep-outs (school outlet plates), e27 `edge` {kind, drop_cm, risk_scale} | **Hand** |
| 10 | **On the robot** (overrides everything at run time) | Virtual border 6 cm inside the outline, **in its own pose** (`freeroam.py:1511`, `border.h`). Edge guard: line sensors over 150 three times, or bottom range over 11 cm (`freeroam.py:80`). Tilt stop 4 deg for 300 ms. Front stop 8 cm | Sensors discovered; the border is typed from the outline |

<sub>"Standard error" = how far an average could be off by chance alone.</sub>

**Precedence.** The planner may put a robot's middle at a point when all of these hold: the cell is proven (seen or
felt), not a drop, and readable where a readable limit is set; the edge distance is at least the need; the body plus
1 cm stays outside every keep-out. At run time the robot's own guards (border, edge guard, tilt, front stop) stop it
whatever the plan says. Camera trust maps choose which camera's fixes count; they don't touch the area.

### 2. On the real runs

![gap](../screenshots/2026-12-05/area-audit-problem-chart-believed-edge-gap-over-time.png)

How much nearer the run thought the edge was than the real side, at every edge judgement: the night was wrong by tens
of cm from the first minute; today it was right to 0-2 cm.

| | Night (4 h, 3 robots) | Today (20 min, 2 robots) |
|---|---|---|
| Believed edge / real side, median of judgements | 14.6 / 49.3 cm (gap 35.3) | 17.3 / 18.2 cm (gap 0.0) |
| Judgements with the believed edge more than 10 cm too near | 82.7 % | 0 % |
| Judged inside the edge band but really clear of it | 69.1 % | 12.5 % (grid haircut, see 2c) |
| Gap by hour: 0 / 1 / 2 / 3 | 39.9 / 29.2 / 34.0 / 39.2 cm | - |
| Board proven at the end | 77.9 % (morning 81.5 %) | 96.0 % |
| Drop area saved for the next run | 4,700 cm2 (before the morning 2,181; after the morning 3,712) | 0 |

<sub>"Median" = the middle value.</sub>

**a. The phantom edges were there from the start.** The gap didn't grow with the night's 8 drops; it came with the
saved map. Only 245 of the 594 saved drop cells are logged anywhere (the morning's events). Rebuilt from those alone,
the map misses the run's own judgements by a median 26.9 cm, so most of the phantom edge came from 349 cells saved by
older runs, whose positions are lost (measured).

![usable](../screenshots/2026-12-05/area-audit-feature-chart-usable-area-by-rule.png)

Share of the board where a robot's middle may be, by edge rule and by map: the edge rule takes 20-50 % of the board,
the grid about 3 points more, and the night's old drop marks at least 9 more.

**b. Usable area.**

| Where the middle may be, % of the 122 x 122 board | Real board | Fresh map (grid) | Night end, known drops only |
|---|---|---|---|
| Half diagonal only (6.7 cm) | 79.8 | 76.9 | 67.8 |
| e08 along a path (12.7 cm) | 63.2 | 60.6 | 51.7 |
| e08 where a move stops at 10 cm/s (14.7 cm) | 58.1 | 55.6 | 47.0 |
| e27 along a path, 1 in 1,000 (16.4 cm) | 53.2 | 50.8 | 42.8 |
| e27 where a move stops at 10 cm/s (17.7 cm) | 50.9 | 48.5 | 40.4 |

The "known drops only" column understates the night's loss: it was really 77.9 % proven against the rebuilt map's 89.7 %.

**c. The grid haircut (measured).** Cells start at -20 cm in 2.5 cm steps, so the cell from 120 to 122.5 cm is never
"wholly inside". On a fresh map the edge distance is exact on the x = 0 and y = 0 sides and **2.0 cm short on the
x = 122 and y = 122 sides**. That alone is today's "4 % not proven".

![driving](../screenshots/2026-12-05/area-audit-problem-chart-driving-and-edge-stands-by-real-distance.png)

What robots did at each real distance from a side: at night, robots in the middle of the board stood for "edge" reasons
as often as robots near an edge.

**d. Driving time lost to over-cautious area.**

| Real distance to the nearest side | 15-30 cm | 30-45 cm | 45-62 cm |
|---|---|---|---|
| Night: standing for an edge reason | 43.7 % | 35.0 % | 45.2 % |
| Today: standing for an edge reason | 22.3 % | 3.6 % | 12.3 % |
| Night: driving | 31 % | 33 % | 21 % |
| Today: driving | 76 % | 90 % | 90 % |

At night, robots 30 cm or more from every side stood for edge reasons for 10,496 robot-seconds, **24 % of the night's
43,200**. ***Claude's reading:*** most of that is time lost to phantom edges; the night-to-today comparison also
includes e26's planner and firmware changes, so 24 % is an upper bound. Today, near the edges (15-30 cm), robots stood
for edge reasons 22 % of the time: the margin itself binding.

**e. Near misses from too generous an area.**

| Case | Measured | Was the area at fault? |
|---|---|---|
| Today, Left at the y = 0 side | Closest 3.8 cm (fused camera), 4.7 cm overhead, 3.0 cm side camera, at 553 s; line sensors on wood. Middle under the half diagonal in 0.82 % of Left's sightings | No: its own pose was 20 cm off. The area was right; the position wasn't |
| Night, Right's hang at y = 122 | Camera middle 126.3 cm for 42 min (10th-90th percentile 125.8-126.9) | Not the area: a wrong heading (N3) |
| Night, all robots except Right's hang | Never within 13.6 cm of a side | - |
| **Identity drives use board + 20 cm** (`ray_room`, `freeroam_core.py:3193`, reads `self.rect[:4]` = the outer limit (-20, -20, 142, 142)) | Night: backward drives of 5-6.2 cm with "room 13-15 cm" from a sighting at y about 126, where the real side left no room. 4 of 7 stopped by the edge guard (night report N7) | **Yes (latent).** The same outer limit is used by the fixed rule's curve check (line 8275) and the invariant's edge check (`observe.overlap_cm` via `invariant_ok`), both behind the old-rules switch |
| School (no proven map; tags) | Closest middle to an edge 10.5-12.6 cm (23 and 30 Nov) | No |

### 3. The camera outline's accuracy

![cams](../screenshots/2026-12-05/area-audit-problem-chart-camera-disagreement-map.png)

How far apart the two cameras put the same robot, by board square: after the side camera's offset is taken off they
agree to about 1.5-3 cm, worst near the top edge at night.

| Check | Night | Today |
|---|---|---|
| Side camera's offset, learned live (raw side minus overhead, `e02_twocam.py:433-442`) | 6.35 cm (morning 4.36; 26 Oct 4.7) | **6.46 cm** |
| What's left after that offset, median / 95th percentile | 2.13 / 3.89 cm | 1.54 / 3.61 cm |
| What's left in the squares at y = 80-120 | 2.3-3.0 cm | 1.5-2.4 cm |
| Average left across each side (within 20 cm of it) | -1.2 to +1.25 cm | -0.23 to +0.59 cm |
| Start drive's scale (camera / wheels) | 1.071 +- 0.036, not acted on | 1.016 +- 0.010 |

<sub>"95th percentile" = 95 of 100 values are at or under it.</sub>

***Claude's reading:*** the cameras moved relative to each other by about 2 cm between the morning and evening of
4 Dec, and nothing checks either camera's outline against the board. N11 fits a correct outline plus the lights
tracker's measured 5 cm edge bias (3-7.5 cm); the logs can't separate an outline error of up to about 3 cm from that
bias. No evidence that the outline is off by more than about 3 cm, and none that it is better than that.

### 4. Margins: what is counted twice, what is missing (inferred from the code)

- **Counted twice or at every heading:** the 5 cm camera bias is added in full at every heading, though it lies "onto
  the nose" (`safety_rules.py:54`). The cross-track term T was measured by the camera, so it holds the camera's noise a
  second time (e27's own note).
- **On top, not instead:** the grid's 2 cm haircut on two sides; e27's floor at e08's rule (`FLOOR_OLD`) means the
  margin can only grow.
- **Not double-counted:** the robot's border (6 cm) and edge guard sit under the plan's margin, not added to it.
- **Missing:** the outline's own error (e27's "1 in 1,000 per edge move" holds only if the outline is exact; a 3 cm
  outline error adds about one camera bias' worth), and what a fall costs: home is a step (a hang costs time), school a
  drop, but both have `risk_scale` 1.0 and `drop_cm` null, so the sites differ only by the bias (lights 5, tags 0).

## Conclusion

1. **The usable area is a typed and clicked rectangle, cut down by evidence that never expires** (measured). The
   outline has no uncertainty and is never re-checked; evidence can only remove ground; saved marks last forever. That
   produced the night's phantom edges: a median 35 cm too near, and up to 24 % of robot-time standing mid-board.
2. **After the reset the area matches the outline to 0-2 cm** (measured). What's left is the grid's 2 cm on two sides,
   and a margin that keeps the middle out of 37-49 % of the board, depending on the rule.
3. **One latent too-generous area: anything that reads the map's outer limit as the board** (identity drives, the fixed
   rule's checks). ***Claude's reading:*** the only area fault that can push a robot over an edge rather than slow it.
4. **The outline's accuracy is unmeasured, and the margin assumes it is perfect** (inferred). The cameras moved 2 cm
   relative to each other in a day.

## Failure modes, ranked by cost (***Claude's ranking***)

| # | Failure | Cost (measured) | State |
|---|---|---|---|
| 1 | Drop marks along a wrong heading, saved, never decayed | Gap 35 cm; 24 % of robot-time; 22 % of the board unproven | e25b partly fixed it; `ws-reset` cleared it. Still saved and merged, no decay, clearing needs a camera track over the cell |
| 2 | Outline never re-checked, and its error not in the margin | Cameras drifted 2 cm in a day; a 7 % scale went unused; e27's risk claim is conditional | Open |
| 3 | Outer limit (board + 20 cm) read as the board | Identity drives with false room (night N7) | Open (latent) |
| 4 | Margin stacking: bias at every heading, camera noise twice, grid haircut; e27's extra 3.7 cm | Middle area 60.6 % -> 50.8 % with e27; 22 % edge-standing at 15-30 cm today | e27 being built |
| 5 | One-way area: walls move in, never out; no probing by default | A board larger than typed is never found | Open |
| 6 | Grid not lined up with the board | 2 cm on two sides | Open |
| 7 | Home step and school drop treated alike (`risk_scale` 1.0 at both, `drop_cm` null) | A step's hang costs time (42 min on the night), not a fall | e27 has the fields, not the values |
| 8 | Robot's border in its own pose | A wrong pose gives a wrong border (night N3) | Open |
| 9 | Camera coverage and dark patches not passed to the map in real runs | Unseen ground counts as seen | Open |
| 10 | Parked robot and camera object not in the area | 464 s stuck (5 Dec) | Fixed in e26d |

## Recommended design (***Claude's recommendation***)

| Option | Fits the goal | Against it |
|---|---|---|
| A. Evidence grid: each cell's probability of being table, updated with Bayes' rule by every signal, decaying toward the outline | Every signal; uncertainty and decay built in; odd shapes | Cells judged one by one while real edges are lines, so a drop strip still paints cells; more CPU on a saturated Pi; holes need tuning |
| B. **Edge lines with uncertainty**: each side of the clicked polygon is a line (offset, angle) with a covariance, fitted robustly to every edge observation weighted by its pose uncertainty | Matches real tables; a wrong-heading drop is an outlier, rejected not painted; the line's uncertainty goes straight into the margin; decay as process noise; about 12 numbers, cheap on the Pi | Odd shapes and notches need more vertices; objects on the table stay keep-outs |
| C. Live board segmentation by the cameras, re-checked every few minutes | Sees the whole outline; catches a moved board or camera | Plywood on the floor has low contrast; the side camera is oblique; lighting |
| D. Corner tags (school) | Absolute outline every picture | Hardware placed by hand, not "click four corners" |
| **E. B + C, with D as an optional input, and keep-outs for interior objects** | Every signal; one rule; per-site data only | Most build work |

**Choice: E.** The core is B: a side-line filter with outlier gating. Inputs: line-sensor and bottom-range trips (with
the pose's covariance), tilt or hang with which end is low, felt strips and camera tracks pushing a line outward, and
the camera re-check (C) or tags (D) when present. The four clicks are the prior; evidence can move a side out as well
as in; process noise lets every side drift and be re-learned, so a moved board is followed.

**The one margin:** the e27 formula with the side's own uncertainty added inside the quantile, and the camera bias
applied by direction (from the heading). **Per-site data:** edge kind, height and `risk_scale` only.

**Kept behind a switch:** `MIRLT_AREA_MODEL` = `sides` (new) | `proven` (today's `ProvenWorkspace`, with drop marks,
saved map and wall find) | `typed` (`--typed-board`), in the safety group.

**Quick fixes that don't wait for the redesign:**
1. Read `ws.board`, not the outer limit, in `ray_room`, the fixed curve check and the invariant check.
2. Line the grid up with the board.
3. Decay saved drops.
4. Have the start drive's scale check report its standard error and act on it.

**Simulator cases:** outline clicked 5 and 10 cm out on one side; outline 5 cm in; outline turned 3 deg; side camera
shifted 6 cm mid-run; overhead camera bumped 2 deg; board moved 5 cm mid-run; saved map from another board; stale drops
along headings 100 deg wrong; a step edge (hang) and a drop edge; a board 15 cm bigger than typed; dark patch and no
coverage; a robot parked on an edge.

**Acceptance gates (proposed):**

| Gate | Pass |
|---|---|
| Side error | After 10 min: under 1.0 cm standard deviation from a 5 cm wrong click; under 2 cm within 20 min from a 10 cm one |
| Interior | 0 % of points more than 30 cm from the real sides judged more than 10 cm too near; edge-reason standing at 30-62 cm under 5 % of robot-time (night 35-45 %; today 4-12 %) |
| Usable area | At least 98 % of the real board's area under the same rule (today's grid 95.9 %) |
| Safety, simulator | Middle under the half diagonal: 0 sightings in 20 h of wrong-outline cases; falls 0 |
| Safety, real | Middle under the half diagonal under 0.1 % of sightings |
| Moved board | Found and corrected within 2 min (camera) or 3 contacts |
| Stale map | No effect after 2 min |
| CPU | Area update under 5 ms per tick on the Pi |

**Numbers that need a DOE:** camera bias 5 cm: yes (a tape-measured approach at 0, 45 and 90 deg; open in
`doe-backlog`). `UNCONFIRMED_S` 15 s, and `KEEP_GAP` 1 cm with `EDGE_CC`: yes. The side lines' process noise and
outlier gate: no, derive them from the measured outline drift and pose covariance. The camera re-check interval: no,
derive it from the drift. p: Nick's choice, not a DOE.

## Next

1. Nick answers the questions below.
2. A build applies the quick fixes, then the side-line model behind `MIRLT_AREA_MODEL`, then the simulator cases and
   gates (about a day of build time; confirm with Nick before it starts).
3. A ruler check of the home outline at 3 places per side.

## Sweep 1: new tests that may now be needed

- Unit: `ray_room`, `curve_ok` (fixed rule) and `invariant_ok` given a `ProvenWorkspace` must use the board (today
  board + 20 cm).
- Unit: a fresh map's edge distance equals the true distance on all 4 sides (today x_max and y_max are 2.0 cm short).
- Simulator: the 12 cases above.
- Logs-only: rerun `area_audit.py` on every home run since 11 Nov to date the 349 older drop cells and track the side
  camera's offset over time.
- Bench: tape the outline on the home board, and do a robot nose-over-edge test to split the lights bias from outline
  error (N11).

## Sweep 2: possible inaccuracies

- "Real side" is the camera outline itself; every "real" distance carries its unknown error, up to about 3 cm.
- The 24 % of robot-time lost is an upper bound: "edge reasons" are matched by words in `zeros.csv`, "no curve fits"
  can also come from other robots, and night-against-today includes the e26 changes.
- The rebuilt night map lacks the 349 older cells; its column is a lower bound of the loss.
- `motion.csv` positions are believed, not camera, positions; each row stands for 1.98 s at night and 1.18 s today.
- Today's 0-15 cm band holds 61 robot-seconds: too few to read anything from.
- The night report's heading of about 112 deg for the hang is an estimate (70-130 deg).
- Chosen-not-derived numbers this audit touched: `CELL_CM` 2.5 and `GROW_CM` 20 (DOE: no); `BOARD_AGREE_CM` 3 (no:
  derive from the outline's uncertainty); `SCALE_TOL` 0.06 (no: derive from the standard error); `CAM_EDGE_BIAS` 5
  (yes); `BIAS_ALPHA` 0.05 and `BIAS_MAX_CM` 8 (no); the 10 cm "phantom" and 30 cm "middle" cuts in this audit (no:
  report choices); p = 1 in 1,000 (Nick's).

## Questions for Nick

**Substantive**

1. Is the side-line design (each table side as a line the fleet keeps re-fitting from every signal) the right
   direction, or the evidence grid (A)? Recommended: lines plus the camera re-check (E).
2. May the quick fixes go first? The first closes a safety gap: identity drives think the board is 20 cm bigger.
3. Should evidence be able to move a side outward (finding a board bigger than the clicks)? That means a robot probing
   past the clicked edge, slowly, its edge guard on.
4. What should a fall cost at each site? The home step costs a hang; the school drop a fall. Today both are 1.0.

**Other**

5. Has anything near the home board moved since 4 Dec morning (a camera mount, the board)?
6. Could you lay a tape along the y = 122 and y = 0 sides once and say where they fall in a picture? That settles N11.
7. Is a 1-2 h home run with probing on acceptable for gathering data on the new area model?

## Appendix A: scripts

`python3 -I docs/audits/usable-area/area_audit.py REPO MORNING NIGHT TODAY docs/screenshots/2026-12-05 E27_CHECKOUT`
prints `area_audit_output.json` and draws the four charts.

## Appendix B: detail

- **Drop chain:** 349 cells from older runs, locations not logged; the 4 Dec morning added 245, among them a strip at
  (10.2, 22.6) heading -106 deg, 22 cm inside the board; the night added 152 cells, 4 strips off the board while
  Right's wheels spun; drops were felt at 5730-8221 s.
- **e27 margins at home:** path 16.4 cm; stops 17.1-18.3 cm (e08: 14.1-15.1). At school: 11.4 cm; 12.1-13.3 cm. For
  1 in 100 / 1 in 10,000 at home, 10 cm/s: 15.9 / 19.5 cm.
- **Camera disagreement by side, night (median, 95th percentile):** y_max 0.69, 2.54; x_max 1.25, 3.47; y_min -0.75,
  2.73; x_min -1.2, 2.34 cm.
- **School inputs:** corner tags 20-23, side tags 24 and 25 (`ref_tags`); typed table size; typed keep-out plates;
  `edge_in_cm` 13; readable map for free roam; edge guard mode 2.
