# Rules audit: the MIRLT standing rules, 10 Dec 2026

**Measured** = read from the repo, logs, reports or `docs/audits/rules-audit/tally_output.json`. ***Claude's reading***
= my own conclusion; nobody on the team has checked it. Repo at `34424cc` (e28 merged), tallies at `e2fbd91`. Nothing
was run on robots, Pis or cameras.

## Premise

Nick asked for an audit of the project's standing rules: which are out of date or now cost more than they give, and
which new rules are worth adding. In scope: the 11 rules in CLAUDE.md; the rules built into
`docs/how-to/safety-group.md` and the goal and targets in `docs/build-plans/e26-plan.md`; the earlier rules audits
(`build-reports/e02-oct29-rules-audit.md`, `audits/2026-11-07/B-rules.md`); and the 10 working rules Nick has given in
chat. Evidence: the real runs (home 13 Nov, 4 Dec morning and night, 5 Dec morning (e26) and 5 Dec 4 h, the school
reports), the build reports e22-e28 and the audits, the time tracker and the git log.

## Data

**1. What the rules produced (measured)**

| Measure | Value | Source |
|---|---|---|
| Safety switches | **191** (e24: 23, e25: 30, e26: 25, e28: 14 added); 34 used only by Visit points / missions; 3 read by no run | tally; e26 audit F5 |
| Switches named in no test | 49 of 191 | tally (text match) |
| Real runs that set any switch to its old way | none found; every run log says "every switch on its automatic default" | results/, session-notes/ |
| Fleet code | `tools/fleet/*.py` 76,311 -> 89,145 lines since 12 Nov; deletions are 3-4 % of additions in every gap between real runs | tally; git |
| Code changed between real runs | 13 Nov -> 4 Dec: 15,274 lines; 4 Dec morning -> night (e25): 6,125; night -> 5 Dec morning (e25b, e26): 4,230; morning -> 4 h (e26d): 941; 4 h -> now (e28): 3,144 | tally |
| Build cost | e24 9 h 45 m (4 h 30 m machine time); e26 about 250 simulator runs; e28 about 300 runs and 9 h before its fix pass; each full fleet suite run takes 31-36 min | time-tracker.md |
| Screenshots | 848 files, 158 MB of a 180 MB `.git`; 444 (52 %) used in some doc other than the index; 66 over 500 KB | tally |
| DOE backlog | 246 open, 9 done; "chosen" appears 796 times in `tools/fleet/*.py` | tally |
| Heat tracker | 42 rows; the home Pi never throttled after the cover came off (11 Nov); every home reading since says "heat did not decide" | heat-tracker.md |

**2. Simulator against the real board (measured)**

| Claim | Simulator | Real |
|---|---|---|
| Driving share, e25 | 64 % | 18.6 % (4 Dec night) |
| Driving share, e26 (night simulator fitted to the night's own drift and delays) | 52-61 % | **59.6 %** (5 Dec, 20 min, 2 robots); **37.3 %** (5 Dec 4 h, 3 robots) |
| Planner pass | 0.05 s (e26); e28 gate 0.003 s, marked "PASS (not meaningful)" | 1.52 s; 2.3 s with two robots roaming, 3.4 s with three |
| e26 audit's go-condition: dry-run planner median under 250 ms | 229 ms (pass) | 1.5 s on the run that followed |
| Wheel readings (RAW) | read up to 50 % high on some rows until e28; fixing it moved the night baseline by 2.7 points and made 4 hand-move seeds fall | realism against real RAW never measured |
| e28 cases ob_side, wrong_pos, hd_hazard | 3/3 before **and** after: they don't reproduce the 5 Dec failure | those fixes rest on unit tests |

**3. What the rules did on the board (measured unless marked)**

- **Never still.** Came out of 13 Nov, when two robots were held 3 h 29 m and 3 h 12 m while the camera saw them. On
  5 Dec (4 h): Right's 2 cm rescue out-and-backs walked its middle from 10 cm to -0.5 cm from the side over 8 min, and
  it hung (979 s); Center's 95-min hang began with a creep that turned it -89 deg on the spot, 8.8 cm from the side;
  Left made 1,927 creeps and 0 roaming moves for 3 h; Right's side-low hang got one move in 2 h, because the creep is
  switched off while tilted (`HANG_GROW`): a switch interaction overriding the rule.
- **Hangs.** 3 hangs on 5 Dec, 13,911 of 43,200 robot-seconds (32 %). In 2 of 3, a wrong own position was kept while
  the camera's correct one was refused ("not its sighting").
- **Identity guard.** 0 of 335 (night) and 0 of 27 (4 h) poses set onto another robot's body: built for that, and it
  delivered. It also held back correct camera re-seeds (Right 126-137 s on 5 Dec morning, 15-28 cm off; Left at 552 s
  before passing 4.7 cm from a side; in the simulator a robot turned 117 deg was refused its own sightings for 140 s,
  fixed in e28).
- **Never give up and the error sum.** Measured dead reckoning stays within half a body 99 % of the time only to about
  5-10 cm blind, and the camera's own noise is already 3.7-3.9 cm at 99 %. The run's own drift estimate was 15-20 times
  the measured one (night N10). Wheel slip went the other way: 137 cm of wheel turning while Center stood still put its
  belief 156 cm off with a 97 cm bubble, which froze Left and Right for 36 min.
- **Click-to-locate hand-off.** No real-run report shows a click. 169 "please lift" requests went unanswered on the
  4 Dec night. Hand moves were found automatically in 13-20 s on 5 Dec, against 593 s on 4 Dec.
- **Discover, don't pre-map.** Discovered drop marks piled up (2,181 -> 3,712 -> 4,700 cm2) and never decayed: on the
  4 Dec night the believed edge was a median 14.6 cm away against 49.3 cm real. The board outline is still typed plus
  clicked and never re-checked.
- **Chosen numbers that decided real outcomes:** `TILT_PITCH_SHARE` 0.5 -> Right's 2 h skip; the edge guard's 11 cm
  bottom range -> 1,564 refused forward escapes; `ALIVE_S` 3 s -> 11 watchdog cuts; `ARC_FIT_CI` 0.03 -> curve
  calibration never saved; drift cap 1.00 cm per cm against about 0.05 measured; drop strip 30 cm deep -> phantom edges.
  Each carried a DOE note; none of those DOEs has run.
- **Calibration.** Every robot's gyro misses 6-8 % of each turn, yet Center and Right ran on 1.0. Center's tilt level,
  kept since power-on from an earlier run, gave a false 88.7 deg tilt; it sat out the 5 Dec morning and Right was stuck
  against it for 464 s.
- **Switch interactions.** e26: "the hand-move cases are chaotic: any one switch flips which seeds pass" (4 bisect
  rounds). e28: "the falls come from e28's switches together". The 4 h `HANG_GROW` case above.
- **Switches that paid off.** The per-camera verdict shipped off after 25 runs showed 8 falls against 3 (e21b);
  smooth corrections shipped off after 42 pose sets onto another body (e26); `MIRLT_OLD_FW` added and set to refuse
  (e26b); each build's before/after tables come from one code tree.
- **Independent audits.** The e23-e26 audits each found real faults (e.g. the frames process blocking the planner for
  up to 2 s; old firmware running e26's planning unflagged; a hand-moved robot hung at an edge). There is **no
  independent audit of e28**; it was merged after its own fix pass.
- **Short real check.** The 5 Dec 20-min run found Center's stale level and the parked-robot gap, fixed in e26d before
  the 4 h run. It ran only 2 robots, so it missed the three-robot planner jump (0.11 s with one robot -> 2.3 s with two).
- **Sweeps.** The 4 h report's Sweep 1 became e28's simulator cases almost one for one. Some Sweep 2 items repeat
  without action (the wheel factor "not re-measured" in 3 reports in a row; the camera's edge line against a ruler in 2).
- **RFID.** Not an input anywhere; the rule costs one line per report.

## Conclusion

1. **The rules mostly aimed at the right problems and fixed them**: hours-long holds gone, no robot swapped onto
   another, no falls, driving from 4 % to 60 % on a short run. (measured)
2. **Since late November the biggest losses come from the rules' own side effects**: safety moves sent toward edges
   (never still); correct camera readings refused (identity guard); discovered beliefs that never expire (drop marks);
   an error sum too big when wheels grip and wrong when they slip; 191 switches whose combinations nobody can test.
   (*Claude's reading*, on measured spans)
3. **The simulator decides merges, but its realism is unchecked except once**; that once (e26's fitted night
   simulator) it predicted the real driving share well. (*Claude's reading*)
4. **Builds are large and real runs are few**: about 4,000-15,000 lines and 14-30 switches between real runs, none since
   5 Dec. Failures are hard to attribute, and untested code piles up. (*Claude's reading*)
5. **Three rules have lapsed**: RFID for Jay-Sun, Visit points as a live program, and "one program at every site",
   which isn't true yet (`run_plan` still runs school Visit points). (measured)

## Recommendations

### Rule verdicts

| # | Rule | Verdict | One-line reason |
|---|---|---|---|
| 1 | Screenshots | **Amend** | Real-run pictures carry the reports; 48 % of build pictures are used by no doc; 158 MB of a 180 MB repo |
| 2 | Heat tracker | **Amend** | Valuable at school; "did not decide" in every home run since 11 Nov |
| 3 | Keep features, switch them off | **Amend** | Enabled real A/B tests, but nothing is ever retired: 191 switches, 3 % deletions |
| 4 | Discover, don't pre-map | **Amend** | Discovery worked; features that never expire caused the phantom edges |
| 5 | Observe, then trust | **Amend** | Right goal; no rule for which source wins, so the belief beat the camera near edges |
| 6 | Never still | **Amend** | Ended hours-long holds; its moves near sides started 2 of 3 hangs on 5 Dec |
| 7 | Safety group | **Amend** | One place works; 191 switches and their interactions cannot be tested |
| 8 | Jay-Sun's RFID data | **Retire** | Jay-Sun is done; RFID has never been an input |
| 9 | Derived, risk-based thresholds | **Amend** | 246 DOEs open, 9 done; chosen numbers decided the 2 h hang |
| 10 | Never give up, blind-error sum | **Amend** | The sum must come from the measured per-robot curve; slip or tilt make it invalid |
| 11 | Click-to-locate hand-off | **Amend** | Never used on a real run; unattended runs need a notification |
| 12 | e26 goal (plug and play) | **Keep** | Still the right goal |
| 13 | e26 targets | **Amend** | "Half a body 99 %" can't be met as written; targets miss hangs and hand-touches |
| 14 | Independent audit every build | **Amend** | High yield, but e28 merged without one; audits haven't checked simulator realism |
| 15 | Every behaviour change behind a switch | **Amend** | Same as 3 and 7 |
| 16 | Simulator and logs-only work without asking | **Keep** | Cheap and productive |
| 17 | Report shape and two sweeps | **Amend** | Sweep 1 works; repeated Sweep 2 items go nowhere |
| 18 | Charts state measure, source and a plain sentence | **Keep** | Low cost; reports read well |
| 19 | Never give up or stop without a measured reason | **Keep**, with N9 | 12,042 s "unexplained" on the night shows the reason must be logged |
| 20 | One program at every site | **Amend** | Not true yet: `run_plan` still runs school Visit points |
| 21 | Visit points no longer built | **Keep**, and freeze | 34 mission-only switches still sit in every page and test |

### Exact wording for the amended rules (*all wording is Claude's*)

**1. Screenshots.**
> Every real-run analysis saves its charts and the pictures that show its problems. A build saves pictures only of what
> changed on a screen (Mission Control, Live lab, terminal output a person reads) and of problems it finds. Pictures are
> under 300 KB (JPEG or reduced-colour PNG). One index line per picture, appended. No minimum count per build.

**2. Heat tracker.**
> Every real session's analysis runs `heat_tracker.py`. It always appends its row. It writes a chart and a "Readings"
> paragraph only when the session hit the soft limit or throttling, or a new highest temperature, for that Pi.
> Otherwise the reading is one line: "no heat flag".

**3 and 15. Keep features, switch them off.**
> A new method never deletes the old one: the old code stays and stays runnable. A safety-relevant behaviour change
> goes behind a switch for at least two real runs. After its default has held through 2 real runs and 3 builds without
> its old way being used on the board or needed in a before/after, its switch folds into its build's era bundle:
> `MIRLT_AS_OF=<build>` brings back every old way from after that build at once. The switch's row moves to the Safety
> group page's appendix and out of Mission Control's box; its old code stays. Tests cover the current defaults, plus
> each era bundle once.

(2 and 3 are chosen; a DOE isn't sensible for a process rule; review after a month.)

**4. Discover, don't pre-map.** Add after the first sentence:
> Every discovered feature (a drop mark, a keep-out, a surface patch, a scale) carries its evidence and confidence, and
> fades unless a later run confirms it. A camera track crossing it clears it. A feature found on an unconfirmed heading
> is never saved. Hand-typed inputs that remain (today: the board size and the four corner clicks) are listed in one
> place as known exceptions, and each run checks them against the camera.

**5. Observe, then trust.** Add as point (6):
> When sources disagree near an edge, the estimate that puts the robot nearest the edge governs edge checks (rule N7).
> Elsewhere the identity guard may delay a camera re-seed, but a refused sighting is re-tested by a small move within a
> few seconds, not ignored. Beliefs carried between runs or power-ons (tilt level, calibration, maps) are checked
> against a fresh reading at every start.

And change point (5) to:
> The simulator deliberately breaks the guesses, and its normal behaviour is checked against real logs before its
> results count (rule N1).

**6. Never still.** Replace the second sentence with:
> A held, unsure, lost or needs-a-hand robot keeps making small, slow moves toward its best guess of safety and of
> being found, scaled by its doubt. **No such move may end nearer any side within the margin, at any estimate (belief,
> camera, fused).** No turn on the spot where a corner could reach a side. A robot whose small moves make no progress
> (no new camera view, no drop in doubt) after a derived number of tries changes what it tries (heading check, a
> different direction, asking) instead of repeating them.

Keep "It's okay if they fall" for the home board (a step) only; at school (a raised table), use the school fall-risk
margin.

**7. Safety group.** Add:
> Mission Control's Safety box shows at most the switches a person might need on a run day. The rest live in the page's
> appendix and the era bundles (rule 3). A switch that no run reads is a bug in the build that added it.

**9. Derived thresholds and chosen numbers.** Add:
> Every real-run analysis lists the chosen numbers that decided robot-time or safety in that run, ranked by
> robot-seconds. The top three logs-only or simulator DOEs are run before the next build adds new chosen numbers. Board
> DOEs from that list go into the next session plan.

**10. Never give up.** Replace "the sum of its possible error" with:
> its measured error, from its own per-robot 99 % dead-reckoning curve on this surface plus the camera's noise floor
> (odo_trust).

and add:
> The sum is invalid while the robot is tilted, or while its wheels turn and the camera sees it stand still (slip).
> Then its position is the camera's, and its doubt is the camera's.

**11. Click-to-locate.**
> A robot that needs a hand is first found again automatically (lift search, whole-board search for the sighting no
> robot has claimed). The click hand-off stays as an option. In an unattended run, the robot notifies Nick (rule N8)
> instead of waiting for a click.

**13. e26 targets.** Replace "position known to half its body width 99 % of the time" with:
> within half a body of the overhead camera 99 % of camera-seen time (camera noise counted); blind distance limited by
> each robot's measured 99 % curve.

and add:
> per 4-hour, 3-robot home run: 0 falls; hang time under 1 % of robot-time [chosen]; hand-touches per robot-hour
> reported.

**14. Independent audit.** Add:
> No merge to main before the audit. The audit checks simulator realism (N1) and that each gate reproduces its real
> failure (N2), and states which claims rest only on unit tests.

**17. Sweeps.** Add:
> A Sweep 2 item that appears in two reports in a row goes into the next session plan as a task, or is closed with a
> reason.

**20 and 21. One program; Visit points.**
> School runs use the free roam with the school's site settings. `run_plan` and Visit points are frozen as of e28
> behind one switch (`MIRLT_VISIT_POINTS`, off). They get no new switches and only one smoke test per build. Their 34
> mission-only switches leave the Safety box.

### New rules (*all proposed by Claude*)

| # | Wording | Why (evidence) | Cost | How to check |
|---|---|---|---|---|
| N1 | **Simulator realism before gates.** Before a simulator gate counts, run the fault-free simulator at the newest real run's robot count and compare five measures with that run: driving share, planner pass (with the measured Pi factor at that robot count), fix delay, RAW wheel rows, and the 99 % dead-reckoning curve. Any measure outside the run-to-run spread marks the gates it feeds "not meaningful": they can neither pass nor block a merge. | e25's 64 % against 18.6 % real; planner 0.003-0.05 s against 1.5-3.4 s; the RAW model wrong until e28; the one fitted simulator predicted 59.6 % well | One logs-only script run per gate round | Each gate table has a "realism" column |
| N2 | **A gate must fail before the fix.** A case written for a real failure counts only if at least one seed fails on the code before the fix; otherwise it is labelled "does not reproduce" and the fix rests on unit tests plus the next real run. | ob_side, wrong_pos and hd_hazard 3/3 before and after | Harder simulator cases at times | Every gate's "before" column shows a failure |
| N3 | **Short real check before long runs.** Before any unattended run over 1 h on new code or firmware, a 20-minute real run with every robot that will be in it. The long run starts only if: all calibrated, 0 hangs, planner pass on the Pi under its gate, no robot standing past its derived limit. | The 5 Dec morning found 2 faults fixed before the 4 h run; with 2 robots it missed the three-robot planner jump | 20 min of board time plus about 30 min of analysis | The long run's report cites the check's pass |
| N4 | **Changes must be attributable.** Every behaviour change logs one line, with its switch name, each time it acts, so the next real run's report can say per change: worked / didn't trigger / failed. Between real runs, at most one change per failure mode. | The night report's per-fix verdict table worked from log signatures; the e26 and e28 interactions couldn't be bisected | A log line per change | The real-run report has the per-change table (*Claude's alternative to strict "one change at a time"*) |
| N5 | **Stop building and run.** After a real run, the next build fixes only that run's top 5 losses by robot-time or safety, plus anything Nick names. When their gates pass (N1, N2), the build stops and a real run is scheduled; nothing new starts before that run's report. | 5 days without a real run since 5 Dec; e28 grew from 7 items to 24 commits | Some findings wait a run | The build report's premise lists the top 5 it addresses |
| N6 | **Build-size budget.** A build adds at most 10 behaviour changes [chosen; review after 3 builds]; if more are needed, split them with a real run between. | e24 23, e25 30, e26 25 switches; chaotic hand-move seeds; e28's falls needed two switches at once | More real runs | Switch count added per build in the report header |
| N7 | **Evidence wins near edges.** Within the margin of any side, a robot plans with the estimate (belief, camera, fused) that puts it nearest the side; a disagreement is settled by a small inward test move. | 2 of 3 hangs on 5 Dec; Left's 4.7 cm pass. Built in e28 but not yet tested on the board | Some extra caution near sides | Each real run counts passes inside half a diagonal where belief and camera disagreed; target 0 outside hangs |
| N8 | **Unattended runs notify.** A robot that needs a hand (hung with no freeing move within its derived limit, lost while the camera sees it, or held) sends Nick one notification, repeated at a derived interval. Reports count hand-touches per robot-hour. | 42 min and 2 h hangs with nobody told; 169 unanswered requests | Building a notifier | The hand-touch count in every real-run report |
| N9 | **Every zero-speed second has a reason.** "Unexplained" over 1 % of robot-time [chosen] is a bug for the next build. | 12,042 s (27.9 %) on the 4 Dec night; 3 % on 5 Dec | A log reason per stand | The stoppage table in every report |
| N10 | **Calibration persists and is always learned.** Every calibration value (wheel and gyro scale, curve scales, tilt level, pitch sign) is learned from clean stretches, saved per robot and surface with its uncertainty, loaded at every start, and checked against a fresh reading at every start; re-learned if they disagree. No all-or-nothing save rule. | Gyro off 6-8 % on all robots but run at 1.0; `ARC_FIT_CI` never saved; Center's stale level. Built in e28 | Already mostly built | The start log lists each value's source and age |

## Sweep 1: new tests that may now be needed

- A realism script: fault-free simulator against the newest real run on N1's five measures.
- The gate runner fails a case that passes on the "before" code (N2).
- Era bundles: `MIRLT_AS_OF=e25b` gives the same simulator run as e25b's code on one seed.
- A unit test: every Safety switch is read by some run.
- A simulator case: creep and rescue moves 10 cm from a side over 30 min; pass if the middle never gets nearer the
  side (needs a simulator that reproduces the 5 Dec walk, N2).
- The notifier fires on a simulated 5-min hang (N8).
- The stoppage logger gives a reason for every zero-speed second in the night simulator (N9).
- The start compares a stored tilt level with a fresh reading (a robot powered on tipped, then put flat).

## Sweep 2: possible inaccuracies

- "No real run used an old way" comes from searching reports and session notes; the run folders' `run.json` files are
  not in the repo.
- Switches per build come from the first build named in each row's "Since" text.
- "Named in no test" is a text match; a test could set a switch through a helper. "Referenced from a doc" is a file-name
  match.
- Churn between runs uses commit-date windows; some e25b commits fall before the 4 Dec 23:18 window.
- The fleet code size counts top-level `tools/fleet/*.py` only.
- DOE backlog statuses come from the first status word in each row; 142 rows are headers or have no status.
- The 2-of-3-hangs attribution to the identity guard comes from the 4 h report and is partly that report's reading.
- Chosen numbers in these proposals: 2 real runs / 3 builds to fold a switch, 10 changes per build (DOE not sensible,
  review after a month); the 20-min check and the 1 % hang and unexplained marks (set from the next three real runs'
  spread); 300 KB picture cap; top 5 losses and top 3 DOEs.

## Questions for Nick

**Substantive**

1. Folding old switches into era bundles (`MIRLT_AS_OF=e25b`) keeps every old feature's code and its way back, but
   takes the per-switch row out of Mission Control. Does that fit "never remove features"?
2. May e28 get its independent audit before the next run, or should the 20-minute real check (N3) stand in for it?
3. N5 and N6: run e28 on the board now, before any e29 work? Is a cap of 10 behaviour changes per build acceptable?
4. "It's okay if they fall": home board only (a step), with the school using its fall-risk margin? Or both sites?
5. Notifications for unattended runs: a phone push (needs an outside service, such as ntfy) or a sound from the Pi?
6. Retiring the RFID rule: please confirm with Jay-Sun. RFID would become an optional input behind one switch, off
   until a camera-truth test shows it helps; his access to the raw data stays.
7. e26 targets: replace "half a body 99 %" with the camera-relative wording plus a hang and hand-touch target?

**Other**

8. Build pictures only for screen changes and problems, compressed under 300 KB?
9. Heat tracker down to one line when nothing flags?

## Appendix A: per-rule detail (meant to achieve -> cost / delivered)

- **Screenshots (26 Oct).** Meant so pictures can be shown to others. Delivered every real-run report's charts and
  overhead pictures. Cost: 848 files, 158 MB; 52 % used by a doc; e24 alone made 35 pictures.
- **Heat tracker (26 Oct).** Meant to find heat limits. Delivered: cover on = throttled 12 % (11 Nov); the school Pi has
  no headroom. Cost: a row, chart and paragraph per run, all "did not decide" at home since.
- **Keep features (2 Nov).** Meant to never lose a working method. Delivered: before/after tables, defaults reversed by
  data, firmware rollback switches. Cost: tests re-pinned to old switches in e26 and e28; firmware-version pins that
  broke after e26d; 3 switches that do nothing; old firmware silently running new planning (e26 F1); code only grows.
- **Discover (5 Nov).** Meant for plug and play on unknown surfaces. Delivered: readable-area and camera discovery, lift
  search. Cost: drop marks that never decay; the outline still hand-made.
- **Observe, then trust (5 Nov).** Delivered: tilt sign confirmed by two sensors; the stale level found. Cost: no
  precedence rule, so the belief beat the camera near edges.
- **Never still (12 Nov).** Meant to end hours-long holds. Delivered: held time 33.6 % -> 15.2 % -> 1.0 %. Cost: 5 Dec
  hangs from creeps and out-and-backs near sides; 1,927 creeps without progress; disabled by `HANG_GROW` while tilted.
- **Safety group (12 Nov).** Delivered: one table, one page, logged in each run. Cost: 191 rows; tests and interactions.
- **RFID (10 Nov).** Delivered: no interference. Cost: about nil; now obsolete.
- **Derived thresholds (10 Nov).** Delivered: the school margin from fall risk, the tilt-escape cap, derived blind
  limits. Cost: chosen numbers still decide outcomes; DOEs not run.
- **Never give up / error sum (10 Nov).** Delivered: blind-path planning, odo_trust. Cost: the estimate was 15-20 times
  too large; blind to slip.
- **Click hand-off (10 Nov).** Delivered nothing measurable on the board. Cost: a code path
  (`freeroam_core.py:11001-11046`) and its tests.
- **Chat rules.** Audits, sweeps, report shape and charts: as in Data 3. "Without asking" produced the virtual-dropout
  and steady-error analyses.

## Appendix B: files

- `docs/audits/rules-audit/tally.py` (v1, `python3 -I tally.py <repo>`) and `tally_output.json`, commit `e2fbd91`.
- Main sources: `docs/results/home-2026-12-04-night/report.md`, `home-2026-12-05-e26/report.md`,
  `home-2026-12-05-4h/report.md`, `home-2026-11-13/report.md`; `docs/build-reports/e28-failure-chains-and-steady-error.md`,
  `e26-tracking-and-planning.md`; `docs/audits/e26-audit.md`, `usable-area-audit.md`; `docs/time-tracker.md`;
  `docs/results/heat-tracker.md`; `tools/fleet/safety_group.py`.
