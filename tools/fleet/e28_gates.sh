#!/bin/bash
# e28 gate runs (simulator only), one at a time, resumable: a run whose output exists is skipped.
#   tools/fleet/e28_gates.sh OUT [BASE_CODE]     (BASE_CODE: main's tools/fleet before e28, for the planner timing)
# "before" = this code with every e28 switch at its old value on the robots' firmware now (2026-12-04e25); "after" =
# the defaults on firmware 2026-12-09e28.
# Changelog: e28-gates-2026-12-09a first version. b: night seeds 1-3 against e26d's own code (BASE) on the firmware now.
#   c (10 Dec): the night folder is made first (without it each night run's log could not be opened and the night
#   gate was skipped without a word).
OUT=${1:-logs/e28/gates}; BASE=${2:-}
cd "$(dirname "$0")/../.."
P=python3
OLD="MIRLT_SLIP_WATCH=off MIRLT_EDGE_WORSE=belief MIRLT_EDGE_SETTLE=0 MIRLT_RESCUE_EDGE=old MIRLT_HUNG_TRIES=hold MIRLT_TILT_HEADING=0 MIRLT_TILT_ESCAPE_EDGE=0 MIRLT_HEADING_HAZARD=0 MIRLT_STEADY_LEARN=off MIRLT_STEADY_SAVE=ci MIRLT_STEADY_PIECE=pi MIRLT_ID_SIG_TURNED=vector MIRLT_MOTION_SIGN=move"
NEW=2026-12-09e28; NOW=2026-12-04e25
mkdir -p "$OUT" "$OUT/night"
$P tools/fleet/e28_cases.py queue --cases tail_step,side_hang,slip_seen,ob_side,wrong_pos,hd_hazard --seeds 1-3 --fw $NEW --out "$OUT/after" > "$OUT/after.log" 2>&1
$P tools/fleet/e28_cases.py queue --cases tail_step,side_hang,slip_seen,ob_side,wrong_pos,hd_hazard --seeds 1-3 --fw $NOW --out "$OUT/before" --env $OLD > "$OUT/before.log" 2>&1
$P tools/fleet/e28_cases.py queue --cases steady --seeds 1-3 --fw $NEW --out "$OUT/after" >> "$OUT/after.log" 2>&1
for sd in 1 2 3; do
  d="$OUT/night/after-$sd"; [ -d "$d" ] || $P tools/fleet/e26_sim.py run night --seed $sd --fw $NEW --out "$d" > "$d.log" 2>&1
  if [ -n "$BASE" ]; then d="$OUT/night/e26d-$sd"; [ -d "$d" ] || (cd "$BASE/../.." && $P tools/fleet/e26_sim.py run night --seed $sd --fw $NOW --out "$d" > "$d.log" 2>&1); fi
done
$P tools/fleet/e25_cases.py queue --cases pair_hand,carry_edge --seeds 1-8 --fw $NEW --out "$OUT/e25-new" > "$OUT/e25-new.log" 2>&1
$P tools/fleet/e25_cases.py queue --cases tip_nose_11.5,tip_tail_11.5,tip_corner_11.5 --seeds 1-4 --fw $NEW --out "$OUT/e25-new" >> "$OUT/e25-new.log" 2>&1
for sd in 1 2 3 4 5; do for at in 89,40 61,61; do f="$OUT/parked/parked-$at-$sd.json"; mkdir -p "$OUT/parked"
  [ -f "$f" ] || $P tools/fleet/e26d_parked_case.py --seed $sd --minutes 4 --at $at --json > "$f" 2>/dev/null; done; done
$P tools/fleet/e25_cases.py queue --cases roam --seeds 1 --fw $NEW --out "$OUT/roam" > "$OUT/roam.log" 2>&1
[ -f "$OUT/planner-after.txt" ] || $P tools/fleet/e28_planner_profile.py --robots 1,2,3 --minutes 4 --fw $NEW > "$OUT/planner-after.txt" 2>&1
[ -n "$BASE" ] && { [ -f "$OUT/planner-before.txt" ] || $P tools/fleet/e28_planner_profile.py --robots 1,2,3 --minutes 4 --fw $NOW --code "$BASE" > "$OUT/planner-before.txt" 2>&1; }
echo done > "$OUT/DONE"
