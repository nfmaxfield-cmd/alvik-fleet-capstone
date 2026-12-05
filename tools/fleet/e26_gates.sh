#!/bin/bash
# e26 gate runs (simulator only), one at a time, resumable: a run whose JSON exists is skipped.
#   tools/fleet/e26_gates.sh OUT BEFORE_CODE        (BEFORE_CODE: e25b's tools/fleet, e.g. a git worktree of 8d78abb)
# Changelog: e26-gates-2026-12-05a first version. b: the regression lines name their firmware.
OUT=${1:-logs/e26/gates}; BEF=${2:-/tmp/e26/e25b/tools/fleet}
cd "$(dirname "$0")/../.."
P=python3
mkdir -p "$OUT"
night() { # tag case seed [extra args]
  local tag=$1 case=$2 sd=$3; shift 3
  [ -f "$OUT/$tag/$case$tag-$sd.json" ] || $P tools/fleet/e26_sim.py run $case --seed $sd --out "$OUT/$tag" --tag $tag "$@" > /dev/null 2>&1
}
cases() { # tag fw list seeds [extra]
  local tag=$1 fw=$2 list=$3 seeds=$4; shift 4
  $P tools/fleet/e25_cases.py queue --cases $list --seeds $seeds --fw $fw --out "$OUT/$tag" "$@" > /dev/null 2>&1
}
for sd in 1 2 3 4; do night before night $sd --code $BEF; night after night $sd; done
for sd in 1 2 3 4 5 6 7 8 9 10; do for c in yaw25 hdg100; do night g8before $c $sd --code $BEF; night g8after $c $sd; \
  night g8afteron $c $sd --env MIRLT_HEADING_LEG_CHECK=1; done; done
cases after-old 2026-11-05d pair_hand,carry_edge 1-8
cases after-new 2026-12-04e25 pair_hand,carry_edge 1-8
cases before-new 2026-12-04e25 pair_hand,carry_edge 1-8 --code $BEF
cases after-old 2026-11-05d tip_nose_11.5,tip_tail_11.5,tip_corner_11.5,slow_pi 1-4
cases before-old 2026-11-05d slow_pi 1-4 --code $BEF
cases after-old 2026-11-05d pair_touch,carried,slid,corner_noroom 1-3
cases after-new 2026-12-04e25 pair_touch,carried,slid,corner_noroom 1-3
cases after-old 2026-11-05d lost_long,roam 1
cases after-new 2026-12-04e25 roam 1
echo done > "$OUT/DONE"
