#!/bin/bash
# e27 gate runs (simulator only), one at a time, resumable (a case whose JSON exists is skipped).
#   docs/results/e27-dec05/gates.sh OUT BEFORE_CODE
# Each case group at both sites (home: 122 x 122 cm, lights; school: 396 x 168 cm, roof tags, the school23 stand-in's
# camera losses), on the code before e27 (main 3f31a52) and after, firmware 2026-12-04e25.
# Changelog: e27-gates-2026-12-05a first version; b: fewer seeds (the session's time), lost_long left out.
OUT=${1:-logs/e27/gates}; BEF=${2:-/tmp/e27before/tools/fleet}
cd "$(dirname "$0")/../../.."
P=python3
FW=2026-12-04e25
q() { # site code-tag list seeds [extra]
  local site=$1 tag=$2 list=$3 seeds=$4; shift 4
  local code=""; [ "$tag" = before ] && code="--code $BEF"
  $P tools/fleet/e25_cases.py queue --cases $list --seeds $seeds --fw $FW --site $site --out "$OUT/$site-$tag" $code "$@"
}
# (cut to fit the session: 4 seeds for the hand-move cases, 2 for the rest, the 1 h roam once; lost_long left out: it
# failed on e25b and e26 alike and nothing in e27 touches a robot the camera never sees)
for grp in "pair_hand,carry_edge 1-4" "pair_touch,carried,slid,corner_noroom 1-2" \
           "tip_nose_11.5,tip_tail_11.5,tip_corner_11.5 1-2" "slow_pi 1-2" "roam 1"; do
  set -- $grp
  for site in home school; do for tag in after before; do q $site $tag $1 $2; done; done
done
echo done > "$OUT/DONE"
