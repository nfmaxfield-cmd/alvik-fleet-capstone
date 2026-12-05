#!/bin/bash
# e27: seeds 5-8 of the two hand-move cases at both sites, before and after (the first 4 seeds showed 4 failures after
# against 1 before; one traced to a heading 125 deg wrong after the carry). Runs after night.sh; one at a time.
# Changelog: e27-extra-2026-12-05a first version.
OUT=${1:-logs/e27/gates}; BEF=${2:-/tmp/e27before/tools/fleet}; WAIT=${3:-}
cd "$(dirname "$0")/../../.."
[ -n "$WAIT" ] && while [ ! -f "$WAIT" ]; do sleep 30; done
for site in home school; do for tag in after before; do
  code=""; [ "$tag" = before ] && code="--code $BEF"
  python3 tools/fleet/e25_cases.py queue --cases pair_hand,carry_edge --seeds 5-8 --fw 2026-12-04e25 --site $site --out "$OUT/$site-$tag" $code
done; done
echo done > "$OUT/EXTRA_DONE"
