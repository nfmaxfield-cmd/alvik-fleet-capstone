#!/bin/bash
# e27: the e26 night simulator (home only: the 4 Dec night's drop map), 4 seeds x 30 min, before (main 3f31a52) and
# after, firmware 2026-12-04e25; one run at a time, after gates.sh has finished. Changelog: e27-night-2026-12-05a.
OUT=${1:-logs/e27/night}; BEF=${2:-/tmp/e27before/tools/fleet}; WAIT=${3:-}
cd "$(dirname "$0")/../../.."
[ -n "$WAIT" ] && while [ ! -f "$WAIT" ]; do sleep 30; done
mkdir -p "$OUT"
for sd in 1 2 3 4; do
  [ -f "$OUT/after/nightafter-$sd.json" ] || python3 tools/fleet/e26_sim.py run night --seed $sd --fw 2026-12-04e25 --out "$OUT/after" --tag after > /dev/null 2>&1
  [ -f "$OUT/before/nightbefore-$sd.json" ] || python3 tools/fleet/e26_sim.py run night --seed $sd --fw 2026-12-04e25 --out "$OUT/before" --tag before --code $BEF > /dev/null 2>&1
done
echo done > "$OUT/DONE"
