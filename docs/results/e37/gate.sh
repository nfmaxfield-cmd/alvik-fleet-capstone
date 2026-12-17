#!/bin/bash
# e37 gates (simulator only). usage: gate.sh TAG ROBOTS SEED SITE(home|table8) MINUTES [--gate] [--env K=V ...]
# TAG before: the four e37 switches off (the code before e37); after: the defaults.
TAG=$1; ROB=$2; SEED=$3; SITE=$4; MIN=$5; shift 5
HERE=$(cd "$(dirname "$0")" && pwd); OUT=${E37_OUT:-$HERE/gates}; mkdir -p $OUT
SA=""; [ "$SITE" != "home" ] && SA="--site $SITE"
G=""; N=$TAG; [ "$1" = "--gate" ] && { G="--gate"; N="$TAG-faults"; shift; }
ENV=""
[ "$TAG" = "before" ] && ENV="--env MIRLT_YIELD_NOW=0 MIRLT_YIELD_LOOP=0 MIRLT_GIVE_WAY=0 MIRLT_LATE_CRAWL=0"
[ $# -gt 0 ] && ENV="$@"
cd $HERE/../../../tools/fleet
[ -s $OUT/$N-$SITE-r$ROB-s$SEED.json ] && exit 0
python3 e37_bench.py run --robots $ROB --seed $SEED --minutes $MIN $SA $G $ENV --json $OUT/$N-$SITE-r$ROB-s$SEED.json > $OUT/$N-$SITE-r$ROB-s$SEED.txt 2>&1
