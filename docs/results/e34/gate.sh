#!/bin/bash
# usage: gate.sh TAG SEED ROBOTS SITE(home|table8) [extra env K=V ...]   (e34: every real fault on, plus the e33 cases)
TAG=$1; SEED=$2; ROB=$3; SITE=$4; shift 4
OUT=${E34_OUT:-/home/claude/work/e31repo/docs/results/e34/gates}
mkdir -p $OUT
cd /home/claude/work/e31repo/tools/fleet
SA=""; [ "$SITE" != "home" ] && SA="--site $SITE"
env "$@" python3 coord_bench.py run --seed $SEED --minutes ${E34_MIN:-20} --robots $ROB $SA --cam-lag 0.55 --floor-fault 10.5,16.0,0.01 \
  --dead-camera 0.6:18 --e32-faults --e33-cases --fw 2026-12-12e33 ${E34_FACTOR:+--factor $E34_FACTOR} --json $OUT/$TAG-$SITE-r$ROB-s$SEED.json > $OUT/$TAG-$SITE-r$ROB-s$SEED.txt 2>&1
