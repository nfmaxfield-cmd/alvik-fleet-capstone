#!/bin/bash
# usage: gate.sh TAG SEED ROBOTS FW [extra env K=V ...]   (e33: every real fault on, plus the e33 cases)
TAG=$1; SEED=$2; ROB=$3; FWV=$4; shift 4
OUT=/home/claude/work/e31repo/docs/results/e33/gates
mkdir -p $OUT
cd /home/claude/work/e31repo/tools/fleet
env "$@" python3 coord_bench.py run --seed $SEED --minutes 20 --robots $ROB --cam-lag 0.55 --floor-fault 10.5,16.0,0.01 \
  --dead-camera 0.6:18 --e32-faults --e33-cases --fw $FWV --json $OUT/$TAG-r$ROB-s$SEED.json > $OUT/$TAG-r$ROB-s$SEED.txt 2>&1
