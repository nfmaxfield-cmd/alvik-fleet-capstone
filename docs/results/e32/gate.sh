#!/bin/bash
# usage: gate.sh TAG SEED [extra env K=V ...]
TAG=$1; SEED=$2; shift 2
OUT=/home/claude/work/e31repo/docs/results/e32/gates
mkdir -p $OUT
cd /home/claude/work/e31repo/tools/fleet
env "$@" python3 coord_bench.py run --seed $SEED --minutes 20 --cam-lag 0.55 --floor-fault 10.5,16.0,0.01 --dead-camera 0.6:18 ${FAULTS:---e32-faults} --fw ${FW:-2026-12-10e29} --json $OUT/$TAG-s$SEED.json > $OUT/$TAG-s$SEED.txt 2>&1
