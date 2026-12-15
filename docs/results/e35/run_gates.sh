#!/bin/bash
# e35 gates (the e34 gate.sh, every real fault on, 20 simulated min): table8 6 robots at laptop speed (factor 1),
# home 1 and 3 robots as e34 ran them. Results in docs/results/e35/gates; compare with docs/results/e34/gates.
G=/home/claude/work/e31repo/docs/results/e34/gate.sh
export E34_OUT=/home/claude/work/e31repo/docs/results/e35/gates
mkdir -p $E34_OUT
run() { OUTF=$E34_OUT/$1-$4-r$3-s$2.json; [ -s "$OUTF" ] && return; bash $G "$@" & while [ $(jobs -r | wc -l) -ge 2 ]; do sleep 2; done; }
for s in 1 2 3 4 5 6; do E34_FACTOR=1 run e35L $s 6 table8 X=1; done
for s in 1 2 3 4 5 6; do run e35 $s 1 home X=1; done
for s in 1 2 3 4 5 6; do run e35 $s 3 home X=1; done
wait
echo ALLDONE
