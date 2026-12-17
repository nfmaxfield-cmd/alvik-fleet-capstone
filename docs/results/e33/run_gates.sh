#!/bin/bash
# run_gates.sh: e33 against e32's way (e33's code with every e33 switch on its old way, firmware 2026-12-11e32),
# 3 robots and 1 robot, seeds 1-6, two at a time
G=/home/claude/work/e31repo/docs/results/e33/gate.sh
OLD="MIRLT_HDCHECK_UNSTICK=0 MIRLT_ROAM_ALARM=0 MIRLT_STALL_CMD=0 MIRLT_OLD_CLOCK=e32 MIRLT_HEADING_SOURCES=0 MIRLT_PARKED_REID=0 MIRLT_SLIP_TILT=e32 MIRLT_OFFPLAN_SCATTER=0 MIRLT_CAM_BIAS_TRACK=0"
for ROB in 3 1; do for s in 1 2 3 4 5 6; do
  for cfg in e33 e32w; do
    if [ $cfg = e33 ]; then bash $G e33 $s $ROB 2026-12-12e33 X=1 &
    else bash $G e32w $s $ROB 2026-12-11e32 $OLD & fi
    while [ $(jobs -r | wc -l) -ge 2 ]; do sleep 1; done
  done
done; done
wait
echo ALLDONE
