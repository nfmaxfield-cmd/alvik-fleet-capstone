#!/bin/bash
# the e37 gate queue, two at a time (this machine has two cores). Simulator only.
HERE=$(cd "$(dirname "$0")" && pwd); G=$HERE/gate.sh
run2() { "$@" & }
for s in 1 3; do $G after 3 $s home 20 & $G after 3 $((s+1)) home 20 & wait; done
for s in 1 3; do $G after 2 $s home 20 & $G after 2 $((s+1)) home 20 & wait; done
for s in 1; do $G after 6 $s table8 20 & $G after 6 $((s+1)) table8 20 & wait; done
# (the queue below skips what is already there: gate.sh)
for s in 1 2 3 4; do $G before 3 $s home 20 & $G after 3 $s home 20 & wait; done
for s in 1 2 3 4; do $G before 2 $s home 20 & $G after 2 $s home 20 & wait; done
for s in 1 2; do $G before 6 $s table8 20 & $G after 6 $s table8 20 & wait; done
for s in 1 2; do $G before 3 $s home 20 --gate & $G after 3 $s home 20 --gate & wait; done
for s in 1 2; do $G before 1 $s home 20 & $G after 1 $s home 20 & wait; done
for s in 5 6; do $G before 3 $s home 20 & $G after 3 $s home 20 & wait; done
echo done > $HERE/gates/DONE
