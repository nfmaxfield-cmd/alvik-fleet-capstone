#!/bin/bash
# e37: each kept switch alone (the other three off), 3 robots, home, seeds 1-2. Simulator only. Waits for the gate queue.
HERE=$(cd "$(dirname "$0")" && pwd); G=$HERE/gate.sh
while [ ! -f $HERE/gates/DONE ]; do sleep 10; done
A="MIRLT_YIELD_NOW=0 MIRLT_YIELD_LOOP=0 MIRLT_GIVE_WAY=0 MIRLT_LATE_CRAWL=0"
for s in 1 2; do
  $G only-yield-now 3 $s home 20 --env ${A/MIRLT_YIELD_NOW=0/MIRLT_YIELD_NOW=1} &
  $G only-yield-loop 3 $s home 20 --env ${A/MIRLT_YIELD_LOOP=0/MIRLT_YIELD_LOOP=1} & wait
  $G only-late-crawl 3 $s home 20 --env ${A/MIRLT_LATE_CRAWL=0/MIRLT_LATE_CRAWL=1} &
  $G with-give-way 3 $s home 20 --env MIRLT_GIVE_WAY=1 & wait
done
echo done > $HERE/gates/ABL_DONE
