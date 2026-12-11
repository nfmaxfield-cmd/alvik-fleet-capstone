#!/bin/bash
# many.sh TAG FW "SEEDS" [env...]: runs seeds two at a time
TAG=$1; FWV=$2; SEEDS=$3; shift 3
set -- "$@"
for s in $SEEDS; do
  FW=$FWV /tmp/e32/gate.sh $TAG $s "$@" &
  while [ $(jobs -r | wc -l) -ge 2 ]; do sleep 1; done
done
wait
