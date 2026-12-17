#!/bin/bash
# run_gates.sh CFGS SITES_ROBOTS SEEDS : e34 against e33's way (the e34 code with every e34 switch on its old way)
# e.g. run_gates.sh "e34 e33w" "home:1 home:3 table8:6" "1 2 3 4 5 6"
G=/home/claude/work/e31repo/docs/results/e34/gate.sh
OLD="MIRLT_OFFPLAN_STEER=0 MIRLT_EDGE_POLICY=home MIRLT_RAW_RATE=fixed MIRLT_NAMED_ROBOTS=0 MIRLT_LIGHT_DEGRADE=0"
for SR in $2; do SITE=${SR%%:*}; ROB=${SR##*:}; for s in $3; do for cfg in $1; do
  OUTF=${E34_OUT:-/home/claude/work/e31repo/docs/results/e34/gates}/$cfg-$SITE-r$ROB-s$s.json
  [ -s "$OUTF" ] && continue
  if [ "${cfg#e33w}" != "$cfg" ]; then bash $G $cfg $s $ROB $SITE $OLD & else bash $G $cfg $s $ROB $SITE X=1 ${E34_ENV} & fi
  while [ $(jobs -r | wc -l) -ge ${E34_J:-2} ]; do sleep 1; done
done; done; done
wait
echo ALLDONE
