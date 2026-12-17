#!/bin/bash
# e38 gates (simulator only; nothing real is driven): the speed-ladder calibration, then the same Visit points tour
# before (typed 15 cm/s, the two-speed stop lead: 16 Dec's way) and after (each robot's derived speed, the ladder's
# measured lead) on the school conference table. One run at a time (the simulator's ports are fixed).
# Version 2026-12-17e38. Changelog: 2026-12-17e38 first version.
#   bash tools/fleet/e38_gates.sh [out folder, default /tmp/e38-gates] [stops per level, default 12]
# The home board has no typed points, so Visit points (and with it the derived speed) does not run there yet:
# see the build report's "what's next".
set -u
OUT="${1:-/tmp/e38-gates}"; N="${2:-12}"
REPO="$(cd "$(dirname "$0")/../.." && pwd)"; cd "$REPO" || exit 1
mkdir -p "$OUT/after" "$OUT/before"
# the simulated robot: its wheels run down over 0.25 s after a brake, each brake's own +-30 % ([chosen] to give a
# speed-dependent overrun and scatter of the size the 16 Dec stops showed; not a measurement of a real robot)
COAST='--sim-arg=--stop-coast=*=0.25,0.3'
COMMON="--dry --site school-conference --tracking tags --robots auto --split auto --sim-robots 1 --motion stopturn --visit-chunk-cm 0 --feel-table skip --no-frames --no-run-exports --timeout-s 3000"
TOUR="P01,P13,P11,P13,P01,P11,P13,P01,P11,P01,P13,P11,P13,P01,P11,P13,P01,P11,P01,P13"
# a two-speed calibration's stop lead (what a robot had on 16 Dec), for both tours
echo '{"Alpha": {"stop_lead_cm": {"5": 1.25, "10": 2.5}}}' > "$OUT/after/stop_leads.json"
cp "$OUT/after/stop_leads.json" "$OUT/before/stop_leads.json"
python3 tools/fleet/mission_run.py $COMMON --visit-order "P01,P11,P13" --speed-ladder "$N" --session "$OUT/after/ladder" "$COAST" > "$OUT/ladder.txt" 2>&1
MIRLT_VISIT_SPEED=typed python3 tools/fleet/mission_run.py $COMMON --visit-order "$TOUR" --visit-speed-cms 15 --visit-dwell-s 2 --seed 2 --session "$OUT/before/typed15" "$COAST" > "$OUT/typed15.txt" 2>&1
python3 tools/fleet/mission_run.py $COMMON --visit-order "$TOUR" --visit-dwell-s 2 --seed 2 --session "$OUT/after/derived" "$COAST" > "$OUT/derived.txt" 2>&1
python3 tools/fleet/speed_ladder.py show --file "$OUT/after/speed_ladder.json" --site school-conference
python3 tools/fleet/e38_charts.py stats "typed 15 cm/s=$OUT/before/typed15" "derived=$OUT/after/derived"
