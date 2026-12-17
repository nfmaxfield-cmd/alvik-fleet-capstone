#!/bin/bash
# e37 full suite, one test file at a time; each file's last line appended as it finishes (as e35's)
cd "$(dirname "$0")/../../.."
OUT=docs/results/e37/suite_raw.txt
echo "e37 full suite, one file at a time ($(date))" > $OUT
export MIRLT_CONF_DIR=/tmp/e37/suiteconf HOME=/tmp/e37/suitehome
mkdir -p $MIRLT_CONF_DIR $HOME
for f in tools/fleet/tests/test_*.py tools/pi/tests/test_*.py tools/site/tests/test_*.py; do
  r=$(timeout 1500 nice -n 10 python3 -m pytest -q -p no:cacheprovider "$f" 2>&1 | tail -1)
  echo "${f%.py}: $r" >> $OUT
done
echo "SUITE DONE $(date)" >> $OUT
