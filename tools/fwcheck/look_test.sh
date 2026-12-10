#!/bin/sh
# Host test of the calibration look's repeated readings (firmware/home_lab/look.h, namespace look; 2026-12-04e25):
# floor readings in 20 / 50 / 77 % of the frames with the camera's caps (it rolls; the rule before e25 skips), a real
# object in every frame (still blocked), no caps (the plain share), the live look after the turn.
#   sh tools/fwcheck/look_test.sh
# (2026-12-10rf) and the robot's own floor: the bands learned while spinning, left out of the live check.
# Changelog: 2026-12-04e25 first version (e25). 2026-12-10rf the own-floor cases (rollfix).
H=$(dirname "$(readlink -f "$0")")
D=$(mktemp -d)
awk '/^namespace look \{/{on=1} on{print} /^\}  \/\/ namespace look/{on=0}' "$H/../../firmware/home_lab/look.h" > "$D/look_only.h"
cp "$H/look_test.cpp" "$D/t.cpp"
g++ -std=gnu++17 -o "$D/t" "$D/t.cpp" -I "$D" && "$D/t"
rc=$?
rm -rf "$D"
exit $rc
