#!/bin/sh
# Host test of the tilt rules (firmware/home_lab/motion.h, namespace tilt; 2026-12-04e25): which end is low from pitch
# and roll, which straight drive may run while tilted, the old rule behind tilt_recover 0, the other pitch sign.
# Not the Arduino toolchain.
#   sh tools/fwcheck/tilt_test.sh
# Changelog: 2026-12-04e25 first version (e25). 2026-12-05e26d: the level's gravity guard (tilt_test.cpp).
#   2026-12-09e28: the tilt escape past the front edge guard (tilt_test.cpp).
H=$(dirname "$(readlink -f "$0")")
D=$(mktemp -d)
awk '/^namespace tilt \{/{on=1} on{print} /^\}  \/\/ namespace tilt/{on=0}' "$H/../../firmware/home_lab/motion.h" > "$D/tilt_only.h"
cp "$H/tilt_test.cpp" "$D/t.cpp"
g++ -std=gnu++17 -o "$D/t" "$D/t.cpp" -I "$D" && "$D/t"
rc=$?
rm -rf "$D"
exit $rc
