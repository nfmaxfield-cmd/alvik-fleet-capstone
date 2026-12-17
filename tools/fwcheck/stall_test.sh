#!/bin/sh
# Host test of the stall cut (firmware/home_lab/motion.h, namespace stallcut; 2026-12-11e32): a wheel commanded but not
# turning for stall_cut_ms ends the step; a pivot's slow wheel, the spin-up and a braked robot are not judged.
# Not the Arduino toolchain.
#   sh tools/fwcheck/stall_test.sh
# Changelog: 2026-12-11e32 first version (e32).
H=$(dirname "$(readlink -f "$0")")
D=$(mktemp -d)
awk '/^namespace stallcut \{/{on=1} on{print} /^\}  \/\/ namespace stallcut/{on=0}' "$H/../../firmware/home_lab/motion.h" > "$D/stall_only.h"
cp "$H/stall_test.cpp" "$D/t.cpp"
g++ -std=gnu++17 -o "$D/t" "$D/t.cpp" -I "$D" && "$D/t"
rc=$?
rm -rf "$D"
exit $rc
