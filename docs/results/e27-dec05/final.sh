#!/bin/bash
# Changelog: e27-final-2026-12-05a first version (the after side rerun on the final commit, frozen in a worktree).
# e27: the "after" runs on the final code, then the rest of the "before" runs, one at a time
G=/home/claude/work/e27gates; N=/home/claude/work/e27night; B=/tmp/e27before/tools/fleet
cd /tmp/e27final
docs/results/e27-dec05/gates.sh $G $B
docs/results/e27-dec05/night.sh $N $B
docs/results/e27-dec05/extra.sh $G $B
echo done > /home/claude/work/e27final.DONE
