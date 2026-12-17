#!/usr/bin/env python3
# Switch audit (e31b, the coordinator's observation 3, 11 Dec: "don't make complexity worse; propose which safety-group
# switches can be retired"). A PROPOSAL only: nothing is removed without Nick. Read only.
# usage: python3 -I docs/audits/switch_audit.py tools/fleet
# v1 2026-12-11: first version. Rules (Claude's, to be checked by Nick):
#   retire   the automatic default differs from the old way, the switch is from e26 or older (five or more builds and
#            a week of home runs on the default), it is used in free roam only (area F; missions / calibration switches
#            wait for the school phase), and its old way is not named anywhere as still wanted (no "keep", "Nick
#            decides", "A/B", "until" in its words)
#   keep     everything else: new (e28 and later), shared with missions / calibration, off by default (an experiment
#            not adopted: its old way IS the behaviour), or with a pending decision in its words
import os, re, sys
sys.path.insert(0, os.path.abspath(sys.argv[1]))
import safety_group as SG


def build_no(since):
    m = re.match(r"e(\d+)", since or "")
    return int(m.group(1)) if m else 0


ret, keep = [], []
for env, d, o, area, words, since in SG.SWITCHES:
    w = words.lower()
    pending = any(k in w for k in ("keep", "nick decides", "a/b", "until", "one setting away", "decide"))
    off_default = str(d) in ("0", "off", "fixed", "one", "record", "log") and str(o) not in ("0", "off")
    if build_no(since) and build_no(since) <= 26 and area.strip() == "F" and not pending and str(d) != str(o) \
            and not off_default:
        ret.append((env, since, d, o))
    else:
        keep.append((env, since))
print("%d switches; proposed to retire (keep the default, delete the old way and the switch): %d; keep: %d" % (
    len(SG.SWITCHES), len(ret), len(keep)))
for env, since, d, o in ret:
    print("  retire %-28s %-12s default %-8s old %s" % (env, since, d, o))
