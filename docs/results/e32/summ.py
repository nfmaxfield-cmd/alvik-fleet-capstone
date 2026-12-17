import json, glob, sys, statistics as st
D = '/home/claude/work/e31repo/docs/results/e32/gates'
for tag in sys.argv[1:]:
    R = []
    for f in sorted(glob.glob('%s/%s-s*.json' % (D, tag))):
        try: R.append(json.load(open(f)))
        except Exception: pass
    if not R: continue
    g = lambda k: [r.get(k) for r in R]
    m = lambda k: round(st.mean([v for v in g(k) if v is not None]), 1)
    print('%-12s n=%d drive %s mean %.1f | in-run mean %.1f | stall/rh %s mean %.1f | falls %s | contacts %s | p95 %s | within %s mean %.1f | hard %s | wf %s' % (
        tag, len(R), g('moving_pct'), m('moving_pct'), m('moving_pct_in_run'), g('stall_s_per_robot_h'), m('stall_s_per_robot_h'),
        sum(g('falls')), g('robot_contacts'), g('pass_p95_s'), g('within_half_body_pct'), m('within_half_body_pct'), sum(g('hard_stops')),
        [len(x or []) for x in g('wheel_failed')]))
