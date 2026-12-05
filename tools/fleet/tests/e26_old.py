"""(e26) The e26 behaviours switched back to their old way, for tests that check an e25-or-earlier mechanism on its own
numbers (each such test says so and names the e26 test that covers the new way: test_e26.py). (e27) The fall-risk
margin goes back to e08's rule with them (FALL_MARGIN, MIRLT_FALL_RISK=hand): the new way is covered by test_e27.py."""
FLAGS = dict(HORIZON=False, SPEED_RULE=False, ROAM_FAST=False, HELD_FIRST=False, CREEP_RESERVED=False,
             DRIFT_RECORD=False, BLIND_PATH=False, LINK_SEPARATE=False, SMOOTH_CORRECT=False, HEADING_LEG=False,
             ID_AUTHORITY=False, FALL_MARGIN=False)
ENV = dict(MIRLT_PLANNER="menu", MIRLT_SPEED_RULE="menu", MIRLT_ROAM_SPEED="menu", MIRLT_PLAN_ORDER="as-listed",
           MIRLT_CREEP_RESERVED="0", MIRLT_DRIFT_MODEL="corrections", MIRLT_BLIND_PATH="late_fix",
           MIRLT_LINK_PROCESS="in-loop", MIRLT_SMOOTH_CORRECT="jump", MIRLT_HEADING_LEG_CHECK="0",
           MIRLT_ID_AUTHORITY="paths", MIRLT_REFIT="every-5-fleet", MIRLT_FIX_FORWARD="oldest",
           MIRLT_FALL_RISK="hand")   # (e27) and e08's edge margin: these tests check e25-or-earlier numbers


def off(monkeypatch):
    import freeroam_core as FC
    for k, v in FLAGS.items():
        monkeypatch.setattr(FC, k, v)
    for k, v in ENV.items():
        monkeypatch.setenv(k, v)
