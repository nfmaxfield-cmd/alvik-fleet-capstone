"""e24b (4 Dec 2026): the fixes for the independent audit of e24 and for the 30 Nov school runs (N9 to N12).
Each test fails on e24 (453e81c). Offline only.

Changelog
  2026-12-04e24b  first version.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))
for p_ in (HERE, os.path.dirname(HERE)):
    if p_ not in sys.path:
        sys.path.insert(0, p_)

import test_e24_school_usability as T   # noqa: E402  (its ledger helpers)

RP = T.RP
SG = RP.SG


# ============================================================ audit finding 2 (D3 / D4, the plain case)
def test_a_stop_not_at_the_point_with_no_new_plan_afterwards_gets_its_line_and_one_retry():
    """23 Nov run 16 (P26 stood 19.1 cm off), 30 Nov P26 and P04: the stop was refused, nothing re-planned, and the
    point stayed "listed" in the visit order: no line, no retry, and the end said "the run was stopped"."""
    assert RP.POINT_LISTED_UNDONE and SG.DEFAULT["MIRLT_POINT_LISTED"] == "undone" and SG.OLD["MIRLT_POINT_LISTED"] == "order"
    c = T._ledger_coord({"Alpha": ["P01", "P13", "P02"], "Bravo": ["P21"]})
    # Alpha is standing in its stop at P01: P01 is still listed (its stop is not done), so are P13 and P02
    T._done(c, "Alpha", "point P01")
    assert RP.Coordinator.listed_labels(c, "Alpha") == {"point P01", "point P13", "point P02"}
    # Alpha drives on; its stop at P13 is made 19.1 cm off (not counted); NO new plan follows
    T._done(c, "Alpha", "at point P13", credit=["P01"])
    c.not_reached = [{"robot": "Alpha", "point": "point P13", "miss_cm": 19.1, "reach_tol_cm": 6.2, "t_run": 40.0}]
    assert RP.Coordinator.listed_labels(c, "Alpha") == {"point P02"}
    T._watch(c)
    drop = [k for ev, k in c.logged if ev == "point_dropped"]
    assert len(drop) == 1 and drop[0]["point"] == "point P13" and "19.1 cm" in drop[0]["why"]
    assert any("P13" in w and "tried once more" in w for w in c.said)
    assert RP.Coordinator.ledger_pending(c) is True
    assert not [1 for ev, _ in c.logged if ev == "points_retried"]          # Alpha still has P02
    T._done(c, "Alpha", "at point P02", credit=["P02"])
    T._done(c, "Bravo", credit=["P21"])
    T._watch(c)
    assert [k["points"] for ev, k in c.logged if ev == "points_retried"] == [["point P13"]]
    assert "point P13" in RP.Coordinator.listed_labels(c, "Alpha") and c.pending_replan is not None
    # the retry is refused too: said as missed with its own reason, never "the run was stopped"
    c.pending_replan = None
    e = c.plan["robots"]["Alpha"]
    e["pending"] = None
    assert [v["label"] for v in e["visit_order"]][6:8] == ["point P13", "at point P13"]      # put back before home
    e["steps"] += [{"type": "drive", "label": "point P13", "task": 6, "from": [0, 0, 0], "to": [0, 0, 0]},
                   {"type": "wait", "label": "at point P13", "task": 7, "phase": "dwell"}]
    c.bots["Alpha"].stat += [dict(status="done", t_sent=0.0, text="", info="", sends=1) for _ in range(2)]
    c.not_reached.append({"robot": "Alpha", "point": "point P13", "miss_cm": 12.0, "reach_tol_cm": 6.2, "t_run": 90.0})
    T._watch(c)
    assert len([1 for ev, _ in c.logged if ev == "points_retried"]) == 1
    assert RP.Coordinator.ledger_pending(c) is False
    vr = RP.Coordinator.ledger_summary(c, "done")
    assert vr["headline"] == "Ended: 3 of 4 points reached"
    miss = vr["robots"]["Alpha"]["missed"]
    assert [q["point"] for q in miss] == ["P13"] and miss[0]["tried_again"] and "12.0 cm" in miss[0]["why"]
    assert miss[0]["kind"] == "not_reached" and "stopped before" not in miss[0]["next"]


def test_the_old_way_of_listing_stays_behind_its_switch(monkeypatch):
    monkeypatch.setattr(RP, "POINT_LISTED_UNDONE", False)
    c = T._ledger_coord({"Alpha": ["P01", "P13"], "Bravo": ["P21"]})
    T._done(c, "Alpha", credit=["P01"])
    assert RP.Coordinator.listed_labels(c, "Alpha") == {"point P01", "point P13"}
