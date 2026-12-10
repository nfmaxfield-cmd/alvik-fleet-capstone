"""(e22, 13 Nov) Shared fixtures for the fleet tests. Changelog: e22-2026-11-13 first version. e30-2026-12-10: e30_old_ways.

e22_old_ways: a test that describes how the run behaved before e22 (a person asked for a hand or a click; a standing
robot corrected at once from any sighting) pins those ways back on: MIRLT_SELF_RESCUE=ask and MIRLT_ID_GUARD=0, both
kept working behind their switches ("keep features, switch them off"). The e22 ways are tested in test_e22_no_standing.
"""
import sys

import pytest


@pytest.fixture
def e22_old_ways(monkeypatch):
    monkeypatch.setenv("MIRLT_SELF_RESCUE", "ask")          # for runs started as a child process
    monkeypatch.setenv("MIRLT_ID_GUARD", "0")
    fc = sys.modules.get("freeroam_core")
    if fc is not None:
        monkeypatch.setattr(fc, "SELF_RESCUE", False)
        monkeypatch.setattr(fc, "ID_GUARD", False)
    yield


E30_OLD = dict(MIRLT_COORD=("COORD", "menu"), MIRLT_FLOW_FIXES=("FLOW_FIXES", False),
               MIRLT_STALE_DOUBT=("STALE_DOUBT", "path"), MIRLT_TRAIN_LANES=("TRAIN_LANES", False),
               MIRLT_TRAIN_PURSUIT=("TRAIN_PURSUIT", False), MIRLT_SIDE_STALL=("SIDE_STALL", False))


@pytest.fixture
def e30_old_ways(monkeypatch):
    """(e30, 10 Dec) A test that reproduces a run from before e30 (the planner's menu, never-still creeps after a stand,
    the per-piece stuck check alone, the doubt counting every cm since a fix) pins those ways back on: the e30
    defaults (MIRLT_COORD=train, MIRLT_FLOW_FIXES=1, MIRLT_STALE_DOUBT=odo, MIRLT_TRAIN_LANES, MIRLT_TRAIN_PURSUIT,
    MIRLT_SIDE_STALL) are tested in test_e30 and test_coord; the old ways stay working behind their switches."""
    for env, (name, old) in E30_OLD.items():
        monkeypatch.setenv(env, "0" if old is False else str(old))   # for runs started as a child process
    fc = sys.modules.get("freeroam_core")
    if fc is not None:
        for env, (name, old) in E30_OLD.items():
            monkeypatch.setattr(fc, name, old)
        monkeypatch.setattr(fc, "URGENT_SEARCH", False)
    yield
