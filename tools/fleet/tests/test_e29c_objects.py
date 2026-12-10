"""(e29c, home 10 Dec) The camera's new objects are logged, not kept out, by default. Offline only.

Changelog: e29c-2026-12-10a first version.
"""
import os
import sys
import types

FLEET = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, FLEET)


def _ctrl():
    import freeroam_core as FC
    c = types.SimpleNamespace(keepouts=[], counts={}, t=1.0, rect=(0.0, 0.0, 122.0, 122.0), logged=[], events=[])
    c.log = lambda kind, row: c.logged.append((kind, row))
    c.event = lambda r, kind, words: c.events.append((kind, words))
    return FC, c


def test_default_logs_not_kept_out(monkeypatch):
    monkeypatch.delenv("MIRLT_CAMERA_OBJECTS", raising=False)
    FC, c = _ctrl()
    FC.Controller.on_obstacle(c, {"x": 52.0, "y": 49.0, "r": 5.0})
    assert c.keepouts == []
    assert "logged, not kept out" in c.events[-1][1]


def test_keep_is_the_old_way(monkeypatch):
    monkeypatch.setenv("MIRLT_CAMERA_OBJECTS", "keep")
    FC, c = _ctrl()
    FC.Controller.on_obstacle(c, {"x": 52.0, "y": 49.0, "r": 5.0})
    assert len(c.keepouts) == 1
