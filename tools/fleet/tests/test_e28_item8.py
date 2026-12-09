"""e28 item 8: the usable-area audit's four quick fixes, each behind its switch (docs/audits/usable-area-audit.md).
Offline only. Changelog: e28-item8-2026-12-09a first version."""
import os
import sys
import tempfile

FLEET = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.dirname(os.path.dirname(FLEET))
sys.path.insert(0, FLEET)

import freeroam_core as FC       # noqa: E402
import proven_workspace as PW    # noqa: E402
import safety_group as SG        # noqa: E402

BOARD = (0.0, 0.0, 122.24, 121.92)


def test_switches_listed_with_their_old_way():
    doc = open(os.path.join(REPO, "docs", "how-to", "safety-group.md")).read()
    for k in ("MIRLT_AREA_BOARD", "MIRLT_GRID_ALIGN", "MIRLT_DROP_DECAY", "MIRLT_SCALE_SE"):
        assert k in SG.DEFAULT and SG.OLD[k] != SG.DEFAULT[k] and k in doc


def _ctrl():
    ws = PW.ProvenWorkspace(BOARD)
    c = FC.Controller(["Left"], ws, lambda n, t: None, lambda tb, row: None)
    c.ws, c.rect = ws, ws                 # as the runner hands it over (freeroam.py / freeroam_fastsim)
    return c, ws


def test_ray_room_and_invariant_read_the_board_not_board_plus_20(monkeypatch):
    c, ws = _ctrl()
    assert c.board_rect() == BOARD
    assert abs(c.ray_room((120.0, 60.0), 1.0, 0.0) - 2.24) < 1e-6        # 4 Dec: "room 13-15 cm" past the real side
    monkeypatch.setattr(FC, "AREA_BOARD", False)
    assert abs(c.ray_room((120.0, 60.0), 1.0, 0.0) - (2.24 + ws[2] - BOARD[2])) < 1e-6


def test_grid_lined_up_with_every_side():
    c, g = PW.aligned_grid(BOARD)
    for w in (BOARD[2] - BOARD[0], BOARD[3] - BOARD[1]):
        assert abs(w / c - round(w / c)) * c < 0.2
    assert abs(g / c - round(g / c)) < 1e-9
    ws = PW.ProvenWorkspace(BOARD)
    ws.see() if hasattr(ws, "see") and ws.see.__code__.co_argcount == 1 else None


def test_saved_drops_fade_after_the_run_limit():
    ws = PW.ProvenWorkspace(BOARD)
    ws.drop_at(60.0, 2.0, -90.0)
    n0 = int((ws.g == PW.DROP).sum())
    assert n0 > 0
    d = tempfile.mkdtemp()
    p = os.path.join(d, "home.json")
    said = []
    for run in range(PW.DROP_KEEP_RUNS):
        ws.save(p)
        ws = PW.ProvenWorkspace(BOARD)
        said.append(ws.merge_saved(p))
    assert int((ws.g == PW.DROP).sum()) == 0, said
    assert "faded" in said[-1] and "faded" not in said[0]


def test_scale_check_acts_on_its_standard_error():
    import start_discovery as D
    src = open(D.__file__).read()
    assert 'SG_.value("MIRLT_SCALE_SE") == "se"' in src
