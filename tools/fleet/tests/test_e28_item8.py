"""e28 item 8: the usable-area audit's four quick fixes, each behind its switch (docs/audits/usable-area-audit.md).
Offline only. Changelog: e28-item8-2026-12-09a first version. e28-item8-2026-12-10b: the fresh map's edge
distance on all four sides (home and school), invariant_ok's rectangle."""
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
        assert 0.0 <= w - c * int(w / c + 1e-9) < 0.5      # (e28c) the last cell inside the side, a sliver under 5 mm
    assert abs(g / c - round(g / c)) < 1e-9


def _side_dists(B):
    ws = PW.ProvenWorkspace(B)
    ws.see()
    mx, my = (B[0] + B[2]) / 2, (B[1] + B[3]) / 2
    return [ws.edge_dist(x, y) for x, y in ((B[0] + 3, my), (B[2] - 3, my), (mx, B[1] + 3), (mx, B[3] - 3))]


def test_fresh_map_edge_distance_true_on_all_four_sides(monkeypatch):
    # (e28c) the audit's Sweep 1 test: home, the board above, and the school table (396.2 x 167.6, whose y = 167.6
    # side lost a whole row when a cell edge landed 0.007 cm past it)
    for B in ((0.0, 0.0, 122.0, 122.0), BOARD, (0.0, 0.0, 396.2, 167.6)):
        for d in _side_dists(B):
            assert 2.5 < d <= 3.0 + 1e-6, (B, _side_dists(B))   # never past a side, under 5 mm short
    monkeypatch.setattr(PW, "_sg", lambda k: "old" if k == "MIRLT_GRID_ALIGN" else None)
    d = _side_dists((0.0, 0.0, 122.0, 122.0))          # the old grid: 2.0 cm short on the x = 122 and y = 122 sides
    assert abs(d[0] - 3.0) < 1e-6 and d[1] < 1.5 and d[3] < 1.5


def test_invariant_reads_the_board(monkeypatch):
    import observe as OB
    import numpy as np
    c, ws = _ctrl()
    seen = []
    monkeypatch.setattr(OB, "path_ok", lambda pts, unc, rect, *a, **k: (seen.append(tuple(rect)) or (True, "")))
    r = c.R["Left"]
    tr = type("T", (), {"x": np.array([60.0]), "y": np.array([60.0])})()
    c.invariant_ok(r, tr)
    monkeypatch.setattr(FC, "AREA_BOARD", False)
    c.invariant_ok(r, tr)
    assert seen[0] == BOARD and seen[1] == tuple(ws)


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
