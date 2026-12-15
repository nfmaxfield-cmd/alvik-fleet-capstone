#!/usr/bin/env python3
"""(e35) Which part of the table each camera sees, and both together (the new 8 x 8 ft table: two webcams, each over
about half of it; nobody had checked that together they see all of it).

After a floor calibration, `fleet.py floorcal ...` prints each camera's share of the table and the share both cameras
together cover, saves a top-down coverage map (logs/floorcal/coverage-<date-time>.png: camera 1, camera 2, both,
neither), and warns loudly when part of the table is seen by no camera. A table point counts as seen when a robot's
middle there is at least MARGIN_PX inside the picture (its tag or lights fully in view, not cut by the border).

Free roam then plans only where a camera sees (MIRLT_CAMERA_COVERAGE): ground no camera sees is not proven table for
the planner (the proven workspace's cells outside every camera's view are taken out); felt ground still counts.

    python3 tools/fleet/camera_coverage.py            # the site's saved floor calibrations: the numbers and the map

Changelog: camera-coverage-2026-12-15e35 first version.
"""
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.dirname(HERE)
REPO = os.path.dirname(TOOLS)
for p in (HERE, os.path.join(TOOLS, "pi"), os.path.join(TOOLS, "recognition"), os.path.join(TOOLS, "experiment")):
    if p not in sys.path:
        sys.path.insert(0, p)

VERSION = "camera-coverage-2026-12-15e35"
STEP_CM = 2.0          # the grid the table is checked on. Not chosen: a resolution (finer than the 5 cm workspace cells)
MARGIN_PX = 12.0       # CHOSEN: a robot's middle this far inside the picture's border counts as seen (half a robot at
                       # 640 x 480 split ~2.4 px/cm x 4.75 cm). DOE: no, geometry
WARN_PCT = 99.0        # CHOSEN: a union under this share is warned loudly. DOE: no (any gap is worth knowing)
APPLY_MIN_PCT = 50.0   # CHOSEN: under this the calibrations are taken to be wrong (not the room) and free roam keeps
                       # the typed table, said. DOE: no, a sanity floor
OBJ_Z_CM = 4.0         # what a camera must see: the robot's top (4 cm: tags and lights sit there or a little higher)


def seen_fn(models, margin_px=MARGIN_PX, z=OBJ_Z_CM):
    """f(x, y) -> True when some camera sees a robot's middle there."""
    def f(x, y):
        for m in models.values():
            u, v = m.project((float(x), float(y), z))
            W, H = m.image_size
            if np.isfinite(u) and np.isfinite(v) and margin_px <= u <= W - margin_px and margin_px <= v <= H - margin_px:
                return True
        return False
    return f


def masks(models, board, step=STEP_CM, margin_px=MARGIN_PX, z=OBJ_Z_CM):
    """{camera: bool grid (nx, ny)} over the board, and the grid's x, y centres."""
    x0, y0, x1, y1 = board
    xs = np.arange(x0 + step / 2.0, x1, step)
    ys = np.arange(y0 + step / 2.0, y1, step)
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    P = np.column_stack([X.ravel(), Y.ravel(), np.full(X.size, z)])
    out = {}
    for name, m in models.items():
        u, v = m.project(P)
        W, H = m.image_size
        ok = np.isfinite(u) & np.isfinite(v) & (u >= margin_px) & (u <= W - margin_px) & (v >= margin_px) & \
            (v <= H - margin_px)
        out[name] = ok.reshape(X.shape)
    return out, xs, ys


def report(models, board, step=STEP_CM):
    """dict(per_camera {name: %}, union %, uncovered_cm2, words [...])."""
    mk, xs, ys = masks(models, board, step)
    if not mk:
        return dict(per_camera={}, union=0.0, uncovered_cm2=None, words=["No floor calibration: coverage unknown."])
    union = np.zeros_like(next(iter(mk.values())))
    for v in mk.values():
        union |= v
    n = union.size
    per = {k: round(100.0 * v.sum() / n, 1) for k, v in mk.items()}
    u = round(100.0 * union.sum() / n, 1)
    unc = float((~union).sum() * step * step)
    words = ["Camera coverage of the %.0f x %.0f cm table (a robot's middle %.0f px inside each picture): %s; together "
             "%.1f %%." % (board[2] - board[0], board[3] - board[1], MARGIN_PX,
                           ", ".join("%s %.1f %%" % kv for kv in per.items()), u)]
    if len(mk) == 2:
        both = mk[list(mk)[0]] & mk[list(mk)[1]]
        words.append("Seen by both (the overlap, where the two cameras check each other): %.1f %%." % (
            100.0 * both.sum() / n))
    if u < WARN_PCT:
        # where the gaps are: the uncovered cells' bounding boxes by side
        gx, gy = np.where(~union)
        words.append("!" * 30)
        words.append("!! %.0f cm2 OF THE TABLE (%.1f %%) IS SEEN BY NO CAMERA (x %.0f-%.0f, y %.0f-%.0f cm). Robots "
                     "will not be planned there. Move or raise a camera, or turn it, then do its floor calibration "
                     "again." % (unc, 100.0 - u, xs[gx.min()] - step / 2, xs[gx.max()] + step / 2,
                                 ys[gy.min()] - step / 2, ys[gy.max()] + step / 2))
        words.append("!" * 30)
    return dict(per_camera=per, union=u, uncovered_cm2=round(unc), words=words, masks=mk, xs=xs, ys=ys)


def coverage_png(rep, board, path, title=""):
    """A top-down map: camera 1 only, camera 2 only, both, neither (the table, x right, y up)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch
    mk = rep["masks"]
    names = list(mk)
    a = mk[names[0]]
    b = mk[names[1]] if len(names) > 1 else np.zeros_like(a)
    code = np.where(a & b, 3, np.where(a, 1, np.where(b, 2, 0)))
    cols = ["#c0392b", "#7fb3d5", "#f5cba7", "#52be80"]
    from matplotlib.colors import ListedColormap
    fig, ax = plt.subplots(figsize=(7.0, 7.2))
    ax.imshow(code.T, origin="lower", extent=(board[0], board[2], board[1], board[3]), cmap=ListedColormap(cols),
              vmin=0, vmax=3, interpolation="nearest")
    ax.set_xlabel("x (cm), along the table")
    ax.set_ylabel("y (cm)")
    ax.set_title(title or "Which camera sees each part of the table", fontsize=10)
    leg = [Patch(color=cols[1], label="%s only" % names[0]), Patch(color=cols[3], label="both cameras")]
    if len(names) > 1:
        leg.insert(1, Patch(color=cols[2], label="%s only" % names[1]))
    leg.append(Patch(color=cols[0], label="no camera"))
    ax.legend(handles=leg, loc="upper center", bbox_to_anchor=(0.5, -0.1), ncol=2, frameon=False)
    fig.text(0.5, 0.01, "Measured: where a robot's middle (4 cm up) is at least %.0f px inside each picture;\nsource: "
             "the floor calibrations. Together the cameras see %.1f %% of the table." % (MARGIN_PX, rep["union"]),
             ha="center", fontsize=8)
    fig.tight_layout(rect=(0, 0.06, 1, 1))
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return path


def site_models():
    """{role: CameraModel} from the site's saved floor calibrations (camera 2 left out when `cams side=none`)."""
    import setup_conf as SC
    import e02_camera as CAM
    out = {}
    p, _ = SC.overhead_calib(relative=False)
    sp, _ = SC.side_calib()
    one = False
    try:
        import json
        import sites as SI
        s = SI.load()
        c = json.load(open(os.path.join(s["conf_dir"], "laptop_cams.json")))
        one = "side" in c and c["side"] is None
    except Exception:  # noqa: BLE001
        pass
    for role, path in (("overhead", p), ("side", None if one else sp)):
        if path and os.path.exists(path):
            try:
                out[role] = CAM.load_camera(path)
            except Exception:  # noqa: BLE001
                pass
    return out


def board_of_site():
    try:
        import sites as SI
        b = SI.board_rect(SI.load())
        if b:
            return b
    except Exception:  # noqa: BLE001
        pass
    return (0.0, 0.0, 122.24, 121.92)


def main(argv=None):
    models = site_models()
    board = board_of_site()
    rep = report(models, board)
    for w in rep["words"]:
        print(w)
    if models:
        d = os.path.join(REPO, "logs", "floorcal")
        os.makedirs(d, exist_ok=True)
        p = coverage_png(rep, board, os.path.join(d, "coverage-%s.png" % time.strftime("%Y%m%d-%H%M%S")))
        print("Coverage map: %s" % p)
    return 0 if rep["union"] >= WARN_PCT else 1


if __name__ == "__main__":
    sys.exit(main())
