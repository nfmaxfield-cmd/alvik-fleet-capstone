#!/usr/bin/env python3
"""The two pictures in docs/how-to/ground-truth-umbmark.md, drawn from gt_math's own numbers (2026-12-04), so the
pictures cannot disagree with the program.

    python3 tools/groundtruth/gt_diagram.py [--board 122] [--out docs/how-to/img]
Changelog: gt_diagram-2026-12-04a first version (the tape layout on the board; what to measure).
"""
import argparse
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import gt_math as M   # noqa: E402

VERSION = "gt_diagram-2026-12-04a"
BLUE, ORANGE, AQUA, INK, TAPE, WOOD = "#257de0", "#f47230", "#00b894", "#1f1f1f", "#e8d9a8", "#f6efe2"


def robot(ax, x, y, th_deg, col="#555555", lw=1.6, fill="#ffffff"):
    import matplotlib.patches as mp
    import matplotlib.transforms as mt
    h = M.BODY_L_CM / 2
    r = mp.Rectangle((-h, -M.BODY_W_CM / 2), M.BODY_L_CM, M.BODY_W_CM, fc=fill, ec=col, lw=lw, zorder=5)
    r.set_transform(mt.Affine2D().rotate_deg(th_deg).translate(x, y) + ax.transData)
    ax.add_patch(r)
    t = math.radians(th_deg)
    ax.annotate("", (x + 7.5 * math.cos(t), y + 7.5 * math.sin(t)), (x + 1.0 * math.cos(t), y + 1.0 * math.sin(t)),
                arrowprops=dict(arrowstyle="-|>", color=col, lw=1.4), zorder=6)


def layout_picture(board, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import matplotlib.patches as mp
    lay = M.layout(board)
    sq, sg, s = lay["square"], lay["straight"], lay["side"]
    fig, ax = plt.subplots(figsize=(8.2, 8.6))
    ax.add_patch(mp.Rectangle((0, 0), board, board, fc=WOOD, ec="#8a6d3b", lw=2))
    cx, cy = sq["centre"]
    # the two squares
    for sign, col, lab in ((1, BLUE, "square to the RIGHT\n(clockwise)"), (-1, ORANGE, "square to the LEFT\n(counter-clockwise)")):
        ax.add_patch(mp.Rectangle((cx if sign > 0 else cx - s, cy), s, s, fc="none", ec=col, lw=2, ls=(0, (5, 3)), zorder=3))
        ax.text(cx + sign * s / 2, cy + s / 2, lab, ha="center", va="center", fontsize=10, color=INK)
    # the square mark
    y_t = sq["strip_from_near_edge"]
    ax.add_patch(mp.Rectangle((cx - 10, y_t - 2.4), 20, 2.4, fc=TAPE, ec="#8a6d3b", lw=1, zorder=4))
    robot(ax, cx, cy, 90)
    ax.annotate("SQUARE mark: tape, its far edge %.1f cm\nfrom the near edge, centred (%.0f cm from each side)" % (y_t, board / 2),
                (cx + 10, y_t - 1.2), (cx + 14, y_t - 14), fontsize=9.5, arrowprops=dict(arrowstyle="-", color=INK, lw=0.8))
    ax.annotate("", (cx + 6, y_t - 2.4), (cx + 6, 0), arrowprops=dict(arrowstyle="<->", color=INK, lw=1))
    ax.text(cx + 4.5, 9, "%.1f cm" % y_t, rotation=90, ha="right", va="center", fontsize=9.5)
    # the straight mark and its path
    a = sg["along_each_edge"]
    ax.plot([a, 0], [0, a], color="#8a6d3b", lw=0.8, ls=":", zorder=3)
    mxm = a / 2
    ux, uy = 1 / math.sqrt(2), -1 / math.sqrt(2)
    import matplotlib.transforms as mt
    r = mp.Rectangle((-10, -2.4), 20, 2.4, fc=TAPE, ec="#8a6d3b", lw=1, zorder=4)
    r.set_transform(mt.Affine2D().rotate_deg(-45).translate(mxm, mxm) + ax.transData)
    ax.add_patch(r)
    px, py = sg["centre"]
    robot(ax, px, py, 45)
    ex, ey = px + M.TAPE100_CM / math.sqrt(2), py + M.TAPE100_CM / math.sqrt(2)
    ax.annotate("", (ex, ey), (px + 7, py + 7), arrowprops=dict(arrowstyle="-|>", color=AQUA, lw=2.2), zorder=3)
    ax.text((px + ex) / 2 + 3, (py + ey) / 2 - 16, "", fontsize=10)
    ax.text(ex - 2, ey + 4, "100 cm straight\nends here", fontsize=9.5, ha="center")
    ax.plot([a], [0], "o", color=INK, ms=5, zorder=6)
    ax.plot([0], [a], "o", color=INK, ms=5, zorder=6)
    ax.text(a, -3.2, "pencil dot\n%.1f cm from the corner" % a, ha="center", va="top", fontsize=9)
    ax.text(-3.2, a, "pencil dot\n%.1f cm\nfrom the corner" % a, ha="right", va="center", fontsize=9)
    ax.annotate("STRAIGHT mark: tape between the\ntwo dots, on the corner's side", (mxm - 6, mxm + 6), (-22, a + 22),
                fontsize=9.5, arrowprops=dict(arrowstyle="-", color=INK, lw=0.8))
    # room
    ax.annotate("", (board, cy + s / 2), (cx + s, cy + s / 2), arrowprops=dict(arrowstyle="<->", color=INK, lw=1))
    ax.text((board + cx + s) / 2, cy + s / 2 + 2, "%.0f cm" % sq["room_cm"], ha="center", fontsize=9.5)
    ax.text(board / 2, -15, "NEAR edge (you stand here)", ha="center", fontsize=11, weight="bold")
    ax.text(-17, board * 0.8, "LEFT edge", rotation=90, va="center", fontsize=10)
    ax.set_xlim(-26, board + 6)
    ax.set_ylim(-20, board + 8)
    ax.set_aspect("equal")
    ax.axis("off")
    ax.set_title("Where the two strips of masking tape go on the %g x %g cm board (seen from above)" % (board, board),
                 fontsize=11.5, loc="left")
    fig.text(0.02, 0.012, "Drawn from tools/groundtruth/gt_math.py layout(): the positions the program itself uses. Distances in cm.",
             fontsize=8, color="#555555")
    p = os.path.join(out, "ground-truth-tape-layout.png")
    fig.savefig(p, dpi=105, bbox_inches="tight")
    plt.close(fig)
    return p


def measure_picture(out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import matplotlib.patches as mp
    fig, axs = plt.subplots(1, 2, figsize=(11.2, 5.4))
    h, w = M.BODY_L_CM / 2, M.BODY_W_CM / 2
    for ax, (pose, title) in zip(axs, (((0, 0, 0), "START: back against the tape, corners on the pen marks"),
                                       ((6.0, -3.0, 12.0), "AFTER the run: the three readings"))):
        # drawn with the robot facing UP the page: page x = -mark y, page y = mark x
        ax.add_patch(mp.Rectangle((-13, -h - 2.4), 26, 2.4, fc=TAPE, ec="#8a6d3b", lw=1, zorder=2))
        ax.text(11.5, -h - 1.2, "masking tape", ha="right", va="center", fontsize=8.5, zorder=3)
        for tx in (-w, w):
            ax.plot([tx, tx], [-h - 1.4, -h], color=INK, lw=2.2, zorder=4)
        ax.text(-w, -h - 3.6, "LEFT\npen mark", ha="center", va="top", fontsize=8.5)
        ax.text(w, -h - 3.6, "RIGHT\npen mark", ha="center", va="top", fontsize=8.5)
        x, y, th = pose
        robot(ax, -y, x, th + 90)
        if pose != (0, 0, 0):
            a, b, c = M.corners_from_pose(x, y, th)
            t = math.radians(th)
            lx, ly = x - h * math.cos(t) - w * math.sin(t), y - h * math.sin(t) + w * math.cos(t)
            rx, ry = x - h * math.cos(t) + w * math.sin(t), y - h * math.sin(t) - w * math.cos(t)
            L, R = (-ly, lx), (-ry, rx)
            for P, col, lab, dx in ((L, BLUE, "1", -1.2), (R, ORANGE, "2", 1.2)):
                ax.plot([P[0]], [P[1]], "o", color=col, ms=8, mec="white", mew=1.2, zorder=8)
                ax.annotate("", (P[0], P[1]), (P[0], -h), arrowprops=dict(arrowstyle="<->", color=col, lw=1.8), zorder=7)
                ax.text(P[0] + dx, (P[1] - h) / 2, lab, color=INK, fontsize=12, weight="bold", ha="center", va="center")
            ax.annotate("", (L[0], -h + 0.45), (-w, -h + 0.45), arrowprops=dict(arrowstyle="<->", color=AQUA, lw=1.8), zorder=7)
            ax.text((L[0] - w) / 2, -h + 1.6, "3", fontsize=12, weight="bold", ha="center", va="center")
            ax.text(-13, 21.5, "1  LEFT back corner: cm in front of the tape's edge\n"
                               "2  RIGHT back corner: cm in front of the tape's edge\n"
                               "3  LEFT back corner: cm to the right of its pen mark,\n   along the tape   (the other way: a minus sign)",
                    fontsize=9, va="top")
        ax.set_xlim(-14, 14)
        ax.set_ylim(-12, 22)
        ax.set_aspect("equal")
        ax.axis("off")
        ax.set_title(title, fontsize=10.5, loc="left")
    fig.text(0.02, 0.012, "Seen from above, the robot facing up the page (the arrow is its front). Drawn by tools/groundtruth/gt_diagram.py "
                          "with a 9.5 x 9.5 cm body.", fontsize=8, color="#555555")
    p = os.path.join(out, "ground-truth-what-to-measure.png")
    fig.savefig(p, dpi=105, bbox_inches="tight")
    plt.close(fig)
    return p


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--board", type=float, default=M.BOARD_CM)
    ap.add_argument("--out", default=os.path.join(os.path.dirname(os.path.dirname(HERE)), "docs", "how-to", "img"))
    a = ap.parse_args(argv)
    os.makedirs(a.out, exist_ok=True)
    print(layout_picture(a.board, a.out))
    print(measure_picture(a.out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
