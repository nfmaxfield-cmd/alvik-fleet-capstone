#!/usr/bin/env python3
"""(e34) Floor calibration of one webcam from tape marks on a table of any size (the new 8 x 8 ft table), on a laptop
(Linux, Mac or Windows) or the Pi. Works for both camera layouts: one camera over the whole table plus one from the
side (home's way), or two cameras above, each over part of the table ("split"): each camera clicks only the marks it
can see (at least 6).

The marks (a W x L table; corner 1 is (0, 0), x runs from corner 1 to corner 2, y from corner 1 to corner 4):
    1-4    the four corners (no tape needed: the table's own corners)
    5-8    the middle of each edge (a small piece of tape on the edge): 5 between corners 1 and 2, 6 between 2 and 3,
           7 between 3 and 4, 8 between 4 and 1
    9      the middle of the table (tape)
    10-17  quarter marks on the edges (tape, optional): 10 and 11 on edge 1-2 (a quarter and three quarters of the way
           from corner 1), 12 and 13 on edge 2-3, 14 and 15 on edge 3-4, 16 and 17 on edge 4-1 (each from the first
           corner named)

    python3 tools/fleet/floorcal_marks.py --camera 0 --role overhead          # a window: click each mark it asks for
    python3 tools/fleet/floorcal_marks.py --camera 1 --role side --height-cm 180
    python3 tools/fleet/floorcal_marks.py --picture shot.jpg --role overhead --clicks "u,v;u,v;..." --marks 1,2,3,...
                                          (no window: the clicks typed, for tests and for redoing a fit)

In the window: left click = the mark asked for; S = this mark is not in the picture (skip it); U = undo the last
click; Enter = done (6 marks or more); Esc = cancel (nothing saved). The fit (tools/recognition/cameras.py
from_points: the camera's pose, focal length and lens bend from the clicks) is checked by drawing a 1 ft grid on the
picture; it is saved as the site's floor calibration for that camera (tools/pi/setup_conf.py: overhead_calib /
side_calib in the site's settings folder) and a check picture goes to logs/floorcal/.

Changelog: floorcal-marks-2026-12-14e34 first version.
           floorcal-marks-2026-12-15e35 the picture taken at the site's capture size (table8: 1280 x 720), MJPG; the
           camera coverage after each calibration (camera_coverage.py: the shares, the map, the outline on the check
           picture, a loud warning when part of the table is seen by no camera).
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.dirname(HERE)
REPO = os.path.dirname(TOOLS)
for p in (HERE, os.path.join(TOOLS, "recognition"), os.path.join(TOOLS, "pi")):
    if p not in sys.path:
        sys.path.insert(0, p)

VERSION = "floorcal-marks-2026-12-15e35"
MIN_MARKS = 6           # cameras.from_points needs 6 points. Not chosen here
FT_CM = 30.48
GOOD_CM = 1.5           # the left-one-out error a good fit stays under (the home calibrations: 1.1 cm). CHOSEN as a
                        # check line, said, never refused; DOE: no


def marks(W, L):
    """{number: (x, y, words)} for a W x L cm table."""
    m = {1: (0.0, 0.0, "corner 1"), 2: (W, 0.0, "corner 2"), 3: (W, L, "corner 3"), 4: (0.0, L, "corner 4"),
         5: (W / 2, 0.0, "middle of the edge between corners 1 and 2"),
         6: (W, L / 2, "middle of the edge between corners 2 and 3"),
         7: (W / 2, L, "middle of the edge between corners 3 and 4"),
         8: (0.0, L / 2, "middle of the edge between corners 4 and 1"),
         9: (W / 2, L / 2, "middle of the table")}
    q = [(10, (W / 4, 0.0), "edge 1-2, a quarter of the way from corner 1"),
         (11, (3 * W / 4, 0.0), "edge 1-2, three quarters of the way from corner 1"),
         (12, (W, L / 4), "edge 2-3, a quarter of the way from corner 2"),
         (13, (W, 3 * L / 4), "edge 2-3, three quarters of the way from corner 2"),
         (14, (3 * W / 4, L), "edge 3-4, a quarter of the way from corner 3"),
         (15, (W / 4, L), "edge 3-4, three quarters of the way from corner 3"),
         (16, (0.0, 3 * L / 4), "edge 4-1, a quarter of the way from corner 4"),
         (17, (0.0, L / 4), "edge 4-1, three quarters of the way from corner 4")]
    for k, (x, y), w in q:
        m[k] = (x, y, w)
    return m


def table_size():
    """(W, L) cm: MIRLT_BOARD_CM, else the site's typed table, else home's board."""
    v = os.environ.get("MIRLT_BOARD_CM", "").strip()
    if v:
        a, b = (float(q) for q in v.split(",")[:2])
        return a, b
    try:
        import sites as SI
        s = SI.load()
        tb = s.get("table") or {}
        if tb.get("length_cm") and tb.get("width_cm"):
            return float(tb["length_cm"]), float(tb["width_cm"])
    except Exception:  # noqa: BLE001
        pass
    return 122.15, 121.9


def fit(clicks, image_size, W, L, height_cm=None, role="overhead"):
    """clicks [(mark number, u, v)] -> (CameraModel, words). Raises cameras.CalibrationError when it cannot fit."""
    import cameras as CM
    mk = marks(W, L)
    img = [(u, v) for _, u, v in clicks]
    flo = [(mk[n][0], mk[n][1]) for n, _, _ in clicks]
    if len(img) < MIN_MARKS:
        raise CM.CalibrationError("only %d marks clicked: at least %d are needed" % (len(img), MIN_MARKS))
    cam = CM.CameraModel.from_points(img, flo, image_size, height_cm=height_cm, mirror="auto", name=role)
    f = cam.fit or {}
    loo = f.get("loo_rms_cm")
    words = "%s camera: %d marks, picture error %.1f px, %s" % (
        role, len(img), float(f.get("rms_px") or 0.0),
        "left-one-out error %.1f cm (%s)" % (loo, "good" if loo is not None and loo <= GOOD_CM else
                                            "LARGE: click the marks again more carefully, or add marks")
        if loo is not None else "no left-one-out error (too few marks)")
    return cam, words


def grid_picture(img, cam, W, L, clicks=(), step_cm=FT_CM):
    """The picture with the fitted 1 ft grid and the table's outline drawn on it, and each click with its mark."""
    import cv2
    out = img.copy() if img.ndim == 3 else cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    xs = list(np.arange(0.0, W + 0.01, step_cm)) + [W]
    ys = list(np.arange(0.0, L + 0.01, step_cm)) + [L]

    def line(a, b, col, th):
        pts = np.array([[a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, 0.0] for t in np.linspace(0, 1, 40)])
        us, vs = cam.project(pts)
        ok = [(int(round(u)), int(round(v))) for u, v in zip(us, vs) if np.isfinite(u) and np.isfinite(v)
              and abs(u) < 1e5 and abs(v) < 1e5]
        for p, q in zip(ok, ok[1:]):
            cv2.line(out, p, q, col, th, cv2.LINE_AA)
    for x in xs:
        line((x, 0.0), (x, L), (0, 200, 0), 1)
    for y in ys:
        line((0.0, y), (W, y), (0, 200, 0), 1)
    for a, b in (((0, 0), (W, 0)), ((W, 0), (W, L)), ((W, L), (0, L)), ((0, L), (0, 0))):
        line(a, b, (0, 0, 255), 2)
    for n, u, v in clicks:
        cv2.circle(out, (int(u), int(v)), 5, (255, 0, 255), 2)
        cv2.putText(out, str(n), (int(u) + 6, int(v) - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 1)
    return out


def save(cam, role, img=None, W=None, L=None, clicks=()):
    """The calibration file and the site's pointer to it (setup_conf), and a check picture in logs/floorcal/."""
    import setup_conf as SC
    os.makedirs(SC.calib_dir(), exist_ok=True)
    path = SC.new_calib_path() if role == "overhead" else SC.new_side_calib_path()
    d = cam.to_dict()
    d.update(made_by=VERSION, table_cm=[W, L], marks_clicked=[[n, round(u, 1), round(v, 1)] for n, u, v in clicks])
    with open(path, "w") as f:
        json.dump(d, f, indent=1)
    ptr = SC.save_calib_pointer(path) if role == "overhead" else SC.save_side_pointer(path)
    pic = None
    if img is not None:
        import cv2
        dd = os.path.join(REPO, "logs", "floorcal")
        os.makedirs(dd, exist_ok=True)
        pic = os.path.join(dd, "%s-check-%s.jpg" % (role, time.strftime("%Y%m%d-%H%M%S")))
        cv2.imwrite(pic, grid_picture(img, cam, W, L, clicks))
    return path, ptr, pic


def capture_size():
    """(e35) The site's picture size (the recorder's): a calibration must be made at the size the run uses."""
    try:
        import sites as SI
        c = SI.load().get("capture") or {}
        return int(c.get("width", 640)), int(c.get("height", 480))
    except Exception:  # noqa: BLE001
        return 640, 480


def grab(camera, width=640, height=480, warm=20):
    """One picture from webcam number `camera` (after a few to let its exposure settle)."""
    import cv2
    import portable as PT
    cap = cv2.VideoCapture(int(camera), PT.camera_backend(cv2))
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))   # (e35) the webcam's fast mode at 1280 x 720
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    img = None
    for _ in range(warm):
        ok, fr = cap.read()
        if ok:
            img = fr
    cap.release()
    if img is None:
        raise SystemExit("Webcam %s sent no picture. Is it plugged in? List them: python3 tools/fleet/fleet.py cams"
                         % camera)
    return img


def click_window(img, W, L):
    """The window: asks for each mark in turn; returns [(mark, u, v)] or None (cancelled)."""
    import cv2
    mk = marks(W, L)
    order = sorted(mk)
    clicks, k = [], [0]
    pending = []

    def on_mouse(ev, x, y, *_):
        if ev == cv2.EVENT_LBUTTONDOWN:
            pending.append((x, y))
    win = "floor calibration: click the mark asked for (S skip, U undo, Enter done, Esc cancel)"
    cv2.namedWindow(win)
    cv2.setMouseCallback(win, on_mouse)
    while True:
        while pending and k[0] < len(order):
            u, v = pending.pop(0)
            clicks.append((order[k[0]], float(u), float(v)))
            k[0] += 1
        show = img.copy()
        for n, u, v in clicks:
            cv2.circle(show, (int(u), int(v)), 5, (255, 0, 255), 2)
            cv2.putText(show, str(n), (int(u) + 6, int(v) - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 1)
        msg = ("click mark %d: %s (%.0f, %.0f cm)" % (order[k[0]], mk[order[k[0]]][2], mk[order[k[0]]][0],
                                                       mk[order[k[0]]][1]) if k[0] < len(order) else
               "all marks done: press Enter")
        cv2.rectangle(show, (0, 0), (show.shape[1], 44), (0, 0, 0), -1)
        cv2.putText(show, msg, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        cv2.putText(show, "%d clicked (6 or more needed)   S skip   U undo   Enter done   Esc cancel" % len(clicks),
                    (6, 38), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 200, 200), 1)
        cv2.imshow(win, show)
        key = cv2.waitKey(30) & 0xFF
        if key in (13, 10):
            break
        if key == 27:
            cv2.destroyWindow(win)
            return None
        if key in (ord("s"), ord("S")) and k[0] < len(order):
            k[0] += 1
        if key in (ord("u"), ord("U")) and clicks:
            n_ = clicks.pop()[0]
            k[0] = order.index(n_)
    cv2.destroyWindow(win)
    return clicks


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--camera", default=None, help="webcam number (0, 1, ...: python3 tools/fleet/fleet.py cams)")
    ap.add_argument("--picture", default=None, help="a saved picture instead of a webcam")
    ap.add_argument("--role", choices=("overhead", "side"), default="overhead",
                    help="overhead = camera 1, side = camera 2 (also the second overhead camera of a split table)")
    ap.add_argument("--height-cm", type=float, default=None, help="the lens's height above the table, if measured")
    ap.add_argument("--clicks", default=None, help="no window: 'u,v;u,v;...' in the order of --marks")
    ap.add_argument("--marks", default=None, help="no window: the mark numbers of --clicks, e.g. 1,2,3,4,5,6")
    ap.add_argument("--no-save", action="store_true", help="fit and say, save nothing")
    a = ap.parse_args(argv)
    import cv2
    W, L = table_size()
    if a.picture:
        img = cv2.imread(a.picture)
        if img is None:
            raise SystemExit("cannot read %s" % a.picture)
    else:
        w_, h_ = capture_size()
        img = grab(a.camera if a.camera is not None else (0 if a.role == "overhead" else 1), w_, h_)
        if (img.shape[1], img.shape[0]) != (w_, h_):
            print("NOTE: the webcam gave %d x %d, not the site's %d x %d: the recorder will get the same, so the "
                  "calibration matches it; to make it the site's size: python3 tools/fleet/sites.py local set "
                  "capture.width %d (and capture.height %d)" % (img.shape[1], img.shape[0], w_, h_, img.shape[1],
                                                                 img.shape[0]))
    print("Table %.0f x %.0f cm; camera %s; picture %d x %d." % (W, L, a.role, img.shape[1], img.shape[0]))
    if a.clicks:
        uv = [tuple(float(q) for q in c.split(",")) for c in a.clicks.split(";") if c.strip()]
        ns = [int(q) for q in a.marks.split(",")]
        clicks = [(n, u, v) for n, (u, v) in zip(ns, uv)]
    else:
        clicks = click_window(img, W, L)
        if clicks is None:
            print("Cancelled: nothing saved.")
            return 1
    cam, words = fit(clicks, (img.shape[1], img.shape[0]), W, L, a.height_cm, a.role)
    print(words)
    C = cam.center
    print("The fit puts the lens %.0f cm above the table, over (%.0f, %.0f) cm." % (C[2], C[0], C[1]))
    if a.no_save:
        return 0
    path, ptr, pic = save(cam, a.role, img, W, L, clicks)
    print("Saved: %s (the %s camera's calibration for this site: %s)." % (path, a.role, ptr))
    rc = 0
    try:                       # (e35) what each camera sees of the table, and both together
        import camera_coverage as CC
        models = CC.site_models()
        models[a.role] = cam
        rep = CC.report(models, (0.0, 0.0, W, L))
        for w in rep["words"]:
            print(w)
        if pic:
            import cv2
            im = cv2.imread(pic)
            mk = rep["masks"][a.role]
            xs, ys = rep["xs"], rep["ys"]
            edge = mk & ~(np.roll(mk, 1, 0) & np.roll(mk, -1, 0) & np.roll(mk, 1, 1) & np.roll(mk, -1, 1))
            for i, j in zip(*np.where(edge)):
                u, v = cam.project((float(xs[i]), float(ys[j]), CC.OBJ_Z_CM))
                if np.isfinite(u) and np.isfinite(v):
                    cv2.circle(im, (int(u), int(v)), 1, (0, 220, 255), -1)
            cv2.putText(im, "%s sees %.0f%% of the table; all cameras %.0f%%" % (
                a.role, rep["per_camera"].get(a.role, 0.0), rep["union"]), (10, im.shape[0] - 12),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 220, 255), 2)
            cv2.imwrite(pic, im)
        d = os.path.join(REPO, "logs", "floorcal")
        print("Coverage map (top-down): %s" % CC.coverage_png(rep, (0.0, 0.0, W, L), os.path.join(
            d, "coverage-%s.png" % time.strftime("%Y%m%d-%H%M%S"))))
        rc = 0 if rep["union"] >= CC.WARN_PCT else 0      # said loudly; the calibration itself is still good
    except Exception as e:  # noqa: BLE001  (never loses a calibration)
        print("(coverage not worked out: %s)" % e)
    if pic:
        print("Check picture (the green 1 ft grid should lie on the table, the red line on its edge, the yellow dots "
              "where this camera's view ends): %s" % pic)
    return rc


if __name__ == "__main__":
    sys.exit(main())
