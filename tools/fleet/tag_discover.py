#!/usr/bin/env python3
"""(e35) AprilTags on robots nobody typed in (Nick 15 Dec: "The system should see it, read it, name it, and track it").

The six new school robots will probably carry AprilTags on top. Their family, their ids and which robot wears which are
unknown, and nobody types them. This module finds all three from the cameras and the robots' own movement:

  family     every common family is tried on the same pictures (tag36h11, tagStandard41h12, tag25h9, tag16h5): the
             family with the most ids read CONSISTENTLY (in most pictures, at the same spot) wins. tag16h5 reads clutter
             easily, so it wins only when its ids are read in nearly every picture.
  which      each robot the laptop hears is asked, ONE AT A TIME, to turn a quarter turn on its spot and back. The tag
             whose heading turned by about that much (and stayed where it was) is that robot's; it takes the robot's
             own name (AL-xxxx or whatever `fleet.py name` gave it). Nothing is typed.
  landmarks  a tag that never turns or moves while robots turn is not a robot: a reference tag on the table (kept as a
             landmark, never driven toward or named).
  height     the tag sits above the table (the robot's top ~4 cm + Nick's ~2.5 cm raise: 6.5 cm is the STARTING GUESS).
             A floor calibration puts a tag seen off the camera's axis too far out by about off-axis distance x tag
             height / camera height (1 m off-axis, 6.5 cm, 200 cm: 3.3 cm). Where two cameras both see a tag (the
             overlap of the split layout) the height at which their two readings agree IS the tag's height: measured,
             not typed (estimate_height). A tape-measure value can be typed instead (`fleet.py tags height 6.8`).
  size       the printed square's size is measured from the reads at that height (the median over robot tags).

Everything found is saved in the site's settings folder (tags_found.json) and used by `fleet.py freeroam` when the
switch MIRLT_TAG_TRACKING is on its automatic default (tags when found, else the lights as before).

Changelog: tag-discover-2026-12-15e35 first version.
"""
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.dirname(HERE)
for p in (HERE, os.path.join(TOOLS, "recognition"), os.path.join(TOOLS, "experiment"), os.path.join(TOOLS, "sim")):
    if p not in sys.path:
        sys.path.insert(0, p)

import tagcore as TC   # noqa: E402

VERSION = "tag-discover-2026-12-15e35"
COMMON = ("tag36h11", "tagStandard41h12", "tag25h9", "tag16h5")
SEEN_SHARE = 0.6          # CHOSEN: an id counts when it is read in at least this share of the pictures of a camera
                          # (a standing tag under steady light reads in ~100 %; a clutter false read in a few). DOE: yes
                          # (empty-table pictures in the room: false reads per family against this line)
SEEN_SHARE_16H5 = 0.9     # CHOSEN: tag16h5 (5-bit spacing: clutter decodes as it) only counts when read nearly always
SAME_SPOT_PX = 4.0        # CHOSEN: a standing tag's reads stay within this many pixels (a false read jumps). No DOE:
                          # a few times the corner noise
TURN_DEG = 90.0           # the quarter turn each robot makes on its spot to be paired
TURN_TOL_DEG = 35.0       # CHOSEN: the paired tag's heading change is TURN_DEG within this (wheel slip, a tilted tag)
STILL_DEG = 10.0          # CHOSEN: every other tag's heading changes by less than this (corner noise ~1-3 deg)
MOVE_MAX_CM = 8.0         # CHOSEN: the paired tag's middle moves at most this much (a tag a few cm off the turning
                          # point swings that far; parallax at a wrong height adds a little). No DOE: geometry
HEIGHT_GUESS_CM = 6.5     # STARTING GUESS: the Alvik's top ~4 cm (repo: "the robot's top (4 cm up)") + Nick's ~1 in
                          # raise (2.5 cm). Measured on the day by estimate_height or a tape measure
TAG_CM_GUESS = 9.0        # STARTING GUESS: "about the size of the robot's top" (the body is 9.5 cm): the black square
FOUND_FILE = "tags_found.json"


def available(families=COMMON):
    """[(family, backend)] this computer can read; the others with why not."""
    ok, missing = [], []
    for f in families:
        be = TC.backend_for(f)
        (ok if be else missing).append((f, be))
    return ok, [f for f, _ in missing]


def scan(frames, families=COMMON, upscale=2.0):
    """frames: {cam: [grey pictures]}. Every family this computer has, on every picture (the whole picture, enlarged).
    Returns {family: {cam: {id: [Detection, ...]}}}, and the families that could not be tried."""
    ok, missing = available(families)
    out = {}
    for fam, be in ok:
        det = TC.TagDetector(fam, backend=be, upscale=upscale)
        out[fam] = {}
        for cam, pics in frames.items():
            per = {}
            for k, g in enumerate(pics):
                for d in det.detect_full(g, cam=cam, t=float(k)):
                    per.setdefault(d.id, []).append(d)
            out[fam][cam] = per
    return out, missing


def consistent(dets, n_frames, family):
    """An id's reads on one camera count when they are in enough pictures and at one spot (a standing tag)."""
    share = len({d.t for d in dets}) / float(max(1, n_frames))
    need = SEEN_SHARE_16H5 if family == "tag16h5" else SEEN_SHARE
    if share < need:
        return False
    c = np.array([d.center for d in dets])
    return bool(np.median(np.linalg.norm(c - np.median(c, 0), axis=1)) <= SAME_SPOT_PX)


def pick_family(sc, n_frames):
    """(family, {cam: [ids]}, words). The family with the most consistent ids over all cameras; None when none."""
    best, best_n, table = None, 0, {}
    for fam, cams in sc.items():
        ids = {cam: sorted(i for i, ds in per.items() if consistent(ds, n_frames.get(cam, 1), fam))
               for cam, per in cams.items()}
        n = len(set(i for v in ids.values() for i in v))
        table[fam] = (n, ids)
        if n > best_n or (n == best_n and best is not None and fam != "tag16h5" and best == "tag16h5"):
            best, best_n = fam, n
    words = "; ".join("%s: %d id(s)%s" % (f, n, (" (" + ", ".join("%s sees %s" % (c, v) for c, v in ids.items()) + ")")
                                          if n else "") for f, (n, ids) in table.items())
    if best is None or best_n == 0:
        return None, {}, "no tag read consistently in any family (%s)" % (words or "no family could be tried")
    return best, table[best][1], "%s chosen (%s)" % (best, words)


def heading_px(d):
    """The tag's heading in the picture (degrees, from its bottom edge's middle to its top edge's middle)."""
    p = d.corners
    f = (p[0] + p[1]) / 2.0 - (p[2] + p[3]) / 2.0
    return math.degrees(math.atan2(f[1], f[0]))


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def summary(dets):
    """{id: (u, v, heading_px, size_px)} medians of each id's reads (one camera)."""
    out = {}
    for i, ds in dets.items():
        c = np.median(np.array([d.center for d in ds]), 0)
        hs = [heading_px(d) for d in ds]
        h0 = hs[0]
        h = h0 + float(np.median([wrap180(x - h0) for x in hs]))
        out[i] = (float(c[0]), float(c[1]), wrap180(h), float(np.median([d.size_px for d in ds])))
    return out


def pair_by_turn(before, after, turned_deg=TURN_DEG, px_per_cm=None):
    """before / after: summary() of one camera around ONE robot's turn. Returns (id or None, words). The one id whose
    heading changed by about turned_deg (either way: a camera may be mirrored) while staying put; every other id still."""
    px_cm = px_per_cm or 2.0
    turned, still, other = [], [], []
    for i in set(before) & set(after):
        dh = wrap180(after[i][2] - before[i][2])
        mv = math.hypot(after[i][0] - before[i][0], after[i][1] - before[i][1]) / px_cm
        if abs(abs(dh) - abs(turned_deg)) <= TURN_TOL_DEG and mv <= MOVE_MAX_CM:
            turned.append((i, dh, mv))
        elif abs(dh) < STILL_DEG and mv < 2.0:
            still.append(i)
        else:
            other.append((i, round(dh, 1), round(mv, 1)))
    if len(turned) == 1:
        i, dh, mv = turned[0]
        return i, "tag %d turned %.0f deg and moved %.1f cm; %d other tag(s) stayed still" % (i, dh, mv, len(still))
    if not turned:
        return None, "no tag turned by about %.0f deg (changes: %s)" % (turned_deg, other or "none")
    return None, "more than one tag turned (%s): not sure which; try again" % ", ".join(str(t[0]) for t in turned)


def estimate_height(pairs, cams, z_lo=0.0, z_hi=25.0, step=0.1):
    """pairs: [(cam_a, det_a, cam_b, det_b)] the same tag read by two cameras at the same moment. The tag plane's height
    at which the two cameras' readings of its middle agree best (the median distance over the pairs, a grid search).
    Returns (z cm, gap cm at z, gap cm at 0 (the floor), n) or None with fewer than one pair."""
    import tag_geom as TG
    if not pairs:
        return None
    zs = np.arange(z_lo, z_hi + 1e-9, step)
    gaps = []
    for z in zs:
        g = []
        for ca, da, cb, db in pairs:
            pa = TG.plane_points(cams[ca], [da.center], z)[0]
            pb = TG.plane_points(cams[cb], [db.center], z)[0]
            if np.all(np.isfinite(pa)) and np.all(np.isfinite(pb)):
                g.append(float(np.hypot(*(pa - pb))))
        gaps.append(np.median(g) if g else np.inf)
    k = int(np.argmin(gaps))
    return float(zs[k]), float(gaps[k]), float(gaps[0]), len(pairs)


def tag_size_cm(cams, cam, d, z):
    import tag_geom as TG
    P = TG.plane_points(cams[cam], d.corners, z)
    return float(np.mean([np.linalg.norm(P[k] - P[(k + 1) % 4]) for k in range(4)]))


def parallax_cm(off_axis_cm, tag_z_cm, cam_height_cm):
    """How far out a tag at tag_z reads when taken to lie on the floor: off-axis x z / (H - z)."""
    return off_axis_cm * tag_z_cm / max(1e-6, cam_height_cm - tag_z_cm)


def found_path(conf_dir):
    return os.path.join(os.path.expanduser(conf_dir), FOUND_FILE)


def load_found(conf_dir):
    try:
        with open(found_path(conf_dir)) as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def save_found(conf_dir, d):
    p = found_path(conf_dir)
    os.makedirs(os.path.dirname(p), exist_ok=True)
    d = dict(d, made_by=VERSION, when=time.strftime("%Y-%m-%d %H:%M:%S"))
    with open(p + ".tmp", "w") as f:
        json.dump(d, f, indent=1)
    os.replace(p + ".tmp", p)
    return p


def bridge_tags(found):
    """The tag bridge's tags dict (tag_bridge.load_tags' shape) from tags_found.json."""
    return dict(family=found["family"], tag_cm=float(found.get("tag_cm") or TAG_CM_GUESS),
                roof_cm=float(found.get("roof_cm") or 9.5), height_cm=float(found.get("height_cm") or HEIGHT_GUESS_CM),
                ids={n: int(i) for n, i in (found.get("ids") or {}).items()},
                heights_cm={n: float(found.get("height_cm") or HEIGHT_GUESS_CM) for n in (found.get("ids") or {})},
                spares=list(found.get("landmarks") or []))
