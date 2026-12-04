#!/usr/bin/env python3
"""The identity light, camera side (e25, Nick 4 Dec, decisions D1 / D2): which spot is this robot?

At home the robots are tracked by their lights, and during a run each robot blinks its own code (blink.h: one 100 ms
flash every 0.3 / 0.4 / 0.5 s). The Pi asks ONE robot for its identity light (`idl <ms>`, firmware 2026-12-04e25: both
top lights steady white for that long, in place of its blink code) and this module finds the one spot whose lights
stopped blinking, with no movement and in about 2 s:

    darkest picture of the window BEFORE the ask   (a blinking light is dark in it: it is off 2/3 of the time or more)
    darkest picture of the window DURING the light (a steady light is lit in every picture; a blinking one is dark)
    the spot that is bright in the second and dark in the first is the robot asked.

A lamp, a window patch or a reflection is in both and cancels. A robot that drives during the window is dark in both
(its light is somewhere else in each picture). Robots on older firmware do not know `idl` and refuse `led` during a
run: nothing changes, nothing is found, and the run uses its check drive instead (freeroam_core.light_can).

    probe = LightProbe(cam, board_rect)          # cam: to_floor(u, v, z), px_per_cm(x, y, z) (the bridge's camera)
    probe.push(gray_picture, t)                  # every picture
    probe.ask("Left", 1.5, t_now)                # on the run's {"type": "light_ask", "robot": ..., "win_s": ...}
    res = probe.poll(t)                          # None, or dict(robot, t, found, x, y, strength, why) once, when done

Version / changelog:
  light-id-2026-12-04a  first version (e25). Not yet run on real pictures: the first home run after the flash is its
                        test (the e25 report's check-run steps); the thresholds below say what a DOE should set.
"""
import math

import cv2
import numpy as np

VERSION = "light-id-2026-12-04a"

SETTLE_S = 0.35         # CHOSEN: pictures this soon after the ask are not counted (the command's way to the robot, about
                        # 0.1 s, and the picture in flight). DOE: yes, with ID_LIGHT_MS (the same bench: found rate)
BEFORE_S = 1.2          # CHOSEN: the window before the ask (over two periods of the slowest blink code, 0.5 s). DOE: no
MIN_PICS = 3            # a window needs this many pictures (the darkest of fewer may still hold a flash). DOE: no
ROBOT_TOP_CM = 3.4      # the lights' height above the floor (e02_camera.ROBOT_TOP_CM)
ROBOT_CM = 9.5
THR_MIN = 25.0          # CHOSEN: grey levels a spot must gain (locate_light uses 30 on a lit room; the home board's
                        # whole range was 22 levels on 4 Dec, the lights saturate above it). DOE: yes (same bench)
THR_MAD = 8.0           # ... and this many robust sds of the whole difference picture (locate_light's)
CLEAR_RATIO = 1.5       # the strongest spot must beat the next by this (locate_light's 1.5)


def steady_spot(cam, before, during, board_rect=None, margin_cm=8.0, z_cm=ROBOT_TOP_CM):
    """The spot whose light is steady in `during` and was not in `before` (lists of grey pictures, uint8). Returns
    (dict(x, y, strength, n_spots), words) or (None, why)."""
    if len(before) < MIN_PICS or len(during) < MIN_PICS:
        return None, "too few pictures (%d before, %d during; %d needed)" % (len(before), len(during), MIN_PICS)
    b = np.min(np.stack(before), axis=0).astype(np.float32)
    a = np.min(np.stack(during), axis=0).astype(np.float32)
    d = a - b
    sub = d[::4, ::4]
    d -= float(np.median(sub))                    # the whole picture brighter or darker (a cloud, the lamp): taken out
    mad = float(np.median(np.abs(sub - np.median(sub))))
    thr = max(THR_MIN, THR_MAD * 1.4826 * mad)
    mask = (d > thr).astype(np.uint8)
    n, lab, stats, cents = cv2.connectedComponentsWithStats(mask, connectivity=8)
    cx = cy = 61.0
    if board_rect is not None:
        cx, cy = (board_rect[0] + board_rect[2]) / 2.0, (board_rect[1] + board_rect[3]) / 2.0
    rpx = ROBOT_CM * float(cam.px_per_cm(cx, cy, z_cm))
    spots = []
    for i in range(1, n):
        ar = int(stats[i, cv2.CC_STAT_AREA])
        if ar < 2 or ar > 0.6 * rpx * rpx:
            continue                              # a single pixel, or something far bigger than two lights
        u, v = cents[i]
        x, y = cam.to_floor(float(u), float(v), z_cm)
        if not (np.isfinite(x) and np.isfinite(y)):
            continue
        if board_rect is not None:
            x0, y0, x1, y1 = board_rect[:4]
            if not (min(x0, x1) - margin_cm <= x <= max(x0, x1) + margin_cm and
                    min(y0, y1) - margin_cm <= y <= max(y0, y1) + margin_cm):
                continue
        spots.append((float(x), float(y), float(d[lab == i].sum())))
    groups = []
    for x, y, s in sorted(spots, key=lambda q: -q[2]):
        g = next((g for g in groups if math.hypot(x - g["x"], y - g["y"]) < 1.3 * ROBOT_CM), None)
        if g is None:
            groups.append(dict(x=x, y=y, strength=s, n_spots=1))
        else:
            tot = g["strength"] + s
            g["x"] = (g["x"] * g["strength"] + x * s) / tot      # the two lights: their strength-weighted middle
            g["y"] = (g["y"] * g["strength"] + y * s) / tot
            g["strength"], g["n_spots"] = tot, g["n_spots"] + 1
    if not groups:
        return None, "no spot's lights went steady (threshold %.0f grey levels)" % thr
    groups.sort(key=lambda g: -g["strength"])
    if len(groups) > 1 and groups[0]["strength"] < CLEAR_RATIO * groups[1]["strength"]:
        return None, "two spots changed about as much (%.0f and %.0f): not told apart" % (
            groups[0]["strength"], groups[1]["strength"])
    return groups[0], "a steady light at %.1f, %.1f (%d spot%s, threshold %.0f)" % (
        groups[0]["x"], groups[0]["y"], groups[0]["n_spots"], "" if groups[0]["n_spots"] == 1 else "s", thr)


class LightProbe:
    """The bridge's side of one identity light at a time: keeps the last pictures, and after an ask compares the
    window before it with the window of the light."""

    def __init__(self, cam, board_rect=None, margin_cm=8.0, keep_s=BEFORE_S + 0.5):
        self.cam, self.rect, self.margin = cam, board_rect, margin_cm
        self.keep_s = keep_s
        self.pics = []            # (t, grey picture)
        self.job = None
        self.asked = self.found = 0

    def push(self, img, t):
        if img is None:
            return
        g = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        self.pics.append((float(t), g))
        keep = self.keep_s if self.job is None else self.keep_s + self.job["win"] + 1.0
        while self.pics and self.pics[0][0] < t - keep:
            self.pics.pop(0)

    def ask(self, robot, win_s, t):
        """The run asked `robot` for its identity light now (t), for win_s seconds."""
        self.asked += 1
        self.job = dict(robot=str(robot), t=float(t), win=max(0.3, float(win_s)))

    def poll(self, t):
        """Once the light's window is over: the answer (and the job is closed)."""
        j = self.job
        if j is None or t < j["t"] + j["win"]:
            return None
        self.job = None
        before = [g for tt, g in self.pics if j["t"] - BEFORE_S <= tt < j["t"]]
        during = [g for tt, g in self.pics if j["t"] + SETTLE_S <= tt <= j["t"] + j["win"] - 0.05]
        try:
            g, words = steady_spot(self.cam, before, during, self.rect, self.margin)
        except Exception as e:      # noqa: BLE001 (never the bridge's end)
            g, words = None, "could not compare the pictures: %s" % e
        res = dict(type="light_id", robot=j["robot"], t=round(j["t"] + j["win"] / 2.0, 3), found=g is not None,
                   why=words, n_before=len(before), n_during=len(during))
        if g is not None:
            self.found += 1
            res.update(x=round(g["x"], 2), y=round(g["y"], 2), strength=round(g["strength"], 1))
        return res
