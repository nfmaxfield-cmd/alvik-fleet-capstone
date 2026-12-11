#!/usr/bin/env python3
"""No pictures from a camera (build e12, Nick 10 Nov: "a warning or a stop when the cameras send no pictures").

The camera bridges (tag_bridge.py at a roof-tag site, cam_bridge.py at home) call FrameWatch.saw(camera) for every
picture the recorder's stream gives. A small thread checks every CHECK_S: a camera with no new picture for NO_PICTURE_S
is said LOUDLY (a line in capitals, repeated every REPEAT_S while it lasts), written as a `no_pictures` event in the
bridge's events.jsonl and sent to the run as a message {"type": "camera", "state": "no_pictures", ...} on the same port
as the fixes. When pictures come back: `pictures_back` (event and message, state "pictures") with how long it lasted.

What the robots do is NOT decided here: with no pictures there are no camera fixes, and each run's existing safety rules
for a robot the camera no longer sees take over (the calibration stops a leg after LOST_HOLD_S and holds; school
missions hold a lost robot; free roam drives on its dead-reckoning bubble, then find-me / holds). They carry on when
fixes come back (graceful degradation: a run ends only where those rules say safety cannot be kept). The runs print the
message loudly and log it (freeroam events, run_plan log, calib events) so the cause is named, not just "lost".

Switch: MIRLT_FRAME_WATCH=0 (the bridges as before e12).
"""
import os
import threading
import time

VERSION = "2026-12-11e32"   # e32 (11 Dec 04:17: the cameras' USB devices vanished, error -71, only a reboot fixed it): when every camera has been silent RESTART_AFTER_S the USB devices are checked once per silence (usb_fn, usb_watch.Watch.silent_words, MIRLT_USB_WATCH): vanished devices are said, pushed and sent with the fix (replug or reboot). Before: "2026-12-11e31b"   # e31b (the 10-11 Dec battery-out run: the recorder process ended at 04:17 and nothing restarted it for 54 min): when every watched camera has had no picture for RESTART_AFTER_S the recorder is started again (restart_fn, MIRLT_REC_RESTART), at most once every RESTART_EVERY_S, said and pushed. Before: "2026-11-24e24"   # e24 (the audit's B6): the no-pictures warning names a real command (rec), not `status`. Before: "2026-11-10e13"   # e13 (10 Nov, Nick: derived, risk-based thresholds): the camera's "no pictures" is now a
#                             gap longer than this stream's own normal gaps (derived from the pictures it sent), not a
#                             fixed 3 s; what each ROBOT does is decided by the run from its own risk
#                             (safety_rules.no_picture_limit). MIRLT_FRAME_WATCH_GAP=fixed: e12's 3 s. 2026-11-10a: e12
NO_PICTURE_S = 3.0      # e12's fixed 3 s: now only (a) the switch MIRLT_FRAME_WATCH_GAP=fixed and (b) the start-up limit
                        # until GAP_MIN_N gaps have been measured (the stream is connecting)
GAP_FACTOR = 3.0        # (e13) "no pictures" = no picture for GAP_FACTOR x this stream's 99th-percentile gap between
                        # pictures (its last GAP_WINDOW gaps): a stream that normally hiccups for 0.2 s is called silent
                        # after 0.6 s. CHOSEN; DOE row (docs/doe-backlog.md, e13): the factor against false "no
                        # pictures" in real runs' logs (the 5-minute file roll-over included)
GAP_FLOOR_S = 0.3       # (e13) never under this (half the runs' 0.6 s "lost" definition). CHOSEN, no DOE (a floor)
GAP_WINDOW = 300        # gaps kept per camera (10-20 s of pictures). Not a tuning number
GAP_MIN_N = 50          # gaps measured before the derived limit is used
REPEAT_S = 10.0         # chosen: said again this often while it lasts. No DOE (a reminder)
CHECK_S = 0.5           # how often the thread looks. No DOE
RESTART_AFTER_S = 10.0  # (e31b) CHOSEN: every camera silent this long = the recorder is down (one REPEAT_S; a camera's
                        # own gap limit is under 1 s, so 10 s is never a hiccup); DOE: no (a restart costs ~8 s of
                        # pictures, a missed one the rest of the run)
RESTART_EVERY_S = 60.0  # (e31b) CHOSEN: at most one restart a minute (the recorder needs ~8 s to start and check). No DOE


def enabled():
    import sys as _s
    _d = os.path.dirname(os.path.abspath(__file__))
    if _d not in _s.path:
        _s.path.insert(0, _d)
    import safety_group as SG_                    # (e19, audit 8: through the Safety group, as every run type)
    return SG_.flag("MIRLT_FRAME_WATCH")


class FrameWatch:
    def __init__(self, cams, send=None, event=None, say=print, gap_s=None, clock=time.time, thread=True,
                 restart_fn=None, usb_fn=None):
        self.cams = list(cams)
        self.usb_fn = usb_fn                        # (e32) every camera silent: what vanished on USB (words or None)
        self.usb_said = False
        self.restart_fn = restart_fn                # (e31b) starts the recorder again (None: only warned)
        self.restarts = []                          # (e31b) times a restart was asked
        self.send, self.event, self.say_ = send, event, say
        self.fixed = gap_s is not None or os.environ.get("MIRLT_FRAME_WATCH_GAP", "derived") == "fixed"
        self.gap_s, self.clock = float(gap_s if gap_s is not None else NO_PICTURE_S), clock
        self.intervals = {c: [] for c in self.cams}   # (e13) the gaps between this camera's pictures
        t = clock()
        self.last = {c: t for c in self.cams}       # the start counts as a picture (the stream is connecting)
        self.out = {}                               # camera -> (since, last said)
        self.gaps = []                              # (camera, start, length s) of every gap that ended
        self.lock = threading.Lock()
        self.stop_ = threading.Event()
        self.th = None
        if thread:
            self.th = threading.Thread(target=self._loop, daemon=True, name="frame-watch")
            self.th.start()

    def saw(self, cam):
        now = self.clock()
        back = None
        with self.lock:
            if cam in self.last and cam not in self.out:
                iv = self.intervals.setdefault(cam, [])
                iv.append(now - self.last[cam])
                del iv[:-GAP_WINDOW]
            self.last[cam] = now
            if cam in self.out:
                since, _ = self.out.pop(cam)
                back = now - since
                self.gaps.append((cam, since, back))
        if back is not None:
            self._tell(cam, "pictures", "CAMERA %s: pictures again after %.1f s with none; the robots carry on as their "
                                        "rules allow" % (cam, back), gap_s=round(back, 2))

    def limit_s(self, cam):
        """(e13) This camera's "no pictures" limit: GAP_FACTOR x its 99th-percentile gap between pictures (at least
        GAP_FLOOR_S); e12's fixed NO_PICTURE_S until GAP_MIN_N gaps are measured, or with the switch."""
        iv = self.intervals.get(cam) or []
        if self.fixed or len(iv) < GAP_MIN_N:
            return self.gap_s
        q = sorted(iv)[min(len(iv) - 1, int(0.99 * len(iv)))]
        return max(GAP_FLOOR_S, GAP_FACTOR * q)

    def check(self):
        now = self.clock()
        tell = []
        with self.lock:
            for c, t in self.last.items():
                age = now - t
                if age < self.limit_s(c):
                    continue
                st = self.out.get(c)
                if st is None:
                    self.out[c] = (t, now)
                    tell.append((c, age, True))
                elif now - st[1] >= REPEAT_S:
                    self.out[c] = (st[0], now)
                    tell.append((c, age, False))
        all_out = bool(self.out) and all(c in self.out for c in self.last)
        if not all_out:
            self.usb_said = False
        elif self.usb_fn is not None and not self.usb_said and \
                min(now - st[0] for st in self.out.values()) >= RESTART_AFTER_S:
            self.usb_said = True                    # (e32) once per silence
            try:
                w_ = self.usb_fn()
            except Exception:  # noqa: BLE001
                w_ = None
            if w_:
                self._tell("all", "usb_gone", w_)
                try:
                    import notify as NT
                    NT.push("Cameras: USB problem", w_, tag="camera")
                except Exception:  # noqa: BLE001
                    pass
        if self.restart_fn is not None and self.out and all(c in self.out for c in self.last) and \
                min(now - st[0] for st in self.out.values()) >= RESTART_AFTER_S and \
                (not self.restarts or now - self.restarts[-1] >= RESTART_EVERY_S):
            self.restarts.append(now)
            words = ("RECORDER DOWN: no picture from any camera for %.0f s: starting the recorder again (restart %d)"
                     % (min(now - st[0] for st in self.out.values()), len(self.restarts)))
            self._tell("all", "restart", words, restart=len(self.restarts))
            try:
                import notify as NT
                NT.push("Cameras: recorder restarted", words, tag="camera")
            except Exception:  # noqa: BLE001
                pass
            threading.Thread(target=self._restart, daemon=True).start()
        for c, age, first in tell:
            lim = self.limit_s(c)
            self._tell(c, "no_pictures", "CAMERA %s: NO NEW PICTURE FOR %.1f S%s (its normal gaps call for one within "
                                         "%.1f s). Each robot is slowed or held by its own risk (speed, heading, room to "
                                         "the edge); they carry on when pictures come back. Check the camera's cable and "
                                         "the recorder (on the Pi: ./run-fleet-pi.sh rec starts it again; its picture is at http://<the Pi's address>:8000)" % (
                                             c.upper(), age, "" if first else " (STILL NONE)", lim),
                       age_s=round(age, 1), first=first, limit_s=round(lim, 2))
        return [c for c, _a, _f in tell]

    def none_now(self):
        with self.lock:
            return sorted(self.out)

    def _tell(self, cam, state, words, **kw):
        try:
            self.say_(words)
        except Exception:  # noqa: BLE001
            pass
        if self.event:
            try:
                self.event("no_pictures" if state == "no_pictures" else "pictures_back", cam=cam, **kw)
            except Exception:  # noqa: BLE001
                pass
        if self.send:
            try:
                self.send(dict({"type": "camera", "state": state, "cam": cam, "t": round(self.clock(), 3),
                                "words": words}, **kw))
            except Exception:  # noqa: BLE001
                pass

    def _restart(self):
        try:
            self.restart_fn()
        except Exception as e:  # noqa: BLE001
            try:
                self.say_("(the recorder restart failed: %s)" % e)
            except Exception:  # noqa: BLE001
                pass

    def _loop(self):
        while not self.stop_.wait(CHECK_S):
            self.check()

    def close(self):
        self.stop_.set()
        if self.th is not None:
            self.th.join(timeout=2.0)


def camera_words(msg):
    """The words a run says for a {"type": "camera"} message (None for anything else)."""
    if not isinstance(msg, dict) or msg.get("type") != "camera":
        return None
    return str(msg.get("words") or "CAMERA %s: %s" % (msg.get("cam"), msg.get("state")))
