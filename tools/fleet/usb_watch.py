#!/usr/bin/env python3
"""(e32, MIRLT_USB_WATCH) The Pi's USB cameras and its throttle flags, for the free roam and the camera bridge.

11 Dec 04:17: both cameras went silent at once; the kernel said "usb 1-1.4: ... error -71 ... unable to enumerate USB
device" and only a reboot brought them back, while the run only knew "no pictures". 11 Dec: `vcgencmd get_throttled`
read 0x80000 (the soft temperature limit had been reached since boot) and nothing logged it.

  Watch(folder)            the USB devices and /dev/video* nodes now, and the throttle flags (logged to usb_watch.csv)
  .start_words()           lines to say at a run's start (the cameras seen, the throttle flags decoded, flagged if set)
  .silent_words()          every camera silent: what vanished since the start (USB devices, video nodes), the kernel's
                           USB errors when it can read them, and the fix ("replug ... or reboot the Pi"); None if
                           nothing vanished (then the recorder restart is the right first fix)
  .end_words()             the throttle flags again at the run's end, flagged if anything new happened

Every command is run through `run` (subprocess.run by default) so the tests feed it recorded outputs. Nothing here
changes the Pi.

    python3 tools/fleet/usb_watch.py          # what it sees now

Version / changelog:
  usb-watch-2026-12-11e32  first version (e32).
"""
import csv
import glob as _glob
import os
import subprocess
import sys
import time

VERSION = "usb-watch-2026-12-11e32"
# vcgencmd get_throttled bits (Raspberry Pi documentation): now (0-3) and since boot (16-19)
THROTTLE_BITS = {0: "under-voltage now", 1: "ARM frequency capped now", 2: "throttled now",
                 3: "soft temperature limit now", 16: "under-voltage has occurred", 17: "frequency capping has occurred",
                 18: "throttling has occurred", 19: "soft temperature limit has occurred"}
CAMERA_WORDS = ("camera", "webcam", "video", "uvc", "logitech", "hd pro", "usb2.0 pc", "brio", "c920", "c270")


def _sh(run, args):
    try:
        p = run(args, capture_output=True, text=True, timeout=5)
        return p.stdout if getattr(p, "returncode", 0) == 0 else None
    except (OSError, subprocess.SubprocessError, ValueError):
        return None


def throttled(run=subprocess.run):
    """(value, [words]) of `vcgencmd get_throttled`; (None, []) when it cannot be read (not a Pi)."""
    out = _sh(run, ["vcgencmd", "get_throttled"])
    if not out or "=" not in out:
        return None, []
    try:
        v = int(out.strip().split("=", 1)[1], 16)
    except ValueError:
        return None, []
    return v, [w for b, w in sorted(THROTTLE_BITS.items()) if v & (1 << b)]


def usb_devices(run=subprocess.run):
    """The lsusb lines (bus/device numbers dropped: a replugged camera comes back with a new device number)."""
    out = _sh(run, ["lsusb"]) or ""
    res = []
    for line in out.splitlines():
        line = line.strip()
        if " ID " in line:
            res.append(line.split(" ID ", 1)[1])
    return sorted(res)


def cameras_of(devs):
    return [d for d in devs if any(w in d.lower() for w in CAMERA_WORDS)]


def usb_errors(run=subprocess.run):
    """The kernel's recent USB errors (dmesg; None when it cannot be read without root)."""
    out = _sh(run, ["dmesg"])
    if out is None:
        out = _sh(run, ["journalctl", "-k", "-n", "300", "--no-pager"])
    if out is None:
        return None
    return [ln.strip() for ln in out.splitlines()[-300:] if "usb" in ln.lower() and
            ("error -71" in ln or "unable to enumerate" in ln.lower() or "disconnect" in ln.lower())][-5:]


class Watch:
    def __init__(self, folder=None, run=subprocess.run, globf=_glob.glob, clock=time.time):
        self.run, self.globf, self.clock = run, globf, clock
        self.folder = folder
        self.devs0 = usb_devices(run)
        self.video0 = sorted(globf("/dev/video*"))
        self.thr0 = throttled(run)
        self.said_silent = False
        self.log("start", devices=len(self.devs0), cameras="; ".join(cameras_of(self.devs0)),
                 video="; ".join(self.video0), throttled=self._hex(self.thr0[0]), words="; ".join(self.thr0[1]))

    @staticmethod
    def _hex(v):
        return "" if v is None else "0x%x" % v

    def log(self, what, **kw):
        if not self.folder:
            return
        try:
            p = os.path.join(self.folder, "usb_watch.csv")
            row = dict(t=round(self.clock(), 2), what=what, devices="", cameras="", video="", throttled="", words="")
            row.update(kw)
            new = not os.path.exists(p)
            with open(p, "a", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(row))
                if new:
                    w.writeheader()
                w.writerow(row)
        except OSError:
            pass

    def start_words(self):
        v, words = self.thr0
        out = ["USB cameras at the start: %s; video nodes: %s." % (
            ", ".join(cameras_of(self.devs0)) or "none named as a camera (%d USB devices)" % len(self.devs0),
            ", ".join(self.video0) or "none")]
        if v is None:
            out.append("Throttle flags: not readable here (vcgencmd: not a Pi?).")
        elif v == 0:
            out.append("Throttle flags at the start: 0x0 (no under-voltage, capping or heat limit since boot).")
        else:
            out.append("!! THROTTLE FLAGS AT THE START: %s (%s). A heat or power limit since the Pi booted: the "
                       "planner may run slower; cooling or the power supply is worth checking." % (
                           self._hex(v), "; ".join(words)))
        return out

    def silent_words(self):
        """Every camera silent: what vanished since the start, with the fix; None when nothing vanished."""
        devs = usb_devices(self.run)
        video = sorted(self.globf("/dev/video*"))
        gone_d = [d for d in cameras_of(self.devs0) if d not in devs]
        gone_v = [v for v in self.video0 if v not in video]
        errs = usb_errors(self.run)
        self.log("silent", devices=len(devs), cameras="; ".join(cameras_of(devs)), video="; ".join(video),
                 words="gone: %s; kernel: %s" % ("; ".join(gone_d + gone_v) or "nothing",
                                                 " | ".join(errs or []) or "-"))
        if not gone_d and not gone_v and not (errs or []):
            return None
        return ("CAMERA USB PROBLEM: every camera is silent and %s%s. The recorder cannot fix this: replug the "
                "camera's USB cable, or reboot the Pi (on the Pi: sudo reboot), then start the run again. (11 Dec 04:17 "
                "was this: 'error -71 ... unable to enumerate', fixed only by a reboot.)" % (
                    ("the USB devices are gone: %s" % ", ".join(gone_d + gone_v)) if (gone_d or gone_v)
                    else "the kernel reports USB errors",
                    (" (kernel: %s)" % " | ".join(errs)) if errs else ""))

    def end_words(self):
        v, words = throttled(self.run)
        self.log("end", throttled=self._hex(v), words="; ".join(words))
        if v is None:
            return "Throttle flags at the end: not readable here."
        new = [w for w in words if w not in self.thr0[1]]
        if v == 0:
            return "Throttle flags at the end: 0x0 (no under-voltage, capping or heat limit since boot)."
        return "%sThrottle flags at the end: %s (%s)%s." % (
            "!! " if new else "", self._hex(v), "; ".join(words),
            (": NEW during this run: %s" % "; ".join(new)) if new else ", as at the start")


def main():
    w = Watch()
    for line in w.start_words():
        print(line)
    print(w.silent_words() or "Nothing vanished since this start.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
