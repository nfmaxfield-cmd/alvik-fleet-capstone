#!/usr/bin/env python3
"""(e34) What differs between the Pi (Linux) and a laptop (Linux, Mac or Windows) for the fleet's programs, in one
place: process priority (`nice`), the hang-up signal, the camera backend OpenCV opens a USB webcam with, and where
temporary files go. The Pi's behaviour is unchanged: every helper gives exactly what the code used before on Linux.

    python3 tools/fleet/portable.py        # what this computer is, in words

Changelog: portable-2026-12-14e34 first version (the laptop path for the new 8 x 8 ft table, 16 Dec).
"""
import os
import shutil
import signal
import sys
import tempfile

VERSION = "portable-2026-12-14e34"


def system():
    """"linux", "mac" or "windows"."""
    if sys.platform.startswith("win"):
        return "windows"
    if sys.platform == "darwin":
        return "mac"
    return "linux"


def nice_prefix(n):
    """["nice", "-n", "<n>"] where `nice` exists (the Pi, Linux, Mac), [] where it does not (Windows)."""
    return ["nice", "-n", str(int(n))] if shutil.which("nice") else []


def hangup_signals():
    """The signals that mean "the terminal went away": SIGHUP where it exists (not on Windows)."""
    return [s for s in (getattr(signal, "SIGHUP", None),) if s is not None]


def on_hangup(handler):
    """signal.signal(SIGHUP, handler) where SIGHUP exists; nothing on Windows (closing the window ends the program)."""
    for s in hangup_signals():
        try:
            signal.signal(s, handler)
        except (ValueError, OSError):
            pass


def camera_backend(cv2):
    """The OpenCV backend for a USB webcam by number: V4L2 on Linux (as the Pi always used), DirectShow on Windows
    (the one that honours MJPG and the picture size there), AVFoundation on a Mac."""
    sysn = system()
    if sysn == "windows":
        return getattr(cv2, "CAP_DSHOW", 0)
    if sysn == "mac":
        return getattr(cv2, "CAP_AVFOUNDATION", 0)
    return getattr(cv2, "CAP_V4L2", 0)


def temp_dir():
    """TMPDIR / the system's temporary folder (/tmp on the Pi, as before)."""
    return os.environ.get("TMPDIR") or tempfile.gettempdir()


def words():
    return ("This computer: %s (Python %s). nice: %s. Hang-up signal: %s. Webcams opened with OpenCV's %s backend." % (
        system(), sys.version.split()[0], "yes" if shutil.which("nice") else "no (Windows)",
        "yes" if hangup_signals() else "no (Windows)",
        {"linux": "V4L2", "mac": "AVFoundation", "windows": "DirectShow"}[system()]))


if __name__ == "__main__":
    print(words())
