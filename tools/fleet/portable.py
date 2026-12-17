#!/usr/bin/env python3
"""(e34) What differs between the Pi (Linux) and a laptop (Linux, Mac or Windows) for the fleet's programs, in one
place: process priority (`nice`), the hang-up signal, the camera backend OpenCV opens a USB webcam with, and where
temporary files go. The Pi's behaviour is unchanged: every helper gives exactly what the code used before on Linux.

    python3 tools/fleet/portable.py        # what this computer is, in words

Changelog: portable-2026-12-14e34 first version (the laptop path for the new 8 x 8 ft table, 16 Dec).
           portable-2026-12-15e35 laptop_words (the Pi's commands and words said as the laptop's).
"""
import os
import shutil
import signal
import sys
import tempfile

VERSION = "portable-2026-12-15e35"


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


# (e35) the laptop's own wording: messages written for the Pi (tmux sessions, ./run-fleet-pi.sh commands, "on the Pi")
# say what to type on the laptop instead, when fleet.py started the program (it sets MIRLT_LAPTOP=1)
LAPTOP_WORDS = (
    ("Ctrl+C (or ./run-fleet-pi.sh freeroam-stop) stops", "Ctrl+C in this window (or `python3 tools/fleet/fleet.py "
     "stopall` in another window) stops"),
    ("./run-fleet-pi.sh freeroam-stop", "python3 tools/fleet/fleet.py stopall (in another window)"),
    ("./run-fleet-pi.sh stopall", "python3 tools/fleet/fleet.py stopall (in another window)"),
    ("Ctrl+C, freeroam-stop, or the tmux session closed", "Ctrl+C, fleet.py stopall, or this window closed"),
    ("(tmux attach -t fleet)", "(the recorder's messages: logs/laptop-recorder.txt)"),
    ("./run-fleet-pi.sh space", "free some disk space on this laptop"),
    ("saved on the Pi", "saved on this laptop"),
    ("on the Pi", "on this laptop"),
    ("the Pi's", "this laptop's"),
)


def laptop_words(s):
    """(e35) s with the Pi's commands and words replaced by the laptop's (only when MIRLT_LAPTOP=1)."""
    if os.environ.get("MIRLT_LAPTOP") != "1" or not isinstance(s, str):
        return s
    for a, b in LAPTOP_WORDS:
        s = s.replace(a, b)
    return s
