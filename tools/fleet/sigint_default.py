#!/usr/bin/env python3
"""(e24, the 24 Nov usability audit, B1) Ctrl+C always reaches a run program.

A program started from a shell that IGNORES Ctrl+C (a script's `&`, nohup, an AI agent's background shell) inherits
"ignore" for SIGINT, and Python then never raises KeyboardInterrupt: Mission Control's STOP (a Ctrl+C to the run's
process group) did nothing, and the run stopped only 52 s later at the SIGTERM step, practice robots driving on
meanwhile. Each run program calls restore() first thing; Mission Control and mission_run also start their children
with child_default (SIGINT back to its default before the child's program starts).

Safety switch MIRLT_SIGINT_RESTORE (tools/fleet/safety_group.py): 1 (automatic) | 0: left as inherited, as before e24.

Changelog
  2026-12-04  e24b (the audit of e24): preexec_fn is no longer used from Mission Control's threaded server (Python's
              own documentation calls it unsafe with threads). A child started from a process whose SIGINT is handled
              (restore() ran at its start) gets the default by itself at exec; only when this process still IGNORES
              SIGINT (imported, not started as a program) is the child started through wrap(): this file run as a
              small program that sets the default and then becomes the command. preexec() and child_default() stay
              for callers outside the fleet (MIRLT_SIGINT_CHILD=preexec: e24's way).
  2026-11-24  first version (e24).
"""
import signal

VERSION = "sigint-default-2026-12-04e24b"   # before: "sigint-default-2026-11-24"


def on():
    try:
        import safety_group as SG
        return SG.flag("MIRLT_SIGINT_RESTORE")
    except Exception:  # noqa: BLE001  (a program outside tools/fleet's path: the safe default)
        return True


def restore():
    """SIGINT ignored at start -> Python's own handler (KeyboardInterrupt). Returns True when it changed something."""
    try:
        if on() and signal.getsignal(signal.SIGINT) == signal.SIG_IGN:
            signal.signal(signal.SIGINT, signal.default_int_handler)
            return True
    except (ValueError, OSError):      # not the main thread (tests)
        pass
    return False


def child_default():
    """preexec_fn for subprocess.Popen: the child starts with SIGINT at its default, whatever this process inherited."""
    try:
        signal.signal(signal.SIGINT, signal.SIG_DFL)
    except (ValueError, OSError):
        pass


def preexec():
    """The preexec_fn to pass (None when the switch is off: exactly as before e24)."""
    return child_default if on() else None


def wrap(cmd):
    """(e24b) The command to start so that the child takes Ctrl+C, without preexec_fn: `cmd` itself when this process
    handles SIGINT (exec resets a handled signal to its default), else this file as a launcher in front of it."""
    try:
        if on() and signal.getsignal(signal.SIGINT) == signal.SIG_IGN:
            import os
            import sys
            return [sys.executable, os.path.abspath(__file__), "--exec"] + list(cmd)
    except (ValueError, OSError):
        pass
    return list(cmd)


def popen_kw():
    """Extra Popen arguments: {} (e24b) or {"preexec_fn": ...} with MIRLT_SIGINT_CHILD=preexec (e24's way)."""
    import os
    if os.environ.get("MIRLT_SIGINT_CHILD") == "preexec":
        return {"preexec_fn": preexec()}
    return {}


if __name__ == "__main__":
    import os
    import sys
    if len(sys.argv) >= 3 and sys.argv[1] == "--exec":
        child_default()
        os.execvp(sys.argv[2], sys.argv[2:])
    print(VERSION)
