#!/usr/bin/env python3
"""(e26, MIRLT_FRAMES_IN=recorder; the planning audit: two frame-saving threads inside the free roam cost about 27 % of
the planner's Pi core, estimate) The run folder's camera frames saved by doe_loop.Frames in a PROCESS of its own, on the
recorder's core (core layout B: core 0; MIRLT_FRAMES_CORES), at a low priority (nice 10), instead of two threads inside
the free roam's process (which share its one core and its interpreter lock with the planner).

The free roam talks to it through FramesProxy, which has the methods the run uses (event, active, snapshot, words,
close, stopped); snapshot and words wait for the answer (at most 2 s; a missing answer returns nothing, the run goes on).

Version / changelog:
  frames-proc-2026-12-05e26  first version.
  frames-proc-2026-12-05e26a (the e26 audit) snapshot no longer waits for the answer: the planner's loop was blocked
                             up to 2 s per picture the controller asked for (unsure near an edge, a parked robot moved),
                             with the frames process at nice 10 on the recorder's busy core; the paths are the ones the
                             process writes (<folder>/<name>_<camera>.jpg).
  frames-proc-2026-12-05e27  (the Pi 5 Dec: leaked semaphores at the end) close() joins or terminates the process, closes
                             both queues and joins their feeder threads, and drops them; calls after close do nothing.
"""
import multiprocessing as mp
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
VERSION = "frames-proc-2026-12-05e27"   # e27: close() releases both queues (no leaked semaphores). Before: "frames-proc-2026-12-05e26a"
NICE = 10          # CHOSEN: below the planner and the bridge (both nice 0 / 5); DOE: no (frames may fall behind, the
                   # robots may not)


def _serve(outdir, streams, frames_dir, cores, q_in, q_out):
    if HERE not in sys.path:
        sys.path.insert(0, HERE)
    try:
        if cores and hasattr(os, "sched_setaffinity"):
            os.sched_setaffinity(0, {int(c) for c in str(cores).split(",") if c.strip() != ""})
    except (OSError, ValueError):
        pass
    try:
        os.nice(NICE)
    except OSError:
        pass
    import diskguard as DG
    import doe_loop as DL
    guard = DG.Guard(card=outdir, frames_dir=frames_dir)
    fr = DL.Frames(outdir, streams, frames_dir=frames_dir, guard=guard)
    while True:
        try:
            cmd, args = q_in.get()
        except (EOFError, OSError):
            break
        try:
            if cmd == "close":
                fr.close()
                q_out.put(("closed", fr.words()))
                break
            if cmd == "event":
                fr.event(*args)
            elif cmd == "active":
                fr.active(*args)
            elif cmd == "snapshot":
                q_out.put(("snapshot", fr.snapshot(*args)))
            elif cmd == "snapshot_nowait":
                fr.snapshot(*args)                    # (e26 audit) nobody waits for this answer
            elif cmd == "words":
                q_out.put(("words", fr.words()))
            elif cmd == "stopped":
                q_out.put(("stopped", fr.stopped))
        except Exception as e:      # noqa: BLE001  (frames never stop the run)
            q_out.put(("error", str(e)[:200]))


class FramesProxy:
    """doe_loop.Frames' interface, served by a process of its own."""

    def __init__(self, outdir, streams, frames_dir=None, cores="0"):
        ctx = mp.get_context("spawn")
        self.q_in, self.q_out = ctx.Queue(), ctx.Queue()
        self.dir = frames_dir or os.path.join(outdir, "frames")
        self.p = ctx.Process(target=_serve, args=(outdir, streams, frames_dir, cores, self.q_in, self.q_out),
                             daemon=True, name="frames")
        self.p.start()
        self.closed = False
        self._words = ""
        self.cams = [str(st[0]) for st in streams]

    def _ask(self, cmd, args=(), timeout=2.0):
        if self.q_in is None:          # (e27) closed
            return None
        try:
            self.q_in.put((cmd, tuple(args)))
            while True:
                k, v = self.q_out.get(timeout=timeout)
                if k == cmd or (cmd == "close" and k == "closed"):
                    return v
        except Exception:      # noqa: BLE001
            return None

    @property
    def stopped(self):
        return self._ask("stopped", timeout=0.5)

    def event(self, kind, text, t=None, robot=""):
        try:
            self.q_in.put(("event", (kind, text, t, robot)))
        except Exception:      # noqa: BLE001
            pass

    def active(self, on, label=""):
        try:
            self.q_in.put(("active", (on, label)))
        except Exception:      # noqa: BLE001
            pass

    def snapshot(self, folder, name):
        """(e26 audit) Asked, never waited for (the planner's loop must not block on a low-priority process): returns
        the paths the frames process writes, one per camera stream."""
        try:
            self.q_in.put(("snapshot_nowait", (folder, name)))
        except Exception:      # noqa: BLE001
            return []
        return [os.path.join(folder, "%s_%s.jpg" % (name, c)) for c in self.cams]

    def words(self):
        w = self._ask("words")
        if w:
            self._words = w
        return (self._words or "frames saved by their own process") + " (own process, %s)" % VERSION

    guard = None               # the run's own diskguard.Guard (the card): set by the caller

    def check_space(self):
        """The card's state from the run's own guard (the frames' drive is checked by the process itself, which stops
        saving under its floor)."""
        return self.guard.state() if self.guard is not None else None

    def close(self):
        """(e27: no leaked semaphores at the end) the process told to close and joined (terminated if it hangs), both
        queues closed with their feeder threads joined, and the references dropped. Safe to call more than once."""
        if self.closed:
            return
        self.closed = True
        w = self._ask("close", timeout=5.0)
        if w:
            self._words = w
        try:
            self.p.join(timeout=3.0)
            if self.p.is_alive():
                self.p.terminate()
                self.p.join(timeout=1.0)
        except Exception:      # noqa: BLE001
            pass
        for q in (self.q_in, self.q_out):
            try:
                q.close()
                q.join_thread()
            except Exception:      # noqa: BLE001
                pass
        try:
            if not self.p.is_alive():
                self.p.close()
        except Exception:      # noqa: BLE001
            pass
        self.q_in = self.q_out = None
        import gc
        gc.collect()
