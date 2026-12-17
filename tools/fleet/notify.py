#!/usr/bin/env python3
"""Phone pushes for unattended runs (CLAUDE.md "Current objective": unattended runs send phone pushes (ntfy) for falls,
hangs and the end of a run; e31b adds a failed wheel, a recorder that stopped, a robot parked at its battery floor and
the pre-run health check).

    import notify
    notify.push("Center: FAILED WHEEL", "right wheel 0 rpm while the left turns ...", tag="wheel")

Where the push goes (the first that is set): the environment's MIRLT_NTFY_TOPIC, else ~/.config/mirlt/ntfy.json
{"topic": "..."} (MIRLT_CONF_DIR). The server is https://ntfy.sh unless MIRLT_NTFY_URL names another. With no topic set
nothing is sent: the message is only printed and logged, so a run never depends on the network. The topic is never
printed or logged (anyone who knows it can read the pushes).

Sending runs in a background thread with a 4 s timeout: a slow network never holds the planner. The same message is
not sent twice within REPEAT_S (chosen 300 s, so a flapping fault does not flood the phone; DOE: no, it only limits
pushes).

Changelog
  notify-2026-12-11e31b  first version (e31b, the 10-11 Dec battery-out run: nothing told Nick that Center's wheel had
                         failed at 22:27 or that the cameras had stopped at 04:17).
"""
import json
import os
import threading
import time
import urllib.request

VERSION = "notify-2026-12-11e31b"
REPEAT_S = 300.0
_sent = {}
_log_fn = None


def set_log(fn):
    """fn(dict(t, tag, title, text, sent)): the session's notify.csv writer (the runner sets it)."""
    global _log_fn
    _log_fn = fn


def topic():
    t = os.environ.get("MIRLT_NTFY_TOPIC", "").strip()
    if t:
        return t
    d = os.path.expanduser(os.environ.get("MIRLT_CONF_DIR") or "~/.config/mirlt")
    try:
        with open(os.path.join(d, "ntfy.json")) as f:
            return str(json.load(f).get("topic") or "").strip() or None
    except (OSError, ValueError, AttributeError):
        return None


def _send(url, title, text, tag):
    try:
        req = urllib.request.Request(url, data=text.encode("utf-8", "replace"), method="POST")
        req.add_header("Title", title.encode("ascii", "replace").decode("ascii"))
        if tag:
            req.add_header("Tags", tag)
        urllib.request.urlopen(req, timeout=4.0).read()
    except Exception:  # noqa: BLE001  (a push never stops a run)
        pass


def push(title, text, tag="", now=None):
    """Send (or, with no topic, only log) one push. Returns True when it was handed to the network."""
    now = time.time() if now is None else now
    key = (title, tag)
    if now - _sent.get(key, -1e18) < REPEAT_S:
        return False
    _sent[key] = now
    tp = topic()
    sent = False
    if tp:
        base = os.environ.get("MIRLT_NTFY_URL", "https://ntfy.sh").rstrip("/")
        threading.Thread(target=_send, args=("%s/%s" % (base, tp), title, text, tag), daemon=True).start()
        sent = True
    print("PUSH%s: %s: %s" % ("" if sent else " (no ntfy topic set: logged only)", title, text), flush=True)
    if _log_fn is not None:
        try:
            _log_fn(dict(t=round(now, 2), tag=tag, title=title, text=text, sent=int(sent)))
        except Exception:  # noqa: BLE001
            pass
    return sent
