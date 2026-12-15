#!/usr/bin/env python3
"""(e34) The fleet on a LAPTOP (Linux, Mac or Windows) with USB webcams, no Raspberry Pi: the commands of
run-fleet-pi.sh that a free-roam run needs, in Python (no bash, no tmux). Everything runs in THIS window; Ctrl+C
stops every robot. The Pi keeps using run-fleet-pi.sh exactly as before.

Type these in a terminal (Windows: "Command Prompt" or "PowerShell"; Mac: "Terminal"), in the repo's folder, with
`python` instead of `python3` on Windows:
    python3 tools/fleet/fleet.py setup                 what this laptop has (Python packages, webcams), the site in use
    python3 tools/fleet/fleet.py site table8           use the new 8 x 8 ft table's site from now on (site: show it)
    python3 tools/fleet/fleet.py cams                  every webcam this laptop sees: a picture of each in logs/laptop-cams
    python3 tools/fleet/fleet.py cams overhead=1 side=0   which webcam is camera 1 (overhead) and camera 2 (side / second)
    python3 tools/fleet/fleet.py floorcal overhead     camera 1's floor calibration from the tape marks (a window: click)
    python3 tools/fleet/fleet.py floorcal side         camera 2's (both cameras overhead on a split table: the same)
    python3 tools/fleet/fleet.py rec                   the recorder alone (both webcams' pictures at 127.0.0.1:8000 / 8001)
    python3 tools/fleet/fleet.py check                 every robot's firmware and battery (nothing moves)
    python3 tools/fleet/fleet.py freeroam 1 robots=Left,Right   a 1-hour free roam with those robots (default: the
                                                       site's list); the recorder is started for it and stopped after
    python3 tools/fleet/fleet.py freeroam 0.2 dry      the same against the simulator (no robots, no cameras)
    python3 tools/fleet/fleet.py stopall               STOP every robot (another window; works mid-run)
    python3 tools/fleet/fleet.py corr Right            (e35) a robot's saved corrections (its flash and the history here)
    python3 tools/fleet/fleet.py corr Right reset      back to 1, 0, 1 (the history here moved aside, kept)
    python3 tools/fleet/fleet.py corr Right set gyro_scale 1.075 wheel_scale 0.979   save these on the robot

Which webcam is which is kept in the site's settings folder (laptop_cams.json); the floor calibrations too (the same
files the Pi's setup page writes: overhead_calib, side_calib). WHAT CANNOT BE DONE HERE: the Pi-only checks (its
temperature and throttle flags, core pinning, the USB drive for frames) are skipped; uploads to GitHub need `gh`
signed in on the laptop (`uploads` is off by default here); camera names (the Pi's camnames.py) are replaced by the
webcam numbers saved by `cams`.

Changelog: fleet-laptop-2026-12-14e34 first version (the new table, 16 Dec).
           fleet-laptop-2026-12-15e35 corr (read / reset / set a robot's saved corrections).
"""
import json
import os
import signal
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.dirname(HERE)
REPO = os.path.dirname(TOOLS)
for p in (HERE, os.path.join(TOOLS, "pi")):
    if p not in sys.path:
        sys.path.insert(0, p)

import portable as PT   # noqa: E402

VERSION = "fleet-laptop-2026-12-15e35"
PY = sys.executable
MAX_CAMS = 6            # webcam numbers looked at by `cams` (a laptop's own camera is usually 0). Not chosen: a range
CAMS_FILE = "laptop_cams.json"


def say(s=""):
    print(s, flush=True)


def site_env():
    """The site's settings as environment variables (sites.py env_lines), for this process and its children."""
    import sites as SI
    s = SI.load()
    for ln in SI.env_lines(s):
        k, _, v = ln[len("export "):].partition("=")
        os.environ[k] = v.strip("'")
    return s


def cams_path(s):
    return os.path.join(s["conf_dir"], CAMS_FILE)


def cams_saved(s):
    try:
        with open(cams_path(s)) as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


def probe(i, cv2):
    cap = cv2.VideoCapture(i, PT.camera_backend(cv2))
    if not cap.isOpened():
        return None
    img = None
    for _ in range(15):
        ok, fr = cap.read()
        if ok:
            img = fr
    cap.release()
    return img


def cmd_setup(args):
    say(PT.words())
    missing = []
    for m in ("numpy", "cv2", "scipy"):
        try:
            __import__(m)
        except ImportError:
            missing.append(m)
    if missing:
        say("MISSING Python packages: %s. Install them: %s -m pip install -r requirements.txt" % (
            ", ".join(missing), "python" if PT.system() == "windows" else "python3"))
    else:
        say("Python packages: numpy, OpenCV and SciPy are installed.")
    s = site_env()
    import sites as SI
    say(SI.words(s))
    c = cams_saved(s)
    say("Webcams: %s" % ("camera 1 (overhead) = %s, camera 2 = %s" % (c.get("overhead"), c.get("side"))
                         if c else "not chosen yet: python3 tools/fleet/fleet.py cams"))
    import setup_conf as SC
    p, w = SC.overhead_calib(relative=False)
    say("Camera 1 floor calibration: %s" % (p or "NONE yet: python3 tools/fleet/fleet.py floorcal overhead"))
    sp, _ = SC.side_calib()
    say("Camera 2 floor calibration: %s" % (sp or "none (camera 1 alone): python3 tools/fleet/fleet.py floorcal side"))
    return 1 if missing else 0


def cmd_site(args):
    import sites as SI
    if args:
        SI.use(args[0])
        say("Site now: %s." % args[0])
    say(SI.words(SI.load()))
    return 0


def cmd_cams(args):
    s = site_env()
    if args:
        c = cams_saved(s)
        for a in args:
            k, _, v = a.partition("=")
            if k not in ("overhead", "side") or not v.isdigit():
                raise SystemExit("cams overhead=<number> side=<number> (side=none: no camera 2)" if v != "none" else "")
            c[k] = int(v)
        os.makedirs(s["conf_dir"], exist_ok=True)
        with open(cams_path(s), "w") as f:
            json.dump(c, f, indent=1)
        say("Saved (%s): camera 1 (overhead) = webcam %s, camera 2 = webcam %s." % (cams_path(s), c.get("overhead"),
                                                                                  c.get("side")))
        return 0
    import cv2
    out = os.path.join(REPO, "logs", "laptop-cams")
    os.makedirs(out, exist_ok=True)
    found = []
    for i in range(MAX_CAMS):
        img = probe(i, cv2)
        if img is None:
            continue
        p = os.path.join(out, "cam%d.jpg" % i)
        cv2.putText(img, "webcam %d" % i, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
        cv2.imwrite(p, img)
        found.append(i)
        say("  webcam %d: %d x %d picture, saved as %s" % (i, img.shape[1], img.shape[0], p))
    if not found:
        say("No webcam sent a picture. Plug them in (each in its own USB port), then type this again.")
        return 1
    say("Open those pictures, then say which is which, e.g.: python3 tools/fleet/fleet.py cams overhead=%d side=%d" % (
        found[-1], found[0] if len(found) > 1 else found[-1]))
    return 0


def cam_numbers(s):
    c = cams_saved(s)
    if "overhead" not in c:
        raise SystemExit("Which webcam is camera 1 is not saved yet: python3 tools/fleet/fleet.py cams")
    return c["overhead"], c.get("side")


def cmd_floorcal(args):
    s = site_env()
    role = args[0] if args and args[0] in ("overhead", "side") else "overhead"
    o, sd = cam_numbers(s)
    num = o if role == "overhead" else sd
    if num is None:
        raise SystemExit("No camera 2 saved: python3 tools/fleet/fleet.py cams overhead=<n> side=<n>")
    import floorcal_marks as FM
    return FM.main(["--camera", str(num), "--role", role] + [a for a in args[1:]])


def recorder_cmd(s, no_record=True):
    o, sd = cam_numbers(s)
    dev = "%d" % o + (",%d" % sd if sd is not None and sd != o else "")
    names = "overhead" + (",side" if sd is not None and sd != o else "")
    cap = s.get("capture") or {}
    return [PY, os.path.join(TOOLS, "pi", "camrec.py"), "--device", dev, "--names", names,
            "--width", str(cap.get("width", 640)), "--height", str(cap.get("height", 480)),
            "--fps", str(int(cap.get("fps", 25))), "--no-lock", "--side-exposure", "auto", "--label", "laptop",
            "--out", os.path.join(os.path.expanduser("~"), "recordings")] + (["--no-record"] if no_record else [])


def cmd_rec(args):
    s = site_env()
    return subprocess.call(recorder_cmd(s, no_record="video" not in args), cwd=REPO)


def robot_args(s, names=None):
    import sites as SI
    a = SI.robot_args_for(names, s) if names else SI.robot_args(s)
    return a.split()


def cmd_check(args):
    s = site_env()
    return subprocess.call([PY, os.path.join(HERE, "robot_cmd.py"), "status"] + robot_args(s) + ["--wait-s", "3"],
                           cwd=REPO)


def cmd_stopall(args):
    s = site_env()
    return subprocess.call([PY, os.path.join(HERE, "stop_all.py")] + robot_args(s), cwd=REPO)


def pool_file(s, name):
    import start_discovery as D
    return D.cal_path(s["conf_dir"], name)


def cmd_corr(args):
    """(e35) A robot's saved corrections: read them (the robot's own flash and this computer's pooled history), reset
    them, or set them. `corr Right` reads; `corr Right reset` puts the robot back to 1, 0, 1 and moves this computer's
    history for it aside (kept as a .bak file, never deleted); `corr Right set gyro_scale 1.075 wheel_scale 0.979` saves
    those on the robot and starts a fresh history from them; `corr Right history` only reads the history here."""
    if not args:
        raise SystemExit("corr <robot> [reset | history | set gyro_scale <v> wheel_scale <v>]")
    s = site_env()
    name, rest = args[0], args[1:]
    pf = pool_file(s, name)
    try:
        with open(pf) as f:
            hist = json.load(f)
    except (OSError, ValueError):
        hist = None
    if hist:
        say("History on this computer (%s): %d runs; pooled: %s" % (pf, len(hist.get("runs", [])), ", ".join(
            "%s %.4f +- %.4f%s" % (k, v["value"], v["se"], " (sure)" if v.get("sure") else "")
            for k, v in (hist.get("pooled") or {}).items()) or "nothing yet"))
    else:
        say("No history on this computer for %s yet (%s)." % (name, pf))
    if rest[:1] == ["history"]:
        return 0
    cmds = ["corr"]
    if rest[:1] == ["reset"]:
        cmds = ["corr reset"]
    elif rest[:1] == ["set"]:
        kv = rest[1:]
        if len(kv) % 2 or not kv:
            raise SystemExit("corr %s set gyro_scale <v> [wheel_scale <v>] [gyro_drift_dps <v>]" % name)
        cmds = []
        for k, v in zip(kv[0::2], kv[1::2]):
            if k not in ("gyro_scale", "wheel_scale", "gyro_drift_dps"):
                raise SystemExit("%s: only gyro_scale, wheel_scale or gyro_drift_dps" % k)
            float(v)
            cmds.append("corr save %s %s" % (k, v))
    elif rest:
        raise SystemExit("corr %s: say reset, history or set ..." % name)
    if cmds != ["corr"] and hist:
        bak = pf + ".bak-" + time.strftime("%Y%m%d-%H%M%S")
        os.replace(pf, bak)
        say("This computer's history for %s moved aside to %s (the old rows are kept there)." % (name, bak))
        if rest[:1] == ["set"]:
            import start_discovery as D
            for k, v in zip(rest[1::2], rest[2::2]):
                if k in ("gyro_scale", "wheel_scale"):
                    D.pool_fit(s["conf_dir"], name, {k.split("_")[0]: float(v), k.split("_")[0] + "_se": 0.02,
                                                     "abs": True}, source="set by hand")
    rc = subprocess.call([PY, os.path.join(HERE, "robot_cmd.py"), cmds[0]] + sum((["--then", c] for c in cmds[1:]), [])
                         + ["--then", "corr"] * (cmds != ["corr"]) + robot_args(s) + ["--to", name, "--wait-s", "2"],
                         cwd=REPO)
    say("The robot's answer is above (the line starting with its name and 'calibration'). The robot keeps these at "
        "power-off.")
    return rc


def freeroam_cmd(s, args):
    """(command, dry, named robots) for freeroam.py from `freeroam [hours] [robots=..] [dry]`."""
    hours, robots, dry, extra = "4", "", False, []
    for a in args:
        if a.startswith("robots="):
            robots = a[len("robots="):]
        elif a == "dry":
            dry = True
        elif a.replace(".", "", 1).isdigit():
            hours = a
        else:
            extra.append(a)
    import sites as SI
    if robots:
        SI.robot_args_for(robots, s)          # a name not in the site stops here, before anything starts
    rr = robots or ",".join(SI.robot_names(s))
    cmd = [PY, os.path.join(HERE, "freeroam.py"), "run", "--hours", hours, "--robots", rr, "--site", s["name"],
           "--conf-dir", s["conf_dir"]]
    if dry:
        return cmd + ["--dry"] + extra, True, robots
    import setup_conf as SC
    cal, _ = SC.overhead_calib(relative=False)
    if not cal:
        raise SystemExit("Camera 1 has no floor calibration for this site yet: python3 tools/fleet/fleet.py floorcal "
                         "overhead")
    cmd += robot_args(s, robots or None) + ["--stream", "127.0.0.1:8000", "--calib", cal]
    sp, _ = SC.side_calib()
    if sp:
        cmd += ["--side-stream", "127.0.0.1:8001", "--side-calib", sp]
    return cmd + extra, False, robots


def cmd_freeroam(args):
    s = site_env()
    cmd, dry, robots = freeroam_cmd(s, args)
    if robots:
        say("Robots for this run: %s (named; the others are left standing)" % robots)
    rec = None
    if not dry:
        import rec_alive as RA
        if not RA.alive(8000, timeout=2)[0]:
            log = open(os.path.join(REPO, "logs", "laptop-recorder.txt"), "a")
            rec = subprocess.Popen(recorder_cmd(s), cwd=REPO, stdout=log, stderr=subprocess.STDOUT)
            say("Recorder starting (8 s) ... (its messages: logs/laptop-recorder.txt)")
            time.sleep(8)
            if not RA.alive(8000, timeout=6)[0]:
                say("WARNING: no pictures from camera 1 yet. Look at logs/laptop-recorder.txt.")
    try:
        return subprocess.call(cmd, cwd=REPO)
    except KeyboardInterrupt:
        return 130
    finally:
        if rec is not None:
            try:
                if PT.system() == "windows":
                    rec.terminate()             # (Ctrl+C there would reach this window too)
                else:
                    rec.send_signal(signal.SIGINT)
                rec.wait(timeout=10)
            except Exception:  # noqa: BLE001
                rec.terminate()


COMMANDS = {"setup": cmd_setup, "site": cmd_site, "cams": cmd_cams, "floorcal": cmd_floorcal, "rec": cmd_rec,
            "check": cmd_check, "stopall": cmd_stopall, "freeroam": cmd_freeroam, "corr": cmd_corr}


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if not argv or argv[0] not in COMMANDS:
        print(__doc__)
        return 0 if not argv else 1
    os.makedirs(os.path.join(REPO, "logs"), exist_ok=True)
    return COMMANDS[argv[0]](argv[1:]) or 0


if __name__ == "__main__":
    sys.exit(main())
