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
    python3 tools/fleet/fleet.py edgecheck             (e35) every robot crawls slowly at the edges (8 spots, 4 sides):
                                                       the edge sensors learned on this table, the edges checked
    python3 tools/fleet/fleet.py name R1               (e35) names the ONE robot switched on (refused if 2+ answer)
    python3 tools/fleet/fleet.py pack                  (e35) the newest run zipped into logs/ for a USB stick
    python3 tools/fleet/fleet.py tags                  (e35) AprilTags: family, ids, which robot wears which (each turns
                                                       a quarter turn on its spot, one at a time), the tag height; saved
    python3 tools/fleet/fleet.py tags scan             only look (nothing moves); tags height 6.8: typed; tags forget
    python3 tools/fleet/fleet.py corr Right            (e35) a robot's saved corrections (its flash and the history here)
    python3 tools/fleet/fleet.py corr Right reset      back to 1, 0, 1 (the history here moved aside, kept)
    python3 tools/fleet/fleet.py corr Right set gyro_scale 1.075 wheel_scale 0.979   save these on the robot

Which webcam is which is kept in the site's settings folder (laptop_cams.json); the floor calibrations too (the same
files the Pi's setup page writes: overhead_calib, side_calib). WHAT CANNOT BE DONE HERE: the Pi-only checks (its
temperature and throttle flags, core pinning, the USB drive for frames) are skipped; uploads to GitHub need `gh`
signed in on the laptop (`uploads` is off by default here); camera names (the Pi's camnames.py) are replaced by the
webcam numbers saved by `cams`.

Changelog: fleet-laptop-2026-12-14e34 first version (the new table, 16 Dec).
           fleet-laptop-2026-12-15e35 corr (read / reset / set a robot's saved corrections); tags (AprilTags found,
           paired, measured; tag-bridge free roam, MIRLT_TAG_TRACKING); name (the one robot heard); check fails when no
           robot answers or a named one is missing, with the network and firewall steps; cams side=none; the robots
           heard today on a 'heard' site (table8); pack (a zip for a USB stick); the laptop's own wording to freeroam.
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
    os.environ["MIRLT_LAPTOP"] = "1"          # (e35) the programs it starts say the laptop's commands, not the Pi's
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
            if k == "side" and v.lower() in ("none", "off", "no"):
                c["side"] = None                       # (e35) one camera: no camera 2 (quit silently before)
                continue
            if k not in ("overhead", "side") or not v.isdigit():
                raise SystemExit("cams overhead=<number> side=<number> (side=none: no camera 2). Not understood: %s"
                                 % a)
            c[k] = int(v)
        os.makedirs(s["conf_dir"], exist_ok=True)
        with open(cams_path(s), "w") as f:
            json.dump(c, f, indent=1)
        say("Saved (%s): camera 1 (overhead) = webcam %s, camera 2 = %s." % (
            cams_path(s), c.get("overhead"), "webcam %s" % c["side"] if c.get("side") is not None else
            "none (one camera)"))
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


NOT_HEARD = ("NO ROBOT ANSWERED. Check, in this order: (1) each robot is switched on and its lights show it joined the "
             "WiFi; (2) this laptop is on the SAME WiFi network as the robots (the room's 2.4 GHz network typed into "
             "secrets.h), not a guest network or a wired network; (3) the firewall lets the robots' answers in (UDP "
             "port 5005). Linux (Ubuntu): in a terminal type `sudo ufw status`; if it says active, type `sudo ufw "
             "allow 5005/udp`. Windows: the first time Python listens, Windows asks 'Allow access?': tick Private AND "
             "Public networks and click Allow; if you missed it: Start > 'Allow an app through Windows Firewall' > "
             "Change settings > tick Python on both. Then type this again.")


def heard_robots(wait_s=3.0, tries=3, folder=None):
    """(e35) {name: (ip, firmware, battery)} of every robot answering `status` on the WiFi (broadcast)."""
    import re
    import calib_run as CR
    folder = folder or os.path.join(REPO, "logs", time.strftime("%Y%m%d-%H%M%S") + "-heard")
    os.makedirs(folder, exist_ok=True)
    link = CR.Link(folder)
    rx = re.compile(r"status (\S+) \(firmware ([^,)]+).*battery (\d+)%")
    try:
        for _ in range(tries):
            link.send("255.255.255.255", "status")
            time.sleep(wait_s / float(tries))
        out = {}
        with link.cond:
            lines = list(link.lines)
        for _t, name, ip, line in lines:
            m = rx.search(line)
            if m:
                out[name] = (ip, m.group(2), int(m.group(3)))
            elif name and name not in out:
                out[name] = (ip, "?", None)
        return out
    finally:
        link.close()


def site_robots(s, given=""):
    """(e35) The robots for a run: robots=... (on a 'heard' site each must be heard), else the site's list, or on a
    'heard' site (table8: six new robots named AL-xxxx) whatever answers today."""
    import sites as SI
    if s.get("robots_from") != "heard":
        if given:
            SI.robot_args_for(given, s)
        return given or ",".join(SI.robot_names(s))
    h = heard_robots()
    if not h:
        raise SystemExit(NOT_HEARD)
    if given:
        miss = [n for n in given.split(",") if n and n not in h]
        if miss:
            raise SystemExit("robots=%s: %s not heard on the WiFi (heard: %s). Nothing was started." % (
                given, ", ".join(miss), ", ".join(sorted(h))))
        return given
    return ",".join(sorted(h))


def cmd_check(args):
    """(e35) Every robot's firmware and battery; failure (exit 1) when none answers, and the site's named robots that
    did not answer are listed."""
    s = site_env()
    import sites as SI
    h = heard_robots()
    if not h:
        say(NOT_HEARD)
        return 1
    for n, (ip, fw, bat) in sorted(h.items()):
        say("  %-10s firmware %-16s battery %s%%   (%s)" % (n, fw, "?" if bat is None else bat, ip))
    say("%d robot(s) answered." % len(h))
    if s.get("robots_from") != "heard":
        miss = [n for n in SI.robot_names(s) if n not in h]
        if miss:
            say("NOT HEARD: %s (switched off, asleep, or on another WiFi)." % ", ".join(miss))
            return 1
    want = os.environ.get("MIRLT_FW_EXPECTED", "2026-12-12e33")
    old = [n for n, v in h.items() if v[1] not in ("?", want)]
    if old:
        say("NOT ON FIRMWARE %s: %s (flash them first)." % (want, ", ".join(sorted(old))))
        return 1
    return 0


def cmd_name(args):
    """(e35) `name NEWNAME`: names the ONE robot that answers (switch only that one on); refused when none or more
    than one answers. The name is kept on the robot (letters, digits, - and _, at most 10)."""
    import re
    if not args or not re.fullmatch(r"[A-Za-z0-9_-]{1,10}", args[0]):
        raise SystemExit("name <NEWNAME>: letters, digits, - and _ only, at most 10 (e.g. R1). Switch ON only the "
                         "robot to be named.")
    site_env()
    h = heard_robots()
    if not h:
        say(NOT_HEARD)
        return 1
    if len(h) > 1:
        say("REFUSED: %d robots answered (%s). Switch OFF all but the one to be named, then type this again." % (
            len(h), ", ".join(sorted(h))))
        return 1
    (old, (ip, _fw, _b)), = h.items()
    import calib_run as CR
    folder = os.path.join(REPO, "logs", time.strftime("%Y%m%d-%H%M%S") + "-name")
    os.makedirs(folder, exist_ok=True)
    link = CR.Link(folder)
    try:
        k = link.mark()
        link.send(ip, "stop")
        time.sleep(0.3)
        link.send(ip, "name %s" % args[0])
        ok = link.wait_for(lambda n, l: l if "is now called %s" % args[0] in l else None, k, 4.0)
    finally:
        link.close()
    say("%s is now called %s (kept after power-off)." % (old, args[0]) if ok else
        "%s did not confirm the new name: type this again." % old)
    return 0 if ok else 1


def cmd_stopall(args):
    s = site_env()
    return subprocess.call([PY, os.path.join(HERE, "stop_all.py")] + robot_args(s), cwd=REPO)


class Grabber:
    """(e35) Both webcams held open while `tags` runs (opening one takes a second or two)."""

    def __init__(self, s):
        import cv2
        self.cv2 = cv2
        o, sd = cam_numbers(s)
        self.caps = {}
        for role, num in (("overhead", o), ("side", sd)):
            if num is None or (role == "side" and num == o):
                continue
            cap = cv2.VideoCapture(int(num), PT.camera_backend(cv2))
            cap_ = s.get("capture") or {}
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))     # the webcam's fast mode at 1280 x 720
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(cap_.get("width", 640)))
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(cap_.get("height", 480)))
            if cap.isOpened():
                self.caps[role] = cap
                for _ in range(10):
                    cap.read()
        if not self.caps:
            raise SystemExit("No webcam answered. Is the recorder running in another window (it holds the webcams)? "
                             "Close it (Ctrl+C there), then type this again.")

    def grab(self, n=5, gap_s=0.15):
        out = {r: [] for r in self.caps}
        for _ in range(n):
            for r, cap in self.caps.items():
                for _k in range(2):
                    cap.grab()                  # drop the buffered picture
                ok, fr = cap.read()
                if ok:
                    out[r].append(self.cv2.cvtColor(fr, self.cv2.COLOR_BGR2GRAY) if fr.ndim == 3 else fr)
            time.sleep(gap_s)
        return out

    def close(self):
        for cap in self.caps.values():
            cap.release()


def cam_models():
    """{role: CameraModel} from this site's floor calibrations (missing ones left out)."""
    import setup_conf as SC
    sys.path.insert(0, os.path.join(TOOLS, "experiment"))
    import e02_camera as CAM
    out = {}
    p, _ = SC.overhead_calib(relative=False)
    sp, _ = SC.side_calib()
    for role, path in (("overhead", p), ("side", sp)):
        if path and os.path.exists(path):
            out[role] = CAM.load_camera(path)
    return out


def cmd_tags(args):
    """(e35) AprilTags with nothing typed: `tags` finds the family and ids, pairs each robot heard with its tag by a
    quarter turn on its spot (one robot at a time), measures the tag plane's height where both cameras see a tag, and
    saves it all; `tags scan` only looks (nothing moves); `tags height 6.8` types the height (a tape measure: table to
    the tag's printed face, cm); `tags show`; `tags forget` (back to the lights)."""
    import tag_discover as TD
    s = site_env()
    conf = s["conf_dir"]
    sub = args[0] if args else "pair"
    found = TD.load_found(conf) or {}
    if sub == "show":
        say(json.dumps(found, indent=1) if found else "No tags found yet: python3 tools/fleet/fleet.py tags")
        return 0
    if sub == "forget":
        if found:
            bak = TD.found_path(conf) + ".bak-" + time.strftime("%Y%m%d-%H%M%S")
            os.replace(TD.found_path(conf), bak)
            say("Forgotten (kept as %s): the next free roam uses the robots' lights." % bak)
        return 0
    if sub == "height":
        if len(args) < 2:
            raise SystemExit("tags height <cm>: from the table top to the tag's printed face")
        found["height_cm"] = float(args[1])
        found["height_how"] = "typed (tape measure)"
        say("Tag height %.1f cm saved (%s)." % (found["height_cm"], TD.save_found(conf, found)))
        return 0
    ok, missing = TD.available()
    if missing:
        say("Families this laptop cannot read yet: %s (pip install pupil-apriltags adds them)." % ", ".join(missing))
    g = Grabber(s)
    models = cam_models()
    try:
        say("Looking at the table with %s (a few seconds) ..." % " and ".join("camera %s" % r for r in g.caps))
        fr = g.grab(8)
        sc, _m = TD.scan(fr)
        fam, ids, words = TD.pick_family(sc, {r: len(v) for r, v in fr.items()})
        say("Tag families tried: " + words)
        if fam is None:
            say("NO TAGS FOUND. Are the tags facing up and lit? The run will use the robots' lights.")
            return 1
        det = __import__("tagcore").TagDetector(fam, upscale=2.0)
        for role, v in ids.items():
            say("  camera %s sees tags %s" % (role, ", ".join(map(str, v)) or "none"))
        all_ids = sorted(set(i for v in ids.values() for i in v))
        if sub == "scan":
            return 0
        import calib_run as CR
        folder = os.path.join(REPO, "logs", time.strftime("%Y%m%d-%H%M%S") + "-tags")
        os.makedirs(folder, exist_ok=True)
        link = CR.Link(folder)
        say("Asking every robot on the WiFi to answer ...")
        for _ in range(3):
            link.send("255.255.255.255", "status")
            time.sleep(1.0)
        robots = sorted(link.ips.items())
        say("Robots heard: %s" % (", ".join(n for n, _ in robots) or "NONE"))
        pairs_ = dict((found.get("ids") or {}))
        unpaired = []

        def snap():
            f2 = g.grab(3)
            return {r: TD.summary({d.id: [d] for d in (det.detect_full(f2[r][-1], cam=r) if f2[r] else [])})
                    for r in f2}
        for name, ip in robots:
            rb = CR.Robot(link, name, ip)
            for c in CR.EDGE_GUARD:
                link.send(ip, c)
            okc, why = CR.compass_check(link, rb, log=say)
            if not okc:
                say("  %s: no compass check (%s): not paired" % (name, why))
                unpaired.append(name)
                continue
            b = snap()
            r1 = rb.leg("turn", TD.TURN_DEG, timeout=15.0)
            time.sleep(0.5)
            a = snap()
            rb.leg("turn", -TD.TURN_DEG, timeout=15.0)
            hit, why = None, "no camera"
            for role in a:
                szs = sorted(v[3] for v in b.get(role, {}).values())
                ppc = (szs[len(szs) // 2] / TD.TAG_CM_GUESS) if szs else None     # px per cm from the tags' own size
                tid, why = TD.pair_by_turn(b.get(role, {}), a[role], px_per_cm=ppc)
                if tid is not None:
                    hit = tid
                    break
            if r1.get("result") != "done":
                why = "its turn was %s %s" % (r1.get("result"), r1.get("info"))
            if hit is None:
                say("  %s: NOT PAIRED: %s" % (name, why))
                unpaired.append(name)
                continue
            for n_, i_ in list(pairs_.items()):
                if int(i_) == hit and n_ != name:
                    pairs_.pop(n_)
            pairs_[name] = int(hit)
            say("  %s wears tag %d (%s)" % (name, hit, why))
        landmarks = [i for i in all_ids if i not in pairs_.values()]
        # the tag plane's height where both cameras see a robot tag (the split layout's middle strip)
        hgt = None
        if len(models) == 2 and len(g.caps) == 2:
            f3 = g.grab(4)
            pairs = []
            for k in range(min(len(f3.get("overhead", [])), len(f3.get("side", [])))):
                da = {d.id: d for d in det.detect_full(f3["overhead"][k], cam="overhead")}
                db = {d.id: d for d in det.detect_full(f3["side"][k], cam="side")}
                for i in set(da) & set(db) & set(pairs_.values()):
                    pairs.append(("overhead", da[i], "side", db[i]))
            hgt = TD.estimate_height(pairs, models) if pairs else None
        out = dict(found, family=fam, ids=pairs_, landmarks=landmarks, seen=ids, unpaired=unpaired)
        if hgt is not None and hgt[1] < 2.0:
            out.update(height_cm=round(hgt[0], 1), height_how="measured: both cameras agree best there (%.1f cm apart, "
                       "%.1f cm at the floor; %d reads)" % (hgt[1], hgt[2], hgt[3]))
        elif not found.get("height_cm"):
            out.update(height_cm=TD.HEIGHT_GUESS_CM, height_how="STARTING GUESS (robot top ~4 cm + ~2.5 cm raise): put "
                       "a robot where both cameras see it and run tags again, or type it: tags height <cm>")
        # the printed size from the reads at that height (median over robot tags)
        sz = []
        if models:
            fr4 = g.grab(2)
            for role, pics in fr4.items():
                if role in models and pics:
                    for d in det.detect_full(pics[-1], cam=role):
                        if d.id in pairs_.values():
                            sz.append(TD.tag_size_cm(models, role, d, out["height_cm"]))
        if sz:
            out["tag_cm"] = round(float(sorted(sz)[len(sz) // 2]), 2)
            out["tag_cm_how"] = "measured from %d reads at %.1f cm" % (len(sz), out["height_cm"])
        p = TD.save_found(conf, out)
        say("Saved %s: family %s, robots %s, landmarks %s, tag plane %.1f cm (%s)%s." % (
            p, fam, ", ".join("%s=%d" % kv for kv in sorted(pairs_.items())) or "none", landmarks or "none",
            out["height_cm"], out["height_how"], (", printed square %.1f cm" % out["tag_cm"]) if out.get("tag_cm")
            else ""))
        if unpaired:
            say("NOT PAIRED: %s. They are left out of a tags run (or the run uses the lights: tags forget)." %
                ", ".join(unpaired))
        return 0
    finally:
        g.close()


def cmd_pack(args):
    """(e35) The newest run's folder (or the one named), with the laptop's recorder, tag bridge and floor-calibration
    logs and this site's settings, zipped into logs/pack-<date-time>.zip for a USB stick (no GitHub sign-in needed)."""
    import glob
    import zipfile
    s = site_env()
    logs = os.path.join(REPO, "logs")
    if args:
        runs = [os.path.join(logs, a) if not os.path.isabs(a) else a for a in args]
    else:
        runs = sorted(glob.glob(os.path.join(logs, "*-freeroam")) + glob.glob(os.path.join(logs, "*-edgecheck")))
        runs = runs[-1:]
    if not runs:
        say("No run folder in %s yet." % logs)
        return 1
    t0 = min(os.path.getmtime(r) for r in runs) - 3600
    extra = [p for p in glob.glob(os.path.join(logs, "*")) if os.path.isdir(p) and os.path.getmtime(p) >= t0 and
             any(p.endswith(k) for k in ("-tagbridge", "-tags", "-compass", "-heard", "-name", "floorcal"))]
    extra += [p for p in (os.path.join(logs, "laptop-recorder.txt"),) if os.path.exists(p)]
    out = os.path.join(logs, "pack-%s.zip" % time.strftime("%Y%m%d-%H%M%S"))
    n = 0
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as z:
        for top in runs + extra + [s["conf_dir"]]:
            if os.path.isfile(top):
                z.write(top, os.path.join("logs", os.path.basename(top)))
                n += 1
                continue
            base = "settings" if top == s["conf_dir"] else os.path.join("logs", os.path.basename(top))
            for root, _d, files in os.walk(top):
                for f in files:
                    p = os.path.join(root, f)
                    if f.endswith((".mp4", ".mkv", ".avi")) or os.path.getsize(p) > 200e6:
                        continue                         # videos stay on the laptop (too big for a quick copy)
                    z.write(p, os.path.join(base, os.path.relpath(p, top)))
                    n += 1
    say("Packed %d files (%.1f MB): %s" % (n, os.path.getsize(out) / 1e6, out))
    say("Copy that one file to the USB stick (drag it in the file manager), or upload it later.")
    return 0


def cmd_edgecheck(args):
    """(e35) The six-robot edge check on a new table (edgecheck.py): every robot heard (or robots=...) crawls slowly at
    the edges, 8 spots over the 4 sides; the line sensors' threshold learned on this tabletop; with AprilTags, the felt
    edges compared with the camera's board line. Saved for every later free roam."""
    import threading as TH
    import edgecheck as EC
    s = site_env()
    given = next((a[len("robots="):] for a in args if a.startswith("robots=")), "")
    h = heard_robots()
    if not h:
        say(NOT_HEARD)
        return 1
    names = [n for n in (given.split(",") if given else sorted(h)) if n]
    miss = [n for n in names if n not in h]
    if miss:
        raise SystemExit("Not heard: %s. Nothing moved." % ", ".join(miss))
    W = float((s.get("table") or {}).get("length_cm") or 244.0)
    L = float((s.get("table") or {}).get("width_cm") or 244.0)
    folder = os.path.join(REPO, "logs", time.strftime("%Y%m%d-%H%M%S") + "-edgecheck")
    os.makedirs(folder, exist_ok=True)
    at_stop = None
    found = None
    try:
        found = tag_mode(s)
    except SystemExit:
        found = None
    g = None
    if found is not None:
        try:
            import tag_discover as TD
            import tag_geom as TG
            import tagcore as TC
            models = cam_models()
            g = Grabber(s)
            det = TC.TagDetector(found["family"], upscale=2.0)
            lock = TH.Lock()
            z, tcm = float(found.get("height_cm") or TD.HEIGHT_GUESS_CM), float(found.get("tag_cm") or TD.TAG_CM_GUESS)

            def at_stop(name, spot):
                tid = (found.get("ids") or {}).get(name)
                if tid is None:
                    return None
                with lock:
                    fr = g.grab(2)
                for role, pics in fr.items():
                    if role not in models or not pics:
                        continue
                    for d in det.detect_full(pics[-1], cam=role):
                        if d.id == int(tid):
                            p = TG.pose_from_detection(models[role], d, z, tcm)
                            if p is not None:
                                return (p.x, p.y, p.heading)
                return None
            say("Tags found: each stop is also measured by the camera (tag plane %.1f cm)." % z)
        except SystemExit as e:
            say("(the camera comparison is off: %s)" % e)
            at_stop = None
    try:
        EC.run({n: h[n][0] for n in names}, (0.0, 0.0, W, L), s["conf_dir"], folder, log=say, at_stop=at_stop)
    finally:
        if g is not None:
            g.close()
    say("Logs: %s" % folder)
    return 0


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


def tag_mode(s):
    """(e35, MIRLT_TAG_TRACKING) The tags found by `fleet.py tags` when the run should track by them, else None (the
    lights, as before). auto: tags when some robot was paired; lights: never; tags: always (refused if none found)."""
    import safety_group as SG
    import tag_discover as TD
    v = SG.value("MIRLT_TAG_TRACKING")
    if v == "lights":
        return None
    f = TD.load_found(s["conf_dir"])
    if f and f.get("ids"):
        return f
    if v == "tags":
        raise SystemExit("MIRLT_TAG_TRACKING=tags but no robot's tag was found yet: python3 tools/fleet/fleet.py tags")
    return None


def tag_bridge_cmd(s, found, names, out):
    """The tag bridge for a laptop run: both webcams' streams and floor calibrations, the found tags."""
    import setup_conf as SC
    import tag_discover as TD
    tj = os.path.join(out, "tags_used.json")
    os.makedirs(out, exist_ok=True)
    with open(tj, "w") as f:
        json.dump(TD.bridge_tags(found), f, indent=1)
    cal, _ = SC.overhead_calib(relative=False)
    sp, _ = SC.side_calib()
    W = float((s.get("table") or {}).get("length_cm") or 244.0)
    L = float((s.get("table") or {}).get("width_cm") or 244.0)
    cmd = [PY, os.path.join(HERE, "tag_bridge.py"), "--tags", tj, "--cam", "overhead=127.0.0.1:8000,%s" % cal,
           "--board", "0,0,%g,%g" % (W, L), "--robots", ",".join(names), "--out", os.path.join(out, "bridge"),
           "--no-ref-watch"]
    if sp and cams_saved(s).get("side", 0) is not None:
        cmd += ["--cam", "side=127.0.0.1:8001,%s" % sp]
    return cmd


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
    if dry:
        if robots:
            SI.robot_args_for(robots, s)          # the simulator's robots carry the site's listed names
        rr = robots or ",".join(SI.robot_names(s))      # a dry run: the site's names, the simulator's robots
    else:
        rr = site_robots(s, robots)       # (e35) a name not in the site / not heard stops here, before anything starts
        robots = robots or (rr if s.get("robots_from") == "heard" else "")
    cmd = [PY, os.path.join(HERE, "freeroam.py"), "run", "--hours", hours, "--robots", rr, "--site", s["name"],
           "--conf-dir", s["conf_dir"]]
    if dry:
        return cmd + ["--dry"] + extra, True, robots
    import setup_conf as SC
    cal, _ = SC.overhead_calib(relative=False)
    if not cal:
        raise SystemExit("Camera 1 has no floor calibration for this site yet: python3 tools/fleet/fleet.py floorcal "
                         "overhead")
    found = tag_mode(s)
    if found is not None:
        # (e35) robots tracked by their AprilTags: the tag bridge (started by cmd_freeroam) sends the fixes; free roam
        # drives the robots it was handed (the school's external-bridge path), found on the WiFi by their hello
        W = float((s.get("table") or {}).get("length_cm") or 244.0)
        L = float((s.get("table") or {}).get("width_cm") or 244.0)
        paired = sorted((found.get("ids") or {}))
        want = [n for n in (robots.split(",") if robots else paired) if n]
        not_paired = [n for n in want if n not in paired]
        if not_paired:
            say("NOT PAIRED WITH A TAG (left out of this tags run): %s. Pair them: python3 tools/fleet/fleet.py tags"
                % ", ".join(not_paired))
        want = [n for n in want if n in paired]
        if not want:
            raise SystemExit("No robot of this run has a tag paired: python3 tools/fleet/fleet.py tags")
        i = cmd.index("--robots")
        cmd[i + 1] = ",".join(want)
        cmd += ["--tracking", "tags", "--external-bridge", "--board", "0,0,%g,%g" % (W, L)]
        return cmd + extra, False, ",".join(want)
    cmd += (robot_args(s, robots or None) if s.get("robots_from") != "heard" else []) + [
        "--stream", "127.0.0.1:8000", "--calib", cal]
    sp, _ = SC.side_calib()
    if sp and cams_saved(s).get("side", 0) is not None:     # (e35) side=none: camera 2 left out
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
    tb = None
    if not dry and "--external-bridge" in cmd:
        # (e35) a robot restarted (switched on, woken from sleep) refuses `run follow` until its compass check (a few
        # degrees of wiggle): the lights path does it in its calibration (L1); the tags path does it here, for each
        found = tag_mode(s)
        try:
            import calib_run as CR
            cdir = os.path.join(REPO, "logs", time.strftime("%Y%m%d-%H%M%S") + "-compass")
            os.makedirs(cdir, exist_ok=True)
            link = CR.Link(cdir)
            try:
                for _ in range(3):
                    link.send("255.255.255.255", "status")
                    time.sleep(1.0)
                for n in cmd[cmd.index("--robots") + 1].split(","):
                    ip = link.ips.get(n)
                    if ip is None:
                        say("  %s: not heard yet (the run waits for it)" % n)
                        continue
                    for c_ in CR.EDGE_GUARD:
                        link.send(ip, c_)
                    okc, why = CR.compass_check(link, CR.Robot(link, n, ip), log=say)
                    say("  %s: compass check %s" % (n, "ok (%s)" % why if okc else "FAILED (%s)" % why))
            finally:
                link.close()
        except SystemExit as e:
            say("(compass checks skipped: %s)" % e)
        out = os.path.join(REPO, "logs", time.strftime("%Y%m%d-%H%M%S") + "-tagbridge")
        bc = tag_bridge_cmd(s, found, cmd[cmd.index("--robots") + 1].split(","), out)
        tb = subprocess.Popen(bc, cwd=REPO, stdout=open(os.path.join(out, "bridge.txt"), "w"), stderr=subprocess.STDOUT)
        say("Tracking by AprilTags (%s, tag plane %.1f cm: %s). Tag bridge started (its log: %s)." % (
            found["family"], float(found.get("height_cm") or 0), found.get("height_how", "?"), out))
        time.sleep(3)
    try:
        return subprocess.call(cmd, cwd=REPO)
    except KeyboardInterrupt:
        return 130
    finally:
        if tb is not None:
            try:
                tb.terminate()
                tb.wait(timeout=10)
            except Exception:  # noqa: BLE001
                pass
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
            "check": cmd_check, "stopall": cmd_stopall, "freeroam": cmd_freeroam, "corr": cmd_corr, "tags": cmd_tags,
            "name": cmd_name, "pack": cmd_pack, "edgecheck": cmd_edgecheck}


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if not argv or argv[0] not in COMMANDS:
        print(__doc__)
        return 0 if not argv else 1
    os.makedirs(os.path.join(REPO, "logs"), exist_ok=True)
    return COMMANDS[argv[0]](argv[1:]) or 0


if __name__ == "__main__":
    sys.exit(main())
