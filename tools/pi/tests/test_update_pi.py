"""Build e24 (24 Nov 2026): `./run-fleet-pi.sh update` (tools/pi/update_pi.py) rehearsed on a scratch clone rebuilt
like the school Pi on 23 Nov (docs/results/e24-school-usability/update_rehearsal.sh): Jay-Sun's three local commits
and a merge on top of 294d937, an edited site file that was not committed, two loose .bak files. Offline: a bare copy
of this repo stands in for GitHub. Skipped where the repo's history does not hold those commits (a shallow clone)."""
import os
import subprocess

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))
SCRIPT = os.path.join(REPO, "docs", "results", "e24-school-usability", "update_rehearsal.sh")


def _has(commit):
    return subprocess.run(["git", "cat-file", "-e", commit + "^{commit}"], cwd=REPO, capture_output=True).returncode == 0


def _committed():
    """The rehearsal clones this repo's HEAD: the update command must be committed there."""
    r = subprocess.run(["git", "cat-file", "-e", "HEAD:tools/pi/update_pi.py"], cwd=REPO, capture_output=True)
    return r.returncode == 0


needs_history = pytest.mark.skipif(not (_has("294d937") and _has("b202ea5") and _committed()),
                                   reason="needs the repo's history back to b202ea5 and update_pi.py committed")


def _run(tmp_path, edit):
    r = subprocess.run(["bash", SCRIPT, str(tmp_path / "w"), edit], capture_output=True, text=True, timeout=300)
    return r.stdout + r.stderr


@needs_history
def test_the_update_brings_a_diverged_pi_to_github_and_loses_nothing(tmp_path):
    out = _run(tmp_path, "other")
    assert "PASS: this Pi is on GitHub's newest code" in out
    for line in ("HEAD == GitHub's newest: yes", "holds the Pi's old HEAD: yes", "Jay-Sun's 3 commits on it: 3",
                 "byte-identical in the backup folder: yes", "loose .bak files still in place and unchanged: yes",
                 "working tree clean of tracked changes: yes"):
        assert line in out, line
    assert "stash kept: stash@{0}" in out
    assert "NOT carried over (it is in the backup; tell Nick if it matters): edge_in_cm_was_edited_here" in out
    assert "PASS: this Pi already has GitHub's newest code" in out           # the second update changes nothing


@needs_history
def test_a_choice_made_on_the_pi_is_kept_on_the_pi(tmp_path):
    """Camera 2 switched on in a commit on the Pi and off again by hand: off is this Pi's choice, and stays."""
    out = _run(tmp_path, "sideoff")
    assert "kept on this Pi: cameras.side.use = false" in out and "Camera 2 (side): off." in out
    assert "PASS: this Pi is on GitHub's newest code" in out


def test_the_launcher_answers_a_mistyped_command_in_a_few_lines():
    env = dict(os.environ, HOME=str(os.environ.get("TMPDIR", "/tmp")))
    r = subprocess.run(["bash", os.path.join(REPO, "run-fleet-pi.sh"), "mcstop"], capture_output=True, text=True, env=env)
    assert r.returncode == 1 and "Did you mean mc-stop?" in r.stdout and len(r.stdout.splitlines()) <= 16
    r = subprocess.run(["bash", os.path.join(REPO, "run-fleet-pi.sh"), "help"], capture_output=True, text=True, env=env)
    # (e25b) 14 lines since 1bc6c72 (4 Dec) put the two ground-truth commands (tape100, umbmark) in the short help
    assert r.returncode == 0 and len(r.stdout.splitlines()) == 14 and "update" in r.stdout and "stopall" in r.stdout \
        and "tape100" in r.stdout and "umbmark" in r.stdout
    r = subprocess.run(["bash", os.path.join(REPO, "run-fleet-pi.sh"), "stop"], capture_output=True, text=True, env=env,
                       stdin=subprocess.DEVNULL)
    assert "It does NOT stop the robots" in r.stdout and "stopall" in r.stdout and "Nothing was stopped." in r.stdout


# ============================================================ e24b (4 Dec 2026): the audit's update findings
import importlib.util   # noqa: E402
import json             # noqa: E402
import socket           # noqa: E402
import sys              # noqa: E402
import threading        # noqa: E402


def _load(monkeypatch, repo, first_time=False):
    """update_pi imported with REPO pointing at `repo` (a scratch git folder)."""
    monkeypatch.setenv("MIRLT_UPDATE_REPO", str(repo))
    src = os.path.join(REPO, "tools", "pi", "update_pi.py")
    if first_time:                                      # the first update runs a COPY outside the repo
        dst = os.path.join(str(repo), "..", "update_pi_copy.py")
        with open(src) as f, open(dst, "w") as g:
            g.write(f.read())
        src = os.path.abspath(dst)
        monkeypatch.chdir(str(repo))
    spec = importlib.util.spec_from_file_location("update_pi_e24b_%d" % int(first_time), src)
    mod = importlib.util.module_from_spec(spec)
    monkeypatch.setattr(sys, "argv", [src])
    spec.loader.exec_module(mod)
    return mod


def test_mission_control_open_but_silent_is_never_taken_as_no_run_going(tmp_path, monkeypatch):
    """Audit: any exception or timeout on /api/start fell through to the tmux check, which does not see a run that
    Mission Control started: the update would have closed Mission Control in the middle of a run on a loaded Pi."""
    srv = socket.socket()
    srv.bind(("127.0.0.1", 0))
    srv.listen(8)                                       # accepts the connection and never answers (a frozen server)
    port = srv.getsockname()[1]
    monkeypatch.setenv("MIRLT_MC_PORT", str(port))
    monkeypatch.delenv("MIRLT_UPDATE_NO_MC", raising=False)
    U = _load(monkeypatch, tmp_path)
    monkeypatch.setattr(U, "ASK_TRIES", 1)
    monkeypatch.setattr(U, "tmux_has", lambda name: False)
    import urllib.request
    monkeypatch.setattr(urllib.request, "urlopen", lambda *a, **k: (_ for _ in ()).throw(socket.timeout("timed out")))
    monkeypatch.setattr(U.time, "sleep", lambda s: None)
    monkeypatch.setattr(U, "run_processes", lambda: [])
    words = U.run_going()
    assert "did not answer" in words and "cannot be told" in words
    monkeypatch.setattr(U, "run_processes", lambda: [(4242, "run_plan.py")])
    assert "a run is going (run_plan.py, process 4242)" in U.run_going()
    srv.close()
    # the processes are read, never signalled: this test's own interpreter is not a run program
    assert all(prog in U.RUN_PROGRAMS for _pid, prog in U.run_processes())


def _git(repo, *a):
    return subprocess.run(["git"] + list(a), cwd=str(repo), capture_output=True, text=True, check=True).stdout


def test_an_update_interrupted_after_its_stash_is_found_by_the_next_one(tmp_path, monkeypatch):
    """Audit: SIGHUP right after the stash; the re-run said PASS and the uncommitted choice (capture 15, camera off)
    was only in the stash and the backup folder."""
    repo = tmp_path / "pi"
    repo.mkdir()
    _git(repo, "init", "-q", "-b", "main")
    _git(repo, "config", "user.name", "t")
    _git(repo, "config", "user.email", "t@t")
    (repo / "tools" / "fleet" / "sites").mkdir(parents=True)
    site = repo / "tools" / "fleet" / "sites" / "school-conference.json"
    site.write_text(json.dumps({"capture": {"fps": 10}}, indent=1))
    _git(repo, "add", "-A")
    _git(repo, "commit", "-qm", "base")
    site.write_text(json.dumps({"capture": {"fps": 15}}, indent=1))        # this Pi's uncommitted choice
    U = _load(monkeypatch, repo)
    backups = tmp_path / "home" / "mirlt-backups"
    (backups / "20261204-101500").mkdir(parents=True)                      # the interrupted update's backup folder
    _git(repo, "stash", "push", "-m", "pi-backup-20261204-101500")
    left = U.interrupted_stashes(str(backups))
    assert len(left) == 1 and left[0][1] == "20261204-101500"
    assert '"fps": 15' in _git(repo, "show", "%s:tools/fleet/sites/school-conference.json" % left[0][0])
    # an update that finished (its log is there), or one already carried, is not read again
    (backups / "20261204-101500" / "update-log.txt").write_text("PASS\n")
    assert U.interrupted_stashes(str(backups)) == []
    os.remove(str(backups / "20261204-101500" / "update-log.txt"))
    (backups / "20261204-101500" / "carried.txt").write_text("x\n")
    assert U.interrupted_stashes(str(backups)) == []


def test_the_words_name_the_command_that_was_typed(tmp_path, monkeypatch):
    """Audit: in the wrong folder the first update said to type ./run-fleet-pi.sh update, which does not exist on a
    Pi before its first update (it prints 90 lines of comments)."""
    repo = tmp_path / "notgit"
    repo.mkdir()
    U = _load(monkeypatch, repo, first_time=True)
    assert U.FIRST_TIME and U.AGAIN.startswith("python3 ") and "update_pi_copy.py" in U.AGAIN
    monkeypatch.setenv("MIRLT_UPDATE_NO_MC", "1")
    rc = U.main([])
    out = "\n".join(U.LINES)
    assert rc == 1 and "FAIL: this folder is not the code's git folder" in out
    assert "type cd ~/alvik-fleet-capstone and then python3 " in out and "./run-fleet-pi.sh update" not in out
    U2 = _load(monkeypatch, tmp_path)                   # run from inside the repo: the launcher's command
    assert not U2.FIRST_TIME or U2.AGAIN                # (tmp_path is not this file's repo: only the wording matters)
    src = open(os.path.join(REPO, "tools", "pi", "update_pi.py")).read()
    assert "the uncommitted changes are back in their files" in src and src.count("update again") == 0
