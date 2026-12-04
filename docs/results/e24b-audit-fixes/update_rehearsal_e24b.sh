#!/bin/bash
# (e24b) Rehearsal of the Pi update on a MIRROR of the school Pi, rebuilt from the Pi's own git state as it was sent
# with the 30 Nov runs (pi-mirror/pi-git-30nov.txt: 1fa268e on the merge 0bb4fa0 of 294d937, Jay-Sun's 55a5c53 and
# 1a5a58c under it, an edited site file not committed, two loose .bak files; the same state as on 23 Nov) and
# Jay-Sun's three changes as patches (pi-mirror/*.patch, taken by the auditor from that state).
# "GitHub" is a bare copy of THIS repo's HEAD. Nothing outside WORK_DIR is touched.
#     update_rehearsal_e24b.sh WORK_DIR CASE
# CASE: first        the first-time steps exactly as the report gives them, then ./run-fleet-pi.sh update again
#       interrupted  the update is cut off right after its stash (as a closed window would), then typed again
#       wrongfolder  the first-time command typed in the home folder
#       silent       Mission Control's port is open but nothing answers
#       badcode      GitHub's newest code does not pass the checks: the Pi must be put back exactly
# Changelog: 2026-12-04e24b first version (after ../e24-school-usability/update_rehearsal.sh and the audit's mkpi.sh).
set -e
W="$(realpath -m "$1")"; CASE="${2:-first}"
HERE="$(cd "$(dirname "$0")" && pwd)"; SRC="$(cd "$HERE/../../.." && pwd)"
rm -rf "$W"; mkdir -p "$W/home"
git clone -q --bare "$SRC" "$W/github.git"
if [ "$CASE" = badcode ]; then          # GitHub's newest gets one more commit that does not compile
  git clone -q "$W/github.git" "$W/gh-edit"; ( cd "$W/gh-edit"; git config user.name x; git config user.email x@x
    echo "def broken(:" >> tools/fleet/sites.py; git commit -qam "a commit that does not compile"; git push -q origin HEAD:main ); rm -rf "$W/gh-edit"
fi
git clone -q "$W/github.git" "$W/pi"
cd "$W/pi"
git config user.name "Jay-Sun"; git config user.email "jay-sun@rfidthesis.local"
git checkout -q -B main 015e311
git apply --index "$HERE/pi-mirror/55a5c53.patch"; git commit -qm "Jay-Sun: turn camera 2 (side) back on at the school site for two-camera tracking"
git apply --index "$HERE/pi-mirror/1a5a58c.patch"; git commit -qm "Jay-Sun: Visit points card can show the side camera (camera 2); log camera 2 port move"
git merge -q --no-edit 294d937 -m "Merge remote-tracking branch 'origin/main'"
git apply --index "$HERE/pi-mirror/1fa268e.patch"; git commit -qm "Jay-Sun: school site capture 15 -> 10 fps; log Alvik 4 recalibration"
cp tools/fleet/mission_control.html tools/fleet/mission_control.html.bak-1118b
cp tools/fleet/sites/school-conference.json tools/fleet/sites/school-conference.json.bak-1123
python3 - <<'PY'
p = "tools/fleet/sites/school-conference.json"; s = open(p).read()
assert '"fps": 10' in s; open(p, "w").write(s.replace('"fps": 10', '"fps": 15', 1))      # the uncommitted edit (M)
PY
mkdir -p "$W/home/.config/mirlt/sites/school-conference"
echo '{"overhead":"usb-1.1","side":"usb-1.4.2"}' > "$W/home/.config/mirlt/sites/school-conference/cameras.json"
echo "=== the mirror before the update (compare pi-mirror/pi-git-30nov.txt) ==="; git log --format='%s' | head -3; git status --short
H0=$(git rev-parse HEAD); sha() { sha256sum "$1" | cut -c1-16; }
S0=$(sha tools/fleet/sites/school-conference.json); B1=$(sha tools/fleet/mission_control.html.bak-1118b); C0=$(sha "$W/home/.config/mirlt/sites/school-conference/cameras.json")
export HOME="$W/home" MIRLT_UPDATE_NO_MC=1 MIRLT_SITE=school-conference
checks() {
  echo "=== checks ==="
  BR=$(git branch --list 'pi-backup-*' | tr -d ' *' | grep -v -- '-main$' | head -1)
  echo "HEAD == GitHub's newest: $([ "$(git rev-parse HEAD)" = "$(git rev-parse origin/main)" ] && echo yes || echo NO)"
  echo "HEAD == the Pi's old HEAD: $([ "$(git rev-parse HEAD)" = "$H0" ] && echo yes || echo no)"
  [ -n "$BR" ] && echo "backup branch $BR holds the Pi's old HEAD: $([ "$(git rev-parse "$BR")" = "$H0" ] && echo yes || echo NO); Jay-Sun's commits on it: $(git log --format=%s "$BR" | grep -c '^Jay-Sun:')"
  echo "stashes: $(git stash list | wc -l)   tracked changes in the working tree: [$(git status --short | grep -v '^??' | tr '\n' ';')]"
  BD=$(ls -d "$HOME"/mirlt-backups/* 2>/dev/null | head -1)
  [ -n "$BD" ] && echo "the edited site file, byte-identical in the backup folder: $([ "$(sha "$BD/changed-files/tools/fleet/sites/school-conference.json" 2>/dev/null)" = "$S0" ] && echo yes || echo NO)"
  echo "loose .bak files in place and unchanged: $([ "$(sha tools/fleet/mission_control.html.bak-1118b)" = "$B1" ] && [ -f tools/fleet/sites/school-conference.json.bak-1123 ] && echo yes || echo NO)"
  echo "the Pi's camera names file untouched: $([ "$(sha "$HOME/.config/mirlt/sites/school-conference/cameras.json")" = "$C0" ] && echo yes || echo NO)"
  echo "site_local.json: $(cat "$HOME/.config/mirlt/sites/school-conference/site_local.json" 2>/dev/null | tr -d '\n ' || true)"
}
echo; echo "=== step: git fetch origin ==="; git fetch -q origin; echo "(done)"
echo "=== step: git show origin/main:tools/pi/update_pi.py > ~/update_pi.py ==="; git show origin/main:tools/pi/update_pi.py > "$HOME/update_pi.py"; echo "(done)"
case "$CASE" in
first)
  echo "=== step: python3 ~/update_pi.py ==="; python3 "$HOME/update_pi.py"; echo "exit $?"
  checks
  echo "=== step: ./run-fleet-pi.sh local ==="; ./run-fleet-pi.sh local 2>&1 | grep -i "camera 2\|capture" | head -3
  echo "=== step: python3 tools/fleet/safety_group.py show | tail -1 ==="; python3 tools/fleet/safety_group.py show | tail -1
  echo "=== the next update: ./run-fleet-pi.sh update ==="; ./run-fleet-pi.sh update 2>&1 | tail -3 ;;
interrupted)
  echo "=== step: python3 ~/update_pi.py, cut off right after its stash ==="
  set +e
  python3 - "$HOME/update_pi.py" <<'PY'
import importlib.util, os, sys
spec = importlib.util.spec_from_file_location("u", sys.argv[1]); U = importlib.util.module_from_spec(spec)
sys.argv = [sys.argv[1]]; spec.loader.exec_module(U)
real = U.git
def git(*a, **k):
    r = real(*a, **k)
    if a[:2] == ("stash", "push"):
        print("   (the window closes here: the update is cut off)", flush=True); os._exit(129)
    return r
U.git = git
U.main([])
PY
  echo "exit $?"; set -e
  echo "state after the cut: HEAD old: $([ "$(git rev-parse HEAD)" = "$H0" ] && echo yes || echo no); stashes $(git stash list | wc -l); site file edit in the working tree: $(git status --short | grep -c '^ M' || true)"
  echo "=== step: python3 ~/update_pi.py again ==="; python3 "$HOME/update_pi.py"; echo "exit $?"
  checks
  ./run-fleet-pi.sh local 2>&1 | grep -i "capture" | head -2 ;;
wrongfolder)
  echo "=== step: python3 ~/update_pi.py typed in the home folder ==="
  set +e; ( cd "$HOME" && python3 "$HOME/update_pi.py" ); echo "exit $?"; set -e
  checks ;;
silent)
  echo "=== step: python3 ~/update_pi.py with Mission Control's port open and nothing answering ==="
  PORT=$(python3 -c "import socket; s=socket.socket(); s.bind(('127.0.0.1',0)); print(s.getsockname()[1])")
  python3 -c "import socket,time; s=socket.socket(); s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1); s.bind(('127.0.0.1',$PORT)); s.listen(8); time.sleep(60)" & LP=$!
  sleep 1
  set +e; MIRLT_UPDATE_NO_MC=0 MIRLT_MC_PORT=$PORT python3 "$HOME/update_pi.py"; echo "exit $?"; set -e
  kill $LP 2>/dev/null || true
  checks ;;
badcode)
  echo "=== step: python3 ~/update_pi.py when GitHub's newest code does not compile ==="
  set +e; python3 "$HOME/update_pi.py"; echo "exit $?"; set -e
  checks
  echo "the uncommitted edit is back in its file: $([ "$(sha tools/fleet/sites/school-conference.json)" = "$S0" ] && echo yes || echo NO)" ;;
esac
