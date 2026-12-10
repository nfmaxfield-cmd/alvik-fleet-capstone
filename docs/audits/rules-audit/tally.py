#!/usr/bin/env python3
"""Rules audit (10 Dec 2026): read-only tallies behind docs/audits/rules-audit.md.

    python3 -I docs/audits/rules-audit/tally.py <repo root>   # prints JSON; saved as tally_output.json

Counts: Safety group switches (by build, by area, default-off, named in no test, read by no code outside the group),
screenshots (files, MB, referenced from a doc), DOE backlog rows by status, code churn between the real runs of
13 Nov - 5 Dec. Nothing is changed.

Changelog
  2026-12-10 v1  first version.
"""
import collections, glob, importlib.util, json, os, re, subprocess, sys

VERSION = "rules-audit-tally-2026-12-10v1"
root = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else ".")
os.chdir(root)
out = {"version": VERSION, "commit": subprocess.run(["git", "rev-parse", "--short", "HEAD"], capture_output=True,
                                                     text=True).stdout.strip()}

# --- Safety group -------------------------------------------------------------------------------------------------
spec = importlib.util.spec_from_file_location("sg", "tools/fleet/safety_group.py")
sg = importlib.util.module_from_spec(spec); spec.loader.exec_module(sg)
S = sg.SWITCHES
by_build = collections.Counter()
for r in S:
    m = re.match(r"(e\d+)", r[5]); by_build[m.group(1) if m else r[5][:10]] += 1
tests = "".join(open(f, errors="ignore").read() for f in glob.glob("tools/**/tests/**/*.py", recursive=True))
code = "".join(open(f, errors="ignore").read() for f in glob.glob("tools/**/*.py", recursive=True)
               if "/tests/" not in f and "safety_group" not in f)
out["switches"] = {
    "total": len(S),
    "by_build": dict(sorted(by_build.items(), key=lambda x: (len(x[0]), x[0]))),
    "by_area": dict(collections.Counter(a for r in S for a in r[3].split())),
    "missions_only": sum(1 for r in S if r[3].split() == ["M"]),
    "default_is_off_or_0": sum(1 for r in S if r[1] in ("0", "off")),
    "named_in_no_test": sorted(n for n, *_ in S if n not in tests),
    "read_by_no_code_outside_group": sorted(n for n, *_ in S if n not in code),
}
out["switches"]["named_in_no_test_count"] = len(out["switches"]["named_in_no_test"])

# --- Screenshots --------------------------------------------------------------------------------------------------
shots = [f for f in glob.glob("docs/screenshots/**/*", recursive=True) if os.path.isfile(f) and not f.endswith(".md")]
docs_text = "".join(open(f, errors="ignore").read() for f in glob.glob("docs/**/*.md", recursive=True)
                    if not f.endswith("screenshots/index.md"))
out["screenshots"] = {
    "files": len(shots),
    "mb": round(sum(os.path.getsize(f) for f in shots) / 1e6, 1),
    "referenced_from_a_doc": sum(1 for f in shots if os.path.basename(f) in docs_text),
    "over_500kb": sum(1 for f in shots if os.path.getsize(f) > 500e3),
    "by_date": dict(collections.Counter(f.split("/")[2] for f in shots)),
}

# --- DOE backlog --------------------------------------------------------------------------------------------------
st = collections.Counter()
for line in open("docs/doe-backlog.md", errors="ignore"):
    if not line.startswith("|") or set(line.strip()) <= set("|- :"):
        continue
    cells = [c.strip().lower() for c in line.strip().strip("|").split("|")]
    k = next((re.match(r"(open|planned|done|in progress|building)", c).group(1) for c in cells
              if re.match(r"(open|planned|done|in progress|building)", c)), "other/header")
    st[k] += 1
out["doe_backlog_rows"] = dict(st)
out["chosen_mentions_in_fleet_code"] = sum(
    len(re.findall(r"chosen", open(f, errors="ignore").read(), re.I))
    for f in glob.glob("tools/fleet/*.py"))

# --- Churn between real runs --------------------------------------------------------------------------------------
gaps = [("13 Nov home -> 4 Dec morning", "2026-11-13 12:45", "2026-12-04 06:02"),
        ("4 Dec morning -> 4 Dec night (e25)", "2026-12-04 10:07", "2026-12-04 19:12"),
        ("4 Dec night -> 5 Dec morning (e25b, e26)", "2026-12-04 23:18", "2026-12-05 11:38"),
        ("5 Dec morning -> 5 Dec 4 h (e26d)", "2026-12-05 12:02", "2026-12-05 13:48"),
        ("5 Dec 4 h -> now (e28)", "2026-12-05 17:54", "2026-12-10 23:59")]
churn = []
for name, a, b in gaps:
    log = subprocess.run(["git", "log", f"--since={a}", f"--until={b}", "--format=%h", "--shortstat", "--",
                          "tools", "firmware"], capture_output=True, text=True).stdout
    ins = sum(int(x) for x in re.findall(r"(\d+) insertion", log))
    dels = sum(int(x) for x in re.findall(r"(\d+) deletion", log))
    commits = len([l for l in log.splitlines() if re.fullmatch(r"[0-9a-f]{7,}", l.strip())])
    churn.append({"gap": name, "code_commits": commits, "lines_added": ins, "lines_deleted": dels})
out["churn_between_real_runs"] = churn
print(json.dumps(out, indent=1))
