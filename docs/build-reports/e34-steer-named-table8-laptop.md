# Build e34: steer instead of stopping, robots chosen by name, a new 8 × 8 ft site for 6 robots, a laptop path, lighting

Branch `e34` (head d4eb471 before this report), not merged to main. No firmware change (robots stay on 2026-12-12e33). Simulator, bench and real-log replays only: nothing tested on hardware. Ready to try on Wednesday from a laptop, not from the Pi: in the simulator the Pi's planner can't keep up with six robots. The table8 bench gates aren't all passing.

## Premise
- **Off-plan halts:** in the smooth first 67.6 min of the 11 Dec 19:05 run, Right made 155 off-plan halts.
- **Named robots:** on 14 Dec a run with Right alone waited 10.5 min for Left and Center, which were switched off (that run's `screen.txt`).
- **Lighting:** on 14 Dec L1 kept Right out because both cameras saw its body but disagreed. The overhead camera had only 16 grey levels of contrast. The run then ended with "No robot passed L1".
- **Wednesday:** an 8 × 8 ft table, 6 robots, probably a laptop with 2 webcams, and falls "in between" home and school.

## Data
**1. The real-log replay of the off-plan halts.** The 11 Dec run through e34's rule, using the same function the controller uses (`docs/results/e34/offplan_replay.py`).

| per hour of roaming | as run | e34 |
|---|---|---|
| Off-plan halts | 137.6 | **3.6** |
| "Unsure near an edge" halts | 10.7 | 0.9 |
| Pauses right after those halts | 9.8 | **1.8** |
| All pauses | 32.0 | 24.0 |

*A pause here means the robot's own speed stays under 0.3 cm/s for 0.15–2 s. By that measure there are 32 an hour, not the ~40 in the brief, and only 11 of the 36 pauses came right after an off-plan or unsure halt. Most of the rest come between pieces (8/h) or in the first 2 min (7/h). So the halts nearly disappear, but total pauses fall by only about a quarter.*

**2. The bench gates.** Each run is 20 simulated min with every real fault on. "e33's way" means the e34 code with all e34 switches off.

| | e33's way | e34 |
|---|---|---|
| Home, 1 robot (6 seeds): driving share | 74.6 % | 76.7 % |
| Home, 1 robot: falls | 0 | 0 |
| Home, 1 robot: off-plan halts per robot-hour | 51.5 | 39.0 |
| Home, 3 robots (12 seeds): driving share | 53.4 % | 50.4 % |
| Home, 3 robots: falls | 0 | 0 |
| Home, 3 robots: robot-runs with no roaming piece for longer than N | 3 of 36 | 5 of 36 |
| Home, 3 robots: robot-to-robot contacts | 14 | 7 |
| Table8, 6 robots, Pi speed: driving share | 25.6 % | 40.9 % |
| Table8, Pi speed: falls | 4 | 4 |
| Table8, Pi speed: over N | 26 of 36 | 9 of 36 |
| Table8, Pi speed: planner pass p95 | 3.24 s | **1.87 s** |
| Table8, 6 robots, laptop speed: driving share | 73.5 % | 72.5 % |
| Table8, laptop speed: falls | 0 | **1** |
| Table8, laptop speed: over N | 0 of 36 | 1 of 36 |
| Table8, laptop speed: pass p95 | 0.016 s | 0.015–0.022 s |

*p95 means 95 of 100 planner passes are faster than this. "Laptop" is the bench timed at ×1, assuming a laptop is about as fast as the build machine. Unscaled, the Pi-speed table8 pass is about 0.018 s median and 0.037 s p95.*

**3. Checks on the falls.**
- Every fall chain was read. None involved a steered piece. They all came from big heading errors (78–136° off) and a later tilt recovery at the edge.
- On home with 1 robot over 18 seeds: 1 fall for e33's way and 2 for e34. The shared one (seed 8) is identical in both.
- Two variants on table8 at laptop speed: steering off gave 1 fall; the edge policy set back to home gave 0.
- Across all runs with the "between" edge policy: 3 falls in 18. With home's policy: 0 in 12. *A Fisher exact test (how likely a split this uneven is by chance alone) gives about 0.26, so this isn't evidence either way.*

**4. Tests.**
- `test_e34.py`: 20 tests, all passing.
- Full suite, one file at a time (104 files): 1,758 passed, 6 failed, 11 skipped, 2 xfailed, 2 xpassed after reruns.
- The 6 failures: the known `test_e31 clear_board_floor`, plus 5 in `tools/site/tests`. Those 5 fail the same way on origin/e33 (checked in a worktree); e33's suite didn't include that folder.
- `test_e14` failed under load and passed alone.
- One `test_e25b` baseline stopped reproducing its old hang because steering was on in it. `MIRLT_OFFPLAN_STEER=0` is set in that baseline, since e25's way halted when off plan. This is the only test edited.
- Results: `docs/results/e34/suite_final.txt`.

## Conclusion (the build's own reading; nothing tested on the board)
- **Off-plan steering works on the real log** (137.6 → 3.6 halts an hour). It brings the bench's off-plan halts down 23–29 % and caused none of the falls. It doesn't fix most of the remaining pauses, which come between pieces and at the start.
- **A laptop is required for 6 robots.** On the Pi the pass gate fails even after e34's improvements. An earlier CPU-timed check (without the RAW-rate cut) put the Pi at 5.9 s, so the model is probably optimistic. For Wednesday: a laptop, or 3 robots at most on the Pi.
- **The laptop path is built but untested on hardware.** The Windows and Mac camera backends have never run.
- **The "between" edge policy is built as asked**, but the bench shows no benefit, so it's a decision for Nick.

## What changed (each behind a switch in `safety_group.py`; `docs/how-to/safety-group.md` regenerated)
- **`MIRLT_OFFPLAN_STEER`:**
  - If the robot can be re-aimed, it's re-aimed as before.
  - Otherwise it's sent `hold 0`, which drops its queued pieces without stopping it; the next piece starts from where it really is.
  - It halts only when `steer_margin` fails: the rest of the piece is checked from both the fused spot and the camera spot, with the planner's own edge rule, the robot's doubt and its stopping distance.
  - A dropped piece that had already started on the robot is taken on instead of halted. "Unsure near an edge" uses the same test.
  - A `handover` variant (queuing the next piece while off plan) was tried and left off: more dropped-piece races and contacts.
- **`MIRLT_EDGE_POLICY`:** the doubt term in the edge rule is scaled by the site's accepted miss chance. Home 5 % (no change), table8 "between" 1 % (×1.24), "careful" 0.1 % (×1.52).
- **`MIRLT_NAMED_ROBOTS`:**
  - `./run-fleet-pi.sh freeroam 2 robots=Right` (and the laptop equivalent) runs only the robots named.
  - A misspelled name stops the start before anything moves.
  - Robots heard but not named get `stop`, are kept clear of, and are never driven.
  - On a site with no fixed addresses (table8), the run waits for and wakes only the named robots. Without `robots=` the site's list is used, so home behaves as before.
- **`MIRLT_RAW_RATE`:** this computer's cost per RAW row is measured at the start, and each robot's `raw_hz` is set so all rows together take at most 30 % of the planner's time: about 26 rows/s per robot with 6 robots on the Pi; a laptop keeps 50.
- **`MIRLT_LIGHT_DEGRADE`:**
  - A robot whose lights are seen is no longer kept out. It runs on its lights or on whichever camera sees it, with a warning and a phone push.
  - L0 shows a lighting box before anything moves, followed by a 10 s window to press Ctrl+C.
  - If one camera misses a robot's lights, the second camera is tried.
- **Site `table8`:** 244 × 244 cm, `board_from_table` (exports `MIRLT_BOARD_CM`), 6 robots found by their hello, lights tracking, two cameras, its own settings folder. Home is unchanged.
- **New laptop tools:** `tools/fleet/fleet.py` (setup, site, cams, floorcal, rec, check, freeroam, stopall); `tools/fleet/portable.py` (`nice`, SIGHUP and the webcam backend per operating system); `tools/fleet/floorcal_marks.py` (floor calibration by clicking tape marks, either camera layout).
- **Other fixes for running off a Pi:** `camrec`, `freeroam`, `ladder`, `frames_proc`.
- **Bench:** `coord_bench --site`, `e29_pass_bench` board and start positions, halts counted by reason.
- **Version bumps:** core, runner, ladder, safety group, safety rules, sites (newly given a version block), both benches, camrec, frames_proc. `matplotlib` added to `requirements.txt`.

## What's next
1. A Wednesday run on the laptop: 2 robots for 10 min, then all 6.
2. Pauses between pieces (8 an hour) and at the start (7 an hour) are now the biggest share of pauses.
3. Heading errors are behind every fall on the bench.
4. Speed up the Pi's planner pass for 6 robots, if a Pi is ever needed for that many.

## Appendix A: files
- Results: `docs/results/e34/` (`gates/`, `gate_summary.txt`, `offplan_replay.*`, `e34_charts.py`, `suite_final.txt`).
- Screenshots: six in `docs/screenshots/2026-12-14/`, with lines in `index.md`. The floor-calibration picture is from a simulated camera.

## Appendix B: Wednesday setup (one command per box; Windows: `python`, Mac: `python3`)

**Install on the laptop, once**
1. In a browser, open the repo on GitHub, pick branch **e34**, click **Code**, then **Download ZIP**, and unzip it to the Desktop.
2. Install Python 3.11 or newer from python.org. On Windows, tick **"Add python.exe to PATH"** before clicking Install.
3. Open a terminal in the unzipped folder. Windows: click File Explorer's address bar, type `cmd`, press Enter. Mac: open Terminal, type `cd ` (with a space), drag the folder into the window, press Enter.
4. `python -m pip install -r requirements.txt` — you should see "Successfully installed …".
5. `python tools/fleet/fleet.py site table8` — you should see "Site now: table8" and six robots.
6. `python tools/fleet/fleet.py setup` — you should see "numpy, OpenCV and SciPy are installed."

**Cameras**
1. Plug in both webcams, each in its own USB port.
2. `python tools/fleet/fleet.py cams` — then open the `logs/laptop-cams` folder; each picture is labelled "webcam N".
3. Say which is which, using those numbers, e.g. `python tools/fleet/fleet.py cams overhead=1 side=2`.

**Tape marks:** corner 1 is (0, 0); x runs toward corner 2, y toward corner 4. Tape at the middle of each edge (marks 5–8) and the centre (mark 9). Quarter marks on the edges (10–17) are optional.

**Floor calibration**
1. `python tools/fleet/fleet.py floorcal overhead` — click each mark it asks for (**S** skips a mark it can't see, **U** undoes, **Enter** when done, 6 marks or more). You should see "left-one-out error … (good)"; in the check picture it prints, the green grid should lie on the table.
2. The same for camera 2: `python tools/fleet/fleet.py floorcal side`.

**Robots (only if needed):** each needs firmware 2026-12-12e33 and the room's WiFi. To name a new robot, switch on only that one and type `python tools/fleet/robot_cmd.py "name Four" --wait-s 3`.

**Run**
1. Robots on the table, at least 30 cm from the edges and 40 cm apart, switched on.
2. `python tools/fleet/fleet.py check` — one firmware and battery line per robot.
3. Practise with no robots or cameras: `python tools/fleet/fleet.py freeroam 0.2 dry`.
4. A first real run with two: `python tools/fleet/fleet.py freeroam 0.2 robots=Left,Right` — you should see "Robots named for this run", the lighting check (the box appears only if the light is poor), then L0 PASS. Ctrl+C stops every robot.
5. All six: `python tools/fleet/fleet.py freeroam 1`.
6. Emergency stop, in a second terminal window: `python tools/fleet/fleet.py stopall`.

**Not made to work without hardware:** Windows and Mac webcams and their exposure controls (Linux uses v4l2); the Pi's camera setup page and flash check (use `floorcal`); Mission Control on a laptop; uploads (need `gh` signed in); six robots on one WiFi; a dry run on a 244 cm simulated board. Windows itself is untested: if it fails, a Mac or Linux laptop is the safer choice (webcams in WSL are hard).

**Reflash** (no firmware change in e34; only robots not on e33, including the new ones): download the branch ZIP; copy `secrets.h` into `firmware/home_lab/`; check `home_lab.ino` line 45 reads `#define FW_VERSION "2026-12-12e33"`; board Arduino Nano ESP32, the robot's port, Upload; the Serial Monitor should say "home_lab 2026-12-12e33 ready".

## Sweep 1: new tests that may now be needed
- Steering's off-plan halts per hour on a real run.
- `hold 0` racing a piece the robot has just started, on real firmware over WiFi.
- Six robots' UDP traffic on one WiFi network.
- `fleet.py` and `camrec` on real Windows and Mac webcams.
- A split table where a robot only the second camera sees is found by its lights.
- A dry run on a 244 cm simulated board (today `fleet.py ... dry` uses home's 122 cm one).
- Mission Control on a laptop.

## Sweep 2: possible inaccuracies
- **The replay** only checks the rest of the running piece (queued pieces and the loop side weren't logged; the better side was taken), and assumes a steered robot doesn't pause at all.
- **Laptop speed (×1)** assumes a laptop about as fast as the build machine.
- **The row-cost reference (0.0030 ms)** was measured on the build machine; the model's row cost was fitted in e32, possibly elsewhere.
- **The pass model:** a CPU-timed check gave much worse Pi numbers than the model.
- **The bench is chaotic:** with 6–18 seeds, a difference of one fall is noise.
- **The floor calibration** can't pin down lens height for a camera looking straight down (fitted 655 cm against a true 300); floor positions are still within 1–2 cm. `--height-cm` helps.
- **Table height (`drop_cm` 76)** is a guess.
- **Chosen numbers:** a DOE should set `RAW_ROW_SHARE` 0.30 (raw_hz 15/20/30 with 6 robots) and the edge policy's 1 % (a risk choice, but a DOE can measure the error tail it rests on). No DOE needed: `RAW_HZ_MIN` 10, the 3 s steer-adopt window, the 10 s lighting pause, the 1.5 cm "good fit" line, the 1 cm steer sampling, `MAX_CAMS` 6, the robot names Four/Five/Six.
