# Build e35: first day on the 8 × 8 ft table with six new robots

Branch `e35` (head 832516d before this report), not merged to main. No firmware change: robots stay on 2026-12-12e33. Nothing tested on robots, cameras or the laptop; everything below comes from the simulator, unit tests or the 14 Dec logs.

## Premise
The goal on the day is free roam on the new 244 cm table with six new school robots, from a Linux laptop with two webcams. The 14 Dec home run and the simulator walkthrough of the day showed seven problems: the battery park aimed 9.3 cm past the board; the start discovery shrank the board when a drive report came back short; the table8 dry run hung forever; there was no edge check and no camera coverage check; 36 false stuck halts; gaps in several setup commands. Added mid-build: the robots will probably carry AprilTags, and the system should find, read, name and track them with nothing typed.

## Data
| Item | Before | e35 |
|---|---|---|
| 1. Battery park target, table8 | (−9.3, −9.3) and (253.3, 253.3): off the board | on the board, keeps the edge rule; bench: no off-board target |
| 2. Board size when some robots' drive reports read 18 % short (10 cases) | shrank to ~208 cm in 5 of 10 | 244 cm in 10 of 10 |
| 3. `fleet.py freeroam 0.05 dry`, 6 robots on table8 | hung forever | ran on the 244 cm board, ended normally, own settings folder |
| 6. The 36 stuck halts of 14 Dec | all called (all false) | 0 of 36 (camera saw at least 0.54 × the wheels' travel each time) |
| 6. Wheel-stall calls on the bench (table8 / home 1 robot / home 3 robots) | 426 / 76 / 19 | 57 / 13 / 2 |
| Tags at 2 m, far corner of each camera's half | 640×480: a 9 cm tag reads in 46–88 % of pictures | 1280×720: 6, 8 and 9 cm tags read in 100 % |
| 5. Coverage, split layout, both cameras 198 cm up, 1280×720 | not checked | 100 % together, with a 25 cm strip both cameras see |

**Gates** (20 simulated min each, every fault on, same seeds as e34):

| | e34 | e35 |
|---|---|---|
| Table8, 6 robots, laptop speed (6 seeds): driving / falls / halts | 72.5 % / 1 / 1564 | 72.5 % / **0** / 1244 |
| Home, 1 robot (6 seeds): driving / falls | 76.7 % / 0 | 74.2 % / 0 |
| Home, 3 robots (seeds 1–3 only, for time): driving / falls | 42.6 % / 0 | 47.2 % / 0 |

**Tests:** `test_e35.py` 42 tests, all passing. Full suite, one file at a time (105 files): 1,800 passed, 6 failed, all known (`test_e31 clear_board_floor` and 5 in `tools/site/tests`, failing on e33 and e34 too). No flaky test failed.

## Conclusion (the build's own reading; nothing tested on the table yet)
- Items 1, 2, 3, 6 and 7 fix the problems they targeted, on the evidence above.
- **Tags need 1280×720 webcams.** table8 is now set to 1280×720, so floor calibrations must be made at that resolution.
- **The planned camera height works:** the split layout at 6.5–7 ft covers the whole table at either resolution. At 6 ft, 640×480 leaves gaps at the corners.
- **The tags path and the edge check have never run end to end**, even in the simulator (there is no simulator for them); only their parts are tested. The lights path (e34 behaviour) is the fallback for both.
- **Home 1-robot driving dropped 2.5 points** (76.7 → 74.2 %). Single seeds move by up to 7 points, so this reads as noise, but it is not better.

## What changed (each behind a switch in `safety_group.py`; `docs/how-to/safety-group.md` regenerated)
1. **`MIRLT_PARK_ON_BOARD`:** the battery park's corner spot comes from the board itself, at least the edge rule's room in from both sides, and the drive is checked by the edge rule. If no corner spot passes (the normal case on home's board), the robot parks by an edge as before.
2. **`MIRLT_SCALE_GUARD`:** the gyro decides whether the board's scale is wrong (a turn's angle doesn't depend on scale). A robot whose wheels and gyro both read short by a similar amount is a cut-short report: it doesn't vote on board size, isn't saved into its calibration history, and redoes its test drive once. On table8 (measured size) the board is never shrunk unless at least 2 robots with agreeing gyros say so. New: `fleet.py corr <robot> [reset | history | set ...]`.
3. **AprilTags (`MIRLT_TAG_TRACKING`, default auto):** `tag_discover.py`, `fleet.py tags`. Tries tag36h11, tagStandard41h12, tag25h9, tag16h5 and picks the family whose ids read consistently. Pairing: each robot heard on WiFi turns 90° on its spot, one at a time; the tag that turned is that robot's. Tags that never turn are landmarks. Tag-plane height measured where both cameras see a tag, else a 6.5 cm guess, or typed from a tape measure. Free roam uses the tag bridge (lock-on and motion detector cover a missed tag); the lights path is used when no tags are found. A compass check runs on each robot before a tags run.
4. **Dry run:** uses the site's board; bounded placement (random tries, grid fallback, clear error); every site gets its own dry settings folder.
5. **Six-robot edge check (`edgecheck.py`, `fleet.py edgecheck`, `MIRLT_EDGE_LEARNED`, `MIRLT_EDGE_CHECK_BOARD`):** 8 spots, 2 per side, every robot takes part (two rounds), placed by hand on 20 cm tape marks. Each robot crawls at 3 cm/s with its edge guard on, capped so its middle stops 3 cm inside the edge; where the look-ahead sensor tripped first, a second 2 cm/s crawl puts the line sensors 1 cm past the edge to learn their reading at the drop. Each robot's `edge_thr` is learned half-way between the table's swing and the drop's change, refused (kept at 150) when they aren't clearly apart. Felt edges are compared with the tape marks and the camera's edge line (with tags); a side felt more than 2 cm inside the camera's line is moved in, at most 10 cm.
6. **Camera coverage (`camera_coverage.py`, `MIRLT_CAMERA_COVERAGE`):** after each floor calibration, each camera's share and both together, a top-down coverage map, the view outlined on the check picture, a loud gap warning. The planner only plans where a camera sees (sanity floor 50 %).
7. **False stuck halts and needless out-and-backs:** `MIRLT_STALL_SORTED` (sightings in the order taken, vetoed when the camera saw the robot move) and `MIRLT_SETTLE_AGREE` (a belief-vs-camera gap is corrected to the camera when 3 fresh sightings agree and no other robot is near; the identity guard still checks it). The old false verdict couldn't be reproduced from the logged data, so its exact mechanism is unexplained; the veto covers all 36 halts regardless.
8. **Setup commands:** `fleet.py check` fails when no robot answers or a named one is missing and prints network and firewall steps; `fleet.py name X` names the one robot that answers and refuses if two or more do; `fleet.py cams overhead=N side=none` works; on table8 the robots used are whichever answer today; `fleet.py pack` zips the newest run; laptop wording instead of Pi/tmux.

**Right at home:** the correct saved values are `gyro_scale 1.0750` and `wheel_scale 0.9790` (the same in all 7 runs from 10–14 Dec, each run's `param.csv`). On the Pi: `python3 tools/fleet/fleet.py corr Right set gyro_scale 1.075 wheel_scale 0.979`.

## What's next
1. Day run: tags (if fitted), edge check, a 2-robot run, then 6 robots.
2. Check the tag-plane height and parallax against tape marks.
3. Replay the day's log for stuck halts, slips and out-and-backs.

## Appendix A: files
- Results: `docs/results/e35/` (gates, `gate_summary.txt`, `suite_final.txt`, `tag_size.json`, `coverage_heights.txt`, `stuck_replay_1214.*`, discovery, park and dry-run probes, `e35_charts.py`). Screenshots: 7 in `docs/screenshots/2026-12-15/` with index lines.
- New: `tools/fleet/tag_discover.py`, `edgecheck.py`, `camera_coverage.py`, `tests/test_e35.py`. Changed: `freeroam_core.py`, `freeroam.py`, `start_discovery.py`, `fleet.py`, `floorcal_marks.py`, `ladder.py`, `portable.py`, `proven_workspace.py`, `tagcore.py`, `safety_group.py`, `sites/table8.json`.

## Appendix B: day guide (Linux laptop; Windows differences at the end)
Every command goes in **Terminal** (Ctrl+Alt+T), one box at a time, then Enter.

**A. Install (once)**
1. `sudo apt update` (type your laptop password)
2. `sudo apt install -y git python3-venv python3-pip v4l-utils`
3. `git clone -b e35 https://github.com/nfmaxfield-cmd/alvik-fleet-capstone.git ~/alvik`
4. `cd ~/alvik`
5. `python3 -m venv ~/mirlt-env`
6. `source ~/mirlt-env/bin/activate` (the line now starts with `(mirlt-env)`)
7. `pip install -r requirements.txt` ("Successfully installed …")
8. `pip install pupil-apriltags`
9. `python3 tools/fleet/fleet.py site table8` ("Site now: table8")
10. `python3 tools/fleet/fleet.py setup` ("numpy, OpenCV and SciPy are installed.")
11. `sudo usermod -a -G dialout $USER`, then log out and back in (lets the Arduino IDE reach the robots over USB).
Every new Terminal window later: `cd ~/alvik`, then `source ~/mirlt-env/bin/activate`.

**B. Flash each new robot (six times)**
1. Arduino IDE 2 for Linux (AppImage) from arduino.cc: right-click, Properties, Permissions, tick "Allow executing as program", double-click. If it won't start: `sudo apt install -y libfuse2`.
2. In the IDE: Boards Manager, "Arduino ESP32 Boards", Install; Library Manager, "Arduino_Alvik", Install.
3. Terminal: `cp firmware/home_lab/secrets.example.h firmware/home_lab/secrets.h`
4. IDE: File, Open, `~/alvik/firmware/home_lab/home_lab.ino`. In the `secrets.h` tab type the room's **2.4 GHz** WiFi name after `WIFI_SSID` and password after `WIFI_PASSWORD`; Ctrl+S.
5. In `home_lab.ino`, line 45 must read `#define FW_VERSION "2026-12-12e33"`.
6. Plug the robot in by USB-C, switch it ON. Tools, Board: Arduino Nano ESP32; Tools, Port: the new port. Accept the Nano ESP32 post-install script if offered.
7. Upload. If "no device found", double-tap the Nano's reset button and Upload again.
8. Tools, Serial Monitor, 115200: `home_lab 2026-12-12e33 ready`, `This robot is AL-xxxx`, `joined WiFi`. Write AL-xxxx on tape on the robot.
9. Repeat 6–8 for each robot. To rename one, switch on only that robot: `python3 tools/fleet/fleet.py name R1`.

**C. Network check**
1. Switch on all six. 2. `python3 tools/fleet/fleet.py check`: six lines with `firmware 2026-12-12e33`, then "6 robot(s) answered." 3. If NO ROBOT ANSWERED: same WiFi; `sudo ufw status`, and if active, `sudo ufw allow 5005/udp`.

**D. Cameras**
1. Both cameras 6.5–7 ft above the table top, straight down, each over the middle of one half (camera 1 over the corner 1–2 half), picture's long side along the dividing line.
2. Each in its own USB port.
3. `python3 tools/fleet/fleet.py cams`, then open `~/alvik/logs/laptop-cams` in Files to see which is which.
4. `python3 tools/fleet/fleet.py cams overhead=1 side=2` (your numbers). One camera: `python3 tools/fleet/fleet.py cams overhead=1 side=none`.

**E. Tape marks:** corner 1 is (0, 0), x toward corner 2, y toward corner 4. Middle of each edge (5–8), centre (9), quarter marks (10–17): all 17. Edge-check marks: a short line 20 cm in from the edge at 73 cm and 171 cm along each side (8 marks).

**F. Floor calibration and coverage**
1. `python3 tools/fleet/fleet.py floorcal overhead`: click each mark it asks for (S skips, U undoes, Enter when done). Expect "picture 1280 x 720", "left-one-out error … (good)", "Camera coverage … together …%". Open the check picture (green grid on the table) and the coverage map (yellow dots = end of view).
2. `python3 tools/fleet/fleet.py floorcal side`: should end "together 100 %".
3. "SEEN BY NO CAMERA": move or raise that camera and calibrate again.
4. "NOTE: the webcam gave 640 x 480": `python3 tools/fleet/sites.py local set capture.width 640`, then `python3 tools/fleet/sites.py local set capture.height 480` (tags then need to be bigger or cameras lower).
5. Optional: `python3 tools/fleet/fleet.py floorcal overhead --height-cm 205` with the tape-measured lens height.

**G. AprilTags (if fitted)**
1. All six on the table, 30 cm from edges, 40 cm apart, on.
2. `python3 tools/fleet/fleet.py tags scan`: "tag36h11 chosen (…)" and "camera overhead sees tags …". Nothing moves.
3. `python3 tools/fleet/fleet.py tags`: each robot turns a quarter turn and back, one at a time; "AL-xxxx wears tag N" for each, then "Saved …".
4. Tag height: a robot on the middle line (y ≈ 122) and `python3 tools/fleet/fleet.py tags` again ("measured: both cameras agree best there"), or `python3 tools/fleet/fleet.py tags height 6.8` with the tape-measured height of the tag face.
5. Parallax check: in the first run a robot on the centre mark should "join at" about 122, 122.

**H. Edge check (all six)**
1. `python3 tools/fleet/fleet.py edgecheck`
2. ROUND 1 lists a spot per robot: front on its 20 cm mark, square to the edge, facing it. Enter. Stand ready to catch.
3. ROUND 2 for two robots, the same way, Enter.
4. "EDGE CHECK" summary and "Saved". "CANNOT be told apart" = that robot keeps threshold 150 and relies on its look-ahead sensor.

**I. First run, two robots**
1. `python3 tools/fleet/fleet.py freeroam 0.2 robots=AL-xxxx,AL-yyyy`
2. Expect "Robots for this run", (tags) "compass check ok" and "Tracking by AprilTags", "Camera, board and clock check out", "joins at …", "Free roam: …".
3. Emergency stop, in a second Terminal: `cd ~/alvik`, `source ~/mirlt-env/bin/activate`, `python3 tools/fleet/fleet.py stopall`.

**J. Six robots:** `python3 tools/fleet/fleet.py freeroam 1`. Stop with Ctrl+C and wait for "Report: …".

**K. Pack the logs:** `python3 tools/fleet/fleet.py pack` ("Packed N files: …/logs/pack-….zip"); start copying it to the USB stick right away.

**Windows (untested):** `python` instead of `python3`; activate with `%USERPROFILE%\mirlt-env\Scripts\activate`; skip `usermod`; allow Python on Private and Public networks when Windows asks; the Windows webcam backend has never run on real cameras.

## Sweep 1: new tests that may now be needed
- An end-to-end simulated tags free roam (rendered camera streams into the tag bridge).
- An edge-check simulator with real look-ahead and line-sensor models; whether idle `go` legs send RAW rows on the real firmware.
- Pairing with 6 tags in view, and with a tag mounted turned on its robot.
- A real-log replay of `wheel_stall` with the controller's own camera history.
- Coverage on real webcams, whose 1280×720 mode may crop the view.

## Sweep 2: possible inaccuracies
- Tag read rates come from simulated pictures; real blur, glare and lighting differ.
- The webcams' field of view is guessed (78° diagonal); coverage and pixel numbers depend on it.
- Tag height 6.5 cm and size 9 cm are starting guesses, measured on the day.
- Edge-check geometry is assumed (look-ahead reach 9 cm, line sensors 3.5 cm, centre of mass 1.5 cm ahead of the axle, hand placement ~1 cm). The second crawl puts the axle 2.5 cm inside the edge, so placement error matters.
- Gates are chaotic and few (home 3-robot: 3 seeds).
- The stuck-halt cause is a hypothesis; the fix is the veto.
- Chosen numbers, DOE should set: `GYRO_AGREE_TOL` 0.08, `CUT_SHORT_SIMILAR` 0.06, `SEEN_SHARE` 0.6 (0.9 for tag16h5), `LINE_PAST_CM` 1 cm, drop-vs-table separation 2× swing + 20, `SETTLE_AGREE_N` 3. No DOE needed: 2 robots to shrink a measured table, `TURN_TOL_DEG` 35°, `STILL_DEG` 10°, `MOVE_MAX_CM` 8, `PLACE_CM` 20, `LINE_CMS` 2 cm/s, `TABLE_MIN_N` 10, coverage margin 12 px, warning line 99 %, sanity floor 50 %, dry placement tries 2000, pocket search 0–8 cm.
