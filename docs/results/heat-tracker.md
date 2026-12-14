# Heat tracker: the Pi's temperature against the camera's speed

One row per session that logged cpu.csv (from 2026-10-26). Made by `tools/analysis/heat_tracker.py <session folder>`;
each session's chart is in `heat/`. States from the Pi's throttle flags at that moment: **throttling** = clock capped
or throttled now; **soft limit** = only the soft temperature limit now; **none** = no flag. Pictures a second = the
camera pictures the runner handled (perf.csv, of about 25). rho = Spearman rank correlation of temperature with
pictures a second (-1 to +1; near 0 = no link, or temperature barely varied).

| Session | Cooling | Temp median / max (C) | Min at 80 C+ | Time: none / soft limit / throttling | Pictures a second: none / soft / throttling (median) | Picture age 95% (s) | rho temp vs pictures |
|---|---|---|---|---|---|---|---|
| e02-20261026-095541 | none (bare Pi) | 84.2 / 86.2 | 68 | 4 / 80 / 17 % | 24.9 / 17.9 / 17.6 | 0.24 | -0.24 |
| e02-20261027-001136 | unknown | 80.8 / 85.2 | 11 | 63 / 37 / 0 % | 18.3 / 15.9 / - | 0.22 | -0.22 |
| e02-20261027-002947 | unknown | 84.2 / 86.2 | 30 | 0 / 85 / 15 % | - / 13.8 / 12.4 | 0.28 | -0.24 |
| 20261027-213425-doe | unknown | 74.0 / 79.4 | 0 | 100 / 0 / 0 % | 25.0 / - / - | 0.07 | 0.01 |
| 20261028-162951-doe | unknown | 74.5 / 78.9 | 0 | 100 / 0 / 0 % | 24.5 / - / - | 0.15 | -0.10 |
| 20261028-191750-doe | unknown | 70.6 / 75.5 | 0 | 100 / 0 / 0 % | 25.0 / - / - | 0.11 | 0.04 |
| 20261029-074342-doe | unknown | 79.4 / 83.3 | 19 | 97 / 3 / 0 % | 25.0 / 22.5 / - | 0.20 | -0.35 |
| 20261029-092216-doe | unknown | 74.0 / 77.4 | 0 | 100 / 0 / 0 % | 25.0 / - / - | 0.11 | -0.02 |
| 20261029-211053-doe | unknown | 80.8 / 83.3 | 40 | 88 / 12 / 0 % | 24.5 / 23.5 / - | 0.27 | -0.32 |
| 20261030-100153-doe | unknown | 81.3 / 84.2 | 167 | 81 / 19 / 0 % | 25.0 / 24.5 / - | 0.25 | -0.33 |
| 20261102-145816-doe | unknown | 70.1 / 77.9 | 0 | 100 / 0 / 0 % | 25.0 / - / - | 0.04 | 0.01 |
| 20261109-161714-visit-robots | school Pi: case cover on, no fan or heatsink | 84.2 / 86.2 | 7 | 2 / 77 / 21 % | 15.0 / 15.0 / 14.5 | 0.12 | -0.16 |
| 20261109-172014-visit-robots | school Pi: case cover on, no fan or heatsink | 83.8 / 85.2 | 7 | 18 / 79 / 2 % | 15.0 / 15.0 / 15.0 | 0.11 | -0.09 |
| 20261109-174313-visit-robots | school Pi: case cover on, no fan or heatsink | 84.2 / 86.2 | 7 | 5 / 81 / 14 % | 15.0 / 15.0 / 14.5 | 0.11 | -0.21 |
| 20261109-175636-visit-robots | school Pi: case cover on, no fan or heatsink | 84.2 / 86.2 | 8 | 0 / 85 / 15 % | - / 14.5 / 14.0 | 0.12 | -0.18 |
| 20261109-180738-visit-robots | school Pi: case cover on, no fan or heatsink | 84.7 / 86.2 | 8 | 0 / 76 / 24 % | - / 13.5 / 13.5 | 0.12 | -0.02 |
| 20261109-182111-visit-robots | school Pi: case cover on, no fan or heatsink | 84.7 / 86.2 | 9 | 2 / 70 / 28 % | 15.0 / 14.0 / 13.5 | 0.12 | -0.23 |
| 20261109-183445-visit-robots | school Pi: case cover on, no fan or heatsink | 84.7 / 86.2 | 8 | 0 / 74 / 26 % | - / 14.0 / 13.5 | 0.12 | 0.00 |
| 20261110-182629-mission | none, case cover on (school Pi) | 84.2 / 85.7 | 18 | 11 / 77 / 12 % | 10.5 / 10.0 / 9.0 | 0.15 | 0.44 |
| 20261110-185402-visit-robots | none, case cover on (school Pi) | 83.8 / 85.7 | 3 | 12 / 88 / 0 % | 0.0 / 9.5 / - | 1.27 | 0.49 |
| 20261110-190334-visit-robots | none, case cover off (school Pi) | 81.3 / 83.8 | 9 | 84 / 16 / 0 % | - / - / - | - | - |
| 20261110-191945-visit-robots | none, case cover off (school Pi) | 81.8 / 83.3 | 10 | 72 / 28 / 0 % | - / - / - | - | - |
| 20261113-084020-freeroam | none (bare Pi, no cover) | 79.4 / 81.8 | 30 | 100 / 0 / 0 % | 25.0 / 20.0 / - | 0.10 | -0.44 |
| 20261123-121029-visit-robots | none known (school Pi) | 80.8 / 82.8 | 2 | 83 / 17 / 0 % | 4.0 / 2.0 / - | - | -0.57 |
| 20261123-121948-visit-robots | none known (school Pi) | 82.8 / 84.2 | 8 | 17 / 83 / 0 % | 1.5 / 1.5 / - | - | -0.22 |
| 20261123-123706-visit-robots | none known (school Pi) | 82.8 / 84.2 | 6 | 13 / 87 / 0 % | 1.8 / 1.5 / - | - | -0.17 |
| 20261123-124742-visit-robots | none known (school Pi) | 82.8 / 84.2 | 9 | 4 / 96 / 0 % | 1.0 / 1.0 / - | - | -0.18 |
| 20261123-140510-visit-robots | none known (school Pi) | 81.8 / 84.2 | 11 | 74 / 26 / 0 % | 2.0 / 1.5 / - | - | -0.45 |
| 20261123-143351-visit-robots | none known (school Pi) | 82.3 / 84.2 | 24 | 26 / 74 / 0 % | 2.0 / 1.5 / - | - | -0.17 |
| 20261123-150835-visit-robots | none known (school Pi) | 81.3 / 83.3 | 2 | 70 / 30 / 0 % | 2.0 / 1.5 / - | - | -0.44 |
| 20261123-151925-visit-robots | none known (school Pi) | 82.8 / 83.8 | 8 | 24 / 76 / 0 % | 1.5 / 1.0 / - | - | -0.26 |
| 20261123-164906-visit-robots | none known (school Pi) | 82.8 / 84.7 | 9 | 18 / 82 / 0 % | 2.8 / 1.5 / - | - | -0.35 |
| 20261123-172934-visit-robots | none known (school Pi) | 82.8 / 84.7 | 7 | 17 / 83 / 0 % | 2.0 / 1.5 / - | - | -0.46 |
| 20261123-175440-visit-robots | none known (school Pi) | 82.8 / 84.7 | 15 | 15 / 85 / 0 % | 3.5 / 3.5 / - | - | -0.32 |
| 20261123-181338-visit-robots | none known (school Pi) | 83.3 / 84.7 | 3 | 0 / 100 / 0 % | - / 2.0 / - | - | -0.33 |
| 20261123-183558-visit-robots | none known (school Pi) | 82.3 / 84.2 | 13 | 37 / 63 / 0 % | 6.5 / 5.5 / - | - | -0.47 |
| 20261130-142446-visit-robots | none known (case cover on) | 82.3 / 83.8 | 12 | 40 / 60 / 0 % | 3.5 / 6.0 / - | - | 0.22 |
| 20261130-144150-visit-robots | none known (case cover on) | 82.8 / 84.7 | 14 | 7 / 93 / 0 % | 2.5 / 4.0 / - | - | 0.04 |
| 20261130-150448-visit-robots | none known (case cover on) | 82.8 / 84.7 | 16 | 6 / 94 / 0 % | 2.0 / 2.5 / - | - | -0.12 |
| 20261130-152427-visit-robots | none known (case cover on) | 82.8 / 84.7 | 30 | 25 / 75 / 0 % | 3.5 / 3.5 / - | - | -0.10 |
| 20261130-161312-visit-robots | none known (case cover on) | 82.8 / 84.7 | 16 | 9 / 91 / 0 % | 6.0 / 5.5 / - | - | -0.16 |
| 20261204-060211-freeroam | none (no cover) | 79.9 / 82.3 | 103 | 100 / 0 / 0 % | 25.0 / - / - | 0.09 | 0.28 |
| 20261204-191242-freeroam | none (no cover) | 78.9 / 81.3 | 10 | 100 / 0 / 0 % | 25.0 / - / - | 0.09 | -0.08 |
| 20261205-113832-freeroam | none (no cover) | 75.5 / 78.9 | 0 | 100 / 0 / 0 % | 20.0 / - / - | 13.74 | 0.20 |
| 20261205-134837-freeroam | none (no cover) | 78.9 / 81.3 | 7 | 100 / 0 / 0 % | 18.5 / - / - | 9.94 | 0.05 |
| 20261210-090937-freeroam | none (no cover) | 79.4 / 81.8 | 8 | 100 / 0 / 0 % | 16.5 / - / - | 10.71 | 0.04 |
| 20261210-131258-freeroam | none (bare Pi) | 76.9 / 79.9 | 0 | 100 / 0 / 0 % | 18.0 / - / - | 7.87 | -0.10 |
| 20261210-193619-freeroam | none (bare Pi, assumed as 13:12) | 79.4 / 81.8 | 10 | 100 / 0 / 0 % | 15.5 / - / - | 11.94 | -0.04 |
| 20261210-214834-freeroam | none (bare Pi, assumed as 13:12) | 79.4 / 82.3 | 70 | 100 / 0 / 0 % | 23.5 / - / - | 11.12 | 0.19 |
| 20261211-083107-freeroam | bare Pi | 77.4 / 80.3 | 0 | 100 / 0 / 0 % | 21.5 / - / - | 14.24 | -0.02 |
| 20261211-124014-freeroam | bare Pi | 76.4 / 79.4 | 0 | 100 / 0 / 0 % | 19.0 / - / - | 10.59 | -0.37 |
| 20261211-190551-freeroam | bare Pi | 76.9 / 79.9 | 0 | 100 / 0 / 0 % | 25.0 / - / - | 3.39 | -0.03 |
| 20261214-140334-freeroam | unknown | 77.4 / 79.9 | 0 | 100 / 0 / 0 % | 25.0 / - / - | 2.10 | 0.02 |

## Readings (newest first)
- **20261214-140334-freeroam (home free roam, 14:16-18:01, battery floor 15 % at 3.7 h, Right alone, cooling not
  recorded, Pi code e32 1d45c2b, firmware 2026-12-11e32, a bright afternoon room darkened by Nick):** 77.4 C median,
  79.9 C max, no minutes at 80 C or more, no throttle flag at the start, the end or in any monitor row; the 30-min
  medians crept from 75.5 C to 78.4 C, the same as 11 Dec 19:05 (76.9 / 79.9 C), so the daytime room did not warm
  the Pi noticeably with one robot.
  ![Pi temperature and camera speed, 14 Dec 14:03](heat/20261214-140334-freeroam.png)
  The Pi's temperature and the pictures the camera handled each second, over the run; data: the run's cpu.csv and
  perf.csv.
- **20261211-190551-freeroam (home free roam, 19:18-23:18, 4 h time cap, Right alone, bare Pi, Pi code e32 1d45c2b,
  firmware 2026-12-11e32):** 76.9 C median, 79.9 C max, no minutes at 80 C or more, no throttle flag at the start, the
  end or in any of the 7,245 monitor rows: heat held flat over four hours with one robot (the 30-min medians crept from
  75.5 C to 77.9 C), so the bare Pi copes with one robot for a full 4-hour run; three robots still need checking.
- **20261211-124014-freeroam (home free roam, 12:40-13:10, 30 min, Right alone, Left and Center off the board, bare Pi,
  Pi code e31c-2 a8dbd45, firmware 2026-12-10e29):** 76.4 C median, 79.4 C max, no minutes at 80 C or more, no throttle
  flag: the coolest free roam on the bare Pi so far, with one robot and a planner pass 95th percentile of about 0.05 s
  (e31b 0.14 s, e30 0.53 s). The camera handled a median 19.0 pictures a second; rho -0.37, a weak tendency for the
  picture rate to dip as the Pi warmed, over a narrow 3 C range.
  ![Pi temperature and camera speed, 2026-12-11 12:40](heat/20261211-124014-freeroam.png)
  The Pi's temperature and the pictures the camera handled each second over the run; data: the run's cpu.csv and perf.csv.
- **20261211-083107-freeroam (home free roam, 08:36-08:58, 22 min, Left and Right roaming, Center parked, bare Pi,
  Pi code e31b 8f8aecf, robots on firmware 2026-12-10e29; the Pi was rebooted at about 08:24 after losing both USB
  cameras at 04:17):** 77.4 C median, 80.3 C max, no minutes at 80 C or more, no throttle flag (the reboot cleared the
  soft-limit flag the Pi had set overnight). Cooler and lighter than the e30 evening run (79.4 / 81.8 C): two robots
  instead of three, and the planner's pass 95th percentile was about 0.14 s (e30 about 0.53 s). The camera handled a
  median 21.5 pictures a second; rho -0.02, so heat and picture rate did not move together here.
  ![Pi temperature and camera speed, 2026-12-11 08:31](heat/20261211-083107-freeroam.png)
  The Pi's temperature and the pictures the camera handled each second over the run; data: the run's cpu.csv and perf.csv.
- **20261210-214834-freeroam (home free roam, battery-out run, 21:53-05:10, three robots until 01:10, home Pi with no
  cover assumed as at 13:12, Pi code e30 b336423, robots on firmware 2026-12-10e29):** 79.4 C median, 82.3 C max, 70
  minutes at 80 C or more (over 7 h), never throttled. Heat did not wear the run down: the planner's pass (95th
  percentile 0.44-0.77 s per half hour) and accuracy held level while the temperature crept from 77 to 80 C. The
  cameras stopped at 04:17 because the recorder process ended (not heat: 79 C at that moment, no throttle flag).
  Report: delivered as text by the battery-out analysis (scripts in `home-2026-12-10-e30-battery/`).
  ![Pi temperature and camera speed, 10-11 Dec battery-out run](heat/20261210-214834-freeroam.png)
  The Pi's temperature and the pictures the frame saver handled each second over the run; data: the session's cpu.csv
  and perf.csv.
- **20261210-193619-freeroam (home free roam, 19:41-20:26, 45 min, three robots, home Pi with no cover assumed as at
  13:12, Pi code e30 b336423, robots on firmware 2026-12-10e29):** 79.4 C median, 81.8 C max, 10 minutes at 80 C or
  more, never throttled. Heat didn't decide this run: the planner's pass stayed short (time-weighted median about
  0.10 s, 95 % about 1.0 s) with cores 0 and 1 near 100 %, and the Pi ran 2.5 C warmer than the 20-minute afternoon
  run, as long runs did before (the 63-minute morning run read the same 79.4 / 81.8 C).
  ![Pi temperature and camera speed, 2026-12-10 19:36](heat/20261210-193619-freeroam.png)
  The Pi's temperature and the pictures the camera handled each second over the run; data: the run's cpu.csv and perf.csv.
- **20261210-131258-freeroam (home free roam, 13:15-13:35, 20 min, three robots, home Pi with no cover, Pi code e29
  a5764c8, robots on firmware 2026-12-09e28):** 76.9 C median, 79.9 C max, no minutes at 80 C, never throttled (cooling
  unknown, logged as the default). Heat did not decide this run either: the planner's and recorder's cores were at
  100 % throughout, but the planner's pass fell from e28's median 5.9 s to about 0.4 s (time-weighted), and the Pi ran
  about 2.5 C cooler than the e28 run of the same morning.
  ![Pi temperature and camera speed, 2026-12-10 13:12](heat/20261210-131258-freeroam.png)
  The Pi's temperature and the pictures the camera handled each second over the run; data: the run's cpu.csv and perf.csv.
- **20261210-090937-freeroam (home free roam, 09:15-10:18, 63 min, three robots, home Pi with no cover, Pi code e28
  34424cc, robots on firmware 2026-12-09e28):** 79.4 C median, 81.8 C max, 8 minutes at 80 C or more, never throttled.
  Heat did not decide this run: the planner's core was at 100 % from start to end and its pass took a median 5.9 s,
  which is CPU work, not heat (docs/results/home-2026-12-10-e28/report.md).
  ![Pi temperature and camera speed, 2026-12-10](heat/20261210-090937-freeroam.png)
  The Pi's temperature and the pictures the camera handled each second over the run; data: the session's cpu.csv and
  perf.csv.
- **20261205-134837-freeroam (home free roam, 13:54-17:54, 4 h, three robots, home Pi with no cover, Pi code e26d
  34528d0, robots on firmware 2026-12-04e25):** 78.9 C median, 81.3 C max, 7 minutes at 80 C or more, never throttled:
  the same heat as the 4 Dec night (78.9 / 81.3 C). Heat did not decide this run: the planner's pass followed how many
  robots were roaming (about 0.05 s with none, 0.1 s with one, 2.3 s with two, 3.4 s with three; pi_monitor.csv) at
  the same temperature. "Pictures a second" (18.5) and "picture age" (9.9 s) are again the frame saver on core 0, not
  tracking (bridge lag median 0.06 s). Report: delivered as text by the analysis of 5 Dec (scripts in
  `home-2026-12-05-4h/`).
  ![Pi temperature and camera speed, 5 Dec 4 h](heat/20261205-134837-freeroam.png)
  The Pi's temperature and the pictures the frame saver handled each second over the session; data: the session's
  cpu.csv and perf.csv.
- **20261205-113832-freeroam (home free roam, 11:42-12:02, 20 min, two robots roaming (Center kept out), home Pi
  with no cover, Pi code e26 3f31a52, robots on firmware 2026-12-04e25):** 75.5 C median, 78.9 C max, never at 80 C,
  never throttled: the coolest home roam so far, in a shorter run with two robots. Heat did not decide it. The two
  columns that look bad are not heat: "pictures a second" (20) and "picture age" (13.7 s) come from perf.csv, which on
  e26 is written by the frame-saving process on core 0 (busy 100 % with the recorder); it took the pictures up to 18 s
  late. The tracking itself was not late (the bridge's own lag median 0.06 s, pi_monitor.csv). Report:
  `home-2026-12-05-e26/report.md`, section 6.
  ![Pi temperature and camera speed, 5 Dec e26](heat/20261205-113832-freeroam.png)
  The Pi's temperature and the pictures the frame saver handled each second over the session; data: the session's
  cpu.csv and perf.csv.
- **20261204-191242-freeroam (home free roam, 19:18-23:18, 4 h, three robots, home Pi with no cover, Pi code e25
  de7c1bf, robots on firmware 2026-11-05d):** 78.9 C median, 81.3 C max, 10 minutes at 80 C or more (the morning run:
  79.9 / 82.3 C, 103 minutes); never throttled, no soft-limit reading, 25 pictures a second throughout. Slightly cooler
  than the morning, yet the planner's pass was slower (2.46 s median of its 2-second readings against 1.34 s): heat did
  not decide this run either. Report: `home-2026-12-04-night/report.md`, section 7.
  ![Pi temperature and camera speed, 4 Dec night](heat/20261204-191242-freeroam.png)
  The Pi's temperature and the pictures the camera handled each second over the session; data: the session's cpu.csv
  and perf.csv.
- **20261204-060211-freeroam (home free roam, 06:07-10:07, 4 h, three robots, home Pi with no cover, Pi code 670e2ef,
  robots on firmware 2026-11-05d):** 79.9 C median, 82.3 C max, 103 minutes at 80 C or more; the soft temperature limit
  was active in 3 of 6,987 readings and the clock was never throttled, and the camera pictures handled stayed at 25 a
  second. Almost the same heat as the 13 Nov run on this Pi (79.4 / 81.8 C), with more time at 80 C+ (103 against 30
  minutes). Heat did not decide this run: the planner's pass took 1.3 s (median of its 2-second readings) against a
  0.05 s aim at every temperature. Report: `home-2026-12-04/report.md`, section 7.
  ![Pi temperature and camera speed, 4 Dec](heat/20261204-060211-freeroam.png)
  The Pi's temperature and the pictures the camera handled each second over the session; data: the session's cpu.csv
  and perf.csv.
- **20261130 school Visit points, 5 sessions 14:24-16:30 (school Pi, cooling none known, case cover on; the same code
  as 23 Nov, e23c; one robot in every run):** 82.3-82.8 C median in every session (max 84.7), under the soft temperature
  limit 60-94 % of the time and never throttling: the same as 23 Nov from its second run on. With one robot the tag
  bridge read camera 1 2.9-5.3 times a second and camera 2 6.8-8.7 (23 Nov with one robot: 3.4-4.9 and 6.7-8.6; with
  two: 1.2-1.7 and 2.6-4.5), at the same temperature, so the picture rate again followed the number of robots and not
  the heat. Report: `school-2026-11-30/report.md`, section 2.5.
- **20261123 school Visit points, 13 sessions 12:10-18:51 (school Pi, cooling none known; e23c):** 80.8-83.3 C median
  in every session (max 84.7), under the soft temperature limit 17-100 % of the time and never throttling. The first run
  of the day was the coolest (80.8 C, 17 % soft limit); from the second run on it sat at 82-83 C. Heat did not decide
  these runs: the pictures the tag bridge read each second followed the number of robots (camera 1: 1.2-1.7 a second
  with two robots, 3.4-4.9 with one, at the same 82-83 C), and core 0 was at 100 % for the recorder in every session
  whether the cameras were set to 15 or to 10 pictures a second. The clock's median was 1726 MHz against 1800, about 4 %
  slow. A fan would win back that 4 % and the flags; it would not free core 0 (docs/results/school-2026-11-23/report.md,
  section 2.6).
  ![Pi temperature and camera speed, 23 Nov 14:33, the longest session](heat/20261123-143351-visit-robots.png)
  The Pi's temperature and the pictures the tag bridge read each second over the 22-minute two-robot run; data: the
  session's cpu.csv and bridge/detect_times.csv.
- **20261113-084020-freeroam (home free roam on e21, 08:45-12:45, 4 h, three robots, home Pi bare, no cover):** 79.4 C
  median (max 81.8), never throttled, no time under the soft limit flagged. Heat did not limit this run; work did: all
  four cores were busy (median 99 / 98 / 88 / 86 %) and the planner's slowest passes took 0.1-10 s against its 0.05 s
  aim (docs/results/home-2026-11-13/report.md). A fan would not have helped here; e22's paced planning is the fix to test.
  ![Pi temperature and camera speed, 13 Nov](heat/20261113-084020-freeroam.png)
  The Pi's temperature and the pictures the camera handled each second, over the run; data: the run's cpu.csv and
  perf.csv.
- **20261110-182629, 185402 (cover on) and 190334, 191945 (cover off), the school Pi's evening missions, one robot
  (added 11 Nov by e16; the tracker now reads runs that have cpu.csv but no perf.csv):** cover on, it was throttled
  (clock capped now) 12 % of the 18:26 run and sat at the soft limit 77 %, median 84.2 C; cover off, 0 % throttled and
  72 % with no flag, median 81.8 C. The runs with frame saving on (18:26, 18:54) also had the recorder stall (0 % CPU
  for 2-14 s) 45 and 6 times. Two kinds of low clock: the kernel's own clock (freq_mhz) fell to 600-900 MHz only during
  those stalls, all cores idle; the firmware's real clock (arm_mhz) sat at 600 MHz with "throttled now" (0xe0006) in the
  18:26 run at 84-86 C, which is heat (e16 report). 19:03 / 19:19 had no perf.csv (frame saving off): pictures a second shown as "-".
- **20261109-161714 ... 183445 (Jay-Sun's 7 school Visit-points tours, 16:17-18:43, one robot, school Pi with its case
  cover on, no fan or heatsink):** the Pi ran hot the whole time: median 83.8-84.7 C, peak 86.2 C, every minute of every
  tour at 80 C or over. It sat at the firmware's soft temperature limit 70-85 % of the time and was throttled (clock
  capped) 2-28 % of the time, more in the later tours (21-28 % from 18:07 on, against 2 % in the first tour). The
  camera still handled 13.5-15 pictures a second and picture age stayed about 0.12 s (95 %), so the tours were not
  harmed; the correlation between temperature and pictures a second is weak (rho -0.23 to 0.00). Claude's reading: the
  school Pi has no thermal headroom left; a heavier load (3 robots, the detector, two cameras) would likely throttle
  harder. Next: a heatsink and small fan (or the cover off) at school, and compare with the same tour.
- **20261105-155001-freeroam (home free roam, 15:54-19:54, 4 h, three robots, cooling unknown):** not in the table:
  the free roam does not log cpu.csv, so `heat_tracker.py` stops with "no cpu.csv" and there is no temperature to
  read. perf.csv alone: the camera handled 25.0 pictures a second (median) throughout, picture age 0.02 s, with 5-minute
  delay spikes at each new video file (results/freeroam-2026-11-05-4h-analysis.md). Next: add the cpu logger to the free
  roam runner.
- **20261102-145816-doe (low-battery DOE loop in keep-going mode, 14:58-15:56, 58 min, afternoon, three robots,
  cooling not in the logs):** the coolest DOE loop in this tracker by median: 73 C on average while robots drove (top 77.9 C),
  then down to 61-62 C after 15:35, when every robot was silent and the loop only held them (median 70.1 C, 0 minutes
  at 80 C, no soft limit or throttling). The camera handled 25.0 pictures a second throughout (rho 0.01: no link).
  The drop is the loop's own work stopping (its CPU from 68 % to 5 % of a core), not a change of cooling. The loop was
  stopped by Ctrl+C at 15:56 (build-reports/e02-nov02-low-battery-doe.md), not from heat.
  ![Pi temperature and camera speed, DOE loop 2 Nov 14:58](heat/20261102-145816-doe.png)
  The Pi's temperature and the pictures the camera handled each second, over the session; data: the session's cpu.csv
  and perf.csv.
- **20261030-100153-doe (DOE loop in keep-going mode, 10:01-14:01, the full 4 h, daytime, cooling not in the logs):**
  the hottest and longest DOE loop so far: 80 C within 3 minutes, then 77-84 C for four hours (median 81.3 C, 167
  minutes at 80 C or more), under the soft temperature limit 19 % of the time, never throttling. Under the soft limit
  the camera handled a median 24.5 pictures a second against 25.0 without it (rho -0.33: the hotter, the slightly
  slower, the same pattern as the 07:43 and 21:10 loops). Yesterday's 09:22 daytime loop on the same Pi ran 7 C cooler;
  what cooling it had is not in the logs (open question 62). The loop ended at its 4 h time cap
  (build-reports/e02-oct30-daytime-doe.md), not from heat. The tracker's default cooling label "none (bare Pi)" was
  changed to "unknown" because nobody recorded it.
  ![Pi temperature and camera speed, DOE loop 30 Oct 10:01](heat/20261030-100153-doe.png)
  The Pi's temperature and the pictures the camera handled each second, over the session; data: the session's cpu.csv
  and perf.csv.
- **20261029-211053-doe (DOE loop in keep-going mode, 21:10-22:16, 65 min, night under the room lamp, cooling not in
  the logs):** the hottest DOE loop so far by median: it reached 80 C within 4 minutes and stayed at 78-83 C for the
  rest (median 80.8 C, 40 minutes at 80 C or more), under the soft temperature limit 12 % of the time, never
  throttling. Under the soft limit the camera handled a median 23.5 pictures a second against 24.5 without it (rho
  -0.32: the hotter, the slightly slower), the same pattern as the 07:43 loop. The 09:22 loop on the same Pi ran 7 C
  cooler; the logs do not say what cooling the Pi had or how warm the room was (open question 62). The loop ended at 22:16 because all three robots were parked by crawls
  (build-reports/e02-oct30-overnight.md), not from heat.
  ![Pi temperature and camera speed, DOE loop 29 Oct 21:10](heat/20261029-211053-doe.png)
  The Pi's temperature and the pictures the camera handled each second, over the session; data: the session's cpu.csv
  and perf.csv.
- **20261029-092216-doe (DOE loop in keep-going mode, 09:22-12:23, 3 h, daytime, cooling not in the logs):** median
  74.0 C, top 77.4 C, no soft limit or throttling in 3 hours, and the camera handled a median 25.0 pictures a second
  throughout (rho -0.02: no link). Cooler than the same morning's loop by 5 C with more driving (Left 121 drives).
  The loop ended because no robot had room for a drive (build-reports/e02-oct29-daytime-sessions.md), not from heat.
  ![Pi temperature and camera speed, DOE loop 29 Oct 09:22](heat/20261029-092216-doe.png)
  The Pi's temperature and the pictures the camera handled each second, over the session; data: the session's cpu.csv
  and perf.csv.
- **20261029-074342-doe (DOE loop in keep-going mode, 07:43-08:44, 1 h, morning sun, cooling not in the logs):** the
  hottest DOE loop so far: it climbed from 61 C to 80 C in 20 minutes and sat at 79-83 C after minute 40 (median 79.4 C,
  19 minutes at 80 C or more), under the soft temperature limit 3 % of the time, never throttling. Under the soft
  limit the camera handled a median 22.5 pictures a second against 25.0 without it (rho -0.35: the hotter, the
  slightly slower). The 09:22 loop on the same Pi ran 5 C cooler; whether the morning sun was on the Pi is not in the
  logs (question in the report).
  ![Pi temperature and camera speed, DOE loop 29 Oct 07:43](heat/20261029-074342-doe.png)
  The Pi's temperature and the pictures the camera handled each second, over the session; data: the session's cpu.csv
  and perf.csv.
- **20261028-191750-doe (DOE loop in keep-going mode, 27 min, 19:17-19:44, cooling not in the logs):** median 70.6 C,
  top 75.5 C, full clock the whole run, no soft limit or throttling; the coolest DOE loop so far (27 Oct 74 C, 28 Oct
  16:29 74.5 C), at night with the room lamp on. The camera handled a median 25.0 pictures a second. The loop ended at
  19:44 because all three robots were set aside (Left and Center for standing near an edge, Right "lost" during a
  crawl; build-reports/e02-oct28-keep-going-run.md), not from heat. The cooling column says "unknown": the tracker's
  default label is "none (bare Pi)", changed here because nobody recorded it.
  ![Pi temperature and camera speed, DOE loop 28 Oct 19:17](heat/20261028-191750-doe.png)
  The Pi's temperature and the pictures the camera handled each second, over the session; data: the session's cpu.csv
  and perf.csv.
- **20261028-162951-doe (DOE loop, 12 min, cooling not in the logs):** median 74.5 C, top 78.9 C, full clock, no soft
  limit or throttling; the same as the 27 Oct loop. Too short to say more: the loop ended at 16:42 because every robot
  was set aside (the overhead camera saw the robots' bodies in only 3 of 29 checks), not from heat.
  ![Pi temperature and camera speed, DOE loop 28 Oct](heat/20261028-162951-doe.png)
  The Pi's temperature and the pictures the camera handled each second, over the session; data: the session's cpu.csv
  and perf.csv.
- **20261027-213425-doe (DOE loop, 29 min, cooling not in the logs):** the Pi warmed from 44 C to a median 74 C (top 79 C) at the full
  1800 MHz clock the whole run, never under the soft limit or throttling (the logged "soft limit has happened" flag is
  left over from earlier since boot). Cooler than the 26-27 Oct sessions (80-86 C), with the tracking now split into a
  process per camera. The session ended at 22:03 because the Pi's card was full, not from heat.
  ![Pi temperature and camera speed, DOE loop](heat/20261027-213425-doe.png)
  The Pi's temperature and the pictures the camera handled each second, over the session; data: the session's cpu.csv
  and perf.csv.
- **e02-20261027-001136 (E1) and e02-20261027-002947 (E2), cooling not in the logs:** E1 started
  cooler (median 80.8 C, no flag 63 % of the time); E2 followed straight on and sat at 84-86 C, under the soft limit 85 %
  of the time and throttling 15 %. These are the first sessions that log the Pi's real clock (`arm_mhz`), and it
  settles what 09:55 could not: **heat did slow the camera here.** With the same work (one robot followed, the others
  parked), the clock fell from 1800 MHz to 1531-1630 under the soft limit and to 600 MHz when throttling, and the tracker's
  median time a picture rose with it, 54 → 62 → 70 → 76 ms (build-reports/e02-oct27-session-edges.md, section 5). A fan
  or heatsink is now worth fitting before long sessions.
  ![Pi temperature and camera speed, E1](heat/e02-20261027-001136.png)
  ![Pi temperature and camera speed, E2](heat/e02-20261027-002947.png)
  The Pi's temperature (orange, red dots where it was throttling) and the pictures the camera handled each second
  (green), over each stage; data: the stages' cpu.csv and perf.csv.
- **e02-20261026-095541 (bare Pi, no fan):** the Pi reached 83 C within 5 minutes and stayed at 83-86 C for the rest
  of the 70 minutes, under the soft temperature limit 80% of the time and actually throttling 17%. The camera handled
  a median 24.9 pictures a second in the few minutes with no flag, against 17.6-17.9 with one. But the temperature
  barely varied after minute 5, so this session cannot separate heat from workload (rho -0.24): the big steps in
  picture rate line up with what the runner was doing (e.g. 25 a second at minutes 42-52, while it waited on a
  question), not with temperature. The comparison that settles it: the same session plan with a fan or heatsink case
  on the Pi (the "Cooling" column).
  Update from the session analysis (build-reports/e02-oct26-session-0955.md): the tracker's time per picture was the
  same hot or cool (26-29 ms with nothing to track, about 54 ms watching parked robots, about 73 ms following one
  as well), so in this session the picture rate was set by the tracker's workload on one core, not by heat. Heat
  is still worth a fan: 86 C is close to the Pi's 85 C hard limit.
  ![Pi temperature and camera speed, 2026-10-26](heat/e02-20261026-095541.png)
  The Pi's temperature (orange, red dots where it was throttling) and the pictures the camera handled each second
  (green), over the session; data: the session's cpu.csv and perf.csv.
