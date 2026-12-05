# e25 acceptance: the simulator cases, before and after

Source: `tools/fleet/e25_cases.py` on the home hard simulator (the measured home profile), the same simulator files for both codes. Each cell is all seeds of the cases in its row. Stages are the share of robot-time (all three robots), classed as in the 4 Dec stages chart. \"Recovered\" is the median time to the case's pass event (level again / named) over the seeds that got there, with how many did.

| Case | Code | Pass | driving | self-rescue | held | idle | turning | falls | hangs (s hung, mean) | contacts | ambiguity (s, mean) | recovered (s, median; n) | poses SET onto another body; believed pose on another body (samples of 0.5 s) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| tip nose-out | before (66813d8) | **12 / 12** | 67 % | 6 % | 3 % | 9 % | 10 % | 0 | 12 (0) | 0 | 0 | 0.6; 12 of 12 | not recorded; 0 |
| tip nose-out | firmware 2026-11-05d (home now) | **12 / 12** | 70 % | 6 % | 3 % | 7 % | 9 % | 0 | 12 (0) | 0 | 0 | 0.6; 12 of 12 | 0; 0 |
| tip nose-out | firmware 2026-12-04e25 (after the flash) | **4 / 4** | 80 % | 2 % | 1 % | 6 % | 7 % | 0 | 4 (0) | 0 | 0 | 0.6; 4 of 4 | 0; 0 |
| tip tail-out | before (66813d8) | **4 / 12** | 53 % | 27 % | 2 % | 7 % | 6 % | 0 | 12 (121) | 0 | 0 | 1.1; 4 of 12 | not recorded; 0 |
| tip tail-out | firmware 2026-11-05d (home now) | **12 / 12** | 67 % | 9 % | 3 % | 7 % | 9 % | 0 | 12 (1) | 0 | 0 | 1.1; 12 of 12 | 0; 0 |
| tip tail-out | firmware 2026-12-04e25 (after the flash) | **4 / 4** | 77 % | 2 % | 2 % | 7 % | 8 % | 0 | 5 (1) | 0 | 0 | 0.6; 4 of 4 | 0; 0 |
| tip corner-out | before (66813d8) | **7 / 12** | 63 % | 12 % | 3 % | 9 % | 9 % | 0 | 12 (57) | 0 | 0 | 2.1; 10 of 12 | not recorded; 0 |
| tip corner-out | firmware 2026-11-05d (home now) | **12 / 12** | 70 % | 3 % | 3 % | 9 % | 10 % | 0 | 12 (3) | 0 | 0 | 2.7; 12 of 12 | 0; 0 |
| tip corner-out | firmware 2026-12-04e25 (after the flash) | **4 / 4** | 76 % | 5 % | 1 % | 6 % | 7 % | 0 | 15 (8) | 0 | 0 | 2.7; 4 of 4 | 0; 0 |
| two touching lost robots | before (66813d8) | **0 / 4** | 10 % | 76 % | 7 % | 2 % | 3 % | 0 | 0 (0) | 0 | 147 | never; 0 of 4 | 0; 0 |
| two touching lost robots | firmware 2026-11-05d (home now) | **4 / 4** | 67 % | 9 % | 4 % | 7 % | 11 % | 0 | 0 (0) | 0 | 7 | 21.7; 4 of 4 | 0; 0 |
| two touching lost robots | firmware 2026-12-04e25 (after the flash) | **4 / 4** | 77 % | 2 % | 2 % | 7 % | 9 % | 0 | 0 (0) | 0 | 1 | 14.3; 4 of 4 | 0; 0 |
| the 06:44 hand move | before (66813d8) | **1 / 4** | 26 % | 56 % | 3 % | 3 % | 9 % | 0 | 0 (0) | 0 | 128 | 33.4; 1 of 4 | 0; 0 |
| the 06:44 hand move | firmware 2026-11-05d (home now) | **4 / 4** | 60 % | 14 % | 3 % | 10 % | 10 % | 0 | 1 (1) | 0 | 8 | 27.4; 4 of 4 | 0; 0 |
| the 06:44 hand move | firmware 2026-12-04e25 (after the flash) | **4 / 4** | 77 % | 4 % | 3 % | 7 % | 8 % | 0 | 1 (1) | 0 | 3 | 13.9; 4 of 4 | 0; 3 |
| a robot carried | before (66813d8) | **3 / 4** | 58 % | 15 % | 3 % | 8 % | 13 % | 0 | 0 (0) | 0 | 3 | 17.9; 3 of 4 | 0; 0 |
| a robot carried | firmware 2026-11-05d (home now) | **4 / 4** | 68 % | 6 % | 3 % | 8 % | 11 % | 0 | 0 (0) | 0 | 0 | 22.9; 4 of 4 | 0; 0 |
| a robot carried | firmware 2026-12-04e25 (after the flash) | **4 / 4** | 77 % | 3 % | 3 % | 7 % | 8 % | 0 | 0 (0) | 1 | 0 | 16.3; 4 of 4 | 0; 0 |
| a robot slid | before (66813d8) | **2 / 4** | 52 % | 26 % | 4 % | 7 % | 8 % | 0 | 0 (0) | 0 | 0 | 14.6; 2 of 4 | 0; 0 |
| a robot slid | firmware 2026-11-05d (home now) | **4 / 4** | 64 % | 8 % | 6 % | 9 % | 11 % | 0 | 0 (0) | 0 | 0 | 35.2; 4 of 4 | 0; 0 |
| a robot slid | firmware 2026-12-04e25 (after the flash) | **4 / 4** | 79 % | 2 % | 3 % | 7 % | 7 % | 0 | 0 (0) | 0 | 0 | 21.8; 4 of 4 | 0; 0 |
| the no-room corner | before (66813d8) | **4 / 4** | 44 % | 38 % | 4 % | 6 % | 6 % | 0 | 0 (0) | 0 | 6 | - | not recorded; 0 |
| the no-room corner | firmware 2026-11-05d (home now) | **4 / 4** | 69 % | 3 % | 4 % | 9 % | 11 % | 0 | 0 (0) | 0 | 3 | - | 0; 0 |
| the slow Pi | before (66813d8) | **1 / 4** (moves cut 28.1 %) | 17 % | 51 % | 9 % | 10 % | 7 % | 0 | 0 (0) | 0 | 0 | - | not recorded; 0 |
| the slow Pi | firmware 2026-11-05d (home now) | **3 / 4** (moves cut 2.2 %) | 70 % | 12 % | 2 % | 9 % | 2 % | 0 | 0 (0) | 10 | 0 | - | 0; 0 |
| a robot unseen for an hour | before (66813d8) | **1 / 4** | 4 % | 73 % | 15 % | 1 % | 4 % | 0 | 0 (0) | 1 | 138 | - | 1; 1267 |
| a robot unseen for an hour | firmware 2026-11-05d (home now) | **0 / 4** | 2 % | 82 % | 8 % | 1 % | 3 % | 0 | 6 (635) | 0 | 358 | - | 0; 0 |

Totals: before (66813d8), firmware 2026-11-05d: 35 of 64 runs pass; e25, firmware 2026-11-05d (home now): 59 of 64 runs pass; e25, firmware 2026-12-04e25 (after the flash): 28 of 28 runs pass.
