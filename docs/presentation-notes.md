# Presentation notes and open questions (running; for the scripts in December)

Two presentations (Nick, 2026-10-21):
- Live: a condensed E02-style session (calibrates itself) with a visual model training live; two
  screens possible. Headline: it calibrates itself, and accurate labelling and tracking need minimal
  user interaction.
- Recorded demo: a script for Nick with captions that add to his words or stand alone.

Notes so far
- Strongest proof points to date: draft labels from robot logs land within ~1 cm of hand labels when
  re-aligned regularly (synthetic: 0.6 cm; real roam1 leave-one-out: 1.1-1.2 cm); labelling 94 frames
  on roam1; the investigate feature (Q) "needs to be featured" (Nick).
- Real E02 numbers go here after tonight's session (uncalibrated vs self-calibrated end error, SD).

Open questions
- Which E02 numbers become the headline slide (end error mean and SD per condition?).
- Length of each part within ~10 minutes; who operates during the live one.
- Backup if the live link fails: replay mode of a recorded session.

## Visuals to use (Nick, 4 Dec 2026)

- The "stages" chart: what each robot was doing over a whole run (one colour band per robot: driving, turning, self-rescue, held, idle), with the planner's timing underneath. Example: `docs/results/home-2026-12-04/stages.png` (script `stages_chart.py` in the same folder; the 13 Nov version is `docs/results/home-2026-11-13/stages.png`). Use it in the final report and the final presentation, ideally as a before/after pair once the next build is run.
