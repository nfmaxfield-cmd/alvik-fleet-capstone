# e26 plan: tracking and path planning rebuilt for smooth, continuous motion (Nick, 4 Dec 2026)

Chain, run automatically one after another (Nick 4 Dec 21:39: "Schedule your rewrite and use your recommendation. Just remember the goal."):

1. e25b: fixes from the e25 audit (running 4 Dec night).
2. Tracking audit (report only). Waits for, and uses, the analysis of the 4 Dec overnight run on e25 Pi code with old firmware
   (docs/results/home-2026-12-04-night/): its hangs (Right hung over an edge at about 21:30 and was lifted by Nick) and holds
   are real evidence for both audits and for e26.
3. Path-planning audit (report only), using the tracking audit's numbers.
4. e26: build the audits' recommended designs (no waiting for Nick's review), then an independent audit and its fixes.
5. Nick updates both Pis and flashes the robots once after the e26 audit.

## The goal (keep it in view)

Plug and play: drop robots on an unknown table, point cameras at it, click four corners, and the fleet calibrates itself and keeps
track of every robot continuously and accurately, driving smoothly at the fastest speed its accuracy allows, with robots never in
the same place at the same time and never stopping without a real, measured reason.

## Nick's decisions for this chain

- Tracking (4 Dec 20:02, 20:07): once a robot is located and calibrated it must stay tracked. Targets: never swapped with another
  robot; position known to half its body width 99 % of the time; found again within seconds after a dropout. Reduce stoppage as
  much as possible: when the camera drops a robot and the calibrated wheel and gyro tracking can be trusted (measured drift), the
  robot keeps moving along as normal on that tracking, assuming the camera picks it up again soon. No stop or slow-down for a
  dropout shorter than the measured safe blind distance; a re-found robot gets a smooth correction, never a hold.
- Planning (4 Dec 19:55): plan paths ahead so robots move continuously, at full speed, without their paths ever meeting.
  Scope both home free roam and school Visit points; paths may cross on the board but never with both robots there at once;
  "full speed" = the fastest the accuracy allows, set by a DOE; the Pi first, a laptop measured as an option.
- Firmware changes are allowed in e26 if they help (one more flash after the e26 audit; old firmware keeps working).
- When smoothness and edge margin conflict at the raised school table: smooth within measured safety, a larger margin at school
  than at home (a fall there is real); slow down only where the measured risk is.
- One build, every replaced behaviour behind a switch (standing rule).
- Standing rules in CLAUDE.md all apply (never still, never give up, observe then trust, derived thresholds, RFID off for Jay-Sun).
