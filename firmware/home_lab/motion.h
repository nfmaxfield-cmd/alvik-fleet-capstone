// Shared robot helpers: heading, turns, line following, safety.
#pragma once

#include "Arduino_Alvik.h"
#include "params.h"
#include "net.h"
#include "rawlog.h"
#include "edge.h"
#include "power.h"

extern Arduino_Alvik alvik;

// Defined in home_lab.ino. Returns true if the command means "stop now".
bool handleCommand(const String& cmd, bool running);

// ---------- abort / safety ----------

String gAbortReason = "";
String gFail = "";   // why a run failed without being stopped (a timeout, a failed check); shown in RUNEND

// Survey and follow only (both off otherwise, so the other experiments behave as before):
// gTickHook runs on every shouldAbort() call (the own-pose tracker rides along like the RAW log);
// gFrontLimitCm >= 0 replaces safe_front_cm for the current step (0 = no front check);
// gFrontSoft: a front trip ends only the current step (gStepStop = "obstacle"), not the run;
// gStepStop: why the current step must stop (obstacle, halted); the run goes on.
void (*gTickHook)() = nullptr;
float gFrontLimitCm = -1;
bool gFrontSoft = false;
int gTiltDrive = 0;         // (2026-12-04e25) a straight drive is running: +1 forward, -1 backward, 0 none (a turn, a
                            // curve): while it is tilted the tilt stops that drive unless tilt::driveAllowed() says it
                            // is the drive away from its low end (shouldAbort below)
float gTiltEscDriven = 0;   // (2026-12-09e28) how far the running straight drive has travelled (its own pose), for the
                            // tilt escape's cap past the edge guard (tilt::escapeEdge); 0 between drives
bool gTiltEscSaid = false;  // (2026-12-09e28) the escape's M line said once per drive
bool gTiltBackOK = false;   // (2026-11-05d) a reverse drive is running: a tilt does not stop it (backing off the
                            // edge it hangs on is the way out; forward driving and turning stay stopped)
bool gEdgeSoft = false;   // follow: an edge-guard trip ends only the current step (gStepStop = "edge"), not the
                          // run: the robot holds and the laptop maps the edge and replans (run_plan.py)
String gStepStop = "";
bool gFrontPath = false;  // straight drives: check all five zones inside the robot's path, not just the centre
float gFrontEndBase = -1; // follow drives (>= 0): gFrontLimitCm = min(this, distance left in the step + front_end_cm)
float gFrontTripCm = 0;   // the reading that tripped it
unsigned long gFrontLowSince = 0;   // soft mode: when the reading first went below the limit (0 = it isn't)
int gFrontLowN = 0;                 // soft mode with obs_n: new sensor readings in a row below the limit
float gFrontPrev[5] = {-1, -1, -1, -1, -1};   // the last five zone readings seen (a change = a new sensor reading)

// Nearest thing ahead INSIDE the robot's own path: each of the five front
// zones' reading taken at the zone's direction (ZONE_DEG, an assumption to be
// checked: the 60 deg view split in five), kept if it falls within
// path_half_cm of the robot's centre line; returns its distance straight
// ahead of the sensor (0 = nothing in the path). Something the robot's side
// would clip is only in view while it is still several cm ahead (at 4.5 cm to
// the side it leaves the 30 deg half-view below about 8 cm), so the limit for
// this check must look further ahead than the centre-only safe_front_cm.
float frontInPath() {
  static const float ZONE_DEG[5] = {22.0f, 11.0f, 0.0f, -11.0f, -22.0f};
  float d[5];
  alvik.get_distance(d[0], d[1], d[2], d[3], d[4]);
  float half = P("path_half_cm"), best = 0;
  for (int k = 0; k < 5; k++) {
    if (d[k] <= 0) continue;
    float a = ZONE_DEG[k] * 0.017453293f;
    float lat = d[k] * sinf(a), fwd = d[k] * cosf(a);
    if (fabsf(lat) <= half && (best == 0 || fwd < best)) best = fwd;
  }
  return best;
}

// TILT (firmware 2026-10-26a; 2026-10-25 21:45, Left hung over the bottom-right corner at pitch -9.7 deg, 0.5 deg
// normally, while its wheels kept turning). The robot's level is taken at its compass check (standing on the board);
// a pitch or roll more than tilt_stop_deg away from it for tilt_ms stops any drive or turn ("tilted <deg> deg"), and
// go / turn legs are refused while it lasts (e02.h). Chosen: 5 deg. Real RAW logs (2026-10-24/25, 5 sessions, 210,000
// rows on plywood, driving included) stay within 4.1 deg of each robot's own level (99.9 % within 3.0); hanging read
// 10.2. tilt_ms 300: the one 4.1 deg reading lasted 2 rows (17 ms). DOE note: yes, a bench DOE (one wheel off a
// 1 / 2 / 3 cm step, nose over the board's edge at 2 / 4 / 6 cm) would set both; 0 switches it off.
namespace tilt {
float pitch0 = 0, roll0 = 0;
bool haveLevel = false;
unsigned long overSince = 0;
float last = 0;            // the latest deviation, deg
float dPitch = 0, dRoll = 0;   // (2026-12-04e25) the latest pitch and roll from its level, signed, deg

float now() {
  float r, p, y;
  alvik.get_orientation(r, p, y);
  dPitch = p - pitch0;
  dRoll = r - roll0;
  last = fmaxf(fabsf(dPitch), fabsf(dRoll));
  return last;
}
// (2026-12-04e25; home 4 Dec 06:40: Center hung TAIL-out at 11.3 deg and the "only a backward drive" rule below kept
// it there for 4 min 11 s: backward was off the board) Which END is low, from its own pitch: +1 the nose, -1 the tail,
// 0 neither clearly (level, or low mostly to one side: pitch carries under tilt_recover_share of the tilt).
// tilt_pitch_sign: the sign of pitch a RAISED NOSE reads (-1: inferred from the 4 Dec run's data, not yet from a bench
// test; the bench check in the e25 report settles it, and `set tilt_pitch_sign 1` is the other answer).
// Call after now().
int lowEnd() {
  float noseUp = P("tilt_pitch_sign") * dPitch;
  float mag = sqrtf(dPitch * dPitch + dRoll * dRoll);
  if (mag < 0.001f || fabsf(noseUp) < P("tilt_recover_share") * mag) return 0;
  return noseUp > 0 ? -1 : 1;
}
// May a straight drive (rev: backward) start, and keep running, while it is tilted over its stop?
//   tilt_recover 0 (firmware up to 2026-11-13e22, kept): only a backward drive, whatever end is low.
//   tilt_recover 1: the drive AWAY from its low end: the tail low -> forward only (a backward drive is refused: it
//   would go further over); the nose low, or a side -> backward, as before.
bool driveAllowed(bool rev) {
  if (P("tilt_recover") <= 0) return rev;
  if (lowEnd() < 0) return !rev;
  return rev;
}
// (2026-12-09e28; home 5 Dec 14:02-15:00: Center hung tail-low, pitch -12 deg, bottom range 16 cm: all 1,564 forward
// escapes were refused in 0.0-0.6 s by its OWN edge guard, because a raised nose lifts the line sensors and the bottom
// zone off the wood and reads as a drop ahead) May this drive pass the edge guard? Only a straight FORWARD drive, only
// while it is tilted more than tilt_escape_min_deg with the TAIL low (lowEnd -1: the drop is behind it, not ahead), only
// with tilt_escape_edge 1, and only for the first tilt_escape_cm of that drive's own travel (driven: what it has
// travelled so far, from its own pose; a wheel that spins counts too, so the cap is never exceeded on the wheels' word).
// Once it is level again the guard is back at once. The limit is NOT tilt_stop_deg: the Pi raises that stop for each
// recovery step (to the tilt now + 2 deg), and the escape must still apply then. tilt_escape_edge 0: never (firmware
// up to 2026-12-05e26d).
bool escapeEdge(bool forward, float driven) {
  if (P("tilt_escape_edge") <= 0 || !forward) return false;
  if (last <= P("tilt_escape_min_deg")) return false;
  if (lowEnd() >= 0) return false;
  return driven < P("tilt_escape_cm");
}
// (2026-12-05e26d; home 5 Dec: Center's calibration stopped "tilted 88.7 deg" while it stood level, its accelerometer
// 2.2 deg from straight down: a level taken once while it was tipped had poisoned every later run of that power-on) A
// level is taken only when the accelerometer says the robot stands still (|a| within 0.85-1.15 g) within level_max_deg
// of straight down; otherwise it is REFUSED and the level it had stays (none yet: its raw readings, as before its first
// compass check). levelG / levelWhy say why. level_max_deg 0 = no check (2026-12-04e25 exactly).
float levelG = 0;          // the accelerometer's angle from straight down when a level was last offered, deg
float levelA = 1;          // ... and its size, g
const char* levelWhy = "";
bool level() {             // standing still on the board: this is level
  float r, p, y, sr = 0, sp = 0, ax, ay, az, gx, gy, gz, sx = 0, sy = 0, sz = 0;
  for (int i = 0; i < 5; i++) {
    alvik.get_orientation(r, p, y);
    alvik.get_imu(ax, ay, az, gx, gy, gz);
    sr += r; sp += p; sx += ax; sy += ay; sz += az;
    delay(4);
  }
  sx /= 5; sy /= 5; sz /= 5;
  levelA = sqrtf(sx * sx + sy * sy + sz * sz);
  levelG = levelA > 0.01f ? acosf(fminf(1.0f, fabsf(sz) / levelA)) * 57.2958f : 90.0f;
  float lim = P("level_max_deg");
  if (lim > 0 && (levelA < 0.85f || levelA > 1.15f || levelG > lim)) {
    levelWhy = (levelA < 0.85f || levelA > 1.15f) ? "not standing still (the accelerometer is not near 1 g)"
                                                  : "tipped (the accelerometer is too far from straight down)";
    return false;
  }
  roll0 = sr / 5; pitch0 = sp / 5;
  haveLevel = true;
  levelWhy = "";
  return true;
}
// One M line saying what level() did (the Pi's ladder reads "level taken" / "level refused").
void sayLevel(bool ok) {
  if (ok)
    net::logf("M,%s: level taken: pitch %.1f roll %.1f deg (accelerometer %.1f deg from straight down, %.2f g)",
              net::name, pitch0, roll0, levelG, levelA);
  else
    net::logf("M,%s: level refused: %s: %.1f deg from straight down, %.2f g (limit %.0f deg); it keeps %s", net::name,
              levelWhy, levelG, levelA, P("level_max_deg"),
              haveLevel ? "the level it had" : "no level (its raw readings)");
}
// True once it has been tilted past the limit for tilt_ms.
bool over() {
  float lim = P("tilt_stop_deg");
  if (lim <= 0) return false;
  if (now() <= lim) { overSince = 0; return false; }
  if (!overSince) overSince = millis() | 1;
  // (2026-12-04e25, found by tools/fwcheck/tilt_test) signed: "| 1" can put overSince 1 ms AHEAD of millis(), and the
  // unsigned difference then read as 49 days: the first reading over the limit tripped the stop at once on every even
  // millisecond, so tilt_ms was not waited for half the time
  return (long)(millis() - overSince) >= (long)P("tilt_ms");
}
}  // namespace tilt


// ---------- stall cut (2026-12-11e32) ----------
// (11 Dec: Center's right wheel and Left's left wheel became intermittent after long stalls; the 10-11 Dec battery run
// commanded Center's dead wheel for 3 hours.) While a follow step drives the wheels through setDrive (pose.h), each
// wheel's measured speed is compared with what it was commanded: a wheel commanded at least stall_min_rpm that turns
// under stall_frac of it (or the wrong way) for stall_cut_ms ends the step ("stall left wheel" / "stall right wheel" /
// "stall both wheels"): the robot stops pushing at once and the Pi backs it off. Not judged: a wheel commanded under
// stall_min_rpm (a pivot's inner wheel), its first stall_spinup_ms after its command started or changed sign, and any
// time setDrive has not been called for 250 ms (braked, standing, a dance or another loop: no command known).
// stall_cut_ms 0 = off (the Pi sends 0 when MIRLT_FW_STALL_CUT=0). Pure logic (tools/fwcheck/stall_test.sh).
namespace stallcut {
// (the "| 1" stamps can sit 1 ms ahead of millis(): every difference is taken signed, as tilt::over learned)
float cmdL = 0, cmdR = 0;            // the last command, rpm
unsigned long cmdMs = 0;             // when setDrive last commanded (0: never)
unsigned long onL = 0, onR = 0;      // when each wheel's present command started (on, or its sign changed)
unsigned long sinceL = 0, sinceR = 0;   // when each wheel's stall began (0: not stalled)
int cuts = 0;                        // steps ended by a stall this power-on (said in `status`)
float lastMeasL = 0, lastMeasR = 0;

void cmd(float l, float r, unsigned long now, float minRpm) {
  bool wasL = fabsf(cmdL) >= minRpm, wasR = fabsf(cmdR) >= minRpm;
  if (fabsf(l) >= minRpm && (!wasL || (l > 0) != (cmdL > 0) || (long)(now - cmdMs) > 250)) onL = now | 1;
  if (fabsf(r) >= minRpm && (!wasR || (r > 0) != (cmdR > 0) || (long)(now - cmdMs) > 250)) onR = now | 1;
  cmdL = l; cmdR = r; cmdMs = now | 1;
}

void reset() { sinceL = sinceR = 0; cmdMs = 0; }

bool stalled1(float c, float m, float minRpm, float frac) {
  if (fabsf(c) < minRpm) return false;
  if ((c > 0) != (m > 0) && fabsf(m) > 0.5f) return true;      // turning the wrong way: pushed back
  return fabsf(m) < frac * fabsf(c);
}

// 0: no stall; 1 left, 2 right, 3 both, once a stall has lasted cutMs.
int check(float mL, float mR, unsigned long now, float minRpm, float frac, unsigned long cutMs, unsigned long spinMs) {
  lastMeasL = mL; lastMeasR = mR;
  if (cutMs == 0 || cmdMs == 0 || (long)(now - cmdMs) > 250) { sinceL = sinceR = 0; return 0; }
  bool jl = fabsf(cmdL) >= minRpm && (long)(now - onL) >= (long)spinMs;
  bool jr = fabsf(cmdR) >= minRpm && (long)(now - onR) >= (long)spinMs;
  bool sl = jl && stalled1(cmdL, mL, minRpm, frac);
  bool sr = jr && stalled1(cmdR, mR, minRpm, frac);
  if (sl) { if (!sinceL) sinceL = now | 1; } else sinceL = 0;
  if (sr) { if (!sinceR) sinceR = now | 1; } else sinceR = 0;
  bool tl = sinceL && (long)(now - sinceL) >= (long)cutMs, tr = sinceR && (long)(now - sinceR) >= (long)cutMs;
  if (tl && (tr || sr)) return 3;
  if (tr && sl) return 3;
  if (tl) return 1;
  if (tr) return 2;
  return 0;
}
}  // namespace stallcut

// Call often inside every loop. True means stop the experiment (or, with
// gStepStop set, just the current step).
bool shouldAbort() {
  rawlog::tick();   // full sensor log rides along with every motion loop
  power::tick();    // the motor board still sending? (power.h, 2026-10-29b)
  if (gTickHook) gTickHook();
  if (gAbortReason.length()) return true;
  if (alvik.get_touch_cancel()) { gAbortReason = "cancel button"; }
  else if (P("safe_lift") > 0 && alvik.get_lifted()) { gAbortReason = "robot lifted"; }
  else if (tilt::over() && !(gTiltDrive != 0 ? tilt::driveAllowed(gTiltDrive < 0) : gTiltBackOK)) {
    // (2026-12-04e25) a straight drive: stopped unless it is the drive away from the low end NOW (tilt_recover 0:
    // exactly the 11-05d rule, a backward drive is never stopped); anything else: as before (gTiltBackOK)
    // (2026-11-05d) in a follow run (gEdgeSoft) a tilt ends the step, not the run, so the laptop can back it away;
    // the step's report says "tilted"; every later forward step or turn is refused while the tilt lasts (follow.h)
    if (gEdgeSoft) gStepStop = String("tilted ") + String(tilt::last, 1) + " deg";
    else gAbortReason = String("tilted ") + String(tilt::last, 1) + " deg";
  }
  // (2026-12-09e28) tail low and driving straight forward: the edge guard is passed for tilt_escape_cm of this drive
  // (tilt::escapeEdge; tilt::now() was read by tilt::over() just above). Said once per drive (M line)
  else if (gTiltDrive > 0 && tilt::escapeEdge(true, gTiltEscDriven)) {
    if (!gTiltEscSaid) {
      gTiltEscSaid = true;
      net::logf("M,%s: tilt escape: tail low (pitch %.1f roll %.1f), the edge guard passed for up to %.1f cm of this "
                "forward drive", net::name, tilt::dPitch, tilt::dRoll, P("tilt_escape_cm"));
    }
  }
  // open plywood edge (edge.h; safe_edge 0 = off): forward driving only, backing up is blind;
  // a hard stop in every experiment, follow steps and approaches included (gFrontLimitCm doesn't apply);
  // not a failure: RUNEND says "limited:plywood edge" (runExperiment), the calibration rolls back (runCalib)
  else if (edge::check()) { if (gEdgeSoft) gStepStop = "edge"; else gAbortReason = "plywood edge ahead"; }
  else if (!gStepStop.length()) {
    float lim = gFrontLimitCm >= 0 ? gFrontLimitCm : P("safe_front_cm");
    if (lim > 0) {
      float dL, dCL, dC, dCR, dR;
      alvik.get_distance(dL, dCL, dC, dCR, dR);
      // a new sensor reading: any zone changed (the library hands back the last frame until the next arrives)
      bool fresh = dL != gFrontPrev[0] || dCL != gFrontPrev[1] || dC != gFrontPrev[2] || dCR != gFrontPrev[3] ||
                   dR != gFrontPrev[4];
      gFrontPrev[0] = dL; gFrontPrev[1] = dCL; gFrontPrev[2] = dC; gFrontPrev[3] = dCR; gFrontPrev[4] = dR;
      if (gFrontPath) dC = frontInPath();
      int needN = (int)P("obs_n");
      if (dC > 0 && dC < lim) {
        if (!gFrontSoft) gAbortReason = "obstacle ahead";
        else if (needN > 0) {
          // obs_n (2026-10-28a): this many NEW readings in a row too close (27 Oct: single zones flicked between
          // 10-16 cm and 70-150 cm on empty plywood from one reading to the next and stopped 4 of 5 planner drives)
          if (fresh) gFrontLowN++;
          if (gFrontLowN >= needN) { gStepStop = "obstacle"; gFrontTripCm = dC; }
        } else {
          // soft mode (survey, follow): one noisy frame is not enough; it must stay too close
          if (!gFrontLowSince) gFrontLowSince = millis() | 1;
          if (millis() - gFrontLowSince >= (unsigned long)P("front_confirm_ms")) { gStepStop = "obstacle"; gFrontTripCm = dC; }
        }
      } else {
        gFrontLowSince = 0;
        gFrontLowN = 0;
      }
    }
  }
  // (2026-12-11e32) the stall cut: a follow step only (gEdgeSoft), on the wheels' measured speed against setDrive's
  if (gEdgeSoft && !gStepStop.length() && !gAbortReason.length() && P("stall_cut_ms") > 0) {
    float sl, sr;
    alvik.get_wheels_speed(sl, sr);
    int w = stallcut::check(sl, sr, millis(), P("stall_min_rpm"), P("stall_frac"), (unsigned long)P("stall_cut_ms"),
                            (unsigned long)P("stall_spinup_ms"));
    if (w) {
      char why[96];
      snprintf(why, sizeof(why), "stall %s: commanded %.0f %.0f rpm, measured %.0f %.0f",
               w == 3 ? "both wheels" : w == 1 ? "left wheel" : "right wheel", stallcut::cmdL, stallcut::cmdR, sl, sr);
      gStepStop = why;
      stallcut::cuts++;
      stallcut::reset();
    }
  }
  String cmd;
  if (net::poll(cmd) && handleCommand(cmd, true)) gAbortReason = "stop command";
  if (gAbortReason.length() || gStepStop.length()) {
    alvik.brake();
    return true;
  }
  return false;
}

// Wait without going deaf to stop commands. Returns false if aborted.
bool waitMs(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    if (shouldAbort()) return false;
    delay(5);
  }
  return true;
}

// ---------- heading ----------

float wrap180(float a) {
  while (a > 180.0f) a -= 360.0f;
  while (a <= -180.0f) a += 360.0f;
  return a;
}

// +1 or -1 so that heading() grows when the robot turns left (CCW from above).
// Measured at the start of each experiment instead of assumed, because the
// IMU's sign convention isn't documented and older code disagrees about it.
int gYawSign = 0;

float rawYaw() {
  float roll, pitch, yaw;
  alvik.get_orientation(roll, pitch, yaw);
  return yaw;
}

// Corrected heading (corr.h): every step of the library's yaw (unwrapped) times gyro_scale, minus
// gyro_drift_dps x time, added up as it happens.
//   gyro_scale: real turning / what the gyro counts (1.075 = the gyro misses 7.5% of every turn)
//   gyro_drift_dps: how fast the gyro's heading creeps while the robot stands still (deg/s, left +)
// Both are 1 and 0 out of the box (`corr reset`). yawTrack() runs on every heading() call and every pass
// of loop(), so the unwrapping never misses half a turn (a robot turned by hand while idle included).
// Firmware 2026-10-21a: added up step by step (2026-10-20b multiplied the whole yaw since power-on by
// gyro_scale), so a new gyro_scale counts from then on and the heading does not jump when it changes: E02 sets
// learnt corrections between a find and a route, and the own pose must keep its heading across that.
float gYawRawAcc = 0;          // library yaw since power-on, unwrapped, raw sign (deg)
float gYawDriftAcc = 0;        // gyro_drift_dps integrated since power-on (deg, left +)
float gYawCorrAcc = 0;         // the corrected heading, added up (deg, left +, kept within +/-180)
float gYawPrevRaw = 0;
unsigned long gYawPrevMs = 0;
bool gYawInit = false;

void yawTrack() {
  float r = rawYaw();
  unsigned long now = millis();
  if (!gYawInit) { gYawPrevRaw = r; gYawPrevMs = now; gYawInit = true; return; }
  float d = wrap180(r - gYawPrevRaw), drift = P("gyro_drift_dps") * (now - gYawPrevMs) / 1000.0f;
  gYawRawAcc += d;
  gYawDriftAcc += drift;
  gYawCorrAcc = wrap180(gYawCorrAcc + gYawSign * P("gyro_scale") * d - drift);   // kept within +/-180: full precision
  gYawPrevRaw = r;
  gYawPrevMs = now;
}

// The gyro's own heading, left-positive, with only the sign applied (no scale or drift correction):
// for measuring the corrections themselves (runGyro).
float rawHeadingAcc() { yawTrack(); return gYawSign * gYawRawAcc; }

float heading() {
  yawTrack();
  return gYawCorrAcc;
}

// Heading from wheel odometry (get_pose theta), same left-positive convention.
int gOdoSign = 1;
float rawOdo() {
  float x, y, th;
  alvik.get_pose(x, y, th);
  return th;
}
float odoHeading() { return wrap180(gOdoSign * rawOdo()); }

// Wait while logging (and blinking), with no safety checks: for short timed moves.
void tickWait(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) { rawlog::tick(); delay(5); }
}

// The sign check moves the robot (a timed wiggle whose undo is not exact),
// so it runs once per power-on. For tape-measured experiments, send
// `calibrate` first, THEN place the robot on its start mark.
bool calibrateYawSign(bool force = false) {
  if (gYawSign != 0 && !force) return true;
  bool lv = tilt::level();          // standing still before the wiggle: its level for the tilt stop
  net::logf("M,level: pitch %.1f roll %.1f deg", tilt::pitch0, tilt::roll0);
  tilt::sayLevel(lv);               // (2026-12-05e26d) taken or refused, and why
  net::sendLine("M,checking compass direction: small wiggle left and back");
  float y0 = rawYaw(), o0 = rawOdo();
  alvik.set_wheels_speed(-20, 20);  // left wheel back, right forward = turn left
  tickWait(300);
  alvik.brake();
  tickWait(300);
  float dy = wrap180(rawYaw() - y0);
  float dOdo = wrap180(rawOdo() - o0);
  if (fabsf(dOdo) >= 2.0f) gOdoSign = dOdo > 0 ? 1 : -1;
  if (fabs(dy) < 2.0f) {
    net::logf("M,yaw check failed: heading moved only %.1f deg", dy);
    gFail = "yaw check failed";
    return false;
  }
  gYawSign = dy > 0 ? 1 : -1;
  net::logf("M,yaw check ok: left turn moved raw yaw %.1f deg, sign %d", dy, gYawSign);
  // Undo the nudge so the robot faces where you put it.
  alvik.set_wheels_speed(20, -20);
  tickWait(300);
  alvik.brake();
  tickWait(300);
  return true;
}

// Spin in place by `deg` (positive = left), counted by the gyro (heading()),
// the wheels at `rpm` opposite ways, then brake. Needs the compass sign
// (calibrateYawSign() first). Where it stops is not important (the camera and
// the log both measure what really happened), so it simply brakes about a
// degree early for the coast. The front distance check is off while it spins:
// it does not move forward, and a board inside safe_front_cm would otherwise
// stop it; so the RAW log carries the sensor's whole sweep across nearby boards.
// Non-blocking motor calls only, so the blink code keeps going.
bool spinBy(float deg, float rpm) {
  if (deg == 0) return true;
  if (gYawSign == 0) { gFail = "spin without a compass check"; return false; }
  int dir = deg > 0 ? 1 : -1;
  float target = fabsf(deg) - 1.0f;
  float dps = fmaxf(fabsf(rpm), 1.0f) * 2.27f;   // nominal: rpm x 6 deg/s x wheel radius / half track (1.7 / 4.5 cm)
  unsigned long limit = 3000 + (unsigned long)(fabsf(deg) / dps * 2000.0f);   // allows half speed
  float saved = gFrontLimitCm;
  gFrontLimitCm = 0;
  float turned = 0, prev = heading();
  unsigned long t0 = millis();
  bool ok = true;
  alvik.set_wheels_speed(-dir * fabsf(rpm), dir * fabsf(rpm));
  while (turned < target) {
    if (shouldAbort()) { ok = false; break; }
    if (millis() - t0 > limit) { gFail = "spin timed out"; ok = false; break; }
    float h = heading();
    turned += dir * wrap180(h - prev);
    prev = h;
    delay(5);
  }
  alvik.brake();
  gFrontLimitCm = saved;
  return ok;
}

// ---------- turns ----------

struct TurnResult {
  bool ok;
  unsigned long ms;            // time until the method said it was done
  unsigned long overhead_ms;   // library only: time inside rotate() before the turn command is sent
};

// Turn to an absolute heading using IMU feedback (left = positive).
// Speed shrinks as the error shrinks; done after turn_hold_ms inside tolerance.
TurnResult imuTurnTo(float target) {
  unsigned long t0 = millis(), inTolSince = 0;
  float kp = P("turn_kp"), vmax = P("turn_max_rpm"), vmin = P("turn_min_rpm");
  float tol = P("turn_tol_deg");
  while (true) {
    if (shouldAbort()) return {false, millis() - t0, 0};
    if (millis() - t0 > (unsigned long)P("turn_timeout_ms")) {
      alvik.brake();
      net::logf("M,turn timed out");
      gFail = "turn timed out";
      return {false, millis() - t0, 0};
    }
    float err = wrap180(target - heading());
    if (fabs(err) <= tol) {
      alvik.brake();
      if (!inTolSince) inTolSince = millis();
      if (millis() - inTolSince >= (unsigned long)P("turn_hold_ms")) {
        return {true, millis() - t0, 0};
      }
    } else {
      inTolSince = 0;
      float v = constrain(kp * fabs(err), vmin, vmax);
      if (err > 0) alvik.set_wheels_speed(-v, v);   // turn left
      else         alvik.set_wheels_speed(v, -v);   // turn right
    }
    delay(5);
  }
}

// Turn by `delta` degrees with the library's own rotate() (left = positive).
// Non-blocking on purpose: the blocking version computes its wait from
// round(angle/100) seconds, which goes negative for right turns of 50 deg or
// more and (by our reading of the library) never returns.
TurnResult libraryTurn(float delta) {
  unsigned long t0 = millis();
  rawlog::tick();   // rotate() blocks ~200 ms inside the library: log right before it
  blink::hold();
  alvik.rotate(delta, DEG, false);   // the library waits 200 ms in here first
  unsigned long overhead = millis() - t0;
  while (!alvik.is_target_reached()) {
    if (shouldAbort()) return {false, millis() - t0, 0};
    if (millis() - t0 > (unsigned long)P("turn_timeout_ms")) {
      alvik.brake();
      net::logf("M,library turn timed out");
      gFail = "turn timed out";
      return {false, millis() - t0, 0};
    }
    delay(10);
  }
  // Note: the successful is_target_reached() call itself adds a 100 ms delay.
  return {true, millis() - t0, overhead};
}

// Drive straight `cm` (negative = backward) with the library's closed-loop
// move(). Non-blocking for the same reason as libraryTurn: the blocking
// version never returns for moves of about -50 cm or more.
// cm is real floor distance: the library is asked for cm / wheel_scale (corr.h).
bool libraryMove(float cm) {
  unsigned long t0 = millis();
  unsigned long limit = 3000 + (unsigned long)(fabsf(cm) * 400);   // generous: ~2.5 cm/s minimum
  rawlog::tick();   // move() blocks ~200 ms inside the library: log right before it
  blink::hold();
  alvik.move(cm / P("wheel_scale"), CM, false);   // wheel_scale (corr.h): real cm per wheel-counted cm
  while (!alvik.is_target_reached()) {
    if (shouldAbort()) return false;
    if (millis() - t0 > limit) {
      alvik.brake();
      gAbortReason = "move timed out";
      return false;
    }
    delay(10);
  }
  return true;
}

// ---------- line following ----------

struct LineState {
  float err = 0, prevErr = 0, corr = 0;
  bool onLine = false;
  unsigned long lastSeen = 0, lastStep = 0;
  int L = 0, C = 0, R = 0;
};

// Same centroid as the library's line_follower example:
// 0 = centered, positive = tape is to the robot's left.
float lineError(int l, int c, int r) {
  float sum = l + c + r;
  if (sum <= 0) return 0;
  return -((l + 2.0f * c + 3.0f * r) / sum) + 2.0f;
}

void lineBegin(LineState& s) {
  s = LineState();
  s.lastSeen = s.lastStep = millis();
  // Seed the error from the first reading so the first derivative isn't a spike.
  alvik.get_line_sensors(s.L, s.C, s.R);
  s.err = s.prevErr = lineError(s.L, s.C, s.R);
}

// One control step. Returns false if the tape has been lost too long.
bool lineStep(LineState& s, float base) {
  unsigned long now = millis();
  float dt = (now - s.lastStep) / 1000.0f;
  s.lastStep = now;
  alvik.get_line_sensors(s.L, s.C, s.R);
  float thr = P("lf_line_thr");
  s.onLine = (s.L > thr || s.C > thr || s.R > thr);
  if (s.onLine) {
    s.lastSeen = now;
    s.err = lineError(s.L, s.C, s.R);
  } else if (now - s.lastSeen > (unsigned long)P("lf_lost_ms")) {
    alvik.brake();
    return false;
  }
  // Off tape briefly (e.g. over a sticker): keep the last error.
  float d = dt > 0 ? (s.err - s.prevErr) / dt : 0;
  s.prevErr = s.err;
  float m = P("lf_max_corr");
  s.corr = constrain(P("lf_kp") * s.err + P("lf_kd") * d, -m, m);
  float left = constrain(base - s.corr, -70.0f, 70.0f);
  float right = constrain(base + s.corr, -70.0f, 70.0f);
  alvik.set_wheels_speed(left, right);
  return true;
}

// ---------- odometry ----------

void poseXY(float& x, float& y) {
  float th;
  alvik.get_pose(x, y, th);
}

float distFrom(float x0, float y0) {
  float x, y;
  poseXY(x, y);
  return sqrtf((x - x0) * (x - x0) + (y - y0) * (y - y0));
}

// Drive straight (equal wheel speeds) for `cm`. Used to put the wheel axle
// over a crossing, where all three line sensors see tape and can't steer.
bool rollStraight(float cm, float rpm) {
  float x0, y0;
  poseXY(x0, y0);
  cm /= P("wheel_scale");   // the library's odometry counts real cm / wheel_scale (corr.h)
  unsigned long t0 = millis();
  alvik.set_wheels_speed(rpm, rpm);
  while (distFrom(x0, y0) < cm) {
    if (shouldAbort()) return false;
    if (millis() - t0 > 3000 + (unsigned long)(cm * 600)) {   // ~1.7 cm/s minimum
      alvik.brake();
      gAbortReason = "wheels did not cover the roll distance (stalled?)";
      return false;
    }
    delay(5);
  }
  return true;
}
