// Full sensor log for the fusion data set.
//
// While an experiment runs, every sensor reading goes to the laptop as a RAW
// record raw_hz times a second (default 50). Each record carries the robot's
// own clock (ms), so the laptop's clock-sync records and the light flashes
// can line it up with the camera video afterwards. Logging rides on
// shouldAbort(), which every motion loop already calls every 5-10 ms.
// swL, swR (firmware 2026-10-19a+, just before raw_n): the nose bumper's left
// and right switch, debounced: 1 pressed, 0 free, -1 switches not configured
// (sw_on 0; switches.h). raw_n stays the LAST column; every tool reads RAW by
// column name, so older files without swL/swR still load.
// cl_rpm, cr_rpm (firmware 2026-12-12e33, appended AFTER raw_n, append-only): the rpm setDrive last commanded each
// wheel (pose.h, the follow steps and coasts), "nan" when setDrive has not commanded for 250 ms (a turn, a dance, a
// brake, standing: no command known). The Pi's stall guard judges a wheel only when it was commanded >= 5 rpm
// (MIRLT_STALL_CMD; 11 Dec 19:05: all 5 Pi stall calls were the commanded-still inner wheel of a tight turn).
// raw_n (firmware 2026-10-18b+, the last column until 2026-12-12e33): this row's number in the run,
// 0, 1, 2, ... with no gaps on the robot's side, so on the laptop a jump in
// raw_n is a lost row and a gap in ms with consecutive raw_n is a real pause
// (e.g. the ~200 ms the library blocks in move()).
// IMU columns (ax..gz) are in the units the motor board reports; check with a
// still, flat robot: az should read about 1 if accelerations are in g.
#pragma once

#include "Arduino_Alvik.h"
#include "params.h"
#include "net.h"
#include "blink.h"
#include "switches.h"
#include "lights.h"

extern Arduino_Alvik alvik;
extern String gRunId;

// (2026-12-12e33) what setDrive last commanded (pose.h writes it; here so this file needs nothing after it)
namespace cmdlog {
float l = 0, r = 0;             // rpm
unsigned long ms = 0;           // when (0: never)
inline void set(float l_, float r_, unsigned long now) { l = l_; r = r_; ms = now | 1; }
}  // namespace cmdlog

namespace rawlog {

bool on = false;
unsigned long next = 0, period = 20;
unsigned long rows = 0;     // RAW records sent this run (the laptop compares with what arrived)
int step = 0;               // route steps completed so far; matches the DEMO_STEP records

// Column units (checked 2026-10-25, docs/build-reports/e02-oct25-right-front-and-rpm.md; readers convert with
// tools/raw_units.py). The names stay as they are so old logs keep their meaning:
//   v_cms is mm/s, not cm/s: Arduino_Alvik's get_drive_speed passes 'MM_S' (a char constant) as the source
//         unit, so no conversion is done.
//   wl_rpm, wr_rpm, v_cms, w_dps read about 1.08x the true speed: the motor board divides encoder counts by an
//         assumed 20 ms update, but its loop runs about 21.6 ms. wl_deg, wr_deg and x/y/th_deg are right.
void header() {
  net::sendLine("H,RAW,run,ms,step,wl_deg,wr_deg,wl_rpm,wr_rpm,v_cms,w_dps,x_cm,y_cm,th_deg,"
                "ax,ay,az,gx,gy,gz,roll_deg,pitch_deg,yaw_deg,"
                "dL_cm,dCL_cm,dC_cm,dCR_cm,dR_cm,dtop_cm,dbot_cm,lineL,lineC,lineR,battery,charging,lifted,swL,swR,raw_n,"
                "cl_rpm,cr_rpm");
}

void start() {
  float hz = P("raw_hz");
  rows = 0;
  step = 0;
  on = hz > 0;
  if (!on) return;
  period = (unsigned long)(1000.0f / fminf(hz, 100.0f));
  header();
  next = millis();
}

void stop() { on = false; }

// Call as often as you like; sends at most one record per period.
void tick() {
  blink::tick();   // blink codes ride on the same frequent calls
  sw::tick();      // so do the nose switches (switches.h; nothing while sw_on is 0)
  lights::tick();  // and so does the light pattern's side-LED cycle
  if (!on) return;
  unsigned long now = millis();
  if ((long)(now - next) < 0) return;
  next += period;
  if ((long)(now - next) > (long)period) next = now + period;   // fell behind: don't burst to catch up

  float wl, wr, sl, sr, v, w, x, y, th, ax, ay, az, gx, gy, gz, roll, pitch, yaw;
  float dL, dCL, dC, dCR, dR;
  int lL, lC, lR;
  alvik.get_wheels_position(wl, wr);
  alvik.get_wheels_speed(sl, sr);
  alvik.get_drive_speed(v, w);
  alvik.get_pose(x, y, th);
  alvik.get_imu(ax, ay, az, gx, gy, gz);
  alvik.get_orientation(roll, pitch, yaw);
  alvik.get_distance(dL, dCL, dC, dCR, dR);
  alvik.get_line_sensors(lL, lC, lR);
  bool cmdKnown = cmdlog::ms && (long)(now - cmdlog::ms) <= 250;      // (2026-12-12e33) the command now, if any
  float cl = cmdKnown ? cmdlog::l : NAN, cr = cmdKnown ? cmdlog::r : NAN;
  net::logf("D,RAW,%s,%lu,%d,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,"
            "%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,"
            "%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%d,%d,%d,%d,%d,%d,%d,%d,%lu,%.1f,%.1f",
            gRunId.c_str(), now, step, wl, wr, sl, sr, v, w, x, y, th,
            ax, ay, az, gx, gy, gz, roll, pitch, yaw,
            dL, dCL, dC, dCR, dR, alvik.get_distance_top(), alvik.get_distance_bottom(), lL, lC, lR,
            alvik.get_battery_charge(), alvik.is_battery_charging() ? 1 : 0,
            alvik.get_lifted() ? 1 : 0,    // picked up: position must be re-found ("kidnapped robot")
            sw::col(0), sw::col(1),        // nose switches: 1 pressed, 0 free, -1 not configured
            rows,                          // raw_n: rows sent before this one
            cl, cr);                       // (2026-12-12e33) commanded wheel rpm (nan: none known)
  rows++;
}

}  // namespace rawlog
