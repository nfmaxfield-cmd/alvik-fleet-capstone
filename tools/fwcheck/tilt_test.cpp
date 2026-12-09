// Host test of motion.h's tilt namespace (2026-12-04e25): which end is low, and which straight drive may run while
// tilted. Stand-ins: P(), millis(), the IMU's orientation and accelerometer, net::logf.
// Changelog: 2026-12-04e25 first version. 2026-12-05e26d: the level's gravity guard (a level offered while tipped or
// moving is refused and the old one stays; level_max_deg 0 = no check) and the 5 Dec case (88.7 deg against a bad level).
// 2026-12-09e28: the tilt escape past the front edge guard (tilt::escapeEdge): tail low, forward, under the cap only.
#include <cmath>
#include <cstdio>
#include <map>
#include <string>
std::map<std::string, float> PV;
float P(const char* n) { return PV[n]; }
unsigned long NOW = 1000;
unsigned long millis() { return NOW; }
void delay(int ms) { NOW += ms; }
float ROLL = 0, PITCH = 0, AX = 0, AY = 0, AZ = -1.0f;
struct Alvik {
  void get_orientation(float& r, float& p, float& y) { r = ROLL; p = PITCH; y = 0; }
  void get_imu(float& ax, float& ay, float& az, float& gx, float& gy, float& gz) { ax = AX; ay = AY; az = AZ; gx = gy = gz = 0; }
} alvik;
namespace net { const char* name = "T"; void logf(const char*, ...) {} }
#include "tilt_only.h"
int fails = 0;
void chk(const char* what, bool ok) { printf("%s %s\n", ok ? "ok  " : "FAIL", what); if (!ok) fails++; }
void at(float roll, float pitch) { ROLL = roll; PITCH = pitch; tilt::now(); }
int main() {
  PV["tilt_stop_deg"] = 4; PV["tilt_ms"] = 300; PV["tilt_recover"] = 1; PV["tilt_pitch_sign"] = -1;
  PV["tilt_recover_share"] = 0.5f; PV["level_max_deg"] = 20; PV["tilt_escape_edge"] = 1; PV["tilt_escape_cm"] = 7.2f; PV["tilt_escape_min_deg"] = 4.1f;
  // (2026-12-05e26d) the level's guard
  ROLL = -88.0f; PITCH = 2.0f; AX = 0.0f; AY = 0.99f; AZ = -0.05f;          // on its side: gravity along y
  chk("e26d: a level offered on its side is refused", !tilt::level() && !tilt::haveLevel);
  chk("  -> no level yet: its raw readings (pitch0, roll0 stay 0)", tilt::roll0 == 0 && tilt::pitch0 == 0);
  ROLL = 0.4f; PITCH = -0.6f; AX = 0.037f; AY = -0.008f; AZ = -0.978f;      // flat (Center's own 5 Dec reading)
  chk("e26d: a level offered flat (2.2 deg from straight down) is taken", tilt::level() && tilt::haveLevel);
  ROLL = -88.0f; PITCH = 2.0f; AX = 0.0f; AY = 0.99f; AZ = -0.05f;
  chk("e26d: a later level offered on its side is refused and the good one stays",
      !tilt::level() && fabsf(tilt::roll0 - 0.4f) < 1e-4f && fabsf(tilt::pitch0 + 0.6f) < 1e-4f);
  ROLL = 0.4f; PITCH = -0.6f; AX = 0.0f; AY = 0.0f; AZ = -1.4f;              // a jolt: not standing still
  chk("e26d: a level offered while not still (1.4 g) is refused", !tilt::level());
  // the 5 Dec case: a level taken on its side (no guard, e25) reads 88 deg standing flat; with the guard it never is
  PV["level_max_deg"] = 0;
  ROLL = -88.3f; PITCH = 2.0f; AX = 0.0f; AY = 0.99f; AZ = -0.05f;
  chk("level_max_deg 0 (e25): the level on its side is taken", tilt::level());
  ROLL = 0.4f; PITCH = 2.17f; AX = 0.037f; AY = -0.008f; AZ = -0.978f;
  chk("  -> standing flat it then reads about 88.7 deg (5 Dec, Center)", fabsf(tilt::now() - 88.7f) < 0.2f);
  PV["level_max_deg"] = 20;
  chk("  -> with the guard back on, `level` standing flat repairs it", tilt::level() && tilt::now() < 0.01f);
  ROLL = 0.4f; PITCH = -0.6f; tilt::level();
  // the 4 Dec hang: pitch -9.3, roll 5.5 from level (nose UP reads negative): the tail is low
  at(0.4f + 5.5f, -0.6f - 9.3f);
  chk("4 Dec hang (pitch -9.3, roll 5.5): the tail is low", tilt::lowEnd() == -1);
  chk("  -> a forward drive is allowed", tilt::driveAllowed(false));
  chk("  -> a backward drive is refused (it would go further over)", !tilt::driveAllowed(true));
  at(0.4f, -0.6f + 9.5f);
  chk("nose down 9.5: the nose is low", tilt::lowEnd() == 1);
  chk("  -> backward allowed, forward refused", tilt::driveAllowed(true) && !tilt::driveAllowed(false));
  at(0.4f + 9.0f, -0.6f - 2.0f);
  chk("a side low (roll 9, pitch -2): neither end", tilt::lowEnd() == 0);
  chk("  -> backward only, as before e25", tilt::driveAllowed(true) && !tilt::driveAllowed(false));
  at(0.4f + 6.7f, -0.6f + 6.7f);
  chk("corner out, nose and one side low (pitch 6.7, roll 6.7): the nose end", tilt::lowEnd() == 1);
  // the old rule behind the param
  PV["tilt_recover"] = 0;
  at(0.4f + 5.5f, -0.6f - 9.3f);
  chk("tilt_recover 0: only a backward drive, whatever end is low (11-05d)", tilt::driveAllowed(true) && !tilt::driveAllowed(false));
  // the other sign (if the bench check says a raised nose reads positive)
  PV["tilt_recover"] = 1; PV["tilt_pitch_sign"] = 1;
  at(0.4f, -0.6f - 9.3f);
  chk("tilt_pitch_sign 1: pitch -9.3 is the NOSE low: backward only", tilt::lowEnd() == 1 && tilt::driveAllowed(true) && !tilt::driveAllowed(false));
  // level: a forward drive is not exempt from the tilt stop (driveAllowed(false) false), a backward one is (as 11-05d)
  PV["tilt_pitch_sign"] = -1;
  at(0.4f, -0.6f);
  chk("level: lowEnd 0", tilt::lowEnd() == 0);
  // (2026-12-09e28) the escape past the edge guard: Center on 5 Dec, pitch -12.3 roll -6.4 from level (tail low)
  at(0.4f - 6.4f, -0.6f - 12.3f);
  chk("e28: 5 Dec Center (pitch -12.3, roll -6.4): tail low", tilt::lowEnd() == -1);
  chk("  -> a forward drive passes the edge guard at its start", tilt::escapeEdge(true, 0.0f));
  chk("  -> ... and at 7.1 cm of its travel", tilt::escapeEdge(true, 7.1f));
  chk("  -> ... but not once it has travelled the cap (7.2 cm)", !tilt::escapeEdge(true, 7.2f));
  chk("  -> a backward drive never passes it", !tilt::escapeEdge(false, 0.0f));
  at(0.4f, -0.6f + 9.5f);
  chk("e28: nose low (pitch +9.5): the guard is never passed", !tilt::escapeEdge(true, 0.0f));
  at(0.4f + 9.0f, -0.6f - 2.0f);
  chk("e28: a side low (roll 9, pitch -2): the guard is never passed", !tilt::escapeEdge(true, 0.0f));
  at(0.4f - 1.0f, -0.6f - 3.0f);
  chk("e28: tail low but under the escape's 4.1 deg (3.2 deg, driving): the guard stays on", !tilt::escapeEdge(true, 0.0f));
  PV["tilt_stop_deg"] = 14.4f;            // the Pi raised the stop for this recovery step (tilt 12.4 + 2)
  at(0.4f - 6.4f, -0.6f - 12.3f);
  chk("e28: with the tilt stop raised to 14.4 for the step, the escape still applies", tilt::escapeEdge(true, 0.0f));
  PV["tilt_stop_deg"] = 4;
  PV["tilt_escape_edge"] = 0;
  at(0.4f - 6.4f, -0.6f - 12.3f);
  chk("e28: tilt_escape_edge 0 (e26d): the guard is never passed", !tilt::escapeEdge(true, 0.0f));
  PV["tilt_escape_edge"] = 1; PV["tilt_pitch_sign"] = 1;
  chk("e28: tilt_pitch_sign 1: the same pitch is the NOSE low: never passed", !tilt::escapeEdge(true, 0.0f));
  PV["tilt_pitch_sign"] = -1;
  // over(): the tilt must last tilt_ms
  at(0.4f, -0.6f - 9.3f);
  bool first = tilt::over(); NOW += 350; bool later = tilt::over();
  chk("over(): not at once, yes after tilt_ms", !first && later);
  printf("%s\n", fails ? "FAILED" : "all ok");
  return fails ? 1 : 0;
}
