// Host test of motion.h's tilt namespace (2026-12-04e25): which end is low, and which straight drive may run while
// tilted. Stand-ins: P(), millis(), the IMU's orientation.
#include <cmath>
#include <cstdio>
#include <map>
#include <string>
std::map<std::string, float> PV;
float P(const char* n) { return PV[n]; }
unsigned long NOW = 1000;
unsigned long millis() { return NOW; }
void delay(int ms) { NOW += ms; }
float ROLL = 0, PITCH = 0;
struct Alvik { void get_orientation(float& r, float& p, float& y) { r = ROLL; p = PITCH; y = 0; } } alvik;
#include "tilt_only.h"
int fails = 0;
void chk(const char* what, bool ok) { printf("%s %s\n", ok ? "ok  " : "FAIL", what); if (!ok) fails++; }
void at(float roll, float pitch) { ROLL = roll; PITCH = pitch; tilt::now(); }
int main() {
  PV["tilt_stop_deg"] = 4; PV["tilt_ms"] = 300; PV["tilt_recover"] = 1; PV["tilt_pitch_sign"] = -1;
  PV["tilt_recover_share"] = 0.5f;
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
  // over(): the tilt must last tilt_ms
  at(0.4f, -0.6f - 9.3f);
  bool first = tilt::over(); NOW += 350; bool later = tilt::over();
  chk("over(): not at once, yes after tilt_ms", !first && later);
  printf("%s\n", fails ? "FAILED" : "all ok");
  return fails ? 1 : 0;
}
