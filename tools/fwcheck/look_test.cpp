// Host test of look.h (2026-12-04e25): the calibration look's repeated readings. Stand-ins: P(), the heading, the front
// sensor. The 4 Dec case: floor readings of 10-16 cm in 20-77 % of the frames on an empty board, the camera's caps of
// 15 cm every way: it must roll; a real object seen in every frame must still block; calib_look_share 0 is the old rule.
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
std::map<std::string, float> PV;
float P(const char* n) { return PV[n]; }
float HEAD = 0;
float heading() { return HEAD; }
float wrap180(float a) { while (a > 180) a -= 360; while (a <= -180) a += 360; return a; }
struct String {
  std::string s;
  String() {}
  String(const char* c) : s(c) {}
  String(float v, int d) { char b[32]; snprintf(b, sizeof b, "%.*f", d, v); s = b; }
  String operator+(const String& o) const { String r; r.s = s + o.s; return r; }
  String& operator+=(const String& o) { s += o.s; return *this; }
  String& operator+=(const char* o) { s += o; return *this; }
  void trim() {}
  int length() const { return (int)s.size(); }
  bool equalsIgnoreCase(const char* o) const { return strcasecmp(s.c_str(), o) == 0; }
  const char* c_str() const { return s.c_str(); }
};
String operator+(const char* a, const String& b) { String r; r.s = std::string(a) + b.s; return r; }
namespace net { void sendLine(const char*) {} void logf(const char*, ...) {} }
float ZD[5] = {0, 0, 0, 0, 0}, ZTOP = 0;
struct Alvik {
  void get_distance(float& a, float& b, float& c, float& d, float& e) { a = ZD[0]; b = ZD[1]; c = ZD[2]; d = ZD[3]; e = ZD[4]; }
  float get_distance_top() { return ZTOP; }
} alvik;
#include "look_only.h"
int fails = 0;
void chk(const char* what, bool ok) { printf("%s %s\n", ok ? "ok  " : "FAIL", what); if (!ok) fails++; }
unsigned SEED = 7;
float rnd() { SEED = SEED * 1664525u + 1013904223u; return (SEED >> 8) / 16777216.0f; }
// one full spin, 1 deg a frame; floorShare of each zone's frames read the floor at 10-16 cm, the rest 70-150 cm;
// objAt >= 0: a real object 14 cm ahead of the sensor in the 30 deg round that heading, in every frame
void spin(float floorShare, float objAt) {
  look::reset();
  for (int i = 0; i < 720; i++) {
    HEAD = wrap180(i * 0.5f);
    for (int k = 0; k < 5; k++) {
      float zdir = wrap180(HEAD + look::ZONE_DEG[k]);
      if (objAt >= 0 && fabsf(wrap180(zdir - objAt)) <= 15) ZD[k] = 14.0f + rnd();
      else ZD[k] = rnd() < floorShare ? 10.0f + 6.0f * rnd() : 70.0f + 80.0f * rnd();
    }
    ZTOP = 0;
    look::sample();
  }
  HEAD = 0;
}
int main() {
  PV["tof_min_cm"] = 2; PV["tof_ahead_cm"] = 4.5f; PV["path_half_cm"] = 5.25f; PV["calib_roll_cm"] = 15;
  PV["safe_front_cm"] = 7; PV["calib_margin_cm"] = 3; PV["bumper_cm"] = 0; PV["calib_roll_min_cm"] = 5;
  PV["calib_look_share"] = 0.5f; PV["calib_look_share_cam"] = 0.9f;
  look::setLimits(String("0 15 45 15 90 15 135 15 180 15 -135 15 -90 15 -45 15"));   // the camera: 15 cm every way
  const float shares[3] = {0.2f, 0.5f, 0.77f};
  for (int j = 0; j < 3; j++) {
    spin(shares[j], -1);
    look::Choice c = look::choose();
    char w[160];
    snprintf(w, sizeof w, "empty board, floor read in %.0f %% of frames, camera caps 15 cm: it rolls %.1f cm (room %.0f)",
             100 * shares[j], c.roll, c.room);
    chk(w, c.roll >= 14.9f);
    PV["calib_look_share"] = 0; PV["calib_look_share_cam"] = 0;
    look::Choice o = look::choose();
    snprintf(w, sizeof w, "  the rule before e25 (share 0) on the same look: roll %.1f cm (4 Dec: skipped)", o.roll);
    chk(w, o.roll < 5.0f);
    PV["calib_look_share"] = 0.5f; PV["calib_look_share_cam"] = 0.9f;
  }
  spin(0.5f, 0.0f);
  look::Choice c = look::choose();
  char w[160];
  snprintf(w, sizeof w, "a real object 14 cm ahead in every frame: no roll that way (roll at 0 deg %.1f)", look::rollAt(0));
  chk(w, look::rollAt(0) < 5.0f);
  snprintf(w, sizeof w, "  ... and it rolls another way (%.0f deg, %.1f cm)", c.heading, c.roll);
  chk(w, c.roll >= 14.9f && fabsf(c.heading) > 30);
  // no camera caps: the plain share (0.5) decides: floor in 77 % of frames blocks, 20 % does not
  look::setLimits(String("off"));
  spin(0.77f, -1);
  chk("no camera caps, floor in 77 % of frames: blocked (nobody vouches for that way)", look::choose().roll < 5.0f);
  spin(0.2f, -1);
  chk("no camera caps, floor in 20 % of frames: it rolls", look::choose().roll >= 14.9f);
  // the live look after the turn
  look::Rep r;
  for (int i = 0; i < 100; i++) r.add(i % 4 == 0 ? 12.0f : 0.0f);
  chk("live look: 12 cm in 25 % of readings: nothing near at share 0.9 or 0.5", r.value(0.9f) == 0 && r.value(0.5f) == 0);
  chk("  the rule before e25: 12 cm", fabsf(r.value(0) - 12.0f) < 0.01f);
  look::Rep q;
  for (int i = 0; i < 100; i++) q.add(13.0f + 0.01f * (i % 5));
  chk("live look: 13 cm in every reading: 13 cm at any share", fabsf(q.value(0.9f) - 13.0f) < 1.01f && q.value(0.9f) > 0);
  printf("%s\n", fails ? "FAILED" : "all ok");
  return fails ? 1 : 0;
}
