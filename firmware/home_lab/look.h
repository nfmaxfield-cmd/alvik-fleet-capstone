// Calibration run: look around first, then roll where there is room.
//
// While the robot spins in place (the calibration spins), every front sensor
// reading is turned into a point around the robot's turning centre and kept
// per 3-degree direction (the nearest point seen that way). Then, for every
// heading, the room to roll is the distance to the nearest point inside the
// robot's own lane (path_half_cm either side of its centre line, the body's
// width), measured ahead of the sensor like any front reading. The robot
// turns to the heading with room for the full roll (the middle of the widest
// open stretch, so it rolls away from boards rather than along them) and
// rolls min(calib_roll_cm, room - safe_front_cm - calib_margin_cm). The
// sensor cannot see a plywood edge (no board to reflect from): the laptop
// may send caps per heading (`set calib_dir_limits ...`, below), and with
// safe_edge on the edge guard (edge.h) stops the forward roll at one.
//
// (2026-12-04e25; home 4 Dec: all three robots skipped the roll the camera had cleared) REPEATED READINGS. The
// front zones read the plywood floor at 10-16 cm on and off (20-77 % of the spin's readings on 4 Dec, with the
// nearest edge 30-44 cm away), and one such reading per direction used to veto the roll. Now a direction is blocked
// at a range only where the near readings REPEAT: at least calib_look_share of all the readings that way (pooled
// over REP_W directions either side: a near and a far reading of one zone land up to 5 deg apart, because the sensor
// sits ahead of the turning centre) lie at or inside it. Where the laptop's cap covers the heading, the camera has
// already cleared that way (it sees the edges and the other robots), and only readings that repeat in nearly every
// frame outvote it: calib_look_share_cam. The roll itself keeps the usual front stop (two readings in a row, obs_n)
// and the edge guard. calib_look_share 0 (and _cam 0): the nearest single reading, as before.
//
// (2026-12-10rf; 4 / 5 / 10 Dec: the roll skipped although the look and the camera both had room) THE ROBOT'S OWN
// FLOOR. Each robot's tilted sensor reads the plywood floor in one or more front zones at a range of its own (Left:
// the centre-right zone at 8-14 cm, the same on 4 and 5 Dec; Center: four zones at 10-20 cm). Spinning, that reading
// lands in every direction, so the look's share rule ignores it; standing still after the turn it is in EVERY frame,
// so the live check (share 0.9) took it for a board 10-14 cm ahead and cut the roll to nothing (5 Dec: Left saw 35.6
// cm in the look, 10.0 live; Right 71.0 / 12.0; Center 57.0 / 14.0). Now the spins (steps 4 and 6) also learn, per
// zone, the range band that zone reads in nearly every direction (learnFloor: at least FLOOR_SECTORS of 8 heading
// sectors, chosen): a thing in the room stays at one range over a narrow arc only. The live check then ignores a zone's
// reading inside that zone's own band (liveFront). The camera's caps, the roll's front stop (safe_front_cm, unmasked)
// and the edge guard still stand. No spin, nothing learned: the live check is as before. calib_floor_mask 0: as before.
//
// Headings here are RELATIVE to the way the robot faced when the look started
// (after the compass wiggle, which returns it to within a few degrees of where
// it was put down), left positive.
#pragma once

#include "Arduino_Alvik.h"
#include "params.h"
#include "net.h"
#include "motion.h"

extern Arduino_Alvik alvik;

namespace look {

const int NB = 120;               // directions, 3 degrees apart; bin 0 = straight ahead
const float LOOK_BIN = 3.0f;
const float ZONE_HALF = 5.5f;     // each of the five front zones covers about 11 degrees
const float SEEN_HALF = 24.0f;    // a heading counts only if every direction this close to it was seen
const float NOTHING = 999.0f;     // room when nothing at all was seen in the lane
static const float ZONE_DEG[5] = {22.0f, 11.0f, 0.0f, -11.0f, -22.0f};

const int NK = 20;                // (e25) near readings counted in KCM steps out to NK * KCM = 40 cm
const float KCM = 2.0f;
const int REP_W = 2;              // (e25) directions pooled either side for the share
uint8_t nearN[NB][NK];            // (e25) readings that way, by range step
uint8_t allN[NB];                 // (e25) all readings that way (a far one, or none at all, counts too)
float farMin[NB];                 // (e25) nearest reading beyond the counted range that way (0 = none)
float minR[NB];                   // nearest point seen that way, cm from the turning centre (0 = none)
bool seen[NB];
float h0 = 0;                     // heading() the look is relative to
bool active = false;              // gTickHook: sample on every shouldAbort() call
float nearNow = 0;                // nearest point (cm from the turning centre) in the frames since resetNear()

// (2026-12-10rf) the robot's own floor, learned while it spins (see the top of this file)
const int NSEC = 8;               // heading sectors of 45 deg
const int FLOOR_NK = 15;          // ranges counted for the floor: under 30 cm, in KCM steps
const int FLOOR_SECTORS = 6;      // chosen: the band must hold in at least 6 of 8 sectors (5 Dec logs: 6-8 for floor
                                  // zones; a board at one range spans under 2). DOE: a bench check beside 1-3 boards
const float FLOOR_SEC_SHARE = 0.2f;   // chosen: a sector counts when this share of its readings lie in the band
const float FLOOR_SHARE = 0.15f;      // chosen: ... and this share of all the zone's spin readings (logs: 26-80 %)
bool spinning = false;            // set by calibSteps during the two spins: only those frames teach the floor
uint16_t flN[5][NSEC][FLOOR_NK];  // spin readings per zone, sector and range step
uint16_t flSec[NSEC];             // frames per sector
float floorLo[5], floorHi[5];     // each zone's learned band, cm along the zone (lo = hi = 0: none)

// Laptop caps (`set calib_dir_limits <deg> <cm> ...`): each caps the roll length to cm for
// headings within CAP_HALF of deg; the smaller cap wins where they overlap; headings no cap
// covers are not capped. Used by the next calibration run only, then cleared.
const int MAXCAP = 8;
const float CAP_HALF = 22.5f;
float capDeg[MAXCAP], capCm[MAXCAP];
int nCap = 0;

int binOf(float rel) {
  float a = fmodf(rel, 360.0f);
  if (a < 0) a += 360.0f;
  return ((int)floorf(a / LOOK_BIN + 0.5f)) % NB;
}

void reset() {
  for (int b = 0; b < NB; b++) {
    minR[b] = 0; seen[b] = false; allN[b] = 0; farMin[b] = 0;
    for (int k = 0; k < NK; k++) nearN[b][k] = 0;
  }
  h0 = heading();
  nearNow = 0;
  spinning = false;
  for (int s = 0; s < NSEC; s++) {
    flSec[s] = 0;
    for (int z = 0; z < 5; z++) for (int k = 0; k < FLOOR_NK; k++) flN[z][s][k] = 0;
  }
  for (int z = 0; z < 5; z++) floorLo[z] = floorHi[z] = 0;
}

void resetNear() { nearNow = 0; }

// One reading d (cm ahead of the sensor, along zone direction z deg) with the robot at
// relative heading rel.
void addPoint(float rel, float z, float d, bool top = false) {
  for (float x = -ZONE_HALF; x <= ZONE_HALF + 0.01f; x += LOOK_BIN) seen[binOf(rel + z + x)] = true;
  seen[binOf(rel + z + ZONE_HALF)] = true;
  if (d <= 0 || d < P("tof_min_cm")) {         // no reading, or too close to trust: nothing counted that way
    int b0 = binOf(rel + z);
    if (!top && allN[b0] < 255) allN[b0]++;    // (e25) ... but it is a reading that way that saw nothing near (the top
                                               // zone looks over low things: its "nothing" says nothing about them)
    return;
  }
  float s = P("tof_ahead_cm");
  float zr = z * 0.017453293f;
  float x = s + d * cosf(zr), y = d * sinf(zr);
  float r = sqrtf(x * x + y * y);
  float ang = rel + atan2f(y, x) * 57.29578f;
  int b = binOf(ang);
  if (minR[b] == 0 || r < minR[b]) minR[b] = r;
  if (nearNow == 0 || r < nearNow) nearNow = r;
  if (allN[b] < 255) allN[b]++;
  int k = (int)(r / KCM);
  if (k < NK) { if (nearN[b][k] < 255) nearN[b][k]++; }
  else if (farMin[b] == 0 || r < farMin[b]) farMin[b] = r;
}

// (e25) The range at which direction b is blocked (cm from the turning centre; 0 = nothing): the nearest range step
// with a reading of its own at or inside which at least `share` of the readings that way lie. share 0: the nearest
// single reading (the rule before e25).
float repR(int b, float share) {
  if (share <= 0) return minR[b];
  int all = 0;
  for (int w = -REP_W; w <= REP_W; w++) all += allN[(b + w + NB) % NB];
  if (all == 0) return 0;
  int cum = 0, own = 0;
  for (int k = 0; k < NK; k++) {
    for (int w = -REP_W; w <= REP_W; w++) cum += nearN[(b + w + NB) % NB][k];
    own += nearN[b][k];
    if (own > 0 && cum >= share * all) return fmaxf(k * KCM, minR[b]);
  }
  return farMin[b];
}

float capAt(float h);

// (e25) The share that blocks at heading h: the camera's cap covers it -> calib_look_share_cam, else calib_look_share.
float shareAt(float h) { return capAt(h) >= 0 ? P("calib_look_share_cam") : P("calib_look_share"); }

// (e25) A run of live front readings (the look after the turn): value() is the nearest range at or inside which `share`
// of them lie (share 0: the nearest one), 0 = nothing near.
struct Rep {
  int n = 0;
  uint8_t h[NK] = {0};
  float nearest = 0, far = 0;
  void add(float f) {
    n++;
    if (f <= 0) return;
    if (nearest == 0 || f < nearest) nearest = f;
    int k = (int)(f / KCM);
    if (k < NK) { if (h[k] < 255) h[k]++; }
    else if (far == 0 || f < far) far = f;
  }
  float value(float share) {
    if (share <= 0) return nearest;
    int cum = 0;
    for (int k = 0; k < NK; k++) { cum += h[k]; if (h[k] > 0 && cum >= share * n) return fmaxf(k * KCM, nearest); }
    return far;
  }
};

// The current front frame (five zones and the top zone) into the map.
void sample() {
  float d[5];
  alvik.get_distance(d[0], d[1], d[2], d[3], d[4]);
  float rel = wrap180(heading() - h0);
  for (int k = 0; k < 5; k++) addPoint(rel, ZONE_DEG[k], d[k]);
  addPoint(rel, 0.0f, alvik.get_distance_top(), true);
  if (spinning) {                                  // (2026-12-10rf) the floor: every zone's reading by heading sector
    float a = fmodf(rel, 360.0f);
    if (a < 0) a += 360.0f;
    int s = ((int)(a / 45.0f)) % NSEC;
    if (flSec[s] < 65535) flSec[s]++;
    for (int z = 0; z < 5; z++) {
      int k = d[z] > 0 ? (int)(d[z] / KCM) : FLOOR_NK;
      if (k < FLOOR_NK && flN[z][s][k] < 65535) flN[z][s][k]++;
    }
  }
}

// (2026-12-10rf) After the spins: each zone's floor band, if it has one. The band is the range step with the most
// readings under 30 cm, one step either side; it is the floor when it holds in FLOOR_SECTORS of 8 sectors and
// FLOOR_SHARE of all the zone's spin readings. Returns how many zones have one.
int learnFloor() {
  int all = 0, nz = 0;
  for (int s = 0; s < NSEC; s++) all += flSec[s];
  for (int z = 0; z < 5; z++) {
    floorLo[z] = floorHi[z] = 0;
    if (all == 0) continue;
    int best = -1, bestN = 0;
    for (int k = 0; k < FLOOR_NK; k++) {
      int n = 0;
      for (int s = 0; s < NSEC; s++) n += flN[z][s][k];
      if (n > bestN) { bestN = n; best = k; }
    }
    if (best < 0) continue;
    int k0 = best > 0 ? best - 1 : 0, k1 = best + 1 < FLOOR_NK ? best + 1 : FLOOR_NK - 1;
    int in = 0, secs = 0;
    for (int s = 0; s < NSEC; s++) {
      int ns = 0;
      for (int k = k0; k <= k1; k++) ns += flN[z][s][k];
      in += ns;
      if (flSec[s] > 0 && ns >= FLOOR_SEC_SHARE * flSec[s]) secs++;
    }
    if (secs >= FLOOR_SECTORS && in >= FLOOR_SHARE * all) {
      floorLo[z] = k0 * KCM;
      floorHi[z] = (k1 + 1) * KCM;
      nz++;
    }
  }
  return nz;
}

bool inFloor(int z, float d) { return floorHi[z] > 0 && d >= floorLo[z] && d < floorHi[z]; }

// (2026-12-10rf) motion.h frontInPath() with each zone's reading inside its own floor band left out (mask false: the
// same as frontInPath). cm straight ahead of the sensor to the nearest thing in the robot's path, 0 = nothing.
float liveFront(bool mask) {
  float d[5];
  alvik.get_distance(d[0], d[1], d[2], d[3], d[4]);
  float half = P("path_half_cm"), best = 0;
  for (int z = 0; z < 5; z++) {
    if (d[z] <= 0 || (mask && inFloor(z, d[z]))) continue;
    float a = ZONE_DEG[z] * 0.017453293f;
    float lat = d[z] * sinf(a), fwd = d[z] * cosf(a);
    if (fabsf(lat) <= half && (best == 0 || fwd < best)) best = fwd;
  }
  return best;
}

// "L:-;CL:-;C:-;CR:8-14;R:-" for the log
String floorSummary() {
  static const char* NM[5] = {"L", "CL", "C", "CR", "R"};
  String s = "";
  for (int z = 0; z < 5; z++) {
    if (z) s += ";";
    s += NM[z];
    s += ":";
    if (floorHi[z] > 0) { s += String(floorLo[z], 0); s += "-"; s += String(floorHi[z], 0); }
    else s += "-";
  }
  return s;
}

void tickHook() { if (active) sample(); }

// Room to roll at relative heading h: cm ahead of the sensor to the nearest point inside
// the robot's lane (NOTHING if none). A point beside the body gives a negative room.
float roomAt(float h, float share = -1) {
  float half = P("path_half_cm"), s = P("tof_ahead_cm"), best = NOTHING;
  if (share < 0) share = shareAt(h);
  for (int b = 0; b < NB; b++) {
    float rb = repR(b, share);
    if (rb <= 0) continue;
    float a = (b * LOOK_BIN - h) * 0.017453293f;
    float fwd = rb * cosf(a), lat = rb * sinf(a);
    if (fwd > 0 && fabsf(lat) <= half && fwd - s < best) best = fwd - s;
  }
  return best;
}

bool seenAround(float h) {
  for (float x = -SEEN_HALF; x <= SEEN_HALF + 0.01f; x += LOOK_BIN) if (!seen[binOf(h + x)]) return false;
  return true;
}

float capAt(float h) {      // the laptop's cap for heading h, cm (-1 = none)
  float c = -1;
  for (int k = 0; k < nCap; k++)
    if (fabsf(wrap180(h - capDeg[k])) <= CAP_HALF && (c < 0 || capCm[k] < c)) c = capCm[k];
  return c;
}

// The roll that fits at heading h (cm; may be below calib_roll_min_cm or negative).
float rollAt(float h) {
  if (!seenAround(h)) return -1;
  // bumper_cm: a nose bumper sticks out in front of the sensor's face, so it needs that much more room
  float r = fminf(P("calib_roll_cm"), roomAt(h) - P("safe_front_cm") - P("calib_margin_cm") - P("bumper_cm"));
  float c = capAt(h);
  if (c >= 0) r = fminf(r, c);
  return r;
}

struct Choice { float heading, room, cap, roll; bool full; };

// Pick the roll heading: among headings with room for the full roll, the middle of the
// widest stretch of them (straight ahead if every heading has room); otherwise the heading
// with the longest roll that fits (the nearest to straight ahead on a tie).
Choice choose() {
  float want = P("calib_roll_cm");
  static bool full[NB];
  int nFull = 0;
  for (int b = 0; b < NB; b++) { full[b] = rollAt(b * LOOK_BIN) >= want - 0.01f; if (full[b]) nFull++; }
  float h = 0;
  bool isFull = nFull > 0;
  if (nFull > 0 && nFull < NB) {
    int bestLen = 0; float bestMid = 0;
    for (int b = 0; b < NB; b++) {
      if (!full[b] || full[(b + NB - 1) % NB]) continue;     // b starts a stretch
      int len = 0;
      while (len < NB && full[(b + len) % NB]) len++;
      float mid = wrap180((b + (len - 1) / 2.0f) * LOOK_BIN);
      if (len > bestLen || (len == bestLen && fabsf(mid) < fabsf(bestMid))) { bestLen = len; bestMid = mid; }
    }
    h = bestMid;
  } else if (nFull == 0) {
    float best = -1e9;
    for (int b = 0; b < NB; b++) {
      float hb = wrap180(b * LOOK_BIN), r = rollAt(hb);
      if (r > best + 0.01f || (fabsf(r - best) <= 0.01f && fabsf(hb) < fabsf(h))) { best = r; h = hb; }
    }
  }
  Choice c;
  c.heading = h;
  c.room = roomAt(h);
  c.cap = capAt(h);
  c.roll = rollAt(h);
  c.full = isFull;
  return c;
}

// Clear ranges at 0, 45, ..., 315 deg for the log: "r0;r45;...", -1 = not seen.
String roomSummary(bool nearest = false) {     // nearest: by the nearest single reading (the rule before e25)
  String s = "";
  for (int k = 0; k < 8; k++) {
    float h = k * 45.0f;
    float r = seenAround(h) ? (nearest ? roomAt(h, 0) : roomAt(h)) : -1;
    if (k) s += ";";
    s += String(r, 1);
  }
  return s;
}

// `set calib_dir_limits <deg> <cm> [<deg> <cm> ...]` or `set calib_dir_limits off`.
void setLimits(String rest) {
  rest.trim();
  nCap = 0;
  if (!rest.length() || rest.equalsIgnoreCase("off")) {
    net::sendLine("M,calib_dir_limits off");
    return;
  }
  float v[2 * MAXCAP];
  int n = 0;
  const char* p = rest.c_str();
  while (*p && n < 2 * MAXCAP) {
    char* end = nullptr;
    float x = strtof(p, &end);
    if (end == p) { net::logf("M,calib_dir_limits: '%s' is not a number (none set)", p); return; }
    v[n++] = x;
    p = end;
    while (*p == ' ' || *p == ',' || *p == ':') p++;
  }
  if (*p || n % 2) { net::sendLine("M,usage: set calib_dir_limits <deg> <cm> [<deg> <cm> ...] (at most 8 pairs) or off"); return; }
  for (int k = 0; k < n / 2; k++) { capDeg[k] = wrap180(v[2 * k]); capCm[k] = v[2 * k + 1]; }
  nCap = n / 2;
  String s = "";
  for (int k = 0; k < nCap; k++) s += String(" ") + String(capDeg[k], 0) + ":" + String(capCm[k], 1);
  net::logf("M,calib_dir_limits%s (deg:cm, relative to where the robot faces; next calibration only)", s.c_str());
}

void printLimits() {
  if (!nCap) { net::sendLine("M,calib_dir_limits off"); return; }
  String s = "";
  for (int k = 0; k < nCap; k++) s += String(" ") + String(capDeg[k], 0) + ":" + String(capCm[k], 1);
  net::logf("M,calib_dir_limits%s", s.c_str());
}

}  // namespace look
