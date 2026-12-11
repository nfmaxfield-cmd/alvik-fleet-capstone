// Host test of motion.h's stallcut namespace (2026-12-11e32). Stand-ins: none needed (pure logic, times passed in).
// Changelog: 2026-12-11e32 first version (e32).
#include <cmath>
#include <cstdio>
#include "stall_only.h"
int fails = 0;
void chk(const char* what, bool ok) { printf("%s %s\n", ok ? "ok  " : "FAIL", what); if (!ok) fails++; }
const float MIN = 5, FRAC = 0.25f;
const unsigned long CUT = 700, SPIN = 400;
// drive for ms with commands (l, r) and measured (ml, mr) every 10 ms; returns the first trip and when (ms from start)
int drive(unsigned long& t, unsigned long ms, float l, float r, float ml, float mr, unsigned long* at = nullptr) {
  unsigned long t0 = t;
  for (; t < t0 + ms; t += 10) {
    stallcut::cmd(l, r, t, MIN);
    int w = stallcut::check(ml, mr, t, MIN, FRAC, CUT, SPIN);
    if (w) { if (at) *at = t - t0; stallcut::reset(); return w; }
  }
  return 0;
}
int main() {
  unsigned long t = 1000, at = 0;
  chk("healthy straight drive: no cut", drive(t, 5000, 30, 30, 29, 31) == 0);
  t += 1000; stallcut::reset();
  int w = drive(t, 3000, 30, 30, 0, 30, &at);
  chk("left wheel jammed: cut 'left'", w == 1);
  chk("  ... after spin-up + cut (1.1 s), not sooner", at >= SPIN + CUT - 10 && at <= SPIN + CUT + 20);
  t += 1000; stallcut::reset();
  chk("right wheel jammed: cut 'right'", drive(t, 3000, 30, 30, 30, 0.2f) == 2);
  t += 1000; stallcut::reset();
  chk("pushing a wall (both held): cut 'both'", drive(t, 3000, 20, 20, 0, 0) == 3);
  t += 1000; stallcut::reset();
  chk("wheel pushed backwards by a robot: cut", drive(t, 3000, 20, 20, -3, 20) == 1);
  t += 1000; stallcut::reset();
  chk("pivot: the inner wheel commanded 2 rpm and still: not judged", drive(t, 3000, 2, 30, 0, 30) == 0);
  t += 1000; stallcut::reset();
  // spin-up: the wheel starts at 0 and speeds up within 300 ms
  stallcut::reset();
  bool any = false;
  for (unsigned long k = 0; k < 2000; k += 10, t += 10) {
    stallcut::cmd(30, 30, t, MIN);
    float m = k < 300 ? 30.0f * k / 300.0f : 30.0f;
    any |= stallcut::check(m, m, t, MIN, FRAC, CUT, SPIN) != 0;
  }
  chk("spin-up from 0 over 300 ms: no cut", !any);
  // a stall shorter than the cut (0.5 s) then free again: no cut
  t += 1000; stallcut::reset();
  int w1 = drive(t, 600, 30, 30, 30, 30);
  int w2 = drive(t, 500, 30, 30, 0, 30);
  int w3 = drive(t, 1000, 30, 30, 30, 30);
  chk("a 0.5 s stall that frees itself: no cut", w1 == 0 && w2 == 0 && w3 == 0);
  // braked: setDrive no longer called; the measured 0 is not a stall
  t += 1000; stallcut::reset();
  drive(t, 1000, 30, 30, 30, 30);
  any = false;
  for (unsigned long k = 0; k < 2000; k += 10, t += 10) any |= stallcut::check(0, 0, t, MIN, FRAC, CUT, SPIN) != 0;
  chk("braked (no command for 250 ms): not judged", !any);
  // off
  t += 1000; stallcut::reset();
  any = false;
  for (unsigned long k = 0; k < 3000; k += 10, t += 10) { stallcut::cmd(30, 30, t, MIN); any |= stallcut::check(0, 0, t, MIN, FRAC, 0, SPIN) != 0; }
  chk("stall_cut_ms 0: off", !any);
  // a sign change restarts the spin-up (a reverse after a forward drive)
  t += 1000; stallcut::reset();
  drive(t, 1000, 30, 30, 30, 30);
  w = drive(t, 3000, -30, -30, -0.2f, -30, &at);
  chk("reverse with the left wheel jammed: cut after a fresh spin-up", w == 1 && at >= SPIN + CUT - 10);
  printf("%s: %d failed\n", fails ? "FAIL" : "PASS", fails);
  return fails ? 1 : 0;
}
