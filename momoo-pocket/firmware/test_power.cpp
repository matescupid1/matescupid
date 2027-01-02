// g++ -O2 test_power.cpp -o test_power && ./test_power      (on a PC, no robot needed)
#include <cstdio>
#include <cstdlib>
#include <initializer_list>
#include "MomooPocket/power.h"
static int bad = 0;
#define CHECK(c) do { if (!(c)) { printf("FAILED line %d: %s\n", __LINE__, #c); bad++; } } while (0)
static float noise() { return (rand() % 2001 - 1000) / 1000.0f; }
// what the pin sees: 1 % resistors, 3.0-3.35 V touch level, a few mV of noise
struct Pin { float a = 1 + .01f * noise(), b = 1 + .01f * noise(), vt = 3.0f + (rand() % 36) / 100.0f;
  float mv(float bat, bool t) { return 1000 * (0.2f * bat * a + (t ? 0.4f * vt * b : 0)) + 8 * noise(); } };
static void run(Power& p, Pin& q, float bat, bool t, bool calm, float s) { for (int i = 0; i < s * 50; i++) p.update(q.mv(bat, t), calm, 0.02f); }
int main() {
  for (int k = 0; k < 300; k++) {
    Pin q;
    for (float bat : {0.0f, 3.0f, 3.5f, 4.0f, 4.25f}) {               // touch is right at every battery voltage, USB-only included
      Power p; run(p, q, bat, 0, 1, 1); CHECK(!p.touch); run(p, q, bat, 1, 1, .5f); CHECK(p.touch); run(p, q, bat, 0, 1, .5f); CHECK(!p.touch);
      if (bat > 0) CHECK(p.volts > bat - .12f && p.volts < bat + .12f);
    }
    { Power p; run(p, q, 4.0f, 0, 1, 60); run(p, q, 3.3f, 0, 0, 120); CHECK(p.level == Power::OK); }      // half a volt of sag while walking: fine
    { Power p; run(p, q, 0, 0, 1, 120); CHECK(p.level == Power::OK && p.percent() == -1); }                // USB only
    { Power p; for (int i = 0; i < 100; i++) run(p, q, 3.9f, i & 1, 1, .4f); CHECK(p.level == Power::OK); CHECK(p.volts > 3.7f); }   // being petted
    { Power p; run(p, q, 3.50f, 0, 1, 60); CHECK(p.level == Power::LOW_BATT); run(p, q, 3.30f, 0, 1, 60); CHECK(p.level == Power::EMPTY); run(p, q, 3.1f, 0, 1, 60); CHECK(p.level == Power::CUTOFF); }
    { Power p; run(p, q, 3.9f, 0, 1, 20); run(p, q, 2.8f, 0, 0, 10); CHECK(p.level == Power::EMPTY); }   // collapses under load
    { Power p; run(p, q, 4.2f, 0, 1, 30); CHECK(p.percent() > 90); }
  }
  printf(bad ? "%d checks failed\n" : "battery and touch logic: OK\n", bad); return bad != 0;
}
