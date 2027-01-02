// Battery and touch on ONE pin. The XIAO has 11 pins and Momoo needs 12 signals, so four equal 100k resistors add them up:
//
//   battery rail (after the switch) --[100k]--[100k]--+
//   touch sensor I/O -----------------------[100k]----+---- D10
//   GND ------------------------------------[100k]----+     (and a 100 nF capacitor from D10 to GND)
//
// D10 then sees 0.2 x battery (0 - 0.84 V) plus 0.4 x 3.3 V = 1.32 V while touched: the two can never be mixed up.
// No Arduino code in here, so test_power.cpp can check it on a PC.
#pragma once

struct Power {
  enum Level { OK, LOW_BATT, EMPTY, CUTOFF };
  // volts, measured while the motors rest: under load a small battery sags by half a volt and would look empty
  static constexpr float V_LOW = 3.60f, V_EMPTY = 3.40f, V_CUTOFF = 3.20f, V_SAG = 2.95f, V_PRESENT = 2.5f;

  bool touch = false;
  float volts = 0, rest = 0;          // now / while standing still (0 = no battery seen: USB only, or resistors missing)
  int level = OK;

  // mv: millivolts at D10, calm: motors have been resting for a few seconds
  void update(float mv, bool calm, float dt) {
    bool t = mv > 1080;
    if (t != touch) { touch = t; settle = 0.1f; }           // the capacitor needs a moment after a change
    if (settle > 0) { settle -= dt; return; }
    float v = (mv - (touch ? 1320 : 0)) * 0.005f;
    if (touch) return;                                       // the touch level is only known roughly: wait for the release
    volts = volts == 0 ? v : volts + dt / 0.5f * (v - volts);
    if (volts < V_PRESENT) { rest = 0; for (float& x : below) x = 0; return; }
    if (calm) rest = rest == 0 ? volts : rest + dt / 5.0f * (volts - rest);
    bool sure = calm && rest > 0;
    hold(0, sure && rest < V_LOW, 20, LOW_BATT, dt);
    hold(1, sure && rest < V_EMPTY, 15, EMPTY, dt);
    hold(2, volts < V_SAG, 3, EMPTY, dt);                    // collapses while moving: worn out or too weak a battery
    hold(3, sure && rest < V_CUTOFF, 15, CUTOFF, dt);
  }
  int percent() const {                                      // rough, from the resting voltage
    if (rest == 0) return -1;
    static const float V[] = {3.40f, 3.60f, 3.70f, 3.80f, 3.95f, 4.15f};
    static const int P[] = {0, 10, 25, 50, 75, 100};
    if (rest <= V[0]) return 0;
    for (int i = 1; i < 6; i++) if (rest < V[i]) return (int)(P[i - 1] + (P[i] - P[i - 1]) * (rest - V[i - 1]) / (V[i] - V[i - 1]));
    return 100;
  }

 private:
  float settle = 0, below[4] = {0, 0, 0, 0};
  void hold(int i, bool bad, float seconds, int lv, float dt) {     // the level only goes down: charging happens switched off
    below[i] = bad ? below[i] + dt : 0;
    if (below[i] > seconds && level < lv) level = lv;
  }
};
