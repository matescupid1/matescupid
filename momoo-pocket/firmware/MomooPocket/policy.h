// Runs the skills learned in the simulator. Plain C++ (no Arduino), so the same file is
// compiled and compared with the simulator on a PC (sim/test_robot_brain.py).
#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>

enum Joint { J_NECK, J_SHO_L, J_SHO_R, J_HIP_L, J_ANK_L, J_HIP_R, J_ANK_R, NJ };
const int HIST = 3, FRAME = 6 + NJ, NOBS = FRAME * HIST + 4, HMAX = 64;
const float DT = 0.02f, TWO_PI_F = 6.28318530718f;

struct Gait { float freq, hip, ankle, lean, phase, hold, turn, off, pivot, shift; };
const int NGAIT = sizeof(Gait) / sizeof(float);
enum Kind { K_STAND, K_WALK, K_MOTION };

static inline float clipf(float v, float a, float b) { return v < a ? a : (v > b ? b : v); }

struct Skill {               // points into a policy.bin in flash or RAM (4-byte aligned)
  char name[24] = "";
  int kind = 0, h1 = 0, h2 = 0, nkeys = 0;
  bool loop = true, linear = false;
  float T = 0, cmdV = 0, cmdW = 0, vmax = 1, wmax = 1, lowpass = 1;
  Gait gait;
  const float *scale = 0, *lo = 0, *hi = 0, *kt = 0, *kq = 0, *mean = 0, *std_ = 0, *w1 = 0, *b1 = 0, *w2 = 0, *b2 = 0, *w3 = 0, *b3 = 0;

  bool load(const void* data, uint32_t bytes) {
    const uint8_t* p = (const uint8_t*)data;
    if (bytes < 64 || memcmp(p, "MOMO", 4)) return false;
    int32_t ver, h[8];
    memcpy(&ver, p + 4, 4); memcpy(name, p + 8, 24); name[23] = 0;
    if (!name[0]) return false;
    for (const char* c = name; *c; c++) if (!((*c >= 'a' && *c <= 'z') || (*c >= '0' && *c <= '9') || *c == '_')) return false;
    memcpy(h, p + 32, 32);
    if (ver != 2 || h[0] < 0 || h[0] > 2 || h[1] != NJ || h[2] != HIST || h[3] != NOBS) return false;
    kind = h[0]; h1 = h[4]; h2 = h[5]; nkeys = h[6]; loop = h[7] & 1; linear = h[7] & 2;
    if (h1 < 1 || h1 > HMAX || h2 < 1 || h2 > HMAX || nkeys < 0 || nkeys > 400 || (kind == K_MOTION && nkeys < 2)) return false;
    uint32_t n = 6 + NGAIT + 3 * NJ + nkeys * (1 + NJ) + 2 * NOBS + h1 * (NOBS + 1) + h2 * (h1 + 1) + NJ * (h2 + 1);
    if (bytes != 64 + 4 * n) return false;
    const float* f = (const float*)(p + 64);
    T = f[0]; cmdV = f[1]; cmdW = f[2]; vmax = f[3]; wmax = f[4]; lowpass = f[5]; f += 6;
    memcpy(&gait, f, sizeof(Gait)); f += NGAIT;
    scale = f; f += NJ; lo = f; f += NJ; hi = f; f += NJ;
    kt = f; f += nkeys; kq = f; f += nkeys * NJ;
    mean = f; f += NOBS; std_ = f; f += NOBS;
    w1 = f; f += h1 * NOBS; b1 = f; f += h1; w2 = f; f += h2 * h1; b2 = f; f += h2; w3 = f; f += NJ * h2; b3 = f;
    return kind != K_MOTION || T > 0.05f;
  }
};

class Brain {
 public:
  const Skill* sk = 0;
  float target[NJ] = {0}, last[NJ] = {0}, t = 0, phase = 0, v = 0, w = 0, vs = 0, ws = 0, head = 0;
  Gait gait;                 // the robot's own version of the rhythm (it practises these numbers)

  void start(const Skill* s, const Gait* own = 0) {     // targets and last action carry over: no jerk
    sk = s; gait = own ? *own : s->gait; t = 0; phase = 0;
    v = s->cmdV; w = s->cmdW; vs = ws = head = 0;
  }
  void command(float vel, float turn) { if (sk && sk->kind == K_WALK) { v = clipf(vel, -sk->vmax, sk->vmax); w = clipf(turn, -sk->wmax, sk->wmax); } }
  void resetHistory() { primed = false; memset(last, 0, sizeof(last)); }

  // g: gravity direction in the body (0,0,-1 when upright), gyro rad/s; x forward, y left, z up
  void sense(const float g[3], const float gyro[3]) {
    float f[FRAME];
    for (int i = 0; i < 3; i++) { f[i] = g[i]; f[3 + i] = gyro[i] * 0.25f; }
    memcpy(f + 6, last, sizeof(last));
    if (!primed) { for (int k = 0; k < HIST; k++) memcpy(hist + k * FRAME, f, sizeof(f)); primed = true; return; }
    memmove(hist, hist + FRAME, sizeof(float) * FRAME * (HIST - 1));
    memcpy(hist + FRAME * (HIST - 1), f, sizeof(f));
  }

  const float* step() {      // call 50 times a second, after sense(); returns joint angles (rad)
    float o[NOBS], a1[HMAX], a2[HMAX], ph = phase, on = 1;
    memcpy(o, hist, sizeof(hist));
    if (sk->kind == K_MOTION) ph = TWO_PI_F * fmodf(t, sk->T) / sk->T;
    else on = sk->kind == K_WALK ? moving(v, w) : 0;
    o[NOBS - 4] = v / sk->vmax; o[NOBS - 3] = w / sk->wmax; o[NOBS - 2] = on * sinf(ph); o[NOBS - 1] = on * cosf(ph);
    for (int i = 0; i < NOBS; i++) o[i] = clipf((o[i] - sk->mean[i]) / sk->std_[i], -10, 10);
    layer(o, NOBS, sk->w1, sk->b1, a1, sk->h1, true);
    layer(a1, sk->h1, sk->w2, sk->b2, a2, sk->h2, true);
    float ref[NJ];
    layer(a2, sk->h2, sk->w3, sk->b3, last, NJ, false);
    vs += (v - vs) * 0.05f; ws += (w - ws) * 0.05f;          // soft starts and stops
    head = clipf(0.97f * head + (hist[FRAME * (HIST - 1) + 5] * 4 - ws) * DT, -0.6f, 0.6f);
    reference(ref);
    for (int i = 0; i < NJ; i++) {
      last[i] = clipf(last[i], -1, 1);
      float goal = clipf(ref[i] + last[i] * sk->scale[i], sk->lo[i], sk->hi[i]);
      target[i] += (goal - target[i]) * sk->lowpass;
    }
    t += DT;
    phase = fmodf(phase + TWO_PI_F * gait.freq * DT, TWO_PI_F);
    return target;
  }

 private:
  float hist[FRAME * HIST]; bool primed = false;
  float moving(float v, float w) const { return clipf((fabsf(v) / sk->vmax + fabsf(w) / sk->wmax) * 2.5f, 0, 1); }
  static void layer(const float* x, int n, const float* W, const float* b, float* y, int m, bool act) {
    for (int i = 0; i < m; i++) {
      float s = b[i];
      const float* r = W + i * n;
      for (int j = 0; j < n; j++) s += r[j] * x[j];
      y[i] = act ? tanhf(s) : s;
    }
  }
  void reference(float* q) const {          // where the joints should be at the next step
    for (int i = 0; i < NJ; i++) q[i] = 0;
    if (sk->kind == K_WALK) {
      float s = vs / sk->vmax, tw = ws / sk->wmax, mv = moving(vs, ws);
      float both = fabsf(s) + fabsf(tw), c = fabsf(tw) / (both > 1e-3f ? both : 1e-3f);      // 0 = walking, 1 = turning on the spot
      float ph = phase + TWO_PI_F * gait.freq * DT, k = tanhf(gait.hold);
      float si = tanhf(gait.hold * sinf(ph)) / k, sa = tanhf(gait.hold * sinf(ph + gait.phase + gait.shift * c)) / k;
      float rock = gait.ankle + (gait.pivot - gait.ankle) * c;
      q[J_HIP_L] = -(gait.hip * s - gait.turn * tw) * si + gait.off * mv;
      q[J_HIP_R] = (gait.hip * s + gait.turn * tw) * si + gait.off * mv;
      q[J_ANK_L] = mv * (rock * sa + gait.lean);    q[J_ANK_R] = mv * (rock * sa - gait.lean);
      q[J_SHO_L] = 0.4f * s * si;                   q[J_SHO_R] = -0.4f * s * si;
      q[J_NECK] = -head;                                  // the head stays forward while the body swings
    } else if (sk->kind == K_MOTION) {
      float tt = t + DT; tt = sk->loop ? fmodf(tt, sk->T) : (tt < sk->T ? tt : sk->T);
      int i = 0;
      while (i < sk->nkeys - 2 && sk->kt[i + 1] <= tt) i++;
      float d = sk->kt[i + 1] - sk->kt[i], a = d > 0 ? clipf((tt - sk->kt[i]) / d, 0, 1) : 0;
      if (!sk->linear) a = 0.5f - 0.5f * cosf(3.14159265f * a);
      for (int j = 0; j < NJ; j++) q[j] = sk->kq[i * NJ + j] * (1 - a) + sk->kq[(i + 1) * NJ + j] * a;
    }
  }
};

// Tilt from accelerometer + gyro, in robot axes, whatever way round the sensor board is glued in.
class Tilt {
 public:
  float R[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};      // robot = R * sensor
  float up[3] = {0, 0, 1}, bias[3] = {0, 0, 0}, gyro[3] = {0, 0, 0};
  bool first = true;
  // two-step calibration: accelerometer standing straight, then tipped onto its nose ~30 degrees
  bool calibrate(const float still[3], const float nose[3]) {
    float z[3], u[3], x[3], n1 = norm(still), n2 = norm(nose);
    if (n1 < 1e-3f || n2 < 1e-3f) return false;
    for (int i = 0; i < 3; i++) { z[i] = still[i] / n1; u[i] = nose[i] / n2; }
    float d = u[0] * z[0] + u[1] * z[1] + u[2] * z[2];
    for (int i = 0; i < 3; i++) x[i] = -(u[i] - d * z[i]);
    float nx = norm(x);
    if (nx < 0.2f) return false;                   // hardly tipped: ask again
    for (int i = 0; i < 3; i++) x[i] /= nx;
    float y[3] = {z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]};
    memcpy(R, x, 12); memcpy(R + 3, y, 12); memcpy(R + 6, z, 12);
    first = true;
    return true;
  }
  void update(const float acc[3], const float gyr[3], float dt) {   // any acc unit, gyro rad/s
    float a[3], w[3], n = norm(acc);
    for (int i = 0; i < 3; i++) w[i] = gyr[i] - bias[i];
    rot(acc, a); rot(w, gyro);
    if (n < 1e-3f) return;
    if (first) { for (int i = 0; i < 3; i++) up[i] = a[i] / n; first = false; return; }
    // the world's up direction turns opposite to the body
    float c[3] = {up[1] * gyro[2] - up[2] * gyro[1], up[2] * gyro[0] - up[0] * gyro[2], up[0] * gyro[1] - up[1] * gyro[0]};
    for (int i = 0; i < 3; i++) up[i] += c[i] * dt;
    for (int i = 0; i < 3; i++) up[i] += 0.02f * (a[i] / n - up[i]);
    float m = norm(up);
    for (int i = 0; i < 3; i++) up[i] /= m;
  }
  static float norm(const float* v) { return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }
 private:
  void rot(const float* v, float* o) const { for (int i = 0; i < 3; i++) o[i] = R[3 * i] * v[0] + R[3 * i + 1] * v[1] + R[3 * i + 2] * v[2]; }
};
