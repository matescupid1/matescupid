/*
  Momoo Pocket - firmware for the XIAO ESP32S3 Sense.

   * runs the walking / balancing / dancing / getting-up brains learned in the simulator, 50 times a second
   * keeps practising in real life: walks to a wall and back, keeps the rhythm changes that help
   * learns which tricks you like (a pat on the head is the reward)
   * animated face, touch, hearing, distance; phone page on its own Wi-Fi "Momoo" (password momoo1234)
   * watches its battery and its temperature, naps when nobody is there
   * with the Hub on your laptop: understands speech, answers, and downloads newly learned skills

  Arduino IDE: board "XIAO_ESP32S3", Tools > PSRAM "OPI PSRAM".
  Libraries: Adafruit SSD1306 (+ GFX), VL53L0X by Pololu.  ESP32 boards 2.0.17 or 3.x.
*/
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <ArduinoOTA.h>
#include <HTTPClient.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <VL53L0X.h>
#include <WebServer.h>
#include <WiFi.h>
#include <Wire.h>
#include <esp_timer.h>
#include "policy.h"
#include "power.h"
#include "skills_data.h"
#include "page.h"
#if ESP_ARDUINO_VERSION_MAJOR >= 3
#include <ESP_I2S.h>
I2SClass mic;
#else
#include <driver/i2s.h>
#endif

// ------------------------------------------------------------------ change these if you like
const char* WIFI_NAME = "Momoo";                // Momoo's own Wi-Fi. Anyone who knows the password can drive it
const char* WIFI_PASS = "momoo1234";            // at least 8 characters; also the password for updates over Wi-Fi
const unsigned long NAP_AFTER = 180000;         // ms without company until it rests its motors

// ------------------------------------------------------------------ pins
//                    neck shoL shoR hipL ankL hipR ankR   -> D7 D9 D8 D1 D3 D0 D2
const int SERVO_PIN[NJ] = {44, 8, 7, 2, 4, 1, 3};
const int PIN_SDA = 5, PIN_SCL = 6, PIN_BUZZ = 43, MIC_CLK = 42, MIC_DATA = 41;      // D4, D5, D6, microphone on the board
const int PIN_SENSE = 9;                        // D10: touch and battery voltage together, see power.h
const int ON_ORDER[NJ] = {J_HIP_L, J_HIP_R, J_ANK_L, J_ANK_R, J_SHO_L, J_SHO_R, J_NECK};
const char* SERVO_NAME[NJ] = {"Neck", "Left arm", "Right arm", "Left hip", "Left ankle", "Right hip", "Right ankle"};
const char* SERVO_TEST[NJ] = {"head turns to its left", "arm swings backward", "arm swings backward", "leg swings backward",
                              "body leans to its left", "leg swings backward", "body leans to its left"};
const int8_t MOUNT[NJ] = {1, 1, -1, -1, 1, 1, 1};         // which way each servo faces in the body

Adafruit_SSD1306 oled(128, 64, &Wire, -1);
VL53L0X tof;
Preferences prefs;
WebServer server(80);
bool oledOK = false, imuOK = false, tofOK = false, micOK = false;

// ------------------------------------------------------------------ saved settings
struct Setup { int8_t trim[NJ]; int8_t flip[NJ]; float R[9]; uint8_t calibrated, screenFlip, design, stayDown; } cfg;
const uint8_t DESIGN = 2;                      // legs that swing; settings saved for the older twisting legs are not used
Gait gait;  float gaitBest = -1, sigma = 0.5f;  int trials = 0;  float lastSpeed = 0;
String wifiName, wifiPass, hubUrl;

void saveSetup() { prefs.begin("momoo", false); prefs.putBytes("cfg", &cfg, sizeof(cfg)); prefs.end(); }
void saveGait() {
  prefs.begin("momoo", false);
  prefs.putBytes("gait", &gait, sizeof(gait)); prefs.putFloat("gbest", gaitBest); prefs.putFloat("sigma", sigma); prefs.putInt("trials", trials);
  prefs.end();
}

// ------------------------------------------------------------------ skills
const int MAX_SKILLS = 32;
struct Slot { Skill sk; uint8_t* ram = 0; float like = 0.2f; uint16_t times = 0; };
Slot slots[MAX_SKILLS];
volatile int nSkills = 0;
int iStand = -1, iWalk = -1;

int findSkill(const char* n) { for (int i = 0; i < nSkills; i++) if (!strcmp(slots[i].sk.name, n)) return i; return -1; }

// ------------------------------------------------------------------ shared between the two loops
SemaphoreHandle_t lock;                        // guards brain + slots
Brain brain;
Tilt tilt;
volatile bool servosOn = false, fallen = false, rising = false;      // rising: getting up by itself
volatile int testServo = -1, wantServos = 0;      // wantServos: 1 on, -1 off
volatile unsigned long testUntil = 0;
volatile float distCm = -1, wobble = 0;
Power power;                                   // battery and touch, updated by the 50 Hz loop
volatile bool napping = false, tooHot = false;
float chipTemp = 0;
bool dipped = false;                           // the last restart came from a voltage dip
volatile unsigned long ctrlMaxUs = 0;
float accRaw[3], leanFwd = 0, leanLeft = 0;    // for the page
int playing = -1;
unsigned long playUntil = 0;

struct Lock { Lock() { xSemaphoreTake(lock, portMAX_DELAY); } ~Lock() { xSemaphoreGive(lock); } };

void play(int i, float seconds) {              // 0 = until something else is asked
  if (i < 0 || i >= nSkills) return;
  Lock l;
  brain.start(&slots[i].sk, i == iWalk ? &gait : 0);
  playing = i;
  playUntil = seconds > 0 ? millis() + (unsigned long)(seconds * 1000) : 0;
}
bool canWalk() { return imuOK && cfg.calibrated && iWalk >= 0 && !fallen && servosOn && power.level < Power::EMPTY && !tooHot; }
void drive(float v, float w, float seconds) {   // -1..1 of full speed
  if (!canWalk()) return;
  // Feet this close together cannot turn on the spot, so every turn is a small walking curve (as in the simulator).
  v = clipf(v, -0.8f, 1); w = clipf(w, -0.55f, 0.55f);
  if (v < -0.1f || fabsf(w) < 0.08f) w = 0; else v = clipf(v, 0.45f, 0.6f);
  if (playing != iWalk) play(iWalk, seconds);
  Lock l;
  playUntil = millis() + (unsigned long)(seconds * 1000);
  brain.command(v * slots[iWalk].sk.vmax, w * slots[iWalk].sk.wmax);
}

bool addSkill(const void* data, uint32_t n, uint8_t* ram) {
  Skill s;
  if (!s.load(data, n)) return false;
  Lock l;
  int i = findSkill(s.name);
  if (i < 0) { if (nSkills >= MAX_SKILLS) return false; i = nSkills; }
  uint8_t* old = slots[i].ram;
  bool live = brain.sk == &slots[i].sk;
  slots[i].sk = s; slots[i].ram = ram;
  if (i == nSkills) nSkills = nSkills + 1;
  if (live) brain.start(&slots[i].sk, i == iWalk ? &gait : 0);
  free(old);
  if (!strcmp(s.name, "stand")) iStand = i;
  if (!strcmp(s.name, "walk")) iWalk = i;
  return true;
}
bool loadSkillFile(const String& path) {
  File f = LittleFS.open(path, "r");
  if (!f) return false;
  uint32_t n = f.size();
  uint8_t* b = n < 200000 ? (uint8_t*)(psramFound() ? ps_malloc(n) : malloc(n)) : 0;
  bool ok = b && f.read(b, n) == (int)n && addSkill(b, n, b);
  if (!ok) free(b);
  f.close();
  return ok;
}

// ------------------------------------------------------------------ servos
#if ESP_ARDUINO_VERSION_MAJOR >= 3
void pwmAttach(int i) { ledcAttach(SERVO_PIN[i], 50, 14); }
void pwmWrite(int i, uint32_t d) { ledcWrite(SERVO_PIN[i], d); }
#else
void pwmAttach(int i) { ledcSetup(i, 50, 14); ledcAttachPin(SERVO_PIN[i], i); }
void pwmWrite(int i, uint32_t d) { ledcWrite(i, d); }
#endif
bool servoLive[NJ] = {0};
void writeServo(int i, float rad) {
  float deg = 90 + (rad * 57.29578f) * MOUNT[i] * (cfg.flip[i] ? -1 : 1) + cfg.trim[i];
  float us = 500 + 2000 * clipf(deg, 0, 180) / 180;
  pwmWrite(i, (uint32_t)(us / 20000.0f * 16384));
}
void servosRelax() { servosOn = false; for (int i = 0; i < NJ; i++) servoLive[i] = false; delay(25); for (int i = 0; i < NJ; i++) pwmWrite(i, 0); }
void servosStart() {                            // one after another: seven at once can reset the board
  for (int k = 0; k < NJ; k++) { servoLive[ON_ORDER[k]] = true; delay(180); }
  servosOn = true;
}
void wake() { if (napping) { napping = false; servosStart(); } }

// ------------------------------------------------------------------ buzzer
// toggled from a timer instead of LEDC: in NOVA the buzzer shared a PWM timer with the neck servo
esp_timer_handle_t buzzTimer;
volatile bool buzzState = false;
volatile unsigned long deafUntil = 0;          // do not react to its own beeps and servo noise
void buzzTick(void*) { buzzState = !buzzState; digitalWrite(PIN_BUZZ, buzzState); }
void toneOn(int f) { deafUntil = millis() + 5000; esp_timer_stop(buzzTimer); esp_timer_start_periodic(buzzTimer, 500000 / f); }
void toneOff() { deafUntil = millis() + 350; esp_timer_stop(buzzTimer); digitalWrite(PIN_BUZZ, LOW); }

// ------------------------------------------------------------------ face
enum Mood { M_NORMAL, M_HAPPY, M_SLEEPY, M_SURPRISED, M_LOVE, M_FOCUS, M_SAD, M_SHY, N_MOODS };
volatile int mood = M_NORMAL;
char caption[24] = "";
volatile unsigned long captionUntil = 0;
float gazeX = 0, gazeY = 0, gazeTX = 0, gazeTY = 0;

void setMood(int m, const char* cap = 0, unsigned long ms = 2500) {
  mood = m;
  if (cap) { strncpy(caption, cap, sizeof(caption) - 1); captionUntil = millis() + ms; }
}
void drawHeart(int x, int y, int s) {
  oled.fillCircle(x - s / 2, y - s / 3, s / 2, 1); oled.fillCircle(x + s / 2, y - s / 3, s / 2, 1);
  oled.fillTriangle(x - s, y - s / 4, x + s, y - s / 4, x, y + s, 1);
}
void drawFace() {
  static unsigned long nextBlink = 0, blinkStart = 0, nextGlance = 0;
  unsigned long now = millis();
  int md = mood;
  if (now > nextBlink) { blinkStart = now; nextBlink = now + 2500 + esp_random() % 3500; }
  if (now > nextGlance) {
    gazeTX = md == M_NORMAL ? ((int)(esp_random() % 5) - 2) * 6 : 0; gazeTY = md == M_NORMAL ? ((int)(esp_random() % 3) - 1) * 4 : 0;
    nextGlance = now + 1200 + esp_random() % 2500;
  }
  gazeX += (gazeTX - gazeX) * 0.4f; gazeY += (gazeTY - gazeY) * 0.4f;
  float open = now - blinkStart < 180 ? 0.15f : 1;
  oled.clearDisplay();
  int cy = 28 + (int)gazeY, w = 28, h = max(3, (int)(34 * open));
  for (int s = -1; s <= 1; s += 2) {
    int cx = 64 + s * 27 + (int)gazeX;
    switch (md) {
      case M_HAPPY: oled.fillCircle(cx, cy + 6, 15, 1); oled.fillRect(cx - 16, cy + 6, 33, 18, 0); oled.fillCircle(cx, cy + 10, 10, 0); break;
      case M_SLEEPY: oled.fillRoundRect(cx - w / 2, cy + 4, w, 5, 2, 1); break;
      case M_SURPRISED: oled.fillCircle(cx, cy, 16, 1); oled.fillCircle(cx, cy, 7, 0); break;
      case M_LOVE: drawHeart(cx, cy, 14); break;
      case M_FOCUS: oled.fillRoundRect(cx - w / 2, cy - 5, w, max(3, (int)(12 * open)), 4, 1); break;
      case M_SAD: oled.fillRoundRect(cx - w / 2, cy - h / 2, w, h, 9, 1);
        oled.fillTriangle(cx - w / 2 - 1, cy - 18, cx + w / 2 + 1, cy - 18, s < 0 ? cx - w / 2 - 1 : cx + w / 2 + 1, cy - 3, 0); break;
      default: oled.fillRoundRect(cx - w / 2, cy - h / 2, w, h, 11, 1);            // big round toddler eyes
        if (open == 1) { oled.fillCircle(cx + 6, cy - 9, 4, 0); oled.fillCircle(cx - 5, cy + 8, 2, 0); }
    }
    if (md == M_HAPPY || md == M_LOVE || md == M_SHY) for (int k = 0; k < 3; k++) oled.drawLine(64 + s * 50 + k * 4 - 4, 50, 64 + s * 50 + k * 4 - 6, 54, 1);   // blush
  }
  if (now < captionUntil) { oled.setTextSize(1); oled.setTextColor(1); oled.setCursor(0, 56); oled.print(caption); }
}
// The screen takes 25 ms to refresh; sent in 8 strips so balancing never waits for it.
void sendStrip(int page) {
  uint8_t* buf = oled.getBuffer() + page * 128;
  const uint8_t cmd[] = {0x00, 0x21, 0, 127, 0x22, (uint8_t)page, (uint8_t)page};
  Wire.beginTransmission(0x3C); Wire.write(cmd, sizeof(cmd)); Wire.endTransmission();
  for (int i = 0; i < 128; i += 32) { Wire.beginTransmission(0x3C); Wire.write(0x40); Wire.write(buf + i, 32); Wire.endTransmission(); }
}

// ------------------------------------------------------------------ tilt sensor
void mpuWrite(uint8_t r, uint8_t v) { Wire.beginTransmission(0x68); Wire.write(r); Wire.write(v); Wire.endTransmission(); }
bool mpuBegin() {
  Wire.beginTransmission(0x68);
  if (Wire.endTransmission()) return false;
  mpuWrite(0x6B, 1); mpuWrite(0x1A, 3); mpuWrite(0x1B, 0x08); mpuWrite(0x1C, 0x08);      // 44 Hz filter, 500 deg/s, 4 g
  return true;
}
bool mpuRead(float a[3], float w[3]) {
  Wire.beginTransmission(0x68); Wire.write(0x3B);
  if (Wire.endTransmission(false) || Wire.requestFrom(0x68, 14) != 14) return false;
  int16_t v[7];
  for (int i = 0; i < 7; i++) { int hi = Wire.read(); v[i] = (int16_t)((hi << 8) | Wire.read()); }
  for (int i = 0; i < 3; i++) { a[i] = v[i] / 8192.0f; w[i] = v[4 + i] / 65.5f * 0.0174533f; }
  return true;
}

// ------------------------------------------------------------------ 50 Hz loop: balance, servos, face
// Everything on the I2C wires happens here and nowhere else.
void controlLoop(void*) {
  TickType_t wake = xTaskGetTickCount();
  int strip = 0, biasN = 0, badImu = 0;
  float biasSum[3] = {0}, prev[3] = {0};
  unsigned long fallT = 0, upT = 0, tofT = 0, imuRetry = 0, busyT = 0;
  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(20));
    unsigned long us = micros();
    float a[3], w[3];
    bool got = imuOK && mpuRead(a, w);
    if (got) {
      badImu = 0;
      if (biasN < 50) {                          // first second lying still: learn the gyro's zero
        float mv = fabsf(w[0] - prev[0]) + fabsf(w[1] - prev[1]) + fabsf(w[2] - prev[2]);
        if (mv > 0.1f) { biasN = 0; memset(biasSum, 0, sizeof(biasSum)); }
        else { for (int i = 0; i < 3; i++) biasSum[i] += w[i]; if (++biasN == 50) for (int i = 0; i < 3; i++) tilt.bias[i] = biasSum[i] / 50; }
        memcpy(prev, w, sizeof(w));
      }
      for (int i = 0; i < 3; i++) accRaw[i] += 0.1f * (a[i] - accRaw[i]);
      tilt.update(a, w, DT);
      leanFwd = -asinf(clipf(tilt.up[0], -1, 1)) * 57.3f; leanLeft = -asinf(clipf(tilt.up[1], -1, 1)) * 57.3f;
      wobble += 0.02f * (sqrtf(tilt.gyro[0] * tilt.gyro[0] + tilt.gyro[1] * tilt.gyro[1]) - wobble);
    } else if (imuOK && ++badImu > 25) imuOK = false;
    if (!imuOK && millis() > imuRetry) { imuRetry = millis() + 2000; if (mpuBegin()) { imuOK = true; badImu = 0; tilt.first = true; } }

    unsigned long now = millis();
    {
      uint32_t mv = 0;
      for (int i = 0; i < 4; i++) mv += analogReadMilliVolts(PIN_SENSE);
      if (servosOn && (playing != iStand || rising)) busyT = now;
      power.update(mv / 4.0f, now - busyT > 4000, DT);
      if (power.level == Power::CUTOFF) {        // save the battery: everything off until the switch is turned off and on again
        for (int i = 0; i < NJ; i++) pwmWrite(i, 0);
        Wire.beginTransmission(0x3C); Wire.write(0); Wire.write(0xAE); Wire.endTransmission();
        esp_deep_sleep_start();
      }
    }
    if (got && cfg.calibrated) {
      if (tilt.up[2] < 0.55f) { upT = now; if (!fallT) fallT = now; if (now - fallT > 150) fallen = true; }
      else { fallT = 0; if (tilt.up[2] < 0.93f) upT = now; else if (fallen && now - upT > 1500) fallen = false; }
    }
    {
      Lock l;
      if (brain.sk) {
        if (playUntil && now > playUntil) { playUntil = 0; playing = iStand; brain.start(&slots[iStand].sk); }
        if (fallen && !rising && playing != iStand) { playUntil = 0; playing = iStand; brain.start(&slots[iStand].sk); }
        bool useImu = got && cfg.calibrated;
        float g[3] = {0, 0, -1}, z[3] = {0, 0, 0};
        if (useImu) for (int i = 0; i < 3; i++) { g[i] = -tilt.up[i]; z[i] = tilt.gyro[i]; }
        brain.sense(g, z);
        const float* q = brain.step();
        for (int i = 0; i < NJ; i++) {
          if (!servoLive[i]) continue;
          float ang = q[i];
          if (fallen && !rising) { pwmWrite(i, 0); continue; }        // rest while lying down
          if (testServo >= 0) ang = (i == testServo && now < testUntil) ? 0.3f : 0;
          writeServo(i, ang);
        }
        if (testServo >= 0 && now > testUntil + 500) testServo = -1;
      }
    }
    if (oledOK) { if (strip == 0) drawFace(); sendStrip(strip); strip = (strip + 1) % 8; }
    if (tofOK && now > tofT && (tof.readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 7)) {
      uint16_t mm = tof.readRangeContinuousMillimeters();
      distCm = (mm > 1500 || mm < 15 || tof.timeoutOccurred()) ? -1 : mm / 10.0f;
      tofT = now + 40;
    }
    us = micros() - us;
    if (us > ctrlMaxUs) ctrlMaxUs = us;
  }
}

// ------------------------------------------------------------------ microphone (own loop)
const int RATE = 16000;
int16_t* clip = 0; int clipMax = 0; volatile int clipLen = 0;
volatile bool clipReady = false, heardSound = false, listenOn = true;
void micBegin() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  mic.setPinsPdmRx(MIC_CLK, MIC_DATA);
  micOK = mic.begin(I2S_MODE_PDM_RX, RATE, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO);
#else
  i2s_config_t c = {};
  c.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX | I2S_MODE_PDM);
  c.sample_rate = RATE; c.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT; c.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT;
  c.communication_format = I2S_COMM_FORMAT_STAND_I2S; c.dma_buf_count = 6; c.dma_buf_len = 512;
  i2s_pin_config_t p = {};
  p.mck_io_num = I2S_PIN_NO_CHANGE; p.bck_io_num = I2S_PIN_NO_CHANGE; p.ws_io_num = MIC_CLK; p.data_out_num = I2S_PIN_NO_CHANGE; p.data_in_num = MIC_DATA;
  micOK = i2s_driver_install(I2S_NUM_0, &c, 0, 0) == ESP_OK && i2s_set_pin(I2S_NUM_0, &p) == ESP_OK;
#endif
}
void micLoop(void*) {
  static int16_t b[512];
  float floorLvl = 300, dc = 0;
  int quiet = 0;
  bool rec = false;
  for (;;) {
    size_t got = 0;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    got = mic.readBytes((char*)b, sizeof(b));
#else
    i2s_read(I2S_NUM_0, b, sizeof(b), &got, portMAX_DELAY);
#endif
    int n = got / 2;
    if (!n) { delay(5); continue; }
    float s = 0;
    for (int i = 0; i < n; i++) { dc += 0.002f * (b[i] - dc); float v = (b[i] - dc) * 4; b[i] = (int16_t)clipf(v, -32000, 32000); s += v * v; }
    float lvl = sqrtf(s / n);
    bool loud = lvl > max(1200.0f, floorLvl * 3.5f);
    if (!loud) floorLvl = floorLvl * 0.99f + lvl * 0.01f;
    if (playing != iStand) deafUntil = max((unsigned long)deafUntil, millis() + 350);
    if (!listenOn || clipReady || millis() < deafUntil) { rec = false; quiet = 0; continue; }
    if (loud) { quiet = 0; if (!rec) { rec = true; clipLen = 0; heardSound = true; } } else quiet++;
    if (rec && clip) {
      int k = min(n, clipMax - clipLen);
      memcpy(clip + clipLen, b, k * 2); clipLen = clipLen + k;
    }
    if (rec && (quiet > 25 || !clip || clipLen >= clipMax)) { rec = false; if (clip && clipLen > RATE / 2 && hubUrl.length() && WiFi.status() == WL_CONNECTED) clipReady = true; }
  }
}

// ------------------------------------------------------------------ Hub (own loop, may wait on the network)
volatile bool hubReplied = false;
char hubMood[16], hubAction[28];
String field(const String& body, const char* key) {
  int a = body.startsWith(String(key) + "=") ? 0 : body.indexOf(String("\n") + key + "=");
  if (a < 0) return "";
  a = body.indexOf('=', a) + 1;
  int e = body.indexOf('\n', a);
  return body.substring(a, e < 0 ? body.length() : e);
}
void hubLoop(void*) {
  unsigned long nextSync = 0;
  for (;;) {
    delay(50);
    if (WiFi.status() != WL_CONNECTED || !hubUrl.length()) { clipReady = false; continue; }
    if (clipReady) {
      HTTPClient h; h.setConnectTimeout(3000); h.setTimeout(60000);
      if (h.begin(hubUrl + "/pocket/hear")) {
        h.addHeader("Content-Type", "application/octet-stream");       // raw 16-bit mono, 16 kHz
        int code = h.POST((uint8_t*)clip, clipLen * 2);
        if (code == 200) {
          String r = h.getString();
          strlcpy(hubMood, field(r, "emotion").c_str(), sizeof(hubMood)); strlcpy(hubAction, field(r, "action").c_str(), sizeof(hubAction));
          hubReplied = true;
        }
        h.end();
      }
      clipReady = false;
    }
    if (millis() > nextSync) {                                        // new skills learned on the laptop?
      nextSync = millis() + 60000;
      HTTPClient h; h.setConnectTimeout(3000);
      if (!h.begin(hubUrl + "/pocket/skills")) continue;
      String list = h.GET() == 200 ? h.getString() : "";
      h.end();
      int p = 0;
      while (p < (int)list.length()) {
        int e = list.indexOf('\n', p); if (e < 0) e = list.length();
        String ln = list.substring(p, e); p = e + 1;
        int sp = ln.indexOf(' ');
        if (sp < 1 || sp > 23) continue;
        String name = ln.substring(0, sp), stamp = ln.substring(sp + 1), mark = "/s/" + name + ".v";
        File m = LittleFS.open(mark, "r");
        String have = m ? m.readString() : ""; if (m) m.close();
        if (have == stamp) continue;
        HTTPClient d; d.setTimeout(15000);
        if (d.begin(hubUrl + "/pocket/skills/" + name) && d.GET() == 200) {
          String tmp = "/s/" + name + ".new", dst = "/s/" + name + ".bin";
          File f = LittleFS.open(tmp, "w");
          int wrote = d.writeToStream(&f); f.close();
          if (wrote > 0 && loadSkillFile(tmp)) { LittleFS.remove(dst); LittleFS.rename(tmp, dst); File v = LittleFS.open(mark, "w"); v.print(stamp); v.close(); setMood(M_HAPPY, "I learned something!"); }
          else LittleFS.remove(tmp);
        }
        d.end();
      }
    }
  }
}

// ------------------------------------------------------------------ helpers for the slow loop
volatile bool practising = false;
int cmdSkill = -1;
unsigned long lastInteraction = 0, nextIdle = 0;
void service(unsigned long ms) { unsigned long t0 = millis(); do { server.handleClient(); ArduinoOTA.handle(); delay(3); } while (millis() - t0 < ms); }
void beep(int f, int ms) { toneOn(f); service(ms); toneOff(); service(15); }
void chirp(bool happy) { if (happy) { beep(1319, 60); beep(1760, 90); } else { beep(660, 80); beep(440, 140); } }
void babble(int n) { for (int i = 0; i < n; i++) beep(700 + esp_random() % 900, 50 + esp_random() % 70); }      // toddler talk
bool touched() { return power.touch; }
bool waitTouch(unsigned long ms) { unsigned long t0 = millis(); while (millis() - t0 < ms) { if (touched()) return true; service(30); } return false; }
float skillSeconds(int i) { float T = slots[i].sk.T; return T < 1.6f ? 2 * T : T; }

// ------------------------------------------------------------------ getting up after a fall
// Which side it lies on picks the learned movement: from a side it first rolls onto its front.
bool lyingStill(unsigned long ms) {            // false = held in somebody's hand or still rolling
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    service(20);
    float g = 0; for (int i = 0; i < 3; i++) g += tilt.gyro[i] * tilt.gyro[i];
    if (g > 0.25f || touched()) return false;
  }
  return true;
}
void coolDown(unsigned long ms) {               // motors off for a while, standing (its gears hold it)
  play(iStand, 0); service(700);
  servosRelax(); setMood(M_SLEEPY, "Cooling down...", ms);
  unsigned long t0 = millis();
  while (millis() - t0 < ms && practising && !wantServos) service(50);
  if (!wantServos) servosStart();
}
const int GETUP_TRIES = 30;                    // it keeps trying, but something that holds it down must not cook the motors
bool getUp() {
  if (cfg.stayDown || !cfg.calibrated || !servosOn || !imuOK) return false;
  for (int tries = 0; tries < GETUP_TRIES && fallen && !wantServos && !cfg.stayDown && power.level < Power::EMPTY; tries++) {
    if (tries && tries % 5 == 0) {                                     // rest, so that the motors can cool down
      { Lock l; for (int k = 0; k < NJ; k++) servoLive[k] = false; }
      setMood(M_SLEEPY, "phew...", 20000); service(20000);
      if (cfg.stayDown || wantServos) return false;
    }
    int calm = 0;
    while (calm < 12 && fallen && !lyingStill(700)) calm++;
    if (!fallen) return true;
    if (calm >= 12) return false;
    setMood(M_FOCUS, "Hup!", 6000);
    for (int k = 0; k < NJ; k++) servoLive[k] = false;
    { Lock l; for (int k = 0; k < NJ; k++) brain.target[k] = 0; brain.resetHistory(); }
    play(iStand, 0); rising = true;
    for (int k = 0; k < NJ; k++) { servoLive[ON_ORDER[k]] = true; service(90); }     // motors on one after another
    service(200);                               // all joints are straight now: look which side it ended up on
    float x = tilt.up[0], y = tilt.up[1];       // where "up" is, seen from the body
    const char* n = fabsf(x) >= fabsf(y) ? (x < 0 ? "getup_front" : "getup_back") : (y < 0 ? "roll_left" : "roll_right");
    char second[16]; snprintf(second, sizeof(second), "%s2", n);
    int i = (tries & 1) ? findSkill(second) : -1;                    // what failed once often fails again: switch to the other way
    if (i < 0) i = findSkill(n);
    if (i < 0) { rising = false; return false; }
    play(i, slots[i].sk.T + 1.2f);
    unsigned long t0 = millis(), lim = (unsigned long)((slots[i].sk.T + 1.2f) * 1000);
    while (millis() - t0 < lim && servosOn && !wantServos) service(30);
    if (fallen && tilt.up[2] > 0.9f) service(1700);                                    // standing: give it time to settle
    rising = false;
    if (!fallen) { setMood(M_HAPPY, "I did it!", 3000); chirp(true); return true; }
    service(1200);                                                                     // let the motors cool a moment
  }
  return !fallen;
}

// ------------------------------------------------------------------ practising in real life
// Evolution: change the rhythm a little, walk, measure speed with the distance sensor, keep improvements.
const float KNOB_STEP[NGAIT] = {0.12f, 0.03f, 0.015f, 0.012f, 0.2f, 0.15f, 0.02f, 0.015f, 0.02f, 0.1f};
Gait mutate(const Gait& g) {
  Gait c = g; float *x = (float*)&c; const float* base = (const float*)&slots[iWalk].sk.gait;
  for (int i = 0; i < NGAIT; i++) {
    float u1 = (esp_random() + 1.0f) / 4294967297.0f, u2 = esp_random() / 4294967296.0f;
    x[i] += sqrtf(-2 * logf(u1)) * cosf(TWO_PI_F * u2) * KNOB_STEP[i] * sigma;
    x[i] = clipf(x[i], base[i] - 2 * KNOB_STEP[i], base[i] + 2 * KNOB_STEP[i]);      // stay near what the simulator knows
  }
  return c;
}
float meanDistance() { float s = 0; int n = 0; for (int i = 0; i < 12; i++) { service(50); float d = distCm; if (d > 0) { s += d; n++; } } return n >= 6 ? s / n : -1; }
float tryWalk(const Gait& g, bool& ok) {        // cm/s minus a penalty for wobbling; ok=false: not a fair try
  ok = false;
  drive(0, 0, 1.2f); service(1000);
  float d0 = meanDistance();
  if (d0 < 0) return 0;
  Gait keep = gait; gait = g;
  play(iWalk, 6); drive(1, 0, 5.0f);
  unsigned long t0 = millis(); float wob = 0; int n = 0;
  while (millis() - t0 < 5000 && practising && !fallen && !(distCm > 0 && distCm < 9)) { service(20); wob += wobble; n++; }
  float sec = (millis() - t0) / 1000.0f;
  gait = keep;
  if (!practising) { Lock l; brain.gait = gait; return 0; }   // you took over
  drive(0, 0, 1.5f);
  if (fallen) { ok = true; lastSpeed = 0; return -5; }
  service(900);
  float d1 = meanDistance();
  if (d1 < 0 || sec < 2) return 0;
  ok = true;
  lastSpeed = (d0 - d1) / sec;
  return lastSpeed - 0.4f * wob / max(1, n);
}
void practiseStep() {
  static unsigned long since = 0, last = 0;      // ten minutes of walking, then two minutes of rest
  if (millis() - last > 60000) since = millis();
  last = millis();
  if (power.level >= Power::LOW_BATT) { practising = false; play(iStand, 0); setMood(M_SAD, "I'm hungry", 5000); chirp(false); return; }
  if (!fallen && (millis() - since > 600000 || tooHot)) { coolDown(120000); since = last = millis(); return; }
  if (!canWalk() && !fallen) { practising = false; setMood(M_SAD, "Set me up first"); chirp(false); return; }
  if (fallen) {
    if (getUp()) return;
    setMood(M_SAD, "Help me up please", 60000); chirp(false);
    while (fallen && practising) service(100);
    setMood(M_FOCUS, "Thank you!"); service(1000);
    return;
  }
  setMood(M_FOCUS);
  float d = meanDistance();
  if (d < 0 || d > 110) { setMood(M_SURPRISED, "Show me a wall", 4000); beep(500, 120); waitTouch(4000); return; }
  if (d < 45) {                                  // back off on its own, so it can practise alone
    unsigned long t0 = millis();
    while (practising && !fallen && millis() - t0 < 12000 && !(distCm > 50)) { drive(-0.8f, 0, 1); service(200); }
    drive(0, 0, 1); service(900);
    if (meanDistance() < 25) { setMood(M_SURPRISED, "Give me some room", 4000); beep(500, 120); waitTouch(4000); return; }
  }
  bool ok;
  if (gaitBest < -0.5f || trials == 0) { float s = tryWalk(gait, ok); if (ok) { gaitBest = s; trials++; saveGait(); } return; }
  Gait c = mutate(gait);
  char b[22]; snprintf(b, sizeof(b), "Try %d", trials + 1); setMood(M_FOCUS, b);
  float s = tryWalk(c, ok);
  if (!ok) return;
  trials++;
  if (s > gaitBest + 0.15f) {                    // luck? It has to do it twice
    float s2 = tryWalk(c, ok);
    if (ok && (s + s2) / 2 > gaitBest) { gait = c; gaitBest = (s + s2) / 2; sigma = min(1.0f, sigma * 1.4f); setMood(M_HAPPY, "That was better!"); chirp(true); }
    else sigma = max(0.15f, sigma * 0.9f);
  } else { sigma = max(0.15f, sigma * 0.92f); gaitBest -= 0.02f; }      // floors change: old records fade slowly
  saveGait();
}

// ------------------------------------------------------------------ personality
void likesSave(int i) {
  prefs.begin("likes", false);
  char k[16]; snprintf(k, sizeof(k), "%.14s", slots[i].sk.name);
  float v[2] = {slots[i].like, (float)slots[i].times}; prefs.putBytes(k, v, 8); prefs.end();
}
void likesLoad() {
  prefs.begin("likes", true);
  for (int i = 0; i < nSkills; i++) {
    char k[16]; snprintf(k, sizeof(k), "%.14s", slots[i].sk.name);
    float v[2];
    if (prefs.isKey(k) && prefs.getBytes(k, v, 8) == 8) { slots[i].like = v[0]; slots[i].times = (uint16_t)v[1]; }
  }
  prefs.end();
}
bool isGetup(int i) { return !strncmp(slots[i].sk.name, "getup_", 6) || !strncmp(slots[i].sk.name, "roll_", 5); }
bool isTrick(int i) { return slots[i].sk.kind == K_MOTION && slots[i].sk.cmdV == 0 && !isGetup(i); }   // tricks stay in place: safe on a desk
int chooseTrick() {
  float w[MAX_SKILLS], sum = 0;
  for (int i = 0; i < nSkills; i++) sum += w[i] = isTrick(i) ? expf(slots[i].like / 0.35f) : 0;
  if (sum <= 0) return -1;
  float r = (esp_random() / 4294967296.0f) * sum;
  for (int i = 0; i < nSkills; i++) { r -= w[i]; if (w[i] > 0 && r <= 0) return i; }
  return -1;
}
void showTrick(bool someone) {
  int i = chooseTrick();
  if (i < 0 || fallen || !servosOn || power.level >= Power::LOW_BATT || tooHot) return;
  setMood(esp_random() % 2 ? M_HAPPY : M_LOVE); babble(3);
  play(i, skillSeconds(i)); service((unsigned long)(skillSeconds(i) * 1000) + 300);
  setMood(M_NORMAL, "Did you like it?", 5000);
  float reward = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < 6000) {
    if (touched()) { reward = 1; break; }
    if (someone && distCm < 0) { reward = -0.3f; break; }
    service(40);
  }
  Slot& s = slots[i];
  s.times++; s.like += max(0.15f, 1.0f / s.times) * (reward - s.like);
  if (reward > 0) { setMood(M_LOVE, "I'll remember!"); chirp(true); service(1200); } else if (reward < 0) setMood(M_SAD);
  likesSave(i);
  setMood(M_NORMAL);
  lastInteraction = millis();
}
void hubAnswer() {
  struct { const char* n; int m; } map[] = {{"happy", M_HAPPY}, {"excited", M_HAPPY}, {"proud", M_HAPPY}, {"sleepy", M_SLEEPY}, {"sad", M_SAD}, {"surprised", M_SURPRISED}, {"curious", M_SURPRISED}, {"confused", M_SURPRISED}, {"shy", M_SHY}};
  int m = M_NORMAL;
  for (auto& x : map) if (!strcmp(x.n, hubMood)) m = x.m;
  wake(); setMood(m); babble(4);
  if (power.level >= Power::EMPTY) return;
  String a = hubAction;
  if (a == "walk_forward") drive(1, 0, 4); else if (a == "walk_backward") drive(-.8f, 0, 4);
  else if (a == "turn_left") drive(0, 1, 3); else if (a == "turn_right") drive(0, -1, 3);
  else if (a == "stop" || a == "stand") play(iStand, 0);
  else { int i = findSkill(hubAction); if (i >= 0 && i != iWalk && (isTrick(i) || canWalk())) play(i, max(skillSeconds(i), slots[i].sk.cmdV != 0 ? 4.0f : 0.0f)); }
  lastInteraction = millis();
}

// ------------------------------------------------------------------ phone page
String jsonText(const char* s) { String o = "\""; for (; *s; s++) { if (*s == '"' || *s == '\\') o += '\\'; if ((uint8_t)*s >= 32) o += *s; } return o + "\""; }
void handleStatus() {
  String j; j.reserve(2200);
  j = "{\"state\":" + jsonText(napping ? "napping" : fallen ? "fell over" : practising ? "practising" : playing >= 0 ? slots[playing].sk.name : "starting");
  j += ",\"dist\":" + String(distCm, 1) + ",\"ip\":\"" + (WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : String("")) + "\"";
  j += ",\"oled\":" + String(oledOK) + ",\"imu\":" + String(imuOK) + ",\"tof\":" + String(tofOK) + ",\"mic\":" + String(micOK) + ",\"cal\":" + String(cfg.calibrated);
  j += ",\"stay\":" + String(cfg.stayDown);
  j += ",\"bat\":" + String(power.percent()) + ",\"volt\":" + String(power.volts, 2) + ",\"blevel\":" + String(power.level) + ",\"temp\":" + String(chipTemp, 0) + ",\"hot\":" + String(tooHot) + ",\"dip\":" + String(dipped);
  j += ",\"lean\":[" + String(leanFwd, 1) + "," + String(leanLeft, 1) + "],\"trials\":" + String(trials) + ",\"best\":" + String(max(0.0f, gaitBest), 1) + ",\"last\":" + String(lastSpeed, 1);
  j += ",\"loop_us\":" + String(ctrlMaxUs) + ",\"heap\":" + String(ESP.getFreeHeap());
  ctrlMaxUs = 0;
  j += ",\"skills\":["; for (int i = 0; i < nSkills; i++) j += (i ? "," : "") + jsonText(slots[i].sk.name);
  j += "],\"q\":["; bool first = true;
  for (int i = 0; i < nSkills; i++) if (isTrick(i)) { j += (first ? "[" : ",[") + jsonText(slots[i].sk.name) + "," + String(slots[i].like, 2) + "," + String(slots[i].times) + "]"; first = false; }
  j += "],\"tn\":["; for (int i = 0; i < NJ; i++) j += (i ? "," : "") + jsonText(SERVO_NAME[i]);
  j += "],\"th\":["; for (int i = 0; i < NJ; i++) j += (i ? "," : "") + jsonText(SERVO_TEST[i]);
  j += "],\"t\":["; for (int i = 0; i < NJ; i++) j += (i ? "," : "") + String(cfg.trim[i]);
  server.send(200, "application/json", j + "]}");
}
float calStill[3]; bool haveStill = false;
void handleCmd() {
  String c = server.arg("c"); float a = server.arg("a").toFloat(), b = server.arg("b").toFloat();
  int i = (int)a; bool joint = i >= 0 && i < NJ;
  lastInteraction = millis();
  if (c != "limp") wake();
  if (power.level >= Power::EMPTY && (c == "drive" || c == "skill" || c == "practise" || c == "test")) { server.send(200, "text/plain", "battery empty"); return; }
  if (c == "drive") { practising = false; drive(clipf(a, -1, 1), clipf(b, -1, 1), a == 0 && b == 0 ? 0.6f : 4); }
  else if (c == "skill") { practising = false; if (i == iWalk) drive(1, 0, 4); else if (i >= 0 && i < nSkills && (i == iStand || isTrick(i) || canWalk())) play(i, i == iStand ? 0 : max(skillSeconds(i), slots[i].sk.cmdV != 0 ? 5.0f : 0.0f)); }
  else if (c == "practise") practising = a > 0;
  else if (c == "limp") wantServos = a > 0 ? -1 : 1;
  else if (c == "test" && joint) { testUntil = millis() + 1200; testServo = i; }
  else if (c == "flip" && joint) { cfg.flip[i] = !cfg.flip[i]; saveSetup(); testUntil = millis() + 1200; testServo = i; }
  else if (c == "trim" && joint) { cfg.trim[i] = (int8_t)clipf(cfg.trim[i] + b, -35, 35); saveSetup(); }
  else if (c == "calA") { memcpy(calStill, accRaw, sizeof(calStill)); haveStill = imuOK; setMood(M_HAPPY, "Now tip me forward", 8000); }
  else if (c == "calB") {
    bool ok = false;
    { Lock l; ok = haveStill && tilt.calibrate(calStill, accRaw); }
    if (ok) { memcpy(cfg.R, tilt.R, sizeof(cfg.R)); cfg.calibrated = 1; fallen = false; saveSetup(); brain.resetHistory(); setMood(M_HAPPY, "Balance ready!", 4000); }
    else setMood(M_SAD, haveStill ? "Tip me further" : "Press A first", 4000);
  }
  else if (c == "getup") { cfg.stayDown = a > 0 ? 0 : 1; saveSetup(); }
  else if (c == "flip_screen") { cfg.screenFlip ^= 1; saveSetup(); oled.setRotation(cfg.screenFlip ? 2 : 0); }
  else if (c == "reset") {
    if (iWalk >= 0) gait = slots[iWalk].sk.gait;
    gaitBest = -1; sigma = 0.5f; trials = 0; saveGait();
    prefs.begin("likes", false); prefs.clear(); prefs.end();
    for (int k = 0; k < nSkills; k++) { slots[k].like = 0.2f; slots[k].times = 0; }
  }
  server.send(200, "text/plain", "ok");
}
File upFile; bool upOK = false;
void handleUpload() {                            // Studio's "Send to robot"
  HTTPUpload& u = server.upload();
  if (u.status == UPLOAD_FILE_START) { upOK = false; upFile = LittleFS.open("/s/upload.new", "w"); }
  else if (u.status == UPLOAD_FILE_WRITE && upFile) { if (u.totalSize < 200000) upFile.write(u.buf, u.currentSize); }
  else if (u.status == UPLOAD_FILE_END && upFile) { upFile.close(); upOK = true; }
}
void handleUploadDone() {
  Skill s; String name;
  bool ok = upOK && loadSkillFile("/s/upload.new");
  if (ok) {
    File f = LittleFS.open("/s/upload.new", "r"); char n[32] = {0}; f.seek(8); f.read((uint8_t*)n, 24); f.close();
    name = n; LittleFS.remove("/s/" + name + ".bin"); LittleFS.rename("/s/upload.new", "/s/" + name + ".bin");
    setMood(M_HAPPY, "New skill!"); chirp(true);
  } else LittleFS.remove("/s/upload.new");
  server.send(ok ? 200 : 400, "text/plain", ok ? "learned " + name : String("not a Momoo Pocket skill file"));
}

// ------------------------------------------------------------------ start / main loop
void setup() {
  Serial.begin(115200);
  lock = xSemaphoreCreateMutex();
  pinMode(PIN_BUZZ, OUTPUT); digitalWrite(PIN_BUZZ, LOW); pinMode(PIN_SENSE, INPUT);
  dipped = esp_reset_reason() == ESP_RST_BROWNOUT;
  esp_timer_create_args_t ta = {}; ta.callback = buzzTick; ta.name = "buzz"; esp_timer_create(&ta, &buzzTimer);
  memset(&cfg, 0, sizeof(cfg)); cfg.R[0] = cfg.R[4] = cfg.R[8] = 1;
  for (auto& b : BUILTIN_SKILLS) addSkill(b.data, b.bytes, 0);
  LittleFS.begin(true); LittleFS.mkdir("/s");
  {
    File dir = LittleFS.open("/s"); String names[MAX_SKILLS]; int n = 0;
    for (File f = dir.openNextFile(); f && n < MAX_SKILLS; f = dir.openNextFile()) { String p = f.name(); if (p.endsWith(".bin")) names[n++] = p.startsWith("/") ? p : "/s/" + p; }
    for (int i = 0; i < n; i++) loadSkillFile(names[i]);
  }
  if (iWalk >= 0) gait = slots[iWalk].sk.gait;
  prefs.begin("momoo", false);
  if (prefs.getBytesLength("cfg") == sizeof(cfg)) prefs.getBytes("cfg", &cfg, sizeof(cfg));
  if (cfg.design != DESIGN) { memset(&cfg, 0, sizeof(cfg)); cfg.R[0] = cfg.R[4] = cfg.R[8] = 1; cfg.design = DESIGN; }
  if (prefs.getBytesLength("gait") == sizeof(gait)) prefs.getBytes("gait", &gait, sizeof(gait));
  gaitBest = prefs.getFloat("gbest", -1); sigma = prefs.getFloat("sigma", 0.5f); trials = prefs.getInt("trials", 0);
  if (prefs.getBytesLength("gait") != sizeof(gait)) { gaitBest = -1; sigma = 0.5f; trials = 0; }      // practised with other legs
  wifiName = prefs.getString("ssid", ""); wifiPass = prefs.getString("pw", ""); hubUrl = prefs.getString("hub", "");
  prefs.end();
  likesLoad();
  memcpy(tilt.R, cfg.R, sizeof(cfg.R));

  Wire.begin(PIN_SDA, PIN_SCL); Wire.setClock(400000); Wire.setTimeOut(20);
  Wire.beginTransmission(0x3C);
  oledOK = Wire.endTransmission() == 0 && oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  Wire.setClock(400000);
  oled.setRotation(cfg.screenFlip ? 2 : 0);
  imuOK = mpuBegin();
  tof.setTimeout(60); tofOK = tof.init();
  if (tofOK) { tof.setMeasurementTimingBudget(33000); tof.startContinuous(50); }
  micBegin();
  clipMax = psramFound() ? RATE * 6 : RATE * 2;
  clip = (int16_t*)(psramFound() ? ps_malloc(clipMax * 2) : malloc(clipMax * 2));
  for (int i = 0; i < NJ; i++) pwmAttach(i);
  play(iStand, 0);
  xTaskCreatePinnedToCore(controlLoop, "control", 8192, 0, 10, 0, 1);
  servosStart();
  if (micOK) xTaskCreatePinnedToCore(micLoop, "mic", 4096, 0, 3, 0, 0);
  xTaskCreatePinnedToCore(hubLoop, "hub", 8192, 0, 1, 0, 0);

  WiFi.mode(wifiName.length() ? WIFI_AP_STA : WIFI_AP);
  WiFi.softAP(WIFI_NAME, WIFI_PASS);
  WiFi.setTxPower(WIFI_POWER_13dBm);             // plenty for a room: cooler chip, smaller current peaks
  if (wifiName.length()) WiFi.begin(wifiName.c_str(), wifiPass.c_str());
  ArduinoOTA.setHostname("momoo"); ArduinoOTA.setPassword(WIFI_PASS);           // momoo.local
  ArduinoOTA.onStart([] { servosRelax(); });
  ArduinoOTA.begin();
  server.on("/", [] { server.send_P(200, "text/html", PAGE); });
  server.on("/status", handleStatus);
  server.on("/cmd", HTTP_POST, handleCmd);
  server.on("/skill", HTTP_POST, handleUploadDone, handleUpload);
  server.on("/wifi", HTTP_POST, [] {
    prefs.begin("momoo", false); prefs.putString("ssid", server.arg("ssid")); prefs.putString("pw", server.arg("pw"));
    String h = server.arg("hub"); h.trim(); while (h.endsWith("/")) h.remove(h.length() - 1);
    prefs.putString("hub", h); prefs.end();
    server.send(200, "text/plain", "ok"); delay(600); ESP.restart();
  });
  server.begin();
  Serial.printf("Momoo Pocket ready: %d skills  face:%d tilt:%d laser:%d mic:%d psram:%d heap:%u\n", nSkills, oledOK, imuOK, tofOK, micOK, psramFound(), ESP.getFreeHeap());
  setMood(M_SURPRISED, "Hello! Wi-Fi: Momoo", 5000); chirp(true); service(900); setMood(M_NORMAL);
  lastInteraction = millis(); nextIdle = millis() + 20000;
}

void loop() {
  service(10);
  if (wantServos) { int w = wantServos; wantServos = 0; napping = false; if (w > 0) servosStart(); else servosRelax(); }
  static unsigned long tempT = 0;
  if (millis() - tempT > 2000) {
    tempT = millis(); float t = temperatureRead(); chipTemp = chipTemp == 0 ? t : chipTemp + 0.2f * (t - chipTemp);
    if (!tooHot && chipTemp > 75) { tooHot = true; if (!practising) { play(iStand, 0); setMood(M_SLEEPY, "Too warm, resting", 8000); } }
    if (tooHot && chipTemp < 65) tooHot = false;
  }
  if (power.level >= Power::EMPTY) {             // too little left to stand safely: motors off, only ask for the charger
    practising = false; napping = false;
    if (servosOn) { play(iStand, 0); service(700); servosRelax(); }
    setMood(M_SAD, "Please charge me", 3000); static unsigned long beg = 0; if (millis() > beg) { chirp(false); beg = millis() + 60000; }
    service(100); return;
  }
  if (napping && (fallen || (imuOK && cfg.calibrated && tilt.up[2] < 0.94f))) { wake(); lastInteraction = millis(); }
  static bool gaveUp = false;
  if (!fallen) gaveUp = false;
  if (fallen && !practising) {
    lastInteraction = millis(); listenOn = false;
    if (!gaveUp) { setMood(M_SURPRISED, "Oops!", 3000); chirp(false); gaveUp = !getUp(); return; }
    setMood(M_SAD, "I fell. Help me up?", 3000); static unsigned long cry = 0; if (millis() > cry) { chirp(false); cry = millis() + 8000; }
    return;
  }
  if (practising) { listenOn = false; practiseStep(); listenOn = true; return; }
  if (hubReplied) { hubReplied = false; hubAnswer(); return; }
  if (playing != iStand) { listenOn = false; return; }              // its own servos are loud
  listenOn = true;
  unsigned long now = millis();
  if (napping) {
    setMood(M_SLEEPY, "zZ", 3000);
    if (!heardSound && !touched() && !(distCm > 0 && distCm < 30)) return;
    setMood(M_SURPRISED); wake(); lastInteraction = now = millis();
  }
  if (heardSound) {
    heardSound = false;
    bool hub = hubUrl.length() && WiFi.status() == WL_CONNECTED;
    setMood(M_SURPRISED, hub ? "I'm listening..." : 0, 4000);
    if (!hub) { beep(1200, 50); service(500); setMood(M_NORMAL); if (now - lastInteraction > 5000) showTrick(false); }
    lastInteraction = millis();
    return;
  }
  if (touched()) { setMood(M_LOVE, "hehe"); beep(1400, 50); beep(1700, 40); service(900); setMood(M_NORMAL); lastInteraction = millis(); return; }
  float d = distCm;
  if (d > 0 && d < 30 && now - lastInteraction > 9000) { showTrick(true); return; }
  if (servosOn && now - lastInteraction > NAP_AFTER) { servosRelax(); napping = true; return; }      // motors off: saves battery and wear
  if (now > nextIdle) {
    if (power.level >= Power::LOW_BATT) setMood(M_SAD, "I'm hungry", 4000); else if (now - lastInteraction > 120000) setMood(M_SLEEPY, "zZ", 4000); else showTrick(false);
    nextIdle = millis() + 20000 + esp_random() % 25000;
  }
}
