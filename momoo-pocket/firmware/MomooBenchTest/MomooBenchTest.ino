/*
  Momoo bench test: check every part on the table BEFORE building it in.
  Board: XIAO_ESP32S3. No extra libraries needed.
  Open Tools > Serial Monitor at 115200 baud and type a letter:

    i  find the I2C parts (screen, tilt sensor, laser)
    t  watch the touch sensor for 10 s
    v  show the battery voltage for 10 s (compare it with your multimeter)
    b  beep
    c  CENTRE: hold every servo at 90 degrees (fit the horns in this state)
    1..7  wiggle one servo gently, then centre it
    o  servos off (signals stop)

  Servos need the battery rail; USB alone does not power them.
*/
#include <Wire.h>

const int SERVO_PIN[7] = {D0, D1, D2, D3, D8, D9, D7};
const char *SERVO_NAME[7] = {"right hip", "left hip", "right ankle", "left ankle",
                             "right shoulder", "left shoulder", "neck"};
const int SENSE_PIN = D10, BUZZER_PIN = D6;      // D10 gets touch and battery through four 100k resistors (BUILD.md, Wiring)
int senseMv() { int s = 0; for (int i = 0; i < 16; i++) s += analogReadMilliVolts(SENSE_PIN); return s / 16; }
bool touchNow() { return senseMv() > 1080; }
int servoUs[7] = {0, 0, 0, 0, 0, 0, 0};   // 0 = no signal

// Servo pulses are made by hand here: simple, and the same on every ESP32 core version.
void servoFrame() {
  uint32_t start = micros();
  for (int i = 0; i < 7; i++) {
    if (!servoUs[i]) continue;
    digitalWrite(SERVO_PIN[i], HIGH);
    delayMicroseconds(servoUs[i]);
    digitalWrite(SERVO_PIN[i], LOW);
  }
  while (micros() - start < 20000) delayMicroseconds(50);
}

void hold(int ms) {
  for (int n = 0; n < ms / 20; n++) servoFrame();
}

void findI2C() {
  struct { uint8_t addr; const char *name; } want[3] = {
    {0x3C, "OLED screen"}, {0x68, "MPU-6050 tilt sensor"}, {0x29, "VL53L0X laser sensor"}};
  for (auto &w : want) {
    Wire.beginTransmission(w.addr);
    bool ok = Wire.endTransmission() == 0;
    Serial.printf("  %-22s %s\n", w.name, ok ? "OK" : "NOT FOUND - check 3V3, GND, SDA=D4, SCL=D5");
  }
  for (uint8_t a = 8; a < 120; a++) {
    if (a == 0x3C || a == 0x68 || a == 0x29) continue;
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) Serial.printf("  something else answers at 0x%02X\n", a);
  }
}

void watchTouch() {
  Serial.println("  touch the sensor now...");
  bool last = false, seen = false;
  for (uint32_t t = millis(); millis() - t < 10000; servoFrame()) {
    bool now = touchNow();
    if (now != last) Serial.println(now ? "  touched" : "  released");
    seen |= now;
    last = now;
  }
  Serial.println(seen ? "  touch OK" : "  no touch seen - check 3V3, GND and the resistors to D10");
}

void battery() {
  for (uint32_t t = millis(); millis() - t < 10000; hold(1000)) {
    int mv = senseMv();
    if (mv > 1080) Serial.println("  (let go of the touch sensor)");
    else if (mv < 400) Serial.printf("  no battery seen (D10: %d mV) - switch on? resistors right?\n", mv);
    else Serial.printf("  battery %.2f V\n", mv * 0.005);
  }
}

void beep() {
  for (int f = 800; f <= 1600; f += 400) {
    int half = 500000 / f;
    for (uint32_t t = millis(); millis() - t < 150;) {
      digitalWrite(BUZZER_PIN, HIGH); delayMicroseconds(half);
      digitalWrite(BUZZER_PIN, LOW);  delayMicroseconds(half);
    }
  }
  Serial.println("  heard three rising tones? buzzer OK");
}

void centreAll() {
  for (int i = 0; i < 7; i++) {           // one after another, so the battery is not hit at once
    servoUs[i] = 1500;
    Serial.printf("  %s centred\n", SERVO_NAME[i]);
    hold(400);
  }
  Serial.println("  all held at 90 degrees - fit the horns now. 'o' = off");
}

void wiggle(int i) {
  Serial.printf("  wiggling %s\n", SERVO_NAME[i]);
  const int path[4] = {1500, 1300, 1700, 1500};
  for (int us : path) { servoUs[i] = us; hold(500); }
}

void help() {
  Serial.println("\nMomoo bench test:  i=find I2C  t=touch  v=battery  b=beep  c=centre all  1-7=one servo  o=off");
  for (int i = 0; i < 7; i++) Serial.printf("  %d = %s\n", i + 1, SERVO_NAME[i]);
}

void setup() {
  for (int p : SERVO_PIN) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  pinMode(SENSE_PIN, INPUT);
  Serial.begin(115200);
  Wire.begin(D4, D5);
  delay(2000);
  help();
}

void loop() {
  servoFrame();
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == 'i') findI2C();
  else if (c == 't') watchTouch();
  else if (c == 'v') battery();
  else if (c == 'b') beep();
  else if (c == 'c') centreAll();
  else if (c >= '1' && c <= '7') wiggle(c - '1');
  else if (c == 'o') { for (int &u : servoUs) u = 0; Serial.println("  servos off"); }
  else if (c > ' ') help();
}
