// drone (esp32c3) USB CDC On Boot has to be enabled
// s stop, r for returning the control to the transmitter
#include <WiFi.h>
#include <esp_now.h>
#include <Wire.h>

struct Packet { uint8_t magic; uint8_t arm; uint8_t throttle; int8_t roll; int8_t pitch; };
struct Telem { uint8_t magic, link, arm, fl, fr, rr, rl, rxArm, rxThr, fault; int16_t r, p; };
Packet rx = {0, 0, 0, 0, 0};
volatile uint32_t lastRx = 0;
uint8_t bc[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

const int FL = 2, FR = 3, RR = 4, RL = 1;
const int MAX_PWM = 255;     
const float KP = 1.0, KD = 0.3, KYAW = 0.2;

float roll = 0, pitch = 0, rollZero = 0, pitchZero = 0;
float bx = 0, by = 0, bz = 0;
bool armed = false, fault = false;
uint32_t lastT = 0, lastPrint = 0;

void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len != sizeof(Packet) || data[0] != 0xA7) return;
  memcpy(&rx, data, len);
  lastRx = millis();
}

void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(0x68);
  Wire.write(reg); Wire.write(val);
  Wire.endTransmission();
}

bool readMPU(float *a, float *g) {
  Wire.beginTransmission(0x68);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(0x68, 14) != 14) return false;
  int16_t v[7];
  for (int i = 0; i < 7; i++) {
    uint8_t hi = Wire.read(), lo = Wire.read();
    v[i] = (hi << 8) | lo;
  }
  for (int i = 0; i < 3; i++) { a[i] = v[i]; g[i] = v[4 + i] / 65.5; }
  return true;
}

void motors(int a, int b, int c, int d) {
  ledcWrite(FL, a); ledcWrite(FR, b); ledcWrite(RR, c); ledcWrite(RL, d);
}

bool serialControl() {
  static bool locked = false;
  static int pin = 0;
  static uint32_t started = 0;

  if (Serial.available()) {
    String s = Serial.readStringUntil('\n');
    s.trim();
    motors(0, 0, 0, 0);
    pin = 0;
    if (s == "r") locked = false;
    else {
      locked = true;
      int n = s.toInt();
      if (s == "all") n = 5;
      if (n >= 1 && n <= 5) {
        pin = n;
        started = millis();
        if (n == 5) motors(80, 80, 80, 80);
        else ledcWrite(n, 80);
      }
    }
    Serial.printf("locked=%d test=%d\n", locked, pin);
  }

  if (!locked) return false;
  armed = false;
  if (pin && millis() - started > 2000) { pin = 0; motors(0, 0, 0, 0); }
  lastT = micros();
  return true;
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20);
  for (int p : {FL, FR, RR, RL}) ledcAttach(p, 20000, 8);
  motors(0, 0, 0, 0);

  Wire.begin(5, 6);
  Wire.setClock(400000);
  writeReg(0x6B, 0);
  writeReg(0x1A, 3);
  writeReg(0x1B, 0x08);
  delay(1000);

  Serial.println("drone prohibited to touch (calibration)");
  float a[3], g[3];
  for (int i = 0; i < 500; i++) {
    if (!readMPU(a, g)) { Serial.println("Нет MPU"); while (true) delay(100); }
    bx += g[0] / 500; by += g[1] / 500; bz += g[2] / 500;
    rollZero += atan2(a[1], a[2]) * RAD_TO_DEG / 500;
    pitchZero += atan2(-a[0], sqrt(a[1]*a[1] + a[2]*a[2])) * RAD_TO_DEG / 500;
    delay(3);
  }
  roll = rollZero; pitch = pitchZero;

  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) { Serial.println("ESP-NOW fail"); while (true) delay(100); }
  esp_now_register_recv_cb(onRecv);
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, bc, 6);
  esp_now_add_peer(&peer);
  Serial.println("Готово: 1-4, all, s, r");
  lastT = micros();
}

void loop() {
  if (serialControl()) return;

  if (micros() - lastT < 4000) return;    //250h
  float dt = (micros() - lastT) / 1e6;
  lastT = micros();

  float a[3], g[3];
  if (!readMPU(a, g)) { motors(0, 0, 0, 0); armed = false; fault = true; return; }
  float gx = g[0] - bx, gy = g[1] - by, gz = g[2] - bz;

  float accRoll = atan2(a[1], a[2]) * RAD_TO_DEG;
  float accPitch = atan2(-a[0], sqrt(a[1]*a[1] + a[2]*a[2])) * RAD_TO_DEG;
  roll = 0.995 * (roll + gx * dt) + 0.005 * accRoll;
  pitch = 0.995 * (pitch + gy * dt) + 0.005 * accPitch;
  float r = roll - rollZero, p = pitch - pitchZero;

  bool link = lastRx && millis() - lastRx < 300;
  if (abs(r) > 60 || abs(p) > 60) fault = true;
  if (link && !rx.arm) fault = false;
  if (!link || !rx.arm || fault) armed = false;
  else if (rx.throttle == 0) armed = true;

  int m1 = 0, m2 = 0, m3 = 0, m4 = 0;
  if (armed && rx.throttle >= 10) {
    int thr = map(constrain((int)rx.throttle, 0, 100), 0, 100, 0, MAX_PWM);
    float ur = KP * (rx.roll / 2.0 - r) - KD * gx;
    float up = KP * (rx.pitch / 2.0 - p) - KD * gy;
    float uy = -KYAW * gz;
    m1 = constrain(thr + ur - up + uy, 0, MAX_PWM);
    m2 = constrain(thr - ur - up - uy, 0, MAX_PWM);
    m3 = constrain(thr - ur + up + uy, 0, MAX_PWM);
    m4 = constrain(thr + ur + up - uy, 0, MAX_PWM);
  }
  motors(m1, m2, m3, m4);

  if (millis() - lastPrint > 200) {
    lastPrint = millis();
    Serial.printf("link=%d arm=%d r=%.0f p=%.0f | %d %d %d %d\n", link, armed, r, p, m1, m2, m3, m4);
    Telem t = {0xB7, link, armed, (uint8_t)m1, (uint8_t)m2, (uint8_t)m3, (uint8_t)m4,
               rx.arm, rx.throttle, (uint8_t)fault, (int16_t)r, (int16_t)p};
    esp_now_send(bc, (uint8_t*)&t, sizeof(t));
  }
}