// transmitter: esp32 dev module
// Serial 115200, new line then a = arm, s- stop, g - gesture controle mode
#include <WiFi.h>
#include <esp_now.h>
#include <Wire.h>

struct Packet { uint8_t magic; uint8_t arm; uint8_t throttle; int8_t roll; int8_t pitch; };
Packet tx = {0xA7, 0, 0, 0, 0};
uint8_t broadcastMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

float roll = 0, pitch = 0, rollZero = 0, pitchZero = 0;
bool gestureMode = false;
uint32_t lastT = 0;
int fails = 0;

void wakeMPU() {
  Wire.beginTransmission(0x68);
  Wire.write(0x6B); Wire.write(0);
  Wire.endTransmission();
}

// drone status
struct Telem { uint8_t magic, link, arm, fl, fr, rr, rl, rxArm, rxThr, fault; int16_t r, p; };
void onDrone(const esp_now_recv_info_t *info, const uint8_t *d, int len) {
  if (len != sizeof(Telem) || d[0] != 0xB7) return;
  Telem m;
  memcpy(&m, d, sizeof(m));
  Serial.printf("DRONE link=%d arm=%d rxArm=%d rxThr=%d fault=%d r=%d p=%d | FL=%d FR=%d RR=%d RL=%d\n",
                m.link, m.arm, m.rxArm, m.rxThr, m.fault, m.r, m.p, m.fl, m.fr, m.rr, m.rl);
}

bool readMPU(float &ax, float &ay, float &az, float &gx, float &gy) {
  Wire.beginTransmission(0x68);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(0x68, 14) != 14) return false;
  int16_t v[7];
  for (int i = 0; i < 7; i++) {
    uint8_t hi = Wire.read(), lo = Wire.read();
    v[i] = (hi << 8) | lo;
  }
  ax = v[0]; ay = v[1]; az = v[2];
  gx = v[4] / 131.0; gy = v[5] / 131.0;
  return true;
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20);
  Wire.begin(21, 22);
  wakeMPU();

  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) { Serial.println("ESP-NOW fail"); while (true) delay(100); }
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, broadcastMac, 6);
  esp_now_add_peer(&peer);
  esp_now_register_recv_cb(onDrone);
  Serial.println("a = arm, s = stop, g = gesture throttle, 0..100 = газ");
  lastT = micros();
}

void loop() {
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd == "a") {
      tx.arm = 1; tx.throttle = 0;
      rollZero = roll; pitchZero = pitch;
      Serial.println("ARMED (zero set)");
    } else if (cmd == "s") {
      tx.arm = 0; tx.throttle = 0; gestureMode = false;
      Serial.println("STOP");
    } else if (cmd == "g") {
      gestureMode = !gestureMode;
      tx.arm = 1;
      rollZero = roll; pitchZero = pitch;
      Serial.printf("gestureMode=%d\n", gestureMode);
    } else if (cmd.length() && isDigit(cmd[0]) && tx.arm) {
      gestureMode = false;
      tx.throttle = constrain(cmd.toInt(), 0, 100);
    }
    Serial.printf("arm=%d g=%d thr=%d roll=%d pitch=%d\n", tx.arm, gestureMode, tx.throttle, tx.roll, tx.pitch);
  }

  float ax, ay, az, gx, gy;
  uint32_t now = micros();
  float dt = (now - lastT) / 1e6;
  lastT = now;

  if (readMPU(ax, ay, az, gx, gy)) {
    float accRoll = atan2(ay, az) * RAD_TO_DEG;
    float accPitch = atan2(-ax, sqrt(ay * ay + az * az)) * RAD_TO_DEG;
    roll = 0.98 * (roll + gx * dt) + 0.02 * accRoll;
    pitch = 0.98 * (pitch + gy * dt) + 0.02 * accPitch;

    int relRoll = (int)(roll - rollZero);
    int relPitch = (int)(pitch - pitchZero);
    tx.roll = constrain(relRoll, -45, 45);
    tx.pitch = constrain(relPitch, -45, 45);

    if (gestureMode && tx.arm) {
      int g = relPitch;
      if (g < 5) tx.throttle = 0;
      else tx.throttle = map(constrain(g, 5, 35), 5, 35, 15, 85);
    }
    fails = 0;
  } else if (++fails > 10) {     // failsafe
    tx.arm = 0; tx.throttle = 0; gestureMode = false;
    Serial.println("MPU перчатки не читается");
    delay(300);
    wakeMPU();
  }

  esp_now_send(broadcastMac, (uint8_t*)&tx, sizeof(tx));
  delay(20);
}