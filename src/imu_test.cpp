#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BNO08x.h>

constexpr int IMU_SDA = D10, IMU_SCL = D9, IMU_RST = D2;

Adafruit_BNO08x bno(IMU_RST);
sh2_SensorValue_t sv;
bool imuOk = false;

static bool present(uint8_t a) {
  Wire1.beginTransmission(a);
  return Wire1.endTransmission() == 0;
}

static void resetTest() {
  pinMode(IMU_RST, OUTPUT);
  digitalWrite(IMU_RST, LOW);  delay(50);
  Serial.printf("RST low : 0x4B %s  (expected: absent)\n", present(0x4B) ? "PRESENT" : "absent");
  digitalWrite(IMU_RST, HIGH); delay(400);
  Serial.printf("RST high: 0x4B %s  (expected: present)\n", present(0x4B) ? "PRESENT" : "absent");
}

static bool enableAll() {
  bool a = bno.enableReport(SH2_GAME_ROTATION_VECTOR, 10000);
  bool b = bno.enableReport(SH2_GYROSCOPE_CALIBRATED, 10000);
  bool c = bno.enableReport(SH2_LINEAR_ACCELERATION, 10000);
  Serial.printf("  enableReport: gameRot=%d gyro=%d linAcc=%d\n", (int)a, (int)b, (int)c);
  return a && b && c;
}

static bool tryBegin(uint32_t hz) {
  Wire1.setClock(hz);
  Serial.printf("--- begin_I2C(0x4B) @ %lu Hz ---\n", (unsigned long)hz);
  bool ok = bno.begin_I2C(0x4B, &Wire1);
  Serial.printf("  begin_I2C -> %d\n", (int)ok);
  if (ok) { Serial.println("  init OK, enabling reports"); enableAll(); }
  return ok;
}

void setup() {
  Serial.begin(115200);
  uint32_t t = millis();
  while (!Serial && millis() - t < 8000) delay(10);
  delay(500);
  Serial.println("\n=== BNO08x isolated test (library-default buffers) ===");
  Serial.printf("I2C_BUFFER_LENGTH = %d (expect 128)\n", (int)I2C_BUFFER_LENGTH);

  Wire1.begin(IMU_SDA, IMU_SCL, 100000);
  Wire1.setTimeOut(1000);
  resetTest();

  imuOk = tryBegin(100000);
  if (!imuOk) imuOk = tryBegin(400000);
  Serial.println(imuOk ? "=== IMU WORKS, streaming ===" : "=== FAILED (not touching the sensor any more) ===");
}

void loop() {
  if (!imuOk) { delay(1000); return; }          // never call the library after a failed init
  static uint32_t tPrint = 0, n[3] = {0, 0, 0};
  static float yawDeg = 0, gz = 0;
  if (bno.wasReset()) { Serial.println("BNO reset detected, re-enabling"); enableAll(); }
  while (bno.getSensorEvent(&sv)) {
    switch (sv.sensorId) {
      case SH2_GAME_ROTATION_VECTOR: {
        auto &q = sv.un.gameRotationVector;
        yawDeg = atan2f(2*(q.real*q.k + q.i*q.j), 1 - 2*(q.j*q.j + q.k*q.k)) * RAD_TO_DEG;
        n[0]++;
      } break;
      case SH2_GYROSCOPE_CALIBRATED: gz = sv.un.gyroscope.z; n[1]++; break;
      case SH2_LINEAR_ACCELERATION:  n[2]++; break;
    }
  }
  if (millis() - tPrint >= 1000) {
    tPrint = millis();
    Serial.printf("[%lus] events rot=%lu gyro=%lu acc=%lu | yaw=%.1f deg gz=%.3f rad/s\n",
                  millis() / 1000, (unsigned long)n[0], (unsigned long)n[1], (unsigned long)n[2], yawDeg, gz);
  }
  delay(2);
}