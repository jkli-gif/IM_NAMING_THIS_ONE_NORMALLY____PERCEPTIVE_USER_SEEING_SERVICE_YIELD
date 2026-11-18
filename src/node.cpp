#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <vl53l8cx.h>
#include "bsms_common.h"
#ifdef ARDUINO_ARCH_ESP32
#undef DEFAULT_I2C_BUFFER_LEN
#define DEFAULT_I2C_BUFFER_LEN 1024
#endif

constexpr int SDA_PIN = D4;
constexpr int SCL_PIN = D5;
constexpr int LPN_PINS[2] = {D0, D1};
constexpr uint8_t ADDR8[2] = {0x30, 0x32};
constexpr uint8_t ADDR7[2] = {0x18, 0x19};
constexpr uint8_t ID0 = 2;                       // sensor ids 2,3
constexpr bool    BRINGUP_REVERSE = true;        // configure sensor 1 first (see bsms_common.h)

VL53L8CX sensors[2] = { VL53L8CX(&Wire, -1), VL53L8CX(&Wire, -1) };
FramePkt pkt;
const uint8_t BCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

static uint32_t sentOk = 0, sentFail = 0;
static uint32_t framesRead[2] = {0, 0};
static uint32_t cfgRxCount = 0;
static CfgPkt rxCfg;
static volatile bool cfgNew = false;

void onSent(const uint8_t *mac, esp_now_send_status_t st) {
  if (st == ESP_NOW_SEND_SUCCESS) sentOk++; else sentFail++;
}
void onRecv(const uint8_t *mac, const uint8_t *data, int len) {
  if (len != (int)sizeof(CfgPkt) || data[0] != CFG_MAGIC) return;
  memcpy(&rxCfg, data, sizeof(CfgPkt));
  cfgRxCount++;
  cfgNew = true;
}

static void busScan(const char *tag) {
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { Serial.printf("[scan] %s: found 0x%02X\n", tag, a); n++; }
  }
  Serial.printf("[scan] %s: %d device(s)\n", tag, n);
}

void setup() {
  for (int i = 0; i < 2; i++) { pinMode(LPN_PINS[i], OUTPUT); digitalWrite(LPN_PINS[i], LOW); }
  Serial.begin(115200);
  uint32_t tw = millis();
  while (!Serial && millis() - tw < 8000) delay(10);   // wait for the monitor so no boot line is lost
  delay(500);
  cfgLoadHw();
  Serial.printf("\n=== NODE boot | saved i2c=%lu Hz ranging=%u Hz ===\n",
                (unsigned long)g_i2cHz, (unsigned)g_rangingHz);

  // I2C + ToF first (like the main board), radio afterwards
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setBufferSize(1024);
  Wire.setClock(g_i2cHz);
  Wire.setTimeOut(1000);
  busScan("LPn low, expect 0 devices");

  Serial.printf("[tof] bring-up start (reverse=%d)\n", (int)BRINGUP_REVERSE);
  int good = tofBringUp(sensors, 2, LPN_PINS, ADDR8, ADDR7, nullptr, BRINGUP_REVERSE);
  Serial.printf("[tof] bring-up done: %d/2 ok\n", good);
  busScan("after bring-up, expect 0x18 0x19");

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_promiscuous(true);
  esp_err_t chErr = esp_wifi_set_channel(ESPNOW_CH, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);
  Serial.printf("[radio] set channel %d -> %d (0 = ok)\n", ESPNOW_CH, (int)chErr);
  if (esp_now_init() != ESP_OK) { Serial.println("[radio] ESP-NOW fail"); while (1) delay(1000); }
  esp_now_register_send_cb(onSent);
  esp_now_register_recv_cb(onRecv);
  esp_now_peer_info_t p = {};
  memcpy(p.peer_addr, BCAST, 6);
  p.channel = ESPNOW_CH;
  p.ifidx = WIFI_IF_STA;
  p.encrypt = false;
  esp_now_add_peer(&p);
  Serial.println("[radio] ESP-NOW ready");

  pkt.magic = PKT_MAGIC;
  Serial.printf("Node ready. tof0=%d tof1=%d i2c=%lu Hz ranging=%u Hz\n",
                g_tofOk[0], g_tofOk[1], (unsigned long)g_i2cHz, (unsigned)g_rangingHz);
}

void loop() {
  static uint32_t tDbg = 0, tWd = 0, tErr = 0;
  static uint32_t lastOkMs[2] = {0, 0};
  static uint32_t lastErrCount = 0;
  uint32_t now = millis();

  if (cfgNew) {
    cfgNew = false;
    uint32_t hz = clampI2c(rxCfg.i2cHz);
    uint8_t  r  = clampHz(rxCfg.rangingHz);
    bool chg = false;
    if (hz != g_i2cHz)     { tofSetBusSpeed(hz);        chg = true; }
    if (r  != g_rangingHz) { tofSetRate(sensors, 2, r); chg = true; }
    if (chg) {
      cfgSaveHw();
      Serial.printf("[%lus] CFG CHANGED by main -> i2c=%lu Hz ranging=%u Hz (saved)\n",
                    now / 1000, (unsigned long)g_i2cHz, (unsigned)g_rangingHz);
      if (!(g_tofOk[0] && g_tofOk[1])) tofReinit(sensors, 2, LPN_PINS, ADDR8, ADDR7, nullptr, BRINGUP_REVERSE);
      lastOkMs[0] = lastOkMs[1] = millis();
    }
  }

  for (int i = 0; i < 2; i++) {
    if (!g_tofOk[i]) continue;
    if (!tofRead(sensors[i], pkt.dist)) continue;
    framesRead[i]++;
    lastOkMs[i] = millis();
    pkt.sensorId = ID0 + i;
    esp_now_send(BCAST, (uint8_t *)&pkt, sizeof(pkt));
  }

  if (now - tWd >= 1000) {
    tWd = now;
    for (int i = 0; i < 2; i++)
      if (g_tofOk[i] && (int32_t)(millis() - lastOkMs[i]) > 2000) {
        Serial.printf("[%lus] WATCHDOG restart ToF %d (no frame for >2s)\n", now / 1000, i);
        sensors[i].stop_ranging(); delay(10); sensors[i].start_ranging();
        lastOkMs[i] = millis();
      }
  }

  if (g_tofErrs != lastErrCount && now - tErr >= 1000) {
    tErr = now;
    Serial.printf("[%lus] I2C ERR total=%lu (+%lu) lastcode=%d i2c=%lu Hz\n",
                  now / 1000, (unsigned long)g_tofErrs, (unsigned long)(g_tofErrs - lastErrCount),
                  g_tofLastErr, (unsigned long)g_i2cHz);
    lastErrCount = g_tofErrs;
  }

  if (now - tDbg >= 3000) {
    tDbg = now;
    Serial.printf("[%lus] node: sent ok=%lu fail=%lu | frames s2=%lu s3=%lu | tof0=%d tof1=%d | tofErr=%lu(%d) | i2c=%lu ranging=%u | cfgRx=%lu | heap=%u\n",
                  now / 1000, (unsigned long)sentOk, (unsigned long)sentFail,
                  (unsigned long)framesRead[0], (unsigned long)framesRead[1],
                  g_tofOk[0], g_tofOk[1], (unsigned long)g_tofErrs, g_tofLastErr,
                  (unsigned long)g_i2cHz, (unsigned)g_rangingHz,
                  (unsigned long)cfgRxCount, (unsigned)ESP.getFreeHeap());
  }
  delay(2);
}