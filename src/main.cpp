#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_system.h>
#include <vl53l8cx.h>
#include <Adafruit_BNO08x.h>
#include "bsms_common.h"
#include "page.h"
#include "user.h"
#ifdef ARDUINO_ARCH_ESP32
#undef DEFAULT_I2C_BUFFER_LEN
#define DEFAULT_I2C_BUFFER_LEN 1024
#endif

// ======================= DEFAULTS (metres, degrees) =======================
// Everything in this block is ALSO editable live from the web page (Save = stored in flash,
// flash values override these defaults). Chair frame: origin = turning point, x fwd, y left, z up.
enum { MX, MY, MZ, MYAW, MPITCH };
float MNT[4][5] = {
  //    x       y       z     yaw    pitch   (yaw: 0 fwd, 90 left, CCW+ | pitch: + = nose up)
  {  0.45f,  0.35f,  0.30f,  17.5f, 0.f },   // 0 front left  (toed out)
  {  0.45f, -0.35f,  0.30f, -17.5f, 0.f },   // 1 front right (toed out)
  { -0.45f, -0.35f,  0.30f, 197.5f, 0.f },   // 2 back, viz-left = chair right
  { -0.45f,  0.35f,  0.30f, 162.5f, 0.f },   // 3 back, viz-right = chair left
};
float IMU_OX = 0, IMU_OY = 0, IMU_OZ = 0;          // IMU offset from turning point
float IMU_YAW = 0;                                 // angle of the IMU's x axis vs chair forward (deg, CCW+)
float P_I2C = DEF_I2C_HZ, P_HZ = DEF_RANGING_HZ;   // ToF bus speed / ranging rate (node follows)
float COL_SIGN = -1.f;                             // -1: column 0 = left. +1 mirrors L/R
float ROW_SIGN = 1.f;                              // +1: row 0 = top.     -1 flips up/down
float ROW_LO = 2, ROW_HI = 5, MAX_MM = 2500;       // rows used for the path alarm / max range
float CHAIR_W = 0.65f, CHAIR_L = 0.9f, MARGIN = 0.05f;
float START_S = 0.30f;
float V_MIN = 0.15f, R_MIN = 0.6f;
float LOOK_T = 2.0f, LOOK_MIN = 1.5f, LOOK_MAX = 3.0f;
float LVL3 = 0.8f, LVL2 = 1.1f, LVL1 = 1.5f;       // arc distance from turning point
const float ZONE_DEG = 45.f / 8.f;

constexpr int SDA_PIN = D4, SCL_PIN = D5;          // ToF bus (Wire)
constexpr int IMU_SDA = D10, IMU_SCL = D9;         // IMU bus (Wire1)
constexpr int IMU_RST = D2;                        // BNO08x RST pin
constexpr int BUZ = D3;
constexpr int LPN_PINS[2] = {D0, D1};
constexpr uint8_t ADDR8[2] = {0x30, 0x32};
constexpr uint8_t ADDR7[2] = {0x18, 0x19};
const char *AP_SSID = "ToF-Logger";
const char *AP_PASSWORD = "tofscanner";
const char *MDNS_NAME = "wheelchair";              // http://wheelchair.local
#define DEBUG_STATUS 1
// ==========================================================================

VL53L8CX sensors[2] = { VL53L8CX(&Wire, -1), VL53L8CX(&Wire, -1) };
int16_t  frames[4][64];
volatile uint32_t lastFrameMs[4] = {0};
volatile bool rxNew[4] = {false};
volatile uint32_t rxTotal = 0, rxBad = 0;
bool nodeUp = false, imuReady = false;
bool hwDirty = false, reinitReq = false;
const uint8_t BCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

WebServer server(80);
WebSocketsServer webSocket(81);

// signed age: never wraps to ~4e9 when a timestamp was written a moment after millis() was read
static inline int32_t ageMs(uint32_t t) { return (int32_t)(millis() - t); }

// ---------- param registry (single source of truth for web UI + flash) ----------
struct Param { const char *key; float *p; float lo, hi; };
static Param params[64];
static int nParams = 0;
static char mkeys[20][8];

static void reg(const char *k, float *p, float lo, float hi) {
  if (nParams < 64) params[nParams++] = {k, p, lo, hi};
}
static void registerParams() {
  static const char *F[5] = {"x", "y", "z", "yaw", "pitch"};
  for (int s = 0; s < 4; s++)
    for (int j = 0; j < 5; j++) {
      char *k = mkeys[s * 5 + j];
      snprintf(k, 8, "m%d%s", s, F[j]);
      reg(k, &MNT[s][j], j < 3 ? -5.f : -360.f, j < 3 ? 5.f : (j == 3 ? 360.f : 90.f));
    }
  reg("i2c", &P_I2C, 50000, 1000000);  reg("hz", &P_HZ, 1, 15);
  reg("colS", &COL_SIGN, -1, 1);       reg("rowS", &ROW_SIGN, -1, 1);
  reg("imuX", &IMU_OX, -2, 2);  reg("imuY", &IMU_OY, -2, 2);  reg("imuZ", &IMU_OZ, -2, 2);
  reg("imuYaw", &IMU_YAW, -180, 180);
  reg("rowLo", &ROW_LO, 0, 7);  reg("rowHi", &ROW_HI, 0, 7);  reg("maxMm", &MAX_MM, 100, 4000);
  reg("chairW", &CHAIR_W, 0.2f, 2);  reg("chairL", &CHAIR_L, 0.2f, 3);  reg("margin", &MARGIN, 0, 1);
  reg("startS", &START_S, 0, 2);  reg("vMin", &V_MIN, 0.01f, 1);  reg("rMin", &R_MIN, 0.2f, 5);
  reg("lookT", &LOOK_T, 0.5f, 6);  reg("lookMin", &LOOK_MIN, 0.5f, 6);  reg("lookMax", &LOOK_MAX, 0.5f, 8);
  reg("lvl3", &LVL3, 0.1f, 5);  reg("lvl2", &LVL2, 0.1f, 5);  reg("lvl1", &LVL1, 0.1f, 5);
}
static void paramsLoad() {
  Preferences p; p.begin("bsms", false);
  for (int i = 0; i < nParams; i++) *params[i].p = p.getFloat(params[i].key, *params[i].p);
  p.end();
}
static void paramsSave() {
  Preferences p; p.begin("bsms", false);
  for (int i = 0; i < nParams; i++) p.putFloat(params[i].key, *params[i].p);
  p.end();
}
static void paramsReset() { Preferences p; p.begin("bsms", false); p.clear(); p.end(); }

static bool setParam(const char *k, float val) {
  if (!isfinite(val)) return false;
  for (int i = 0; i < nParams; i++)
    if (!strcmp(params[i].key, k)) {
      *params[i].p = constrain(val, params[i].lo, params[i].hi);
      if (params[i].p == &P_I2C || params[i].p == &P_HZ) hwDirty = true;
      return true;
    }
  return false;
}

static void sendCfg(uint8_t num) {            // 255 = everyone
  String s; s.reserve(1100);
  s = "{\"cfg\":{";
  char b[48];
  for (int i = 0; i < nParams; i++) {
    snprintf(b, sizeof b, "%s\"%s\":%.6g", i ? "," : "", params[i].key, (double)*params[i].p);
    s += b;
  }
  s += "}}";
  if (num == 255) webSocket.broadcastTXT(s); else webSocket.sendTXT(num, s);
}

static void sendNodeCfg() {
  CfgPkt c; c.magic = CFG_MAGIC; c.i2cHz = g_i2cHz; c.rangingHz = g_rangingHz;
  esp_now_send(BCAST, (uint8_t *)&c, sizeof(c));
}

static void applyHw() {
  uint32_t hz = clampI2c((uint32_t)P_I2C);  P_I2C = (float)hz;
  uint8_t  r  = clampHz((int)P_HZ);         P_HZ  = (float)r;
  if (hz != g_i2cHz)     { tofSetBusSpeed(hz);        Serial.printf("I2C -> %lu Hz\n", (unsigned long)hz); }
  if (r  != g_rangingHz) { tofSetRate(sensors, 2, r); Serial.printf("ranging -> %u Hz\n", (unsigned)r); }
  sendNodeCfg();
  sendCfg(255);
}

// ---------- buzzer ----------
struct Note { uint16_t f, ms; };
const Note S_BOOT[]      = {{660,80},{880,80},{1320,140},{0,0}};
const Note S_TOF_OK[]    = {{1800,60},{0,0}};
const Note S_IMU_OK[]    = {{1200,60},{0,30},{1500,60},{0,0}};
const Note S_FAIL[]      = {{300,400},{0,0}};
const Note S_NODE_UP[]   = {{900,80},{0,20},{1200,80},{0,20},{1600,120},{0,0}};
const Note S_NODE_LOST[] = {{1600,100},{0,20},{1000,100},{0,20},{500,250},{0,0}};
const Note S_BEEP[]      = {{2600,60},{0,0}};
const Note *seqP = nullptr; uint8_t seqI = 0; uint32_t noteEnd = 0;

void play(const Note *s) { seqP = s; seqI = 0; noteEnd = 0; }
void buzzerTick() {
  if (!seqP || millis() < noteEnd) return;
  Note n = seqP[seqI];
  if (n.ms == 0) { ledcWriteTone(0, 0); seqP = nullptr; return; }
  ledcWriteTone(0, n.f); noteEnd = millis() + n.ms; seqI++;
}
void playBlocking(const Note *s) { play(s); while (seqP) { buzzerTick(); delay(1); } }
void onTofResult(int i, bool ok) { playBlocking(ok ? S_TOF_OK : S_FAIL); }

// ---------- IMU + fusion ----------
Adafruit_BNO08x bno(IMU_RST);                // hardware reset on every begin_I2C()
sh2_SensorValue_t sv;
float yaw = 0;                  // IMU's own heading (rad)
float heading = 0;              // chair heading = yaw + IMU_YAW (rad)
float gx = 0, gy = 0, gz = 0, ax = 0, ay = 0, az = 0;
float alphaF = 0, prevGz = 0;
float v = 0;                    // forward speed of turning point (m/s)
float posX = 0, posY = 0;
uint32_t stillMs = 0;

bool enableReports() {
  return bno.enableReport(SH2_GAME_ROTATION_VECTOR, 10000) &&
         bno.enableReport(SH2_GYROSCOPE_CALIBRATED, 10000) &&
         bno.enableReport(SH2_LINEAR_ACCELERATION, 10000);
}

void fuse(float dt) {
  // rotate IMU-frame vectors into the chair frame (IMU_YAW = angle of IMU x axis vs chair forward)
  float cm = cosf(IMU_YAW * DEG_TO_RAD), sm = sinf(IMU_YAW * DEG_TO_RAD);
  float lax = ax * cm - ay * sm, lay = ax * sm + ay * cm;
  float lgx = gx * cm - gy * sm, lgy = gx * sm + gy * cm;

  float alpha = (gz - prevGz) / dt; prevGz = gz;
  alphaF = 0.8f * alphaF + 0.2f * alpha;

  // a_center = a_imu - alpha x r - w x (w x r), r = IMU offset (chair frame)
  float rx = IMU_OX, ry = IMU_OY, rz = IMU_OZ;
  float atx = -alphaF * ry, aty = alphaF * rx;
  float cx = lgy*rz - gz*ry, cy = gz*rx - lgx*rz, cz = lgx*ry - lgy*rx;
  float ccx = lgy*cz - gz*cy, ccy = gz*cx - lgx*cz;
  float acx = lax - atx - ccx;
  float acy = lay - aty - ccy;

  v += acx * dt;
  v -= v * 0.05f * dt;                                       // leak
  // zero-velocity update: only after a full second of true stillness
  if (fabsf(gz) < 0.03f && hypotf(acx, acy) < 0.08f) stillMs += (uint32_t)(dt * 1000);
  else stillMs = 0;
  if (stillMs > 1000) v = 0;
  v = constrain(v, -3.f, 3.f);

  posX += v * cosf(heading) * dt;
  posY += v * sinf(heading) * dt;
}

void pumpIMU() {
  if (!imuReady) return;
  if (bno.wasReset()) enableReports();
  while (bno.getSensorEvent(&sv)) {
    switch (sv.sensorId) {
      case SH2_GAME_ROTATION_VECTOR: {
        auto &q = sv.un.gameRotationVector;
        yaw = atan2f(2*(q.real*q.k + q.i*q.j), 1 - 2*(q.j*q.j + q.k*q.k));
        heading = yaw + IMU_YAW * DEG_TO_RAD;
      } break;
      case SH2_GYROSCOPE_CALIBRATED:
        gx = sv.un.gyroscope.x; gy = sv.un.gyroscope.y; gz = sv.un.gyroscope.z; break;
      case SH2_LINEAR_ACCELERATION:
        ax = sv.un.linearAcceleration.x; ay = sv.un.linearAcceleration.y; az = sv.un.linearAcceleration.z;
        fuse(0.01f); break;
    }
  }
}

// ---------- commands from the web page ----------
static void handleCmd(char *c) {
  switch (c[0]) {
    case 'S': {                                // S,key,value
      char *sp;
      strtok_r(c, ",", &sp);
      char *k = strtok_r(nullptr, ",", &sp);
      char *val = strtok_r(nullptr, ",", &sp);
      if (k && val && setParam(k, atof(val))) sendCfg(255);
    } break;
    case 'W': paramsSave(); Serial.println("params saved"); break;
    case 'X': paramsReset(); delay(100); ESP.restart(); break;
    case 'B': reinitReq = true; break;
    case 'G': sendCfg(255); break;
    case 'Z': posX = 0; posY = 0; v = 0; break;
  }
}

// ---------- path alarm (2D, uses rows ROW_LO..ROW_HI; ignores mount z/pitch) ----------
float obsX[32], obsY[32]; int obsN = 0;
float clearance = 99.f; int alarmLevel = 0;

float pathClearance() {
  float d  = (v < -V_MIN) ? -1.f : 1.f;
  float ve = max(fabsf(v), V_MIN);
  float k  = constrain(gz / ve, -1.f / R_MIN, 1.f / R_MIN);
  float L  = constrain(ve * LOOK_T, LOOK_MIN, LOOK_MAX);
  float half = CHAIR_W * 0.5f + MARGIN;
  float cs = COL_SIGN < 0 ? -1.f : 1.f;
  int rlo = (int)ROW_LO, rhi = (int)ROW_HI, maxmm = (int)MAX_MM;

  obsN = 0;
  for (int s = 0; s < 4; s++) {
    if (ageMs(lastFrameMs[s]) > 400) continue;
    for (int c = 0; c < 8; c++) {
      int dmin = 32767;
      for (int r = rlo; r <= rhi; r++) {
        int z = frames[s][r * 8 + c];
        if (z >= 0 && z < dmin) dmin = z;
      }
      if (dmin > maxmm) continue;
      float a = (MNT[s][MYAW] + cs * (c - 3.5f) * ZONE_DEG) * DEG_TO_RAD;
      float dd = dmin / 1000.f;
      obsX[obsN] = MNT[s][MX] + dd * cosf(a);
      obsY[obsN] = MNT[s][MY] + dd * sinf(a);
      obsN++;
    }
  }
  for (float s = START_S; s <= L; s += 0.05f) {
    float th = k * s, px, py;
    if (fabsf(k) < 1e-3f) { px = s; py = 0; }
    else { px = sinf(th) / k; py = (1 - cosf(th)) / k; }
    px *= d; py *= d;
    for (int i = 0; i < obsN; i++) {
      float dx = obsX[i] - px, dy = obsY[i] - py;
      if (dx*dx + dy*dy < half * half) return s;
    }
  }
  return 99.f;
}

uint32_t lastBeep = 0;
void alarmTick() {
  if (alarmLevel == 0 || seqP) return;
  uint32_t iv = alarmLevel == 3 ? 100 : alarmLevel == 2 ? 250 : 600;
  if (millis() - lastBeep >= iv) { lastBeep = millis(); play(S_BEEP); }
}

// ---------- ESP-NOW rx ----------
void onRecv(const uint8_t *mac, const uint8_t *data, int len) {
  rxTotal++;
  if (len != (int)sizeof(FramePkt)) { rxBad++; return; }
  const FramePkt *p = (const FramePkt *)data;
  if (p->magic != PKT_MAGIC || p->sensorId < 2 || p->sensorId > 3) { rxBad++; return; }
  memcpy(frames[p->sensorId], p->dist, sizeof(p->dist));
  lastFrameMs[p->sensorId] = millis();
  rxNew[p->sensorId] = true;
}

// ---------- Wi-Fi / web ----------
void startWifiAndWebserver() {
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASSWORD, ESPNOW_CH);
  WiFi.setSleep(false);
  WiFi.onEvent([](WiFiEvent_t e, WiFiEventInfo_t info) {
    if (e == ARDUINO_EVENT_WIFI_AP_STACONNECTED)         Serial.println("AP: client joined");
    else if (e == ARDUINO_EVENT_WIFI_AP_STADISCONNECTED) Serial.println("AP: client left");
  });
  Serial.printf("SSID: %s  IP: http://%s\n", AP_SSID, WiFi.softAPIP().toString().c_str());

  if (esp_now_init() == ESP_OK) {
    esp_now_register_recv_cb(onRecv);
    esp_now_peer_info_t pi = {};                  // broadcast peer for node config
    memcpy(pi.peer_addr, BCAST, 6);
    pi.channel = ESPNOW_CH;
    pi.ifidx = WIFI_IF_AP;
    pi.encrypt = false;
    esp_now_add_peer(&pi);
  } else Serial.println("ESP-NOW init fail");

  if (MDNS.begin(MDNS_NAME)) {
    MDNS.addService("http", "tcp", 80);
    MDNS.addService("ws", "tcp", 81);
    Serial.printf("mDNS: http://%s.local\n", MDNS_NAME);
  }

  server.on("/", HTTP_GET, []() { server.send_P(200, "text/html", INDEX_HTML); });
  server.on("/user", HTTP_GET, []() {
    server.send_P(200, "text/html", USER_HTML);
});
  server.onNotFound([]() { server.send(404, "text/plain", ""); });
  server.begin();
  webSocket.begin();
  webSocket.enableHeartbeat(15000, 3000, 2);
  webSocket.onEvent([](uint8_t num, WStype_t type, uint8_t *payload, size_t length) {
    if (type == WStype_CONNECTED)         { Serial.printf("WS client %d connected\n", num); sendCfg(num); }
    else if (type == WStype_DISCONNECTED) Serial.printf("WS client %d disconnected\n", num);
    else if (type == WStype_TEXT && length > 0) handleCmd((char *)payload);
  });
}

// binary frame: [1][sensor][64 x int16 LE]
static uint8_t binBuf[130];
static void pushFrame(uint8_t idx, const int16_t *z) {
  binBuf[0] = 1; binBuf[1] = idx;
  memcpy(binBuf + 2, z, 128);
  webSocket.broadcastBIN(binBuf, sizeof binBuf);
}

void pollAndBroadcast() {
  bool anyClient = webSocket.connectedClients() > 0;
  for (uint8_t i = 0; i < 2; i++) {                      // own sensors
    if (!g_tofOk[i]) continue;
    if (!tofRead(sensors[i], frames[i])) continue;
    lastFrameMs[i] = millis();
    if (anyClient) pushFrame(i, frames[i]);
  }
  for (uint8_t i = 2; i < 4; i++) {                      // node sensors
    if (!rxNew[i]) continue;
    rxNew[i] = false;
    if (anyClient) pushFrame(i, frames[i]);
  }
}

void broadcastState() {
  String s; s.reserve(900);
  char b[220];
  snprintf(b, sizeof(b),
           "{\"x\":%.3f,\"y\":%.3f,\"yaw\":%.3f,\"v\":%.2f,\"w\":%.3f,\"clr\":%.2f,\"lvl\":%d,\"node\":%d,\"err\":%lu,\"obs\":[",
           posX, posY, heading, v, gz, clearance, alarmLevel, nodeUp, (unsigned long)g_tofErrs);
  s += b;
  for (int i = 0; i < obsN; i++) {
    snprintf(b, sizeof(b), "%s[%.2f,%.2f]", i ? "," : "", obsX[i], obsY[i]); s += b;
  }
  s += "]}";
  webSocket.broadcastTXT(s);
}

void scanBus(TwoWire &w, const char *name) {
  for (uint8_t a = 1; a < 127; a++) {
    w.beginTransmission(a);
    if (w.endTransmission() == 0) Serial.printf("%s: 0x%02X\n", name, a);
  }
}

void setup() {
  for (int i = 0; i < 2; i++) { pinMode(LPN_PINS[i], OUTPUT); digitalWrite(LPN_PINS[i], LOW); }
  ledcSetup(0, 2000, 10);
  ledcAttachPin(BUZ, 0);
  Serial.begin(115200);
  delay(2000);
  Serial.printf("Reset reason: %d\n", (int)esp_reset_reason());
  registerParams();
  paramsLoad();                                // flash values override the defaults above
  g_i2cHz     = clampI2c((uint32_t)P_I2C);
  g_rangingHz = clampHz((int)P_HZ);
  playBlocking(S_BOOT);

  // ToF bus (Wire)
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setBufferSize(1024);
  Wire.setClock(g_i2cHz);
  Wire.setTimeOut(1000);
  tofBringUp(sensors, 2, LPN_PINS, ADDR8, ADDR7, onTofResult);
  lastFrameMs[0] = lastFrameMs[1] = millis();  // so the watchdog doesn't fire right after bring-up

  // IMU bus (Wire1): 100 kHz, BNO08x stretches the clock. Library-default buffers (see platformio.ini)
  Wire1.begin(IMU_SDA, IMU_SCL, 100000);
  Wire1.setTimeOut(1000);
  delay(500);
  for (int i = 0; i < 6 && !imuReady; i++) {
    imuReady = bno.begin_I2C(0x4B, &Wire1) && enableReports();   // begin_I2C pulses RST (D2) first
    Serial.printf("IMU try %d -> %d\n", i, (int)imuReady);
    if (!imuReady) delay(500);
  }
  playBlocking(imuReady ? S_IMU_OK : S_FAIL);

  scanBus(Wire,  "ToF bus");     // expect 0x18, 0x19
  scanBus(Wire1, "IMU bus");     // expect 0x4B

  startWifiAndWebserver();
  sendNodeCfg();
  Serial.printf("Ready. i2c=%lu Hz ranging=%u Hz imu=%d\n", (unsigned long)g_i2cHz, (unsigned)g_rangingHz, (int)imuReady);
}

void loop() {
  static uint32_t tPath = 0, tState = 0, tWd = 0, tDbg = 0, tCfg = 0;
  uint32_t now = millis();

  server.handleClient();
  webSocket.loop();
  pollAndBroadcast();
  pumpIMU();

  if (hwDirty)   { hwDirty = false; applyHw(); }
  if (reinitReq) {
    reinitReq = false;
    tofReinit(sensors, 2, LPN_PINS, ADDR8, ADDR7, onTofResult);
    lastFrameMs[0] = lastFrameMs[1] = millis();
  }
  if (now - tCfg >= 2000) { tCfg = now; sendNodeCfg(); }     // node picks up late / after reboot

  if (now - tPath >= 50) {
    tPath = now;
    clearance = pathClearance();
    alarmLevel = clearance < LVL3 ? 3 : clearance < LVL2 ? 2 : clearance < LVL1 ? 1 : 0;
  }
  if (now - tState >= 100) {
    tState = now;
    if (webSocket.connectedClients() > 0) broadcastState();
  }

  // restart an own ToF that stopped delivering (signed age, no false triggers)
  if (now - tWd >= 1000) {
    tWd = now;
    for (int i = 0; i < 2; i++)
      if (g_tofOk[i] && ageMs(lastFrameMs[i]) > 2000) {
        sensors[i].stop_ranging(); delay(10); sensors[i].start_ranging();
        lastFrameMs[i] = millis();
        Serial.printf("restart ToF %d\n", i);
      }
  }

  bool up = (ageMs(lastFrameMs[2]) < 1000) || (ageMs(lastFrameMs[3]) < 1000);
  if (up != nodeUp) { nodeUp = up; play(up ? S_NODE_UP : S_NODE_LOST); }

#if DEBUG_STATUS
  if (now - tDbg >= 3000) {
    tDbg = now;
    Serial.printf("up=%lus heap=%u wifi=%d ch=%d ip=%s clients=%d ws=%d | age s0=%ld s1=%ld s2=%ld s3=%ld | rx=%lu bad=%lu | tofErr=%lu(%d) | i2c=%lu | imu=%d node=%d\n",
                  now / 1000, (unsigned)ESP.getFreeHeap(), (int)WiFi.getMode(), (int)WiFi.channel(),
                  WiFi.softAPIP().toString().c_str(), WiFi.softAPgetStationNum(),
                  webSocket.connectedClients(),
                  (long)ageMs(lastFrameMs[0]), (long)ageMs(lastFrameMs[1]),
                  (long)ageMs(lastFrameMs[2]), (long)ageMs(lastFrameMs[3]),
                  (unsigned long)rxTotal, (unsigned long)rxBad,
                  (unsigned long)g_tofErrs, g_tofLastErr, (unsigned long)g_i2cHz, imuReady, nodeUp);
    Serial.printf("imu: heading=%.1f deg gz=%.3f ax=%.2f ay=%.2f v=%.2f pos=%.2f,%.2f still=%lu\n",
                  heading * RAD_TO_DEG, gz, ax, ay, v, posX, posY, (unsigned long)stillMs);
  }
#endif

  buzzerTick();
  alarmTick();
}